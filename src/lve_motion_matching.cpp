#include "lve_motion_matching.hpp"

#include <algorithm>
#include <cfloat>
#include <cctype>
#include <cmath>
#include <iostream>
#include <cstdio>
#include <cstdlib>

namespace lve {

namespace {

constexpr float kPi = 3.14159265358979f;

float wrapAngle(float a) {
  while (a > kPi) a -= 2.f * kPi;
  while (a < -kPi) a += 2.f * kPi;
  return a;
}

// mundo -> local (rotación por -yaw)
glm::vec3 toLocalVec(float yaw, const glm::vec3& v) {
  float c = std::cos(yaw), s = std::sin(yaw);
  return {c * v.x - s * v.z, v.y, s * v.x + c * v.z};
}
// local -> mundo (rotación por +yaw)
glm::vec3 toWorldVec(float yaw, const glm::vec3& v) {
  float c = std::cos(yaw), s = std::sin(yaw);
  return {c * v.x + s * v.z, v.y, -s * v.x + c * v.z};
}

bool containsAny(const std::string& s, const std::vector<std::string>& keys) {
  for (const auto& k : keys)
    if (!k.empty() && s.find(k) != std::string::npos) return true;
  return false;
}

std::string lowerName(const AnimationClip& clip) {
  std::string n = clip.name;
  for (auto& c : n) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  return n;
}

bool isLoopingClip(const AnimationClip& clip, const MotionMatchingConfig& cfg) {
  if (clip.duration <= 0.f) return false;
  std::string n = lowerName(clip);
  if (containsAny(n, cfg.nonLoopKeywords)) return false;
  return containsAny(n, cfg.loopKeywords);
}

// log/exp de cuaterniones como vector eje*ángulo (camino corto)
glm::vec3 quatLog(glm::quat q) {
  if (q.w < 0.f) q = -q;
  const glm::vec3 v(q.x, q.y, q.z);
  const float len = glm::length(v);
  if (len < 1e-7f) return v * 2.f;
  return v / len * (2.f * std::atan2(len, q.w));
}

glm::quat quatExp(const glm::vec3& r) {
  const float a = glm::length(r);
  if (a < 1e-7f) return glm::normalize(glm::quat(1.f, r.x * 0.5f, r.y * 0.5f, r.z * 0.5f));
  const glm::vec3 ax = r / a;
  const float s = std::sin(a * 0.5f);
  return glm::quat(std::cos(a * 0.5f), ax.x * s, ax.y * s, ax.z * s);
}

}  // namespace

glm::mat4 RootFrame::matrix() const {
  return glm::translate(glm::mat4(1.f), pos) * glm::rotate(glm::mat4(1.f), yaw, glm::vec3(0, 1, 0));
}

// =====================================================================
//  MotionKinematics
// =====================================================================

MotionKinematics::MotionKinematics(const Skeleton& skeleton, const MotionMatchingConfig& cfg)
    : skeleton_{skeleton}, flip_{cfg.flipForward} {
  ids_.hips = skeleton.findBone(cfg.hips);
  ids_.leftFoot = skeleton.findBone(cfg.leftFoot);
  ids_.rightFoot = skeleton.findBone(cfg.rightFoot);
  ids_.leftUpLeg = skeleton.findBone(cfg.leftUpLeg);
  ids_.rightUpLeg = skeleton.findBone(cfg.rightUpLeg);

  const std::pair<const char*, int> checks[] = {
      {"hips", ids_.hips},
      {"leftFoot", ids_.leftFoot},
      {"rightFoot", ids_.rightFoot},
      {"leftUpLeg", ids_.leftUpLeg},
      {"rightUpLeg", ids_.rightUpLeg}};
  valid_ = true;
  for (auto& c : checks) {
    if (c.second < 0) {
      std::cerr << "[MotionMatching] hueso no encontrado: " << c.first
                << " (ajusta MotionMatchingConfig). Huesos disponibles:\n";
      for (auto& n : skeleton.names) std::cerr << "   " << n << "\n";
      valid_ = false;
      break;
    }
  }
  if (valid_ && skeleton.parent[ids_.hips] >= 0) {
    std::cerr << "[MotionMatching] la cadera debe ser el hueso raíz del esqueleto\n";
    valid_ = false;
  }
}

MotionKinematics::State MotionKinematics::stateFromPose(const Pose& pose) const {
  std::vector<glm::mat4> g;
  computeGlobalTransforms(skeleton_, pose, g);
  auto P = [&](int b) { return glm::vec3(g[b][3]); };

  State s;
  s.hips = P(ids_.hips);
  s.leftFoot = P(ids_.leftFoot);
  s.rightFoot = P(ids_.rightFoot);

  glm::vec3 across = P(ids_.rightUpLeg) - P(ids_.leftUpLeg);  // izquierda -> derecha
  if (flip_) across = -across;
  glm::vec3 fwd = glm::cross(glm::vec3(0, 1, 0), across);
  fwd.y = 0.f;
  fwd = (glm::length(fwd) > 1e-6f) ? glm::normalize(fwd) : glm::vec3(0, 0, 1);

  s.frame.pos = {s.hips.x, 0.f, s.hips.z};
  s.frame.yaw = std::atan2(fwd.x, fwd.z);
  return s;
}

MotionKinematics::State MotionKinematics::eval(const AnimationClip& clip, float t) const {
  return stateFromPose(sampleClip(skeleton_, clip, t));
}

Pose MotionKinematics::rootRemovedPose(const AnimationClip& clip, float t, State* outState) const {
  Pose pose = sampleClip(skeleton_, clip, t);
  State st = stateFromPose(pose);
  if (outState) *outState = st;

  // global' = inv(F) * global  =>  local' = inv(R) * inv(F) * R * local   (R = rootTransform)
  const glm::mat4& R = skeleton_.rootTransform;
  glm::mat4 local = glm::inverse(R) * glm::inverse(st.frame.matrix()) * R * toMat4(pose[ids_.hips]);
  pose[ids_.hips] = decomposeTRS(local);
  return pose;
}

// =====================================================================
//  MotionDatabase
// =====================================================================

int MotionDatabase::groupOf(int d) {
  if (d < 6) return 0;
  if (d < 12) return 1;
  if (d < 15) return 2;
  if (d < 21) return 3;
  return 4;
}

void MotionDatabase::build(
    const Skeleton& skeleton,
    const std::vector<AnimationClip>& clips,
    const MotionMatchingConfig& cfg) {
  fps_ = cfg.fps;
  refs_.clear();
  clipOffset_.clear();
  clipFrames_.clear();
  clipLoop_.clear();
  clipSpeed_.clear();
  clipFps_.clear();
  data_.clear();

  MotionKinematics kin(skeleton, cfg);
  if (!kin.valid()) return;

  const float horizon = cfg.trajectoryTimes[2];
  std::vector<float> raw;  // filas sin normalizar
  int loopCount = 0;

  for (size_t c = 0; c < clips.size(); c++) {
    const AnimationClip& clip = clips[c];
    const bool loop = isLoopingClip(clip, cfg);
    const int frames = loop ? std::max(2, static_cast<int>(std::lround(clip.duration * fps_)))
                            : static_cast<int>(std::floor(clip.duration * fps_)) + 1;
    // en un bucle ajustamos el paso para que el último frame enlace exactamente con el primero
    const float cfps = loop ? frames / clip.duration : fps_;
    const float dt = 1.f / cfps;
    const bool excluded = containsAny(lowerName(clip), cfg.excludeKeywords);
    loopCount += loop;

    clipOffset_.push_back(static_cast<int>(refs_.size()));
    clipFrames_.push_back(frames);
    clipLoop_.push_back(loop);
    clipSpeed_.push_back(0.f);
    clipFps_.push_back(cfps);

    std::vector<MotionKinematics::State> S(frames);
    for (int f = 0; f < frames; f++) {
      S[f] = kin.eval(clip, loop ? f / cfps : std::min(f / fps_, clip.duration));
    }

    // desplazamiento que produce una vuelta completa del bucle
    glm::vec3 loopDelta(0.f);
    float loopDyaw = 0.f;
    if (loop) {
      MotionKinematics::State end = kin.eval(clip, clip.duration);
      loopDelta = end.frame.pos - S[0].frame.pos;
      loopDelta.y = 0.f;
      loopDyaw = wrapAngle(end.frame.yaw - S[0].frame.yaw);
      clipSpeed_.back() = glm::length(loopDelta) / clip.duration;
    }
    // estado en el frame idx; en un bucle idx puede pasar de `frames` (da la vuelta)
    auto stateAt = [&](int idx) {
      if (!loop) return S[std::min(idx, frames - 1)];
      const int w = idx / frames;
      MotionKinematics::State st = S[idx % frames];
      const glm::vec3 off = loopDelta * static_cast<float>(w);
      st.frame.pos += off;
      st.hips += off;
      st.leftFoot += off;
      st.rightFoot += off;
      st.frame.yaw += loopDyaw * static_cast<float>(w);
      return st;
    };

    for (int f = 0; f < frames; f++) {
      const float t = loop ? f / cfps : std::min(f / fps_, clip.duration);
      const MotionKinematics::State k0 = S[f];
      float row[kDim] = {};

      auto put3 = [&](int at, const glm::vec3& v) {
        row[at] = v.x;
        row[at + 1] = v.y;
        row[at + 2] = v.z;
      };

      put3(0, toLocalVec(k0.frame.yaw, k0.leftFoot - k0.frame.pos));
      put3(3, toLocalVec(k0.frame.yaw, k0.rightFoot - k0.frame.pos));

      MotionKinematics::State a, b;
      if (loop) {
        a = stateAt(f);
        b = stateAt(f + 1);
      } else {
        int f1 = std::min(f + 1, frames - 1);
        a = S[std::max(f1 - 1, 0)];
        b = S[f1];
      }
      put3(6, toLocalVec(k0.frame.yaw, (b.leftFoot - a.leftFoot) / dt));
      put3(9, toLocalVec(k0.frame.yaw, (b.rightFoot - a.rightFoot) / dt));
      put3(12, toLocalVec(k0.frame.yaw, (b.hips - a.hips) / dt));

      for (int i = 0; i < 3; i++) {
        const int fh = f + static_cast<int>(std::lround(cfg.trajectoryTimes[i] * cfps));
        const MotionKinematics::State kh = stateAt(fh);
        glm::vec3 p = toLocalVec(k0.frame.yaw, kh.frame.pos - k0.frame.pos);
        row[15 + 2 * i] = p.x;
        row[16 + 2 * i] = p.z;
        float dyaw = wrapAngle(kh.frame.yaw - k0.frame.yaw);
        row[21 + 2 * i] = std::sin(dyaw);
        row[22 + 2 * i] = std::cos(dyaw);
      }

      refs_.push_back({static_cast<int>(c), f, !excluded && (loop || t + horizon <= clip.duration + 1e-4f)});
      raw.insert(raw.end(), row, row + kDim);
    }
  }

  const size_t rows = refs_.size();
  if (rows == 0) return;

  // media por dimensión, desviación típica por GRUPO
  mean_.fill(0.f);
  for (size_t r = 0; r < rows; r++)
    for (int d = 0; d < kDim; d++) mean_[d] += raw[r * kDim + d];
  for (int d = 0; d < kDim; d++) mean_[d] /= static_cast<float>(rows);

  std::array<double, 5> var{};
  std::array<int, 5> dimsInGroup{};
  for (int d = 0; d < kDim; d++) dimsInGroup[groupOf(d)]++;
  for (size_t r = 0; r < rows; r++) {
    for (int d = 0; d < kDim; d++) {
      double x = raw[r * kDim + d] - mean_[d];
      var[groupOf(d)] += x * x;
    }
  }
  for (int g = 0; g < 5; g++) {
    groupStd_[g] = std::max(1e-4f, static_cast<float>(std::sqrt(var[g] / (rows * dimsInGroup[g]))));
  }
  weight_ = {cfg.wFootPos, cfg.wFootVel, cfg.wHipVel, cfg.wTrajPos, cfg.wTrajDir};

  data_ = std::move(raw);
  for (size_t r = 0; r < rows; r++) normalizeDims(&data_[r * kDim], 0, kDim);

  size_t searchable = 0;
  for (auto& r : refs_) searchable += r.searchable;
  std::cout << "[MotionMatching] base de datos: " << rows << " frames (" << searchable
            << " buscables) de " << clips.size() << " clips, " << loopCount << " cíclicos:\n";
  for (size_t c = 0; c < clips.size(); c++) {
    std::cout << "   " << (clipLoop_[c] ? "[bucle] " : "        ") << clips[c].name;
    if (clipLoop_[c]) std::cout << "  (" << clipSpeed_[c] << " m/s)";
    std::cout << "\n";
  }
}

void MotionDatabase::normalizeDims(float* v, int from, int to) const {
  for (int d = from; d < to; d++) {
    int g = groupOf(d);
    v[d] = (v[d] - mean_[d]) / groupStd_[g] * weight_[g];
  }
}

int MotionDatabase::rowOf(int clip, float time) const {
  const int n = clipFrames_[clip];
  int f = static_cast<int>(std::lround(time * clipFps_[clip]));
  f = clipLoop_[clip] ? ((f % n) + n) % n : std::clamp(f, 0, n - 1);
  return clipOffset_[clip] + f;
}

float MotionDatabase::cost(const float* a, const float* b) const {
  float c = 0.f;
  for (int d = 0; d < kDim; d++) {
    float x = a[d] - b[d];
    c += x * x;
  }
  return c;
}

int MotionDatabase::search(const float* q, float* outCost, bool onlyStationaryLoops) const {
  float best = FLT_MAX;
  int bestRow = -1;
  for (int r = 0; r < rowCount(); r++) {
    if (!refs_[r].searchable) continue;
    if (onlyStationaryLoops && !(isLoop(refs_[r].clip) && clipSpeed_[refs_[r].clip] < 0.1f)) continue;
    const float* row = normalizedRow(r);
    float c = 0.f;
    for (int d = 0; d < kDim && c < best; d++) {
      float x = q[d] - row[d];
      c += x * x;
    }
    if (c < best) {
      best = c;
      bestRow = r;
    }
  }
  if (outCost) *outCost = best;
  return bestRow;
}

// =====================================================================
//  MotionMatcher
// =====================================================================

MotionMatcher::MotionMatcher(
    const Skeleton& skeleton,
    const std::vector<AnimationClip>& clips,
    const MotionMatchingConfig& config)
    : skeleton_{skeleton}, clips_{clips}, cfg_{config}, kin_{skeleton, config} {
  db_.build(skeleton, clips, config);
  timeScale_.assign(clips.size(), 1.f);
  for (size_t i = 0; i < clips.size(); i++) {
    if (containsAny(lowerName(clips[i]), cfg_.stopKeywords)) timeScale_[i] = cfg_.stopClipSpeed;
  }
  outPose_ = skeleton.bindPose;
  if (!ready()) return;

  for (int r = 0; r < db_.rowCount(); r++) {  // arranca en el primer frame buscable
    if (db_.ref(r).searchable) {
      curClip_ = db_.ref(r).clip;
      curTime_ = db_.timeOf(r);
      break;
    }
  }
  outPose_ = kin_.rootRemovedPose(clips_[curClip_], curTime_);
}

glm::mat4 MotionMatcher::worldMatrix() const {
  return glm::translate(glm::mat4(1.f), position_) *
         glm::rotate(glm::mat4(1.f), yaw_, glm::vec3(0, 1, 0));
}

float MotionMatcher::cycleSpeed(const std::string& keyword) const {
  if (!ready()) return -1.f;
  for (size_t i = 0; i < clips_.size(); i++) {
    std::string n = lowerName(clips_[i]);
    if (db_.isLoop(static_cast<int>(i)) && !containsAny(n, cfg_.excludeKeywords) &&
        n.find(keyword) != std::string::npos) {
      return db_.loopSpeed(static_cast<int>(i));
    }
  }
  return -1.f;
}

Pose MotionMatcher::applyInertia(const Pose& p, float t) const {
  Pose out = p;
  if (!inertActive_ || t < 0.f) return out;
  const float lambda = 0.693147f / std::max(cfg_.inertializationHalflife, 1e-3f);
  const float e = std::exp(-lambda * t);
  for (size_t b = 0; b < out.size() && b < inert_.size(); b++) {
    const BoneOffset& o = inert_[b];
    const glm::vec3 xT = (o.xT + (o.vT + lambda * o.xT) * t) * e;
    const glm::vec3 xR = (o.xR + (o.vR + lambda * o.xR) * t) * e;
    out[b].t += xT;
    out[b].r = glm::normalize(quatExp(xR) * out[b].r);
  }
  return out;
}

void MotionMatcher::startTransition(int row) {
  sinceTransition_ = 0.f;
  transitions_++;
  oldClip_ = curClip_;
  oldTime_ = curTime_;
  if (cfg_.useInertialization) {
    transitionPending_ = true;
  } else if (cfg_.blendTime > 0.f) {
    blending_ = true;
    blendT_ = 0.f;
  }
  curClip_ = db_.ref(row).clip;
  curTime_ = db_.timeOf(row);
}

void MotionMatcher::buildQuery(
    glm::vec2 desired, int curRow, std::array<float, MotionDatabase::kDim>& q) {
  // pose: copia las features (ya normalizadas) del frame que se está reproduciendo
  const float* cur = db_.normalizedRow(curRow);
  for (int d = 0; d < MotionDatabase::kPoseDims; d++) q[d] = cur[d];

  // trayectoria: la velocidad actual converge exponencialmente a la deseada
  const bool braking = glm::length(desired) < glm::length(velocity_);
  const float k = 1.f / std::max(braking ? cfg_.brakeTau : cfg_.trajectoryTau, 1e-3f);
  const glm::vec2 v0 = velocity_;
  // yaw "efectivo" para la consulta: se supone que el personaje ya giró (como máximo queryTurnLimit)
  // hacia la dirección deseada, porque el giro continuo lo hace la dirección de avance.
  float yawQ = yaw_;
  if (cfg_.steerTurnRate > 0.f && glm::length(desired) > 0.1f) {
    const float diff = wrapAngle(std::atan2(desired.x, desired.y) - yaw_);
    yawQ = yaw_ + std::clamp(diff, -cfg_.queryTurnLimit, cfg_.queryTurnLimit);
  }
  const glm::vec2 facing(std::sin(yawQ), std::cos(yawQ));
  for (int i = 0; i < 3; i++) {
    float h = cfg_.trajectoryTimes[i];
    float e = std::exp(-k * h);
    glm::vec2 vel = desired + (v0 - desired) * e;
    glm::vec2 pos = desired * h + (v0 - desired) * ((1.f - e) / k);

    glm::vec2 dir = (glm::length(vel) > 0.1f) ? glm::normalize(vel) : facing;
    float dyaw = wrapAngle(std::atan2(dir.x, dir.y) - yawQ);
    if (cfg_.steerTurnRate > 0.f) dyaw = std::clamp(dyaw, -cfg_.queryTurnLimit, cfg_.queryTurnLimit);

    glm::vec3 local = toLocalVec(yawQ, glm::vec3(pos.x, 0.f, pos.y));
    q[15 + 2 * i] = local.x;
    q[16 + 2 * i] = local.z;
    q[21 + 2 * i] = std::sin(dyaw);
    q[22 + 2 * i] = std::cos(dyaw);

    debugTrajectory_[i] = position_ + glm::vec3(pos.x, 0.f, pos.y);
  }
  db_.normalizeDims(q.data(), MotionDatabase::kPoseDims, MotionDatabase::kDim);
}

void MotionMatcher::update(float dt, glm::vec2 desiredVelocity) {
  if (!ready()) return;

  // ---- 1. búsqueda (cada searchInterval, o a la fuerza si el frame actual no es buscable)
  searchTimer_ += dt;
  sinceTransition_ += dt;
  int row = db_.rowOf(curClip_, curTime_);
  const bool searchable = db_.ref(row).searchable;
  if (searchTimer_ >= cfg_.searchInterval || !searchable) {
    searchTimer_ = 0.f;
    std::array<float, MotionDatabase::kDim> q{};
    buildQuery(desiredVelocity, row, q);

    float bestCost = 0.f;
    int best = db_.search(q.data(), &bestCost);
    if (best >= 0) {
      const auto& br = db_.ref(best);
      const bool sameSpot = br.clip == curClip_ && std::abs(br.frame - db_.ref(row).frame) <= 2;
      if (!sameSpot) {
        float curCost = searchable ? db_.cost(q.data(), db_.normalizedRow(row)) : FLT_MAX;
        const bool better = !searchable || (bestCost < curCost * cfg_.transitionThreshold &&
                                            curCost - bestCost > cfg_.minCostImprovement);
        const bool allowed = !searchable || sinceTransition_ >= cfg_.minTransitionTime ||
                             bestCost < curCost * cfg_.urgentThreshold;
        if (better && allowed) {
          if (cfg_.logTransitions) {
            std::cout << "[MM] salto: " << clips_[curClip_].name << " @" << curTime_ << " -> "
                      << clips_[br.clip].name << " @" << db_.timeOf(best);
            if (searchable) std::cout << "  (coste " << curCost << " -> " << bestCost << ")";
            else std::cout << "  (fin de clip)";
            std::cout << "\n";
          }
          startTransition(best);
        }
      }
    }
  }

  // ---- 1b. parada completada: sal del clip de parada hacia idle en cuanto el personaje queda quieto
  if (cfg_.settleToIdle && timeScale_[curClip_] != 1.f && glm::length(desiredVelocity) < 0.05f &&
      glm::length(velocity_) < 0.12f && sinceTransition_ > cfg_.minTransitionTime) {
    std::array<float, MotionDatabase::kDim> q{};
    buildQuery(desiredVelocity, db_.rowOf(curClip_, curTime_), q);
    float c = 0.f;
    int idleRow = db_.search(q.data(), &c, true);
    if (idleRow >= 0) {
      if (cfg_.logTransitions) {
        std::cout << "[MM] parada completa: " << clips_[curClip_].name << " @" << curTime_ << " -> "
                  << clips_[db_.ref(idleRow).clip].name << " @" << db_.timeOf(idleRow) << "\n";
      }
      startTransition(idleRow);
    }
  }

  // ---- 2. avanzar y aplicar root motion
  const AnimationClip& clip = clips_[curClip_];
  const bool loop = db_.isLoop(curClip_) && clip.duration > 0.f;
  const float prevT = curTime_;
  float newT = curTime_ + dt * timeScale_[curClip_];
  bool wrapped = false;
  if (loop) {
    if (newT >= clip.duration) {
      newT = std::fmod(newT, clip.duration);
      wrapped = true;
    }
  } else {
    newT = std::min(newT, clip.duration);
  }
  curTime_ = newT;

  MotionKinematics::State a = kin_.eval(clip, prevT);
  MotionKinematics::State b;
  Pose pc = kin_.rootRemovedPose(clip, curTime_, &b);

  // mueve al personaje lo que se desplazó la cadera entre dos estados de la animación
  glm::vec3 totalD(0.f);
  auto applyRoot = [&](const MotionKinematics::State& from, const MotionKinematics::State& to) {
    glm::vec3 d = to.frame.pos - from.frame.pos;
    d.y = 0.f;
    glm::vec3 worldD = toWorldVec(yaw_, toLocalVec(from.frame.yaw, d));
    position_ += worldD;
    totalD += worldD;
    yaw_ = wrapAngle(yaw_ + wrapAngle(to.frame.yaw - from.frame.yaw));
  };
  if (wrapped) {  // cruzó el final del bucle: [prevT -> final] + [inicio -> newT]
    applyRoot(a, kin_.eval(clip, clip.duration));
    applyRoot(kin_.eval(clip, 0.f), b);
  } else {
    applyRoot(a, b);
  }
  // giro automático hacia la dirección deseada, con aceleración angular limitada (arranca y termina suave)
  {
    float wantRate = 0.f;
    if (cfg_.steerTurnRate > 0.f && glm::length(desiredVelocity) > 0.1f) {
      const float target = std::atan2(desiredVelocity.x, desiredVelocity.y);
      const float diff = wrapAngle(target - yaw_);
      const float scale = std::clamp(glm::length(velocity_) / std::max(cfg_.steerSpeedRef, 1e-3f),
                                     cfg_.steerMinScale, 1.f);
      const float maxRate = cfg_.steerTurnRate * scale;
      wantRate = std::clamp(diff * 4.f, -maxRate, maxRate);
    }
    const float maxDelta = cfg_.steerAccel * dt;
    yawRate_ += std::clamp(wantRate - yawRate_, -maxDelta, maxDelta);
    yaw_ = wrapAngle(yaw_ + yawRate_ * dt);
  }
  if (dt > 1e-5f) {
    glm::vec2 measured(totalD.x / dt, totalD.z / dt);
    velocity_ = glm::mix(velocity_, measured, std::min(1.f, dt * 10.f));
  }

  // ---- 3. pose final
  if (cfg_.useInertialization) {
    if (inertActive_) inertTime_ += dt;

    if (transitionPending_) {
      transitionPending_ = false;

      // pose del clip anterior ahora y un frame antes (para estimar su velocidad)
      const AnimationClip& oc = clips_[oldClip_];
      const float oscale = timeScale_[oldClip_];
      const bool oloop = db_.isLoop(oldClip_) && oc.duration > 0.f;
      auto wrapT = [&](float t) {
        if (oloop) {
          t = std::fmod(t, oc.duration);
          return t < 0.f ? t + oc.duration : t;
        }
        return std::clamp(t, 0.f, oc.duration);
      };
      oldTime_ = wrapT(oldTime_ + dt * oscale);
      Pose po = kin_.rootRemovedPose(oc, oldTime_);
      Pose poP = kin_.rootRemovedPose(oc, wrapT(oldTime_ - dt * oscale));
      if (inertActive_) {  // venía de otra inertialization: incluye su offset restante
        po = applyInertia(po, inertTime_);
        poP = applyInertia(poP, inertTime_ - dt);
      }

      // pose del clip nuevo ahora y un frame antes
      const float nscale = timeScale_[curClip_];
      Pose pcP = kin_.rootRemovedPose(clip, std::max(0.f, curTime_ - dt * nscale));

      inert_.assign(pc.size(), BoneOffset{});
      for (size_t b = 0; b < pc.size(); b++) {
        const glm::vec3 xT = po[b].t - pc[b].t;
        const glm::vec3 xTp = poP[b].t - pcP[b].t;
        const glm::vec3 xR = quatLog(po[b].r * glm::inverse(pc[b].r));
        const glm::vec3 xRp = quatLog(poP[b].r * glm::inverse(pcP[b].r));
        inert_[b].xT = xT;
        inert_[b].vT = (xT - xTp) / dt;
        inert_[b].xR = xR;
        inert_[b].vR = (xR - xRp) / dt;
      }
      inertTime_ = 0.f;
      inertActive_ = true;
    }

    if (inertActive_) {
      outPose_ = applyInertia(pc, inertTime_);
      if (inertTime_ > 8.f * cfg_.inertializationHalflife) inertActive_ = false;
    } else {
      outPose_ = std::move(pc);
    }
  } else if (blending_) {
    const AnimationClip& oc = clips_[oldClip_];
    oldTime_ += dt * timeScale_[oldClip_];
    if (db_.isLoop(oldClip_) && oc.duration > 0.f) oldTime_ = std::fmod(oldTime_, oc.duration);
    else oldTime_ = std::min(oldTime_, oc.duration);
    Pose po = kin_.rootRemovedPose(oc, oldTime_);
    blendT_ += dt / std::max(cfg_.blendTime, 1e-3f);
    float x = std::min(blendT_, 1.f);
    outPose_ = blendPoses(po, pc, x * x * (3.f - 2.f * x));
    if (blendT_ >= 1.f) blending_ = false;
  } else {
    outPose_ = std::move(pc);
  }
}

}  // namespace lve
