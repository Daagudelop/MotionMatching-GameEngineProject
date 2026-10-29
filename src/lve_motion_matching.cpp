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

bool isLoopingClip(const AnimationClip& clip, const MotionMatchingConfig& cfg) {
  if (clip.duration <= 0.f) return false;
  std::string n = clip.name;
  for (auto& c : n) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  if (containsAny(n, cfg.nonLoopKeywords)) return false;
  return containsAny(n, cfg.loopKeywords);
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
    loopCount += loop;

    clipOffset_.push_back(static_cast<int>(refs_.size()));
    clipFrames_.push_back(frames);
    clipLoop_.push_back(loop);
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

      refs_.push_back({static_cast<int>(c), f, loop || t + horizon <= clip.duration + 1e-4f});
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
    std::cout << "   " << (clipLoop_[c] ? "[bucle] " : "        ") << clips[c].name << "\n";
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

int MotionDatabase::search(const float* q, float* outCost) const {
  float best = FLT_MAX;
  int bestRow = -1;
  for (int r = 0; r < rowCount(); r++) {
    if (!refs_[r].searchable) continue;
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

void MotionMatcher::startTransition(int row) {
  if (cfg_.blendTime > 0.f) {
    oldClip_ = curClip_;
    oldTime_ = curTime_;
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
  const float k = 1.f / std::max(cfg_.trajectoryTau, 1e-3f);
  const glm::vec2 v0 = velocity_;
  const glm::vec2 facing(std::sin(yaw_), std::cos(yaw_));
  for (int i = 0; i < 3; i++) {
    float h = cfg_.trajectoryTimes[i];
    float e = std::exp(-k * h);
    glm::vec2 vel = desired + (v0 - desired) * e;
    glm::vec2 pos = desired * h + (v0 - desired) * ((1.f - e) / k);

    glm::vec2 dir = (glm::length(vel) > 0.1f) ? glm::normalize(vel) : facing;
    float dyaw = wrapAngle(std::atan2(dir.x, dir.y) - yaw_);

    glm::vec3 local = toLocalVec(yaw_, glm::vec3(pos.x, 0.f, pos.y));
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
        if (!searchable || bestCost < curCost * cfg_.transitionThreshold) startTransition(best);
      }
    }
  }

  // ---- 2. avanzar y aplicar root motion
  const AnimationClip& clip = clips_[curClip_];
  const bool loop = db_.isLoop(curClip_) && clip.duration > 0.f;
  const float prevT = curTime_;
  float newT = curTime_ + dt;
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
  if (dt > 1e-5f) {
    glm::vec2 measured(totalD.x / dt, totalD.z / dt);
    velocity_ = glm::mix(velocity_, measured, std::min(1.f, dt * 10.f));
  }

  // ---- 3. pose final (con crossfade si hubo un salto)
  if (blending_) {
    const AnimationClip& oc = clips_[oldClip_];
    oldTime_ += dt;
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
