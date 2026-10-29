#include "lve_animation.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>

namespace lve {

glm::mat4 toMat4(const BoneTransform& bt) {
  return glm::translate(glm::mat4(1.f), bt.t) * glm::mat4_cast(bt.r) *
         glm::scale(glm::mat4(1.f), bt.s);
}

BoneTransform decomposeTRS(const glm::mat4& m) {
  BoneTransform bt;
  bt.t = glm::vec3(m[3]);
  glm::vec3 c0(m[0]), c1(m[1]), c2(m[2]);
  bt.s = {glm::length(c0), glm::length(c1), glm::length(c2)};
  if (bt.s.x > 1e-8f) c0 /= bt.s.x;
  if (bt.s.y > 1e-8f) c1 /= bt.s.y;
  if (bt.s.z > 1e-8f) c2 /= bt.s.z;
  bt.r = glm::normalize(glm::quat_cast(glm::mat3(c0, c1, c2)));
  return bt;
}

std::string normalizeBoneName(const std::string& name) {
  std::string out;
  for (char c : name) {
    if (std::isalnum(static_cast<unsigned char>(c))) {
      out.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(c))));
    }
  }
  return out;
}

int Skeleton::findBone(const std::string& suffix) const {
  std::string want = normalizeBoneName(suffix);
  for (int i = 0; i < boneCount(); i++) {
    std::string n = normalizeBoneName(names[i]);
    if (n.size() >= want.size() && n.compare(n.size() - want.size(), want.size(), want) == 0) {
      return i;
    }
  }
  return -1;
}

// ---------------------------------------------------------------- keyframes

template <typename T, typename Interp>
static T sampleTrack(const Track<T>& tr, float t, const T& fallback, Interp interp) {
  if (tr.times.empty()) return fallback;
  if (t <= tr.times.front()) return tr.values.front();
  if (t >= tr.times.back()) return tr.values.back();
  // primer keyframe con tiempo > t  (búsqueda binaria)
  size_t i = std::upper_bound(tr.times.begin(), tr.times.end(), t) - tr.times.begin();
  float t0 = tr.times[i - 1];
  float t1 = tr.times[i];
  float a = (t1 > t0) ? (t - t0) / (t1 - t0) : 0.f;
  return interp(tr.values[i - 1], tr.values[i], a);
}

Pose sampleClip(const Skeleton& skeleton, const AnimationClip& clip, float t) {
  Pose pose = skeleton.bindPose;
  size_t n = std::min(pose.size(), clip.channels.size());
  for (size_t b = 0; b < n; b++) {
    const BoneChannel& c = clip.channels[b];
    pose[b].t = sampleTrack<glm::vec3>(
        c.t, t, pose[b].t, [](const glm::vec3& a, const glm::vec3& b, float k) {
          return glm::mix(a, b, k);
        });
    pose[b].r = sampleTrack<glm::quat>(
        c.r, t, pose[b].r, [](const glm::quat& a, const glm::quat& b, float k) {
          return glm::normalize(glm::slerp(a, b, k));
        });
    pose[b].s = sampleTrack<glm::vec3>(
        c.s, t, pose[b].s, [](const glm::vec3& a, const glm::vec3& b, float k) {
          return glm::mix(a, b, k);
        });
  }
  return pose;
}

Pose blendPoses(const Pose& a, const Pose& b, float alpha) {
  Pose out(a.size());
  for (size_t i = 0; i < a.size(); i++) {
    out[i].t = glm::mix(a[i].t, b[i].t, alpha);
    out[i].r = glm::normalize(glm::slerp(a[i].r, b[i].r, alpha));
    out[i].s = glm::mix(a[i].s, b[i].s, alpha);
  }
  return out;
}

// ---------------------------------------------------------------- FK

void computeGlobalTransforms(
    const Skeleton& skeleton, const Pose& pose, std::vector<glm::mat4>& globals) {
  const int n = skeleton.boneCount();
  globals.resize(n);
  for (int b = 0; b < n; b++) {  // los padres siempre van antes que los hijos
    glm::mat4 local = toMat4(pose[b]);
    globals[b] = (skeleton.parent[b] < 0) ? skeleton.rootTransform * local
                                          : globals[skeleton.parent[b]] * local;
  }
}

void computeJointMatrices(
    const Skeleton& skeleton, const Pose& pose, std::vector<glm::mat4>& jointMatrices) {
  std::vector<glm::mat4> globals;
  computeGlobalTransforms(skeleton, pose, globals);
  jointMatrices.resize(globals.size());
  for (size_t b = 0; b < globals.size(); b++) {
    jointMatrices[b] = globals[b] * skeleton.inverseBind[b];
  }
}

void AnimationPlayer::update(float dt, const std::vector<AnimationClip>& clips) {
  if (clips.empty()) return;
  clip = std::clamp(clip, 0, static_cast<int>(clips.size()) - 1);
  float dur = clips[clip].duration;
  time += dt * speed;
  if (dur <= 0.f) {
    time = 0.f;
  } else if (loop) {
    time = std::fmod(time, dur);
    if (time < 0.f) time += dur;
  } else {
    time = std::clamp(time, 0.f, dur);
  }
}

}  // namespace lve
