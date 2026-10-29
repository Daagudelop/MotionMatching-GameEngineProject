#pragma once

// Estructuras de esqueleto / animación + muestreo de keyframes + cinemática directa.
// No depende de Vulkan: se puede probar de forma aislada.

#define GLM_FORCE_RADIANS
#define GLM_FORCE_DEPTH_ZERO_TO_ONE
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>

#include <string>
#include <vector>

namespace lve {

struct BoneTransform {
  glm::vec3 t{0.f};
  glm::quat r{1.f, 0.f, 0.f, 0.f};  // (w, x, y, z)
  glm::vec3 s{1.f};
};
using Pose = std::vector<BoneTransform>;

glm::mat4 toMat4(const BoneTransform& bt);
BoneTransform decomposeTRS(const glm::mat4& m);  // sin shear / escalas negativas

struct Skeleton {
  std::vector<std::string> names;
  std::vector<int> parent;             // -1 = raíz. Siempre parent[i] < i (padres primero)
  std::vector<glm::mat4> inverseBind;  // inverse bind matrices
  Pose bindPose;                       // pose de reposo local
  // Transformación acumulada de los nodos NO-hueso que hay encima de la raíz
  // (p. ej. el nodo "Armature" de Blender/Mixamo con escala 0.01).
  glm::mat4 rootTransform{1.f};

  int boneCount() const { return static_cast<int>(parent.size()); }
  // Busca un hueso cuyo nombre (sin distinguir mayúsculas ni signos como ':' '_')
  // TERMINE en `suffix`. Ej: "Hips" encuentra "mixamorig:Hips". -1 si no existe.
  int findBone(const std::string& suffix) const;
};

template <typename T>
struct Track {
  std::vector<float> times;
  std::vector<T> values;
};

// Un canal por hueso; cada propiedad (T/R/S) tiene sus propios keyframes, como en glTF.
struct BoneChannel {
  Track<glm::vec3> t;
  Track<glm::quat> r;
  Track<glm::vec3> s;
};

struct AnimationClip {
  std::string name;
  float duration = 0.f;
  std::vector<BoneChannel> channels;  // indexado por hueso
};

// Normaliza un nombre para comparar: minúsculas y solo letras/dígitos.
std::string normalizeBoneName(const std::string& name);

// --- Keyframes ---
Pose sampleClip(const Skeleton& skeleton, const AnimationClip& clip, float t);
Pose blendPoses(const Pose& a, const Pose& b, float alpha);

// --- Cinemática directa ---
// Transformaciones globales (espacio modelo, incluye skeleton.rootTransform).
void computeGlobalTransforms(
    const Skeleton& skeleton, const Pose& pose, std::vector<glm::mat4>& globals);
// Matrices finales para skinning: global * inverseBind.
void computeJointMatrices(
    const Skeleton& skeleton, const Pose& pose, std::vector<glm::mat4>& jointMatrices);

// Reproductor simple (para el hito "reproducir un clip en bucle").
struct AnimationPlayer {
  int clip = 0;
  float time = 0.f;
  float speed = 1.f;
  bool loop = true;

  void update(float dt, const std::vector<AnimationClip>& clips);
  void play(int clipIndex) {
    clip = clipIndex;
    time = 0.f;
  }
};

}  // namespace lve
