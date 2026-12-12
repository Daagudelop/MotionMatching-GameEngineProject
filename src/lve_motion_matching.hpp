#pragma once

// Motion matching sobre los clips de lve_animation.hpp. No depende de Vulkan.
//
// Convenciones (espacio "modelo/animación", el del glTF):
//   +Y arriba, el personaje mira hacia +Z en reposo, su izquierda es +X.
//   (Si tu modelo mira a -Z pon config.flipForward = true.)
//
// Vector de features (kDim = 27), todo expresado en el marco local del "root"
// (proyección de la cadera sobre el suelo, orientada según las caderas):
//   [ 0.. 5] posición de pie izq / der                (grupo FootPos)
//   [ 6..11] velocidad de pie izq / der               (grupo FootVel)
//   [12..14] velocidad de la cadera                   (grupo HipVel)
//   [15..20] trayectoria futura: posición xz a +0.2, +0.4, +0.6 s   (grupo TrajPos)
//   [21..26] trayectoria futura: dirección (sin,cos) a +0.2, +0.4, +0.6 s (grupo TrajDir)

#include "lve_animation.hpp"

#include <array>
#include <string>
#include <vector>

namespace lve {

struct MotionMatchingConfig {
  // Nombres de hueso: se busca por sufijo ("Hips" encuentra "mixamorig:Hips")
  std::string hips = "Hips";
  std::string leftFoot = "LeftFoot";
  std::string rightFoot = "RightFoot";
  std::string leftUpLeg = "LeftUpLeg";
  std::string rightUpLeg = "RightUpLeg";
  bool flipForward = false;

  // Clips cíclicos (idle, walk, run...): se reproducen en bucle y su trayectoria futura "da la vuelta".
  // Se decide por el nombre del clip (sin distinguir mayúsculas). nonLoop gana sobre loop.
  std::vector<std::string> loopKeywords = {"idle", "walk", "run", "strafe"};
  std::vector<std::string> nonLoopKeywords = {"start", "stop", "turn"};
  // Clips que se cargan pero motion matching NO usa como candidatos (los strafes mueven de lado
  // sin girar y este sistema no los modela).
  std::vector<std::string> excludeKeywords = {"strafe"};
  float minTransitionTime = 0.2f;  // tiempo mínimo entre saltos (anti-vibración)
  // Si el nuevo coste es menos de esta fracción del actual, salta sin esperar minTransitionTime
  // (reacción rápida a cambios claros, como soltar las teclas). 0 = desactivado.
  float urgentThreshold = 0.35f;
  float brakeTau = 0.12f;  // como trajectoryTau, pero al frenar (más corto = frena antes)
  // Clips de parada: se reproducen más rápido y, en cuanto el personaje queda quieto,
  // se salta a un clip cíclico estacionario (idle) sin esperar a que termine el clip.
  std::vector<std::string> stopKeywords = {"stop"};
  float stopClipSpeed = 1.5f;
  bool settleToIdle = true;
  bool logTransitions = true;      // imprime cada salto en la consola
  float minCostImprovement = 0.05f;  // un salto debe mejorar el coste al menos esto (evita saltos inútiles)
  // Giro automático hacia la dirección deseada (rad/s). Sirve cuando no hay clips de giro;
  // con buenos clips de giro puedes bajarlo o ponerlo a 0.
  float steerTurnRate = 1.5f;       // velocidad máxima de giro (rad/s) a velocidad normal
  float steerAccel = 6.0f;          // aceleración angular (rad/s²): el giro arranca y termina suave
  float steerSpeedRef = 1.0f;       // a menos velocidad (m/s) el giro se reduce (evita pivotar clavado)
  float steerMinScale = 0.6f;       // fracción de la velocidad de giro cuando está parado
  // Para decidir qué clip usar, se supone que el personaje ya giró como máximo esto (rad):
  // así empieza a caminar enseguida y gira mientras avanza, en vez de quedarse parado pivotando.
  float queryTurnLimit = 0.7f;

  float fps = 30.f;                                  // resolución de la base de datos
  float trajectoryTimes[3] = {0.2f, 0.4f, 0.6f};     // segundos hacia el futuro
  float searchInterval = 0.05f;                      // cada cuánto se busca
  float blendTime = 0.2f;                            // crossfade tras un salto (si useInertialization = false)
  // Inertialization: en vez de mezclar con el clip anterior, se sigue el clip nuevo y se
  // desvanece suavemente la diferencia de pose Y de velocidad. Más fluido y sin "fantasmas".
  bool useInertialization = true;
  float inertializationHalflife = 0.1f;              // segundos; menor = transición más rápida
  float transitionThreshold = 0.8f;                  // salta solo si coste_nuevo < coste_actual * esto
  float trajectoryTau = 0.25f;                       // cuánto tarda la velocidad en alcanzar la deseada

  // Pesos por grupo de features
  float wFootPos = 0.75f;
  float wFootVel = 1.0f;
  float wHipVel = 1.0f;
  float wTrajPos = 1.0f;
  float wTrajDir = 1.5f;
};

// Marco "root": posición en el suelo + orientación (yaw) del personaje.
struct RootFrame {
  glm::vec3 pos{0.f};
  float yaw = 0.f;  // rotación alrededor de +Y; yaw=0 mira hacia +Z
  glm::mat4 matrix() const;
};

struct BoneIds {
  int hips = -1, leftFoot = -1, rightFoot = -1, leftUpLeg = -1, rightUpLeg = -1;
};

// Cinemática reducida: lo mínimo del esqueleto que necesita motion matching.
class MotionKinematics {
 public:
  struct State {
    RootFrame frame;
    glm::vec3 hips, leftFoot, rightFoot;
  };

  MotionKinematics(const Skeleton& skeleton, const MotionMatchingConfig& config);

  State eval(const AnimationClip& clip, float t) const;
  // Pose en el tiempo t con el movimiento horizontal y el yaw de la cadera ELIMINADOS
  // (la cadera queda sobre el origen mirando a +Z). El root motion se aplica aparte.
  Pose rootRemovedPose(const AnimationClip& clip, float t, State* outState = nullptr) const;

  const BoneIds& ids() const { return ids_; }
  bool valid() const { return valid_; }

 private:
  State stateFromPose(const Pose& pose) const;

  const Skeleton& skeleton_;
  bool flip_;
  BoneIds ids_;
  bool valid_ = false;
};

class MotionDatabase {
 public:
  static constexpr int kDim = 27;
  static constexpr int kPoseDims = 15;  // dims [0, 15) vienen de la pose; el resto de la trayectoria

  struct FrameRef {
    int clip;
    int frame;
    bool searchable;  // false en los últimos 0.6 s de un clip NO cíclico
  };

  void build(
      const Skeleton& skeleton,
      const std::vector<AnimationClip>& clips,
      const MotionMatchingConfig& config);

  int rowCount() const { return static_cast<int>(refs_.size()); }
  const FrameRef& ref(int row) const { return refs_[row]; }
  int rowOf(int clip, float time) const;
  float timeOf(int row) const { return refs_[row].frame / clipFps_[refs_[row].clip]; }
  bool isLoop(int clip) const { return clipLoop_[clip] != 0; }
  float loopSpeed(int clip) const { return clipSpeed_[clip]; }  // m/s de la raíz en un bucle
  const float* normalizedRow(int row) const { return &data_[static_cast<size_t>(row) * kDim]; }

  // Normaliza (media/desviación por grupo + pesos) las dimensiones [from, to) de v
  void normalizeDims(float* v, int from, int to) const;
  float cost(const float* a, const float* b) const;
  // Fuerza bruta. Devuelve la fila más cercana (o -1) y su coste.
  // onlyStationaryLoops: restringe la búsqueda a clips cíclicos casi sin movimiento (idle).
  int search(const float* normalizedQuery, float* outCost, bool onlyStationaryLoops = false) const;

 private:
  static int groupOf(int dim);

  float fps_ = 30.f;
  std::vector<FrameRef> refs_;
  std::vector<int> clipOffset_;
  std::vector<int> clipFrames_;
  std::vector<char> clipLoop_;
  std::vector<float> clipSpeed_;
  std::vector<float> clipFps_;  // frames por segundo de cada clip (los bucles se ajustan para cerrar exacto)
  std::vector<float> data_;  // filas normalizadas
  std::array<float, kDim> mean_{};
  std::array<float, 5> groupStd_{};
  std::array<float, 5> weight_{};
};

class MotionMatcher {
 public:
  // skeleton y clips deben sobrevivir al MotionMatcher.
  MotionMatcher(
      const Skeleton& skeleton,
      const std::vector<AnimationClip>& clips,
      const MotionMatchingConfig& config = {});

  // desiredVelocity: velocidad deseada en el plano XZ del espacio modelo (m/s).
  void update(float dt, glm::vec2 desiredVelocity);

  const Pose& pose() const { return outPose_; }        // listo para SkinnedCharacter::setPose
  glm::mat4 worldMatrix() const;                       // posición + yaw del personaje
  glm::vec3 position() const { return position_; }
  float yaw() const { return yaw_; }
  glm::vec2 velocity() const { return velocity_; }
  void setPosition(glm::vec3 p) { position_ = p; }
  void setYaw(float y) { yaw_ = y; }  // 0 = mira hacia +Z del espacio del glTF
  // Ajusta el giro automático hacia la dirección deseada: velocidad máxima (rad/s) y aceleración
  // (rad/s²).
  void setSteering(float turnRate, float accel) {
    cfg_.steerTurnRate = turnRate;
    cfg_.steerAccel = accel;
  }

  // Trayectoria predicha en coordenadas de mundo (para dibujar con billboards)
  const std::array<glm::vec3, 3>& predictedTrajectory() const { return debugTrajectory_; }
  int currentClip() const { return curClip_; }
  int transitionCount() const { return transitions_; }
  float currentTime() const { return curTime_; }
  bool ready() const { return kin_.valid() && db_.rowCount() > 0; }
  // Velocidad real (m/s) de un clip cíclico cuyo nombre contenga `keyword` (p. ej. "walk"); -1 si no hay.
  float cycleSpeed(const std::string& keyword) const;

 private:
  void buildQuery(glm::vec2 desiredVelocity, int curRow, std::array<float, MotionDatabase::kDim>& q);
  void startTransition(int row);
  Pose applyInertia(const Pose& p, float t) const;

  const Skeleton& skeleton_;
  const std::vector<AnimationClip>& clips_;
  MotionMatchingConfig cfg_;
  MotionKinematics kin_;
  MotionDatabase db_;

  int curClip_ = 0;
  float curTime_ = 0.f;
  int oldClip_ = 0;
  float oldTime_ = 0.f;
  bool blending_ = false;
  float blendT_ = 0.f;
  float searchTimer_ = 0.f;
  float sinceTransition_ = 1e9f;
  int transitions_ = 0;
  float yawRate_ = 0.f;

  // inertialization: offsets por hueso (posición y rotación como vector eje*ángulo) y sus velocidades
  struct BoneOffset {
    glm::vec3 xT{0.f}, vT{0.f}, xR{0.f}, vR{0.f};
  };
  std::vector<BoneOffset> inert_;
  float inertTime_ = 0.f;
  bool inertActive_ = false;
  bool transitionPending_ = false;
  std::vector<float> timeScale_;  // velocidad de reproducción de cada clip

  glm::vec3 position_{0.f};
  float yaw_ = 0.f;
  glm::vec2 velocity_{0.f};

  Pose outPose_;
  std::array<glm::vec3, 3> debugTrajectory_{};
};

}  // namespace lve
