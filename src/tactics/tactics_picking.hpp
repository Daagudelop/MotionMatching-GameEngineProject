#pragma once

// Conversión entre el espacio del glTF/juego (Y arriba, metros) y el mundo de LVE (+Y abajo),
// y selección con el mouse (rayo desde el cursor hasta el suelo). Sin dependencias de Vulkan.

#define GLM_FORCE_RADIANS
#include <glm/glm.hpp>

#include <cmath>

namespace lve {
namespace tactics {

constexpr float kMmToLve = 0.5f;    // escala del personaje: 1 m del juego = 0.5 unidades de LVE
constexpr float kFloorLveY = 0.5f;  // altura del suelo en LVE

inline glm::vec3 gameToLve(const glm::vec3& p) {
  return {p.x * kMmToLve, kFloorLveY - p.y * kMmToLve, -p.z * kMmToLve};
}
inline glm::vec3 lveToGame(const glm::vec3& p) {
  return {p.x / kMmToLve, (kFloorLveY - p.y) / kMmToLve, -p.z / kMmToLve};
}

// Pixel del cursor (coordenadas de ventana, origen arriba a la izquierda) -> punto del suelo en
// coordenadas del juego. Devuelve false si el rayo no toca el suelo.
inline bool cursorToGround(
    double mouseX, double mouseY, int winW, int winH, float fovY, const glm::mat4& inverseView, glm::vec3& outGame) {
  if (winW <= 0 || winH <= 0) return false;
  const float aspect = static_cast<float>(winW) / static_cast<float>(winH);
  const float th = std::tan(fovY * 0.5f);
  const float nx = 2.f * static_cast<float>(mouseX) / winW - 1.f;
  const float ny = 2.f * static_cast<float>(mouseY) / winH - 1.f;  // NDC de Vulkan: +Y hacia abajo
  const glm::vec3 dirView(nx * aspect * th, ny * th, 1.f);
  const glm::vec3 origin = glm::vec3(inverseView[3]);
  const glm::vec3 dir = glm::normalize(glm::vec3(inverseView * glm::vec4(dirView, 0.f)));
  if (std::fabs(dir.y) < 1e-6f) return false;
  const float t = (kFloorLveY - origin.y) / dir.y;
  if (t <= 0.f) return false;
  outGame = lveToGame(origin + dir * t);
  return true;
}

}  // namespace tactics
}  // namespace lve
