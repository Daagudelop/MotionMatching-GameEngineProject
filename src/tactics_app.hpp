#pragma once

#include "lve_descriptors.hpp"
#include "lve_device.hpp"
#include "lve_game_object.hpp"
#include "lve_renderer.hpp"
#include "lve_window.hpp"

// std
#include <memory>
#include <vector>

namespace lve {

// Juego táctico por turnos (estilo XCOM): cuadrícula, selección con el mouse, zonas de movimiento
// y unidades que caminan por el camino elegido con las animaciones de motion matching.
class TacticsApp {
 public:
  static constexpr int WIDTH = 1280;
  static constexpr int HEIGHT = 720;

  TacticsApp();
  ~TacticsApp();

  TacticsApp(const TacticsApp&) = delete;
  TacticsApp& operator=(const TacticsApp&) = delete;

  void run();

 private:
  void loadScene();

  LveWindow lveWindow{WIDTH, HEIGHT, "Tactics"};
  LveDevice lveDevice{lveWindow};
  LveRenderer lveRenderer{lveWindow, lveDevice};

  // note: order of declarations matters
  std::unique_ptr<LveDescriptorPool> globalPool{};
  LveGameObject::Map gameObjects;
};

}  // namespace lve
