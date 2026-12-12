#pragma once

// Reglas del juego por turnos (sin gráficos): unidades, selección, puntos de acción y movimiento.
// Estilo XCOM: cada unidad tiene 2 puntos de acción (PA). Moverse dentro de la zona azul cuesta 1 PA;
// la zona amarilla (carrera) llega al doble de lejos pero gasta todos los PA (hacen falta 2).

#include "tactics/tactics_grid.hpp"

#include <string>
#include <vector>

namespace lve {
namespace tactics {

struct Unit {
  int id = -1;
  int team = 0;  // 0 = jugador
  std::string name;
  GridPos cell;
  int ap = 2;
  int maxAp = 2;
  float moveRange = 6.f;  // casillas con 1 PA
};

enum class Zone { None, Blue, Yellow };

struct MovePlan {
  bool valid = false;
  std::vector<GridPos> path;  // incluye la casilla de origen
  float cost = 0.f;           // en casillas
  int apCost = 0;
  Zone zone = Zone::None;
};

class TacticsGame {
 public:
  TacticsGame(int width, int depth, float cellSize);

  Grid& grid() { return grid_; }
  const Grid& grid() const { return grid_; }

  int addUnit(int team, GridPos cell, const std::string& name, float moveRange = 6.f);
  const std::vector<Unit>& units() const { return units_; }
  const Unit* unit(int id) const;
  int unitAt(GridPos p) const;  // -1 si no hay

  int turn() const { return turn_; }
  int selected() const { return selected_; }
  const Unit* selectedUnit() const { return unit(selected_); }
  bool select(int id);  // solo unidades del jugador
  void deselect();
  void selectNext();

  // Zona de movimiento de `p` para la unidad seleccionada.
  Zone zoneOf(GridPos p) const;
  MovePlan planMove(GridPos target) const;
  bool commitMove(const MovePlan& plan);
  void endTurn();

 private:
  Unit* mutableUnit(int id);
  void refreshRange();
  Grid::BlockedFn blockedForSelected() const;

  Grid grid_;
  std::vector<Unit> units_;
  int turn_ = 1;
  int selected_ = -1;
  std::vector<float> range_;  // costes desde la unidad seleccionada hasta 2 * moveRange
};

}  // namespace tactics
}  // namespace lve
