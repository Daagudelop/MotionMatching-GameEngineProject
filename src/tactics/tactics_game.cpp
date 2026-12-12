#include "tactics/tactics_game.hpp"

namespace lve {
namespace tactics {

TacticsGame::TacticsGame(int width, int depth, float cellSize) : grid_{width, depth, cellSize} {}

int TacticsGame::addUnit(int team, GridPos cell, const std::string& name, float moveRange) {
  Unit u;
  u.id = static_cast<int>(units_.size());
  u.team = team;
  u.name = name;
  u.cell = cell;
  u.moveRange = moveRange;
  units_.push_back(u);
  return u.id;
}

const Unit* TacticsGame::unit(int id) const {
  return (id >= 0 && id < static_cast<int>(units_.size())) ? &units_[id] : nullptr;
}

Unit* TacticsGame::mutableUnit(int id) {
  return (id >= 0 && id < static_cast<int>(units_.size())) ? &units_[id] : nullptr;
}

int TacticsGame::unitAt(GridPos p) const {
  for (const auto& u : units_)
    if (u.cell == p) return u.id;
  return -1;
}

Grid::BlockedFn TacticsGame::blockedForSelected() const {
  const int sel = selected_;
  return [this, sel](GridPos p) {
    const int u = unitAt(p);
    return u >= 0 && u != sel;  // las demás unidades bloquean el paso
  };
}

void TacticsGame::refreshRange() {
  range_.clear();
  const Unit* u = selectedUnit();
  if (!u) return;
  range_ = grid_.costMap(u->cell, u->moveRange * 2.f, blockedForSelected());
}

bool TacticsGame::select(int id) {
  const Unit* u = unit(id);
  if (!u || u->team != 0) return false;
  selected_ = id;
  refreshRange();
  return true;
}

void TacticsGame::deselect() {
  selected_ = -1;
  range_.clear();
}

void TacticsGame::selectNext() {
  const int n = static_cast<int>(units_.size());
  for (int k = 1; k <= n; k++) {
    const int id = ((selected_ < 0 ? -1 : selected_) + k) % n;
    if (units_[id].team == 0) {
      select(id);
      return;
    }
  }
}

Zone TacticsGame::zoneOf(GridPos p) const {
  const Unit* u = selectedUnit();
  if (!u || u->ap <= 0 || !grid_.inBounds(p) || range_.empty() || p == u->cell) return Zone::None;
  const float c = range_[grid_.index(p)];
  if (c <= u->moveRange) return Zone::Blue;
  if (u->ap >= 2 && c <= u->moveRange * 2.f) return Zone::Yellow;
  return Zone::None;
}

MovePlan TacticsGame::planMove(GridPos target) const {
  MovePlan plan;
  const Unit* u = selectedUnit();
  const Zone zone = zoneOf(target);
  if (!u || zone == Zone::None) return plan;
  float cost = 0.f;
  plan.path = grid_.findPath(u->cell, target, blockedForSelected(), &cost);
  if (plan.path.size() < 2) {
    plan.path.clear();
    return plan;
  }
  plan.valid = true;
  plan.cost = cost;
  plan.zone = zone;
  plan.apCost = (zone == Zone::Blue) ? 1 : u->ap;  // la carrera gasta todos los PA
  return plan;
}

bool TacticsGame::commitMove(const MovePlan& plan) {
  Unit* u = mutableUnit(selected_);
  if (!u || !plan.valid || plan.apCost > u->ap) return false;
  u->cell = plan.path.back();
  u->ap -= plan.apCost;
  refreshRange();
  return true;
}

void TacticsGame::endTurn() {
  for (auto& u : units_) u.ap = u.maxAp;
  turn_++;
  refreshRange();
}

}  // namespace tactics
}  // namespace lve
