#include "tactics/tactics_grid.hpp"

#include <algorithm>
#include <cmath>
#include <queue>

namespace lve {
namespace tactics {

namespace {
const int kDx[8] = {1, -1, 0, 0, 1, 1, -1, -1};
const int kDz[8] = {0, 0, 1, -1, 1, -1, 1, -1};
constexpr float kSqrt2 = 1.41421356f;
}  // namespace

Grid::Grid(int width, int depth, float cellSize)
    : width_{width}, depth_{depth}, cellSize_{cellSize}, blocked_(static_cast<size_t>(width * depth), 0) {}

void Grid::setBlocked(GridPos p, bool blocked) {
  if (inBounds(p)) blocked_[index(p)] = blocked ? 1 : 0;
}

glm::vec3 Grid::cellCenter(GridPos p) const {
  return {(p.x + 0.5f - width_ * 0.5f) * cellSize_, 0.f, (p.z + 0.5f - depth_ * 0.5f) * cellSize_};
}

bool Grid::worldToCell(const glm::vec3& p, GridPos& out) const {
  const int gx = static_cast<int>(std::floor(p.x / cellSize_ + width_ * 0.5f));
  const int gz = static_cast<int>(std::floor(p.z / cellSize_ + depth_ * 0.5f));
  if (!inBounds({gx, gz})) return false;
  out = {gx, gz};
  return true;
}

bool Grid::passable(GridPos p, const BlockedFn& extra) const {
  if (isBlocked(p)) return false;
  return !(extra && extra(p));
}

std::vector<float> Grid::costMap(GridPos start, float maxCost, const BlockedFn& extra) const {
  std::vector<float> cost(static_cast<size_t>(cellCount()), kUnreachable);
  if (!inBounds(start)) return cost;

  using Node = std::pair<float, int>;
  std::priority_queue<Node, std::vector<Node>, std::greater<Node>> open;
  cost[index(start)] = 0.f;
  open.push({0.f, index(start)});

  while (!open.empty()) {
    const float c = open.top().first;
    const int i = open.top().second;
    open.pop();
    if (c > cost[i]) continue;
    const GridPos p = fromIndex(i);
    for (int d = 0; d < 8; d++) {
      const GridPos n{p.x + kDx[d], p.z + kDz[d]};
      if (!passable(n, extra)) continue;
      const bool diagonal = kDx[d] != 0 && kDz[d] != 0;
      if (diagonal && (!passable({p.x + kDx[d], p.z}, extra) || !passable({p.x, p.z + kDz[d]}, extra))) continue;
      const float nc = c + (diagonal ? kSqrt2 : 1.f);
      if (nc > maxCost || nc >= cost[index(n)]) continue;
      cost[index(n)] = nc;
      open.push({nc, index(n)});
    }
  }
  return cost;
}

std::vector<GridPos> Grid::findPath(
    GridPos start, GridPos goal, const BlockedFn& extra, float* outCost) const {
  if (!inBounds(start) || !passable(goal, extra)) return {};

  auto heuristic = [&](GridPos p) {
    const float dx = static_cast<float>(std::abs(p.x - goal.x));
    const float dz = static_cast<float>(std::abs(p.z - goal.z));
    return (dx + dz) + (kSqrt2 - 2.f) * std::min(dx, dz);
  };

  const int n = cellCount();
  std::vector<float> g(static_cast<size_t>(n), kUnreachable);
  std::vector<int> parent(static_cast<size_t>(n), -1);
  using Node = std::pair<float, int>;
  std::priority_queue<Node, std::vector<Node>, std::greater<Node>> open;
  g[index(start)] = 0.f;
  open.push({heuristic(start), index(start)});

  const int goalIdx = index(goal);
  while (!open.empty()) {
    const float f = open.top().first;
    const int i = open.top().second;
    open.pop();
    if (i == goalIdx) break;
    if (f > g[i] + heuristic(fromIndex(i)) + 1e-4f) continue;
    const GridPos p = fromIndex(i);
    for (int d = 0; d < 8; d++) {
      const GridPos q{p.x + kDx[d], p.z + kDz[d]};
      if (!passable(q, extra)) continue;
      const bool diagonal = kDx[d] != 0 && kDz[d] != 0;
      if (diagonal && (!passable({p.x + kDx[d], p.z}, extra) || !passable({p.x, p.z + kDz[d]}, extra))) continue;
      const float ng = g[i] + (diagonal ? kSqrt2 : 1.f);
      if (ng >= g[index(q)]) continue;
      g[index(q)] = ng;
      parent[index(q)] = i;
      open.push({ng + heuristic(q), index(q)});
    }
  }
  if (g[goalIdx] >= kUnreachable) return {};

  std::vector<GridPos> path;
  for (int i = goalIdx; i != -1; i = parent[i]) path.push_back(fromIndex(i));
  std::reverse(path.begin(), path.end());
  if (outCost) *outCost = g[goalIdx];
  return path;
}

}  // namespace tactics
}  // namespace lve
