#pragma once

// Cuadrícula táctica: casillas, obstáculos, rangos de movimiento (Dijkstra) y caminos (A*).
// No depende de Vulkan. Espacio de coordenadas: el del glTF (Y arriba, metros); la casilla (0,0)
// está en la esquina de menor x y menor z, y la cuadrícula queda centrada en el origen.

#define GLM_FORCE_RADIANS
#include <glm/glm.hpp>

#include <functional>
#include <vector>

namespace lve {
namespace tactics {

struct GridPos {
  int x = 0;
  int z = 0;
  bool operator==(const GridPos& o) const { return x == o.x && z == o.z; }
  bool operator!=(const GridPos& o) const { return !(*this == o); }
};

constexpr float kUnreachable = 1e9f;

class Grid {
 public:
  using BlockedFn = std::function<bool(GridPos)>;

  Grid(int width, int depth, float cellSize);

  int width() const { return width_; }
  int depth() const { return depth_; }
  float cellSize() const { return cellSize_; }
  int cellCount() const { return width_ * depth_; }
  int index(GridPos p) const { return p.z * width_ + p.x; }
  GridPos fromIndex(int i) const { return {i % width_, i / width_}; }

  bool inBounds(GridPos p) const { return p.x >= 0 && p.z >= 0 && p.x < width_ && p.z < depth_; }
  bool isBlocked(GridPos p) const { return !inBounds(p) || blocked_[index(p)]; }
  void setBlocked(GridPos p, bool blocked);

  glm::vec3 cellCenter(GridPos p) const;                    // y = 0
  bool worldToCell(const glm::vec3& p, GridPos& out) const;  // false si cae fuera

  // Coste mínimo de llegar a cada casilla desde `start` (ortogonal 1, diagonal 1.414), sin pasar de
  // maxCost. kUnreachable si no se alcanza. `extraBlocked`: casillas ocupadas (otras unidades).
  // No se puede cortar esquinas: una diagonal exige que sus dos ortogonales estén libres.
  std::vector<float> costMap(GridPos start, float maxCost, const BlockedFn& extraBlocked = nullptr) const;

  // Camino de menor coste (A*), incluyendo inicio y destino. Vacío si no existe.
  std::vector<GridPos> findPath(
      GridPos start, GridPos goal, const BlockedFn& extraBlocked = nullptr, float* outCost = nullptr) const;

 private:
  bool passable(GridPos p, const BlockedFn& extra) const;

  int width_, depth_;
  float cellSize_;
  std::vector<char> blocked_;
};

}  // namespace tactics
}  // namespace lve
