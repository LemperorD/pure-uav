#include "rm_drone/mapping/voxel_map.hpp"
#include <cmath>
#include <stdexcept>
namespace rm_drone::mapping {
VoxelMap::VoxelMap(MapConfig config) : config_(config) {
  if (!std::isfinite(config.resolution_m) || config.resolution_m <= 0 ||
      config.max_voxels == 0)
    throw std::invalid_argument("invalid map resolution/capacity");
  std::size_t n = 1;
  for (int a = 0; a < 3; ++a) {
    if (config.dimensions[a] <= 0 ||
        std::abs(static_cast<long double>(config.lower_cell[a])) >
            kMaxAbsoluteLatticeCell ||
        std::abs(static_cast<long double>(config.lower_cell[a]) +
                 config.dimensions[a]) > kMaxAbsoluteLatticeCell ||
        static_cast<std::size_t>(config.dimensions[a]) > config.max_voxels / n)
      throw std::invalid_argument("invalid map dimensions/lattice");
    n *= static_cast<std::size_t>(config.dimensions[a]);
  }
  if (!lower().allFinite() || !upper().allFinite() ||
      (lower().array() >= upper().array()).any())
    throw std::invalid_argument("unrepresentable map bounds");
  cells_.assign(n, 0.0F);
}
bool VoxelMap::contains(const Index &i) const {
  for (int a = 0; a < 3; ++a)
    if (i[a] < 0 || i[a] >= config_.dimensions[a])
      return false;
  return true;
}
std::size_t VoxelMap::offset(const Index &i) const {
  if (!contains(i))
    throw std::out_of_range("voxel index outside map");
  return (static_cast<std::size_t>(i[2]) * config_.dimensions[1] + i[1]) *
             config_.dimensions[0] +
         i[0];
}
std::optional<Lattice> VoxelMap::worldToLattice(const WorldPoint &p) const {
  if (!p.valid())
    return std::nullopt;
  Lattice result{};
  for (int a = 0; a < 3; ++a) {
    const double raw = std::floor(p.position_m[a] / config_.resolution_m);
    if (!std::isfinite(raw) || std::abs(raw) > kMaxAbsoluteLatticeCell)
      return std::nullopt;
    int64_t cell = static_cast<int64_t>(raw);
    // Grid planes are represented by k * resolution in double precision.
    // Compare actual planes to resolve division rounding, never snap the input.
    if (p.position_m[a] < static_cast<double>(cell) * config_.resolution_m)
      --cell;
    else if (p.position_m[a] >=
             static_cast<double>(cell + 1) * config_.resolution_m)
      ++cell;
    result[a] = cell;
  }
  return result;
}
std::optional<Index> VoxelMap::worldToIndex(const WorldPoint &p) const {
  const auto lattice = worldToLattice(p);
  if (!lattice)
    return std::nullopt;
  Index i{};
  for (int a = 0; a < 3; ++a) {
    const int64_t local = (*lattice)[a] - config_.lower_cell[a];
    if (local < 0 || local >= config_.dimensions[a])
      return std::nullopt;
    i[a] = static_cast<int>(local);
  }
  return i;
}
WorldPoint VoxelMap::indexToCenter(const Index &i) const {
  (void)offset(i);
  WorldPoint result;
  for (int a = 0; a < 3; ++a)
    result.position_m[a] =
        (static_cast<double>(config_.lower_cell[a]) + i[a] + 0.5) *
        config_.resolution_m;
  return result;
}
Eigen::Vector3d VoxelMap::lower() const {
  Eigen::Vector3d v;
  for (int a = 0; a < 3; ++a)
    v[a] = config_.lower_cell[a] * config_.resolution_m;
  return v;
}
Eigen::Vector3d VoxelMap::upper() const {
  Eigen::Vector3d v;
  for (int a = 0; a < 3; ++a)
    v[a] =
        (config_.lower_cell[a] + config_.dimensions[a]) * config_.resolution_m;
  return v;
}
} // namespace rm_drone::mapping
