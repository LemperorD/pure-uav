#pragma once
#include "rm_drone/mapping/voxel_map.hpp"
namespace rm_drone::mapping {
struct RayTraversal {
  bool valid{false};
  bool clipped_origin{false}, clipped_endpoint{false};
  std::vector<Index> voxels; // Ordered; edge/corner ties step all tied axes.
  std::optional<Index>
      hit; // Only if the measured endpoint is in the half-open map.
  std::string error;
};
// Amanatides & Woo with slab clipping. No distance-step sampling.
RayTraversal traverse(const VoxelMap &map, const WorldPoint &origin,
                      const WorldPoint &endpoint);
} // namespace rm_drone::mapping
