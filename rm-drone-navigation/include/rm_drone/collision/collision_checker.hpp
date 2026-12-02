#pragma once
#include "rm_drone/mapping/occupancy_model.hpp"
namespace rm_drone::collision {
using GridIndex = mapping::Index;
using WorldPoint = mapping::WorldPoint;
enum class MapState { Free, Occupied, Unknown, OutsideMap, Invalid };
enum class CollisionCause { None, Occupied, Unknown, OutsideMap, InvalidInput };
enum class UnknownPolicy { Block, Allow };
struct CollisionPolicy {
  UnknownPolicy unknown{UnknownPolicy::Block};
  bool valid() const;
};
struct CollisionConfig {
  double vehicle_radius_m{
      0}; // Caller-supplied vehicle model, no machine-specific size.
  double safety_margin_m{0};
  unsigned numerical_guard_ulps{
      32}; // Small, explicitly reported conservative roundoff guard.
  bool valid() const;
  double effectiveRadius() const { return vehicle_radius_m + safety_margin_m; }
};
struct CollisionResult {
  bool safe{false};
  CollisionCause cause{CollisionCause::InvalidInput};
  uint64_t revision{0};
  std::optional<GridIndex>
      witness_voxel; // Valid only for this revision, never a reusable handle.
  std::optional<Eigen::Vector3d>
      witness_point; // Closest point on blocking voxel AABB.
  std::optional<double> distance_m;
  double geometry_guard_m{0};
  std::size_t candidate_voxels{0}, visited_voxels{0}, unsafe_voxels_tested{0};
};
const char *toString(CollisionCause cause);
// Non-owning synchronous view. Caller must serialize queries with map
// writes/recenter. No local-index cache: each call resolves against CURRENT
// world map bounds/revision.
class CollisionChecker {
public:
  explicit CollisionChecker(const mapping::OccupancyMap &map,
                            CollisionConfig config = {});
  uint64_t revision() const { return map_.revision(); }
  double effectiveRadius() const { return config_.effectiveRadius(); }
  MapState queryPoint(const WorldPoint &p) const;
  CollisionResult checkPoint(const WorldPoint &p,
                             CollisionPolicy policy = {}) const;
  MapState queryPoint(const Eigen::Vector3d &p) const {
    return queryPoint(WorldPoint{p});
  }
  CollisionResult checkPoint(const Eigen::Vector3d &p,
                             CollisionPolicy policy = {}) const {
    return checkPoint(WorldPoint{p}, policy);
  }
  CollisionResult checkSphere(const WorldPoint &center, double radius,
                              CollisionPolicy policy = {}) const;
  CollisionResult checkSphere(const Eigen::Vector3d &center, double radius,
                              CollisionPolicy policy = {}) const {
    return checkSphere(WorldPoint{center}, radius, policy);
  }
  CollisionResult checkVehicleSphere(const WorldPoint &center,
                                     CollisionPolicy policy = {}) const {
    return checkSphere(center, effectiveRadius(), policy);
  }
  CollisionResult checkSegment(const WorldPoint &start, const WorldPoint &end,
                               CollisionPolicy policy = {}) const;
  CollisionResult checkSweptSphere(const WorldPoint &start,
                                   const WorldPoint &end, double radius,
                                   CollisionPolicy policy = {}) const;
  CollisionResult checkSegment(const Eigen::Vector3d &start,
                               const Eigen::Vector3d &end,
                               CollisionPolicy policy = {}) const {
    return checkSegment(WorldPoint{start}, WorldPoint{end}, policy);
  }
  CollisionResult checkSweptSphere(const Eigen::Vector3d &start,
                                   const Eigen::Vector3d &end, double radius,
                                   CollisionPolicy policy = {}) const {
    return checkSweptSphere(WorldPoint{start}, WorldPoint{end}, radius, policy);
  }
  CollisionResult checkVehicleSweep(const WorldPoint &start,
                                    const WorldPoint &end,
                                    CollisionPolicy policy = {}) const {
    return checkSweptSphere(start, end, effectiveRadius(), policy);
  }

private:
  CollisionResult checkVolume(const WorldPoint &start, const WorldPoint &end,
                              double radius, CollisionPolicy policy) const;
  const mapping::OccupancyMap &map_;
  CollisionConfig config_;
};
} // namespace rm_drone::collision
