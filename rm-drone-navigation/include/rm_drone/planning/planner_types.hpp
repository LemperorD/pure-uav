#pragma once
#include "rm_drone/collision/collision_checker.hpp"
#include <vector>
namespace rm_drone::planning {
using WorldPoint = mapping::WorldPoint;
enum class PlanStatus {
  Success,
  InvalidInput,
  StartUnsafe,
  GoalUnsafe,
  StartOutsideMap,
  GoalOutsideMap,
  StartConnectionUnsafe,
  GoalConnectionUnsafe,
  NoPath,
  MapChanged,
  SearchLimitExceeded,
  PathValidationFailed
};
const char *toString(PlanStatus);
struct PlannerConfig {
  std::size_t max_expanded_nodes{1000000};
  std::optional<double> max_runtime_ms;
  // Optional local safe start connector; 0 preserves the canonical graph.
  int start_neighbor_radius_voxels{0};
  bool valid() const;
};
struct PlanRequest {
  WorldPoint start, goal;
  std::optional<uint64_t> expected_revision;
};
struct SearchRecord {
  mapping::Lattice lattice;
  double g{0}, h{0}, f{0};
};
struct PlanResult {
  PlanStatus status{PlanStatus::InvalidInput};
  uint64_t map_revision{0}, revision_end{0};
  std::vector<Eigen::Vector3d> path;
  double path_length_m{0}, path_cost{0}, runtime_ms{0};
  std::size_t expanded_nodes{0}, generated_nodes{0}, open_set_peak{0},
      open_entries{0};
  std::size_t collision_node_checks{0}, collision_edge_checks{0},
      node_cache_hits{0}, edge_cache_hits{0}, cache_hits{0};
  std::size_t final_node_checks{0}, final_edge_checks{0};
  bool final_validation_passed{false};
  bool alternate_start_used{false};
  std::vector<SearchRecord>
      expanded_trace; // Opt-in diagnostics; never used for search decisions.
};
struct PathValidation {
  bool safe{false};
  uint64_t revision_start{0}, revision_end{0};
  std::size_t node_checks{0}, edge_checks{0};
};
PathValidation validatePath(const collision::CollisionChecker &,
                            const std::vector<Eigen::Vector3d> &);
} // namespace rm_drone::planning
