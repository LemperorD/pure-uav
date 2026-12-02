#pragma once
#include "rm_drone/collision/collision_checker.hpp"
#include <functional>
#include <vector>
namespace rm_drone::trajectory {
enum class ShortcutStatus {
  Success,
  EmptyPath,
  InvalidInput,
  UnsafeInput,
  PathValidationFailed,
  MapChanged,
  InvariantViolation
};
const char *toString(ShortcutStatus);
enum class QueryStage { Input, Search, Final };
enum class QueryKind { Sphere, Sweep };
struct QueryRecord {
  QueryStage stage;
  QueryKind kind;
  std::size_t from, to; // Indices in the unchanged ORIGINAL input.
  bool safe;
  collision::CollisionCause cause;
  uint64_t revision;
};
struct CollisionFailure {
  QueryStage stage;
  QueryKind kind;
  std::size_t from, to;
  collision::CollisionResult collision;
};
struct ShortcutResult {
  ShortcutStatus status{ShortcutStatus::InvalidInput};
  std::vector<Eigen::Vector3d> original_path, shortcut_path;
  uint64_t map_revision{0}, revision_end{0};
  double original_length{0}, shortcut_length{0};
  std::size_t original_waypoints{0}, shortcut_waypoints{0};
  std::size_t sweep_queries{0}, sphere_queries{0};
  std::optional<CollisionFailure> failure;
  std::vector<std::size_t> selected_indices;
  std::vector<QueryRecord>
      query_trace;       // Optional diagnostics, never decisions.
  double shortcut_ms{0}; // Diagnostic only, no time budgets / timing decisions.
};
struct ShortcutHooks {
  // Sequential test hook only. Caller still serializes ALL queries and writes.
  std::function<void()> before_commit;
};
// Independent, non-owning synchronous consumer; no planner / manager
// dependency. Revision is NOT a lock. Caller serializes the entire operation
// with map writes.
class PathShortcutter {
public:
  static constexpr double length_epsilon_m = 1e-9;
  explicit PathShortcutter(const mapping::OccupancyMap &map,
                           collision::CollisionConfig config = {});
  ShortcutResult shortcut(const std::vector<Eigen::Vector3d> &path_world,
                          std::optional<uint64_t> expected_revision = {},
                          ShortcutHooks hooks = {}, bool trace = false) const;

private:
  collision::CollisionChecker checker_;
};
} // namespace rm_drone::trajectory
