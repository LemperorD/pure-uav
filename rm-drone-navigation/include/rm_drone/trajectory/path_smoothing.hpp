#pragma once
#include "rm_drone/collision/collision_checker.hpp"
#include <functional>
#include <variant>
#include <vector>
namespace rm_drone::trajectory {
struct LineSegment {
  Eigen::Vector3d start, end;
};
struct CircularArc {
  Eigen::Vector3d start, end, center, plane_normal;
  double radius{0},
      sweep_angle{0}; // Positive right-hand rotation about normal.
  std::size_t subdivision_count{0};
  double sagitta_bound_m{0}, roundoff_allowance_m{0};
};
using GeometricSegment = std::variant<LineSegment, CircularArc>;
struct SmoothingConfig {
  double requested_radius{.5}, minimum_radius{.05}, radius_shrink_factor{.5};
  std::size_t max_shrink_steps{8};
  double trim_fraction{.45}, straight_angle_epsilon{1e-6},
      uturn_angle_epsilon{1e-6};
  double degenerate_length_epsilon{1e-10}, max_arc_sagitta{.005};
  std::size_t max_arc_subdivisions{16384};
  bool valid() const;
};
enum class SmoothStatus {
  Success,
  InvalidInput,
  EmptyPath,
  UnsafeInput,
  MapChanged,
  InvariantViolation,
  InternalError
};
enum class CornerStatus {
  Rounded,
  Collinear,
  UnsafeFallback,
  GeometricFallback,
  DegenerateFallback
};
const char *toString(SmoothStatus);
const char *toString(CornerStatus);
enum class SmoothStage { Input, Candidate, Final };
enum class SmoothQueryKind { Sphere, NormalSweep, InflatedArcSweep };
struct SmoothCollisionFailure {
  SmoothStage stage;
  SmoothQueryKind kind;
  std::size_t corner_index, segment_index, chord_index;
  collision::CollisionResult collision;
};
struct SmoothQueryRecord {
  SmoothStage stage;
  SmoothQueryKind kind;
  std::size_t corner_index, attempt, segment_index, chord_index;
  Eigen::Vector3d from, to;
  double radius_m;
  bool safe;
  collision::CollisionCause cause;
  uint64_t revision;
};
struct CornerResult {
  std::size_t index{0};
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};
  double turn_angle{0}, requested_radius{0}, geometric_max_radius{0},
      accepted_radius{0};
  std::size_t shrink_attempts{0}, radius_trials{0};
  CornerStatus result{CornerStatus::GeometricFallback};
  std::optional<SmoothCollisionFailure> collision_failure;
};
struct SmoothQueryCounters {
  std::size_t sphere{0}, normal_sweep{0}, inflated_arc_sweep{0};
};
struct SmoothResult {
  SmoothStatus status{SmoothStatus::InvalidInput};
  std::vector<Eigen::Vector3d> original_path;
  std::vector<GeometricSegment> segments;
  std::vector<Eigen::Vector3d> audit_polyline;
  uint64_t revision_start{0}, revision_end{0};
  double original_length{0}, smoothed_length{0};
  double vehicle_collision_radius{0}, arc_validation_radius{0},
      configured_arc_sagitta{0};
  std::size_t rounded_corners{0}, retained_corners{0}, arc_subdivision_count{0};
  double minimum_arc_radius{0},
      maximum_curvature{0}; // Accepted arcs only, 0 if none.
  SmoothQueryCounters queries;
  std::vector<CornerResult> corners;
  std::optional<SmoothCollisionFailure> failure;
  std::vector<SmoothQueryRecord> query_trace; // Optional diagnostics only.
  double smoothing_ms{0};
};
struct SmoothingHooks {
  std::function<void()> before_commit;
};
// Non-owning serial consumer. Caller freezes ALL map writes/recenters
// throughout this operation; revision is not a lock. No planner / path repair /
// map mutation.
class GeometricPathSmoother {
public:
  static constexpr double length_epsilon_m = 1e-9;
  GeometricPathSmoother(const mapping::OccupancyMap &,
                        collision::CollisionConfig, SmoothingConfig = {});
  SmoothResult smooth(const std::vector<Eigen::Vector3d> &,
                      std::optional<uint64_t> expected_revision = {},
                      SmoothingHooks hooks = {}, bool trace = false) const;

private:
  SmoothingConfig config_;
  collision::CollisionChecker normal_, inflated_;
};
} // namespace rm_drone::trajectory
