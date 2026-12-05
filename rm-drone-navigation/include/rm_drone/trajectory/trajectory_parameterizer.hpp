#pragma once
#include "rm_drone/trajectory/path_smoothing.hpp"
namespace rm_drone::trajectory {
struct MotionLimits {
    double max_velocity{1.0}, max_acceleration{1.5}, max_lateral_acceleration{1.5};
    double max_yaw_rate{1.5707963267948966}, sample_period{.02};
    bool valid() const;
};
struct TrajectoryPoint {
    double t{0};
    Eigen::Vector3d position{Eigen::Vector3d::Zero()}, velocity{Eigen::Vector3d::Zero()}, acceleration{Eigen::Vector3d::Zero()};
    double yaw{0}, yaw_rate{0};  // World ENU radians, unwrapped.
    double arc_length{0};
};
struct ArcLengthPoint {
    Eigen::Vector3d position, tangent, curvature_vector;
};
class ArcLengthPath {
  public:
    explicit ArcLengthPath(std::vector<GeometricSegment>);
    ArcLengthPoint at(double s) const;
    Eigen::Vector3d positionAt(double s) const {
        return at(s).position;
    }
    Eigen::Vector3d tangentAt(double s) const {
        return at(s).tangent;
    }
    double length() const {
        return cumulative_.back();
    }
    const std::vector<double>& cumulative() const {
        return cumulative_;
    }
    const std::vector<GeometricSegment>& segments() const {
        return segments_;
    }

  private:
    std::vector<GeometricSegment> segments_;
    std::vector<double> cumulative_{0};
};
struct MotionBlock {
    double s0, s1, t0, duration, acceleration, peak_speed, acceleration_time, cruise_time;
};
struct ExecutableTrajectory {
    ArcLengthPath path;
    MotionLimits limits;
    uint64_t revision;
    double max_arc_sagitta;
    std::vector<MotionBlock> blocks;
    std::vector<TrajectoryPoint> points;
    double duration() const {
        return points.back().t;
    }
};
class TrajectoryParameterizer {
  public:
    explicit TrajectoryParameterizer(MotionLimits = {});
    ExecutableTrajectory generate(const SmoothResult&, double initial_yaw = 0) const;

  private:
    MotionLimits limits_;
};
TrajectoryPoint sampleTrajectory(const ExecutableTrajectory&, double t);
struct TrajectoryValidation {
    bool safe{false};
    uint64_t revision_start{0}, revision_end{0};
    std::size_t spheres{0}, sweeps{0};
    std::string error;
};
TrajectoryValidation validateTrajectory(const mapping::OccupancyMap&, const ExecutableTrajectory&, collision::CollisionConfig = {});
// Current map audit: a changed epoch alone does not invalidate an old
// trajectory.
TrajectoryValidation validateRemainingTrajectory(const mapping::OccupancyMap&, const ExecutableTrajectory&, double t, const Eigen::Vector3d& actual, collision::CollisionConfig = {});
}  // namespace rm_drone::trajectory
