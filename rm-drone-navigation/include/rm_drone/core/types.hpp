#pragma once
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <chrono>
#include <cstdint>
#include <optional>
#include <vector>
namespace rm_drone {
using Clock = std::chrono::steady_clock;
enum class Frame { GazeboWorldEnu, LocalNed, BodyFrd, BodyFlu, CameraOptical };
struct Pose3D {
    Frame parent_frame{Frame::LocalNed};
    Frame child_frame{Frame::BodyFrd};
    Eigen::Vector3d position_m{Eigen::Vector3d::Zero()};
    // Rotation mapping a child-frame vector into the parent frame.
    Eigen::Quaterniond orientation{Eigen::Quaterniond::Identity()};
};
struct StampedPose {
    Pose3D pose;
    Clock::time_point receive_time{};
    std::optional<int64_t> simulation_time_ns;
    uint64_t source_sequence{0};
    // Present for interpolation only: actual simulator sample endpoints, not synthetic host times.
    std::optional<int64_t> interpolation_before_ns, interpolation_after_ns;
    bool finite() const;
};
struct Velocity3D {
    Frame frame{Frame::LocalNed};
    Eigen::Vector3d linear_m_s{Eigen::Vector3d::Zero()};
};
struct TrajectoryPoint {
    Pose3D pose;
    Velocity3D velocity;
    double time_from_start_s{0.0};
};
struct PointXYZ {
    double x{0.0}, y{0.0}, z{0.0};
};
struct PointCloud {
    Frame frame{Frame::CameraOptical};
    Clock::time_point timestamp{};  // Original DepthFrame receive_time (steady clock).
    std::vector<PointXYZ> points;   // Coordinates in metres; no invalid-point placeholders.
    uint64_t source_sequence{0};
    std::optional<int64_t> simulation_time_ns;  // Source sensor clock; never mixed with timestamp.
    bool input_valid{false};                    // true + empty points = valid input with no selected valid pixels.
};
enum class FlightMode { Unknown, Ready, Takeoff, Hold, Mission, ReturnToLaunch, Land, Offboard, Other };
struct DroneState {
    Pose3D pose;
    Velocity3D velocity;
    double roll_deg{0.0}, pitch_deg{0.0}, yaw_deg{0.0};
    bool connected{false}, healthy{false}, armed{false}, in_air{false};
    FlightMode flight_mode{FlightMode::Unknown};
    bool position_valid{false}, attitude_valid{false}, armed_valid{false}, in_air_valid{false}, mode_valid{false}, health_valid{false};
    Clock::time_point position_time{}, attitude_time{}, armed_time{}, in_air_time{}, mode_time{}, health_time{};
    // SITL snapshots carry the independent simulator clock for freshness.
    std::optional<Clock::time_point> freshness_now;
    bool finite() const;
    bool fresh(std::chrono::milliseconds max_age = std::chrono::milliseconds{3000}) const;
};
const char* toString(FlightMode mode);
struct VelocityNedCommand {
    double north_m_s{0.0}, east_m_s{0.0}, down_m_s{0.0}, yaw_deg{0.0};
};
bool validCommand(const VelocityNedCommand& command, double max_horizontal_m_s = 0.5, double max_vertical_m_s = 0.3);
}  // namespace rm_drone
