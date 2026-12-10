#pragma once
#include <deque>
#include <functional>
#include <mutex>

#include "rm_drone/pose/pose_source.hpp"
namespace rm_drone {
// Plain boundary data: do not pass JPL quaternion coefficients as an Eigen
// quaternion.
struct OpenVinsState {
    int64_t timestamp_ns{-1};
    Eigen::Matrix3d rotation_global_to_imu{Eigen::Matrix3d::Identity()};
    Eigen::Vector3d position_imu_global{Eigen::Vector3d::Zero()};
    Eigen::Vector3d velocity_imu_global{Eigen::Vector3d::Zero()};
    Eigen::Vector3d angular_velocity_imu{Eigen::Vector3d::Zero()};
    Clock::time_point receive_time{};
    bool initialized{false};
};
class OpenVinsPoseSource final : public PoseSource {
  public:
    explicit OpenVinsPoseSource(Eigen::Isometry3d imu_from_body = Eigen::Isometry3d::Identity(), std::chrono::milliseconds freshness = std::chrono::milliseconds{300}, std::function<int64_t()> simulation_now = {});
    // The anchor must be a stationary initialization sample at the known mission
    // start. This operation succeeds exactly once; GT is never an input.
    bool alignOnce(const OpenVinsState&, const Eigen::Vector3d& mission_start, double spawn_yaw);
    bool push(const OpenVinsState&);
    PoseEstimate latest() const override;
    PoseEstimate atSimulationTime(int64_t, int64_t = 60000000) const override;
    Eigen::Isometry3d alignment() const;
    bool aligned() const;

  private:
    PoseEstimate convert(const OpenVinsState&) const;
    mutable std::mutex mutex_;
    Eigen::Isometry3d imu_from_body_, world_from_global_{Eigen::Isometry3d::Identity()};
    std::chrono::milliseconds freshness_;
    std::function<int64_t()> simulation_now_;
    bool fresh() const;
    bool aligned_{false}, failed_{false};
    std::deque<PoseEstimate> history_;
};
}  // namespace rm_drone
