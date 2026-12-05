#pragma once
#include "rm_drone/core/types.hpp"
namespace rm_drone {
// Navigation timestamp is source simulation seconds, never host receive time.
struct PoseEstimate {
    double timestamp{0};
    Eigen::Vector3d position_world{Eigen::Vector3d::Zero()};
    Eigen::Quaterniond orientation_world{Eigen::Quaterniond::Identity()};
    Eigen::Vector3d velocity_world{Eigen::Vector3d::Zero()};
    bool valid{false};
    int64_t simulation_time_ns{-1};
    Clock::time_point receive_time{};
    int64_t position_before_ns{-1}, position_after_ns{-1};
    int64_t attitude_before_ns{-1}, attitude_after_ns{-1};
    Pose3D bodyPose() const {
        return {Frame::GazeboWorldEnu, Frame::BodyFlu, position_world, orientation_world};
    }
};
struct TimestampedLocalPose {
    int64_t simulation_time_ns{-1};
    Eigen::Vector3d position{Eigen::Vector3d::Zero()}, velocity{Eigen::Vector3d::Zero()};
    Eigen::Quaterniond orientation{Eigen::Quaterniond::Identity()};  // FRD -> NED
    Clock::time_point receive_time{};
    int64_t position_before_ns{-1}, position_after_ns{-1};
    int64_t attitude_before_ns{-1}, attitude_after_ns{-1};
};
}  // namespace rm_drone
