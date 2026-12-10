#pragma once
#include <cstdint>
#include <optional>
#include <string>

#include "rm_drone/core/types.hpp"
namespace rm_drone {
struct CameraIntrinsics {
    double fx{0}, fy{0}, cx{0}, cy{0};
    int width{0}, height{0};
    bool valid() const;
};
// R and t map child coordinates into parent: p_parent = R * p_child + t.
struct CameraExtrinsics {
    Eigen::Matrix3d rotation{Eigen::Matrix3d::Identity()};
    Eigen::Vector3d translation_m{Eigen::Vector3d::Zero()};
    Frame parent_frame{Frame::BodyFlu}, child_frame{Frame::CameraOptical};
};
struct DepthRange {
    double near_m{0}, far_m{0};
    bool valid() const;
};
struct DepthFrame {
    uint64_t sequence{0};  // Locally assigned accepted-frame sequence, not Gazebo sequence.
    Clock::time_point receive_time{};
    std::optional<int64_t> simulation_time_ns;  // Message header stamp, separate clock.
    int width{0}, height{0};
    CameraIntrinsics intrinsics;
    std::vector<float> depth_m;  // Optical-axis Z in metres; invalid pixels are quiet NaN.
    Frame frame{Frame::CameraOptical};
    std::string source_frame;  // Original message frame_id retained for audit.
    bool valid() const;
    bool fresh(std::chrono::milliseconds max_age, Clock::time_point now = Clock::now()) const;
};
CameraIntrinsics intrinsicsFromHfov(double hfov_rad, int width, int height);
float canonicalDepth(float metres, const DepthRange& range);
Eigen::Matrix3d opticalToCameraLinkRotation();  // Gazebo link: +X forward, +Y left, +Z up.
CameraExtrinsics oakDLiteOpticalToBodyFlu();    // Fixed local PX4 v1.17.0 SDF profile.
}  // namespace rm_drone
