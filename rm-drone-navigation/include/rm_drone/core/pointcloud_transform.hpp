#pragma once
#include "rm_drone/core/types.hpp"
namespace rm_drone {
struct RigidFrameTransform {
    Frame source_frame{Frame::CameraOptical};
    Frame target_frame{Frame::BodyFlu};
    Eigen::Isometry3d T_target_source{Eigen::Isometry3d::Identity()};
    bool valid(double tolerance = 1e-9) const;
};
// p_target = T_target_source * p_source. Metadata is preserved, only frame/points change.
// Throws invalid_argument for missing valid input, mismatched frame, nonfinite points,
// nonrigid/reflected transform, or nonfinite output.
PointCloud transformPointCloud(const PointCloud& input, const RigidFrameTransform& transform);
}  // namespace rm_drone
