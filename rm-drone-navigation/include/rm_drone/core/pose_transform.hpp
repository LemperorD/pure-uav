#pragma once
#include "rm_drone/core/pointcloud_transform.hpp"
#include <chrono>
namespace rm_drone {
// All transforms use T_target_source: p_target = T_target_source * p_source.
RigidFrameTransform rigidTransformFromPose(const Pose3D& T_parent_child);
Pose3D poseFromRigidTransform(const RigidFrameTransform& T_parent_child);
RigidFrameTransform inverseRigidTransform(const RigidFrameTransform& T_target_source);
RigidFrameTransform composeRigidTransforms(const RigidFrameTransform& T_target_middle,
                                           const RigidFrameTransform& T_middle_source);
Pose3D transformPoseParent(const RigidFrameTransform& T_new_parent_old_parent,
                           const Pose3D& T_old_parent_child);

RigidFrameTransform bodyFrdFromBodyFluTransform();
RigidFrameTransform localNedFromBodyFlu(const Pose3D& T_LocalNed_BodyFrd);
RigidFrameTransform gazeboWorldEnuFromLocalNed(
    const Pose3D& T_GazeboWorldEnu_BodyFlu,
    const Pose3D& T_LocalNed_BodyFrd);
// Production path: needs only PX4 pose and a saved world/local alignment, never GT.
PointCloud transformBodyFluCloudToGazeboWorldEnu(const PointCloud& body_cloud,
    const Pose3D& T_LocalNed_BodyFrd,const RigidFrameTransform& T_GazeboWorldEnu_LocalNed);
StampedPose interpolateSimulationPose(const StampedPose& before,const StampedPose& after,
    int64_t target_ns,int64_t max_bracket_ns);
bool poseFresh(const StampedPose& pose,std::chrono::milliseconds max_age,
    Clock::time_point now=Clock::now());

int64_t absoluteSimulationSkewNs(int64_t lhs_ns,int64_t rhs_ns);
std::chrono::nanoseconds absoluteReceiveSkew(Clock::time_point lhs,Clock::time_point rhs);
bool simulationPairWithin(const StampedPose& pose,const PointCloud& cloud,int64_t max_skew_ns,
                          int64_t* actual_skew_ns=nullptr);
bool receivePairWithin(Clock::time_point lhs,Clock::time_point rhs,
                       std::chrono::nanoseconds max_skew,
                       std::chrono::nanoseconds* actual_skew=nullptr);
}
