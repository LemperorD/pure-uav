#include "rm_drone/core/pose_transform.hpp"
#include <cmath>
#include <limits>
#include <stdexcept>
namespace rm_drone {
namespace {
void requirePose(const Pose3D& pose) {
    if(!pose.position_m.allFinite() || !pose.orientation.coeffs().allFinite() ||
       std::abs(pose.orientation.norm()-1.0)>1e-9)
        throw std::invalid_argument("pose must contain a finite unit quaternion");
}
}
RigidFrameTransform rigidTransformFromPose(const Pose3D& pose) {
    requirePose(pose);
    RigidFrameTransform transform;
    transform.source_frame=pose.child_frame;
    transform.target_frame=pose.parent_frame;
    transform.T_target_source.linear()=pose.orientation.toRotationMatrix();
    transform.T_target_source.translation()=pose.position_m;
    if(!transform.valid())throw std::invalid_argument("pose is not a rigid transform");
    return transform;
}
Pose3D poseFromRigidTransform(const RigidFrameTransform& transform) {
    if(!transform.valid())throw std::invalid_argument("rigid transform invalid");
    Pose3D pose;
    pose.parent_frame=transform.target_frame;
    pose.child_frame=transform.source_frame;
    pose.position_m=transform.T_target_source.translation();
    pose.orientation=Eigen::Quaterniond(transform.T_target_source.linear()).normalized();
    return pose;
}
RigidFrameTransform inverseRigidTransform(const RigidFrameTransform& transform) {
    if(!transform.valid())throw std::invalid_argument("rigid transform invalid");
    RigidFrameTransform result;
    result.source_frame=transform.target_frame;
    result.target_frame=transform.source_frame;
    result.T_target_source=transform.T_target_source.inverse();
    return result;
}
RigidFrameTransform composeRigidTransforms(const RigidFrameTransform& target_middle,
                                           const RigidFrameTransform& middle_source) {
    if(!target_middle.valid() || !middle_source.valid() ||
       target_middle.source_frame!=middle_source.target_frame)
        throw std::invalid_argument("transform composition frame mismatch or invalid transform");
    RigidFrameTransform result;
    result.source_frame=middle_source.source_frame;
    result.target_frame=target_middle.target_frame;
    result.T_target_source=target_middle.T_target_source*middle_source.T_target_source;
    if(!result.valid())throw std::invalid_argument("composed transform invalid");
    return result;
}
Pose3D transformPoseParent(const RigidFrameTransform& new_parent_old_parent,
                           const Pose3D& old_parent_child) {
    if(new_parent_old_parent.source_frame!=old_parent_child.parent_frame)
        throw std::invalid_argument("pose parent transform frame mismatch");
    return poseFromRigidTransform(composeRigidTransforms(
        new_parent_old_parent,rigidTransformFromPose(old_parent_child)));
}
RigidFrameTransform bodyFrdFromBodyFluTransform() {
    RigidFrameTransform result;
    result.source_frame=Frame::BodyFlu;
    result.target_frame=Frame::BodyFrd;
    result.T_target_source.linear()=Eigen::Vector3d{1,-1,-1}.asDiagonal();
    return result;
}
RigidFrameTransform localNedFromBodyFlu(const Pose3D& local_body_frd) {
    if(local_body_frd.parent_frame!=Frame::LocalNed || local_body_frd.child_frame!=Frame::BodyFrd)
        throw std::invalid_argument("expected T_LocalNed_BodyFrd");
    return composeRigidTransforms(rigidTransformFromPose(local_body_frd),bodyFrdFromBodyFluTransform());
}
RigidFrameTransform gazeboWorldEnuFromLocalNed(const Pose3D& world_body_flu,
                                               const Pose3D& local_body_frd) {
    if(world_body_flu.parent_frame!=Frame::GazeboWorldEnu || world_body_flu.child_frame!=Frame::BodyFlu)
        throw std::invalid_argument("expected T_GazeboWorldEnu_BodyFlu");
    const auto T_world_body=rigidTransformFromPose(world_body_flu);
    const auto T_local_body=localNedFromBodyFlu(local_body_frd);
    return composeRigidTransforms(T_world_body,inverseRigidTransform(T_local_body));
}
PointCloud transformBodyFluCloudToGazeboWorldEnu(const PointCloud& cloud,const Pose3D& local_body,
                                               const RigidFrameTransform& world_local) {
    if(cloud.frame!=Frame::BodyFlu || world_local.source_frame!=Frame::LocalNed ||
       world_local.target_frame!=Frame::GazeboWorldEnu || !world_local.valid())
        throw std::invalid_argument("expected BodyFlu cloud and T_GazeboWorldEnu_LocalNed");
    return transformPointCloud(cloud,composeRigidTransforms(world_local,localNedFromBodyFlu(local_body)));
}
StampedPose interpolateSimulationPose(const StampedPose& before,const StampedPose& after,
                                     int64_t target,int64_t max_bracket) {
    if(!before.finite() || !after.finite() || !before.simulation_time_ns || !after.simulation_time_ns ||
       before.pose.parent_frame!=after.pose.parent_frame || before.pose.child_frame!=after.pose.child_frame ||
       max_bracket<0 || target<*before.simulation_time_ns || target>*after.simulation_time_ns ||
       absoluteSimulationSkewNs(*before.simulation_time_ns,*after.simulation_time_ns)>max_bracket)
        throw std::invalid_argument("invalid simulation interpolation bracket");
    const int64_t span=*after.simulation_time_ns-*before.simulation_time_ns;
    const double alpha=span?static_cast<double>(target-*before.simulation_time_ns)/span:0;
    StampedPose result=before;
    result.pose.position_m=(1-alpha)*before.pose.position_m+alpha*after.pose.position_m;
    result.pose.orientation=before.pose.orientation.slerp(alpha,after.pose.orientation).normalized();
    result.simulation_time_ns=target;
    result.interpolation_before_ns=before.simulation_time_ns;
    result.interpolation_after_ns=after.simulation_time_ns;
    // Keep an actual callback receive time (nearest endpoint), never invent a sensor/host clock conversion.
    result.receive_time=alpha<=.5?before.receive_time:after.receive_time;
    result.source_sequence=alpha<=.5?before.source_sequence:after.source_sequence;
    return result;
}
bool poseFresh(const StampedPose& pose,std::chrono::milliseconds age,Clock::time_point now) {
    return age.count()>=0 && pose.finite() && pose.receive_time<=now && now-pose.receive_time<=age;
}
int64_t absoluteSimulationSkewNs(int64_t lhs,int64_t rhs) {
    if((rhs>0 && lhs<std::numeric_limits<int64_t>::min()+rhs) ||
       (rhs<0 && lhs>std::numeric_limits<int64_t>::max()+rhs))
        throw std::overflow_error("simulation timestamp subtraction overflow");
    const int64_t delta=lhs-rhs;
    if(delta==std::numeric_limits<int64_t>::min())throw std::overflow_error("simulation skew overflow");
    return delta<0?-delta:delta;
}
std::chrono::nanoseconds absoluteReceiveSkew(Clock::time_point lhs,Clock::time_point rhs) {
    if(lhs==Clock::time_point{} || rhs==Clock::time_point{})
        throw std::invalid_argument("missing receive timestamp");
    const auto delta=lhs>=rhs?lhs-rhs:rhs-lhs;
    return std::chrono::duration_cast<std::chrono::nanoseconds>(delta);
}
bool simulationPairWithin(const StampedPose& pose,const PointCloud& cloud,int64_t max_skew_ns,
                          int64_t* actual_skew_ns) {
    if(max_skew_ns<0 || !pose.finite() || !cloud.input_valid || !pose.simulation_time_ns ||
       !cloud.simulation_time_ns || *cloud.simulation_time_ns<0)return false;
    const int64_t skew=absoluteSimulationSkewNs(*pose.simulation_time_ns,*cloud.simulation_time_ns);
    if(actual_skew_ns)*actual_skew_ns=skew;
    return skew<=max_skew_ns;
}
bool receivePairWithin(Clock::time_point lhs,Clock::time_point rhs,
                       std::chrono::nanoseconds max_skew,
                       std::chrono::nanoseconds* actual_skew) {
    if(max_skew.count()<0 || lhs==Clock::time_point{} || rhs==Clock::time_point{})return false;
    const auto skew=absoluteReceiveSkew(lhs,rhs);
    if(actual_skew)*actual_skew=skew;
    return skew<=max_skew;
}
}
