#include "rm_drone/pose/gt_pose_source.hpp"

#include "rm_drone/pose/gazebo_pose_source.hpp"
namespace rm_drone {
struct GtPoseSource::Impl {
    GazeboPoseSource source;
    explicit Impl(GazeboPoseConfig c) : source(std::move(c)) {
    }
};
GtPoseSource::GtPoseSource() : GtPoseSource(GazeboPoseConfig{}) {
}
GtPoseSource::GtPoseSource(GazeboPoseConfig c) : impl_(std::make_unique<Impl>(std::move(c))) {
}
GtPoseSource::~GtPoseSource() {
    stop();
}
bool GtPoseSource::start() {
    return impl_->source.start();
}
void GtPoseSource::stop() {
    impl_->source.stop();
}
PoseEstimate GtPoseSource::latest() const {
    auto p = impl_->source.latestPose();
    return p && p->simulation_time_ns ? atSimulationTime(*p->simulation_time_ns) : PoseEstimate{};
}
PoseEstimate GtPoseSource::atSimulationTime(int64_t t, int64_t gap) const {
    auto p = impl_->source.interpolatedSimulationPose(t, gap);
    if (!p) return {};
    PoseEstimate r;
    r.timestamp = t / 1e9;
    r.simulation_time_ns = t;
    r.receive_time = p->receive_time;
    r.position_world = p->pose.position_m;
    r.orientation_world = p->pose.orientation;
    r.valid = true;
    auto previous = impl_->source.interpolatedSimulationPose(t - 20000000, gap);
    if (previous) r.velocity_world = (r.position_world - previous->pose.position_m) / .02;
    r.position_before_ns = p->interpolation_before_ns.value_or(t);
    r.position_after_ns = p->interpolation_after_ns.value_or(t);
    return r;
}
}  // namespace rm_drone
