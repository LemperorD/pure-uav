#include "rm_drone/pose/gazebo_pose_source.hpp"

#include <gz/msgs/pose_v.pb.h>

#include <algorithm>
#include <cmath>
#include <deque>
#include <functional>
#include <gz/transport/Node.hh>
#include <limits>
#include <mutex>
#include <stdexcept>

#include "rm_drone/core/pose_transform.hpp"
namespace rm_drone {
namespace {
bool protobufPose(const gz::msgs::Pose& input, Frame parent, Frame child, Pose3D& output) {
    const auto& p = input.position();
    const auto& q = input.orientation();
    Eigen::Vector3d position{p.x(), p.y(), p.z()};
    Eigen::Quaterniond orientation{q.w(), q.x(), q.y(), q.z()};
    if (!position.allFinite() || !orientation.coeffs().allFinite() || std::abs(orientation.norm() - 1.0) > 1e-6) return false;
    orientation.normalize();
    output.parent_frame = parent;
    output.child_frame = child;
    output.position_m = position;
    output.orientation = orientation;
    return true;
}
bool stampNs(const gz::msgs::Header& header, int64_t& output) {
    if (!header.has_stamp()) return false;
    const auto sec = header.stamp().sec();
    const auto nsec = header.stamp().nsec();
    if (sec < 0 || nsec < 0 || nsec >= 1000000000 || sec > (std::numeric_limits<int64_t>::max() - nsec) / 1000000000LL) return false;
    output = sec * 1000000000LL + nsec;
    return true;
}
struct Shared {
    mutable std::mutex mutex;
    std::deque<StampedPose> history;
    GazeboPoseStatistics stats;
    bool running{false};
    uint64_t epoch{0}, sequence{0};
};
}  // namespace
struct GazeboPoseSource::Impl {
    GazeboPoseConfig config;
    std::shared_ptr<Shared> shared = std::make_shared<Shared>();
    gz::transport::Node node;
    std::mutex lifecycle;
    explicit Impl(GazeboPoseConfig c) : config(std::move(c)) {
        if (config.topic.empty() || config.model_name.empty() || config.body_link_name.empty() || config.freshness <= std::chrono::milliseconds{0} || config.history_size < 2) throw std::invalid_argument("invalid Gazebo pose configuration");
    }
};
GazeboPoseSource::GazeboPoseSource(GazeboPoseConfig config) : impl_(std::make_unique<Impl>(std::move(config))) {
}
GazeboPoseSource::~GazeboPoseSource() {
    stop();
}
bool GazeboPoseSource::start() {
    auto& p = *impl_;
    std::lock_guard<std::mutex> lifecycle(p.lifecycle);
    uint64_t epoch;
    {
        std::lock_guard<std::mutex> lock(p.shared->mutex);
        if (p.shared->running) return true;
        p.shared->running = true;
        p.shared->history.clear();
        p.shared->stats = {};
        epoch = ++p.shared->epoch;
    }
    const auto shared = p.shared;
    const auto config = p.config;
    std::function<void(const gz::msgs::Pose_V&)> callback = [shared, config, epoch](const gz::msgs::Pose_V& message) {
        const auto received = Clock::now();
        std::lock_guard<std::mutex> lock(shared->mutex);
        if (!shared->running || shared->epoch != epoch) return;
        ++shared->stats.messages;
        int64_t simulation_ns = 0;
        if (!stampNs(message.header(), simulation_ns)) {
            ++shared->stats.invalid_messages;
            return;
        }
        const gz::msgs::Pose* model = nullptr;
        const gz::msgs::Pose* body = nullptr;
        for (const auto& pose : message.pose()) {
            if (pose.name() == config.model_name) {
                if (model) {
                    ++shared->stats.invalid_messages;
                    return;
                }
                model = &pose;
            }
            if (pose.name() == config.body_link_name) {
                if (body) {
                    ++shared->stats.invalid_messages;
                    return;
                }
                body = &pose;
            }
        }
        if (!model || !body) {
            ++shared->stats.missing_entities;
            return;
        }
        Pose3D T_world_model, T_model_body;
        if (!protobufPose(*model, Frame::GazeboWorldEnu, Frame::BodyFlu, T_world_model) || !protobufPose(*body, Frame::BodyFlu, Frame::BodyFlu, T_model_body)) {
            ++shared->stats.invalid_messages;
            return;
        }
        // Pose_V was verified live: model pose is world-relative, while base_link pose is model-relative.
        // The temporary model translation/yaw fixture changed only the model entry.
        Eigen::Isometry3d T_world_model_iso = Eigen::Isometry3d::Identity();
        T_world_model_iso.linear() = T_world_model.orientation.toRotationMatrix();
        T_world_model_iso.translation() = T_world_model.position_m;
        Eigen::Isometry3d T_model_body_iso = Eigen::Isometry3d::Identity();
        T_model_body_iso.linear() = T_model_body.orientation.toRotationMatrix();
        T_model_body_iso.translation() = T_model_body.position_m;
        const Eigen::Isometry3d T_world_body = T_world_model_iso * T_model_body_iso;
        StampedPose sample;
        sample.pose.parent_frame = Frame::GazeboWorldEnu;
        sample.pose.child_frame = Frame::BodyFlu;
        sample.pose.position_m = T_world_body.translation();
        sample.pose.orientation = Eigen::Quaterniond(T_world_body.linear()).normalized();
        sample.receive_time = received;
        sample.simulation_time_ns = simulation_ns;
        sample.source_sequence = ++shared->sequence;
        if (!sample.finite()) {
            ++shared->stats.invalid_messages;
            return;
        }
        if (!shared->history.empty() && simulation_ns < *shared->history.back().simulation_time_ns) {
            ++shared->stats.time_regressions;
            shared->history.clear();
        }
        shared->history.push_back(sample);
        while (shared->history.size() > config.history_size) shared->history.pop_front();
        ++shared->stats.accepted;
    };
    const bool subscribed = p.node.Subscribe(config.topic, callback);
    if (!subscribed) {
        std::lock_guard<std::mutex> lock(p.shared->mutex);
        p.shared->running = false;
        ++p.shared->epoch;
    }
    return subscribed;
}
void GazeboPoseSource::stop() {
    auto& p = *impl_;
    std::lock_guard<std::mutex> lifecycle(p.lifecycle);
    {
        std::lock_guard<std::mutex> lock(p.shared->mutex);
        if (!p.shared->running) return;
        p.shared->running = false;
        ++p.shared->epoch;
        p.shared->history.clear();
    }
    p.node.Unsubscribe(p.config.topic);
}
std::optional<StampedPose> GazeboPoseSource::latestPose() const {
    const auto& p = *impl_;
    std::lock_guard<std::mutex> lock(p.shared->mutex);
    if (!p.shared->running || p.shared->history.empty() || Clock::now() - p.shared->history.back().receive_time > p.config.freshness) return std::nullopt;
    return p.shared->history.back();
}
std::optional<StampedPose> GazeboPoseSource::nearestSimulationPose(int64_t target, int64_t max_skew) const {
    const auto& p = *impl_;
    std::lock_guard<std::mutex> lock(p.shared->mutex);
    if (!p.shared->running || p.shared->history.empty() || max_skew < 0 || target < 0 || !poseFresh(p.shared->history.back(), p.config.freshness)) return std::nullopt;
    const StampedPose* best = nullptr;
    int64_t best_skew = std::numeric_limits<int64_t>::max();
    for (const auto& sample : p.shared->history) {
        const int64_t skew = absoluteSimulationSkewNs(*sample.simulation_time_ns, target);
        if (skew < best_skew) {
            best = &sample;
            best_skew = skew;
        }
    }
    if (!best || best_skew > max_skew || !poseFresh(*best, p.config.freshness)) return std::nullopt;
    return *best;
}
std::optional<StampedPose> GazeboPoseSource::interpolatedSimulationPose(int64_t target, int64_t max_bracket) const {
    const auto& p = *impl_;
    std::lock_guard<std::mutex> lock(p.shared->mutex);
    if (!p.shared->running || p.shared->history.empty() || target < 0 || max_bracket < 0 || !poseFresh(p.shared->history.back(), p.config.freshness)) return std::nullopt;
    const StampedPose* before = nullptr;
    const StampedPose* after = nullptr;
    for (const auto& sample : p.shared->history) {
        if (*sample.simulation_time_ns <= target) before = &sample;
        if (*sample.simulation_time_ns >= target) {
            after = &sample;
            break;
        }
    }
    if (!before || !after || !poseFresh(*before, p.config.freshness) || !poseFresh(*after, p.config.freshness)) return std::nullopt;
    if (absoluteSimulationSkewNs(*before->simulation_time_ns, *after->simulation_time_ns) > max_bracket) return std::nullopt;
    return interpolateSimulationPose(*before, *after, target, max_bracket);
}
GazeboPoseStatistics GazeboPoseSource::statistics() const {
    std::lock_guard<std::mutex> lock(impl_->shared->mutex);
    return impl_->shared->stats;
}
}  // namespace rm_drone
