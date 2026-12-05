#include "rm_drone/sensor/gazebo_depth_source.hpp"

#include <gz/msgs/camera_info.pb.h>
#include <gz/msgs/image.pb.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <functional>
#include <gz/transport/Node.hh>
#include <limits>
#include <mutex>
namespace rm_drone {
namespace {
std::string frameId(const gz::msgs::Header& h) {
    for (const auto& d : h.data())
        if (d.key() == "frame_id" && d.value_size()) return d.value(0);
    return {};
}
std::optional<int64_t> stamp(const gz::msgs::Header& h) {
    if (!h.has_stamp()) return {};
    const auto& t = h.stamp();
    if (t.sec() < 0 || t.nsec() < 0 || t.nsec() >= 1000000000 || t.sec() > (std::numeric_limits<int64_t>::max() - t.nsec()) / 1000000000) return {};
    return t.sec() * int64_t{1000000000} + t.nsec();
}
struct State {
    explicit State(GazeboDepthConfig c) : config(std::move(c)) {
    }
    std::mutex mutex;
    GazeboDepthConfig config;
    bool running{false};
    uint64_t epoch{0};
    std::optional<CameraIntrinsics> calibration;
    std::optional<DepthFrame> latest;
    DepthSourceStatistics stats;
    Clock::time_point first{}, previous{};
    std::optional<int64_t> previous_sim;
    int last_width{0}, last_height{0};
    void info(const gz::msgs::CameraInfo& m, uint64_t subscription_epoch) {
        std::lock_guard<std::mutex> lock(mutex);
        if (!running || epoch != subscription_epoch) return;
        if (m.width() > 16384 || m.height() > 16384 || m.intrinsics().k_size() != 9 || frameId(m.header()) != config.expected_source_frame) {
            ++stats.invalid_camera_info;
            calibration.reset();
            return;
        }
        const auto& k = m.intrinsics();
        CameraIntrinsics i{k.k(0), k.k(4), k.k(2), k.k(5), static_cast<int>(m.width()), static_cast<int>(m.height())};
        bool pinhole = k.k(1) == 0 && k.k(3) == 0 && k.k(6) == 0 && k.k(7) == 0 && k.k(8) == 1;
        for (double d : m.distortion().k()) pinhole = pinhole && std::isfinite(d) && d == 0;
        if (!i.valid() || !pinhole) {
            ++stats.invalid_camera_info;
            calibration.reset();
            return;
        }
        calibration = i;
    }
    void image(const gz::msgs::Image& m, uint64_t subscription_epoch) {
        const auto received = Clock::now();
        std::lock_guard<std::mutex> lock(mutex);
        if (!running || epoch != subscription_epoch) return;
        ++stats.messages;
        // Bounded 640x480 conversion only; no geometry or mapping in callback.
        auto reject = [&](const char* error) {
            ++stats.invalid_frames;
            stats.last_error = error;
        };
        if (m.width() == 0 || m.height() == 0 || m.width() > 16384 || m.height() > 16384 || static_cast<uint64_t>(m.width()) * m.height() > 16777216 || m.pixel_format_type() != gz::msgs::PixelFormatType::R_FLOAT32 || m.step() < static_cast<uint64_t>(m.width()) * sizeof(float) ||
            m.data().size() != static_cast<uint64_t>(m.step()) * m.height() || frameId(m.header()) != config.expected_source_frame || !stamp(m.header())) {
            reject("invalid dimensions/encoding/stride/frame/stamp");
            return;
        }
        if (!calibration || calibration->width != static_cast<int>(m.width()) || calibration->height != static_cast<int>(m.height())) {
            ++stats.uncalibrated_frames;
            return;
        }
        DepthFrame f;
        f.receive_time = received;
        f.simulation_time_ns = stamp(m.header());
        f.width = static_cast<int>(m.width());
        f.height = static_cast<int>(m.height());
        f.intrinsics = *calibration;
        f.source_frame = frameId(m.header());
        f.depth_m.resize(static_cast<size_t>(f.width) * f.height);
        for (int v = 0; v < f.height; ++v)
            for (int u = 0; u < f.width; ++u) {
                float d;
                // Gazebo Image carries no endian field. This adapter supports local native IEEE754 float32.
                std::memcpy(&d, m.data().data() + static_cast<size_t>(v) * m.step() + static_cast<size_t>(u) * 4, 4);
                if (std::isnan(d))
                    ++stats.raw_nan;
                else if (std::isinf(d)) {
                    if (d > 0)
                        ++stats.raw_pos_inf;
                    else
                        ++stats.raw_neg_inf;
                } else if (d == 0)
                    ++stats.raw_zero;
                else if (d < config.range.near_m)
                    ++stats.raw_below_near;
                else if (d > config.range.far_m)
                    ++stats.raw_above_far;
                f.depth_m[static_cast<size_t>(v) * f.width + u] = canonicalDepth(d, config.range);
            }
        if (stats.frames) {
            double dt = std::chrono::duration<double>(received - previous).count();
            if (stats.frames == 1)
                stats.min_interval_s = dt;
            else
                stats.min_interval_s = std::min(stats.min_interval_s, dt);
            stats.max_interval_s = std::max(stats.max_interval_s, dt);
            if (last_width != f.width || last_height != f.height) ++stats.resolution_changes;
            if (previous_sim) {
                const int64_t ds = *f.simulation_time_ns - *previous_sim;
                if (ds < 0)
                    ++stats.simulation_time_regressions;
                else if (ds == 0)
                    ++stats.simulation_time_repeats;
                else {
                    double seconds = ds / 1e9;
                    if (stats.min_sim_interval_s == 0)
                        stats.min_sim_interval_s = seconds;
                    else
                        stats.min_sim_interval_s = std::min(stats.min_sim_interval_s, seconds);
                    stats.max_sim_interval_s = std::max(stats.max_sim_interval_s, seconds);
                }
            }
        } else
            first = received;
        previous = received;
        previous_sim = f.simulation_time_ns;
        last_width = f.width;
        last_height = f.height;
        f.sequence = ++stats.frames;
        stats.receive_span_s = std::chrono::duration<double>(received - first).count();
        stats.average_fps = stats.receive_span_s > 0 ? (stats.frames - 1) / stats.receive_span_s : 0;
        stats.raw_step = m.step();
        stats.raw_encoding = "R_FLOAT32/native IEEE754 metres";
        latest = std::move(f);
    }
};
}  // namespace
struct GazeboDepthSource::Impl {
    explicit Impl(GazeboDepthConfig c) : state(std::make_shared<State>(std::move(c))) {
    }
    std::shared_ptr<State> state;
    std::unique_ptr<gz::transport::Node> node;
    std::mutex lifecycle;
};
GazeboDepthSource::GazeboDepthSource(GazeboDepthConfig c) : impl_(std::make_unique<Impl>(std::move(c))) {
    static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559, "IEEE754 float32 required");
}
GazeboDepthSource::~GazeboDepthSource() {
    stop();
}
bool GazeboDepthSource::start() {
    std::lock_guard<std::mutex> lifecycle(impl_->lifecycle);
    auto s = impl_->state;
    {
        std::lock_guard<std::mutex> lock(s->mutex);
        if (s->running) return true;
        if (s->config.depth_topic.empty() || s->config.expected_source_frame.empty() || !s->config.range.valid() || s->config.stale_timeout.count() <= 0 || (s->config.camera_info_topic.empty() && (!s->config.fallback_intrinsics || !s->config.fallback_intrinsics->valid()))) return false;
        s->stats = {};
        s->latest.reset();
        s->previous_sim.reset();
        s->calibration.reset();
        if (s->config.camera_info_topic.empty()) s->calibration = s->config.fallback_intrinsics;
        ++s->epoch;
        s->running = true;
    }
    impl_->node = std::make_unique<gz::transport::Node>();
    // Shared state rather than capturing this: in-flight callbacks remain safe through stop/destruction.
    const auto epoch = s->epoch;
    std::function<void(const gz::msgs::CameraInfo&)> info = [s, epoch](const auto& m) { s->info(m, epoch); };
    std::function<void(const gz::msgs::Image&)> image = [s, epoch](const auto& m) { s->image(m, epoch); };
    bool ok = s->config.camera_info_topic.empty() || impl_->node->Subscribe(s->config.camera_info_topic, info);
    ok = ok && impl_->node->Subscribe(s->config.depth_topic, image);
    if (!ok) {
        {
            std::lock_guard<std::mutex> lock(s->mutex);
            s->running = false;
            s->latest.reset();
        }
        impl_->node.reset();
    }
    return ok;
}
void GazeboDepthSource::stop() {
    std::lock_guard<std::mutex> lifecycle(impl_->lifecycle);
    auto s = impl_->state;
    {
        std::lock_guard<std::mutex> lock(s->mutex);
        s->running = false;
        s->latest.reset();
    }
    impl_->node.reset();
}
std::optional<DepthFrame> GazeboDepthSource::latestFrame() const {
    auto s = impl_->state;
    std::lock_guard<std::mutex> lock(s->mutex);
    if (!s->running || !s->latest) return {};
    if (s->config.simulation_now) {
        if (!s->latest->simulation_time_ns || s->config.simulation_now() - *s->latest->simulation_time_ns > std::chrono::duration_cast<std::chrono::nanoseconds>(s->config.stale_timeout).count()) return {};
    } else if (!s->latest->fresh(s->config.stale_timeout))
        return {};
    return s->latest;
}
DepthSourceStatistics GazeboDepthSource::statistics() const {
    auto s = impl_->state;
    std::lock_guard<std::mutex> lock(s->mutex);
    return s->stats;
}
}  // namespace rm_drone
