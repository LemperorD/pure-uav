#pragma once
#include <functional>
#include <memory>

#include "rm_drone/sensor/depth_source.hpp"
namespace rm_drone {
struct GazeboDepthConfig {
    std::string depth_topic, camera_info_topic;
    std::string expected_source_frame;
    DepthRange range;
    std::chrono::milliseconds stale_timeout{1000};
    // Only used when camera_info_topic is empty; caller must explicitly supply calibration.
    std::optional<CameraIntrinsics> fallback_intrinsics;
    std::function<int64_t()> simulation_now{};
};
struct DepthSourceStatistics {
    uint64_t messages{0}, frames{0}, invalid_frames{0}, uncalibrated_frames{0};
    uint64_t invalid_camera_info{0}, resolution_changes{0}, simulation_time_regressions{0}, simulation_time_repeats{0};
    uint64_t raw_nan{0}, raw_pos_inf{0}, raw_neg_inf{0}, raw_zero{0}, raw_below_near{0}, raw_above_far{0};
    double receive_span_s{0}, average_fps{0}, min_interval_s{0}, max_interval_s{0};
    double min_sim_interval_s{0}, max_sim_interval_s{0};
    unsigned int raw_step{0};
    std::string raw_encoding, last_error;
};
class GazeboDepthSource final : public DepthSource {
  public:
    explicit GazeboDepthSource(GazeboDepthConfig config);
    ~GazeboDepthSource() override;
    bool start() override;
    void stop() override;
    std::optional<DepthFrame> latestFrame() const override;
    DepthSourceStatistics statistics() const;

  private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
}  // namespace rm_drone
