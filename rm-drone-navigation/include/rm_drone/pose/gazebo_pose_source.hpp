#pragma once
#include "rm_drone/pose/pose_source.hpp"
#include <chrono>
#include <cstddef>
#include <memory>
#include <string>
namespace rm_drone {
struct GazeboPoseConfig {
    std::string topic{"/world/default/dynamic_pose/info"};
    std::string model_name{"x500_depth_0"};
    std::string body_link_name{"base_link"};
    std::chrono::milliseconds freshness{1000};
    std::size_t history_size{512};
};
struct GazeboPoseStatistics {
    uint64_t messages{0},accepted{0},invalid_messages{0},missing_entities{0},time_regressions{0};
};
class GazeboPoseSource final : public PoseSource {
public:
    explicit GazeboPoseSource(GazeboPoseConfig config={});
    ~GazeboPoseSource() override;
    GazeboPoseSource(const GazeboPoseSource&)=delete;
    GazeboPoseSource& operator=(const GazeboPoseSource&)=delete;
    bool start() override;
    void stop() override;
    std::optional<StampedPose> latestPose() const override;
    std::optional<StampedPose> nearestSimulationPose(int64_t simulation_time_ns,
                                                     int64_t max_skew_ns) const override;
    std::optional<StampedPose> interpolatedSimulationPose(int64_t simulation_time_ns,
                                                         int64_t max_bracket_ns) const;
    GazeboPoseStatistics statistics() const;
private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
}
