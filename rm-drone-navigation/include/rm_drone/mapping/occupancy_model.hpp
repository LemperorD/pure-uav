#pragma once
#include "rm_drone/mapping/raycaster.hpp"
namespace rm_drone::mapping {
struct OccupancyConfig {
    float hit_log_odds{0.84729786F};    // logit(.70)
    float miss_log_odds{-0.40546511F};  // logit(.40)
    float min_log_odds{-2.0F}, max_log_odds{3.5F};
    float occupied_threshold{0.61903921F};  // logit(.65)
    float free_threshold{-0.61903921F};     // logit(.35)
    void validate() const;
};
struct SensorOrigin {
    WorldPoint world;
    Clock::time_point timestamp{};
    uint64_t source_sequence{0};
    std::optional<int64_t> simulation_time_ns;
    bool input_valid{false};
};
struct MapCounts {
    std::size_t occupied{0}, free{0}, unknown{0};
    bool finite{true};
};
struct IntegrationStats {
    bool accepted{false};
    std::string error;
    std::size_t input_points{0}, valid_points{0}, rays{0}, rejected_rays{0}, no_intersection_rays{0};
    std::size_t hit_voxels{0}, miss_voxels{0};
    double raycast_ms{0}, update_ms{0}, total_ms{0};
    MapCounts counts;
    uint64_t accepted_frames{0}, rejected_frames{0};
};
class OccupancyMap : public VoxelMap {
  public:
    explicit OccupancyMap(MapConfig map = {}, OccupancyConfig model = {});
    virtual ~OccupancyMap() = default;
    uint64_t revision() const {
        return revision_;
    }
    State state(const Index& i) const;
    MapCounts counts() const;
    const OccupancyConfig& model() const {
        return model_;
    }
    IntegrationStats integrate(const PointCloud& cloud, const SensorOrigin& camera_origin);
    virtual std::size_t memoryBytes() const {
        return VoxelMap::memoryBytes() + updates_.capacity() * sizeof(uint8_t);
    }

  protected:
    void advanceRevision();
    uint64_t revision_{0};
    OccupancyConfig model_;
    std::vector<uint8_t> updates_;  // 0 none / 1 miss / 2 hit; hit wins within a frame.
    uint64_t accepted_frames_{0}, rejected_frames_{0}, last_sequence_{0};
    Clock::time_point last_timestamp_{};
    std::optional<int64_t> last_simulation_ns_;
};
}  // namespace rm_drone::mapping
