#pragma once
#include "rm_drone/mapping/occupancy_model.hpp"
namespace rm_drone::mapping {
struct RollingConfig {
    Index shift_trigger_cells{10, 10, 10};
};
struct ShiftStats {
    bool valid{false}, shifted{false};
    std::string error;
    Lattice shift_cells{};
    std::size_t surviving_voxels{0}, new_unknown_voxels{0};
    bool new_region_unknown{true}, surviving_evidence_equal{true};
    double time_ms{0};
};
// Verified copy-recenter, deliberately not a ring buffer. Global lattice never
// moves.
class RollingMap : public OccupancyMap {
  public:
    RollingMap(MapConfig map = {}, OccupancyConfig model = {}, RollingConfig rolling = {});
    ShiftStats recenter(const WorldPoint& center);
    std::size_t memoryBytes() const override {
        return OccupancyMap::memoryBytes() + scratch_.capacity() * sizeof(float);
    }

  private:
    RollingConfig rolling_;
    std::vector<float> scratch_;  // Preallocated bounded shift workspace.
};
}  // namespace rm_drone::mapping
