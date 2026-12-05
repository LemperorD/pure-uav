#include "rm_drone/mapping/rolling_map.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
namespace rm_drone::mapping {
RollingMap::RollingMap(MapConfig map, OccupancyConfig model, RollingConfig rolling) : OccupancyMap(map, model), rolling_(rolling) {
    for (int a = 0; a < 3; ++a)
        if (rolling.shift_trigger_cells[a] <= 0 || rolling.shift_trigger_cells[a] > map.dimensions[a] / 2) throw std::invalid_argument("invalid rolling shift trigger");
    scratch_.assign(size(), 0);
}
ShiftStats RollingMap::recenter(const WorldPoint& center) {
    ShiftStats s;
    const auto begin = Clock::now();
    if (!center.valid()) {
        s.error = "non-world/non-finite rolling center";
        return s;
    }
    Lattice next{};
    bool needed = false;
    const auto lattice = worldToLattice(center);
    if (!lattice) {
        s.error = "rolling center beyond supported lattice";
        return s;
    }
    for (int a = 0; a < 3; ++a) {
        next[a] = (*lattice)[a] - config_.dimensions[a] / 2;
        if (std::abs(next[a]) > kMaxAbsoluteLatticeCell || std::abs(next[a] + config_.dimensions[a]) > kMaxAbsoluteLatticeCell) {
            s.error = "rolling bounds beyond supported lattice";
            return s;
        }
        s.shift_cells[a] = next[a] - config_.lower_cell[a];
        needed = needed || std::abs(s.shift_cells[a]) >= rolling_.shift_trigger_cells[a];
    }
    s.valid = true;
    if (!needed) {
        s.surviving_voxels = size();
        return s;
    }
    std::fill(scratch_.begin(), scratch_.end(), 0);
    for (int z = 0; z < config_.dimensions[2]; ++z)
        for (int y = 0; y < config_.dimensions[1]; ++y)
            for (int x = 0; x < config_.dimensions[0]; ++x) {
                const Lattice old{static_cast<int64_t>(x) + s.shift_cells[0], static_cast<int64_t>(y) + s.shift_cells[1], static_cast<int64_t>(z) + s.shift_cells[2]};
                const auto dest = offset({x, y, z});
                bool overlap = true;
                for (int a = 0; a < 3; ++a) overlap = overlap && old[a] >= 0 && old[a] < config_.dimensions[a];
                if (overlap) {
                    const float v = cells_.at(offset({static_cast<int>(old[0]), static_cast<int>(old[1]), static_cast<int>(old[2])}));
                    scratch_.at(dest) = v;
                    s.surviving_evidence_equal = s.surviving_evidence_equal && scratch_.at(dest) == v;
                    ++s.surviving_voxels;
                } else {
                    s.new_region_unknown = s.new_region_unknown && scratch_.at(dest) == 0;
                    ++s.new_unknown_voxels;
                }
            }
    advanceRevision();
    cells_.swap(scratch_);
    config_.lower_cell = next;
    s.shifted = true;
    s.time_ms = std::chrono::duration<double, std::milli>(Clock::now() - begin).count();
    return s;
}
}  // namespace rm_drone::mapping
