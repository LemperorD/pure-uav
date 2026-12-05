#include "rm_drone/mapping/occupancy_model.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
namespace rm_drone::mapping {
void OccupancyConfig::validate() const {
    for (float v : {hit_log_odds, miss_log_odds, min_log_odds, max_log_odds, occupied_threshold, free_threshold})
        if (!std::isfinite(v)) throw std::invalid_argument("non-finite occupancy parameter");
    if (hit_log_odds <= 0 || miss_log_odds >= 0 || min_log_odds >= free_threshold || free_threshold >= 0 || occupied_threshold <= 0 || occupied_threshold >= max_log_odds) throw std::invalid_argument("invalid occupancy model ordering");
}
OccupancyMap::OccupancyMap(MapConfig map, OccupancyConfig model) : VoxelMap(map), model_(model) {
    model_.validate();
    updates_.assign(size(), 0);
}
void OccupancyMap::advanceRevision() {
    if (revision_ == std::numeric_limits<uint64_t>::max()) throw std::overflow_error("map revision exhausted");
    ++revision_;
}
State OccupancyMap::state(const Index& i) const {
    const float v = evidence(i);
    if (v >= model_.occupied_threshold) return State::Occupied;
    if (v <= model_.free_threshold) return State::Free;
    return State::Unknown;
}
MapCounts OccupancyMap::counts() const {
    MapCounts c;
    for (float v : cells_) {
        c.finite = c.finite && std::isfinite(v) && v >= model_.min_log_odds && v <= model_.max_log_odds;
        if (v >= model_.occupied_threshold)
            ++c.occupied;
        else if (v <= model_.free_threshold)
            ++c.free;
        else
            ++c.unknown;
    }
    return c;
}
IntegrationStats OccupancyMap::integrate(const PointCloud& cloud, const SensorOrigin& origin) {
    const auto begin = Clock::now();
    IntegrationStats s;
    s.input_points = cloud.points.size();
    auto reject = [&](const std::string& why) {
        s.error = why;
        ++rejected_frames_;
        s.rejected_frames = rejected_frames_;
        s.accepted_frames = accepted_frames_;
        s.counts = counts();
        s.total_ms = std::chrono::duration<double, std::milli>(Clock::now() - begin).count();
        return s;
    };
    if (!cloud.input_valid || cloud.frame != Frame::GazeboWorldEnu || !origin.input_valid || !origin.world.valid()) return reject("invalid world cloud/origin");
    if (cloud.timestamp == Clock::time_point{} || cloud.source_sequence == 0 || cloud.timestamp != origin.timestamp || cloud.source_sequence != origin.source_sequence || cloud.simulation_time_ns != origin.simulation_time_ns || (cloud.simulation_time_ns && *cloud.simulation_time_ns < 0))
        return reject("invalid/mismatched source metadata");
    if (cloud.source_sequence <= last_sequence_ || (accepted_frames_ && cloud.timestamp < last_timestamp_) || (cloud.simulation_time_ns && last_simulation_ns_ && *cloud.simulation_time_ns <= *last_simulation_ns_)) return reject("repeated/regressed observation");
    std::fill(updates_.begin(), updates_.end(), 0);
    const auto rays_begin = Clock::now();
    for (const auto& p : cloud.points) {
        WorldPoint end{Eigen::Vector3d{p.x, p.y, p.z}};
        if (!end.valid()) {
            ++s.rejected_rays;
            continue;
        }
        ++s.valid_points;
        auto ray = traverse(*this, origin.world, end);
        if (!ray.valid) {
            ++s.rejected_rays;
            continue;
        }
        if (ray.voxels.empty()) {
            ++s.no_intersection_rays;
            continue;
        }
        ++s.rays;
        for (const auto& i : ray.voxels) {
            const auto off = offset(i);
            if (ray.hit && i == *ray.hit)
                updates_[off] = 2;
            else if (updates_[off] == 0)
                updates_[off] = 1;
        }
    }
    s.raycast_ms = std::chrono::duration<double, std::milli>(Clock::now() - rays_begin).count();
    const auto update_begin = Clock::now();
    bool changed = false;
    for (std::size_t off = 0; off < size(); ++off) {
        if (updates_[off] == 0) continue;
        const bool hit = updates_[off] == 2;
        const float updated = std::clamp(cells_[off] + (hit ? model_.hit_log_odds : model_.miss_log_odds), model_.min_log_odds, model_.max_log_odds);
        if (updated != cells_[off] && !changed) {
            advanceRevision();
            changed = true;
        }
        cells_[off] = updated;
        if (hit)
            ++s.hit_voxels;
        else
            ++s.miss_voxels;
    }
    s.update_ms = std::chrono::duration<double, std::milli>(Clock::now() - update_begin).count();
    ++accepted_frames_;
    last_sequence_ = cloud.source_sequence;
    last_timestamp_ = cloud.timestamp;
    last_simulation_ns_ = cloud.simulation_time_ns;
    s.accepted = true;
    s.accepted_frames = accepted_frames_;
    s.rejected_frames = rejected_frames_;
    s.counts = counts();
    s.total_ms = std::chrono::duration<double, std::milli>(Clock::now() - begin).count();
    return s;
}
}  // namespace rm_drone::mapping
