#pragma once
#include <array>
#include <optional>
#include <string>

#include "rm_drone/core/types.hpp"
namespace rm_drone::mapping {
using Index = std::array<int, 3>;
using Lattice = std::array<int64_t, 3>;
struct MapConfig {
    double resolution_m{0.10};
    Index dimensions{120, 120, 60};
    Lattice lower_cell{-60, -60, -30};  // World lattice anchored at (0,0,0).
    std::size_t max_voxels{100000000};
};
struct WorldPoint {
    Eigen::Vector3d position_m{Eigen::Vector3d::Zero()};
    Frame frame{Frame::GazeboWorldEnu};
    bool valid() const {
        return frame == Frame::GazeboWorldEnu && position_m.allFinite();
    }
};
enum class State { Unknown, Free, Occupied };
class VoxelMap {
  public:
    static constexpr int64_t kMaxAbsoluteLatticeCell = 1000000000000;
    explicit VoxelMap(MapConfig config = {});
    const MapConfig& config() const {
        return config_;
    }
    std::optional<Lattice> worldToLattice(const WorldPoint& p) const;
    std::optional<Index> worldToIndex(const WorldPoint& p) const;
    WorldPoint indexToCenter(const Index& i) const;
    bool contains(const Index& i) const;
    std::size_t offset(const Index& i) const;  // Checked, X fastest.
    std::size_t size() const {
        return cells_.size();
    }
    std::size_t memoryBytes() const {
        return cells_.capacity() * sizeof(float);
    }
    Eigen::Vector3d lower() const;
    Eigen::Vector3d upper() const;
    float evidence(const Index& i) const {
        return cells_.at(offset(i));
    }

  protected:
    MapConfig config_;
    std::vector<float> cells_;  // Bounded log odds, prior=0 (UNKNOWN).
};
}  // namespace rm_drone::mapping
