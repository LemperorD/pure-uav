#include "rm_drone/collision/collision_checker.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
namespace rm_drone::collision {
bool CollisionPolicy::valid() const {
  return unknown == UnknownPolicy::Block || unknown == UnknownPolicy::Allow;
}
bool CollisionConfig::valid() const {
  return std::isfinite(vehicle_radius_m) && vehicle_radius_m >= 0 &&
         std::isfinite(safety_margin_m) && safety_margin_m >= 0 &&
         std::isfinite(effectiveRadius()) && numerical_guard_ulps >= 1 &&
         numerical_guard_ulps <= 128;
}
const char *toString(CollisionCause c) {
  switch (c) {
  case CollisionCause::None:
    return "None";
  case CollisionCause::Occupied:
    return "Occupied";
  case CollisionCause::Unknown:
    return "Unknown";
  case CollisionCause::OutsideMap:
    return "OutsideMap";
  case CollisionCause::InvalidInput:
    return "InvalidInput";
  }
  return "InvalidInput";
}
CollisionChecker::CollisionChecker(const mapping::OccupancyMap &m,
                                   CollisionConfig c)
    : map_(m), config_(c) {
  if (!c.valid())
    throw std::invalid_argument("invalid collision configuration");
}
MapState CollisionChecker::queryPoint(const WorldPoint &p) const {
  if (!p.valid())
    return MapState::Invalid;
  if ((p.position_m.array() < map_.lower().array()).any() ||
      (p.position_m.array() >= map_.upper().array()).any())
    return MapState::OutsideMap;
  const auto i = map_.worldToIndex(p);
  if (!i)
    return MapState::Invalid;
  const auto v = map_.evidence(*i);
  if (!std::isfinite(v))
    return MapState::Invalid;
  switch (map_.state(*i)) {
  case mapping::State::Free:
    return MapState::Free;
  case mapping::State::Occupied:
    return MapState::Occupied;
  case mapping::State::Unknown:
    return MapState::Unknown;
  }
  return MapState::Invalid;
}
CollisionResult CollisionChecker::checkPoint(const WorldPoint &p,
                                             CollisionPolicy policy) const {
  CollisionResult r;
  r.revision = revision();
  if (!policy.valid())
    return r;
  const auto state = queryPoint(p);
  if (state == MapState::Invalid)
    return r;
  if (state != MapState::OutsideMap) {
    r.candidate_voxels = 1;
    r.visited_voxels = 1;
  }
  if (state == MapState::Free ||
      (state == MapState::Unknown && policy.unknown == UnknownPolicy::Allow)) {
    r.safe = true;
    r.cause = CollisionCause::None;
    return r;
  }
  r.cause = state == MapState::OutsideMap
                ? CollisionCause::OutsideMap
                : (state == MapState::Occupied ? CollisionCause::Occupied
                                               : CollisionCause::Unknown);
  r.witness_voxel = map_.worldToIndex(p);
  r.witness_point = p.position_m;
  r.distance_m = 0;
  if (r.witness_voxel) {
    r.candidate_voxels = 1;
    r.visited_voxels = 1;
    r.unsafe_voxels_tested = 1;
  }
  return r;
}
namespace {
using LD = long double;
struct Distance {
  LD squared;
  LD t;
  Eigen::Vector3d box_point;
};
// Each coordinate distance is piecewise linear in t. Break at the six box
// planes; minimize the resulting convex quadratic on each interval exactly.
Distance segmentBox(const Eigen::Vector3d &a, const Eigen::Vector3d &b,
                    const Eigen::Vector3d &lo, const Eigen::Vector3d &hi) {
  std::array<LD, 8> knots{};
  std::size_t n = 2;
  knots[0] = 0;
  knots[1] = 1;
  std::array<LD, 3> d{};
  for (int j = 0; j < 3; ++j) {
    d[j] = LD(b[j]) - LD(a[j]);
    if (d[j] != 0)
      for (double plane : {lo[j], hi[j]}) {
        LD t = (LD(plane) - LD(a[j])) / d[j];
        if (t > 0 && t < 1)
          knots[n++] = t;
      }
  }
  std::sort(knots.begin(), knots.begin() + n);
  Distance best{std::numeric_limits<LD>::infinity(), 0,
                Eigen::Vector3d::Zero()};
  auto evaluate = [&](LD t) {
    LD sum = 0;
    Eigen::Vector3d q;
    for (int j = 0; j < 3; ++j) {
      const LD p = LD(a[j]) + t * d[j];
      const LD c = std::clamp(p, LD(lo[j]), LD(hi[j]));
      const LD e = p - c;
      sum += e * e;
      q[j] = double(c);
    }
    if (sum < best.squared)
      best = {sum, t, q};
  };
  evaluate(0);
  evaluate(1);
  for (std::size_t k = 1; k < n; ++k) {
    const LD l = knots[k - 1], h = knots[k], mid = (l + h) / 2;
    LD quadratic = 0, linear = 0;
    for (int j = 0; j < 3; ++j) {
      const LD p = LD(a[j]) + mid * d[j];
      LD bound;
      if (p < LD(lo[j]))
        bound = lo[j];
      else if (p > LD(hi[j]))
        bound = hi[j];
      else
        continue;
      quadratic += d[j] * d[j];
      linear += d[j] * (LD(a[j]) - bound);
    }
    evaluate(l);
    evaluate(h);
    if (quadratic > 0)
      evaluate(std::clamp(-linear / quadratic, l, h));
  }
  return best;
}
} // namespace
CollisionResult CollisionChecker::checkSphere(const WorldPoint &c,
                                              double radius,
                                              CollisionPolicy policy) const {
  if (radius == 0)
    return checkPoint(c, policy);
  return checkVolume(c, c, radius, policy);
}
CollisionResult CollisionChecker::checkVolume(const WorldPoint &a,
                                              const WorldPoint &b,
                                              double radius,
                                              CollisionPolicy policy) const {
  CollisionResult r;
  r.revision = revision();
  if (!a.valid() || !b.valid() || !policy.valid() || !std::isfinite(radius) ||
      radius < 0)
    return r;
  const auto lo = map_.lower(), hi = map_.upper();
  Eigen::Vector3d volume_lo, volume_hi;
  for (int j = 0; j < 3; ++j) {
    const LD l = LD(std::min(a.position_m[j], b.position_m[j])) - LD(radius);
    const LD h = LD(std::max(a.position_m[j], b.position_m[j])) + LD(radius);
    if (l < LD(lo[j]) || h >= LD(hi[j])) {
      r.cause = CollisionCause::OutsideMap;
      return r;
    }
    volume_lo[j] = double(l);
    volume_hi[j] = double(h);
  }
  const double scale =
      std::max({1.0, a.position_m.cwiseAbs().maxCoeff(),
                b.position_m.cwiseAbs().maxCoeff(), lo.cwiseAbs().maxCoeff(),
                hi.cwiseAbs().maxCoeff(), radius});
  r.geometry_guard_m = config_.numerical_guard_ulps *
                       std::numeric_limits<double>::epsilon() * scale;
  Eigen::Vector3d first, last;
  for (int j = 0; j < 3; ++j) {
    first[j] = std::max(lo[j], volume_lo[j] - r.geometry_guard_m);
    last[j] = std::min(
        std::nextafter(hi[j], -std::numeric_limits<double>::infinity()),
        volume_hi[j] + r.geometry_guard_m);
  }
  const auto start = map_.worldToIndex(WorldPoint{first}),
             end = map_.worldToIndex(WorldPoint{last});
  if (!start || !end)
    return r;
  r.candidate_voxels = 1;
  for (int j = 0; j < 3; ++j)
    r.candidate_voxels *= std::size_t((*end)[j] - (*start)[j] + 1);
  const LD inflated = LD(radius) + LD(r.geometry_guard_m);
  for (int z = (*start)[2]; z <= (*end)[2]; ++z)
    for (int y = (*start)[1]; y <= (*end)[1]; ++y)
      for (int x = (*start)[0]; x <= (*end)[0]; ++x) {
        const GridIndex index{x, y, z};
        ++r.visited_voxels;
        if (!std::isfinite(map_.evidence(index)))
          return r;
        const auto state = map_.state(index);
        if (state == mapping::State::Free ||
            (state == mapping::State::Unknown &&
             policy.unknown == UnknownPolicy::Allow))
          continue;
        ++r.unsafe_voxels_tested;
        Eigen::Vector3d box_lo, box_hi;
        for (int j = 0; j < 3; ++j) {
          const auto cell = map_.config().lower_cell[j] + index[j];
          box_lo[j] = double(cell) * map_.config().resolution_m;
          box_hi[j] = double(cell + 1) * map_.config().resolution_m;
        }
        const auto distance =
            segmentBox(a.position_m, b.position_m, box_lo, box_hi);
        if (distance.squared <= inflated * inflated) {
          r.cause = state == mapping::State::Occupied ? CollisionCause::Occupied
                                                      : CollisionCause::Unknown;
          r.witness_voxel = index;
          r.witness_point = distance.box_point;
          r.distance_m = double(std::sqrt(distance.squared));
          return r;
        }
      }
  r.safe = true;
  r.cause = CollisionCause::None;
  return r;
}
CollisionResult CollisionChecker::checkSegment(const WorldPoint &a,
                                               const WorldPoint &b,
                                               CollisionPolicy policy) const {
  return checkSweptSphere(a, b, 0, policy);
}
CollisionResult
CollisionChecker::checkSweptSphere(const WorldPoint &a, const WorldPoint &b,
                                   double radius,
                                   CollisionPolicy policy) const {
  if (!a.valid() || !b.valid() || !std::isfinite(radius) || radius < 0 ||
      !policy.valid()) {
    CollisionResult r;
    r.revision = revision();
    return r;
  }
  if ((a.position_m.array() == b.position_m.array()).all())
    return checkSphere(a, radius, policy);
  return checkVolume(a, b, radius, policy);
}
} // namespace rm_drone::collision
