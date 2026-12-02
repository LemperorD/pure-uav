#include "rm_drone/trajectory/trajectory_parameterizer.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
namespace rm_drone::trajectory {
namespace {
Eigen::Vector3d start(const GeometricSegment &s) {
  return std::visit([](const auto &v) { return v.start; }, s);
}
Eigen::Vector3d end(const GeometricSegment &s) {
  return std::visit([](const auto &v) { return v.end; }, s);
}
double segmentLength(const GeometricSegment &s) {
  if (auto a = std::get_if<CircularArc>(&s))
    return a->radius * a->sweep_angle;
  return (end(s) - start(s)).stableNorm();
}
ArcLengthPoint atSegment(const GeometricSegment &s, double distance) {
  if (auto a = std::get_if<CircularArc>(&s)) {
    const Eigen::Vector3d e = (a->start - a->center).normalized(),
                          f = a->plane_normal.cross(e);
    const double angle = distance / a->radius;
    const Eigen::Vector3d radial = std::cos(angle) * e + std::sin(angle) * f;
    Eigen::Vector3d position = a->center + a->radius * radial;
    if (distance <= 0)
      position = a->start;
    if (distance >= segmentLength(s))
      position = a->end;
    return {position, a->plane_normal.cross(radial), -radial / a->radius};
  }
  const double length = segmentLength(s);
  Eigen::Vector3d direction = Eigen::Vector3d::Zero();
  if (length > 0)
    direction = (end(s) - start(s)) / length;
  return {distance <= 0
              ? start(s)
              : (distance >= length ? end(s)
                                    : (start(s) + distance * direction).eval()),
          direction, Eigen::Vector3d::Zero()};
}
TrajectoryPoint spatialSample(const ExecutableTrajectory &tr, double time) {
  TrajectoryPoint p;
  p.t = std::clamp(time, 0.,
                   tr.blocks.empty()
                       ? tr.limits.sample_period
                       : tr.blocks.back().t0 + tr.blocks.back().duration);
  double s = 0, v = 0, a = 0;
  if (!tr.blocks.empty()) {
    const MotionBlock *b = &tr.blocks.back();
    for (const auto &block : tr.blocks)
      if (p.t < block.t0 + block.duration) {
        b = &block;
        break;
      }
    double t = std::clamp(p.t - b->t0, 0., b->duration);
    if (t <= 0) {
      s = b->s0;
    } else if (t >= b->duration) {
      s = b->s1;
    } else if (t < b->acceleration_time) {
      s = b->s0 + .5 * b->acceleration * t * t;
      v = b->acceleration * t;
      a = b->acceleration;
    } else if (t < b->acceleration_time + b->cruise_time) {
      s = b->s0 + .5 * b->peak_speed * b->acceleration_time +
          b->peak_speed * (t - b->acceleration_time);
      v = b->peak_speed;
    } else {
      const double remaining = b->duration - t;
      s = b->s1 - .5 * b->acceleration * remaining * remaining;
      v = b->acceleration * remaining;
      a = -b->acceleration;
    }
  }
  p.arc_length = std::clamp(s, 0., tr.path.length());
  auto q = tr.path.at(p.arc_length);
  p.position = q.position;
  p.velocity = q.tangent * v;
  p.acceleration = q.tangent * a + q.curvature_vector * v * v;
  return p;
}
bool finite(const TrajectoryPoint &p) {
  return std::isfinite(p.t) && std::isfinite(p.arc_length) &&
         p.position.allFinite() && p.velocity.allFinite() &&
         p.acceleration.allFinite() && std::isfinite(p.yaw) &&
         std::isfinite(p.yaw_rate);
}
} // namespace
bool MotionLimits::valid() const {
  return std::isfinite(max_velocity) && max_velocity > 0 &&
         std::isfinite(max_acceleration) && max_acceleration > 0 &&
         std::isfinite(max_lateral_acceleration) &&
         max_lateral_acceleration > 0 && std::isfinite(max_yaw_rate) &&
         max_yaw_rate > 0 && std::isfinite(sample_period) &&
         sample_period >= .001 && sample_period <= .1;
}
ArcLengthPath::ArcLengthPath(std::vector<GeometricSegment> segments)
    : segments_(std::move(segments)) {
  if (segments_.empty())
    throw std::invalid_argument("empty geometric path");
  Eigen::Vector3d cursor = start(segments_.front());
  for (const auto &s : segments_) {
    if (!start(s).allFinite() || !end(s).allFinite() || start(s) != cursor)
      throw std::invalid_argument("invalid/discontinuous geometry");
    if (auto a = std::get_if<CircularArc>(&s)) {
      if (!a->center.allFinite() || !a->plane_normal.allFinite() ||
          !std::isfinite(a->radius) || a->radius <= 0 ||
          !std::isfinite(a->sweep_angle) || a->sweep_angle <= 0 ||
          a->sweep_angle >= std::acos(-1.) ||
          std::abs(a->plane_normal.norm() - 1) > 1e-9)
        throw std::invalid_argument("invalid arc");
      const Eigen::Vector3d radial = a->start - a->center;
      if (std::abs(radial.norm() - a->radius) > 1e-9 ||
          std::abs(radial.dot(a->plane_normal)) > 1e-9 ||
          (atSegment(s, segmentLength(s) - 1e-12).position - a->end).norm() >
              1e-8)
        throw std::invalid_argument("inconsistent arc");
    }
    const double l = segmentLength(s);
    if (!std::isfinite(l) || !std::isfinite(cumulative_.back() + l))
      throw std::invalid_argument("invalid length");
    cumulative_.push_back(cumulative_.back() + l);
    cursor = end(s);
  }
}
ArcLengthPoint ArcLengthPath::at(double s) const {
  if (!std::isfinite(s))
    throw std::invalid_argument("invalid arclength");
  s = std::clamp(s, 0., length());
  auto it = std::upper_bound(cumulative_.begin(), cumulative_.end(), s);
  std::size_t index =
      std::min(segments_.size() - 1, std::size_t(it - cumulative_.begin() - 1));
  auto q = atSegment(segments_[index], s - cumulative_[index]);
  if (s == 0)
    q.position = start(segments_.front());
  if (s == length())
    q.position = end(segments_.back());
  return q;
}
TrajectoryParameterizer::TrajectoryParameterizer(MotionLimits limits)
    : limits_(limits) {
  if (!limits.valid())
    throw std::invalid_argument("invalid motion limits");
}
ExecutableTrajectory
TrajectoryParameterizer::generate(const SmoothResult &smooth,
                                  double initial_yaw) const {
  if (smooth.status != SmoothStatus::Success ||
      smooth.revision_start != smooth.revision_end ||
      !std::isfinite(initial_yaw))
    throw std::invalid_argument("noncommitted smoothing input");
  ExecutableTrajectory tr{
      ArcLengthPath(smooth.segments), limits_, smooth.revision_end,
      smooth.configured_arc_sagitta,  {},      {}};
  const auto &segments = tr.path.segments();
  const auto &cumulative = tr.path.cumulative();
  std::vector<std::size_t> breaks{0};
  for (std::size_t k = 1; k < segments.size(); ++k) {
    auto incoming =
             atSegment(segments[k - 1], segmentLength(segments[k - 1])).tangent,
         outgoing = atSegment(segments[k], 0).tangent;
    if (incoming.norm() == 0 || outgoing.norm() == 0 ||
        (incoming - outgoing).norm() > 1e-7)
      breaks.push_back(k);
  }
  breaks.push_back(segments.size());
  double time = 0;
  for (std::size_t b = 1; b < breaks.size(); ++b) {
    double vmax = limits_.max_velocity;
    bool curved = false;
    const double lateral = std::min(limits_.max_lateral_acceleration,
                                    limits_.max_acceleration / std::sqrt(2.));
    for (std::size_t k = breaks[b - 1]; k < breaks[b]; ++k)
      if (auto arc = std::get_if<CircularArc>(&segments[k])) {
        vmax = std::min(vmax, std::sqrt(lateral * arc->radius));
        curved = true;
      }
    const double acceleration = curved
                                    ? limits_.max_acceleration / std::sqrt(2.)
                                    : limits_.max_acceleration;
    const double s0 = cumulative[breaks[b - 1]], s1 = cumulative[breaks[b]],
                 length = s1 - s0;
    if (length <= 0)
      continue;
    const double peak = std::min(vmax, std::sqrt(acceleration * length)),
                 ta = peak / acceleration,
                 cruise = std::max(0., (length - peak * ta) / peak),
                 duration = 2 * ta + cruise;
    if (!std::isfinite(duration) || duration <= 0 || duration > 3600)
      throw std::invalid_argument("excessive trajectory duration");
    tr.blocks.push_back(
        {s0, s1, time, duration, acceleration, peak, ta, cruise});
    time += duration;
  }
  if (time > 3600)
    throw std::invalid_argument("excessive total duration");
  std::vector<double> times{0};
  const double duration = time > 0 ? time : limits_.sample_period;
  for (std::size_t i = 1; double(i) * limits_.sample_period < duration; ++i)
    times.push_back(double(i) * limits_.sample_period);
  for (const auto &b : tr.blocks)
    times.push_back(b.t0 + b.duration);
  times.push_back(duration);
  std::sort(times.begin(), times.end());
  times.erase(std::unique(times.begin(), times.end()), times.end());
  double yaw = initial_yaw, previous = 0;
  for (double t : times) {
    auto p = spatialSample(tr, t);
    p.t = t;
    double wanted = yaw;
    if (p.velocity.head<2>().norm() > 1e-5) {
      const double angle = std::atan2(p.velocity.y(), p.velocity.x());
      wanted = yaw + std::remainder(angle - yaw, 2 * std::acos(-1.));
    }
    const double dt = t - previous;
    const double delta = std::clamp(wanted - yaw, -limits_.max_yaw_rate * dt,
                                    limits_.max_yaw_rate * dt);
    yaw += delta;
    p.yaw = yaw;
    p.yaw_rate = dt > 0 ? delta / dt : 0;
    tr.points.push_back(p);
    previous = t;
  }
  // Exact rest endpoints; hard corners are exact zero-speed block boundaries.
  tr.points.front().position = tr.path.positionAt(0);
  tr.points.back().position = tr.path.positionAt(tr.path.length());
  tr.points.front().velocity.setZero();
  tr.points.back().velocity.setZero();
  tr.points.back().acceleration.setZero();
  return tr;
}
TrajectoryPoint sampleTrajectory(const ExecutableTrajectory &tr, double t) {
  if (tr.points.size() < 2 || !std::isfinite(t))
    throw std::invalid_argument("invalid trajectory/time");
  t = std::clamp(t, 0., tr.duration());
  auto p = spatialSample(tr, t);
  p.t = t;
  auto it =
      std::upper_bound(tr.points.begin(), tr.points.end(), t,
                       [](double v, const auto &point) { return v < point.t; });
  if (it == tr.points.begin()) {
    p.yaw = it->yaw;
    p.yaw_rate = it->yaw_rate;
  } else if (it == tr.points.end()) {
    p.yaw = tr.points.back().yaw;
    p.yaw_rate = 0;
  } else {
    auto &a = *(it - 1);
    auto &b = *it;
    const double rate = (b.yaw - a.yaw) / (b.t - a.t);
    p.yaw = a.yaw + rate * (t - a.t);
    p.yaw_rate = rate;
  }
  return p;
}
TrajectoryValidation validateTrajectory(const mapping::OccupancyMap &map,
                                        const ExecutableTrajectory &tr,
                                        collision::CollisionConfig cc) {
  TrajectoryValidation r;
  r.revision_start = map.revision();
  auto fail = [&](const std::string &message) {
    r.error = message;
    r.revision_end = map.revision();
    return r;
  };
  if (tr.revision != r.revision_start || tr.points.size() < 2)
    return fail("stale/empty trajectory");
  collision::CollisionChecker checker(map, cc);
  double previous = -1;
  Eigen::Vector3d last;
  for (const auto &p : tr.points) {
    if (!finite(p) || p.t <= previous)
      return fail("nonfinite or nonincreasing time");
    if (p.velocity.norm() > tr.limits.max_velocity + 1e-9 ||
        p.acceleration.norm() > tr.limits.max_acceleration + 1e-8 ||
        std::abs(p.yaw_rate) > tr.limits.max_yaw_rate + 1e-9)
      return fail("motion limit");
    ++r.spheres;
    if (!checker.checkVehicleSphere({p.position}).safe)
      return fail("unsafe sphere");
    if (previous >= 0) {
      ++r.sweeps;
      if (!checker.checkVehicleSweep({last}, {p.position}).safe)
        return fail("unsafe sweep");
    }
    previous = p.t;
    last = p.position;
  }
  if (tr.points.front().position != tr.path.positionAt(0) ||
      tr.points.back().position != tr.path.positionAt(tr.path.length()) ||
      tr.points.front().velocity.norm() != 0 ||
      tr.points.back().velocity.norm() != 0)
    return fail("endpoint invariant");
  r.revision_end = map.revision();
  r.safe = r.revision_start == r.revision_end;
  return r;
}

TrajectoryValidation validateRemainingTrajectory(
    const mapping::OccupancyMap &map, const ExecutableTrajectory &tr,
    double time, const Eigen::Vector3d &actual, collision::CollisionConfig cc) {
  TrajectoryValidation r;
  r.revision_start = map.revision();
  auto finish = [&](bool safe, const std::string &error) {
    r.revision_end = map.revision();
    r.safe = safe && r.revision_start == r.revision_end;
    r.error = error;
    return r;
  };
  if (!actual.allFinite() || !std::isfinite(time) ||
      !std::isfinite(tr.max_arc_sagitta) || tr.max_arc_sagitta < 0)
    return finish(false, "invalid remainder input");
  collision::CollisionChecker normal(map, cc);
  cc.safety_margin_m += tr.max_arc_sagitta;
  collision::CollisionChecker curved(map, cc);
  ++r.spheres;
  if (!normal.checkVehicleSphere({actual}).safe)
    return finish(false, "unsafe current sphere");
  auto sampled = sampleTrajectory(tr, time);
  ++r.sweeps;
  if (!normal.checkVehicleSweep({actual}, {sampled.position}).safe)
    return finish(false, "unsafe current connector");
  Eigen::Vector3d last = sampled.position;
  double last_s = sampled.arc_length;
  for (const auto &p : tr.points) {
    if (p.t <= time)
      continue;
    ++r.spheres;
    if (!normal.checkVehicleSphere({p.position}).safe)
      return finish(false, "unsafe remaining sphere");
    bool line = false;
    const auto &segments = tr.path.segments();
    const auto &cumulative = tr.path.cumulative();
    for (std::size_t i = 0; i < segments.size(); ++i)
      if (std::holds_alternative<LineSegment>(segments[i]) &&
          last_s >= cumulative[i] && p.arc_length <= cumulative[i + 1]) {
        line = true;
        break;
      }
    ++r.sweeps;
    auto q = line ? normal.checkVehicleSweep({last}, {p.position})
                  : curved.checkVehicleSweep({last}, {p.position});
    if (!q.safe)
      return finish(false, line ? "unsafe remaining line"
                                : "unsafe remaining arc capsule");
    last = p.position;
    last_s = p.arc_length;
  }
  return finish(true, "");
}
} // namespace rm_drone::trajectory
