// Copyright 2026 Unmanned Systems Lab
// SPDX-License-Identifier: Apache-2.0
#ifndef AUTOWARE__PATH_OPTIMIZER__UTILS__REJOIN_GUARD_HPP_
#define AUTOWARE__PATH_OPTIMIZER__UTILS__REJOIN_GUARD_HPP_

#include "autoware/path_optimizer/common_structs.hpp"
#include "autoware/path_optimizer/utils/lateral_tolerance.hpp"

#include <autoware_utils/geometry/geometry.hpp>

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace autoware::path_optimizer::rejoin
{
using Points = std::vector<TrajectoryPoint>;
using Pose = geometry_msgs::msg::Pose;
using Area = geometry_utils::LateralToleranceArea;
using Vehicle = autoware::vehicle_info_utils::VehicleInfo;
inline constexpr double native_alignment_m = 0.25;
inline constexpr double low_speed_rejoin_m = 0.50;
inline constexpr double prefix_jump_limit_m = 0.60;

inline double distance(const Pose & a, const Pose & b)
{
  return std::hypot(a.position.x - b.position.x, a.position.y - b.position.y);
}
inline double angle(double a)
{
  return std::atan2(std::sin(a), std::cos(a));
}
inline double heading(const Pose & p)
{
  return tf2::getYaw(p.orientation);
}

struct Limits
{
  double radius;        // conservative radius of a recovery manoeuvre, metres
  double max_angle;     // physical command envelope, radians
  double angle_rate;    // field command rate, radians/second
  double nominal_gain;  // small/mid angle calibrated tangent gain
};
struct Axis
{
  double pos, vel, acc;
};
// Quintic Hermite interpolation fixes position, tangent and curvature at both joins.
struct Polynomial
{
  double a, b, c, d, e, f;
  Polynomial(Axis start, Axis end) : a(start.pos), b(start.vel), c(start.acc * 0.5)
  {
    const double x = end.pos - a - b - c, v = end.vel - b - 2 * c, h = end.acc - 2 * c;
    d = 10 * x - 4 * v + h * 0.5;
    e = -15 * x + 7 * v - h;
    f = 6 * x - 3 * v + h * 0.5;
  }
  Axis at(double u) const
  {
    return {
      a + u * (b + u * (c + u * (d + u * (e + u * f)))),
      b + u * (2 * c + u * (3 * d + u * (4 * e + u * 5 * f))),
      2 * c + u * (6 * d + u * (12 * e + u * 20 * f))};
  }
};
struct Projection
{
  size_t segment{0};
  double fraction{0}, distance{std::numeric_limits<double>::infinity()}, yaw{0};
};
inline Projection project(const Points & points, const Pose & pose)
{
  Projection best;
  for (size_t i = 1; i < points.size(); ++i) {
    const auto & a = points[i - 1].pose.position;
    const auto & b = points[i].pose.position;
    const double dx = b.x - a.x, dy = b.y - a.y, norm = dx * dx + dy * dy;
    if (!(norm > 1e-9)) continue;
    const double yaw = std::atan2(dy, dx);
    if (std::abs(angle(yaw - heading(pose))) > 1.2) continue;
    const double u =
      std::clamp(((pose.position.x - a.x) * dx + (pose.position.y - a.y) * dy) / norm, 0.0, 1.0);
    const double d = std::hypot(pose.position.x - a.x - u * dx, pose.position.y - a.y - u * dy);
    if (d < best.distance) best = {i - 1, u, d, yaw};
  }
  return best;
}
inline double curvature(const Pose & a, const Pose & b, const Pose & c)
{
  const double dx = b.position.x - a.position.x, dy = b.position.y - a.position.y;
  const double ex = c.position.x - b.position.x, ey = c.position.y - b.position.y;
  const double den = std::hypot(dx, dy) * std::hypot(ex, ey) * std::hypot(dx + ex, dy + ey);
  return den > 1e-7 ? 2 * (dx * ey - dy * ex) / den : std::numeric_limits<double>::infinity();
}
inline double curvatureAt(const Points & points, size_t i)
{
  return curvature(points[i - 1].pose, points[i].pose, points[i + 1].pose);
}
inline std::vector<double> stations(const Points & points)
{
  std::vector<double> s(points.size());
  for (size_t i = 1; i < points.size(); ++i)
    s[i] = s[i - 1] + distance(points[i - 1].pose, points[i].pose);
  return s;
}
inline size_t lowerIndex(const std::vector<double> & s, double station)
{
  return std::min<size_t>(std::lower_bound(s.begin(), s.end(), station) - s.begin(), s.size() - 1);
}

// The caller supplies a finite station on the polyline. upper_bound skips coincident knots.
inline geometry_msgs::msg::Point pointAtStation(
  const Points & points, const std::vector<double> & s, double at)
{
  auto end = std::upper_bound(s.begin(), s.end(), at);
  if (end == s.begin()) return points.front().pose.position;
  if (end == s.end()) return points.back().pose.position;
  const size_t j = static_cast<size_t>(end - s.begin());
  const double u = (at - s[j - 1]) / (s[j] - s[j - 1]);
  auto point = points[j - 1].pose.position;
  const auto & next = points[j].pose.position;
  point.x += u * (next.x - point.x);
  point.y += u * (next.y - point.y);
  point.z += u * (next.z - point.z);
  return point;
}
inline double steer(double k, const Limits & l)
{
  // At the measured low-speed envelope 1/radius corresponds to the physical command limit.
  return std::atan(k * l.radius * std::tan(l.max_angle));
}
inline bool sharpNearEgo(
  const Points & p, const std::vector<double> & s, size_t i, double s0, double nominal_k)
{
  // Smooth over one metre on each side; do not treat a duplicate sampled stop as a turn.
  for (; i + 1 < p.size() && s[i] <= s0 + 3.0; ++i) {
    if (s[i] - s.front() < 1 || s.back() - s[i] < 1) continue;
    const size_t a = lowerIndex(s, s[i] - 1), b = lowerIndex(s, s[i] + 1);
    if (a < i && i < b && std::abs(curvature(p[a].pose, p[i].pose, p[b].pose)) > nominal_k)
      return true;
  }
  return false;
}

struct Connector
{
  Points points;
  double endpoint_curvature{0.0};
  double checked_speed{0.0};
  bool anticipatory{false};
  bool reshaped{false};
  double initial_curvature{0.0};
  Pose anchor{};
  bool retained_turn{false};
  bool extra_rejoin{false};
};

inline double joinTangent(const Points & src, size_t end, double k)
{
  const auto & a = src[end].pose.position;
  const auto & b = src[end + 1].pose.position;
  const double chord = std::hypot(b.x - a.x, b.y - a.y);
  // On an arc the chord faces half the segment's yaw change past the start tangent.
  return std::atan2(b.y - a.y, b.x - a.x) - std::asin(std::clamp(0.5 * k * chord, -1., 1.));
}

inline bool buildConnector(
  const Pose & start, const Points & src, size_t end_index, double length, double initial_k,
  double speed, const Limits & limits, const Area & area, const Vehicle & vehicle, Connector & out,
  double start_scale = 1., double end_scale = 1., bool fit_chord = false, const Pose * ego = nullptr, double max_offset = .25)
{
  const auto & goal = src[end_index].pose;
  double k = curvatureAt(src, end_index);
  if (!(std::abs(k) <= 1. / limits.radius)) return false;
  if (fit_chord) {
    // Match the first untouched native actuator field with a feasible rate ramp. The
    // actual three-point curvature after the join is independently checked below.
    const auto & next = src[end_index + 1];
    const double speed_bound = std::max(speed, std::abs(double(next.longitudinal_velocity_mps)));
    const double step = .995 * limits.angle_rate * distance(goal, next.pose) / speed_bound;
    const double end_steer = std::clamp(steer(k, limits), next.front_wheel_angle_rad - step,
                                        next.front_wheel_angle_rad + step);
    k = std::tan(end_steer) / (limits.radius * std::tan(limits.max_angle));
  }
  const double a = heading(start), b = fit_chord ? joinTangent(src, end_index, k) : heading(goal);
  if (std::abs(angle(b - a)) > 1.57) return false;
  if (fit_chord) {
    const auto & next = src[end_index + 1];
    const double ds = distance(goal, next.pose);
    const double v = std::max(speed, std::abs(double(next.longitudinal_velocity_mps)));
    if (!(ds > 1e-4 && std::abs(angle(heading(next.pose) - b)) <= ds / limits.radius &&
        std::abs(next.front_wheel_angle_rad - steer(k, limits)) * v <= ds * limits.angle_rate))
      return false;
  }
  if (!(std::abs(k) <= 1 / limits.radius) || !(std::abs(initial_k) <= 1 / limits.radius))
    return false;
  const double ca = std::cos(a), sa = std::sin(a), cb = std::cos(b), sb = std::sin(b),
               l0 = start_scale * length, l1 = end_scale * length;
  Polynomial px(
    {start.position.x, l0 * ca, -l0 * l0 * sa * initial_k},
    {goal.position.x, l1 * cb, -l1 * l1 * sb * k});
  Polynomial py(
    {start.position.y, l0 * sa, l0 * l0 * ca * initial_k},
    {goal.position.y, l1 * sb, l1 * l1 * cb * k});
  if (ego) {
    // Cheap rejection only. Accepted curves still go through all discrete checks and the full footprint.
    double u = std::clamp(distance(start, *ego) / l0, 0., 1.);
    for (int i = 0; i < 4; ++i) {
      const auto x = px.at(u), y = py.at(u);
      const double ex = x.pos - ego->position.x, ey = y.pos - ego->position.y;
      const double h = x.vel * x.vel + y.vel * y.vel + ex * x.acc + ey * y.acc;
      if (!(h > 0)) return false;
      u = std::clamp(u - (ex * x.vel + ey * y.vel) / h, 0., 1.);
    }
    const auto x = px.at(u), y = py.at(u);
    if (std::hypot(x.pos - ego->position.x, y.pos - ego->position.y) > max_offset + .015 ||
        std::abs(angle(std::atan2(y.vel, x.vel) - heading(*ego))) > .125) return false;
    for (int i=1; i<12; ++i) {
      const auto a=px.at(i/12.), b=py.at(i/12.);
      const double v2=a.vel*a.vel+b.vel*b.vel, cv=a.vel*b.acc-b.vel*a.acc;
      if (!(v2 > .25*length*length && v2 < 2.25*length*length &&
            cv*cv*limits.radius*limits.radius <= v2*v2*v2)) return false;
    }
  }
  const int count = static_cast<int>(std::ceil(length / 0.20));
  Points trial;
  trial.reserve(count + 1);
  double last_steer = steer(initial_k, limits);
  for (int j = 0; j <= count; ++j) {
    const double u = static_cast<double>(j) / count;
    const auto x = px.at(u), y = py.at(u);
    const double v = std::hypot(x.vel, y.vel);
    if (!(v > 0.50 * length) || !(v < 1.5 * length)) return false;
    const double yaw = std::atan2(y.vel, x.vel);
    const double curvature = (x.vel * y.acc - y.vel * x.acc) / (v * v * v);
    const double command = steer(curvature, limits);
    if (!(std::abs(command) <= limits.max_angle + 1e-6)) return false;
    auto point = src[end_index];
    point.pose.position.x = x.pos;
    point.pose.position.y = y.pos;
    point.pose.position.z = start.position.z + u * (goal.position.z - start.position.z);
    point.pose.orientation = autoware_utils::create_quaternion_from_yaw(yaw);
    if (!trial.empty()) {
      const double ds = distance(point.pose, trial.back().pose);
      if (!(ds > 1e-4) || std::abs(command - last_steer) * speed > limits.angle_rate * ds)
        return false;
    }
    point.heading_rate_rps = static_cast<float>(curvature * point.longitudinal_velocity_mps);
    point.front_wheel_angle_rad = static_cast<float>(command);
    trial.push_back(point);
    last_steer = command;
  }
  // Check the actual discretized join as seen by the downstream tracker as well.
  // The stored orientation of a native knot need not equal its outgoing XY chord.
  const size_t n = trial.size();
  const double ks = curvature(trial[n - 2].pose, trial.back().pose, src[end_index + 1].pose);
  const double after = curvatureAt(src, end_index + 1);
  const double ds = distance(trial.back().pose, src[end_index + 1].pose);
  if (
    !(std::abs(ks) <= 1 / limits.radius && std::abs(after) <= 1 / limits.radius) ||
    !(std::abs(steer(ks, limits) - last_steer) * speed <= 0.2 * limits.angle_rate) ||
    !(std::abs(steer(ks, limits) - steer(after, limits)) * speed <= ds * limits.angle_rate))
    return false;
  if (!ego && !std::all_of(
        trial.begin(), trial.end(), [&](const auto & pt) { return area.covers(pt.pose, vehicle); }))
    return false;
  out = {std::move(trial), k, speed, false, fit_chord, initial_k, goal};
  return true;
}

enum class Result { original, connected, hold };

// Approach a reachable steering angle at a bounded rate in arc length. This
// lets the vehicle start turning promptly instead of distributing a sharp turn
// across a single long Hermite polynomial.
inline Points turningPrefix(const Pose & start, double initial_k, double target_k, double length,
  double speed, const Limits & lim, const Area & area, const Vehicle & vehicle, const TrajectoryPoint & seed)
{
  Points points;
  const int n = static_cast<int>(std::ceil(length / .15));
  const double ds = length / n, target = steer(target_k, lim);
  double command = steer(initial_k, lim), yaw = heading(start);
  auto point = seed;
  point.pose = start;
  point.front_wheel_angle_rad = static_cast<float>(command);
  for (int i = 0; i <= n; ++i) {
    if (!area.covers(point.pose, vehicle)) return {};
    points.push_back(point);
    if (i == n) break;
    const double step = .8 * lim.angle_rate * ds / speed;
    const double next = command + std::clamp(target - command, -step, step);
    const double k = (std::tan(command) + std::tan(next)) / (2 * lim.radius * std::tan(lim.max_angle));
    const double half = .5 * k * ds;
    const double chord = std::abs(half) > 1e-8 ? ds * std::sin(half) / half : ds;
    point.pose.position.x += chord * std::cos(yaw + half);
    point.pose.position.y += chord * std::sin(yaw + half);
    yaw += 2 * half;
    point.pose.orientation = autoware_utils::create_quaternion_from_yaw(yaw);
    point.front_wheel_angle_rad = static_cast<float>(next);
    command = next;
  }
  return points;
}

// The same downstream curve may be sampled at different longitudinal phases.
// Keep the fixed endpoint only when its projection and the actual two joining
// chords independently meet the geometric, steering and footprint checks.
inline bool resampledJoin(const Connector & plan, const Points & src, const Projection & end,
                          const Limits & lim, const Area & area, const Vehicle & veh, size_t & j)
{
  if (!plan.retained_turn || plan.points.size() < 3 || end.distance > .02 ||
      std::abs(angle(heading(plan.points.back().pose)-end.yaw)) > .025) return false;
  const auto & last = plan.points.back().pose;
  j = end.segment;
  if (j+1 < src.size() && distance(last,src[j+1].pose) < .20) ++j;
  if (j+3 >= src.size()) return false;
  const auto & next=src[j+1].pose;
  const double ds=distance(last,next);
  if (!(ds >= .20 && ds <= .85)) return false;
  const double k0=curvatureAt(plan.points,plan.points.size()-2);
  const double k1=curvature(plan.points[plan.points.size()-2].pose,last,next);
  const double k2=curvature(last,next,src[j+2].pose);
  const double k3=curvatureAt(src,j+2);
  const double speed=plan.checked_speed, prev=distance(plan.points[plan.points.size()-2].pose,last);
  const double follow=distance(next,src[j+2].pose);
  if (!(std::max({std::abs(k1),std::abs(k2),std::abs(k3)}) <= 1/lim.radius &&
        std::abs(steer(k1,lim)-steer(k0,lim))*speed <= lim.angle_rate*prev &&
        std::abs(steer(k2,lim)-steer(k1,lim))*speed <= lim.angle_rate*ds &&
        std::abs(steer(k3,lim)-steer(k2,lim))*speed <= lim.angle_rate*follow)) return false;
  const double turn=angle(heading(next)-heading(last));
  if (std::abs(turn)>ds/lim.radius) return false;
  for (int i=0,n=static_cast<int>(std::ceil(ds/.12));i<=n;++i) {
    const double u=static_cast<double>(i)/n;
    auto pose=last;
    pose.position.x+=(next.position.x-last.position.x)*u;
    pose.position.y+=(next.position.y-last.position.y)*u;
    pose.orientation=autoware_utils::create_quaternion_from_yaw(heading(last)+u*turn);
    if (!area.covers(pose,veh)) return false;
  }
  return true;
}

// Validate the actual splice after resampling. Both the XY curve and the
// fields sent to downstream consumers must match the unmodified native suffix.
inline bool validOutputJoin(
  const Connector & connector, const Points & src, size_t last_replaced, const Limits & limits,
  const Area & area, const Vehicle & padded)
{
  const auto & points = connector.points;
  if (points.size() < 3 || last_replaced + 2 >= src.size()) return false;
  const auto & before = points[points.size() - 2].pose;
  const auto & end = points.back();
  const auto & next = src[last_replaced + 1];
  const auto & after = src[last_replaced + 2].pose;
  const double d0 = distance(before, end.pose);
  const double d1 = distance(end.pose, next.pose);
  if (!(d0 > 1e-4 && d1 > 1e-4 && d1 <= 0.85)) return false;
  const double speed = std::max(connector.checked_speed, std::abs(double(next.longitudinal_velocity_mps)));
  const double k0 = curvatureAt(points, points.size() - 2);
  const double k1 = curvature(before, end.pose, next.pose);
  const double k2 = curvature(end.pose, next.pose, after);
  const double turn = angle(heading(next.pose) - heading(end.pose));
  if (!(std::abs(k0) <= 1.0 / limits.radius && std::abs(k1) <= 1.0 / limits.radius &&
        std::abs(k2) <= 1.0 / limits.radius && std::abs(turn) <= d1 / limits.radius &&
        std::abs(steer(k1, limits) - steer(k0, limits)) * speed <= d0 * limits.angle_rate &&
        std::abs(steer(k2, limits) - steer(k1, limits)) * speed <= d1 * limits.angle_rate &&
        std::abs(next.front_wheel_angle_rad - end.front_wheel_angle_rad) * speed <= d1 * limits.angle_rate))
    return false;
  const int steps = static_cast<int>(std::ceil(d1 / 0.12));
  for (int i = 1; i <= steps; ++i) {
    const double t = double(i) / steps;
    auto pose = end.pose;
    pose.position.x += t * (next.pose.position.x - pose.position.x);
    pose.position.y += t * (next.pose.position.y - pose.position.y);
    pose.orientation = autoware_utils::create_quaternion_from_yaw(heading(end.pose) + t * turn);
    if (!area.covers(pose, padded)) return false;
  }
  return true;
}

class Guard
{
  Connector active_;
  Points previous_reference_;
  Points published_forward_;
  int64_t reference_stamp_{0};
  std::string reference_frame_;
  bool reference_changed_{false};

  static int64_t stamp(const PlannerData & p)
  {
    return int64_t{p.header.stamp.sec} * 1000000000 + p.header.stamp.nanosec;
  }

  struct MotionSample { Pose pose; double velocity, yaw_rate; int64_t time; };
  std::deque<MotionSample> motion_;
  std::optional<double> slow_curvature_;

  // Integrate yaw rate over measured forward travel at crawling speed. An INS
  // reporting small velocities at a fixed position cannot establish this history.
  std::optional<double> slowCurvature(
    const PlannerData & p, double yaw_rate, const Limits & limits) const
  {
    if (holding_ || !(p.ego_vel > 0. && p.ego_vel <= .20) || reference_frame_ != p.header.frame_id ||
        motion_.empty() || stamp(p) <= reference_stamp_ || stamp(p) - reference_stamp_ > 500000000)
      return std::nullopt;
    MotionSample next{p.ego_pose, p.ego_vel, yaw_rate, stamp(p)};
    double travel = 0., rotation = 0.;
    for (auto it = motion_.rbegin(); it != motion_.rend(); ++it) {
      const double dt = (next.time - it->time) * 1e-9;
      if (!(dt > 0 && dt <= .5 && it->velocity > 0.) || stamp(p) - it->time > 3000000000LL)
        break;
      travel += .5 * (it->velocity + next.velocity) * dt;
      rotation += .5 * (it->yaw_rate + next.yaw_rate) * dt;
      if (travel >= .12) {
        const double yaw = heading(it->pose);
        const double dx = p.ego_pose.position.x - it->pose.position.x;
        const double dy = p.ego_pose.position.y - it->pose.position.y;
        const double forward = dx * std::cos(yaw) + dy * std::sin(yaw);
        const double lateral = -dx * std::sin(yaw) + dy * std::cos(yaw);
        const double k = rotation / travel;
        if (forward >= .5 * travel && forward <= 1.5 * travel &&
            std::abs(lateral) <= .25 * travel &&
            std::abs(angle(heading(p.ego_pose) - yaw - rotation)) <= .035 &&
            std::abs(k) <= 1. / limits.radius) return k;
        break;
      }
      next = *it;
    }
    return std::nullopt;
  }

  void remember(const Points & points, const PlannerData & p, double yaw_rate)
  {
    const auto near = project(points, p.ego_pose);
    if (reference_frame_ != p.header.frame_id || stamp(p) <= reference_stamp_ ||
        stamp(p) - reference_stamp_ > 500000000 || p.ego_vel <= 0. ||
        points[near.segment].longitudinal_velocity_mps <= 1e-4) motion_.clear();
    if (p.ego_vel > 0. && points[near.segment].longitudinal_velocity_mps > 1e-4) {
      motion_.push_back({p.ego_pose, p.ego_vel, yaw_rate, stamp(p)});
      while (motion_.size() > 256 || stamp(p) - motion_.front().time > 3000000000LL)
        motion_.pop_front();
    }
    const size_t begin = near.segment > 2 ? near.segment - 2 : 0;
    const size_t end = std::min(points.size(), near.segment + 45);
    previous_reference_.assign(points.begin() + begin, points.begin() + end);
    // Nominal tracking uses a local sample window. The public output guard
    // needs the entire remaining horizon even when native knots are dense.
    published_forward_.assign(points.begin() + begin, points.end());
    reference_stamp_ = stamp(p);
    reference_frame_ = p.header.frame_id;
  }

  // Use the measured twist only to forecast tracking error. A connector still
  // starts at the measured pose/curvature and must pass buildConnector in full.
  bool approachingTrackingLimit(
    const Points & src, const PlannerData & p, double yaw_rate, const Limits & limits,
    const Vehicle & vehicle, double offset) const
  {
    const auto age = stamp(p) - reference_stamp_;
    if (holding_ || previous_reference_.size() < 3 || reference_frame_.empty() ||
        reference_frame_ != p.header.frame_id ||
        age <= 0 || age > 500000000 || p.ego_vel <= 0.20 || offset >= 0.50) return false;
    const double k = yaw_rate / p.ego_vel;
    if (!(std::abs(k) <= 1.0 / limits.radius)) return false;
    const double ds = std::min(3.0 * p.ego_vel, vehicle.wheel_base_m);
    const double half_angle = 0.5 * k * ds;
    const double chord = std::abs(half_angle) > 1e-6 ? ds * std::sin(half_angle) / half_angle : ds;
    const double yaw = heading(p.ego_pose);
    auto projected = p.ego_pose;
    projected.position.x += chord * std::cos(yaw + half_angle);
    projected.position.y += chord * std::sin(yaw + half_angle);
    projected.orientation = autoware_utils::create_quaternion_from_yaw(yaw + 2 * half_angle);
    const auto look = project(src, projected);
    // Begin searching as the projected pose leaves the existing alignment
    // band. Waiting until the forecast reaches the hard 50 cm discontinuity
    // can leave too little room to change references continuously.
    return std::isfinite(look.distance) && look.distance > 0.25 && look.distance > offset + 0.05;
  }

  bool trackingPublishedReference(const PlannerData & p, double max_offset = .25) const
  {
    const auto age = stamp(p) - reference_stamp_;
    if (holding_ || (p.ego_vel <= 0.20 && !slow_curvature_) || age <= 0 || age > 500000000 ||
        previous_reference_.size() < 3 || reference_frame_.empty() ||
        p.header.frame_id != reference_frame_) return false;
    const auto old = project(previous_reference_, p.ego_pose);
    return old.distance <= max_offset && std::abs(angle(old.yaw - heading(p.ego_pose))) <= 0.105;
  }

  // Between two consecutive knots of either polyline the difference between
  // equal-arc positions is affine. Its maximum norm is attained at a knot.
  bool continuousWithTracked(const Points & candidate, const PlannerData & p, double length,
                             bool require_full_prefix = true, const Limits * follow_limits = nullptr) const
  {
    const auto & reference = require_full_prefix && !follow_limits ? previous_reference_ : published_forward_;
    if (candidate.size() < 2 || reference.size() < 2) return false;
    const auto old = project(reference, p.ego_pose);
    if (!std::isfinite(old.distance) || (require_full_prefix && old.distance > 0.50)) return false;
    const auto previous_s = stations(reference);
    const auto candidate_s = stations(candidate);
    const auto at = project(candidate, p.ego_pose);
    if (!std::isfinite(at.distance)) return false;
    const double current = candidate_s[at.segment] + at.fraction * (candidate_s[at.segment+1] - candidate_s[at.segment]);
    const double start = previous_s[old.segment] +
      old.fraction * (previous_s[old.segment + 1] - previous_s[old.segment]);
    const double available = std::min(previous_s.back() - start, candidate_s.back() - current);
    if (require_full_prefix && available < length) return false;
    const double span = std::min(length, available);
    const auto within = [&](double ds) {
      const auto a = pointAtStation(reference, previous_s, start + ds);
      const auto b = pointAtStation(candidate, candidate_s, current + ds);
      const double shift = std::hypot(a.x - b.x, a.y - b.y);
      if (!follow_limits) return shift <= prefix_jump_limit_m + 1e-9;
      // Estimate the interpolation error of both sampled polylines using the
      // minimum permitted bend radius. Equal-arc comparison is invariant to
      // advancing the sampling origin on an otherwise identical reference.
      const auto segment = [](const auto & axis, double at) {
        const auto i = std::upper_bound(axis.begin(), axis.end(), at);
        return i == axis.begin() || i == axis.end() ? 0. : *i - *(i-1);
      };
      const double old_step = std::min(length, segment(previous_s, start + ds));
      const double new_step = std::min(length, segment(candidate_s, current + ds));
      const double radius = follow_limits->radius;
      const double sagitta = (old_step * old_step + new_step * new_step) / (8. * radius);
      if (shift > .005 + sagitta) return false;
      const auto chord = [&](const Points & pts, const std::vector<double> & axis, double origin,
                             double from, double to) {
        const auto x = pointAtStation(pts, axis, origin + from);
        const auto y = pointAtStation(pts, axis, origin + to);
        return std::atan2(y.y - x.y, y.x - x.x);
      };
      const double near = std::clamp(ds - .05, 0., std::max(0., span - .10));
      const double far = std::min(span, near + .10);
      if (far <= near) return false;
      const double dh = angle(chord(reference, previous_s, start, near, far) -
                              chord(candidate, candidate_s, current, near, far));
      if (std::abs(dh) > .01 + .5 * (old_step + new_step) / radius) return false;
      const double arm = .75;
      if (available < 2.*arm) return true;
      const double mid = std::clamp(ds, arm, available - arm);
      const auto arc_curvature = [&](const Points & pts, const auto & axis, double origin) {
        Pose x, y, z;
        x.position = pointAtStation(pts, axis, origin + mid - arm);
        y.position = pointAtStation(pts, axis, origin + mid);
        z.position = pointAtStation(pts, axis, origin + mid + arm);
        return curvature(x, y, z);
      };
      const double old_k = arc_curvature(reference, previous_s, start);
      const double new_k = arc_curvature(candidate, candidate_s, current);
      const double dt = (stamp(p) - reference_stamp_) * 1e-9;
      // Curvature error from linear interpolation scales with sagitta/arm^2.
      const double k_error = 4. * sagitta / (arm * arm);
      return std::isfinite(old_k) && std::isfinite(new_k) &&
        std::abs(steer(old_k, *follow_limits) - steer(new_k, *follow_limits)) <=
          follow_limits->angle_rate * dt + steer(k_error, *follow_limits);

    };
    const auto knots_pass = [&](const auto & s, double origin) {
      const auto first = std::upper_bound(s.begin(), s.end(), origin);
      const auto last = std::lower_bound(first, s.end(), origin + span);
      return std::all_of(first, last, [&](double knot) { return within(knot-origin); });
    };
    return within(0.0) && within(span) &&
           knots_pass(previous_s, start) && knots_pass(candidate_s, current);
  }

  double initialCurvature(const PlannerData & p, double yaw_rate) const
  {
    return std::abs(p.ego_vel) > .20 ? yaw_rate / p.ego_vel : slow_curvature_.value_or(0.);
  }

  // Recompute the entire curve against this cycle's source and corridor. A point index
  // is not a road landmark: resampling shifts it even when the route is unchanged.
  struct MeasuredSeed { Pose pose; double curvature; int64_t time; };
  std::vector<MeasuredSeed> measured_seeds_;
  bool shapeConnector(const Points & src, const std::vector<double> & s, double s0, size_t near,
    const PlannerData & p, double yaw_rate, const Limits & limits, const Area & area,
    const Vehicle & padded, double stop_s, size_t & end, bool reuse,
    const MeasuredSeed * seed = nullptr, double max_offset = .25)
  {
    const Pose origin = seed ? seed->pose : (reuse ? active_.points.front().pose : p.ego_pose);
    const double initial_k = seed ? seed->curvature : (reuse ? active_.initial_curvature : initialCurvature(p, yaw_rate));
    if (!(std::abs(initial_k) <= 1. / limits.radius)) return false;
    double first_s = s0 + 6., last_s = std::min(stop_s - .5, s0 + 26.);
    double origin_s = s0;
    if (seed) {
      const auto o = project(src, origin);
      if (!std::isfinite(o.distance)) return false;
      origin_s = s[o.segment] + o.fraction * (s[o.segment + 1] - s[o.segment]);
    }
    if (reuse) {
      const auto old_at = project(active_.points, p.ego_pose);
      const auto old_end = project(src, active_.anchor);
      if (!(old_at.distance <= .25 && std::abs(angle(old_at.yaw - heading(p.ego_pose))) <= .105 &&
            old_end.distance <= .50)) return false;
      const auto o = project(src, origin);
      if (!std::isfinite(o.distance)) return false;
      origin_s = s[o.segment] + o.fraction * (s[o.segment + 1] - s[o.segment]);
      const double goal_s = s[old_end.segment] + old_end.fraction * (s[old_end.segment + 1] - s[old_end.segment]);
      first_s = std::max(s0 + .5, goal_s - 3.5);
      last_s = std::min(last_s, goal_s + 3.5);
    }
    auto first = lowerIndex(s, first_s);
    for (size_t j = std::max(first, near + 2); j + 2 < src.size() && s[j] <= last_s; ++j) {
      const double span = s[j] - origin_s;
      if (span < 6. || span > 26. || !(s[j] < stop_s - .5)) continue;
      double speed = std::max(.25, std::abs(p.ego_vel));
      for (size_t m = near; m <= j; ++m)
        speed = std::max(speed, std::abs(double(src[m].longitudinal_velocity_mps)));
      for (const auto & scales : {std::pair<double,double>{.56,1.32}, {.64,1.32}, {.52,1.4}, {.7,1.2}, {.8,1.2}, {.6,1.25}, {1.,1.}}) {
        Connector candidate;
        if (!buildConnector(origin, src, j, span, initial_k, speed, limits, area,
                            padded, candidate, scales.first, scales.second, true, &p.ego_pose, max_offset)) continue;
        const auto proj = project(candidate.points, p.ego_pose);
        if (!(proj.distance <= max_offset && std::abs(angle(proj.yaw - heading(p.ego_pose))) <= .105)) continue;
        // Compare both references from the car's current projection, not the stored origin.
        if (!continuousWithTracked(candidate.points, p, padded.wheel_base_m)) continue;
        if (!validOutputJoin(candidate, src, j, limits, area, padded)) continue;
        if (!std::all_of(candidate.points.begin(), candidate.points.end(),
            [&](const auto & pt) { return area.covers(pt.pose, padded); })) continue;
        candidate.anticipatory = true;
        if (reuse) candidate.anchor = active_.anchor;
        end = j; active_ = std::move(candidate); return true;
      }
    }
    return false;
  }

  // Keep one wheelbase of the line already under control, only after validating
  // its footprint, geometry and speed against the live corridor and fresh stop.
  bool joinAfterTrackedPrefix(const Points & src, const std::vector<double> & s, double s0,
    size_t near, const PlannerData & p, const Limits & lim, const Vehicle & padded,
    const Area & area, double stop_s, size_t & end, double max_offset = native_alignment_m)
  {
    const auto & old = published_forward_;
    const auto at = project(old, p.ego_pose);
    if (!(at.distance <= max_offset && std::abs(angle(at.yaw-heading(p.ego_pose))) <= .105)) return false;
    const auto os = stations(old);
    const double origin = os[at.segment]+at.fraction*(os[at.segment+1]-os[at.segment]);
    const size_t anchor = lowerIndex(os, origin+padded.wheel_base_m);
    if (anchor < at.segment+2 || anchor+1 >= old.size() || os[anchor]-origin < padded.wheel_base_m ||
        !(s0+os[anchor]-origin+.5 < stop_s)) return false;
    size_t begin = at.segment ? at.segment-1 : 0;
    Connector prefix;
    prefix.points.assign(old.begin()+begin,old.begin()+anchor+1);
    const double k=curvatureAt(old,anchor);
    if (!(std::abs(k)<=1./lim.radius)) return false;
    const size_t last=lowerIndex(s,std::min(stop_s-.5,s0+26.));
    double speed=std::max(.25,std::abs(p.ego_vel));
    for (size_t i=near;i<=last;++i)
      speed=std::max(speed,std::abs(static_cast<double>(src[i].longitudinal_velocity_mps)));
    prefix.checked_speed=speed;
    // Geometry, actuator fields and interpolated full-body coverage through every
    // retained knot; the first and last physical joins are checked separately.
    for (size_t i=begin;i<anchor;++i) {
      const auto & a=old[i]; const auto & b=old[i+1];
      const double ds=os[i+1]-os[i], turn=angle(heading(b.pose)-heading(a.pose));
      if (!(ds>1.e-4 && ds<=.85 && std::abs(turn)<=ds/lim.radius &&
            a.longitudinal_velocity_mps>1.e-4 && b.longitudinal_velocity_mps>1.e-4 &&
            std::abs(b.front_wheel_angle_rad-a.front_wheel_angle_rad)*speed<=lim.angle_rate*ds))
        return false;
      if (i>begin) {
        const double prev=curvatureAt(old,i), next=curvatureAt(old,i+1);
        if (!(std::abs(prev)<=1./lim.radius && std::abs(next)<=1./lim.radius &&
              std::abs(steer(next,lim)-steer(prev,lim))*speed<=lim.angle_rate*ds)) return false;
      }
      const int steps=std::max(1,static_cast<int>(std::ceil(ds/.12)));
      for(int n=0;n<=steps;++n) {
        const double u=double(n)/steps;
        auto pose=a.pose;
        pose.position.x+=u*(b.pose.position.x-pose.position.x);
        pose.position.y+=u*(b.pose.position.y-pose.position.y);
        pose.orientation=autoware_utils::create_quaternion_from_yaw(heading(a.pose)+u*turn);
        if (!area.covers(pose,padded)) return false;
      }
    }
    const auto & start=old[anchor].pose;
    const auto target=project(src,start);
    if (!std::isfinite(target.distance) || target.distance>max_offset) return false;
    const double join_s=s[target.segment]+target.fraction*(s[target.segment+1]-s[target.segment]);
    for(size_t j=std::max(near+2,lowerIndex(s,join_s+6.));j<=last && j+2<src.size();++j) {
      if (!(s[j]<stop_s-.5)) break;
      Connector tail;
      if (!buildConnector(start,src,j,s[j]-join_s,k,speed,lim,area,padded,tail,1.,1.,true) ||
          !validOutputJoin(prefix,tail.points,0,lim,area,padded) ||
          !validOutputJoin(tail,src,j,lim,area,padded)) continue;
      tail.points.insert(tail.points.begin(),prefix.points.begin(),prefix.points.end()-1);
      if (!continuousWithTracked(tail.points,p,padded.wheel_base_m)) continue;
      tail.reshaped=false;
      tail.anticipatory=true;
      tail.retained_turn=true;
      active_=std::move(tail);
      end=j;
      return true;
    }
    return false;
  }

  bool changedNearEgo(
    const Points & source, const std::vector<double> & s, double s0, const PlannerData & p) const
  {
    if (
      previous_reference_.size() < 3 || stamp(p) <= reference_stamp_ ||
      stamp(p) - reference_stamp_ > 2000000000)
      return false;
    const auto old_s = stations(previous_reference_);
    for (double lookahead : {0.0, 1.0, 2.0}) {
      const size_t i = lowerIndex(s, s0 + lookahead);
      // Repeated terminal stop points have no outgoing direction, like a single last point.
      if (i + 1 >= source.size() || s.back() - s[i] <= 1e-6) break;
      const auto & a = source[i].pose;
      const auto old = project(previous_reference_, a);
      if (!(old.distance <= 0.15)) return true;
      const size_t j = old.segment;
      const double old_at = old_s[j] + old.fraction * (old_s[j + 1] - old_s[j]);
      const double available = std::min(s.back() - s[i], old_s.back() - old_at);
      if (!(available > 1e-6)) return true;
      const auto origin = pointAtStation(previous_reference_, old_s, old_at);
      // At a shared knot the closest old segment can be the incoming edge. Compare
      // forward chords of equal arc length in both frames. The shorter chord also
      // detects a local change of direction that the half-metre chord can average out.
      for (double span : {0.10, 0.50}) {
        const double step = std::min(span, available);
        const auto next = pointAtStation(source, s, s[i] + step);
        const auto old_next = pointAtStation(previous_reference_, old_s, old_at + step);
        const double dx = next.x - a.position.x, dy = next.y - a.position.y;
        const double ox = old_next.x - origin.x, oy = old_next.y - origin.y;
        if (!(std::hypot(dx, dy) > 1e-6 && std::hypot(ox, oy) > 1e-6)) return true;
        if (std::abs(angle(std::atan2(dy, dx) - std::atan2(oy, ox))) > 0.105) return true;
        if (step == available) break;
      }
    }
    return false;
  }
  bool holding_{false};
  int ready_samples_{0};
  int64_t ready_start_ns_{0}, last_ready_ns_{0};
  const char * reason_{"idle"};
  bool last_sharp_{false};
  double last_offset_{0}, last_heading_{0};

public:
  const char * reason() const { return reason_; }
  bool sharp() const { return last_sharp_; }
  bool reference_changed() const { return reference_changed_; }
  double offset() const { return last_offset_; }
  double yaw_error() const { return last_heading_; }
  void clear()
  {
    active_.points.clear();
    active_.anticipatory = false;
    // A planner reset cannot inherit permission for a proactive handoff.
    // The legacy jump detector keeps its preceding geometry for comparison.
    reference_frame_.clear();
    measured_seeds_.clear();
    motion_.clear();
    slow_curvature_.reset();
  }
  void hold()
  {
    holding_ = true;
    ready_samples_ = 0;
    clear();
  }

  Result apply(
    Points & src, const PlannerData & p, double yaw_rate, const Limits & lim, const Vehicle & veh,
    double tolerance)
  {
    reason_ = "nominal";
    last_sharp_ = false;
    last_offset_ = 0;
    last_heading_ = 0;
    if (active_.anticipatory && (reference_frame_ != p.header.frame_id ||
        stamp(p) <= reference_stamp_ || stamp(p) - reference_stamp_ > 500000000)) {
      clear();
    }
    if (
      !std::isfinite(p.ego_vel) || !std::isfinite(yaw_rate) ||
      !std::isfinite(heading(p.ego_pose))) {
      reason_ = "invalid_odometry";
      hold();
      return Result::hold;
    }
    if (reference_frame_ != p.header.frame_id || stamp(p) <= reference_stamp_ ||
        stamp(p) - reference_stamp_ > 500000000 || p.ego_vel <= .20) measured_seeds_.clear();
    slow_curvature_ = slowCurvature(p, yaw_rate, lim);
    if (p.ego_vel > .20 && trackingPublishedReference(p) && std::abs(yaw_rate / p.ego_vel) <= 1. / lim.radius) {
      if (measured_seeds_.empty() || distance(measured_seeds_.back().pose, p.ego_pose) >= .12 ||
          std::abs(measured_seeds_.back().curvature - yaw_rate / p.ego_vel) > .015) {
        measured_seeds_.push_back({p.ego_pose, yaw_rate / p.ego_vel, stamp(p)});
      }
      while (!measured_seeds_.empty() && (measured_seeds_.size() > 30 ||
             stamp(p) - measured_seeds_.front().time > 6500000000LL)) measured_seeds_.erase(measured_seeds_.begin());
    }
    // A stale connector can be discarded and rebuilt inside evaluate(). Such
    // an internal refit still follows the trajectory published last cycle.
    const auto elapsed = stamp(p) - reference_stamp_;
    const bool compare_last_output = reference_frame_ == p.header.frame_id &&
      !previous_reference_.empty() && elapsed > 0 && elapsed <= 500000000;
    const bool measured_rejoin_possible = trackingPublishedReference(p) &&
      std::abs(initialCurvature(p, yaw_rate)) <= 1.0 / lim.radius;
    auto next = evaluate(src, p, yaw_rate, lim, veh, tolerance);
    if (next == Result::hold) {
      hold();
      return next;
    }
    if (compare_last_output && !continuousWithTracked(src, p, veh.wheel_base_m, false)) {
      // Only an unchanged source may serve as input to this last attempt. Its
      // replacement must start at this measured pose and measured curvature.
      if (next == Result::original && measured_rejoin_possible)
        next = evaluate(src, p, yaw_rate, lim, veh, tolerance, true);
      if (next != Result::connected || !continuousWithTracked(src, p, veh.wheel_base_m, false)) {
        reason_ = "reference_prefix_jump";
        hold();
        return Result::hold;
      }
    }
    if (!holding_) {
      remember(src, p, yaw_rate);
      return next;
    }
    if (std::abs(p.ego_vel) > 0.20) {
      reason_ = "awaiting_standstill";
      ready_samples_ = 0;
      return Result::hold;
    }
    const auto near = project(src, p.ego_pose);
    if (near.distance > 0.50 || src[near.segment].longitudinal_velocity_mps <= 1e-4) {
      ready_samples_ = 0;
      return Result::hold;
    }
    // A stationary pose can look well aligned to a persistent kink. Count a
    // recovery sample only if the actual curve about to be published is drivable.
    const auto output_s = stations(src);
    const double output_at = output_s[near.segment] +
      near.fraction * (output_s[near.segment + 1] - output_s[near.segment]);
    if (sharpNearEgo(src, output_s, lowerIndex(output_s, output_at + .45), output_at,
                     lim.nominal_gain * std::tan(lim.max_angle) / veh.wheel_base_m)) {
      reason_ = "awaiting_smooth_rejoin";
      ready_samples_ = 0;
      return Result::hold;
    }
    // Require a stationary vehicle and a stable sequence of fresh feasible inputs after a hold.
    // Replaying the same message (or skipping multiple cycles) cannot release the latch.
    const int64_t stamp = int64_t{p.header.stamp.sec} * 1000000000 + p.header.stamp.nanosec;
    if (stamp <= last_ready_ns_ || stamp - last_ready_ns_ > 500000000) ready_samples_ = 0;
    if (ready_samples_ == 0) ready_start_ns_ = stamp;
    last_ready_ns_ = stamp;
    if (++ready_samples_ < 3 || stamp - ready_start_ns_ < 500000000) {
      reason_ = "awaiting_stable_feasible_inputs";
      return Result::hold;
    }
    holding_ = false;
    remember(src, p, yaw_rate);
    return next;
  }

private:
  Result evaluate(
    Points & src, const PlannerData & p, double yaw_rate, const Limits & lim, const Vehicle & veh,
    double tolerance, bool require_connector = false)
  {
    if (src.size() < 3) {
      reason_ = "short_trajectory";
      clear();
      return Result::hold;
    }
    const auto near = project(src, p.ego_pose);
    last_offset_ = near.distance;
    last_heading_ = angle(heading(p.ego_pose) - near.yaw);
    if (near.distance > 1.0 || (std::abs(p.ego_vel) > 0.20 && near.distance > 0.50)) {
      reason_ = "tracking_discontinuity";
      clear();
      return Result::hold;
    }
    const auto s = stations(src);
    const double s0 = s[near.segment] + near.fraction * (s[near.segment + 1] - s[near.segment]);
    auto stop = std::find_if(src.begin() + near.segment, src.end(), [](const auto & pt) {
      return pt.longitudinal_velocity_mps <= 1e-4;
    });
    const double stop_s =
      stop == src.end() ? std::numeric_limits<double>::infinity() : s[stop - src.begin()];
    if (stop_s < s0 + 1.0) {
      reason_ = "native_stop";
      clear();
      // Existing stop remains authoritative. If a geometric correction is needed,
      // hold immediately rather than tracking the invalid prefix to that stop.
      return (near.distance > 0.25 || std::abs(angle(heading(p.ego_pose) - near.yaw)) > 0.105)
               ? Result::hold
               : Result::original;
    }
    last_sharp_ = sharpNearEgo(
      src, s, lowerIndex(s, s0 + 0.45), s0,
      lim.nominal_gain * std::tan(lim.max_angle) / veh.wheel_base_m);
    const bool aligned = near.distance <= native_alignment_m && std::abs(last_heading_) <= 0.105;
    // A larger accepted pose offset does not make a tight curve trackable.
    // Verify the recovery radius before a stationary departure in the added band.
    const bool expanded_alignment = aligned && near.distance > 0.25;
    const bool sharp_departure = expanded_alignment && std::abs(p.ego_vel) <= 0.20 &&
      sharpNearEgo(src, s, lowerIndex(s, s0 + 0.45), s0, 1.0 / lim.radius);
    reference_changed_ = changedNearEgo(src, s, s0, p);
    // A new sharp prefix can arrive while the car is already turning. The
    // stopped-vehicle alignment band alone cannot repair this change of curve.
    const bool sharp_handoff = last_sharp_ && holding_;
    const bool slow_follow = slow_curvature_ && trackingPublishedReference(p, native_alignment_m);
    const bool slow_rejoin = slow_follow && active_.points.empty() && (reference_changed_ ||
      !continuousWithTracked(src, p, veh.wheel_base_m, true, &lim));
    const bool ordinary = active_.points.empty() && (!last_sharp_ || !reference_changed_);
    // A newly optimized prefix can rotate away from a car that was still
    // accurately following the previous output. Inspect this while the old
    // alignment is measurable, before the next frame loses that information.
    const bool source_handoff = reference_changed_ && !aligned;
    const bool preview_bend = !reference_changed_ && active_.points.empty() &&
      trackingPublishedReference(p) && near.distance >= 0.10 &&
      sharpNearEgo(src, s, lowerIndex(s, s0 + 0.45), s0 + veh.wheel_base_m, 1.0 / lim.radius);
    const bool anticipate = ordinary && trackingPublishedReference(p) &&
      (source_handoff || (!reference_changed_ &&
        approachingTrackingLimit(src, p, yaw_rate, lim, veh, near.distance)) || preview_bend);
    const bool smooth_search = require_connector || slow_rejoin || (ordinary && last_sharp_ && trackingPublishedReference(p));
    const bool nominal = ordinary && aligned && !sharp_departure;
    if (nominal && !slow_follow && !expanded_alignment && !anticipate && !smooth_search && !sharp_handoff) {
      return Result::original;
    }
    const auto area =
      geometry_utils::makeLateralToleranceArea(p.left_bound, p.right_bound, tolerance);
    if (!area || !area->covers(p.ego_pose, veh)) {
      reason_ = "current_footprint";
      clear();
      return Result::hold;
    }
    // A tracking error is not, by itself, a reason to replace a feasible reference.
    // For a moving car, keep it when the observed motion over the next 3 seconds
    // stays inside the same footprint corridor. This is a short-horizon check,
    // repeated on each measured pose, never a substitute for the native stop.
    // A tightly curved native reference can still be tracked inside the allowed lane.
    // Only classify it as a recovery if it disagrees with the measured pose or
    // the current swept footprint is at risk. Never exempt a sharp re-acquisition.
    bool usable_without_connector = nominal && !expanded_alignment && !slow_follow && !sharp_handoff;
    if (
      active_.points.empty() && !sharp_departure && !sharp_handoff &&
      (aligned || (p.ego_vel > 0.20 && (!last_sharp_ || !reference_changed_)))) {
      bool inside = true;
      const double yaw = heading(p.ego_pose);
      const double k = initialCurvature(p, yaw_rate);
      const double travel = std::clamp(3.0 * p.ego_vel, 0.8, 4.0);
      const int steps = std::max(1, static_cast<int>(std::ceil(travel / 0.15)));
      for (int i = 1; i <= steps && inside; ++i) {
        const double ds = travel * i / steps, h = yaw + k * ds;
        auto pose = p.ego_pose;
        if (std::abs(k) > 1e-5) {
          pose.position.x += (std::sin(h) - std::sin(yaw)) / k;
          pose.position.y += (std::cos(yaw) - std::cos(h)) / k;
        } else {
          pose.position.x += ds * std::cos(yaw);
          pose.position.y += ds * std::sin(yaw);
        }
        pose.orientation = autoware_utils::create_quaternion_from_yaw(h);
        inside = area->covers(pose, veh);
        if (inside && slow_follow) {
          const auto ahead = project(src, pose);
          inside = ahead.distance <= native_alignment_m &&
            std::abs(angle(ahead.yaw - h)) <= .105;
        }
      }
      if (inside) {
        reason_ = "feasible_tracking";
        if (!anticipate && !smooth_search) return Result::original;
        usable_without_connector = !slow_rejoin;
      }
    }
    // With <=0.20 m parameter steps and derivative bounded to 1.5 times length,
    // any intermediate footprint is within this padding of the nearer sample.
    // It accounts for translation and corner rotation between samples.
    Vehicle padded = veh;
    const double corner = std::hypot(
      std::max(veh.wheel_base_m + veh.front_overhang_m, veh.rear_overhang_m),
      veh.wheel_tread_m * 0.5 + std::max(veh.left_overhang_m, veh.right_overhang_m));
    const double pad = 0.15 * (1 + corner / lim.radius);
    padded.front_overhang_m += pad;
    padded.rear_overhang_m += pad;
    padded.left_overhang_m += pad;
    padded.right_overhang_m += pad;
    size_t end_index = 0, start_index = 0;
    // Reuse the accepted geometry only while it remains attached to the current input.
    const auto discard_active = [&]() {
      if (slow_follow || (active_.extra_rejoin && reference_frame_ == p.header.frame_id &&
          stamp(p) > reference_stamp_ && stamp(p) - reference_stamp_ <= 500000000)) {
        active_.points.clear();
        active_.anticipatory = false;
      } else {
        clear();
      }
    };
    if (active_.reshaped && !active_.points.empty()) {
      const auto at = project(active_.points, p.ego_pose);
      bool refit_from_ego = false;
      if (at.distance > .10 && trackingPublishedReference(p)) {
        const double target = std::min(.20, at.distance * .85);
        for (auto it = measured_seeds_.rbegin(); it != measured_seeds_.rend(); ++it) {
          if (shapeConnector(src, s, s0, near.segment, p, yaw_rate, lim, *area, padded, stop_s,
                             end_index, false, &*it, target)) { refit_from_ego = true; break; }
        }
      }
      if (!refit_from_ego && !shapeConnector(src, s, s0, near.segment, p, yaw_rate, lim, *area, padded, stop_s, end_index, true)) {
        discard_active(); return evaluate(src, p, yaw_rate, lim, veh, tolerance);
      }
      start_index = project(active_.points, p.ego_pose).segment;
    } else if (!active_.points.empty()) {
      const auto at = project(active_.points, p.ego_pose);
      const auto end = project(src, active_.points.back().pose);
      end_index = end.segment + (end.fraction >= 0.5);
      const bool identical = end_index + 2 < src.size() && end_index > 0 &&
        distance(src[end_index].pose, active_.points.back().pose) <= .01 &&
        std::abs(angle(heading(src[end_index].pose) - heading(active_.points.back().pose))) <= .005 &&
        std::abs(curvatureAt(src,end_index) - active_.endpoint_curvature) <= .002;
      const bool attached = (identical || resampledJoin(active_,src,end,lim,*area,padded,end_index)) &&
        validOutputJoin(active_, src, end_index, lim, *area, padded);
      if (
        at.distance > (active_.extra_rejoin && p.ego_vel >= 0. && p.ego_vel <= .20
          ? low_speed_rejoin_m : native_alignment_m) || std::abs(angle(heading(p.ego_pose) - at.yaw)) > 0.105 ||
        !attached ||
        end_index <= near.segment + 1 || end_index + 2 >= src.size() ||
        s[end_index] >= stop_s - 0.5)
        discard_active();
      else {
        double speed = std::max(0.25, std::abs(p.ego_vel));
        for (size_t i = near.segment; i <= end_index; ++i)
          speed = std::max(speed, std::abs(static_cast<double>(src[i].longitudinal_velocity_mps)));
        if (speed > active_.checked_speed + 1e-5) discard_active();
        start_index = at.segment;
        for (size_t i = start_index; i < active_.points.size(); ++i) {
          if (!area->covers(active_.points[i].pose, padded)) {
            discard_active();
            break;
          }
        }
      }
      if (active_.points.empty()) {
        // Its old endpoint has moved. Reconsider the fresh native input, including
        // the ordinary-follow case, before constructing another connector.
        return evaluate(src, p, yaw_rate, lim, veh, tolerance);
      }
    }
    if (slow_rejoin && active_.points.empty()) {
      if (joinAfterTrackedPrefix(src, s, s0, near.segment, p, lim, padded, *area, stop_s, end_index))
        start_index=project(active_.points,p.ego_pose).segment;
    }
    if ((smooth_search || sharp_handoff) && active_.points.empty()) {
      shapeConnector(src, s, s0, near.segment, p, yaw_rate, lim, *area, padded, stop_s, end_index, false);
      if (require_connector && active_.points.empty()) return Result::hold;
      if (active_.points.empty() && usable_without_connector && !anticipate) return Result::original;
    }
    if (active_.points.empty()) {
      const double initial_k = initialCurvature(p, yaw_rate);
      for (double length = 6; length <= 26; length += anticipate ? 1.0 : 2.0) {
        end_index = lowerIndex(s, s0 + length);
        if (end_index + 2 >= src.size() || s[end_index] >= stop_s - 0.5) break;
        const double actual_length = s[end_index] - s0;
        double speed = std::max(0.25, std::abs(p.ego_vel));
        for (size_t i = near.segment; i <= end_index; ++i)
          speed = std::max(speed, std::abs(static_cast<double>(src[i].longitudinal_velocity_mps)));
        Connector trial;
        if (buildConnector(
              p.ego_pose, src, end_index, actual_length, initial_k, speed, lim, *area, padded,
              trial) && validOutputJoin(trial, src, end_index, lim, *area, padded) &&
            (!anticipate || continuousWithTracked(trial.points, p, veh.wheel_base_m))) {
          trial.anticipatory = anticipate;
          active_ = std::move(trial);
          break;
        }
      }
      // Try the normal turning connector before considering any wider low-speed candidate.
      const auto find_turning_connector = [&](double start_k, bool extra) {
        if (!(std::abs(start_k) <= 1.0 / lim.radius)) return;
        const auto max_index = lowerIndex(s, std::min(stop_s - 0.5, s0 + 42.0));
        const auto look = lowerIndex(s, s0 + 6.0);
        const auto turn = angle(heading(src[look].pose) - heading(p.ego_pose));
        const double target_k = std::copysign(.995 / lim.radius, turn);
        double speed = std::max(0.25, std::abs(p.ego_vel));
        for (size_t i = near.segment; i <= max_index; ++i)
          speed = std::max(speed, std::abs(static_cast<double>(src[i].longitudinal_velocity_mps)));
        for (double lead : {6.0, 9.0, 12.0, 15.0, 18.0, 3.0}) {
          const auto prefix = turningPrefix(p.ego_pose, start_k, target_k, lead, speed, lim, *area, padded, src[near.segment]);
          if (prefix.empty() || ((preview_bend || extra) && !continuousWithTracked(prefix, p, veh.wheel_base_m))) continue;
          const double tail_k = std::tan(prefix.back().front_wheel_angle_rad) / (lim.radius * std::tan(lim.max_angle));
          for (double span = lead + 6; span <= 42.0; span += 2.0) {
            const size_t j = lowerIndex(s, s0 + span);
            if (j + 2 >= src.size() || s[j] >= stop_s - 0.5) break;
            for (const auto & handles : {std::pair<double,double>{1.0, 1.0}, {1.1, .9}, {.9, .9}}) {
              Connector tail;
              if (!buildConnector(prefix.back().pose, src, j, s[j] - s0 - lead, tail_k, speed,
                                  lim, *area, padded, tail, handles.first, handles.second)) continue;
              if (!validOutputJoin(tail, src, j, lim, *area, padded)) continue;
              const double kl = curvatureAt(prefix, prefix.size()-2);
              const double km = curvature(prefix[prefix.size()-2].pose, prefix.back().pose, tail.points[1].pose);
              const double kr = curvatureAt(tail.points,1);
              if (!(std::abs(km) <= 1 / lim.radius &&
                  std::abs(steer(km,lim) - steer(kl,lim))*speed <= lim.angle_rate*distance(prefix[prefix.size()-2].pose,prefix.back().pose) &&
                  std::abs(steer(km,lim) - steer(kr,lim))*speed <= lim.angle_rate*distance(tail.points[0].pose,tail.points[1].pose))) continue;
              tail.points.insert(tail.points.begin(),prefix.begin(),prefix.end()-1);
              tail.anticipatory = true;
              tail.retained_turn = true;
              tail.extra_rejoin = extra;
              active_ = std::move(tail);
              end_index = j;
              break;
            }
            if (!active_.points.empty()) break;
          }
          if (!active_.points.empty()) break;
        }
      };
      if (active_.points.empty() && (preview_bend || sharp_departure || sharp_handoff))
        find_turning_connector(initial_k, false);
      if (active_.points.empty() && anticipate && usable_without_connector) {
        reason_ = "feasible_tracking";
        return Result::original;
      }
      if (active_.points.empty() && !holding_ && p.ego_vel > .20 && last_sharp_ &&
          reference_changed_ && reference_frame_ == p.header.frame_id &&
          stamp(p) > reference_stamp_ && stamp(p) - reference_stamp_ <= 500000000) {
        // The ordinary search failed on a new bend. Try the tracked prefix,
        // then a connector starting at the actual measured pose. The public
        // prefix comparison in apply() also rechecks the result this cycle.
        if (joinAfterTrackedPrefix(src, s, s0, near.segment, p, lim, padded, *area, stop_s, end_index)) {
          start_index = project(active_.points, p.ego_pose).segment;
        } else if (!shapeConnector(src, s, s0, near.segment, p, yaw_rate, lim, *area, padded,
                                   stop_s, end_index, false)) {
          find_turning_connector(initial_k, false);
        }
      }
      if (active_.points.empty() && p.ego_vel >= 0. && p.ego_vel <= .20 &&
          near.distance > native_alignment_m && near.distance <= low_speed_rejoin_m &&
          std::abs(last_heading_) <= .105 && !holding_ && reference_frame_ == p.header.frame_id &&
          stamp(p) > reference_stamp_ && stamp(p) - reference_stamp_ <= 500000000 &&
          published_forward_.size() >= 3) {
        // Preserve the part already being followed first. Every retained footprint,
        // speed, geometric splice and the public cross-frame jump are still checked.
        if (joinAfterTrackedPrefix(src, s, s0, near.segment, p, lim, padded, *area, stop_s,
                                   end_index, low_speed_rejoin_m)) {
          active_.extra_rejoin = true;
        } else {
          // The last commanded path supplies the initial bend even if slow INS
          // motion has insufficient travel for a curvature estimate. Do not
          // assume straight wheels on a cold start or after a stale reference.
          const auto old = project(published_forward_, p.ego_pose);
          if (old.distance <= low_speed_rejoin_m && std::abs(angle(old.yaw-heading(p.ego_pose))) <= .105) {
            const auto os = stations(published_forward_);
            const double at = os[old.segment]+old.fraction*(os[old.segment+1]-os[old.segment]);
            if (os.back()-at >= veh.wheel_base_m) {
              Pose a,b,c;
              a.position=pointAtStation(published_forward_,os,at);
              b.position=pointAtStation(published_forward_,os,at+.5*veh.wheel_base_m);
              c.position=pointAtStation(published_forward_,os,at+veh.wheel_base_m);
              const double old_k=curvature(a,b,c);
              // The tracked native reference can already request saturated
              // steering. Start the recovery at that achievable command.
              // The generated curve must satisfy the recovery radius throughout.
              if (std::isfinite(old_k))
                find_turning_connector(std::clamp(old_k, -1. / lim.radius, 1. / lim.radius), true);
            }
          }
        }
      }
      if (active_.points.empty()) {
        reason_ = last_sharp_ ? "sharp_reference_no_connector" : "tracking_departure_no_connector";
        return Result::hold;
      }
      start_index = project(active_.points, p.ego_pose).segment;
    }
    // Preserve all lower speed limits over the replacement interval, including fresh upstream
    // stops. The first zero and every following point remain in the original suffix.
    float limit = src[near.segment].longitudinal_velocity_mps;
    for (size_t i = near.segment; i <= end_index; ++i)
      limit = std::min(limit, src[i].longitudinal_velocity_mps);
    // Keep up to two metres of already accepted points behind the projection for MPC interpolation.
    const size_t backward_start = start_index > 10 ? start_index - 10 : 0;
    Points output(active_.points.begin() + backward_start, active_.points.end());
    const auto output_s = stations(output);
    for (size_t i = 0; i < output.size(); ++i) {
      auto & pt = output[i];
      const double u = output_s.back() > 0 ? output_s[i] / output_s.back() : 0;
      const size_t j = lowerIndex(s, s0 + u * (s[end_index] - s0));
      pt.time_from_start = src[j].time_from_start;
      pt.longitudinal_velocity_mps = limit;
      pt.heading_rate_rps = static_cast<float>(
        std::tan(pt.front_wheel_angle_rad) * limit / (lim.radius * std::tan(lim.max_angle)));
      pt.acceleration_mps2 = 0.0F;
    }
    output.insert(output.end(), src.begin() + end_index + 1, src.end());
    src = std::move(output);
    reason_ = active_.extra_rejoin ? "low_speed_extra_verified_connector" :
      (active_.reshaped ? "curvature_verified_connector" : (anticipate ? "anticipatory_verified_connector" : "verified_connector"));
    return Result::connected;
  }
};
}  // namespace autoware::path_optimizer::rejoin
#endif  // AUTOWARE__PATH_OPTIMIZER__UTILS__REJOIN_GUARD_HPP_
