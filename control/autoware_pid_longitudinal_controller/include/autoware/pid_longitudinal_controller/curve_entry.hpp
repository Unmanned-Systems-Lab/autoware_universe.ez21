// SPDX-License-Identifier: Apache-2.0
#ifndef AUTOWARE__PID_LONGITUDINAL_CONTROLLER__CURVE_ENTRY_HPP_
#define AUTOWARE__PID_LONGITUDINAL_CONTROLLER__CURVE_ENTRY_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace autoware::motion::control::pid_longitudinal_controller
{
// C-Car: use the same arc-length window as the turn speed limiter. The PID sees
// resampled points, so index offsets and target speed alone cannot identify a turn.
template <class Points>
bool inCurveWindow(const Points & points, const size_t ego, const bool previous)
{
  constexpr double span = 2.0;      // metres on each side of a curvature sample
  constexpr double before = 3.5;    // approach [m]
  constexpr double after = 4.0;     // exit [m]
  constexpr double support = 3.0;   // sustained forward curvature [m]
  constexpr double enter = 0.020;   // 1/m
  constexpr double leave = 0.015;   // hysteresis [1/m]

  if (points.size() < 3 || ego >= points.size()) return previous;
  std::vector<double> arc(points.size(), 0.0);
  for (size_t i = 1; i < points.size(); ++i) {
    const auto & a = points[i - 1].pose.position;
    const auto & b = points[i].pose.position;
    arc[i] = arc[i - 1] + std::hypot(b.x - a.x, b.y - a.y);
    if (!std::isfinite(arc[i])) return previous;
  }
  bool sampled = false;
  int direction = 0;
  double start = 0.0;
  size_t left = 0;
  size_t right = 0;
  for (size_t i = 1; i + 1 < points.size(); ++i) {
    if (arc[i] < arc[ego] - (previous ? after : 0.0)) continue;
    if (arc[i] > arc[ego] + before + (previous ? 0.0 : support)) break;
    while (left + 1 < i && arc[left + 1] <= arc[i] - span) ++left;
    right = std::max(i + 1, right);
    while (right + 1 < points.size() && arc[right] < arc[i] + span) ++right;
    // Do not re-arm the latch on a degenerate or truncated trajectory.
    if (arc[i] - arc[left] < 1.0 || arc[right] - arc[i] < 1.0) {
      direction = 0;
      continue;
    }
    const auto & a = points[left].pose.position;
    const auto & b = points[i].pose.position;
    const auto & c = points[right].pose.position;
    const double ab = std::hypot(b.x - a.x, b.y - a.y);
    const double bc = std::hypot(c.x - b.x, c.y - b.y);
    const double ac = std::hypot(c.x - a.x, c.y - a.y);
    if (std::min({ab, bc, ac}) < 1e-3) {
      direction = 0;
      continue;
    }
    const auto twice_area = (b.x - a.x) * (c.y - b.y) - (b.y - a.y) * (c.x - b.x);
    const auto curvature = 2.0 * twice_area / (ab * bc * ac);
    sampled = true;
    if (previous) {
      if (std::abs(curvature) >= leave) return true;
      continue;
    }
    // A resampling kink or a correction behind the vehicle is not a new corner.
    // Confirm the direction spatially in this frame, with no time delay.
    const int sign = curvature >= enter ? 1 : (curvature <= -enter ? -1 : 0);
    if (sign != direction || arc[i] - arc[i - 1] > 1.0) {
      direction = sign;
      start = arc[i];
    }
    if (sign && start <= arc[ego] + before && arc[i] - start >= support) return true;
  }
  return sampled ? false : previous;
}
}  // namespace autoware::motion::control::pid_longitudinal_controller

#endif  // AUTOWARE__PID_LONGITUDINAL_CONTROLLER__CURVE_ENTRY_HPP_
