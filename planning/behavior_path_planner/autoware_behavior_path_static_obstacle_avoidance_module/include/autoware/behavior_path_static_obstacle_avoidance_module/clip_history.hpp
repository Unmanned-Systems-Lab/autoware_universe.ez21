// C-Car native static avoidance. Input time is the perception header, never the planner tick.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>

namespace autoware::behavior_path_planner::native_clip
{
struct Observation
{
  int64_t ns;
  double x, y, lateral;
};

struct History
{
  std::deque<Observation> window;
  int64_t latest_ns = 0;
  bool pending = false;
  // Metadata verification can be retried on a later observation. A real
  // position/shape/side change always upgrades this to a hard pending clip.
  int64_t missing_margin_ns = 0;
  int64_t applied_ns = 0;  // Last valid through-boundary containing this polygon.

  static constexpr double side_band_m = 0.20;
  static constexpr double displacement_m = 0.50;
  static constexpr int64_t gap_ns = 550000000;
  static constexpr int64_t span_ns = 300000000;

  // A second planning tick on the same source cannot count as confirmation.
  bool observe(const Observation & o)
  {
    if (o.ns <= 0 || o.ns <= latest_ns || !std::isfinite(o.x) ||
        !std::isfinite(o.y) || !std::isfinite(o.lateral)) return false;
    if (o.ns - latest_ns > gap_ns) window.clear();
    latest_ns = o.ns;
    window.push_back(o);
    while (window.size() > 5) window.pop_front();
    return true;
  }

  bool settled(bool require_side) const
  {
    if (window.size() < 4 || window.back().ns - window.front().ns < span_ns) return false;
    const auto & last = window.back();
    const auto & first = window.front();
    if (std::hypot(last.x - first.x, last.y - first.y) > 0.32) return false;
    for (const auto & a : window) {
      if (require_side && (std::abs(a.lateral) < side_band_m ||
          std::signbit(a.lateral) != std::signbit(last.lateral))) return false;
      for (const auto & b : window) {
        if (std::hypot(a.x - b.x, a.y - b.y) > 0.55) return false;
      }
    }
    return true;
  }
};
}  // namespace autoware::behavior_path_planner::native_clip
