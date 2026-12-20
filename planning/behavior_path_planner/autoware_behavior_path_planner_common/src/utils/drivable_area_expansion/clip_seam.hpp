// SPDX-License-Identifier: Apache-2.0
#ifndef C_CAR_DRIVABLE_AREA_CLIP_SEAM_HPP_
#define C_CAR_DRIVABLE_AREA_CLIP_SEAM_HPP_

#include <cmath>

namespace c_car::clip_seam
{
// A projected obstacle endpoint A can cross the end B of its source segment.
// If A lies strictly inside the next original segment B-C, emitting A,B,C
// would retrace B-A. Consume only B, never an obstacle vertex or a corner.
// Reversing the order of the source vertices handles the upstream join.
template <class Point>
bool retracesOriginal(
  const Point & a, const Point & b, const Point & c, const Point & original_b,
  const Point & original_c)
{
  const auto unchanged = [](const Point & p, const Point & q) {
    return p.x == q.x && p.y == q.y && p.z == q.z;
  };
  if (!unchanged(b, original_b) || !unchanged(c, original_c)) return false;

  // R96: a projected clip endpoint may land 22.94 mm along the next
  // original road edge. Only consume the exactly retraced road vertex.
  constexpr double max_overlap_m = 0.030;
  constexpr double xy_roundoff_m = 1e-9;
  constexpr double z_roundoff_m = 1e-6;
  const double dx = c.x - b.x, dy = c.y - b.y;
  const double ax = a.x - b.x, ay = a.y - b.y;
  const double length2 = dx * dx + dy * dy;
  const double projection = ax * dx + ay * dy;
  if (!(length2 > 0.0 && std::isfinite(length2) && projection > 0.0 && projection < length2 &&
        ax * ax + ay * ay <= max_overlap_m * max_overlap_m)) {
    return false;
  }
  const double t = projection / length2;
  return std::hypot(ax - t * dx, ay - t * dy) <= xy_roundoff_m &&
         std::abs((a.z - b.z) - t * (c.z - b.z)) <= z_roundoff_m;
}
}  // namespace c_car::clip_seam

#endif  // C_CAR_DRIVABLE_AREA_CLIP_SEAM_HPP_
