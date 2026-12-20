// Copyright 2026 C-Car contributors
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <autoware_perception_msgs/msg/shape.hpp>
#include <algorithm>
#include <cmath>
#include <limits>

namespace autoware::behavior_path_planner::native_clip
{
// R85. A conservative local support for receipt and sweep checks only.
// Never replace an object's shape, pose, dimensions or footprint in the scene.
inline auto reviewSize(const autoware_perception_msgs::msg::Shape & shape)
{
  auto d = shape.dimensions;
  if (shape.type != autoware_perception_msgs::msg::Shape::POLYGON) return d;

  const auto invalid = [&]() {
    auto bad = d;
    bad.x = bad.y = std::numeric_limits<double>::quiet_NaN();
    return bad;
  };
  const auto & points = shape.footprint.points;
  if (points.size() < 3 || !(d.x > 0. && d.y > 0. && d.z > 0.) ||
      !std::isfinite(d.x + d.y + d.z)) return invalid();
  double twice_area = 0.;
  double last_x = points.back().x, last_y = points.back().y;
  for (const auto & p : points) {
    const double x = p.x, y = p.y;
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(p.z)) return invalid();
    // An asymmetric polygon need not be centred on the reported pose. Keep
    // that pose fixed and cover the farther side of each local axis.
    d.x = std::max(d.x, 2. * std::abs(x));
    d.y = std::max(d.y, 2. * std::abs(y));
    twice_area += last_x * y - x * last_y;
    last_x = x;
    last_y = y;
  }
  if (!std::isfinite(twice_area) || twice_area == 0.) return invalid();
  return d;
}
}  // namespace autoware::behavior_path_planner::native_clip
