// SPDX-License-Identifier: Apache-2.0

#ifndef AUTOWARE__MULTI_OBJECT_TRACKER__ASSOCIATION__R85_LIDAR_HPP_
#define AUTOWARE__MULTI_OBJECT_TRACKER__ASSOCIATION__R85_LIDAR_HPP_

#include "autoware/multi_object_tracker/object_model/types.hpp"

#include <algorithm>
#include <cmath>

namespace autoware::multi_object_tracker::lidar
{
using Shape = autoware_perception_msgs::msg::Shape;

// The C-Car shape estimator leaves its measured oriented-box dimensions
// alongside a local convex footprint. Generic ROS polygons need not have
// these dimensions. Do not manufacture a box for them.
inline bool hasBoxDimensions(const Shape & shape)
{
  if (shape.type == Shape::BOUNDING_BOX) return true;
  if (shape.type != Shape::POLYGON) return false;
  const auto & u = shape.dimensions;
  if (
    !(u.x > 0.0 && u.y > 0.0 && u.z > 0.0) || !std::isfinite(u.x) ||
    !std::isfinite(u.y) || !std::isfinite(u.z)) {
    return false;
  }
  const auto & points = shape.footprint.points;
  if (points.size() < 3) return false;
  double twice_area = 0.0;
  const auto * previous = &points.back();
  for (const auto & p : points) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) return false;
    twice_area += static_cast<double>(previous->x) * p.y - static_cast<double>(previous->y) * p.x;
    previous = &p;
  }
  return std::abs(twice_area) > 0.0;
}

// Shared R83 association and duplicate checks. Dimensions only, no conversions
// of the measurement or of the shape owned by the tracker.
inline bool disjoint(
  const types::DynamicObject & a, const types::DynamicObject & b, const double dt)
{
  if (
    !(dt >= 0.0 && dt <= 1.0) || !hasBoxDimensions(a.shape) || !hasBoxDimensions(b.shape)) {
    return false;
  }
  const auto & u = a.shape.dimensions;
  const auto & v = b.shape.dimensions;
  if (!(u.x > 0 && u.y > 0 && v.x > 0 && v.y > 0)) return false;
  const double la = std::max(u.x, u.y);
  const double lb = std::max(v.x, v.y);
  const double d =
    std::hypot(a.pose.position.x - b.pose.position.x, a.pose.position.y - b.pose.position.y);
  const double large = std::max(la, lb);
  const double small = std::min(la, lb);
  const double area_ratio = std::min(u.x * u.y, v.x * v.y) / std::max(u.x * u.y, v.x * v.y);
  if (large >= 3.0 && small <= 1.35 && area_ratio < 0.20 && d > 0.65) return true;
  return d > 0.45 + 4.0 * dt + 0.5 * (std::hypot(u.x, u.y) + std::hypot(v.x, v.y));
}
}  // namespace autoware::multi_object_tracker::lidar

#endif  // AUTOWARE__MULTI_OBJECT_TRACKER__ASSOCIATION__R85_LIDAR_HPP_
