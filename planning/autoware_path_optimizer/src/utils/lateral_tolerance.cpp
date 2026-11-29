// SPDX-License-Identifier: Apache-2.0
#include "autoware/path_optimizer/utils/lateral_tolerance.hpp"

#include <autoware_utils/geometry/geometry.hpp>

#include <boost/geometry.hpp>
#include <boost/geometry/geometries/multi_polygon.hpp>

#include <cmath>
#include <utility>

namespace autoware::path_optimizer::geometry_utils
{
namespace bg = boost::geometry;
using autoware_utils::Polygon2d;
using geometry_msgs::msg::Point;

namespace
{
// Remove the longitudinal buffer beyond each cross-section, including its lateral extensions.
std::optional<Polygon2d> endCap(
  const Point & left, const Point & right, double tolerance, bool front)
{
  const double w = std::hypot(right.x - left.x, right.y - left.y);
  if (!std::isfinite(w) || w < 1e-6) return std::nullopt;
  const double ux = (right.x - left.x) / w;
  const double uy = (right.y - left.y) / w;
  const double reach = tolerance + 1e-6;
  const double dx = (front ? -uy : uy) * reach;
  const double dy = (front ? ux : -ux) * reach;
  const double ax = left.x - ux * reach, ay = left.y - uy * reach;
  const double bx = right.x + ux * reach, by = right.y + uy * reach;
  Polygon2d cap;
  cap.outer() = {{ax, ay}, {bx, by}, {bx + dx, by + dy}, {ax + dx, ay + dy}, {ax, ay}};
  bg::correct(cap);
  return cap;
}
}  // namespace

std::optional<LateralToleranceArea> makeLateralToleranceArea(
  const std::vector<Point> & left, const std::vector<Point> & right, double tolerance)
{
  if (!(tolerance > 0.0) || !std::isfinite(tolerance) || left.size() < 2 || right.size() < 2) {
    return std::nullopt;
  }
  Polygon2d road;
  for (const auto & p : left) road.outer().emplace_back(p.x, p.y);
  for (auto itr = right.rbegin(); itr != right.rend(); ++itr)
    road.outer().emplace_back(itr->x, itr->y);
  bg::correct(road);
  if (!bg::is_valid(road)) return std::nullopt;

  auto start = endCap(left.front(), right.front(), tolerance, false);
  auto finish = endCap(left.back(), right.back(), tolerance, true);
  if (!start || !finish) return std::nullopt;
  bg::model::multi_polygon<Polygon2d> buffered;
  bg::buffer(
    road, buffered, bg::strategy::buffer::distance_symmetric<double>(tolerance),
    bg::strategy::buffer::side_straight(), bg::strategy::buffer::join_round(128),
    bg::strategy::buffer::end_flat(), bg::strategy::buffer::point_circle(128));
  if (buffered.size() != 1 || !bg::is_valid(buffered.front())) return std::nullopt;
  return LateralToleranceArea{std::move(buffered.front()), {std::move(*start), std::move(*finish)}};
}

bool LateralToleranceArea::covers(
  const geometry_msgs::msg::Pose & pose,
  const autoware::vehicle_info_utils::VehicleInfo & vehicle) const
{
  const double front = vehicle.wheel_base_m + vehicle.front_overhang_m;
  const double rear = -vehicle.rear_overhang_m;
  const double left = vehicle.wheel_tread_m / 2.0 + vehicle.left_overhang_m;
  const double right = -(vehicle.wheel_tread_m / 2.0 + vehicle.right_overhang_m);
  Polygon2d body;
  for (const auto & offset : std::array<std::pair<double, double>, 4>{
         {{front, left}, {front, right}, {rear, right}, {rear, left}}}) {
    const auto p =
      autoware_utils::calc_offset_pose(pose, offset.first, offset.second, 0.0).position;
    body.outer().emplace_back(p.x, p.y);
  }
  bg::correct(body);
  return bg::covered_by(body, corridor) && bg::disjoint(body, end_caps[0]) &&
         bg::disjoint(body, end_caps[1]);
}
}  // namespace autoware::path_optimizer::geometry_utils
