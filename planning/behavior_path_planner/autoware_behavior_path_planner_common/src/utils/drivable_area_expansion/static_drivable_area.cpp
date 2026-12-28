// Copyright 2023 TIER IV, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
#include "autoware/behavior_path_planner_common/utils/drivable_area_expansion/static_drivable_area.hpp"

#include "autoware/behavior_path_planner_common/utils/drivable_area_expansion/drivable_area_expansion.hpp"
#include "autoware/motion_utils/trajectory/trajectory.hpp"

#include "clip_seam.hpp"
#include "context97.hpp"
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <Eigen/Geometry>
#include <boost/geometry/algorithms/distance.hpp>
#include <boost/geometry/strategies/strategies.hpp>
namespace autoware::behavior_path_planner::r97 {
Evidence & frame(){static thread_local Evidence e;return e;}
}
#include "rear_cap.hpp"

#include <autoware/motion_utils/resample/resample.hpp>
#include <autoware_lanelet2_extension/utility/message_conversion.hpp>
#include <autoware_lanelet2_extension/utility/query.hpp>
#include <autoware_lanelet2_extension/utility/utilities.hpp>
#include <autoware_utils/geometry/boost_polygon_utils.hpp>
#include <autoware_utils/math/unit_conversion.hpp>

#include <boost/geometry/algorithms/correct.hpp>
#include <boost/geometry/algorithms/covered_by.hpp>
#include <boost/geometry/algorithms/is_valid.hpp>
#include <boost/geometry/algorithms/intersects.hpp>
#include <boost/geometry/algorithms/intersection.hpp>
#include <boost/geometry/geometries/linestring.hpp>
#include <boost/geometry/geometries/point_xy.hpp>

#include <lanelet2_core/geometry/Point.h>
#include <lanelet2_core/geometry/Polygon.h>
#include <lanelet2_routing/RoutingGraphContainer.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <mutex>
#include <array>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace
{
// R100: in-process timing for offline replay only, including all early returns.
// Parent timing includes child timing. No cross-frame cache and no ROS timer.
struct BoundsTimer100
{
  using Clock = std::chrono::steady_clock;
  const char * key;
  Clock::time_point start{};
  explicit BoundsTimer100(const char * label) : key(std::getenv("CCAR100_TIMING") ? label : nullptr)
  { if (key) start = Clock::now(); }
  ~BoundsTimer100()
  {
    if (!key) return;
    const auto now = Clock::now();
    const double ms = std::chrono::duration<double,std::milli>(now-start).count();
    std::fprintf(stderr,"R100_TIME %s %.3f t=%.6f\n",key,ms,
      std::chrono::duration<double>(now.time_since_epoch()).count());
  }
};

template <class T>
std::vector<T> removeSharpPoints(const std::vector<T> & points)
{
  if (points.size() < 2) {
    return points;
  }

  std::vector<T> ret = points;
  auto itr = std::next(ret.begin());
  while (std::next(itr) != ret.end()) {
    if (itr == ret.begin()) {
      itr++;
      continue;
    }

    const auto p1 = *std::prev(itr);
    const auto p2 = *itr;
    const auto p3 = *std::next(itr);

    const std::vector vec_1to2 = {p2.x - p1.x, p2.y - p1.y, p2.z - p1.z};
    const std::vector vec_3to2 = {p2.x - p3.x, p2.y - p3.y, p2.z - p3.z};
    const auto product =
      std::inner_product(vec_1to2.begin(), vec_1to2.end(), vec_3to2.begin(), 0.0);

    const auto dist_1to2 = autoware_utils::calc_distance3d(p1, p2);
    const auto dist_3to2 = autoware_utils::calc_distance3d(p3, p2);

    constexpr double epsilon = 1e-3;

    // Remove overlapped point.
    if (dist_1to2 < epsilon || dist_3to2 < epsilon) {
      itr = std::prev(ret.erase(itr));
      continue;
    }

    // If the angle between the points is sharper than 45 degrees, remove the middle point.
    if (std::cos(M_PI_4) < product / dist_1to2 / dist_3to2 + epsilon) {
      itr = std::prev(ret.erase(itr));
      continue;
    }

    itr++;
  }

  return ret;
}

// R100: motion_utils normally copies and de-duplicates the *whole* bank
// twice per iteration. Prove there is no overlap once, using its own helper.
// On overlap, leave both original calls intact (their start indices differ).
template <class T>
double offset100(
  const std::vector<T> & points, size_t i, const geometry_msgs::msg::Point & p,
  bool distinct, bool lateral)
{
  if (!distinct) {
    return lateral ? autoware::motion_utils::calcLateralOffset(points,p,i)
                   : autoware::motion_utils::calcLongitudinalOffsetToSegment(points,i,p);
  }
  const auto a = autoware_utils_geometry::get_point(points.at(i));
  const auto b = autoware_utils_geometry::get_point(points.at(i+1));
  const Eigen::Vector3d d{b.x-a.x,b.y-a.y,0.0};
  const Eigen::Vector3d v{p.x-a.x,p.y-a.y,0.0};
  if (!lateral) return d.dot(v)/d.norm();
  const Eigen::Vector3d z = d.cross(v);
  return z(2)/d.norm();
}

template <class T>
size_t findNearestSegmentIndexFromLateralDistance(
  const std::vector<T> & points, const geometry_msgs::msg::Point & target_point)
{
  using autoware_utils::calc_azimuth_angle;
  using autoware_utils::calc_distance2d;
  using autoware_utils::normalize_radian;

  const bool distinct = autoware::motion_utils::removeOverlapPoints(points,0).size()==points.size();
  std::optional<size_t> closest_idx{std::nullopt};
  double min_lateral_dist = std::numeric_limits<double>::max();
  for (size_t seg_idx = 0; seg_idx < points.size() - 1; ++seg_idx) {
    const double lon_dist =
      offset100(points,seg_idx,target_point,distinct,false);
    const double segment_length = calc_distance2d(points.at(seg_idx), points.at(seg_idx + 1));
    const double lat_dist = [&]() {
      if (lon_dist < 0.0) {
        return calc_distance2d(points.at(seg_idx), target_point);
      }
      if (segment_length < lon_dist) {
        return calc_distance2d(points.at(seg_idx + 1), target_point);
      }
      return std::abs(offset100(points,seg_idx,target_point,distinct,true));
    }();
    if (lat_dist < min_lateral_dist) {
      closest_idx = seg_idx;
      min_lateral_dist = lat_dist;
    }
  }

  if (closest_idx) {
    return *closest_idx;
  }

  return autoware::motion_utils::findNearestSegmentIndex(points, target_point);
}

template <class T>
size_t findNearestSegmentIndexFromLateralDistance(
  const std::vector<T> & points, const geometry_msgs::msg::Pose & target_point,
  const double yaw_threshold)
{
  using autoware_utils::calc_azimuth_angle;
  using autoware_utils::calc_distance2d;
  using autoware_utils::normalize_radian;

  const bool distinct = autoware::motion_utils::removeOverlapPoints(points,0).size()==points.size();
  std::optional<size_t> closest_idx{std::nullopt};
  double min_lateral_dist = std::numeric_limits<double>::max();
  const auto base_yaw = tf2::getYaw(target_point.orientation);
  for (size_t seg_idx = 0; seg_idx < points.size() - 1; ++seg_idx) {
    const auto yaw =
      normalize_radian(calc_azimuth_angle(points.at(seg_idx), points.at(seg_idx + 1)) - base_yaw);
    if (yaw_threshold < std::abs(yaw)) {
      continue;
    }
    const double lon_dist = offset100(points,seg_idx,target_point.position,distinct,false);
    const double segment_length = calc_distance2d(points.at(seg_idx), points.at(seg_idx + 1));
    const double lat_dist = [&]() {
      if (lon_dist < 0.0) {
        return calc_distance2d(points.at(seg_idx), target_point.position);
      }
      if (segment_length < lon_dist) {
        return calc_distance2d(points.at(seg_idx + 1), target_point.position);
      }
      return std::abs(
        offset100(points,seg_idx,target_point.position,distinct,true));
    }();
    if (lat_dist < min_lateral_dist) {
      closest_idx = seg_idx;
      min_lateral_dist = lat_dist;
    }
  }

  if (closest_idx) {
    return *closest_idx;
  }

  return autoware::motion_utils::findNearestSegmentIndex(points, target_point.position);
}

bool checkHasSameLane(
  const lanelet::ConstLanelets & lanelets, const lanelet::ConstLanelet & target_lane)
{
  if (lanelets.empty()) return false;

  const auto has_same = [&](const auto & ll) { return ll.id() == target_lane.id(); };
  return std::find_if(lanelets.begin(), lanelets.end(), has_same) != lanelets.end();
}

bool isSamePoint(const geometry_msgs::msg::Point & point1, const geometry_msgs::msg::Point & point2)
{
  constexpr double epsilon = 1e-3;
  return std::abs(point1.x - point2.x) < epsilon && std::abs(point1.y - point2.y) < epsilon;
}

geometry_msgs::msg::Point calcLongitudinalOffsetStartPoint(
  const std::vector<geometry_msgs::msg::Point> & points, const geometry_msgs::msg::Pose & pose,
  const size_t nearest_segment_idx, const double offset)
{
  const double offset_length = autoware::motion_utils::calcLongitudinalOffsetToSegment(
    points, nearest_segment_idx, pose.position);
  const auto offset_point = autoware::motion_utils::calcLongitudinalOffsetPoint(
    points, nearest_segment_idx, offset_length + offset);

  return offset_point ? offset_point.value() : points.at(nearest_segment_idx);
}

geometry_msgs::msg::Point calcLongitudinalOffsetGoalPoint(
  const std::vector<geometry_msgs::msg::Point> & points, const geometry_msgs::msg::Pose & pose,
  const size_t nearest_segment_idx, const double offset)
{
  const double offset_length = autoware::motion_utils::calcLongitudinalOffsetToSegment(
    points, nearest_segment_idx, pose.position);
  const auto offset_point = autoware::motion_utils::calcLongitudinalOffsetPoint(
    points, nearest_segment_idx, offset_length + offset);

  if (offset_point) {
    return *offset_point;
  }
  // When the requested lookahead exceeds the remaining bound, use its mapped endpoint.
  const double remaining_length = autoware::motion_utils::calcSignedArcLength(
    points, nearest_segment_idx, points.size() - 1);
  if (offset_length + offset > remaining_length) {
    return points.back();
  }
  return points.at(nearest_segment_idx + 1);
}

std::vector<lanelet::ConstPoint3d> extractBoundFromPolygon(
  const lanelet::ConstPolygon3d & polygon, const size_t start_idx, const size_t end_idx,
  const bool clockwise)
{
  std::vector<lanelet::ConstPoint3d> ret{};

  for (size_t i = start_idx; i != end_idx; i = clockwise ? i + 1 : i - 1) {
    ret.push_back(polygon[i]);

    if (i + 1 == polygon.size() && clockwise) {
      if (end_idx == 0) {
        ret.push_back(polygon[end_idx]);
        return ret;
      }
      i = 0;
      ret.push_back(polygon[i]);
      continue;
    }

    if (i == 0 && !clockwise) {
      if (end_idx == polygon.size() - 1) {
        ret.push_back(polygon[end_idx]);
        return ret;
      }
      i = polygon.size() - 1;
      ret.push_back(polygon[i]);
      continue;
    }
  }

  ret.push_back(polygon[end_idx]);

  return ret;
}
}  // namespace

namespace autoware::behavior_path_planner::utils::drivable_area_processing
{
std::optional<std::pair<size_t, geometry_msgs::msg::Point>> intersectBound(
  const geometry_msgs::msg::Point & p1, const geometry_msgs::msg::Point & p2,
  const std::vector<geometry_msgs::msg::Point> & bound, const size_t seg_idx1,
  const size_t seg_idx2)
{
  const size_t start_idx =
    static_cast<size_t>(std::max(0, static_cast<int>(std::min(seg_idx1, seg_idx2)) - 5));
  const size_t end_idx = static_cast<size_t>(std::min(
    static_cast<int>(bound.size()) - 1, static_cast<int>(std::max(seg_idx1, seg_idx2)) + 1 + 5));
  for (int i = start_idx; i < static_cast<int>(end_idx); ++i) {
    const auto intersect_point = autoware_utils::intersect(p1, p2, bound.at(i), bound.at(i + 1));
    if (intersect_point) {
      std::pair<size_t, geometry_msgs::msg::Point> result;
      result.first = static_cast<size_t>(i);
      result.second = *intersect_point;
      return result;
    }
  }
  return std::nullopt;
}

double calcSquaredDistanceFromPointToSegment(
  const geometry_msgs::msg::Point & segment_start_point,
  const geometry_msgs::msg::Point & segment_end_point,
  const geometry_msgs::msg::Point & target_point)
{
  using autoware_utils::calc_squared_distance2d;

  const auto & a = segment_start_point;
  const auto & b = segment_end_point;
  const auto & p = target_point;

  const double dot_val = (b.x - a.x) * (p.x - a.x) + (b.y - a.y) * (p.y - a.y);
  const double squared_segment_length = calc_squared_distance2d(a, b);
  if (0 <= dot_val && dot_val <= squared_segment_length) {
    return calc_squared_distance2d(p, a) - dot_val * dot_val / squared_segment_length;
  }

  // target_point is outside the segment.
  return std::min(calc_squared_distance2d(a, p), calc_squared_distance2d(b, p));
}

PolygonPoint transformBoundFrenetCoordinate(
  const std::vector<geometry_msgs::msg::Point> & bound_points,
  const geometry_msgs::msg::Point & target_point)
{
  // NOTE: findNearestSegmentIndex cannot be used since a bound's interval is sometimes too large to
  // find wrong nearest index.
  // Same first-minimum semantics as std::min_element, without a
  // temporary vector per polygon vertex. Preserve the first NaN as well.
  size_t min_dist_seg_idx = 0;
  double best = 0.;
  for (size_t i = 0; i < bound_points.size() - 1; ++i) {
    const double d = calcSquaredDistanceFromPointToSegment(
      bound_points.at(i), bound_points.at(i + 1), target_point);
    if (!i || d < best) {
      best = d;
      min_dist_seg_idx = i;
    }
  }
  const double lon_dist_to_segment = autoware::motion_utils::calcLongitudinalOffsetToSegment(
    bound_points, min_dist_seg_idx, target_point);
  const double lat_dist_to_segment =
    autoware::motion_utils::calcLateralOffset(bound_points, target_point, min_dist_seg_idx);
  return PolygonPoint{target_point, min_dist_seg_idx, lon_dist_to_segment, lat_dist_to_segment};
}

std::vector<PolygonPoint> generatePolygonInsideBounds(
  const std::vector<Point> & bound, const std::vector<Point> & edge_points,
  const bool is_object_right)
{
  constexpr double invalid_lat_dist_to_bound = 10.0;

  std::vector<PolygonPoint> full_polygon;
  for (const auto & edge_point : edge_points) {
    const auto polygon_point = transformBoundFrenetCoordinate(bound, edge_point);

    // check lat dist for U-turn roads.
    if (
      (is_object_right && invalid_lat_dist_to_bound < polygon_point.lat_dist_to_bound) ||
      (!is_object_right && polygon_point.lat_dist_to_bound < -invalid_lat_dist_to_bound)) {
      return {};
    }
    full_polygon.push_back(polygon_point);
  }

  // 1. check the case where the polygon intersects the bound
  std::vector<PolygonPoint> inside_poly;
  bool has_intersection = false;  // NOTE: between obstacle polygon and bound
  for (int i = 0; i < static_cast<int>(full_polygon.size()); ++i) {
    const auto & curr_poly = full_polygon.at(i);
    const auto & prev_poly = full_polygon.at(i == 0 ? full_polygon.size() - 1 : i - 1);

    const bool is_curr_outside = curr_poly.is_outside_bounds(is_object_right);
    const bool is_prev_outside = prev_poly.is_outside_bounds(is_object_right);

    if (is_curr_outside && is_prev_outside) {
      continue;
    }
    if (!is_curr_outside && !is_prev_outside) {
      inside_poly.push_back(curr_poly);
      continue;
    }

    const auto intersection = intersectBound(
      prev_poly.point, curr_poly.point, bound, prev_poly.bound_seg_idx, curr_poly.bound_seg_idx);
    if (!intersection) {
      continue;
    }
    const double lon_dist = autoware::motion_utils::calcLongitudinalOffsetToSegment(
      bound, intersection->first, intersection->second);
    const auto intersect_point =
      PolygonPoint{intersection->second, intersection->first, lon_dist, 0.0};
    has_intersection = true;

    if (is_prev_outside && !is_curr_outside) {
      inside_poly.push_back(intersect_point);
      inside_poly.push_back(curr_poly);
      continue;
    }
    // Here is if (!is_prev_outside && is_curr_outside).
    inside_poly.push_back(prev_poly);
    inside_poly.push_back(intersect_point);
  }
  if (has_intersection) {
    return inside_poly;
  }

  // 2. check the case where the polygon does not intersect the bound
  const bool is_polygon_fully_inside_bounds = [&]() {
    for (const auto & curr_poly : full_polygon) {
      const bool is_curr_outside = curr_poly.is_outside_bounds(is_object_right);
      if (is_curr_outside) {
        return false;
      }
    }
    return true;
  }();
  if (is_polygon_fully_inside_bounds) {
    return full_polygon;
  }

  return std::vector<PolygonPoint>{};
}

std::vector<geometry_msgs::msg::Point> convertToGeometryPoints(
  const std::vector<PolygonPoint> & polygon_points)
{
  std::vector<geometry_msgs::msg::Point> points;
  points.reserve(polygon_points.size());

  for (const auto & polygon_point : polygon_points) {
    points.push_back(polygon_point.point);
  }
  return points;
}

// NOTE: See the PR's figure. https://github.com/autowarefoundation/autoware_universe/pull/2880
std::vector<PolygonPoint> concatenateTwoPolygons(
  const std::vector<PolygonPoint> & front_polygon, const std::vector<PolygonPoint> & back_polygon,
  const std::vector<Point> & bound)
{
  const auto make_unique_polygon = [&](const auto & polygon) {
    std::vector<PolygonPoint> unique_polygon;
    for (const auto & point : polygon) {
      if (!unique_polygon.empty() && isSamePoint(unique_polygon.back().point, point.point)) {
        continue;
      }
      unique_polygon.push_back(point);
    }
    return unique_polygon;
  };
  const auto unique_front_polygon = make_unique_polygon(front_polygon);
  const auto unique_back_polygon = make_unique_polygon(back_polygon);

  // At first, the front polygon is the outside polygon
  bool is_front_polygon_outside = true;
  size_t before_outside_idx = 0;

  const auto get_out_poly = [&]() {
    return is_front_polygon_outside ? unique_front_polygon : unique_back_polygon;
  };
  const auto get_in_poly = [&]() {
    return is_front_polygon_outside ? unique_back_polygon : unique_front_polygon;
  };

  // NOTE: Polygon points is assumed to be clock-wise.
  std::vector<PolygonPoint> concatenated_polygon;
  // NOTE: Maximum number of loop is set to avoid infinity loop calculation just in case.
  const size_t max_loop_num = (unique_front_polygon.size() + unique_back_polygon.size()) * 2;
  for (size_t loop_idx = 0; loop_idx < max_loop_num; ++loop_idx) {
    concatenated_polygon.push_back(get_out_poly().at(before_outside_idx));
    if (before_outside_idx == get_out_poly().size() - 1) {
      break;
    }
    const size_t curr_idx = before_outside_idx;
    const size_t next_idx = before_outside_idx + 1;

    // NOTE: Two polygons may have two intersection points. Therefore the closest intersection
    //       point is used.
    std::optional<size_t> closest_idx = std::nullopt;
    double min_dist_to_intersection = std::numeric_limits<double>::max();
    PolygonPoint closest_intersect_point;
    for (size_t i = 0; i < get_in_poly().size() - 1; ++i) {
      const auto intersection = autoware_utils::intersect(
        get_out_poly().at(curr_idx).point, get_out_poly().at(next_idx).point,
        get_in_poly().at(i).point, get_in_poly().at(i + 1).point);
      if (!intersection) {
        continue;
      }
      if (
        isSamePoint(get_out_poly().at(curr_idx).point, get_in_poly().at(i).point) ||
        isSamePoint(get_out_poly().at(curr_idx).point, get_in_poly().at(i + 1).point) ||
        isSamePoint(get_out_poly().at(next_idx).point, get_in_poly().at(i).point) ||
        isSamePoint(get_out_poly().at(next_idx).point, get_in_poly().at(i + 1).point)) {
        // NOTE: If the segments shares one point, the while loop will not end.
        continue;
      }

      const auto intersect_point = transformBoundFrenetCoordinate(bound, *intersection);
      const double dist_to_intersection =
        autoware_utils::calc_distance2d(get_out_poly().at(curr_idx).point, *intersection);
      if (dist_to_intersection < min_dist_to_intersection) {
        closest_idx = i;
        min_dist_to_intersection = dist_to_intersection;
        closest_intersect_point = intersect_point;
      }
    }

    if (closest_idx) {
      before_outside_idx = *closest_idx;
      concatenated_polygon.push_back(closest_intersect_point);
      is_front_polygon_outside = !is_front_polygon_outside;
    }

    before_outside_idx += 1;

    if (loop_idx == max_loop_num - 1) {
      return front_polygon;
    }
  }

  return concatenated_polygon;
}

std::vector<std::vector<PolygonPoint>> concatenatePolygons(
  const std::vector<std::vector<PolygonPoint>> & polygons, const std::vector<Point> & bound)
{
  auto unique_polygons = polygons;

  while (rclcpp::ok()) {
    bool is_updated = false;

    for (size_t i = 0; i < unique_polygons.size(); ++i) {
      for (size_t j = 0; j < i; ++j) {
        const auto & p1 = unique_polygons.at(i);
        const auto & p2 = unique_polygons.at(j);

        // if p1 and p2 overlaps
        if (p1.back().is_after(p2.front()) && p2.back().is_after(p1.front())) {
          is_updated = true;

          const auto concatenated_polygon = [&]() {
            if (p2.front().is_after(p1.front())) {
              return concatenateTwoPolygons(p1, p2, bound);
            }
            return concatenateTwoPolygons(p2, p1, bound);
          }();

          // NOTE: remove i's element first since is larger than j.
          unique_polygons.erase(unique_polygons.begin() + i);
          unique_polygons.erase(unique_polygons.begin() + j);

          unique_polygons.push_back(concatenated_polygon);
          break;
        }
      }
      if (is_updated) {
        break;
      }
    }

    if (!is_updated) {
      break;
    }
  }
  return unique_polygons;
}

std::vector<PolygonPoint> getPolygonPointsInsideBounds(
  const std::vector<Point> & bound, const std::vector<Point> & edge_points,
  const bool is_object_right)
{
  // NOTE: Polygon is defined at lest by three points.
  if (edge_points.size() < 3) {
    return std::vector<PolygonPoint>();
  }

  // convert to vector of PolygonPoint
  const auto inside_polygon = [&]() {
    auto tmp_polygon = generatePolygonInsideBounds(bound, edge_points, is_object_right);

    // In order to make the order of points the same as the order of lon_dist_to_segment.
    // The order of points is clockwise.
    if (!is_object_right) {
      std::reverse(tmp_polygon.begin(), tmp_polygon.end());
    }
    return tmp_polygon;
  }();
  if (inside_polygon.empty()) {
    return std::vector<PolygonPoint>();
  }

  // search start and end index by longitudinal distance
  std::vector<int> polygon_indices(inside_polygon.size());
  std::iota(polygon_indices.begin(), polygon_indices.end(), 0);
  std::sort(polygon_indices.begin(), polygon_indices.end(), [&](int i1, int i2) {
    return inside_polygon.at(i2).is_after(inside_polygon.at(i1));
  });
  const int start_idx = polygon_indices.front();
  const int end_idx = polygon_indices.back();

  // calculate valid inside polygon
  std::vector<PolygonPoint> valid_inside_polygon;
  for (int i = 0; i < (end_idx - start_idx + static_cast<int>(polygon_indices.size())) %
                          static_cast<int>(polygon_indices.size()) +
                        1;
       ++i) {
    const int poly_idx = (start_idx + i) % static_cast<int>(inside_polygon.size());
    valid_inside_polygon.push_back(inside_polygon.at(poly_idx));
  }

  // add start and end points projected to bound if necessary
  if (inside_polygon.at(start_idx).lat_dist_to_bound != 0.0) {  // not on bound
    auto start_point = inside_polygon.at(start_idx);
    const auto start_point_on_bound = autoware::motion_utils::calcLongitudinalOffsetPoint(
      bound, start_point.bound_seg_idx, start_point.lon_dist_to_segment);
    if (start_point_on_bound) {
      start_point.point = start_point_on_bound.value();
      valid_inside_polygon.insert(valid_inside_polygon.begin(), start_point);
    }
  }
  if (inside_polygon.at(end_idx).lat_dist_to_bound != 0.0) {  // not on bound
    auto end_point = inside_polygon.at(end_idx);
    const auto end_point_on_bound = autoware::motion_utils::calcLongitudinalOffsetPoint(
      bound, end_point.bound_seg_idx, end_point.lon_dist_to_segment);
    if (end_point_on_bound) {
      end_point.point = end_point_on_bound.value();
      valid_inside_polygon.insert(valid_inside_polygon.end(), end_point);
    }
  }
  return valid_inside_polygon;
}

std::vector<Point> updateBoundary(
  const std::vector<Point> & original_bound,
  const std::vector<std::vector<PolygonPoint>> & sorted_polygons)
{
  if (sorted_polygons.empty()) {
    return original_bound;
  }

  auto reversed_polygons = sorted_polygons;
  std::reverse(reversed_polygons.begin(), reversed_polygons.end());

  auto updated_bound = original_bound;
  // Keep all original indices valid while applying obstacles from far to near.
  // Equal XYZ values alone do not identify a vertex from the original bank.
  struct Origin {
    size_t road_index;
    bool clip_start;
    bool clip_end;
  };
  const size_t clip = original_bound.size();
  std::vector<Origin> origin;
  origin.reserve(clip);
  for (size_t i = 0; i < clip; ++i) origin.push_back({i, false, false});

  // NOTE: Further obstacle is applied first since a part of the updated_bound is erased.
  for (const auto & polygon : reversed_polygons) {
    if (polygon.empty() || updated_bound.size() < 2U) {
      continue;
    }
    const auto & start_poly = polygon.front();
    const auto & end_poly = polygon.back();
    if (
      start_poly.bound_seg_idx >= updated_bound.size() - 1U ||
      end_poly.bound_seg_idx >= updated_bound.size()) {
      continue;
    }

    const double front_offset = autoware::motion_utils::calcLongitudinalOffsetToSegment(
      updated_bound, start_poly.bound_seg_idx, start_poly.point);

    const size_t removed_start_idx =
      0 < front_offset ? start_poly.bound_seg_idx + 1 : start_poly.bound_seg_idx;
    const size_t removed_end_idx = end_poly.bound_seg_idx;

    // If both projections lie in order on a single segment there is no original
    // vertex between them. The erase range [i+1, i+1) is valid: insert only.
    // Validate the offsets against the live segment, including earlier insertions.
    const auto insert_only = [&]() {
      if (start_poly.bound_seg_idx != end_poly.bound_seg_idx || !(front_offset > 0.0)) {
        return false;
      }
      const auto & a = updated_bound.at(start_poly.bound_seg_idx);
      const auto & b = updated_bound.at(start_poly.bound_seg_idx + 1U);
      const auto end_offset = autoware::motion_utils::calcLongitudinalOffsetToSegment(
        updated_bound, end_poly.bound_seg_idx, end_poly.point);
      const auto length = std::hypot(b.x - a.x, b.y - a.y);
      return std::isfinite(length) && end_offset > front_offset && end_offset <= length;
    }();
    // Preserve rejection of invalid, out-of-range and reversed intervals.
    if (
      removed_start_idx >= updated_bound.size() || removed_end_idx >= updated_bound.size() ||
      (removed_start_idx > removed_end_idx && !insert_only)) {
      auto clock{rclcpp::Clock{RCL_ROS_TIME}};
      RCLCPP_WARN_STREAM_THROTTLE(
        rclcpp::get_logger("behavior_path_planner").get_child("utils"), clock, 5000,
        "Invalid erase indices: start_idx=" << removed_start_idx << ", end_idx=" << removed_end_idx
                                            << ", vector_size=" << updated_bound.size()
                                            << ". Skipping this polygon.");
      continue;
    }

    updated_bound.erase(
      updated_bound.begin() + removed_start_idx, updated_bound.begin() + removed_end_idx + 1);

    const auto obj_points = convertToGeometryPoints(polygon);
    updated_bound.insert(
      updated_bound.begin() + removed_start_idx, obj_points.begin(), obj_points.end());
    origin.erase(origin.begin() + removed_start_idx, origin.begin() + removed_end_idx + 1);
    origin.insert(origin.begin() + removed_start_idx, obj_points.size(), Origin{clip, false, false});
    origin[removed_start_idx].clip_start = true;
    origin[removed_start_idx + obj_points.size() - 1].clip_end = true;
  }

  // A projection past its indexed segment can leave the boundary retracing
  // a few millimetres. Only the road vertex B at a clip joint may be removed.
  // Test the original geometry, never a chord across two obstacle contours.
  std::vector<size_t> folded;
  for (size_t i = 1; i + 1 < origin.size(); ++i) {
    const auto b = origin[i].road_index;
    if (b == clip) continue;
    const auto retraces = [&](size_t ia, size_t ic) {
      const auto c = origin[ic].road_index;
      return c < clip && ((ic > i && c == b + 1) || (ic < i && b == c + 1)) &&
             c_car::clip_seam::retracesOriginal(
               updated_bound[ia], updated_bound[i], updated_bound[ic],
               original_bound[b], original_bound[c]);
    };
    if ((origin[i - 1].clip_end && retraces(i - 1, i + 1)) ||
        (origin[i + 1].clip_start && retraces(i + 1, i - 1))) {
      folded.push_back(i);
    }
  }
  for (size_t n = folded.size(); n > 0; --n) {
    const size_t i = folded[n - 1];
    // Never merge competing edits across the same pair of road vertices.
    if ((n > 1 && folded[n - 2] + 1 == i) || (n < folded.size() && i + 1 == folded[n])) continue;
    updated_bound.erase(updated_bound.begin() + i);
  }
  return updated_bound;
}

}  // namespace autoware::behavior_path_planner::utils::drivable_area_processing

namespace autoware::behavior_path_planner::utils
{
std::optional<size_t> getOverlappedLaneletId(const std::vector<DrivableLanes> & lanes)
{
  auto overlaps = [](const DrivableLanes & lanes, const DrivableLanes & target_lanes) {
    const auto lanelets = utils::transformToLanelets(lanes);
    const auto target_lanelets = utils::transformToLanelets(target_lanes);

    for (const auto & lanelet : lanelets) {
      for (const auto & target_lanelet : target_lanelets) {
        std::vector<Polygon2d> intersections{};
        boost::geometry::intersection(
          toPolygon2d(lanelet), toPolygon2d(target_lanelet), intersections);

        for (const auto & polygon : intersections) {
          if (boost::geometry::area(polygon) > 1e-3) {
            return true;
          }
        }
      }
    }

    // No overlapping
    return false;
  };

  if (lanes.size() <= 2) {
    return {};
  }

  for (size_t i = 0; i < lanes.size() - 2; ++i) {
    for (size_t j = i + 2; j < lanes.size(); ++j) {
      if (overlaps(lanes.at(i), lanes.at(j))) {
        return j;
      }
    }
  }

  return {};
}

std::vector<DrivableLanes> cutOverlappedLanes(
  PathWithLaneId & path, const std::vector<DrivableLanes> & lanes)
{
  const auto overlapped_lanelet_idx = getOverlappedLaneletId(lanes);
  if (!overlapped_lanelet_idx) {
    return lanes;
  }

  std::vector<DrivableLanes> shorten_lanes{lanes.begin(), lanes.begin() + *overlapped_lanelet_idx};
  const auto shorten_lanelets = utils::transformToLanelets(shorten_lanes);

  const auto original_points = path.points;

  path.points.clear();

  const auto has_same_id_lane = [](const auto & lanelet, const auto & p) {
    return std::any_of(p.lane_ids.begin(), p.lane_ids.end(), [&lanelet](const auto id) {
      return lanelet.id() == id;
    });
  };

  const auto has_same_id_lanes = [&has_same_id_lane](const auto & lanelets, const auto & p) {
    return std::any_of(
      lanelets.begin(), lanelets.end(),
      [&has_same_id_lane, &p](const auto & lanelet) { return has_same_id_lane(lanelet, p); });
  };

  const auto is_point_in_drivable_lanes = [&has_same_id_lane, &has_same_id_lanes](
                                            const auto & lanes, const auto & p) {
    if (has_same_id_lane(lanes.right_lane, p)) {
      return true;
    }
    // check left lane
    if (has_same_id_lane(lanes.left_lane, p)) {
      return true;
    }
    // check middle lanes
    if (has_same_id_lanes(lanes.middle_lanes, p)) {
      return true;
    }
    return false;
  };

  // Step1. find first path point within drivable lanes
  size_t start_point_idx = original_points.size();

  for (size_t i = 0; i < original_points.size(); ++i) {
    const bool first_path_point_in_drivable_lane_found = std::any_of(
      shorten_lanes.begin(), shorten_lanes.end(),
      [&is_point_in_drivable_lanes, &original_points, i](const auto & lanes) {
        return is_point_in_drivable_lanes(lanes, original_points.at(i));
      });
    if (first_path_point_in_drivable_lane_found) {
      start_point_idx = i;
      break;
    }
  }

  // Step2. pick up only path points within drivable lanes
  std::set<size_t> path_point_indices;
  for (const auto & drivable_lanes : shorten_lanes) {
    for (size_t i = start_point_idx; i < original_points.size(); ++i) {
      const auto & p = original_points.at(i);
      if (is_point_in_drivable_lanes(drivable_lanes, p) && path_point_indices.count(i) == 0) {
        path.points.push_back(p);
        path_point_indices.insert(i);
        continue;
      }
      start_point_idx = i;
      break;
    }
  }

  return shorten_lanes;
}

std::vector<DrivableLanes> generateDrivableLanes(const lanelet::ConstLanelets & lanelets)
{
  std::vector<DrivableLanes> drivable_lanes(lanelets.size());
  for (size_t i = 0; i < lanelets.size(); ++i) {
    drivable_lanes.at(i).left_lane = lanelets.at(i);
    drivable_lanes.at(i).right_lane = lanelets.at(i);
  }
  return drivable_lanes;
}

std::vector<DrivableLanes> generateDrivableLanesWithShoulderLanes(
  const lanelet::ConstLanelets & current_lanes, const lanelet::ConstLanelets & shoulder_lanes)
{
  std::vector<DrivableLanes> drivable_lanes;
  for (const auto & current_lane : current_lanes) {
    DrivableLanes drivable_lane;

    const auto right_lane = utils::getRightLanelet(current_lane, shoulder_lanes);
    const auto left_lane = utils::getLeftLanelet(current_lane, shoulder_lanes);

    if (right_lane && left_lane) {
      drivable_lane.right_lane = *right_lane;
      drivable_lane.left_lane = *left_lane;
      drivable_lane.middle_lanes.push_back(current_lane);
    } else if (right_lane) {
      drivable_lane.right_lane = *right_lane;
      drivable_lane.left_lane = current_lane;
    } else if (left_lane) {
      drivable_lane.right_lane = current_lane;
      drivable_lane.left_lane = *left_lane;
    } else {
      drivable_lane.right_lane = current_lane;
      drivable_lane.left_lane = current_lane;
    }

    drivable_lanes.push_back(drivable_lane);
  }

  return drivable_lanes;
}

std::vector<DrivableLanes> getNonOverlappingExpandedLanes(
  PathWithLaneId & path, const std::vector<DrivableLanes> & lanes,
  const DrivableAreaExpansionParameters & parameters)
{
  const auto shorten_lanes = cutOverlappedLanes(path, lanes);
  return utils::expandLanelets(
    shorten_lanes, parameters.drivable_area_left_bound_offset,
    parameters.drivable_area_right_bound_offset, parameters.drivable_area_types_to_skip);
}

static std::pair<std::vector<Point>, bool> prepareBound(
  const std::shared_ptr<const PlannerData> planner_data, const std::vector<DrivableLanes> & drivable_lanes,
  bool expand_hatched, bool expand_intersections, bool expand_freespace, bool is_left);

// A shared longitudinal coordinate is available when both boundaries are sampled at the
// same cross-sections of a single directed Lanelet cycle. Preserve any independently
// expanded geometry by requiring a point-for-point match with the prepared boundaries.
static std::optional<std::vector<Point>> cycleCenterline(
  const std::vector<DrivableLanes> & lanes, const PlannerData & data,
  const std::vector<Point> & left, const std::vector<Point> & right)
{
  if (lanes.empty() || left.size() < 4 || left.size() != right.size() ||
      !isSamePoint(left.front(), left.back()) || !isSamePoint(right.front(), right.back())) {
    return std::nullopt;
  }
  std::vector<Point> center;
  std::set<lanelet::Id> visited;
  for (size_t i = 0; i < lanes.size(); ++i) {
    // expandLanelets may create new bound objects and omit the custom centerline;
    // the regulator-backed directed graph and endpoint IDs belong to the original map.
    const auto & map = data.route_handler->getLaneletMapPtr();
    const auto lane_id = lanes[i].left_lane.id();
    const auto next_id = lanes[(i + 1) % lanes.size()].left_lane.id();
    if (!map || !map->laneletLayer.exists(lane_id) || !map->laneletLayer.exists(next_id)) {
      return std::nullopt;
    }
    const auto lane = data.route_handler->getLaneletsFromId(lane_id);
    const auto next = data.route_handler->getLaneletsFromId(next_id);
    if (lane.id() != lanes[i].right_lane.id() || !lanes[i].middle_lanes.empty() ||
        !visited.insert(lane.id()).second) return std::nullopt;
    const auto l = lane.leftBound3d();
    const auto r = lane.rightBound3d();
    if (l.size() < 2 || l.size() != r.size() ||
        l.back().id() != next.leftBound3d().front().id() ||
        r.back().id() != next.rightBound3d().front().id() ||
        !checkHasSameLane(data.route_handler->getNextLanelets(lane), next)) return std::nullopt;
    for (size_t j = i == 0 ? 0 : 1; j < l.size(); ++j) {
      const auto k = center.size();
      if (k >= left.size() ||
          !isSamePoint(left[k], lanelet::utils::conversion::toGeomMsgPt(l[j])) ||
          !isSamePoint(right[k], lanelet::utils::conversion::toGeomMsgPt(r[j]))) return std::nullopt;
      Point point;
      point.x = (left[k].x + right[k].x) * 0.5;
      point.y = (left[k].y + right[k].y) * 0.5;
      point.z = (left[k].z + right[k].z) * 0.5;
      center.push_back(point);
    }
  }
  if (center.size() != left.size()) return std::nullopt;
  // Equal counts do not alone identify corresponding cross-sections. Check the
  // left-to-right direction and near-normality against the directed midpoint path.
  const auto n = center.size() - 1;
  const double max_skew = std::sin(5.0 * M_PI / 180.0);
  for (size_t k = 0; k < n; ++k) {
    const auto & a = center[(k + n - 1) % n];
    const auto & b = center[(k + 1) % n];
    const double dx = b.x - a.x, dy = b.y - a.y;
    const double wx = left[k].x - right[k].x, wy = left[k].y - right[k].y;
    if (dx * wy - dy * wx <= 0.0 ||
        std::abs(dx * wx + dy * wy) > max_skew * std::hypot(dx, dy) * std::hypot(wx, wy)) {
      return std::nullopt;
    }
  }
  return center;
}

// A geometrically valid polygon can still describe the wrong part of a directed
// loop: independently clipping one bank may select the short backwards arc. Compare
// both banks with the requested path using the same midpoint arc coordinate. This
// also leaves valid two-point straight sections unchanged.
static bool cycleBoundCoversPath(
  const std::vector<Point> & center, const PathWithLaneId::_points_type & poses,
  const std::vector<Point> & original, const std::vector<Point> & clipped)
{
  if (poses.size() < 2 || clipped.size() < 2 || original.size() != center.size()) return false;
  std::vector<double> arc{0.0};
  for (size_t i = 1; i < center.size(); ++i) {
    const double ds = autoware_utils::calc_distance2d(center[i - 1], center[i]);
    if (ds < 1e-6) return false;
    arc.push_back(arc.back() + ds);
  }
  const double length = arc.back();
  const auto station = [&](const Point & point, const std::vector<Point> & reference,
                           const std::optional<double> yaw = std::nullopt) {
    double best_distance = std::numeric_limits<double>::infinity();
    double result = std::numeric_limits<double>::quiet_NaN();
    for (size_t i = 0; i + 1 < reference.size(); ++i) {
      const double dx = reference[i + 1].x - reference[i].x;
      const double dy = reference[i + 1].y - reference[i].y;
      const double norm = dx * dx + dy * dy;
      if (norm < 1e-12 || (yaw && dx * std::cos(*yaw) + dy * std::sin(*yaw) <= 0.0)) continue;
      const double x = point.x - reference[i].x, y = point.y - reference[i].y;
      const double t = std::clamp((x * dx + y * dy) / norm, 0.0, 1.0);
      const double distance = (x - t * dx) * (x - t * dx) + (y - t * dy) * (y - t * dy);
      if (distance < best_distance) {
        best_distance = distance;
        result = arc[i] + t * (arc[i + 1] - arc[i]);
      }
    }
    return result;
  };
  const double first = station(clipped.front(), original);
  double previous = first, available = 0.0;
  for (size_t i = 1; i < clipped.size(); ++i) {
    const double next = station(clipped[i], original);
    const double delta = std::remainder(next - previous, length);
    if (!std::isfinite(delta) || delta < -1e-3) return false;
    available += delta;
    previous = next;
  }
  const double path_first = station(
    poses.front().point.pose.position, center, tf2::getYaw(poses.front().point.pose.orientation));
  double required = std::remainder(path_first - first, length);
  if (!std::isfinite(required) || required < -1e-3) return false;
  previous = path_first;
  for (size_t i = 1; i < poses.size(); ++i) {
    const double next = station(
      poses[i].point.pose.position, center, tf2::getYaw(poses[i].point.pose.orientation));
    const double delta = std::remainder(next - previous, length);
    if (!std::isfinite(delta) || delta < -1e-3) return false;
    required += delta;
    previous = next;
  }
  return required <= available + 1e-3;
}

// Clip both bounds at identical cross-sections, following the actual sequence of path
// poses through the seam. An annular full lap cannot be encoded as a single simple strip.
static bool clipCycleBounds(
  const std::vector<Point> & center, const PathWithLaneId::_points_type & poses,
  const double vehicle_length, const double front_offset,
  std::vector<Point> & left, std::vector<Point> & right,
  const Pose * ego_pose = nullptr, const double vehicle_width = 0.0)
{
  if (poses.size() < 2) return false;
  std::vector<double> arc{0.0};
  for (size_t i = 1; i < center.size(); ++i) {
    const double ds = autoware_utils::calc_distance2d(center[i - 1], center[i]);
    if (ds < 1e-6) return false;
    arc.push_back(arc.back() + ds);
  }
  const double length = arc.back();
  auto station = [&](const auto & pose) {
    const double yaw = tf2::getYaw(pose.orientation);
    const double hx = std::cos(yaw), hy = std::sin(yaw);
    double best_distance_sq = std::numeric_limits<double>::infinity();
    double best_station = std::numeric_limits<double>::quiet_NaN();
    for (size_t k = 0; k + 1 < center.size(); ++k) {
      const double dx = center[k + 1].x - center[k].x, dy = center[k + 1].y - center[k].y;
      if (dx * hx + dy * hy <= 0.0) continue;
      const double x = pose.position.x - center[k].x, y = pose.position.y - center[k].y;
      const double ds = arc[k + 1] - arc[k];
      const double t = std::clamp((x * dx + y * dy) / (ds * ds), 0.0, 1.0);
      const double ex = x - t * dx, ey = y - t * dy;
      const double d2 = ex * ex + ey * ey;
      if (d2 < best_distance_sq) {
        best_distance_sq = d2;
        best_station = arc[k] + t * ds;
      }
    }
    return best_station;
  };
  const double start = station(poses.front().point.pose);
  if (!std::isfinite(start)) return false;
  double previous = start, span = 0.0;
  for (size_t i = 1; i < poses.size(); ++i) {
    const double current = station(poses[i].point.pose);
    const double delta = std::remainder(current - previous, length);
    if (delta < -1e-3 || !std::isfinite(delta)) return false;
    span += delta;
    previous = current;
  }
  // Leave an open cut outside the requested path. Reserve the vehicle's front
  // overhang before adding optional pre-start and post-goal extensions.
  constexpr double cut_gap = 0.02;
  const double spare = length - span - cut_gap;
  if (span <= 0.0 || spare <= 0.0) return false;
  double lead_in = std::min(0.5, std::max(0.0, spare - front_offset));
  double required_lead_out = front_offset;
  if (ego_pose) {
    // A path can start less than a rear overhang behind the measured ego pose.
    // Reserve the projected *whole body*, not just base_link, before cutting the
    // cycle. These are longitudinal margins; lateral clearance remains unchanged
    // and is still checked by path_optimizer against its configured tolerance.
    lead_in = 0.5;
    const double rear = front_offset - vehicle_length;
    constexpr double longitudinal_clearance = 0.05;
    for (const double longitudinal : {rear, front_offset}) {
      for (const double lateral : {-vehicle_width * 0.5, vehicle_width * 0.5}) {
        const auto corner = [&](const Pose & pose) {
          auto out = pose;
          const double yaw = tf2::getYaw(pose.orientation);
          out.position.x += longitudinal * std::cos(yaw) - lateral * std::sin(yaw);
          out.position.y += longitudinal * std::sin(yaw) + lateral * std::cos(yaw);
          return station(out);
        };
        const double ego_corner = std::remainder(corner(*ego_pose) - start, length);
        const double goal_corner = std::remainder(
          corner(poses.back().point.pose) - previous, length);
        if (!std::isfinite(ego_corner) || !std::isfinite(goal_corner)) return false;
        lead_in = std::max(lead_in, longitudinal_clearance - ego_corner);
        required_lead_out = std::max(required_lead_out, goal_corner + longitudinal_clearance);
      }
    }
    if (lead_in + required_lead_out > spare) return false;
  }
  // A finite near-full lap ends close behind its own start. Extending a whole
  // vehicle length after the goal can bring that end cap back onto the current
  // vehicle. Cover the goal footprint, without adding an unnecessary tail.
  const double lead_out = ego_pose ? required_lead_out : std::max(
    required_lead_out, std::min(vehicle_length, spare - lead_in));
  if (lead_in + lead_out > spare) return false;
  const double first = start >= lead_in ? start - lead_in : start - lead_in + length;
  const double end = first + span + lead_in + lead_out;

  auto clip = [&](const std::vector<Point> & bound) {
    auto at = [&](double s) {
      s = std::fmod(s, length);
      const size_t k = static_cast<size_t>(std::upper_bound(arc.begin(), arc.end(), s) - arc.begin() - 1);
      const double t = (s - arc[k]) / (arc[k + 1] - arc[k]);
      Point p;
      p.x = bound[k].x + t * (bound[k + 1].x - bound[k].x);
      p.y = bound[k].y + t * (bound[k + 1].y - bound[k].y);
      p.z = bound[k].z + t * (bound[k + 1].z - bound[k].z);
      return p;
    };
    std::vector<Point> out{at(first)};
    for (int lap = 0; lap <= 1; ++lap) {
      for (size_t k = 0; k + 1 < arc.size(); ++k) {
        const double s = lap * length + arc[k];
        if (first + 1e-6 < s && s < end - 1e-6) out.push_back(bound[k]);
      }
    }
    out.push_back(at(end));
    return out;
  };
  left = clip(left);
  right = clip(right);
  return true;
}

// On a closed route the two cut indices can straddle the storage seam.
// The expanded banks come from two independent offset curves. Use the directed
// *map* cycle to compute the cut sections, never index an offset by a map index.
static std::optional<std::vector<Point>>
sliceCycleBank(const std::vector<Point> & bank, const std::vector<Point> & raw_left,
               const std::vector<Point> & raw_right, const bool left_side, const double expansion)
{
  if (bank.size() < 4 || !isSamePoint(bank.front(), bank.back()) || raw_left.size() < 2 ||
      raw_right.size() < 2)
    return std::nullopt;
  struct Hit {
    double index;
    Point p;
  };
  const auto hit = [&](const Point & l, const Point & r) -> std::optional<Hit> {
    const double width = std::hypot(l.x - r.x, l.y - r.y);
    if (!(width > 1e-4)) return std::nullopt;
    const double nx = (l.x - r.x) / width, ny = (l.y - r.y) / width;
    const double x = (l.x + r.x) * 0.5, y = (l.y + r.y) * 0.5;
    const auto forward = [&](const Point & p) { return (p.x - x) * ny - (p.y - y) * nx; };
    std::optional<Hit> result;
    for (size_t i = 0; i + 1 < bank.size(); ++i) {
      const auto & a = bank[i];
      const auto & b = bank[i + 1];
      const double lo = forward(a), hi = forward(b);
      // Half-open intervals count a shared vertex once. Reject a return arm.
      if (!(lo <= 0.0 && hi > 0.0 && hi - lo > 1e-10)) continue;
      const double t = -lo / (hi - lo);
      Point p;
      p.x = a.x + t * (b.x - a.x);
      p.y = a.y + t * (b.y - a.y);
      p.z = a.z + t * (b.z - a.z);
      const double radial = ((p.x - x) * nx + (p.y - y) * ny) * (left_side ? 1.0 : -1.0);
      // The bank may be unexpanded where a protected edge type was skipped.
      if (!std::isfinite(radial) || !std::isfinite(p.z) || radial < width * 0.5 - 0.02 ||
          radial > width * 0.5 + std::max(0.0, expansion) + 0.05)
        continue;
      if (result) return std::nullopt;
      result = Hit{static_cast<double>(i) + t, p};
    }
    return result;
  };
  const auto begin = hit(raw_left.front(), raw_right.front());
  const auto end = hit(raw_left.back(), raw_right.back());
  if (!begin || !end || std::abs(begin->index - end->index) < 1e-8) return std::nullopt;
  const size_t period = bank.size() - 1;
  const double last = end->index + (end->index < begin->index ? period : 0);
  std::vector<Point> out{begin->p};
  out.reserve(period + 2);
  for (size_t i = static_cast<size_t>(begin->index) + 1; i < last; ++i) {
    const auto & p = bank[i % period];
    if (!isSamePoint(out.back(), p) && !isSamePoint(end->p, p)) out.push_back(p);
  }
  out.push_back(end->p);
  return out;
}

static bool coversDirectedPath(const PathWithLaneId::_points_type & poses,
                               const std::vector<Point> & left, const std::vector<Point> & right,
                               const Pose & ego)
{
  if (poses.size() < 2 || left.size() < 2 || right.size() < 2) return false;
  autoware_utils::Polygon2d polygon;
  for (const auto & p : left)
    polygon.outer().emplace_back(p.x, p.y);
  for (auto it = right.rbegin(); it != right.rend(); ++it)
    polygon.outer().emplace_back(it->x, it->y);
  boost::geometry::correct(polygon);
  if (!boost::geometry::is_valid(polygon)) return false;
  const auto inside = [&](const Point & p) {
    return boost::geometry::covered_by(autoware_utils::Point2d(p.x, p.y), polygon);
  };
  if (!inside(ego.position)) return false;
  return std::all_of(poses.begin(), poses.end(),
                     [&](const auto & p) { return inside(p.point.pose.position); });
}

// Fixed-goal refinement appends poses at -1.0 and -0.5 m. A last input
// sample between those two stations creates a short, exactly retraced segment.
// Keep all samples, including existing stops. Order only this collinear tail
// on a single lane. Do not alter transitions, reverse motion or the goal.
static void orderOverlappingGoalSamples(PathWithLaneId & path, const Pose & goal)
{
  auto & p = path.points;
  const auto n = p.size();
  if (n < 5 || !isSamePoint(p.back().point.pose.position, goal.position) ||
      p.back().point.longitudinal_velocity_mps != 0.0F)
    return;
  const double yaw = tf2::getYaw(p.back().point.pose.orientation);
  const double hx = std::cos(yaw), hy = std::sin(yaw);
  const auto & end = p.back().point.pose.position;
  const auto dist = [&](size_t i) {
    const auto & q = p[n - i].point.pose.position;
    return (end.x - q.x) * hx + (end.y - q.y) * hy;
  };
  if (!(std::abs(dist(3) - 1.0) < 1e-3 && std::abs(dist(2) - 0.5) < 1e-3 && dist(5) > dist(3) &&
        dist(3) > dist(4) && dist(4) > dist(2)))
    return;
  for (size_t i = 2; i <= 5; ++i) {
    const auto & sample = p[n - i];
    const auto & q = sample.point.pose.position;
    const double heading = tf2::getYaw(sample.point.pose.orientation);
    if (sample.lane_ids != p.back().lane_ids || sample.lane_ids.size() != 1 ||
        !std::isfinite(heading) || !std::isfinite(sample.point.longitudinal_velocity_mps) ||
        sample.point.longitudinal_velocity_mps < 0 ||
        std::abs((end.x - q.x) * hy - (end.y - q.y) * hx) > 1e-3 ||
        std::cos(heading - yaw) * (i == 4 ? -1 : 1) < 0.9999)
      return;
  }
  auto & overlap = p[n - 4].point;
  auto & anchor = p[n - 3].point;
  if (overlap.is_final || anchor.is_final) return;
  // Align the reversed tangent with the forward segment. Preserve the
  // lower limit upstream, including any zero applied by avoidance.
  overlap.pose.orientation = anchor.pose.orientation;
  anchor.longitudinal_velocity_mps =
      std::min(anchor.longitudinal_velocity_mps, overlap.longitudinal_velocity_mps);
  std::swap(p[n - 4], p[n - 3]);
}

// Only for the pre-obstacle corridor. Later clipping must not be undone on
// account of a shifted path or a reference point inside an obstacle.
static bool restoreExpandedCycle(PathWithLaneId & path, const PlannerData & data,
                                 const std::vector<DrivableLanes> & lanes,
                                 const std::vector<Point> & left, const std::vector<Point> & right,
                                 std::vector<Point> & clipped_left,
                                 std::vector<Point> & clipped_right)
{
  const auto & dp = data.drivable_area_expansion_parameters;
  if (lanes.empty() || path.points.size() < 2 ||
      (dp.drivable_area_left_bound_offset <= 0.0 && dp.drivable_area_right_bound_offset <= 0.0) ||
      left.size() < 4 || right.size() < 4 || !isSamePoint(left.front(), left.back()) ||
      !isSamePoint(right.front(), right.back()))
    return true;

  orderOverlappingGoalSamples(path, data.route_handler->getGoalPose());
  const auto & ego = data.self_odometry->pose.pose;
  const auto & params = data.parameters;
  const auto poses = autoware::motion_utils::cropBackwardPoints(
      path.points, ego.position, data.findEgoSegmentIndex(path.points),
      params.backward_path_length + params.input_path_interval);
  if (clipped_left.size() > 2 && clipped_right.size() > 2 &&
      coversDirectedPath(poses, clipped_left, clipped_right, ego))
    return true;

  // Bind the *actual* ordered lane IDs to their mapped geometry and let
  // cycleCenterline check directed connectivity, endpoint IDs, unique lanes,
  // and paired normal cross-sections on that original geometry only.
  std::vector<Point> raw_left, raw_right;
  const auto & map = data.route_handler->getLaneletMapPtr();
  if (!map) return false;
  for (const auto & pair : lanes) {
    const auto id = pair.left_lane.id();
    if (id != pair.right_lane.id() || !pair.middle_lanes.empty() || !map->laneletLayer.exists(id))
      return false;
    const auto ll = data.route_handler->getLaneletsFromId(id);
    const auto l = ll.leftBound3d();
    const auto r = ll.rightBound3d();
    if (l.size() < 2 || l.size() != r.size()) return false;
    for (size_t j = raw_left.empty() ? 0 : 1; j < l.size(); ++j) {
      raw_left.push_back(lanelet::utils::conversion::toGeomMsgPt(l[j]));
      raw_right.push_back(lanelet::utils::conversion::toGeomMsgPt(r[j]));
    }
  }
  const auto center = cycleCenterline(lanes, data, raw_left, raw_right);
  if (!center || !clipCycleBounds(*center, poses, params.vehicle_length, params.base_link2front,
                                  raw_left, raw_right, &ego, params.vehicle_width))
    return false;

  auto l = sliceCycleBank(left, raw_left, raw_right, true, dp.drivable_area_left_bound_offset);
  auto r = sliceCycleBank(right, raw_left, raw_right, false, dp.drivable_area_right_bound_offset);
  if (!l || !r || !coversDirectedPath(poses, *l, *r, ego)) return false;
  clipped_left = std::move(*l);
  clipped_right = std::move(*r);
  return true;
}

namespace
{
struct ClipFrame
{
  const PathWithLaneId * owner{};
  const void * samples{};
  std::weak_ptr<const PlannerData> planner;
  const void * odom{};
  builtin_interfaces::msg::Time stamp{};
};
// No pose, path, or obstacle history. Invalidate at every generation entry.
// An unrelated caller gets no permission to shorten a boundary.
thread_local ClipFrame clip_frame{};
}  // namespace

void generateDrivableArea(
  PathWithLaneId & path, const std::vector<DrivableLanes> & lanes,
  const bool enable_expanding_hatched_road_markings, const bool enable_expanding_intersection_areas,
  const bool enable_expanding_freespace_areas,
  const std::shared_ptr<const PlannerData> planner_data, const bool is_driving_forward)
{
  const BoundsTimer100 timer100("generateDrivableArea");
  clip_frame = {};
  if (path.points.empty()) {
    return;
  }

  path.left_bound.clear();
  path.right_bound.clear();

  auto [left, skip_left] = prepareBound(
    planner_data, lanes, enable_expanding_hatched_road_markings,
    enable_expanding_intersection_areas, enable_expanding_freespace_areas, true);
  auto [right, skip_right] = prepareBound(
    planner_data, lanes, enable_expanding_hatched_road_markings,
    enable_expanding_intersection_areas, enable_expanding_freespace_areas, false);

  path.left_bound = skip_left ? left : postProcess(left, path, planner_data, lanes, true, is_driving_forward);
  path.right_bound = skip_right ? right : postProcess(right, path, planner_data, lanes, false, is_driving_forward);

  // Leave an ordinary valid corridor byte-for-byte unchanged. A clipping seam can
  // collapse one bank and enclose the loop interior in an apparently valid polygon.
  const auto suspicious = [](const auto & bound) {
    return bound.size() < 3 || isSamePoint(bound.front(), bound.back());
  };
  if (is_driving_forward && !skip_left && !skip_right &&
      (suspicious(path.left_bound) || suspicious(path.right_bound))) {
    const auto center = cycleCenterline(lanes, *planner_data, left, right);
    if (center) {
      autoware_utils::Polygon2d corridor;
      for (const auto & p : path.left_bound) corridor.outer().emplace_back(p.x, p.y);
      for (auto it = path.right_bound.rbegin(); it != path.right_bound.rend(); ++it) {
        corridor.outer().emplace_back(it->x, it->y);
      }
      boost::geometry::correct(corridor);
      const auto & params = planner_data->parameters;
      const auto & ego = planner_data->self_odometry->pose.pose;
      const auto poses = autoware::motion_utils::cropBackwardPoints(
        path.points, ego.position, planner_data->findEgoSegmentIndex(path.points),
        params.backward_path_length + params.input_path_interval);
      if (!boost::geometry::is_valid(corridor) ||
          !cycleBoundCoversPath(*center, poses, left, path.left_bound) ||
          !cycleBoundCoversPath(*center, poses, right, path.right_bound)) {
        if (clipCycleBounds(
              *center, poses, params.vehicle_length, params.base_link2front, left, right,
              &ego, params.vehicle_width)) {
          autoware_utils::Polygon2d candidate;
          for (const auto & p : left) candidate.outer().emplace_back(p.x, p.y);
          for (auto it = right.rbegin(); it != right.rend(); ++it) {
            candidate.outer().emplace_back(it->x, it->y);
          }
          boost::geometry::correct(candidate);
          const bool covers_path = std::all_of(poses.begin(), poses.end(), [&](const auto & point) {
            const auto & p = point.point.pose.position;
            return boost::geometry::covered_by(autoware_utils::Point2d(p.x, p.y), candidate);
          });
          if (boost::geometry::is_valid(candidate) && covers_path) {
            path.left_bound = std::move(left);
            path.right_bound = std::move(right);
          }
        }
      }
    }
  }

  if (is_driving_forward && !skip_left && !skip_right &&
      !restoreExpandedCycle(
        path, *planner_data, lanes, left, right, path.left_bound, path.right_bound)) {
    // Keep the output non-empty and stopped. Never issue speed on a shortcut.
    for (auto & p : path.points) p.point.longitudinal_velocity_mps = 0.0F;
    static rclcpp::Clock clock(RCL_STEADY_TIME);
    RCLCPP_WARN_THROTTLE(
      rclcpp::get_logger("c_car.native_bounds"), clock, 2000,
      "Expanded cycle failed directed coverage, holding the path stopped");
  }

  if (path.left_bound.empty() || path.right_bound.empty()) {
    auto clock{rclcpp::Clock{RCL_ROS_TIME}};
    RCLCPP_ERROR_STREAM_THROTTLE(
      rclcpp::get_logger("behavior_path_planner").get_child("utils"), clock, 1000,
      "The right or left bound of drivable area is empty");
    return;
  }

  const auto & expansion_params = planner_data->drivable_area_expansion_parameters;
  if (expansion_params.enabled) {
    autoware::behavior_path_planner::drivable_area_expansion::expand_drivable_area(
      path, planner_data);
  }
  if (is_driving_forward && planner_data->self_odometry && !path.points.empty()) {
    const auto & odom = planner_data->self_odometry;
    clip_frame = {&path, path.points.data(), planner_data, odom.get(), odom->header.stamp};
  }
}

void generateDrivableArea(
  PathWithLaneId & path, const double vehicle_length, const double offset,
  const bool is_driving_forward)
{
  clip_frame = {};
  using autoware_utils::calc_offset_pose;

  // remove path points which is close to the previous point
  PathWithLaneId resampled_path{};
  const double resample_interval = 2.0;
  for (size_t i = 0; i < path.points.size(); ++i) {
    if (i == 0) {
      resampled_path.points.push_back(path.points.at(i));
    } else {
      const auto & prev_point = resampled_path.points.back().point.pose.position;
      const auto & curr_point = path.points.at(i).point.pose.position;
      const double signed_arc_length =
        autoware::motion_utils::calcSignedArcLength(path.points, prev_point, curr_point);
      if (signed_arc_length > resample_interval) {
        resampled_path.points.push_back(path.points.at(i));
      }
    }
  }
  if (resampled_path.points.empty()) {
    return;
  }
  // add last point of path if enough far from the one of resampled path
  constexpr double th_last_point_distance = 0.3;
  if (
    autoware_utils::calc_distance2d(
      resampled_path.points.back().point.pose.position, path.points.back().point.pose.position) >
    th_last_point_distance) {
    resampled_path.points.push_back(path.points.back());
  }

  // create bound point by calculating offset point
  std::vector<Point> left_bound;
  std::vector<Point> right_bound;
  for (const auto & point : resampled_path.points) {
    const auto & pose = point.point.pose;

    const auto left_point = calc_offset_pose(pose, 0, offset, 0);
    const auto right_point = calc_offset_pose(pose, 0, -offset, 0);

    left_bound.push_back(left_point.position);
    right_bound.push_back(right_point.position);
  }

  if (is_driving_forward) {
    // add backward offset point to bound
    const Pose first_point =
      calc_offset_pose(resampled_path.points.front().point.pose, -vehicle_length, 0, 0);
    const Pose left_first_point = calc_offset_pose(first_point, 0, offset, 0);
    const Pose right_first_point = calc_offset_pose(first_point, 0, -offset, 0);
    left_bound.insert(left_bound.begin(), left_first_point.position);
    right_bound.insert(right_bound.begin(), right_first_point.position);

    // add forward offset point to bound
    const Pose last_point =
      calc_offset_pose(resampled_path.points.back().point.pose, vehicle_length, 0, 0);
    const Pose left_last_point = calc_offset_pose(last_point, 0, offset, 0);
    const Pose right_last_point = calc_offset_pose(last_point, 0, -offset, 0);
    left_bound.push_back(left_last_point.position);
    right_bound.push_back(right_last_point.position);
  } else {
    // add forward offset point to bound
    const Pose first_point =
      calc_offset_pose(resampled_path.points.front().point.pose, vehicle_length, 0, 0);
    const Pose left_first_point = calc_offset_pose(first_point, 0, offset, 0);
    const Pose right_first_point = calc_offset_pose(first_point, 0, -offset, 0);
    left_bound.insert(left_bound.begin(), left_first_point.position);
    right_bound.insert(right_bound.begin(), right_first_point.position);

    // add backward offset point to bound
    const Pose last_point =
      calc_offset_pose(resampled_path.points.back().point.pose, -vehicle_length, 0, 0);
    const Pose left_last_point = calc_offset_pose(last_point, 0, offset, 0);
    const Pose right_last_point = calc_offset_pose(last_point, 0, -offset, 0);
    left_bound.push_back(left_last_point.position);
    right_bound.push_back(right_last_point.position);
  }

  if (left_bound.empty() || right_bound.empty()) {
    return;
  }

  // fix intersected bound
  // if bound is intersected, remove them and insert intersection point
  typedef boost::geometry::model::d2::point_xy<double> BoostPoint;
  typedef boost::geometry::model::linestring<BoostPoint> LineString;
  auto modify_bound_intersection = [](const std::vector<Point> & bound) {
    const double intersection_check_distance = 10.0;
    std::vector<Point> modified_bound;
    size_t i = 0;
    while (i < bound.size() - 1) {
      BoostPoint p1(bound.at(i).x, bound.at(i).y);
      BoostPoint p2(bound.at(i + 1).x, bound.at(i + 1).y);
      LineString p_line;
      p_line.push_back(p1);
      p_line.push_back(p2);
      bool intersection_found = false;
      for (size_t j = i + 2; j < bound.size() - 1; j++) {
        const double distance = autoware_utils::calc_distance2d(bound.at(i), bound.at(j));
        if (distance > intersection_check_distance) {
          break;
        }
        LineString q_line;
        BoostPoint q1(bound.at(j).x, bound.at(j).y);
        BoostPoint q2(bound.at(j + 1).x, bound.at(j + 1).y);
        q_line.push_back(q1);
        q_line.push_back(q2);
        std::vector<BoostPoint> intersection_points;
        boost::geometry::intersection(p_line, q_line, intersection_points);
        if (intersection_points.size() > 0) {
          modified_bound.push_back(bound.at(i));
          Point intersection_point;
          intersection_point.x = intersection_points.at(0).x();
          intersection_point.y = intersection_points.at(0).y();
          modified_bound.push_back(intersection_point);
          i = j + 1;
          intersection_found = true;
          break;
        }
      }
      if (!intersection_found) {
        modified_bound.push_back(bound.at(i));
        i++;
      }
    }
    modified_bound.push_back(bound.back());
    return modified_bound;
  };
  std::vector<Point> modified_left_bound = modify_bound_intersection(left_bound);
  std::vector<Point> modified_right_bound = modify_bound_intersection(right_bound);

  // set bound to path
  path.left_bound = modified_left_bound;
  path.right_bound = modified_right_bound;
}

std::vector<DrivableLanes> expandLanelets(
  const std::vector<DrivableLanes> & drivable_lanes, const double left_bound_offset,
  const double right_bound_offset, const std::vector<std::string> & types_to_skip)
{
  const BoundsTimer100 timer100("expandLanelets");
  if (left_bound_offset == 0.0 && right_bound_offset == 0.0) return drivable_lanes;

  std::vector<DrivableLanes> expanded_drivable_lanes{};
  expanded_drivable_lanes.reserve(drivable_lanes.size());
  for (const auto & lanes : drivable_lanes) {
    const std::string l_type =
      lanes.left_lane.leftBound().attributeOr(lanelet::AttributeName::Type, "none");
    const std::string r_type =
      lanes.right_lane.rightBound().attributeOr(lanelet::AttributeName::Type, "none");

    const bool l_skip =
      std::find(types_to_skip.begin(), types_to_skip.end(), l_type) != types_to_skip.end();
    const bool r_skip =
      std::find(types_to_skip.begin(), types_to_skip.end(), r_type) != types_to_skip.end();
    const double l_offset = l_skip ? 0.0 : left_bound_offset;
    const double r_offset = r_skip ? 0.0 : -right_bound_offset;

    DrivableLanes expanded_lanes;
    if (lanes.left_lane.id() == lanes.right_lane.id()) {
      expanded_lanes.left_lane =
        lanelet::utils::getExpandedLanelet(lanes.left_lane, l_offset, r_offset);
      expanded_lanes.right_lane =
        lanelet::utils::getExpandedLanelet(lanes.right_lane, l_offset, r_offset);
    } else {
      expanded_lanes.left_lane = lanelet::utils::getExpandedLanelet(lanes.left_lane, l_offset, 0.0);
      expanded_lanes.right_lane =
        lanelet::utils::getExpandedLanelet(lanes.right_lane, 0.0, r_offset);
    }
    expanded_lanes.middle_lanes = lanes.middle_lanes;
    expanded_drivable_lanes.push_back(expanded_lanes);
  }
  return expanded_drivable_lanes;
}

// NOTE: Assuming that path.right/left_bound is already created.
void clipDrivableBoundsUnchecked(
  PathWithLaneId & path, const std::vector<DrivableAreaInfo::Obstacle> & obstacles)
{
  const BoundsTimer100 timer100("clipDrivableBoundsUnchecked");
  if (obstacles.empty()) {
    return;
  }

  std::vector<std::vector<PolygonPoint>> right_polygons;
  std::vector<std::vector<PolygonPoint>> left_polygons;
  for (const auto & obstacle : obstacles) {
    if (obstacle.poly.outer().empty()) {
      continue;
    }

    const auto & obj_pos = obstacle.pose.position;

    // get edge points of the object
    const size_t nearest_path_idx = autoware::motion_utils::findNearestIndex(
      path.points, obj_pos);  // to get z for object polygon
    std::vector<Point> edge_points;
    for (int i = 0; i < static_cast<int>(obstacle.poly.outer().size()) - 1;
         ++i) {  // NOTE: There is a duplicated points
      edge_points.push_back(
        autoware_utils::create_point(
          obstacle.poly.outer().at(i).x(), obstacle.poly.outer().at(i).y(),
          path.points.at(nearest_path_idx).point.pose.position.z));
    }

    // get a boundary that we have to change
    const bool is_object_right = !obstacle.is_left;
    const auto & bound = is_object_right ? path.right_bound : path.left_bound;

    // get polygon points inside the bounds
    const auto inside_polygon =
      drivable_area_processing::getPolygonPointsInsideBounds(bound, edge_points, is_object_right);
    if (!inside_polygon.empty()) {
      if (is_object_right) {
        right_polygons.push_back(inside_polygon);
      } else {
        left_polygons.push_back(inside_polygon);
      }
    }
  }

  for (const bool is_object_right : {true, false}) {
    const auto & polygons = is_object_right ? right_polygons : left_polygons;
    auto & bound = is_object_right ? path.right_bound : path.left_bound;

    if (polygons.empty()) {
      continue;
    }

    // concatenate polygons if they are longitudinal overlapped.
    auto unique_polygons = drivable_area_processing::concatenatePolygons(polygons, bound);

    // sort bounds longitudinally
    std::sort(
      unique_polygons.begin(), unique_polygons.end(),
      [](const std::vector<PolygonPoint> & p1, const std::vector<PolygonPoint> & p2) {
        return p2.front().is_after(p1.front());
      });

    // update boundary
    bound = drivable_area_processing::updateBoundary(bound, unique_polygons);
  }
}

namespace
{
// A forward cut cannot turn an impassable pinch point into a through lane.
// Keep only an initial part of the CURRENT, fully obstacle-clipped banks,
// and put a terminal stop before its transverse closure. No old speeds,
// opening of a bank or reclassification of an obstacle is allowed.
bool boundedCrossingPrefix(
  PathWithLaneId & path, const std::vector<Point> & clean_left,
  const std::vector<Point> & clean_right, const std::vector<DrivableAreaInfo::Obstacle> & constraints,
  const std::vector<boost::geometry::model::d2::point_xy<double>> & hits)
{
  const BoundsTimer100 timer100("boundedCrossingPrefix");
  const auto data = clip_frame.planner.lock();
  if (hits.empty() || !data || !data->self_odometry || !data->route_handler ||
      clip_frame.owner != &path || clip_frame.samples != path.points.data() ||
      data->self_odometry.get() != clip_frame.odom ||
      data->self_odometry->header.stamp != clip_frame.stamp ||
      path.points.size() < 4 || rclcpp::Time(clip_frame.stamp).nanoseconds() <= 0) return false;
  const auto & ego = data->self_odometry->pose.pose;
  const auto & p = data->parameters;
  const auto & samples = path.points;
  const double front = p.base_link2front;
  const double rear = p.vehicle_length - front;
  const double half = 0.5 * p.vehicle_width;
  if (!(front > 0. && rear > 0. && half > 0.) ||
      !std::isfinite(ego.position.x) || !std::isfinite(ego.position.y)) return false;
  const auto dist = [](const auto & a, const auto & b) {return std::hypot(a.x-b.x,a.y-b.y);};
  const auto pose = [&](size_t k) -> const Pose & {return samples[k].point.pose;};
  const size_t ego_k = autoware::motion_utils::findNearestIndex(samples,ego.position);
  if (!(dist(ego.position,pose(ego_k).position) < 3.) ||
      !(std::cos(tf2::getYaw(ego.orientation) - tf2::getYaw(pose(ego_k).orientation)) > 0.8))
    return false;
  constexpr double stop_gap = 8.0;
  constexpr double guard = 0.30;
  const double nose = std::hypot(std::max(front,rear),half);
  const double reserve = stop_gap + nose + guard;
  std::vector<double> arc(samples.size(),0.);
  size_t last = ego_k;
  for (size_t i = ego_k+1; i < samples.size(); ++i) {
    const auto & a = pose(i-1).position;
    const auto & b = pose(i).position;
    const double ds = dist(a,b), yaw = tf2::getYaw(pose(i-1).orientation);
    if (!(ds > 1.e-5 && ds < 3.5 && (b.x-a.x)*std::cos(yaw)+(b.y-a.y)*std::sin(yaw) > 0.5*ds))
      return false;
    arc[i] = arc[i-1]+ds;
    if (arc[i]>32.) break;
    last = i;
  }
  if (last <= ego_k+1 || !(arc[last]>reserve)) return false;
  // R100: before building the base polygon, require at least one cut
  // passing the same ego and all-hit projections used below. This only
  // rejects impossible searches. All acceptance checks remain unchanged.
  bool possible100=false;
  for (size_t end=last; end>ego_k && arc[end]>reserve; --end) {
    const auto & pt=pose(end).position;
    const double yaw=tf2::getYaw(pose(end).orientation);
    const double c=std::cos(yaw),s=std::sin(yaw);
    if (!((ego.position.x-pt.x)*c + (ego.position.y-pt.y)*s < -reserve)) continue;
    if (std::all_of(hits.begin(),hits.end(),[&](const auto & q){
      return (q.x()-pt.x)*c + (q.y()-pt.y)*s > guard;
    })) {
      possible100=true;
      break;
    }
  }
  if (!possible100) return false;
  const auto ring = [](const auto & l, const auto & r) {
    autoware_utils::Polygon2d area;
    for (const auto & q : l) area.outer().emplace_back(q.x,q.y);
    for (auto i = r.rbegin();i != r.rend();++i) area.outer().emplace_back(i->x,i->y);
    boost::geometry::correct(area);
    return area;
  };
  const auto base = ring(clean_left, clean_right);
  if (!boost::geometry::is_valid(base)) return false;
  // A crossing can lie in the middle of the obstacle's envelope. Keep the
  // near edge of every involved polygon beyond the closure as well.
  std::vector<Point> blockage;
  std::vector<bool> attributed(hits.size(),false);
  for (const auto & ob:constraints) {
    if (!boost::geometry::is_valid(ob.poly) || !ob.poly.inners().empty()) return false;
    const auto & ring2=ob.poly.outer();
    if (ring2.size()<4) return false;
    bool close=false;
    for (size_t h=0;h<hits.size();++h) {
      const auto & q=hits[h];
      const auto mark=[&](){close=true;attributed[h]=true;};
      if (boost::geometry::covered_by(autoware_utils::Point2d(q.x(),q.y()),ob.poly)) mark();
      for (size_t j=1;j<ring2.size();++j) {
        const auto & a=ring2[j-1];const auto & b=ring2[j];
        if (!std::isfinite(a.x()) || !std::isfinite(a.y()) ||
            !std::isfinite(b.x()) || !std::isfinite(b.y())) return false;
        const double dx=b.x()-a.x(),dy=b.y()-a.y(),hx=q.x()-a.x(),hy=q.y()-a.y();
        const double f=std::clamp((hx*dx+hy*dy)/std::max(1.e-12,dx*dx+dy*dy),0.,1.);
        if (std::hypot(hx-f*dx,hy-f*dy)<1.) mark();
      }
    }
    if (close) for (const auto & v:ring2) {
      Point pt;
      pt.x=v.x();
      pt.y=v.y();
      blockage.push_back(pt);
    }
  }
  if (blockage.empty() || std::find(attributed.begin(),attributed.end(),false)!=attributed.end())
    return false;
  // R97: the unshifted lane is not the path the car is following. For a
  // distant pinch, also test the *geometry only* of the last native final
  // trajectory on this frame, stopping before the same cap. No old speed
  // is copied. The original clipped banks are still output, unmodified.
  const auto & witness=r97::frame();
  bool attempted97=false;
  double usable97=0.;
  const char * why97="not_evaluated";
  const auto verify97=[&](){
    namespace bg=boost::geometry;
    if(!witness.prior || witness.fixed.empty() || witness.live.empty() ||
       witness.ns!=rclcpp::Time(clip_frame.stamp).nanoseconds() ||
       witness.state!=data->self_odometry.get() || witness.objects!=data->dynamic_object.get() ||
       witness.handler!=data->route_handler.get() || !data->dynamic_object ||
       witness.prior->header.frame_id!="map" || witness.prior->points.size()<3){
      why97="no_same_frame_evidence";return;
    }
    const auto from=rclcpp::Time(witness.prior->header.stamp).nanoseconds();
    if(from<=0 || witness.now<from || witness.now-from>200000000LL) {
      why97="stale_final";return;
    }
    const auto & line=witness.prior->points;
    size_t k=0;
    for(size_t i=1;i<line.size();++i)
      if(dist(line[i].pose.position,ego.position)<dist(line[k].pose.position,ego.position))k=i;
    if(!(dist(line[k].pose.position,ego.position)<.75) || k+2>=line.size()){
      why97="start_mismatch";return;
    }
    // Distinguish an exact locked soft envelope from the actual measured
    // polygon. All other constraints, including unmatched duplicates, remain.
    std::vector<const r97::Fixed*> key;
    for(const auto & ob:constraints){
      const r97::Fixed * chosen=nullptr;
      for(const auto & f:witness.fixed){
        if(f.bank.is_left!=ob.is_left || !(f.bank.pose==ob.pose))continue;
        const auto & a=f.bank.poly.outer(); const auto & b=ob.poly.outer();
        if(a.size()!=b.size() || !std::equal(a.begin(),a.end(),b.begin(),
            [](const auto & x,const auto & y){return x.x()==y.x() && x.y()==y.y();}))continue;
        if(chosen){why97="ambiguous";return;}
        chosen=&f;
      }
      key.push_back(chosen);
    }
    if(std::none_of(key.begin(),key.end(),[](auto f){return bool(f);})){
      why97="no_locked_match";return;
    }
    // The coordinate distance to a conservative AABB is a lower bound.
    // Always run the polygon test if either bound is inconclusive.
    struct Box97{
      double xmin,xmax,ymin,ymax;
      bool beyond(double x,double y,double r) const {
        return x+r<xmin || y+r<ymin || x-r>xmax || y-r>ymax;
      }
    };
    const auto box=[](const auto & poly){
      Box97 b{1.e20,-1.e20,1.e20,-1.e20};
      for(const auto & p:poly.outer()){
        b.xmin=std::min(b.xmin,p.x()); b.xmax=std::max(b.xmax,p.x());
        b.ymin=std::min(b.ymin,p.y()); b.ymax=std::max(b.ymax,p.y());
      }
      return b;
    };
    std::vector<Box97> boxes,banks;
    for(const auto & p:witness.live)boxes.push_back(box(p));
    for(const auto & ob:constraints)banks.push_back(box(ob.poly));
    const auto test=[&](double x,double y,double h,double pad){
      if(!std::isfinite(x+y+h+pad)){why97="invalid_pose";return false;}
      autoware_utils::Polygon2d body;
      const double c=std::cos(h),s=std::sin(h);
      for(double u:{-rear-pad,front+pad}){
        const double v=u<0 ? -half-pad : half+pad;
        body.outer().emplace_back(x+u*c-v*s,y+u*s+v*c);
        body.outer().emplace_back(x+u*c+v*s,y+u*s-v*c);
      }
      bg::correct(body);
      if(!bg::covered_by(body,base)){why97="expanded_lane";return false;}
      for(size_t i=0;i<constraints.size();++i){
        const auto & ob=constraints[i];
        if(key[i]){
          if(!(bg::distance(body,key[i]->physical.poly)>key[i]->hard+1.e-5)){
            why97="locked_clearance";return false;
          }
        }else if(!banks[i].beyond(x,y,nose+2*pad+.001) && !bg::disjoint(body,ob.poly)){why97="other_bank";return false;}
      }
      for(const auto & f:witness.fixed)
        if(!box(f.physical.poly).beyond(x,y,nose+2*pad+f.hard+.001) && !(bg::distance(body,f.physical.poly)>f.hard+1.e-5)){why97="other_lock";return false;}
      for(size_t m=0;m<witness.live.size();++m)
        if(!boxes[m].beyond(x,y,nose+2*pad+.201) && !(bg::distance(body,witness.live[m])>.20+1.e-5)){why97="live_clearance";return false;}
      return true;
    };
    if(!test(ego.position.x,ego.position.y,tf2::getYaw(ego.orientation),0.))return;
    auto previous=ego;
    double travelled=0.;
    for(size_t j=k;j<line.size();++j){
      const auto & q=line[j].pose;
      const auto & a=previous.position;
      const auto & b=q.position;
      const double h=tf2::getYaw(previous.orientation);
      const double turn=std::remainder(tf2::getYaw(q.orientation)-h,2.*M_PI);
      const double step=dist(a,b);
      if(!(step<=2. && std::abs(turn)<.42 && (j==k ||
           ((b.x-a.x)*std::cos(h)+(b.y-a.y)*std::sin(h)>.7*step)))){
        why97="path_discontinuity";return;
      }
      const auto span=step+nose*std::abs(turn);
      const int n=std::max(1,int(std::ceil(span/.10)));
      for(int i=0;i<n;++i){
        const double t=(i+.5)/n;
        if(!test(a.x+t*(b.x-a.x),a.y+t*(b.y-a.y),h+t*turn,span/(2*n)))return;
      }
      previous=q;
      if(j!=k)travelled+=step;
      // Use signed progress on the current path, not just length on a
      // previous path. Do not bridge an incomplete trace or a route change.
      const auto ix=autoware::motion_utils::findNearestIndex(samples,b);
      if(ix<ego_k || ix>last || !(dist(b,pose(ix).position)<4.)){
        why97="off_route";return;
      }
      usable97=std::max(usable97,std::min(arc[ix],travelled));
      if(usable97>=16.)break;
    }
    why97="trace_end";
  };
  const auto trace_start97=std::chrono::steady_clock::now();
  int trials97=0;
  const char * fail97="no_cap";
  bool via97=false;


  for (size_t end = last; end > ego_k && arc[end] > reserve; --end) {
    const auto & pt = pose(end).position;
    const double yaw = tf2::getYaw(pose(end).orientation);
    const double c = std::cos(yaw),s = std::sin(yaw);
    const auto proj = [&](const Point & q) {return (q.x-pt.x)*c + (q.y-pt.y)*s;};
    // All crossings, not just the first one returned by the geometry library,
    // must be beyond the cut. The cut must be ahead of the actual car as well.
    if (!(proj(ego.position) < -reserve) ||
        !std::all_of(blockage.begin(),blockage.end(),[&](const auto & q){return proj(q)>guard;}) ||
        !std::all_of(hits.begin(),hits.end(),[&](const auto & q){
          return (q.x()-pt.x)*c + (q.y()-pt.y)*s > guard;
        })) continue;
    const auto clip = [&](const auto & bank, const double side, auto & out) {
      auto it = std::find_if(bank.begin(),bank.end(),[&](const auto & q){return proj(q)>=0.;});
      if (it==bank.begin() || it==bank.end()) return false;
      // A folded bank could re-enter the retained region. Reject even if
      // the offending point is on a later leg of the route.
      if (!std::all_of(it,bank.end(),[&](const auto & q){return proj(q)>=0.;})) return false;
      const auto & a = *std::prev(it);
      const double u = -proj(a)/(proj(*it)-proj(a));
      if (!(u>0. && u<=1.)) return false;
      Point cap;
      cap.x = a.x+(it->x-a.x)*u;
      cap.y = a.y+(it->y-a.y)*u;
      cap.z = a.z+(it->z-a.z)*u;
      const double width = side*((cap.y-pt.y)*c-(cap.x-pt.x)*s);
      if (!(width>half+guard && width<9.) || !std::isfinite(cap.z)) return false;
      out.assign(bank.begin(),it);
      if (dist(out.back(),cap) > 1.e-7) out.push_back(cap);
      return out.size()>=2;
    };
    std::vector<Point> l,r;
    if (!clip(path.left_bound,1.,l) || !clip(path.right_bound,-1.,r)) continue;
    const auto area = ring(l,r);
    if (!boost::geometry::is_valid(area)) continue;
    // Find a braking point before the cap. Measure along its normal so
    // the Euclidean reserve also holds on curved roads and at any body yaw.
    size_t stop=ego_k;
    size_t tail=ego_k;
    for (size_t j=ego_k;j<end;++j) {
      const double f=proj(pose(j).position);
      if (!(f < -(nose+guard))) break;
      tail=j;
      if (f < -reserve && (j==ego_k || j==stop+1)) stop=j;
    }
    if (stop<=ego_k || tail<=stop || tail+1>=samples.size()) continue;
    // Re-check the measured vehicle and the prefix on the current banks.
    // Check every swept interval using intermediate rectangles and a
    // conservative pad for inter-sample translation and rotation.
    const auto fits = [&](double x,double y,double a,double pad){
      if (!(std::isfinite(x) && std::isfinite(y) && std::isfinite(a))) return false;
      const double ca=std::cos(a),sa=std::sin(a);
      autoware_utils::Polygon2d body;
      for (double u : {-rear-pad,front+pad}) {
        const double v=u<0 ? -half-pad : half+pad;
        body.outer().emplace_back(x+u*ca-v*sa,y+u*sa+v*ca);
        body.outer().emplace_back(x+u*ca+v*sa,y+u*sa-v*ca);
      }
      boost::geometry::correct(body);
      if (!(boost::geometry::covered_by(body,area) && boost::geometry::covered_by(body,base)))
        return false;
      // A polygon can have been skipped during a bank edit. Never rely on
      // the edited line alone when converting a rejection into a prefix.
      for (const auto & ob:constraints)
        if (!boost::geometry::disjoint(body,ob.poly)) return false;
      return true;
    };
    const auto covers = [&](){
      if (!fits(ego.position.x,ego.position.y,tf2::getYaw(ego.orientation),0.)) return false;
      Pose prev=ego;
      // Include all samples that will actually be published. Trim only
      // zero-speed tail geometry beyond the independently verified stop.
      for (size_t j=ego_k;j<=tail;++j) {
        const auto & a=prev.position;
        const auto & b=pose(j).position;
        const auto h=tf2::getYaw(prev.orientation);
        const double turn=std::remainder(tf2::getYaw(pose(j).orientation)-h,2.*M_PI);
        if (!(std::abs(turn)<0.7)) return false;
        const double ds=dist(a,b)+nose*std::abs(turn);
        const int n=std::max(1,static_cast<int>(std::ceil(ds/0.4)));
        for (int k=0;k<n;++k){
          const double f=(k+0.5)/n;
          if (!fits(a.x+(b.x-a.x)*f,a.y+(b.y-a.y)*f,h+turn*f,ds/(2*n))) {
            if (j<=stop+1) return false;
            tail=j-1;
            return true;
          }
        }
        prev=pose(j);
      }
      return true;
    };
    ++trials97;
    if (!covers()) {
      fail97="center_or_virtual_bank";
      // The alternative never authorizes a through-path. Keep every current
      // bank and original stop. Require a full body swept check past the
      // stop and an independent stopping reserve before the conflict.
      if(!attempted97){attempted97=true;verify97();}
      if(!(usable97>=std::max(8.,arc[stop+1]+.5) && arc[stop]>=2. &&
          arc[stop]<=13. && arc[end]>=14.))continue;
      // Preserve the same zero-speed support tail as the original clipping
      // code. Shortening it every cycle recursively consumed the input to
      // MPT. The stop and all later points have zero speed; the verified
      // sweep extends beyond the first zero. Never carry forward old speed.
      via97=true;
    }
    auto count=stop;
    for (size_t j=ego_k; j<=tail; ++j) {
      const double v=samples[j].point.longitudinal_velocity_mps;
      if (!(v>=0. && std::isfinite(v))) return false;
      if (v==0.) count=std::min(count,j);
    }
    if(std::getenv("CCAR97_BOUNDS")){
      const auto took=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-trace_start97).count();
      RCLCPP_INFO(rclcpp::get_logger("c_car.native_bounds"),
        "R97_SEAL odom=%.3f via=%d cap=%.2f stop=%.2f checked=%.2f tries=%d elapsed_ms=%.2f",
        rclcpp::Time(clip_frame.stamp).seconds(), int(via97),arc[end],arc[count],usable97,trials97,took);
    }
    path.points.resize(tail+1);
    for (size_t j=count;j<=tail;++j) path.points[j].point.longitudinal_velocity_mps=0.F;
    path.left_bound.swap(l);
    path.right_bound.swap(r);
    static rclcpp::Clock clk(RCL_STEADY_TIME);
    RCLCPP_INFO_THROTTLE(rclcpp::get_logger("c_car.native_bounds"),clk,500,
      "r73 sealed prefix cap=%.2f stop=%.2f tail=%.2f odom_s=%.3f",
      arc[end],arc[count],arc[tail],rclcpp::Time(clip_frame.stamp).seconds());
    return true;
  }
  if(std::getenv("CCAR97_BOUNDS")){
    const auto took=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-trace_start97).count();
    RCLCPP_INFO(rclcpp::get_logger("c_car.native_bounds"),
      "R97_FAIL odom=%.3f why=%s check=%s checked=%.2f tries=%d elapsed_ms=%.2f",
      rclcpp::Time(clip_frame.stamp).seconds(),fail97,why97,usable97,trials97,took);
  }
  return false;
}
}  // namespace


static bool tryClipDrivableBoundsImpl100(
  PathWithLaneId & path, const std::vector<DrivableAreaInfo::Obstacle> & obstacles,
  PathWithLaneId * failed)
{
  const BoundsTimer100 timer100("tryClipDrivableBoundsImpl100");
  if (obstacles.empty()) return true;
  if (path.points.empty() || path.left_bound.size() < 2 || path.right_bound.size() < 2) {
    return false;
  }
  auto left = path.left_bound;
  auto right = path.right_bound;
  clipDrivableBoundsUnchecked(path, obstacles);

  // Obstacle clipping can move one end past the expanded corridor's rear
  // closure. Check this separately from left/right bank crossings. On failure
  // restore the input for the existing retry / stopped-path logic.
  const auto valid_ring = [](const auto & lhs, const auto & rhs) {
    autoware_utils::Polygon2d poly;
    auto & ring = poly.outer();
    ring.reserve(lhs.size() + rhs.size() + 1U);
    for (const auto & p : lhs) ring.emplace_back(p.x, p.y);
    for (auto it = rhs.rbegin(); it != rhs.rend(); ++it) ring.emplace_back(it->x, it->y);
    boost::geometry::correct(poly);
    return boost::geometry::is_valid(poly);
  };
  using Line = boost::geometry::model::linestring<boost::geometry::model::d2::point_xy<double>>;
  const auto line = [](const auto & bound) {
    Line result;
    result.reserve(bound.size());
    for (const auto & p : bound) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y)) return Line{};
      result.emplace_back(p.x, p.y);
    }
    return result;
  };
  const auto l = line(path.left_bound);
  const auto r = line(path.right_bound);
  if (l.size() >= 2 && r.size() >= 2 && !boost::geometry::intersects(l, r)) {
    using c_car::rear_cap::Result;
    Point start{}, next{};
    double rear_clearance = 0.0;
    const auto data = clip_frame.planner.lock();
    if (clip_frame.owner == &path && clip_frame.samples == path.points.data() &&
        data && data->self_odometry && data->self_odometry.get() == clip_frame.odom &&
        data->self_odometry->header.stamp == clip_frame.stamp) {
      const auto & pose = data->self_odometry->pose.pose;
      const auto & q = pose.orientation;
      const auto & params = data->parameters;
      const double rear = params.vehicle_length - params.base_link2front;
      if (std::abs(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w - 1.0) < 0.01 &&
          rear > 0.0 && params.base_link2front > 0.0) {
        start = pose.position;
        next = start;
        const double yaw = tf2::getYaw(q);
        next.x += std::cos(yaw);
        next.y += std::sin(yaw);
        rear_clearance = rear + 0.30;
      }
    }
    const auto result = c_car::rear_cap::trim(
      path.left_bound, path.right_bound, start, next, valid_ring, rear_clearance);
    if (result == Result::unchanged) return true;
    static rclcpp::Clock clock(RCL_STEADY_TIME);
    if (result != Result::reject) {
      RCLCPP_INFO_THROTTLE(
        rclcpp::get_logger("c_car.native_bounds"), clock, 1000,
        "Rear closure trimmed behind vehicle, bank=%s",
        result == Result::trimmed_left ? "left" : "right");
      return true;
    }
    RCLCPP_WARN_THROTTLE(
      rclcpp::get_logger("c_car.native_bounds"), clock, 1000,
      "Rear closure crossing unresolved; rejecting obstacle clip");
  }
  if (l.size() >= 2 && r.size() >= 2) {
    static rclcpp::Clock event_clock(RCL_STEADY_TIME);
    std::vector<Line::value_type> hits;
    boost::geometry::intersection(l,r,hits);
    if (!hits.empty()) {
      if (boundedCrossingPrefix(path, left, right, obstacles, hits)) return true;
      const auto & pt = hits.front();
      RCLCPP_WARN_THROTTLE(rclcpp::get_logger("c_car.native_bounds"),event_clock,750,
        "Obstacle banks cross at (%.3f,%.3f) count=%zu constraints=%zu odom_s=%.3f",
        pt.x(),pt.y(),hits.size(),obstacles.size(),rclcpp::Time(clip_frame.stamp).seconds());
    }
  }
  path.left_bound.swap(left);
  path.right_bound.swap(right);
  // trim() and boundedCrossingPrefix() do not modify banks on failure.
  // Hand the exact failed cut to the zero-speed fallback in this call only.
  if (failed) {
    failed->left_bound.swap(left);
    failed->right_bound.swap(right);
  }
  return false;
}

bool tryClipDrivableBounds(
  PathWithLaneId & path, const std::vector<DrivableAreaInfo::Obstacle> & obstacles)
{
  return tryClipDrivableBoundsImpl100(path, obstacles, nullptr);
}

namespace
{
// The last successful final cut belongs to the route handler, not the worker thread.
// It is a stop-only geometric reference. No previous speed or timestamp is stored.
struct FinalCut
{
  std::weak_ptr<RouteHandler> handler;
  std::weak_ptr<lanelet::LaneletMap> map;
  std::array<uint8_t, 16> route{};
  builtin_interfaces::msg::Time route_stamp{};
  int64_t last_ns{};
  std::string frame;
  std::vector<Point> left, right;
  geometry_msgs::msg::Pose anchor;
  geometry_msgs::msg::Pose reference;
  Point last_pose;
};

bool validCut(const PathWithLaneId & path)
{
  if (path.left_bound.size() < 2U || path.right_bound.size() < 2U) return false;
  autoware_utils::Polygon2d area;
  auto & ring = area.outer();
  ring.reserve(path.left_bound.size() + path.right_bound.size() + 1U);
  for (const auto & q : path.left_bound) ring.emplace_back(q.x, q.y);
  for (auto it = path.right_bound.rbegin(); it != path.right_bound.rend(); ++it)
    ring.emplace_back(it->x, it->y);
  boost::geometry::correct(area);
  return boost::geometry::is_valid(area);
}

bool stopGeometry(PathWithLaneId & path, const bool accepted, const bool has_obstacles)
{
  static std::mutex mutex;
  static std::vector<FinalCut> cuts;
  const auto data = clip_frame.planner.lock();
  const auto exact = clip_frame.owner == &path && clip_frame.samples == path.points.data();
  const std::lock_guard<std::mutex> guard(mutex);
  cuts.erase(std::remove_if(cuts.begin(), cuts.end(), [](const auto & e) {
    return e.handler.expired() || e.map.expired();
  }), cuts.end());
  if (!exact || !data || !data->route_handler || !data->self_odometry ||
      data->self_odometry.get() != clip_frame.odom ||
      data->self_odometry->header.stamp != clip_frame.stamp || path.points.size() < 2U) {
    cuts.clear();
    return false;
  }
  const auto & h = data->route_handler;
  auto it = std::find_if(cuts.begin(), cuts.end(), [&](const auto & e) {
    return e.handler.lock() == h;
  });
  const auto clear = [&]() { if (it != cuts.end()) cuts.erase(it); return false; };
  if (!has_obstacles) return clear();
  const auto map = h->getLaneletMapPtr();
  const auto route = h->getRouteUuid().uuid;
  const auto header = h->getRouteHeader();
  const auto & pose = data->self_odometry->pose.pose;
  const auto & pos = pose.position;
  const auto ns = rclcpp::Time(clip_frame.stamp).nanoseconds();
  if (!map || ns <= 0 || !std::isfinite(pos.x) || !std::isfinite(pos.y) ||
      !std::isfinite(tf2::getYaw(pose.orientation)) ||
      std::all_of(route.begin(), route.end(), [](auto b) {return b == 0;})) return clear();

  const auto nearest = [&](const Point & p) -> const geometry_msgs::msg::Pose & {
    return path.points.at(autoware::motion_utils::findNearestIndex(path.points, p)).point.pose;
  };
  const auto distance = [](const Point & a, const Point & b) {
    return std::hypot(a.x-b.x, a.y-b.y);
  };
  const auto aligned = [](const auto & a, const auto & b, double angle) {
    return std::cos(tf2::getYaw(a.orientation)-tf2::getYaw(b.orientation)) > std::cos(angle);
  };
  if (accepted) {
    // Never learn from an unvalidated combined polygon, or from a stop-only rebuild.
    if (!validCut(path)) return clear();
    const auto & ref = nearest(pos);
    if (!aligned(pose, ref, 0.8)) return clear();
    FinalCut q{h,map,route,header.stamp,ns,path.header.frame_id,path.left_bound,
               path.right_bound,pose,ref,pos};
    if (it == cuts.end()) cuts.push_back(std::move(q)); else *it = std::move(q);
    return false;
  }
  if (it == cuts.end()) return false;
  const auto & current_ref = nearest(it->reference.position);
  if (it->route != route || it->route_stamp != header.stamp || it->map.lock() != map ||
      path.header.frame_id != it->frame || ns < it->last_ns || ns-it->last_ns > 750000000LL ||
      !(distance(pos,it->last_pose) < 1.5) || !(distance(pos,it->anchor.position) < 3.5) ||
      !aligned(pose,it->anchor,0.55) || !aligned(current_ref,it->reference,0.25) ||
      !(distance(current_ref.position,it->reference.position) < 1.0)) return clear();
  // Caller has forced every speed to zero. Keep the current reference, current
  // lane IDs and current header. Only the two previously verified banks survive.
  if (!std::all_of(path.points.begin(),path.points.end(),[](const auto & p) {
    return p.point.longitudinal_velocity_mps == 0.0F;
  })) return clear();
  path.left_bound = it->left;
  path.right_bound = it->right;
  it->last_ns = ns;
  it->last_pose = pos;
  return true;
}

// No compatible history (e.g. a gap in odometry). Clip *all* observations
// in this frame, and retain only an independently verified, continuous prefix
// for braking when the two banks cross far beyond the optimization horizon.
// A prefix is never a reason to authorize motion or to populate the cache.
bool currentStopPrefix(
  PathWithLaneId & path, const std::vector<DrivableAreaInfo::Obstacle> & obstacles,
  const PathWithLaneId & current)
{
  const BoundsTimer100 timer100("currentStopPrefix");
  const auto data = clip_frame.planner.lock();
  if (!data || !data->self_odometry || path.points.size() < 2U ||
      clip_frame.owner != &path || clip_frame.samples != path.points.data() ||
      data->self_odometry.get() != clip_frame.odom ||
      data->self_odometry->header.stamp != clip_frame.stamp ||
      path.left_bound.size() < 2U || path.right_bound.size() < 2U || obstacles.empty() ||
      !std::all_of(path.points.begin(),path.points.end(),[](const auto & p){
        return p.point.longitudinal_velocity_mps == 0.0F;
      })) return false;
  const auto & pose = data->self_odometry->pose.pose;
  const auto & origin = pose.position;
  const auto & pts = path.points;
  const auto start = autoware::motion_utils::findNearestIndex(pts,origin);
  const auto dist = [](const auto & a, const auto & b) {
    return std::hypot(a.x-b.x,a.y-b.y);
  };
  const auto & ref = pts.at(start).point.pose;
  if (!(dist(ref.position,origin)<4.0) ||
      !(std::cos(tf2::getYaw(pose.orientation)-tf2::getYaw(ref.orientation)) > 0.70)) return false;
  // The clip depends on point positions, never the path's target speeds.
  // current is invocation-local and cannot be used to authorize motion.
  PathWithLaneId local;
  double along = 0.0;
  for (size_t i=start+1; i<pts.size(); ++i) {
    along += dist(pts[i].point.pose.position,pts[i-1].point.pose.position);
    if (along < 25.0) continue;
    if (along > 32.0) break;
    const auto & end = pts[i].point.pose;
    const auto yaw = tf2::getYaw(end.orientation);
    const auto prefix = [&](const auto & bank, auto & out) {
      const auto k=std::find_if(bank.begin(),bank.end(),[&](const auto & p) {
        return (p.x-end.position.x)*std::cos(yaw)+(p.y-end.position.y)*std::sin(yaw)>=0.0;
      });
      // No interior point or following intrusion within 22m may be dropped.
      if (k==bank.end() || k==bank.begin() || !(dist(*k,end.position)<9.0) ||
          std::any_of(k,bank.end(),[&](const auto & p){return !(dist(p,origin)>22.0);}))
        return false;
      out.assign(bank.begin(),k+1);
      return true;
    };
    if (!prefix(current.left_bound,local.left_bound) ||
        !prefix(current.right_bound,local.right_bound) || !validCut(local)) continue;
    const auto & left=local.left_bound.back();
    const auto & right=local.right_bound.back();
    const double dx=right.x-left.x,dy=right.y-left.y;
    const double u=std::clamp(((origin.x-left.x)*dx+(origin.y-left.y)*dy)/
      std::max(1.e-12,dx*dx+dy*dy),0.0,1.0);
    if (!(std::hypot(left.x+u*dx-origin.x,left.y+u*dy-origin.y)>22.0)) continue;
    path.left_bound.swap(local.left_bound);
    path.right_bound.swap(local.right_bound);
    return true;
  }
  return false;
}
}  // namespace





#include "side_holds.inc"

void extractObstaclesFromDrivableArea(
  PathWithLaneId & path, const std::vector<DrivableAreaInfo::Obstacle> & obstacles)
{
  const BoundsTimer100 timer100("extractObstaclesFromDrivableArea");
  // Last check after resampling and combining every scene module. A crossing
  // must never become a drivable output, even if the earlier preview was valid.
  const auto original_size = path.points.size();
  PathWithLaneId failed100;
  const auto accepted = tryClipDrivableBoundsImpl100(path, obstacles, &failed100);
  if (accepted) {
    // A truncated, terminal-stop prefix is not a through-passage.
    stopGeometry(path, true, !obstacles.empty() && path.points.size() == original_size);
    if (path.points.size() == original_size) applySideHolds(path, obstacles);
    else side_proposals.clear();
    return;
  }
  for (auto & p : path.points) p.point.longitudinal_velocity_mps = 0.0F;
  side_proposals.clear();
  const bool held = stopGeometry(path, false, !obstacles.empty());
  const bool local = !held && currentStopPrefix(path, obstacles, failed100);
  static rclcpp::Clock clock(RCL_STEADY_TIME);
  RCLCPP_WARN_THROTTLE(
    rclcpp::get_logger("c_car.native_bounds"), clock, 500,
    "Final cut rejected, zero speed, stop_geometry=%s odom_s=%.3f",
    held ? "verified_banks" : local ? "current_stop_prefix" : "no_compatible_cache",rclcpp::Time(clip_frame.stamp).seconds());
}

std::vector<lanelet::ConstPoint3d> getBoundWithHatchedRoadMarkings(
  const std::vector<lanelet::ConstPoint3d> & original_bound,
  const std::shared_ptr<RouteHandler> & route_handler)
{
  // a function to get polygon with a designated point id
  const auto get_corresponding_polygon_index =
    [&](const auto & polygon, const auto & target_point_id) {
      for (size_t poly_point_idx = 0; poly_point_idx < polygon.size(); ++poly_point_idx) {
        if (polygon[poly_point_idx].id() == target_point_id) {
          // NOTE: If there are duplicated points in polygon, the early one will be returned.
          return poly_point_idx;
        }
      }
      // This means calculation has some errors.
      return polygon.size() - 1;
    };

  const auto mod = [&](const int a, const int b) {
    return (a + b) % b;  // NOTE: consider negative value
  };

  std::vector<lanelet::ConstPoint3d> expanded_bound{};

  std::optional<lanelet::Polygon3d> current_polygon{std::nullopt};
  std::vector<size_t> current_polygon_border_indices;
  // expand drivable area by hatched road markings.
  for (size_t bound_point_idx = 0; bound_point_idx < original_bound.size(); ++bound_point_idx) {
    const auto & bound_point = original_bound[bound_point_idx];
    const auto polygon = getPolygonByPoint(route_handler, bound_point, "hatched_road_markings");

    bool will_close_polygon{false};
    if (!current_polygon) {
      if (!polygon) {
        expanded_bound.push_back(bound_point);
      } else {
        // There is a new additional polygon to expand
        current_polygon = polygon;
        current_polygon_border_indices.push_back(
          get_corresponding_polygon_index(*current_polygon, bound_point.id()));
      }
    } else {
      if (!polygon || polygon.value().id() != current_polygon.value().id()) {
        will_close_polygon = true;
      } else {
        current_polygon_border_indices.push_back(
          get_corresponding_polygon_index(*current_polygon, bound_point.id()));
      }
    }

    if (bound_point_idx == original_bound.size() - 1 && current_polygon) {
      // If drivable lanes ends earlier than polygon, close the polygon
      will_close_polygon = true;
    }

    if (will_close_polygon) {
      // The current additional polygon ends to expand
      if (current_polygon_border_indices.size() == 1) {
        expanded_bound.push_back((*current_polygon)[current_polygon_border_indices.front()]);
      } else {
        const size_t current_polygon_points_num = current_polygon->size();
        const bool is_polygon_opposite_direction = [&]() {
          const size_t modulo_diff = mod(
            static_cast<int>(current_polygon_border_indices[1]) -
              static_cast<int>(current_polygon_border_indices[0]),
            current_polygon_points_num);
          return modulo_diff == 1;
        }();

        const int target_points_num =
          current_polygon_points_num - current_polygon_border_indices.size() + 1;
        for (int poly_idx = 0; poly_idx <= target_points_num; ++poly_idx) {
          const int target_poly_idx = current_polygon_border_indices.front() +
                                      poly_idx * (is_polygon_opposite_direction ? -1 : 1);
          expanded_bound.push_back(
            (*current_polygon)[mod(target_poly_idx, current_polygon_points_num)]);
        }
      }

      if (polygon.has_value() && current_polygon.has_value()) {
        if (polygon.value().id() != current_polygon.value().id()) {
          current_polygon = polygon;
          current_polygon_border_indices.clear();
          current_polygon_border_indices.push_back(
            get_corresponding_polygon_index(current_polygon.value(), bound_point.id()));
          continue;
        }
      }

      current_polygon = std::nullopt;
      current_polygon_border_indices.clear();
    }
  }

  return expanded_bound;
}

std::vector<lanelet::ConstPoint3d> getBoundWithIntersectionAreas(
  const std::vector<lanelet::ConstPoint3d> & original_bound,
  const std::shared_ptr<RouteHandler> & route_handler,
  const std::vector<DrivableLanes> & drivable_lanes, const bool is_left)
{
  std::vector<lanelet::ConstPoint3d> expanded_bound = original_bound;

  // expand drivable area by using intersection area.
  for (const auto & drivable_lane : drivable_lanes) {
    const auto edge_lanelet = is_left ? drivable_lane.left_lane : drivable_lane.right_lane;
    const auto lanelet_bound = is_left ? edge_lanelet.leftBound3d() : edge_lanelet.rightBound3d();

    if (lanelet_bound.size() < 2) {
      continue;
    }

    const std::string id = edge_lanelet.attributeOr("intersection_area", "else");
    if (id == "else") {
      continue;
    }

    if (!std::atoi(id.c_str())) {
      continue;
    }

    // Step1. extract intersection partial bound.
    std::vector<lanelet::ConstPoint3d> intersection_bound{};
    {
      const auto polygon_opt =
        route_handler->getLaneletMapPtr()->polygonLayer.find(std::atoi(id.c_str()));
      if (polygon_opt == route_handler->getLaneletMapPtr()->polygonLayer.end()) {
        continue;
      }
      const auto & polygon = *polygon_opt;

      const auto is_clockwise_polygon =
        boost::geometry::is_valid(lanelet::utils::to2D(polygon.basicPolygon()));
      const auto is_clockwise_iteration = is_clockwise_polygon ? is_left : !is_left;

      const auto intersection_bound_itr_init = std::find_if(
        polygon.begin(), polygon.end(),
        [&lanelet_bound](const auto & p) { return p.id() == lanelet_bound.front().id(); });

      const auto intersection_bound_itr_last = std::find_if(
        polygon.begin(), polygon.end(),
        [&lanelet_bound](const auto & p) { return p.id() == lanelet_bound.back().id(); });

      if (
        intersection_bound_itr_init == polygon.end() ||
        intersection_bound_itr_last == polygon.end()) {
        continue;
      }

      // extract line strings between start_idx and end_idx.
      const size_t start_idx = std::distance(polygon.begin(), intersection_bound_itr_init);
      const size_t end_idx = std::distance(polygon.begin(), intersection_bound_itr_last);

      intersection_bound =
        extractBoundFromPolygon(polygon, start_idx, end_idx, is_clockwise_iteration);
    }

    // Step2. check shared bound point.
    const auto shared_point_itr_init =
      std::find_if(expanded_bound.begin(), expanded_bound.end(), [&](const auto & p) {
        return std::any_of(
          intersection_bound.begin(), intersection_bound.end(),
          [&](const auto & point) { return point.id() == p.id(); });
      });

    const auto shared_point_itr_last =
      std::find_if(expanded_bound.rbegin(), expanded_bound.rend(), [&](const auto & p) {
        return std::any_of(
          intersection_bound.rbegin(), intersection_bound.rend(),
          [&](const auto & point) { return point.id() == p.id(); });
      });

    if (
      shared_point_itr_init == expanded_bound.end() ||
      shared_point_itr_last == expanded_bound.rend()) {
      continue;
    }

    // Step3. overwrite duplicate drivable bound by intersection bound.
    {
      const auto trim_point_itr_init = std::find_if(
        intersection_bound.begin(), intersection_bound.end(),
        [&](const auto & p) { return p.id() == shared_point_itr_init->id(); });

      const auto trim_point_itr_last = std::find_if(
        intersection_bound.begin(), intersection_bound.end(),
        [&](const auto & p) { return p.id() == shared_point_itr_last->id(); });

      if (
        trim_point_itr_init == intersection_bound.end() ||
        trim_point_itr_last == intersection_bound.end()) {
        continue;
      }

      // TODO(Satoshi OTA): remove this guard.
      if (
        std::distance(intersection_bound.begin(), trim_point_itr_last) <
        std::distance(intersection_bound.begin(), trim_point_itr_init)) {
        continue;
      }

      std::vector<lanelet::ConstPoint3d> tmp_bound{};

      tmp_bound.insert(tmp_bound.end(), expanded_bound.begin(), shared_point_itr_init);
      tmp_bound.insert(tmp_bound.end(), trim_point_itr_init, trim_point_itr_last);
      tmp_bound.insert(
        tmp_bound.end(), std::next(shared_point_itr_last).base(), expanded_bound.end());

      expanded_bound = tmp_bound;
    }
  }

  return expanded_bound;
}

std::pair<std::vector<lanelet::ConstPoint3d>, bool> getBoundWithFreeSpaceAreas(
  const std::vector<lanelet::ConstPoint3d> & original_bound,
  const std::vector<lanelet::ConstPoint3d> & other_side_bound,
  const std::shared_ptr<const PlannerData> planner_data, const bool is_left)
{
  using autoware_utils::get_pose;
  using autoware_utils::pose2transform;
  using autoware_utils::transform_vector;
  using lanelet::utils::to2D;
  using lanelet::utils::conversion::toGeomMsgPt;
  using lanelet::utils::conversion::toLaneletPoint;

  const auto & route_handler = planner_data->route_handler;
  const auto & ego_pose = planner_data->self_odometry->pose.pose;

  auto polygons = lanelet::utils::query::getAllParkingLots(route_handler->getLaneletMapPtr());
  if (polygons.empty()) {
    return std::make_pair(original_bound, false);
  }

  std::sort(polygons.begin(), polygons.end(), [&ego_pose](const auto & a, const auto & b) {
    const double a_distance = boost::geometry::distance(
      to2D(a).basicPolygon(), to2D(toLaneletPoint(ego_pose.position)).basicPoint());
    const double b_distance = boost::geometry::distance(
      to2D(b).basicPolygon(), to2D(toLaneletPoint(ego_pose.position)).basicPoint());
    return a_distance < b_distance;
  });

  const auto & polygon = polygons.front();

  const auto original_bound_itr =
    std::find_if(original_bound.begin(), original_bound.end(), [&polygon](const auto & p) {
      return std::any_of(polygon.begin(), polygon.end(), [&p](const auto & p_outer) {
        return p.id() == p_outer.id();
      });
    });

  const auto original_bound_rev_itr =
    std::find_if(original_bound.rbegin(), original_bound.rend(), [&polygon](const auto & p) {
      return std::any_of(polygon.begin(), polygon.end(), [&p](const auto & p_outer) {
        return p.id() == p_outer.id();
      });
    });

  const auto other_side_bound_itr =
    std::find_if(other_side_bound.begin(), other_side_bound.end(), [&polygon](const auto & p) {
      return std::any_of(polygon.begin(), polygon.end(), [&p](const auto & p_outer) {
        return p.id() == p_outer.id();
      });
    });

  if (
    original_bound_itr == original_bound.end() || other_side_bound_itr == other_side_bound.end()) {
    return std::make_pair(original_bound, false);
  }

  const auto footprint = planner_data->parameters.vehicle_info.createFootprint();
  const auto vehicle_polygon = transform_vector(footprint, pose2transform(ego_pose));
  const auto is_driving_freespace =
    !boost::geometry::disjoint(vehicle_polygon, to2D(polygon).basicPolygon());

  const auto is_clockwise_polygon = boost::geometry::is_valid(to2D(polygon.basicPolygon()));
  const auto is_clockwise_iteration = is_clockwise_polygon ? is_left : !is_left;

  const auto extract_bound_from_polygon = [&polygon, &is_clockwise_iteration](
                                            const auto & start_id, const auto & end_id) {
    const auto start_point_itr = std::find_if(
      polygon.begin(), polygon.end(), [&](const auto & p) { return p.id() == start_id; });

    const auto end_point_itr = std::find_if(
      polygon.begin(), polygon.end(), [&](const auto & p) { return p.id() == end_id; });

    // extract line strings between start_idx and end_idx.
    const size_t start_idx = std::distance(polygon.begin(), start_point_itr);
    const size_t end_idx = std::distance(polygon.begin(), end_point_itr);

    return extractBoundFromPolygon(polygon, start_idx, end_idx, is_clockwise_iteration);
  };

  const auto get_bound_edge = [&ego_pose, &is_driving_freespace, &is_left](
                                const auto & bound, const auto trim_behind_bound) {
    if (!is_driving_freespace) {
      return bound;
    }

    const auto p_offset = autoware_utils::calc_offset_pose(
      ego_pose, (trim_behind_bound ? -100.0 : 100.0), (is_left ? 0.1 : -0.1), 0.0);

    std::vector<lanelet::ConstPoint3d> ret;
    for (size_t i = 1; i < bound.size(); ++i) {
      const auto intersect = autoware_utils::intersect(
        ego_pose.position, p_offset.position, toGeomMsgPt(bound.at(i - 1)),
        toGeomMsgPt(bound.at(i)));

      ret.push_back(bound.at(i - 1));

      if (intersect.has_value()) {
        ret.emplace_back(
          lanelet::InvalId, intersect.value().x, intersect.value().y, toGeomMsgPt(bound.at(i)).z);
        break;
      }
    }

    return ret;
  };

  std::vector<lanelet::ConstPoint3d> expanded_bound;

  enum class RouteCase {
    ROUTE_IS_PASS_THROUGH_FREESPACE = 0,
    GOAL_POS_IS_IN_FREESPACE,
    INIT_POS_IS_IN_FREESPACE,
    OTHER,
  };

  const auto route_case = [&]() {
    if (original_bound_itr->id() != original_bound_rev_itr->id()) {
      return RouteCase::ROUTE_IS_PASS_THROUGH_FREESPACE;
    } else if (boost::geometry::within(
                 to2D(original_bound.front().basicPoint()), to2D(polygon).basicPolygon())) {
      return RouteCase::INIT_POS_IS_IN_FREESPACE;
    } else if (boost::geometry::within(
                 to2D(original_bound.back().basicPoint()), to2D(polygon).basicPolygon())) {
      return RouteCase::GOAL_POS_IS_IN_FREESPACE;
    }
    return RouteCase::OTHER;
  }();

  switch (route_case) {
    case RouteCase::ROUTE_IS_PASS_THROUGH_FREESPACE: {
      const auto polygon_bound =
        extract_bound_from_polygon(original_bound_itr->id(), original_bound_rev_itr->id());

      expanded_bound.insert(expanded_bound.end(), original_bound.begin(), original_bound_itr);
      expanded_bound.insert(expanded_bound.end(), polygon_bound.begin(), polygon_bound.end());
      expanded_bound.insert(
        expanded_bound.end(), std::next(original_bound_rev_itr).base(), original_bound.end());
      break;
    }
    case RouteCase::INIT_POS_IS_IN_FREESPACE: {
      auto polygon_bound =
        extract_bound_from_polygon(other_side_bound_itr->id(), original_bound_itr->id());
      std::reverse(polygon_bound.begin(), polygon_bound.end());
      auto bound_edge = get_bound_edge(polygon_bound, true);
      std::reverse(bound_edge.begin(), bound_edge.end());

      expanded_bound.insert(expanded_bound.end(), bound_edge.begin(), bound_edge.end());
      expanded_bound.insert(expanded_bound.end(), original_bound_itr, original_bound.end());
      break;
    }
    case RouteCase::GOAL_POS_IS_IN_FREESPACE: {
      const auto polygon_bound =
        extract_bound_from_polygon(original_bound_itr->id(), other_side_bound_itr->id());
      const auto bound_edge = get_bound_edge(polygon_bound, false);

      expanded_bound.insert(expanded_bound.end(), original_bound.begin(), original_bound_itr);
      expanded_bound.insert(expanded_bound.end(), bound_edge.begin(), bound_edge.end());
      break;
    }
    case RouteCase::OTHER: {
      expanded_bound = original_bound;
      break;
    }
    default:
      throw std::domain_error("invalid case.");
  }

  const auto skip_post_process = route_case == RouteCase::INIT_POS_IS_IN_FREESPACE ||
                                 route_case == RouteCase::GOAL_POS_IS_IN_FREESPACE ||
                                 is_driving_freespace;
  return std::make_pair(expanded_bound, skip_post_process);
}

std::vector<geometry_msgs::msg::Point> postProcess(
  const std::vector<geometry_msgs::msg::Point> & original_bound, const PathWithLaneId & path,
  const std::shared_ptr<const PlannerData> planner_data,
  const std::vector<DrivableLanes> & drivable_lanes, const bool is_left,
  const bool is_driving_forward)
{
  const BoundsTimer100 timer100("postProcess");
  const auto lanelets = utils::transformToLanelets(drivable_lanes);
  const auto & current_pose = planner_data->self_odometry->pose.pose;
  const auto & route_handler = planner_data->route_handler;
  const auto & vehicle_length = planner_data->parameters.vehicle_length;
  constexpr double overlap_threshold = 0.01;

  if (original_bound.size() < 2) {
    return original_bound;
  }

  const auto addPoints = [](
                           const lanelet::ConstLineString3d & points,
                           std::vector<geometry_msgs::msg::Point> & bound) {
    for (const auto & bound_p : points) {
      const auto cp = lanelet::utils::conversion::toGeomMsgPt(bound_p);
      if (bound.empty() || autoware_utils::calc_distance2d(cp, bound.back()) > overlap_threshold) {
        bound.push_back(cp);
      }
    }
  };

  const auto has_overlap =
    [&](const lanelet::ConstLanelet & lane, const lanelet::ConstLanelets & ignore_lanelets = {}) {
      for (const auto & transformed_lane : lanelets) {
        if (checkHasSameLane(ignore_lanelets, transformed_lane)) {
          continue;
        }
        if (boost::geometry::intersects(
              lane.polygon2d().basicPolygon(), transformed_lane.polygon2d().basicPolygon())) {
          return true;
        }
      }
      return false;
    };

  std::vector<geometry_msgs::msg::Point> processed_bound;
  std::vector<geometry_msgs::msg::Point> tmp_bound = original_bound;

  // Insert points after goal
  lanelet::ConstLanelet goal_lanelet;
  if (route_handler->getGoalLanelet(&goal_lanelet) && checkHasSameLane(lanelets, goal_lanelet)) {
    const auto lanes_after_goal = route_handler->getLanesAfterGoal(vehicle_length);
    const auto next_lanes_after_goal = route_handler->getNextLanelets(goal_lanelet);
    const auto goal_left_lanelet = route_handler->getLeftLanelet(goal_lanelet);
    const auto goal_right_lanelet = route_handler->getRightLanelet(goal_lanelet);
    lanelet::ConstLanelets goal_lanelets = {goal_lanelet};
    if (goal_left_lanelet.has_value()) {
      goal_lanelets.push_back(goal_left_lanelet.value());
    }
    if (goal_right_lanelet.has_value()) {
      goal_lanelets.push_back(goal_right_lanelet.value());
    }

    for (const auto & lane : lanes_after_goal) {
      // If lane is already in the transformed lanes, ignore it
      if (checkHasSameLane(lanelets, lane)) {
        continue;
      }
      // Check if overlapped
      const bool is_overlapped =
        (checkHasSameLane(next_lanes_after_goal, lane) ? has_overlap(lane, goal_lanelets)
                                                       : has_overlap(lane));
      if (is_overlapped) {
        continue;
      }

      if (is_left) {
        addPoints(lane.leftBound3d(), tmp_bound);
      } else {
        addPoints(lane.rightBound3d(), tmp_bound);
      }
    }
  }

  if (!is_driving_forward) {
    std::reverse(tmp_bound.begin(), tmp_bound.end());
  }

  const auto start_idx = [&]() {
    const size_t current_seg_idx = planner_data->findEgoSegmentIndex(path.points);
    const auto cropped_path_points = autoware::motion_utils::cropPoints(
      path.points, current_pose.position, current_seg_idx,
      planner_data->parameters.forward_path_length,
      planner_data->parameters.backward_path_length + planner_data->parameters.input_path_interval);

    constexpr double front_length = 0.5;
    const auto front_pose =
      cropped_path_points.empty() ? current_pose : cropped_path_points.front().point.pose;
    const size_t front_start_idx =
      findNearestSegmentIndexFromLateralDistance(tmp_bound, front_pose, M_PI_2);
    const auto start_point =
      calcLongitudinalOffsetStartPoint(tmp_bound, front_pose, front_start_idx, -front_length);

    // Insert a start point
    processed_bound.push_back(start_point);

    const auto p_tmp =
      geometry_msgs::build<Pose>().position(start_point).orientation(front_pose.orientation);
    return findNearestSegmentIndexFromLateralDistance(tmp_bound, p_tmp, M_PI_2);
  }();

  // Get Closest segment for the goal point
  const auto [goal_idx, goal_point] = [&]() {
    const auto goal_pose = path.points.empty() ? current_pose : path.points.back().point.pose;
    const size_t goal_start_idx =
      findNearestSegmentIndexFromLateralDistance(tmp_bound, goal_pose, M_PI_2);
    const auto goal_point =
      calcLongitudinalOffsetGoalPoint(tmp_bound, goal_pose, goal_start_idx, vehicle_length);
    const auto p_tmp =
      geometry_msgs::build<Pose>().position(goal_point).orientation(goal_pose.orientation);
    const size_t goal_idx = std::max(
      goal_start_idx, findNearestSegmentIndexFromLateralDistance(tmp_bound, p_tmp, M_PI_2));

    return std::make_pair(goal_idx, goal_point);
  }();

  // Insert middle points
  for (size_t i = start_idx + 1; i <= goal_idx; ++i) {
    const auto & next_point = tmp_bound.at(i);
    const double dist = autoware_utils::calc_distance2d(processed_bound.back(), next_point);
    if (dist > overlap_threshold) {
      processed_bound.push_back(next_point);
    }
  }

  // Insert a goal point
  if (autoware_utils::calc_distance2d(processed_bound.back(), goal_point) > overlap_threshold) {
    processed_bound.push_back(goal_point);
  }

  return removeSharpPoints(processed_bound);
}

// calculate bounds from drivable lanes and hatched road markings
static std::pair<std::vector<Point>, bool> prepareBound(
  const std::shared_ptr<const PlannerData> planner_data,
  const std::vector<DrivableLanes> & drivable_lanes,
  const bool enable_expanding_hatched_road_markings, const bool enable_expanding_intersection_areas,
  const bool enable_expanding_freespace_areas, const bool is_left)
{
  using autoware::motion_utils::removeOverlapPoints;

  const auto & route_handler = planner_data->route_handler;

  // a function to convert drivable lanes to points without duplicated points
  const auto convert_to_points = [](const auto & drivable_lanes, const auto is_left) {
    constexpr double overlap_threshold = 0.01;

    std::vector<lanelet::ConstPoint3d> points;
    for (const auto & drivable_lane : drivable_lanes) {
      const auto bound =
        is_left ? drivable_lane.left_lane.leftBound3d() : drivable_lane.right_lane.rightBound3d();
      for (const auto & point : bound) {
        if (
          points.empty() ||
          overlap_threshold < (points.back().basicPoint2d() - point.basicPoint2d()).norm()) {
          points.push_back(point);
        }
      }
    }
    return points;
  };

  const auto to_ros_point = [](const std::vector<lanelet::ConstPoint3d> & bound) {
    std::vector<Point> ret{};
    std::for_each(bound.begin(), bound.end(), [&](const auto & p) {
      ret.push_back(lanelet::utils::conversion::toGeomMsgPt(p));
    });
    return ret;
  };

  // Step1. create drivable bound from drivable lanes.
  auto [bound_points, skip_post_process] = [&]() {
    if (!enable_expanding_freespace_areas) {
      return std::make_pair(convert_to_points(drivable_lanes, is_left), false);
    }
    return getBoundWithFreeSpaceAreas(
      convert_to_points(drivable_lanes, is_left), convert_to_points(drivable_lanes, !is_left),
      planner_data, is_left);
  }();

  // if there is no drivable area defined by polygon, return original drivable bound.
  // if there are hatched road markings, expand drivable bound with the polygon.
  // if there are intersection areas, expand drivable bound with the polygon.
  if (enable_expanding_hatched_road_markings) {
    bound_points = getBoundWithHatchedRoadMarkings(bound_points, route_handler);
  }

  if (enable_expanding_intersection_areas) {
    bound_points =
      getBoundWithIntersectionAreas(bound_points, route_handler, drivable_lanes, is_left);
  }

  return {removeOverlapPoints(to_ros_point(bound_points)), skip_post_process};
}

// calculate bounds from drivable lanes and hatched road markings
std::vector<geometry_msgs::msg::Point> calcBound(
  const PathWithLaneId & path, const std::shared_ptr<const PlannerData> planner_data,
  const std::vector<DrivableLanes> & drivable_lanes,
  const bool enable_expanding_hatched_road_markings, const bool enable_expanding_intersection_areas,
  const bool enable_expanding_freespace_areas, const bool is_left, const bool is_driving_forward)
{
  auto [bound, skip] = prepareBound(
    planner_data, drivable_lanes, enable_expanding_hatched_road_markings,
    enable_expanding_intersection_areas, enable_expanding_freespace_areas, is_left);
  if (skip) return bound;
  auto result = postProcess(bound, path, planner_data, drivable_lanes, is_left, is_driving_forward);
  // Use the same map stations during the avoidance feasibility check, before
  // target selection. Each invocation retains its caller's lane expansion flags.
  const auto & dp = planner_data->drivable_area_expansion_parameters;
  if (!is_driving_forward || bound.size() < 4 || !isSamePoint(bound.front(), bound.back()) ||
      (dp.drivable_area_left_bound_offset <= 0.0 && dp.drivable_area_right_bound_offset <= 0.0)) {
    return result;
  }
  auto [other, skip_other] = prepareBound(
    planner_data, drivable_lanes, enable_expanding_hatched_road_markings,
    enable_expanding_intersection_areas, enable_expanding_freespace_areas, !is_left);
  if (skip_other) return result;
  auto opposite = postProcess(other, path, planner_data, drivable_lanes, !is_left, true);
  PathWithLaneId feasibility_path;
  feasibility_path.points = path.points;
  if (!restoreExpandedCycle(
        feasibility_path, *planner_data, drivable_lanes,
        is_left ? bound : other, is_left ? other : bound,
        is_left ? result : opposite, is_left ? opposite : result)) {
    // Never open the full offset ring on failure. The final paired check in
    // generateDrivableArea is authoritative and holds ambiguous output stopped.
    static rclcpp::Clock clock(RCL_STEADY_TIME);
    RCLCPP_WARN_THROTTLE(
      rclcpp::get_logger("c_car.native_bounds"), clock, 2000,
      "Unable to restore expanded preselection bounds, retaining original clipping");
  }
  return result;
}

std::vector<DrivableLanes> combineDrivableLanes(
  const std::vector<DrivableLanes> & original_drivable_lanes_vec,
  const std::vector<DrivableLanes> & new_drivable_lanes_vec)
{
  const auto has_same_lane =
    [](const lanelet::ConstLanelet & target_lane, const lanelet::ConstLanelets & lanes) {
      return std::find_if(lanes.begin(), lanes.end(), [&](const auto & ll) {
               return ll.id() == target_lane.id() &&
                      ll.rightBound3d().id() == target_lane.rightBound3d().id() &&
                      ll.leftBound3d().id() == target_lane.leftBound3d().id();
             }) != lanes.end();
    };

  const auto convert_to_lanes = [](const DrivableLanes & drivable_lanes) {
    auto lanes = drivable_lanes.middle_lanes;
    lanes.push_back(drivable_lanes.right_lane);
    lanes.push_back(drivable_lanes.left_lane);
    return lanes;
  };

  auto updated_drivable_lanes_vec = original_drivable_lanes_vec;
  size_t new_drivable_lanes_idx = 0;
  for (auto & updated_drivable_lanes : updated_drivable_lanes_vec) {
    // calculated corresponding index of new_drivable_lanes
    const auto opt_new_drivable_lanes_idx = [&]() -> std::optional<size_t> {
      for (size_t n_idx = 0; n_idx < new_drivable_lanes_vec.size(); ++n_idx) {
        for (const auto & ll : convert_to_lanes(updated_drivable_lanes)) {
          if (has_same_lane(ll, convert_to_lanes(new_drivable_lanes_vec.at(n_idx)))) {
            return n_idx;
          }
        }
      }
      return std::nullopt;
    }();
    if (!opt_new_drivable_lanes_idx) {
      continue;
    }
    new_drivable_lanes_idx = *opt_new_drivable_lanes_idx;
    const auto & new_drivable_lanes = new_drivable_lanes_vec.at(new_drivable_lanes_idx);

    // update left lane
    if (has_same_lane(updated_drivable_lanes.left_lane, convert_to_lanes(new_drivable_lanes))) {
      updated_drivable_lanes.left_lane = new_drivable_lanes.left_lane;
    }
    // update right lane
    if (has_same_lane(updated_drivable_lanes.right_lane, convert_to_lanes(new_drivable_lanes))) {
      updated_drivable_lanes.right_lane = new_drivable_lanes.right_lane;
    }
    // update middle lanes
    for (const auto & middle_lane : convert_to_lanes(new_drivable_lanes)) {
      if (!has_same_lane(middle_lane, convert_to_lanes(updated_drivable_lanes))) {
        updated_drivable_lanes.middle_lanes.push_back(middle_lane);
      }
    }

    // validate middle lanes
    auto & middle_lanes = updated_drivable_lanes.middle_lanes;
    if (has_same_lane(updated_drivable_lanes.right_lane, middle_lanes)) {
      middle_lanes.erase(
        std::remove(
          std::begin(middle_lanes), std::end(middle_lanes), updated_drivable_lanes.right_lane),
        std::cend(middle_lanes));
    }
    if (has_same_lane(updated_drivable_lanes.left_lane, middle_lanes)) {
      middle_lanes.erase(
        std::remove(
          std::begin(middle_lanes), std::end(middle_lanes), updated_drivable_lanes.left_lane),
        std::cend(middle_lanes));
    }
  }
  // NOTE: If original_drivable_lanes_vec is shorter than new_drivable_lanes_vec, push back remained
  // new_drivable_lanes_vec.
  if (new_drivable_lanes_idx + 1 < new_drivable_lanes_vec.size()) {
    updated_drivable_lanes_vec.insert(
      updated_drivable_lanes_vec.end(), new_drivable_lanes_vec.begin() + new_drivable_lanes_idx + 1,
      new_drivable_lanes_vec.end());
  }

  return updated_drivable_lanes_vec;
}

DrivableAreaInfo combineDrivableAreaInfo(
  const DrivableAreaInfo & drivable_area_info1, const DrivableAreaInfo & drivable_area_info2)
{
  DrivableAreaInfo combined_drivable_area_info;

  // drivable lanes
  combined_drivable_area_info.drivable_lanes =
    combineDrivableLanes(drivable_area_info1.drivable_lanes, drivable_area_info2.drivable_lanes);

  // obstacles
  for (const auto & obstacle : drivable_area_info1.obstacles) {
    combined_drivable_area_info.obstacles.push_back(obstacle);
  }
  for (const auto & obstacle : drivable_area_info2.obstacles) {
    combined_drivable_area_info.obstacles.push_back(obstacle);
  }

  // enable expanding hatched road markings
  combined_drivable_area_info.enable_expanding_hatched_road_markings =
    drivable_area_info1.enable_expanding_hatched_road_markings ||
    drivable_area_info2.enable_expanding_hatched_road_markings;

  // enable expanding intersection areas
  combined_drivable_area_info.enable_expanding_intersection_areas =
    drivable_area_info1.enable_expanding_intersection_areas ||
    drivable_area_info2.enable_expanding_intersection_areas;

  // enable expanding freespace areas
  combined_drivable_area_info.enable_expanding_freespace_areas =
    drivable_area_info1.enable_expanding_freespace_areas ||
    drivable_area_info2.enable_expanding_freespace_areas;

  // drivable margin
  combined_drivable_area_info.drivable_margin =
    std::max(drivable_area_info1.drivable_margin, drivable_area_info2.drivable_margin);

  return combined_drivable_area_info;
}

lanelet::ConstLanelets combineLanelets(
  const lanelet::ConstLanelets & base_lanes, const lanelet::ConstLanelets & added_lanes)
{
  lanelet::ConstLanelets combined_lanes = base_lanes;
  for (const auto & added_lane : added_lanes) {
    const auto it = std::find_if(
      combined_lanes.begin(), combined_lanes.end(),
      [&added_lane](const lanelet::ConstLanelet & lane) { return lane.id() == added_lane.id(); });
    if (it == combined_lanes.end()) {
      combined_lanes.push_back(added_lane);
    }
  }

  return combined_lanes;
}
}  // namespace autoware::behavior_path_planner::utils
