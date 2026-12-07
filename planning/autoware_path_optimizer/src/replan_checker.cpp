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

#include "autoware/path_optimizer/replan_checker.hpp"

#include "autoware/motion_utils/trajectory/trajectory.hpp"
#include "autoware/path_optimizer/utils/trajectory_utils.hpp"
#include "autoware_utils/geometry/geometry.hpp"
#include "autoware_utils/ros/update_param.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <vector>

namespace autoware::path_optimizer
{
namespace
{
// Arc lengths are relative to the vehicle projection, not to the first sample of a rolling path.
struct LocalPolyline
{
  std::vector<geometry_msgs::msg::Point> points;
  std::vector<double> station;

  template<class Points>
  LocalPolyline(const Points & line, const geometry_msgs::msg::Pose & ego)
  {
    points.reserve(line.size());
    station.reserve(line.size());
    double ego_station = 0.0;
    double best = std::numeric_limits<double>::infinity();
    for (const auto & value : line) {
      const auto q = autoware_utils::get_point(value);
      if (points.empty()) {
        points.push_back(q);
        station.push_back(0.0);
        continue;
      }
      const auto & a = points.back();
      const double dx = q.x - a.x, dy = q.y - a.y;
      const double length = std::hypot(dx, dy);
      if (length < 1e-6) continue;
      const double u = std::clamp(
        ((ego.position.x - a.x) * dx + (ego.position.y - a.y) * dy) / (length * length), 0.0, 1.0);
      const double distance = std::hypot(ego.position.x-a.x-u*dx, ego.position.y-a.y-u*dy);
      if (distance < best) {
        best = distance;
        ego_station = station.back() + u*length;
      }
      points.push_back(q);
      station.push_back(station.back() + length);
    }
    for (auto & relative : station) relative -= ego_station;
  }

  geometry_msgs::msg::Point at(double s, size_t & i) const
  {
    while (i + 2 < points.size() && station[i+1] <= s) ++i;
    const double u = (s-station[i]) / (station[i+1]-station[i]);
    auto p = points[i];
    p.x += u*(points[i+1].x-p.x);
    p.y += u*(points[i+1].y-p.y);
    return p;
  }

  bool matches(const LocalPolyline & other, double horizon, double tolerance) const
  {
    if (points.size() < 2 || other.points.size() < 2) return false;
    // The union of vertices checks every bend in both overlapping polylines, even
    // if one publisher added or removed sampling points or trimmed its start.
    double s = std::max(station.front(), other.station.front());
    const double end = std::min({horizon, station.back(), other.station.back()});
    if (end <= s) return false;
    size_t i = 0, j = 0;
    for (;;) {
      if (autoware_utils::calc_distance2d(at(s,i), other.at(s,j)) > tolerance) return false;
      if (s >= end) return true;
      s = std::min({end, station[i+1], other.station[j+1]});
    }
  }
};
}  // namespace

ReplanChecker::ReplanChecker(rclcpp::Node * node, const EgoNearestParam & ego_nearest_param)
: ego_nearest_param_(ego_nearest_param), logger_(node->get_logger().get_child("replan_checker"))
{
  max_path_shape_around_ego_lat_dist_ =
    node->declare_parameter<double>("replan.max_path_shape_around_ego_lat_dist");
  max_path_shape_forward_lat_dist_ =
    node->declare_parameter<double>("replan.max_path_shape_forward_lat_dist");
  max_path_shape_forward_lon_dist_ =
    node->declare_parameter<double>("replan.max_path_shape_forward_lon_dist");
  max_ego_moving_dist_ = node->declare_parameter<double>("replan.max_ego_moving_dist");
  max_goal_moving_dist_ = node->declare_parameter<double>("replan.max_goal_moving_dist");
  max_delta_time_sec_ = node->declare_parameter<double>("replan.max_delta_time_sec");
}

void ReplanChecker::onParam(const std::vector<rclcpp::Parameter> & parameters)
{
  using autoware_utils::update_param;

  update_param<double>(
    parameters, "replan.max_path_shape_around_ego_lat_dist", max_path_shape_around_ego_lat_dist_);
  update_param<double>(
    parameters, "replan.max_path_shape_forward_lat_dist", max_path_shape_forward_lat_dist_);
  update_param<double>(
    parameters, "replan.max_path_shape_forward_lon_dist", max_path_shape_forward_lon_dist_);
  update_param<double>(parameters, "replan.max_ego_moving_dist", max_ego_moving_dist_);
  update_param<double>(parameters, "replan.max_goal_moving_dist", max_goal_moving_dist_);
  update_param<double>(parameters, "replan.max_delta_time_sec", max_delta_time_sec_);
}

bool ReplanChecker::isResetRequired(const PlannerData & planner_data) const
{
  return !last_solved_input_ || !prev_ego_pose_ptr_ ||
         planner_data.header.frame_id != last_solved_input_->header.frame_id ||
         autoware_utils::calc_distance2d(planner_data.ego_pose, *prev_ego_pose_ptr_) >
           max_ego_moving_dist_;
}

bool ReplanChecker::isReplanRequired(
  const PlannerData & p, const rclcpp::Time & current_time) const
{
  if (!prev_replanned_time_ptr_ || !last_solved_input_) return true;
  const auto & old = *last_solved_input_;
  const auto elapsed = (current_time - *prev_replanned_time_ptr_).seconds();
  if (elapsed < 0.0 || (max_delta_time_sec_ > 0.0 && elapsed > max_delta_time_sec_)) {
    return true;
  }
  const LocalPolyline current(p.traj_points, p.ego_pose);
  const LocalPolyline reference(old.traj_points, p.ego_pose);
  const auto matches = [&](const LocalPolyline & a, const LocalPolyline & b) {
    return a.matches(b, max_path_shape_forward_lon_dist_, max_path_shape_forward_lat_dist_);
  };
  if (!matches(current, reference) ||
      !matches(LocalPolyline(p.left_bound, p.ego_pose), LocalPolyline(old.left_bound, p.ego_pose)) ||
      !matches(LocalPolyline(p.right_bound, p.ego_pose), LocalPolyline(old.right_bound, p.ego_pose))) {
    return true;
  }
  const bool goal_changed =
    autoware_utils::calc_distance2d(p.traj_points.back(), old.traj_points.back()) > 0.01;
  // A new endpoint inside the retained corridor must trim the old goal immediately.
  // A window extending along the same road can keep the overlapping geometry.
  if (goal_changed && current.station.back() + 0.01 < reference.station.back()) return true;
  return isPathAroundEgoChanged(p, old.traj_points) ||
         (goal_changed && current.station.back() <= reference.station.back() &&
          isPathGoalChanged(p, old.traj_points));
}

void ReplanChecker::updateData(
  const PlannerData & p, const bool accepted_new_geometry, const rclcpp::Time & current_time)
{
  prev_ego_pose_ptr_ = std::make_shared<geometry_msgs::msg::Pose>(p.ego_pose);
  if (accepted_new_geometry) {
    last_solved_input_ = std::make_shared<PlannerData>(p);
    prev_replanned_time_ptr_ = std::make_shared<rclcpp::Time>(current_time);
  }
}

bool ReplanChecker::isPathAroundEgoChanged(
  const PlannerData & planner_data, const std::vector<TrajectoryPoint> & prev_traj_points) const
{
  const auto & p = planner_data;

  // calculate ego's lateral offset to previous trajectory points
  const auto prev_ego_seg_idx =
    trajectory_utils::findEgoSegmentIndex(prev_traj_points, p.ego_pose, ego_nearest_param_);
  const double prev_ego_lat_offset = autoware::motion_utils::calcLateralOffset(
    prev_traj_points, p.ego_pose.position, prev_ego_seg_idx);

  // calculate ego's lateral offset to current trajectory points
  const auto ego_seg_idx =
    trajectory_utils::findEgoSegmentIndex(p.traj_points, p.ego_pose, ego_nearest_param_);
  const double ego_lat_offset =
    autoware::motion_utils::calcLateralOffset(p.traj_points, p.ego_pose.position, ego_seg_idx);

  const double diff_ego_lat_offset = prev_ego_lat_offset - ego_lat_offset;
  if (std::abs(diff_ego_lat_offset) < max_path_shape_around_ego_lat_dist_) {
    return false;
  }

  return true;
}

bool ReplanChecker::isPathGoalChanged(
  const PlannerData & planner_data, const std::vector<TrajectoryPoint> & prev_traj_points) const
{
  const auto & p = planner_data;

  // check if the vehicle is stopping
  constexpr double min_vel = 1e-3;
  if (min_vel < std::abs(p.ego_vel)) {
    return false;
  }

  const double goal_moving_dist =
    autoware_utils::calc_distance2d(p.traj_points.back(), prev_traj_points.back());
  if (goal_moving_dist < max_goal_moving_dist_) {
    return false;
  }

  return true;
}
}  // namespace autoware::path_optimizer
