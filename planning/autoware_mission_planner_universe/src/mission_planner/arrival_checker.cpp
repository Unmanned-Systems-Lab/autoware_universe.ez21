// Copyright 2022 TIER IV, Inc.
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

#include "arrival_checker.hpp"

#include <autoware_utils/geometry/geometry.hpp>
#include <autoware_utils/math/normalization.hpp>
#include <autoware_utils/math/unit_conversion.hpp>
#include <tf2/utils.hpp>

#include <cmath>
#include <stdexcept>

namespace autoware::mission_planner_universe
{
namespace
{
// A gap in the odometry stream cannot count as observed standstill.
constexpr double max_odometry_gap_s = 0.5;
}  // namespace

ArrivalChecker::ArrivalChecker(rclcpp::Node * node) : clock_(node->get_clock())
{
  const double angle_deg = node->declare_parameter<double>("arrival_check_angle_deg");
  angle_ = autoware_utils::deg2rad(angle_deg);
  arrival_check_lateral_distance_ =
    node->declare_parameter<double>("arrival_check_lateral_distance");
  arrival_check_longitudinal_undershoot_distance_ =
    node->declare_parameter<double>("arrival_check_longitudinal_undershoot_distance");
  arrival_check_longitudinal_overshoot_distance_ =
    node->declare_parameter<double>("arrival_check_longitudinal_overshoot_distance");
  duration_ = node->declare_parameter<double>("arrival_check_duration");
  stopped_speed_mps_ = node->declare_parameter<double>("arrival_check_stopped_speed_mps", 0.001);
  if (!std::isfinite(stopped_speed_mps_) || stopped_speed_mps_ <= 0.0) {
    throw std::invalid_argument("arrival_check_stopped_speed_mps must be finite and positive");
  }
}

void ArrivalChecker::set_goal()
{
  // Ignore the modified goal after the route is cleared.
  goal_with_uuid_ = std::nullopt;
}

void ArrivalChecker::set_goal(const PoseWithUuidStamped & goal)
{
  // Ignore the modified goal for the previous route using uuid.
  goal_with_uuid_ = goal;
}

void ArrivalChecker::update_odometry(const nav_msgs::msg::Odometry & odometry)
{
  const rclcpp::Time stamp(odometry.header.stamp, clock_->get_clock_type());
  const double age = (clock_->now() - stamp).seconds();
  if (age < 0.0 || age > max_odometry_gap_s ||
      (latest_odometry_stamp_ && stamp <= *latest_odometry_stamp_)) {
    latest_odometry_stamp_.reset();
    stopped_since_.reset();
    return;
  }
  if (latest_odometry_stamp_ && (stamp - *latest_odometry_stamp_).seconds() > max_odometry_gap_s) {
    stopped_since_.reset();
  }
  latest_odometry_stamp_ = stamp;

  const auto & linear = odometry.twist.twist.linear;
  const double speed = std::hypot(linear.x, linear.y, linear.z);
  if (!std::isfinite(speed) || speed >= stopped_speed_mps_) {
    stopped_since_.reset();
  } else if (!stopped_since_) {
    stopped_since_ = stamp;
  }
}

bool ArrivalChecker::is_arrived(const PoseStamped & pose) const
{
  if (!goal_with_uuid_) {
    return false;
  }
  const auto goal = goal_with_uuid_.value();

  // Check frame id
  if (goal.header.frame_id != pose.header.frame_id) {
    return false;
  }

  // Compute position difference in goal frame
  const double dx = pose.pose.position.x - goal.pose.position.x;
  const double dy = pose.pose.position.y - goal.pose.position.y;

  const double yaw_goal = tf2::getYaw(goal.pose.orientation);
  const double longitudinal_offset_to_goal = std::cos(yaw_goal) * dx + std::sin(yaw_goal) * dy;
  const double lateral_offset_to_goal = -std::sin(yaw_goal) * dx + std::cos(yaw_goal) * dy;

  const double yaw_pose = tf2::getYaw(pose.pose.orientation);
  const double yaw_diff = autoware_utils::normalize_radian(yaw_pose - yaw_goal);

  // Check lateral distance.
  const bool is_within_lateral_range =
    std::abs(lateral_offset_to_goal) <= arrival_check_lateral_distance_;

  // Check longitudinal distance.
  // The acceptable range is [-arrival_check_longitudinal_undershoot_distance,
  // +arrival_check_longitudinal_overshoot_distance_].
  const bool is_within_longitudinal_range =
    longitudinal_offset_to_goal >= -arrival_check_longitudinal_undershoot_distance_ &&
    longitudinal_offset_to_goal <= arrival_check_longitudinal_overshoot_distance_;

  // Check angle.
  const bool is_within_angle_range = std::fabs(yaw_diff) <= angle_;

  if (!is_within_lateral_range || !is_within_longitudinal_range || !is_within_angle_range) {
    return false;
  }

  if (!stopped_since_ || !latest_odometry_stamp_) {
    return false;
  }
  const double age = (clock_->now() - *latest_odometry_stamp_).seconds();
  return age >= 0.0 && age <= max_odometry_gap_s &&
         (*latest_odometry_stamp_ - *stopped_since_).seconds() >= duration_;
}

}  // namespace autoware::mission_planner_universe
