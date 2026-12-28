//  Copyright 2021 Tier IV, Inc. All rights reserved.
//
//  Licensed under the Apache License, Version 2.0 (the "License");
//  you may not use this file except in compliance with the License.
//  You may obtain a copy of the License at
//
//      http://www.apache.org/licenses/LICENSE-2.0
//
//  Unless required by applicable law or agreed to in writing, software
//  distributed under the License is distributed on an "AS IS" BASIS,
//  WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
//  See the License for the specific language governing permissions and
//  limitations under the License.

#ifndef AUTOWARE_RAW_VEHICLE_CMD_CONVERTER__NODE_HPP_
#define AUTOWARE_RAW_VEHICLE_CMD_CONVERTER__NODE_HPP_

#include <std_msgs/msg/int64_multi_array.hpp>
#include <cstdint>
#include <initializer_list>
#include "autoware_raw_vehicle_cmd_converter/accel_map.hpp"
#include "autoware_raw_vehicle_cmd_converter/drive_slew.hpp"
#include "autoware_raw_vehicle_cmd_converter/straight_preview.hpp"
#include <autoware_planning_msgs/msg/trajectory.hpp>
#include <autoware_internal_planning_msgs/msg/planning_factor_array.hpp>
#include "autoware_raw_vehicle_cmd_converter/brake_map.hpp"
#include "autoware_raw_vehicle_cmd_converter/pid.hpp"
#include "autoware_raw_vehicle_cmd_converter/steer_map.hpp"
#include "autoware_raw_vehicle_cmd_converter/vehicle_adaptor/vehicle_adaptor.hpp"
#include "autoware_raw_vehicle_cmd_converter/vgr.hpp"
#include "autoware_utils/ros/logger_level_configure.hpp"
#include "autoware_utils/ros/polling_subscriber.hpp"

#include <rclcpp/rclcpp.hpp>

#include <autoware_adapi_v1_msgs/msg/operation_mode_state.hpp>
#include <autoware_control_msgs/msg/control.hpp>
#include <autoware_internal_debug_msgs/msg/float32_multi_array_stamped.hpp>
#include <autoware_internal_debug_msgs/msg/float64_stamped.hpp>
#include <autoware_vehicle_msgs/msg/gear_command.hpp>
#include <autoware_vehicle_msgs/msg/gear_report.hpp>
#include <autoware_vehicle_msgs/msg/steering_report.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tier4_vehicle_msgs/msg/actuation_command_stamped.hpp>
#include <tier4_vehicle_msgs/msg/actuation_status_stamped.hpp>

#include <chrono>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace autoware::raw_vehicle_cmd_converter
{
using Control = autoware_control_msgs::msg::Control;
using autoware_internal_debug_msgs::msg::Float32MultiArrayStamped;
using autoware_internal_debug_msgs::msg::Float64Stamped;
using tier4_vehicle_msgs::msg::ActuationCommandStamped;
using tier4_vehicle_msgs::msg::ActuationStatusStamped;
using TwistStamped = geometry_msgs::msg::TwistStamped;
using Odometry = nav_msgs::msg::Odometry;
using Steering = autoware_vehicle_msgs::msg::SteeringReport;
using GearCommand = autoware_vehicle_msgs::msg::GearCommand;
using GearReport = autoware_vehicle_msgs::msg::GearReport;
using autoware_adapi_v1_msgs::msg::OperationModeState;
using geometry_msgs::msg::AccelWithCovarianceStamped;

class DebugValues
{
public:
  enum class TYPE {
    CURR_TIME = 0,
    P = 1,
    I = 2,
    D = 3,
    FF = 4,
    FB = 5,
    STEER = 6,
    ERROR_P = 7,
    ERROR_I = 8,
    ERROR_D = 9,
    SIZE  // this is the number of enum elements
  };
  std::array<double, static_cast<int>(TYPE::SIZE)> getValues() const { return values_; }
  void setValues(TYPE type, double val) { values_.at(static_cast<int>(type)) = val; }
  void setValues(int type, double val) { values_.at(type) = val; }

private:
  std::array<double, static_cast<int>(TYPE::SIZE)> values_;
};

class RawVehicleCommandConverterNode : public rclcpp::Node
{
public:
  explicit RawVehicleCommandConverterNode(const rclcpp::NodeOptions & node_options);

  //!< @brief topic publisher for low level vehicle command
  double sw_map_{-1.},sw_demand_{-1.},sw_age_{-1.};

  // SW history telemetry v1. No callback, disk I/O or reliable queue.
  using SWTrace = std_msgs::msg::Int64MultiArray;
  rclcpp::Publisher<SWTrace>::SharedPtr sw_pub_;
  static int64_t sw_ns(const builtin_interfaces::msg::Time & s) noexcept {
    return int64_t(s.sec)*1000000000LL+s.nanosec;
  }
  static int64_t sw_micro(double x) noexcept {
    return x > -1.e6 && x < 1.e6 ? static_cast<int64_t>(x*1.e6) : INT64_MIN;
  }
  void sw_send(std::initializer_list<int64_t> values) const noexcept {
    try {
      if (!sw_pub_ || !sw_pub_->get_subscription_count()) return;
      SWTrace t;
      t.data.assign(values.begin(),values.end());
      sw_pub_->publish(t);
    } catch (...) { /* diagnostics are best effort */ }
  }
  rclcpp::Publisher<ActuationCommandStamped>::SharedPtr pub_actuation_cmd_;
  rclcpp::Publisher<Steering>::SharedPtr pub_steering_status_;
  rclcpp::Publisher<Control>::SharedPtr pub_compensated_control_cmd_;
  rclcpp::Publisher<Float64Stamped>::SharedPtr pub_control_component_latency_;
  //!< @brief subscriber for vehicle command
  rclcpp::Subscription<Control>::SharedPtr sub_control_cmd_;
  rclcpp::Subscription<ActuationStatusStamped>::SharedPtr sub_actuation_status_;
  rclcpp::Subscription<Steering>::SharedPtr sub_steering_;
  // polling subscribers
  autoware_utils::InterProcessPollingSubscriber<Odometry> sub_odometry_{this, "~/input/odometry"};
  // polling subscribers for vehicle_adaptor
  autoware_utils::InterProcessPollingSubscriber<AccelWithCovarianceStamped> sub_accel_{
    this, "~/input/accel"};
  autoware_utils::InterProcessPollingSubscriber<OperationModeState> sub_operation_mode_{
    this, "~/input/operation_mode_state"};
  // control_horizon is an experimental topic, but vehicle_adaptor uses it to improve performance,
  autoware_utils::InterProcessPollingSubscriber<ControlHorizon> sub_control_horizon_{
    this, "~/input/control_horizon"};

  rclcpp::TimerBase::SharedPtr timer_;

  std::unique_ptr<TwistStamped> current_twist_ptr_;  // [m/s]
  std::unique_ptr<double> current_steer_ptr_;
  ActuationStatusStamped::ConstSharedPtr actuation_status_ptr_;
  Odometry::ConstSharedPtr current_odometry_;
  Control::ConstSharedPtr control_cmd_ptr_;
  rclcpp::Time control_cmd_stamp_;
  AccelMap accel_map_;
  AccelMap drive_accel_map_;
  AccelMap high_base_map_, high_drive_map_;
  bool have_high_maps_{false};
  double drive_slew_rate_{0.0};
  c_car::DriveSlew drive_slew_;
  BrakeMap brake_map_;
  SteerMap steer_map_;
  VGR vgr_;
  VehicleAdaptor vehicle_adaptor_;
  // TODO(tanaka): consider accel/brake pid too
  PIDController steer_pid_;
  bool ff_map_initialized_;
  double max_accel_cmd_;
  double max_brake_cmd_;
  bool limit_passthrough_steer_;
  double max_steer_cmd_;
  double min_steer_cmd_;
  // ros parameter
  bool use_steer_ff_;
  bool use_steer_fb_;
  bool is_debugging_;
  bool require_defined_acceleration_;
  bool convert_accel_cmd_;                                             //!< @brief use accel or not
  bool convert_brake_cmd_;                                             //!< @brief use brake or not
  std::optional<std::string> convert_steer_cmd_method_{std::nullopt};  //!< @brief method to convert
  bool need_to_subscribe_actuation_status_{false};
  bool use_vehicle_adaptor_{false};
  rclcpp::Time prev_time_steer_calculation_{0, 0, RCL_ROS_TIME};

  // Whether to subscribe to actuation_status and calculate and publish steering_status
  // For example, receive the steering wheel angle and calculate the steering wheel angle based on
  // the gear ratio. If false, the vehicle interface must publish steering_status.
  bool convert_actuation_to_steering_status_{false};  // !< @brief use actuation_status or not

  double calculateAccelMap(
    const double current_velocity, const double desired_acc, bool & accel_cmd_is_zero);
  double calculateBrakeMap(const double current_velocity, const double desired_acc);
  double calculateSteerFromMap(const double vel, const double steering, const double steer_rate);
  void onControlCmd(const Control::ConstSharedPtr msg);
  void onSteering(const Steering::ConstSharedPtr msg);
  void onActuationStatus(const ActuationStatusStamped::ConstSharedPtr msg);
  void publishActuationCmd();
  // for debugging
  rclcpp::Publisher<Float32MultiArrayStamped>::SharedPtr debug_pub_steer_pid_;
  DebugValues debug_steer_;

  std::unique_ptr<autoware_utils::LoggerLevelConfigure> logger_configure_;

private:
  using SteadyClock = std::chrono::steady_clock;
  bool gearPermitsThrottle() const;
  void withdrawThrottle(const Control & control);
  bool enable_gear_throttle_interlock_{false};
  rclcpp::Subscription<GearCommand>::SharedPtr sub_gear_command_;
  rclcpp::Subscription<GearReport>::SharedPtr sub_gear_status_;
  GearCommand::ConstSharedPtr gear_command_;
  GearReport::ConstSharedPtr gear_status_;
  SteadyClock::time_point gear_command_received_{};
  SteadyClock::time_point gear_status_received_{};
  double startup_throttle_duration_{0.0};
  double startup_throttle_limit_{0.15};
  rclcpp::Subscription<OperationModeState>::SharedPtr sub_startup_gate_mode_;
  OperationModeState::ConstSharedPtr startup_gate_mode_;
  SteadyClock::time_point startup_mode_received_{};
  using PreviewTrajectory = autoware_planning_msgs::msg::Trajectory;
  rclcpp::Subscription<PreviewTrajectory>::SharedPtr sub_preview_;
  PreviewTrajectory::ConstSharedPtr preview_trajectory_;
  SteadyClock::time_point preview_received_{};
  int64_t preview_sent_ns_{0};
  c_car::Preview preview_;
  using StopFactors87 = autoware_internal_planning_msgs::msg::PlanningFactorArray;
  rclcpp::Subscription<StopFactors87>::SharedPtr sub_stop87_;
  rise87::StopView stop87_;
  SteadyClock::time_point stop87_received_{};
  Steering::ConstSharedPtr straight_steering_;
  SteadyClock::time_point straight_steering_received_{};
  SteadyClock::time_point startup_control_received_{};
  SteadyClock::time_point startup_odometry_received_{};
  std::optional<SteadyClock::time_point> startup_begin_;
  bool startup_vehicle_moved_{false};
  void resetStartupThrottle();
  double limitStartupThrottle(const Control & control, double request, double brake);
  std::optional<ActuationCommandStamped> last_finite_actuation_;
  SteadyClock::time_point last_finite_actuation_received_{};
};
}  // namespace autoware::raw_vehicle_cmd_converter

#endif  // AUTOWARE_RAW_VEHICLE_CMD_CONVERTER__NODE_HPP_
