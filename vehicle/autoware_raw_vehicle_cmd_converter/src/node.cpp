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

#include "autoware_raw_vehicle_cmd_converter/node.hpp"
#include "autoware_raw_vehicle_cmd_converter/forward_pedal.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace autoware::raw_vehicle_cmd_converter
{
namespace
{
constexpr auto input_timeout = std::chrono::milliseconds(200);

bool isFresh(
  const builtin_interfaces::msg::Time & stamp, const std::chrono::steady_clock::time_point received,
  const rclcpp::Time & now, const std::chrono::steady_clock::time_point steady_now)
{
  // Match the C-Car interface's 200 ms command lifetime, even if ROS time stops advancing.
  if (stamp.sec < 0 || stamp.nanosec >= 1000000000U || (stamp.sec == 0 && stamp.nanosec == 0)) {
    return false;
  }
  const auto age_ns = (now - rclcpp::Time(stamp, now.get_clock_type())).nanoseconds();
  return age_ns >= 0 && std::chrono::nanoseconds(age_ns) <= input_timeout &&
         steady_now - received <= input_timeout;
}
}  // namespace

RawVehicleCommandConverterNode::RawVehicleCommandConverterNode(
  const rclcpp::NodeOptions & node_options)
: Node("autoware_raw_vehicle_cmd_converter_node", node_options)
{
  using std::placeholders::_1;
  /* parameters for accel/brake map */
  const auto csv_path_accel_map = declare_parameter<std::string>("csv_path_accel_map");
  const auto csv_path_brake_map = declare_parameter<std::string>("csv_path_brake_map");
  convert_accel_cmd_ = declare_parameter<bool>("convert_accel_cmd");
  convert_brake_cmd_ = declare_parameter<bool>("convert_brake_cmd");
  require_defined_acceleration_ = declare_parameter<bool>("require_defined_acceleration", false);
  enable_gear_throttle_interlock_ = declare_parameter<bool>("enable_gear_throttle_interlock", false);
  startup_throttle_duration_ = declare_parameter<double>("startup_throttle_duration", 0.0);
  startup_throttle_limit_ = declare_parameter<double>("startup_throttle_limit", 0.15);
  if (!std::isfinite(startup_throttle_duration_) || startup_throttle_duration_ < 0.0 ||
      !std::isfinite(startup_throttle_limit_) || startup_throttle_limit_ < 0.0 ||
      startup_throttle_limit_ > 1.0) {
    throw std::invalid_argument("Invalid startup throttle duration or normalized limit.");
  }
  if (startup_throttle_duration_ > 0.0) {
    if (!enable_gear_throttle_interlock_) {
      throw std::invalid_argument("Startup throttle limiting requires the gear throttle interlock.");
    }
    // The gate periodically republishes its applied mode with the stamp of the last change.
    // Use a volatile subscription and receipt time so an old retained state cannot arm the ramp.
    sub_startup_gate_mode_ = create_subscription<OperationModeState>(
      "/control/vehicle_cmd_gate/operation_mode", 1, [this](OperationModeState::ConstSharedPtr msg) {
        const auto received = SteadyClock::now();
        if (received - startup_mode_received_ > input_timeout ||
            msg->mode != OperationModeState::AUTONOMOUS || !msg->is_autoware_control_enabled ||
            msg->is_in_transition) {
          resetStartupThrottle();
        }
        startup_gate_mode_ = msg;
        startup_mode_received_ = received;
      });
  }
  if (enable_gear_throttle_interlock_) {
    sub_gear_command_ = create_subscription<GearCommand>(
      "~/input/gear_command", 1, [this](GearCommand::ConstSharedPtr msg) {
        const auto received = SteadyClock::now();
        if (startup_throttle_duration_ > 0.0 &&
            (received - gear_command_received_ > input_timeout || !gear_command_ ||
             msg->command != gear_command_->command)) {
          resetStartupThrottle();
        }
        gear_command_ = msg;
        gear_command_received_ = received;
      });
    sub_gear_status_ = create_subscription<GearReport>(
      "~/input/gear_status", 1, [this](GearReport::ConstSharedPtr msg) {
        const auto received = SteadyClock::now();
        if (startup_throttle_duration_ > 0.0 &&
            (received - gear_status_received_ > input_timeout || !gear_status_ ||
             msg->report != gear_status_->report)) {
          resetStartupThrottle();
        }
        gear_status_ = msg;
        gear_status_received_ = received;
      });
  }
  max_accel_cmd_ = declare_parameter<double>("max_throttle");
  drive_slew_rate_ = declare_parameter<double>("drive_slew_rate", 0.0);
  const auto drive_csv = declare_parameter<std::string>("csv_path_drive_accel_map", "");
  if (drive_slew_rate_ != 0.0 || !drive_csv.empty()) {
    if ((drive_slew_rate_ != 0.10 && drive_slew_rate_ != 0.15) ||
        !convert_accel_cmd_ || !convert_brake_cmd_ || !enable_gear_throttle_interlock_ ||
        startup_throttle_duration_ <= 0.0 || drive_csv.empty() ||
        !drive_accel_map_.readAccelMapFromCSV(drive_csv, true)) {
      throw std::invalid_argument("Invalid C-Car forward throttle configuration.");
    }
  }
  const auto high_base = declare_parameter<std::string>("trial_forward_base_csv", "");
  const auto high_drive = declare_parameter<std::string>("trial_forward_drive_csv", "");
  if (!high_base.empty() || !high_drive.empty()) {
    if (!std::isfinite(max_accel_cmd_) || max_accel_cmd_ <= c_car::kMapEnd ||
        max_accel_cmd_ > c_car::kTrialMax || drive_slew_rate_ != .15 || drive_csv.empty() ||
        startup_throttle_duration_ != 5. || startup_throttle_limit_ != .15 ||
        !high_base_map_.readAccelMapFromCSV(high_base, true) ||
        !high_drive_map_.readAccelMapFromCSV(high_drive, true)) {
      throw std::invalid_argument("Invalid experimental D maps or control limits.");
    }
    have_high_maps_ = true;
  }
  max_brake_cmd_ = declare_parameter<double>("max_brake");
  max_steer_cmd_ = declare_parameter<double>("max_steer");
  min_steer_cmd_ = declare_parameter<double>("min_steer");
  limit_passthrough_steer_ = declare_parameter<bool>("limit_passthrough_steer", false);
  if (
    limit_passthrough_steer_ &&
    (!std::isfinite(min_steer_cmd_) || !std::isfinite(max_steer_cmd_) ||
     min_steer_cmd_ > max_steer_cmd_)) {
    throw std::invalid_argument("Passthrough steering limits must be finite and ordered");
  }
  is_debugging_ = declare_parameter<bool>("is_debugging");
  // for steering steer controller
  use_steer_ff_ = declare_parameter<bool>("use_steer_ff");
  use_steer_fb_ = declare_parameter<bool>("use_steer_fb");
  use_vehicle_adaptor_ = declare_parameter<bool>("use_vehicle_adaptor", false);

  if (convert_accel_cmd_) {
    if (!accel_map_.readAccelMapFromCSV(csv_path_accel_map, true)) {
      throw std::invalid_argument("Accel map is invalid.");
    }
  }
  if (convert_brake_cmd_) {
    if (!brake_map_.readBrakeMapFromCSV(csv_path_brake_map, true)) {
      throw std::invalid_argument("Brake map is invalid.");
    }
  }
  if (declare_parameter<bool>("convert_steer_cmd")) {
    convert_steer_cmd_method_ = declare_parameter<std::string>("convert_steer_cmd_method", "vgr");
    if (convert_steer_cmd_method_.value() == "vgr") {
      const double a = declare_parameter<double>("vgr_coef_a");
      const double b = declare_parameter<double>("vgr_coef_b");
      const double c = declare_parameter<double>("vgr_coef_c");
      vgr_.setCoefficients(a, b, c);
    } else if (convert_steer_cmd_method_.value() == "steer_map") {
      const auto csv_path_steer_map = declare_parameter<std::string>("csv_path_steer_map");
      if (!steer_map_.readSteerMapFromCSV(csv_path_steer_map, true)) {
        throw std::invalid_argument("Steer map is invalid.");
      }
      const auto kp_steer{declare_parameter<double>("steer_pid.kp")};
      const auto ki_steer{declare_parameter<double>("steer_pid.ki")};
      const auto kd_steer{declare_parameter<double>("steer_pid.kd")};
      const auto max_ret_steer{declare_parameter<double>("steer_pid.max")};
      const auto min_ret_steer{declare_parameter<double>("steer_pid.min")};
      const auto max_ret_p_steer{declare_parameter<double>("steer_pid.max_p")};
      const auto min_ret_p_steer{declare_parameter<double>("steer_pid.min_p")};
      const auto max_ret_i_steer{declare_parameter<double>("steer_pid.max_i")};
      const auto min_ret_i_steer{declare_parameter<double>("steer_pid.min_i")};
      const auto max_ret_d_steer{declare_parameter<double>("steer_pid.max_d")};
      const auto min_ret_d_steer{declare_parameter<double>("steer_pid.min_d")};
      const auto invalid_integration_decay{
        declare_parameter<double>("steer_pid.invalid_integration_decay")};
      steer_pid_.setDecay(invalid_integration_decay);
      steer_pid_.setGains(kp_steer, ki_steer, kd_steer);
      steer_pid_.setLimits(
        max_ret_steer, min_ret_steer, max_ret_p_steer, min_ret_p_steer, max_ret_i_steer,
        min_ret_i_steer, max_ret_d_steer, min_ret_d_steer);
      steer_pid_.setInitialized();
    } else {
      throw std::invalid_argument("Invalid steer conversion method.");
    }
  }

  // NOTE: The steering status can be published from the vehicle side or converted in this node.
  convert_actuation_to_steering_status_ =
    declare_parameter<bool>("convert_actuation_to_steering_status", false);
  if (convert_actuation_to_steering_status_) {
    pub_steering_status_ = create_publisher<Steering>("~/output/steering_status", 1);
  } else {
    // NOTE: Polling subscriber requires specifying the topic name at declaration,
    // so use a normal callback subscriber.
    sub_steering_ = create_subscription<Steering>(
      "~/input/steering", 1, std::bind(&RawVehicleCommandConverterNode::onSteering, this, _1));
  }

  // NOTE: some vehicles do not publish actuation status. To handle this, subscribe only when the
  // option is specified.
  const bool use_vgr =
    convert_steer_cmd_method_.has_value() && convert_steer_cmd_method_.value() == "vgr";
  need_to_subscribe_actuation_status_ = convert_actuation_to_steering_status_ || use_vgr;
  if (need_to_subscribe_actuation_status_) {
    sub_actuation_status_ = create_subscription<ActuationStatusStamped>(
      "~/input/actuation_status", 1,
      std::bind(&RawVehicleCommandConverterNode::onActuationStatus, this, _1));
  }

  if (enable_gear_throttle_interlock_ && drive_slew_rate_ > 0.) {
    sub_stop87_ = create_subscription<StopFactors87>(
      "/planning/planning_factors/obstacle_stop", rclcpp::QoS{1}.best_effort(),
      [this](StopFactors87::ConstSharedPtr msg) {
        stop87_received_ = SteadyClock::now();
        stop87_.update(sw_ns(msg->header.stamp), *msg);
      });
    sub_preview_ = create_subscription<PreviewTrajectory>(
      "~/input/trajectory", rclcpp::QoS{1}.best_effort(),
      [this](PreviewTrajectory::ConstSharedPtr msg, const rclcpp::MessageInfo & info) {
        if (msg->header.frame_id != "map" ||
            (preview_trajectory_ &&
             sw_ns(msg->header.stamp) <= sw_ns(preview_trajectory_->header.stamp))) {
          preview_.reset();
          preview_trajectory_.reset();
          return;
        }
        preview_received_ = SteadyClock::now();
        preview_sent_ns_ = info.get_rmw_message_info().source_timestamp;
        preview_trajectory_ = msg;
      });
  }
  sub_control_cmd_ = create_subscription<Control>(
    "~/input/control_cmd", 1, std::bind(&RawVehicleCommandConverterNode::onControlCmd, this, _1));

  sw_pub_ = create_publisher<SWTrace>("/c_car/debug/sw_pedal", rclcpp::QoS{8}.best_effort());
  pub_actuation_cmd_ = create_publisher<ActuationCommandStamped>("~/output/actuation_cmd", 1);
  debug_pub_steer_pid_ = create_publisher<Float32MultiArrayStamped>(
    "/vehicle/raw_vehicle_cmd_converter/debug/steer_pid", 1);
  pub_control_component_latency_ =
    create_publisher<Float64Stamped>("~/output/control_component_latency", 1);

  if (use_vehicle_adaptor_) {
    pub_compensated_control_cmd_ = create_publisher<Control>(
      "/vehicle/raw_vehicle_cmd_converter/debug/compensated_control_cmd", 1);
  }

  logger_configure_ = std::make_unique<autoware_utils::LoggerLevelConfigure>(this);
}

void RawVehicleCommandConverterNode::publishActuationCmd()
{
  const auto sw_eval=now().nanoseconds();
  sw_map_=sw_demand_=sw_age_=-1.;
  /* check if all necessary data is available */
  if (!current_odometry_ || !control_cmd_ptr_ || !current_steer_ptr_) {
    RCLCPP_WARN_EXPRESSION(
      get_logger(), is_debugging_, "some pointers are null: %s, %s, %s",
      !current_odometry_ ? "odometry" : "", !control_cmd_ptr_ ? "cmd" : "",
      !current_steer_ptr_ ? "steer" : "");
    return;
  }

  if (need_to_subscribe_actuation_status_) {
    if (!actuation_status_ptr_) {
      RCLCPP_WARN_EXPRESSION(get_logger(), is_debugging_, "actuation status is null");
      return;
    }
  }

  /* compensate control command if vehicle adaptor is enabled */
  Control control_cmd = *control_cmd_ptr_;
  if (use_vehicle_adaptor_) {
    const auto current_accel = sub_accel_.take_data();
    const auto current_operation_mode = sub_operation_mode_.take_data();
    const auto control_horizon = sub_control_horizon_.take_data();
    if (!current_accel || !current_operation_mode || !control_horizon) {
      RCLCPP_WARN_EXPRESSION(
        get_logger(), is_debugging_, "some pointers are null: %s, %s %s",
        !current_accel ? "accel" : "", !current_operation_mode ? "operation_mode" : "",
        !control_horizon ? "control_horizon" : "");
      return;
    }
    control_cmd = vehicle_adaptor_.compensate(
      *control_cmd_ptr_, *current_odometry_, *current_accel, *current_steer_ptr_,
      *current_operation_mode, *control_horizon);
    pub_compensated_control_cmd_->publish(control_cmd);
  }

  /* calculate actuation command */
  double desired_accel_cmd = 0.0;
  double desired_brake_cmd = 0.0;
  double desired_steer_cmd = 0.0;
  ActuationCommandStamped actuation_cmd;
  const double acc = control_cmd.longitudinal.acceleration;
  if (enable_gear_throttle_interlock_ && !std::isfinite(acc)) {
    withdrawThrottle(*control_cmd_ptr_);
    return;
  }
  const double vel = current_odometry_->twist.twist.linear.x;
  const double steer = control_cmd.lateral.steering_tire_angle;
  const double steer_rate = control_cmd.lateral.steering_tire_rotation_rate;
  bool accel_cmd_is_zero = true;
  if (convert_accel_cmd_) {
    desired_accel_cmd = calculateAccelMap(vel, acc, accel_cmd_is_zero);
  } else {
    // if conversion is disabled use acceleration as actuation cmd
    desired_accel_cmd = (acc >= 0) ? acc : 0;
  }
  if (convert_brake_cmd_) {
    if (accel_cmd_is_zero) {
      desired_brake_cmd = calculateBrakeMap(vel, acc);
    }
  } else if (acc < 0) {
    // if conversion is disabled use negative acceleration as brake cmd
    desired_brake_cmd = -acc;
  }
  if (!convert_steer_cmd_method_.has_value()) {
    // if conversion is disabled use steering angle as steer cmd
    desired_steer_cmd = steer;
    if (limit_passthrough_steer_ && std::isfinite(steer)) {
      desired_steer_cmd = std::clamp(steer, min_steer_cmd_, max_steer_cmd_);
    }
  } else if (convert_steer_cmd_method_.value() == "vgr") {
    // NOTE: When using variable gear ratio,
    // the actuation cmd is the steering wheel angle,
    // and the actuation_status is also the steering wheel angle.
    const double current_steer_wheel = actuation_status_ptr_->status.steer_status;
    const double adaptive_gear_ratio = vgr_.calculateVariableGearRatio(vel, current_steer_wheel);
    desired_steer_cmd = steer * adaptive_gear_ratio;
  } else if (convert_steer_cmd_method_.value() == "steer_map") {
    desired_steer_cmd = calculateSteerFromMap(vel, steer, steer_rate);
  }
  actuation_cmd.header.frame_id = "base_link";
  actuation_cmd.header.stamp = control_cmd.stamp;
  actuation_cmd.actuation.accel_cmd = desired_accel_cmd;
  actuation_cmd.actuation.brake_cmd = desired_brake_cmd;
  actuation_cmd.actuation.steer_cmd = desired_steer_cmd;
  if (enable_gear_throttle_interlock_) {
    if (
      !control_cmd_ptr_->longitudinal.is_defined_acceleration ||
      !control_cmd.longitudinal.is_defined_acceleration || !gearPermitsThrottle()) {
      actuation_cmd.actuation.accel_cmd = 0.0;
      resetStartupThrottle();
    } else if (startup_throttle_duration_ > 0.0) {
      actuation_cmd.actuation.accel_cmd =
        limitStartupThrottle(control_cmd, desired_accel_cmd, desired_brake_cmd);
    }
    last_finite_actuation_ = actuation_cmd;
    last_finite_actuation_received_ = SteadyClock::now();
  }
  pub_actuation_cmd_->publish(actuation_cmd);

  // Calculate and publish the time difference
  const auto current_time = this->now();
  auto timestamp_diff = std::make_unique<Float64Stamped>();
  timestamp_diff->stamp = current_time;
  timestamp_diff->data = (current_time - control_cmd_stamp_).seconds();
  pub_control_component_latency_->publish(*timestamp_diff);
  sw_send({sw_ns(control_cmd.stamp),sw_eval,current_time.nanoseconds(),
           sw_ns(current_odometry_->header.stamp),sw_micro(vel),sw_micro(control_cmd.longitudinal.velocity),
           sw_micro(acc),sw_micro(desired_accel_cmd),sw_micro(sw_map_),sw_micro(sw_demand_),
           sw_micro(sw_age_),sw_micro(actuation_cmd.actuation.accel_cmd),
           sw_micro(actuation_cmd.actuation.brake_cmd)});

}

double RawVehicleCommandConverterNode::calculateSteerFromMap(
  const double vel, const double steering, const double steer_rate)
{
  double steering_output = 0;
  double ff_value = 0;
  double fb_value = 0;
  std::vector<double> pid_contributions(3, 0.0);
  std::vector<double> pid_errors(3, 0.0);
  rclcpp::Time current_time = this->now();
  double dt = (current_time - prev_time_steer_calculation_).seconds();
  if (std::abs(dt) > 1.0) {
    RCLCPP_WARN_EXPRESSION(get_logger(), is_debugging_, "ignore old topic");
    dt = 0.1;  // set ordinary delta time instead
  }
  prev_time_steer_calculation_ = current_time;
  // feed-forward
  if (use_steer_ff_) {
    steer_map_.getSteer(steer_rate, *current_steer_ptr_, ff_value);
  }
  // feed-back
  if (use_steer_fb_) {
    fb_value =
      steer_pid_.calculateFB(steering, dt, vel, *current_steer_ptr_, pid_contributions, pid_errors);
  }
  steering_output = ff_value + fb_value;
  // for steer debugging
  {
    debug_steer_.setValues(DebugValues::TYPE::CURR_TIME, current_time.seconds());
    debug_steer_.setValues(DebugValues::TYPE::P, pid_contributions.at(0));
    debug_steer_.setValues(DebugValues::TYPE::I, pid_contributions.at(1));
    debug_steer_.setValues(DebugValues::TYPE::D, pid_contributions.at(2));
    debug_steer_.setValues(DebugValues::TYPE::FF, ff_value);
    debug_steer_.setValues(DebugValues::TYPE::FB, fb_value);
    debug_steer_.setValues(DebugValues::TYPE::STEER, steering_output);
    debug_steer_.setValues(DebugValues::TYPE::ERROR_P, pid_errors.at(0));
    debug_steer_.setValues(DebugValues::TYPE::ERROR_I, pid_errors.at(1));
    debug_steer_.setValues(DebugValues::TYPE::ERROR_D, pid_errors.at(2));
    autoware_internal_debug_msgs::msg::Float32MultiArrayStamped msg{};
    for (const auto & v : debug_steer_.getValues()) {
      msg.data.push_back(v);
    }
    msg.stamp = this->now();
    debug_pub_steer_pid_->publish(msg);
  }
  steering_output = std::max(std::min(max_steer_cmd_, steering_output), min_steer_cmd_);
  return steering_output;
}

double RawVehicleCommandConverterNode::calculateAccelMap(
  const double current_velocity, const double desired_acc, bool & accel_cmd_is_zero)
{
  double desired_accel_cmd = 0;
  if (!accel_map_.getThrottle(desired_acc, std::abs(current_velocity), desired_accel_cmd)) {
    desired_accel_cmd = 0;
  } else {
    accel_cmd_is_zero = false;
  }
  // The extra range belongs exclusively to the gated forward cruise controller.
  // Retain the original limit on reverse and ROS local / remote requests.
  double limit = max_accel_cmd_;
  if (drive_slew_rate_ > 0.0 &&
      (!startup_gate_mode_ || startup_gate_mode_->mode != OperationModeState::AUTONOMOUS ||
       !gear_command_ || gear_command_->command != GearCommand::DRIVE)) {
    limit = std::min(limit, c_car::kNormalMax);
  }
  desired_accel_cmd = std::min(std::max(desired_accel_cmd, 0.0), limit);
  return desired_accel_cmd;
}

double RawVehicleCommandConverterNode::calculateBrakeMap(
  const double current_velocity, const double desired_acc)
{
  double desired_brake_cmd = 0;
  brake_map_.getBrake(desired_acc, std::abs(current_velocity), desired_brake_cmd);
  desired_brake_cmd = std::min(std::max(desired_brake_cmd, 0.0), max_brake_cmd_);
  return desired_brake_cmd;
}

bool RawVehicleCommandConverterNode::gearPermitsThrottle() const
{
  if (!gear_command_ || !gear_status_ || gear_command_->command != gear_status_->report) {
    return false;
  }
  const auto gear = gear_command_->command;
  const auto current_time = now();
  const auto steady_now = SteadyClock::now();
  return (gear == GearCommand::DRIVE || gear == GearCommand::REVERSE) &&
         isFresh(gear_command_->stamp, gear_command_received_, current_time, steady_now) &&
         isFresh(gear_status_->stamp, gear_status_received_, current_time, steady_now);
}

void RawVehicleCommandConverterNode::resetStartupThrottle()
{
  drive_slew_.reset();
  preview_.reset();
  startup_begin_.reset();
  startup_vehicle_moved_ = false;
}

double RawVehicleCommandConverterNode::limitStartupThrottle(
  const Control & control, const double request, const double brake)
{
  const auto steady_now = SteadyClock::now();
  if (!startup_gate_mode_ || steady_now - startup_mode_received_ > input_timeout) {
    resetStartupThrottle();
    return 0.0;
  }
  const auto & mode = *startup_gate_mode_;
  if (!mode.is_in_transition &&
      (mode.mode == OperationModeState::LOCAL || mode.mode == OperationModeState::REMOTE)) {
    drive_slew_.reset();
    return brake > 0.0 ? 0.0 : request;
  }

  const auto timestamp = now();
  const auto & velocity = current_odometry_->twist.twist.linear;
  const double speed = std::hypot(velocity.x, velocity.y);
  const double target = control.longitudinal.velocity;
  if (mode.mode != OperationModeState::AUTONOMOUS || !mode.is_autoware_control_enabled ||
      mode.is_in_transition || !std::isfinite(target) || !std::isfinite(speed) ||
      !std::isfinite(request) || !std::isfinite(brake) ||
      !isFresh(control.stamp, startup_control_received_, timestamp, steady_now) ||
      !isFresh(current_odometry_->header.stamp, startup_odometry_received_, timestamp, steady_now)) {
    resetStartupThrottle();
    return 0.0;
  }
  // Match the shift decider's direction deadband and avoid rearming on a rolling pedal release.
  const bool travel_requested = gear_command_->command == GearCommand::DRIVE ? target > 0.01 : target < -0.01;
  const bool propulsion = travel_requested && brake <= 0.0 && request > 0.0;
  if (speed <= 0.05 && (startup_vehicle_moved_ || !propulsion)) {
    resetStartupThrottle();
  } else if (speed >= 0.10) {
    startup_vehicle_moved_ = true;
  }
  if (!propulsion) {
    preview_.reset();
    drive_slew_.reset();
    return 0.0;
  }
  if (!startup_begin_) {
    startup_begin_ = steady_now;
  }
  const double elapsed = std::chrono::duration<double>(steady_now - *startup_begin_).count();
  const double progress = std::min(elapsed / startup_throttle_duration_, 1.0);
  if (gear_command_->command == GearCommand::DRIVE) {
    if (drive_slew_rate_ > 0.0) {
      double revised = 0.0;
      const auto acc = control.longitudinal.acceleration;
      if (!drive_accel_map_.getThrottle(acc, std::abs(velocity.x), revised)) {
        drive_slew_.reset();
        return 0.0;
      }
      const bool steer_fresh = straight_steering_ &&
        isFresh(straight_steering_->stamp, straight_steering_received_, timestamp, steady_now);
      const double cmd_angle = control.lateral.steering_tire_angle;
      g6::Evidence evidence86;
      double straight = c_car::straightAllowance(cmd_angle, *current_steer_ptr_, steer_fresh);
      if (preview_trajectory_ && current_odometry_->header.frame_id == "map" &&
          current_odometry_->child_frame_id == "base_link" && target > c_car::kTrimTargetMax &&
          acc > 0. && velocity.x > .60 && target > speed && brake <= 0.) {
        const auto & pose = current_odometry_->pose.pose;
        const auto & q = pose.orientation;
        const auto residence = std::chrono::duration_cast<std::chrono::nanoseconds>(
          steady_now - preview_received_).count();
        straight = preview_.apply(
          preview_trajectory_->points, sw_ns(preview_trajectory_->header.stamp), preview_sent_ns_,
          timestamp.nanoseconds(), residence, pose.position.x, pose.position.y,
          c_car::heading(q.x, q.y, q.z, q.w), speed, cmd_angle, *current_steer_ptr_,
          steer_fresh, current_odometry_->twist.twist.angular.z);
        evidence86 = preview_.qualification(
          preview_trajectory_->points, sw_ns(preview_trajectory_->header.stamp), preview_sent_ns_,
          timestamp.nanoseconds(), residence, pose.position.x, pose.position.y,
          c_car::heading(q.x, q.y, q.z, q.w), speed, cmd_angle, *current_steer_ptr_,
          steer_fresh, current_odometry_->twist.twist.angular.z, elapsed, startup_vehicle_moved_);
        evidence86.clear87 = evidence86.clear87 && stop87_.clear(
          timestamp.nanoseconds(), std::chrono::duration_cast<std::chrono::nanoseconds>(
            steady_now - stop87_received_).count(), speed);
      } else {
        preview_.reset();
      }
      double demand = c_car::revisedForward(
        request, revised, velocity.x, speed, target, acc, startup_throttle_limit_,
        max_accel_cmd_, progress, elapsed, startup_vehicle_moved_, straight);
      double tested_limit = c_car::kCruiseMax;
      if (have_high_maps_ && steer_fresh && c_car::allowHighRange(
            demand, request, revised, velocity.x, speed, target, acc, elapsed,
            startup_vehicle_moved_, preview_.confirmsStraight(), straight,
            cmd_angle, *current_steer_ptr_, current_odometry_->twist.twist.angular.z,
            max_accel_cmd_)) {
        double a = 0., d = 0.;
        if (high_base_map_.getThrottle(acc, std::abs(velocity.x), a) &&
            high_drive_map_.getThrottle(acc, std::abs(velocity.x), d) &&
            std::isfinite(a) && std::isfinite(d) && a >= c_car::kMapEnd && d >= c_car::kMapEnd) {
          tested_limit = max_accel_cmd_;
          demand = std::min({a, d, tested_limit, c_car::kTrialMax});
        }
      }
      sw_map_=revised;sw_demand_=demand;sw_age_=elapsed;
      return drive_slew_.update(
        std::chrono::duration<double>(steady_now.time_since_epoch()).count(), demand,
        elapsed == 0.0 && speed <= 0.05 && !startup_vehicle_moved_, drive_slew_rate_,
        velocity.x, target, acc, elapsed, startup_vehicle_moved_, tested_limit, evidence86);
    }
    return c_car::forwardPedal(
      request, velocity.x, speed, target, control.longitudinal.acceleration,
      startup_throttle_limit_, max_accel_cmd_, progress, elapsed, startup_vehicle_moved_);
  }
  return std::min(request, startup_throttle_limit_ +
                           progress * std::max(0.0, request - startup_throttle_limit_));
}

void RawVehicleCommandConverterNode::withdrawThrottle(const Control & control)
{
  resetStartupThrottle();
  // A nonfinite acceleration cannot be converted to a brake demand. Withdraw propulsion once
  // using the last fresh brake and steer, then let the interface's stale-command stop take over.
  if (
    last_finite_actuation_ && isFresh(
      last_finite_actuation_->header.stamp, last_finite_actuation_received_, now(),
      SteadyClock::now())) {
    last_finite_actuation_->header.stamp = control.stamp;
    last_finite_actuation_->actuation.accel_cmd = 0.0;
    pub_actuation_cmd_->publish(*last_finite_actuation_);
  }
  last_finite_actuation_.reset();
}

void RawVehicleCommandConverterNode::onControlCmd(const Control::ConstSharedPtr msg)
{
  if (enable_gear_throttle_interlock_ && !std::isfinite(msg->longitudinal.acceleration)) {
    withdrawThrottle(*msg);
    return;
  }
  if (
    !enable_gear_throttle_interlock_ && require_defined_acceleration_ &&
    (!msg->longitudinal.is_defined_acceleration || !std::isfinite(msg->longitudinal.acceleration))) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "Skipping control command with undefined or nonfinite acceleration");
    return;
  }
  const auto odometry = sub_odometry_.take_data();
  if (startup_throttle_duration_ > 0.0) {
    const auto received = SteadyClock::now();
    if (received - startup_control_received_ > input_timeout ||
        received - startup_odometry_received_ > input_timeout) {
      resetStartupThrottle();
    }
    // Latest polling can return the same odometry; duplicates must not renew its freshness.
    if (odometry && (!current_odometry_ || odometry->header.stamp != current_odometry_->header.stamp)) {
      startup_odometry_received_ = received;
    }
    if (!control_cmd_ptr_ || msg->stamp != control_cmd_ptr_->stamp) {
      startup_control_received_ = received;
    }
  }
  current_odometry_ = odometry;
  control_cmd_ptr_ = msg;
  control_cmd_stamp_ = msg->stamp;
  publishActuationCmd();
}

void RawVehicleCommandConverterNode::onSteering(const Steering::ConstSharedPtr msg)
{
  if (!straight_steering_ || straight_steering_->stamp != msg->stamp) {
    straight_steering_received_ = SteadyClock::now();
  }
  straight_steering_ = msg;
  current_steer_ptr_ = std::make_unique<double>(msg->steering_tire_angle);
}

void RawVehicleCommandConverterNode::onActuationStatus(
  const ActuationStatusStamped::ConstSharedPtr msg)
{
  actuation_status_ptr_ = msg;

  if (!convert_actuation_to_steering_status_ || !convert_steer_cmd_method_.has_value()) {
    return;
  }

  // calculate steering status from actuation status
  current_odometry_ = sub_odometry_.take_data();
  if (current_odometry_) {
    if (convert_steer_cmd_method_.value() == "vgr") {
      current_steer_ptr_ = std::make_unique<double>(vgr_.calculateSteeringTireState(
        current_odometry_->twist.twist.linear.x, actuation_status_ptr_->status.steer_status));
      Steering steering_msg{};
      steering_msg.stamp = this->now();
      steering_msg.steering_tire_angle = *current_steer_ptr_;
      pub_steering_status_->publish(steering_msg);
    } else if (convert_steer_cmd_method_.value() == "steer_map") {
      throw std::domain_error(
        "Steer map conversion is not supported for actuation status. Please "
        "use vgr conversion method or set convert_actuation_to_steering to "
        "false.");
    }
  }
}
}  // namespace autoware::raw_vehicle_cmd_converter

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(autoware::raw_vehicle_cmd_converter::RawVehicleCommandConverterNode)
