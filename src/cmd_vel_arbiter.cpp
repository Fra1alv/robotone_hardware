/**
 * Copyright (C) 2026 A. Freire
 *
 * This file is part of RobotOne
 *
 * RobotOne is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * RobotOne is distributed in the hope that it will be useful
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with RobotOne. If not, see <http://www.gnu.org/licenses/>.
 *
 * @file cmd_vel_arbiter.cpp
 * @version 0.2.0
 * @date 2026-12-17
 * @brief Implementation of the CmdVelArbiter ROS 2 node, which decides if the joystick or the
 * navigation drives the robot.
 *
 */

#include "robotone_hardware/cmd_vel_arbiter.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>

namespace robotone
{
namespace hardware
{
namespace
{
constexpr const char * kNavActions[] = {
  "navigate_to_pose", "navigate_through_poses", "follow_waypoints"};
constexpr double kMoving = 1e-3;        ///< m/s and rad/s, anything slower is a stop
/// Seconds before a goal that still drives is cancelled again
constexpr double kCancelAgain = 1.0;
/// Seconds the navigation stays out after a freeing command
constexpr double kFreeTimeout = 0.3;
constexpr double kFreeSpeed = 0.10;      ///< m/s, the freeing move is never faster
constexpr double kFreeTurn = 0.35;       ///< rad/s
constexpr int kLogPeriod = 2000;        ///< Milliseconds between two equal warnings
}  // namespace

CmdVelArbiter::CmdVelArbiter(const std::string & name, const rclcpp::NodeOptions & options)
: rclcpp::Node(name, options)
{
  config_.enable_button = this->declare_parameter<int64_t>("enable_button", 2);
  config_.joy_timeout = this->declare_parameter<double>("joy_timeout", 0.5);
  config_.nav_timeout = this->declare_parameter<double>("nav_timeout", 0.5);
  config_.release_time = this->declare_parameter<double>("release_time", 1.0);
  config_.sensor_timeout = this->declare_parameter<double>("sensor_timeout", 1.0);
  config_.sensor_confirm_count = this->declare_parameter<int64_t>("sensor_confirm_count", 5);
  config_.cancel_after = this->declare_parameter<double>("cancel_after", 2.0);
  CheckConfig();

  // Setup the publisher first: the subscriptions use it
  cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("cmd_vel_out", 10);

  // Sensors to confirm before moving, as "topic type". For the IMU, add:
  // "/imu/data_raw sensor_msgs/msg/Imu"
  const auto entries = this->declare_parameter<std::vector<std::string>>(
    "required_sensors", {"/scan sensor_msgs/msg/LaserScan"});
  sensors_.reserve(entries.size());
  for (const auto & entry : entries) {
    if (!entry.empty()) {
      AddSensor(entry);
    }
  }
  if (sensors_.empty()) {
    RCLCPP_WARN(
      this->get_logger(), "required_sensors is empty: the robot drives without checking a sensor");
  }

  // Setup the clients that cancel the navigation goals
  for (const char * action : kNavActions) {
    cancel_clients_.push_back(
      this->create_client<action_msgs::srv::CancelGoal>(
        "/" + std::string(action) + "/_action/cancel_goal"));
  }

  // Setup the subscribers
  joy_sub_ = this->create_subscription<sensor_msgs::msg::Joy>(
    "joy", 10, std::bind(&CmdVelArbiter::JoyCallBack, this, std::placeholders::_1));
  joy_cmd_sub_ = this->create_subscription<geometry_msgs::msg::TwistStamped>(
    "cmd_vel_joy", 10, std::bind(&CmdVelArbiter::JoyCommandCallBack, this, std::placeholders::_1));
  nav_cmd_sub_ = this->create_subscription<geometry_msgs::msg::TwistStamped>(
    "cmd_vel_nav", 10, std::bind(&CmdVelArbiter::NavCommandCallBack, this, std::placeholders::_1));
  free_cmd_sub_ = this->create_subscription<geometry_msgs::msg::TwistStamped>(
    "cmd_vel_free", 10,
    std::bind(&CmdVelArbiter::FreeCommandCallBack, this, std::placeholders::_1));
  localized_sub_ = this->create_subscription<std_msgs::msg::Bool>(
    "/localized", rclcpp::QoS(1).transient_local(),
    [this](const std_msgs::msg::Bool::ConstSharedPtr & msg) {localized_ = msg->data;});
  help_sub_ = this->create_subscription<std_msgs::msg::String>(
    "/help", rclcpp::QoS(1).transient_local(),
    [this](const std_msgs::msg::String::ConstSharedPtr & msg) {
      helped_ = msg->data == "waiting" || msg->data == "going on";
    });
}

void CmdVelArbiter::CheckConfig() const
{
  const auto positive = [](const char * name, double value) {
      if (!(value > 0.0)) {
        throw std::invalid_argument(
                std::string(name) + " must be more than 0, got " + std::to_string(value));
      }
    };
  if (config_.enable_button < 0) {
    throw std::invalid_argument(
            "enable_button must be 0 or more, got " + std::to_string(config_.enable_button));
  }
  positive("joy_timeout", config_.joy_timeout);
  positive("nav_timeout", config_.nav_timeout);
  positive("sensor_timeout", config_.sensor_timeout);
  positive("cancel_after", config_.cancel_after);
  if (!(config_.release_time >= 0.0)) {
    throw std::invalid_argument(
            "release_time must be 0 or more, got " + std::to_string(config_.release_time));
  }
  if (config_.sensor_confirm_count < 1) {
    throw std::invalid_argument(
            "sensor_confirm_count must be 1 or more, got " +
            std::to_string(config_.sensor_confirm_count));
  }
}

void CmdVelArbiter::AddSensor(const std::string & entry)
{
  std::istringstream words(entry);
  std::string type, rest;
  Sensor sensor;
  if (!(words >> sensor.topic >> type) || words >> rest) {
    throw std::invalid_argument("required_sensors: '" + entry + "' is not 'topic type'");
  }

  // The content does not matter, so any message type works without being decoded.
  const size_t index = sensors_.size();
  try {
    sensor.subscription = this->create_generic_subscription(
      sensor.topic, type, rclcpp::SensorDataQoS(),
      [this, index](std::shared_ptr<rclcpp::SerializedMessage>) {
        Sensor & sender = sensors_[index];
        sender.count = Recent(sender.last, config_.sensor_timeout) ? sender.count + 1 : 1;
        sender.last = steady_clock_.now();
      });
  } catch (const std::exception & e) {
    throw std::invalid_argument("required_sensors: '" + entry + "': " + e.what());
  }
  sensors_.push_back(sensor);
}

void CmdVelArbiter::JoyCallBack(const sensor_msgs::msg::Joy::ConstSharedPtr & joy_msg)
{
  last_joy_ = steady_clock_.now();
  const auto button = config_.enable_button;
  const bool held = button >= 0 && static_cast<size_t>(button) < joy_msg->buttons.size() &&
    joy_msg->buttons[button] != 0;

  if (held && !held_) {
    if (helped_) {
      // He called for help and stands still. He goes on later, when he is free and released.
      RCLCPP_INFO(this->get_logger(), "Somebody helps with the joystick: the goal stays");
    } else {
      TakeOver();
    }
  }
  held_ = held;
}

void CmdVelArbiter::JoyCommandCallBack(
  const geometry_msgs::msg::TwistStamped::ConstSharedPtr & cmd_msg)
{
  // Zeros from a released joystick only pass while navigation is not driving.
  if (held_ || !NavAllowed() || !Recent(last_nav_, config_.nav_timeout)) {
    Send(*cmd_msg);
  }
}

void CmdVelArbiter::FreeCommandCallBack(
  const geometry_msgs::msg::TwistStamped::ConstSharedPtr & cmd_msg)
{
  last_free_ = steady_clock_.now();
  geometry_msgs::msg::TwistStamped slow = *cmd_msg;
  slow.twist.linear.x = std::clamp(slow.twist.linear.x, -kFreeSpeed, kFreeSpeed);
  slow.twist.angular.z = std::clamp(slow.twist.angular.z, -kFreeTurn, kFreeTurn);
  Drive(slow);
}

void CmdVelArbiter::NavCommandCallBack(
  const geometry_msgs::msg::TwistStamped::ConstSharedPtr & cmd_msg)
{
  if (!Recent(last_free_, kFreeTimeout)) {
    Drive(*cmd_msg);
  }
}

void CmdVelArbiter::Drive(const geometry_msgs::msg::TwistStamped & cmd_msg)
{
  last_nav_ = steady_clock_.now();
  if (IsMoving(cmd_msg)) {
    if (held_ && !blocked_) {   // taken while he went on after the help
      TakeOver();
    }
    if (blocked_ && !Recent(last_nav_moving_, config_.release_time)) {
      // Quiet long enough since the takeover: this is a new goal.
      blocked_ = held_;
    }
    last_nav_moving_ = steady_clock_.now();
    if (blocked_ && !Recent(last_cancel_, kCancelAgain)) {
      CancelNavigation();
    }
  }

  // What is missing for driving: the joystick (the only way to stop him) or a sensor.
  std::string missing;
  if (NavAllowed()) {
    missing = Send(cmd_msg);
  } else if (!Recent(last_joy_, config_.joy_timeout)) {
    // Nothing is forwarded, so the controller's own timeout stops the robot.
    missing = "no joystick messages, so there would be no way to stop it";
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), steady_clock_, kLogPeriod, "Navigation blocked: %s", missing.c_str());
  } else if (!localized_) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), steady_clock_, kLogPeriod,
      "Navigation blocked: the robot does not know where he is");
  }

  // A goal that waits for something missing is cancelled: when it comes back he must not drive off
  // without warning. He waits for a new goal. A short gap only stops him.
  if (!IsMoving(cmd_msg) || missing.empty()) {
    missing_since_.reset();
    return;
  }
  if (!missing_since_) {
    missing_since_ = steady_clock_.now();
  } else if (!Recent(missing_since_, config_.cancel_after)) {
    RCLCPP_WARN(
      this->get_logger(), "Navigation goal cancelled, %s. He waits for a new goal.",
      missing.c_str());
    missing_since_.reset();
    blocked_ = true;            // until the navigation has stopped, as after a takeover
    last_nav_moving_ = steady_clock_.now();
    CancelNavigation();
  }
}

std::string CmdVelArbiter::Send(const geometry_msgs::msg::TwistStamped & cmd_msg)
{
  std::string missing;
  if (IsMoving(cmd_msg)) {
    for (const auto & sensor : sensors_) {
      if (sensor.count < config_.sensor_confirm_count ||
        !Recent(sensor.last, config_.sensor_timeout))
      {
        missing += (missing.empty() ? "" : ", ") + sensor.topic;
      }
    }
  }
  if (missing.empty()) {
    cmd_vel_pub_->publish(cmd_msg);
    return "";
  }

  RCLCPP_WARN_THROTTLE(
    this->get_logger(), steady_clock_, kLogPeriod, "Not moving: waiting for %s", missing.c_str());
  geometry_msgs::msg::TwistStamped stop_msg;
  stop_msg.header = cmd_msg.header;
  cmd_vel_pub_->publish(stop_msg);
  return "no data from " + missing;
}

void CmdVelArbiter::TakeOver()
{
  if (Recent(last_nav_, config_.nav_timeout)) {
    RCLCPP_INFO(this->get_logger(), "Joystick takeover: cancelling the navigation goal");
  }
  blocked_ = true;
  last_nav_moving_ = steady_clock_.now();
  CancelNavigation();
}

void CmdVelArbiter::CancelNavigation()
{
  last_cancel_ = steady_clock_.now();
  for (const auto & client : cancel_clients_) {
    if (client->service_is_ready()) {
      // Nobody waits for the answers, so forget the ones that never came.
      client->prune_pending_requests();
      // An empty request (no goal id, no time) cancels every goal.
      client->async_send_request(std::make_shared<action_msgs::srv::CancelGoal::Request>());
    }
  }
}

bool CmdVelArbiter::NavAllowed()
{
  return localized_ && !held_ && !blocked_ && Recent(last_joy_, config_.joy_timeout);
}

bool CmdVelArbiter::Recent(const std::optional<rclcpp::Time> & time, double seconds)
{
  return time && (steady_clock_.now() - *time).seconds() < seconds;
}

bool CmdVelArbiter::IsMoving(const geometry_msgs::msg::TwistStamped & cmd_msg)
{
  return std::abs(cmd_msg.twist.linear.x) > kMoving || std::abs(cmd_msg.twist.angular.z) > kMoving;
}

}  // namespace hardware

}  // namespace robotone
