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
 * @file idle_manager.cpp
 * @version 0.1.0
 * @date 2026-12-17
 * @brief Implementation of the IdleManager ROS 2 node, which switches the LiDAR off while the robot
 * does not drive, and lets him sleep later.
 *
 */

#include "robotone_hardware/idle_manager.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>

namespace robotone
{
namespace hardware
{
namespace
{
constexpr double kMoving = 1e-2;         ///< m/s and rad/s, anything slower is standing
constexpr double kScanTimeout = 1.0;     ///< Seconds without a scan before they are missing
/// Seconds before a LiDAR that still scans is stopped again
constexpr double kStopAgain = 5.0;
constexpr double kDriverRestart = 15.0;  ///< Extra seconds for the driver to come back
/// Enough scans for AMCL to publish the robot's position again.
constexpr int64_t kScansForGoal = 12;
}  // namespace

IdleManager::IdleManager(const std::string & name, const rclcpp::NodeOptions & options)
: rclcpp::Node(name, options)
{
  config_.idle_after = this->declare_parameter<double>("idle_after", 60.0);
  config_.sleep_after = this->declare_parameter<double>("sleep_after", 180.0);
  config_.start_timeout = this->declare_parameter<double>("start_timeout", 8.0);
  config_.idle_governor = this->declare_parameter<std::string>("idle_governor", "schedutil");
  config_.awake_governor = this->declare_parameter<std::string>("awake_governor", "performance");
  CheckConfig();
  last_drive_ = last_contact_ = last_scan_ = last_command_ = Now();

  const auto latched = rclcpp::QoS(1).transient_local();
  state_pub_ = this->create_publisher<std_msgs::msg::String>("/robot_state", latched);
  goal_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/goal_pose", 1);
  start_scan_ = this->create_client<Empty>("/start_scan");
  stop_scan_ = this->create_client<Empty>("/stop_scan");

  // Setup the services
  services_.push_back(this->create_service<Trigger>(
    "~/activate", [this](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
      Activity("activate service");
      response->success = true;
    }));
  services_.push_back(this->create_service<Trigger>(
    "~/wake", [this](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
      Contact("touched or told to wake up");
      response->success = true;
    }));
  services_.push_back(this->create_service<Trigger>(
    "~/sleep",
    std::bind(&IdleManager::SleepService, this, std::placeholders::_1, std::placeholders::_2)));

  // Setup the subscribers. Only the arrival of a scan matters, so it is not decoded.
  subscriptions_.push_back(this->create_subscription<sensor_msgs::msg::LaserScan>(
    "/scan", rclcpp::SensorDataQoS(), [this](std::shared_ptr<rclcpp::SerializedMessage>) {
      last_scan_ = Now();
      ++scans_since_start_;
    }));
  subscriptions_.push_back(this->create_subscription<sensor_msgs::msg::Joy>(
    "/robotone_joystick", 10, std::bind(&IdleManager::JoyCallBack, this, std::placeholders::_1)));
  subscriptions_.push_back(this->create_subscription<geometry_msgs::msg::TwistStamped>(
    "/diff_drive_controller/cmd_vel", 10,
    [this](const geometry_msgs::msg::TwistStamped::ConstSharedPtr & msg) {
      if (IsMoving(msg->twist)) {Activity("motion command");}
    }));
  subscriptions_.push_back(this->create_subscription<nav_msgs::msg::Odometry>(
    "/diff_drive_controller/odom", 10, [this](const nav_msgs::msg::Odometry::ConstSharedPtr & msg) {
      if (IsMoving(msg->twist.twist)) {Activity("wheels moving");}
    }));
  subscriptions_.push_back(this->create_subscription<geometry_msgs::msg::PoseStamped>(
    "/goal_pose", 10, std::bind(&IdleManager::GoalCallBack, this, std::placeholders::_1)));
  subscriptions_.push_back(this->create_subscription<std_msgs::msg::String>(
    "/voice/state", latched, [this](const std_msgs::msg::String::ConstSharedPtr & msg) {
      // Keeps him awake, but does not wake him: "Good night" is said while he falls asleep.
      if (!msg->data.empty() && state_ != State::kAsleep) {last_contact_ = Now();}
    }));
  subscriptions_.push_back(this->create_subscription<std_msgs::msg::Bool>(
    "/localized", latched, [this](const std_msgs::msg::Bool::ConstSharedPtr & msg) {
      localized_ = msg->data;
      was_lost_ = was_lost_ || !msg->data;
    }));
  subscriptions_.push_back(
    this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/initialpose", 10,
      [this](const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr &) {
        Activity("initial pose");
      }));
  for (const char * action : {"navigate_to_pose", "navigate_through_poses", "follow_waypoints"}) {
    subscriptions_.push_back(this->create_subscription<action_msgs::msg::GoalStatusArray>(
      "/" + std::string(action) + "/_action/status", 10,
      std::bind(&IdleManager::GoalStatusCallBack, this, std::placeholders::_1)));
  }

  timer_ = this->create_wall_timer(
    std::chrono::milliseconds(500), std::bind(&IdleManager::Tick, this));
  SetGovernor(config_.awake_governor);
  PublishState();
  RCLCPP_INFO(
    this->get_logger(),
    "LiDAR off after %.0f s without driving, asleep after %.0f s without driving, touch or talking",
    config_.idle_after, config_.sleep_after);
}

void IdleManager::CheckConfig() const
{
  const auto positive = [](const char * name, double value) {
      if (!(value > 0.0)) {
        throw std::invalid_argument(
                std::string(name) + " must be more than 0, got " + std::to_string(value));
      }
    };
  positive("idle_after", config_.idle_after);
  positive("sleep_after", config_.sleep_after);
  positive("start_timeout", config_.start_timeout);
  // A governor becomes part of a command, so only a plain name is allowed. "" leaves it alone.
  for (const auto & governor : {config_.idle_governor, config_.awake_governor}) {
    if (!std::all_of(
        governor.begin(), governor.end(),
        [](unsigned char c) {return std::isalnum(c) || c == '_';}))
    {
      throw std::invalid_argument(
              "idle_governor and awake_governor must be plain names, got '" + governor + "'");
    }
  }
}

void IdleManager::Tick()
{
  const double now = Now();
  if (state_ != State::kActive) {
    // The driver starts scanning by itself when it restarts.
    if (now - last_command_ > kStopAgain && !ScansMissing()) {
      CommandLidar(stop_scan_);
    }
    if (state_ == State::kIdle && now - last_contact_ > config_.sleep_after) {
      LidarOff(State::kAsleep);
    }
    return;
  }

  if (navigating_) {
    last_drive_ = last_contact_ = now;
  }
  if (!ScansMissing()) {
    starts_ = 0;
    SendPendingGoal();
  } else if (now - last_command_ > config_.start_timeout && now - last_scan_ > 3.0) {
    RestartLidar();
  }
  if (now - last_drive_ > config_.idle_after) {
    LidarOff(State::kIdle);
  }
}

void IdleManager::Activity(const char * reason)
{
  last_drive_ = last_contact_ = Now();
  if (state_ != State::kActive) {
    RCLCPP_INFO(this->get_logger(), "Active, LiDAR on: %s", reason);
    starts_ = 1;
    CommandLidar(start_scan_);
    SetState(State::kActive);
  }
}

void IdleManager::Contact(const char * reason)
{
  last_contact_ = Now();
  if (state_ == State::kAsleep) {
    RCLCPP_INFO(this->get_logger(), "Awake, LiDAR still off: %s", reason);
    SetState(State::kIdle);
  }
}

void IdleManager::LidarOff(State state)
{
  RCLCPP_INFO(
    this->get_logger(), "%s",
    state == State::kAsleep ? "Asleep" : "Idle: LiDAR off until he has to drive");
  if (state_ == State::kActive) {
    pending_goal_.reset();
    CommandLidar(stop_scan_);
  }
  SetState(state);
}

void IdleManager::CommandLidar(const LidarClient & client)
{
  last_command_ = Now();
  scans_since_start_ = 0;
  if (client->service_is_ready()) {
    // Nobody waits for the answers, so forget the ones that never came.
    client->prune_pending_requests();
    client->async_send_request(std::make_shared<Empty::Request>());
  }
}

void IdleManager::RestartLidar()
{
  if (++starts_ <= 2) {
    RCLCPP_WARN(this->get_logger(), "No scans: starting the LiDAR again");
    CommandLidar(start_scan_);
    return;
  }
  // The launch file restarts the driver, after spinning the motor up with lidar_motor_start.
  // That takes longer than a plain start.
  RCLCPP_WARN(this->get_logger(), "Still no scans: restarting the LiDAR driver");
  starts_ = 0;
  last_command_ = Now() + kDriverRestart;
  if (std::system("pkill -INT -x ydlidar_ros2_dr") != 0) {
    RCLCPP_WARN(this->get_logger(), "The LiDAR driver does not run");
  }
}

void IdleManager::SendPendingGoal()
{
  // He must know where he is: a path from a wrong place is useless.
  if (!pending_goal_ || scans_since_start_ < kScansForGoal || !localized_) {
    return;
  }
  if (!navigating_ || was_lost_) {
    was_lost_ = false;
    RCLCPP_INFO(this->get_logger(), "Ready: sending the navigation goal again");
    resent_goal_ = pending_goal_;
    resent_goal_->header.stamp = this->now();
    goal_pub_->publish(*resent_goal_);
  }
  pending_goal_.reset();
}

bool IdleManager::ScansMissing()
{
  return Now() - last_scan_ > kScanTimeout;
}

void IdleManager::SetState(State state)
{
  state_ = state;
  PublishState();
  SetGovernor(state == State::kAsleep ? config_.idle_governor : config_.awake_governor);
}

void IdleManager::PublishState()
{
  std_msgs::msg::String state_msg;
  state_msg.data =
    state_ == State::kActive ? "active" : state_ == State::kIdle ? "idle" : "asleep";
  state_pub_->publish(state_msg);
}

void IdleManager::SetGovernor(const std::string & governor)
{
  if (governor.empty()) {
    return;
  }
  std::string files;
  std::error_code error;
  for (const auto & policy :
    std::filesystem::directory_iterator("/sys/devices/system/cpu/cpufreq", error))
  {
    // Only the ones that differ: mostly none, and then no command has to run at all.
    const auto file = policy.path() / "scaling_governor";
    std::string current;
    if (std::ifstream(file) >> current && current != governor) {
      files += " " + file.string();
    }
  }
  if (files.empty()) {
    return;
  }
  // The name was checked at the start (CheckConfig): it becomes part of a command.
  const std::string command =
    "echo " + governor + " | timeout 3 sudo -n tee" + files + " > /dev/null 2>&1";
  if (std::system(command.c_str()) != 0) {
    RCLCPP_WARN(
      this->get_logger(), "Cannot set the processor governor to '%s'", governor.c_str());
  }
}

void IdleManager::GoalCallBack(const geometry_msgs::msg::PoseStamped::ConstSharedPtr & goal_msg)
{
  if (resent_goal_ && *goal_msg == *resent_goal_) {
    return;  // our own message
  }
  if (state_ != State::kActive || pending_goal_ || ScansMissing() || !localized_) {
    pending_goal_ = *goal_msg;
  }
  Activity("navigation goal");
}

void IdleManager::GoalStatusCallBack(
  const action_msgs::msg::GoalStatusArray::ConstSharedPtr & status_msg)
{
  using action_msgs::msg::GoalStatus;
  const auto & list = status_msg->status_list;
  navigating_ = std::any_of(
    list.begin(), list.end(), [](const GoalStatus & goal) {
      return goal.status == GoalStatus::STATUS_ACCEPTED ||
             goal.status == GoalStatus::STATUS_EXECUTING;
    });
  if (navigating_) {
    Activity("navigation goal");
  }
}

void IdleManager::JoyCallBack(const sensor_msgs::msg::Joy::ConstSharedPtr & joy_msg)
{
  const auto & buttons = joy_msg->buttons;
  if (std::any_of(buttons.begin(), buttons.end(), [](int32_t button) {return button != 0;})) {
    Activity("gamepad");
  }
}

void IdleManager::SleepService(
  const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response)
{
  response->success = !navigating_;
  if (navigating_) {
    response->message = "A navigation goal is active";
  } else if (state_ != State::kAsleep) {
    LidarOff(State::kAsleep);
  }
}

double IdleManager::Now()
{
  return steady_clock_.now().seconds();
}

bool IdleManager::IsMoving(const geometry_msgs::msg::Twist & twist)
{
  return std::abs(twist.linear.x) > kMoving || std::abs(twist.angular.z) > kMoving;
}

}  // namespace hardware

}  // namespace robotone
