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
 *
 * @file floor_test.cpp
 * @version 0.1.0
 * @date 2026-12-17
 * @brief Drives a fixed move and reports what the wheel odometry measured.
 *
 */

#include "robotone_hardware/floor_test.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace robotone
{
namespace hardware
{
namespace
{
constexpr double kScanTimeout = 1.0;    ///< Seconds without a scan before he stops
constexpr int kScansToStart = 5;
constexpr double kCommandEvery = 0.05;  ///< Seconds

double SecondsSince(std::chrono::steady_clock::time_point time)
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - time).count();
}
}  // namespace

FloorTest::FloorTest(const std::string & name)
: rclcpp::Node(name)
{
  command_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>(
    "/diff_drive_controller/cmd_vel", 10);
  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    "/diff_drive_controller/odom", 50,
    std::bind(&FloorTest::OdomCallBack, this, std::placeholders::_1));
  // Only the arrival of a scan matters, so it is not decoded.
  scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
    "/scan", rclcpp::SensorDataQoS(), [this](std::shared_ptr<rclcpp::SerializedMessage>) {
      ++scans_;
      last_scan_ = Clock::now();
    });
  lidar_on_ = this->create_client<Trigger>("/idle_manager/activate");
  executor_.add_node(this->get_node_base_interface());
}

void FloorTest::OdomCallBack(const nav_msgs::msg::Odometry::ConstSharedPtr & msg)
{
  const auto & pose = msg->pose.pose;
  const auto & q = pose.orientation;
  const double yaw =
    std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
  if (yaw_) {
    turned_ += std::remainder(yaw - *yaw_, 2 * M_PI);
  }
  yaw_ = yaw;
  x_ = pose.position.x;
  y_ = pose.position.y;
}

bool FloorTest::WaitFor(const std::function<bool()> & done, double seconds)
{
  const auto start = Clock::now();
  while (!done() && !stop_ && SecondsSince(start) < seconds) {
    executor_.spin_once(std::chrono::milliseconds(20));
  }
  return done();
}

bool FloorTest::WaitForLidar()
{
  if (WaitFor([this]() {return lidar_on_->service_is_ready();}, 3.0)) {
    lidar_on_->async_send_request(
      std::make_shared<Trigger::Request>(), [](rclcpp::Client<Trigger>::SharedFuture) {});
  }
  scans_ = 0;
  return WaitFor([this]() {return scans_ >= kScansToStart;}, 15.0);
}

bool FloorTest::Move(double linear, double angular, double seconds)
{
  const bool moves = linear != 0.0 || angular != 0.0;
  const auto start = Clock::now();
  while (SecondsSince(start) < seconds) {
    if (moves && stop_) {
      std::cout << "STOPPED" << std::endl;
      return false;
    }
    if (moves && SecondsSince(last_scan_) > kScanTimeout) {
      std::cout << "STOPPED: no data from the LiDAR" << std::endl;
      return false;
    }
    geometry_msgs::msg::TwistStamped msg;
    msg.header.stamp = this->now();
    msg.header.frame_id = "base_link";
    msg.twist.linear.x = linear;
    msg.twist.angular.z = angular;
    command_pub_->publish(msg);
    const auto next = Clock::now();
    const double pause = std::min(kCommandEvery, seconds - SecondsSince(start));
    while (SecondsSince(next) < pause) {
      executor_.spin_once(std::chrono::milliseconds(5));
    }
  }
  return true;
}

FloorTest::Result FloorTest::Drive(double linear, double angular, double seconds)
{
  if (!WaitFor([this]() {return yaw_.has_value();}, 5.0) && !stop_) {
    throw std::runtime_error(
            "No odometry on /diff_drive_controller/odom - is the robot stack running?");
  }
  if (!WaitForLidar() && !stop_) {
    throw std::runtime_error("Not driving: no data from the LiDAR on /scan");
  }
  if (stop_) {
    throw std::runtime_error("Stopped before driving");
  }
  Move(0.0, 0.0, 0.5);          // settle
  std::cout << "Driving for " << seconds << " s ..." << std::endl;
  const double x = x_, y = y_, turned = turned_;
  const bool complete = Move(linear, angular, seconds);
  Move(0.0, 0.0, 1.5);          // let it stop
  return {complete, std::hypot(x_ - x, y_ - y), turned_ - turned};
}
}  // namespace hardware
}  // namespace robotone
