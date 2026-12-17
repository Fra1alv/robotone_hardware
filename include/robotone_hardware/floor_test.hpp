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
 * @file floor_test.hpp
 * @version 0.1.0
 * @date 2026-12-17
 * @brief Drives a fixed move and reports what the wheel odometry measured.
 *
 * Used to calibrate the diff_drive_controller on the floor: compare the result with a tape measure.
 * 'straight' checks wheel_radius, 'turn' checks wheel_separation_multiplier (see
 * config/robotone_controllers.yaml).
 *
 * The robot moves on its own: clear the area first and keep the joystick idle. Like everywhere, it
 * never drives without the LiDAR: it starts it first and stops if it goes quiet.
 *
 */

#ifndef ROBOTONE_HARDWARE__FLOOR_TEST_HPP_
#define ROBOTONE_HARDWARE__FLOOR_TEST_HPP_

#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <optional>
#include <string>

#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace robotone
{
namespace hardware
{
/**
 * @brief Drives one move
 *
 */
class FloorTest : public rclcpp::Node
{
public:
  struct Result
  {
    bool complete;              ///< false if it had to stop early
    double distance;            ///< Meters, from the start in a straight line
    double rotation;            ///< Radians, more than one turn is counted
  };

  /**
   * @brief Construct a new Floor Test object
   *
   * @param name Name of ROS2 node
   */
  explicit FloorTest(const std::string & name);

  /**
   * @brief Drive, stop and measure. Throws std::runtime_error if he may not drive.
   *
   * @param linear Speed in m/s
   * @param angular Speed in rad/s
   * @param seconds How long
   */
  Result Drive(double linear, double angular, double seconds);

  /**
   * @brief Stop at once. Can be called from a signal handler.
   */
  void Stop() {stop_ = true;}

private:
  using Trigger = std_srvs::srv::Trigger;
  using Clock = std::chrono::steady_clock;

  void OdomCallBack(const nav_msgs::msg::Odometry::ConstSharedPtr & msg);

  /**
   * @brief Read messages until done() or for this long. Returns done().
   */
  bool WaitFor(const std::function<bool()> & done, double seconds);
  bool WaitForLidar();

  /**
   * @brief Send this speed for some seconds. Returns false if he had to stop early.
   */
  bool Move(double linear, double angular, double seconds);

  std::optional<double> yaw_;
  double x_{0.0}, y_{0.0}, turned_{0.0};
  int scans_{0};
  Clock::time_point last_scan_{};
  std::atomic<bool> stop_{false};

  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr command_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::SubscriptionBase::SharedPtr scan_sub_;
  rclcpp::Client<Trigger>::SharedPtr lidar_on_;
};
}  // namespace hardware
}  // namespace robotone

#endif  // ROBOTONE_HARDWARE__FLOOR_TEST_HPP_
