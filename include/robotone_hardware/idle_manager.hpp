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
 * @file idle_manager.hpp
 * @version 0.1.0
 * @date 2026-12-17
 * @brief Saves battery while the robot has nothing to do, in two steps.
 *
 * - active: the LiDAR runs. Only here the robot may drive (see cmd_vel_arbiter).
 * - idle: after idle_after seconds without driving the LiDAR is off (motor and laser). He still
 *   looks around, talks and reacts.
 * - asleep: after sleep_after seconds in which nobody drove, touched or talked to him the eyes are
 *   closed, too, and the processor may slow down.
 *
 * The motor controller, the odometry and the network stay on, so the robot keeps its position.
 *
 * - A gamepad button, a motion command, a navigation goal, a new initial pose or the service
 *   /idle_manager/activate makes him active: only these need the LiDAR.
 * - The service /idle_manager/wake (a touch on the display) opens his eyes, with the LiDAR still
 *   off.
 * - The service /idle_manager/sleep lets him sleep at once.
 *
 * Without scans Nav2 does not know where the robot is and rejects goals, so a goal that arrives
 * while the LiDAR is off is sent again once it is back and he knows his place (/localized). Nav2's
 * collision_monitor holds the robot until then. The state is on /robot_state (latched).
 *
 */

#ifndef ROBOTONE_HARDWARE__IDLE_MANAGER_HPP_
#define ROBOTONE_HARDWARE__IDLE_MANAGER_HPP_

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <action_msgs/msg/goal_status_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/empty.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace robotone
{
namespace hardware
{
/**
 * @brief Switches the LiDAR off while the robot does not drive, and lets him sleep later
 *
 */
class IdleManager : public rclcpp::Node
{
public:
  /**
   * @brief Construct a new Idle Manager object
   *
   * @param name Name of ROS2 node
   * @param options Options of the ROS2 node
   * @throws std::invalid_argument if a setting makes no sense
   */
  explicit IdleManager(
    const std::string & name, const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  using Empty = std_srvs::srv::Empty;
  using Trigger = std_srvs::srv::Trigger;
  using LidarClient = rclcpp::Client<Empty>::SharedPtr;

  enum class State {kActive, kIdle, kAsleep};

  struct Config
  {
    double idle_after;             ///< Seconds without driving before the LiDAR goes off.
    double sleep_after;            ///< Seconds without driving, touch or talking before he sleeps.
    double start_timeout;          ///< Seconds to wait for scans before starting the LiDAR again.
    std::string idle_governor;     ///< Processor governor while he sleeps, "" to leave it alone.
    std::string awake_governor;    ///< Processor governor while he is awake. Needs sudo.
  };

  /// Throws std::invalid_argument with a clear text if a setting makes no sense.
  void CheckConfig() const;

  /// Every half second: goes idle or to sleep, and looks after the LiDAR and a waiting goal.
  void Tick();

  /// Somebody wants the robot to drive: it needs the LiDAR.
  void Activity(const char * reason);

  /// Somebody is here: awake, but without driving the LiDAR stays off.
  void Contact(const char * reason);

  /// Goes idle or to sleep. The LiDAR is off in both.
  void LidarOff(State state);

  /// Asks the driver to start or stop scanning.
  void CommandLidar(const LidarClient & client);

  /// Starts the LiDAR again, or the whole driver if that did not help twice.
  void RestartLidar();

  /// Sends a goal again that came while the LiDAR was off or he did not know his place.
  void SendPendingGoal();

  /// True if the last scan is more than a second old.
  bool ScansMissing();

  void SetState(State state);
  void PublishState();
  void SetGovernor(const std::string & governor);

  void GoalCallBack(const geometry_msgs::msg::PoseStamped::ConstSharedPtr & goal_msg);
  void GoalStatusCallBack(const action_msgs::msg::GoalStatusArray::ConstSharedPtr & status_msg);
  void JoyCallBack(const sensor_msgs::msg::Joy::ConstSharedPtr & joy_msg);
  void SleepService(const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response);

  /// Seconds on a clock that does not jump when the computer gets the time from the network.
  double Now();

  static bool IsMoving(const geometry_msgs::msg::Twist & twist);

private:
  Config config_;  ///< Configuration object to store parameters.
  rclcpp::Clock steady_clock_{RCL_STEADY_TIME};

  State state_{State::kActive};
  bool navigating_{false};       ///< Nav2 works on a goal.
  bool localized_{true};         ///< Without place_finder (robotone_navigation) he counts as so.
  bool was_lost_{false};         ///< He did not know his place since the last goal was sent again.
  std::optional<geometry_msgs::msg::PoseStamped> pending_goal_;  ///< Waits for LiDAR and place.
  std::optional<geometry_msgs::msg::PoseStamped> resent_goal_;   ///< To know our own message.

  int starts_{0};                ///< Starts of the LiDAR without getting a scan.
  int64_t scans_since_start_{0};
  double last_drive_{0.0};       ///< Somebody wanted the robot to drive.
  double last_contact_{0.0};     ///< Somebody touched or talked to him, or he drove.
  double last_scan_{0.0};
  double last_command_{0.0};     ///< Last start or stop request to the LiDAR.

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;
  LidarClient start_scan_;
  LidarClient stop_scan_;
  std::vector<rclcpp::Service<Trigger>::SharedPtr> services_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace hardware

}  // namespace robotone

#endif  // ROBOTONE_HARDWARE__IDLE_MANAGER_HPP_
