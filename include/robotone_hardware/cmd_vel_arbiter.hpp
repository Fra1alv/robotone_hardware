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
 * @file cmd_vel_arbiter.hpp
 * @version 0.1.0
 * @date 2026-12-17
 * @brief Decides who drives the robot: the joystick or the navigation.
 *
 * The teleop node publishes all the time (zeros when nobody drives), so it cannot share the
 * controller's topic with Nav2. This node is the only one that publishes to the controller:
 *
 * - Enable button held: the joystick drives, and any running navigation goal is cancelled. Holding
 *   the button with the stick centred is therefore a stop.
 * - Otherwise: navigation drives, but only while the joystick is alive, so there is always a way to
 *   stop it. After a takeover the navigation stays blocked until it has really stopped.
 * - The move that frees him from a wall (get_free, robotone_navigation) has its own input, because the
 *   collision_monitor stops every command when something is closer than 2 cm. It checks every scan
 *   itself. The same rules apply as for the navigation, it is always slow, and while it drives the
 *   commands of the navigation are ignored. When it goes silent the navigation is back.
 * - The navigation does not drive while the robot does not know where he is (/localized).
 * - The robot never drives without its LiDAR: nobody drives until every required sensor is
 *   confirmed to be working, and the robot stops if one goes quiet. This is also true for the
 *   joystick alone. The LiDAR is off while the robot is idle; the joystick's button starts it
 *   (idle_manager).
 *
 */

#ifndef ROBOTONE_HARDWARE__CMD_VEL_ARBITER_HPP_
#define ROBOTONE_HARDWARE__CMD_VEL_ARBITER_HPP_

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include <action_msgs/srv/cancel_goal.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>

namespace robotone
{
namespace hardware
{
/**
 * @brief The only node that sends velocity commands to the controller
 *
 */
class CmdVelArbiter : public rclcpp::Node
{
public:
  /**
   * @brief Construct a new Cmd Vel Arbiter object
   *
   * @param name Name of ROS2 node
   * @param options Options of the ROS2 node
   * @throws std::invalid_argument if a setting makes no sense
   */
  explicit CmdVelArbiter(
    const std::string & name, const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  struct Config
  {
    int64_t enable_button;         ///< Button that gives the joystick control.
    double joy_timeout;            ///< Seconds without joystick messages before navigation stops.
    double nav_timeout;            ///< Navigation counts as active this long after a command.
    double release_time;           ///< Seconds of rest after a takeover before it may drive again.
    double sensor_timeout;         ///< A sensor is lost after this many seconds without a message.
    int64_t sensor_confirm_count;  ///< Messages without a gap before a sensor counts as working.
    double cancel_after;           ///< Seconds a goal may wait for the joystick or a sensor.
  };

  /// A sensor that must keep sending before the robot may move.
  struct Sensor
  {
    std::string topic;
    int64_t count{0};                  ///< Messages without a gap.
    std::optional<rclcpp::Time> last;  ///< Time of the last message.
    rclcpp::GenericSubscription::SharedPtr subscription;
  };

  /// Throws std::invalid_argument with a clear text if a setting makes no sense.
  void CheckConfig() const;

  /**
   * @brief Subscribes to a required sensor. Throws std::invalid_argument if the entry is wrong.
   *
   * @param entry The topic and its type, for example "/scan sensor_msgs/msg/LaserScan"
   */
  void AddSensor(const std::string & entry);

  /// Keeps the state of the joystick, and takes over when the enable button is pressed.
  void JoyCallBack(const sensor_msgs::msg::Joy::ConstSharedPtr & joy_msg);

  /// Passes a joystick command on, unless the navigation drives.
  void JoyCommandCallBack(const geometry_msgs::msg::TwistStamped::ConstSharedPtr & cmd_msg);

  /// Passes a slow command of the freeing move on, if the navigation may drive.
  void FreeCommandCallBack(const geometry_msgs::msg::TwistStamped::ConstSharedPtr & cmd_msg);

  /// Passes a navigation command on, if the navigation may drive.
  void NavCommandCallBack(const geometry_msgs::msg::TwistStamped::ConstSharedPtr & cmd_msg);

  /// The rules for the navigation and the freeing move.
  void Drive(const geometry_msgs::msg::TwistStamped & cmd_msg);

  /// Publishes a command, or a stop if a required sensor is not confirmed. Returns the missing
  /// sensors, or "" if the command was sent.
  std::string Send(const geometry_msgs::msg::TwistStamped & cmd_msg);

  /// The joystick has control: cancels the goals and keeps the navigation out until it has stopped.
  void TakeOver();

  /// Cancels every goal of the navigation.
  void CancelNavigation();

  /// True if the navigation may drive now.
  bool NavAllowed();

  /// True if the time is known and less than this many seconds ago.
  bool Recent(const std::optional<rclcpp::Time> & time, double seconds);

  /// True if the command is not a stop.
  static bool IsMoving(const geometry_msgs::msg::TwistStamped & cmd_msg);

private:
  Config config_;  ///< Configuration object to store parameters.

  /// Does not jump when the robot's computer gets the time from the network after the start.
  rclcpp::Clock steady_clock_{RCL_STEADY_TIME};

  bool held_{false};      ///< The enable button is held.
  bool blocked_{false};   ///< The navigation has to stop first, after a takeover.
  bool helped_{false};    ///< He is stuck and waits for help (call_for_help): the goal stays.
  bool localized_{true};  ///< Without place_finder (robotone_navigation) he counts as localized.
  std::optional<rclcpp::Time> last_joy_;
  std::optional<rclcpp::Time> last_nav_;         ///< Of the navigation or the freeing move
  std::optional<rclcpp::Time> last_free_;
  std::optional<rclcpp::Time> last_nav_moving_;
  std::optional<rclcpp::Time> last_cancel_;
  /// Since when the navigation wants to move but the joystick or a sensor is missing.
  std::optional<rclcpp::Time> missing_since_;

  std::vector<Sensor> sensors_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr joy_cmd_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr nav_cmd_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr free_cmd_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr localized_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr help_sub_;
  std::vector<rclcpp::Client<action_msgs::srv::CancelGoal>::SharedPtr> cancel_clients_;
};

}  // namespace hardware

}  // namespace robotone

#endif  // ROBOTONE_HARDWARE__CMD_VEL_ARBITER_HPP_
