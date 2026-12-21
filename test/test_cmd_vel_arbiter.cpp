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
 * @file test_cmd_vel_arbiter.cpp
 * @brief Tests for who may drive the robot, and when.
 */

#include <gtest/gtest.h>

#include <chrono>
#include <cstdlib>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <sensor_msgs/msg/laser_scan.hpp>

#include "robotone_hardware/cmd_vel_arbiter.hpp"

using action_msgs::srv::CancelGoal;
using geometry_msgs::msg::TwistStamped;
using robotone::hardware::CmdVelArbiter;

class CmdVelArbiterTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    arbiter_ = std::make_shared<CmdVelArbiter>("cmd_vel_arbiter");
    node_ = std::make_shared<rclcpp::Node>("test");
    joy_ = node_->create_publisher<sensor_msgs::msg::Joy>("joy", 10);
    joy_cmd_ = node_->create_publisher<TwistStamped>("cmd_vel_joy", 10);
    nav_cmd_ = node_->create_publisher<TwistStamped>("cmd_vel_nav", 10);
    free_cmd_ = node_->create_publisher<TwistStamped>("cmd_vel_free", 10);
    scan_ = node_->create_publisher<sensor_msgs::msg::LaserScan>("/scan", rclcpp::SensorDataQoS());
    localized_ = node_->create_publisher<std_msgs::msg::Bool>(
      "/localized", rclcpp::QoS(1).transient_local());
    help_ = node_->create_publisher<std_msgs::msg::String>(
      "/help", rclcpp::QoS(1).transient_local());
    out_ = node_->create_subscription<TwistStamped>(
      "cmd_vel_out", 10, [this](const TwistStamped::ConstSharedPtr & msg) {
        speed_ = msg->twist.linear.x;
        ++received_;
      });
    cancel_ = node_->create_service<CancelGoal>(
      "/navigate_to_pose/_action/cancel_goal",
      [this](CancelGoal::Request::SharedPtr, CancelGoal::Response::SharedPtr) {++cancelled_;});
    executor_.add_node(arbiter_);
    executor_.add_node(node_);

    const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (std::chrono::steady_clock::now() < end && (
        joy_->get_subscription_count() == 0 || joy_cmd_->get_subscription_count() == 0 ||
        nav_cmd_->get_subscription_count() == 0 || free_cmd_->get_subscription_count() == 0 ||
        scan_->get_subscription_count() == 0 || help_->get_subscription_count() == 0 ||
        localized_->get_subscription_count() == 0 || out_->get_publisher_count() == 0))
    {
      executor_.spin_some(std::chrono::milliseconds(10));
    }
    run(0.3);
  }

  /// Every 50 ms: the sensors and commands that are switched on. The joystick command is 0.2, or
  /// zero with the button released; the navigation's is 0.1.
  void run(double seconds)
  {
    for (int i = 0; i < seconds / 0.05; ++i) {
      if (scanning) {scan_->publish(sensor_msgs::msg::LaserScan());}
      if (joystick) {
        sensor_msgs::msg::Joy joy;
        joy.buttons = {0, 0, button ? 1 : 0, 0};
        joy_->publish(joy);
        joy_cmd_->publish(command(button ? 0.2 : 0.0));
      }
      if (navigating) {nav_cmd_->publish(command(nav_speed));}
      if (freeing != 0.0) {free_cmd_->publish(command(freeing));}
      const auto next = std::chrono::steady_clock::now() + std::chrono::milliseconds(50);
      while (std::chrono::steady_clock::now() < next) {
        executor_.spin_some(std::chrono::milliseconds(5));
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
    }
  }

  /// Run for a moment and return the speed of the last command, or -1 if there was none.
  double speed_after(double seconds)
  {
    run(seconds - 0.2);
    received_ = 0;
    run(0.2);
    return received_ > 0 ? speed_ : -1.0;
  }

  void set_localized(bool value)
  {
    std_msgs::msg::Bool msg;
    msg.data = value;
    localized_->publish(msg);
  }

  void set_help(const char * news)
  {
    std_msgs::msg::String msg;
    msg.data = news;
    help_->publish(msg);
  }

  static TwistStamped command(double speed)
  {
    TwistStamped msg;
    msg.twist.linear.x = speed;
    return msg;
  }

  bool scanning{true}, joystick{true}, button{false}, navigating{false};
  double nav_speed{0.1}, freeing{0.0};
  int cancelled_{0};

private:
  double speed_{0.0};
  int received_{0};
  std::shared_ptr<CmdVelArbiter> arbiter_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Publisher<sensor_msgs::msg::Joy>::SharedPtr joy_;
  rclcpp::Publisher<TwistStamped>::SharedPtr joy_cmd_, nav_cmd_, free_cmd_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr localized_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr help_;
  rclcpp::Subscription<TwistStamped>::SharedPtr out_;
  rclcpp::Service<CancelGoal>::SharedPtr cancel_;
};

TEST_F(CmdVelArbiterTest, JoystickDrivesWhileTheButtonIsHeld)
{
  button = true;
  EXPECT_DOUBLE_EQ(speed_after(0.8), 0.2);
  button = false;
  EXPECT_DOUBLE_EQ(speed_after(0.4), 0.0);
}

TEST_F(CmdVelArbiterTest, NobodyDrivesWithoutTheLidar)
{
  scanning = false;
  run(1.2);
  button = true;
  EXPECT_DOUBLE_EQ(speed_after(0.5), 0.0);
  button = false;
  navigating = true;
  EXPECT_DOUBLE_EQ(speed_after(1.5), 0.0);
}

TEST_F(CmdVelArbiterTest, StopsWhenTheLidarGoesQuiet)
{
  button = true;
  EXPECT_DOUBLE_EQ(speed_after(0.8), 0.2);
  scanning = false;
  EXPECT_DOUBLE_EQ(speed_after(1.5), 0.0);
}

TEST_F(CmdVelArbiterTest, NavigationDrivesOnlyWithAJoystick)
{
  navigating = true;
  EXPECT_DOUBLE_EQ(speed_after(0.8), 0.1);
  joystick = false;
  EXPECT_DOUBLE_EQ(speed_after(1.0), -1.0);   // nothing is sent: the controller stops by itself
}

TEST_F(CmdVelArbiterTest, FreeingMoveDrivesWhileTheCollisionMonitorStopsEverything)
{
  navigating = true;
  nav_speed = 0.0;
  EXPECT_DOUBLE_EQ(speed_after(0.8), 0.0);
  freeing = -0.07;
  EXPECT_DOUBLE_EQ(speed_after(0.8), -0.07);
  freeing = 0.5;                              // never faster than this
  EXPECT_DOUBLE_EQ(speed_after(0.4), 0.1);
  freeing = 0.0;                              // silent: the navigation is back
  EXPECT_DOUBLE_EQ(speed_after(0.8), 0.0);
}

TEST_F(CmdVelArbiterTest, HelpWithTheJoystickKeepsTheGoal)
{
  set_help("waiting");
  run(0.2);
  button = true;
  EXPECT_DOUBLE_EQ(speed_after(0.8), 0.2);
  EXPECT_EQ(cancelled_, 0);
  button = false;
  run(0.3);
  set_help("");
  navigating = true;
  EXPECT_DOUBLE_EQ(speed_after(0.8), 0.1);    // he goes on
  button = true;                              // now it is a takeover again
  EXPECT_DOUBLE_EQ(speed_after(0.4), 0.2);
  EXPECT_GE(cancelled_, 1);
}

TEST_F(CmdVelArbiterTest, TakenWhileHeGoesOnAfterTheHelp)
{
  set_help("going on");
  run(0.2);
  button = true;
  run(0.3);
  EXPECT_EQ(cancelled_, 0);
  set_help("");
  navigating = true;                          // too late to wait again
  EXPECT_DOUBLE_EQ(speed_after(0.4), 0.2);
  EXPECT_GE(cancelled_, 1);
  button = false;
  EXPECT_LE(speed_after(0.6), 0.0);           // the old goal still drives: blocked
}

TEST_F(CmdVelArbiterTest, FreeingMoveObeysTheSameRulesAsTheNavigation)
{
  freeing = 0.07;
  EXPECT_DOUBLE_EQ(speed_after(0.8), 0.07);
  joystick = false;
  EXPECT_DOUBLE_EQ(speed_after(1.0), -1.0);
  joystick = true;
  scanning = false;
  EXPECT_DOUBLE_EQ(speed_after(1.5), 0.0);
  scanning = true;
  EXPECT_DOUBLE_EQ(speed_after(0.9), 0.07);
  set_localized(false);
  EXPECT_LE(speed_after(0.6), 0.0);
  set_localized(true);
  cancelled_ = 0;
  button = true;                              // the gamepad takes over
  EXPECT_DOUBLE_EQ(speed_after(0.6), 0.2);
  EXPECT_GT(cancelled_, 0);
  button = false;                             // and he does not go on by himself
  EXPECT_LE(speed_after(0.8), 0.0);
}

TEST_F(CmdVelArbiterTest, NavigationWaitsUntilHeKnowsHisPlace)
{
  navigating = true;
  set_localized(false);
  EXPECT_DOUBLE_EQ(speed_after(0.8), 0.0);
  button = true;
  EXPECT_DOUBLE_EQ(speed_after(0.5), 0.2);    // the joystick still works
}

TEST_F(CmdVelArbiterTest, TakeoverCancelsTheGoalAndBlocksUntilNavigationStopped)
{
  navigating = true;
  EXPECT_DOUBLE_EQ(speed_after(0.8), 0.1);
  button = true;
  EXPECT_DOUBLE_EQ(speed_after(0.5), 0.2);
  EXPECT_GE(cancelled_, 1);
  button = false;
  EXPECT_DOUBLE_EQ(speed_after(1.6), 0.0);    // the old goal still sends commands
  EXPECT_GE(cancelled_, 2);                   // and is cancelled again
  navigating = false;
  run(1.2);
  navigating = true;                          // a new goal
  EXPECT_DOUBLE_EQ(speed_after(0.5), 0.1);
}

TEST_F(CmdVelArbiterTest, AGoalWaitingForTheJoystickIsCancelled)
{
  navigating = true;
  EXPECT_DOUBLE_EQ(speed_after(0.8), 0.1);
  joystick = false;
  run(2.8);
  EXPECT_GE(cancelled_, 1);
  joystick = true;                            // back, but the old goal must not drive off
  EXPECT_DOUBLE_EQ(speed_after(1.0), 0.0);
  navigating = false;
  run(1.2);
  navigating = true;                          // a new goal
  EXPECT_DOUBLE_EQ(speed_after(0.5), 0.1);
}

TEST_F(CmdVelArbiterTest, AGoalWaitingForTheLidarIsCancelled)
{
  navigating = true;
  EXPECT_DOUBLE_EQ(speed_after(0.8), 0.1);
  scanning = false;
  run(3.5);
  EXPECT_GE(cancelled_, 1);
  scanning = true;
  EXPECT_DOUBLE_EQ(speed_after(1.0), 0.0);
  navigating = false;
  run(1.2);
  navigating = true;
  EXPECT_DOUBLE_EQ(speed_after(0.5), 0.1);
}

TEST_F(CmdVelArbiterTest, AShortGapOnlyStopsHim)
{
  navigating = true;
  EXPECT_DOUBLE_EQ(speed_after(0.8), 0.1);
  joystick = false;
  run(1.2);
  joystick = true;
  EXPECT_DOUBLE_EQ(speed_after(0.5), 0.1);
  EXPECT_EQ(cancelled_, 0);
}

/// True if the arbiter refuses to start with this one setting.
bool Refuses(const std::string & name, const rclcpp::ParameterValue & value)
{
  try {
    CmdVelArbiter("arbiter_with_a_wrong_setting", rclcpp::NodeOptions().parameter_overrides(
        {rclcpp::Parameter(name, value)}));
  } catch (const std::invalid_argument &) {
    return true;
  }
  return false;
}

TEST(CmdVelArbiterSettings, AWrongSettingIsRefused)
{
  using Value = rclcpp::ParameterValue;
  using Sensors = std::vector<std::string>;
  EXPECT_TRUE(Refuses("enable_button", Value(-1)));
  EXPECT_TRUE(Refuses("joy_timeout", Value(0.0)));
  EXPECT_TRUE(Refuses("nav_timeout", Value(-1.0)));
  EXPECT_TRUE(Refuses("sensor_timeout", Value(0.0)));
  EXPECT_TRUE(Refuses("cancel_after", Value(0.0)));
  EXPECT_TRUE(Refuses("release_time", Value(-0.1)));
  EXPECT_TRUE(Refuses("sensor_confirm_count", Value(0)));
  EXPECT_TRUE(Refuses("required_sensors", Value(Sensors{"/scan"})));
  EXPECT_TRUE(Refuses("required_sensors", Value(Sensors{"/scan sensor_msgs/msg/LaserScan more"})));
  EXPECT_TRUE(Refuses("required_sensors", Value(Sensors{"/scan sensor_msgs/msg/Nothing"})));
}

TEST(CmdVelArbiterSettings, AGoodSettingIsAccepted)
{
  using Value = rclcpp::ParameterValue;
  using Sensors = std::vector<std::string>;
  EXPECT_FALSE(Refuses("release_time", Value(0.0)));
  EXPECT_FALSE(Refuses("required_sensors", Value(Sensors{""})));
  EXPECT_FALSE(
    Refuses(
      "required_sensors",
      Value(Sensors{"/scan sensor_msgs/msg/LaserScan", "/imu/data_raw sensor_msgs/msg/Imu"})));
}

int main(int argc, char ** argv)
{
  // Away from a real robot on the same network.
  setenv("ROS_DOMAIN_ID", "77", 1);
  setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST", 1);
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
