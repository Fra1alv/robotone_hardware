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
 * @file test_floor_test.cpp
 * @version 0.1.0
 * @date 2026-12-17
 * @brief Tests of the floor test, with a robot that only exists in here
 *
 */

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <memory>
#include <stdexcept>
#include <thread>

#include "robotone_hardware/floor_test.hpp"

using robotone::hardware::FloorTest;

namespace
{
/// Does what the commands say, 50 times a second. Its LiDAR is off until it is switched on.
class FakeRobot : public rclcpp::Node
{
public:
  using Trigger = std_srvs::srv::Trigger;

  FakeRobot()
  : Node("fake_robot")
  {
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/diff_drive_controller/odom", 10);
    scan_pub_ = create_publisher<sensor_msgs::msg::LaserScan>("/scan", rclcpp::SensorDataQoS());
    command_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
      "/diff_drive_controller/cmd_vel", 10, [this](const geometry_msgs::msg::TwistStamped & msg) {
        speed = msg.twist.linear.x;
        rate = msg.twist.angular.z;
        moved = moved || speed != 0.0 || rate != 0.0;
      });
    service_ = create_service<Trigger>(
      "/idle_manager/activate",
      [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr) {lidar_on = lidar_works;});
    timer_ = create_wall_timer(std::chrono::milliseconds(20), [this]() {Step();});
  }

  bool lidar_works = true, lidar_on = false, moved = false;
  double lidar_fails_at = 1e9;          // m
  double speed = 0.0, rate = 0.0, x = 0.0, y = 0.0, yaw = 3.0;

private:
  void Step()
  {
    yaw += rate * 0.02;
    x += speed * 0.02 * std::cos(yaw);
    y += speed * 0.02 * std::sin(yaw);
    nav_msgs::msg::Odometry odom;
    odom.pose.pose.position.x = x;
    odom.pose.pose.position.y = y;
    odom.pose.pose.orientation.z = std::sin(yaw / 2);
    odom.pose.pose.orientation.w = std::cos(yaw / 2);
    odom_pub_->publish(odom);
    if (lidar_on && std::hypot(x, y) < lidar_fails_at) {
      scan_pub_->publish(sensor_msgs::msg::LaserScan());
    }
  }

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr command_sub_;
  rclcpp::Service<Trigger>::SharedPtr service_;
  rclcpp::TimerBase::SharedPtr timer_;
};

class FloorTestTest : public testing::Test
{
protected:
  FloorTestTest()
  : robot_(std::make_shared<FakeRobot>()), test_(std::make_shared<FloorTest>("floor_test"))
  {
  }
  ~FloorTestTest() override
  {
    executor_.cancel();
    if (thread_.joinable()) {
      thread_.join();
    }
  }

  void StartRobot()
  {
    executor_.add_node(robot_);
    thread_ = std::thread([this]() {executor_.spin();});
  }

  std::shared_ptr<FakeRobot> robot_;
  std::shared_ptr<FloorTest> test_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::thread thread_;
};
}  // namespace

TEST_F(FloorTestTest, StraightAndTurn)
{
  StartRobot();
  auto result = test_->Drive(0.2, 0.0, 2.0);
  EXPECT_TRUE(result.complete);
  EXPECT_NEAR(result.distance, 0.4, 0.03);
  EXPECT_NEAR(result.rotation, 0.0, 1e-6);
  EXPECT_EQ(robot_->speed, 0.0);                    // he stands again

  result = test_->Drive(0.0, -4.0, 2.0);            // more than one turn, to the right
  EXPECT_TRUE(result.complete);
  EXPECT_NEAR(result.rotation, -8.0, 0.4);
  EXPECT_EQ(robot_->rate, 0.0);
}

TEST_F(FloorTestTest, NeverDrivesWithoutTheLidar)
{
  robot_->lidar_works = false;
  StartRobot();
  EXPECT_THROW(test_->Drive(0.2, 0.0, 2.0), std::runtime_error);
  EXPECT_FALSE(robot_->moved);
}

TEST_F(FloorTestTest, StopsWhenTheLidarGoesQuiet)
{
  robot_->lidar_fails_at = 0.1;
  StartRobot();
  const auto result = test_->Drive(0.2, 0.0, 10.0);
  EXPECT_FALSE(result.complete);
  EXPECT_LT(result.distance, 0.4);                  // 0.1 m and one second
  EXPECT_EQ(robot_->speed, 0.0);
}

TEST_F(FloorTestTest, StopsWhenToldTo)
{
  StartRobot();
  std::thread stop([this]() {
      while (!robot_->moved) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(500));
      test_->Stop();
    });
  const auto result = test_->Drive(0.2, 0.0, 10.0);
  stop.join();
  EXPECT_FALSE(result.complete);
  EXPECT_LT(result.distance, 0.2);
  EXPECT_EQ(robot_->speed, 0.0);
}

TEST_F(FloorTestTest, NoRobot)
{
  EXPECT_THROW(test_->Drive(0.2, 0.0, 2.0), std::runtime_error);
}

int main(int argc, char ** argv)
{
  setenv("ROS_DOMAIN_ID", "73", 1);       // never talk to the real robot
  setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST", 1);
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
