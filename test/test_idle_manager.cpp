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
 * @file test_idle_manager.cpp
 * @brief Tests for when the LiDAR is off, when he sleeps, and what wakes him up.
 */

#include <gtest/gtest.h>

#include <chrono>
#include <cstdlib>
#include <functional>
#include <memory>
#include <string>
#include <thread>

#include "robotone_hardware/idle_manager.hpp"

using geometry_msgs::msg::PoseStamped;
using robotone::hardware::IdleManager;
using std_srvs::srv::Empty;
using std_srvs::srv::Trigger;

class IdleManagerTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    // Short times, and the processor of this computer stays as it is.
    manager_ = std::make_shared<IdleManager>(
      "idle_manager", rclcpp::NodeOptions().parameter_overrides({
        {"idle_after", 2.0}, {"sleep_after", 4.0}, {"start_timeout", 2.0},
        {"idle_governor", ""}, {"awake_governor", ""}}));
    node_ = std::make_shared<rclcpp::Node>("test");
    const auto latched = rclcpp::QoS(1).transient_local();
    scan_ = node_->create_publisher<sensor_msgs::msg::LaserScan>("/scan", rclcpp::SensorDataQoS());
    joy_ = node_->create_publisher<sensor_msgs::msg::Joy>("/robotone_joystick", 10);
    goal_ = node_->create_publisher<PoseStamped>("/goal_pose", 10);
    localized_ = node_->create_publisher<std_msgs::msg::Bool>("/localized", latched);
    status_ = node_->create_publisher<action_msgs::msg::GoalStatusArray>(
      "/navigate_to_pose/_action/status", 10);
    state_sub_ = node_->create_subscription<std_msgs::msg::String>(
      "/robot_state", latched,
      [this](const std_msgs::msg::String::ConstSharedPtr & msg) {state = msg->data;});
    goal_sub_ = node_->create_subscription<PoseStamped>(
      "/goal_pose", 10, [this](const PoseStamped::ConstSharedPtr &) {++goals;});
    start_ = node_->create_service<Empty>(
      "/start_scan", [this](Empty::Request::SharedPtr, Empty::Response::SharedPtr) {
        ++started;
        scanning = !broken;
      });
    stop_ = node_->create_service<Empty>(
      "/stop_scan", [this](Empty::Request::SharedPtr, Empty::Response::SharedPtr) {
        scanning = false;
      });
    executor_.add_node(manager_);
    executor_.add_node(node_);
    run_until([this] {return state == "active" && scan_->get_subscription_count() > 0;}, 10.0);
  }

  /// Run until something is true. The simulated LiDAR scans 20 times a second while it is on.
  bool run_until(std::function<bool()> done, double seconds)
  {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
    auto next = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() < end) {
      if (done()) {return true;}
      if (std::chrono::steady_clock::now() >= next) {
        next += std::chrono::milliseconds(50);
        if (scanning) {scan_->publish(sensor_msgs::msg::LaserScan());}
      }
      executor_.spin_some(std::chrono::milliseconds(5));
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return done();
  }

  void run(double seconds) {run_until([] {return false;}, seconds);}

  bool becomes(const std::string & wanted, double seconds = 8.0)
  {
    return run_until([this, wanted] {return state == wanted;}, seconds);
  }

  bool call(const std::string & service)
  {
    auto client = node_->create_client<Trigger>("/idle_manager/" + service);
    run_until([client] {return client->service_is_ready();}, 5.0);
    auto future = client->async_send_request(std::make_shared<Trigger::Request>()).future.share();
    const bool answered = run_until(
      [future] {return future.wait_for(std::chrono::seconds(0)) == std::future_status::ready;},
      5.0);
    return answered && future.get()->success;
  }

  void press(int button)
  {
    sensor_msgs::msg::Joy joy;
    joy.buttons = {0, 0, button};
    joy_->publish(joy);
  }

  void set_localized(bool value)
  {
    std_msgs::msg::Bool msg;
    msg.data = value;
    localized_->publish(msg);
  }

  void set_navigating(bool value)
  {
    action_msgs::msg::GoalStatusArray msg;
    msg.status_list.resize(1);
    msg.status_list[0].status = value ? action_msgs::msg::GoalStatus::STATUS_EXECUTING :
      action_msgs::msg::GoalStatus::STATUS_SUCCEEDED;
    status_->publish(msg);
  }

  void send_goal()
  {
    PoseStamped goal;
    goal.header.frame_id = "map";
    goal.pose.position.x = 1.0;
    goal_->publish(goal);
  }

  bool scanning{true}, broken{false};
  int started{0};
  int goals{0};   ///< Seen on /goal_pose: the test's own ones and those sent again.
  std::string state;

private:
  std::shared_ptr<IdleManager> manager_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_;
  rclcpp::Publisher<sensor_msgs::msg::Joy>::SharedPtr joy_;
  rclcpp::Publisher<PoseStamped>::SharedPtr goal_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr localized_;
  rclcpp::Publisher<action_msgs::msg::GoalStatusArray>::SharedPtr status_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr state_sub_;
  rclcpp::Subscription<PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Service<Empty>::SharedPtr start_, stop_;
};

TEST_F(IdleManagerTest, LidarOffFirstThenAsleep)
{
  ASSERT_TRUE(becomes("idle"));
  run(0.3);
  EXPECT_FALSE(scanning);
  EXPECT_TRUE(becomes("asleep"));
}

TEST_F(IdleManagerTest, ATouchOpensHisEyesWithoutTheLidar)
{
  ASSERT_TRUE(becomes("asleep", 12.0));
  EXPECT_TRUE(call("wake"));
  EXPECT_TRUE(becomes("idle", 1.0));
  EXPECT_FALSE(scanning);
  EXPECT_EQ(started, 0);
}

TEST_F(IdleManagerTest, OnlyAPressedButtonStartsTheLidar)
{
  ASSERT_TRUE(becomes("idle"));
  press(0);
  EXPECT_FALSE(becomes("active", 0.5));
  press(1);
  EXPECT_TRUE(becomes("active", 1.0));
  run(0.3);
  EXPECT_TRUE(scanning);
}

TEST_F(IdleManagerTest, AGoalIsSentAgainOnceTheLidarIsBack)
{
  ASSERT_TRUE(becomes("idle"));
  run(0.3);
  send_goal();
  EXPECT_TRUE(run_until([this] {return goals == 2;}, 3.0));
  run(1.0);
  EXPECT_EQ(goals, 2);    // only once
}

TEST_F(IdleManagerTest, AGoalWaitsUntilHeKnowsHisPlace)
{
  run(0.5);
  set_localized(false);
  run(0.2);
  send_goal();
  run(1.2);
  EXPECT_EQ(goals, 1);
  set_localized(true);
  EXPECT_TRUE(run_until([this] {return goals == 2;}, 2.0));
}

TEST_F(IdleManagerTest, StaysAwakeWhileNavigating)
{
  set_navigating(true);
  run(3.5);
  EXPECT_EQ(state, "active");
  EXPECT_FALSE(call("sleep"));
  set_navigating(false);
  run(0.2);
  EXPECT_TRUE(call("sleep"));
  EXPECT_TRUE(becomes("asleep", 1.0));
}

TEST_F(IdleManagerTest, StartsALidarAgainThatDoesNotScan)
{
  set_navigating(true);
  run(0.2);
  scanning = false;
  EXPECT_TRUE(run_until([this] {return started == 1;}, 5.0));
  EXPECT_TRUE(scanning);
}

int main(int argc, char ** argv)
{
  // Away from a real robot on the same network.
  setenv("ROS_DOMAIN_ID", "76", 1);
  setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST", 1);
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
