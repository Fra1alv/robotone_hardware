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
 * @file test_robotone_system.cpp
 * @version 0.1.0
 * @date 2026-12-21
 * @brief Tests the motor driver (RobotoneSystem) against a simulated RoboClaw
 *
 */

#include <gtest/gtest.h>

#include <atomic>
#include <cmath>
#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "fake_roboclaw.hpp"
#include "hardware_interface/component_parser.hpp"
#include "hardware_interface/hardware_component.hpp"
#include "hardware_interface/types/hardware_component_params.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robotone_hardware/robotone_system.hpp"

using fake::answer;
using fake::Bytes;
using fake::FakeRoboclaw;
using hardware_interface::return_type;
using lifecycle_msgs::msg::State;

namespace
{
constexpr double kTwoPi = 2.0 * M_PI;
constexpr double kCycle = 0.02;         // seconds, as on the robot (50 Hz)
constexpr int kCountsPerRev = 1000;
constexpr uint32_t kQpps = 1500;        // so the fastest wheel speed is 1.5 turns a second

int32_t Number(const Bytes & bytes, size_t at, size_t size)
{
  uint32_t value = 0;
  for (size_t i = 0; i < size; ++i) {
    value = value << 8 | bytes[at + i];
  }
  return size == 2 ? static_cast<int16_t>(value) : static_cast<int32_t>(value);
}

Bytes FourBytes(int32_t value)
{
  const auto v = static_cast<uint32_t>(value);
  return {
    static_cast<uint8_t>(v >> 24), static_cast<uint8_t>(v >> 16), static_cast<uint8_t>(v >> 8),
    static_cast<uint8_t>(v)};
}

/// A RoboClaw that answers everything the driver asks, and remembers what it was told.
struct Controller
{
  std::atomic<int32_t> counts1{0}, counts2{0};      // what the encoders say
  std::atomic<bool> encoders_silent{false};
  std::atomic<int32_t> speed1{0}, speed2{0};        // last speed command, counts per second
  std::atomic<int32_t> duty1{0}, duty2{0};          // last duty command
  std::atomic<int> speed_commands{0}, duty_commands{0};
  std::atomic<int> serial_timeout{-1};              // tenths of a second
  std::atomic<uint32_t> qpps{kQpps};

  FakeRoboclaw port{[this](const Bytes & request) {return Answer(request);}};

  Bytes Answer(const Bytes & request)
  {
    if (request.size() < 2) {
      return {};
    }
    switch (request[1]) {
      case 21: {
          const std::string text = "USB Roboclaw 2x7a v4.4.8\n";
          Bytes data(text.begin(), text.end());
          data.push_back(0);
          return answer(request, data);
        }
      case 24:
        return answer(request, {0x00, 0xB4});       // 18.0 V
      case 55:
      case 56: {
          Bytes data = {0x00, 0x05, 0x77, 0x5F, 0x00, 0x01, 0x07, 0xAE, 0x00, 0x00, 0x00, 0x00};
          const Bytes speed = FourBytes(static_cast<int32_t>(qpps.load()));
          data.insert(data.end(), speed.begin(), speed.end());
          return answer(request, data);
        }
      case 78: {
          if (encoders_silent) {
            return {};
          }
          Bytes data = FourBytes(counts1);
          const Bytes second = FourBytes(counts2);
          data.insert(data.end(), second.begin(), second.end());
          return answer(request, data);
        }
      case 90:
        return answer(request, {0, 0, 0, 0});
      case 14:
        serial_timeout = request[2];
        return {0xFF};
      case 34:
        duty1 = Number(request, 2, 2);
        duty2 = Number(request, 4, 2);
        ++duty_commands;
        return {0xFF};
      case 37:
        speed1 = Number(request, 2, 4);
        speed2 = Number(request, 6, 4);
        ++speed_commands;
        return {0xFF};
      default:
        return {};
    }
  }
};

using Settings = std::map<std::string, std::string>;

/// The robot as the driver sees it: four wheels, two on each side.
std::string Urdf(const Settings & settings)
{
  const std::vector<std::string> wheels = {"front_left", "rear_left", "front_right", "rear_right"};
  std::string urdf = "<?xml version=\"1.0\"?><robot name=\"test\"><link name=\"base_link\"/>";
  for (const auto & wheel : wheels) {
    urdf += "<link name=\"" + wheel + "\"/><joint name=\"" + wheel + "_wheel_joint\" "
      "type=\"continuous\"><parent link=\"base_link\"/><child link=\"" + wheel + "\"/>"
      "<axis xyz=\"0 1 0\"/></joint>";
  }
  urdf += "<ros2_control name=\"robotone_hardware\" type=\"system\"><hardware>"
    "<plugin>robotone_hardware/RobotoneSystem</plugin>";
  for (const auto & [name, value] : settings) {
    urdf += "<param name=\"" + name + "\">" + value + "</param>";
  }
  urdf += "</hardware>";
  for (const auto & wheel : wheels) {
    urdf += "<joint name=\"" + wheel + "_wheel_joint\"><command_interface name=\"velocity\"/>"
      "<state_interface name=\"position\"/><state_interface name=\"velocity\"/></joint>";
  }
  return urdf + "</ros2_control></robot>";
}

/// The driver, loaded the way the controller manager does it.
class Robot
{
public:
  explicit Robot(Settings settings, const std::string & port = "")
  : system_(std::make_unique<robotone::hardware::RobotoneSystem>())
  {
    const Settings defaults = {
      {"serial_port", port}, {"timeout_ms", "100"}, {"control_mode", "velocity"},
      {"encoder_counts_per_rev", std::to_string(kCountsPerRev)}, {"max_position_error", "0"}};
    settings.insert(defaults.begin(), defaults.end());      // keeps what the test has set
    hardware_interface::HardwareComponentParams params;
    params.hardware_info = hardware_interface::parse_control_resources_from_urdf(Urdf(settings))[0];
    params.clock = std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME);
    state_ = system_.initialize(params).id();
  }

  /// True if the driver accepted its settings.
  bool Accepted() const {return state_ == State::PRIMARY_STATE_UNCONFIGURED;}

  bool Start()
  {
    if (system_.configure().id() != State::PRIMARY_STATE_INACTIVE) {
      return false;
    }
    for (const auto & state : system_.export_state_interfaces()) {
      states_[state->get_name()] = state;
    }
    for (const auto & command : system_.export_command_interfaces()) {
      commands_[command->get_name()] = command;
    }
    return system_.activate().id() == State::PRIMARY_STATE_ACTIVE;
  }

  /// Sets the speed of both wheels of a side, in rad/s.
  void Command(const std::string & side, double speed)
  {
    for (const char * end : {"front_", "rear_"}) {
      const bool set = commands_.at(end + side + "_wheel_joint/velocity")->set_value(speed);
      EXPECT_TRUE(set);
    }
  }

  double Position(const std::string & side) {return State(side, "position");}
  double Speed(const std::string & side) {return State(side, "velocity");}

  return_type Read()
  {
    time_ += rclcpp::Duration::from_seconds(kCycle);
    return system_.read(time_, rclcpp::Duration::from_seconds(kCycle));
  }

  return_type Write() {return system_.write(time_, rclcpp::Duration::from_seconds(kCycle));}

private:
  double State(const std::string & side, const std::string & what)
  {
    // Both wheels of a side show the same.
    const auto value = [&](const char * end) {
        return states_.at(end + side + "_wheel_joint/" + what)->get_optional().value();
      };
    EXPECT_DOUBLE_EQ(value("front_"), value("rear_"));
    return value("front_");
  }

  hardware_interface::HardwareComponent system_;
  uint8_t state_{0};
  rclcpp::Time time_{100, 0, RCL_STEADY_TIME};
  std::map<std::string, hardware_interface::StateInterface::ConstSharedPtr> states_;
  std::map<std::string, hardware_interface::CommandInterface::SharedPtr> commands_;
};
}  // namespace

TEST(RobotoneSystem, WrongSettingsAreRefused)
{
  EXPECT_TRUE(Robot({}, "/dev/somewhere").Accepted());
  EXPECT_FALSE(Robot({}, "").Accepted());                                    // no serial port
  EXPECT_FALSE(Robot({{"address", "0x10"}}, "/dev/somewhere").Accepted());
  EXPECT_FALSE(Robot({{"control_mode", "fast"}}, "/dev/somewhere").Accepted());
  EXPECT_FALSE(Robot({{"encoder_counts_per_rev", "0"}}, "/dev/somewhere").Accepted());
  EXPECT_FALSE(Robot({{"control_mode", "duty"}}, "/dev/somewhere").Accepted());   // no top speed
  EXPECT_FALSE(Robot({{"max_duty", "1.5"}}, "/dev/somewhere").Accepted());
  EXPECT_FALSE(Robot({{"left_channel", "3"}}, "/dev/somewhere").Accepted());
  EXPECT_FALSE(Robot({{"serial_timeout", "30"}}, "/dev/somewhere").Accepted());
  EXPECT_FALSE(Robot({{"baud_rate", "fast"}}, "/dev/somewhere").Accepted());
}

TEST(RobotoneSystem, DoesNotStartWithoutAController)
{
  EXPECT_FALSE(Robot({}, "/dev/no_roboclaw_here").Start());
}

TEST(RobotoneSystem, DoesNotStartWithoutSpeedTuning)
{
  Controller controller;
  controller.qpps = 0;
  EXPECT_FALSE(Robot({}, controller.port.path()).Start());
}

TEST(RobotoneSystem, StartsWithStoppedMotorsAndTheWatchdog)
{
  Controller controller;
  Robot robot({{"serial_timeout", "0.5"}}, controller.port.path());
  ASSERT_TRUE(robot.Start());
  EXPECT_GE(controller.duty_commands, 2);       // once when found, once when switched on
  EXPECT_EQ(controller.duty1, 0);
  EXPECT_EQ(controller.duty2, 0);
  EXPECT_EQ(controller.speed_commands, 0);
  EXPECT_EQ(controller.serial_timeout, 5);      // the RoboClaw stops the motors if we go silent
}

TEST(RobotoneSystem, SpeedBecomesCountsPerSecond)
{
  Controller controller;
  Robot robot({}, controller.port.path());
  ASSERT_TRUE(robot.Start());
  robot.Command("left", kTwoPi);                // one turn a second
  robot.Command("right", -kTwoPi / 2.0);
  ASSERT_EQ(robot.Write(), return_type::OK);
  EXPECT_EQ(controller.speed1, kCountsPerRev);  // left is on channel 1
  EXPECT_EQ(controller.speed2, -kCountsPerRev / 2);
}

TEST(RobotoneSystem, ChannelsAndDirectionsFollowTheSettings)
{
  Controller controller;
  Robot robot({{"left_channel", "2"}, {"invert_right", "true"}}, controller.port.path());
  ASSERT_TRUE(robot.Start());
  robot.Command("left", kTwoPi);
  robot.Command("right", kTwoPi / 2.0);
  ASSERT_EQ(robot.Write(), return_type::OK);
  EXPECT_EQ(controller.speed2, kCountsPerRev);          // left is on channel 2
  EXPECT_EQ(controller.speed1, -kCountsPerRev / 2);     // right is turned around

  controller.counts2 = 100;                             // a tenth of a turn
  controller.counts1 = -50;
  ASSERT_EQ(robot.Read(), return_type::OK);
  EXPECT_NEAR(robot.Position("left"), kTwoPi * 0.1, 1e-9);
  EXPECT_NEAR(robot.Position("right"), kTwoPi * 0.05, 1e-9);
}

TEST(RobotoneSystem, NeverFasterThanTheControllerCan)
{
  Controller controller;
  Robot robot({}, controller.port.path());
  ASSERT_TRUE(robot.Start());
  robot.Command("left", 1000.0);
  robot.Command("right", -1000.0);
  ASSERT_EQ(robot.Write(), return_type::OK);
  EXPECT_EQ(controller.speed1, static_cast<int32_t>(kQpps));
  EXPECT_EQ(controller.speed2, -static_cast<int32_t>(kQpps));
}

TEST(RobotoneSystem, ACommandThatIsNotANumberIsAStop)
{
  Controller controller;
  Robot robot({}, controller.port.path());
  ASSERT_TRUE(robot.Start());
  robot.Command("left", std::nan(""));
  robot.Command("right", INFINITY);
  ASSERT_EQ(robot.Write(), return_type::OK);
  EXPECT_EQ(controller.speed_commands, 1);
  EXPECT_EQ(controller.speed1, 0);
  EXPECT_EQ(controller.speed2, 0);
}

TEST(RobotoneSystem, DutyModeScalesAndLimits)
{
  Controller controller;
  Robot robot(
    {{"control_mode", "duty"}, {"max_wheel_velocity", "10"}, {"max_duty", "0.8"}},
    controller.port.path());
  ASSERT_TRUE(robot.Start());
  robot.Command("left", 5.0);                   // half of full speed
  robot.Command("right", -20.0);                // more than allowed
  ASSERT_EQ(robot.Write(), return_type::OK);
  EXPECT_EQ(controller.speed_commands, 0);
  EXPECT_EQ(controller.duty1, 16384);
  EXPECT_EQ(controller.duty2, -26214);          // 80 % of 32767
}

TEST(RobotoneSystem, EncodersBecomePositionAndSpeed)
{
  Controller controller;
  controller.counts1 = 5000;                    // wherever the counters stand at the start
  controller.counts2 = -3000;
  Robot robot({}, controller.port.path());
  ASSERT_TRUE(robot.Start());
  ASSERT_EQ(robot.Read(), return_type::OK);
  EXPECT_DOUBLE_EQ(robot.Position("left"), 0.0);
  EXPECT_DOUBLE_EQ(robot.Speed("left"), 0.0);

  controller.counts1 = 5020;                    // 20 counts in one cycle: one turn a second
  controller.counts2 = -3010;
  ASSERT_EQ(robot.Read(), return_type::OK);
  EXPECT_NEAR(robot.Position("left"), kTwoPi * 0.02, 1e-9);
  EXPECT_NEAR(robot.Position("right"), -kTwoPi * 0.01, 1e-9);
  EXPECT_NEAR(robot.Speed("left"), kTwoPi, 1e-9);
  EXPECT_NEAR(robot.Speed("right"), -kTwoPi / 2.0, 1e-9);
}

TEST(RobotoneSystem, TheCounterMayWrapAround)
{
  Controller controller;
  controller.counts1 = INT32_MAX - 4;
  Robot robot({}, controller.port.path());
  ASSERT_TRUE(robot.Start());
  controller.counts1 = INT32_MIN + 5;           // 10 counts further
  ASSERT_EQ(robot.Read(), return_type::OK);
  EXPECT_NEAR(robot.Position("left"), kTwoPi * 0.01, 1e-9);
}

TEST(RobotoneSystem, AMissedReadingDoesNotDoubleTheSpeed)
{
  Controller controller;
  Robot robot({}, controller.port.path());
  ASSERT_TRUE(robot.Start());
  controller.counts1 = 20;
  ASSERT_EQ(robot.Read(), return_type::OK);
  EXPECT_NEAR(robot.Speed("left"), kTwoPi, 1e-9);

  controller.encoders_silent = true;            // one cycle without an answer
  ASSERT_EQ(robot.Read(), return_type::OK);
  EXPECT_NEAR(robot.Speed("left"), kTwoPi, 1e-9);     // the last known speed stays

  controller.encoders_silent = false;
  controller.counts1 = 60;                      // the same speed, over two cycles
  ASSERT_EQ(robot.Read(), return_type::OK);
  EXPECT_NEAR(robot.Speed("left"), kTwoPi, 1e-9);
  EXPECT_NEAR(robot.Position("left"), kTwoPi * 0.06, 1e-9);
}

TEST(RobotoneSystem, GivesUpAfterTooManyFailures)
{
  Controller controller;
  Robot robot({{"max_consecutive_errors", "3"}}, controller.port.path());
  ASSERT_TRUE(robot.Start());
  controller.encoders_silent = true;
  EXPECT_EQ(robot.Read(), return_type::OK);
  EXPECT_EQ(robot.Read(), return_type::OK);
  EXPECT_EQ(robot.Read(), return_type::ERROR);
}

TEST(RobotoneSystem, WheelsThatDoNotObeySwitchTheMotorsOffForGood)
{
  Controller controller;
  Robot robot({{"max_position_error", "0.5"}}, controller.port.path());
  ASSERT_TRUE(robot.Start());
  robot.Command("left", 5.0);
  robot.Command("right", 5.0);
  const int duty_before = controller.duty_commands;

  // The encoders never move. 0.5 rad of error at 5 rad/s is reached well within a second.
  int cycles = 0;
  while (controller.duty_commands == duty_before && cycles < 50) {
    ASSERT_EQ(robot.Read(), return_type::OK);
    ASSERT_EQ(robot.Write(), return_type::OK);
    ++cycles;
  }
  ASSERT_LT(cycles, 50) << "the wheel guard never switched the motors off";
  EXPECT_GT(cycles, 3) << "switched off before the motors had time to start";
  EXPECT_EQ(controller.duty1, 0);
  EXPECT_EQ(controller.duty2, 0);

  // The command is still there, but no speed command goes out any more.
  const int speed_before = controller.speed_commands;
  for (int i = 0; i < 5; ++i) {
    ASSERT_EQ(robot.Read(), return_type::OK);
    ASSERT_EQ(robot.Write(), return_type::OK);
  }
  EXPECT_EQ(controller.speed_commands, speed_before);
  EXPECT_EQ(controller.duty1, 0);
  EXPECT_EQ(controller.duty2, 0);
}

TEST(RobotoneSystem, WheelsThatObeyKeepDriving)
{
  Controller controller;
  Robot robot({{"max_position_error", "0.5"}}, controller.port.path());
  ASSERT_TRUE(robot.Start());
  robot.Command("left", kTwoPi);
  robot.Command("right", kTwoPi);
  const int duty_before = controller.duty_commands;
  for (int i = 1; i <= 50; ++i) {
    controller.counts1 = 20 * i;                // exactly as commanded
    controller.counts2 = 20 * i;
    ASSERT_EQ(robot.Read(), return_type::OK);
    ASSERT_EQ(robot.Write(), return_type::OK);
  }
  EXPECT_EQ(controller.duty_commands, duty_before);
  EXPECT_EQ(controller.speed1, kCountsPerRev);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
