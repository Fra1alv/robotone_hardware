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
 * @file floor_test_node.cpp
 * @version 0.1.0
 * @date 2026-12-17
 * @brief Floor test for RobotOne project, see floor_test.hpp
 *
 */

#include <csignal>
#include <cmath>
#include <cstdio>
#include <exception>
#include <memory>
#include <stdexcept>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include "robotone_hardware/floor_test.hpp"

namespace
{
constexpr char kUsage[] =
  "Drive a fixed move and report what the wheel odometry measured.\n"
  "The robot moves on its own: clear the area first and keep the joystick idle.\n\n"
  "Usage:  ros2 run robotone_hardware floor_test straight <speed m/s> <seconds>\n"
  "        ros2 run robotone_hardware floor_test turn <rate rad/s> <seconds>\n"
  "e.g.    floor_test straight 0.2 5      (about 1 m)\n"
  "        floor_test turn 0.5 25.13      (2 turns)\n";

std::shared_ptr<robotone::hardware::FloorTest> test;

/// Read a number such as "0.2". Throws std::exception if there is anything else.
double ToNumber(const std::string & text)
{
  size_t end = 0;
  const double number = std::stod(text, &end);
  if (end != text.size() || !std::isfinite(number)) {
    throw std::invalid_argument(text);
  }
  return number;
}
}  // namespace

int main(int argc, char * argv[])
{
  const std::string mode = argc == 4 ? argv[1] : "";
  double speed = 0.0, seconds = 0.0;
  try {
    speed = argc == 4 ? ToNumber(argv[2]) : 0.0;
    seconds = argc == 4 ? ToNumber(argv[3]) : 0.0;
  } catch (const std::exception &) {
    seconds = 0.0;
  }
  if ((mode != "straight" && mode != "turn") || seconds <= 0.0) {
    std::fputs(kUsage, stderr);
    return 1;
  }

  // ROS's own handler would cut the connection before he is told to stop.
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  test = std::make_shared<robotone::hardware::FloorTest>("floor_test");
  for (const int signal : {SIGINT, SIGTERM, SIGHUP}) {
    std::signal(signal, [](int) {test->Stop();});
  }
  int code = 1;
  try {
    const bool straight = mode == "straight";
    const auto result = test->Drive(straight ? speed : 0.0, straight ? 0.0 : speed, seconds);
    std::printf(
      "Odometry: distance %.3f m, rotation %.1f deg (%.3f turns)\n", result.distance,
      result.rotation * 180 / M_PI, result.rotation / (2 * M_PI));
    code = result.complete ? 0 : 1;
  } catch (const std::exception & error) {
    std::fprintf(stderr, "%s\n", error.what());
  }
  test.reset();
  rclcpp::shutdown();
  return code;
}
