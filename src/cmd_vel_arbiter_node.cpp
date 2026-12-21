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
 * @file cmd_vel_arbiter_node.cpp
 * @version 0.1.0
 * @date 2026-12-17
 * @brief Cmd vel arbiter node for RobotOne project
 *
 */

#include <exception>
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "robotone_hardware/cmd_vel_arbiter.hpp"

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);

  // A wrong setting ends the node here with one clear line, not with a crash
  try {
    rclcpp::spin(std::make_shared<robotone::hardware::CmdVelArbiter>("cmd_vel_arbiter"));
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("cmd_vel_arbiter"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
