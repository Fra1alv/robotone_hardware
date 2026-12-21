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
 * @file lidar_motor_start.cpp
 * @version 0.1.0
 * @date 2026-12-17
 * @brief Spins up the LiDAR, then runs the given command (the LiDAR driver).
 *
 * robotone_bringup_launch.py uses this as the driver's prefix, so it also runs before every respawn.
 * The command runs even if the LiDAR did not spin up.
 *
 * The serial port is read from the settings file of the driver, so it is written in one place only.
 *
 * Usage:  lidar_motor_start settings.yaml [command [arguments...]]
 *
 */

#include <unistd.h>

#include <cstdio>
#include <fstream>
#include <iostream>
#include <string>

#include "robotone_hardware/lidar_motor.hpp"

int main(int argc, char * argv[])
{
  if (argc < 2) {
    std::cout << "Usage: lidar_motor_start settings.yaml [command [arguments...]]" << std::endl;
    return 2;
  }
  bool started = false;
  std::ifstream settings(argv[1]);
  const std::string port = robotone::hardware::PortFromSettings(settings);
  if (port.empty()) {
    std::cout << "LiDAR motor start: no 'port:' in " << argv[1] << std::endl;
  } else {
    robotone::hardware::LidarMotor motor(port);
    started = motor.Start();
  }                             // the port is free again for the driver
  if (argc > 2) {
    execvp(argv[2], argv + 2);
    std::perror(argv[2]);       // only comes back if that failed
    return 127;
  }
  return started ? 0 : 1;
}
