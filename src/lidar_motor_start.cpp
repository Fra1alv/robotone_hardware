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
 * Usage:  lidar_motor_start [command [arguments...]]
 *
 */

#include <unistd.h>

#include <cstdio>

#include "robotone_hardware/lidar_motor.hpp"

namespace
{
constexpr char kPort[] = "/dev/serial/by-id/"
  "usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0";
}

int main(int argc, char * argv[])
{
  bool started = false;
  {
    robotone::hardware::LidarMotor motor(kPort);
    started = motor.Start();
  }                             // the port is free again for the driver
  if (argc > 1) {
    execvp(argv[1], argv + 1);
    std::perror(argv[1]);       // only comes back if that failed
    return 127;
  }
  return started ? 0 : 1;
}
