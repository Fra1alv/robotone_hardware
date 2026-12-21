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
 * @file lidar_motor.hpp
 * @version 0.1.0
 * @date 2026-12-17
 * @brief Spins up the YDLIDAR X4 directly over its serial port. No ROS in here.
 *
 * ydlidar_ros2_driver sometimes fails with "Failed to start the lidar" while the motor stands still,
 * and then every retry fails too (seen 2026-12-15, cause not found). Switching the motor on directly
 * over the DTR line got it going again.
 *
 */

#ifndef ROBOTONE_HARDWARE__LIDAR_MOTOR_HPP_
#define ROBOTONE_HARDWARE__LIDAR_MOTOR_HPP_

#include <cstddef>
#include <cstdint>
#include <istream>
#include <string>

namespace robotone
{
namespace hardware
{
/**
 * @brief Counts the scan packets in the data of the LiDAR, also if one is cut in two
 *
 */
class PacketCounter
{
public:
  void Add(const uint8_t * data, size_t length);
  int GetCount() const {return count_;}

private:
  int count_{0};
  uint8_t last_{0};
};

/**
 * @brief Finds the serial port of the LiDAR in the settings of its driver (config/ydlidar_x4.yaml)
 *
 * @param settings The text of the settings file
 * @return The value of the first "port:" line, or "" if there is none
 */
std::string PortFromSettings(std::istream & settings);

/**
 * @brief The LiDAR at a serial port
 *
 */
class LidarMotor
{
public:
  explicit LidarMotor(const std::string & port);
  ~LidarMotor();

  LidarMotor(const LidarMotor &) = delete;
  LidarMotor & operator=(const LidarMotor &) = delete;

  /**
   * @brief Try to get scan data, twice. Prints what happens.
   *
   * @return true if the data arrived
   */
  bool Start();

private:
  void Open();                  // these throw std::system_error
  void SetMotor(bool on);
  void Send(uint8_t command);

  /**
   * @brief Switch the motor on and return the number of scan packets received
   */
  int SpinUp();

  std::string port_;
  int file_{-1};
};
}  // namespace hardware
}  // namespace robotone

#endif  // ROBOTONE_HARDWARE__LIDAR_MOTOR_HPP_
