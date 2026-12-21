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
 * @file imu.hpp
 * @version 0.1.0
 * @date 2026-12-21
 * @brief Reads the MPU-9250, MPU-9255 or MPU-6500 over I2C and publishes /imu/data_raw.
 *
 * Nothing is published before the gyro is calibrated (2 s without moving), or while the chip does
 * not answer: the filter then goes on with the wheels alone. The magnetometer is not used, because
 * motors and metal disturb it indoors.
 *
 */

#ifndef ROBOTONE_HARDWARE__IMU_HPP_
#define ROBOTONE_HARDWARE__IMU_HPP_

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <string>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "robotone_hardware/gyro_bias.hpp"

namespace robotone
{
namespace hardware
{
/**
 * @brief Publishes the turning and the acceleration measured by the IMU chip
 *
 */
class Imu : public rclcpp::Node
{
public:
  /**
   * @brief Construct a new Imu object
   *
   * @param name Name of ROS2 node
   * @param options Options of the ROS2 node
   * @throws std::invalid_argument if a setting makes no sense
   */
  explicit Imu(
    const std::string & name, const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  ~Imu() override;

private:
  struct Config
  {
    std::string device;     ///< The I2C bus, for example /dev/i2c-3.
    int64_t address;        ///< Address of the chip on the bus: 0x68, or 0x69 with AD0 high.
    std::string frame_id;   ///< Frame of the chip in the robot description.
    double gyro_noise;      ///< rad/s, what the filter may expect of the turning.
    double accel_noise;     ///< m/s^2, the same for the acceleration.
  };

  /// Throws std::invalid_argument with a clear text if a setting makes no sense.
  void CheckConfig() const;

  /// Reads registers of the chip. Returns false if it does not answer.
  bool Get(uint8_t reg, uint8_t * data, size_t size);

  /// Writes one register of the chip. Returns false if it does not answer.
  bool Set(uint8_t reg, uint8_t value);

  /// Opens and sets up the chip. Returns false if it does not answer.
  bool Start();

  /// 100 times a second: reads the chip, calibrates the gyro and publishes every second reading.
  void Read();

  static constexpr int kMaxFailures = 5;
  static constexpr int kSamples = 2;            ///< read 100 times a second, publish 50
  static constexpr double kMaxStep = 1.0;       ///< rad/s between two samples

  Config config_;  ///< Configuration object to store parameters.
  int file_{-1};
  bool running_{false};
  int failures_{0};
  double last_rate_{0.0};
  unsigned reads_{0};
  std::array<double, 6> sum_{};
  int samples_{0};
  std::chrono::steady_clock::time_point next_try_{}, moved_at_{};
  GyroBias bias_;
  sensor_msgs::msg::Imu message_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr publisher_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace hardware
}  // namespace robotone

#endif  // ROBOTONE_HARDWARE__IMU_HPP_
