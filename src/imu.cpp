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
 * @file imu.cpp
 * @version 0.1.0
 * @date 2026-12-21
 * @brief Implementation of the Imu ROS 2 node, which reads the IMU chip and publishes
 * /imu/data_raw.
 *
 */

#include "robotone_hardware/imu.hpp"

#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <cmath>
#include <stdexcept>

#include "robotone_hardware/imu_sample.hpp"

namespace robotone
{
namespace hardware
{
namespace
{
constexpr uint8_t kSampleDivider = 0x19;
constexpr uint8_t kConfig = 0x1A;
constexpr uint8_t kGyroConfig = 0x1B;
constexpr uint8_t kAccelConfig = 0x1C;
constexpr uint8_t kAccelConfig2 = 0x1D;
constexpr uint8_t kData = 0x3B;
constexpr uint8_t kPower = 0x6B;
constexpr uint8_t kWhoAmI = 0x75;

constexpr uint8_t kFilter41Hz = 0x03;
constexpr int kLogPeriod = 10000;       ///< Milliseconds between two equal warnings
}  // namespace

Imu::Imu(const std::string & name, const rclcpp::NodeOptions & options)
: rclcpp::Node(name, options)
{
  config_.device = this->declare_parameter<std::string>("device", "/dev/i2c-3");
  config_.address = this->declare_parameter<int64_t>("address", 0x68);
  config_.frame_id = this->declare_parameter<std::string>("frame_id", "imu_link");
  config_.gyro_noise = this->declare_parameter<double>("gyro_noise", 0.005);
  config_.accel_noise = this->declare_parameter<double>("accel_noise", 0.2);
  CheckConfig();

  message_.header.frame_id = config_.frame_id;
  message_.orientation_covariance[0] = -1.0;                              // it has none
  for (int i : {0, 4, 8}) {
    message_.angular_velocity_covariance[i] = config_.gyro_noise * config_.gyro_noise;
    message_.linear_acceleration_covariance[i] = config_.accel_noise * config_.accel_noise;
  }
  publisher_ = this->create_publisher<sensor_msgs::msg::Imu>(
    "/imu/data_raw", rclcpp::SensorDataQoS());
  odometry_ = this->create_subscription<nav_msgs::msg::Odometry>(
    "/diff_drive_controller/odom", rclcpp::SensorDataQoS(),
    [this](const nav_msgs::msg::Odometry & msg) {
      if (std::abs(msg.twist.twist.linear.x) > 0.005 ||
      std::abs(msg.twist.twist.angular.z) > 0.01)
      {
        moved_at_ = std::chrono::steady_clock::now();
      }
    });
  timer_ = this->create_wall_timer(std::chrono::milliseconds(10), [this]() {Read();});
}

Imu::~Imu()
{
  if (file_ >= 0) {
    close(file_);
  }
}

void Imu::CheckConfig() const
{
  if (config_.device.empty()) {
    throw std::invalid_argument("device must name the I2C bus, for example /dev/i2c-3");
  }
  // The addresses I2C leaves for chips.
  if (config_.address < 0x08 || config_.address > 0x77) {
    throw std::invalid_argument(
            "address must be 8 to 119 (the chip has 104 or 105), got " +
            std::to_string(config_.address));
  }
  if (config_.frame_id.empty()) {
    throw std::invalid_argument("frame_id must not be empty");
  }
  if (!(config_.gyro_noise > 0.0) || !(config_.accel_noise > 0.0)) {
    throw std::invalid_argument("gyro_noise and accel_noise must be more than 0");
  }
}

bool Imu::Get(uint8_t reg, uint8_t * data, size_t size)
{
  return ::write(file_, &reg, 1) == 1 && ::read(file_, data, size) == static_cast<ssize_t>(size);
}

bool Imu::Set(uint8_t reg, uint8_t value)
{
  const uint8_t data[2] = {reg, value};
  return ::write(file_, data, 2) == 2;
}

bool Imu::Start()
{
  if (file_ < 0) {
    file_ = open(config_.device.c_str(), O_RDWR);
    if (file_ >= 0 && ioctl(file_, I2C_SLAVE, config_.address) < 0) {
      close(file_);
      file_ = -1;
    }
  }
  uint8_t who = 0;
  if (file_ < 0 || !Get(kWhoAmI, &who, 1)) {
    return false;
  }
  if (who != 0x70 && who != 0x71 && who != 0x73) {
    RCLCPP_ERROR_THROTTLE(
      this->get_logger(), *this->get_clock(), kLogPeriod,
      "Not an MPU-9250, 9255 or 6500: WHO_AM_I is 0x%02x", who);
    return false;
  }
  const bool good = Set(kPower, 0x01) && Set(kConfig, kFilter41Hz) && Set(kGyroConfig, 0) &&
    Set(kAccelConfig, 0) && Set(kAccelConfig2, kFilter41Hz) && Set(kSampleDivider, 9);
  if (good) {
    RCLCPP_INFO(this->get_logger(), "IMU found (WHO_AM_I 0x%02x)", who);
  }
  return good;
}

void Imu::Read()
{
  const auto now = std::chrono::steady_clock::now();
  if (!running_) {
    if (now < next_try_) {
      return;
    }
    next_try_ = now + std::chrono::seconds(1);
    running_ = Start();
    if (!running_) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), kLogPeriod,
        "The IMU does not answer. Check its wires.");
    }
    return;
  }
  ImuData data{};
  bool good = Get(kData, data.data(), data.size()) && HasData(data);
  const auto stamp = this->now();
  if (good && ++reads_ % 20 == 0) {       // the filter is lost if the chip has restarted
    uint8_t filter = 0;
    good = Get(kConfig, &filter, 1) && filter == kFilter41Hz;
    if (!good) {
      failures_ = kMaxFailures;
    }
  }
  if (!good) {
    if (++failures_ >= kMaxFailures) {
      running_ = false;
      failures_ = 0;
      sum_ = {};
      samples_ = 0;
      RCLCPP_WARN(this->get_logger(), "The IMU stopped or restarted. Check its wires.");
    }
    return;
  }

  const ImuSample sample = DecodeImu(data);
  // A bad contact can also change single bits. No real motion changes this fast.
  if (std::abs(sample.rate[2] - last_rate_) > kMaxStep && ++failures_ < kMaxFailures) {
    return;
  }
  last_rate_ = sample.rate[2];
  failures_ = 0;
  const bool first = !bias_.ready();
  if (bias_.add(sample.rate, now - moved_at_ > std::chrono::milliseconds(500)) && first) {
    const auto & b = bias_.bias();
    RCLCPP_INFO(
      this->get_logger(), "Gyro calibrated: %.4f %.4f %.4f rad/s taken off", b[0], b[1], b[2]);
  }
  if (!bias_.ready()) {
    return;
  }
  // Publish the mean of two samples: less work for the filter, and no turning gets lost.
  for (size_t i = 0; i < 3; ++i) {
    sum_[i] += sample.rate[i] - bias_.bias()[i];
    sum_[i + 3] += sample.acceleration[i];
  }
  if (++samples_ < kSamples) {
    return;
  }
  message_.header.stamp = stamp;
  message_.angular_velocity.x = sum_[0] / samples_;
  message_.angular_velocity.y = sum_[1] / samples_;
  message_.angular_velocity.z = sum_[2] / samples_;
  message_.linear_acceleration.x = sum_[3] / samples_;
  message_.linear_acceleration.y = sum_[4] / samples_;
  message_.linear_acceleration.z = sum_[5] / samples_;
  publisher_->publish(message_);
  sum_ = {};
  samples_ = 0;
}

}  // namespace hardware
}  // namespace robotone
