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
 * @file imu_node.cpp
 * @brief Reads the MPU-9250, MPU-9255 or MPU-6500 over I2C and publishes /imu/data_raw.
 *
 * Nothing is published before the gyro is calibrated (2 s without moving), or while the chip does
 * not answer: the filter then goes on with the wheels alone. The magnetometer is not used, because
 * motors and metal disturb it indoors.
 */

#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robotone_hardware/gyro_bias.hpp"
#include "sensor_msgs/msg/imu.hpp"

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
// The ranges are those after power on. So a chip that restarts never shows a wrong scale.
constexpr double kGyroScale = M_PI / 180.0 / 131.0;     // 250 degrees per second
constexpr double kAccelScale = 9.80665 / 16384.0;       // 2 g
}  // namespace

class ImuNode : public rclcpp::Node
{
public:
  ImuNode()
  : Node("imu_node")
  {
    device_ = declare_parameter("device", "/dev/i2c-3");
    address_ = declare_parameter("address", 0x68);
    frame_ = declare_parameter("frame_id", "imu_link");
    const double gyro_noise = declare_parameter("gyro_noise", 0.005);       // rad/s
    const double accel_noise = declare_parameter("accel_noise", 0.2);       // m/s^2
    message_.header.frame_id = frame_;
    message_.orientation_covariance[0] = -1.0;                              // it has none
    for (int i : {0, 4, 8}) {
      message_.angular_velocity_covariance[i] = gyro_noise * gyro_noise;
      message_.linear_acceleration_covariance[i] = accel_noise * accel_noise;
    }
    publisher_ = create_publisher<sensor_msgs::msg::Imu>(
      "/imu/data_raw", rclcpp::SensorDataQoS());
    odometry_ = create_subscription<nav_msgs::msg::Odometry>(
      "/diff_drive_controller/odom", rclcpp::SensorDataQoS(),
      [this](const nav_msgs::msg::Odometry & msg) {
        if (std::abs(msg.twist.twist.linear.x) > 0.005 ||
        std::abs(msg.twist.twist.angular.z) > 0.01)
        {
          moved_at_ = std::chrono::steady_clock::now();
        }
      });
    timer_ = create_wall_timer(std::chrono::milliseconds(10), [this]() {read();});
  }

  ~ImuNode() override
  {
    if (file_ >= 0) {
      close(file_);
    }
  }

private:
  bool get(uint8_t reg, uint8_t * data, size_t size)
  {
    return ::write(file_, &reg, 1) == 1 && ::read(file_, data, size) == static_cast<ssize_t>(size);
  }

  bool set(uint8_t reg, uint8_t value)
  {
    const uint8_t data[2] = {reg, value};
    return ::write(file_, data, 2) == 2;
  }

  /// Open and set up the chip. Returns false if it does not answer.
  bool start()
  {
    if (file_ < 0) {
      file_ = open(device_.c_str(), O_RDWR);
      if (file_ >= 0 && ioctl(file_, I2C_SLAVE, address_) < 0) {
        close(file_);
        file_ = -1;
      }
    }
    uint8_t who = 0;
    if (file_ < 0 || !get(kWhoAmI, &who, 1)) {
      return false;
    }
    if (who != 0x70 && who != 0x71 && who != 0x73) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 10000, "Not an MPU-9250, 9255 or 6500: WHO_AM_I is 0x%02x", who);
      return false;
    }
    const bool good = set(kPower, 0x01) && set(kConfig, kFilter41Hz) && set(kGyroConfig, 0) &&
      set(kAccelConfig, 0) && set(kAccelConfig2, kFilter41Hz) && set(kSampleDivider, 9);
    if (good) {
      RCLCPP_INFO(get_logger(), "IMU found (WHO_AM_I 0x%02x)", who);
    }
    return good;
  }

  void read()
  {
    const auto now = std::chrono::steady_clock::now();
    if (!running_) {
      if (now < next_try_) {
        return;
      }
      next_try_ = now + std::chrono::seconds(1);
      running_ = start();
      if (!running_) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 10000, "The IMU does not answer. Check its wires.");
      }
      return;
    }
    std::array<uint8_t, 14> data{};
    bool good = get(kData, data.data(), data.size()) &&
      std::any_of(data.begin(), data.end(), [](uint8_t b) {return b != 0;});
    const auto stamp = this->now();
    if (good && ++reads_ % 20 == 0) {       // the filter is lost if the chip has restarted
      uint8_t filter = 0;
      good = get(kConfig, &filter, 1) && filter == kFilter41Hz;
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
        RCLCPP_WARN(get_logger(), "The IMU stopped or restarted. Check its wires.");
      }
      return;
    }

    const auto value = [&data](size_t i) {
        return static_cast<double>(static_cast<int16_t>(data[2 * i] << 8 | data[2 * i + 1]));
      };
    const GyroBias::Vector rate{
      value(4) * kGyroScale, value(5) * kGyroScale, value(6) * kGyroScale};
    // A bad contact can also change single bits. No real motion changes this fast.
    if (std::abs(rate[2] - last_rate_) > kMaxStep && ++failures_ < kMaxFailures) {
      return;
    }
    last_rate_ = rate[2];
    failures_ = 0;
    const bool first = !bias_.ready();
    if (bias_.add(rate, now - moved_at_ > std::chrono::milliseconds(500)) && first) {
      const auto & b = bias_.bias();
      RCLCPP_INFO(
        get_logger(), "Gyro calibrated: %.4f %.4f %.4f rad/s taken off", b[0], b[1], b[2]);
    }
    if (!bias_.ready()) {
      return;
    }
    // Publish the mean of two samples: less work for the filter, and no turning gets lost.
    for (size_t i = 0; i < 3; ++i) {
      sum_[i] += rate[i] - bias_.bias()[i];
      sum_[i + 3] += value(i) * kAccelScale;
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

  static constexpr int kMaxFailures = 5;
  static constexpr int kSamples = 2;            ///< read 100 times a second, publish 50
  static constexpr double kMaxStep = 1.0;       ///< rad/s between two samples

  std::string device_, frame_;
  int64_t address_{0x68};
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

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<robotone::hardware::ImuNode>());
  rclcpp::shutdown();
  return 0;
}
