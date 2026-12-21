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
 * @file imu_sample.hpp
 * @version 0.1.0
 * @date 2026-12-21
 * @brief Turns the 14 data bytes of an MPU-9250, MPU-9255 or MPU-6500 into numbers. No ROS here.
 *
 */

#ifndef ROBOTONE_HARDWARE__IMU_SAMPLE_HPP_
#define ROBOTONE_HARDWARE__IMU_SAMPLE_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace robotone
{
namespace hardware
{
/// The data registers 0x3B to 0x48: acceleration, temperature, turning; each x y z, high byte
/// first.
using ImuData = std::array<uint8_t, 14>;

// The ranges are those after power on. So a chip that restarts never shows a wrong scale.
constexpr double kGyroScale = M_PI / 180.0 / 131.0;     ///< rad/s per count, range 250 degrees/s
constexpr double kAccelScale = 9.80665 / 16384.0;       ///< m/s^2 per count, range 2 g

/// One reading of the chip, in its own frame.
struct ImuSample
{
  std::array<double, 3> rate{};           ///< rad/s
  std::array<double, 3> acceleration{};   ///< m/s^2
};

/// True if the chip sent something: a chip that lost its power answers with zeros only.
inline bool HasData(const ImuData & data)
{
  return std::any_of(data.begin(), data.end(), [](uint8_t byte) {return byte != 0;});
}

/// The numbers in the data bytes.
inline ImuSample DecodeImu(const ImuData & data)
{
  const auto value = [&data](size_t i) {
      return static_cast<double>(static_cast<int16_t>(data[2 * i] << 8 | data[2 * i + 1]));
    };
  ImuSample sample;
  for (size_t i = 0; i < 3; ++i) {
    sample.acceleration[i] = value(i) * kAccelScale;
    sample.rate[i] = value(i + 4) * kGyroScale;     // value 3 is the temperature
  }
  return sample;
}

}  // namespace hardware
}  // namespace robotone

#endif  // ROBOTONE_HARDWARE__IMU_SAMPLE_HPP_
