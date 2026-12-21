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
 * @file test_imu_sample.cpp
 * @version 0.1.0
 * @date 2026-12-21
 * @brief Tests for the numbers read from the data bytes of the IMU chip.
 *
 */

#include <gtest/gtest.h>

#include <cmath>

#include "robotone_hardware/imu_sample.hpp"

using robotone::hardware::DecodeImu;
using robotone::hardware::HasData;
using robotone::hardware::ImuData;

TEST(ImuSample, StandingStillShowsGravityAndNoTurning)
{
  // 16384 counts are 1 g at the range of 2 g.
  const ImuData data{0, 0, 0, 0, 0x40, 0x00, 0x0B, 0xB8, 0, 0, 0, 0, 0, 0};
  const auto sample = DecodeImu(data);
  EXPECT_DOUBLE_EQ(sample.acceleration[0], 0.0);
  EXPECT_DOUBLE_EQ(sample.acceleration[1], 0.0);
  EXPECT_DOUBLE_EQ(sample.acceleration[2], 9.80665);
  for (double rate : sample.rate) {
    EXPECT_DOUBLE_EQ(rate, 0.0);        // the temperature in between is not a rate
  }
}

TEST(ImuSample, TurningInRadiansPerSecond)
{
  // 131 counts are 1 degree per second at the range of 250.
  ImuData data{};
  data[8] = 0x00; data[9] = 131;        // x: 1 degree/s
  data[10] = 0xFF; data[11] = 0x7D;     // y: -131
  data[12] = 0x33; data[13] = 0x2C;     // z: 13100, 100 degrees/s
  const auto sample = DecodeImu(data);
  EXPECT_NEAR(sample.rate[0], M_PI / 180.0, 1e-12);
  EXPECT_NEAR(sample.rate[1], -M_PI / 180.0, 1e-12);
  EXPECT_NEAR(sample.rate[2], 100.0 * M_PI / 180.0, 1e-12);
}

TEST(ImuSample, NegativeAndFullScale)
{
  ImuData data{};
  data[0] = 0x80; data[1] = 0x00;       // the most negative number
  data[2] = 0x7F; data[3] = 0xFF;       // the most positive
  data[4] = 0xC0; data[5] = 0x00;       // -1 g
  const auto sample = DecodeImu(data);
  EXPECT_DOUBLE_EQ(sample.acceleration[0], -2.0 * 9.80665);
  EXPECT_NEAR(sample.acceleration[1], 2.0 * 9.80665, 1e-3);
  EXPECT_DOUBLE_EQ(sample.acceleration[2], -9.80665);
}

TEST(ImuSample, OnlyZerosIsNoData)
{
  ImuData data{};
  EXPECT_FALSE(HasData(data));
  data[13] = 1;
  EXPECT_TRUE(HasData(data));
}
