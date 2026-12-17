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
 * @file test_gyro_bias.cpp
 * @brief Tests for the calibration of the gyro.
 */

#include <gtest/gtest.h>

#include "robotone_hardware/gyro_bias.hpp"

using robotone::hardware::GyroBias;

namespace
{
/// Feed one window of samples with a little noise.
bool feed(GyroBias & bias, double z, double noise = 0.002, bool still = true)
{
  bool changed = false;
  for (size_t i = 0; i < GyroBias::kWindow; ++i) {
    changed = bias.add({0.0, 0.0, z + (i % 2 ? noise : -noise)}, still) || changed;
  }
  return changed;
}
}  // namespace

TEST(GyroBias, LearnsWhileStandingStill)
{
  GyroBias bias;
  EXPECT_FALSE(bias.ready());
  EXPECT_TRUE(feed(bias, 0.01));
  EXPECT_TRUE(bias.ready());
  EXPECT_NEAR(bias.bias()[2], 0.01, 1e-9);
  EXPECT_TRUE(feed(bias, 0.012));                 // it gets warm
  EXPECT_NEAR(bias.bias()[2], 0.0106, 1e-9);
}

TEST(GyroBias, NeverLearnsMotion)
{
  GyroBias bias;
  EXPECT_FALSE(feed(bias, 0.01, 0.002, false));   // the wheels turn
  EXPECT_FALSE(feed(bias, 0.01, 0.05));           // somebody shakes him
  EXPECT_FALSE(feed(bias, 0.5));                  // somebody turns him
  EXPECT_FALSE(bias.ready());
  EXPECT_TRUE(feed(bias, 0.01));
  EXPECT_FALSE(feed(bias, 0.1));                  // carried around slowly
  EXPECT_NEAR(bias.bias()[2], 0.01, 1e-9);
}
