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
 * @file test_wheel_guard.cpp
 * @brief The guard must see every way a wheel can disobey, and leave a healthy robot alone.
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <string>

#include "robotone_hardware/wheel_guard.hpp"

using robotone::hardware::WheelGuard;

namespace
{
constexpr double kDt = 0.02;
using Speed = std::function<double(double)>;

struct Result
{
  bool fault{false};
  std::string text;
  double turned{0.0};  ///< How far the wheel really turned before the guard saw it.
  double peak{0.0};    ///< Largest position error.
};

/// Run the commanded speed and the speed seen by the encoder through the guard.
Result run(const Speed & command, const Speed & encoder, double seconds)
{
  WheelGuard guard;
  Result result;
  for (double t = 0.0; t < seconds; t += kDt) {
    guard.commanded(command(t), kDt);
    const double angle = encoder(t) * kDt;
    const bool fine = guard.measured(angle);
    result.turned += std::fabs(angle);
    result.peak = std::max(result.peak, std::fabs(guard.error()));
    if (!fine) {
      result.fault = true;
      result.text = guard.describe();
      break;
    }
  }
  return result;
}

Speed constant(double value)
{
  return [value](double) { return value; };
}
}  // namespace

TEST(WheelGuard, RunawayWithoutCommand)  // 2026-12-16: command 0, the encoder said -11.6 rad/s
{
  const auto result =
    run(constant(0.0), [](double t) { return -std::min(11.6, 60.0 * t); }, 5.0);
  EXPECT_TRUE(result.fault);
  EXPECT_EQ(result.text, "turn without a command");
  EXPECT_LT(result.turned, 0.8);
}

TEST(WheelGuard, SameDistanceAtEverySpeed)
{
  for (double speed : {0.3, 1.0, 3.0, 6.0}) {
    const auto wrong_way = run(constant(speed), constant(-speed), 10.0);
    EXPECT_TRUE(wrong_way.fault);
    EXPECT_EQ(wrong_way.text, "turn the wrong way");
    EXPECT_LT(wrong_way.turned, 0.6);

    const auto blocked = run(constant(-speed), constant(0.0), 10.0);
    EXPECT_TRUE(blocked.fault);
    EXPECT_EQ(blocked.text, "do not move although they should");
  }
}

TEST(WheelGuard, DeadEncoderIsFoundSoon)
{
  // 0.15 m/s. The expected position passes the limit after 0.2 s plus the response of the slowest
  // motor.
  WheelGuard guard;
  double t = 0.0;
  do {
    t += kDt;
    guard.commanded(2.5, kDt);
  } while (guard.measured(0.0) && t < 5.0);
  EXPECT_LT(t, 0.4);
}

TEST(WheelGuard, MuchTooFastOrTooSlow)
{
  EXPECT_EQ(run(constant(2.0), constant(6.0), 20.0).text, "are too fast");
  EXPECT_EQ(run(constant(4.0), constant(2.0), 20.0).text, "are too slow");
}

TEST(WheelGuard, SmallSpeedErrorDoesNotAddUp)
{
  for (double ratio : {0.85, 0.95, 1.05, 1.2}) {
    EXPECT_FALSE(run(constant(4.0), constant(4.0 * ratio), 600.0).fault) << ratio;
  }
}

TEST(WheelGuard, HealthyDriveWithNoiseAndLag)
{
  // Full speed forwards, full speed back, stop: limited to 1 m/s^2 like the controller, the wheel
  // follows 0.1 s later and the speed jumps by +-1 rad/s.
  const auto command = [](double t) {
    const double target = t < 2.0 ? 5.8 : t < 4.0 ? -5.8 : 0.0;
    const double from = t < 2.0 ? 0.0 : t < 4.0 ? 5.8 : -5.8;
    const double since = t - (t < 2.0 ? 0.0 : t < 4.0 ? 2.0 : 4.0);
    const double step = 16.7 * since;
    return target > from ? std::min(target, from + step) : std::max(target, from - step);
  };
  int n = 0;
  const auto encoder = [&](double t) {
    return (t > 0.1 ? command(t - 0.1) : 0.0) + (++n % 2 ? 1.0 : -1.0);
  };
  const auto result = run(command, encoder, 8.0);
  EXPECT_FALSE(result.fault);
  EXPECT_LT(result.peak, 0.35);
}

TEST(WheelGuard, StartingAndStoppingIsNoFault)
{
  // Full speed, reverse, stop, with the ramps of the controller (driving and turning together:
  // 30 rad/s^2) and without any ramp (the controller is switched off while driving).
  for (double ramp : {16.7, 30.0, 1e6}) {
    for (double response : {0.02, 0.05, 0.1, 0.15}) {
      for (int late : {0, 1}) {  // clocks until the motor gets the command
        WheelGuard guard;
        double command = 0.0, previous = 0.0, speed = 0.0, peak = 0.0;
        for (int i = 0; i < 400; ++i) {
          const double target =
            i < 100 ? 6.6 : i < 200 ? -6.6 : i < 300 ? 0.0 : i < 320 ? 6.6 : 0.0;
          previous = command;
          command += std::clamp(target - command, -ramp * kDt, ramp * kDt);
          guard.commanded(command, kDt);
          double angle = 0.0;
          for (int k = 0; k < 20; ++k) {
            speed += ((late ? previous : command) - speed) * (kDt / 20) / response;
            angle += speed * kDt / 20;
          }
          EXPECT_TRUE(guard.measured(angle));
          peak = std::max(peak, std::fabs(guard.error()));
        }
        EXPECT_LT(peak, 0.3) << "ramp " << ramp << " response " << response << " late " << late;
      }
    }
  }
}
