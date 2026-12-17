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
 * @file wheel_guard.hpp
 * @version 0.2.0
 * @date 2026-12-16
 * @brief Position error limit ("following error") for the wheels of one side.
 *
 * At every clock it calculates the positions the wheels may have by now and compares them with the
 * encoder. The calculation uses the commanded speed of every clock, so it contains the acceleration
 * ramps of the controller, once for the fastest and once for the slowest healthy motor. Between
 * these two positions everything is fine; the band opens during the ramps and closes at rest. If
 * the wheels are further outside than a limit, they do not do what they are told: a
 * swapped encoder or motor wire (the RoboClaw's speed control then runs away, and a command of
 * zero does not stop it), a broken encoder wire, a blocked wheel or a broken belt. There is no
 * timer: the faster a wheel goes wrong, the sooner the limit is reached.
 *
 * The guard only judges; the caller switches the motors off.
 */

#ifndef ROBOTONE_HARDWARE__WHEEL_GUARD_HPP_
#define ROBOTONE_HARDWARE__WHEEL_GUARD_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

namespace robotone
{
namespace hardware
{

/// Watches the wheels of one side. All angles in wheel rad, speeds in wheel rad/s.
class WheelGuard
{
public:
  struct Config
  {
    /// Largest allowed distance of the measured position from the calculated band.
    double max_error{0.5};
    /// How soon a healthy motor follows a new speed (time until 63 %): the fastest and the slowest.
    double response_min{0.0};
    double response_max{0.15};
    /// A healthy wheel is never exactly as fast as commanded, and over a long drive this would
    /// add up. So for every rad turned the commanded way, this much of the error is forgiven.
    /// A wheel that stands still, turns the wrong way or moves without command gets nothing.
    double tolerance{0.25};
  };

  WheelGuard() = default;
  explicit WheelGuard(const Config & config) : config_(config) {}

  void reset()
  {
    speed_ = ahead_ = {0.0, 0.0};
    command_ = turned_ = 0.0;
  }

  /// The wheels were commanded to turn with this speed for dt seconds.
  void commanded(double speed, double dt)
  {
    if (dt > 0.0 && std::isfinite(speed)) {
      command_ = speed;
      const std::array<double, 2> response{{config_.response_min, config_.response_max}};
      for (size_t i = 0; i < 2; ++i) {
        const double before = speed_[i];
        speed_[i] += (speed - speed_[i]) * dt / (response[i] + dt);
        ahead_[i] += 0.5 * (before + speed_[i]) * dt;
      }
    }
  }

  /// The encoder says the wheels turned by this angle. Returns false if the error is too large.
  bool measured(double angle)
  {
    if (!std::isfinite(angle)) {
      return true;
    }
    for (double & ahead : ahead_) {
      ahead -= angle;
    }
    turned_ = 0.8 * turned_ + angle;  // about the last 5 readings, only to describe the fault
    if (angle * speed_[0] > 0.0 || angle * speed_[1] > 0.0) {
      const double outside = error();
      const double forgiven = std::copysign(
        std::min(std::fabs(outside), config_.tolerance * std::fabs(angle)), outside);
      for (double & ahead : ahead_) {
        ahead -= forgiven;
      }
    }
    return std::fabs(error()) <= config_.max_error;
  }

  /// How far the wheels are outside the band, in rad: 0 inside, > 0 behind, < 0 ahead of it
  /// (for a wheel turning forwards).
  double error() const
  {
    const auto [low, high] = std::minmax(ahead_[0], ahead_[1]);
    return low > 0.0 ? low : std::min(high, 0.0);
  }

  /// What the wheels do wrong, for people.
  const char * describe() const
  {
    if (std::fabs(command_) < 1e-3) {
      return "turn without a command";
    }
    if (std::fabs(turned_) < 0.01) {
      return "do not move although they should";
    }
    if (turned_ * command_ < 0.0) {
      return "turn the wrong way";
    }
    return error() * command_ > 0.0 ? "are too slow" : "are too fast";
  }

private:
  Config config_;
  // For the fastest and the slowest healthy motor:
  std::array<double, 2> speed_{{0.0, 0.0}};  ///< The speed it has by now.
  std::array<double, 2> ahead_{{0.0, 0.0}};  ///< Its position minus the measured one.
  double command_{0.0};  ///< Last commanded speed.
  double turned_{0.0};   ///< Recent measured movement.
};

}  // namespace hardware
}  // namespace robotone

#endif  // ROBOTONE_HARDWARE__WHEEL_GUARD_HPP_
