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
 * @file gyro_bias.hpp
 * @brief Learns what the gyro shows while the robot stands still, to subtract it. No ROS here.
 */

#ifndef ROBOTONE_HARDWARE__GYRO_BIAS_HPP_
#define ROBOTONE_HARDWARE__GYRO_BIAS_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

namespace robotone
{
namespace hardware
{

/// All values in rad/s.
class GyroBias
{
public:
  using Vector = std::array<double, 3>;

  static constexpr std::size_t kWindow = 200;       ///< samples for one measurement
  static constexpr double kMaxNoise = 0.01;         ///< more than this: somebody moves him
  static constexpr double kMaxFirst = 0.2;          ///< a larger first value cannot be a bias
  static constexpr double kMaxChange = 0.02;        ///< temperature changes it only a little
  static constexpr double kBlend = 0.3;             ///< weight of a new measurement

  /// Add one sample. still: the wheels do not turn. Returns true when the bias has changed.
  bool add(const Vector & rate, bool still)
  {
    if (!still) {
      clear();
      return false;
    }
    for (std::size_t i = 0; i < 3; ++i) {
      sum_[i] += rate[i];
      squares_[i] += rate[i] * rate[i];
    }
    if (++count_ < kWindow) {
      return false;
    }
    Vector mean{};
    bool good = true;
    for (std::size_t i = 0; i < 3; ++i) {
      mean[i] = sum_[i] / kWindow;
      const double variance = std::max(0.0, squares_[i] / kWindow - mean[i] * mean[i]);
      const double change = std::abs(mean[i] - bias_[i]);
      good = good && std::sqrt(variance) < kMaxNoise && change < (ready_ ? kMaxChange : kMaxFirst);
    }
    clear();
    if (!good) {
      return false;
    }
    for (std::size_t i = 0; i < 3; ++i) {
      bias_[i] += (ready_ ? kBlend : 1.0) * (mean[i] - bias_[i]);
    }
    ready_ = true;
    return true;
  }

  bool ready() const {return ready_;}
  const Vector & bias() const {return bias_;}

private:
  void clear()
  {
    sum_ = squares_ = Vector{};
    count_ = 0;
  }

  Vector sum_{}, squares_{}, bias_{};
  std::size_t count_{0};
  bool ready_{false};
};

}  // namespace hardware
}  // namespace robotone

#endif  // ROBOTONE_HARDWARE__GYRO_BIAS_HPP_
