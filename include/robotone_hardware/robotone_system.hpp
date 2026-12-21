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
 * @file robotone_system.hpp
 * @version 0.1.0
 * @date 2026-12-14
 * @brief ros2_control system interface that drives RobotOne's wheels through a RoboClaw.
 *
 * The robot is skid steer: the left wheels share RoboClaw channel `left_channel` and the right
 * wheels share the other channel. Every joint must declare a velocity command interface and
 * position + velocity state interfaces. All joints on one side receive the same state.
 *
 * Control modes:
 *  - duty:     open loop PWM, no encoders required. Velocity = command / max_wheel_velocity.
 *              Reported states are the commanded values (an estimate, not a measurement).
 *  - velocity: closed loop speed (command 37). Needs encoders and the RoboClaw velocity PID
 *              tuned in Motion Studio. States are measured from the encoder counters.
 *
 * In velocity mode a WheelGuard per side compares the commanded with the measured wheel
 * position. If the difference is larger than `max_position_error`, both motors are switched off
 * and stay off (/motor_fault, latched) until the service /reset_motor_fault is called. The
 * current differences are on /wheel_position_error (left, right).
 */

#ifndef ROBOTONE_HARDWARE__ROBOTONE_SYSTEM_HPP_
#define ROBOTONE_HARDWARE__ROBOTONE_SYSTEM_HPP_

#include <array>
#include <atomic>
#include <cstdint>
#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "robotone_hardware/roboclaw_serial.hpp"
#include "robotone_hardware/wheel_guard.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace robotone
{
namespace hardware
{

class RobotoneSystem : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(RobotoneSystem)

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;

  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_shutdown(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_error(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  enum class ControlMode { kDuty, kVelocity };
  enum Side : size_t { kLeft = 0, kRight = 1 };

  struct Config
  {
    std::string serial_port;
    int baud_rate{115200};
    uint8_t address{0x80};
    int timeout_ms{20};
    ControlMode mode{ControlMode::kDuty};
    double encoder_counts_per_rev{0.0};  ///< Quadrature counts per wheel revolution.
    double max_wheel_velocity{0.0};      ///< Wheel rad/s at 100% duty (duty mode).
    double max_duty{1.0};                ///< Duty limit 0..1 (duty mode).
    int left_channel{1};                 ///< RoboClaw channel (1 or 2) driving the left side.
    std::array<bool, 2> invert{{false, false}};
    double serial_timeout_s{0.5};    ///< RoboClaw stops the motors after this silence.
    int max_consecutive_errors{10};  ///< Communication failures tolerated before ERROR.
    double status_period_s{1.0};     ///< How often status and battery are polled.
    WheelGuard::Config guard;        ///< Position error limit (velocity mode); 0 = no guard.
  };

  struct Joint
  {
    std::string name;
    Side side;
  };

  bool parse_config();
  bool stop_motors();
  bool record_comm_failure(int & counter, const char * what);
  void poll_status(const rclcpp::Time & time);
  bool guarded() const
  {
    return config_.mode == ControlMode::kVelocity && config_.guard.max_error > 0.0;
  }
  /// Check the position error of both sides; switches the motors off if it is too large.
  void watch_wheels(const std::array<double, 2> & turned);
  void publish_fault();
  /// Leave the fault state if this was asked for and nothing commands or moves the robot.
  void handle_reset_request(bool commanded);
  /// Map per side values to RoboClaw (M1, M2) order and back.
  size_t channel_index(Side side) const;

  Config config_;
  std::vector<Joint> joints_;
  RoboclawSerial roboclaw_;

  std::array<double, 2> position_{{0.0, 0.0}};  ///< rad, per side
  std::array<double, 2> velocity_{{0.0, 0.0}};  ///< rad/s, per side
  std::array<double, 2> command_{{0.0, 0.0}};   ///< rad/s, per side (last sent)
  std::array<double, 2> max_velocity_{{0.0, 0.0}};  ///< rad/s, per side, from the QPPS setting
  std::array<int32_t, 2> last_counts_{{0, 0}};  ///< per RoboClaw channel (M1, M2)
  bool have_counts_{false};
  double since_counts_s_{0.0};  ///< Seconds since the last good encoder reading.
  int read_errors_{0};   ///< Consecutive failed reads.
  int write_errors_{0};  ///< Consecutive failed writes.
  uint32_t last_status_{0};
  std::array<WheelGuard, 2> guards_;        ///< per side
  std::string fault_;                       ///< Why the motors are off, empty if all is well.
  std::atomic<bool> reset_requested_{false};
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr fault_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr error_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_service_;
  double last_status_poll_s_{-1.0e9};  ///< Time of the last status poll, seconds.
};

}  // namespace hardware
}  // namespace robotone

#endif  // ROBOTONE_HARDWARE__ROBOTONE_SYSTEM_HPP_
