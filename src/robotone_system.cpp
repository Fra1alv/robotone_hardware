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
 * @file robotone_system.cpp
 * @version 0.1.0
 * @date 2026-12-14
 * @brief ros2_control system interface that drives RobotOne's wheels through a RoboClaw.
 */

#include "robotone_hardware/robotone_system.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <sstream>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace robotone
{
namespace hardware
{
namespace
{
using hardware_interface::CallbackReturn;
using hardware_interface::HW_IF_POSITION;
using hardware_interface::HW_IF_VELOCITY;
using hardware_interface::return_type;

constexpr double kTwoPi = 2.0 * M_PI;
constexpr int kThrottleMs = 2000;

std::string get_param(
  const std::unordered_map<std::string, std::string> & params, const std::string & key,
  const std::string & fallback)
{
  const auto it = params.find(key);
  return it == params.end() ? fallback : it->second;
}

bool to_bool(const std::string & value)
{
  std::string lower = value;
  std::transform(lower.begin(), lower.end(), lower.begin(), ::tolower);
  return lower == "true" || lower == "1" || lower == "yes";
}

std::string describe_status(uint32_t status)
{
  namespace s = roboclaw_status;
  static const std::vector<std::pair<uint32_t, const char *>> flags = {
    {s::kEStop, "E-stop"},
    {s::kTemperatureError, "over temperature"},
    {s::kTemperature2Error, "over temperature 2"},
    {s::kLogicBatteryHigh, "logic battery high"},
    {s::kLogicBatteryLow, "logic battery low"},
    {s::kMotor1Fault, "M1 driver fault"},
    {s::kMotor2Fault, "M2 driver fault"},
    {s::kMotor1Speed, "M1 speed error"},
    {s::kMotor2Speed, "M2 speed error"},
    {s::kMotor1Position, "M1 position error"},
    {s::kMotor2Position, "M2 position error"},
    {s::kMotor1Current, "M1 current fault"},
    {s::kMotor2Current, "M2 current fault"},
    {s::kOverCurrent1, "M1 over current"},
    {s::kOverCurrent2, "M2 over current"},
    {s::kMainBatteryHigh, "main battery high"},
    {s::kMainBatteryLow, "main battery low"},
    {s::kTemperatureWarning, "temperature warning"},
    {s::kTemperature2Warning, "temperature 2 warning"},
    {s::kS4Limit, "S4 limit switch"},
    {s::kS5Limit, "S5 limit switch"},
    {s::kIdleMotor1, "M1 idle"},
    {s::kIdleMotor2, "M2 idle"},
    {s::kReset, "controller was reset"},
    {s::kOverRegen1, "M1 over regen"},
    {s::kOverRegen2, "M2 over regen"},
  };
  std::ostringstream text;
  uint32_t known = 0;
  for (const auto & [mask, name] : flags) {
    known |= mask;
    if (status & mask) {
      text << (text.tellp() > 0 ? ", " : "") << name;
    }
  }
  if (status & ~known) {
    char unknown[32];
    std::snprintf(unknown, sizeof(unknown), "undocumented bits 0x%08X", status & ~known);
    text << (text.tellp() > 0 ? ", " : "") << unknown;
  }
  return text.str();
}
}  // namespace

CallbackReturn RobotoneSystem::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (SystemInterface::on_init(params) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  if (!parse_config()) {
    return CallbackReturn::ERROR;
  }

  for (const auto & joint : info_.joints) {
    if (
      joint.command_interfaces.size() != 1 ||
      joint.command_interfaces[0].name != HW_IF_VELOCITY) {
      RCLCPP_FATAL(
        get_logger(), "Joint '%s' needs exactly one '%s' command interface.", joint.name.c_str(),
        HW_IF_VELOCITY);
      return CallbackReturn::ERROR;
    }
    bool has_position = false;
    bool has_velocity = false;
    for (const auto & state : joint.state_interfaces) {
      has_position |= state.name == HW_IF_POSITION;
      has_velocity |= state.name == HW_IF_VELOCITY;
    }
    if (!has_position || !has_velocity || joint.state_interfaces.size() != 2) {
      RCLCPP_FATAL(
        get_logger(), "Joint '%s' needs exactly the '%s' and '%s' state interfaces.",
        joint.name.c_str(), HW_IF_POSITION, HW_IF_VELOCITY);
      return CallbackReturn::ERROR;
    }

    // Side: explicit <param name="side"> on the joint, otherwise inferred from the joint name.
    std::string side = get_param(joint.parameters, "side", "");
    if (side.empty()) {
      const bool left = joint.name.find("left") != std::string::npos;
      const bool right = joint.name.find("right") != std::string::npos;
      side = left == right ? "" : (left ? "left" : "right");
    }
    if (side != "left" && side != "right") {
      RCLCPP_FATAL(
        get_logger(),
        "Cannot tell which side joint '%s' is on. Add <param name=\"side\">left</param> or "
        "right to the joint.",
        joint.name.c_str());
      return CallbackReturn::ERROR;
    }
    joints_.push_back({joint.name, side == "left" ? kLeft : kRight});
  }

  for (Side side : {kLeft, kRight}) {
    const bool found = std::any_of(
      joints_.begin(), joints_.end(), [side](const Joint & j) { return j.side == side; });
    if (!found) {
      RCLCPP_FATAL(
        get_logger(), "No %s wheel joint defined.", side == kLeft ? "left" : "right");
      return CallbackReturn::ERROR;
    }
  }
  return CallbackReturn::SUCCESS;
}

bool RobotoneSystem::parse_config()
{
  const auto & p = info_.hardware_parameters;
  try {
    config_.serial_port = get_param(p, "serial_port", "");
    config_.baud_rate = std::stoi(get_param(p, "baud_rate", "115200"));
    const uint64_t address = std::stoull(get_param(p, "address", "0x80"), nullptr, 0);
    config_.timeout_ms = std::stoi(get_param(p, "timeout_ms", "20"));
    const std::string mode = get_param(p, "control_mode", "duty");
    config_.encoder_counts_per_rev = std::stod(get_param(p, "encoder_counts_per_rev", "0"));
    config_.max_wheel_velocity = std::stod(get_param(p, "max_wheel_velocity", "0"));
    config_.max_duty = std::stod(get_param(p, "max_duty", "1.0"));
    config_.left_channel = std::stoi(get_param(p, "left_channel", "1"));
    config_.invert[kLeft] = to_bool(get_param(p, "invert_left", "false"));
    config_.invert[kRight] = to_bool(get_param(p, "invert_right", "false"));
    config_.serial_timeout_s = std::stod(get_param(p, "serial_timeout", "0.5"));
    config_.max_consecutive_errors = std::stoi(get_param(p, "max_consecutive_errors", "10"));
    config_.status_period_s = std::stod(get_param(p, "status_period", "1.0"));

    config_.guard.max_error = std::stod(get_param(p, "max_position_error", "0.5"));
    config_.guard.response_min = std::stod(get_param(p, "motor_response_min", "0.0"));
    config_.guard.response_max = std::stod(get_param(p, "motor_response_max", "0.15"));
    config_.guard.tolerance = std::stod(get_param(p, "position_error_tolerance", "0.25"));

    if (config_.serial_port.empty()) {
      RCLCPP_FATAL(get_logger(), "Hardware parameter 'serial_port' is required.");
      return false;
    }
    if (address < 0x80 || address > 0x87) {
      RCLCPP_FATAL(get_logger(), "'address' must be 0x80..0x87 (128..135), got %s.",
        std::to_string(address).c_str());
      return false;
    }
    config_.address = static_cast<uint8_t>(address);

    if (mode == "duty") {
      config_.mode = ControlMode::kDuty;
      if (config_.max_wheel_velocity <= 0.0) {
        RCLCPP_FATAL(
          get_logger(),
          "control_mode 'duty' needs 'max_wheel_velocity' (wheel rad/s at 100%% duty) > 0.");
        return false;
      }
    } else if (mode == "velocity") {
      config_.mode = ControlMode::kVelocity;
      if (config_.encoder_counts_per_rev <= 0.0) {
        RCLCPP_FATAL(
          get_logger(),
          "control_mode 'velocity' needs 'encoder_counts_per_rev' (quadrature counts per wheel "
          "revolution) > 0.");
        return false;
      }
    } else {
      RCLCPP_FATAL(
        get_logger(), "control_mode must be 'duty' or 'velocity', got '%s'.", mode.c_str());
      return false;
    }
    if (config_.max_duty <= 0.0 || config_.max_duty > 1.0) {
      RCLCPP_FATAL(get_logger(), "'max_duty' must be in (0, 1].");
      return false;
    }
    if (config_.left_channel != 1 && config_.left_channel != 2) {
      RCLCPP_FATAL(get_logger(), "'left_channel' must be 1 or 2.");
      return false;
    }
    if (
      config_.guard.response_min < 0.0 ||
      config_.guard.response_max < config_.guard.response_min)
    {
      RCLCPP_FATAL(get_logger(), "Needed: 0 <= 'motor_response_min' <= 'motor_response_max'.");
      return false;
    }
    if (config_.serial_timeout_s < 0.0 || config_.serial_timeout_s > 25.5) {
      RCLCPP_FATAL(get_logger(), "'serial_timeout' must be within 0..25.5 s.");
      return false;
    }
  } catch (const std::exception & e) {
    RCLCPP_FATAL(get_logger(), "Invalid hardware parameter: %s", e.what());
    return false;
  }
  return true;
}

CallbackReturn RobotoneSystem::on_configure(const rclcpp_lifecycle::State &)
{
  if (!roboclaw_.open(
        config_.serial_port, config_.baud_rate, config_.address, config_.timeout_ms)) {
    RCLCPP_ERROR(get_logger(), "RoboClaw: %s", roboclaw_.last_error().c_str());
    return CallbackReturn::ERROR;
  }

  std::string firmware;
  if (!roboclaw_.read_firmware(firmware)) {
    RCLCPP_ERROR(
      get_logger(),
      "RoboClaw did not answer on %s at address 0x%02X (%s). Check the address, baud rate "
      "(UART only) and that the controller is powered and in Packet Serial mode.",
      config_.serial_port.c_str(), config_.address, roboclaw_.last_error().c_str());
    roboclaw_.close();
    return CallbackReturn::ERROR;
  }
  roboclaw_.set_status_length(RoboclawSerial::status_length_for_firmware(firmware));

  double battery = 0.0;
  if (roboclaw_.read_main_battery(battery)) {
    RCLCPP_INFO(
      get_logger(), "Connected to '%s' on %s, address 0x%02X, battery %.1f V, %s mode.",
      firmware.c_str(), config_.serial_port.c_str(), config_.address, battery,
      config_.mode == ControlMode::kDuty ? "duty (open loop)" : "velocity (encoders)");
  }

  // Velocity mode relies on the RoboClaw's own speed PID. With QPPS 0 (untuned, or tuning not
  // saved to its flash) every speed command means "stand still", silently.
  if (config_.mode == ControlMode::kVelocity) {
    for (int motor : {1, 2}) {
      double p = 0.0;
      double i = 0.0;
      double d = 0.0;
      uint32_t qpps = 0;
      if (!roboclaw_.read_velocity_pid(motor, p, i, d, qpps)) {
        RCLCPP_ERROR(
          get_logger(), "Cannot read M%d velocity PID: %s", motor, roboclaw_.last_error().c_str());
        roboclaw_.close();
        return CallbackReturn::ERROR;
      }
      RCLCPP_INFO(
        get_logger(), "M%d velocity PID: P=%.4f I=%.4f D=%.4f QPPS=%u", motor, p, i, d, qpps);
      if (qpps == 0 || (p == 0.0 && i == 0.0)) {
        RCLCPP_ERROR(
          get_logger(),
          "M%d has no velocity tuning (QPPS=%u, P=%.4f, I=%.4f), so the motors would not move in "
          "'velocity' mode. Tune it in Motion Studio and use Device > Write Settings, or set "
          "control_mode: duty.",
          motor, qpps, p, i);
        roboclaw_.close();
        return CallbackReturn::ERROR;
      }
      // The RoboClaw cannot go faster than this. Commanding more would only add position error.
      const Side side = channel_index(kLeft) == static_cast<size_t>(motor - 1) ? kLeft : kRight;
      max_velocity_[side] = qpps * kTwoPi / config_.encoder_counts_per_rev;
    }
  }

  if (!stop_motors()) {
    RCLCPP_ERROR(get_logger(), "Cannot stop motors: %s", roboclaw_.last_error().c_str());
    roboclaw_.close();
    return CallbackReturn::ERROR;
  }

  if (guarded()) {
    guards_ = {WheelGuard(config_.guard), WheelGuard(config_.guard)};
  } else {
    RCLCPP_WARN(get_logger(), "The wheel guard is off: nobody checks that the wheels obey.");
  }
  if (!fault_pub_ && get_node()) {
    fault_pub_ = get_node()->create_publisher<std_msgs::msg::String>(
      "/motor_fault", rclcpp::QoS(1).transient_local());
    error_pub_ = get_node()->create_publisher<std_msgs::msg::Float32MultiArray>(
      "/wheel_position_error", rclcpp::SensorDataQoS());
    reset_service_ = get_node()->create_service<std_srvs::srv::Trigger>(
      "/reset_motor_fault", [this](
                              const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                              std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        reset_requested_ = true;
        response->success = true;
        response->message =
          "Asked for. It only works while nothing commands the robot and its wheels stand still; "
          "see /motor_fault.";
      });
  }
  publish_fault();
  return CallbackReturn::SUCCESS;
}

CallbackReturn RobotoneSystem::on_cleanup(const rclcpp_lifecycle::State &)
{
  stop_motors();
  roboclaw_.close();
  return CallbackReturn::SUCCESS;
}

CallbackReturn RobotoneSystem::on_activate(const rclcpp_lifecycle::State &)
{
  if (!stop_motors()) {
    RCLCPP_ERROR(get_logger(), "Cannot stop motors: %s", roboclaw_.last_error().c_str());
    return CallbackReturn::ERROR;
  }
  // Watchdog in the controller: if this process dies or hangs, the motors stop by themselves.
  const auto tenths = static_cast<uint8_t>(std::lround(config_.serial_timeout_s * 10.0));
  if (!roboclaw_.set_serial_timeout(tenths)) {
    RCLCPP_ERROR(get_logger(), "Cannot set serial timeout: %s", roboclaw_.last_error().c_str());
    return CallbackReturn::ERROR;
  }
  if (tenths == 0) {
    RCLCPP_WARN(get_logger(), "RoboClaw serial timeout disabled: motors keep running if ROS dies.");
  }

  have_counts_ = false;
  if (config_.mode == ControlMode::kVelocity) {
    int32_t m1 = 0;
    int32_t m2 = 0;
    if (!roboclaw_.read_encoders(m1, m2)) {
      RCLCPP_ERROR(get_logger(), "Cannot read encoders: %s", roboclaw_.last_error().c_str());
      return CallbackReturn::ERROR;
    }
    last_counts_ = {m1, m2};
    have_counts_ = true;
  }
  since_counts_s_ = 0.0;

  // A fault stays: stopping and starting the controllers is not a repair.
  for (auto & guard : guards_) {
    guard.reset();
  }
  reset_requested_ = false;
  velocity_ = {0.0, 0.0};
  command_ = {0.0, 0.0};
  read_errors_ = 0;
  write_errors_ = 0;
  last_status_poll_s_ = -1.0e9;
  for (const auto & joint : joints_) {
    set_state(joint.name + "/" + HW_IF_POSITION, position_[joint.side]);
    set_state(joint.name + "/" + HW_IF_VELOCITY, 0.0);
    set_command(joint.name + "/" + HW_IF_VELOCITY, 0.0);
  }
  RCLCPP_INFO(get_logger(), "RobotOne hardware active.");
  return CallbackReturn::SUCCESS;
}

CallbackReturn RobotoneSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
  if (!stop_motors()) {
    RCLCPP_ERROR(get_logger(), "Cannot stop motors: %s", roboclaw_.last_error().c_str());
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn RobotoneSystem::on_shutdown(const rclcpp_lifecycle::State &)
{
  stop_motors();
  roboclaw_.close();
  return CallbackReturn::SUCCESS;
}

CallbackReturn RobotoneSystem::on_error(const rclcpp_lifecycle::State &)
{
  // Best effort: the RoboClaw serial timeout stops the motors if this fails.
  stop_motors();
  roboclaw_.close();
  return CallbackReturn::SUCCESS;
}

return_type RobotoneSystem::read(const rclcpp::Time & time, const rclcpp::Duration & period)
{
  const double dt = period.seconds();

  std::array<double, 2> turned{{0.0, 0.0}};
  if (config_.mode == ControlMode::kVelocity) {
    // Also counts when the encoders cannot be read: the wheels were commanded all the same.
    for (Side side : {kLeft, kRight}) {
      guards_[side].commanded(command_[side], dt);
    }
    // The counts of the next good reading cover the cycles that failed, too.
    since_counts_s_ += dt;
    int32_t m1 = 0;
    int32_t m2 = 0;
    if (!roboclaw_.read_encoders(m1, m2)) {
      return record_comm_failure(read_errors_, "read encoders") ? return_type::ERROR
                                                                : return_type::OK;
    }
    const std::array<int32_t, 2> counts{{m1, m2}};
    for (Side side : {kLeft, kRight}) {
      const size_t channel = channel_index(side);
      // Unsigned subtraction handles counter wrap around.
      const auto delta = static_cast<int32_t>(
        static_cast<uint32_t>(counts[channel]) - static_cast<uint32_t>(last_counts_[channel]));
      const double sign = config_.invert[side] ? -1.0 : 1.0;
      const double angle = have_counts_ ? sign * delta * kTwoPi / config_.encoder_counts_per_rev
                                        : 0.0;
      position_[side] += angle;
      turned[side] = angle;
      velocity_[side] = since_counts_s_ > 0.0 ? angle / since_counts_s_ : velocity_[side];
    }
    since_counts_s_ = 0.0;
    last_counts_ = counts;
    have_counts_ = true;
  } else {
    // Open loop: report what was commanded.
    for (Side side : {kLeft, kRight}) {
      velocity_[side] = command_[side];
      position_[side] += dt > 0.0 ? command_[side] * dt : 0.0;
    }
  }

  for (const auto & joint : joints_) {
    set_state(joint.name + "/" + HW_IF_POSITION, position_[joint.side]);
    set_state(joint.name + "/" + HW_IF_VELOCITY, velocity_[joint.side]);
  }

  read_errors_ = 0;
  watch_wheels(turned);
  poll_status(time);
  return return_type::OK;
}

return_type RobotoneSystem::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  // Both wheels on a side share one motor channel: average their commands.
  std::array<double, 2> sum{{0.0, 0.0}};
  std::array<int, 2> count{{0, 0}};
  for (const auto & joint : joints_) {
    const double value = get_command<double>(joint.name + "/" + HW_IF_VELOCITY);
    sum[joint.side] += std::isfinite(value) ? value : 0.0;
    ++count[joint.side];
  }

  std::array<int32_t, 2> channel_value{{0, 0}};  // (M1, M2)
  for (Side side : {kLeft, kRight}) {
    double velocity = count[side] > 0 ? sum[side] / count[side] : 0.0;
    const double sign = config_.invert[side] ? -1.0 : 1.0;
    int32_t value = 0;
    if (config_.mode == ControlMode::kDuty) {
      const double max_velocity = config_.max_wheel_velocity * config_.max_duty;
      velocity = std::clamp(velocity, -max_velocity, max_velocity);
      const double duty = velocity / config_.max_wheel_velocity;
      value = static_cast<int32_t>(std::lround(sign * duty * 32767.0));
    } else {
      velocity = std::clamp(velocity, -max_velocity_[side], max_velocity_[side]);
      const double qpps = sign * velocity * config_.encoder_counts_per_rev / kTwoPi;
      const double limit = static_cast<double>(std::numeric_limits<int32_t>::max());
      value = static_cast<int32_t>(std::lround(std::clamp(qpps, -limit, limit)));
    }
    command_[side] = velocity;
    channel_value[channel_index(side)] = value;
  }

  if (!fault_.empty()) {
    const bool commanded = std::fabs(command_[kLeft]) > 1e-3 || std::fabs(command_[kRight]) > 1e-3;
    handle_reset_request(commanded);
  }
  if (!fault_.empty()) {
    // Say "off" again in every cycle. Duty 0 does not use the encoders, so it always stops.
    if (!stop_motors()) {
      return record_comm_failure(write_errors_, "keep the motors off") ? return_type::ERROR
                                                                       : return_type::OK;
    }
    write_errors_ = 0;
    return return_type::OK;
  }

  const bool sent = config_.mode == ControlMode::kDuty
                      ? roboclaw_.drive_duty(
                          static_cast<int16_t>(channel_value[0]),
                          static_cast<int16_t>(channel_value[1]))
                      : roboclaw_.drive_speed(channel_value[0], channel_value[1]);
  if (!sent) {
    return record_comm_failure(write_errors_, "send motor command") ? return_type::ERROR
                                                                    : return_type::OK;
  }
  write_errors_ = 0;
  return return_type::OK;
}

bool RobotoneSystem::stop_motors()
{
  if (!roboclaw_.is_open()) {
    return false;
  }
  command_ = {0.0, 0.0};
  // Duty 0 works in every mode and lets the motors freewheel to a stop.
  return roboclaw_.drive_duty(0, 0);
}

void RobotoneSystem::watch_wheels(const std::array<double, 2> & turned)
{
  if (!guarded() || !fault_.empty()) {
    return;
  }
  const std::array<bool, 2> fine{
    {guards_[kLeft].measured(turned[kLeft]), guards_[kRight].measured(turned[kRight])}};
  if (error_pub_) {
    std_msgs::msg::Float32MultiArray message;
    message.data = {
      static_cast<float>(guards_[kLeft].error()), static_cast<float>(guards_[kRight].error())};
    error_pub_->publish(message);
  }
  for (Side side : {kLeft, kRight}) {
    if (fine[side]) {
      continue;
    }
    const double command = command_[side];
    const bool stopped = stop_motors();
    fault_ = std::string(side == kLeft ? "left" : "right") + " wheels " + guards_[side].describe();
    RCLCPP_ERROR(
      get_logger(),
      "MOTOR FAULT: the %s (position error %.2f rad, limit %.2f; commanded %.1f rad/s, measured "
      "%.1f rad/s). Both motors are off%s. Check motor and encoder wires, then call "
      "/reset_motor_fault.",
      fault_.c_str(), guards_[side].error(), config_.guard.max_error, command, velocity_[side],
      stopped ? "" : " as soon as the RoboClaw answers");
    reset_requested_ = false;
    publish_fault();
    return;
  }
}

void RobotoneSystem::handle_reset_request(bool commanded)
{
  if (!reset_requested_.exchange(false)) {
    return;
  }
  if (commanded || std::fabs(velocity_[kLeft]) > 0.3 || std::fabs(velocity_[kRight]) > 0.3) {
    RCLCPP_WARN(
      get_logger(), "Motor fault not reset: the robot is commanded to drive or still moves.");
    return;
  }
  RCLCPP_WARN(get_logger(), "Motor fault reset (it was: %s).", fault_.c_str());
  fault_.clear();
  for (auto & guard : guards_) {
    guard.reset();
  }
  publish_fault();
}

void RobotoneSystem::publish_fault()
{
  if (fault_pub_) {
    std_msgs::msg::String message;
    message.data = fault_;
    fault_pub_->publish(message);
  }
}

bool RobotoneSystem::record_comm_failure(int & counter, const char * what)
{
  ++counter;
  RCLCPP_WARN_THROTTLE(
    get_logger(), *get_clock(), kThrottleMs, "RoboClaw: failed to %s (%d in a row): %s", what,
    counter, roboclaw_.last_error().c_str());
  if (counter >= config_.max_consecutive_errors) {
    RCLCPP_ERROR(
      get_logger(), "RoboClaw: %d consecutive communication failures, giving up.", counter);
    return true;
  }
  return false;
}

void RobotoneSystem::poll_status(const rclcpp::Time & time)
{
  const double now = time.seconds();
  if (now >= last_status_poll_s_ && now - last_status_poll_s_ < config_.status_period_s) {
    return;
  }
  last_status_poll_s_ = now;

  uint32_t status = 0;
  if (!roboclaw_.read_status(status)) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), kThrottleMs, "RoboClaw: cannot read status: %s",
      roboclaw_.last_error().c_str());
    return;
  }
  if (status != last_status_) {
    if (status & roboclaw_status::kErrorMask) {
      RCLCPP_ERROR(
        get_logger(), "RoboClaw fault: %s (0x%08X). Motors are stopped by the controller.",
        describe_status(status).c_str(), status);
    } else if (status != 0) {
      RCLCPP_WARN(
        get_logger(), "RoboClaw warning: %s (0x%08X)", describe_status(status).c_str(), status);
    } else {
      RCLCPP_INFO(get_logger(), "RoboClaw status back to normal.");
    }
    last_status_ = status;
  }

  double battery = 0.0;
  if (roboclaw_.read_main_battery(battery)) {
    RCLCPP_DEBUG(get_logger(), "RoboClaw main battery: %.1f V", battery);
  }
}

size_t RobotoneSystem::channel_index(Side side) const
{
  const bool left_on_m1 = config_.left_channel == 1;
  return (side == kLeft) == left_on_m1 ? 0 : 1;
}

}  // namespace hardware
}  // namespace robotone

PLUGINLIB_EXPORT_CLASS(robotone::hardware::RobotoneSystem, hardware_interface::SystemInterface)
