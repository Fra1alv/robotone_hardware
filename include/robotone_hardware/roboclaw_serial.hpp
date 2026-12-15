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
 * @file roboclaw_serial.hpp
 * @version 0.1.0
 * @date 2026-12-14
 * @brief Minimal RoboClaw packet serial driver (USB CDC or TTL UART).
 *
 * Implements only the commands RobotOne needs. Packet format, CRC16 (CCITT, poly 0x1021) and
 * command numbers follow the Basicmicro RoboClaw Series User Manual. All multi-byte values are
 * big endian. Write commands are acknowledged by the controller with a single 0xFF byte.
 * Free of ROS dependencies so it can be unit tested on a pseudo terminal.
 */

#ifndef ROBOTONE_HARDWARE__ROBOCLAW_SERIAL_HPP_
#define ROBOTONE_HARDWARE__ROBOCLAW_SERIAL_HPP_

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace robotone
{
namespace hardware
{

/**
 * @brief RoboClaw status register bits (command 90).
 */
namespace roboclaw_status
{
constexpr uint32_t kEStop = 0x00000001;
constexpr uint32_t kTemperatureError = 0x00000002;
constexpr uint32_t kTemperature2Error = 0x00000004;
constexpr uint32_t kLogicBatteryHigh = 0x00000010;
constexpr uint32_t kLogicBatteryLow = 0x00000020;
constexpr uint32_t kMotor1Fault = 0x00000040;
constexpr uint32_t kMotor2Fault = 0x00000080;
constexpr uint32_t kMotor1Speed = 0x00000100;
constexpr uint32_t kMotor2Speed = 0x00000200;
constexpr uint32_t kMotor1Position = 0x00000400;
constexpr uint32_t kMotor2Position = 0x00000800;
constexpr uint32_t kMotor1Current = 0x00001000;
constexpr uint32_t kMotor2Current = 0x00002000;
/// Documented fault bits (the RoboClaw stops the motors). Other bits are warnings/notices.
constexpr uint32_t kErrorMask = kEStop | kTemperatureError | kTemperature2Error |
                                kLogicBatteryHigh | kLogicBatteryLow | kMotor1Fault |
                                kMotor2Fault | kMotor1Speed | kMotor2Speed | kMotor1Position |
                                kMotor2Position | kMotor1Current | kMotor2Current;
constexpr uint32_t kOverCurrent1 = 0x00010000;
constexpr uint32_t kOverCurrent2 = 0x00020000;
constexpr uint32_t kMainBatteryHigh = 0x00040000;
constexpr uint32_t kMainBatteryLow = 0x00080000;
constexpr uint32_t kTemperatureWarning = 0x00100000;
constexpr uint32_t kTemperature2Warning = 0x00200000;
constexpr uint32_t kS4Limit = 0x00400000;
constexpr uint32_t kS5Limit = 0x00800000;
constexpr uint32_t kIdleMotor1 = 0x01000000;
constexpr uint32_t kIdleMotor2 = 0x02000000;
constexpr uint32_t kReset = 0x20000000;
constexpr uint32_t kOverRegen1 = 0x40000000;
constexpr uint32_t kOverRegen2 = 0x80000000;
}  // namespace roboclaw_status

/**
 * @brief Packet serial client for a single RoboClaw.
 */
class RoboclawSerial
{
public:
  RoboclawSerial() = default;
  ~RoboclawSerial();

  RoboclawSerial(const RoboclawSerial &) = delete;
  RoboclawSerial & operator=(const RoboclawSerial &) = delete;

  /**
   * @brief Open and configure the serial port (raw 8N1, exclusive access).
   *
   * @param port Device path, e.g. /dev/serial/by-id/usb-Basicmicro_Inc._USB_Roboclaw_2x7A-if00
   * @param baud_rate One of 2400..460800. Ignored by the USB port, used on S1/S2.
   * @param address Packet serial address 0x80..0x87.
   * @param timeout_ms Maximum time to wait for a reply to one command.
   * @return true on success; on failure last_error() describes the reason.
   */
  bool open(const std::string & port, int baud_rate, uint8_t address, int timeout_ms);

  /// @brief Close the port. Safe to call more than once.
  void close();

  /// @brief Whether the port is open.
  bool is_open() const { return fd_ >= 0; }

  /// @brief Human readable description of the last failure.
  const std::string & last_error() const { return last_error_; }

  /// @brief Command 21: firmware string, e.g. "USB Roboclaw 2x7a v4.1.26".
  bool read_firmware(std::string & version);

  /// @brief Command 24: main battery voltage in volts.
  bool read_main_battery(double & volts);

  /// @brief Command 82: board temperature in degrees Celsius.
  bool read_temperature(double & celsius);

  /// @brief Command 49: motor currents in amperes.
  bool read_currents(double & m1_amps, double & m2_amps);

  /**
   * @brief Command 90: status register.
   *
   * Firmware older than 4.1.34 returns 2 status bytes, newer firmware returns 4. Call
   * set_status_length() after reading the firmware version (see status_length_for_firmware()).
   */
  bool read_status(uint32_t & status);

  /// @brief Command 78: both encoder counters (raw 32 bit, wrap around).
  bool read_encoders(int32_t & m1_counts, int32_t & m2_counts);

  /**
   * @brief Commands 55/56: velocity PID gains (as shown in Motion Studio) and QPPS of one motor.
   * @param motor 1 or 2.
   */
  bool read_velocity_pid(int motor, double & p, double & i, double & d, uint32_t & qpps);

  /// @brief Command 34: signed duty for both motors, -32767..32767 (= -100%..100%).
  bool drive_duty(int16_t m1_duty, int16_t m2_duty);

  /// @brief Command 37: signed speed for both motors in encoder counts per second (needs PID).
  bool drive_speed(int32_t m1_qpps, int32_t m2_qpps);

  /// @brief Command 14: stop both motors if no serial data arrives for this many 100 ms units.
  bool set_serial_timeout(uint8_t tenths_of_second);

  /// @brief Command 20: reset both quadrature encoder counters to zero.
  bool reset_encoders();

  /// @brief Number of bytes returned by command 90 (2 or 4).
  void set_status_length(size_t bytes) { status_length_ = bytes; }

  /**
   * @brief Status reply length for a firmware string ("... v4.1.26" -> 2, "v4.1.34"+ -> 4).
   * @return 2 or 4; 4 when the version cannot be parsed.
   */
  static size_t status_length_for_firmware(const std::string & version);

  /// @brief CRC16-CCITT (poly 0x1021, init 0) as used by RoboClaw.
  static uint16_t crc16(const uint8_t * data, size_t length, uint16_t crc = 0);

private:
  /// Send [address, command, payload..., crc] and wait for the 0xFF acknowledgement.
  bool write_command(uint8_t command, const std::vector<uint8_t> & payload);

  /// Send [address, command] and read `length` data bytes plus CRC16, validating the CRC.
  bool read_command(uint8_t command, size_t length, std::vector<uint8_t> & data);

  bool write_all(const uint8_t * data, size_t length);
  bool read_exact(uint8_t * data, size_t length);
  void flush_input();
  bool fail(const std::string & message);

  int fd_{-1};
  uint8_t address_{0x80};
  int timeout_ms_{20};
  size_t status_length_{4};
  std::string last_error_;
};

}  // namespace hardware
}  // namespace robotone

#endif  // ROBOTONE_HARDWARE__ROBOCLAW_SERIAL_HPP_
