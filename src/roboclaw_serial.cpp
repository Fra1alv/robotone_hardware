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
 * @file roboclaw_serial.cpp
 * @version 0.1.0
 * @date 2026-12-14
 * @brief Minimal RoboClaw packet serial driver (USB CDC or TTL UART).
 */

#include "robotone_hardware/roboclaw_serial.hpp"

#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstring>
#include <regex>

namespace robotone
{
namespace hardware
{
namespace
{
// Command numbers from the RoboClaw Series User Manual.
constexpr uint8_t kCmdSetSerialTimeout = 14;
constexpr uint8_t kCmdResetEncoders = 20;
constexpr uint8_t kCmdReadFirmware = 21;
constexpr uint8_t kCmdReadMainBattery = 24;
constexpr uint8_t kCmdDriveDutyBoth = 34;
constexpr uint8_t kCmdDriveSpeedBoth = 37;
constexpr uint8_t kCmdReadCurrents = 49;
constexpr uint8_t kCmdReadVelocityPidM1 = 55;
constexpr uint8_t kCmdReadVelocityPidM2 = 56;
constexpr uint8_t kCmdReadEncoders = 78;
constexpr uint8_t kCmdReadTemperature = 82;
constexpr uint8_t kCmdReadStatus = 90;

constexpr uint8_t kAck = 0xFF;
constexpr size_t kMaxFirmwareLength = 48;

void put_u16(std::vector<uint8_t> & out, uint16_t value)
{
  out.push_back(static_cast<uint8_t>(value >> 8));
  out.push_back(static_cast<uint8_t>(value & 0xFF));
}

void put_u32(std::vector<uint8_t> & out, uint32_t value)
{
  out.push_back(static_cast<uint8_t>(value >> 24));
  out.push_back(static_cast<uint8_t>((value >> 16) & 0xFF));
  out.push_back(static_cast<uint8_t>((value >> 8) & 0xFF));
  out.push_back(static_cast<uint8_t>(value & 0xFF));
}

uint16_t get_u16(const uint8_t * in) { return static_cast<uint16_t>((in[0] << 8) | in[1]); }

uint32_t get_u32(const uint8_t * in)
{
  return (static_cast<uint32_t>(in[0]) << 24) | (static_cast<uint32_t>(in[1]) << 16) |
         (static_cast<uint32_t>(in[2]) << 8) | static_cast<uint32_t>(in[3]);
}

speed_t to_speed(int baud_rate)
{
  switch (baud_rate) {
    case 2400:
      return B2400;
    case 9600:
      return B9600;
    case 19200:
      return B19200;
    case 38400:
      return B38400;
    case 57600:
      return B57600;
    case 115200:
      return B115200;
    case 230400:
      return B230400;
    case 460800:
      return B460800;
    default:
      return B0;
  }
}

int remaining_ms(std::chrono::steady_clock::time_point deadline)
{
  const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(
    deadline - std::chrono::steady_clock::now());
  return left.count() > 0 ? static_cast<int>(left.count()) : 0;
}
}  // namespace

RoboclawSerial::~RoboclawSerial() { close(); }

bool RoboclawSerial::open(
  const std::string & port, int baud_rate, uint8_t address, int timeout_ms)
{
  close();
  if (address < 0x80 || address > 0x87) {
    return fail("address must be between 0x80 and 0x87");
  }
  const speed_t speed = to_speed(baud_rate);
  if (speed == B0) {
    return fail("unsupported baud rate " + std::to_string(baud_rate));
  }

  fd_ = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd_ < 0) {
    return fail("cannot open " + port + ": " + std::strerror(errno));
  }
  // Refuse to share the port with another process (e.g. a second driver or a terminal).
  if (::ioctl(fd_, TIOCEXCL) != 0) {
    const std::string reason = std::strerror(errno);
    close();
    return fail("cannot get exclusive access to " + port + ": " + reason);
  }

  termios tty{};
  if (::tcgetattr(fd_, &tty) != 0) {
    const std::string reason = std::strerror(errno);
    close();
    return fail("tcgetattr failed on " + port + ": " + reason);
  }
  ::cfmakeraw(&tty);
  tty.c_cflag |= (CLOCAL | CREAD);
  tty.c_cflag &= ~(CSTOPB | PARENB | CRTSCTS);
  tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;
  tty.c_cc[VMIN] = 0;
  tty.c_cc[VTIME] = 0;
  ::cfsetispeed(&tty, speed);
  ::cfsetospeed(&tty, speed);
  if (::tcsetattr(fd_, TCSANOW, &tty) != 0) {
    const std::string reason = std::strerror(errno);
    close();
    return fail("tcsetattr failed on " + port + ": " + reason);
  }

  address_ = address;
  timeout_ms_ = timeout_ms > 0 ? timeout_ms : 20;
  flush_input();
  last_error_.clear();
  return true;
}

void RoboclawSerial::close()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

bool RoboclawSerial::read_firmware(std::string & version)
{
  if (!is_open()) {
    return fail("port not open");
  }
  flush_input();
  const uint8_t request[2] = {address_, kCmdReadFirmware};
  if (!write_all(request, sizeof(request))) {
    return false;
  }
  // Variable length reply: text terminated by '\n', '\0', then CRC16.
  std::vector<uint8_t> reply;
  uint8_t byte = 0;
  while (reply.size() < kMaxFirmwareLength + 2) {
    if (!read_exact(&byte, 1)) {
      return false;
    }
    reply.push_back(byte);
    if (byte == 0 && reply.size() >= 2 && reply[reply.size() - 2] == '\n') {
      break;
    }
  }
  if (reply.empty() || reply.back() != 0) {
    return fail("firmware reply is not terminated");
  }
  uint8_t crc_bytes[2];
  if (!read_exact(crc_bytes, 2)) {
    return false;
  }
  uint16_t crc = crc16(request, sizeof(request));
  crc = crc16(reply.data(), reply.size(), crc);
  if (crc != get_u16(crc_bytes)) {
    return fail("CRC mismatch in firmware reply");
  }
  version.assign(reply.begin(), reply.end() - 2);  // drop "\n\0"
  return true;
}

bool RoboclawSerial::read_main_battery(double & volts)
{
  std::vector<uint8_t> data;
  if (!read_command(kCmdReadMainBattery, 2, data)) {
    return false;
  }
  volts = get_u16(data.data()) / 10.0;
  return true;
}

bool RoboclawSerial::read_temperature(double & celsius)
{
  std::vector<uint8_t> data;
  if (!read_command(kCmdReadTemperature, 2, data)) {
    return false;
  }
  celsius = get_u16(data.data()) / 10.0;
  return true;
}

bool RoboclawSerial::read_currents(double & m1_amps, double & m2_amps)
{
  std::vector<uint8_t> data;
  if (!read_command(kCmdReadCurrents, 4, data)) {
    return false;
  }
  m1_amps = static_cast<int16_t>(get_u16(data.data())) / 100.0;
  m2_amps = static_cast<int16_t>(get_u16(data.data() + 2)) / 100.0;
  return true;
}

bool RoboclawSerial::read_status(uint32_t & status)
{
  std::vector<uint8_t> data;
  if (!read_command(kCmdReadStatus, status_length_, data)) {
    return false;
  }
  status = status_length_ == 4 ? get_u32(data.data()) : get_u16(data.data());
  return true;
}

bool RoboclawSerial::read_encoders(int32_t & m1_counts, int32_t & m2_counts)
{
  std::vector<uint8_t> data;
  if (!read_command(kCmdReadEncoders, 8, data)) {
    return false;
  }
  m1_counts = static_cast<int32_t>(get_u32(data.data()));
  m2_counts = static_cast<int32_t>(get_u32(data.data() + 4));
  return true;
}

bool RoboclawSerial::read_velocity_pid(
  int motor, double & p, double & i, double & d, uint32_t & qpps)
{
  if (motor != 1 && motor != 2) {
    return fail("motor must be 1 or 2");
  }
  std::vector<uint8_t> data;
  if (!read_command(motor == 1 ? kCmdReadVelocityPidM1 : kCmdReadVelocityPidM2, 16, data)) {
    return false;
  }
  // Fixed point 16.16, as documented for commands 28/29 and 55/56.
  p = get_u32(data.data()) / 65536.0;
  i = get_u32(data.data() + 4) / 65536.0;
  d = get_u32(data.data() + 8) / 65536.0;
  qpps = get_u32(data.data() + 12);
  return true;
}

bool RoboclawSerial::drive_duty(int16_t m1_duty, int16_t m2_duty)
{
  std::vector<uint8_t> payload;
  put_u16(payload, static_cast<uint16_t>(m1_duty));
  put_u16(payload, static_cast<uint16_t>(m2_duty));
  return write_command(kCmdDriveDutyBoth, payload);
}

bool RoboclawSerial::drive_speed(int32_t m1_qpps, int32_t m2_qpps)
{
  std::vector<uint8_t> payload;
  put_u32(payload, static_cast<uint32_t>(m1_qpps));
  put_u32(payload, static_cast<uint32_t>(m2_qpps));
  return write_command(kCmdDriveSpeedBoth, payload);
}

bool RoboclawSerial::set_serial_timeout(uint8_t tenths_of_second)
{
  return write_command(kCmdSetSerialTimeout, {tenths_of_second});
}

bool RoboclawSerial::reset_encoders() { return write_command(kCmdResetEncoders, {}); }

size_t RoboclawSerial::status_length_for_firmware(const std::string & version)
{
  static const std::regex pattern(R"(v(\d+)\.(\d+)\.(\d+))");
  std::smatch match;
  if (!std::regex_search(version, match, pattern)) {
    return 4;
  }
  const int major = std::stoi(match[1]);
  const int minor = std::stoi(match[2]);
  const int patch = std::stoi(match[3]);
  const bool newer = major > 4 || (major == 4 && (minor > 1 || (minor == 1 && patch >= 34)));
  return newer ? 4 : 2;
}

uint16_t RoboclawSerial::crc16(const uint8_t * data, size_t length, uint16_t crc)
{
  for (size_t i = 0; i < length; ++i) {
    crc ^= static_cast<uint16_t>(data[i]) << 8;
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021)
                           : static_cast<uint16_t>(crc << 1);
    }
  }
  return crc;
}

bool RoboclawSerial::write_command(uint8_t command, const std::vector<uint8_t> & payload)
{
  if (!is_open()) {
    return fail("port not open");
  }
  std::vector<uint8_t> packet;
  packet.reserve(payload.size() + 4);
  packet.push_back(address_);
  packet.push_back(command);
  packet.insert(packet.end(), payload.begin(), payload.end());
  put_u16(packet, crc16(packet.data(), packet.size()));

  flush_input();
  if (!write_all(packet.data(), packet.size())) {
    return false;
  }
  uint8_t ack = 0;
  if (!read_exact(&ack, 1)) {
    return false;
  }
  if (ack != kAck) {
    return fail("command " + std::to_string(command) + " was not acknowledged");
  }
  return true;
}

bool RoboclawSerial::read_command(uint8_t command, size_t length, std::vector<uint8_t> & data)
{
  if (!is_open()) {
    return fail("port not open");
  }
  const uint8_t request[2] = {address_, command};
  flush_input();
  if (!write_all(request, sizeof(request))) {
    return false;
  }
  std::vector<uint8_t> reply(length + 2);
  if (!read_exact(reply.data(), reply.size())) {
    return false;
  }
  uint16_t crc = crc16(request, sizeof(request));
  crc = crc16(reply.data(), length, crc);
  if (crc != get_u16(reply.data() + length)) {
    return fail("CRC mismatch in reply to command " + std::to_string(command));
  }
  data.assign(reply.begin(), reply.begin() + static_cast<std::ptrdiff_t>(length));
  return true;
}

bool RoboclawSerial::write_all(const uint8_t * data, size_t length)
{
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms_);
  size_t written = 0;
  while (written < length) {
    const ssize_t n = ::write(fd_, data + written, length - written);
    if (n > 0) {
      written += static_cast<size_t>(n);
      continue;
    }
    if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
      return fail(std::string("serial write failed: ") + std::strerror(errno));
    }
    pollfd pfd{fd_, POLLOUT, 0};
    if (::poll(&pfd, 1, remaining_ms(deadline)) <= 0) {
      return fail("serial write timed out");
    }
  }
  return true;
}

bool RoboclawSerial::read_exact(uint8_t * data, size_t length)
{
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms_);
  size_t received = 0;
  while (received < length) {
    const ssize_t n = ::read(fd_, data + received, length - received);
    if (n > 0) {
      received += static_cast<size_t>(n);
      continue;
    }
    if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
      return fail(std::string("serial read failed: ") + std::strerror(errno));
    }
    const int wait = remaining_ms(deadline);
    if (wait <= 0) {
      return fail(
        "no reply from RoboClaw (got " + std::to_string(received) + " of " +
        std::to_string(length) + " bytes)");
    }
    pollfd pfd{fd_, POLLIN, 0};
    const int ready = ::poll(&pfd, 1, wait);
    if (ready > 0 && (pfd.revents & (POLLERR | POLLHUP | POLLNVAL))) {
      return fail("serial port disconnected");
    }
  }
  return true;
}

void RoboclawSerial::flush_input()
{
  if (fd_ >= 0) {
    ::tcflush(fd_, TCIFLUSH);
  }
}

bool RoboclawSerial::fail(const std::string & message)
{
  last_error_ = message;
  return false;
}

}  // namespace hardware
}  // namespace robotone
