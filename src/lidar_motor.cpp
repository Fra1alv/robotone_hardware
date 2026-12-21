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
 *
 * @file lidar_motor.cpp
 * @version 0.1.0
 * @date 2026-12-17
 * @brief Spins up the YDLIDAR X4 directly over its serial port.
 *
 */

#include "robotone_hardware/lidar_motor.hpp"

// Not <termios.h>: it does not know the LiDAR's 128000 baud.
#include <asm/termbits.h>
#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <iostream>
#include <system_error>
#include <thread>

namespace robotone
{
namespace hardware
{
namespace
{
using std::chrono::milliseconds;
using std::chrono::steady_clock;

constexpr int kBaudRate = 128000;
constexpr uint8_t kCommand = 0xA5, kStartScan = 0x60, kStopScan = 0x65;
constexpr uint8_t kHeader1 = 0xAA, kHeader2 = 0x55;     // a scan packet begins with these
constexpr int kMinPackets = 100;        // a spinning X4 sends about 140 per second
constexpr int kAttempts = 2;
constexpr auto kAttemptTime = std::chrono::seconds(5);

void Check(bool ok, const std::string & what)
{
  if (!ok) {
    throw std::system_error(errno, std::generic_category(), what);
  }
}
}  // namespace

void PacketCounter::Add(const uint8_t * data, size_t length)
{
  for (size_t i = 0; i < length; ++i) {
    count_ += last_ == kHeader1 && data[i] == kHeader2;
    last_ = data[i];
  }
}

LidarMotor::LidarMotor(const std::string & port)
: port_(port)
{
}

LidarMotor::~LidarMotor()
{
  if (file_ >= 0) {
    close(file_);
  }
}

void LidarMotor::Open()
{
  file_ = open(port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  Check(file_ >= 0, port_);
  termios2 tty{};
  Check(ioctl(file_, TCGETS2, &tty) == 0, port_);
  tty.c_iflag = 0;              // raw, 8 bits, no parity, 1 stop bit
  tty.c_oflag = 0;
  tty.c_lflag = 0;
  tty.c_cflag &= ~(CSIZE | CSTOPB | PARENB | CRTSCTS | CBAUD | (CBAUD << IBSHIFT));
  tty.c_cflag |= CS8 | CREAD | CLOCAL | BOTHER;
  tty.c_ispeed = tty.c_ospeed = kBaudRate;
  tty.c_cc[VMIN] = tty.c_cc[VTIME] = 0;
  Check(ioctl(file_, TCSETS2, &tty) == 0, port_);
}

void LidarMotor::SetMotor(bool on)
{
  const int line = TIOCM_DTR;
  const bool ok = ioctl(file_, on ? TIOCMBIS : TIOCMBIC, &line) == 0;
  // A port without this line, such as the one in the test, is no reason to give up.
  Check(ok || errno == ENOTTY || errno == EINVAL, "DTR line");
}

void LidarMotor::Send(uint8_t command)
{
  const uint8_t data[] = {kCommand, command};
  pollfd ready{file_, POLLOUT, 0};
  const int count = poll(&ready, 1, 1000);
  if (count == 0) {
    errno = ETIMEDOUT;
  }
  Check(count > 0 && write(file_, data, sizeof(data)) == sizeof(data), "Sending a command");
  ioctl(file_, TCSBRK, 1);      // wait until it is sent
}

std::string PortFromSettings(std::istream & settings)
{
  const std::string key = "port:";
  const char * const blank = " \t\r\"'";
  std::string line;
  while (std::getline(settings, line)) {
    const size_t start = line.find_first_not_of(" \t");
    if (start == std::string::npos || line.compare(start, key.size(), key) != 0) {
      continue;
    }
    // The value, without a comment, blanks and quotes.
    std::string value = line.substr(start + key.size());
    value = value.substr(0, value.find(" #"));
    const size_t first = value.find_first_not_of(blank);
    if (first == std::string::npos) {
      return "";
    }
    return value.substr(first, value.find_last_not_of(blank) - first + 1);
  }
  return "";
}

int LidarMotor::SpinUp()
{
  Send(kStopScan);
  std::this_thread::sleep_for(milliseconds(300));
  SetMotor(false);
  std::this_thread::sleep_for(milliseconds(500));
  SetMotor(true);
  std::this_thread::sleep_for(milliseconds(1500));
  ioctl(file_, TCFLSH, TCIFLUSH);       // forget what arrived until now
  Send(kStartScan);
  PacketCounter packets;
  const auto end = steady_clock::now() + kAttemptTime;
  while (packets.GetCount() < kMinPackets && steady_clock::now() < end) {
    pollfd ready{file_, POLLIN, 0};
    if (poll(&ready, 1, 200) <= 0) {
      continue;
    }
    uint8_t data[4096];
    const auto length = read(file_, data, sizeof(data));
    if (length == 0) {
      errno = EIO;
    }
    Check(length > 0 || (length < 0 && (errno == EAGAIN || errno == EINTR)), "Reading, unplugged?");
    if (length > 0) {
      packets.Add(data, length);
    }
  }
  Send(kStopScan);
  return packets.GetCount();
}

bool LidarMotor::Start()
{
  try {
    Open();
    for (int attempt = 1; attempt <= kAttempts; ++attempt) {
      const int packets = SpinUp();
      std::cout << "LiDAR motor start, attempt " << attempt << ": " << packets <<
        " scan packets" << std::endl;
      if (packets >= kMinPackets) {
        return true;
      }
    }
  } catch (const std::system_error & error) {
    std::cout << "LiDAR motor start failed: " << error.what() << std::endl;
    return false;
  }
  std::cout << "LiDAR motor did not start: check its power and cable." << std::endl;
  return false;
}
}  // namespace hardware
}  // namespace robotone
