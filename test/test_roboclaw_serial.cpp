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
 * @file test_roboclaw_serial.cpp
 * @brief Protocol tests for RoboclawSerial against a simulated RoboClaw on a pseudo terminal.
 */

#include <gtest/gtest.h>
#include <poll.h>
#include <pty.h>
#include <termios.h>
#include <unistd.h>

#include <atomic>
#include <cstring>
#include <functional>
#include <string>
#include <thread>
#include <vector>

#include "robotone_hardware/roboclaw_serial.hpp"

using robotone::hardware::RoboclawSerial;

namespace
{
using Bytes = std::vector<uint8_t>;

Bytes with_crc(Bytes data)
{
  const uint16_t crc = RoboclawSerial::crc16(data.data(), data.size());
  data.push_back(static_cast<uint8_t>(crc >> 8));
  data.push_back(static_cast<uint8_t>(crc & 0xFF));
  return data;
}

/// Simulated RoboClaw: the handler receives each request and returns the bytes to answer.
class FakeRoboclaw
{
public:
  using Handler = std::function<Bytes(const Bytes & request)>;

  explicit FakeRoboclaw(Handler handler) : handler_(std::move(handler))
  {
    char name[256] = {};
    if (::openpty(&master_, &slave_, name, nullptr, nullptr) != 0) {
      throw std::runtime_error("openpty failed");
    }
    termios tty{};
    ::tcgetattr(master_, &tty);
    ::cfmakeraw(&tty);
    ::tcsetattr(master_, TCSANOW, &tty);
    path_ = name;
    thread_ = std::thread([this]() { run(); });
  }

  ~FakeRoboclaw()
  {
    stop_ = true;
    thread_.join();
    ::close(master_);
    ::close(slave_);
  }

  const std::string & path() const { return path_; }
  std::vector<Bytes> requests() const { return requests_; }

private:
  void run()
  {
    Bytes request;
    while (!stop_) {
      pollfd pfd{master_, POLLIN, 0};
      if (::poll(&pfd, 1, 5) <= 0) {
        // A gap ends the packet, as the RoboClaw's inter byte timeout does.
        if (!request.empty()) {
          requests_.push_back(request);
          const Bytes reply = handler_(request);
          if (!reply.empty()) {
            ssize_t ignored = ::write(master_, reply.data(), reply.size());
            (void)ignored;
          }
          request.clear();
        }
        continue;
      }
      uint8_t buffer[64];
      const ssize_t n = ::read(master_, buffer, sizeof(buffer));
      if (n > 0) {
        request.insert(request.end(), buffer, buffer + n);
      }
    }
  }

  Handler handler_;
  int master_{-1};
  int slave_{-1};
  std::string path_;
  std::thread thread_;
  std::atomic<bool> stop_{false};
  std::vector<Bytes> requests_;
};
}  // namespace

TEST(RoboclawSerial, Crc16MatchesRealController)
{
  // Captured from a RoboClaw 2x7A at address 0x86: request [0x86, 21] + firmware reply.
  const std::string text = "USB Roboclaw 2x7a v4.1.26\n";
  Bytes message = {0x86, 21};
  message.insert(message.end(), text.begin(), text.end());
  message.push_back(0);
  EXPECT_EQ(RoboclawSerial::crc16(message.data(), message.size()), 0x1134);
}

TEST(RoboclawSerial, StatusLengthDependsOnFirmware)
{
  EXPECT_EQ(RoboclawSerial::status_length_for_firmware("USB Roboclaw 2x7a v4.1.26"), 2u);
  EXPECT_EQ(RoboclawSerial::status_length_for_firmware("USB Roboclaw 2x7a v4.1.34"), 4u);
  EXPECT_EQ(RoboclawSerial::status_length_for_firmware("USB Roboclaw 2x7a v4.4.8"), 4u);
  EXPECT_EQ(RoboclawSerial::status_length_for_firmware("garbage"), 4u);
}

TEST(RoboclawSerial, RejectsBadAddressAndBaud)
{
  RoboclawSerial roboclaw;
  EXPECT_FALSE(roboclaw.open("/dev/null", 115200, 0x10, 20));
  EXPECT_FALSE(roboclaw.open("/dev/null", 1234, 0x80, 20));
}

TEST(RoboclawSerial, ReadsFirmware)
{
  FakeRoboclaw fake([](const Bytes & request) {
    const std::string text = "USB Roboclaw 2x7a v4.1.26\n";
    Bytes reply = {request[0], request[1]};
    reply.insert(reply.end(), text.begin(), text.end());
    reply.push_back(0);
    reply = with_crc(reply);
    return Bytes(reply.begin() + 2, reply.end());  // the CRC covers the request too
  });
  RoboclawSerial roboclaw;
  ASSERT_TRUE(roboclaw.open(fake.path(), 115200, 0x86, 100)) << roboclaw.last_error();
  std::string version;
  ASSERT_TRUE(roboclaw.read_firmware(version)) << roboclaw.last_error();
  EXPECT_EQ(version, "USB Roboclaw 2x7a v4.1.26");
}

TEST(RoboclawSerial, DriveDutySendsSignedBigEndianWithCrc)
{
  FakeRoboclaw fake([](const Bytes &) { return Bytes{0xFF}; });
  RoboclawSerial roboclaw;
  ASSERT_TRUE(roboclaw.open(fake.path(), 115200, 0x80, 100)) << roboclaw.last_error();
  ASSERT_TRUE(roboclaw.drive_duty(16384, -1)) << roboclaw.last_error();
  ASSERT_EQ(fake.requests().size(), 1u);
  EXPECT_EQ(fake.requests()[0], with_crc({0x80, 34, 0x40, 0x00, 0xFF, 0xFF}));
}

TEST(RoboclawSerial, DriveSpeedSendsFourBytesPerMotor)
{
  FakeRoboclaw fake([](const Bytes &) { return Bytes{0xFF}; });
  RoboclawSerial roboclaw;
  ASSERT_TRUE(roboclaw.open(fake.path(), 115200, 0x80, 100)) << roboclaw.last_error();
  ASSERT_TRUE(roboclaw.drive_speed(1000, -2)) << roboclaw.last_error();
  ASSERT_EQ(fake.requests().size(), 1u);
  EXPECT_EQ(
    fake.requests()[0],
    with_crc({0x80, 37, 0x00, 0x00, 0x03, 0xE8, 0xFF, 0xFF, 0xFF, 0xFE}));
}

TEST(RoboclawSerial, ReadsSignedEncoderCounts)
{
  FakeRoboclaw fake([](const Bytes & request) {
    Bytes reply = with_crc({request[0], request[1], 0x00, 0x00, 0x01, 0x00, 0xFF, 0xFF, 0xFF, 0x9C});
    return Bytes(reply.begin() + 2, reply.end());
  });
  RoboclawSerial roboclaw;
  ASSERT_TRUE(roboclaw.open(fake.path(), 115200, 0x80, 100)) << roboclaw.last_error();
  int32_t m1 = 0;
  int32_t m2 = 0;
  ASSERT_TRUE(roboclaw.read_encoders(m1, m2)) << roboclaw.last_error();
  EXPECT_EQ(m1, 256);
  EXPECT_EQ(m2, -100);
  EXPECT_EQ(fake.requests()[0], (Bytes{0x80, 78}));
}

TEST(RoboclawSerial, ReadsTwoAndFourByteStatus)
{
  FakeRoboclaw fake([](const Bytes & request) {
    Bytes reply = with_crc({request[0], request[1], 0x00, 0x08, 0x00, 0x01});
    return Bytes(reply.begin() + 2, reply.end());
  });
  RoboclawSerial roboclaw;
  ASSERT_TRUE(roboclaw.open(fake.path(), 115200, 0x80, 100)) << roboclaw.last_error();
  uint32_t status = 0;
  ASSERT_TRUE(roboclaw.read_status(status)) << roboclaw.last_error();
  EXPECT_EQ(status, 0x00080001u);  // main battery low + E-stop
}

TEST(RoboclawSerial, ReadsVelocityPid)
{
  // P=5.4663 (0x0005775F), I=1.03 (0x000107AE), D=0, QPPS=1500
  FakeRoboclaw fake([](const Bytes & request) {
    Bytes reply = with_crc({request[0], request[1], 0x00, 0x05, 0x77, 0x5F, 0x00, 0x01, 0x07,
                            0xAE, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x05, 0xDC});
    return Bytes(reply.begin() + 2, reply.end());
  });
  RoboclawSerial roboclaw;
  ASSERT_TRUE(roboclaw.open(fake.path(), 115200, 0x80, 100)) << roboclaw.last_error();
  double p = 0.0;
  double i = 0.0;
  double d = 0.0;
  uint32_t qpps = 0;
  ASSERT_TRUE(roboclaw.read_velocity_pid(2, p, i, d, qpps)) << roboclaw.last_error();
  EXPECT_NEAR(p, 5.4663, 1e-4);
  EXPECT_NEAR(i, 1.03, 1e-4);
  EXPECT_EQ(d, 0.0);
  EXPECT_EQ(qpps, 1500u);
  EXPECT_EQ(fake.requests()[0], (Bytes{0x80, 56}));
  EXPECT_FALSE(roboclaw.read_velocity_pid(3, p, i, d, qpps));
}

TEST(RoboclawSerial, DetectsCorruptReply)
{
  FakeRoboclaw fake([](const Bytes & request) {
    Bytes reply = with_crc({request[0], request[1], 0x00, 0x80});
    reply.back() ^= 0x01;
    return Bytes(reply.begin() + 2, reply.end());
  });
  RoboclawSerial roboclaw;
  ASSERT_TRUE(roboclaw.open(fake.path(), 115200, 0x80, 100)) << roboclaw.last_error();
  double volts = 0.0;
  EXPECT_FALSE(roboclaw.read_main_battery(volts));
  EXPECT_NE(roboclaw.last_error().find("CRC"), std::string::npos);
}

TEST(RoboclawSerial, TimesOutWhenControllerIsSilent)
{
  FakeRoboclaw fake([](const Bytes &) { return Bytes{}; });
  RoboclawSerial roboclaw;
  ASSERT_TRUE(roboclaw.open(fake.path(), 115200, 0x80, 30)) << roboclaw.last_error();
  EXPECT_FALSE(roboclaw.drive_duty(0, 0));
  EXPECT_NE(roboclaw.last_error().find("no reply"), std::string::npos);
}
