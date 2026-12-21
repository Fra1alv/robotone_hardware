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
 * @file test_lidar_motor.cpp
 * @version 0.1.0
 * @date 2026-12-17
 * @brief Tests of the LiDAR start, with a pseudo terminal instead of the LiDAR
 *
 */

#include <gtest/gtest.h>

#include <fcntl.h>
#include <poll.h>
#include <pty.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <fstream>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "robotone_hardware/lidar_motor.hpp"

using robotone::hardware::LidarMotor;
using robotone::hardware::PacketCounter;

namespace
{
/// Answers like the X4, or not at all
class FakeLidar
{
public:
  explicit FakeLidar(bool works)
  {
    char name[100];
    EXPECT_EQ(openpty(&master_, &slave_, name, nullptr, nullptr), 0);
    port = name;
    thread_ = std::thread([this, works]() {Run(works);});
  }
  ~FakeLidar()
  {
    end_ = true;
    thread_.join();
    close(master_);
    close(slave_);
  }

  std::string port;
  std::vector<uint8_t> commands;        // read it only after the LiDAR was started

private:
  void Run(bool works)
  {
    bool scans = false;
    const std::vector<uint8_t> packet = {0xAA, 0x55, 0x00, 0x28, 0x01, 0xAA, 0xAA, 0x10};
    while (!end_) {
      pollfd ready{master_, POLLIN, 0};
      if (poll(&ready, 1, 5) > 0) {
        uint8_t data[100];
        const auto length = read(master_, data, sizeof(data));
        for (int i = 0; i < length; ++i) {
          if (data[i] != 0xA5) {
            commands.push_back(data[i]);
            scans = works && data[i] == 0x60;
          }
        }
      }
      if (scans) {
        EXPECT_GT(write(master_, packet.data(), packet.size()), 0);
      }
    }
  }

  int master_ = -1, slave_ = -1;
  std::atomic<bool> end_{false};
  std::thread thread_;
};
}  // namespace

TEST(PacketCounter, CountsPacketsThatAreCutInTwo)
{
  PacketCounter counter;
  const uint8_t one[] = {0xAA, 0x55, 1, 2, 0xAA}, two[] = {0x55, 3, 0xAA, 0xAA, 0x55, 0x55};
  counter.Add(one, sizeof(one));
  EXPECT_EQ(counter.GetCount(), 1);
  counter.Add(two, sizeof(two));
  EXPECT_EQ(counter.GetCount(), 3);
}

TEST(LidarMotor, StartsAndLeavesItQuietForTheDriver)
{
  FakeLidar lidar(true);
  EXPECT_TRUE(LidarMotor(lidar.port).Start());
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  EXPECT_EQ(lidar.commands, (std::vector<uint8_t>{0x65, 0x60, 0x65}));
}

TEST(LidarMotor, GivesUpAfterTwoAttempts)
{
  FakeLidar lidar(false);
  EXPECT_FALSE(LidarMotor(lidar.port).Start());
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  EXPECT_EQ(lidar.commands, (std::vector<uint8_t>{0x65, 0x60, 0x65, 0x65, 0x60, 0x65}));
}

TEST(LidarMotor, PortFromSettings)
{
  using robotone::hardware::PortFromSettings;
  std::istringstream plain(
    "ydlidar_ros2_driver_node:\n  ros__parameters:\n    port: /dev/ttyUSB0\n"
    "    baudrate: 128000\n");
  EXPECT_EQ(PortFromSettings(plain), "/dev/ttyUSB0");
  std::istringstream decorated(
    "# port: /dev/wrong\n  support: 1\n  port:  \"/dev/lidar\"  # ours\r\n");
  EXPECT_EQ(PortFromSettings(decorated), "/dev/lidar");
  std::istringstream none("frame_id: lidar_link\nsupport_motor_dtr: true\n");
  EXPECT_EQ(PortFromSettings(none), "");
  std::istringstream empty("port:\n");
  EXPECT_EQ(PortFromSettings(empty), "");
}

TEST(LidarMotor, TheRealSettingsFileNamesAPort)
{
  std::ifstream settings(SETTINGS_FILE);
  ASSERT_TRUE(settings.is_open());
  EXPECT_EQ(robotone::hardware::PortFromSettings(settings).rfind("/dev/", 0), 0u);
}

TEST(LidarMotor, NotConnected)
{
  EXPECT_FALSE(LidarMotor("/dev/no_lidar_here").Start());
  EXPECT_FALSE(LidarMotor("/dev/null").Start());
}
