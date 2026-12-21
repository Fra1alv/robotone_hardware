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
 * @file fake_roboclaw.hpp
 * @version 0.1.0
 * @date 2026-12-21
 * @brief A simulated RoboClaw at a pseudo terminal, for the tests
 *
 */

#ifndef FAKE_ROBOCLAW_HPP_
#define FAKE_ROBOCLAW_HPP_

#include <poll.h>
#include <pty.h>
#include <termios.h>
#include <unistd.h>

#include <atomic>
#include <functional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "robotone_hardware/roboclaw_serial.hpp"

namespace fake
{
using robotone::hardware::RoboclawSerial;
using Bytes = std::vector<uint8_t>;

inline Bytes with_crc(Bytes data)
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

/// The answer to a read request: the data and its CRC, which covers the request too.
inline Bytes answer(const Bytes & request, const Bytes & data)
{
  Bytes all = {request[0], request[1]};
  all.insert(all.end(), data.begin(), data.end());
  all = with_crc(all);
  return Bytes(all.begin() + 2, all.end());
}
}  // namespace fake

#endif  // FAKE_ROBOCLAW_HPP_
