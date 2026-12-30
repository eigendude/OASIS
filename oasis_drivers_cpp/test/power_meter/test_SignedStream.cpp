/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "power_meter/SignedStream.hpp"

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <stdexcept>

#include <gtest/gtest.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

namespace OASIS::PowerMeter
{
namespace
{
class FixtureDevice : public IAcs37800Device
{
public:
  std::optional<std::uint32_t> ReadInstantaneous() override
  {
    ++reads;
    if (reads > 1)
      throw std::runtime_error("bus");
    return 0xffff0002;
  }
  Sample ReadSample() override { return {}; }
  const Acs37800DeviceInfo& GetInfo() const override { return info; }
  const Acs37800Diagnostics& GetDiagnostics() const override { return diagnostics; }
  Acs37800DeviceInfo info{};
  Acs37800Diagnostics diagnostics{};
  int reads{};
};
} // namespace

TEST(SignedStream, NoReadAfterDeadlineAndPreservesFailures)
{
  using namespace std::chrono_literals;
  using Clock = SignedStream::Clock;
  char folder[] = "/tmp/meter-XXXXXX";
  ASSERT_NE(mkdtemp(folder), nullptr);
  const auto path = std::string(folder) + "/observer";
  int server = socket(AF_UNIX, SOCK_SEQPACKET | SOCK_NONBLOCK, 0);
  ASSERT_GE(server, 0);
  sockaddr_un a{};
  a.sun_family = AF_UNIX;
  std::memcpy(a.sun_path, path.c_str(), path.size() + 1);
  ASSERT_EQ(bind(server, reinterpret_cast<sockaddr*>(&a), sizeof(a)), 0);
  ASSERT_EQ(listen(server, 1), 0);
  SignedStream stream;
  stream.Configure(path);
  EXPECT_EQ(stream.Slots(), 0U);
  int peer = accept(server, nullptr, nullptr);
  ASSERT_GE(peer, 0);
  auto request = [peer](Clock::time_point t)
  {
    std::uint64_t words[] = {
        3, 3,
        static_cast<std::uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(t.time_since_epoch()).count())};
    ASSERT_EQ(send(peer, words, sizeof(words), MSG_NOSIGNAL), sizeof(words));
  };
  request(Clock::now() - 1ms);
  EXPECT_EQ(stream.Slots(), 0U);
  request(Clock::now() + 200ms);
  ASSERT_EQ(stream.Slots(), 3U);
  FixtureDevice device;
  const Acs37800Config config{30, 2000000, 8200, 4, 1023, std::nullopt};
  for (unsigned i = 0; i < 3; ++i)
  {
    stream.Capture(device, config, 6, 42, i, 3, Clock::now() + (i == 0 ? -1ms : 100ms), {}, {});
    char buf[768]{};
    ASSERT_GT(recv(peer, buf, sizeof(buf) - 1, MSG_DONTWAIT), 0);
    std::string line(buf);
    EXPECT_TRUE(line.starts_with("3,"));
    EXPECT_NE(line.find(i == 0   ? ",1,0,0,0,"
                        : i == 1 ? ",0,4294901762,-1,2,"
                                 : ",2,0,0,0,"),
              std::string::npos);
    EXPECT_EQ(std::count(line.begin(), line.end(), ','), 29);
  }
  EXPECT_EQ(device.reads, 2);
  const std::uint64_t v4[] = {
      4, 1,
      static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                     (Clock::now() + 200ms).time_since_epoch())
                                     .count())};
  ASSERT_EQ(send(peer, v4, sizeof(v4), MSG_NOSIGNAL), sizeof(v4));
  ASSERT_EQ(stream.Slots(), 1U);
  device.info.transfers = 1;
  device.info.scan[0] = {0x20, 123, 101, 102, true};
  stream.Capture(device, config, 6, 42, 0, 1, Clock::now() - 1ms, {}, {},
                 {11, 44, 3, 1, 8, 112, 96});
  std::uint64_t buf[140]{};
  ASSERT_EQ(recv(peer, buf, sizeof(buf), MSG_DONTWAIT), (24 + 13 * 5) * 8);
  EXPECT_EQ(buf[0], 4U);
  EXPECT_EQ(buf[5], 44U);
  EXPECT_EQ(buf[16], 1U);
  EXPECT_EQ(buf[85], 123U);
  EXPECT_EQ(device.reads, 2);
  close(peer);
  EXPECT_EQ(stream.Slots(), 0U);
  close(server);
  std::filesystem::remove(path);
  std::filesystem::remove(folder);
}
} // namespace OASIS::PowerMeter
