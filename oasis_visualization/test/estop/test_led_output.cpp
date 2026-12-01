/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "gpio/led_output.hpp"

#include <algorithm>
#include <stdexcept>

#include <gtest/gtest.h>

using namespace OASIS::Visualization;

namespace
{
class FakeLines final : public GpioLines
{
public:
  void Claim(const std::vector<unsigned int>& offsets) override
  {
    if (std::find(offsets.begin(), offsets.end(), busy) != offsets.end())
      throw std::runtime_error("busy GPIO");
    claimed = offsets;
  }

  void Write(std::uint64_t bits) override
  {
    std::lock_guard lock(mutex);
    EXPECT_FALSE(released);
    EXPECT_FALSE(claimed.empty());
    writes.push_back(bits);
    changed.notify_all();
    if (fail_write && bits)
      throw std::runtime_error("write failed");
  }

  void Release() noexcept override
  {
    std::lock_guard lock(mutex);
    EXPECT_FALSE(released);
    released = true;
    changed.notify_all();
  }

  bool Saw(std::uint64_t bits)
  {
    std::unique_lock lock(mutex);
    return changed.wait_for(
        lock, std::chrono::seconds(2),
        [&] { return std::find(writes.begin(), writes.end(), bits) != writes.end(); });
  }

  std::mutex mutex;
  std::condition_variable changed;
  std::vector<unsigned int> claimed;
  std::vector<std::uint64_t> writes;
  unsigned int busy{99};
  bool fail_write{false};
  bool released{false};
};

TEST(LedOutputTest, DiscoveryOnlyClaimsVerifiedLinesAndBlacksOutBeforeRelease)
{
  FakeLines gpio;
  {
    LedOutput output(gpio, {18, 19}, {});
    EXPECT_EQ(gpio.claimed, (std::vector<unsigned int>{18, 19}));
    ASSERT_TRUE(gpio.Saw(0));
    output.SetBrightness({0.5, 0.5, 0.5});
    ASSERT_TRUE(gpio.Saw(3));
    std::unique_lock lock(gpio.mutex);
    ASSERT_TRUE(gpio.changed.wait_for(lock, std::chrono::seconds(2),
                                      [&]
                                      {
                                        const auto on =
                                            std::find(gpio.writes.begin(), gpio.writes.end(), 3);
                                        return std::find(on, gpio.writes.end(), 0) !=
                                               gpio.writes.end();
                                      }));
  }
  ASSERT_TRUE(gpio.released);
  ASSERT_FALSE(gpio.writes.empty());
  EXPECT_EQ(gpio.writes.back(), 0U);
  for (const auto bits : gpio.writes)
    EXPECT_TRUE(bits == 0 || bits == 3);
}

TEST(LedOutputTest, MappedUsesOnlyTheThreeSelectedLines)
{
  FakeLines gpio;
  {
    LedOutput output(gpio, {18, 19, 21, 22}, {22, 18, 21});
    EXPECT_EQ(gpio.claimed, (std::vector<unsigned int>{22, 18, 21}));
    output.SetBrightness({1.0, 0.0, 1.0});
    ASSERT_TRUE(gpio.Saw(5));
    output.SetBrightness({0.0, 1.0, 0.0});
    ASSERT_TRUE(gpio.Saw(2));
  }
  EXPECT_TRUE(gpio.released);
  EXPECT_EQ(gpio.writes.back(), 0U);
}

TEST(LedOutputTest, RejectsReservedUnverifiedDuplicateAndOccupiedLinesBeforeWriting)
{
  FakeLines gpio;
  for (const int pin : {-1, 0, 1, 2, 3, 7, 8, 9, 10, 11, 12, 13, 14, 15, 28, 42})
    EXPECT_THROW(LedOutput(gpio, {18, pin}, {}), std::invalid_argument);
  EXPECT_THROW(LedOutput(gpio, {18, 19}, {18, 19, 21}), std::invalid_argument);
  EXPECT_THROW(LedOutput(gpio, {18, 19}, {18, 19, 18}), std::invalid_argument);
  EXPECT_THROW(LedOutput(gpio, {18, 19}, {18, 19}), std::invalid_argument);
  EXPECT_THROW(LedOutput(gpio, {18, 18}, {}), std::invalid_argument);
  gpio.busy = 19;
  EXPECT_THROW(LedOutput(gpio, {18, 19}, {}), std::runtime_error);
  {
    LedOutput empty(gpio, {}, {});
  }
  EXPECT_TRUE(gpio.claimed.empty());
  EXPECT_TRUE(gpio.writes.empty());
}

TEST(LedOutputTest, WriteFailureBlacksOutReleasesAndReportsError)
{
  FakeLines gpio;
  gpio.fail_write = true;
  LedOutput output(gpio, {18}, {});
  output.SetBrightness({1, 1, 1});
  {
    std::unique_lock lock(gpio.mutex);
    ASSERT_TRUE(
        gpio.changed.wait_for(lock, std::chrono::seconds(2), [&] { return gpio.released; }));
    ASSERT_EQ(gpio.writes.back(), 0U);
  }
  EXPECT_THROW(output.SetBrightness({}), std::runtime_error);
}
} // namespace
