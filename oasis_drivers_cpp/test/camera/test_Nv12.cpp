/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "camera/Authorization.hpp"
#include "camera/CaptureClock.hpp"
#include "camera/LatestFrame.hpp"
#include "camera/Nv12.hpp"

#include <array>
#include <future>
#include <vector>

#include <gtest/gtest.h>

using namespace OASIS::Camera;

TEST(Nv12, PacksOnlyVisibleBytesFromIndependentAllocations)
{
  std::vector<uint8_t> y{1, 2, 3, 4, 99, 5, 6, 7, 8, 99, 9, 10, 11, 12, 99, 13, 14, 15, 16};
  std::vector<uint8_t> uv{17, 18, 19, 20, 88, 88, 88, 21, 22, 23, 24};
  Nv12View view(4, 4, {y, 4, 4, 5}, {uv, 2, 2, 7});
  std::vector<uint8_t> packed(PackedSize(4, 4));
  view.Pack(packed);
  ASSERT_EQ(packed.size(), 24u);
  for (unsigned i = 0; i < packed.size(); ++i)
    EXPECT_EQ(packed[i], i + 1);
  EXPECT_THROW(view.Pack(y), std::length_error);
  EXPECT_THROW(Nv12View(4, 4, {y, 4, 4, 6}, {uv, 2, 2, 7}), std::invalid_argument);
  EXPECT_THROW(Nv12View(4, 4, {y, 4, 4, 5}, {uv, 4, 2, 7}), std::invalid_argument);
  EXPECT_THROW(Nv12View(4, 4, {y, 4, 4, 5}, {uv, 2, 2, 3}), std::invalid_argument);
  EXPECT_THROW(PackedSize(4, 3), std::invalid_argument);
  EXPECT_THROW(PackedSize(0, 4), std::invalid_argument);
  EXPECT_THROW(PackedSize(SIZE_MAX - 1, 4), std::invalid_argument);
  EXPECT_THROW(PackedSize(65536, 65534), std::length_error);
  EXPECT_THROW(BgrSize(65536, 65534), std::length_error);
}

TEST(Nv12, ConvertsKnownNonNeutralColorDirectlyToBgr)
{
  // Repeated Y=100 Cb=90 Cr=200. References use the respective ITU matrix
  std::array<uint8_t, 128> y, uv;
  y.fill(100);
  for (size_t i = 0; i < uv.size(); i += 2)
  {
    uv[i] = 90;
    uv[i + 1] = 200;
  }
  Nv12View view(16, 4, {y, 16, 4, 16}, {uv, 8, 2, 16});
  std::array<uint8_t, 192> bgr{};
  BgrConverter converter;
  auto check = [&](bool full, const char* matrix, std::array<int, 3> expected)
  {
    converter.Convert(view, full, {matrix, "reported"}, bgr);
    for (size_t i = 0; i < bgr.size(); ++i)
      EXPECT_NEAR(bgr[i], expected[i % 3], 3);
  };
  check(false, "601", {21, 54, 213});
  check(false, "709", {18, 68, 227});
  check(true, "601", {33, 62, 201});
  check(true, "709", {29, 73, 213});
}

TEST(Nv12, ReportsMissingUnsupportedAndOverriddenMetadata)
{
  Color color{};
  EXPECT_EQ(Interpret(color, "").source, "absent");
  color.matrix = "unrecognized";
  EXPECT_EQ(Interpret(color, "").source, "unsupported");
  EXPECT_EQ(Interpret(color, "601").source, "override");
  EXPECT_EQ(color.matrix, "unrecognized");
  color.matrix = "ITU_R_709_2";
  EXPECT_EQ(Interpret(color, "").matrix, "709");
  color.transfer = "SMPTE_ST_2084_PQ";
  EXPECT_TRUE(Interpret(color, "601").matrix.empty());
  EXPECT_THROW(Interpret(color, "bad"), std::invalid_argument);
}

TEST(CameraClock, MapsAcquisitionAndRejectsInvalidOrDiscontinuousBasis)
{
  CaptureClock clock;
  EXPECT_EQ(clock.Map(10, 15, 1015), 1010);
  EXPECT_FALSE(clock.Map(-1, 15, 1015));
  EXPECT_FALSE(clock.Map(20, 15, 1015));
  EXPECT_FALSE(clock.Map(9, 15, 1015));
  EXPECT_TRUE(clock.Changed());
  EXPECT_EQ(clock.Map(20, 30, 1030), 1020);
  EXPECT_FALSE(clock.Map(30, 40, 999999999));
  EXPECT_TRUE(clock.Changed());
  EXPECT_EQ(clock.Map(40, 50, 999999999), 999999989);
}

TEST(CameraCadence, SelectsActualSamplesAndRecoversWithoutWaitingAfterDrops)
{
  FrameCadence cadence;
  EXPECT_TRUE(cadence.Select(0, 30, 2));
  EXPECT_FALSE(cadence.Select(33'340'000, 30, 2));
  EXPECT_TRUE(cadence.Select(66'660'000, 30, 2));
  EXPECT_TRUE(cadence.Select(133'330'000, 30, 2));
  EXPECT_TRUE(cadence.Select(233'330'000, 30, 2));
  EXPECT_FALSE(cadence.Select(266'666'667, 30, 2));
  cadence = {};
  EXPECT_TRUE(cadence.Select(1, 30, 2));
  EXPECT_TRUE(cadence.Select(2, 15, 1));
}

TEST(CameraMailbox, ReplacesFlushesAndClosesWhileConsumerWaits)
{
  LatestFrame<int> queue;
  auto first = std::make_shared<int>(1);
  std::weak_ptr<int> reference = first;
  EXPECT_FALSE(queue.Put(std::move(first)));
  EXPECT_TRUE(queue.Put(std::make_shared<int>(2)));
  EXPECT_TRUE(reference.expired());
  auto acquired = queue.Take();
  queue.Put(std::make_shared<int>(3));
  queue.Flush();
  EXPECT_EQ(*acquired, 2);
  auto waiter = std::async(std::launch::async, [&] { return queue.Take(); });
  queue.Close();
  EXPECT_EQ(waiter.get(), nullptr);
  EXPECT_FALSE(queue.Put(std::make_shared<int>(4)));
  EXPECT_EQ(queue.Take(), nullptr);
}

TEST(CameraAuthorization, PendingCompletionCanOutliveShutdown)
{
  Authorization::Completion complete;
  int requests = 0;
  auto request = [&](auto callback)
  {
    ++requests;
    complete = callback;
  };
  Permission state = Permission::Undetermined;
  auto query = [&] { return state; };
  {
    Authorization access;
    EXPECT_FALSE(access.Ready(query, request));
    EXPECT_FALSE(access.Ready(query, request));
    EXPECT_EQ(requests, 1);
  }
  ASSERT_TRUE(complete);
  complete();
  Authorization access;
  EXPECT_FALSE(access.Ready(query, request));
  state = Permission::Authorized;
  complete();
  EXPECT_TRUE(access.Ready(query, request));
  state = Permission::Denied;
  EXPECT_THROW(access.Ready(query, request), std::invalid_argument);
  state = Permission::Restricted;
  EXPECT_THROW(access.Ready(query, request), std::invalid_argument);
  EXPECT_EQ(requests, 2);
}
