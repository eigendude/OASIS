/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "train/boxcar_flow.hpp"
#include "train/messages.hpp"

#include <gtest/gtest.h>
#include <opencv2/imgproc.hpp>

using namespace OASIS::TRAIN;
namespace
{
class FlowTest : public testing::Test
{
protected:
  Scene scene{SurveyPath()};
  BoxcarFlow flow{scene};
  // Look at the first straight from its side at 500 px/m
  FlowFrame Frame(int i, double s = .05, double shift = 0, double up = 0)
  {
    FlowFrame f;
    f.event.source = 2;
    f.event.ns = 1000000000LL + i * 50000000LL;
    f.poseNs = f.event.ns;
    f.event.count = 1;
    f.event.peaks[0] = {s, .008, .9, .016, 1};
    f.lens.k = {500, 0, 320, 0, 500, 240, 0, 0, 1};
    f.lens.optical = cv::Affine3d(cv::Matx33d(1, 0, 0, 0, 0, -1, 0, 1, 0), cv::Vec3d(0, .08, .82));
    cv::Mat texture(480, 640, CV_8U);
    cv::RNG(31).fill(texture, cv::RNG::UNIFORM, 0, 255);
    cv::warpAffine(texture, f.gray, cv::Matx23d(1, 0, shift, 0, 1, up), texture.size());
    return f;
  }
};

TEST_F(FlowTest, SignedMotionFromNativePixels)
{
  auto a = Frame(0), b = Frame(1, .058, 4), c = Frame(2);
  EXPECT_STREQ(flow.Update(a).status, "anchor");
  EXPECT_STREQ(flow.Update(b).status, "tracked");
  EXPECT_EQ(b.event.from, a.event.ns);
  EXPECT_GE(b.event.support, 4);
  EXPECT_NEAR(b.event.speed, .16, .02);
  EXPECT_GE(b.event.speedScale, .025);
  EXPECT_STREQ(flow.Update(c).status, "tracked");
  EXPECT_NEAR(c.event.speed, -.16, .02);
}

TEST_F(FlowTest, ReprojectsCameraMotion)
{
  auto a = Frame(0), b = Frame(1, .05, 4);
  flow.Update(a);
  b.lens.optical.translation(b.lens.optical.translation() + cv::Vec3d(.008, 0, 0));
  EXPECT_STREQ(flow.Update(b).status, "tracked");
  EXPECT_NEAR(b.event.speed, 0, .01);
}

TEST_F(FlowTest, RejectsClutterTransverseAndTextureless)
{
  for (auto b : {Frame(1, .085), Frame(1, .05, 0, 4), Frame(1)})
  {
    auto a = Frame(0);
    if (b.event.peaks[0].s == .05 && cv::norm(b.gray, a.gray) == 0)
      b.gray.setTo(0);
    flow.Update(a);
    flow.Update(b);
    EXPECT_EQ(b.event.from, 0);
    EXPECT_EQ(b.event.support, 0);
    flow.Reset();
  }
}

TEST_F(FlowTest, MissPartialAndRivalBreakSupport)
{
  for (int test = 0; test < 4; test++)
  {
    auto a = Frame(0), b = Frame(1), c = Frame(2);
    if (test == 0)
      b.event.count = 0;
    if (test == 1)
      b.event.peaks[0].support = .5;
    if (test == 2)
    {
      b.event.count = 2;
      b.event.peaks[1] = {2, .008, .89, .016, 1};
    }
    if (test == 3)
      b.event.provisional = true;
    flow.Update(a);
    EXPECT_FALSE(flow.Update(b).located);
    EXPECT_STREQ(flow.Update(c).status, "anchor");
  }
}

TEST_F(FlowTest, NoPairAcrossClockLensCameraOrMapCut)
{
  for (int test = 0; test < 7; test++)
  {
    auto a = Frame(0), b = Frame(1);
    if (test == 0)
      b.generation++;
    if (test == 1)
      b.revision++;
    if (test == 2)
      b.lens.k(0, 0)++;
    if (test == 3)
      b.event.source = 1;
    if (test == 4)
      b.event.ns = a.event.ns;
    if (test == 5)
      b.event.ns = a.event.ns + 250000000;
    if (test == 6)
      b.event.ns = a.event.ns - 1;
    flow.Update(a);
    flow.Update(b);
    EXPECT_EQ(b.event.from, 0);
    flow.Reset();
  }
}
} // namespace

TEST_F(FlowTest, MotionAndPositionRetainSharedErrors)
{
  auto a = Frame(0), b = Frame(1, .062, 4);
  flow.Update(a);
  auto result = flow.Update(b);
  ASSERT_STREQ(result.status, "tracked");
  EXPECT_GT(result.weight, 0);
  EXPECT_LT(result.position, .062);
  EXPECT_GT(result.position, .058);
  const auto& m = result.envelope;
  EXPECT_GT(m(0, 1), 0);
  EXPECT_NEAR(m(1, 2) * .05, m(1, 1), 1e-12);
  EXPECT_NEAR(m(2, 2) * .05 * .05, m(1, 1), 1e-12);
  EXPECT_NEAR(m(0, 2) * .05, m(0, 1), 1e-12);
  EXPECT_GT(m(0, 0), .024 * .024);
  auto c = Frame(2, .062, 4);
  auto next = flow.Update(c);
  ASSERT_STREQ(next.status, "tracked");
  EXPECT_NEAR(next.position, .062, .0001);
}

TEST(FlowPixelsTest, BorrowsPaddedLumaWithoutIncludingChroma)
{
  std::vector<uint8_t> data(12 * 6, 149);
  std::fill(data.begin(), data.begin() + 12 * 4, 23);
  const auto raw = FlowPixels("nv12", 8, 4, 12, data);
  const auto y = FlowLuma(raw);
  ASSERT_EQ(y.size(), cv::Size(8, 4));
  EXPECT_EQ(y.data, data.data());
  EXPECT_EQ(y.step[0], 12u);
  EXPECT_EQ(y.at<uchar>(3, 7), 23);
  EXPECT_EQ(raw.at<uchar>(4, 0), 149);
  EXPECT_TRUE(FlowPixels("nv12", 7, 4, 12, data).empty());
  EXPECT_TRUE(FlowPixels("nv21", 8, 4, 12, data).empty());
  data.pop_back();
  EXPECT_TRUE(FlowPixels("nv12", 8, 4, 12, data).empty());
  data.assign(4 * 24, 91);
  auto gray = FlowLuma(FlowPixels("bgr8", 8, 4, 24, data));
  EXPECT_EQ(gray.size(), cv::Size(8, 4));
  EXPECT_NE(gray.data, data.data());
  EXPECT_EQ(gray.at<uchar>(3, 7), 91);
}
