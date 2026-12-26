/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "train/camera_layer.hpp"
#include "train/raster_bands.hpp"

#include <cstring>
#include <random>

#include <gtest/gtest.h>

namespace
{
using namespace OASIS::TRAIN;
using Point = cv::Vec3f;

// Independent scalar oracle. Keep the original edge order and strict test.
void Reference(cv::Mat& depth, cv::Mat& layer, std::span<const Point> face, cv::Vec3b color)
{
  for (int y = 0; y < depth.rows; ++y)
  {
    Point left{}, right{};
    bool first = true;
    auto previous = face.back();
    for (auto p : face)
    {
      auto a = previous, b = p;
      previous = p;
      if (a[1] > b[1])
        std::swap(a, b);
      if (y < a[1] || y >= b[1])
        continue;
      const auto hit = a + (b - a) * ((y - a[1]) / (b[1] - a[1]));
      if (first || hit[0] < left[0])
        left = hit;
      if (first || hit[0] > right[0])
        right = hit;
      first = false;
    }
    for (int x = std::max(0, cvCeil(left[0])); x < std::min(depth.cols, cvCeil(right[0])); ++x)
    {
      const float slope = (right[2] - left[2]) / (right[0] - left[0]);
      const float z = left[2] + slope * (x - left[0]);
      if (z > depth.at<float>(y, x))
      {
        depth.at<float>(y, x) = z;
        layer.at<cv::Vec3b>(y, x) = color;
      }
    }
  }
}

TEST(RasterBands, FirstWinnerAcrossSharedEdgesAndPartialBands)
{
  // Odd strides and a submatrix catch stores outside the final vector
  const cv::Size size(641, 353);
  const cv::Rect inside(1, 1, size.width, size.height);
  cv::Mat expected = cv::Mat::zeros(size, CV_32F);
  cv::Mat colors = cv::Mat::zeros(size, CV_8UC3);
  RasterBands<6> bands(size);
  auto add = [&](std::span<const Point> v, cv::Vec3b color)
  {
    bands.Add(v.data(), static_cast<int>(v.size()), color);
    Reference(expected, colors, v, color);
  };

  // A uniform depth tie and a shared diagonal cross eleven full bands
  const Point a(-1, 0, .25f), b(641, 0, .25f), c(641, 352, .25f), d(-1, 352, .25f);
  add(std::array{a, b, c}, {3, 4, 5});
  add(std::array{a, c, d}, {5, 6, 7});
  add(std::array{c, b, a}, {8, 9, 10});

  // Horizontal, nearly degenerate and subpixel edges at the band boundary
  add(std::array{Point(0, 32, 2), Point(500, 32, 3), Point(641, 32, 4)}, {12, 13, 14});
  add(std::array{Point(-2, 31.99999f, 2), Point(577, 32, 3), Point(641, 32.00001f, 4)},
      {15, 16, 17});
  add(std::array{Point(17.25f, 0, 1), Point(18.01f, 321, 1), Point(17.75f, 352, 1)}, {22, 23, 24});

  // Clip triangles through the eye, including very distant endpoints
  std::mt19937 random(471);
  std::uniform_real_distribution<float> u(-1200.f, 1800.f);
  for (int i = 0; i < 180; ++i)
  {
    Point face[] = {{u(random), u(random), i % 2 ? -.01f : 1.f},
                    {u(random), u(random), .05f},
                    {u(random), u(random), i % 3 ? 2.f : 100000.f}};
    Point clipped[4];
    const int count = ClipNear(face, clipped);
    ASSERT_GE(count, 3);
    add(std::span(clipped).first(count), cv::Vec3b(i, 255 - i, 2));
  }
  for (bool material : {false, true})
    for (int repeat = 0; repeat < 3; ++repeat)
    {
      cv::Mat all(size + cv::Size(2, 2), CV_32F, cv::Scalar(-1));
      cv::Mat depth = all(inside);
      cv::Mat layer = cv::Mat::zeros(size, CV_8UC3);
      bands.Draw(depth, material ? &layer : nullptr, [](cv::Range) {});
      for (int y = 0; y < size.height; ++y)
      {
        ASSERT_EQ(std::memcmp(depth.ptr(y), expected.ptr(y), size.width * sizeof(float)), 0) << y;
        if (material)
          ASSERT_EQ(std::memcmp(layer.ptr(y), colors.ptr(y), size.width * 3), 0) << y;
      }
      depth.setTo(-1);
      EXPECT_EQ(cv::countNonZero(all != -1), 0);
    }
}

TEST(RasterBands, SharedBufferAndEqualDepthKeepFirstMaterial)
{
  const cv::Size size(41, 51);
  cv::Mat depth(size, CV_32F, cv::Scalar(.25));
  cv::Mat layer = cv::Mat::zeros(size, CV_8UC3);
  const Point quad[] = {{-20, -1, 1}, {50, -1, 1}, {50, 48, 1}, {-20, 48, 1}};
  RasterBands<4> bands(size);
  const cv::Vec3b first(1, 2, 3);
  bands.Add(quad, 4, first);
  bands.Add(quad, 4, {4, 5, 6});
  depth.at<float>(16, 16) = 2;
  bands.Draw(depth, &layer, [](cv::Range) {}, false);
  EXPECT_EQ(layer.at<cv::Vec3b>(32, 16), first);
  EXPECT_EQ(layer.at<cv::Vec3b>(16, 16), cv::Vec3b());
  EXPECT_EQ(depth.at<float>(16, 16), 2);
  EXPECT_EQ(depth.at<float>(48, 0), .25f);
}

TEST(RasterBands, IntersectingGuidesPreserveDepthAndDrawOrderThroughEye)
{
  const cv::Size size(640, 360);
  const Lens lens{cv::Matx33d(420, 0, 320, 0, 420, 180, 0, 0, 1)};
  CameraGuide guide(size, lens.k);
  const cv::Affine3d left(cv::Vec3d(0, .23, 0), cv::Vec3d(-.06, .25, 0));
  const cv::Affine3d right(cv::Vec3d(0, -.23, 0), cv::Vec3d(.06, .25, 0));
  const cv::Vec3d blue(255, 12, 10), red(20, 8, 255);
  CameraLayer pair;
  pair.cameras.emplace_back(nullptr, left, &guide, blue);
  pair.cameras.emplace_back(nullptr, right, &guide, red);
  const uint64_t background = (uint64_t{std::bit_cast<uint32_t>(.1f)} << 32) | 0x01152637;
  std::vector<uint64_t> initial(size.area(), background);
  for (size_t i = 0; i < initial.size(); i += 7)
    initial[i] |= KEEP_INK;
  bool orderMatters = false;
  for (double z : {.65, .051, .049, 0., -.1, -.6})
  {
    const cv::Affine3d eye(cv::Matx33d::eye(), cv::Vec3d(0, -.25, z));
    auto actual = initial, expected = initial, reversed = initial;
    pair.Draw(size, eye, lens, actual);
    guide.Draw(size, eye, left, lens, expected, blue, 1., {});
    guide.Draw(size, eye, right, lens, expected, red, 1., {});
    guide.Draw(size, eye, right, lens, reversed, red, 1., {});
    guide.Draw(size, eye, left, lens, reversed, blue, 1., {});
    EXPECT_EQ(actual, expected);
    orderMatters |= reversed != actual;
    for (size_t i = 0; i < actual.size(); ++i)
    {
      const auto keep = (initial[i] & KEEP_INK) ? ~uint64_t{} : ~uint64_t{0xffffff};
      ASSERT_EQ(actual[i] & keep, initial[i] & keep);
    }
  }
  EXPECT_TRUE(orderMatters);
}
} // namespace
