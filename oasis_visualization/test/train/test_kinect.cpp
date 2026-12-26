/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "ros/registration_trace.hpp"
#include "train/kinect.hpp"

#include <algorithm>
#include <bit>

#include <gtest/gtest.h>

using namespace OASIS::TRAIN;

namespace
{
const cv::Affine3d HOME(cv::Vec3d(-CV_PI / 2 - .16, 0, 0), cv::Vec3d(4., 1.7, .5));
const Lens RGB{cv::Matx33d(1066.915, 0, 955.508, 0, 1066.327, 534.798, 0, 0, 1)};

const CameraGuide GUIDE({1920, 1080}, RGB.k);

TEST(Kinect, KeepsRgbAtRegisteredCenterAndStandLevel)
{
  const Kinect model(HOME.inv(), GUIDE, .17);
  EXPECT_LT(cv::norm(model.Head().translation() - HOME.translation()), 1e-10);
  EXPECT_NEAR(model.Head().rotation()(2, 2), -std::sin(.17), 1e-10);
  EXPECT_NEAR(model.Stand().rotation()(2, 1), -1., 1e-10);
  EXPECT_NEAR(model.Stand().rotation()(2, 2), 0., 1e-10);
  EXPECT_NEAR((model.Head().inv() * model.Infrared())[0], -.05245944, 1e-8);
  for (const auto& invalid :
       {std::optional<double>{}, std::optional<double>{-.5}, std::optional<double>{NAN}})
    EXPECT_LT(cv::norm(Kinect(HOME.inv(), GUIDE, invalid).Head().matrix - HOME.matrix), 1e-10);
}

TEST(Kinect, CurvedRimStaysOnRectifiedRgbRays)
{
  CameraGuide rgb({1920, 1080}, RGB.k);
  ASSERT_TRUE(rgb.SetDistortion(PlumbBob(.00991305, .0040588, -.00054865, .00097251, -.01217882)));
  for (int col : {0, CameraGuide::COLS - 1})
    for (int row : {0, CameraGuide::ROWS - 1})
    {
      const auto p = rgb.Point(col, row);
      EXPECT_GT(std::abs(p[2] - .50), 1e-5);
      const auto uv = RGB.Project(p);
      EXPECT_NEAR(uv.x, col ? 1919. : 0., 1e-6);
      EXPECT_NEAR(uv.y, row ? 1079. : 0., 1e-6);
    }
}

TEST(Kinect, DepthTestsLitFrontAndTransparentEdges)
{
  const cv::Size size(640, 360);
  const Lens lens{cv::Matx33d(480, 0, 320, 0, 480, 180, 0, 0, 1)};
  const CameraGuide guide(size, lens.k);
  const Kinect model(HOME.inv(), guide);
  // Face the optical center from 1.5 m away
  const cv::Affine3d front(cv::Vec3d(0, CV_PI, 0), cv::Vec3d(0, 0, 1.5));
  const auto view = front * HOME.inv();
  std::vector<uint64_t> pixels(size.area());
  model.Draw(size, HOME.inv(), lens, pixels);
  EXPECT_TRUE(std::ranges::all_of(pixels, [](uint64_t p) { return p == 0; }));

  model.Draw(size, view, lens, pixels);
  int white = 0, cyan = 0;
  for (int y = 0; y < size.height; ++y)
    for (int x = 0; x < size.width; ++x)
    {
      const auto p = pixels[y * size.width + x];
      if ((p >> 32) && (p & 255) > 225 && ((p >> 16) & 255) > 225)
      {
        EXPECT_NEAR(x, 384, 4);
        EXPECT_NEAR(y, 180, 4);
        ++white;
      }
      if (!(p >> 32) && (p & 255) > 130 && ((p >> 16) & 255) < 90)
        ++cyan;
    }
  EXPECT_GT(white, 3);
  EXPECT_GT(cyan, 200);
  const uint64_t occluder = (uint64_t{std::bit_cast<uint32_t>(2.f)} << 32) | 0x01010203;
  std::ranges::fill(pixels, occluder);
  model.Draw(size, view, lens, pixels);
  EXPECT_TRUE(std::ranges::all_of(pixels, [&](uint64_t p) { return p == occluder; }));
}
} // namespace

TEST(Kinect, LocalDetectionHasNoDdsClock)
{
  apriltag_msgs::msg::AprilTagDetectionArray tags;
  RegistrationTrace trace(tags, 200, 0, 0);
  rmw_message_info_t info{};
  info.source_timestamp = 101;
  info.received_timestamp = 131466610178682624;
  info.publication_sequence_number = 7;
  info.from_intra_process = true;
  const auto row = [&] { return trace.Message(rclcpp::MessageInfo(info), 1, 0, 201).data; };
  EXPECT_NE(row().find(R"("intra":true,"source_ns":0,"receive_ns":0,"writer_sequence":0)"),
            std::string::npos);
  info.from_intra_process = false;
  info.received_timestamp = 102;
  EXPECT_NE(row().find(R"("intra":false,"source_ns":101,"receive_ns":102,"writer_sequence":7)"),
            std::string::npos);
}
