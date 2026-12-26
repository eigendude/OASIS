/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "train/messages.hpp"
#include "train/overlay.hpp"
#include "train/raster.hpp"
#include "train/tv_cabinet.hpp"

#include <algorithm>
#include <bit>

#include <gtest/gtest.h>

using namespace OASIS::TRAIN;
namespace
{
// Synthetic camera, 800 pixel focal length and two metre range
const cv::Matx33d K(800, 0, 400, 0, 800, 240, 0, 0, 1);
const cv::Affine3d FRONT(cv::Vec3d(CV_PI, 0, 0), cv::Vec3d(0, 0, 2));

TEST(TvCabinet, FrontApertureAndLiveDepth)
{
  const TvCabinet model(TvCabinetPath());
  cv::Mat pixels = cv::Mat::zeros(480, 800, CV_8UC3);
  cv::Mat depth = cv::Mat::zeros(pixels.size(), CV_16U);
  cv::Mat paint = depth.clone();
  Display tv{cv::Affine3d{}, cv::Mat(90, 160, CV_8UC3, cv::Scalar(191, 217, 245))};
  // The active right edge is x=621.4 and the outside is near x=627
  depth.at<uint16_t>(230, 624) = 1500;
  paint.at<uint16_t>(231, 624) = 1800;
  paint.at<uint16_t>(231, 600) = 1800;
  DrawDisplay(pixels, tv, K, FRONT, depth, {}, &paint);
  const auto before = pixels.clone();
  model.Draw(pixels, tv, K, FRONT, depth, {}, &paint);
  EXPECT_EQ(cv::norm(before(cv::Rect(179, 116, 443, 249)), pixels(cv::Rect(179, 116, 443, 249)),
                     cv::NORM_INF),
            0);
  EXPECT_EQ(pixels.at<cv::Vec3b>(230, 624), cv::Vec3b());
  EXPECT_EQ(pixels.at<cv::Vec3b>(231, 600), cv::Vec3b());
  EXPECT_EQ(paint.at<uint16_t>(231, 600), 1800);
  EXPECT_EQ(pixels.at<cv::Vec3b>(231, 624), cv::Vec3b());
  EXPECT_NE(pixels.at<cv::Vec3b>(232, 624), cv::Vec3b());
  EXPECT_NEAR(paint.at<uint16_t>(232, 624), 2000, 3);
  EXPECT_EQ(pixels.at<cv::Vec3b>(235, 630), cv::Vec3b());
}

TEST(TvCabinet, RevisedPoseMovesBothLayers)
{
  const TvCabinet model(TvCabinetPath());
  cv::Mat image = cv::Mat::zeros(480, 800, CV_8UC3);
  Display tv{cv::Affine3d{}, cv::Mat(90, 160, CV_8UC3, cv::Scalar(30, 61, 98))};
  tv.inT0 = cv::Affine3d(cv::Vec3d(), cv::Vec3d(.2, 0, 0));
  DrawDisplay(image, tv, K, FRONT, {});
  model.Draw(image, tv, K, FRONT, {});
  EXPECT_EQ(image.at<cv::Vec3b>(240, 624), cv::Vec3b(30, 61, 98));
  EXPECT_NE(image.at<cv::Vec3b>(240, 704), cv::Vec3b());
  EXPECT_EQ(image.at<cv::Vec3b>(240, 176), cv::Vec3b());
  tv.bgr.release();
  image.setTo(0);
  model.Draw(image, tv, K, FRONT, {});
  EXPECT_EQ(image.at<cv::Vec3b>(240, 480), cv::Vec3b());
  EXPECT_NE(image.at<cv::Vec3b>(240, 704), cv::Vec3b());
  tv.inT0.reset();
  image.setTo(0);
  model.Draw(image, tv, K, FRONT, {});
  EXPECT_EQ(cv::countNonZero(image.reshape(1)), 0);
}

TEST(TvCabinet, OrbitRetainsTextureAndForeground)
{
  const TvCabinet model(TvCabinetPath());
  cv::Mat image = cv::Mat::zeros(480, 800, CV_8UC3);
  Display tv{cv::Affine3d{}, cv::Mat(90, 160, CV_8UC3, cv::Scalar(81, 62, 20))};
  for (double angle : {0., .47, 1.5, CV_PI, 4.7, 5.91, 2 * CV_PI})
  {
    const cv::Affine3d eye = FRONT * cv::Affine3d(cv::Vec3d(0, angle, 0));
    std::vector<uint64_t> cells(image.total());
    DrawDisplay(image, tv, K, eye, {}, cells);
    const auto before = cells;
    model.Draw(image, tv, K, eye, {}, cells);
    size_t visible = 0;
    for (size_t i = 0; i < cells.size(); ++i)
    {
      if (before[i] && before[i] != cells[i])
        FAIL() << "Changed active HUD pixel " << i;
      visible += cells[i] != before[i];
    }
    EXPECT_GT(visible, 0u);
    const uint64_t foreground = (uint64_t{std::bit_cast<uint32_t>(1.f)} << 32) | KEEP_INK | 123;
    std::fill(cells.begin(), cells.end(), foreground);
    model.Draw(image, tv, K, eye, {}, cells);
    EXPECT_TRUE(std::all_of(cells.begin(), cells.end(), [&](auto x) { return x == foreground; }));
  }
}

TEST(TvCabinet, NearPlaneAndMissingAsset)
{
  EXPECT_THROW(TvCabinet("missing-vizio-asset.glb"), std::runtime_error);
  const TvCabinet model(TvCabinetPath());
  cv::Mat image = cv::Mat::zeros(480, 800, CV_8UC3);
  Display tv{cv::Affine3d{}, {}};
  model.Draw(image, tv, K, cv::Affine3d(cv::Vec3d(), cv::Vec3d(0, 0, -2)), {});
  EXPECT_EQ(cv::countNonZero(image.reshape(1)), 0);
  const cv::Affine3d edge(cv::Vec3d(0, 1.56, 0), cv::Vec3d(0, 0, .10));
  std::vector<uint64_t> cells(image.total());
  model.Draw(image, tv, K, edge, {}, cells);
  EXPECT_GT(std::ranges::count_if(cells, [](auto p) { return Depth(p) > 0; }), 0);
  EXPECT_TRUE(std::ranges::all_of(cells, [](auto p) { return Depth(p) <= 20.001f; }));
}

TEST(TvCabinet, StalePixelsExpireIndependentlyOfThePose)
{
  using namespace std::chrono_literals;
  EXPECT_TRUE(Display::Fresh(749ms, -749ms));
  EXPECT_FALSE(Display::Fresh(750ms, 0ms));
  EXPECT_FALSE(Display::Fresh(1ms, 750ms));
  EXPECT_FALSE(Display::Fresh(1ms, -750ms));
}

TEST(TvCabinet, RearPanelProtectsReadableVideoAndShowsTheCaseAfterTimeout)
{
  const TvCabinet cabinet(TvCabinetPath());
  const cv::Affine3d rear(cv::Vec3d(0, 0, CV_PI), cv::Vec3d(0, 0, 2));
  cv::Mat frame = cv::Mat::zeros(480, 800, CV_8UC3);
  Display display{cv::Affine3d{}, cv::Mat(90, 160, CV_8UC3, cv::Scalar(10, 20, 30))};
  display.bgr.colRange(0, 80).setTo(cv::Scalar(80, 190, 230));
  DrawDisplay(frame, display, K, rear, {});
  cabinet.Draw(frame, display, K, rear, {});
  EXPECT_EQ(frame.at<cv::Vec3b>(240, 300), cv::Vec3b(80, 190, 230));
  EXPECT_EQ(frame.at<cv::Vec3b>(240, 500), cv::Vec3b(10, 20, 30));
  display.bgr.release();
  frame.setTo(0);
  cv::Mat mm = cv::Mat::zeros(frame.size(), CV_16U);
  cabinet.Draw(frame, display, K, rear, {}, {}, &mm);
  EXPECT_NE(frame.at<cv::Vec3b>(240, 300), cv::Vec3b(80, 190, 230));
  double near = 0;
  cv::minMaxLoc(mm, &near, nullptr, nullptr, nullptr, mm > 0);
  EXPECT_NEAR(near, 1956, 1.);
}

TEST(TvCabinet, ConsecutiveOverlayFramesMovePictureAndRimInTheDestinationEye)
{
  using namespace OASIS::LOCALIZATION;
  Overlay renderer(Overlay::View::Hallway);
  ASSERT_TRUE(renderer.AssetWarnings().empty()) << renderer.AssetWarnings();
  const auto& scene = renderer.Survey();
  const DeskPoses desks = *ReadDesks(DeskLandmarks(DESK_SURVEY));
  const HallwayOrbit orbit(scene.hallway, desks, Lens{scene.hallwayK});
  auto reply = StaticScene(scene);
  reply.hallway_valid = true;
  reply.hallway = Distribution(scene.hallway.inv(), cv::Matx33d::zeros(), 0.);
  const cv::Mat depth = cv::Mat::zeros(1080, 1920, CV_16U);
  const cv::Vec3b video(193, 208, 247);
  const cv::Mat picture(90, 160, CV_8UC3, video);
  for (const double seconds : {0., 4., 8., HallwayOrbit::DURATION})
  {
    SCOPED_TRACE(seconds);
    const auto view = orbit.View(seconds);
    const auto lens = orbit.LensAt(seconds);
    auto draw = [&](const Display& display)
    {
      cv::Mat pixels = cv::Mat::zeros(depth.size(), CV_8UC3);
      renderer.Draw(pixels, &reply, nullptr, 1., {}, depth, desks, {}, seconds, {}, display);
      return pixels;
    };
    const auto noTv = draw({{}, picture});
    for (double x : {-.63, .63})
    {
      // Keep the two panels disjoint near the top of the viewport
      const cv::Affine3d local(cv::Vec3d(CV_PI, 0, 0), cv::Vec3d(x, -.43, 2.2));
      const auto inT0 = view.inv() * local;
      const auto frame = draw({inT0, picture});
      const cv::Point centre = lens.Project(local.translation());
      const cv::Point rim = lens.Project(local * cv::Vec3d(TV_WIDTH / 2 + .006, 0., 0.));
      EXPECT_EQ(frame.at<cv::Vec3b>(centre), video);
      EXPECT_NE(frame.at<cv::Vec3b>(rim), noTv.at<cv::Vec3b>(rim));
      const cv::Point old = lens.Project(cv::Vec3d(-x, -.43, 2.2));
      EXPECT_EQ(frame.at<cv::Vec3b>(old), noTv.at<cv::Vec3b>(old));
      const auto stale = draw({inT0, {}});
      EXPECT_EQ(stale.at<cv::Vec3b>(rim), frame.at<cv::Vec3b>(rim));
      EXPECT_EQ(stale.at<cv::Vec3b>(centre), noTv.at<cv::Vec3b>(centre));
    }
  }
}
} // namespace
