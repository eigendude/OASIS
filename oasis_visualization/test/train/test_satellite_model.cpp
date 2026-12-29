/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "ros/landmarks.hpp"
#include "train/overlay.hpp"

#include <algorithm>
#include <bit>
#include <vector>

#include <gtest/gtest.h>

namespace
{
using namespace OASIS::TRAIN;
using V = cv::Vec3d;

// Provisional Satellite native pixel fit from the 2026-12-28 field survey
const Lens SATELLITE{cv::Matx33d(1164.37, 0, 639.5, 0, 1164.37, 359.5, 0, 0, 1)};

const Lens DESK{cv::Matx33d(1367.71, 0, 959.5, 0, 1367.71, 539.5, 0, 0, 1)};

TEST(SatelliteModel, InstalledHingeAndIndependentGuide)
{
  const DeskModel book(SatellitePath());
  EXPECT_EQ(book.base.Triangles() + book.panel.Triangles(), 4138u);
  EXPECT_NEAR(book.panel.Extent()[0], .3041, 1e-6);
  EXPECT_NEAR(book.base.Extent()[2], .2124, 1e-5);
  // Estimated optical centre in metres along the upright panel
  EXPECT_LT(cv::norm(book.anchor - V(0, .2018, .00008)), 1e-7);

  Overlay renderer(Overlay::View::Hallway);
  const cv::Affine3d optical(V(1., 0., .13), V(.27, .85, .75));
  const auto size = renderer.Cameras(nullptr, 1.).cameras.size();
  renderer.SetSatelliteCamera(optical, SATELLITE);
  const auto layer = renderer.Cameras(nullptr, 1.);
  ASSERT_EQ(layer.cameras.size(), size + 1);
  const auto& sat = layer.cameras.front();
  ASSERT_TRUE(sat.hull);
  ASSERT_TRUE(sat.part);
  ASSERT_TRUE(sat.guide);
  EXPECT_LT(cv::norm(sat.inT0 * book.anchor - optical.translation()), 1e-10);
  EXPECT_LT(cv::norm(sat.partInT0.rotation() * V(0, 1, 0) - V(0, 0, 1)), 1e-10);
  EXPECT_LT(cv::norm(sat.partInT0.translation() - sat.inT0.translation()), 1e-10);
  EXPECT_LT(cv::norm(sat.optical.matrix - optical.matrix), 1e-10);

  // Each edge owns 32 pixel centres on the 1280 by 720 sensor grid
  ASSERT_EQ(sat.guide->RimSize(), 128u);
  EXPECT_LT(cv::norm(SATELLITE.Project(sat.guide->Rim(64)) - cv::Point2d(1279, 719)), 1e-7);
  renderer.SetSatelliteCamera(optical, {});
  const auto missing = renderer.Cameras(nullptr, 1.);
  ASSERT_EQ(missing.cameras.size(), size + 1);
  EXPECT_FALSE(missing.cameras.front().guide);
  renderer.SetSatelliteCamera({}, {});
  EXPECT_EQ(renderer.Cameras(nullptr, 1.).cameras.size(), size);
}

TEST(SatelliteModel, MovingLidKeepsLevelHingeAndRolledNativeRays)
{
  Overlay renderer(Overlay::View::Hallway);
  const cv::Affine3d desk(V(1., .02, .13), V(.27, .85, .75));
  renderer.SetDeskCamera(desk, DESK);
  const auto fixed = renderer.Cameras(nullptr, 1.);
  ASSERT_FALSE(fixed.cameras.empty());
  ASSERT_TRUE(fixed.cameras.front().guide);
  const V hinge(1.8, .6, .2);
  const cv::Matx33d upright(1, 0, 0, 0, 0, -1, 0, 1, 0);
  const cv::Matx33d marker(-1, 0, 0, 0, -1, 0, 0, 0, 1);
  const cv::Point2d corners[]{{0, 0}, {1279, 0}, {1279, 719}, {0, 719}};
  // Exercise a revised, nonzero distortion fit as well as the field fit
  auto revised = SATELLITE;
  revised.d = {-.08, .02, .001, -.001, 0};
  for (double yaw : {-1., .5})
    for (double opening : {1.3, 1.85, 2.2})
      for (double roll : {-.28, .21})
      {
        const auto base = cv::Affine3d(V(0, 0, yaw)).rotation() * upright;
        const auto lid = base * cv::Affine3d(V(CV_PI / 2 - opening, 0, 0)).rotation();
        const cv::Affine3d optical(lid * marker * cv::Affine3d(V(0, 0, roll)).rotation(),
                                   hinge + lid * V(0, .2018, .00008));
        const auto& lens = roll < 0 ? SATELLITE : revised;
        renderer.SetSatelliteCamera(optical, lens);
        const auto both = renderer.Cameras(nullptr, 1.);
        ASSERT_EQ(both.cameras.size(), fixed.cameras.size() + 1);
        const auto& sat = both.cameras[1];
        ASSERT_TRUE(sat.guide);
        EXPECT_NE(sat.hull, fixed.cameras.front().hull);
        EXPECT_NE(sat.part, fixed.cameras.front().part);
        EXPECT_NE(sat.guide, fixed.cameras.front().guide);
        EXPECT_EQ(both.cameras.front().guide, fixed.cameras.front().guide);
        EXPECT_EQ(both.cameras.front().optical.matrix, desk.matrix);
        EXPECT_LT(cv::norm(sat.partInT0.rotation() - base), 1e-10);
        EXPECT_LT(cv::norm(sat.inT0.rotation() - lid), 1e-10);
        EXPECT_LT(cv::norm(sat.inT0.translation() - hinge), 1e-7);
        EXPECT_EQ(sat.partInT0.translation(), sat.inT0.translation());
        // Check the entire rim in the original optical frame, including roll
        ASSERT_EQ(sat.guide->RimSize(), 128u);
        for (int i = 0; i < 128; ++i)
        {
          const double t = double(i % 32) / 32;
          const auto pixel = (1 - t) * corners[i / 32] + t * corners[(i / 32 + 1) % 4];
          const V ray = optical.inv() * (sat.optical * sat.guide->Rim(i));
          EXPECT_NEAR(ray[2], .5, 1e-12);
          EXPECT_LT(cv::norm(lens.Project(ray) - pixel), .05);
        }
      }
}

TEST(SatelliteModel, BothLaptopsRespectRegisteredAndDestinationDepth)
{
  Overlay renderer(Overlay::View::Hallway);
  const auto view = renderer.Survey().hallway;
  const Lens lens{renderer.Survey().hallwayK};
  const cv::Size size(1920, 1080);
  renderer.SetDeskCamera(view.inv() * cv::Affine3d(V(0, 3., .2), V(-.6, -.2, 1.9)), DESK);
  renderer.SetSatelliteCamera(view.inv() * cv::Affine3d(V(0, 3.2, -.1), V(.6, -.2, 1.9)),
                              SATELLITE);
  auto layer = renderer.Cameras(nullptr, 1.);
  ASSERT_EQ(layer.cameras.size(), 3u);
  layer.cameras.pop_back(); // Omit Station for the foreground comparison
  HudDepth paint(size);
  cv::Mat depth(size, CV_16U, cv::Scalar(4000));
  cv::Mat clear = cv::Mat::zeros(size, CV_8UC3);
  layer.DrawLive(clear, depth, paint, view, lens);
  // A half-metre foreground crosses each panel and its rays
  cv::Mat masked = cv::Mat::zeros(size, CV_8UC3);
  paint.mm.colRange(600, 680).setTo(500);
  depth.colRange(1250, 1330).setTo(500);
  layer.DrawLive(masked, depth, paint, view, lens);
  for (auto x : {600, 1250})
  {
    EXPECT_GT(cv::countNonZero(clear.colRange(x, x + 80).reshape(1)), 1000);
    EXPECT_EQ(cv::norm(masked.colRange(x, x + 80), cv::NORM_INF), 0);
    EXPECT_EQ(cv::norm(clear.colRange(x - 80, x), masked.colRange(x - 80, x), cv::NORM_INF), 0);
  }
  // The orbit uses packed inverse metres at the destination eye
  const auto foreground = (uint64_t{std::bit_cast<uint32_t>(2.f)} << 32) | 0x01010203;
  std::vector<uint64_t> pixels(size.area(), foreground);
  layer.Draw(size, view, lens, pixels);
  EXPECT_TRUE(std::ranges::all_of(pixels, [&](auto p) { return p == foreground; }));
}

TEST(SatelliteModel, DeferredTurnRetainsBothGuidesThroughRecalibration)
{
  using namespace OASIS::LOCALIZATION;
  Overlay renderer(Overlay::View::Hallway);
  const auto& scene = renderer.Survey();
  auto reply = StaticScene(scene);
  reply.hallway_valid = true;
  reply.hallway = Distribution(scene.hallway.inv(), cv::Matx33d::zeros(), 0);
  const auto desks = *ReadDesks(DeskLandmarks(DESK_SURVEY));
  const cv::Affine3d a(V(1.2, 0., .1), V(1.7, .5, .35));
  const cv::Affine3d b(V(1.6, -.15, -.2), V(2.3, .5, .35));
  cv::Mat depth = cv::Mat::zeros(1080, 1920, CV_16U);
  cv::Mat home;
  for (int second : {0, 4, 8, 12, 16})
  {
    SCOPED_TRACE(second);
    reply.header.stamp.sec = second;
    renderer.SetDeskCamera(a, DESK);
    renderer.SetSatelliteCamera(b, SATELLITE);
    cv::Mat expected = cv::Mat::zeros(depth.size(), CV_8UC3);
    auto delayed = expected.clone();
    auto noSatelliteGuide = expected.clone();
    renderer.Draw(expected, &reply, nullptr, second, {}, depth, desks, {}, second);
    Overlay::Finish finish;
    renderer.Draw(delayed, &reply, nullptr, second, {}, depth, desks, {}, second, {}, {}, {}, {},
                  &finish);
    ASSERT_TRUE(finish);
    renderer.SetSatelliteCamera(b, {});
    renderer.Draw(noSatelliteGuide, &reply, nullptr, second, {}, depth, desks, {}, second);
    EXPECT_GT(cv::norm(noSatelliteGuide, expected, cv::NORM_INF), 0);
    renderer.SetDeskCamera(a, {});
    ASSERT_TRUE(finish());
    EXPECT_EQ(cv::norm(delayed, expected, cv::NORM_INF), 0);
    EXPECT_EQ(renderer.Orbiting(), second < 16);
    if (second == 0)
      home = expected;
    if (second == 16)
      EXPECT_EQ(cv::norm(expected, home, cv::NORM_INF), 0);
  }
}
} // namespace
