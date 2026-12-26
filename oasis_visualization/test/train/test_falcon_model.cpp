/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "train/overlay.hpp"
#include "train/raster.hpp"

#include <algorithm>
#include <bit>

#include <gtest/gtest.h>

using namespace OASIS::TRAIN;
using namespace OASIS::LOCALIZATION;

namespace
{
const cv::Size SIZE(640, 360);
const Lens VIEW{cv::Matx33d(400, 0, 320, 0, 400, 180, 0, 0, 1)};
using V = cv::Vec3d;
using Pixels = std::vector<uint64_t>;

// A marked surface exercises both the depth key and boxcar flag
uint64_t Surface(float inverse)
{
  return (uint64_t{std::bit_cast<uint32_t>(inverse)} << 32) | 0x01010203;
}

TEST(FalconModel, InstalledShipUsesTheTurretAxisAndTheOriginalHeight)
{
  const FalconModel model(FalconPath());
  const auto size = model.Extent();
  EXPECT_NEAR(size[0], .3168, 1e-6);
  EXPECT_NEAR(size[1], .127415, 1e-6);
  EXPECT_NEAR(size[2], .4592, 1e-6);
  // Independent midpoints of the 16 mm turntable base in the kit
  const auto a = model.Anchor();
  EXPECT_NEAR(a[0], (-.00813239 + .00786761) / 2, 1e-7);
  EXPECT_NEAR(a[2], (-.00800202 + .00799798) / 2, 1e-7);
  EXPECT_NEAR(a[1], .127415, 1e-6);
  const auto R = model.ToOptical().rotation();
  EXPECT_DOUBLE_EQ(cv::determinant(R), 1.);
  EXPECT_EQ(R * V(1, 0, 0), V(-1, 0, 0));
  EXPECT_EQ(R * V(0, 1, 0), V(0, -1, 0));
  EXPECT_EQ(R * V(0, 0, 1), V(0, 0, 1));

  const cv::Affine3d optical(V(.87, -.54, .73), V(2.8, -.34, .43));
  const FalconView ship(model, optical, Lens{Scene(SurveyPath()).falconK});
  EXPECT_LT(cv::norm(ship.inT0 * a - ship.guide.apex), 1e-12);
  EXPECT_EQ(ship.guide.apex, optical.translation());
  EXPECT_LT(cv::norm(ship.inT0.rotation() * V(0, 0, 1) - optical.rotation() * V(0, 0, 1)), 1e-12);
  // The front round tiles of the two actual mandibles straddle the ray
  for (int side : {-1, 1})
  {
    const auto tip = optical.inv() * (ship.inT0 * V(side * .032, .0584, .2928));
    EXPECT_GT(tip[2], .29);
    EXPECT_GT(tip[1], 0);
    EXPECT_LT(side * tip[0], -.031);
  }
}

TEST(FalconModel, PhysicalWindowStaysFixedWhenTheOrbitLensWidens)
{
  const Scene scene(SurveyPath());
  const auto desks = *ReadDesks(DeskLandmarks(DESK_SURVEY));
  const HallwayOrbit orbit(scene.hallway, desks, Lens{scene.hallwayK});
  const Lens physical{scene.falconK};
  const FalconModel model(FalconPath());
  const cv::Affine3d pose(V(.27, -.11, .45), V(.84, .94, .6));
  const FalconView ship(model, pose, physical);
  for (size_t i = 0; i < 4; ++i)
  {
    const auto p = pose.inv() * ship.guide.window[i];
    const auto uv = physical.Project(p);
    EXPECT_NEAR(p[2], .5, 1e-10);
    EXPECT_NEAR(uv.x, i == 1 || i == 2 ? 1919 : 0, 1e-6);
    EXPECT_NEAR(uv.y, i >= 2 ? 1079 : 0, 1e-6);
  }
  // Hold the eye fixed and test actual edge coverage with both lenses
  const cv::Affine3d eye = cv::Affine3d(cv::Matx33d::eye(), V(0, 0, 2)) * pose.inv();
  for (double t : {0., 8.})
  {
    const auto lens = orbit.LensAt(t);
    const cv::Size size(1920, 1080);
    Pixels pixels(size.area());
    ship.DrawGuide(size, eye, lens, pixels);
    for (const auto& corner : ship.guide.window)
    {
      const cv::Point p = lens.Project(eye * corner);
      const auto pixel = pixels[p.y * size.width + p.x];
      EXPECT_GT(Color(pixel)[2], 75);
      EXPECT_EQ(Depth(pixel), 0);
    }
  }
}

TEST(CameraGuide, BlendsOnlyOnceAndLeavesDepthAndSurfaceIntact)
{
  const CameraGuide guide(cv::Affine3d(cv::Matx33d::eye(), V(0, 0, 1)), SIZE, VIEW);
  Pixels pixels(SIZE.area(), Surface(.4f));
  guide.Draw(SIZE, {}, VIEW, pixels, {48, 179, 255});
  for (const auto p : pixels)
    ASSERT_EQ(p >> 24, Surface(.4f) >> 24);
  // The ray meets both the left side and the end face
  const auto p = Color(pixels[175 * SIZE.width + 266]);
  EXPECT_EQ(p, V(6, 14, 18));
  std::ranges::fill(pixels, Surface(2.f));
  guide.Draw(SIZE, {}, VIEW, pixels, {48, 179, 255});
  EXPECT_TRUE(std::ranges::all_of(pixels, [](uint64_t p) { return p == Surface(2.f); }));
}

TEST(CameraGuide, ClipsFacesAndRaysAcrossTheNearPlaneAndImageEdge)
{
  auto draw = [](V center)
  {
    const CameraGuide guide(cv::Affine3d(cv::Matx33d::eye(), center), SIZE, VIEW);
    Pixels pixels(SIZE.area());
    guide.Draw(SIZE, {}, VIEW, pixels, {48, 179, 255});
    return pixels;
  };
  for (const auto& center : {V(.22, 0, -.10), V(.86, 0, 1.)})
  {
    const auto pixels = draw(center);
    EXPECT_GT(std::ranges::count_if(pixels, [](uint64_t p) { return Color(p)[2] > 80; }), 20);
    EXPECT_GT(std::ranges::count_if(pixels, [](uint64_t p) { return Color(p)[2] == 17; }), 100);
  }
  for (const auto& center : {V(0, 0, -1.), V(4, 0, 1.)})
    EXPECT_EQ(draw(center), Pixels(SIZE.area()));
}

TEST(FalconModel, OpaqueSurfaceAndGuideRespectForegroundAndClipAtTheEye)
{
  const FalconModel model(FalconPath());
  const cv::Affine3d camera(V(0, CV_PI, 0), V(0, .06, .8));
  Pixels pixels(SIZE.area(), Surface(4.f));
  model.Draw(SIZE, camera, VIEW, pixels);
  EXPECT_TRUE(std::ranges::all_of(pixels, [](uint64_t p) { return p == Surface(4.f); }));
  std::ranges::fill(pixels, Surface(.4f));
  model.Draw(SIZE, camera, VIEW, pixels);
  EXPECT_GT(
      std::ranges::count_if(pixels, [](uint64_t p) { return Depth(p) > 1.f && !(p & 0x01000000); }),
      1000);
  // The near plane now passes through the body
  std::ranges::fill(pixels, 0);
  model.Draw(SIZE, cv::Affine3d(cv::Matx33d::eye(), V(0, -.055, .09)), VIEW, pixels);
  EXPECT_GT(std::ranges::count_if(pixels, [](uint64_t p) { return Depth(p) > 0; }), 100);
  EXPECT_TRUE(std::ranges::all_of(pixels, [](uint64_t p) { return Depth(p) <= 20.001f; }));
}

TEST(FalconModel, RegisteredReturnsAndPaintCanEachHideBothLayers)
{
  const FalconModel model(FalconPath());
  const cv::Affine3d pose(V(0, .6, 0), V(0, 0, 1.2));
  const FalconView ship(model, pose, Lens{Scene(SurveyPath()).falconK});
  HudDepth paint(SIZE);
  cv::Mat depth = cv::Mat::zeros(SIZE, CV_16U);
  auto draw = [&]()
  {
    cv::Mat frame = cv::Mat::zeros(SIZE, CV_8UC3);
    ship.DrawLive(frame, depth, paint, {}, VIEW);
    return cv::countNonZero(frame.reshape(1));
  };
  EXPECT_GT(draw(), 1000);
  depth.setTo(500);
  EXPECT_EQ(draw(), 0);
  depth.setTo(0);
  paint.mm.setTo(500);
  paint.surface.setTo(HudDepth::Boxcar);
  EXPECT_EQ(draw(), 0);
  EXPECT_EQ(cv::countNonZero(paint.surface != HudDepth::Boxcar), 0);
  EXPECT_EQ(cv::countNonZero(paint.mm != 500), 0);
}

TEST(FalconModel, LiveAndOrbitUseOnlyThisExposuresValidPose)
{
  Overlay overlay(Overlay::View::Hallway);
  const auto& scene = overlay.Survey();
  auto reply = StaticScene(scene);
  reply.header.stamp.sec = 10;
  reply.falcon_observation = reply.header;
  reply.hallway_valid = true;
  reply.hallway = Distribution(scene.hallway.inv(), cv::Matx33d::eye(), .01);
  const auto desks = *ReadDesks(DeskLandmarks(DESK_SURVEY));
  const auto pose = scene.hallway.inv() * cv::Affine3d(V(0, .8, 0), V(0, -.3, 2.4));
  reply.falcon = Distribution(pose, cv::Matx33d::eye(), .01);
  const auto original = reply.falcon;
  cv::Mat depth = cv::Mat::zeros(1080, 1920, CV_16U);
  for (double seconds : {0., .5, HallwayOrbit::DURATION})
  {
    auto draw = [&](double exposure = 10.)
    {
      cv::Mat image = cv::Mat::zeros(depth.size(), CV_8UC3);
      overlay.Draw(image, &reply, nullptr, exposure, {}, depth, desks, {}, seconds);
      return image;
    };
    reply.falcon_valid = false;
    const auto base = draw();
    reply.falcon_valid = true;
    reply.falcon_observation.stamp.sec = 9;
    reply.falcon_observation.stamp.nanosec = 250000000;
    const auto valid = draw();
    EXPECT_GT(cv::norm(valid, base, cv::NORM_L1), 50000.);
    EXPECT_EQ(original, reply.falcon);
    --reply.falcon_observation.stamp.nanosec;
    EXPECT_EQ(cv::norm(draw(), base, cv::NORM_INF), 0);
    reply.falcon_observation.stamp.sec = 10;
    EXPECT_EQ(cv::norm(draw(), base, cv::NORM_INF), 0);
    reply.falcon_observation = reply.header;
    EXPECT_EQ(cv::norm(draw(11.), base, cv::NORM_INF), 0);
    reply.falcon.pose.position.x = NAN;
    EXPECT_EQ(cv::norm(draw(), base, cv::NORM_INF), 0);
    reply.falcon = original;
    reply.falcon_valid = false;
    EXPECT_EQ(cv::norm(draw(), base, cv::NORM_INF), 0);
  }
}

TEST(FalconModel, StationAndOnboardFeedsDoNotDrawTheExterior)
{
  Overlay station(Overlay::View::Station), onboard(Overlay::View::Falcon);
  const auto& scene = station.Survey();
  auto reply = StaticScene(scene);
  reply.header.stamp.sec = 10;
  reply.falcon_observation = reply.header;
  reply.falcon_valid = true;
  reply.falcon = Distribution(scene.hallway.inv(), cv::Matx33d::eye(), .01);
  auto draw = [&](bool valid)
  {
    reply.hallway_valid = valid;
    cv::Mat image = cv::Mat::zeros(1080, 1920, CV_8UC3);
    onboard.Draw(image, &reply, nullptr, 10., {}, {}, {}, {}, 4.);
    return image;
  };
  EXPECT_EQ(cv::norm(draw(true), draw(false), cv::NORM_INF), 0);
  EXPECT_FALSE(onboard.Orbiting());
  cv::Mat a = cv::Mat::zeros(480, 640, CV_8UC3), b = a.clone();
  station.DrawStation(a, scene.station.inv(), scene.board, &reply, {});
  reply.falcon_valid = false;
  station.DrawStation(b, scene.station.inv(), scene.board, &reply, {});
  EXPECT_EQ(cv::norm(a, b, cv::NORM_INF), 0);
}
} // namespace
