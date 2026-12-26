/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "render/render_stage.hpp"
#include "ros/guide_calibration.hpp"
#include "train/desk_camera.hpp"
#include "train/overlay.hpp"
#include "train/raster.hpp"
#include "train/rectified_view.hpp"

#include <algorithm>
#include <memory>
#include <stdexcept>

#include <gtest/gtest.h>

namespace
{
using namespace OASIS::TRAIN;
using V = cv::Vec3d;
using View = Overlay::View;
const cv::Size SD(640, 480);
const V VIOLET(255, 105, 190);

const cv::Matx33d DESK_K(1367.71, 0, 959.5, 0, 1367.71, 539.5, 0, 0, 1);
TEST(RectifiedView, MeasuredRaysMatchWorldProjectionAndInkCannotCoverPadding)
{
  const Scene scene(SurveyPath());
  const Lens native{scene.stationK, PlumbBob(scene.stationD.ptr<double>())};
  const cv::Matx33d full(395, 0, 310, 0, 401, 203, 0, 0, 1);
  const auto rotation = cv::Affine3d(V(.02, -.03, .01)).rotation();
  const RectifiedView view(SD, native, rotation, full);
  EXPECT_TRUE(view.Matches(SD, native, rotation, full));
  EXPECT_FALSE(view.Matches(SD, native, cv::Matx33d::eye(), full));
  const auto optical = scene.station.inv();
  const auto display = view.FromWorld(optical);
  Quad corners{{{0, 0}, {0, 479}, {639, 479}, {639, 0}}};
  const auto original = corners;
  view.Rectify(corners);
  for (size_t i = 0; i < corners.size(); ++i)
  {
    const auto& p = corners[i];
    const auto world = display.inv() * (full.inv() * V(p.x, p.y, 1));
    EXPECT_LT(cv::norm(native.Project(optical * world) - original[i]), 1e-6);
  }

  cv::Mat ink(SD, CV_8UC3, cv::Scalar::all(255));
  view.ClearPadding(ink);
  EXPECT_EQ(ink.at<cv::Vec3b>(0, 0), cv::Vec3b());
  EXPECT_EQ(ink.at<cv::Vec3b>(479, 639), cv::Vec3b());
  EXPECT_EQ(ink.at<cv::Vec3b>(240, 320), cv::Vec3b::all(255));
  for (cv::Point p : corners)
    EXPECT_EQ(ink.at<cv::Vec3b>(p), cv::Vec3b::all(255));
}

TEST(DeskCamera, InstalledHingeOpticsAndDegreesOfFreedom)
{
  const DeskModel book(MacBookPath());
  EXPECT_EQ(book.base.Triangles() + book.panel.Triangles(), 7188u);
  EXPECT_NEAR(book.base.Extent()[0], .31256, 2e-6);
  EXPECT_NEAR(book.base.Extent()[2], .221188, 2e-6);
  // The panel sets the closed width and depth, the base sits just inside.
  EXPECT_NEAR(book.panel.Extent()[0], .3126, 2e-6);
  EXPECT_NEAR(book.panel.Extent()[1], .2212, 2e-6);
  EXPECT_LT(cv::norm(book.anchor - V(0, .2104, 0)), 1e-7);
  const cv::Matx33d upright(1, 0, 0, 0, 0, -1, 0, 1, 0);
  const cv::Matx33d marker(-1, 0, 0, 0, -1, 0, 0, 0, 1);
  for (double yaw : {-2., 0., 1.3})
    for (double opening : {.3, 1.57, 1.85, 2.3})
      for (double roll : {-.25, 0., .14})
      {
        const auto base = cv::Affine3d(V(0, 0, yaw)).rotation() * upright;
        const auto panel = base * cv::Affine3d(V(CV_PI / 2 - opening, 0, 0)).rotation();
        const V hinge(.4, yaw, .7 + roll);
        const cv::Affine3d optical(panel * marker * cv::Affine3d(V(0, 0, roll)).rotation(),
                                   hinge + panel * book.anchor);
        const auto match = DeskPlacement::Solve(optical, book.anchor);
        ASSERT_TRUE(match);
        EXPECT_LT(cv::norm(match->base.rotation() - base), 1e-10);
        EXPECT_LT(cv::norm(match->panel.rotation() - panel), 1e-10);
        EXPECT_LT(cv::norm(match->panel * book.anchor - optical.translation()), 1e-12);
        for (double x : {-.15, .15})
        {
          const V end(x, 0, 0);
          EXPECT_LT(cv::norm(match->panel * end - match->base * end), 1e-12);
          EXPECT_NEAR((match->panel * end)[2], hinge[2], 1e-12);
          EXPECT_NEAR((match->base * V(x, 0, .2))[2], hinge[2], 1e-12);
        }
      }
  for (double pitch : {0., 1.e-9, CV_PI})
  {
    const cv::Affine3d optical(V(pitch, 0, 0), V(1, 2, 3));
    const auto match = DeskPlacement::Solve(optical, book.anchor);
    ASSERT_TRUE(match);
    EXPECT_NEAR(cv::determinant(match->panel.rotation()), 1., 1e-10);
    EXPECT_EQ(match->base.rotation() * V(1, 0, 0), V(-1, 0, 0));
    EXPECT_LT(cv::norm(match->panel * book.anchor - optical.translation()), 1e-12);
  }
  EXPECT_FALSE(DeskPlacement::Solve(cv::Affine3d(-cv::Matx33d::eye()), book.anchor));
  EXPECT_FALSE(DeskPlacement::Solve({}, V(NAN, 0, 0)));
}

TEST(DeskCamera, ExposureHistoryKeepsRealCalibrationStampAndExpires)
{
  using namespace std::chrono_literals;
  DeskHistory history;
  EXPECT_FALSE(history.At(1s));
  history.Add(1200ms, cv::Affine3d(V(0, 0, 1), V(2, 0, 0)));
  EXPECT_FALSE(history.At(1100ms));
  history.Add(1s, {});
  auto p = history.At(1100ms);
  ASSERT_TRUE(p);
  EXPECT_EQ(p->source, 1s);
  EXPECT_LT(cv::norm(p->optical.matrix - cv::Affine3d(V(0, 0, .5), V(1, 0, 0)).matrix), 1e-10);
  history.Add(2s, {});
  EXPECT_EQ(history.At(1600ms)->optical.translation(), V(2, 0, 0));
  EXPECT_TRUE(history.At(2750ms));
  EXPECT_FALSE(history.At(2750ms + 1ns));
  history.Reset(3s);
  history.Add(2s, {});
  EXPECT_FALSE(history.At(2500ms));
  history.Reset();
  history.Add(100ms, {});
  EXPECT_TRUE(history.At(120ms));
}

TEST(DeskCamera, RejectMismatchedNativeModes)
{
  sensor_msgs::msg::CameraInfo info;
  info.header.frame_id = "desk_camera_optical_frame";
  info.width = 1920;
  info.height = 1080;
  info.distortion_model = "plumb_bob";
  info.d.resize(5);
  std::copy_n(DESK_K.val, 9, info.k.begin());
  ASSERT_TRUE(ReadDeskLens(info));
  info.roi.x_offset = 1;
  EXPECT_FALSE(ReadDeskLens(info));
  info.roi.x_offset = 0;
  info.header.frame_id = "camera_link";
  EXPECT_FALSE(ReadDeskLens(info));
  info.header.frame_id = "desk_camera_optical_frame";
  info.d[1] = NAN;
  EXPECT_FALSE(ReadDeskLens(info));
}

TEST(DeskCamera, RolledGuideIndependentOfEyeAndBothBodiesRespectDepth)
{
  Overlay renderer(View::Hallway);
  const cv::Affine3d eye(V(1.27, 0, .1), V(-.2, 1.4, .65));
  const cv::Affine3d optical = eye * cv::Affine3d(V(0, 3., .2), V(0, 0, 1.3));
  renderer.SetDeskCamera(optical, {});
  auto noLens = renderer.Cameras(nullptr, 1.);
  ASSERT_TRUE(noLens.cameras.front().part);
  EXPECT_FALSE(noLens.cameras.front().guide);
  renderer.SetDeskCamera(optical, Lens{DESK_K});
  auto layer = renderer.Cameras(nullptr, 1.);
  layer.cameras.erase(layer.cameras.begin() + 1, layer.cameras.end());
  auto& desk = layer.cameras.front();
  const auto* guide = desk.guide;
  ASSERT_TRUE(guide);
  const auto extent = guide->Rim(64) - guide->Rim(0);
  EXPECT_NEAR(extent[0], .70154, 1e-5);
  EXPECT_NEAR(extent[1], .39445, 1e-5);
  const cv::Point2d corners[]{{0, 0}, {1919, 0}, {1919, 1079}, {0, 1079}};
  for (int i = 0; i < 4; i++)
  {
    const auto world = desk.optical * guide->Rim(32 * i);
    EXPECT_LT(cv::norm(Lens{DESK_K}.Project(optical.inv() * world) - corners[i]), 1e-7);
    for (double f : {330., 570.})
    {
      const Lens lens{cv::Matx33d(f, 0, 320, 0, f, 240, 0, 0, 1)};
      auto p = lens.Project(eye.inv() * world);
      EXPECT_TRUE(std::isfinite(p.x) && std::isfinite(p.y));
      EXPECT_LT(
          cv::norm(lens.Project(eye.inv() * desk.optical.translation()) - cv::Point2d(320, 240)),
          1e-8);
    }
  }
  const Lens destination{cv::Matx33d(490, 0, 320, 0, 490, 240, 0, 0, 1)};
  std::vector<uint64_t> pixels(SD.area());
  layer.Draw(SD, eye.inv(), destination, pixels);
  EXPECT_GT(std::ranges::count_if(pixels, [](auto p) { return Depth(p) > 0; }), 900);
  const auto block = (uint64_t{std::bit_cast<uint32_t>(3.f)} << 32) | 0x01010203;
  std::ranges::fill(pixels, block);
  layer.Draw(SD, eye.inv(), destination, pixels);
  EXPECT_TRUE(std::ranges::all_of(pixels, [&](auto p) { return p == block; }));
}

TEST(StationModule, InstalledMeshUsesGlassAndOpticalMarker)
{
  const CameraModule module(StationPath(), "StationOptical");
  EXPECT_EQ(module.Triangles(), 2480u);
  EXPECT_NEAR(module.Extent()[0], .025, 1e-7);
  // The socket extends 13 micrometres past the 23.862 mm PCB
  EXPECT_NEAR(module.Extent()[1], .023875, 1e-7);
  EXPECT_EQ(module.Anchor(), V());
  EXPECT_EQ(module.ToOptical().rotation(), cv::Matx33d(-1, 0, 0, 0, -1, 0, 0, 0, 1));
  const Scene scene(SurveyPath());
  const cv::Affine3d world(V(.4, .1, -.6), V(2, 3, 4));
  const auto pose = (world * scene.Joint(1)).inv() * (world * scene.station);
  EXPECT_LT(cv::norm(pose.translation() - V(.06095222, .20973311, .23198705)), 1e-7);
  EXPECT_LT(cv::norm(pose.rotation() * V(0, 0, 1) - V(.02801613, -.90210888, -.43059804)), 1e-7);
  const CameraView view(&module, pose, nullptr, VIOLET);
  EXPECT_LT(cv::norm(view.inT0 * module.Anchor() - view.optical.translation()), 1e-12);
  EXPECT_LT(cv::norm(view.inT0.rotation() * V(0, 1, 0) - pose.rotation() * V(0, -1, 0)), 1e-12);
  EXPECT_THROW(CameraModule(StationPath() + ".missing", "StationOptical"), std::runtime_error);
}

TEST(StationModule, CalibratedRawRimMatchesEveryPixelCentre)
{
  const Scene scene(SurveyPath());
  const Lens lens{scene.stationK, PlumbBob(scene.stationD.ptr<double>())};
  const auto guide = CameraGuide::Raw(SD, lens);
  ASSERT_TRUE(guide);
  ASSERT_EQ(guide->RimSize(), 128u);
  const cv::Point2d corners[]{{0, 0}, {639, 0}, {639, 479}, {0, 479}};
  V low{}, high{};
  double worst = 0;
  for (int i = 0; i < 128; ++i)
  {
    const auto p = guide->Rim(i);
    const auto t = double(i % 32) / 32;
    const auto pixel = (1. - t) * corners[i / 32] + t * corners[(i / 32 + 1) % 4];
    worst = std::max(worst, cv::norm(lens.Project(p) - pixel));
    EXPECT_DOUBLE_EQ(p[2], .5);
    for (int j : {0, 1})
    {
      low[j] = std::min(low[j], p[j]);
      high[j] = std::max(high[j], p[j]);
    }
  }
  EXPECT_LT(worst, .05);
  EXPECT_LT(cv::norm(guide->Rim(0) - V(-.340875, -.219805, .5)), 1e-6);
  EXPECT_LT(cv::norm(guide->Rim(64) - V(.362255, .300140, .5)), 1e-6);
  EXPECT_NEAR(high[0] - low[0], .7106, .0001);
  EXPECT_NEAR(high[1] - low[1], .5274, .0001);
  EXPECT_FALSE(CameraGuide::Raw(SD, Lens{}));
  auto bad = lens;
  bad.d[0] = NAN;
  EXPECT_FALSE(CameraGuide::Raw(SD, bad));
}

TEST(StationModule, ForegroundClippingAndRectifiedDestination)
{
  const Scene scene(SurveyPath());
  const Lens lens{scene.stationK, PlumbBob(scene.stationD.ptr<double>())};
  const auto guide = CameraGuide::Raw(SD, lens);
  const CameraModule module(StationPath(), "StationOptical");
  ASSERT_TRUE(guide);
  CameraLayer layer;
  layer.cameras.emplace_back(&module, cv::Affine3d(V(0, CV_PI, 0), V(0, 0, 1.2)), &*guide, VIOLET);
  std::vector<uint64_t> pixels(SD.area());
  layer.Draw(SD, {}, lens, pixels);
  EXPECT_GT(std::ranges::count_if(pixels, [](auto p) { return Depth(p) > 0; }), 40);
  EXPECT_GT(std::ranges::count_if(pixels, [](auto p) { return Color(p)[0] > 100; }), 200);
  const auto block = (uint64_t{std::bit_cast<uint32_t>(3.f)} << 32) | 0x01010203;
  std::ranges::fill(pixels, block);
  layer.Draw(SD, {}, lens, pixels);
  EXPECT_TRUE(std::ranges::all_of(pixels, [&](auto p) { return p == block; }));
  HudDepth paint(SD);
  cv::Mat image(SD, CV_8UC3, cv::Scalar::all(45));
  const auto base = image.clone();
  const Lens full{lens.k};
  layer.DrawLive(image, {}, paint, {}, full);
  EXPECT_GT(cv::norm(image, base, cv::NORM_INF), 90.);
  EXPECT_EQ(image.at<cv::Vec3b>(10, 5), cv::Vec3b(45, 45, 45));
  const auto apex = full.Project(layer.cameras.front().optical.translation());
  EXPECT_GT(
      cv::norm(image(cv::Rect(cvRound(apex.x) - 6, cvRound(apex.y) - 6, 13, 13)), cv::NORM_INF),
      70.);
  std::ranges::fill(pixels, 0);
  const cv::Affine3d cut(V(0, .5, 0), V(.01, 0, .055));
  module.Draw(SD, cut, lens, pixels);
  EXPECT_GT(std::ranges::count_if(pixels, [](auto p) { return Depth(p) > 0; }), 100);
  EXPECT_TRUE(std::ranges::all_of(pixels, [](auto p) { return Depth(p) <= 20.001; }));
}

TEST(CameraLayer, FredrikStopsRaysEvenWhenTheEyeSeesUnderTheTop)
{
  const DepthMesh mesh(DeskPath());
  const Lens lens{{500, 0, 320, 0, 500, 240, 0, 0, 1}};
  const auto guide = CameraGuide::Raw(SD, lens);
  ASSERT_TRUE(guide);
  // Look horizontally along the tabletop. Below it the eye can see
  // through the frame, but the downward camera cannot see through wood.
  const cv::Affine3d eye(cv::Matx33d(1, 0, 0, 0, 0, -1, 0, 1, 0), V(0, 0, 1));
  const cv::Affine3d down(V(CV_PI, 0, 0), V(0, 1, .22));
  CameraLayer layer;
  layer.cameras.emplace_back(nullptr, down, &*guide, VIOLET);
  auto draw = [&]()
  {
    cv::Mat image = cv::Mat::zeros(SD, CV_8UC3);
    layer.DrawLive(image, {}, HudDepth(SD), eye, lens);
    return image;
  };
  const auto clear = draw();
  EXPECT_GT(cv::norm(clear.rowRange(270, 350), cv::NORM_INF), 100.);
  for (double yaw : {0., .35})
  {
    layer.desks = {&mesh, {cv::Affine3d(V(0, 0, yaw), V(0, 1, 0))}};
    const auto stopped = draw();
    EXPECT_EQ(cv::countNonZero(stopped.rowRange(242, 480).reshape(1)), 0);
    EXPECT_GT(cv::norm(stopped.rowRange(180, 238), cv::NORM_INF), 100.);
    EXPECT_EQ(stopped.at<cv::Vec3b>(215, 320), clear.at<cv::Vec3b>(215, 320));
  }
  // Shift the edge under the guide. Only the exposed side continues.
  layer.desks.poses.front() = cv::Affine3d(V(), V(-.69215, 1, 0));
  const auto edge = draw();
  EXPECT_EQ(cv::countNonZero(edge(cv::Rect(0, 260, 318, 100)).reshape(1)), 0);
  const cv::Rect open(330, 260, 300, 100);
  EXPECT_EQ(cv::norm(clear(open), edge(open), cv::NORM_INF), 0.);
  // Two desktops with a narrow open span keep a strip of the cap visible
  layer.desks.poses = {cv::Affine3d(V(), V(-.74, 1, 0)), cv::Affine3d(V(), V(.74, 1, 0))};
  const auto gap = draw();
  EXPECT_EQ(gap.at<cv::Vec3b>(285, 320), clear.at<cv::Vec3b>(285, 320));
  EXPECT_NE(gap.at<cv::Vec3b>(285, 320), cv::Vec3b());
  for (int x : {270, 370})
    EXPECT_EQ(gap.at<cv::Vec3b>(285, x), cv::Vec3b());
}

TEST(CameraLayer, FredrikBlocksTheEyeWithoutChangingSurfaceOrNativeColor)
{
  const DepthMesh mesh(DeskPath());
  const Lens lens{{500, 0, 320, 0, 500, 240, 0, 0, 1}};
  const CameraGuide guide(SD, lens.k);
  // The guide sits entirely under the top and points away from it
  const cv::Affine3d down(V(CV_PI, 0, 0), V(0, 1, -.1));
  const cv::Affine3d eye(V(CV_PI, 0, 0), V(0, 1, .9));
  CameraLayer layer;
  layer.cameras.emplace_back(nullptr, down, &guide, VIOLET);
  const uint64_t base = (uint64_t{1} << 24) | 0x102030;
  std::vector<uint64_t> pixels(SD.area(), base);
  layer.Draw(SD, eye, lens, pixels);
  EXPECT_GT(std::ranges::count_if(pixels, [&](auto p) { return p != base; }), 1000);
  layer.desks = {&mesh, {cv::Affine3d(V(), V(0, 1, 0))}};
  std::ranges::fill(pixels, base);
  layer.Draw(SD, eye, lens, pixels);
  EXPECT_TRUE(std::ranges::all_of(pixels, [&](auto p) { return p == base; }));
  cv::Mat image(SD, CV_8UC3, cv::Scalar(22, 49, 80));
  const auto original = image.clone();
  layer.DrawLive(image, {}, HudDepth(SD), eye, lens);
  EXPECT_EQ(cv::norm(image, original, cv::NORM_INF), 0.);
  layer.desks.poses.front() = cv::Affine3d(V(), V(2, 1, 0));
  layer.DrawLive(image, {}, HudDepth(SD), eye, lens);
  EXPECT_GT(cv::norm(image, original, cv::NORM_INF), 90.);
}

TEST(CameraLayer, NearPlaneKeepsTheDeskInFrontOfTheGuide)
{
  const DepthMesh mesh(DeskPath());
  const Lens lens{{500, 0, 320, 0, 500, 240, 0, 0, 1}};
  // Eye 80 mm above the middle of the desk looking horizontally.
  // The lower centre ray hits the desktop 200 mm ahead of the eye.
  const cv::Affine3d eye(cv::Matx33d(1, 0, 0, 0, 0, -1, 0, 1, 0), V(0, .08, 0));
  cv::Mat depth = cv::Mat::zeros(SD, CV_32F);
  const std::array<cv::Affine3d, 1> poses{cv::Affine3d::Identity()};
  mesh.Rasterize(depth, eye, lens, poses);
  EXPECT_NEAR(depth.at<float>(440, 320), 5., 1.e-5);
  EXPECT_EQ(depth.at<float>(240, 320), 0.f);
}

TEST(CameraLayer, EveryHudExcludesItsOwnCameraAndClearsLostPoses)
{
  for (auto view : {View::Hallway, View::Falcon, View::Station, View::Desk})
  {
    Overlay renderer(view);
    EXPECT_TRUE(renderer.AssetWarnings().empty());
    const auto& scene = renderer.Survey();
    auto reply = StaticScene(scene);
    reply.header.stamp.sec = 7;
    reply.falcon_valid = reply.hallway_valid = true;
    reply.falcon_observation = reply.hallway_observation = reply.header;
    reply.hallway = Distribution(scene.hallway.inv(), cv::Matx33d::eye(), .01);
    reply.falcon = Distribution(cv::Affine3d(V(.1, .3, -.1), V(1, 2, 3)), cv::Matx33d::eye(), .01);
    const cv::Affine3d lid(V(.2, .1, 0), V(1.5, .5, .7));
    renderer.SetDeskCamera(lid, Lens{scene.hallwayK});
    renderer.SetFalconLens(FisheyeLens{scene.hallwayK, {}, cv::Matx33d::eye()});
    using namespace OASIS::LOCALIZATION;
    auto desks = *ReadDesks(DeskLandmarks(DESK_SURVEY));
    const auto cameras = renderer.Cameras(&reply, 7., desks);
    ASSERT_TRUE(cameras.desks.mesh);
    ASSERT_EQ(cameras.desks.poses.size(), desks.size());
    const auto original = desks.front();
    desks.front() = cv::Affine3d::Identity();
    EXPECT_EQ(cameras.desks.poses.front().matrix, original.matrix);
    EXPECT_EQ(renderer.Cameras(&reply, 7., desks).desks.poses.front().matrix, desks.front().matrix);
    EXPECT_FALSE(renderer.Cameras(&reply, 7.).desks.mesh);
    EXPECT_EQ(cameras.cameras.size() + cameras.kinect.has_value(), 3u);
    EXPECT_EQ(cameras.kinect.has_value(), view != View::Hallway);
    for (const auto& c : cameras.cameras)
    {
      ASSERT_TRUE(c.hull);
      ASSERT_TRUE(c.guide);
      if (c.optical.translation() == lid.translation())
        EXPECT_LT(cv::norm(c.inT0 * DeskModel(MacBookPath()).anchor - c.optical.translation()),
                  1e-7);
      else
        EXPECT_LT(cv::norm(c.inT0 * c.hull->Anchor() - c.optical.translation()), 1e-10);
      if (view == View::Desk)
        EXPECT_NE(c.optical.translation(), lid.translation());
      if (view == View::Falcon)
        EXPECT_NE(c.optical.translation(), V(1, 2, 3));
      if (view == View::Station)
        EXPECT_NE(c.bgr, VIOLET);
    }
    renderer.SetDeskCamera({}, {});
    reply.falcon_observation.stamp.sec = reply.hallway_observation.stamp.sec = 6;
    const auto fixed = renderer.Cameras(&reply, 7.);
    EXPECT_FALSE(fixed.kinect);
    EXPECT_EQ(fixed.cameras.size(), view == View::Station ? 0u : 1u);
    if (!fixed.cameras.empty())
    {
      EXPECT_EQ(fixed.cameras.front().bgr, VIOLET);
      EXPECT_LT(cv::norm(fixed.cameras.front().optical.matrix - scene.station.matrix), 1e-10);
    }
    EXPECT_EQ(renderer.Cameras(nullptr, 7.).cameras.size(), fixed.cameras.size());
    reply.station.pose.orientation.w = NAN;
    EXPECT_TRUE(renderer.Cameras(&reply, 7.).Empty());
    reply.header.frame_id = "wrong";
    EXPECT_TRUE(renderer.Cameras(&reply, 7.).Empty());
  }
}
TEST(RenderStage, PreservesOrderThroughErrorsAndDrainsTheLastImage)
{
  std::vector<int> sent;
  int errors = 0;
  {
    auto failed = [&](const std::exception&) { ++errors; };
    OASIS::RenderStage delivery(failed), projection(failed);
    for (int i = 0; i < 12; ++i)
      projection.Submit(
          [&, image = std::make_unique<int>(i)]() mutable
          {
            if (*image == 4)
              throw std::runtime_error("bad exposure");
            delivery.Submit([&, pixels = std::move(image)] { sent.push_back(*pixels); });
          });
  }
  EXPECT_EQ(errors, 1);
  EXPECT_EQ(sent, (std::vector<int>{0, 1, 2, 3, 5, 6, 7, 8, 9, 10, 11}));
}

TEST(CameraLayer, DeferredExposureSurvivesCalibrationChangeAndTurnEnd)
{
  using namespace OASIS::LOCALIZATION;
  Overlay renderer(View::Hallway);
  const auto& scene = renderer.Survey();
  auto reply = StaticScene(scene);
  reply.header.stamp.sec = 7;
  reply.hallway_valid = reply.falcon_valid = true;
  reply.falcon_observation = reply.header;
  reply.hallway = Distribution(scene.hallway.inv(), cv::Matx33d::eye(), .01);
  reply.falcon = Distribution(cv::Affine3d(V(.1, .3, -.1), V(1, 2, 3)), cv::Matx33d::eye(), .01);
  renderer.SetDeskCamera(cv::Affine3d(V(.2, .1, 0), V(1.5, .5, .7)), Lens{DESK_K});
  const auto desks = *ReadDesks(DeskLandmarks(DESK_SURVEY));
  renderer.SetFalconLens(FisheyeLens{scene.hallwayK, {}, cv::Matx33d::eye()});
  cv::Mat image(1080, 1920, CV_8UC3, cv::Scalar(33, 57, 98)), expected = image.clone();
  cv::Mat depth = cv::Mat::zeros(image.size(), CV_16U);
  depth(cv::Rect(640, 360, 640, 360)).setTo(420);
  renderer.Draw(expected, &reply, nullptr, 7., {}, depth, desks, {}, 3.);
  ASSERT_TRUE(renderer.Projection());
  auto eye = *renderer.Projection();
  Overlay::Finish finish;
  renderer.Draw(image, &reply, nullptr, 7., {}, depth, desks, {}, 3., {}, {}, {}, {}, &finish);
  ASSERT_TRUE(finish);
  renderer.SetDeskCamera(cv::Affine3d(), Lens{scene.hallwayK});
  renderer.SetHallwayDistortion(PlumbBob(.001, .002, .001, .002, .003));
  renderer.SetFalconLens({});
  cv::Mat live = image.clone();
  renderer.Draw(live, nullptr, nullptr, 8., {}, depth);
  EXPECT_FALSE(renderer.Orbiting());
  auto view = finish();
  ASSERT_TRUE(view);
  EXPECT_EQ(eye.fromT0.matrix, view->fromT0.matrix);
  EXPECT_EQ(eye.lens.k, view->lens.k);
  EXPECT_EQ(cv::norm(expected, image, cv::NORM_INF), 0.);
}

} // namespace
