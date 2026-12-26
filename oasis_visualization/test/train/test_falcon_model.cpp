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
#include <opencv2/calib3d.hpp>

using namespace OASIS::TRAIN;
using namespace OASIS::LOCALIZATION;

namespace
{
const cv::Size SIZE(640, 360);
const Lens VIEW{cv::Matx33d(400, 0, 320, 0, 400, 180, 0, 0, 1)};
using V = cv::Vec3d;
using Pixels = std::vector<uint64_t>;

// Independent regression fixture from the 2304 x 1296 IMX708 Wide mode
const FisheyeLens WIDE{
    cv::Matx33d(832.79313527415741,
                0,
                959.57301568134255,
                0,
                830.94487428079424,
                548.20955553320027,
                0,
                0,
                1),
    {.027978827823831629, 1.2094034134265199, -1.2733884753384448, .34684038601457284},
    cv::Matx33d::eye()};
// Put projection-only fixtures entirely on the room side of W0
const cv::Affine3d IN_ROOM(cv::Matx33d::eye(), V(0, 1, 0));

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
  const auto guide = CameraGuide::Wide({1920, 1080}, WIDE).value();
  const CameraView ship(&model, optical, &guide, {48, 179, 255});
  EXPECT_LT(cv::norm(ship.inT0 * a - ship.optical.translation()), 1e-12);
  EXPECT_EQ(ship.optical.matrix, optical.matrix);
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

TEST(FalconModel, ModuleAndHullRegisterToOneOpticalPoseThroughTheTurn)
{
  Overlay overlay(Overlay::View::Hallway);
  ASSERT_TRUE(overlay.AssetWarnings().empty()) << overlay.AssetWarnings();
  overlay.SetFalconLens(WIDE);
  const auto& scene = overlay.Survey();
  auto reply = StaticScene(scene);
  reply.falcon_valid = true;
  reply.header.stamp.sec = 12;
  reply.falcon_observation = reply.header;
  const auto desks = *ReadDesks(DeskLandmarks(DESK_SURVEY));
  const HallwayOrbit orbit(scene.hallway, desks, Lens{scene.hallwayK});
  const cv::Affine3d optical(V(.86, -.42, .39), V(1.7, .44, .72));
  reply.falcon = Distribution(optical, cv::Matx33d::eye(), .01);
  const auto layer = overlay.Cameras(&reply, 12.);
  ASSERT_EQ(layer.cameras.size(), 2u);
  const auto& ship = layer.cameras.back();
  ASSERT_TRUE(ship.hull);
  ASSERT_TRUE(ship.part);
  ASSERT_TRUE(ship.guide);
  EXPECT_EQ(ship.part->Triangles(), 2722u);
  EXPECT_LT(cv::norm(ship.part->Extent() - V(.025, .023871, .012029)), 1e-7);
  EXPECT_EQ(ship.part->Anchor(), V());
  EXPECT_EQ(ship.part->ToOptical().rotation(), ship.hull->ToOptical().rotation());
  EXPECT_LT(cv::norm((ship.partInT0 * ship.part->ToOptical().inv()).matrix - optical.matrix),
            1e-12);
  EXPECT_LT(cv::norm(ship.partInT0.rotation() - ship.inT0.rotation()), 1e-12);
  const auto lens = ship.partInT0 * ship.part->Anchor();
  EXPECT_LT(cv::norm(ship.inT0.inv() * lens - ship.hull->Anchor()), 1e-12);
  EXPECT_LT(cv::norm(ship.optical.matrix - optical.matrix), 1e-12);
  for (int i = 0; i <= 72; ++i)
  {
    const double t = HallwayOrbit::DURATION * i / 72.;
    const auto view = orbit.View(t);
    const auto apex = view * ship.optical.translation();
    EXPECT_LT(cv::norm(view * lens - apex), 1e-12);
    if (apex[2] > NEAR_PLANE)
      EXPECT_LT(cv::norm(orbit.LensAt(t).Project(view * lens) - orbit.LensAt(t).Project(apex)),
                1e-9);
  }
  EXPECT_LT(cv::norm(orbit.View(HallwayOrbit::DURATION).matrix - orbit.Home().matrix), 1e-10);
  EXPECT_THROW(CameraModule(FalconCameraPath(), "StationOptical"), std::runtime_error);
}

TEST(CameraGuide, WideBoundaryRoundTripsRawPixelsAndExcludesFullPadding)
{
  const auto guide = CameraGuide::Wide({1920, 1080}, WIDE);
  ASSERT_TRUE(guide);
  ASSERT_EQ(guide->RimSize(), 256u);
  const Lens full{Scene(SurveyPath()).falconK};
  std::vector<cv::Point2d> rays, raw;
  const cv::Point2d corners[]{{0, 0}, {1919, 0}, {1919, 1079}, {0, 1079}};
  for (size_t i = 0; i < guide->RimSize(); ++i)
  {
    const auto p = guide->Rim(i);
    EXPECT_EQ(p[2], .5);
    const auto uv = full.Project(p);
    EXPECT_GE(uv.x, -1e-6);
    EXPECT_LE(uv.x, 1919. + 1e-6);
    EXPECT_GT(uv.y, 2.53);
    EXPECT_LT(uv.y, 1076.47);
    rays.emplace_back(p[0] / p[2], p[1] / p[2]);
  }
  cv::fisheye::distortPoints(rays, raw, WIDE.k, WIDE.d);
  for (size_t i = 0; i < raw.size(); ++i)
  {
    const auto a = corners[i / 64], b = corners[(i / 64 + 1) % 4];
    EXPECT_LT(cv::norm(raw[i] - (a + (b - a) * (double(i % 64) / 64))), 1. / 32.);
  }
  EXPECT_NEAR(guide->Rim(64)[0] - guide->Rim(0)[0], 1.390447466, 1e-8);
  EXPECT_NEAR(guide->Rim(192)[1] - guide->Rim(0)[1], .779860990, 1e-8);
  EXPECT_GT(full.Project(guide->Rim(32)).y, 70.);
  auto shifted = WIDE;
  shifted.r = cv::Affine3d(V(.01, -.05, .04), V()).rotation();
  const auto other = CameraGuide::Wide({1920, 1080}, shifted);
  ASSERT_TRUE(other);
  for (size_t i = 0; i < guide->RimSize(); ++i)
  {
    const auto v = shifted.r * guide->Rim(i);
    EXPECT_LT(cv::norm(other->Rim(i) - v * (.50 / v[2])), 1e-12);
  }
}

TEST(FalconModel, InvalidWideCalibrationRemovesOnlyTheGuideAndRecovers)
{
  Overlay overlay(Overlay::View::Hallway);
  auto reply = StaticScene(overlay.Survey());
  reply.falcon_valid = true;
  reply.header.stamp.sec = 10;
  reply.falcon_observation = reply.header;
  reply.falcon = Distribution(IN_ROOM, cv::Matx33d::eye(), .01);
  auto hasGuide = [&]()
  {
    const auto layer = overlay.Cameras(&reply, 10.);
    EXPECT_TRUE(layer.cameras.front().guide);
    const auto& ship = layer.cameras.back();
    EXPECT_TRUE(ship.hull && ship.part);
    return ship.guide != nullptr;
  };
  EXPECT_FALSE(hasGuide());
  for (int i = 0; i < 5; ++i)
  {
    overlay.SetFalconLens(WIDE);
    EXPECT_TRUE(hasGuide());
    auto bad = WIDE;
    if (i == 0)
      bad.k(0, 0) = 0.;
    if (i == 1)
      bad.d[3] = NAN;
    if (i == 2)
      bad.d = {-5, 0, 0, 0};
    if (i == 3)
      bad.r(0, 0) = -1.;
    if (i == 4)
      bad.r = cv::Affine3d(V(0, CV_PI, 0), V()).rotation();
    overlay.SetFalconLens(bad);
    EXPECT_FALSE(hasGuide());
  }
  overlay.SetFalconLens(WIDE);
  EXPECT_TRUE(hasGuide());
  overlay.SetFalconLens(std::nullopt);
  EXPECT_FALSE(hasGuide());
}

TEST(FalconModel, PhysicalWindowStaysFixedWhenTheOrbitLensWidens)
{
  const Scene scene(SurveyPath());
  const auto desks = *ReadDesks(DeskLandmarks(DESK_SURVEY));
  const HallwayOrbit orbit(scene.hallway, desks, Lens{scene.hallwayK});
  const Lens physical{scene.falconK};
  const FalconModel model(FalconPath());
  const cv::Affine3d pose(V(.27, -.11, .45), V(.84, .94, .6));
  const auto guide = CameraGuide::Wide({1920, 1080}, WIDE);
  ASSERT_TRUE(guide);
  CameraLayer ship;
  ship.cameras.emplace_back(&model, pose, &*guide, V(48, 179, 255));
  const V corners[]{guide->Rim(0), guide->Rim(64), guide->Rim(128), guide->Rim(192)};
  for (const auto& corner : corners)
  {
    EXPECT_DOUBLE_EQ(corner[2], .5);
    const auto uv = physical.Project(corner);
    EXPECT_GT(uv.y, 0.);
    EXPECT_LT(uv.y, 1079.);
  }
  // Hold the eye fixed and test actual edge coverage with both lenses
  const cv::Affine3d eye = cv::Affine3d(cv::Matx33d::eye(), V(0, 0, 2)) * pose.inv();
  for (double t : {0., 8.})
  {
    const auto lens = orbit.LensAt(t);
    const cv::Size size(1920, 1080);
    Pixels pixels(size.area());
    guide->Draw(size, eye, ship.cameras.front().optical, lens, pixels, {48, 179, 255});
    for (const auto& corner : corners)
    {
      const cv::Point p = lens.Project(eye * (pose * corner));
      const auto pixel = pixels[p.y * size.width + p.x];
      EXPECT_GT(Color(pixel)[2], 75);
      EXPECT_EQ(Depth(pixel), 0);
    }
  }
}

TEST(CameraGuide, NativeProjectionChangesDepthWithoutMovingRectifiedRays)
{
  CameraGuide guide(SIZE, VIEW.k);
  const int x = CameraGuide::COLS / 2, y = CameraGuide::ROWS / 2;
  const auto corner = guide.Point(0, 0);
  EXPECT_DOUBLE_EQ(corner[2], .5);
  ASSERT_TRUE(guide.SetDistortion(PlumbBob(-.2, 0., 0., 0., 0.)));
  const double r = std::hypot(.8, .45);
  EXPECT_NEAR(guide.Point(0, 0)[2], .5 * (1. - .2 * r * r), 1e-12);
  EXPECT_LT(guide.Point(0, 0)[2], guide.Point(x, 0)[2]);
  EXPECT_LT(guide.Point(x, 0)[2], guide.Point(x, y)[2]);
  EXPECT_EQ(guide.Point(x, y), V(0, 0, .5));
  EXPECT_LT(cv::norm(corner.cross(guide.Point(0, 0))), 1e-12);
  // A tangential correction contributes its component along the ray
  ASSERT_TRUE(guide.SetDistortion(PlumbBob(.1, 0., 0., .02, 0.)));
  EXPECT_NEAR(guide.Point(0, y)[2], .5 * (1. + .1 * .8 * .8 - 3 * .02 * .8), 1e-12);
  const auto valid = guide.Point(0, 0);
  EXPECT_FALSE(guide.SetDistortion(PlumbBob(-2., 0., 0., 0., 0.)));
  EXPECT_EQ(guide.Point(0, 0), valid);
}

TEST(CameraGuide, CurvedCapOccludesAgainstTheActualSurface)
{
  CameraGuide guide(SIZE, VIEW.k);
  ASSERT_TRUE(guide.SetDistortion(PlumbBob(-.2, 0., 0., 0., 0.)));
  const cv::Affine3d front(V(0, CV_PI, 0), V(0, 0, 1.5));
  Pixels pixels(SIZE.area(), Surface(1.f / 1.025f));
  guide.Draw(SIZE, front * IN_ROOM.inv(), IN_ROOM, VIEW, pixels, {48, 179, 255});
  // The centre is 1 m away. Both corners and most of the rim lie behind
  // the same occluder despite sharing the original pinhole bearings.
  EXPECT_EQ(Color(pixels[190 * SIZE.width + 320]), V(6, 14, 18));
  EXPECT_EQ(pixels[190 * SIZE.width + 440], Surface(1.f / 1.025f));
}

TEST(CameraGuide, BlendsOnlyOnceAndLeavesDepthAndSurfaceIntact)
{
  const CameraGuide guide(SIZE, VIEW.k);
  const cv::Affine3d camera(cv::Matx33d::eye(), V(0, 0, 1));
  Pixels pixels(SIZE.area(), Surface(.4f));
  guide.Draw(SIZE, camera * IN_ROOM.inv(), IN_ROOM, VIEW, pixels, {48, 179, 255});
  for (const auto p : pixels)
    ASSERT_EQ(p >> 24, Surface(.4f) >> 24);
  // The ray meets both the left side and the end face
  const auto p = Color(pixels[175 * SIZE.width + 266]);
  EXPECT_EQ(p, V(6, 14, 18));
  std::ranges::fill(pixels, Surface(2.f));
  guide.Draw(SIZE, camera * IN_ROOM.inv(), IN_ROOM, VIEW, pixels, {48, 179, 255});
  EXPECT_TRUE(std::ranges::all_of(pixels, [](uint64_t p) { return p == Surface(2.f); }));
}

TEST(CameraGuide, ClipsFacesAndRaysAcrossTheNearPlaneAndImageEdge)
{
  auto draw = [](V center)
  {
    const auto guide = CameraGuide::Wide({1920, 1080}, WIDE).value();
    const cv::Affine3d camera(cv::Matx33d::eye(), center);
    Pixels pixels(SIZE.area());
    guide.Draw(SIZE, camera * IN_ROOM.inv(), IN_ROOM, VIEW, pixels, {48, 179, 255});
    return pixels;
  };
  // Inside the wider lens the entire eye sees the translucent cap.
  // Move sideways until the physical rim enters the viewport.
  const auto inside = draw(V(.22, 0, -.10));
  EXPECT_EQ(Color(inside[180 * SIZE.width + 320])[2], 17);
  for (const auto& center : {V(.45, 0, -.10), V(.86, 0, 1.)})
  {
    SCOPED_TRACE(cv::format("eye offset %.2f", center[0]));
    const auto pixels = draw(center);
    EXPECT_GT(std::ranges::count_if(pixels, [](uint64_t p) { return Color(p)[2] > 80; }), 20);
    EXPECT_GT(std::ranges::count_if(pixels, [](uint64_t p) { return Color(p)[2] == 17; }), 100);
  }
  for (const auto& center : {V(0, 0, -1.), V(4, 0, 1.)})
    EXPECT_EQ(draw(center), Pixels(SIZE.area()));
}

TEST(CameraGuide, CutsAtW0BeforeOrbitProjectionAndNearClipping)
{
  const auto guide = CameraGuide::Wide({1920, 1080}, WIDE).value();
  // Looking along W0, all points in the room project below the principal
  // row. Rotate the eye about its axis to put W0 on the principal column.
  for (double roll : {0., CV_PI / 2})
    for (double distance : {.08, 1.5})
    {
      const cv::Affine3d view(V(0, 0, roll), V(0, 0, distance));
      auto draw = [&](double y, double pitch)
      {
        Pixels pixels(SIZE.area());
        const cv::Affine3d emitter(V(pitch, 0, 0), V(0, y, 0));
        guide.Draw(SIZE, view, emitter, VIEW, pixels, {48, 179, 255});
        return pixels;
      };
      // Entire volume behind W0, then touching it at just the apex
      EXPECT_EQ(draw(-.02, CV_PI / 2), Pixels(SIZE.area()));
      EXPECT_EQ(draw(0., CV_PI / 2), Pixels(SIZE.area()));
      // Partial cuts through a curved cap, including a source on W0
      for (double h : {0., .09})
      {
        const auto pixels = draw(h, .26);
        int tinted = 0, bright = 0, leaks = 0;
        for (int y = 0; y < SIZE.height; ++y)
          for (int x = 0; x < SIZE.width; ++x)
          {
            const auto pixel = pixels[y * SIZE.width + x];
            if (!pixel)
              continue;
            // Allow one pixel for antialiasing of the cut contour
            leaks += roll == 0 ? y < 179 : x > 321;
            tinted += Color(pixel)[2] == 17;
            bright += Color(pixel)[2] > 75;
          }
        EXPECT_EQ(leaks, 0);
        EXPECT_GT(tinted, 100);
        EXPECT_GT(bright, 5);
      }
    }
}

TEST(CameraGuide, ClipsBothWallsAtTheFarCorner)
{
  const Scene scene(SurveyPath());
  const V corner(4.420, 0, 0);
  EXPECT_LT(cv::norm(scene.w1Plane - cv::Vec4d(-1, 0, 0, corner[0])), 1.e-12);
  const auto tag = scene.Find("tag36h11", 2);
  ASSERT_TRUE(tag);
  EXPECT_EQ(scene.prints[*tag].surface, "W1");
  for (int i = 0; i < 4; ++i)
    EXPECT_NEAR(scene.tags.at<double>(4 * *tag + i, 0), corner[0], 1.e-12);

  const auto guide = CameraGuide::Wide({1920, 1080}, WIDE, scene.w1Plane).value();
  for (const double distance : {.08, 1.5})
  {
    // Look along the W0/W1 intersection. The room occupies the lower left.
    const cv::Affine3d view(cv::Matx33d::eye(), V(0, 0, distance) - corner);
    for (const auto& offset : {V(-.04, .06, 0), V(0, 0, 0), V(.02, -.04, 0)})
    {
      const cv::Affine3d emitter(V(.13, .22, 0), corner + offset);
      Pixels pixels(SIZE.area());
      guide.Draw(SIZE, view, emitter, VIEW, pixels, {48, 179, 255});
      int leaks = 0, tinted = 0;
      for (int y = 0; y < SIZE.height; ++y)
        for (int x = 0; x < SIZE.width; ++x)
          if (const auto p = pixels[y * SIZE.width + x])
          {
            // Allow the antialiased edge to extend by one pixel
            leaks += y < 179 || x > 321;
            tinted += Color(p)[2] == 17;
          }
      EXPECT_EQ(leaks, 0);
      EXPECT_GT(tinted, 100);
    }
  }
}

TEST(CameraGuide, FarWallClosesTheVolumeAtTheMeasuredDepth)
{
  const Scene scene(SurveyPath());
  const CameraGuide guide(SIZE, VIEW.k, scene.w1Plane);
  const cv::Affine3d view = cv::Affine3d(V(0, -CV_PI / 2, 0), V(5.42, 1, 0)).inv();
  const cv::Affine3d emitter(V(0, CV_PI / 2, 0), V(4.16, 1, 0));
  Pixels pixels(SIZE.area(), Surface(1.f / .95f));
  guide.Draw(SIZE, view, emitter, VIEW, pixels, {48, 179, 255});
  EXPECT_TRUE(std::ranges::all_of(pixels, [](auto p) { return p == Surface(1.f / .95f); }));
  std::ranges::fill(pixels, Surface(1.f / 1.01f));
  guide.Draw(SIZE, view, emitter, VIEW, pixels, {48, 179, 255});
  EXPECT_EQ(Color(pixels[180 * SIZE.width + 320]), V(6, 14, 18));
  EXPECT_EQ(pixels[180 * SIZE.width + 430], Surface(1.f / 1.01f));

  const cv::Affine3d outside(V(0, CV_PI / 2, 0), V(4.45, 1, 0));
  std::ranges::fill(pixels, 0);
  guide.Draw(SIZE, view, outside, VIEW, pixels, {48, 179, 255});
  EXPECT_EQ(pixels, Pixels(SIZE.area()));
}

TEST(CameraGuide, WallFootprintUsesTheOriginalRaysAndPreservesDepth)
{
  const CameraGuide guide(SIZE, VIEW.k);
  const cv::Affine3d emitter(V(CV_PI / 2, 0, 0), V(0, .26, 0));
  // Look through the clipped end from one metre behind W0. The original
  // cap would be only 0.76 m from this eye. The cut is exactly 1 m away.
  const auto view = cv::Affine3d(V(-CV_PI / 2, 0, 0), V(0, -1, 0)).inv();
  CameraLayer layer;
  layer.cameras.emplace_back(nullptr, emitter, &guide, V(48, 179, 255));
  Pixels pixels(SIZE.area(), Surface(1.f / .95f));
  layer.Draw(SIZE, view, VIEW, pixels);
  EXPECT_TRUE(std::ranges::all_of(pixels, [](auto p) { return p == Surface(1.f / .95f); }));
  // A surface just beyond W0 reveals the translucent end while hiding
  // the apex. No internal mesh edges should be painted across this face.
  std::ranges::fill(pixels, Surface(1.f / 1.01f));
  layer.Draw(SIZE, view, VIEW, pixels);
  EXPECT_EQ(Color(pixels[180 * SIZE.width + 320]), V(6, 14, 18));
  EXPECT_EQ(pixels[180 * SIZE.width + 430], Surface(1.f / 1.01f));
  for (const auto pixel : pixels)
    ASSERT_EQ(pixel >> 24, Surface(1.f / 1.01f) >> 24);
  // At Y = 0 the corner rays have travelled 260 mm along optical Z
  for (int i : {0, CameraGuide::COLS - 1})
    for (int j : {0, CameraGuide::ROWS - 1})
    {
      const auto hit = emitter * (guide.Point(i, j) * (.26 / .5));
      EXPECT_NEAR(hit[1], 0., 1.e-12);
      const cv::Point at = VIEW.Project(view * hit);
      EXPECT_GT(Color(pixels[at.y * SIZE.width + at.x])[2], 70);
    }
}

TEST(CameraGuide, RawStationGuideEndsAtTheSameWallOnLiveTiles)
{
  const Scene survey(SurveyPath());
  const Lens lens{survey.stationK, PlumbBob(survey.stationD.ptr<double>())};
  const auto guide = CameraGuide::Raw({640, 480}, lens);
  ASSERT_TRUE(guide);
  int behind = 0;
  for (size_t i = 0; i < guide->RimSize(); ++i)
    behind += (survey.station * guide->Rim(i))[1] < 0.;
  ASSERT_GT(behind, 0);
  ASSERT_LT(behind, 128);
  CameraLayer layer;
  layer.cameras.emplace_back(nullptr, survey.station, &*guide, V(255, 105, 190));
  const cv::Affine3d view(cv::Matx33d::eye(), V(-.2, 0, 1.5));
  cv::Mat frame = cv::Mat::zeros(SIZE, CV_8UC3);
  HudDepth paint(SIZE);
  layer.DrawLive(frame, {}, paint, view, VIEW);
  EXPECT_EQ(cv::countNonZero(frame.rowRange(0, 179).reshape(1)), 0);
  EXPECT_GT(cv::countNonZero(frame.rowRange(180, 360).reshape(1)), 1000);
  EXPECT_GT(cv::norm(frame.row(180), cv::NORM_INF), 80.);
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
  const auto guide = CameraGuide::Wide({1920, 1080}, WIDE);
  ASSERT_TRUE(guide);
  CameraLayer ship;
  ship.cameras.emplace_back(&model, pose, &*guide, V(48, 179, 255));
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
  overlay.SetFalconLens(WIDE);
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
    const auto unmatched = draw(11.);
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
    EXPECT_EQ(cv::norm(draw(11.), unmatched, cv::NORM_INF), 0);
    reply.falcon.pose.position.x = NAN;
    EXPECT_EQ(cv::norm(draw(), base, cv::NORM_INF), 0);
    reply.falcon = original;
    reply.falcon_valid = false;
    EXPECT_EQ(cv::norm(draw(), base, cv::NORM_INF), 0);
  }
}

TEST(FalconModel, OnboardSkipsHullAndStationClipsOutOfViewHull)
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
  station.DrawStation(a, scene.station.inv(), scene.board, Lens{scene.stationK}, &reply, {});
  reply.falcon_valid = false;
  station.DrawStation(b, scene.station.inv(), scene.board, Lens{scene.stationK}, &reply, {});
  EXPECT_EQ(cv::norm(a, b, cv::NORM_INF), 0);
}
} // namespace
