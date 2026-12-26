/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */


#include "ros/landmarks.hpp"
#include "train/overlay.hpp"

#include <array>

#include <gtest/gtest.h>
#include <opencv2/imgproc.hpp>

using namespace OASIS::TRAIN;

namespace
{
cv::Vec3b KinectColor(int mm)
{
  cv::Mat bins, bgr;
  cv::convertScaleAbs(cv::Mat(1, 1, CV_16U, cv::Scalar(mm)), bins, 255. / 4500.);
  cv::applyColorMap(255 - bins, bgr, cv::COLORMAP_VIRIDIS);
  return bgr.at<cv::Vec3b>(0, 0);
}
} // namespace

TEST(DepthMesh, NearestTabletopAndRegisteredForeground)
{
  const DepthMesh desk(DeskPath());
  // Downward pinhole at 1 m, projecting 1 mm per pixel at the first top
  const Lens lens{{1000., 0., 800., 0., 1000., 400., 0., 0., 1.}};
  const cv::Affine3d down(cv::Matx33d(1, 0, 0, 0, -1, 0, 0, 0, -1), cv::Vec3d(0, 0, 1));
  const std::array<cv::Affine3d, 2> stacked{
      cv::Affine3d::Identity(), cv::Affine3d::Identity().translate(cv::Vec3d(0, 0, -1))};
  cv::Mat pixels = cv::Mat::zeros(800, 1600, CV_8UC3);
  desk.Draw(pixels, down, lens, stacked);
  EXPECT_EQ(pixels.at<cv::Vec3b>(400, 800), KinectColor(1000));
  // 1384.3 mm across, including the unrounded ends of the top
  EXPECT_EQ(pixels.at<cv::Vec3b>(400, 1492), KinectColor(1000));
  EXPECT_EQ(pixels.at<cv::Vec3b>(400, 1493), cv::Vec3b());
  EXPECT_EQ(pixels.at<cv::Vec3b>(400, 108), KinectColor(1000));
  EXPECT_EQ(pixels.at<cv::Vec3b>(400, 107), cv::Vec3b());

  // Only a valid, nonblack return more than 90 mm closer wins. Include
  // a black pixel with a spurious near reading and a nonblack zero depth.
  cv::Mat ranges = cv::Mat::zeros(pixels.size(), CV_16U);
  const std::array<int, 6> mm{0, 909, 910, 950, 1800, 600};
  for (int i = 0; i < static_cast<int>(mm.size()); ++i)
  {
    ranges.at<uint16_t>(400, 800 + i) = mm[i];
    pixels.at<cv::Vec3b>(400, 800 + i) = i == 5 ? cv::Vec3b() : KinectColor(mm[i]);
  }
  HudDepth capture(pixels.size());
  desk.Draw(pixels, down, lens, stacked, ranges, 1., &capture);
  EXPECT_EQ(capture.mm.at<uint16_t>(400, 800), 1000);
  EXPECT_EQ(capture.mm.at<uint16_t>(400, 801), 0);
  for (int i = 0; i < static_cast<int>(mm.size()); ++i)
    EXPECT_EQ(pixels.at<cv::Vec3b>(400, 800 + i), KinectColor(i == 1 ? 909 : 1000));

  // A missing metric packet must still let the foreground cut through
  // both overlapping instances. Saturated returns leave both visible.
  pixels.colRange(0, 800).setTo(KinectColor(600));
  pixels.colRange(800, 1600).setTo(KinectColor(5000));
  desk.Draw(pixels, down, lens, stacked, DepthFromViridis(pixels));
  EXPECT_EQ(pixels.at<cv::Vec3b>(400, 799), KinectColor(600));
  EXPECT_EQ(pixels.at<cv::Vec3b>(400, 800), KinectColor(1000));
}

TEST(DepthMesh, PostsAndFeetLeaveOpenSpaceBelowTop)
{
  const DepthMesh desk(DeskPath());
  const Lens lens{{1000., 0., 800., 0., 1000., 100., 0., 0., 1.}};
  // View from the back, 2 m from the desk center
  const cv::Affine3d back(cv::Matx33d(1, 0, 0, 0, 0, -1, 0, 1, 0), cv::Vec3d(0, 0, 2));
  const std::array<cv::Affine3d, 1> origin{cv::Affine3d::Identity()};
  cv::Mat pixels = cv::Mat::zeros(600, 1600, CV_8UC3);
  desk.Draw(pixels, back, lens, origin);
  EXPECT_EQ(pixels.at<cv::Vec3b>(300, 800), cv::Vec3b());
  for (int sign : {-1, 1})
  {
    // Uprights are centered 614 mm from the middle and 119 mm behind it.
    // The feet reach back to 346 mm behind the middle at 735 mm down.
    EXPECT_NE(pixels.at<cv::Vec3b>(300, 800 + sign * 327), cv::Vec3b());
    EXPECT_EQ(pixels.at<cv::Vec3b>(535, 800 + sign * 371), KinectColor(1654));
  }
}

TEST(TrainOverlay, ReprojectsThreeDesksWithTwoOpenBridgeSpans)
{
  Scene scene(SurveyPath());
  Overlay hallway(Overlay::View::Hallway);
  auto reply = StaticScene(scene);
  reply.hallway_valid = true;
  using namespace OASIS::LOCALIZATION;
  const auto desks = ReadDesks(DeskLandmarks(DESK_SURVEY));
  ASSERT_TRUE(desks);
  const Lens lens{scene.hallwayK};
  for (double shift : {0., -.15})
  {
    const auto camera = scene.hallway.translate(cv::Vec3d(shift, 0, 0));
    reply.hallway = Distribution(camera.inv(), cv::Matx33d::zeros(), 0);
    cv::Mat pixels = cv::Mat::zeros(1080, 1920, CV_8UC3);
    hallway.Draw(pixels, &reply, nullptr, 10. + shift, {}, {}, *desks);
    const auto pixel = [&](double x)
    { return cv::Point(lens.Project(camera * cv::Vec3d(x + .128, .41, 0.))); };
    // At the far gap's midpoint the far desk frame is visible below the
    // track. Aim closer to the middle desk to look through both spans.
    for (double x : {1., 2.68})
      EXPECT_EQ(pixels.at<cv::Vec3b>(pixel(x)), cv::Vec3b());
    for (double x : {0., 1.78, 3.57, 3.94})
    {
      const cv::Point uv = pixel(x);
      // Intersect the integer pixel's ray with the tabletop plane in T0
      const auto ray = lens.k.inv() * cv::Vec3d(uv.x, uv.y, 1);
      const auto fromCamera = camera.inv();
      const auto dz = (fromCamera.rotation() * ray)[2];
      const double z = -fromCamera.translation()[2] / dz;
      EXPECT_EQ(pixels.at<cv::Vec3b>(uv), KinectColor(cvRound(1000 * z))) << uv;
    }
  }
}

TEST(DeskMap, RequiresThreeCompletePosesInT0)
{
  using namespace OASIS::LOCALIZATION;
  auto map = DeskLandmarks(DESK_SURVEY);
  const auto desks = ReadDesks(map);
  ASSERT_TRUE(desks);
  for (size_t i = 0; i < desks->size(); ++i)
  {
    const auto& pose = (*desks)[i];
    EXPECT_LT(cv::norm(pose.translation() - cv::Vec3d(DESK_SURVEY.data() + 6 * i)), 1e-8);
    EXPECT_LT(cv::norm(pose.rvec() - cv::Vec3d(DESK_SURVEY.data() + 6 * i + 3)), 1e-8);
  }
  map.header.frame_id = "world";
  EXPECT_FALSE(ReadDesks(map));
  map.header.frame_id = "T0";
  map.poses[0].orientation.w = 0.;
  EXPECT_FALSE(ReadDesks(map));
  map.poses.pop_back();
  EXPECT_FALSE(ReadDesks(map));
  EXPECT_FALSE(ValidDesks({}));
}

TEST(TrainOverlay, FalconBlendsTheNearestDeskOnceBeforeDrawingRails)
{
  using namespace OASIS::LOCALIZATION;
  Scene scene(SurveyPath());
  auto reply = StaticScene(scene);
  Overlay falcon(Overlay::View::Falcon);
  const auto desks = ReadDesks(DeskLandmarks(DESK_SURVEY));
  ASSERT_TRUE(desks);
  // Look straight down from 1 m above the first desktop
  const cv::Affine3d down(cv::Matx33d(1, 0, 0, 0, -1, 0, 0, 0, -1), cv::Vec3d(-.128, .38, 1.));
  reply.falcon = Distribution(down.inv(), cv::Matx33d::zeros(), 0);
  const cv::Vec3b color(50, 80, 110);
  cv::Mat image(1080, 1920, CV_8UC3, color);
  auto expected = image.clone();
  falcon.Draw(image, &reply, nullptr, 1., {}, {}, *desks);
  EXPECT_EQ(cv::norm(image, expected, cv::NORM_INF), 0.);
  reply.falcon_valid = true;
  falcon.Draw(image, &reply, nullptr, 2., {}, {}, *desks);
  const cv::Vec3b blend = cv::Vec3d(color) * .67 + cv::Vec3d(KinectColor(1000)) * .33;
  const Lens lens{scene.falconK};
  const cv::Point center = lens.Project(down * cv::Vec3d(.128, .38, 0.));
  EXPECT_EQ(image.at<cv::Vec3b>(center), blend);

  // In this patch the only surfaces are the flat desktop and the track
  const cv::Point joint = lens.Project(down * scene.Contact(.128));
  const cv::Rect patch(joint.x - 40, joint.y - 40, 80, 80);
  expected.setTo(blend);
  // Use the same round trip through the camera quaternion for subpixel
  // rail strokes. A small coordinate difference can change antialiasing.
  Rails(scene).Draw(expected, Transform(reply.falcon).inv(), lens);
  EXPECT_EQ(cv::norm(image(patch), expected(patch), cv::NORM_INF), 0.);
}

TEST(Tabletop, HolesUseNearestMeasurementWithoutSpreadingAcrossBlack)
{
  const Lens lens{{100., 0., 40., 0., 100., 20., 0., 0., 1.}};
  const cv::Affine3d down(cv::Matx33d(1, 0, 0, 0, -1, 0, 0, 0, -1), cv::Vec3d(0, .18, 1));
  const std::array poses{cv::Affine3d(cv::Matx33d::eye(), cv::Vec3d(0, .18, 0))};
  cv::Mat depth = cv::Mat::zeros(40, 80, CV_16U);
  cv::Mat viridis = cv::Mat::zeros(depth.size(), CV_8UC3);
  // A low object, a desktop sample, and a black pixel with a bad reading
  depth.at<uint16_t>(20, 31) = 980;
  viridis.at<cv::Vec3b>(20, 31) = KinectColor(980);
  depth.at<uint16_t>(20, 39) = 1000;
  viridis.at<cv::Vec3b>(20, 39) = KinectColor(1000);
  depth.at<uint16_t>(20, 38) = 800;
  cv::Mat objectMm;
  const auto mask = TabletopMask(viridis, depth, down, lens, poses, &objectMm);
  EXPECT_EQ(objectMm.at<uint16_t>(20, 32), 980);
  EXPECT_EQ(objectMm.at<uint16_t>(20, 36), 0);
  EXPECT_EQ(mask.at<uint8_t>(20, 31), 255);
  EXPECT_EQ(mask.at<uint8_t>(20, 32), 255);
  EXPECT_EQ(mask.at<uint8_t>(20, 35), 255);
  EXPECT_EQ(mask.at<uint8_t>(20, 36), 0);
  EXPECT_EQ(mask.at<uint8_t>(20, 38), 0);
  EXPECT_EQ(mask.at<uint8_t>(20, 39), 0);
  EXPECT_EQ(mask.at<uint8_t>(20, 21), 255);
  EXPECT_EQ(mask.at<uint8_t>(20, 20), 0);
  EXPECT_EQ(mask.at<uint8_t>(28, 23), 0);
  EXPECT_EQ(depth.at<uint16_t>(20, 32), 0);
  EXPECT_TRUE(TabletopMask(viridis, {}, down, lens, poses).empty());
}

TEST(Tabletop, IncludesObjectsAboveSilhouetteAndRejectsWallAndHangingDisplay)
{
  const Lens lens{{1000., 0., 500., 0., 1000., 320., 0., 0., 1.}};
  // Look along negative T0 Y from 2 m away at tabletop height
  const cv::Affine3d side(cv::Matx33d(-1, 0, 0, 0, 0, -1, 0, -1, 0), cv::Vec3d(0, 0, 2.18));
  const std::array poses{cv::Affine3d(cv::Matx33d::eye(), cv::Vec3d(0, .18, 0))};
  cv::Mat mm = cv::Mat::zeros(400, 1000, CV_16U);
  mm.col(500).rowRange(10, 310).setTo(2000);
  mm.at<uint16_t>(40, 350) = 2000;
  mm.at<uint16_t>(300, 50) = 2000;
  mm.at<uint16_t>(300, 200) = 2080;
  mm.at<uint16_t>(300, 300) = 1500;
  mm.at<uint16_t>(320, 400) = 2000;
  mm.at<uint16_t>(350, 500) = 2000;
  cv::Mat viridis(mm.size(), CV_8UC3, KinectColor(2000));
  const auto mask = TabletopMask(viridis, mm, side, lens, poses);
  EXPECT_EQ(mask.at<uint8_t>(10, 500), 255);
  EXPECT_EQ(mask.at<uint8_t>(309, 500), 255);
  EXPECT_EQ(mask.at<uint8_t>(40, 350), 0);
  EXPECT_EQ(mask.at<uint8_t>(300, 50), 0);
  EXPECT_EQ(mask.at<uint8_t>(300, 200), 0);
  EXPECT_EQ(mask.at<uint8_t>(300, 300), 0);
  EXPECT_EQ(mask.at<uint8_t>(320, 400), 0);
  EXPECT_EQ(mask.at<uint8_t>(350, 500), 0);
}

TEST(TrainOverlay, UsesOriginalColorIncludingBlackOnlyAboveMappedDesks)
{
  using namespace OASIS::LOCALIZATION;
  Scene scene(SurveyPath());
  Overlay hallway(Overlay::View::Hallway);
  auto reply = StaticScene(scene);
  const auto desks = ReadDesks(DeskLandmarks(DESK_SURVEY));
  ASSERT_TRUE(desks);
  const cv::Affine3d down(cv::Matx33d(1, 0, 0, 0, -1, 0, 0, 0, -1), cv::Vec3d(-.128, .38, 1.));
  reply.hallway = Distribution(down.inv(), cv::Matx33d::zeros(), 0);
  reply.hallway_valid = true;
  const cv::Point p = Lens{scene.hallwayK}.Project(down * cv::Vec3d(.128, .38, 0.));
  const cv::Point right(1, 0);
  cv::Mat mm = cv::Mat::zeros(1080, 1920, CV_16U);
  mm.at<uint16_t>(p) = 810;
  cv::Mat color(mm.size(), CV_8UC3, cv::Vec3b(23, 61, 148));
  color.at<cv::Vec3b>(p + right) = {};
  cv::Mat image = cv::Mat::zeros(mm.size(), CV_8UC3);
  image.at<cv::Vec3b>(p) = KinectColor(810);
  auto noColor = image.clone();
  hallway.Draw(noColor, &reply, nullptr, 10., {}, mm, *desks);
  EXPECT_EQ(noColor.at<cv::Vec3b>(p), KinectColor(810));
  EXPECT_EQ(noColor.at<cv::Vec3b>(p + right), KinectColor(1000));
  hallway.Draw(image, &reply, nullptr, 11., {}, mm, *desks, color);
  EXPECT_EQ(image.at<cv::Vec3b>(p), color.at<cv::Vec3b>(p));
  EXPECT_EQ(image.at<cv::Vec3b>(p + right), cv::Vec3b());
  EXPECT_EQ(image.at<cv::Vec3b>(p - right), color.at<cv::Vec3b>(p - right));
  EXPECT_EQ(image.at<cv::Vec3b>(p + right * 20), KinectColor(1000));
}

TEST(Tabletop, RebuildsFootprintAndSupportForEveryDepthExposure)
{
  Lens lens{{100., 0., 7., 0., 100., 6., 0., 0., 1.}};
  cv::Affine3d down(cv::Matx33d(1, 0, 0, 0, -1, 0, 0, 0, -1), cv::Vec3d(0, .18, 1));
  std::array desks{cv::Affine3d(cv::Matx33d::eye(), cv::Vec3d(0, .18, 0))};
  cv::Mat depth = cv::Mat::zeros(17, 29, CV_16U);
  cv::Mat color(depth.size(), CV_8UC3, KinectColor(980));
  cv::Mat object;
  auto draw = [&] { return TabletopMask(color, depth, down, lens, desks, &object); };
  depth.at<uint16_t>(6, 7) = 980;
  EXPECT_EQ(draw().at<uint8_t>(6, 17), 255);
  EXPECT_EQ(object.at<uint16_t>(6, 18), 0);
  // Raising the tabletop by 1 cm leaves only 1 cm of clearance
  desks[0].matrix(2, 3) = .01;
  EXPECT_EQ(cv::countNonZero(draw()), 0);
  EXPECT_EQ(cv::countNonZero(object), 0);
  desks[0].matrix(2, 3) = 0.;
  down.matrix(0, 3) = 1.;
  EXPECT_EQ(cv::countNonZero(draw()), 0);
  down.matrix(0, 3) = 0.;
  lens.k(0, 2) += 100.;
  EXPECT_EQ(cv::countNonZero(draw()), 0);
  lens.k(0, 2) -= 100.;
  EXPECT_EQ(draw().at<uint8_t>(6, 7), 255);
  depth.setTo(0);
  EXPECT_EQ(cv::countNonZero(draw()), 0);
  EXPECT_EQ(cv::countNonZero(object), 0);
  // The final cell is partial and the backing storage is padded
  depth = depth(cv::Rect(0, 0, 13, 7));
  color = color(cv::Rect(0, 0, 13, 7));
  depth.at<uint16_t>(6, 12) = 980;
  EXPECT_EQ(draw().at<uint8_t>(6, 12), 255);
  EXPECT_EQ(object.size(), depth.size());
  color.setTo(0);
  EXPECT_EQ(cv::countNonZero(draw()), 0);
  depth.release();
  EXPECT_TRUE(draw().empty());
  EXPECT_TRUE(object.empty());
}

TEST(Tabletop, LevelDeskClassifiesEveryChannelAtPaddedCellEdges)
{
  // A downward camera at 1 m sees all of this patch inside the same top
  const Lens lens{{1000., 0., 12., 0., 1000., 5., 0., 0., 1.}};
  const cv::Affine3d down(cv::Matx33d(1, 0, 0, 0, -1, 0, 0, 0, -1), cv::Vec3d(0, .38, 1));
  const std::array desks{cv::Affine3d(cv::Vec3d(0, 0, .15), cv::Vec3d(0, .38, 0))};
  const cv::Rect patch(3, 1, 27, 11);
  cv::Mat depths(13, 37, CV_16U, cv::Scalar(1000));
  cv::Mat colors(13, 37, CV_8UC3, cv::Scalar::all(1));
  auto mm = depths(patch);
  auto bgr = colors(patch);
  for (int x = 0; x < patch.width; ++x)
  {
    for (int c = 0; c < 3; ++c)
    {
      const int y = 2 * c;
      mm.at<uint16_t>(y, x) = 980;
      bgr.at<cv::Vec3b>(y, x) = {};
      bgr.at<cv::Vec3b>(y, x)[c] = 255;
    }
    // A missing return and a black pixel each adjoin background
    mm.at<uint16_t>(7, x) = 0;
    mm.at<uint16_t>(9, x) = 820;
    bgr.at<cv::Vec3b>(9, x) = {};
  }
  cv::Mat object;
  const auto mask = TabletopMask(bgr, mm, down, lens, desks, &object);
  for (int y = 0; y < patch.height; ++y)
    for (int x = 0; x < patch.width; ++x)
    {
      const bool visible = y == 0 || y == 2 || y == 4;
      EXPECT_EQ(mask.at<uint8_t>(y, x), visible ? 255 : 0);
      EXPECT_EQ(object.at<uint16_t>(y, x), visible ? 980 : 0);
    }
}
