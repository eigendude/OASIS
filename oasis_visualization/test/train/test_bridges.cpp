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

#include <gtest/gtest.h>
#include <opencv2/imgproc.hpp>

using namespace OASIS::TRAIN;
using namespace OASIS::LOCALIZATION;

namespace
{
class BridgeTest : public testing::Test
{
protected:
  const Scene scene{SurveyPath()};
  const Bridges bridges{scene};
  const DeskPoses desks = *ReadDesks(DeskLandmarks(DESK_SURVEY));
};

TEST_F(BridgeTest, DesksClearTheEndRowsOnBothSidesOfEachTrack)
{
  for (size_t i = 0; i < bridges.Poses().size(); ++i)
  {
    const auto& pose = bridges.Poses()[i];
    const bool front = i % 2;
    SCOPED_TRACE(i);
    // Use the actual stringer ends and crossbeam width from the mesh
    double left = 0., right = 0., halfWidth = 0.;
    for (const auto& face : GirderModel(front, 12))
      for (cv::Vec3d p : face.corners)
      {
        if (p[2] < -.028)
          halfWidth = std::max(halfWidth, std::abs(p[1]));
        if (p[2] < 0 && std::abs(p[1]) < .033)
        {
          left = std::min(left, p[0]);
          right = std::max(right, p[0]);
        }
      }
    EXPECT_NEAR(halfWidth, .032, 1e-7);
    EXPECT_NEAR(left, -.2, 1e-7);
    EXPECT_NEAR(right, front ? .204 : .2, 1e-7);
    // Collect every junction above the span. Front seams bisect the
    // outer pairs of studs. Back seams leave half a straight at each end.
    std::vector<double> seams;
    for (int joint = 0; joint < scene.JointCount() - 1; ++joint)
    {
      const auto p = pose.inv() * scene.Contact(scene.Distance(joint));
      if (p[0] > left && p[0] < right && std::abs(p[1]) < halfWidth)
      {
        EXPECT_NEAR(p[1], 0., 1e-7);
        EXPECT_NEAR(p[2], .0096, 1e-7);
        seams.push_back(p[0]);
      }
    }
    std::sort(seams.begin(), seams.end());
    ASSERT_EQ(seams.size(), front ? 4 : 3);
    for (size_t j = 0; j < seams.size(); ++j)
      EXPECT_NEAR(seams[j], (front ? -.192 : -.128) + j * .128, 1e-7);

    for (int end : {0, 1})
    {
      // Local +X points toward the middle desk in either gap
      const size_t desk = end ? 1 : (i / 2) * 2;
      const auto toDesk = desks[desk].inv() * pose;
      for (double y : {-halfWidth, halfWidth})
      {
        const auto edge = toDesk * cv::Vec3d(end ? right : left, y, 0.);
        const double clearance = std::abs(edge[0]) - .69215;
        EXPECT_GE(clearance, .001);
        EXPECT_LE(clearance, .004);
        EXPECT_LT(std::abs(edge[1]), .3603625);
        EXPECT_NEAR(edge[2], 0., 1e-7);
      }
      for (double y : {-.048, .048})
      {
        const auto pad = toDesk * cv::Vec3d(end ? .264 : -.264, y, 0.);
        EXPECT_LT(std::abs(pad[0]), .69215);
        EXPECT_LT(std::abs(pad[1]), .3603625);
      }
    }
  }
}

TEST_F(BridgeTest, BoresStayOpenAndNearGuardsHideRails)
{
  // Look level through the first back span from between the runs
  const cv::Matx33d side(-1, 0, 0, 0, 0, -1, 0, -1, 0);
  const Lens lens{{960, 0, 960, 0, 960, 100, 0, 0, 1}};
  const auto camera = [&](double height)
  { return cv::Affine3d(side, cv::Vec3d(0, height, .32)) * bridges.Poses()[0].inv(); };
  cv::Mat image = cv::Mat::zeros(200, 1920, CV_8UC3);
  const auto bore = bridges.Draw(image, camera(-.004), lens);
  EXPECT_EQ(bore.at<uint16_t>(100, 960), 0);
  EXPECT_NEAR(bore.at<uint16_t>(100, 972), 288, 1);

  image.setTo(0);
  const auto view = camera(.0096);
  const auto guards = bridges.Draw(image, view, lens);
  Rails rails(scene);
  auto exposed = image.clone();
  rails.Draw(exposed, view, lens);
  auto clipped = image.clone();
  rails.Draw(clipped, view, lens, {}, nullptr, guards);
  for (int x : {300, 1620})
  {
    const cv::Point p(x, 100);
    EXPECT_NEAR(guards.at<uint16_t>(p), 272, 1);
    EXPECT_NE(exposed.at<cv::Vec3b>(p), image.at<cv::Vec3b>(p));
    EXPECT_EQ(clipped.at<cv::Vec3b>(p), image.at<cv::Vec3b>(p));
  }
  EXPECT_NE(clipped.at<cv::Vec3b>(100, 960), image.at<cv::Vec3b>(100, 960));
}

TEST_F(BridgeTest, ReverseOrbitDrawsAllFourSpansOutsideTheKinectSamples)
{
  HallwayOrbit orbit(scene.hallway, desks, Lens{scene.hallwayK});
  cv::Mat image = cv::Mat::zeros(1080, 1920, CV_8UC3);
  const HudDepth empty(image.size());
  constexpr double seconds = HallwayOrbit::DURATION / 2;
  orbit.Render(image, empty.mm, empty, scene.hallway, seconds, scene.hallwayBoard, {}, {}, {},
               &bridges);
  for (const auto& pose : bridges.Poses())
  {
    const auto camera = orbit.View(seconds) * pose;
    const Lens lens = orbit.LensAt(seconds);
    for (double x : {-.2, .2})
    {
      const cv::Point p = lens.Project(camera * cv::Vec3d(x, 0, 0));
      const cv::Rect patch(p.x - 12, p.y - 12, 25, 25);
      ASSERT_EQ(patch & cv::Rect({}, image.size()), patch);
      cv::Mat yellow;
      cv::inRange(image(patch), cv::Scalar(0, 110, 170), cv::Scalar(80, 255, 255), yellow);
      EXPECT_GT(cv::countNonZero(yellow), 10) << p;
    }
  }
}

TEST_F(BridgeTest, YellowGuardsFlankBothRegisteredViewsOnly)
{
  for (auto view : {Overlay::View::Hallway, Overlay::View::Falcon})
  {
    Overlay overlay(view);
    const bool hallway = view == Overlay::View::Hallway;
    const Lens lens{hallway ? scene.hallwayK : scene.falconK};
    auto reply = StaticScene(scene);
    // Aim down at a complete gap. Check two guards per end on each run.
    for (double x : {.896, 2.688})
    {
      const cv::Affine3d camera(cv::Matx33d(1, 0, 0, 0, -1, 0, 0, 0, -1),
                                cv::Vec3d(-x - .128, .410, .8692));
      (hallway ? reply.hallway : reply.falcon) =
          Distribution(camera.inv(), cv::Matx33d::zeros(), 0);
      const auto draw = [&](bool aligned, int mm)
      {
        reply.hallway_valid = reply.falcon_valid = aligned;
        cv::Mat image(1080, 1920, CV_8UC3, cv::Scalar::all(19));
        overlay.Draw(image, &reply, nullptr, 1., {}, cv::Mat(image.size(), CV_16U, cv::Scalar(mm)),
                     desks);
        return image;
      };
      const auto image = draw(true, 0);
      const auto hidden = draw(false, 0);
      const auto covered = draw(true, 500);
      for (int joint : {x < 1. ? 8 : 22, x < 1. ? 61 : 46})
      {
        const auto center = scene.Contact(scene.Distance(joint) + (joint > 40 ? .064 : 0.));
        for (int end : {-1, 1})
          for (int side : {-1, 1})
          {
            const cv::Point px =
                lens.Project(camera * (center + cv::Vec3d(end * .22, side * .04, .011)));
            ASSERT_TRUE(cv::Rect({}, image.size()).contains(px)) << px;
            const auto bgr = image.at<cv::Vec3b>(px);
            EXPECT_GT(bgr[2], bgr[0] + 70) << px;
            EXPECT_GT(bgr[1], bgr[0] + 45) << px;
            EXPECT_EQ(hidden.at<cv::Vec3b>(px), cv::Vec3b::all(19));
            if (hallway)
              EXPECT_EQ(covered.at<cv::Vec3b>(px), cv::Vec3b::all(19));
          }
      }
    }
  }
}
} // namespace
