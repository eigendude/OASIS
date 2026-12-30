/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "localization/camera.hpp"
#include "localization/exposure.hpp"
#include "localization/joint.hpp"
#include "localization/region.hpp"
#include "localization/tilt.hpp"
#include "ros/registration_trace.hpp"
#include "ros/station_grid.hpp"
#include "train/messages.hpp"
#include "train/registration.hpp"

#include <algorithm>
#include <array>

#include <gtest/gtest.h>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

using namespace OASIS::LOCALIZATION;

TEST(WorldCamera, RejectsAllCopiesBeforeQualityAndRetainsTheOtherKeys)
{
  using namespace OASIS::TRAIN;
  Scene scene(SurveyPath());
  apriltag_msgs::msg::AprilTagDetectionArray batch;
  for (int id : {5, 8, 9, 5, 7})
  {
    auto& d = batch.detections.emplace_back();
    d.family = "36h11";
    d.id = id;
  }
  batch.detections[3].family = "tag36h11";
  batch.detections[3].hamming = 3;
  for (int pass = 0; pass < 2; ++pass)
  {
    RegistrationTrace trace(batch, 1, 0, 0);
    auto c = trace.Select(scene);
    EXPECT_TRUE(trace.duplicate);
    EXPECT_FALSE(c[5]);
    EXPECT_TRUE(c[8] && c[9]);
    EXPECT_FALSE(c[7]);
    std::reverse(batch.detections.begin(), batch.detections.end());
  }
}

TEST(WorldCamera, AUniqueRoomIdentityOnTheActiveScreenIsExcluded)
{
  using namespace OASIS::TRAIN;
  Scene scene(SurveyPath());
  apriltag_msgs::msg::AprilTagDetectionArray batch;
  const auto ink = TvTagCorners(cv::Affine3d::Identity());
  for (int id : {5, 7, 8, 9})
  {
    auto& d = batch.detections.emplace_back();
    d.family = "tag36h11";
    d.id = id;
    for (int j = 0; j < 4; ++j)
    {
      d.corners[j].x = 900 + 500 * ink[j][0] + (id >= 8 ? -700 : 0);
      d.corners[j].y = 520 - 500 * ink[j][1] - (id == 5 ? 220 : 0);
    }
  }
  RegistrationTrace trace(batch, 1, 0, 0);
  auto selected = trace.Select(scene);
  EXPECT_TRUE(trace.screen);
  EXPECT_FALSE(selected[5] || selected[7]);
  EXPECT_TRUE(selected[8] && selected[9]);
}

TEST(WorldCamera, SharedYawMovesDistantPoints)
{
  Cov origin = Cov::zeros();
  origin(5, 5) = .01;
  origin(1, 1) = .002;
  auto cov = Transport(origin, {2, 0, 0});
  EXPECT_NEAR(cov(1, 1), .042, 1e-10);
  EXPECT_NEAR(cov(1, 5), .02, 1e-10);
}

TEST(WorldCamera, TagFitUsesInformationAndPropagatesMapError)
{
  const cv::Matx33d k(900, 0, 960, 0, 900, 540, 0, 0, 1);
  std::vector<Print> prints;
  for (int i = 0; i < 4; ++i)
  {
    Print p;
    cv::Vec3d center(i % 2 ? .5 : -.5, i / 2 ? .3 : -.3, 2. + .1 * i);
    p.landmark.pose = cv::Affine3d(cv::Matx33d::eye(), center);
    for (const auto& d :
         std::vector<cv::Vec3d>{{-.08, .08, 0}, {.08, .08, 0}, {.08, -.08, 0}, {-.08, -.08, 0}})
    {
      p.xyz.emplace_back(center + d);
      const auto uv = k * (center + d);
      p.uv.emplace_back(uv[0] / uv[2], uv[1] / uv[2]);
    }
    prints.push_back(p);
  }
  // The near-frontal print alone does not resolve the camera centre.
  EXPECT_FALSE(Tags({prints.front()}, k, 3));
  auto a = Tags(prints, k, 3);
  ASSERT_TRUE(a);
  EXPECT_LT(cv::norm(a->pose.translation()), 1e-6);
  EXPECT_GT(a->covariance(0, 0), 0);
  // A shared displacement must move the entire camera solution equally,
  // even as the number of prints changes. Rotation also has a lever arm.
  for (size_t count : {3, 4})
  {
    std::vector<Print> wall(prints.begin(), prints.begin() + count);
    const Vector shift(.015, -.006, 0, 0, 0, 0);
    for (auto& p : wall)
    {
      auto x = p.landmark.pose.translation();
      Vector yaw(-.01 * x[1], .01 * x[0], 0, 0, 0, .01);
      p.landmark.shared = {shift, yaw};
      p.landmark.covariance = shift * shift.t() + yaw * yaw.t();
    }
    const auto common = Tags(wall, k, 3);
    ASSERT_TRUE(common);
    ASSERT_EQ(common->shared.size(), 6u); // Two survey modes and four lens modes
    EXPECT_LT(cv::norm(common->shared[0] - shift), 1e-8);
    EXPECT_LT(cv::norm(common->shared[1] - Vector(0, 0, 0, 0, 0, .01)), 1e-8);
    if (count == 4)
      EXPECT_NEAR(common->covariance(0, 1) - a->covariance(0, 1), -.015 * .006, 1e-10);
    wall[0].landmark.shared.pop_back();
    EXPECT_FALSE(Tags(wall, k, 3));
    wall[0].landmark.shared.push_back(shift);
    EXPECT_FALSE(Tags(wall, k, 3));
  }
  prints[0].landmark.covariance = Cov::eye() * .002;
  auto b = Tags(prints, k, 3);
  ASSERT_TRUE(b);
  EXPECT_GT(b->covariance(0, 0), a->covariance(0, 0));
  for (auto& p : prints[1].uv)
    p.x += 80;
  auto c = Tags(prints, k, 3);
  ASSERT_TRUE(c);
  EXPECT_LT(cv::norm(c->pose.translation()), 1e-5);
  // Two equally good pairs from different camera positions must fail.
  for (auto& p : prints[1].uv)
    p.x -= 80;
  for (size_t i : {2, 3})
    for (auto& p : prints[i].uv)
      p.x += 80;
  EXPECT_FALSE(DeskTags(prints, k, 3));
}

TEST(WorldCamera, FalconNeedsTwoPrintsAndMayConfirmAnExistingMount)
{
  const cv::Matx33d k(690., 0, 960., 0, 689., 550., 0, 0, 1);
  const cv::Affine3d view(cv::Vec3d(.18, .35, .07), cv::Vec3d(.1, -.05, 1.1));
  auto print = [&](double x)
  {
    Print p;
    p.landmark.pose = cv::Affine3d(cv::Matx33d::eye(), cv::Vec3d(x, 0, 0));
    p.landmark.covariance = Cov::eye() * 1e-6;
    p.xyz = {{x - .075, .075, 0}, {x + .075, .075, 0}, {x + .075, -.075, 0}, {x - .075, -.075, 0}};
    cv::projectPoints(p.xyz, view.rvec(), view.translation(), k, cv::noArray(), p.uv);
    return p;
  };
  const auto left = print(-.35), right = print(.35);
  FalconMount mount;
  EXPECT_FALSE(mount.Observe({}, k, 5., {}));
  const auto single = mount.Observe({left}, k, 5., {});
  EXPECT_FALSE(single);
  EXPECT_FALSE(mount.Observe({left, left}, k, 5., {}));
  const auto anchor = mount.Observe({left, right}, k, 5., {});
  ASSERT_TRUE(anchor);
  EXPECT_LT(cv::norm(anchor->pose.matrix - view.inv().matrix), 1e-6);

  auto noisy = left;
  noisy.uv[1].x += .6;
  for (int i = 0; i < 3; ++i)
  {
    const auto estimate = mount.Observe({noisy}, k, 5., {});
    ASSERT_TRUE(estimate);
    EXPECT_EQ(estimate->pose.matrix, anchor->pose.matrix);
    EXPECT_GT(cv::trace(estimate->covariance), cv::trace(anchor->covariance));
  }
  EXPECT_FALSE(mount.Observe({}, k, 5., {}));
  auto incomplete = left;
  incomplete.uv.pop_back();
  EXPECT_FALSE(mount.Observe({incomplete}, k, 5., {}));
  auto flipped = left;
  std::swap(flipped.uv[0], flipped.uv[1]);
  EXPECT_FALSE(mount.Observe({flipped}, k, 5., {}));
  auto corrupt = right;
  corrupt.uv[0].x += 60.;
  EXPECT_FALSE(mount.Observe({corrupt}, k, 5., {}));
  EXPECT_FALSE(mount.Observe({left, corrupt}, k, 5., {}));

  // A changed grid must invalidate the reference even when it still
  // projects within the 5 px gate
  auto changed = k;
  changed(0, 2) += 1.;
  const auto updated = mount.Observe({left}, changed, 5., {});
  EXPECT_FALSE(updated);
}

TEST(WorldCamera, FalconRejectsUnresolvedDistantPlanarBranches)
{
  const cv::Matx33d k(690., 0, 960., 0, 689., 550., 0, 0, 1);
  Print p;
  p.xyz = {{-.075, .075, 0}, {.075, .075, 0}, {.075, -.075, 0}, {-.075, -.075, 0}};
  // At 5 m the print spans about 20 px. Opposite slants project
  // almost identically despite metre-scale camera displacement.
  const cv::Affine3d view(cv::Vec3d(.1, .48, .02), cv::Vec3d(.1, -.2, 5.));
  cv::projectPoints(p.xyz, view.rvec(), view.translation(), k, cv::noArray(), p.uv);
  EXPECT_FALSE(FalconMount{}.Observe({p}, k, 5., {}));
}

TEST(WorldCamera, AllCamerasUseConditionedNearbyPrints)
{
  const cv::Matx33d k(700., 0, 960., 0, 700., 540., 0, 0, 1);
  std::vector<Print> prints;
  const cv::Affine3d view(cv::Vec3d(.4, -.1, .2), cv::Vec3d(.15, -.04, 1.7));
  for (double x : {-.1, .1})
  {
    Print p;
    p.xyz = {{x - .07, .07, 0}, {x + .07, .07, 0}, {x + .07, -.07, 0}, {x - .07, -.07, 0}};
    cv::projectPoints(p.xyz, view.rvec(), view.translation(), k, cv::noArray(), p.uv);
    prints.push_back(p);
  }
  EXPECT_TRUE(Tags(prints, k, 3.));
  const auto camera = FalconMount{}.Observe(prints, k, 5., {});
  ASSERT_TRUE(camera);
  EXPECT_LT(cv::norm(camera->pose.matrix - view.inv().matrix), 1e-6);
}

TEST(WorldCamera, DeskRechecksWholePrintsWithoutZero)
{
  // Desk exposure 1798268424019141292. Print 1 pulls one corner of 8
  // outside the initial three-pixel limit. The movable TV is excluded.
  const OASIS::TRAIN::Scene scene(OASIS::TRAIN::SurveyPath());
  const cv::Matx33d k(1367.71, 0, 959.5, 0, 1367.71, 539.5, 0, 0, 1);
  std::vector<Print> prints;
  auto add = [&](int id, std::vector<cv::Point2d> corners)
  {
    auto& p = prints.emplace_back();
    for (int i = 0; i < 4; ++i)
    {
      p.xyz.emplace_back(cv::Vec3d(scene.opticalTags.ptr<double>(4 * id + i)));
      p.uv.emplace_back(corners[i] - cv::Point2d(.5, .5));
    }
  };
  add(1, {{1719.194, 448.104}, {1798.589, 434.343}, {1788.357, 335.447}, {1718.185, 353.655}});
  add(2, {{110.477, 657.778}, {153.405, 657.873}, {155.203, 616.427}, {112.111, 615.802}});
  add(8, {{1093.988, 646.697}, {1148.813, 642.585}, {1145.033, 578.989}, {1089.671, 584.697}});
  add(9, {{828.827, 640.921}, {871.077, 648.948}, {878.343, 593.486}, {835.662, 586.708}});
  const auto expected = Tags({prints[1], prints[2], prints[3]}, k, 3);
  ASSERT_TRUE(expected);
  const auto check = [&]()
  {
    const auto pose = Tags(prints, k, 3);
    ASSERT_TRUE(pose);
    EXPECT_LT(cv::norm(pose->pose.matrix - expected->pose.matrix), 1e-5);
    EXPECT_LT(cv::norm(pose->covariance - expected->covariance), 1e-7);
  };
  check();
  // Add an inconsistent zero. The same three prints still control the fit.
  add(0, {{1529.604, 623.725}, {1611.041, 635.805}, {1612.676, 557.333}, {1531.116, 556.219}});
  check();
  // When the far print disappears, 8 and 9 are the only consistent
  // pair. A single bad corner on either must withdraw the pose.
  auto split = prints;
  split.erase(split.begin() + 1);
  const auto pair = Tags({prints[2], prints[3]}, k, 3);
  ASSERT_TRUE(pair);
  EXPECT_TRUE(Tags(split, k, 3));
  for (int i = 0; i < 2; ++i)
  {
    const auto desk = DeskTags(split, k, 3);
    ASSERT_TRUE(desk);
    EXPECT_LT(cv::norm(desk->pose.matrix - pair->pose.matrix), 1e-5);
    EXPECT_LT(cv::norm(desk->covariance - pair->covariance), 1e-7);
    std::reverse(split.begin(), split.end());
  }
  split[1].uv.front().x += 30;
  EXPECT_FALSE(DeskTags(split, k, 3));
  EXPECT_FALSE(DeskTags({prints[2]}, k, 3));
  prints.pop_back();
  prints[2].uv[1].x += 30;
  EXPECT_FALSE(Tags(prints, k, 3));
}

TEST(WorldCamera, OcclusionCannotRenewOrCollapseAnAmbiguousVisualEstimate)
{
  const cv::Matx33d k(700, 0, 960, 0, 700, 540, 0, 0, 1);
  auto tag = [&](double dx, double depth)
  {
    Print p;
    p.xyz = {{-.075, .075, 0}, {.075, .075, 0}, {.075, -.075, 0}, {-.075, -.075, 0}};
    cv::projectPoints(p.xyz, cv::Vec3d(.1, .48, .02), cv::Vec3d(dx, -.2, depth), k, cv::noArray(),
                      p.uv);
    return p;
  };
  CameraMount mount;
  auto far = tag(.1, 5);
  EXPECT_FALSE(mount.Observe({far}, k, 3, {}, 1));
  EXPECT_EQ(mount.Report().modes.front().size(), 2u);
  auto near = tag(.1, .75);
  auto pair = [&](double dx)
  {
    auto second = tag(dx, .75);
    for (auto& p : second.xyz)
      p.x += .4;
    cv::projectPoints(second.xyz, cv::Vec3d(.1, .48, .02), cv::Vec3d(dx, -.2, .75), k,
                      cv::noArray(), second.uv);
    return second;
  };
  EXPECT_FALSE(mount.Observe({near}, k, 3, {}, 900000000));
  auto first = mount.Observe({near, pair(.1)}, k, 3, {}, 1000000000);
  ASSERT_TRUE(first);
  EXPECT_FALSE(mount.Observe({}, k, 3, {}, 1050000000));
  auto shortGap = mount.Predict(1050000000, false, {});
  auto longGap = mount.Predict(1200000000, false, {});
  ASSERT_TRUE(shortGap && longGap);
  EXPECT_GT(cv::trace(longGap->covariance), cv::trace(shortGap->covariance));
  EXPECT_FALSE(mount.Predict(1200000000, true, {}));
  EXPECT_FALSE(mount.Predict(1300000000, false, {}));
  auto shifted = tag(.3, .75);
  EXPECT_FALSE(mount.Observe({shifted}, k, 3, {}, 1390000000));
  auto moved = mount.Observe({shifted, pair(.3)}, k, 3, {}, 1400000000);
  ASSERT_TRUE(moved);
  EXPECT_NEAR(cv::norm(moved->pose.translation() - first->pose.translation()), .2, 1e-5);
  auto conflict = mount.Observe({near, pair(.3)}, k, 3, {}, 1500000000);
  EXPECT_FALSE(conflict);
  EXPECT_TRUE(mount.Report().ambiguous);
  EXPECT_GT(mount.Report().separation, 0.);
  EXPECT_FALSE(mount.Observe({near}, k, 3, {}, 1600000000, false, {{0, 0, 1, -10}}));
}

TEST(WorldCamera, StationReacquiresAcrossCellsWithoutUsingTheMountAsAPrior)
{
  const OASIS::TRAIN::Scene s(OASIS::TRAIN::SurveyPath());
  const auto board = s.station * s.stationFromBoard;
  const auto moved =
      cv::Affine3d(cv::Vec3d(.01, .03, .02), cv::Vec3d(.02, .005, 0)) * s.stationFromBoard;
  std::vector<cv::Point3f> local;
  for (int y = 0; y < 6; ++y)
    for (int x = 0; x < 8; ++x)
      local.emplace_back(.025 * (x - 3.5), .025 * (2.5 - y), 0);
  std::vector<cv::Point2f> pixels;
  cv::projectPoints(local, moved.rvec(), moved.translation(), s.stationK, s.stationD, pixels);

  auto solve = [&](const Cov& cov)
  { return StationGrid(pixels, s.stationK, s.stationD, {board, cov}); };
  const auto camera = solve(Cov::zeros());
  ASSERT_TRUE(camera);
  EXPECT_LT(cv::norm((camera->camera.pose.inv() * board).matrix - moved.matrix), 1e-5);
  EXPECT_GT(camera->camera.covariance(0, 0), 0.);
  std::reverse(pixels.begin(), pixels.end());
  Cov shared = Cov::zeros();
  shared(0, 0) = .0001;
  const auto reverse = solve(shared);
  ASSERT_TRUE(reverse);
  EXPECT_LT(cv::norm(camera->camera.pose.matrix - reverse->camera.pose.matrix), 1e-8);
  EXPECT_NEAR(reverse->camera.covariance(0, 0) - camera->camera.covariance(0, 0), shared(0, 0),
              1e-9);
  pixels.front().x += 10;
  EXPECT_FALSE(solve(shared));
  pixels.front().x = NAN;
  EXPECT_FALSE(solve(shared));
  pixels.pop_back();
  EXPECT_FALSE(solve(shared));
}

TEST(WorldCamera, StationRechecksOutliersOnlyOnIndependentPixelSupport)
{
  // Head-on print at 25 pixels per cell. The reported intersection
  // jumps 2.5 px with a real image edge 1.5 px from that report.
  const cv::Matx33d k(500, 0, 320, 0, 500, 240, 0, 0, 1);
  const cv::Mat d = cv::Mat::zeros(1, 5, CV_64F);
  const Estimate board{cv::Affine3d::Identity(), Cov::eye() * .0001};
  std::vector<cv::Point2f> pixels;
  for (int y = 0; y < 6; ++y)
    for (int x = 0; x < 8; ++x)
      pixels.emplace_back(320 + 25 * (x - 3.5), 240 + 25 * (y - 2.5));
  auto solve = [&](const cv::Mat& image) { return StationGrid(pixels, k, d, board, image); };
  const auto first = solve({});
  ASSERT_TRUE(first);
  ASSERT_TRUE(first->full);
  StationMount mount;
  const auto fixed = mount.Update(*first, k, d);
  const auto measured = pixels[5];
  pixels[5].y += 2.5f;
  EXPECT_FALSE(solve({}));
  cv::Mat bgr(480, 640, CV_8UC3, cv::Scalar::all(40));
  EXPECT_FALSE(solve(bgr));
  // Bright NW and SE quadrants on the odd column
  const int x = cvFloor(measured.x) + 1, y = cvFloor(measured.y) + 2;
  bgr(cv::Rect(x - 10, y - 10, 10, 10)).setTo(cv::Scalar::all(200));
  bgr(cv::Rect(x, y, 10, 10)).setTo(cv::Scalar::all(200));
  const auto fit = solve(bgr);
  ASSERT_TRUE(fit);
  EXPECT_FALSE(fit->full);
  ASSERT_EQ(fit->support.uv.size(), 48u);
  EXPECT_NEAR(fit->support.uv[5].y, measured.y + 1., .05);
  EXPECT_FLOAT_EQ(pixels[5].y, measured.y + 2.5f);
  EXPECT_EQ(mount.Update(*fit, k, d).pose.matrix, fixed.pose.matrix);
  EXPECT_TRUE(cv::checkRange(cv::Mat(fit->camera.covariance)));
  EXPECT_GT(fit->camera.covariance(0, 0), 0.);
  // Correcting corner 5 moves corner 1 from 1.975 to 2.013 px
  // residual. It needs its own correctly phased saddle to recover.
  pixels[1].y += 2.23f;
  EXPECT_FALSE(solve(bgr));
  const int other = x - 100;
  bgr(cv::Rect(other - 10, y - 10, 10, 10)).setTo(cv::Scalar::all(200));
  bgr(cv::Rect(other, y, 10, 10)).setTo(cv::Scalar::all(200));
  const auto pair = solve(bgr);
  ASSERT_TRUE(pair);
  EXPECT_FALSE(pair->full);
  EXPECT_NEAR(pair->support.uv[1].y, measured.y + 1., .05);
  EXPECT_NEAR(pair->support.uv[5].y, measured.y + 1., .05);
  pixels[1].y = measured.y;
  std::reverse(pixels.begin(), pixels.end());
  ASSERT_TRUE(solve(bgr));
  cv::Mat reversed;
  cv::bitwise_not(bgr, reversed);
  EXPECT_FALSE(solve(reversed));
  pixels[17].x += 4.f;
  EXPECT_FALSE(solve(bgr));
  pixels[17].x -= 4.f;
  pixels[42].y += 6.f;
  EXPECT_FALSE(solve(bgr));
}

namespace
{
cv::Mat UpperRows(const OASIS::TRAIN::Scene& s, const cv::Affine3d& pose, int rows)
{
  cv::Mat image(480, 640, CV_8U, cv::Scalar(90));
  for (int y = 0; y < rows; ++y)
    for (int x = 0; x < 9; ++x)
    {
      std::vector<cv::Point3d> xyz;
      for (const auto& corner : std::vector<cv::Point>{{0, 0}, {1, 0}, {1, 1}, {0, 1}})
        xyz.emplace_back(.025 * (x + corner.x - 4.5), .025 * (3.5 - y - corner.y), 0);
      std::vector<cv::Point2d> projected;
      cv::projectPoints(xyz, pose.rvec(), pose.translation(), s.stationK, s.stationD, projected);
      std::vector<cv::Point> cell(projected.begin(), projected.end());
      cv::fillConvexPoly(image, cell, cv::Scalar((x + y) % 2 ? 200 : 20));
    }
  return image;
}
} // namespace

TEST(WorldCamera, StationCanUseUpperRowsWithoutInventingAHiddenBoard)
{
  const OASIS::TRAIN::Scene s(OASIS::TRAIN::SurveyPath());
  const auto board = s.station * s.stationFromBoard;
  const Estimate reference{board, Cov::eye() * .0001};
  cv::Mat image(480, 640, CV_8U, cv::Scalar(90));
  EXPECT_FALSE(Station(image, s.stationK, s.stationD, reference, s.stationFromBoard));
  const auto moved =
      cv::Affine3d(cv::Vec3d(.01, .03, .02), cv::Vec3d(.02, .005, 0)) * s.stationFromBoard;
  // Draw only the first four of seven rows, leaving three inner rows
  image = UpperRows(s, moved, 4);
  auto found = Station(image, s.stationK, s.stationD, reference, moved);
  ASSERT_TRUE(found);
  EXPECT_LT(cv::norm(found->camera.pose.translation() - (board * moved.inv()).translation()), .02);
}

TEST(WorldCamera, PartialStationFitsAllVisibleCornersFromHeldMount)
{
  const OASIS::TRAIN::Scene s(OASIS::TRAIN::SurveyPath());
  const Estimate board{s.StationBoard(s.board), Cov::zeros()};
  // Approximate Station poses in board coordinates (rad, m). The retained
  // rail alignment and a new four-row observation differ in pitch. In T0
  // the seed is near a half turn and direct refinement can stall.
  const cv::Affine3d seed(cv::Vec3d(-2.74353, .13396, .05564), cv::Vec3d(.02432, -.04208, .36763));
  const cv::Affine3d observed(cv::Vec3d(-2.667, .134, .031), cv::Vec3d(.0243, -.0416, .3646));
  const auto image = UpperRows(s, observed, 5);
  auto fit = Station(image, s.stationK, s.stationD, board, seed, true);
  ASSERT_TRUE(fit);
  EXPECT_FALSE(fit->full);
  ASSERT_EQ(fit->support.uv.size(), 32u);
  const auto optical = fit->camera.pose.inv();
  std::vector<cv::Point2d> pixels;
  cv::projectPoints(fit->support.xyz, optical.rvec(), optical.translation(), s.stationK, s.stationD,
                    pixels);
  for (size_t i = 0; i < pixels.size(); ++i)
    EXPECT_LE(cv::norm(pixels[i] - fit->support.uv[i]), 2.);
}

TEST(WorldCamera, PartialStationRechecksRigidSupportAfterPlaneConsensus)
{
  // 25 mm squares at 400 mm range project to 30 px. Put the true
  // intersections halfway between pixel centers for an exact raster.
  const cv::Matx33d k(480, 0, 319.5, 0, 480, 239.5, 0, 0, 1);
  const cv::Mat d = cv::Mat::zeros(1, 5, CV_64F);
  const Estimate board{cv::Affine3d::Identity(), Cov::zeros()};
  const cv::Affine3d seed(cv::Vec3d(CV_PI, 0, 0), cv::Vec3d(0, 0, .4));
  const auto solve = [&](std::array<int, 5> offsets, cv::Point last, int columns)
  {
    // Row offsets in pixels approximate a shear. A displaced last
    // intersection can still disagree with a rigid camera pose.
    cv::Mat gray(480, 640, CV_8U, cv::Scalar(90));
    for (int y = 0; y < 5; ++y)
      for (int x = 0; x < 8; ++x)
      {
        const bool end = x == 7 && y == 4;
        if (!end && x >= columns)
          continue;
        cv::Point center(215 + x * 30 + offsets[y], 165 + y * 30);
        if (end)
          center += last;
        for (int j = -9; j < 9; ++j)
          for (int i = -9; i < 9; ++i)
          {
            const bool dark = ((i < 0) == (j < 0)) == ((x + y) % 2 == 0);
            gray.at<uchar>(center + cv::Point(i, j)) = dark ? 20 : 180;
          }
      }
    return Station(gray, k, d, board, seed, true);
  };

  auto clean = solve({}, {}, 8);
  ASSERT_TRUE(clean);
  EXPECT_EQ(clean->support.uv.size(), 40u);
  auto fit = solve({-1, 0, 0, 1, 1}, {2, 0}, 8);
  ASSERT_TRUE(fit);
  EXPECT_FALSE(fit->full);
  ASSERT_EQ(fit->support.xyz.size(), 39u);
  EXPECT_EQ(fit->support.uv.size(), 39u);
  EXPECT_NEAR(fit->support.xyz.back().x, .0625, 1e-9);
  EXPECT_GT(cv::trace(cv::Mat(fit->camera.covariance))[0],
            cv::trace(cv::Mat(clean->camera.covariance))[0]);
  // Two incompatible intersections must not start iterative trimming
  EXPECT_FALSE(solve({-2, -1, 0, 1, 2}, {-1, 1}, 8));
  // A lone distant outlier cannot supply the required span
  EXPECT_FALSE(solve({}, {4, 0}, 4));
}

TEST(WorldCamera, StationAcquiresShiftedUpperGridOnlyWithTopMargin)
{
  const OASIS::TRAIN::Scene s(OASIS::TRAIN::SurveyPath());
  const Estimate board{s.station * s.stationFromBoard, Cov::zeros()};
  const cv::Affine3d moved(cv::Vec3d(-2.662, .099, .149), cv::Vec3d(.0284, -.0453, .3704));
  cv::Mat gray(480, 640, CV_8U, cv::Scalar(72));
  auto solve = [&] { return StationUpperGrid(gray, s.stationK, s.stationD, board); };
  EXPECT_FALSE(solve());
  auto paintRow = [&](int y)
  {
    for (int x = 0; x < 9; ++x)
    {
      if ((x + y) % 2)
        continue;
      std::vector<cv::Point3d> xyz;
      for (const auto& corner : std::vector<cv::Point>{{0, 0}, {1, 0}, {1, 1}, {0, 1}})
        xyz.emplace_back(.025 * (x + corner.x - 4.5), .025 * (3.5 - y - corner.y), 0);
      std::vector<cv::Point2d> projected;
      cv::projectPoints(xyz, moved.rvec(), moved.translation(), s.stationK, s.stationD, projected);
      std::vector<cv::Point> cell(projected.begin(), projected.end());
      cv::fillConvexPoly(gray, cell, cv::Scalar(8));
    }
  };
  // Five visible rows of squares with the bottom two behind the car
  for (int y = 0; y < 5; ++y)
    paintRow(y);
  EXPECT_FALSE(Station(gray, s.stationK, s.stationD, board, s.stationFromBoard));
  auto fit = solve();
  ASSERT_TRUE(fit);
  EXPECT_FALSE(fit->full);
  EXPECT_GE(fit->support.uv.size(), 12u);
  EXPECT_LT(cv::norm(fit->camera.pose.translation() - (board.pose * moved.inv()).translation()),
            .02);
  // A dark cell above the first row invalidates the absolute row index
  const cv::Rect margin(230, 27, 15, 14);
  gray(margin).setTo(8);
  EXPECT_FALSE(solve());
  gray(margin).setTo(72);

  // Expose a fifth row of intersections without uncovering the sixth.
  // The full-width search must still verify the absolute top margin.
  paintRow(5);
  auto five = StationUpperGrid(gray, s.stationK, s.stationD, board, true);
  ASSERT_TRUE(five);
  EXPECT_FALSE(five->full);
  EXPECT_GT(five->support.uv.size(), 32u);
  gray(margin).setTo(8);
  EXPECT_FALSE(StationUpperGrid(gray, s.stationK, s.stationD, board, true));
}

TEST(WorldCamera, EmptyRejectionCanOnlyRequestIndependentPixels)
{
  oasis_msgs::msg::CheckerboardDetection msg;
  msg.header.frame_id = "camera";
  msg.image_width = 640;
  msg.image_height = 480;
  msg.pattern_width = 8;
  msg.pattern_height = 6;
  EXPECT_TRUE(StationImageSearch(msg));
  EXPECT_FALSE(StationDetection(msg));
  EXPECT_TRUE(StationPixels(msg).empty());
  msg.image_width = 1280;
  EXPECT_FALSE(StationImageSearch(msg));
  msg.image_width = 640;
  msg.corners_xy.resize(96);
  EXPECT_FALSE(StationImageSearch(msg));
  msg.found = true;
  EXPECT_FALSE(StationImageSearch(msg));
  EXPECT_TRUE(StationPixels(msg).empty());
  msg.valid = true;
  EXPECT_EQ(StationPixels(msg).size(), 48u);
}

TEST(WorldCamera, HiddenOuterSquareStillSupportsPartialRegistration)
{
  const OASIS::TRAIN::Scene s(OASIS::TRAIN::SurveyPath());
  const Estimate board{s.station * s.stationFromBoard, Cov::zeros()};
  const cv::Affine3d moved(cv::Vec3d(-2.662, .099, .149), cv::Vec3d(.0284, -.0453, .3704));
  cv::Mat gray(480, 640, CV_8U, cv::Scalar(90));
  auto solve = [&] { return StationInnerGrid(gray, s.stationK, s.stationD, board); };
  EXPECT_FALSE(solve());
  for (int y = 0; y < 7; ++y)
    for (int x = 0; x < 9; ++x)
    {
      if ((x + y) % 2)
        continue;
      std::vector<cv::Point3d> xyz;
      for (const auto& c : std::vector<cv::Point>{{0, 0}, {1, 0}, {1, 1}, {0, 1}})
        xyz.emplace_back(.025 * (x + c.x - 4.5), .025 * (3.5 - y - c.y), 0);
      std::vector<cv::Point2d> uv;
      cv::projectPoints(xyz, moved.rvec(), moved.translation(), s.stationK, s.stationD, uv);
      std::vector<cv::Point> cell(uv.begin(), uv.end());
      cv::fillConvexPoly(gray, cell, cv::Scalar(8));
      if (x == 8 && y == 6)
        cv::circle(gray, (cell[0] + cell[2]) * .5, 9, cv::Scalar(125), cv::FILLED);
    }
  auto fit = solve();
  ASSERT_TRUE(fit);
  EXPECT_FALSE(fit->full);
  EXPECT_GE(fit->support.uv.size(), 12u);
  EXPECT_LT(cv::norm(fit->camera.pose.translation() - (board.pose * moved.inv()).translation()),
            .02);
  const cv::Affine3d change(cv::Vec3d(.09, -.03, .2), cv::Vec3d(3.6, -.7, .08));
  const Estimate other{change * board.pose, Cov::zeros()};
  const auto second = StationInnerGrid(gray, s.stationK, s.stationD, other);
  ASSERT_TRUE(second);
  EXPECT_EQ(second->support.uv, fit->support.uv);
  EXPECT_LT(cv::norm(second->camera.pose.matrix - (change * fit->camera.pose).matrix), 1e-6);
  cv::bitwise_not(gray, gray);
  EXPECT_FALSE(solve());
}

TEST(WorldCamera, StationMountTestsVisibleCornersAgainstTheFixedReference)
{
  const cv::Matx33d k(600, 0, 320, 0, 600, 240, 0, 0, 1);
  // At 0.6 m the scale is one pixel per mm. Pivoting around the top
  // rows can move the camera by centimetres with little image motion.
  auto observe = [&](double mm, double tilt, bool full)
  {
    const cv::Affine3d optical(cv::Vec3d(CV_PI + tilt, 0, 0), cv::Vec3d(mm / 1000., 0, .6));
    StationFit fit{{optical.inv(), Cov::eye() * .0001}, {}, full};
    for (int y = 0; y < (full ? 6 : 3); ++y)
      for (int x = 0; x < 8; ++x)
        fit.support.xyz.emplace_back(.025 * (x - 3.5), .025 * (2.5 - y), 0);
    cv::projectPoints(fit.support.xyz, optical.rvec(), optical.translation(), k, cv::Mat(),
                      fit.support.uv);
    return fit;
  };

  StationMount mount;
  const auto start = observe(0, 0, true);
  const auto locked = mount.Update(start, k, {});
  auto noisy = observe(.25, .025, false);
  noisy.support.uv.front().x += 1.5;
  ASSERT_GT(cv::norm(noisy.camera.pose.translation() - locked.pose.translation()), .01);
  const auto held = mount.Update(noisy, k, {});
  EXPECT_EQ(held.pose.matrix, locked.pose.matrix);
  EXPECT_GT(held.covariance(1, 1), locked.covariance(1, 1));
  EXPECT_EQ(mount.Update(noisy, k, {}).covariance, held.covariance);
  EXPECT_EQ(mount.Update(start, k, {}).covariance, locked.covariance);

  // Small steps add up against the original reference
  EXPECT_EQ(mount.Update(observe(1.5, 0, false), k, {}).pose.matrix, locked.pose.matrix);
  const auto moved = observe(3, 0, false);
  EXPECT_EQ(mount.Update(moved, k, {}).pose.matrix, moved.camera.pose.matrix);
  const auto complete = observe(3.2, 0, true);
  EXPECT_EQ(mount.Update(complete, k, {}).pose.matrix, complete.camera.pose.matrix);
  EXPECT_EQ(mount.Update(moved, k, {}).pose.matrix, complete.camera.pose.matrix);
}

TEST(WorldCamera, StationSeparatesSmallSustainedBumpsFromCornerNoise)
{
  StationMount mount;
  const cv::Matx33d k(600, 0, 320, 0, 600, 240, 0, 0, 1);
  auto read = [&](double pixels)
  {
    const cv::Affine3d optical(cv::Vec3d(CV_PI, 0, 0), cv::Vec3d(pixels * .001, 0, .6));
    StationFit fit{{optical.inv(), Cov::eye() * .0001}, {}, false};
    for (int y = 0; y < 3; ++y)
      for (int x = 0; x < 5; ++x)
        fit.support.xyz.emplace_back(.025 * (x - 2), .025 * (y - 1), 0);
    cv::projectPoints(fit.support.xyz, optical.rvec(), optical.translation(), k, cv::Mat(),
                      fit.support.uv);
    return mount.Update(fit, k, {});
  };
  const auto first = read(0);
  for (double shift : {.8, -.8, .8, 0., .65, .7})
    EXPECT_EQ(read(shift).pose.matrix, first.pose.matrix);
  const auto moved = read(.65);
  EXPECT_NE(moved.pose.matrix, first.pose.matrix);
  EXPECT_EQ(read(.75).pose.matrix, moved.pose.matrix);
}

TEST(WorldCamera, OpposingShiftsNeedDistributedAndConsecutiveEvidence)
{
  const cv::Matx33d k(600, 0, 320, 0, 600, 240, 0, 0, 1);
  for (int mode : {0, 1, 2})
  {
    StationMount mount;
    auto image = [&](double amplitude)
    {
      StationFit fit{
          {cv::Affine3d(cv::Vec3d(0, 0, .01 * amplitude), cv::Vec3d(0, 0, -.6)), Cov::eye()},
          {},
          true};
      for (int y = 0; y < 6; ++y)
        for (int x = 0; x < 8; ++x)
        {
          const double u = (x - 3.5) * 25, v = (y - 2.5) * 25;
          fit.support.xyz.emplace_back(.001 * u, .001 * v, 0);
          const cv::Point2d p(u, v);
          const auto delta = mode == 0   ? cv::Point2d(-v, u) * .01
                             : mode == 1 ? p * .01
                                         : p * (u * .00015);
          fit.support.uv.emplace_back(cv::Point2d(320, 240) + p + amplitude * delta);
        }
      return fit;
    };
    const auto start = mount.Update(image(0), k, {});
    auto noise = image(0);
    for (int j = 0; j < 8; ++j)
      noise.support.uv[j].x += 1.4;
    for (int i = 0; i < 4; ++i)
      EXPECT_EQ(mount.Update(noise, k, {}).pose.matrix, start.pose.matrix);
    for (double a : {1., -1., 1., 1.})
      EXPECT_EQ(mount.Update(image(a), k, {}).pose.matrix, start.pose.matrix);
    mount.Interrupt();
    for (int i = 0; i < 2; ++i)
      EXPECT_EQ(mount.Update(image(1), k, {}).pose.matrix, start.pose.matrix);
    EXPECT_EQ(mount.Update(image(1), k, {}).pose.matrix, image(1).camera.pose.matrix);
  }
}

TEST(WorldCamera, TwistUsesExposureTimesAndResetsAcrossDropouts)
{
  Velocity velocity;
  std::optional<Motion> motion;
  for (int i = 0; i < 8; ++i)
  {
    const double t = i * .05;
    Estimate e{cv::Affine3d(cv::Vec3d(0, 0, .4 * t), cv::Vec3d(t, -t, 2 * t)), Cov::eye() * .001};
    motion = velocity.Update(i * 50000000LL, e);
  }
  ASSERT_TRUE(motion);
  EXPECT_NEAR(motion->rate[0], 1., 1e-8);
  EXPECT_NEAR(motion->rate[1], -1., 1e-8);
  EXPECT_NEAR(motion->rate[2], 2., 1e-8);
  EXPECT_NEAR(motion->rate[5], .4, 1e-8);
  EXPECT_GT(motion->covariance(2, 2), 0.);
  EXPECT_FALSE(velocity.Update(350000000, {}));
  EXPECT_FALSE(velocity.Update(1000000000, {}));
}

TEST(CameraTilt, MatchesExposureWithoutRelabelingOrUsingFutureGravity)
{
  TiltHistory history;
  const cv::Matx33d cov = cv::Matx33d::eye() * .01;
  const cv::Vec3d force(0, -9.8, 0);
  history.Add(1'000'000'000, force, cov);
  history.Add(1'100'000'000, force, cov, {.1, .002});
  history.Add(1'100'000'000, force, cov);
  EXPECT_FALSE(history.At(999'999'999));
  const auto first = history.At(1'099'999'999);
  ASSERT_TRUE(first);
  EXPECT_EQ(first->ns, 1'000'000'000);
  EXPECT_DOUBLE_EQ(first->angle.radians, 0.);
  EXPECT_NEAR(first->angle.variance, .01 / (9.8 * 9.8), 1e-12);
  const auto last = history.At(1'300'000'000);
  ASSERT_TRUE(last);
  EXPECT_DOUBLE_EQ(last->angle.radians, .1);
  EXPECT_NEAR(last->angle.variance, first->angle.variance + .002, 1e-12);
  EXPECT_FALSE(history.At(1'300'000'001));

  int64_t t = 1'150'000'000;
  for (const auto& invalid : {cv::Vec3d{}, force * 2, -force, cv::Vec3d(NAN, 0, 1)})
  {
    history.Add(++t, force, cov);
    history.Add(++t, invalid, cov);
    EXPECT_FALSE(history.At(t));
  }
  for (const auto& invalid : {cv::Matx33d{}, -cov, cov * NAN})
  {
    history.Add(++t, force, invalid);
    EXPECT_FALSE(history.At(t));
  }
}

TEST(CameraTilt, ProjectsFullCovarianceAndPreservesSharedSurveyFloor)
{
  // Forward along +Y, local right along +X and optical down along -Z
  Estimate camera{cv::Affine3d(cv::Vec3d(-CV_PI / 2, 0, 0)), Cov::eye() * .0004};
  camera.covariance(0, 3) = camera.covariance(3, 0) = .0002;
  const auto initial = CameraTilt(camera);
  ASSERT_TRUE(initial);
  EXPECT_NEAR(initial->radians, 0, 1e-12);
  EXPECT_NEAR(initial->variance, .0004, 1e-12);
  const auto before = camera;
  EXPECT_TRUE(FuseTilt(camera, {.02, .0004}, {}, {}, 3));
  auto result = CameraTilt(camera);
  ASSERT_TRUE(result);
  EXPECT_NEAR(result->radians, .01, 1e-12);
  EXPECT_NEAR(result->variance, .0002, 1e-12);
  EXPECT_NEAR(camera.pose.translation()[0], -.005, 1e-12);
  EXPECT_NEAR(camera.covariance(0, 3), .0001, 1e-12);
  const auto origin = Cov::eye() * .001;
  camera.covariance += Transport(origin, camera.pose.translation());
  EXPECT_NEAR(CameraTilt(camera)->variance, .0012, 1e-12);
  // A high variance under the same innovation produces a smaller correction
  auto noisy = before;
  ASSERT_TRUE(FuseTilt(noisy, {.02, .01}, {}, {}, 3));
  EXPECT_LT(CameraTilt(noisy)->radians, .001);
  EXPECT_GT(CameraTilt(noisy)->variance, result->variance);
}

TEST(CameraTilt, RejectsAnIncompatibleMountAndProtectsTheMeasuredCorners)
{
  Estimate camera{cv::Affine3d(cv::Vec3d(-CV_PI / 2, 0, 0)), Cov::eye() * .0004};
  const auto initial = camera;
  const cv::Matx33d k(1000, 0, 960, 0, 1000, 540, 0, 0, 1);
  const Print center{{}, {{0, 3, 0}}, {{960, 540}}};
  EXPECT_FALSE(FuseTilt(camera, {.02, .0004}, {center}, k, 3));
  EXPECT_FALSE(FuseTilt(camera, {.3, .1}, {}, k, 3));
  EXPECT_FALSE(FuseTilt(camera, {.08, .00001}, {}, k, 3));
  EXPECT_EQ(camera.pose.matrix, initial.pose.matrix);
  EXPECT_EQ(camera.covariance, initial.covariance);
}

TEST(CameraTilt, RectifiedRotationHomographyRecoversTiltAcrossDifferentWalls)
{
  const OASIS::TRAIN::Scene s(OASIS::TRAIN::SurveyPath());
  std::vector<Print> prints;
  for (int id : {1, 5, 8, 9})
  {
    auto& print = prints.emplace_back();
    for (int j = 0; j < 4; ++j)
    {
      const auto point = cv::Vec3d(s.hallwayTags.ptr<double>(4 * id + j));
      print.xyz.emplace_back(point);
      const auto uv = s.hallwayK * (s.hallway * point);
      print.uv.emplace_back(uv[0] / uv[2], uv[1] / uv[2]);
    }
  }
  auto pose = Tags(prints, s.hallwayK, 3.);
  ASSERT_TRUE(pose);
  const auto angle = CameraTilt(*pose);
  ASSERT_TRUE(angle);
  EXPECT_NEAR(angle->radians, -std::asin(s.hallway.rotation()(2, 2)), 1e-7);
  EXPECT_GT(angle->variance, 0);
  TiltHistory history;
  history.Add(1, {-.383, -9.66, -1.56}, cv::Matx33d::eye());
  const auto reading = history.At(1);
  ASSERT_TRUE(reading);
  EXPECT_NEAR(reading->angle.radians, .16, .001);
  ASSERT_TRUE(FuseTilt(*pose, reading->angle, prints, s.hallwayK, 3.));
  EXPECT_LT(CameraTilt(*pose)->variance, angle->variance);
}

TEST(WorldCamera, PreserveHighLeveragePrintWhenEveryCornerAgrees)
{
  // Cinder exposure 1798294388295254335. The far pair alone mispredicts
  // the nearer print by more than 6 px. All three agree to subpixel error.
  using namespace OASIS::TRAIN;
  Scene scene(SurveyPath());
  Corners observations(scene.prints.size());
  observations[5] = Quad{
      {{762.6746, 498.7854}, {828.8651, 495.1035}, {829.1348, 420.8905}, {762.4889, 421.6234}}};
  observations[8] = Quad{
      {{1437.8634, 432.3909}, {1460.7206, 428.9386}, {1463.7941, 386.202}, {1441.488, 388.2113}}};
  observations[9] = Quad{
      {{1287.4229, 433.0403}, {1316.2664, 439.196}, {1324.968, 389.5149}, {1296.0072, 381.6801}}};
  CameraMount mount;
  auto fit = RegisterHallway(scene, observations, {}, nullptr, &mount, 1798294388295254335);
  ASSERT_TRUE(fit);
  ASSERT_EQ(mount.Report().peak.size(), 3u);
  for (double x : mount.Report().peak)
    EXPECT_LT(x, 1.);
  EXPECT_NEAR(fit->inv().translation()[1], 1.895, .005);
}

TEST(WorldCamera, HallwayOcclusion20261226)
{
  // Exact 2L.7 Cinder exposure offsets (ns) at 15:25:10 UTC. The detector
  // payload was not retained. Replay empty arrays between the two fixes,
  // using real 2M.1 corners from exposure 1798298770467735221 at both ends.
  using namespace OASIS::TRAIN;
  constexpr int64_t start = 1798298710466618259;
  constexpr int64_t rgb[] = {0,          66638257,   133385926,  199945172,  266925382,
                             333472419,  400453779,  467263017,  533843475,  600362767,
                             666773843,  733373165,  800162784,  867000595,  933774758,
                             1000047858, 1066747523, 1133321767, 1200430600, 1266885736};
  constexpr int64_t depth[] = {
      21511451,   43953678,   78964879,   111207857,  145255621,  178154498, 213186020,  244004962,
      288291726,  311357625,  345245581,  378210322,  412223643,  444226474, 479181033,  511377544,
      544470181,  578292021,  619715175,  644573948,  680231223,  711153881, 744607554,  778009063,
      821170264,  844776053,  879723632,  911622654,  944588681,  979119289, 1021224629, 1044220409,
      1088732768, 1111115398, 1144902474, 1178153765, 1211907696, 1244334752};
  Scene scene(SurveyPath());
  Corners visible(scene.prints.size()), empty(scene.prints.size());
  visible[5] = Quad{{{762.509704590, 498.856994629},
                     {828.753112793, 495.057006836},
                     {829.023620605, 420.842407227},
                     {762.374267578, 421.644287109}}};
  visible[8] = Quad{{{1437.738769531, 432.446228027},
                     {1460.648437500, 428.916564941},
                     {1463.698730469, 386.230041504},
                     {1441.441894531, 388.275848389}}};
  visible[9] = Quad{{{1287.313842773, 433.004638672},
                     {1316.208129883, 439.162445068},
                     {1324.884765625, 389.541961670},
                     {1295.967529297, 381.691131592}}};

  CameraMount mount;
  OASIS::LOCALIZATION::Estimate anchor;
  ASSERT_TRUE(RegisterHallway(scene, visible, {}, &anchor, &mount, start));
  ASSERT_FALSE(mount.Report().trials.empty());
  EXPECT_GT(mount.Report().trials.front().reciprocal, 0.);
  int predictions = 0;
  for (const auto offset : rgb)
  {
    if (!offset || offset == rgb[19])
      continue;
    const int64_t stamp = start + offset;
    EXPECT_FALSE(RegisterHallway(scene, empty, {}, nullptr, &mount, stamp));
    EXPECT_EQ(mount.Report().result, "no_geometry");
    EXPECT_TRUE(mount.Report().trials.empty());
    EXPECT_EQ(mount.LastFix(), start);
    if (auto predicted = mount.Predict(stamp, false, {}))
    {
      ++predictions;
      EXPECT_GT(predicted->covariance(0, 0), anchor.covariance(0, 0));
      EXPECT_EQ(cv::norm(predicted->pose.translation() - anchor.pose.translation()), 0.);
    }
  }
  EXPECT_EQ(predictions, 3);
  // Depth may only pair against the last measured exposure within 135 ms
  EXPECT_EQ(std::count_if(std::begin(depth), std::end(depth), [&](int64_t offset)
                          { return start + offset - mount.LastFix() > 135000000; }),
            34);
  EXPECT_FALSE(mount.Predict(start + rgb[19], false, {}));
  ASSERT_TRUE(RegisterHallway(scene, visible, {}, nullptr, &mount, start + rgb[19]));
  EXPECT_EQ(mount.LastFix(), start + rgb[19]);
  EXPECT_EQ(mount.Report().result, "accepted");

  // A reversed observation must leave a distinct failure and no stale fit
  std::swap((*visible[5])[0], (*visible[5])[1]);
  EXPECT_FALSE(RegisterHallway(scene, visible, {}, nullptr, &mount, start + rgb[19] + rgb[1]));
  EXPECT_EQ(mount.Report().result, "winding");
  EXPECT_EQ(mount.Report().invalid, 0);
  EXPECT_TRUE(mount.Report().corners.empty());
}

TEST(WorldCamera, HistoryHonorsLocalDeadlinesAndNegativeEvidence)
{
  ExposureEstimate e;
  e.id = "desk";
  e.movable = true;
  e.generation = 900000000;
  e.exposure = e.support = 1000000000;
  e.published = 1010000000;
  e.state = "filtered";
  e.seen = 1;
  e.landmarks = {"tag36h11/42"};
  e.camera = Estimate{cv::Affine3d::Identity(), Cov::eye() * 1e-6};
  ExposureHistory history;
  EXPECT_FALSE(history.Add("invalid", 1));
  ASSERT_TRUE(history.Add(e.Encode(), 1015000000));
  EXPECT_FALSE(history.At(e.exposure, 1014999999).camera);
  const auto expected = history.At(1135000000, 1140000000);
  ASSERT_TRUE(expected.camera);
  EXPECT_TRUE(expected.predicted);
  EXPECT_GT(expected.camera->covariance(2, 2), 1e-6);
  EXPECT_FALSE(history.At(1135000001, 1140000000).camera);
  e.exposure = e.support = 1135000000;
  e.published = 1180000000;
  e.state = "moving";
  e.moving = true;
  ASSERT_TRUE(history.Add(e.Encode(), 1190000000));
  EXPECT_TRUE(history.At(e.exposure, 1189999999).predicted);
  EXPECT_FALSE(history.At(e.exposure, 1190000000).predicted);
  EXPECT_TRUE(history.At(e.exposure, 1190000000).moving);
  EXPECT_FALSE(history.At(e.exposure + 1, 1190000000).camera);
  e.state = "ambiguous";
  e.exposure += 66000000;
  e.camera.reset();
  e.landmarks.clear();
  ASSERT_TRUE(history.Add(e.Encode(), 1290000000));
  EXPECT_EQ(history.At(e.exposure, 1290000000).state, "ambiguous");
  EXPECT_FALSE(history.At(e.exposure, 1290000000).camera);
}

TEST(WorldCamera, RegionIncludesNativeCornersAndExpandsWithMotionUncertainty)
{
  const cv::Matx33d k(1100, 0, 960, 0, 1100, 540, 0, 0, 1);
  Estimate eye{cv::Affine3d::Identity(), Cov::eye() * 1e-6};
  Print p;
  p.xyz = {{.6, .2, 1}, {.8, .2, 1}, {.8, 0, 1}, {.6, 0, 1}};
  std::vector<double> d{-.12, .03, .001, -.002, .01};
  auto box = ProjectRegion(eye, p, k, d, false);
  ASSERT_TRUE(box);
  cv::projectPoints(p.xyz, cv::Vec3d{}, cv::Vec3d{}, k, d, p.uv);
  for (auto& q : p.uv)
    EXPECT_TRUE(box->bounds.contains(cv::Point(q)));
  eye.covariance *= 4;
  auto moving = ProjectRegion(eye, p, k, d, true);
  ASSERT_TRUE(moving);
  EXPECT_GT(moving->bounds.area(), box->bounds.area());
  EXPECT_GT(moving->growth, box->growth);
  p.xyz[0].z = -.01;
  EXPECT_FALSE(ProjectRegion(eye, p, k, d, true));
}

TEST(WorldCamera, StationaryCornerHistoryReleasesForLiftAndBump)
{
  const cv::Matx33d k(900, 0, 960, 0, 900, 540, 0, 0, 1);
  const Vector shared(.01, 0, 0, 0, 0, 0);
  auto image = [&](double dz, double dx)
  {
    std::vector<Print> prints;
    for (int i = 0; i < 4; ++i)
    {
      auto& p = prints.emplace_back();
      cv::Vec3d center(i % 2 ? .5 : -.5, i / 2 ? .3 : -.3, 2. + .1 * i);
      p.landmark.pose.translation(center);
      p.landmark.shared = {shared};
      p.landmark.covariance = shared * shared.t();
      for (const auto& offset :
           std::vector<cv::Vec3d>{{-.08, .08, 0}, {.08, .08, 0}, {.08, -.08, 0}, {-.08, -.08, 0}})
        p.xyz.emplace_back(center + offset);
      cv::projectPoints(p.xyz, cv::Vec3d{}, cv::Vec3d(-dx, 0, -dz), k, cv::noArray(), p.uv);
    }
    return prints;
  };
  int64_t t = 1000000000;
  CameraMount mount;
  for (int i = 0; i < 60; ++i)
  {
    auto prints = image(0, 0);
    prints.back().uv[0].x += .4;
    if (i % 2)
      prints.erase(prints.begin());
    const auto fix = mount.Observe(prints, k, 3., {}, t, true);
    ASSERT_TRUE(fix);
    EXPECT_GE(fix->covariance(0, 0), .0001);
    if (i)
      EXPECT_EQ(mount.State(), Registration::Filtered);
    EXPECT_FALSE(mount.Observe(prints, k, 3., {}, t, true));
    EXPECT_FALSE(mount.Observe(prints, k, 3., {}, t - 1, true));
    EXPECT_EQ(mount.LastFix(), t);
    t += 66000000;
  }
  auto lift = mount.Observe(image(.06, 0), k, 3., {}, t, true);
  ASSERT_TRUE(lift);
  EXPECT_NEAR(lift->pose.translation()[2], .06, .002);
  auto bump = mount.Observe(image(.06, .09), k, 3., {}, t + 66000000, true);
  ASSERT_TRUE(bump);
  EXPECT_EQ(mount.State(), Registration::Moving);
  EXPECT_NEAR(bump->pose.translation()[0], .09, .001);
}

TEST(WorldCamera, JointMeasurementNeedsIndependentAgreementOnTheSameRawExposure)
{
  ExposureEstimate exposure;
  exposure.id = "station";
  exposure.exposure = exposure.support = 100;
  exposure.generation = 87;
  exposure.revision = 73;
  const cv::Matx33d k(450, 0, 320, 0, 450, 240, 0, 0, 1);
  const cv::Mat d = (cv::Mat_<double>(1, 5) << -.08, .03, .0001, -.0002, 0.);
  Estimate wall{cv::Affine3d(cv::Vec3d(CV_PI, 0, 0), cv::Vec3d(0, 0, .57))};
  const Vector shift(.001, .002, 0, 0, 0, 0);
  wall.shared = {shift};
  wall.covariance = shift * shift.t();
  std::vector<cv::Point3f> pts;
  for (int y = 0; y < 6; ++y)
    for (int x = 0; x < 8; ++x)
      pts.emplace_back(.025 * (x - 3.5), .025 * (y - 2.5), .57);
  std::vector<cv::Point2f> pixels;
  cv::projectPoints(pts, cv::Vec3d(), cv::Vec3d(), k, d, pixels);
  const auto grid = StationGrid(pixels, k, d, wall);
  ASSERT_TRUE(grid && grid->full);
  std::vector<TagSample> tags;
  for (size_t i = 0; i < 4; ++i)
  {
    Print p{wall, {}, {}};
    const cv::Vec3d center(i % 2 ? .18 : -.18, i / 2 ? .12 : -.12, .48 + .04 * i);
    p.landmark.pose.translation(center);
    for (auto offset :
         std::vector<cv::Vec3d>{{-.02, .02, 0}, {.02, .02, 0}, {.02, -.02, 0}, {-.02, -.02, 0}})
      p.xyz.emplace_back(center + offset);
    cv::projectPoints(p.xyz, cv::Vec3d(), cv::Vec3d(), k, d, p.uv);
    tags.push_back({i, true, p});
  }
  auto join = [&] { return JointCamera(exposure, *grid, exposure, tags, k, d); };
  const auto both = join();
  ASSERT_TRUE(both);
  EXPECT_LT(cv::norm(both->pose.translation()), 1e-5);
  ASSERT_EQ(both->shared.size(), 1u);
  EXPECT_LT(cv::norm(both->shared[0] - shift), 1e-8);
  auto other = exposure;
  ++other.generation;
  EXPECT_FALSE(JointCamera(exposure, *grid, other, tags, k, d));
  other = exposure;
  ++other.exposure;
  ++other.support;
  EXPECT_FALSE(JointCamera(exposure, *grid, other, tags, k, d));
  // The tags alone still solve after this common shift, but no longer
  // agree with the observed print.
  auto shifted = tags;
  for (auto& tag : shifted)
    for (auto& uv : tag.print.uv)
      uv.x += 4;
  EXPECT_FALSE(JointCamera(exposure, *grid, exposure, shifted, k, d));
  exposure.predicted = true;
  EXPECT_FALSE(join());
  exposure.predicted = false;
  tags.push_back({0, false, {}});
  tags.push_back({1, false, {}});
  tags[2].trusted = false;
  EXPECT_FALSE(join());
  tags[2].trusted = true;
  tags[2].print.uv[0].x += 6;
  EXPECT_FALSE(join());
}
