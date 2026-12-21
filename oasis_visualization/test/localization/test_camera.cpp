/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "localization/camera.hpp"
#include "train/messages.hpp"

#include <gtest/gtest.h>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

using namespace OASIS::LOCALIZATION;

TEST(WorldCamera, SharedYawMovesDistantPoints)
{
  Cov origin = Cov::zeros();
  origin(5, 5) = .01;
  origin(1, 1) = .002;
  auto cov = Transport(origin, {2, 0, 0});
  EXPECT_NEAR(cov(1, 1), .042, 1e-10);
  EXPECT_NEAR(cov(1, 5), .02, 1e-10);
}

TEST(WorldCamera, TagFitRequiresDistinctSupportAndPropagatesMapError)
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
  EXPECT_FALSE(Tags({prints.front()}, k, 3));
  auto a = Tags(prints, k, 3);
  ASSERT_TRUE(a);
  EXPECT_LT(cv::norm(a->pose.translation()), 1e-6);
  EXPECT_GT(a->covariance(0, 0), 0);
  prints[0].landmark.covariance = Cov::eye() * .002;
  auto b = Tags(prints, k, 3);
  ASSERT_TRUE(b);
  EXPECT_GT(b->covariance(0, 0), a->covariance(0, 0));
  for (auto& p : prints[1].uv)
    p.x += 80;
  auto c = Tags(prints, k, 3);
  ASSERT_TRUE(c);
  EXPECT_LT(cv::norm(c->pose.translation()), 1e-5);
}

TEST(WorldCamera, StationCanUseUpperRowsWithoutInventingAHiddenBoard)
{
  const OASIS::TRAIN::Scene s(OASIS::TRAIN::SurveyPath());
  const auto board = s.world.inv() * s.station * s.stationFromBoard;
  const Estimate reference{board, Cov::eye() * .0001};
  cv::Mat image(480, 640, CV_8U, cv::Scalar(90));
  EXPECT_FALSE(Station(image, s.stationK, s.stationD, reference, s.stationFromBoard));
  // Draw only the first four of seven rows, leaving three inner rows
  for (int y = 0; y < 4; ++y)
    for (int x = 0; x < 9; ++x)
    {
      std::vector<cv::Point3d> xyz;
      for (const auto& corner : std::vector<cv::Point>{{0, 0}, {1, 0}, {1, 1}, {0, 1}})
        xyz.emplace_back(.025 * (x + corner.x - 4.5), .025 * (3.5 - y - corner.y), 0);
      std::vector<cv::Point2d> projected;
      cv::projectPoints(xyz, s.stationFromBoard.rvec(), s.stationFromBoard.translation(),
                        s.stationK, s.stationD, projected);
      std::vector<cv::Point> cell(projected.begin(), projected.end());
      cv::fillConvexPoly(image, cell, cv::Scalar((x + y) % 2 ? 200 : 20));
    }
  auto found = Station(image, s.stationK, s.stationD, reference, s.stationFromBoard);
  ASSERT_TRUE(found);
  EXPECT_LT(cv::norm(found->pose.translation() - (s.world.inv() * s.station).translation()), .02);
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
