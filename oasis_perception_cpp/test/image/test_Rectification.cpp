/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "image/Rectification.h"

#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>
#include <opencv2/calib3d.hpp>

using OASIS::IMAGE::Framing;
using OASIS::IMAGE::Rectification;

namespace
{
const cv::Size size(640, 360);
const cv::Matx33d K(480, 0, 306, 0, 482, 172, 0, 0, 1);
const cv::Matx33d R = cv::Matx33d::eye();

void CheckViews(const cv::Mat& D, bool fisheye)
{
  const Rectification crop(size, K, D, R, fisheye, Framing::Crop);
  const Rectification full(size, K, D, R, fisheye, Framing::Full);
  const auto& P = full.Intrinsics();
  EXPECT_LT(P(0, 0), crop.Intrinsics()(0, 0));
  EXPECT_NEAR(P(0, 0) / P(1, 1), K(0, 0) / K(1, 1), 1e-10);

  const cv::Mat white(size, CV_8UC3, cv::Scalar::all(255));
  const cv::Mat filled = crop.Apply(white);
  const cv::Mat padded = full.Apply(white);

  cv::Mat color(size, CV_8UC3);
  cv::randu(color, 0, 256);
  const auto reference = full.Apply(color);
  std::vector<unsigned char> storage(reference.total() * reference.elemSize());
  cv::Mat output(size, color.type(), storage.data());
  full.Apply(color, output);
  EXPECT_EQ(output.data, storage.data());
  EXPECT_EQ(cv::norm(output, reference, cv::NORM_INF), 0);
  EXPECT_EQ(cv::norm(white, filled, cv::NORM_INF), 0);
  EXPECT_EQ(padded.size(), size);
  EXPECT_EQ(padded.type(), white.type());
  EXPECT_GT(cv::countNonZero(padded.reshape(1) == 0), 0);
  EXPECT_EQ(padded.at<cv::Vec3b>(180, 320), cv::Vec3b::all(255));

  std::vector<cv::Point2d> source;
  for (int y = 0; y < size.height; ++y)
    for (int x = 0; x < size.width; ++x)
      if (x == 0 || y == 0 || x == size.width - 1 || y == size.height - 1)
        source.emplace_back(x, y);

  std::vector<cv::Point2d> projected;
  if (fisheye)
    cv::fisheye::undistortPoints(source, projected, K, D, R, P);
  else
    cv::undistortPoints(source, projected, K, D, R, P,
                        cv::TermCriteria(cv::TermCriteria::COUNT, 60, 0));
  for (const auto& p : projected)
  {
    ASSERT_GE(p.x, -1e-6);
    ASSERT_GE(p.y, -1e-6);
    ASSERT_LE(p.x, size.width - 1 + 1e-6);
    ASSERT_LE(p.y, size.height - 1 + 1e-6);
  }
}
} // namespace

TEST(Rectification, PreservesCurvedEdgesAndOffCenterCalibration)
{
  CheckViews(cv::Mat(cv::Vec<double, 5>(-0.19, 0.04, -0.003, 0.005, 0.0)), false);
  CheckViews(cv::Mat(cv::Vec<double, 5>(0.15, 0.01, 0.003, -0.006, 0.0)), false);
  CheckViews(cv::Mat(cv::Vec<double, 4>(0.02, -0.001, 0.0, 0.0)), true);
}

TEST(Rectification, IdentityIsPixelExactForMono)
{
  cv::Mat source(size, CV_8U);
  cv::randu(source, 0, 256);
  for (const auto framing : {Framing::Full, Framing::Crop})
  {
    const Rectification view(size, K, cv::Mat::zeros(1, 5, CV_64F), R, false, framing);
    EXPECT_EQ(cv::norm(source, view.Apply(source), cv::NORM_INF), 0);
    EXPECT_LT(cv::norm(K - view.Intrinsics()), 1e-9);
  }
}

TEST(Rectification, RejectsUncalibratedAndNonInvertibleLenses)
{
  const cv::Mat D = cv::Mat::zeros(1, 5, CV_64F);
  EXPECT_THROW(Rectification(size, cv::Matx33d::zeros(), D, R, false, Framing::Full),
               std::invalid_argument);
  const cv::Mat folded = cv::Mat(cv::Vec<double, 4>(-2, 0, 0, 0));
  EXPECT_THROW(Rectification(size, K, folded, R, true, Framing::Full), std::invalid_argument);
}
