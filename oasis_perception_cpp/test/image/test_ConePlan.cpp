/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "slam/ConePlan.h"

#include <array>

#include <gtest/gtest.h>

TEST(ConePlan, IndependentMetricFrame)
{
  cv::Mat image = cv::Mat::zeros(540, 960, CV_8UC3);
  OASIS::SLAM::DrawConePlan(image, {});
  EXPECT_EQ(cv::norm(image), 0.);
  const std::array<OASIS::SLAM::Footprint, 2> points{{{{1, .5}, false}, {{1.4, .5}, true}}};
  OASIS::SLAM::DrawConePlan(image, points);
  // A 400 mm change in X spans 60 px at the plan scale
  EXPECT_GT(image.at<cv::Vec3b>(412, 364)[0], 200);
  EXPECT_GT(image.at<cv::Vec3b>(412, 427)[2], 150);
  EXPECT_LT(image.at<cv::Vec3b>(412, 424)[0], 100);
}
