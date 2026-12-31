/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "train/messages.hpp"
#include "train/rails.hpp"

#include <cstdlib>

#include <gtest/gtest.h>
#include <opencv2/imgcodecs.hpp>

namespace
{
using namespace OASIS::TRAIN;

TEST(StationReturn, SurveyAndTabletopSupports)
{
  const char* candidate = std::getenv("OASIS_TEST_RETURN_SCENE");
  const Scene scene(candidate ? candidate : SurveyPath());
  const bool changed =
      scene.trackRevision == "82df62189e373a4999d15475155ee4b2adfe829083510337bef37134750d01a1";
  if (candidate)
    ASSERT_TRUE(changed);
  if (changed)
  {
    for (int j = 0; j <= 30; ++j)
      EXPECT_NEAR(scene.Joint(j).translation()[1], .168, 1e-12);
    EXPECT_NEAR(scene.Joint(76).translation()[2], .0064, 1e-12);
    EXPECT_NEAR(scene.Contact(scene.Distance(76))[2], .01599708306, 1e-11);
    EXPECT_NEAR(scene.contactCovariance.at<double>(230, 233),
                scene.contactCovariance.at<double>(233, 230), 1e-15);
    EXPECT_GT(scene.Incoming(76).rotation()(2, 0), 0);
    EXPECT_GT(scene.Joint(76).rotation()(2, 0), 0);
    EXPECT_GT(scene.Incoming(77).rotation()(2, 0), 0);
    EXPECT_NEAR(scene.Joint(77).rotation()(2, 0), 0, 1e-12);
  }
  const Rails rails(scene);
  const Lens lens{cv::Matx33d(1000, 0, 240, 0, 1000, 120, 0, 0, 1)};
  for (int j = 72; j <= 77; ++j)
  {
    SCOPED_TRACE(j);
    // A virtual broadside camera outside the return sees the stack
    // below the joint without a foreground train or neighbouring tie.
    const auto along = cv::normalize(scene.PlanDerivative(j));
    const cv::Vec3d up(0, 0, 1);
    const auto across = up.cross(along);
    const auto eye = scene.Joint(j).translation() - across * .25 + up * .013;
    const cv::Matx33d axes(along[0], along[1], 0, 0, 0, -1, across[0], across[1], 0);
    cv::Mat image = cv::Mat::zeros(240, 480, CV_8UC3);
    rails.Draw(image, cv::Affine3d(axes, -axes * eye), lens);
    cv::Mat mask;
    // The renderer composites the support envelope at 76 percent
    cv::inRange(image, cv::Scalar(45, 99, 140), cv::Scalar(47, 101, 142), mask);
    const int visible = cv::countNonZero(mask(cv::Rect(210, 120, 60, 120)));
    EXPECT_EQ(visible > 50, j == 77 || (changed && j >= 73));
    if (const char* directory = std::getenv("OASIS_TEST_RETURN_IMAGES"))
      ASSERT_TRUE(cv::imwrite(std::string(directory) + "/J" + std::to_string(j) + ".png", image));
  }
}
} // namespace
