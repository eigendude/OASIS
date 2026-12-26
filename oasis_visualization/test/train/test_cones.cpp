/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "cones/render.hpp"

#include <gtest/gtest.h>
#include <opencv2/imgproc.hpp>

namespace OASIS::CONES
{
namespace
{
Exposure Eye(std::string id, double x = 0)
{
  // Look along T0 Y from a half metre above the table
  const cv::Matx33d axes(1, 0, 0, 0, 0, 1, 0, -1, 0);
  return {id,
          id,
          1000000000,
          cv::Affine3d(axes, {x, -1, .5}),
          Covariance::eye() * 1.e-6,
          {600, 0, 320, 0, 600, 80, 0, 0, 1}};
}

Observation See(const Exposure& camera, cv::Vec3d point)
{
  const auto p = camera.k * (camera.pose.inv() * point);
  return {camera, {p[0] / p[2], p[1] / p[2]}, HEIGHT * 600 / p[2], 7., {1, 0, 0, 4}};
}

TEST(ConeGeometry, ParallaxAndTableSupport)
{
  const cv::Vec3d point(.1, .5, .01);
  const auto a = See(Eye("left", -.45), point), b = See(Eye("right", .45), point);
  auto mono = Locate({a}), pair = Locate({a, b});
  ASSERT_TRUE(mono);
  ASSERT_TRUE(pair);
  EXPECT_NEAR(mono->position[2], 0, 1e-10);
  EXPECT_NEAR(mono->support[2], 1., 1e-10);
  EXPECT_NEAR(cv::norm(pair->position - point), 0, 1e-10);
  EXPECT_GT(pair->pixel(2, 2), 0);
  EXPECT_GT(pair->covariance(2, 2), pair->pixel(2, 2));
  EXPECT_GT(std::abs(pair->covariance(1, 2)), 0);
  auto model = pair->pixel;
  for (const auto& v : pair->views)
    model += 2. * (v.poseJacobian * v.source.covariance * v.poseJacobian.t());
  EXPECT_LT(cv::norm(model - pair->covariance), 1e-12);
  EXPECT_FALSE(Locate({a, a}));
  auto bad = a;
  bad.source.camera = "copy";
  EXPECT_FALSE(Locate({a, bad}));
  bad.source.covariance(0, 0) = -1;
  EXPECT_FALSE(Locate({bad}));
  bad = a;
  bad.base.x = NAN;
  EXPECT_FALSE(Locate({bad}));
}

TEST(ConeGeometry, RepeatedEvidenceDoesNotShrinkOrRenew)
{
  Map map;
  auto left = Eye("left", -.2), right = Eye("right", .2);
  for (int step = 0; step < 4; ++step)
  {
    for (auto* eye : {&left, &right})
    {
      eye->ns += 200000000;
      auto a = See(*eye, {0, .5, 0}), b = See(*eye, {.042, .5, 0});
      map.Update(eye->camera, eye->ns, {a, b});
      map.Update(eye->camera, eye->ns, {a, b});
    }
    if (step < 2)
      EXPECT_TRUE(map.At(left.ns).empty());
  }
  const auto fixed = map.At(left.ns);
  ASSERT_EQ(fixed.size(), 2u);
  ASSERT_EQ(fixed.front().views.size(), 2u);
  const auto independent = Locate({See(left, {0, .5, 0}), See(right, {0, .5, 0})});
  ASSERT_TRUE(independent);
  EXPECT_LT(cv::norm(fixed.front().covariance - independent->covariance), 1e-12);
  EXPECT_TRUE(map.At(left.ns + 1200000001).empty());
}

TEST(ConeGeometry, RejectSecondTrackAtSameFoot)
{
  auto camera = Eye("hallway");
  Map map;
  for (int i = 0; i < 12; ++i)
  {
    camera.ns += 200000000;
    auto v = See(camera, {0, .5, 0});
    // A partially visible foot moves by about half a cone height
    if (i % 2)
      v.base.y -= v.height * .48;
    map.Update(camera.camera, camera.ns, {v});
  }
  EXPECT_EQ(map.At(camera.ns).size(), 1u);
}

TEST(ConeGeometry, RequireContinuousBandsUpClose)
{
  auto camera = Eye("falcon");
  camera.k(0, 0) = camera.k(1, 1) = 1200;
  camera.pose.translation({0, -1, .25});
  const std::array<cv::Affine3d, 1> desks{cv::Affine3d(cv::Matx33d::eye(), {0, .5, 0})};
  cv::Mat image(480, 640, CV_8UC3, cv::Scalar(32, 32, 32));
  // 35 mm at 1.5 m projects to 28 pixels
  for (int i = 0; i < 28; ++i)
  {
    const int w = i < 9 ? 8 : 4;
    const bool band = (i >= 12 && i <= 16) || (i >= 21 && i <= 25);
    cv::line(image, {320 - w, 280 - i}, {320 + w, 280 - i},
             band ? cv::Scalar(214, 214, 222) : cv::Scalar(28, 70, 199));
  }
  ASSERT_EQ(Detect(image, camera, desks).size(), 1u);
  auto studs = image.clone();
  for (int i = 17; i <= 20; ++i)
    cv::line(studs, {316, 280 - i}, {324, 280 - i}, {38, 38, 38});
  EXPECT_TRUE(Detect(studs, camera, desks).empty());
  for (int i : {12, 13, 15, 16, 21, 22, 24, 25})
    cv::line(image, {316, 280 - i}, {324, 280 - i}, {38, 38, 38});
  EXPECT_TRUE(Detect(image, camera, desks).empty());
}

TEST(ConeGeometry, MissesAndFutureData)
{
  Map map;
  auto eye = Eye("desk");
  for (int i = 0; i < 3; ++i)
  {
    eye.ns += 100000000;
    map.Update(eye.camera, eye.ns, {See(eye, {0, .5, 0})});
  }
  EXPECT_TRUE(map.At(eye.ns - 1).empty());
  EXPECT_EQ(map.At(eye.ns).size(), 1u);
  for (int i = 0; i < 4; ++i)
  {
    eye.ns += 100000000;
    map.Update(eye.camera, eye.ns, {});
  }
  EXPECT_TRUE(map.At(eye.ns).empty());
}

TEST(ConeGeometry, BandsInCyclingLightAndProjection)
{
  const auto eye = Eye("hallway");
  const auto hit = See(eye, {0, .5, 0});
  const std::array<cv::Affine3d, 1> desks{cv::Affine3d(cv::Matx33d::eye(), {0, .5, 0})};
  cv::Mat image(480, 640, CV_8UC3, cv::Scalar(40, 40, 40));
  EXPECT_TRUE(Detect(image, eye, desks).empty());
  // A backlit panel supplies a neutral reference
  cv::rectangle(image, {0, 0, 640, 50}, {225, 225, 225}, cv::FILLED);
  const cv::Point base(hit.base);
  for (int i = 0; i <= 14; ++i)
  {
    const int w = i < 5 ? 4 : 2;
    const bool stripe = (i >= 6 && i <= 8) || (i >= 10 && i <= 12);
    cv::line(image, base + cv::Point(-w, -i), base + cv::Point(w, -i),
             stripe ? cv::Scalar(192, 195, 220) : cv::Scalar(22, 65, 195));
  }
  for (const auto gains : {cv::Scalar(1, 1, 1), cv::Scalar(.8, .25, .2), cv::Scalar(.2, .25, .8)})
  {
    cv::Mat cast;
    cv::multiply(image, gains, cast);
    const auto found = Detect(cast, eye, desks);
    ASSERT_EQ(found.size(), 1u);
    EXPECT_LT(cv::norm(found.front().base - hit.base), 3.);
  }
  // Recover the same pattern after the red cue disappears. Require
  // direct confirmations, a fresh patch and a bounded reference age.
  cv::Mat mono, dim;
  cv::cvtColor(image, mono, cv::COLOR_BGR2GRAY);
  cv::cvtColor(mono, dim, cv::COLOR_GRAY2BGR);
  dim *= .3;
  Detector detector;
  auto exposure = eye;
  ASSERT_TRUE(detector.Measure(dim, exposure, desks).empty());
  for (int i = 0; i < 3; ++i)
  {
    exposure.ns += 200000000;
    ASSERT_EQ(detector.Measure(image, exposure, desks).size(), 1u);
  }
  exposure.ns += 200000000;
  const auto tracked = detector.Measure(dim, exposure, desks);
  ASSERT_EQ(tracked.size(), 1u);
  EXPECT_EQ(tracked.front().source.ns, exposure.ns);
  EXPECT_LE(tracked.front().score, 1.);
  EXPECT_GT(tracked.front().noise(0, 0), hit.noise(0, 0));
  exposure.ns += 200000000;
  EXPECT_TRUE(
      detector.Measure(cv::Mat::zeros(image.size(), image.type()), exposure, desks).empty());
  exposure.ns += 45000000000LL;
  EXPECT_TRUE(detector.Measure(dim, exposure, desks).empty());
  const auto fix = Locate({hit});
  ASSERT_TRUE(fix);
  cv::Mat pixels = cv::Mat::zeros(image.size(), CV_8UC3);
  Draw(pixels, eye.pose.inv(), {eye.k}, std::span(&*fix, 1));
  EXPECT_GT(cv::norm(pixels(cv::Rect(316, 266, 9, 15))), 0);
  const auto before = pixels.clone();
  Draw(pixels, cv::Affine3d(cv::Matx33d::eye(), {0, 0, -1}), {eye.k}, std::span(&*fix, 1));
  EXPECT_EQ(cv::norm(pixels, before), 0);
}
} // namespace
} // namespace OASIS::CONES
