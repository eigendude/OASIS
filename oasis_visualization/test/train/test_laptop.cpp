/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "train/overlay.hpp"

#include <cmath>
#include <cstdlib>
#include <fstream>

#include <gtest/gtest.h>
#include <opencv2/imgproc.hpp>

namespace
{
using namespace std::chrono_literals;
using namespace OASIS::TRAIN;
using V = cv::Vec3d;
using T = cv::Affine3d;
using R = cv::Matx33d;
const R level(1, 0, 0, 0, 0, -1, 0, 1, 0);
const R marker(-1, 0, 0, 0, -1, 0, 0, 0, 1);
const Lens nativeLens{R(1367.71, 0, 959.5, 0, 1367.71, 539.5, 0, 0, 1)};

Laptop Sample(double opening, V turn, V anchor)
{
  Laptop a{1s, 1s, 1s, 1, "fixture", T(T(turn).rotation() * level, V(0, 0, 0)), {}, opening};
  a.optical = a.Panel() * T(marker, anchor);
  return a;
}

TEST(Articulated, ExposureInterpolationMovesTheLensAboutTheHinge)
{
  const DeskModel model(MacBookPath());
  const auto a = Sample(1., V(.1, .2, 0), model.anchor);
  auto encoder = Laptop::FromAngle(1s, a.optical, 980ms, a.opening, model.anchor);
  ASSERT_TRUE(encoder);
  EXPECT_LT(cv::norm(encoder->base.matrix - a.base.matrix), 1e-8);
  EXPECT_FALSE(Laptop::FromAngle(1s, a.optical, 800ms, a.opening, model.anchor));
  auto b = Sample(2., V(.1, .2, 0), model.anchor);
  b.stamp = b.visual = b.lid = 1040ms;
  LaptopHistory history;
  history.Add(a);
  history.Add(b);
  EXPECT_FALSE(history.At(999ms));
  auto mid = history.At(1020ms);
  ASSERT_TRUE(mid);
  EXPECT_NEAR(mid->opening, 1.5, 1e-10);
  EXPECT_LT(cv::norm(mid->base.matrix - a.base.matrix), 1e-8);
  EXPECT_LT(cv::norm(mid->optical.translation() - mid->Panel() * model.anchor), 1e-8);
  EXPECT_EQ(mid->visual, 1s);
  EXPECT_FALSE(history.At(1108ms));
  b.generation++;
  b.stamp += 10ms;
  history.Add(b);
  EXPECT_FALSE(history.At(1049ms));
  b.opening = NAN;
  EXPECT_FALSE(b.Valid());
}

TEST(Articulated, SatelliteRequiresIndependentBaseAndKeepsItsOwnMount)
{
  const DeskModel satellite(SatellitePath());
  const auto s = Sample(1.75, V(.18, .14, 0), satellite.anchor);
  const auto inferred = Laptop::Infer(1s, s.optical, s.base, satellite.anchor);
  ASSERT_TRUE(inferred);
  EXPECT_NEAR(inferred->opening, s.opening, 1e-8);
  EXPECT_FALSE(Laptop::Infer(1s, s.optical, T(level, V(.12, 0, 0)), satellite.anchor));
  Overlay renderer(Overlay::View::Hallway);
  EXPECT_FALSE(Laptop::Infer(0ns, s.optical, s.base, satellite.anchor));
  renderer.SetSatelliteCamera(s.optical, {}, BaseReference{1s, s.base});
  auto layer = renderer.Cameras(nullptr, 1.);
  ASSERT_FALSE(layer.cameras.empty());
  EXPECT_LT(cv::norm(layer.cameras.front().partInT0.matrix - s.base.matrix), 1e-8);
  EXPECT_FALSE(layer.cameras.front().guide);
  renderer.SetSatelliteCamera(s.optical, {});
  const auto fallback = renderer.Cameras(nullptr, 1.);
  EXPECT_GT(cv::norm(fallback.cameras.front().partInT0.matrix - s.base.matrix), .05);
}

TEST(Articulated, HallwayLiveAndOrbit)
{
  Overlay renderer(Overlay::View::Hallway);
  const DeskModel model(MacBookPath());
  const DeskModel satellite(SatellitePath());
  const Lens satelliteLens{R(1164.37, 0, 639.5, 0, 1164.37, 359.5, 0, 0, 1)};
  const cv::Size size(640, 480);
  const Lens lens{R(490, 0, 320, 0, 490, 211, 0, 0, 1)};
  const auto* path = std::getenv("OASIS_LAPTOP_BGR");
  std::ofstream stream;
  if (path)
  {
    stream.open(path, std::ios::binary);
    ASSERT_TRUE(stream);
  }
  // Optional real opening replay in seconds and degrees. All other
  // dimensions of the input trajectory remain synthetic.
  std::map<double, double> recorded;
  if (const auto* tape = std::getenv("OASIS_LAPTOP_ANGLES"))
  {
    std::ifstream input(tape);
    double stamp{}, degrees{};
    while (input >> stamp >> degrees)
    {
      ASSERT_TRUE(std::isfinite(stamp) && degrees >= 0 && degrees <= 180);
      recorded.emplace(stamp, degrees * CV_PI / 180);
    }
    ASSERT_GT(recorded.size(), 1u);
  }
  const int n = path ? 576 : 16;
  for (int i = 0; i < n; ++i)
  {
    const int part = i * 4 / n;
    const double phase = (i % (n / 4)) / double(n / 4);
    const double wave = std::sin(2 * CV_PI * phase);
    double a = 1.75 + (part == 1 ? 0 : .54 * wave);
    const bool replay = part == 0 && !recorded.empty();
    if (replay)
    {
      const double t =
          recorded.begin()->first + phase * (recorded.rbegin()->first - recorded.begin()->first);
      const auto it = recorded.upper_bound(t);
      a = std::prev(it)->second;
    }
    const V rotation =
        part == 0 ? V(.12, .08, 0) : V(.12 + .27 * wave, .08 - .21 * wave, .4 * wave);
    const auto& anchor = part == 3 ? satellite.anchor : model.anchor;
    const auto s = Sample(a, rotation, anchor);
    const double azimuth = .55 + (part == 2 ? .55 * wave : 0);
    const V eye(.72 * std::sin(azimuth), -.72 * std::cos(azimuth), .37);
    const V forward = cv::normalize(V(0, -.05, .08) - eye);
    const V right = cv::normalize(forward.cross(V(0, 0, 1)));
    const V down = forward.cross(right);
    const auto view = T(R(right[0], down[0], forward[0], right[1], down[1], forward[1], right[2],
                          down[2], forward[2]),
                        eye)
                          .inv();
    cv::Mat frame(size.height, 2 * size.width, CV_8UC3, cv::Scalar(35, 26, 20));
    for (int j = 0; j < 2; ++j)
    {
      auto state = std::optional(s);
      if (replay)
        state = renderer.DeskFromAngle({1s, s.optical}, 1s, a);
      ASSERT_TRUE(state);
      if (part == 3)
      {
        renderer.SetDeskCamera({}, {});
        std::optional<BaseReference> support;
        if (j)
          support = BaseReference{1s, s.base};
        renderer.SetSatelliteCamera(s.optical, satelliteLens, support);
      }
      else
        renderer.SetDeskCamera(s.optical, nativeLens, j ? state : std::nullopt);
      auto layer = renderer.Cameras(nullptr, 1.);
      ASSERT_FALSE(layer.cameras.empty());
      const auto& camera = layer.cameras.front();
      ASSERT_TRUE(camera.guide && camera.part);
      if (j)
      {
        EXPECT_LT(cv::norm(camera.inT0.matrix - s.Panel().matrix), 1e-7);
        EXPECT_LT(cv::norm(camera.partInT0.matrix - s.base.matrix), 1e-7);
        EXPECT_LT(cv::norm(camera.inT0 * anchor - camera.optical.translation()), 1e-7);
      }
      auto tile = frame(cv::Rect(j * size.width, 0, size.width, size.height));
      if (i == 0)
      {
        auto dark = tile.clone();
        layer.DrawLive(tile, cv::Mat(size, CV_16U, cv::Scalar(100)), HudDepth(size), view, lens);
        EXPECT_EQ(cv::norm(tile, dark), 0.);
      }
      layer.DrawLive(tile, {}, HudDepth(size), view, lens);
      if (i == 0)
        EXPECT_GT(cv::norm(tile, cv::Mat(size, CV_8UC3, cv::Scalar(35, 26, 20))), 100.);
      if (path)
      {
        const cv::Scalar ink(235, 236, 232);
        cv::rectangle(tile, {0, 0, 640, 54}, cv::Scalar(30, 23, 17), cv::FILLED);
        cv::rectangle(tile, {0, 424, 640, 56}, cv::Scalar(30, 23, 17), cv::FILLED);
        cv::line(tile, {0, 54}, {640, 54}, cv::Scalar(66, 63, 55));
        cv::line(tile, {0, 424}, {640, 424}, cv::Scalar(66, 63, 55));
        cv::line(tile, {0, 0}, {0, 480}, cv::Scalar(66, 63, 55));
        cv::putText(tile, part == 3 ? "Satellite" : "Desk", {507, 36}, cv::FONT_HERSHEY_SIMPLEX,
                    .62, ink, 1, cv::LINE_AA);
        if (j)
          cv::putText(tile, cv::format("%.1f deg", a * 180 / CV_PI), {325, 36},
                      cv::FONT_HERSHEY_SIMPLEX, .56, ink, 1, cv::LINE_AA);
        cv::putText(tile,
                    !j          ? "LEVEL BASE"
                    : part == 3 ? "INFERRED HINGE"
                                : "HINGE + BASE",
                    {24, 37}, cv::FONT_HERSHEY_SIMPLEX, .66, j ? cv::Scalar(169, 231, 132) : ink, 1,
                    cv::LINE_AA);
        cv::putText(tile,
                    part == 0   ? "Lid sweep"
                    : part == 1 ? "Base rotation"
                    : part == 2 ? "Combined motion"
                                : "Independent base pose",
                    {24, 458}, cv::FONT_HERSHEY_SIMPLEX, .55, ink, 1, cv::LINE_AA);
        cv::putText(tile, replay ? "Recorded lid / simulated base" : "Simulated input", {355, 458},
                    cv::FONT_HERSHEY_SIMPLEX, .5, ink, 1, cv::LINE_AA);
      }
    }
    if (path)
      stream.write(reinterpret_cast<const char*>(frame.data), frame.total() * frame.elemSize());
  }
  if (path)
    EXPECT_TRUE(stream.good());
}
} // namespace
