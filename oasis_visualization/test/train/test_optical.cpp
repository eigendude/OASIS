/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "train/messages.hpp"
#include "train/native_history.hpp"
#include "train/optical.hpp"
#include "train/optical_trace.hpp"
#include "train/smoother.hpp"
#include "train/vision.hpp"

#include <algorithm>
#include <concepts>
#include <filesystem>
#include <random>

#include <gtest/gtest.h>
#include <opencv2/imgcodecs.hpp>
using namespace OASIS::TRAIN;
namespace
{
constexpr double length = 9.909238596595;
constexpr int64_t start = 1797919792711692016;
OpticalEvent Image(int ms, double s, uint8_t source = 4)
{
  OpticalEvent e;
  e.ns = start + ms * 1000000LL;
  e.source = source;
  e.peaks[0] = {s, .006, .95, .010, 1};
  e.count = 1;
  return e;
}
template<class T>
concept AcceptsDrive = requires(T t, Drive d) { t.Input(d); };
static_assert(!AcceptsDrive<OpticalHistory>);
TEST(Optical, EveryCameraAcquiresTracksAndRelocatesAlone)
{
  for (uint8_t source : {1, 2, 4, 16})
  {
    SCOPED_TRACE(int(source));
    OpticalHistory h(length, {}, {}, true, true);
    for (int t = 0; t <= 600; t += 50)
    {
      auto e = Image(t, .02, source);
      // The distant Desk stripe has a large projection allowance.
      if (source == 16)
        e.peaks[0] = {.02, .032, .90, .130, 1.};
      ASSERT_TRUE(h.Insert(e));
      ASSERT_TRUE(h.At(e.ns));
      EXPECT_EQ(h.At(e.ns)->views, source);
      EXPECT_EQ(h.At(e.ns)->observedNs, e.ns);
      EXPECT_GE(h.At(e.ns)->cov(0, 0), e.peaks[0].shared * e.peaks[0].shared);
      EXPECT_FALSE(h.Insert(e));
    }
    for (int t : {910, 960})
    {
      auto e = Image(t, .36, source);
      ASSERT_TRUE(h.Insert(e));
      ASSERT_TRUE(h.At(e.ns));
      EXPECT_NEAR(h.At(e.ns)->mean[0], t == 910 ? .02 : .36, .001);
    }
  }
}

TEST(Optical, RegistrationAndDetailDetermineWeightInEitherOrder)
{
  for (uint8_t precise : {1, 16})
  {
    OpticalHistory h(length, {}, {}, true, true);
    auto a = Image(0, .120, precise);
    a.peaks[0] = {.120, .002, .95, .002, 1.};
    auto b = Image(0, .145, 17 - precise);
    b.peaks[0] = {.145, .032, .95, .130, 1.};
    ASSERT_TRUE(h.Insert(b));
    ASSERT_TRUE(h.Insert(a));
    auto fused = h.At(start);
    ASSERT_TRUE(fused);
    EXPECT_EQ(fused->views, 17);
    EXPECT_NEAR(fused->mean[0], .120, .001);
    const double fine = .002 * .002, coarse = .032 * .032;
    const double w = 2 * fine / (2 * fine + coarse + .130 * .130);
    const double shared = (1 - w) * .002 + w * .130;
    EXPECT_NEAR(fused->mean[0], .120 + .025 * w, 1e-12);
    EXPECT_NEAR(fused->cov(0, 0), (1 - w) * (1 - w) * fine + w * w * coarse + shared * shared,
                1e-12);

    OpticalHistory equal(length);
    b.peaks[0] = {.122, .002, .95, .002, 1.};
    ASSERT_TRUE(equal.Insert(a));
    ASSERT_TRUE(equal.Insert(b));
    ASSERT_TRUE(equal.At(start));
    EXPECT_NEAR(equal.At(start)->mean[0], .121, 1e-10);
    // Independent pixel noise halves in variance. Shared alignment remains.
    EXPECT_NEAR(equal.At(start)->cov(0, 0), .000006, 1e-12);
  }
}

TEST(Optical, RegistrationDominatesSmallDetailAdvantage)
{
  OpticalHistory h(length), replay(length);
  std::vector<OpticalEvent> other;
  for (int i = 0; i < 32; ++i)
  {
    auto a = Image(67 * i, .942, 2);
    a.peaks[0] = {.942, .032, .95, .014, 1.};
    ASSERT_TRUE(h.Insert(a));
    ASSERT_TRUE(replay.Insert(a));
    if (i < 5)
      continue;
    auto b = Image(67 * i + 14, .912, 16);
    b.peaks[0] = {.912, .025, .95, .073, 1.};
    other.push_back(b);
    ASSERT_TRUE(h.Insert(b));
    const auto x = h.At(b.ns);
    ASSERT_TRUE(x);
    EXPECT_EQ(x->views, 18);
    EXPECT_GT(x->mean[0], .923);
    EXPECT_LT(x->mean[0], .942);
    EXPECT_GT(x->cov(0, 0), .014 * .014);
    EXPECT_LT(x->cov(0, 0), .045 * .045);
    EXPECT_GT(cv::determinant(x->cov), 0.);
  }
  for (auto it = other.rbegin(); it != other.rend(); ++it)
    ASSERT_TRUE(replay.Insert(*it));
  const auto a = h.At(h.Latest()), b = replay.At(h.Latest());
  ASSERT_TRUE(a && b);
  EXPECT_EQ(a->mean, b->mean);
  EXPECT_EQ(a->cov, b->cov);
}

TEST(Optical, BetterRegisteredStripeSurvivesDelayedDeliveryAndRangeOffset)
{
  // J10. Full stripe at 15 Hz, depth at 30 Hz, approximately 200 ms
  // to final registration. Include a second camera and reversed offset.
  for (uint8_t camera : {2, 16})
  {
    OpticalHistory chronological(length, {}, {}, true, true);
    OpticalHistory delayed(length, {}, {}, true, true);
    std::vector<OpticalEvent> stripes;
    for (int i = 0; i <= 90; ++i)
    {
      auto range = Image(i * 33, camera == 2 ? 1.390 : 1.320, 8);
      range.peaks[0] = {range.peaks[0].s, .031, .33, .073, 21};
      ASSERT_TRUE(chronological.Insert(range));
      ASSERT_TRUE(delayed.Insert(range));
      if (i % 2 == 0)
      {
        auto stripe = Image(i * 33 + 2, 1.356, camera);
        stripe.peaks[0] = {1.356, .032, .85, .030, 1.};
        ASSERT_TRUE(chronological.Insert(stripe));
        stripes.push_back(stripe);
      }
      if (i >= 6 && i % 2 == 0)
        ASSERT_TRUE(delayed.Insert(stripes[i / 2 - 3]));
    }
    const auto t = delayed.Latest();
    const auto x = delayed.At(t);
    ASSERT_TRUE(x);
    EXPECT_EQ(x->observedNs, stripes[stripes.size() - 4].ns);
    EXPECT_NEAR(x->mean[0], 1.356, .002);
    EXPECT_NEAR(x->mean[1], 0., .005);
    EXPECT_GE(x->cov(0, 0), .030 * .030);
    EXPECT_LT(x->cov(0, 0), .045 * .045);
    EXPECT_GT(cv::determinant(x->cov), 0.);
    EXPECT_GT(delayed.At(t + 150000000)->cov(0, 0), x->cov(0, 0));
    EXPECT_FALSE(delayed.At(t + 750000000));
    for (auto it = stripes.end() - 3; it != stripes.end(); ++it)
      ASSERT_TRUE(delayed.Insert(*it));
    ASSERT_TRUE(delayed.At(delayed.Latest()));
    ASSERT_TRUE(chronological.At(delayed.Latest()));
    EXPECT_EQ(delayed.At(delayed.Latest())->mean, chronological.At(delayed.Latest())->mean);
    EXPECT_EQ(delayed.At(delayed.Latest())->cov, chronological.At(delayed.Latest())->cov);
  }
}

TEST(Optical, DominatedRangeCannotRenewRestOrHideAChange)
{
  OpticalHistory reference(length, {}, {}, true, true);
  for (int i = 0; i < 30; ++i)
  {
    auto stripe = Image(i * 66, 1.356, 16);
    stripe.peaks[0] = {1.356, .032, .85, .030, 1.};
    ASSERT_TRUE(reference.Insert(stripe));
  }
  const auto last = reference.Latest();
  auto range = Image(29 * 66 + 50, 1.32, 8);
  range.peaks[0] = {1.32, .031, .33, .073, 21};
  for (int scenario = 0; scenario < 5; ++scenario)
  {
    OpticalHistory h = reference;
    auto e = range;
    if (scenario == 1)
      e.peaks[0].s = 1.45; // Outside the shared allowance
    if (scenario == 2)
      e.peaks[0].shared = .012; // A better registration
    if (scenario == 3)
    {
      auto miss = Image(29 * 66 + 20, 0, 16);
      miss.count = 0;
      ASSERT_TRUE(h.Insert(miss));
    }
    if (scenario == 4)
      e.ns = last + 251000000; // No recent color reference
    ASSERT_TRUE(h.Insert(e));
    const auto* r = h.Find(e.ns, 8);
    ASSERT_TRUE(r && r->state);
    if (!scenario)
    {
      EXPECT_STREQ(r->reason, "range-registration");
      EXPECT_EQ(r->selected, -1);
      EXPECT_EQ(r->state->observedNs, last);
      EXPECT_EQ(h.At(e.ns)->mean, reference.At(e.ns)->mean);
      EXPECT_EQ(h.At(e.ns)->cov, reference.At(e.ns)->cov);
    }
    else if (scenario == 4)
      EXPECT_STRNE(r->reason, "range-registration");
    else
      EXPECT_EQ(r->selected, 0);
  }
  // Start moving in the same depth view. A stale color reference
  // cannot keep the car at its former position.
  for (int i = 1; i <= 36; ++i)
  {
    range.ns = last + i * 33000000LL;
    range.peaks[0].s = 1.32 + .010 * i;
    ASSERT_TRUE(reference.Insert(range));
  }
  const auto moving = reference.At(reference.Latest());
  ASSERT_TRUE(moving);
  EXPECT_EQ(moving->views, 8);
  EXPECT_NEAR(moving->mean[0], 1.68, .025);
  EXPECT_NEAR(moving->mean[1], .010 / .033, .03);
}

TEST(Optical, IntermittentContactDoesNotSpendTheReferenceAlignmentOnReentry)
{
  // Same parked rear contact, 2 mm detail with 20 mm registration
  // versus 13 mm detail with 16 mm registration. Swap camera roles.
  for (uint8_t precise : {1, 16})
  {
    OpticalHistory h(length), replay(length);
    std::vector<OpticalEvent> coarse;
    for (int i = 0; i < 24; ++i)
    {
      auto a = Image(67 * i, .132, precise);
      a.peaks[0] = {.132, .002, .95, .020, 1.};
      ASSERT_TRUE(h.Insert(a));
      ASSERT_TRUE(replay.Insert(a));
      if (i < 6 || i % 3 == 2)
        continue;

      auto b = Image(67 * i + 40, .110, 17 - precise);
      b.peaks[0] = {.110, .013, .95, .016, 1.};
      coarse.push_back(b);
      ASSERT_TRUE(h.Insert(b));
      const auto x = h.At(b.ns);
      ASSERT_TRUE(x);
      EXPECT_EQ(x->views, 17);
      EXPECT_NEAR(x->mean[0], .132, .001);
      EXPECT_NEAR(x->mean[1], 0., .005);
      EXPECT_GT(x->cov(0, 0), .019 * .019);
      EXPECT_GT(cv::determinant(x->cov), 0.);
    }
    for (auto it = coarse.rbegin(); it != coarse.rend(); ++it)
      ASSERT_TRUE(replay.Insert(*it));
    const auto a = h.At(h.Latest()), b = replay.At(h.Latest());
    ASSERT_TRUE(a && b);
    EXPECT_EQ(a->mean, b->mean);
    EXPECT_EQ(a->cov, b->cov);
  }
}

TEST(Optical, LateStripeDoesNotDisplaceRepeatedDetailAtItsOwnExposure)
{
  // J0, exposure 1798280797253398375. Desk entered 403 ms late.
  // Its total sigma was 19.4 mm against 21.3 mm for the close side.
  // Inspect the historical scene, not just the latest output.
  for (uint8_t precise : {1, 16})
  {
    OpticalHistory h(length);
    for (int i = 0; i < 20; ++i)
    {
      auto side = Image(i * 67, .104, precise);
      side.peaks[0] = {.104, .002, .95, .02118, 1.};
      ASSERT_TRUE(h.Insert(side));
    }
    for (int i : {4, 7, 11})
    {
      auto stripe = Image(i * 67 + 35, .122, 17 - precise);
      stripe.peaks[0] = {.122, .013, .689, .014387, 8. / 12.};
      ASSERT_TRUE(h.Insert(stripe));
      const auto state = h.At(stripe.ns);
      ASSERT_TRUE(state);
      EXPECT_EQ(state->views, 17);
      EXPECT_EQ(state->observedNs, stripe.ns);
      EXPECT_GT(state->mean[0], .104);
      EXPECT_NEAR(state->mean[0], .104, .001);
      EXPECT_GT(state->cov(0, 0), .020 * .020);
    }
  }
}

TEST(Optical, SkippedExposureDoesNotResetDetailOrRenewOpticalFreshness)
{
  // At 1798282063246496250 a late stripe followed a new close fix
  // by 7 ms. Its predecessor was two frame periods earlier.
  for (bool missed : {false, true})
  {
    OpticalHistory h(length);
    for (int ms : {0, 67, 134, 201, 268, 401})
    {
      auto a = Image(ms, .104, 1);
      a.peaks[0] = {.104, .002, .95, .0211, 1.};
      ASSERT_TRUE(h.Insert(a));
    }
    auto stripe = Image(408, .114, 16);
    stripe.peaks[0] = {.114, .013, .95, .01437, 1.};
    ASSERT_TRUE(h.Insert(stripe));
    if (missed)
    {
      auto miss = Image(335, .104, 1);
      miss.count = 0;
      ASSERT_TRUE(h.Insert(miss));
    }
    const auto before = h.At(Image(395, 0).ns);
    ASSERT_TRUE(before);
    EXPECT_EQ(before->observedNs, Image(268, 0).ns);
    const auto after = h.At(stripe.ns);
    ASSERT_TRUE(after);
    EXPECT_EQ(after->views, 17);
    if (missed)
      EXPECT_GT(after->mean[0], .108);
    else
      EXPECT_NEAR(after->mean[0], .104, .001);
    auto next = Image(505, .114, 16);
    ASSERT_TRUE(h.Insert(next));
    ASSERT_TRUE(h.At(next.ns));
    EXPECT_EQ(h.At(next.ns)->views, 16);
  }
}

TEST(Optical, SubstantialRegistrationAdvantageStillCorrectsAFinerView)
{
  OpticalHistory h(length);
  for (int i = 0; i < 6; ++i)
  {
    auto side = Image(i * 67, .104, 1);
    side.peaks[0] = {.104, .002, .95, .085, 1.};
    ASSERT_TRUE(h.Insert(side));
  }
  auto stripe = Image(370, .122, 16);
  stripe.peaks[0] = {.122, .013, .95, .005, 1.};
  ASSERT_TRUE(h.Insert(stripe));
  ASSERT_TRUE(h.At(stripe.ns));
  EXPECT_NEAR(h.At(stripe.ns)->mean[0], .122, .001);
}

TEST(Optical, ReferenceExpiresAndReleasesTheMovingCar)
{
  OpticalHistory h(length);
  for (int t : {0, 67, 134, 201})
  {
    auto a = Image(t, .132, 1);
    a.peaks[0] = {.132, .002, .95, .020, 1.};
    ASSERT_TRUE(h.Insert(a));
  }
  for (int i = 1; i <= 20; ++i)
  {
    auto b = Image(201 + 67 * i, .132 + .015 * i, 16);
    b.peaks[0] = {b.peaks[0].s, .013, .95, .016, 1.};
    ASSERT_TRUE(h.Insert(b));
  }
  const auto x = h.At(h.Latest());
  ASSERT_TRUE(x);
  EXPECT_EQ(x->views, 16);
  EXPECT_NEAR(x->mean[0], .432, .003);
  EXPECT_NEAR(x->mean[1], .015 / .067, .01);
}

TEST(Optical, RegistrationOffsetIsNotSustainedMotion)
{
  for (double speed : {0., .45})
  {
    OpticalHistory h(length, {}, {}, true, true);
    for (int t = 0; t <= 6000; t += 33)
    {
      auto e = Image(t, 6.75 + speed * t * .001, 2);
      e.peaks[0] = {e.peaks[0].s, .032, .95, .150, 1.};
      if ((t / 33) % 2)
      {
        e.source = 16;
        e.peaks[0].s += .060;
        e.peaks[0].shared = .050;
      }
      ASSERT_TRUE(h.Insert(e));
      if (t > 3000)
      {
        auto x = h.At(e.ns);
        ASSERT_TRUE(x);
        EXPECT_EQ(x->views, 18);
        EXPECT_NEAR(x->mean[1], speed, .025);
        EXPECT_GE(x->cov(0, 0), .050 * .050);
        EXPECT_GT(cv::determinant(x->cov), 0.);
      }
    }
  }
}

TEST(Optical, EveryCameraRejectsOneFrameJumps)
{
  for (uint8_t source : {1, 2, 4, 16})
  {
    OpticalHistory h(length, {}, {}, true, true);
    for (int t = 0; t <= 400; t += 40)
      ASSERT_TRUE(h.Insert(Image(t, .12, source)));
    auto jump = Image(440, .28, source);
    ASSERT_TRUE(h.Insert(jump));
    EXPECT_EQ(h.Find(jump.ns, source)->selected, -1);
    EXPECT_EQ(h.At(jump.ns)->observedNs, start + 400000000);
  }
}

TEST(Optical, StationRefinesThePeakAcrossACellBoundaryWithoutMemory)
{
  // Sweep a parabolic match in 0.1 mm steps across a 2 mm grid,
  // including exact ties. Reverse playback must give the same positions.
  for (int sign : {-1, 1})
    for (int step = -19; step <= 19; ++step)
    {
      const double truePosition = .216 + sign * step * .0001;
      std::vector<Peak> candidates;
      for (int i = -2; i <= 2; ++i)
      {
        const double s = .216 + i * .002;
        const double d = (s - truePosition) / .02;
        candidates.push_back({s, .002, .9 - d * d, .019, 1.});
      }
      const std::array<int, 5> offsets{-14, -14, -14, -14, -14};
      const auto raw = candidates;
      RefineStationPeaks(candidates, offsets);
      const auto best =
          std::max_element(candidates.begin(), candidates.end(),
                           [](const auto& a, const auto& b) { return a.score < b.score; });
      EXPECT_NEAR(best->s, truePosition, 1e-12);
      EXPECT_EQ(best->score, raw[best - candidates.begin()].score);
      EXPECT_EQ(best->scale, .002);
      EXPECT_EQ(best->shared, .019);
    }
  const std::array<Peak, 3> peaks{
      {{.214, .002, .72, .01, 1.}, {.216, .002, .75, .01, 1.}, {.218, .002, .749, .01, 1.}}};
  const std::array<int, 3> offsets{};
  for (int i = 0; i < 4; ++i)
  {
    auto set = peaks;
    auto shifts = offsets;
    if (i == 0)
      shifts[1] = 2;
    if (i == 1)
      set[0].s -= .002;
    if (i == 2)
      set[2].support = .5;
    if (i == 3)
      set[0].score = set[2].score = set[1].score;
    RefineStationPeaks(set, shifts);
    EXPECT_EQ(set[1].s, peaks[1].s);
  }
}

TEST(Optical, StationRecoveryRequiresStripeAndDoorDetail)
{
  Scene scene(SurveyPath());
  const auto path = std::filesystem::path(SurveyPath()).parent_path() / "side.pgm";
  const auto side = cv::imread(path.string(), cv::IMREAD_GRAYSCALE);
  ASSERT_EQ(side.size(), cv::Size(52, 26));
  Vision vision(scene, side);

  // Look squarely at the side from 1 m away at 2 px/mm. Center the
  // sensor on body X = 79 mm and Z = 80 mm at the 16 mm side plane.
  const double s = .136;
  Lens lens;
  lens.k = {2000., 0., 320., 0., 2000., 240., 0., 0., 1.};
  lens.optical =
      cv::Affine3d(cv::Matx33d(-1, 0, 0, 0, 0, -1, 0, -1, 0), cv::Vec3d(.079, .080, 1.016)) *
      scene.Pose(s).inv();
  auto measure = [&](const cv::Mat& frame)
  {
    OpticalEvent e;
    e.ns = start;
    e.source = 1;
    vision.Measure(e, lens, frame);
    return e;
  };
  auto render = [&](double right, bool detail, int rise = 0, int shift = 0)
  {
    cv::Mat frame(480, 640, CV_8U, cv::Scalar(3));
    // Foreshorten the tilted side to five pixels per 3 mm row, as
    // seen from above. The first sample is 38 mm above the center.
    const int height = rise ? 5 : 6;
    const int top = cvRound(240 - 38 * height / 3.) - height / 2;
    for (int y = 0; y < side.rows; ++y)
      for (int x = 0; x < side.cols; ++x)
      {
        // Start at 40% brightness and fade linearly across the side
        const double gain = .4 * (1. - (1. - right) * x / (side.cols - 1));
        const double value = detail ? side.at<uchar>(y, x) : cv::mean(side.row(y))[0];
        // Offset in px at this column, relative to the panel center
        const int dy = shift + cvRound(rise * (double(x) / (side.cols - 1) - .5));
        frame(cv::Rect(161 + 6 * x, top + height * y + dy, 6, height)).setTo(gain * value);
      }
    return frame;
  };

  const auto uniform = measure(render(1., true));
  ASSERT_GT(uniform.count, 0);
  // The rasterized even-width tiles have half-pixel centres. The
  // continuous estimate must remain in the original 2 mm cell.
  EXPECT_NEAR(uniform.peaks[0].s, s, .001);
  EXPECT_DOUBLE_EQ(uniform.peaks[0].shared, .002);
  auto shaded = render(.2, true);
  const auto recovered = measure(shaded);
  ASSERT_EQ(recovered.count, 1);
  EXPECT_NEAR(recovered.peaks[0].s, s, 1e-9);
  EXPECT_DOUBLE_EQ(recovered.peaks[0].support, 1.);
  EXPECT_DOUBLE_EQ(recovered.peaks[0].shared, .004);

  // Project 3 mm to five pixels vertically for this oblique view
  lens.k(1, 1) = 5. / .003;
  // Opposite slopes with one end at the edge of the vertical search
  for (int sign : {-1, 1})
  {
    auto tilted = render(1., true, sign * 16, -12);
    const auto corrected = measure(tilted);
    ASSERT_EQ(corrected.count, 1);
    EXPECT_NEAR(corrected.peaks[0].s, s, 1e-9);
    EXPECT_DOUBLE_EQ(corrected.peaks[0].shared, .008);
    EXPECT_EQ(measure(render(1., false, sign * 16, -12)).count, 0);
    EXPECT_EQ(measure(render(1., true, sign * 16, -36)).count, 0);
    tilted(cv::Rect(161, 140, 150, 180)).setTo(3);
    EXPECT_EQ(measure(tilted).count, 0);
  }

  // Crop ten columns from the left and translate the principal
  // point by the same 220 pixels. Keep the original physical pose.
  lens.k(0, 2) -= 220;
  const auto cropped = measure(render(1., true, 16, -12).colRange(220, 640));
  ASSERT_EQ(cropped.count, 1);
  EXPECT_NEAR(cropped.peaks[0].s, s, 1e-9);
  EXPECT_DOUBLE_EQ(cropped.peaks[0].support, 42. / 52.);
  EXPECT_DOUBLE_EQ(cropped.peaks[0].shared, .008);
  lens.k(0, 2) += 220;
  lens.k(1, 1) = 2000.;

  // A stripe alone, an occluded side or a blank exposure cannot recover
  EXPECT_EQ(measure(render(.2, false)).count, 0);
  shaded(cv::Rect(161, 161, 135, 156)).setTo(3);
  EXPECT_EQ(measure(shaded).count, 0);
  shaded.setTo(0);
  EXPECT_EQ(measure(shaded).count, 0);
}

TEST(Optical, OccludedStripeKeepsItsAppearanceButCannotLocateTheAxleAlone)
{
  Scene scene(SurveyPath());
  Vision vision(scene, {});
  Lens lens;
  constexpr double s = .120;
  lens.k = {1000., 0., 320., 0., 1000., 240., 0., 0., 1.};
  lens.optical =
      cv::Affine3d(cv::Matx33d(1, 0, 0, 0, 0, -1, 0, 1, 0), cv::Vec3d(-.079, .081, 2.016)) *
      scene.Pose(s).inv();
  auto observe = [&](int open, bool slits = false)
  {
    // 80 px side seen through an opening. Vertical obstructions keep
    // yellow chroma and a narrow edge, but hide the upper wall.
    cv::Mat nv12(720, 640, CV_8U, cv::Scalar(145));
    cv::Mat uv(240, 320, CV_8UC2, nv12.ptr(480));
    uv.setTo(cv::Scalar(128, 128));
    uv(cv::Rect(140, 110, 40, 20)).setTo(cv::Scalar(72, 145));
    nv12(cv::Rect(280, 238, 80, 5)).setTo(65);
    if (open < 80)
      for (int x : {280, 320 + open / 2})
        nv12(cv::Rect(x, 220, (80 - open) / 2, 10)).setTo(65);
    if (slits)
      for (int x : {280, 350})
        nv12(cv::Rect(x, 220, 10, 10)).setTo(145);
    auto e = Image(0, s, 16);
    e.count = 0;
    vision.Measure(e, lens, nv12);
    return e;
  };

  const auto clear = observe(80);
  ASSERT_GE(clear.count, 1);
  EXPECT_GE(clear.peaks[0].support, FULL_PANEL);
  EXPECT_EQ(clear.peaks[0].shared, 0.);
  // A stripe can clear the identity threshold with both ends hidden.
  // Preserve its unknown longitudinal offset across that threshold.
  const auto bounded = observe(64);
  ASSERT_GE(bounded.count, 1);
  const auto& stripe = bounded.peaks[0];
  EXPECT_GE(stripe.support, FULL_PANEL);
  EXPECT_LT(stripe.support, 1.);
  EXPECT_NEAR(stripe.shared, .160 * (1. - stripe.support) / std::sqrt(12.), 1e-12);
  // A glimpse through either side of a post cannot widen the middle
  const auto gaps = observe(40, true);
  ASSERT_GE(gaps.count, 1);
  EXPECT_LT(gaps.peaks[0].support, FULL_PANEL);
  for (int width : {40, 52})
  {
    const auto covered = observe(width);
    ASSERT_EQ(covered.count, clear.count);
    const auto& p = covered.peaks[0];
    SCOPED_TRACE(width);
    EXPECT_EQ(p.score, clear.peaks[0].score);
    EXPECT_EQ(p.s, clear.peaks[0].s);
    // On the flat bridge the wider gap can cover exactly eight probes.
    // It still hides both ends and admits a remote competing peak.
    EXPECT_LE(p.support, FULL_PANEL);
    EXPECT_GT(p.shared, 0.);
    EXPECT_NEAR(p.shared, .160 * (1. - p.support) / std::sqrt(12.), 1e-12);
    OpticalHistory h(length, {}, {}, true, true);
    ASSERT_TRUE(h.Insert(covered));
    EXPECT_FALSE(h.At(start));
  }
}

TEST(Optical, HiddenEndsCannotSpendTheReferenceOrRenewTheirOwnAnchor)
{
  OpticalHistory h(length, {}, {}, true, true);
  auto side = Image(0, -.036, 1);
  side.peaks[0] = {-.036, .00314, .87, .03187, .406};
  ASSERT_TRUE(h.Insert(side));
  auto partial = Image(1, .024, 16);
  partial.peaks[0] = {.024, .013, .81, .037, .5};
  // Even before a second close match, alignment cannot become a
  // displacement. Neither fragment can refresh the close measurement.
  for (int i = 0; i < 30; ++i)
  {
    side.ns = start + i * 67000000LL;
    if (i)
      ASSERT_TRUE(h.Insert(side));
    for (int offset : {1, 24})
    {
      partial.ns = side.ns + offset * 1000000LL;
      ASSERT_TRUE(h.Insert(partial));
      const auto* r = h.Find(partial.ns, 16);
      ASSERT_TRUE(r);
      EXPECT_STREQ(r->reason, "partial-reference");
      EXPECT_EQ(r->selected, -1);
      EXPECT_EQ(r->anchorNs, side.ns);
      const auto x = h.At(partial.ns);
      ASSERT_TRUE(x);
      EXPECT_EQ(x->observedNs, side.ns);
      EXPECT_NEAR(x->mean[0], -.036, 1e-12);
      EXPECT_GE(x->cov(0, 0), .03187 * .03187);
      EXPECT_GT(cv::determinant(x->cov), 0.);
    }
  }
  // The same evidence can bridge a real gap with the shared scale
  partial.ns = side.ns + 135000000;
  ASSERT_TRUE(h.Insert(partial));
  const auto* bridged = h.Find(partial.ns, 16);
  ASSERT_TRUE(bridged);
  EXPECT_STREQ(bridged->reason, "partial-panel");
  EXPECT_NEAR(bridged->measurementVariance, .013 * .013 + .037 * .037, 1e-12);
  EXPECT_EQ(bridged->anchorNs, side.ns);
  partial.ns = side.ns + 501000000;
  ASSERT_TRUE(h.Insert(partial));
  ASSERT_EQ(h.Find(partial.ns, 16)->selected, -1);
  EXPECT_FALSE(h.At(side.ns + 135000000 + 750000001));
}

TEST(Optical, WarmBackgroundNeedsBothPanelEndsRoofAndStripe)
{
  Scene scene(SurveyPath());
  Vision vision(scene, {});
  Lens lens;
  const double s = .120;
  lens.k = {1000., 0., 320., 0., 1000., 240., 0., 0., 1.};
  lens.optical =
      cv::Affine3d(cv::Matx33d(1, 0, 0, 0, 0, -1, 0, 1, 0), cv::Vec3d(-.079, .081, 2.016)) *
      scene.Pose(s).inv();
  // At two metres the projected side is 80 by 40 px. Both the wall and
  // the warm backdrop clip the normalized yellow score at one.
  auto measure = [&](uint8_t source, int width, int height, bool stripe)
  {
    cv::Mat nv12(720, 640, CV_8U, cv::Scalar(145));
    cv::Mat uv(240, 320, CV_8UC2, nv12.ptr(480));
    uv.setTo(cv::Scalar(109, 138));
    uv(cv::Rect(160 - width / 4, 130 - height / 2, width / 2, height / 2))
        .setTo(cv::Scalar(72, 145));
    if (stripe)
      nv12(cv::Rect(320 - width / 2, 238, width, 5)).setTo(65);
    OpticalEvent e;
    e.ns = start;
    e.source = source;
    vision.Measure(e, lens, nv12);
    return e;
  };
  for (uint8_t source : {2, 4, 16})
  {
    auto car = measure(source, 80, 40, true);
    ASSERT_EQ(car.count, 1);
    EXPECT_NEAR(car.peaks[0].s, s, .016);
    EXPECT_GE(car.peaks[0].support, .75);
    OpticalHistory history(scene.Length(), {}, nullptr, true, true);
    ASSERT_TRUE(history.Insert(car));
    EXPECT_TRUE(history.At(start));
    EXPECT_EQ(measure(source, 80, 40, false).count, 0);
    EXPECT_EQ(measure(source, 160, 40, true).count, 0);
    EXPECT_EQ(measure(source, 80, 80, true).count, 0);
  }
}

TEST(Optical, SurveySweepUsesCurrentLensAndDepth)
{
  Scene scene(SurveyPath());
  Vision vision(scene, {});
  Lens lens;
  lens.k = scene.hallwayK;
  lens.optical = scene.hallway;
  cv::Mat depth(1080, 1920, CV_16UC1, cv::Scalar(1000));
  // Compare the cached sweep to independent single positions. Both invalid
  // depth and a moved camera must change the sampled corridor.
  auto check = [&](bool visible)
  {
    OpticalEvent event;
    event.source = 8;
    vision.Measure(event, lens, depth);
    ASSERT_TRUE(event.corridor);
    size_t i = 0;
    bool any = false;
    for (double s = 0; s < scene.Length(); s += .012)
    {
      const auto reference = vision.Occupancy(s, lens, depth);
      const auto& slice = event.corridor->at(i++);
      EXPECT_EQ(reference.coverage, slice.coverage);
      EXPECT_EQ(reference.occlusion, slice.blocked);
      EXPECT_EQ(reference.score, slice.match);
      any |= slice.coverage > 0;
    }
    EXPECT_EQ(i, event.corridor->size());
    EXPECT_EQ(any, visible);
  };
  check(true);
  depth.setTo(0);
  check(false);
  depth.setTo(1000);
  lens.optical.translation({0, 0, -10});
  check(false);
  lens.optical = scene.hallway;
  check(true);
}

TEST(Optical, AdjacentMomentsAndClockOrder)
{
  OpticalHistory h(length);
  const auto a = Image(0, 2.);
  const auto b = Image(83, 2.02, 2);
  const auto c = Image(83, 2.022, 4);
  const auto d = Image(214, 2.048, 16);
  for (const auto& e : {a, d})
    ASSERT_TRUE(h.Insert(e));
  const auto old = OpticalSmoother::Corrections(h, start, 4, d.ns);
  ASSERT_EQ(old.size(), 2);
  ASSERT_TRUE(old[0].nextCross);
  ASSERT_TRUE(h.Insert(c));
  ASSERT_TRUE(h.Insert(b));
  auto v = OpticalSmoother::Corrections(h, start, 4, d.ns);
  ASSERT_EQ(v.size(), 4);
  EXPECT_EQ(v[1].source, 2);
  EXPECT_EQ(v[2].source, 4);
  EXPECT_FALSE(v[3].nextCross);
  ASSERT_TRUE(v[1].nextCross);
  EXPECT_LT(cv::norm(*v[1].nextCross - v[2].smoothed.cov), 1e-12);
  EXPECT_NE(v[0].nextCross, old[0].nextCross);
  EXPECT_EQ(v[0].through, d.ns);
  auto at = OpticalSmoother::At(h, start, d.ns);
  ASSERT_TRUE(at);
  EXPECT_EQ(v[0].nextCross, at->nextCross);
  EXPECT_EQ(v[0].smoothed.cov, at->smoothed.cov);
  // Analytical joint covariance across cameras. The registration
  // envelope is reported separately from conditional position variance.
  auto pair = OpticalSmoother::Corrections(h, b.ns, 4, d.ns);
  ASSERT_EQ(pair.size(), 2);
  const auto& x = pair[0].filtered;
  const auto step = h.Motion().Step(x, c.ns, d.ns);
  const auto predicted = step.Advance(x, d.ns);
  const auto cross = step.f * x.cov;
  const auto& r = *h.Find(d.ns, d.source);
  const double shared = .010 * .010;
  const double noise = d.peaks[0].scale * d.peaks[0].scale;
  EXPECT_NEAR(r.variance, predicted.cov(0, 0) + noise + 2 * shared, 1e-12);
  const cv::Vec2d column{predicted.cov(0, 0) + shared, predicted.cov(1, 0)};
  auto posterior = predicted.cov - column * column.t() * (1. / r.variance);
  const double k = column[0] / r.variance;
  posterior(0, 0) += 2 * shared * k * (1 - k);
  posterior(0, 1) = posterior(1, 0) =
      (1 - k) * predicted.cov(1, 0) -
      (column[1] / r.variance) * (predicted.cov(0, 0) - k * (predicted.cov(0, 0) + noise));
  EXPECT_LT(cv::norm(pair[1].filtered.cov - posterior), 1e-12);
  const auto expected = posterior * predicted.cov.inv() * cross;
  ASSERT_TRUE(pair[0].nextCross);
  EXPECT_LT(cv::norm(*pair[0].nextCross - expected), 1e-12);
  EXPECT_GT(cv::norm(expected - expected.t()), 1e-8);
  pair[1].segment++;
  OpticalSmoother::Smooth(pair);
  EXPECT_FALSE(pair[0].nextCross);
  std::reverse(pair.begin(), pair.end());
  EXPECT_THROW(OpticalSmoother::Smooth(pair), std::invalid_argument);
  EXPECT_THROW(h.Motion().Step(x, d.ns, start), std::invalid_argument);
}

TEST(Optical, SyntheticTimeDependentPredictionReplays)
{
  // A known synthetic translation, independent of any hardware input.
  struct Translation final : OpticalMotion
  {
    std::string_view Id() const override { return "translation-test-v1"; }
    std::string_view Configuration() const override { return "shift_m=0.01;time_ms=50"; }
    OpticalTransition Step(const State& x, int64_t a, int64_t b) const override
    {
      auto tr = OpticalBaseline.Step(x, a, b);
      constexpr auto when = start + 50000000;
      if (a < when && b >= when)
        tr.offset[0] = .01;
      return tr;
    }
  };
  const auto model = std::make_shared<const Translation>();
  OpticalHistory h(length, {}, model), ordered(length, {}, model), normal(length);
  EXPECT_EQ(normal.Motion().Id(), "optical-cv-v1");
  EXPECT_NE(normal.Motion().Configuration(), model->Configuration());
  const auto a = Image(0, 1.);
  const auto b = Image(32, 1.);
  const auto c = Image(90, 1.01);
  ASSERT_TRUE(h.Insert(a));
  ASSERT_TRUE(normal.Insert(a));
  EXPECT_NEAR(h.At(c.ns)->mean[0] - normal.At(c.ns)->mean[0], .01, 1e-12);
  ASSERT_TRUE(h.Insert(c));
  ASSERT_TRUE(h.Insert(b));
  for (const auto& e : {a, b, c})
    ASSERT_TRUE(ordered.Insert(e));
  auto v = OpticalSmoother::Corrections(h, a.ns, 4, c.ns);
  auto w = OpticalSmoother::Corrections(ordered, a.ns, 4, c.ns);
  ASSERT_EQ(v.size(), 3);
  ASSERT_EQ(v.size(), w.size());
  for (size_t i = 0; i < v.size(); ++i)
  {
    EXPECT_EQ(v[i].smoothed.mean, w[i].smoothed.mean);
    EXPECT_EQ(v[i].nextCross, w[i].nextCross);
    EXPECT_NEAR(v[i].smoothed.mean[1], 0., 1e-12);
  }
  EXPECT_NEAR(OpticalSmoother::At(h, start + 60000000, c.ns)->smoothed.mean[0], 1.01, 1e-12);
}

TEST(Optical, SmoothingRewindsAndLeavesDecisionsUntouched)
{
  OpticalHistory ordered(length), delayed(length);
  const auto first = Image(0, length - .02);
  const auto late = Image(85, .014);
  const auto last = Image(143, .0372, 2);
  const auto simultaneous = Image(85, .016, 2);
  for (auto e : {first, simultaneous, late, last})
    ASSERT_TRUE(ordered.Insert(e));
  for (auto e : {first, last})
    ASSERT_TRUE(delayed.Insert(e));
  const auto ns = start + 50000000;
  const auto emitted = delayed.At(ns).value();
  const auto before = OpticalSmoother::At(delayed, ns, last.ns).value();
  ASSERT_TRUE(delayed.Insert(late));
  ASSERT_TRUE(delayed.Insert(simultaneous));
  EXPECT_FALSE(delayed.Insert(late));
  const auto a = OpticalSmoother::At(ordered, ns, last.ns).value();
  const auto b = OpticalSmoother::At(delayed, ns, last.ns).value();
  EXPECT_EQ(a.smoothed.mean, b.smoothed.mean);
  EXPECT_EQ(a.smoothed.cov, b.smoothed.cov);
  EXPECT_NE(before.smoothed.mean, b.smoothed.mean);
  EXPECT_NEAR(a.smoothed.mean[0], length, .01);
  EXPECT_GT(a.smoothed.mean[1], 0);
  EXPECT_EQ(a.through, last.ns);
  EXPECT_EQ(a.smoothed.observedNs, first.ns);
  EXPECT_EQ(a.smoothed.cov(0, 1), a.smoothed.cov(1, 0));
  EXPECT_GT(cv::determinant(a.smoothed.cov), 0);
  auto zero = OpticalSmoother::At(delayed, ns, ns).value();
  EXPECT_EQ(emitted.mean, zero.smoothed.mean);
  EXPECT_DOUBLE_EQ(emitted.cov(0, 0), zero.smoothed.cov(0, 0) + zero.shared * zero.shared);
  EXPECT_EQ(emitted.mean, delayed.At(ns)->mean);
  EXPECT_EQ(emitted.cov, delayed.At(ns)->cov);
  EXPECT_FALSE(OpticalSmoother::At(delayed, ns, ns - 1));
}

TEST(Optical, SmoothingStopsAtRelocationAndExpiry)
{
  OpticalHistory h(length);
  ASSERT_TRUE(h.Insert(Image(0, 1)));
  ASSERT_TRUE(h.Insert(Image(1250, 4)));
  auto a = OpticalSmoother::At(h, start, h.Latest()).value();
  EXPECT_EQ(start, a.through);
  EXPECT_DOUBLE_EQ(a.smoothed.mean[0], 1);
  EXPECT_FALSE(OpticalSmoother::At(h, start + 900000000, h.Latest()));
  for (int i = 1; i <= 480; ++i)
    ASSERT_TRUE(h.Insert(Image(1250 + i, 4)));
  const char* why = nullptr;
  EXPECT_FALSE(OpticalSmoother::At(h, start, h.Latest(), &why));
  EXPECT_STREQ("history-expired", why);
  EXPECT_EQ(474u, h.Size());
  EXPECT_THROW(OpticalTransition(-.1), std::invalid_argument);
}

TEST(Optical, DiagnosticReasonsPreserveSuppressionAndHistory)
{
  OpticalHistory h(length);
  const char* reason{};
  EXPECT_FALSE(h.At(start, &reason));
  EXPECT_STREQ(reason, "no-history");
  auto e = Image(0, .125, 1);
  e.count = 0;
  ASSERT_TRUE(h.Insert(e));
  EXPECT_FALSE(h.At(start, &reason));
  EXPECT_STREQ(reason, "uninitialized");
  e = Image(50, .125, 1);
  ASSERT_TRUE(h.Insert(e));
  EXPECT_TRUE(h.At(e.ns, &reason));
  EXPECT_STREQ(reason, "publish");
  EXPECT_TRUE(h.At(e.ns + 260000000, &reason));
  EXPECT_STREQ(reason, "publish");
  EXPECT_FALSE(h.At(e.ns + 751000000, &reason));
  EXPECT_STREQ(reason, "expired");
  EXPECT_EQ(h.Latest(), e.ns);
  EXPECT_FALSE(h.Insert(e));
  EXPECT_TRUE(h.Insert(Image(25, .14, 1)));
  EXPECT_EQ(h.Latest(), e.ns);
}
TEST(Optical, RangeTracePreservesRunsAndMiss)
{
  auto e = Image(0, 1., 8);
  e.count = 0;
  e.corridor = std::make_shared<Strip>(Strip{{0, 0, 0}, {0, 0, 0}, {.5, .25, 1}});
  OpticalHistory h(length);
  ASSERT_TRUE(h.Insert(e));
  auto row = TraceEvent(e, "insert", 0, h.Find(e.ns, 8));
  EXPECT_NE(row.find("insert 0 range -1"), std::string::npos);
  EXPECT_TRUE(row.ends_with(" strip 3 2 0 0 0 1 0.5 0.25 1"));
}
TEST(Optical, PartialStripeCannotEstablishIdentity)
{
  OpticalHistory history(length);
  for (int i = 0; i < 12; ++i)
  {
    auto e = Image(i * 50, 2. + .012 * i);
    e.peaks[0] = {e.peaks[0].s, .013, .78, .060, 7. / 12.};
    ASSERT_TRUE(history.Insert(e));
    EXPECT_FALSE(history.At(e.ns));
  }
  auto clear = Image(650, 2.4);
  clear.peaks[0].support = 8. / 12.;
  ASSERT_TRUE(history.Insert(clear));
  ASSERT_TRUE(history.At(clear.ns));
  EXPECT_DOUBLE_EQ(history.At(clear.ns)->mean[0], 2.4);
}

TEST(Optical, Delayed)
{
  std::vector<OpticalEvent> tape;
  for (int ms = 0; ms <= 2400; ms += 15)
    tape.push_back(Image(ms, std::fmod(length - .25 + .00051079 * ms, length), ms % 2 ? 4 : 2));
  OpticalHistory ordered(length), delayed(length);
  for (auto& e : tape)
    ASSERT_TRUE(ordered.Insert(e));
  auto last = tape.back().ns;
  std::reverse(tape.begin(), tape.end());
  for (auto& e : tape)
  {
    ASSERT_TRUE(delayed.Insert(e));
    ASSERT_FALSE(delayed.Insert(e));
  }
  for (int ms : {0, 150, 1545, 2400})
  {
    auto a = ordered.At(last - ms * 1000000LL), b = delayed.At(last - ms * 1000000LL);
    ASSERT_TRUE(a && b);
    EXPECT_LT(cv::norm(a->mean - b->mean), 1e-12);
    EXPECT_LT(cv::norm(a->cov - b->cov), 1e-12);
  }
  EXPECT_NEAR(delayed.At(last)->mean[1], .51079, .01);
  EXPECT_GT(delayed.At(last)->mean[0], length);
  EXPECT_FALSE(delayed.At(start - 1));
  EXPECT_FALSE(delayed.Insert(Image(-1000, .1)));
}
TEST(Optical, StationAndLoss)
{
  OpticalHistory h(length);
  EXPECT_FALSE(h.Insert(Image(0, .52, 1)));
  ASSERT_TRUE(h.Insert(Image(0, length - .05, 1)));
  EXPECT_TRUE(h.At(start + 100000000));
  EXPECT_TRUE(h.At(start + 300000000));
  EXPECT_TRUE(h.Insert(Image(2500, 6, 2)));
  EXPECT_FALSE(h.Find(start + 2500000000LL, 2)->winding);
  EXPECT_EQ(h.At(start + 2500000000LL)->observedNs, start + 2500000000LL);
}
TEST(Optical, MissingAmbiguousAndRelocated)
{
  OpticalHistory h(length);
  auto e = Image(0, .5);
  e.count = 2;
  e.peaks[1] = e.peaks[0];
  e.peaks[1].s = 5;
  h.Insert(e);
  EXPECT_FALSE(h.At(start));
  h.Insert(Image(50, .6));
  h.Insert(Image(120, 4.3));
  EXPECT_LT(h.At(start + 120000000)->mean[0], 1.);
  h.Insert(Image(240, .55));
  h.Insert(Image(310, .51));
  EXPECT_LT(h.At(start + 310000000)->mean[1], 0);
  h.Insert(Image(700, 5));
  h.Insert(Image(770, 5));
  EXPECT_DOUBLE_EQ(h.At(start + 770000000)->mean[0], 5);
}
TEST(Optical, DepthCannotSupplyIdentity)
{
  OpticalHistory h(length);
  auto d = Image(0, 4.3, 8);
  d.corridor = std::make_shared<Strip>(826, Slice{0, 1, 1});
  auto color = Image(30, 4.3, 2);
  h.Insert(color);
  ASSERT_TRUE(h.At(color.ns));
  h.Insert(d);
  EXPECT_FALSE(h.At(color.ns));
  h.Insert(Image(100, 4.3, 4));
  EXPECT_TRUE(h.At(start + 100000000));
  EXPECT_EQ(h.Find(color.ns, 2)->selected, -1);
}
TEST(Optical, BoundedAndShared)
{
  OpticalHistory h(length);
  for (int i = 0; i < 600; i++)
  {
    auto e = Image(i, .5);
    h.Insert(e);
    auto result = h.Find(e.ns, e.source);
    ASSERT_TRUE(result);
    ASSERT_EQ(result->selected, 0);
    EXPECT_GE(h.At(e.ns)->cov(0, 0), .0001);
  }
  EXPECT_LE(h.Size(), 474u);
}
TEST(Optical, FlowPairInvalidatedOnReplay)
{
  OpticalHistory h(length);
  auto e = Image(120, .12);
  e.from = start;
  e.speed = .2;
  e.speedScale = .02;
  h.Insert(Image(0, .09));
  h.Insert(e);
  EXPECT_EQ(h.Find(e.ns, 4)->flowStart, start);
  auto miss = Image(55, 0);
  miss.count = 0;
  h.Insert(miss);
  EXPECT_EQ(h.Find(e.ns, 4)->flowStart, 0);
}
} // namespace

TEST(Optical, EndOnAlias)
{
  OpticalHistory h(length);
  h.Insert(Image(0, .128, 1));
  auto e = Image(70, .288, 4);
  e.peaks[0].shared = .124;
  e.peaks[0].scale = .032;
  h.Insert(e);
  EXPECT_EQ(h.Find(e.ns, 4)->selected, -1);
  EXPECT_EQ(h.At(e.ns)->observedNs, start);
}

TEST(Optical, JitterAndLongStall)
{
  std::vector<OpticalEvent> events;
  OpticalHistory ordered(length), mixed(length);
  for (int i = 0; i < 240; i++)
  {
    auto e = Image(15 * i, 2. + .00051079 * i * 15, i % 2 ? 2 : 4);
    events.push_back(e);
    ASSERT_TRUE(ordered.Insert(e));
  }
  std::mt19937 rng(17);
  for (size_t i = 0; i < events.size(); i += 120)
    std::shuffle(events.begin() + i, events.begin() + i + 120, rng);
  for (auto& e : events)
    ASSERT_TRUE(mixed.Insert(e));
  const int64_t now = start + 3585000000LL;
  auto a = ordered.At(now), b = mixed.At(now);
  ASSERT_TRUE(a && b);
  EXPECT_LT(cv::norm(a->mean - b->mean), 1e-12);
  EXPECT_LT(cv::norm(a->cov - b->cov), 1e-12);
  EXPECT_FALSE(mixed.At(now + 1545000000LL));
  EXPECT_FALSE(mixed.Insert(Image(2, 5)));
  EXPECT_TRUE(mixed.Insert(Image(9500, 1.6)));
  EXPECT_FALSE(mixed.Find(start + 9500000000LL, 4)->winding);
}

TEST(Optical, SharedCalibrationAndStationary)
{
  OpticalHistory h(length);
  for (int i = 0; i < 40; i++)
  {
    auto e = Image(i * 60, 8.07, 2);
    e.peaks[0].shared = .27;
    ASSERT_TRUE(h.Insert(e));
    auto result = h.At(e.ns);
    ASSERT_TRUE(result);
    EXPECT_GE(result->cov(0, 0), .27 * .27);
    EXPECT_DOUBLE_EQ(result->mean[1], 0.);
  }
}

TEST(Optical, EmptyCorridorAndMissingRanges)
{
  OpticalHistory h(length);
  auto z = Image(0, 4.3, 8);
  z.corridor = std::make_shared<Strip>(826, Slice{0., 0., .99});
  h.Insert(z);
  h.Insert(Image(50, 4.3, 2));
  EXPECT_FALSE(h.At(start + 50000000));
  EXPECT_STREQ(h.Find(start + 50000000, 2)->reason, "range-veto");
  h.Insert(Image(150, 4.3, 2));
  EXPECT_TRUE(h.At(start + 150000000));
}

TEST(Optical, AccurateCameraDoesNotCollapseThePanelSearch)
{
  auto decision = [](double scale, double score, int offset)
  {
    OpticalHistory h(length);
    auto z = Image(0, .15, 8);
    auto strip = std::make_shared<Strip>(826, Slice{0., 0., .99});
    strip->at(13 + offset) = {.8, 0., .99};
    z.corridor = strip;
    h.Insert(z);
    auto e = Image(50, .15, 2);
    e.peaks[0] = {.15, scale, score, .013, .92};
    h.Insert(e);
    return std::string(h.Find(e.ns, 2)->reason);
  };
  EXPECT_EQ(decision(.032, .93, 6), "stripe");
  EXPECT_EQ(decision(.006, .93, 6), "range-veto");
  EXPECT_EQ(decision(.032, .93, 11), "range-veto");
  EXPECT_EQ(decision(.032, .65, 6), "weak");
  EXPECT_EQ(decision(.032, .65, 2), "stripe");
}

TEST(Optical, WeakStationaryAlias)
{
  OpticalHistory h(length);
  auto e = Image(0, 4.722, 2);
  e.peaks[0].score = .657;
  ASSERT_TRUE(h.Insert(e));
  EXPECT_FALSE(h.At(e.ns));
  EXPECT_STREQ(h.Find(e.ns, 2)->reason, "weak");
  auto z = Image(30, 4.72, 8);
  z.corridor = std::make_shared<Strip>(826, Slice{.8, 0, .96});
  h.Insert(z);
  e.ns += 60000000;
  h.Insert(e);
  EXPECT_TRUE(h.At(e.ns));
}

TEST(Optical, RangeContinuation)
{
  OpticalHistory h(length);
  auto range = [](int ms, double s)
  {
    auto e = Image(ms, s, 8);
    e.peaks[0].support = 72;
    e.corridor = std::make_shared<Strip>(826, Slice{.75, 0, .95});
    return e;
  };
  h.Insert(range(0, 4.2));
  h.Insert(range(35, 4.21));
  EXPECT_FALSE(h.At(start + 35000000));
  h.Insert(Image(50, 4.21, 2));
  for (int i = 2; i < 12; i++)
    h.Insert(range(35 * i, 4.21 + .004 * i));
  const auto current = start + 385000000;
  ASSERT_TRUE(h.At(current));
  EXPECT_EQ(h.At(current)->views, 8);
  EXPECT_EQ(h.At(current)->observedNs, current);
  h.Insert(range(420, 5.5));
  EXPECT_EQ(h.At(start + 420000000)->observedNs, current);
  auto color = Image(365, 4.25, 4);
  h.Insert(color);
  EXPECT_EQ(h.At(current)->observedNs, color.ns);
  EXPECT_EQ(h.Find(current, 8)->selected, -1);
}

TEST(Optical, PanelCalibrationUsesExposureOrder)
{
  const std::array<double, 9> fit{-.14, .26, .16, -.015, -.05, -.09, -.01, -.06, -.08};
  OpticalHistory ordered(length, fit), delayed(length, fit);
  auto a = Image(0, .04, 2), b = Image(65, .07, 2), c = Image(130, .10, 2);
  for (auto e : {a, b, c})
    ASSERT_TRUE(ordered.Insert(e));
  for (auto e : {c, a, b})
    ASSERT_TRUE(delayed.Insert(e));
  ASSERT_TRUE(ordered.At(c.ns));
  ASSERT_TRUE(delayed.At(c.ns));
  EXPECT_EQ(ordered.At(c.ns)->mean, delayed.At(c.ns)->mean);
  EXPECT_EQ(ordered.At(c.ns)->cov, delayed.At(c.ns)->cov);
  EXPECT_LT(delayed.Find(c.ns, 2)->adjustment, -.015);
  EXPECT_GT(delayed.Find(c.ns, 2)->sensitivity, 0.);
  EXPECT_GT(cv::determinant(delayed.At(c.ns)->cov), 0.);
  EXPECT_EQ(delayed.At(c.ns)->observedNs, c.ns);
  ASSERT_TRUE(delayed.At(a.ns));
  const auto first = *delayed.At(a.ns);
  EXPECT_NEAR(first.cov(0, 1), .09 * first.cov(1, 1), 1e-12);
  EXPECT_NEAR(first.mean[0], .04 + .015 + .05 * .04, 1e-12);
  EXPECT_FALSE(delayed.Insert(c));
  auto other = Image(1500, 5., 2);
  ASSERT_TRUE(delayed.Insert(other));
  ASSERT_TRUE(delayed.Insert(Image(1570, 4.98, 2)));
  EXPECT_EQ(delayed.Find(start + 1570000000, 2)->adjustment, 0.);
  EXPECT_LT(delayed.At(start + 1570000000)->mean[1], 0.);
}

TEST(Optical, RejectInvalidCalibration)
{
  std::array<double, 9> invalid{};
  EXPECT_THROW(OpticalHistory(length, invalid), std::invalid_argument);
  invalid = {-.14, .26, .16, -.015, -.05, -.09, -.01, -.06, NAN};
  EXPECT_THROW(OpticalHistory(length, invalid), std::invalid_argument);
  invalid[8] = 0.;
  invalid[4] = 1.;
  EXPECT_THROW(OpticalHistory(length, invalid), std::invalid_argument);
}

TEST(Optical, DeskReassociationRewindsBothAxesWithoutChangingIssuedSnapshot)
{
  OpticalHistory early(length, {}, {}, true, true), exact(length, {}, {}, true, true);
  auto startFix = Image(0, length - .02);
  auto preview = Image(67, .002, 16);
  preview.provisional = true;
  auto final = Image(67, .3, 16);
  final.count = 2;
  final.peaks[1] = {.009, .013, .92, .04, 1.};
  auto other = Image(134, .023, 4);
  ASSERT_TRUE(early.Insert(startFix));
  ASSERT_TRUE(early.Insert(preview));
  ASSERT_TRUE(early.Insert(other));
  const auto issued = OpticalSmoother::At(early, preview.ns, other.ns);
  ASSERT_TRUE(issued);
  const auto snapshot = issued->smoothed;
  ASSERT_TRUE(early.Insert(final));
  ASSERT_EQ(early.Find(final.ns, 16)->selected, 1);
  ASSERT_FALSE(early.Insert(preview));
  ASSERT_FALSE(early.Insert(final));
  ASSERT_FALSE(early.Retract(final.ns, 16));
  for (auto e : {startFix, final, other})
    ASSERT_TRUE(exact.Insert(e));
  const auto revised = OpticalSmoother::At(early, preview.ns, other.ns);
  const auto reference = OpticalSmoother::At(exact, preview.ns, other.ns);
  ASSERT_TRUE(reference && revised);
  EXPECT_EQ(revised->smoothed.mean, reference->smoothed.mean);
  EXPECT_EQ(revised->smoothed.cov, reference->smoothed.cov);
  EXPECT_EQ(revised->envelope, reference->envelope);
  EXPECT_GT(revised->smoothed.mean[0], length);
  EXPECT_NE(snapshot.mean, reference->smoothed.mean);
  EXPECT_EQ(issued->smoothed.mean, snapshot.mean);
  EXPECT_EQ(issued->smoothed.cov, snapshot.cov);
}

TEST(Optical, UnsupportedPreviewRetractsWithoutBecomingAnExactMiss)
{
  for (const auto source : {4, 16})
  {
    OpticalHistory history(length, {}, {}, true, true);
    auto first = Image(0, 1., source);
    first.provisional = true;
    ASSERT_TRUE(history.Insert(first));
    auto fragment = Image(100, 1., 2);
    fragment.peaks[0].support = .5;
    ASSERT_TRUE(history.Insert(fragment));
    ASSERT_TRUE(history.At(fragment.ns));
    ASSERT_TRUE(history.Retract(first.ns, source));
    EXPECT_FALSE(history.Retract(first.ns, source));
    EXPECT_FALSE(history.Find(first.ns, source));
    EXPECT_FALSE(history.At(fragment.ns));
    first.provisional = false;
    first.count = 0;
    ASSERT_TRUE(history.Insert(first));
    EXPECT_STREQ(history.Find(first.ns, source)->reason, "miss");
    EXPECT_FALSE(history.At(fragment.ns));
    EXPECT_FALSE(history.Retract(first.ns, source));
    ASSERT_TRUE(history.Insert(Image(400, 3., source)));
    ASSERT_TRUE(history.At(start + 400000000));
  }
  for (const auto source : {1, 2, 8})
  {
    auto invalid = Image(0, 1., source);
    invalid.provisional = true;
    EXPECT_FALSE(OpticalHistory(length).Insert(invalid));
  }
}

TEST(Optical, UnresolvedPreviewMustNotSurviveHistoryEviction)
{
  OpticalHistory history(length, {}, {}, true, true);
  auto first = Image(0, 1., 16);
  first.provisional = true;
  ASSERT_TRUE(history.Insert(first));
  auto fragment = Image(101, 1., 4);
  fragment.peaks[0].support = .5;
  ASSERT_TRUE(history.Insert(fragment));
  ASSERT_TRUE(history.At(fragment.ns));
  ASSERT_TRUE(history.Insert(Image(3010, 3.)));
  EXPECT_FALSE(history.At(fragment.ns));
  EXPECT_FALSE(history.Find(first.ns, 16));
  EXPECT_TRUE(history.Find(start + 3010000000LL, 4)->winding);
}

TEST(Optical, NativeReplacementReplaysOtherCamerasExactlyOnce)
{
  const NativeEpoch epoch{42, std::string(64, 'a'), "publisher"};
  NativeHistory h{OpticalHistory(length)};
  h.Enable(16, epoch);
  const auto desk = Image(10, .12, 16);
  const auto hall = Image(24, .122, 2);
  const auto station = Image(33, .123, 1);
  auto preview = desk;
  preview.provisional = true;
  NativeUpdate row{epoch, 11, 27, 1, {}, std::string(64, 'b'), false, preview};
  EXPECT_STREQ(h.Native(row), "provisional");
  EXPECT_FALSE(h.Legacy(preview));
  ASSERT_TRUE(h.Legacy(hall));
  ASSERT_TRUE(h.Legacy(station));
  EXPECT_STREQ(h.Native(row), "duplicate");
  row.revision++;
  EXPECT_STREQ(h.Native(row), "parent");
  row.parent = row.digest;
  row.digest = std::string(64, 'c');
  row.event = desk;
  row.event.peaks[0].s = .118;
  EXPECT_STREQ(h.Native(row), "exact");
  EXPECT_FALSE(h.Legacy(desk));
  EXPECT_FALSE(h.Retract(desk.ns, 16));
  OpticalHistory clean(length);
  ASSERT_TRUE(clean.Insert(row.event));
  ASSERT_TRUE(clean.Insert(hall));
  ASSERT_TRUE(clean.Insert(station));
  ASSERT_EQ(h.History().Size(), 3u);
  ASSERT_TRUE(h.History().At(station.ns));
  EXPECT_EQ(h.History().At(station.ns)->mean, clean.At(station.ns)->mean);
  EXPECT_EQ(h.History().At(station.ns)->cov, clean.At(station.ns)->cov);
  ++row.revision;
  row.parent = row.digest;
  row.digest = std::string(64, 'd');
  row.event.peaks[0].scale = -1;
  EXPECT_STREQ(h.Native(row), "invalid");
  EXPECT_EQ(h.History().At(station.ns)->mean, clean.At(station.ns)->mean);
  row.withdrawn = true;
  EXPECT_STREQ(h.Native(row), "withdrawn");
  EXPECT_FALSE(h.Legacy(desk));
  EXPECT_EQ(h.History().Size(), 2u);
  row.epoch.generation++;
  EXPECT_STREQ(h.Native(row), "epoch");
}

TEST(Optical, NativeAfterLegacyAndExactMiss)
{
  const NativeEpoch epoch{1, std::string(64, 'b'), "station"};
  NativeHistory h{OpticalHistory(length)};
  h.Enable(1, epoch);
  auto e = Image(0, .12, 1);
  ASSERT_TRUE(h.Legacy(e));
  NativeUpdate row{epoch, 1, 1, 1, {}, std::string(64, 'a'), false, e};
  row.event.count = 0;
  EXPECT_STREQ(h.Native(row), "exact");
  EXPECT_EQ(h.History().Size(), 1u);
  EXPECT_FALSE(h.History().At(start));
  row.event.ns++;
  EXPECT_STREQ(h.Native(row), "identity");
  ASSERT_TRUE(h.Legacy(Image(4000, .12, 2)));
  row.event.ns = start;
  EXPECT_STREQ(h.Native(row), "invalid");
}

TEST(Optical, UnknownVarianceRetainsParentAndDecodedFallback)
{
  NativeHistory branch{OpticalHistory(length)};
  const NativeEpoch epoch{42, std::string(64, 'a'), "desk"};
  branch.Enable(16, epoch);
  auto e = Image(0, .12, 16);
  NativeUpdate n{epoch, 12, 13, 1, {}, std::string(64, 'b'), false, e};
  n.withheld = true;
  EXPECT_STREQ(branch.Native(n), "withheld");
  ASSERT_TRUE(branch.Legacy(e));
  ASSERT_TRUE(branch.History().At(e.ns));
  n.parent = n.digest;
  n.digest = std::string(64, 'c');
  n.revision++;
  n.withheld = false;
  EXPECT_STREQ(branch.Native(n), "exact");
  EXPECT_EQ(branch.History().Size(), 1u);
  n.parent = n.digest;
  n.digest = std::string(64, 'd');
  n.revision++;
  n.withheld = true;
  EXPECT_STREQ(branch.Native(n), "withheld");
  EXPECT_FALSE(branch.History().At(e.ns));
}
