/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "train/camera_epoch.hpp"
#include "train/messages.hpp"
#include "train/metric.hpp"
#include "train/mount.hpp"
#include "train/registration_gate.hpp"
#include "train/smoother.hpp"

#include <cstdio>

#include <gtest/gtest.h>
#include <opencv2/imgproc.hpp>

using namespace OASIS::TRAIN;
namespace
{
constexpr int64_t epoch = 1798054892000000000LL;
OpticalEvent Event(int t, double s, uint8_t source = 8)
{
  OpticalEvent e;
  e.ns = epoch + t * 1000000LL;
  e.source = source;
  e.peaks[0] = {s, .024, .91, .036, source == 8 ? 51. : 1.};
  e.count = 1;
  return e;
}
TEST(Metric, BackgroundEditionSelectsTheLensFrame)
{
  const Scene scene(SurveyPath());
  Lens lens;
  lens.k = cv::Matx33d(560, 0, 480, 0, 560, 270, 0, 0, 1);
  lens.optical = scene.hallway;
  lens.covariance = decltype(lens.covariance)::eye() * .001;
  const auto path = cv::tempfile(".yml.gz");
  const auto write = [&](bool legacy, const std::string& frame)
  {
    cv::FileStorage fs(path, cv::FileStorage::WRITE);
    fs << "format" << (legacy ? "oasis.optical.background/1" : "oasis.optical.background/2");
    if (!frame.empty())
      fs << "frame" << frame;
    if (frame != (legacy ? "" : "T0"))
      return;
    cv::Mat row = cv::Mat::zeros(1, 66, CV_64F);
    const auto camera = legacy ? lens.optical * FromLegacyJ1() : lens.optical;
    std::copy_n(lens.k.val, 9, row.ptr<double>());
    std::copy_n(camera.matrix.val, 16, row.ptr<double>() + 14);
    std::copy_n(lens.covariance.val, 36, row.ptr<double>() + 30);
    const cv::Mat mask = cv::Mat::zeros(540, 960, CV_8U);
    const cv::Mat depth = cv::Mat::zeros(540, 960, CV_16U);
    fs << "lens" << row << "mask" << mask << "depth" << "[";
    for (int i = 0; i < 5; ++i)
      fs << depth;
    fs << "]";
  };
  write(false, "J1_base");
  EXPECT_THROW(MetricSurvey::Load(scene, path), std::invalid_argument);
  write(true, "T0");
  EXPECT_THROW(MetricSurvey::Load(scene, path), std::invalid_argument);
  for (bool legacy : {true, false})
  {
    write(legacy, legacy ? "" : "T0");
    EXPECT_TRUE(MetricSurvey::Load(scene, path)->Compatible(lens));
  }
  std::remove(path.c_str());
}

TEST(Metric, UnknownOcclusionAndChangedSurfaces)
{
  using K = BackgroundRay::Class;
  const auto field = MetricSurvey::Reference(std::array<uint16_t, 5>{2120, 2119, 2118, 0, 2121});
  EXPECT_EQ(field.kind, K::Stable);
  EXPECT_TRUE(MetricSurvey::Classify(field, 2000, 2004).foreground);
  EXPECT_TRUE(MetricSurvey::Classify(field, 2118, 2120).staticMatch);
  EXPECT_TRUE(MetricSurvey::Classify(field, 2000, 0).missing);
  EXPECT_TRUE(MetricSurvey::Classify(field, 2000, 1800).unexpected);
  EXPECT_TRUE(MetricSurvey::Classify(field, 2000, 2120).inconsistent);
  EXPECT_TRUE(MetricSurvey::Classify(field, 2300, 2290).hidden);
  auto hole = MetricSurvey::Reference(std::array<uint16_t, 5>{});
  EXPECT_EQ(hole.kind, K::Sparse);
  EXPECT_TRUE(MetricSurvey::Classify(hole, 2000, 2004).emerging);
  EXPECT_FALSE(MetricSurvey::Classify(hole, 2000, 0).emerging);
  EXPECT_FALSE(MetricSurvey::Classify({0, 0, K::Masked}, 2000, 2004).emerging);
}
TEST(Metric, OffRailComponentsDoNotCreateRailMeasurements)
{
  Scene scene(SurveyPath());
  Lens l;
  l.k = cv::Matx33d(365, 0, 255, 0, 365, 211, 0, 0, 1);
  l.optical.translation({0, 0, 2});
  cv::Mat z = cv::Mat::zeros(424, 512, CV_16U);
  std::vector<cv::Mat> reference(5, z);
  MetricSurvey survey(scene, l, reference);
  EXPECT_TRUE(survey.Compatible(l));
  l.optical.translation({.026, 0, 2});
  EXPECT_FALSE(survey.Compatible(l));
  cv::Mat change = z.clone();
  change(cv::Rect(200, 210, 42, 21)).setTo(1300);
  auto scan = survey.Measure(change);
  ASSERT_EQ(scan.objects.size(), 1u);
  EXPECT_NEAR(scan.objects[0][2], -.7, .001);
  EXPECT_EQ(scan.hybrid.first.peak.score, 0.);
  EXPECT_THROW(survey.Measure(cv::Mat{}), std::invalid_argument);
  EXPECT_THROW(survey.Measure(z, cv::Mat(540, 960, CV_16U)), std::invalid_argument);
}
TEST(Metric, FrozenChangeThresholdsRespectMasksAndImageStride)
{
  Scene scene(SurveyPath());
  Lens lens;
  lens.k = cv::Matx33d(365, 0, 255, 0, 365, 211, 0, 0, 1);
  lens.optical.translation({0, 0, 2});
  const cv::Size size(512, 424);
  cv::Mat reference(size, CV_16U, cv::Scalar(1400));
  cv::Mat mask = cv::Mat::zeros(size, CV_8U);
  const cv::Rect stable(200, 210, 42, 21), sparse(300, 210, 14, 7);
  const cv::Rect masked(120, 210, 42, 21);
  mask(masked).setTo(1);
  reference(sparse).setTo(0);
  MetricSurvey survey(scene, lens, std::vector<cv::Mat>(5, reference), mask);

  cv::Mat padded(424, 520, CV_16U, cv::Scalar(1400));
  cv::Mat depth = padded.colRange(3, 515);
  depth(masked).setTo(1300);
  // An exact 36 mm difference is still background
  depth(stable).setTo(1364);
  depth(sparse).setTo(4501);
  EXPECT_TRUE(survey.Measure(depth).objects.empty());
  depth(stable).setTo(1363);
  depth(sparse).setTo(4500);
  auto objects = survey.Measure(depth).objects;
  ASSERT_EQ(objects.size(), 2u);
  EXPECT_NEAR(std::min(objects[0][2], objects[1][2]), -.637, 1e-6);
  EXPECT_NEAR(std::max(objects[0][2], objects[1][2]), 2.5, 1e-6);
  depth(stable).setTo(299);
  depth(sparse).setTo(0);
  EXPECT_TRUE(survey.Measure(depth).objects.empty());
}

TEST(Metric, ParkedPartialShellOcclusionAndRecovery)
{
  Scene scene(SurveyPath());
  Lens l;
  l.k = cv::Matx33d(560, 0, 480, 0, 560, 270, 0, 0, 1);
  const double s = 1.;
  const auto pose = scene.Pose(s);
  l.optical =
      cv::Affine3d(cv::Matx33d(1, 0, 0, 0, -1, 0, 0, 0, -1), cv::Vec3d(-.079, 0, 1.1)) * pose.inv();
  cv::Mat empty = cv::Mat::zeros(540, 960, CV_16U);
  MetricSurvey survey(scene, l, std::vector<cv::Mat>(5, empty));
  cv::Mat roof = empty.clone();
  roof(cv::Rect(436, 261, 88, 18)).setTo(978);
  auto complete = survey.Measure(roof).hybrid.first;
  EXPECT_NEAR(complete.peak.s, s, .05);
  EXPECT_GT(complete.support.emerging, 40);
  roof.colRange(480, 960).setTo(760);
  auto partial = survey.Measure(roof).hybrid.first;
  EXPECT_GT(partial.support.unexpected, 0);
  EXPECT_GT(partial.support.emerging, 8);
  EXPECT_LT(partial.support.emerging, complete.support.emerging);
  EXPECT_EQ(survey.Measure(empty).hybrid.first.peak.score, 0.);
  EXPECT_EQ(survey.Measure(roof).hybrid.first.peak.score, partial.peak.score);
}
TEST(Metric, IndependentInitializationRewindsAndDoesNotRenewOnMisses)
{
  OpticalHistory h(10, {}, nullptr, true);
  auto a = Event(0, 9.984), b = Event(33, 9.99), c = Event(66, .001);
  EXPECT_TRUE(h.Insert(a));
  EXPECT_TRUE(h.Insert(c));
  EXPECT_FALSE(h.Insert(c));
  EXPECT_FALSE(h.At(c.ns));
  EXPECT_TRUE(h.Insert(b));
  ASSERT_TRUE(h.At(c.ns));
  EXPECT_EQ(h.At(c.ns)->views, 8);
  EXPECT_FALSE(OpticalSmoother::At(h, b.ns, b.ns));
  auto z = Event(99, .006);
  h.Insert(z);
  EXPECT_GT(h.At(z.ns)->mean[0], 0.);
  auto lost = Event(130, .01);
  lost.count = 0;
  h.Insert(lost);
  EXPECT_EQ(h.At(lost.ns)->observedNs, z.ns);
  EXPECT_FALSE(h.At(z.ns + 800000000));
  for (int t : {1300, 1333, 1366})
    h.Insert(Event(t, 5));
  auto k = h.Find(Event(1366, 5).ns, 8);
  ASSERT_NE(k, nullptr);
  EXPECT_EQ(k->segmentNs, Event(1366, 5).ns);
  EXPECT_FALSE(k->winding);
}
TEST(Metric, AmbiguousRangeCannotSeedButResolvedParkedPanelCan)
{
  OpticalHistory h(10, {}, nullptr, true);
  for (int i = 0; i < 12; ++i)
  {
    auto e = Event(66 * i, 4.752, 2);
    e.peaks[0].score = .65;
    h.Insert(e);
    auto m = Event(66 * i + 3, 1.2);
    m.peaks[1] = m.peaks[0];
    m.peaks[1].s = 3.7;
    m.count = 2;
    h.Insert(m);
    EXPECT_FALSE(h.At(m.ns));
  }
  auto parked = Event(900, .07, 2);
  h.Insert(parked);
  ASSERT_TRUE(h.At(parked.ns));
  EXPECT_NEAR(h.At(parked.ns)->mean[0], .07, 1e-8);
  OpticalHistory passing(10, {}, nullptr, true);
  passing.Insert(Event(0, 4.71, 2));
  auto real = Event(80, 4.76, 2);
  passing.Insert(real);
  EXPECT_TRUE(passing.At(real.ns));
}
TEST(Metric, CameraMovementAndExpiry)
{
  FixedMount cache;
  Lens l;
  l.fisheye = true;
  cv::Mat texture(1080, 1920, CV_8U);
  cv::RNG(37).fill(texture, cv::RNG::UNIFORM, 0, 256);
  double px;
  cache.Confirm(epoch, l, texture);
  auto held = cache.Hold(epoch + 100000000, texture, px);
  ASSERT_TRUE(held);
  EXPECT_GT(held->covariance(0, 0), 0.);
  cv::Mat shifted;
  cv::warpAffine(texture, shifted, cv::Matx23d(1, 0, 8, 0, 1, 0), texture.size());
  EXPECT_FALSE(cache.Hold(epoch + 200000000, shifted, px));
  EXPECT_FALSE(cache.Hold(epoch - 1, texture, px));
  EXPECT_FALSE(cache.Hold(epoch + 20000000001LL, texture, px));
}
} // namespace

TEST(Falcon, ExactRegistrationReplacesEarlierDecisionAndRewinds)
{
  OpticalHistory a(10, {}, nullptr, true), b(10, {}, nullptr, true);
  auto provisional = Event(80, 3, 4);
  provisional.provisional = true;
  auto exact = Event(80, 2, 4), next = Event(160, 2.04, 4);
  ASSERT_TRUE(a.Insert(provisional));
  auto published = a.At(provisional.ns);
  ASSERT_TRUE(published);
  ASSERT_TRUE(a.Insert(next));
  ASSERT_TRUE(a.Insert(exact));
  EXPECT_FALSE(a.Insert(exact));
  EXPECT_FALSE(a.Insert(provisional));
  b.Insert(exact);
  b.Insert(next);
  ASSERT_EQ(a.Size(), 2u);
  ASSERT_TRUE(a.At(next.ns));
  ASSERT_TRUE(b.At(next.ns));
  EXPECT_EQ(a.At(next.ns)->mean, b.At(next.ns)->mean);
  EXPECT_EQ(a.At(next.ns)->cov, b.At(next.ns)->cov);
  EXPECT_EQ(published->mean[0], 3);
  auto reject = Event(190, 9, 4);
  reject.count = 0;
  reject.provisional = true;
  EXPECT_TRUE(a.Insert(reject));
  reject.provisional = false;
  EXPECT_TRUE(a.Insert(reject));
  EXPECT_EQ(a.At(reject.ns)->observedNs, next.ns);
}
TEST(Falcon, VerifiedEpochRejectsReorderingDisplacementAndChangedCalibration)
{
  Scene scene(SurveyPath());
  CameraEpoch camera(scene);
  Lens l;
  l.k = cv::Matx33d(832, 0, 960, 0, 831, 540, 0, 0, 1);
  l.fisheye = true;
  l.optical.translation({.1, 0, 2});
  l.covariance = cv::Matx<double, 6, 6>::eye() * .001;
  cv::Mat gray(1080, 1920, CV_8UC1);
  cv::RNG(49).fill(gray, cv::RNG::UNIFORM, 0, 255);
  double shift;
  EXPECT_FALSE(camera.Project(epoch, l, gray, shift));
  EXPECT_FALSE(camera.Observe(epoch, l, gray));
  EXPECT_FALSE(camera.Observe(epoch + 1, l, gray));
  EXPECT_FALSE(camera.Observe(epoch, l, gray));
  l.optical.translation({.101, 0, 2});
  ASSERT_TRUE(camera.Observe(epoch + 2, l, gray));
  EXPECT_LT(camera.Estimate().optical.translation()[0], .101);
  EXPECT_TRUE(camera.Project(epoch + 90000000, l, gray, shift));
  auto bad = l;
  bad.k(0, 0)++;
  EXPECT_FALSE(camera.Project(epoch + 99000000, bad, gray, shift));
  EXPECT_FALSE(camera.Project(epoch + 100000000, l, gray, shift));
  for (int j = 0; j < 3; j++)
    camera.Observe(epoch + 200000000 + j, l, gray);
  for (int j = 0; j < 4; j++)
  {
    l.optical.translation({.101 + j * .001, 0, 2});
    EXPECT_TRUE(camera.Observe(epoch + 300000000 + j, l, gray));
  }
  l.optical.translation({.16, 0, 2});
  EXPECT_FALSE(camera.Observe(epoch + 400000000, l, gray));
  EXPECT_FALSE(camera.Project(epoch + 410000000, l, gray, shift));
  EXPECT_FALSE(camera.Observe(epoch + 420000000, l, gray));
  EXPECT_TRUE(camera.Observe(epoch + 430000000, l, gray));
  EXPECT_FALSE(
      camera.Project(epoch + 440000000, l, cv::Mat::zeros(gray.size(), gray.type()), shift));
  EXPECT_FALSE(camera.Project(epoch + 450000000, l, gray, shift));
}

TEST(Metric, PartialPanelsCannotInitiateOrSelfRenew)
{
  OpticalHistory legacy(10, {}, {}, true);
  OpticalHistory trial(10, {}, {}, true, true);
  auto partial = [](int t)
  {
    auto e = Event(t, 4.76, 4);
    e.peaks[0].support = .5;
    return e;
  };
  // A real parked vehicle can occupy the same coordinate as a reflection.
  ASSERT_TRUE(trial.Insert(partial(0)));
  EXPECT_LT(trial.Find(epoch, 4)->selected, 0);
  for (auto* h : {&legacy, &trial})
  {
    ASSERT_TRUE(h->Insert(Event(50, 4.76, 4)));
    for (int t = 100; t <= 600; t += 50)
      ASSERT_TRUE(h->Insert(partial(t)));
  }
  EXPECT_LT(legacy.Find(epoch + 100000000, 4)->selected, 0);
  EXPECT_STREQ(trial.Find(epoch + 550000000, 4)->reason, "partial-panel");
  EXPECT_LT(trial.Find(epoch + 600000000, 4)->selected, 0);
}

TEST(Metric, ExactMissRemovesAnchorAndReplaysPartialPanel)
{
  OpticalHistory trial(10, {}, {}, true, true);
  auto first = Event(0, 1., 4);
  first.provisional = true;
  ASSERT_TRUE(trial.Insert(first));
  auto next = Event(100, 1., 4);
  next.peaks[0].support = .5;
  ASSERT_TRUE(trial.Insert(next));
  const auto before = trial.At(next.ns);
  ASSERT_TRUE(before);
  first.provisional = false;
  first.count = 0;
  ASSERT_TRUE(trial.Insert(first));
  EXPECT_FALSE(trial.At(next.ns));
  EXPECT_TRUE(before);
}

TEST(Metric, PanelJumpCanSelectConsistentRivalAcrossSeam)
{
  OpticalHistory trial(10, {}, {}, true, true);
  for (int t = 0; t <= 400; t += 40)
    ASSERT_TRUE(trial.Insert(Event(t, 9.995, 4)));
  auto jump = Event(440, .110, 4);
  jump.peaks[0].scale = .013;
  jump.peaks[1] = {.002, .013, .70, .06, 1.};
  jump.count = 2;
  ASSERT_TRUE(trial.Insert(jump));
  EXPECT_EQ(trial.Find(jump.ns, 4)->selected, 1);
  auto miss = Event(480, .110, 4);
  miss.peaks[0].scale = .013;
  ASSERT_TRUE(trial.Insert(miss));
  EXPECT_STREQ(trial.Find(miss.ns, 4)->reason, "panel-jump");
}

TEST(Desk, MovementCalibrationLossExpiryAndRecovery)
{
  Scene scene(SurveyPath());
  CameraEpoch camera(scene);
  Lens lens;
  lens.k = cv::Matx33d(1368, 0, 960, 0, 1368, 540, 0, 0, 1);
  lens.optical.translation({.1, 0, 2});
  lens.covariance = cv::Matx<double, 6, 6>::eye() * .001;
  lens.covariance(1, 3) = lens.covariance(3, 1) = -.0003;
  cv::Mat gray(1080, 1920, CV_8UC1), shifted;
  cv::RNG(59).fill(gray, cv::RNG::UNIFORM, 0, 255);
  cv::warpAffine(gray, shifted, cv::Matx23d(1, 0, 0, 0, 1, 4), gray.size());
  double shift;
  for (int i = 0; i < 3; ++i)
    camera.Observe(epoch + i, lens, gray, true);
  auto held = camera.Project(epoch + 67000000, lens, gray, shift);
  ASSERT_TRUE(held);
  EXPECT_EQ(held->covariance(1, 3), lens.covariance(1, 3));
  EXPECT_GT(held->covariance(1, 1), lens.covariance(1, 1));
  EXPECT_FALSE(camera.Project(epoch + 134000000, lens, shifted, shift));
  EXPECT_FALSE(camera.Project(epoch + 134000001, lens, gray, shift));
  for (int i = 0; i < 3; ++i)
    camera.Observe(epoch + 200000000 + i, lens, shifted, true);
  ASSERT_TRUE(camera.Project(epoch + 267000000, lens, shifted, shift));
  EXPECT_FALSE(camera.Project(epoch + 336000000, lens, shifted, shift));
}

TEST(Desk, CameraEvidenceHonorsOriginalDeadlinesAndNegativeRegistrations)
{
  RegistrationGate gate;
  EXPECT_TRUE(gate.Exact(epoch, epoch));
  gate.Invalidate(epoch);
  EXPECT_FALSE(gate.Preview(epoch + 2, epoch - 1, epoch + 3));
  EXPECT_TRUE(gate.Preview(epoch + 2, epoch + 1, epoch + 3));
  gate = {};
  gate.Expect();
  EXPECT_FALSE(gate.Exact(epoch, epoch));
  EXPECT_FALSE(gate.Preview(epoch + 1, epoch, epoch + 2));
  RegistrationGate::Snapshot a;
  a.exposure = a.support = a.generation = epoch;
  a.state = "filtered";
  a.id = "desk";
  a.movable = true;
  a.camera.emplace();
  a.camera->covariance = cv::Matx<double, 6, 6>::eye() * .001;
  a.landmarks = {"tag36h11/0"};
  a.seen = 1;
  a.published = epoch + 80000000;
  ASSERT_FALSE(gate.Add(a.Encode(), "falcon", a.published));
  ASSERT_TRUE(gate.Add(a.Encode(), "desk", a.published));
  EXPECT_TRUE(gate.Exact(epoch, a.published));
  EXPECT_FALSE(gate.Exact(epoch, a.published - 1));
  const auto next = epoch + 67000000;
  const auto issued = epoch + 145000000;
  EXPECT_TRUE(gate.Preview(next, epoch, issued));
  EXPECT_FALSE(gate.Preview(epoch + 136000000, epoch, issued));
  EXPECT_FALSE(gate.Exact(next, issued));
  a.exposure = next;
  a.state = "predicted";
  a.published = issued + 1;
  ASSERT_TRUE(gate.Add(a.Encode(), "desk", issued + 2));
  EXPECT_FALSE(gate.Exact(next, issued + 2));
  EXPECT_FALSE(gate.Preview(next, epoch, issued + 2));
  EXPECT_TRUE(gate.Preview(next, epoch, issued));
  a.exposure = a.support = next + 67000000;
  a.state = "moving";
  a.moving = a.reset = true;
  a.published += 67000000;
  ASSERT_TRUE(gate.Add(a.Encode(), "desk", a.published));
  EXPECT_TRUE(gate.Exact(a.exposure, a.published));
  EXPECT_FALSE(gate.Preview(a.exposure + 67000000, a.exposure, a.published));
}
