/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "depth/metric.hpp"
#include "train/hallway_wire.hpp"
#include "train/messages.hpp"

#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

namespace
{
using namespace OASIS::TRAIN;
using J = HallwayJoin;
using Json = nlohmann::json;
constexpr int64_t t = 1798512281261374273LL;

TEST(HallwayNative, CausalDepthAndNegativeEvidence)
{
  HallwayFix prior{t, t, 50, t - 67000000, 2, false, "published"};
  HallwayFix next{t + 67000000, t + 67000000, 51, t, 2, false, "published"};
  EXPECT_EQ(JoinHallway(t, false, prior, nullptr), J::Final);
  EXPECT_EQ(JoinHallway(t + 1, false, prior, nullptr), J::Wait);
  EXPECT_EQ(JoinHallway(t + 1, true, prior, nullptr), J::Preview);
  EXPECT_EQ(JoinHallway(t + 1, true, prior, &next), J::Final);
  next.callback++;
  EXPECT_EQ(JoinHallway(t + 1, true, prior, &next), J::Reject);
  next.callback--;
  next.state = 4;
  EXPECT_EQ(JoinHallway(t + 1, true, prior, &next), J::Reject);
  EXPECT_EQ(JoinHallway(t + 135000001, true, prior, nullptr), J::Reject);
  prior.outcome = "solver_rejection";
  EXPECT_EQ(JoinHallway(t, false, prior, nullptr), J::Reject);
  prior.predicted = true;
  prior.outcome = "empty";
  prior.support = t - 250000000;
  EXPECT_EQ(JoinHallway(t, false, prior, nullptr), J::Preview);
  EXPECT_EQ(JoinHallway(t, true, prior, nullptr), J::Reject);
  prior.support--;
  EXPECT_EQ(JoinHallway(t, false, prior, nullptr), J::Reject);
}

TEST(HallwayNative, FrozenFieldCannotCrossMotionOrRegistrationRestart)
{
  HallwayBackground background;
  HallwayFix prior{t, t, 50, t - 67000000, 2, false, "published"};
  EXPECT_FALSE(background.Admit(t));
  background.Observe(prior);
  EXPECT_TRUE(background.Admit(t));
  HallwayFix next{t + 67000000, t + 67000000, 51, t, 2, false, "published"};
  background.Observe(next);
  EXPECT_TRUE(background.Admit(next.ns));
  EXPECT_EQ(background.Bound(), t);
  auto reset = background;
  auto moving = background;
  next.callback = 1;
  next.ns += 67000000;
  reset.Observe(next);
  EXPECT_FALSE(reset.Admit(next.ns));
  next.callback = 52;
  next.state = 4;
  moving.Observe(next);
  EXPECT_FALSE(moving.Admit(t));
  EXPECT_EQ(JoinHallway(next.ns + 1, true, next, nullptr), J::Reject);
  background.Invalidate();
  EXPECT_FALSE(background.Admit(t));
}

TEST(HallwayNative, CorrectionPreservesOriginalKey)
{
  Scene scene(SurveyPath());
  HallwayStream stream{
      true, true, t, std::string(64, 'a'), std::string(64, 'b'), std::string(64, 'c')};
  HallwayRow row;
  row.ns = t;
  row.sequence = 8;
  row.valid = row.provisional = true;
  row.fix.ns = row.fix.support = t - 123;
  row.sample.event.corridor = std::make_shared<Strip>(Strip{{0, 0, 0}, {0, 0, 1}, {1, 0, 1}});
  EXPECT_THROW(HallwayPayload(scene, stream, row, t + 1), std::invalid_argument);
  row.sample.event.peaks[0] = {1., .02, .7, .01, 48.};
  row.sample.event.count = 1;
  const auto original = HallwayPayload(scene, stream, row, t + 1);
  auto j = Json::parse(original);
  EXPECT_EQ(j["exposure_ns"], t);
  EXPECT_EQ(j["source_id"], 8);
  EXPECT_EQ(j["registration"]["age_ns"], 123);
  EXPECT_EQ(j["corridor_u8"], "AAAAAAD//wD/");
  EXPECT_EQ(j["registration"]["covariance"].size(), 36u);
  EXPECT_EQ(j["status"], "provisional");
  row.provisional = false;
  row.replacement = true;
  row.rejection = "camera-moved";
  EXPECT_THROW(HallwayPayload(scene, stream, row, t + 2), std::invalid_argument);
  auto revised = Json::parse(HallwayPayload(scene, stream, row, t + 2, HallwayDigest(original)));
  EXPECT_EQ(revised["status"], "retract");
  EXPECT_EQ(revised["parent"], HallwayDigest(original));
  EXPECT_EQ(revised["revision"], 2);
  EXPECT_EQ(revised["exposure_ns"], j["exposure_ns"]);
  EXPECT_EQ(revised["sequence"], j["sequence"]);
  EXPECT_FALSE(revised.contains("corridor_u8"));
  EXPECT_THROW(HallwayTrace("{}"), Json::exception);
}

TEST(HallwayNative, NonContiguousOriginalColorAndDepthReplay)
{
  Scene scene(SurveyPath());
  Lens lens;
  lens.k = scene.hallwayK;
  lens.covariance = decltype(lens.covariance)::eye() * .000001;
  lens.optical = scene.hallway;
  HallwayDetector detector(scene);
  cv::Mat color(1080, 1932, CV_8UC3, cv::Scalar(3, 3, 3));
  const auto view = color.colRange(0, 1920);
  EXPECT_EQ(detector.Measure(t, lens, view, false).event.count, 0);
  EXPECT_THROW(detector.Measure(t, lens, view, true), std::invalid_argument);
  lens.k *= .5;
  lens.k(2, 2) = 1;
  cv::Mat image(540, 960, CV_16UC1, cv::Scalar(0));
  const auto missing = detector.Measure(t, lens, image, true);
  ASSERT_TRUE(missing.event.corridor);
  const auto ended = detector.Measure(t, lens, image, true, false);
  EXPECT_TRUE(ended.event.corridor);
  EXPECT_EQ(ended.event.count, 0);
  EXPECT_EQ(ended.reason, "background-epoch-ended");
  EXPECT_FALSE(missing.changed);
  for (auto& s : *missing.event.corridor)
    EXPECT_EQ(s.coverage, 0);
  cv::RNG rng(17);
  rng.fill(image, cv::RNG::UNIFORM, 0, 5000);
  OASIS::DEPTH::Encoder encoder;
  OASIS::DEPTH::Decoder decoder;
  std::vector<uint8_t> packet;
  ASSERT_TRUE(encoder.Encode({image.data, image.total() * 2}, t, packet));
  cv::Mat replay(image.size(), image.type());
  ASSERT_TRUE(decoder.Decode(packet, t, {replay.data, replay.total() * 2}));
  const auto a = detector.Measure(t, lens, image, true);
  const auto b = detector.Measure(t, lens, replay, true);
  ASSERT_EQ(a.event.corridor->size(), b.event.corridor->size());
  for (size_t i = 0; i < a.event.corridor->size(); ++i)
  {
    const auto& x = a.event.corridor->at(i);
    const auto& y = b.event.corridor->at(i);
    EXPECT_EQ(x.match, y.match);
    EXPECT_EQ(x.coverage, y.coverage);
    EXPECT_EQ(x.blocked, y.blocked);
  }
}
} // namespace
