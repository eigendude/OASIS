/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "ros/cone_world.hpp"
#include "world/preview.hpp"

#include <cmath>
#include <fstream>
#include <random>
#include <set>

#include <gtest/gtest.h>

namespace OASIS::CONES
{
namespace
{
TEST(WorldPacking, JointAlternativesComponentsAndBudget)
{
  const std::vector<WORLD::Offer> offers{
      {{0, 2}, 10}, {{0, 3}, 9}, {{1, 2}, 9}, {{4}, 2}, {{5}, -1}};
  const auto solution = WORLD::Pack(offers, 1000);
  EXPECT_EQ(solution.components, 2u);
  EXPECT_EQ(solution.gap, 0.);
  ASSERT_EQ(solution.choices.size(), 3u);
  EXPECT_EQ(solution.utility, 20.);
  for (const auto& c : solution.choices)
  {
    EXPECT_EQ(c.margin, c.index == 3 ? 2. : 8.);
    EXPECT_EQ(c.upper, c.margin);
  }
  const auto approx = WORLD::Pack(offers, 0);
  EXPECT_EQ(approx.utility, 12.);
  EXPECT_GE(approx.utility + approx.gap, solution.utility);
  EXPECT_EQ(approx.visits, 0u);
  EXPECT_TRUE(WORLD::Pack({}, 1).choices.empty());
}

TEST(WorldPacking, ExhaustiveReferenceIncludingTies)
{
  std::mt19937 random(26);
  for (int trial = 0; trial < 100; ++trial)
  {
    std::vector<WORLD::Offer> offers;
    for (size_t j = 0; j < 9; ++j)
    {
      std::set<size_t> r{random() % 4, 4 + random() % 4};
      if (random() % 2)
        r.insert(8 + random() % 4);
      offers.push_back({{r.begin(), r.end()}, double(random() % 10)});
    }
    const auto optimum = [&](size_t excluded)
    {
      double best = 0;
      for (unsigned mask = 0; mask < 512; mask++)
      {
        if (mask & (1u << excluded))
          continue;
        double value = 0;
        std::set<size_t> used;
        bool valid = true;
        for (size_t j = 0; j < offers.size(); j++)
          if (mask & (1u << j))
          {
            value += offers[j].utility;
            for (auto r : offers[j].resources)
              valid &= used.insert(r).second;
          }
        if (valid)
          best = std::max(best, value);
      }
      return best;
    };
    const double exact = optimum(9);
    for (size_t budget : {0, 2, 10000})
    {
      const auto p = WORLD::Pack(offers, budget);
      EXPECT_LE(p.visits, budget);
      EXPECT_LE(p.utility, exact);
      EXPECT_GE(p.utility + p.gap + 1.e-8, exact);
      if (budget == 10000)
        EXPECT_DOUBLE_EQ(exact, p.utility);
      for (auto& c : p.choices)
      {
        const double gap = exact - optimum(c.index);
        EXPECT_LE(c.margin, gap + 1e-8);
        EXPECT_GE(c.upper + 1e-8, gap);
        if (budget == 10000)
          EXPECT_NEAR(c.margin, gap, 1e-8);
      }
    }
  }
}

Frame Example(const NeuralModel& model, int64_t ns, bool empty = false)
{
  Frame frame;
  auto& s = frame.source;
  s = {"desk",
       "desk_camera_optical_frame",
       ns,
       cv::Affine3d(cv::Matx33d(1, 0, 0, 0, 0, 1, 0, -1, 0), {0, -1, .5}),
       Covariance::eye() * 1.e-6,
       {600, 0, 320, 0, 600, 80, 0, 0, 1}};
  frame.mean = {80, 80, 80};
  if (!empty)
  {
    Observation v{s, {320, 280}, 14, 0, {2.25, 0, 0, 6.25}};
    v.features = {1.240911f, 0, 0, 13.321271f, 0, 4.806520f, .440506f, 13.171266f};
    v.score = model.Score({&v, 1}).value();
    frame.observations.push_back(v);
  }
  return frame;
}

TEST(WorldMemory, DistinctExposureRestartAndNegativeEvidence)
{
  std::ifstream f(CONE_MODEL_PATH);
  const auto model = NeuralModel::Load(f).value();
  World map;
  int64_t t = 1000000000;
  for (int j = 0; j < 5; ++j, t += 200000000)
  {
    auto frame = Example(model, t);
    ASSERT_TRUE(map.Push(frame, t));
    EXPECT_FALSE(map.Push(frame, t));
    map.Advance(t, model, nullptr);
  }
  ASSERT_EQ(map.Landmarks().size(), 1u);
  const auto l = map.Landmarks().front();
  EXPECT_EQ(l.history.state, WORLD::State::Confirmed);
  EXPECT_EQ(l.history.hits[0], 3u);
  map.Advance(t + 1500000000, model, nullptr);
  EXPECT_EQ(map.Landmarks().front().history.state, WORLD::State::Occluded);
  EXPECT_EQ(map.Landmarks().front().history.misses, 0u);
  t += 2000000000;
  for (int i = 0; i < 6; ++i, t += 200000000)
  {
    auto frame = Example(model, t);
    EXPECT_TRUE(map.Push(frame, t));
    map.Advance(t, model, nullptr);
  }
  ASSERT_EQ(map.Landmarks().size(), 1u);
  EXPECT_EQ(map.Landmarks().front().fix.id, l.fix.id);
  EXPECT_TRUE(map.Landmarks().front().history.unknown);
  const auto path = std::filesystem::temp_directory_path() /
                    ("oasis-cone-" + std::to_string(std::random_device{}()));
  Checkpoint(path, Publish(map, t, "test", "room"));
  World restored;
  EXPECT_FALSE(Restore(restored, path, "test", "other", t));
  EXPECT_FALSE(Restore(restored, path, "other", "room", t));
  ASSERT_TRUE(Restore(restored, path, "test", "room", t));
  World changed;
  ASSERT_TRUE(Restore(changed, path, "test", "room", t));
  auto first = Example(model, t, true);
  first.source.k(0, 0) += 1;
  ASSERT_TRUE(changed.Push(first, t));
  EXPECT_TRUE(changed.Landmarks().empty());
  std::filesystem::remove(path);
  ASSERT_EQ(restored.Landmarks().size(), 1u);
  EXPECT_TRUE(restored.Landmarks().front().history.restored);
  EXPECT_EQ(Publish(restored, t, "test", "room").landmarks.front().existence, 0.);
  EXPECT_EQ(restored.Landmarks().front().history.votes, 0u);
  for (int i = 0; i < 4; ++i, t += 200000000)
  {
    ASSERT_TRUE(restored.Push(Example(model, t), t));
    restored.Advance(t, model, nullptr);
  }
  EXPECT_FALSE(restored.Landmarks().front().history.restored);
  for (int i = 0; i < 105; ++i, t += 200000000)
  {
    auto frame = Example(model, t, true);
    frame.mean = {10, 5, 200};
    ASSERT_TRUE(restored.Push(frame, t));
    restored.Advance(t, model, nullptr);
  }
  EXPECT_EQ(restored.Landmarks().front().history.state, WORLD::State::Occluded);
  for (int i = 0; i < 8; ++i, t += 200000000)
  {
    ASSERT_TRUE(restored.Push(Example(model, t, true), t));
    restored.Advance(t, model, nullptr);
  }
  EXPECT_EQ(restored.Landmarks().front().history.state, WORLD::State::Removed);
  restored.Advance(t + 4000000000LL, model, nullptr);
  EXPECT_TRUE(restored.Landmarks().empty());
}

TEST(WorldMemory, PreviewDoesNotVote)
{
  std::ifstream input(CONE_MODEL_PATH);
  auto model = NeuralModel::Load(input).value();
  WORLD::Preview<Frame, 3> layer;
  World world;
  auto early = Example(model, 1000000000);
  early.source.independent = false;
  EXPECT_FALSE(world.Push(early, 1010000000));
  EXPECT_TRUE(layer.Put(0, 1000000000, 1100000000, early));
  EXPECT_NE(layer.At(0, 1080000000), nullptr);
  EXPECT_EQ(layer.At(0, 1120000000), nullptr);
  EXPECT_TRUE(layer.Put(0, 1200000000, 1300000000, Example(model, 1200000000)));
  EXPECT_FALSE(layer.Resolve(0, 1000000000, {}));
  EXPECT_NE(layer.At(0, 1250000000), nullptr);
  EXPECT_FALSE(layer.Resolve(0, 1000000000, Example(model, 1000000000)));
  auto exact = layer.Resolve(0, 1200000000, Example(model, 1200000000));
  ASSERT_TRUE(exact);
  EXPECT_EQ(layer.At(0, 1250000000), nullptr);
  EXPECT_FALSE(layer.Put(0, 1200000000, 1300000000, early));
  EXPECT_TRUE(world.Push(*exact, 1250000000));
  EXPECT_FALSE(layer.Resolve(0, 1200000000, *exact));
  world.Advance(1250000000, model, nullptr);
  EXPECT_TRUE(world.Landmarks().empty());
}

TEST(WorldMemory, TimersNeverTurnStaleMissesIntoRemoval)
{
  WORLD::History<3> h;
  h.last = 1000000000;
  h.votes = 2;
  h.state = WORLD::State::Confirmed;
  for (int i = 0; i < 6; ++i)
    h.Update(3500000000LL + i, false, true, false);
  h.Update(4500000000LL, false, false, false);
  EXPECT_EQ(h.state, WORLD::State::Occluded);
  EXPECT_TRUE(h.Expired(48000000000LL));
}

TEST(WorldMemory, ConditionalPoseAndChangingCalibration)
{
  std::ifstream input(CONE_MODEL_PATH);
  const auto model = NeuralModel::Load(input).value();
  World map;
  int64_t t = 1000000000;
  for (int i = 0; i < 6; ++i, t += 200000000)
  {
    ASSERT_TRUE(map.Push(Example(model, t), t));
    map.Advance(t, model, nullptr);
  }
  ASSERT_EQ(map.Landmarks().size(), 1u);
  auto invalid = Example(model, t, true);
  invalid.source.independent = false;
  EXPECT_FALSE(map.Push(invalid, t));
  auto changed = Example(model, t, true);
  changed.source.k(0, 0) += 1.;
  ASSERT_TRUE(map.Push(changed, t));
  map.Advance(t, model, nullptr);
  EXPECT_TRUE(map.Landmarks().empty());
}

TEST(WorldMemory, RejectBadCameraResetOnClockJump)
{
  std::ifstream f(CONE_MODEL_PATH);
  const auto model = NeuralModel::Load(f).value();
  auto frame = Example(model, 1000000000);
  World w;
  EXPECT_FALSE(w.Push(frame, 999999999));
  EXPECT_FALSE(w.Push(frame, 1500000001));
  auto bad = frame;
  bad.source.k(1, 1) = 0;
  EXPECT_FALSE(w.Push(bad, 1000000000));
  bad = frame;
  bad.source.covariance(1, 1) = NAN;
  EXPECT_FALSE(w.Push(bad, 1000000000));
  EXPECT_TRUE(w.Push(frame, 1100000000));
  w.Advance(1100000000, model, nullptr);
  EXPECT_FALSE(w.Push(Example(model, 990000000), 1100000000));
  w.Advance(500000000, model, nullptr);
  EXPECT_TRUE(w.Push(Example(model, 600000000), 620000000));
  EXPECT_TRUE(w.Landmarks().empty());
}

TEST(WorldMemory, RegistrationProjectionAndPermutation)
{
  std::ifstream file(CONE_MODEL_PATH), weights(CONE_MATCH_PATH);
  const auto net = NeuralModel::Load(file).value();
  auto head = Correspondence::Load(weights);
  ASSERT_TRUE(head);
  auto a = Example(net, 1000000000).observations.front(), b = a;
  b.source.camera = "falcon";
  b.source.pose.translation({.5, -1, .5});
  b.base.x -= 200;
  std::array<Observation, 2> views{a, b};
  auto ab = Associate(views, net, &*head);
  std::reverse(views.begin(), views.end());
  auto ba = Associate(views, net, &*head);
  ASSERT_EQ(ab.candidates.size(), 3u);
  ASSERT_EQ(ba.candidates.size(), 3u);
  EXPECT_NEAR(ab.candidates.back().match, ba.candidates.back().match, 1.e-4);
  EXPECT_GT(cv::trace(RegistrationNoise(a.source, {0, .5, 0})), 0.);
  views[0] = views[1];
  EXPECT_EQ(Associate(views, net, &*head).candidates.size(), 2u);
  std::istringstream corrupt("OASIS-MATCH-1 match-123456789abcdef0 nan");
  EXPECT_FALSE(Correspondence::Load(corrupt));
}
} // namespace
} // namespace OASIS::CONES
