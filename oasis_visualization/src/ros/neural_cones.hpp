/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "cone_messages.hpp"
#include "cones/neural.hpp"

#include <oasis_msgs/msg/neural_cone_array.hpp>

namespace OASIS::CONES
{
using NeuralBatch = oasis_msgs::msg::NeuralConeArray;

inline void Append(NeuralBatch& batch, const Fix& fix, float score)
{
  auto& cone = batch.cones.emplace_back();
  cone.fix = Encode(fix, true);
  cone.fix.unresolved.emplace_back("uncalibrated neural classification");
  cone.logit = score;
  for (const auto& v : fix.views)
    cone.features.insert(cone.features.end(), v.features.begin(), v.features.end());
}

// Reject a broken batch atomically. Only a genuine empty exposure should
// count as negative evidence against all of this camera's existing tracks.
inline bool Decode(std::vector<Observation>& views,
                   const NeuralModel& net,
                   const NeuralBatch& b,
                   const std::string& camera,
                   int64_t now)
{
  if (b.model_id != net.Id() || b.header.frame_id != TRAIN::BASE_FRAME || b.header.stamp.sec < 0 ||
      b.header.stamp.nanosec >= 1000000000 || b.cones.size() > 48)
    return false;
  const auto ns = rclcpp::Time(b.header.stamp).nanoseconds();
  // As for the HUD map, admit exposures at most half a second old
  if (ns <= 0 || ns > now || now - ns > 500000000)
    return false;
  for (const auto& cone : b.cones)
  {
    if (cone.fix.observations.size() != 1 || cone.fix.height_m != HEIGHT || !cone.fix.tabletop ||
        cone.fix.id != 0)
      return false;
    auto v = Read(cone.fix.observations.front());
    if (!v || v->source.camera != camera || v->source.ns != ns || v->height < 9 || v->height > 80 ||
        cone.features.size() != v->features.size() || cone.logit != v->score || !Locate({*v}))
      return false;
    std::copy(cone.features.begin(), cone.features.end(), v->features.begin());
    const auto score = net.Score({&*v, 1});
    // Tolerate small differences in fused multiply-add between hosts
    if (!score || cone.logit < 0 || std::abs(*score - cone.logit) > 1.e-3)
      return false;
    views.push_back(*v);
  }
  return true;
}

inline bool Ingest(
    Map& map, const NeuralModel& net, const NeuralBatch& b, const std::string& camera, int64_t now)
{
  std::vector<Observation> views;
  if (!Decode(views, net, b, camera, now))
    return false;
  map.Update(camera, rclcpp::Time(b.header.stamp).nanoseconds(), std::move(views));
  return true;
}
} // namespace OASIS::CONES
