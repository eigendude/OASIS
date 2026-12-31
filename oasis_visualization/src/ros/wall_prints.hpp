/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "train/hallway_orbit.hpp"

#include <nlohmann/json.hpp>
#include <std_msgs/msg/string.hpp>

namespace OASIS::TRAIN
{
// Diagnostic for the completed virtual frame. A zero observation means
// that only the orbit launch transform was available to the renderer.
inline std_msgs::msg::String WallPrintTrace(int64_t exposure,
                                            int64_t observation,
                                            const OrbitPrints& orbit)
{
  using Json = nlohmann::json;
  Json prints = Json::array();
  for (const auto& tag : orbit.prints)
  {
    if (tag.info.surface != "W0" && !tag.info.television)
      continue;
    const char* state = "optical";
    if (!tag.info.valid)
      state = "invalid";
    else if (tag.info.television)
      state = "tv";
    else if (tag.attached)
      state = "attached";
    else if (!observation)
      state = "no_pose";
    else if (!orbit.metric)
      state = "no_metric";

    Json corners = Json::array();
    if (tag.info.valid)
      for (const auto& point : tag.points)
        corners.push_back(point.val);
    prints.push_back({{"family", tag.info.family},
                      {"id", tag.info.id},
                      {"state", state},
                      {"wall_pixels", tag.wallPixels},
                      {"corners_t0_m", std::move(corners)}});
  }
  std_msgs::msg::String result;
  result.data = Json{{"exposure_ns", exposure},
                     {"observation_ns", observation},
                     {"seconds", orbit.seconds},
                     {"metric", orbit.metric},
                     {"source_from_t0", orbit.sourceFromT0.matrix.val},
                     {"prints", std::move(prints)}}
                    .dump();
  return result;
}
} // namespace OASIS::TRAIN
