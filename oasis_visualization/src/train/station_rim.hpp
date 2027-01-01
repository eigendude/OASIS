/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "boxcar_rim.hpp"
#include "station_sight.hpp"

#include <optional>
#include <sstream>
#include <string>

namespace OASIS::TRAIN
{
enum class Localization
{
  Unavailable,
  Measured,
  Conflict,
  Absent
};
// Existing world_camera v1 diagnostics, exact stamp only. Missing
// support is distinct from an explicit rejected fix or displaced rails.
struct StationSupport
{
  int64_t ns{};
  Localization state{};
};

inline std::optional<StationSupport> ReadStationSupport(const std::string& value)
{
  std::istringstream input(value);
  std::string format, mode, survey, rail, token;
  int64_t stamp, entry, sent, generation, map, mount, observed, refined;
  int changing, corners, width, height, confirmed;
  if (!(input >> format >> stamp >> entry >> sent >> generation >> map >> mount >> changing >>
        mode >> corners >> observed >> refined >> survey >> width >> height) ||
      format != "v1" || stamp <= 0 || width != 640 || height != 480)
    return {};
  for (int i = 0; i < 14; i++)
    if (!(input >> token))
      return {};
  if (!(input >> rail))
    return {};
  for (int i = 0; i < 4; i++)
    if (!(input >> token))
      return {};
  if (!(input >> confirmed) || input >> token)
    return {};
  const bool conflict = changing || mode == "rejected" || rail == "conflict" || rail == "displaced";
  const bool measured = (mode == "full" || mode == "partial") && observed == stamp &&
                        rail == "normal_only" && survey != "unknown";
  return StationSupport{stamp, conflict   ? Localization::Conflict
                               : measured ? Localization::Measured
                                          : Localization::Unavailable};
}

enum class Outline
{
  None,
  Localized,
  Image,
  Prediction,
  Conflict
};

inline Outline Interpret(const StationSight& s, int64_t exposure, Localization location)
{
  if (exposure <= 0 || s.exposureNs != exposure || location == Localization::Absent ||
      s.silhouette.empty() || s.observedNs <= 0)
    return Outline::None;
  if (s.kind == Sight::Associated)
    return location != Localization::Conflict && s.observedNs < exposure &&
                   exposure - s.observedNs <= 135000000
               ? Outline::Prediction
               : Outline::None;
  if (s.kind != Sight::Direct || s.observedNs != exposure)
    return Outline::None;
  switch (location)
  {
    case Localization::Measured:
      return s.endOnly ? Outline::Image : Outline::Localized;
    case Localization::Conflict:
      return Outline::Conflict;
    default:
      return Outline::Image;
  }
}

inline void PaintStationRim(cv::Mat& image, const cv::Mat& rim, Outline state, int64_t ageNs)
{
  if (state == Outline::None)
    return;
  const cv::Scalar yellow(0, 214, 255);
  if (state != Outline::Prediction)
  {
    image.setTo(state == Outline::Localized  ? cv::Scalar(118, 230, 0)
                : state == Outline::Conflict ? cv::Scalar(48, 59, 255)
                                             : yellow,
                rim);
    return;
  }
  // Dashed orange and a rounded age distinguish association from detection
  const cv::Scalar orange(0, 145, 255);
  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(rim, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);
  for (const auto& path : contours)
  {
    if (path.empty())
      continue;
    for (size_t i = 0; i < path.size(); i++)
      if (i % 19 < 11)
        cv::circle(image, path[i], 2, orange, cv::FILLED);
  }
  const auto box = cv::boundingRect(rim);
  if (!box.empty())
    cv::putText(image, std::to_string((ageNs + 999999) / 1000000) + " ms",
                {std::min(box.x, image.cols - 56), std::max(13, box.y - 5)},
                cv::FONT_HERSHEY_SIMPLEX, .36, orange, 1, cv::LINE_AA);
}

inline void PaintImageSight(cv::Mat& image,
                            const StationSight& sight,
                            int64_t exposure,
                            Localization location)
{
  const auto state = Interpret(sight, exposure, location);
  if (state == Outline::None || sight.silhouette.size() != image.size())
    return;
  cv::Mat rim;
  cv::dilate(sight.silhouette, rim, RimBrush());
  cv::subtract(rim, sight.silhouette, rim);
  PaintStationRim(image, rim, state, exposure - sight.observedNs);
}
// A pose by itself says nothing about the visible vehicle. Keep the
// original mesh perimeter if consistent. Never paint it across a detection
// elsewhere or carry a stale world location into the next image.
inline void DrawStationSight(cv::Mat& image,
                             StationSight sight,
                             int64_t exposure,
                             Localization location,
                             const cv::Mat& projection)
{
  if (Interpret(sight, exposure, location) == Outline::None)
    return;
  if (sight.endOnly)
  {
    PaintImageSight(image, sight, exposure, location);
    return;
  }
  if (!projection.empty() && projection.size() == image.size())
  {
    const auto overlap = (cv::boundingRect(projection) & sight.panel).area();
    if (overlap > .80 * sight.panel.area())
      sight.silhouette = projection;
    else if (location == Localization::Measured)
      location = Localization::Conflict;
  }
  else if (location == Localization::Measured)
    location = Localization::Conflict;
  PaintImageSight(image, sight, exposure, location);
}
} // namespace OASIS::TRAIN
