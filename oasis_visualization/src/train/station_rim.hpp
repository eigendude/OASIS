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

#include <deque>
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
  // Exact image exposure on the ROS clock in nanoseconds
  int64_t ns{};
  // Independent support from the measured mount and rails
  Localization state{};
  // ROS time in ns of the checkerboard map and camera generation
  int64_t mapNs{}, generationNs{};
  // Identity of the mount interval within this camera generation
  int64_t mount{};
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
  return StationSupport{stamp,
                        conflict   ? Localization::Conflict
                        : measured ? Localization::Measured
                                   : Localization::Unavailable,
                        map, generation, mount};
}

// Camera, detector and evidence callbacks use independent queues. A
// missing reply may still arrive. Keep explicit rejection distinct from
// a missing reply, and never combine evidence across map replacements.
inline std::optional<Localization> StationSupportAt(const std::deque<StationSupport>& history,
                                                    int64_t ns,
                                                    int64_t mapNs)
{
  const StationSupport* first = nullptr;
  for (const auto& sample : history)
  {
    if (sample.ns != ns || sample.mapNs != mapNs)
      continue;
    if (sample.state == Localization::Conflict)
      return Localization::Conflict;
    if (first && (sample.state != first->state || sample.generationNs != first->generationNs ||
                  sample.mount != first->mount))
      return Localization::Conflict;
    first = &sample;
  }
  if (first)
    return first->state;
  return {};
}

// Only a valid exposure-specific measured pose can benefit from waiting
// for evidence. The worker limits the wait to its existing fit deadline.
inline bool AwaitStationEvidence(bool measured,
                                 bool predicted,
                                 bool board,
                                 std::optional<Localization> support)
{
  return !board || (!measured && !predicted) || (measured && !support);
}

// A scene time is the requested sample. Its last observation and the
// posterior's camera mask establish whether Station contributed now.
inline Localization StationLocation(int64_t ns,
                                    bool measuredMount,
                                    bool validScene,
                                    int64_t observedNs,
                                    int64_t trackNs,
                                    bool station,
                                    std::optional<Localization> support)
{
  if (support == Localization::Conflict)
    return Localization::Conflict;
  if (ns > 0 && measuredMount && validScene && observedNs == ns && trackNs == ns && station &&
      support == Localization::Measured)
    return Localization::Measured;
  return Localization::Unavailable;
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
  // The roof and end railings can extend beyond the identification
  // panel. Bound direct painting by the actual mask and brush radius.
  // The association age label can extend farther, so keep its full canvas.
  const auto bounds = state == Outline::Prediction
                          ? cv::Rect({}, image.size())
                          : RimBounds(cv::boundingRect(sight.silhouette), image.size());
  const auto body = sight.silhouette(bounds);
  cv::Mat rim;
  cv::dilate(body, rim, RimBrush());
  cv::subtract(rim, body, rim);
  auto canvas = image(bounds);
  PaintStationRim(canvas, rim, state, exposure - sight.observedNs);
}
// Preserve the existing four-fifths panel gate. A hollow projection or
// a much larger one can pass it despite disagreeing with the visible body.
// Also require four-fifths of the measured area and a majority of the
// projected area to coincide, allowing for unseen wheels and fittings.
inline bool StationAgreement(const StationSight& sight, const cv::Mat& projection)
{
  if (projection.type() != CV_8UC1 || projection.empty() ||
      projection.size() != sight.silhouette.size() || sight.panel.empty())
    return false;
  const auto overlap = (cv::boundingRect(projection) & sight.panel).area();
  if (overlap <= .80 * sight.panel.area())
    return false;
  const int common = cv::countNonZero((projection != 0) & (sight.silhouette != 0));
  return common > .80 * cv::countNonZero(sight.silhouette) &&
         common > .50 * cv::countNonZero(projection);
}

// Projection corroborates the colour. Always draw the current visible
// outline so changing scene availability cannot move it or fill an occlusion.
inline Outline DrawStationSight(cv::Mat& image,
                                const StationSight& sight,
                                int64_t exposure,
                                Localization location,
                                const cv::Mat& projection)
{
  if (Interpret(sight, exposure, location) == Outline::Localized &&
      !StationAgreement(sight, projection))
    location = Localization::Conflict;
  PaintImageSight(image, sight, exposure, location);
  return Interpret(sight, exposure, location);
}
} // namespace OASIS::TRAIN
