/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "station_diagnosis.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>

namespace OASIS::TRAIN
{
std::optional<StationDetail> ReadStationDetail(const std::string& raw)
{
  // Keep the release parser as the only source of HUD eligibility.
  const auto support = ReadStationSupport(raw);
  if (!support)
    return {};
  StationDetail d;
  d.support = *support;
  std::istringstream input(raw);
  std::string token;
  for (int i = 0; i < 7; ++i)
    input >> token;
  int changing, corners, width, height, confirmed;
  int64_t refined;
  if (!(input >> changing >> d.mode >> corners >> d.observed >> refined >> d.survey >> width >>
        height))
    return {};
  d.changing = changing != 0;
  d.validLens = true;
  for (double& value : d.lens)
  {
    if (!(input >> token))
      return {};
    const auto end = token.data() + token.size();
    const auto r = std::from_chars(token.data(), end, value);
    d.validLens &= r.ec == std::errc{} && r.ptr == end && std::isfinite(value);
  }
  if (!(input >> d.rail))
    return {};
  // Endpoints may be nan when a head is missing
  for (int i = 0; i < 4; ++i)
    input >> token;
  if (!(input >> confirmed))
    return {};
  d.confirmed = confirmed != 0;
  return d;
}

std::vector<std::string> StationReasons(const StationChecks& c,
                                        const std::optional<StationDetail>& detail)
{
  std::vector<std::string> reasons;
  auto add = [&](const char* code)
  {
    if (std::find(reasons.begin(), reasons.end(), code) == reasons.end())
      reasons.emplace_back(code);
  };
  if (c.conflictingCopies || c.summary == Localization::Conflict || c.agreement == false)
    add("localization_conflict");
  if (!detail)
  {
    if (!c.summary)
      add("missing_evidence");
    else if (c.summary == Localization::Unavailable)
      add("support_unavailable_unresolved");
  }
  else
  {
    const auto& d = *detail;
    const auto& s = d.support;
    if (s.ns != c.exposure || d.observed != s.ns)
      add("stale_observation");
    if ((c.map && c.map != s.mapNs) || (c.generation && c.generation != s.generationNs) ||
        (c.mount && c.mount != s.mount))
      add("epoch_mismatch");
    if (d.survey == "unknown" || (!c.survey.empty() && d.survey != c.survey))
      add("incorrect_survey_identity");
    if (d.rail == "insufficient")
      add("insufficient_visible_railway");
    else if (d.rail == "displaced")
      add("railway_displacement");
    else if (d.rail == "conflict")
      add("localization_conflict");
    else if (d.rail != "normal_only")
      add("unknown_rail_status");
    if (d.changing || d.mode == "rejected")
      add("localization_conflict");
    if (d.mode != "full" && d.mode != "partial")
      add("no_measured_mount");
    if (!d.validLens)
      add("calibration_disagreement");
    if (c.lens)
    {
      // Match OpticalInput's absolute K and distortion norm tolerances
      double k = 0, distortion = 0;
      for (size_t i = 0; i < d.lens.size(); ++i)
      {
        const double error = d.lens[i] - (*c.lens)[i];
        (i < 9 ? k : distortion) += error * error;
      }
      if (!(std::sqrt(k) <= .1 && std::sqrt(distortion) <= .0001))
        add("calibration_disagreement");
    }
  }
  if (c.calibrationConflict)
    add("calibration_disagreement");
  if (c.measured == false)
    add("no_measured_mount");
  if (c.poseUsable == false)
    add("camera_pose_uncertainty");
  if (c.scene == false)
    add("invalid_scene");
  if (c.contributed == false)
    add("no_station_contribution");
  if (c.geometry == false)
    add("unsupported_vehicle_geometry");
  if (c.observation && *c.observation != c.exposure)
    add("stale_observation");
  if (c.track && *c.track != c.exposure)
    add("stale_track");
  return reasons;
}
} // namespace OASIS::TRAIN
