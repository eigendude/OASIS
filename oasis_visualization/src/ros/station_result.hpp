/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "train/station_shadow.hpp"

#include <cmath>

#include <oasis_msgs/msg/optical_measurement.hpp>

namespace OASIS::ROOM
{
// A decoded result must come from the independently pinned MP worker.
// It carries the video writer in publisher_id and the original hardware
// key. It has its own digest, never a fictitious Station parent revision.
using StationResult = oasis_msgs::msg::OpticalMeasurement;
inline std::optional<TRAIN::StationImage> ReadStationResult(
    const StationResult& p,
    const TRAIN::StationBinding& b,
    const TRAIN::StationFrame& key,
    const LOCALIZATION::StationSupport& camera,
    int64_t receipt)
{
  if (p.version != StationResult::VERSION || p.native || p.source_bit != StationResult::STATION ||
      p.generation != b.camera.generation || p.calibration != b.camera.calibration ||
      p.publisher_id != b.videoWriter || p.clock_id != b.clock || p.track_sha256 != b.survey ||
      p.detector != "StationSearch/1" || p.registration_id != b.origin || b.origin.empty() ||
      b.model.empty() || p.registration_source != "independent/" + b.model || p.revision != 1 ||
      !p.parent.empty() || p.digest.size() != 64 ||
      p.digest.find_first_not_of("0123456789abcdef") != std::string::npos ||
      key.session != b.session || p.exposure_ns != key.exposure ||
      p.frame_sequence != key.sequence || p.sensor_ns != key.sensor || p.exposure_ns <= 0 ||
      p.done_ns < p.exposure_ns || p.published_ns < p.done_ns || p.published_ns > receipt ||
      receipt - p.exposure_ns > 3000000000LL || !p.corridor.empty() || p.quantized)
    return {};

  TRAIN::StationImage out;
  out.frame = key;
  out.stamp = p.exposure_ns;
  out.writer = p.publisher_id;
  out.digest = p.digest;
  out.camera = camera;
  auto& e = out.event;
  e.ns = p.exposure_ns;
  e.source = 1;
  e.done = p.done_ns;
  e.receipt = e.ready = receipt;
  // REJECTED on this stream denotes an explicit contradiction. Ordinary
  // missing frames and unregistered results cannot supply an exact miss.
  if (p.status == StationResult::REJECTED)
  {
    if (!p.candidates.empty())
      return {};
    out.finding = TRAIN::StationFinding::Disputed;
    return out;
  }
  if (!p.continuous || !p.registered || p.registration_age_ns != 0 || !p.supported ||
      p.aperture_ns <= 0 || !(p.timing_sd_ns >= 0) || !std::isfinite(p.timing_sd_ns))
    return out;
  const bool miss = p.status == StationResult::MISS;
  if ((!miss && p.status != StationResult::OBSERVED && p.status != StationResult::AMBIGUOUS) ||
      miss != p.candidates.empty() || p.candidates.size() > e.peaks.size() ||
      (p.status == StationResult::AMBIGUOUS) != (p.candidates.size() == 2))
    return {};
  for (const auto& c : p.candidates)
  {
    if (!(c.variance_m2 > 0 && c.scale_m > 0 && c.shared_m >= 0 && c.support > 0 &&
          c.support <= 1) ||
        !std::isfinite(c.s_m) || !std::isfinite(c.score) || !std::isfinite(c.scale_m) ||
        !std::isfinite(c.variance_m2) || !std::isfinite(c.shared_m) || c.common_id != b.model)
      return {};
    e.peaks[e.count++] = {c.s_m, std::max(c.scale_m, std::sqrt(c.variance_m2)), c.score, c.shared_m,
                          c.support};
  }
  // The pinned independent registration contract requires a complete
  // prior-free search with current rail support before setting supported.
  out.rail = out.model = out.fullSearch = true;
  out.finding = miss ? TRAIN::StationFinding::VisibleMiss : TRAIN::StationFinding::Measured;
  return out;
}
} // namespace OASIS::ROOM
