/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "camera_history.hpp"
#include "train/station_diagnosis.hpp"

namespace OASIS::ROOM
{
// Consume the exact world_camera result already relayed for the scene.
// A second delivery is not a second measurement. A prediction cannot
// replace a missing exact measurement or grant train support.
enum class StationDisplay
{
  Missing,
  Direct,
  Relayed,
  AlignedPrediction,
  Withdrawn,
  Conflict,
  VerifiedProjection
};

inline StationDisplay SelectStationDisplay(const State& row,
                                           int64_t ns,
                                           int64_t map,
                                           const TRAIN::Pose* direct,
                                           bool predicted,
                                           std::optional<TRAIN::Localization> support,
                                           const std::optional<TRAIN::StationDetail>& packet)
{
  using D = StationDisplay;
  // History validates the envelope on arrival. A previous held row
  // is never a second way to declare an exact measured mount.
  const auto stamp = Ns(row.header.stamp);
  if (ns <= 0 || map <= 0)
    return D::Missing;
  if (direct && predicted)
    return D::Conflict;
  if (packet && (packet->support.mapNs != map || packet->support.ns != ns ||
                 packet->support.generationNs < map || packet->support.generationNs > ns ||
                 packet->changing || packet->mode == "rejected" || packet->mode == "missing" ||
                 (support && *support != packet->support.state)))
    return D::Conflict;
  if (stamp != ns)
    return direct && !predicted && stamp < ns ? D::Direct : D::Missing;
  if (row.camera != "station" || row.header.frame_id != TRAIN::BASE_FRAME ||
      Ns(row.map_revision) != map || Ns(row.generation) < map || Ns(row.generation) > ns ||
      (packet && packet->support.generationNs != Ns(row.generation)))
    return D::Conflict;
  const auto observed = Ns(row.observation);
  if (row.status == State::UNAVAILABLE || Ns(row.valid_until) < ns ||
      observed < Ns(row.generation) || observed > ns ||
      Ns(row.valid_until) - observed > LOCALIZATION::ProjectionCoverage("station", false) ||
      !LOCALIZATION::ReadPose(row.pose.pose) ||
      !TRAIN::ValidCovariance(LOCALIZATION::Cov(row.pose.covariance.data())))
    return D::Withdrawn;
  if (direct)
  {
    // Registered() is published directly and via Read/Message. Allow
    // only double-precision roundoff and quaternion sign, never a blend.
    const auto a = LOCALIZATION::ReadPose(direct->pose);
    const auto b = LOCALIZATION::ReadPose(row.pose.pose);
    const auto cov = LOCALIZATION::Cov(direct->covariance.data());
    if (row.status != State::MOUNT || observed != ns || !a || !b || !TRAIN::ValidCovariance(cov) ||
        cv::norm(a->matrix - b->matrix, cv::NORM_INF) > 1e-10 ||
        cv::norm(cov - LOCALIZATION::Cov(row.pose.covariance.data()), cv::NORM_INF) > 1e-10)
      return D::Conflict;
    return D::Direct;
  }
  if (!support || *support == TRAIN::Localization::Conflict || !packet || !packet->validLens)
    return D::Missing;
  if (row.status == State::MOUNT && Ns(row.observation) == ns && packet->observed == ns &&
      (packet->mode == "partial" || packet->mode == "full"))
    return predicted ? D::Conflict : D::Relayed;
  if (row.status == State::PREDICTED && predicted && row.station_grid == State::GRID_ALIGNED &&
      packet->mode == "predicted" && packet->observed == Ns(row.observation) &&
      packet->rail == "normal_only")
    return D::AlignedPrediction;
  return D::Missing;
}

// A display route does not confer physical eligibility. Validate the
// original evidence against the exact exposure and the installed scene.
// Never upgrade a historical summary or an as-yet unpaired raw record.
inline std::optional<TRAIN::Localization> CheckedStationSupport(
    const TRAIN::StationChecks& expected, const std::optional<TRAIN::StationDetail>& packet)
{
  using L = TRAIN::Localization;
  if (expected.conflictingCopies || expected.summary == L::Conflict ||
      (packet && packet->support.state == L::Conflict))
    return L::Conflict;
  if (expected.summary != L::Measured)
    return expected.summary;
  if (!packet || packet->support.state != L::Measured || expected.exposure <= 0 ||
      expected.map <= 0 || packet->support.generationNs < expected.map ||
      packet->support.generationNs > expected.exposure || !expected.lens ||
      expected.survey.empty() || expected.survey == "unknown")
    return L::Unavailable;
  return TRAIN::StationReasons(expected, packet).empty() ? L::Measured : L::Conflict;
}
} // namespace OASIS::ROOM
