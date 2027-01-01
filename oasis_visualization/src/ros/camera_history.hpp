/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "landmarks.hpp"
#include "localization/exposure.hpp"
#include "localization/station_policy.hpp"
#include "train/registration.hpp"

#include <deque>

#include <oasis_room_msgs/srv/cameras_at.hpp>
#include <rclcpp/time.hpp>

namespace OASIS::ROOM
{
using State = oasis_room_msgs::msg::CameraState;
using Cameras = oasis_room_msgs::srv::CamerasAt;
using Stamp = builtin_interfaces::msg::Time;
inline constexpr std::array NAMES{"hallway", "falcon", "desk", "satellite", "station"};

inline int64_t Ns(const Stamp& stamp)
{
  if (stamp.sec < 0 || stamp.nanosec >= 1'000'000'000)
    return -1;
  return int64_t(stamp.sec) * 1'000'000'000 + stamp.nanosec;
}

// A single causal lookup for the authoritative snapshot and its subscribers.
// The newest packet wins even when it explicitly withdraws the camera.
class History
{
public:
  void Map(const Stamp& revision)
  {
    if (revision != m_revision)
    {
      Clear();
      m_revision = revision;
    }
  }

  void Clear()
  {
    m_rows.clear();
    m_denied.clear();
  }

  // A later timeout cannot undo an explicit denial at this exposure
  void Denied(const TRAIN::Query::Response& scene)
  {
    const auto t = Ns(scene.header.stamp);
    if (!scene.hallway_valid)
      m_denied["hallway"] = std::max(m_denied["hallway"], t);
    if (!scene.falcon_valid)
      m_denied["falcon"] = std::max(m_denied["falcon"], t);
  }

  bool Add(State row)
  {
    const auto t = Ns(row.header.stamp), generation = Ns(row.generation),
               revision = Ns(row.map_revision);
    if (row.map_revision != m_revision || revision <= 0 || generation < revision ||
        t < generation || row.header.frame_id != TRAIN::BASE_FRAME || Ns(row.published) < t ||
        Ns(row.received) <= 0 || std::find(NAMES.begin(), NAMES.end(), row.camera) == NAMES.end())
      return false;
    auto& rows = m_rows[row.camera];
    if (!rows.empty())
    {
      if (generation < Ns(rows.back().generation) || t <= Ns(rows.back().header.stamp))
        return false;
      if (generation != Ns(rows.back().generation))
        rows.clear();
    }
    if (!Supported(row))
      Withdraw(row);
    rows.push_back(std::move(row));
    // Eight seconds of exposure history at 30 Hz, plus a delivery margin
    while (rows.size() > 256 || t - Ns(rows.front().header.stamp) > 8'000'000'000LL)
      rows.pop_front();
    return true;
  }

  // A grid annotation can withdraw rail support but cannot move the
  // measured mount. An explicit MP withdrawal closes that exposure.
  bool Annotate(const State& evidence)
  {
    if (evidence.camera != "station" || evidence.header.frame_id != TRAIN::BASE_FRAME)
      return false;
    auto& rows = m_rows["station"];
    for (auto it = rows.rbegin(); it != rows.rend(); ++it)
      if (it->header.stamp == evidence.header.stamp && it->map_revision == evidence.map_revision &&
          it->generation == evidence.generation)
      {
        // Room subscribers may see the same exposure twice. A new
        // pose or explicit denial is not merely a grid annotation.
        if (it->status == State::MOUNT &&
            (evidence.status != State::MOUNT || evidence.received != it->received ||
             evidence.observation != it->observation || evidence.pose != it->pose ||
             evidence.valid_until != it->valid_until || evidence.published != it->published))
          Withdraw(*it);
        if (it->status == State::PREDICTED && evidence.status == State::UNAVAILABLE)
          Withdraw(*it);
        it->station_grid = evidence.station_grid;
        it->station_received = evidence.station_received;
        it->station_evidence = evidence.station_evidence;
        // A late, validated correction from MP can release the withheld
        // packet at this same exposure, with its original deadline
        if (it->status == State::UNAVAILABLE && evidence.status == State::PREDICTED &&
            evidence.station_grid == State::GRID_ALIGNED && evidence.received == it->received &&
            it->observation == evidence.observation && it->published == evidence.published &&
            Ns(it->observation) < Ns(it->header.stamp) && Supported(evidence))
          *it = evidence;
        return true;
      }
    return false;
  }

  State At(const std::string& name, int64_t ns) const
  {
    State missing;
    missing.camera = name;
    missing.map_revision = m_revision;
    missing.header.frame_id = TRAIN::BASE_FRAME;
    auto slot = m_rows.find(name);
    if (slot == m_rows.end())
      return missing;
    const auto& rows = slot->second;
    auto it = std::upper_bound(rows.begin(), rows.end(), ns, [](int64_t t, const State& row)
                               { return t < Ns(row.header.stamp); });
    if (it == rows.begin())
      return missing;
    auto row = *std::prev(it);
    const auto barrier = m_denied.find(name);
    if (barrier != m_denied.end() && ns >= barrier->second &&
        Ns(row.header.stamp) <= barrier->second)
      return missing;
    const auto t = Ns(row.header.stamp);
    bool available = row.status != State::UNAVAILABLE && ns <= Ns(row.valid_until);
    if (name == "station")
    {
      using namespace LOCALIZATION;
      const auto origin = row.status == State::MOUNT ? StationPose::Measured : StationPose::Rail;
      const auto grid = row.station_grid == State::GRID_ALIGNED    ? Grid::Aligned
                        : row.station_grid == State::GRID_CONFLICT ? Grid::Conflict
                                                                   : Grid::Unknown;
      available = StationAt({origin, grid, t, Ns(row.observation), Ns(row.valid_until), !available},
                            ns) != StationPose::Absent;
    }
    if (!available)
    {
      Withdraw(row);
      return row;
    }
    if (ns > t)
    {
      // Add only the incremental squared displacement since the packet.
      // The localizer already expanded a hold from its visual origin.
      const auto age = t - Ns(row.observation);
      const auto dt = ns - t;
      auto camera = LOCALIZATION::Read(row.pose);
      LOCALIZATION::ExposureHistory::Expand(
          camera, int64_t(std::ceil(std::sqrt(double(dt) * (dt + 2 * age)))),
          name == "desk" || name == "satellite");
      row.pose = LOCALIZATION::Message(camera);
      if (row.status != State::STATIONARY)
        row.status = State::PREDICTED;
    }
    return row;
  }

  Cameras::Response Snapshot(const Stamp& exposure) const
  {
    Cameras::Response result;
    result.header.frame_id = TRAIN::BASE_FRAME;
    result.header.stamp = exposure;
    result.map_revision = m_revision;
    for (size_t i = 0; i < NAMES.size(); ++i)
      result.cameras[i] = At(NAMES[i], Ns(exposure));
    return result;
  }

  void Apply(TRAIN::Query::Response& scene) const
  {
    auto t = Ns(scene.header.stamp);
    const auto fill = [&](const char* name, auto& pose, auto& observed)
    {
      const auto row = At(name, t);
      pose = row.pose;
      observed.frame_id = TRAIN::BASE_FRAME;
      observed.stamp = row.observation;
      return row.status != State::UNAVAILABLE;
    };
    scene.hallway_valid = fill("hallway", scene.hallway, scene.hallway_observation);
    scene.falcon_valid = fill("falcon", scene.falcon, scene.falcon_observation);
    scene.station = At("station", t).pose;
  }

  static void Withdraw(State& row)
  {
    row.status = State::UNAVAILABLE;
    row.pose = TRAIN::Pose{};
    row.valid_until = Stamp{};
  }

private:
  static bool Supported(const State& row)
  {
    const auto t = Ns(row.header.stamp), source = Ns(row.observation), imu = Ns(row.inertial),
               end = Ns(row.valid_until);
    const auto coverage =
        LOCALIZATION::ProjectionCoverage(row.camera, row.status == State::MEASURED);
    if (source < Ns(row.generation) || source > t || end < t || end > t + coverage ||
        !LOCALIZATION::ReadPose(row.pose.pose) ||
        !TRAIN::ValidCovariance(LOCALIZATION::Cov(row.pose.covariance.data())))
      return false;
    if (row.status == State::STATIONARY)
      return (row.camera == "hallway" || row.camera == "falcon") && imu > 0 && imu <= t &&
             end <= imu + (row.camera == "hallway" ? 200'000'000 : coverage);
    if (row.status == State::PREDICTED)
      return end <= source + coverage;
    return source == t && row.status == (row.camera == "station" ? State::MOUNT : State::MEASURED);
  }

  std::map<std::string, int64_t> m_denied;
  Stamp m_revision;
  std::map<std::string, std::deque<State>> m_rows;
};
} // namespace OASIS::ROOM
