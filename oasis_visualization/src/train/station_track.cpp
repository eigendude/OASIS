/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "station_track.hpp"

#include <fstream>

#include <nlohmann/json.hpp>

namespace OASIS::TRAIN
{
StationBinding LoadStationBinding(const std::string& path)
{
  const auto j = nlohmann::json::parse(std::ifstream(path));
  StationBinding b;
  b.session = j.at("session");
  b.camera = {j.at("generation"), j.at("calibration"), j.at("writer")};
  b.clock = j.at("clock");
  b.detector = j.at("detector");
  b.videoWriter = j.at("video_writer");
  b.lens = j.at("lens");
  b.crop = j.at("crop");
  b.pixels = j.at("pixels");
  b.survey = j.at("survey");
  b.map = j.at("map");
  b.room = j.at("room");
  b.mount = j.at("mount");
  b.stock = j.at("stock");
  b.model = j.at("model");
  b.origin = j.at("origin");
  return b;
}

StationTrack::StationTrack(StationBinding b, const std::string& survey)
{
  // Reuse the independent adapter's complete binding validation.
  if (b.replay || b.origin.empty() || b.model.empty() || b.survey != survey)
    throw std::invalid_argument("Unqualified live Station binding");
  ValidateStationBinding(b);
  m_binding = std::move(b);
}

void StationTrack::Remove(OpticalHistory& history, int64_t ns, Row& row)
{
  if (row.preview && history.Retract(ns, 1))
    ++m_version;
  row.preview = false;
}
void StationTrack::Reset(OpticalHistory& history)
{
  for (auto& [t, row] : m_rows)
    Remove(history, t, row);
  m_rows.clear();
  m_binding.reset();
}
void StationTrack::Advance(OpticalHistory& history, int64_t wall, int64_t steady)
{
  if (!m_binding)
    return;
  if (steady < m_steady || wall < m_wall || steady <= 0 || wall <= 0)
    return Reset(history);
  m_wall = wall;
  m_steady = steady;
  for (auto& [t, row] : m_rows)
    if (row.preview && (steady > row.deadline || wall - t > 250000000))
      Remove(history, t, row);
  while (!m_rows.empty() && wall - m_rows.begin()->first > 3000000000LL)
    m_rows.erase(m_rows.begin());
}
size_t StationTrack::Pending() const
{
  return std::ranges::count_if(m_rows, [](const auto& pair) { return pair.second.preview; });
}

void StationTrack::Camera(
    OpticalHistory& history, int64_t map, int64_t generation, int64_t exposure, bool denied)
{
  if (!m_binding)
    return;
  if (m_binding->map != std::to_string(map) || generation <= 0 ||
      m_binding->room != uint64_t(generation))
    return Reset(history);
  if (denied && exposure > 0)
  {
    if (!m_rows.contains(exposure) && m_rows.size() >= 512)
      return Reset(history);
    auto& row = m_rows[exposure];
    Remove(history, exposure, row);
    row.closed = true;
  }
}
void StationTrack::Exact(int64_t ns)
{
  auto it = m_rows.find(ns);
  if (it != m_rows.end())
  {
    if (it->second.preview)
      ++m_version;
    it->second.preview = false;
    it->second.closed = true;
  }
}

std::string StationTrack::Contact(OpticalHistory& history,
                                  std::string_view bytes,
                                  const std::string& writer,
                                  int64_t wall,
                                  int64_t steady,
                                  int64_t map)
{
  m_exposure = 0;
  Advance(history, wall, steady);
  if (!m_binding)
    return "unbound";
  const auto& b = *m_binding;
  if (b.map != std::to_string(map) || writer != b.camera.publisher)
  {
    Reset(history);
    return "identity";
  }
  StationRecord packet;
  try
  {
    packet = ReadStationRecord(bytes, writer, wall, b);
  }
  catch (const std::exception&)
  {
    Reset(history);
    return "invalid";
  }
  const auto& u = packet.row;
  auto& e = packet.row.event;
  const auto ns = e.ns;
  m_exposure = ns;
  if (u.epoch != b.camera || packet.detector != b.detector)
  {
    Reset(history);
    return "epoch";
  }
  if (ns < map || ns > wall || wall - ns > 3000000000LL || u.sensorNs <= 0)
    return "stale";
  if (!m_rows.contains(ns) && m_rows.size() >= 512)
    return "capacity";
  // A second timestamp cannot reuse a sensor exposure or sequence.
  for (const auto& [stamp, earlier] : m_rows)
    if (stamp != ns && earlier.sensor &&
        (earlier.sequence == u.sequence || earlier.sensor == u.sensorNs))
    {
      Reset(history);
      return "alias";
    }
  auto& row = m_rows[ns];
  if (row.closed)
    return "closed";
  if (!row.revision)
  {
    row.sequence = u.sequence;
    row.sensor = u.sensorNs;
    row.deadline = steady + (250000000 - (wall - ns));
  }
  if (row.digest == u.digest)
    return "duplicate";
  if (row.sequence != u.sequence || row.sensor != u.sensorNs || !u.revision ||
      u.revision - 1 != row.revision || row.digest != u.parent)
  {
    Remove(history, ns, row);
    row.closed = true;
    return "conflict";
  }
  row.digest = u.digest;
  row.revision = u.revision;
  Remove(history, ns, row);
  if (u.withdrawn)
  {
    row.closed = true;
    return "withdrawn";
  }
  if (!packet.reason.empty())
    return packet.reason;
  if (u.withheld || packet.grid != LOCALIZATION::Grid::Aligned || !e.provisional || e.source != 1 ||
      e.count != 1 || e.from || e.speed || !packet.stripes)
    return "unsupported";
  if (steady > row.deadline || wall - ns > 250000000)
    return "late";
  if (history.Find(ns, 1))
    return "owned";
  if (history.Size() >= OpticalHistory::CAP || !history.Store(e))
    return "rejected";
  row.preview = true;
  ++m_version;
  return history.Find(ns, 1)->selected >= 0 ? "selected" : "pending";
}
} // namespace OASIS::TRAIN
