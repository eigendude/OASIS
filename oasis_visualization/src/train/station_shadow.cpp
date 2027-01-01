/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "station_shadow.hpp"

#include "scene.hpp"

#include <algorithm>
#include <stdexcept>

namespace OASIS::TRAIN
{
namespace
{
bool Digest(std::string_view s)
{
  return s.size() == 64 && s.find_first_not_of("0123456789abcdef") == s.npos;
}
} // namespace

void ValidateStationBinding(const StationBinding& k)
{
  if (!k.session || !k.camera.generation || k.camera.publisher.empty() ||
      !Digest(k.camera.calibration) || k.detector.empty() || k.clock.empty() ||
      k.videoWriter.empty() || k.lens.empty() || k.crop.empty() || k.pixels.empty() ||
      k.survey.empty() || k.map.empty() || k.stock.empty() || !k.room || !k.mount ||
      (!k.model.empty() && !Digest(k.model)) || (!k.origin.empty() && !Digest(k.origin)) ||
      (k.replay && !k.origin.empty()))
    throw std::invalid_argument("Unbound Station identity");
}

StationShadow::StationShadow(StationBinding b, const OpticalHistory& initial)
  : m_binding(std::move(b)),
    m_combined(initial),
    m_exact(initial),
    m_native(initial),
    m_latest(initial.Latest())
{
  ValidateStationBinding(m_binding);
  if (std::ranges::any_of(initial.m_log,
                          [](const auto& item) { return item.second.event.provisional; }))
    throw std::invalid_argument("Unbound Station shadow or provisional seed");
}

StationShadow::Change StationShadow::Result(std::string reason, int64_t ns, bool selected) const
{
  return {std::move(reason), m_version, selected, ns};
}

void StationShadow::Remove(Entry& entry, bool standalone)
{
  if (entry.preview)
  {
    m_combined.Retract(entry.key.exposure, 1);
    entry.preview = false;
    ++m_version;
  }
  if (standalone && entry.standalone)
  {
    m_native.Retract(entry.key.exposure, 1);
    entry.standalone = false;
  }
}

StationShadow::Change StationShadow::Retire()
{
  if (!m_retired)
  {
    for (auto& [ns, row] : m_rows)
      Remove(row, true);
    m_retired = true;
    ++m_version;
  }
  return Result("retired", 0);
}

StationShadow::Change StationShadow::Advance(int64_t now)
{
  if (m_retired || now <= 0 || now < m_now)
    return Retire();
  m_now = now;
  int64_t expired{};
  for (auto& [ns, row] : m_rows)
    if ((row.preview || row.standalone) && now > row.key.previewThrough)
    {
      if (row.preview)
        expired = ns;
      Remove(row, true);
    }
  return Result(expired ? "expired" : "tick", expired);
}

void StationShadow::Trim(int64_t ns)
{
  m_latest = std::max(m_latest, ns);
  while (!m_rows.empty() && m_latest - m_rows.begin()->first > OpticalHistory::LAG)
  {
    auto& oldest = m_rows.begin()->second;
    if (oldest.preview)
      ++m_evicted;
    Remove(oldest, true);
    m_rows.erase(m_rows.begin());
  }
}

StationShadow::Entry* StationShadow::Join(const StationFrame& key, int64_t now)
{
  Advance(now);
  m_error = "epoch";
  if (m_retired || key.session != m_binding.session)
    return nullptr;
  m_error = "identity";
  if (key.sensor <= 0 || key.exposure <= 0 || key.previewThrough <= 0 ||
      key.previewThrough > key.exactThrough)
    return nullptr;
  m_error = "late";
  if (m_latest - key.exposure > OpticalHistory::LAG || now > key.exactThrough)
    return nullptr;
  auto it = m_rows.find(key.exposure);
  if (it != m_rows.end())
  {
    m_error = "identity";
    return it->second.key == key ? &it->second : nullptr;
  }
  m_error = "identity";
  for (const auto& [ns, row] : m_rows)
    if (row.key.sequence == key.sequence || row.key.sensor == key.sensor)
      return nullptr;
  Trim(key.exposure);
  // Same tombstone allowance as NativeHistory. Never forget a dispute
  // inside the replay horizon to make room for a newer key.
  m_error = "capacity";
  if (m_rows.size() >= 512)
    return nullptr;
  auto& row = m_rows[key.exposure];
  row.key = key;
  return &row;
}

StationShadow::Change StationShadow::Native(const StationFrame& key,
                                            const StationRecord& packet,
                                            int64_t now)
{
  const auto& u = packet.row;
  const auto ns = key.exposure;
  Advance(now);
  if (packet.session != m_binding.session || packet.detector != m_binding.detector ||
      u.epoch != m_binding.camera || u.sensorNs != key.sensor || u.sequence != key.sequence ||
      u.event.ns != ns || u.event.source != 1 || !Digest(u.digest))
    return Result("binding", ns);
  auto* row = Join(key, now);
  if (!row)
    return Result(m_error, ns);
  if (row->withdrawn || row->disputed)
    return Result("terminal", ns);
  if (row->native == u.digest)
    return Result("duplicate", ns);
  if (row->revision && u.revision == row->revision)
  {
    Remove(*row, true);
    row->withdrawn = true;
    return Result("conflicting-copy", ns);
  }
  if (!u.revision || u.revision - 1 != row->revision || u.parent != row->native)
    return Result("parent", ns);
  row->native = u.digest;
  row->revision = u.revision;
  Remove(*row, true);
  if (u.withdrawn)
  {
    row->withdrawn = true;
    return Result("withdrawn", ns);
  }
  if (u.withheld || !packet.reason.empty() || u.event.count != 1 || !u.event.provisional ||
      packet.grid != LOCALIZATION::Grid::Aligned)
    return Result(packet.reason.empty() ? "unsupported" : packet.reason, ns);
  if (now > key.previewThrough)
    return Result("late-preview", ns);
  row->standalone = m_native.Store(u.event);
  if (!row->decoded.empty())
    return Result("decoded-first", ns);
  if (m_combined.Size() >= OpticalHistory::CAP)
    return Result("capacity", ns);
  if (!m_combined.Store(u.event))
    return Result("invalid-preview", ns);
  row->preview = true;
  ++m_version;
  return Result("preview", ns, m_combined.Find(ns, 1)->selected >= 0);
}

bool StationShadow::ExactEvent(const OpticalEvent& e)
{
  if (!m_exact.Insert(e))
    return false;
  // Do not cut an exact row earlier than the independent control under
  // pressure. Shed reversible work before making a checkpoint.
  if (m_combined.Size() >= OpticalHistory::CAP && !m_combined.Find(e.ns, e.source))
    for (auto& [ns, row] : m_rows)
      if (row.preview)
      {
        Remove(row, false);
        ++m_evicted;
        break;
      }
  if (!m_combined.Insert(e))
  {
    // Recovery from a divergent cut always starts from exact decisions
    for (auto& [ns, row] : m_rows)
      if (row.preview)
      {
        row.preview = false;
        ++m_evicted;
      }
    m_combined = m_exact;
  }
  ++m_version;
  return true;
}

StationShadow::Change StationShadow::Decoded(const StationImage& image, int64_t now)
{
  const auto& key = image.frame;
  const auto ns = key.exposure;
  Advance(now);
  // Station's archived transport copies the Unix exposure into the video
  // header. Require the independently supplied mapping as well as equality.
  if (image.writer != m_binding.videoWriter || image.stamp != ns || !Digest(image.digest) ||
      image.event.source != 1 || image.event.ns != ns)
    return Result("video-binding", ns);
  auto* row = Join(key, now);
  if (!row)
    return Result(m_error, ns);
  if (row->disputed || !row->decoded.empty())
    return Result(row->decoded == image.digest ? "duplicate" : "terminal", ns);
  if (image.finding == StationFinding::Disputed)
  {
    Remove(*row, true);
    row->disputed = true;
    return Result("disputed", ns);
  }
  if (image.finding == StationFinding::Unusable)
    return Result("unusable", ns);
  if (LOCALIZATION::StationAt(image.camera, ns) != LOCALIZATION::StationPose::Measured)
    return Result("mount", ns);
  const auto& e = image.event;
  const bool miss = image.finding == StationFinding::VisibleMiss;
  if (!image.rail || !image.model || !image.fullSearch || e.provisional || e.from || e.speed ||
      e.speedScale || miss != (e.count == 0))
    return Result("unsupported", ns);
  const bool preview = row->preview;
  if (!ExactEvent(e))
    return Result("invalid-or-cut", ns);
  row->decoded = image.digest;
  row->preview = false;
  const auto* result = m_combined.Find(ns, 1);
  return Result(miss      ? "miss"
                : preview ? "replaced"
                          : "decoded",
                ns, result && result->selected >= 0);
}

StationShadow::Change StationShadow::Other(const OpticalEvent& event, int64_t now)
{
  Advance(now);
  const auto ns = event.ns;
  if (m_retired || ns <= 0 || event.source == 1 || event.provisional ||
      m_latest - ns > OpticalHistory::LAG || !ExactEvent(event))
    return Result("rejected", ns);
  Trim(ns);
  m_native.Insert(event);
  const auto* result = m_combined.Find(ns, event.source);
  return Result("other", ns, result && result->selected >= 0);
}
} // namespace OASIS::TRAIN
