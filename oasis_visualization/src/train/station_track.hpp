/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "station_shadow.hpp"

namespace OASIS::TRAIN
{
// Live admission into the tracker's causal history. Only a reviewed,
// generation-bound metric packet can occupy a provisional Station slot.
// Existing MP optical measurements alone enter the irreversible log.
class StationTrack
{
public:
  StationTrack() = default;
  StationTrack(StationBinding binding, const std::string& survey);
  bool Bound() const { return m_binding.has_value(); }
  // Uses the existing room contact callback, before grid, video or room work.
  std::string Contact(OpticalHistory& history,
                      std::string_view bytes,
                      const std::string& writer,
                      int64_t wall,
                      int64_t steady,
                      int64_t map);
  void Advance(OpticalHistory& history, int64_t wall, int64_t steady);
  void Reset(OpticalHistory& history);
  void Camera(
      OpticalHistory& history, int64_t map, int64_t generation, int64_t exposure, bool denied);
  size_t Pending() const;
  uint64_t Version() const { return m_version; }
  int64_t Exposure() const { return m_exposure; }
  void Exact(int64_t ns);

private:
  struct Row
  {
    uint64_t sequence{};
    int64_t sensor{}, deadline{};
    uint32_t revision{};
    std::string digest;
    bool preview{}, closed{};
  };
  void Remove(OpticalHistory& history, int64_t ns, Row& row);
  std::optional<StationBinding> m_binding;
  std::map<int64_t, Row> m_rows;
  int64_t m_wall{}, m_steady{}, m_exposure{};
  uint64_t m_version{};
};
StationBinding LoadStationBinding(const std::string& path);
} // namespace OASIS::TRAIN
