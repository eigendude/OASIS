/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "localization/station_policy.hpp"
#include "native_wire.hpp"

#include <deque>
#include <string_view>

namespace OASIS::TRAIN
{
// Immutable registration resolved before a replay. A new binding requires
// a fresh owner, even if the producer reuses its Unix stamps.
struct StationBinding
{
  NativeEpoch camera; // Generation, calibration digest, native writer
  std::string detector, clock, videoWriter; // Producer revision and clock domain
  std::string lens, crop, pixels; // Intrinsics, active area and pixel convention
  std::string survey, map, stock; // Frozen geometry, room map and vehicle
  uint64_t room{}, mount{}; // Independent generation and mount revision
  std::string model; // Digest of the qualified rail-relative registration
  uint64_t session{}; // Unique local handle to all the above
  bool replay{}; // Permit explicit offline fixtures only
  std::string origin; // Fresh independently verified origin digest for live use
};

void ValidateStationBinding(const StationBinding& binding);

// Independent exposure key. Sequence zero is valid after a restart.
struct StationFrame
{
  uint64_t session{}, sequence{};
  int64_t sensor{}, exposure{}; // Sensor clock and Unix ns
  int64_t previewThrough{}, exactThrough{}; // Fixed local monotonic deadlines, ns
  bool operator==(const StationFrame&) const = default;
};

// Parsed immutable packet. Archive originals outside the bounded owner.
struct StationRecord
{
  uint64_t session{}; // Resolved binding handle
  NativeUpdate row; // Producer evidence only, never an MP child
  std::string raw, detector; // Original bytes and declared source
  uint64_t candidates{}, stripes{}; // Retained even on rejected grids
  LOCALIZATION::Grid grid{};
  std::string reason; // Empty only for the qualified metric extension
  // Signed common-mode displacements in m for lens, print, body, mount,
  // timing and rail, in that order. No independent absolute T0 accuracy.
  std::array<double, 6> factors{};
};

// Reuse v1 validation. Only a separately pinned model can introduce
// the optional metric block. Never reinterpret the producer's legacy s_m.
StationRecord ReadStationRecord(std::string_view bytes,
                                const std::string& writer,
                                int64_t receiptUnix,
                                const StationBinding& binding);

enum class StationFinding
{
  Unusable, // Missing, occluded, unregistered or otherwise unsupported
  Measured, // Independent full search, supported contact
  VisibleMiss, // Independently verified complete coverage with no detection
  Disputed // Contradiction, unlike a lost image
};

// Immutable independent result. Only the video join may supply its key.
struct StationImage
{
  StationFrame frame;
  int64_t stamp{}; // Actual video header mapped to frame by the archive
  std::string writer, digest; // Video writer and MP result identity
  StationFinding finding{};
  LOCALIZATION::StationSupport camera; // Pose provenance and original support
  bool rail{}, model{}, fullSearch{}; // Current independent validations
  OpticalEvent event; // Raw hypotheses, before any tracker-dependent choice
};

// Single serialized writer. No callbacks into ROS, decode, display or I/O.
// Returning a change provides synchronous event-driven consumption. Clients
// invalidate all forecasts on a new version, including an empty posterior.
class StationShadow
{
public:
  struct Change
  {
    std::string reason;
    uint64_t version{}; // Monotonic causal history revision
    bool selected{}; // This row actually changed the associated estimate
    int64_t exposure{}; // Original Unix ns
  };

  StationShadow(StationBinding binding, const OpticalHistory& initial);
  Change Native(const StationFrame& key, const StationRecord& packet, int64_t now);
  Change Decoded(const StationImage& image, int64_t now);
  Change Other(const OpticalEvent& event, int64_t now);
  Change Advance(int64_t now); // Local monotonic ns, also called on silence
  Change Retire(); // Terminal, including clock reset

  const OpticalHistory& Combined() const { return m_combined; }
  const OpticalHistory& Exact() const { return m_exact; }
  const OpticalHistory& NativeOnly() const { return m_native; }
  uint64_t Version() const { return m_version; }
  size_t Evicted() const { return m_evicted; }

private:
  struct Entry
  {
    StationFrame key;
    uint32_t revision{};
    std::string native, decoded;
    bool preview{}, standalone{}, withdrawn{}, disputed{};
  };
  Change Result(std::string reason, int64_t ns, bool selected = false) const;
  Entry* Join(const StationFrame& key, int64_t now);
  void Remove(Entry& entry, bool standalone);
  void Trim(int64_t ns);
  bool ExactEvent(const OpticalEvent& e);

  StationBinding m_binding;
  OpticalHistory m_combined, m_exact, m_native;
  std::map<int64_t, Entry> m_rows;
  int64_t m_now{}, m_latest{};
  uint64_t m_version{};
  size_t m_evicted{};
  bool m_retired{};
  std::string m_error;
};
} // namespace OASIS::TRAIN
