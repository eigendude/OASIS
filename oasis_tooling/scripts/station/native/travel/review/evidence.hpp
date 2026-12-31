// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../travel.hpp"

#include <string>

namespace station::travel::review
{
using Digest = std::array<char, 64>;

// One immutable owner-approved registration. All IDs are lowercase hex.
// The source and consumer must obtain this independently of the motion.
struct Registration
{
  std::array<char, 32> boot, publisher; // Boot UUID and original writer ID
  int64_t generation; // Camera generation from the native frame ring
  Digest camera, parent, survey; // Camera model, contact model and T0 map
  Digest mount, track; // Full held mount and longitudinal lock revisions
  int64_t first_ns, last_ns; // ROS exposure interval used for the lock
};

// Produced synchronously for exactly one native observation by its owner.
// A successful travel check cannot create a lock or an uncovered rail.
struct Witness
{
  Registration basis;
  int64_t sequence, ordinal; // Sensor frame and tap counters
  int64_t sensor_ns, exposure_ns; // Sensor clock and original ROS header
  int64_t received_ns, expires_ns; // Source ROS receipt and support expiry
  bool stationary, rails_valid; // Independent lock and rail verdicts
  double rail_error_px; // Worst supported rail residual, pixels
  Digest support; // Per-exposure support, residuals and uncertainty artifact
};

// Private offline model of the single producer and single consumer.
// A new registration requires a new instance. No threads or IO are started.
class Session
{
public:
  explicit Session(const Registration& registration);
  // Reader side, after existing submissions. A full slot drops immediately.
  bool offer(const Image& image,
             const Observation& panel,
             const Witness* proof,
             int64_t now_ns) noexcept;
  void retire() noexcept;
  // Worker side. No output for an empty slot, withdrawn support or a miss.
  std::string poll(int64_t now_ns);

private:
  const Registration basis;
  // A local integer never identifies a registration across sessions.
  const int64_t alias;
  std::atomic<bool> ready{false};
  std::atomic<int64_t> epoch{1}; // Invalidation counter, zero on retirement
  int64_t high = 0; // Highest received exposure in this generation
  struct Entry
  {
    Sample sample;
    Witness proof;
    int64_t revision;
  } slot;
  Tracker tracker;
  std::optional<Witness> prior;
  int64_t consumed = 0;
};

// Independent receiver, scoped to one writer and one registration.
// Receipt and use times are ROS ns. No retained coordinate on rejection.
class Receiver
{
public:
  explicit Receiver(const Registration& registration);
  void retire() noexcept { retired = true; }
  // Caller supplies still-current support for BOTH exposures at use time.
  // Result is the validated record, including the consumer's receipt clock.
  std::string read(const std::string& wire,
                   const Witness& from,
                   const Witness& to,
                   int64_t received_ns,
                   int64_t now_ns);

private:
  const Registration basis;
  bool retired = false;
  int64_t last = 0;
};
} // namespace station::travel::review
