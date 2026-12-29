/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "optical.hpp"

#include <string>

namespace OASIS::TRAIN
{
// One calibration interval and originating sensor lifetime per channel
struct NativeEpoch
{
  uint64_t generation{};
  std::string calibration;
  std::string publisher;
  bool operator==(const NativeEpoch&) const = default;
};

// One revision of one physical exposure. Digests are over original wire bytes.
struct NativeUpdate
{
  NativeEpoch epoch;
  uint64_t sequence{};
  int64_t sensorNs{};
  uint32_t revision{};
  std::string parent;
  std::string digest;
  bool withdrawn{};
  OpticalEvent event;
  // Preserve the wire revision but exclude an unresolved likelihood
  bool withheld{};
};

// Separate research history. Never changes the live or irreversible ledger.
// One serialized writer supplies both paths and explicit camera lifetimes.
class NativeHistory
{
public:
  explicit NativeHistory(OpticalHistory initial);
  void Enable(uint8_t source, NativeEpoch epoch);
  // Change one producer without clearing committed history from any camera.
  void Retire(uint8_t source);
  void Expire(uint8_t source, int64_t from, int64_t through);
  const char* Native(const NativeUpdate& row);
  bool Legacy(const OpticalEvent& event);
  bool Retract(int64_t ns, uint8_t source);
  const OpticalHistory& History() const { return m_history; }

private:
  using Key = std::pair<int64_t, uint8_t>;
  bool Owns(const Key& key) const;
  void Trim(int64_t ns);
  int64_t m_latest{};
  OpticalHistory m_history;
  std::map<uint8_t, NativeEpoch> m_epochs;
  std::map<Key, NativeUpdate> m_native;
};
} // namespace OASIS::TRAIN
