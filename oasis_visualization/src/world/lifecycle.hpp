/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once
#include <algorithm>
#include <array>
#include <cstdint>
#include <string>

namespace OASIS::WORLD
{
// Location continuity is distinct from the identity of objects that
// can be interchanged while hidden. All stamps are ROS exposure ns.
enum class State
{
  Candidate,
  Confirmed,
  Occluded,
  Uncertain,
  Relocated,
  Removed
};

inline constexpr std::array<const char*, 6> NAMES = {"candidate", "confirmed", "occluded",
                                                     "uncertain", "relocated", "removed"};

template<size_t Eyes>
struct History
{
  int64_t first{}, last{}, changed{}; // First support, newest support, state transition
  std::array<int64_t, Eyes> support{}, checked{}; // Last positive and inspected exposure
  std::array<uint32_t, Eyes> hits{}; // Distinct positive exposures
  std::array<bool, Eyes> visible{}; // Negative evidence admissible at last inspection
  State state{State::Candidate}; // Current location lifecycle
  bool unknown{}, restored{}; // Physical identity unresolved, awaiting new evidence
  unsigned votes{}, misses{}; // Independent update epochs, consecutive visible misses

  bool Hit(size_t eye, int64_t ns)
  {
    if (ns <= support.at(eye) || ns <= checked.at(eye))
      return false;
    support[eye] = ns;
    ++hits[eye];
    if (!first)
      first = ns;
    first = std::min(first, ns);
    last = std::max(last, ns);
    return true;
  }
  void Set(State next, int64_t ns)
  {
    if (next != state)
    {
      state = next;
      changed = ns;
    }
  }
  void Update(int64_t now, bool hit, bool miss, bool ambiguous)
  {
    // Require two distinct supported updates after source confirmation.
    // A fresh hit wins over a simultaneous missed view.
    if (hit)
    {
      votes = std::min(2u, votes + 1);
      misses = 0;
      if (votes >= 2)
      {
        restored = false;
        if (state == State::Occluded || state == State::Uncertain)
          unknown = true;
        // Keep a recent change visible for two seconds
        if (state != State::Relocated || now - changed >= 2000000000)
          Set(ambiguous ? State::Uncertain : State::Confirmed, now);
      }
    }
    else if (miss)
      ++misses;
    if (restored || state == State::Removed || state == State::Candidate)
      return;
    // Cover the 1.2 s camera track window, then require both six
    // healthy misses and three seconds before inferring clearance.
    if (now - last > 1200000000)
      Set(miss && misses >= 6 && now - last >= 3000000000 ? State::Removed : State::Occluded, now);
  }
  bool Expired(int64_t now) const
  {
    // Failed starts expire after one source window. Drop an old
    // unsupported prior without asserting removal during an outage.
    return now - last > 45000000000LL || (state == State::Candidate && now - last > 1200000000) ||
           (state == State::Removed && now - changed > 3000000000);
  }
};
} // namespace OASIS::WORLD
