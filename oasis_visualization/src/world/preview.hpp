/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <utility>

namespace OASIS::WORLD
{
// A latest-only provisional layer. Its outputs can be rendered or scored,
// but never enter a persistent history. An exact verdict consumes the
// exposure once. Newer previews survive delayed older replacements.
template<class T, size_t Eyes>
class Preview
{
public:
  bool Put(size_t eye, int64_t exposure, int64_t deadline, T value)
  {
    auto& s = slots.at(eye);
    if (exposure <= s.closed || exposure <= s.exposure || deadline < exposure)
      return false;
    s.exposure = exposure;
    s.expires = deadline;
    s.value = std::move(value);
    return true;
  }
  const T* At(size_t eye, int64_t now) const
  {
    const auto& s = slots.at(eye);
    return s.value && s.exposure <= now && now <= s.expires ? &*s.value : nullptr;
  }
  // A missing replacement is a retraction. Replaying a verdict cannot
  // confirm a track twice, even when an old preview has already expired.
  std::optional<T> Resolve(size_t eye, int64_t exposure, std::optional<T> exact)
  {
    auto& s = slots.at(eye);
    if (exposure <= s.closed)
      return {};
    s.closed = exposure;
    if (s.exposure <= exposure)
      s.value.reset();
    return exact;
  }

private:
  struct Slot
  {
    int64_t exposure{}, expires{}, closed{};
    std::optional<T> value;
  };
  std::array<Slot, Eyes> slots;
};
} // namespace OASIS::WORLD
