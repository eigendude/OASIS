/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <span>
#include <string>

struct SwsContext;

namespace OASIS::Camera
{
// One read-only plane, valid only during its owner's CPU read lock
struct Plane
{
  // Addressable bytes including inter-row padding
  std::span<const uint8_t> bytes;
  // Visible samples per row (UV samples are two bytes each)
  size_t width;
  // Visible rows
  size_t height;
  // Byte distance between consecutive rows
  size_t stride;
};

// Validate optical geometry and ROS step/sequence limits before allocation
size_t PackedSize(size_t width, size_t height);
size_t BgrSize(size_t width, size_t height);

// Checked, temporary CPU view into independent Y and interleaved CbCr planes
class Nv12View
{
public:
  Nv12View(size_t width, size_t height, Plane y, Plane uv);
  void Pack(std::span<uint8_t> output) const;

private:
  friend class BgrConverter;
  Plane m_y;
  Plane m_uv;
};

// Raw CoreVideo values use an empty string for an absent attachment/extension
struct Color
{
  // True for 420f and false for 420v, taken from the delivered buffer
  bool fullRange;
  // Reported YCbCr matrix identifier
  std::string matrix;
  // Reported RGB primary chromaticities identifier
  std::string primaries;
  // Reported opto-electronic transfer characteristic identifier
  std::string transfer;
  // Reported top-field chroma sample location
  std::string chromaTop;
  // Reported bottom-field chroma sample location
  std::string chromaBottom;
};

// Effective conversion and provenance, independent of raw capture metadata
struct Interpretation
{
  // "601" or "709", empty when conversion is unavailable
  std::string matrix;
  // "reported", "override", "unsupported" or "absent"
  std::string source;
};

Interpretation Interpret(const Color& color, const std::string& overrideMatrix);

// One worker owns this reusable libswscale context
class BgrConverter
{
public:
  BgrConverter() = default;
  ~BgrConverter();
  BgrConverter(const BgrConverter&) = delete;
  BgrConverter& operator=(const BgrConverter&) = delete;
  void Convert(const Nv12View& view,
               bool fullRange,
               const Interpretation& interpretation,
               std::span<uint8_t> output);

private:
  SwsContext* m_context{};
};
} // namespace OASIS::Camera
