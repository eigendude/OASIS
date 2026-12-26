/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "metric.hpp"

#include <algorithm>
#include <cmath>

#include <zlib.h>
#include <zstd.h>

namespace OASIS::DEPTH
{
namespace
{
using View = std::span<const uint8_t>;
// Magic, exposure (two words), mask length and six group lengths. Each
// field is a little-endian 32-bit word. A final CRC covers header and body.
constexpr uint32_t MAGIC = 0x01363144; // D16, version 1
constexpr unsigned HEADER = 40;
constexpr unsigned MASK = PIXELS / 8;
constexpr unsigned RAW = 2 * PIXELS;
constexpr unsigned CRC = 4;

void Write(std::vector<uint8_t>& data, unsigned offset, uint32_t n)
{
  for (unsigned i = 0; i < 4; ++i)
    data[offset + i] = uint8_t(n >> (8 * i));
}

uint32_t Read(View data, unsigned offset)
{
  uint32_t n = 0;
  for (unsigned i = 0; i < 4; ++i)
    n |= uint32_t(data[offset + i]) << (8 * i);
  return n;
}

uint16_t Sample(View image, unsigned i)
{
  return image[2 * i] | (image[2 * i + 1] << 8);
}

// Predict a plane through three causal neighbours. On a hole or border,
// prefer the pixel above, then the left. No predictor supplies validity.
uint16_t Predict(View image, unsigned i, unsigned& group)
{
  const int left = i % WIDTH ? Sample(image, i - 1) : 0;
  const int up = i >= WIDTH ? Sample(image, i - WIDTH) : 0;
  const int corner = left && up ? Sample(image, i - WIDTH - 1) : 0;
  if (!corner)
  {
    group = 5;
    return up ? up : left;
  }
  // Bin the sum of the two adjacent absolute differences (mm) to
  // separate smooth surfaces from edges for the Huffman code. These
  // fixed v1 cut points affect code length only, never precision.
  const int slope = std::abs(left - corner) + std::abs(up - corner);
  group = (slope > 3) + (slope > 8) + (slope > 16) + (slope > 32);
  return uint16_t(left + up - corner);
}
} // namespace

bool Encoder::Encode(View image, int64_t ns, std::vector<uint8_t>& packet)
{
  packet.clear();
  if (image.size() != RAW || ns <= 0)
    return false;
  m_mask.assign(MASK, 0);
  m_tail.clear();
  for (auto& g : m_groups)
    g.clear();
  for (unsigned i = 0; i < PIXELS; ++i)
  {
    const uint16_t v = Sample(image, i);
    if (!v)
      continue;
    m_mask[i / 8] |= 1u << (i % 8);
    unsigned group;
    // Modular differences retain both extremes of the unsigned input
    const uint16_t d = v - Predict(image, i, group);
    const uint16_t z = uint16_t((d << 1) ^ -(d >> 15));
    m_groups[group].push_back(uint8_t(std::min<unsigned>(255, z)));
    if (z >= 255)
    {
      m_tail.push_back(uint8_t(z));
      m_tail.push_back(uint8_t(z >> 8));
    }
  }
  packet.resize(HEADER + ZSTD_compressBound(MASK));
  Write(packet, 0, MAGIC);
  Write(packet, 4, uint32_t(ns));
  Write(packet, 8, uint32_t(ns >> 32));
  const size_t size =
      ZSTD_compress(packet.data() + HEADER, packet.size() - HEADER, m_mask.data(), MASK, 1);
  if (ZSTD_isError(size))
    return false;
  Write(packet, 12, size);
  size_t length = m_tail.size();
  for (unsigned g = 0; g < m_groups.size(); ++g)
  {
    Write(packet, 16 + 4 * g, m_groups[g].size());
    length += m_groups[g].size();
  }
  // One zlib stream, with no match search across unrelated residuals
  const size_t capacity = compressBound(length);
  packet.resize(HEADER + size + capacity + CRC);
  z_stream stream{};
  if (deflateInit2(&stream, 1, Z_DEFLATED, MAX_WBITS, 8, Z_HUFFMAN_ONLY) != Z_OK)
    return false;
  stream.next_out = packet.data() + HEADER + size;
  stream.avail_out = capacity;
  int code = Z_OK;
  for (auto& group : m_groups)
  {
    if (group.empty())
      continue;
    stream.next_in = group.data();
    stream.avail_in = group.size();
    code = deflate(&stream, Z_NO_FLUSH);
    if (code != Z_OK || stream.avail_in)
      break;
  }
  if (code == Z_OK && !stream.avail_in)
  {
    stream.next_in = m_tail.data();
    stream.avail_in = m_tail.size();
    code = deflate(&stream, Z_FINISH);
  }
  const size_t compressed = stream.total_out;
  deflateEnd(&stream);
  if (code != Z_STREAM_END)
    return false;
  size_t end = HEADER + size + compressed;
  // Cap expansion on noise. A zero mask length signals raw pixels.
  if (end >= HEADER + RAW)
  {
    end = HEADER + RAW;
    std::fill(packet.begin() + 12, packet.begin() + HEADER, 0);
    std::copy(image.begin(), image.end(), packet.begin() + HEADER);
  }
  packet.resize(end + CRC);
  Write(packet, end, crc32(0, packet.data(), end));
  return true;
}

bool Decoder::Decode(View packet, int64_t ns, std::span<uint8_t> image)
{
  if (image.size() != RAW || ns <= 0 || packet.size() < HEADER + CRC ||
      packet.size() > HEADER + RAW + CRC)
    return false;
  const unsigned end = packet.size() - CRC;
  if (Read(packet, 0) != MAGIC || Read(packet, 4) != uint32_t(ns) ||
      Read(packet, 8) != uint32_t(ns >> 32) || Read(packet, end) != crc32(0, packet.data(), end))
    return false;
  const unsigned size = Read(packet, 12);
  if (!size)
  {
    if (end != HEADER + RAW ||
        !std::all_of(packet.begin() + 16, packet.begin() + HEADER, [](uint8_t v) { return !v; }))
      return false;
    std::copy_n(packet.begin() + HEADER, RAW, image.begin());
    return true;
  }
  if (size >= end - HEADER || size > ZSTD_compressBound(MASK))
    return false;
  m_mask.resize(MASK);
  const auto* mask = packet.data() + HEADER;
  if (ZSTD_getFrameContentSize(mask, size) != MASK ||
      ZSTD_findFrameCompressedSize(mask, size) != size ||
      ZSTD_decompress(m_mask.data(), MASK, mask, size) != MASK)
    return false;
  // At most one symbol and one two-byte escape per valid pixel
  m_residuals.resize(3 * PIXELS);
  uLongf bytes = m_residuals.size();
  uLong input = end - HEADER - size;
  if (uncompress2(m_residuals.data(), &bytes, mask + size, &input) != Z_OK ||
      input != end - HEADER - size)
    return false;
  std::array<unsigned, 6> pos{}, limit{};
  unsigned tail = 0;
  for (unsigned g = 0; g < pos.size(); ++g)
  {
    unsigned count = Read(packet, 16 + 4 * g);
    if (count > PIXELS - tail)
      return false;
    pos[g] = tail;
    tail += count;
    limit[g] = tail;
  }
  if (tail > bytes)
    return false;
  for (unsigned i = 0; i < PIXELS; ++i)
  {
    uint16_t v = 0;
    if (m_mask[i / 8] & (1u << (i % 8)))
    {
      unsigned group;
      const uint16_t prediction = Predict(image, i, group);
      if (pos[group] == limit[group])
        return false;
      unsigned z = m_residuals[pos[group]++];
      if (z == 255)
      {
        if (tail + 2 > bytes)
          return false;
        z = m_residuals[tail] | (m_residuals[tail + 1] << 8);
        if (z < 255)
          return false;
        tail += 2;
      }
      v = uint16_t(prediction + ((z >> 1) ^ -(z & 1)));
      if (!v)
        return false;
    }
    image[2 * i] = uint8_t(v);
    image[2 * i + 1] = uint8_t(v >> 8);
  }
  return tail == bytes && pos == limit;
}
} // namespace OASIS::DEPTH
