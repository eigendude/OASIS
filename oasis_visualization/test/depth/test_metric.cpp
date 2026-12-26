/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "depth/metric.hpp"

#include <random>

#include <gtest/gtest.h>
#include <zlib.h>

namespace
{
using namespace OASIS::DEPTH;
using Bytes = std::vector<uint8_t>;

TEST(MetricDepth, IndependentExposures)
{
  Encoder encoder;
  Decoder decoder;
  Bytes image(2 * PIXELS), packet, output(image.size());
  std::mt19937 rng(42);
  for (int scene = 0; scene < 8; ++scene)
  {
    for (unsigned i = 0; i < PIXELS; ++i)
    {
      const uint16_t values[] = {0,
                                 65535,
                                 1,
                                 uint16_t(i % 2 ? 65535 : 0),
                                 uint16_t(i),
                                 uint16_t(rng()),
                                 uint16_t(i % WIDTH < 400 ? 500 : 20000),
                                 uint16_t(i % WIDTH < 600 ? 500 : 20000)};
      image[i * 2] = values[scene];
      image[i * 2 + 1] = values[scene] >> 8;
    }
    const int64_t stamp = 1700000000000000000LL + scene;
    ASSERT_TRUE(encoder.Encode(image, stamp, packet));
    ASSERT_LE(packet.size(), 2 * PIXELS + 44);
    EXPECT_FALSE(decoder.Decode(packet, stamp + 1, output));
    ASSERT_TRUE(decoder.Decode(packet, stamp, output));
    EXPECT_TRUE(output == image);
    // Late join and restart need no history
    ASSERT_TRUE(Decoder().Decode(packet, stamp, output));
    EXPECT_TRUE(output == image);
  }
}

TEST(MetricDepth, RejectBadLengthsAndPayloads)
{
  Encoder encoder;
  Decoder decoder;
  Bytes image(2 * PIXELS, 1), packet, output(image.size());
  ASSERT_TRUE(encoder.Encode(image, 1, packet));
  for (size_t n = 0; n < packet.size(); n += 17)
    ASSERT_FALSE(decoder.Decode(std::span(packet).first(n), 1, output));
  for (size_t n = 0; n < packet.size(); n += 13)
  {
    packet[n] ^= 1;
    ASSERT_FALSE(decoder.Decode(packet, 1, output));
    packet[n] ^= 1;
  }
  for (unsigned offset : {0, 12, 16, 20, 24, 28, 32, 36, 40})
  {
    auto bad = packet;
    std::fill_n(bad.begin() + offset, 4, 255);
    const auto crc = crc32(0, bad.data(), bad.size() - 4);
    for (int i = 0; i < 4; ++i)
      bad[bad.size() - 4 + i] = crc >> (8 * i);
    EXPECT_FALSE(decoder.Decode(bad, 1, output));
  }
  ASSERT_TRUE(decoder.Decode(packet, 1, output));
  EXPECT_TRUE(image == output);
  image.pop_back();
  EXPECT_FALSE(decoder.Decode(packet, 1, image));
  EXPECT_FALSE(encoder.Encode(image, 1, packet));
}
} // namespace
