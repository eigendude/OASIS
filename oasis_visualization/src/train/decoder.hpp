/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once
#include <cstdint>
#include <span>

#include <opencv2/core.hpp>
struct AVCodecContext;
namespace OASIS::TRAIN
{
// A single low-delay stream. Decode dependencies stay on the GPU until
// the combined NV12 download. No reordering of compressed frames.
class Decoder
{
public:
  // Use the hardware surface selected for this host
  enum class Backend
  {
    Vaapi,
    Cuda
  };
  explicit Decoder(Backend backend = Backend::Vaapi) : m_backend(backend) {}
  ~Decoder();
  Decoder(const Decoder&) = delete;
  Decoder& operator=(const Decoder&) = delete;
  void Reset();
  cv::Mat Read(std::span<const uint8_t> bytes, bool key, bool hevc, int64_t ns);
  int Range() const { return m_range; }

private:
  Backend m_backend;
  AVCodecContext* m_codec{};
  int m_range{};
};
} // namespace OASIS::TRAIN
