/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "camera/Frame.hpp"
#include "camera/LatestFrame.hpp"

#include <atomic>
#include <functional>
#include <ostream>

namespace OASIS::Camera
{
struct CaptureStats
{
  // Delivered sample callback count, including rejected frames
  std::atomic<uint64_t> captured{};
  // Late or otherwise dropped samples reported by AVFoundation
  std::atomic<uint64_t> dropped{};
  // Valid samples intentionally omitted before the mailbox
  std::atomic<uint64_t> skipped{};
  // Unprocessed pending samples replaced by newer samples
  std::atomic<uint64_t> replaced{};
  // Samples rejected because CoreVideo geometry or FourCC changed
  std::atomic<uint64_t> invalidFormat{};
  // Samples rejected because acquisition time was unusable or discontinuous
  std::atomic<uint64_t> invalidTime{};
};

class Capture
{
public:
  // Construct, poll and destroy on the same main/session thread
  Capture(CaptureConfig config,
          std::function<int64_t()> now,
          std::function<void(const std::string&)> status);
  ~Capture();
  // Advances permission and recovery, throws on terminal errors
  void Poll();
  // Drain capture callbacks before closing the worker mailbox
  void Stop();
  LatestFrame<Frame> frames;
  CaptureStats stats;

private:
  class Session;
  std::unique_ptr<Session> m_session;
};

// Print exact device UIDs and optionally all advertised dimensions/rates
void ListDevices(std::ostream& out, bool modes, const std::string& uid);
// Service main-thread AVFoundation and workspace notifications in a CLI process
void PumpCameraEvents();
} // namespace OASIS::Camera
