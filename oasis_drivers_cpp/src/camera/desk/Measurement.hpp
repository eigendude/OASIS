/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "camera/Frame.hpp"
#include "train/camera_epoch.hpp"
#include "train/registration_gate.hpp"

#include <functional>
#include <map>
#include <string_view>

namespace OASIS::Camera::Desk
{
// One unmirrored 1080p exposure, independent of CoreVideo after packing
struct Exposure
{
  int64_t stamp{}; // Video header, Unix ns
  FrameClock clock; // Original callback and host clocks
  TRAIN::Lens lens; // Distorted K and D only, pose supplied by registration
  cv::Mat image; // Packed video-range BT.709 TopLeft NV12, empty if rejected
  std::string calibration; // SHA-256 of canonical calibration
  int64_t available{}, packed{}, copyCpu{}; // Steady ns, then thread ns
  int64_t aperture{}; // Reported integration ns, zero if absent
  int64_t taken{}; // Start of background processing, steady ns
  int64_t previewStart{}, previewEnd{}, previewCpu{}; // LK and early search ns
  bool searched{}; // True if the preview had enough support to run the sweep
  uint64_t displaced{}, lost{}, drops{}, replaced{}; // Cumulative queue losses
  bool continuous{}; // Consecutive callback in the same epoch and calibration
  int revision{}; // Number of published revisions of this exposure
  std::string parent; // SHA-256 of latest unmodified UTF-8 payload
  double flow{-1}; // Static guard p75 displacement in px, negative if absent
};

bool Supported(const Color& color);
std::string Sha256(std::string_view input);
int64_t CpuNs();

// Single worker. Never blocks a camera or ROS callback on image processing.
class Measurement
{
public:
  using Emit = std::function<void(const std::string&)>;
  using Clock = std::function<int64_t()>;
  Measurement(const std::string& survey, Clock wall, Emit emit);
  void Push(Exposure frame);
  void Register(const std::string& row, int64_t received);
  void Expire(bool flush = false);
  void LostRegistration();

private:
  using Fix = TRAIN::RegistrationGate::Snapshot;
  void Resolve(Exposure& frame, const Fix& fix);
  void Invalidate(int64_t since);
  void Cancel(Exposure& frame, const char* reason);
  void Send(Exposure& frame,
            const char* status,
            const char* reason,
            const Fix* fix = nullptr,
            const TRAIN::Lens* lens = nullptr,
            const TRAIN::OpticalEvent& event = {},
            int64_t start = 0,
            int64_t cpu = 0);

  TRAIN::Scene m_scene;
  TRAIN::Vision m_vision;
  std::optional<TRAIN::CameraEpoch> m_epoch;
  std::optional<Fix> m_anchor;
  std::map<int64_t, Exposure> m_pending;
  std::map<int64_t, Fix> m_early;
  Clock m_wall;
  Emit m_emit;
  std::string m_track, m_geometry, m_calibration;
  int64_t m_lifetime{}, m_lifetimeEpoch{-1}, m_generation{}, m_sequence{}, m_latest{}, m_barrier{};
};
} // namespace OASIS::Camera::Desk
