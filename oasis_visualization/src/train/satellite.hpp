/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "registration_gate.hpp"
#include "vision.hpp"

#include <map>
#include <string>

namespace OASIS::TRAIN
{
// Scene support only. Never index the five primary optical inputs with this bit.
inline constexpr uint8_t SATELLITE = 32;
inline constexpr char SATELLITE_FRAME[] = "satellite_camera_optical_frame";

struct SatelliteSample
{
  OpticalEvent event; // Original exposure ns and zero to two rear axle modes
  int64_t generation{}; // Satellite camera epoch in ROS ns
  int64_t revision{}; // Landmark map publication in ROS ns
  std::string calibration; // Digest of the native grid and distortion
};

// Digest the exact compressed geometry shared with the primary tracker.
std::string SatelliteGeometry(const std::string& path);
std::optional<Lens> SatelliteLens(const RegistrationGate::Snapshot& pose,
                                  const cv::Matx33d& k,
                                  const cv::Vec<double, 5>& distortion);
std::string SatelliteWire(const OpticalEvent& event,
                          const Lens& lens,
                          const std::string& registration,
                          const std::string& geometry);
std::optional<SatelliteSample> ReadSatellite(const std::string& bytes,
                                             const std::string& geometry,
                                             int64_t received);

// Keep the delayed visual input outside the causal and exact control logs.
// Replay each scene request against the current unmodified primary history.
class SatelliteHistory
{
public:
  bool Add(const SatelliteSample& sample);
  // Returns the signed visual offset in metres, if used. Never advances support.
  std::optional<double> Apply(const OpticalHistory& history,
                              double length,
                              int64_t ns,
                              State& view) const;

private:
  std::map<int64_t, SatelliteSample> m_samples;
};
} // namespace OASIS::TRAIN
