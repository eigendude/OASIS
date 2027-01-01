/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "camera.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <sstream>
#include <string>

namespace OASIS::LOCALIZATION
{
// Projection deadlines in ROS ns. A negative packet always closes the
// interval first. Only independent measurements can cover transport lag.
// Use the established 750 ms laptop display limit and Falcon's 250 ms
// fixed-mount prediction horizon. Two 15 Hz frames bound other updates.
inline int64_t ProjectionCoverage(const std::string& camera, bool measured)
{
  if (measured && (camera == "desk" || camera == "satellite"))
    return 750'000'000;
  if (measured && camera == "falcon")
    return 250'000'000;
  return 135'000'000;
}

// A snapshot of the camera evidence available for a particular exposure.
// Only exact observations have independent visual support at exposure.
struct ExposureEstimate
{
  std::string id; // Camera name without ROS namespace
  std::string frame = "T0"; // T0 from optical, SI, XYZ then fixed-axis radians
  std::string state = "unavailable"; // See camera-localization.md
  std::optional<Estimate> camera; // Empty on failure or expired support
  int64_t exposure = 0; // Requested ROS exposure ns
  int64_t support = 0; // Last independent visual fix, ROS exposure ns
  int64_t revision = 0; // Survey publication time, ROS ns
  int64_t generation = 0; // First exposure ns since restart or calibration change
  int64_t published = 0; // Producer clock, ROS ns
  int64_t received = 0; // Consumer clock, ROS ns
  double innovation = 0; // Maximum matched centroid displacement, px
  size_t seen = 0; // Number of candidate surveyed quads
  std::vector<std::string> landmarks; // Inlier family/id keys
  bool predicted = false; // Extrapolation, never renew a visual lease
  bool moving = false; // Motion or unsettled mount
  bool reset = false; // Discontinuous with previous solution
  bool movable = false; // Shorter expiry and faster reachability expansion

  std::string Encode() const
  {
    std::ostringstream row;
    row << std::setprecision(17) << exposure << ' ' << state << ' ' << support << ' ' << innovation
        << ' ' << landmarks.size() << ' ' << seen << ' ' << revision << ' ' << published << " v1 "
        << id << ' ' << frame << ' ' << generation << ' ' << moving << ' ' << reset << ' '
        << movable;
    for (const auto& key : landmarks)
      row << ' ' << key;
    if (camera)
    {
      for (double x : camera->pose.matrix.val)
        row << ' ' << x;
      for (double x : camera->covariance.val)
        row << ' ' << x;
    }
    return row.str();
  }
};

// One per camera. Serialize Add and At at the caller. Preserve prior snapshots
// across out-of-order delivery so a retrospective deadline stays causal.
class ExposureHistory
{
public:
  bool Add(const std::string& row, int64_t receivedNs)
  {
    ExposureEstimate e;
    std::istringstream in(row);
    std::string version;
    size_t count;
    if (!(in >> e.exposure >> e.state >> e.support >> e.innovation >> count >> e.seen >>
          e.revision >> e.published >> version >> e.id >> e.frame >> e.generation >> e.moving >>
          e.reset >> e.movable) ||
        version != "v1" || e.frame != "T0" || count > e.seen || count > row.size() ||
        e.exposure <= 0 || e.generation <= 0 || e.generation > e.exposure ||
        e.support > e.exposure || receivedNs <= 0 || (!m_rows.empty() && e.id != m_rows.back().id))
      return false;
    e.received = receivedNs;
    e.landmarks.resize(count);
    for (auto& name : e.landmarks)
      if (!(in >> name))
        return false;
    if (e.state != "unavailable" && e.state != "ambiguous")
    {
      e.predicted = e.state == "predicted";
      const bool conditional = e.predicted || e.state == "confirmed";
      if ((!conditional && e.state != "observed" && e.state != "filtered" && e.state != "moving") ||
          e.support < e.generation || (!e.predicted && count == 0) ||
          (!conditional && e.exposure != e.support) ||
          (conditional && (e.exposure <= e.support ||
                           e.exposure - e.support > (e.movable ? 135000000 : 250000000))))
        return false;
      auto& value = e.camera.emplace();
      for (double& x : value.pose.matrix.val)
        if (!(in >> x) || !std::isfinite(x))
          return false;
      for (double& x : value.covariance.val)
        if (!(in >> x) || !std::isfinite(x))
          return false;
      const auto rotation = value.pose.rotation();
      cv::Vec<double, 6> eigen;
      if (cv::norm(rotation.t() * rotation - cv::Matx33d::eye()) > 1e-6 ||
          cv::determinant(rotation) < 0 ||
          value.pose.matrix.get_minor<1, 4>(3, 0) != cv::Matx<double, 1, 4>(0, 0, 0, 1) ||
          cv::norm(value.covariance - value.covariance.t()) > 1e-10 ||
          !cv::eigen(value.covariance, eigen) || eigen[5] < -1e-12)
        return false;
    }
    if (in >> version)
      return false;
    // Eight seconds at the maximum 30 Hz camera rate plus delivery margin
    m_rows.push_back(std::move(e));
    while (m_rows.size() > 256)
      m_rows.pop_front();
    return true;
  }

  ExposureEstimate At(int64_t exposureNs, int64_t deadlineNs) const
  {
    const ExposureEstimate* latest = nullptr;
    for (const auto& e : m_rows)
      if (e.received <= deadlineNs && e.exposure <= exposureNs &&
          (!latest || e.exposure > latest->exposure ||
           (e.exposure == latest->exposure && e.received < latest->received)))
        latest = &e;
    ExposureEstimate result;
    result.exposure = exposureNs;
    if (!latest)
      return result;
    result = *latest;
    if (latest->exposure == exposureNs)
      return result;
    result.exposure = exposureNs;
    result.state = "unavailable";
    result.predicted = false;
    const auto age = exposureNs - result.support;
    if (!result.camera || latest->predicted || result.moving || result.reset ||
        latest->support != latest->exposure || age > (result.movable ? 135000000 : 250000000))
    {
      result.camera.reset();
      return result;
    }
    Expand(*result.camera, age, result.movable);
    result.predicted = true;
    result.state = "predicted";
    return result;
  }

  // Existing protection scenarios, seconds times m/s and rad/s. Only the
  // independent source timestamp can establish the age of a prediction.
  static void Expand(Estimate& prediction, int64_t age, bool movable)
  {
    const double dt = age * 1e-9;
    const double travel = dt * (movable ? .5 : .1), angle = dt * (movable ? 1. : .2);
    for (int i = 0; i < 3; ++i)
    {
      prediction.covariance(i, i) += travel * travel;
      prediction.covariance(i + 3, i + 3) += angle * angle;
    }
  }

private:
  std::deque<ExposureEstimate> m_rows;
};
} // namespace OASIS::LOCALIZATION
