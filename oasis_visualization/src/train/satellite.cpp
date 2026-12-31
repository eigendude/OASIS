/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "satellite.hpp"

#include "hallway_wire.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iterator>

#include <nlohmann/json.hpp>

namespace OASIS::TRAIN
{
using Json = nlohmann::json;

std::string SatelliteGeometry(const std::string& path)
{
  std::ifstream input(path, std::ios::binary);
  if (!input)
    throw std::runtime_error("Missing Satellite survey");
  return HallwayDigest(std::string(std::istreambuf_iterator<char>(input), {}));
}

std::optional<Lens> SatelliteLens(const RegistrationGate::Snapshot& pose,
                                  const cv::Matx33d& k,
                                  const cv::Vec<double, 5>& distortion)
{
  if (pose.id != "satellite" || !RegistrationGate::Independent(pose) || pose.moving || pose.reset ||
      pose.revision <= 0 || pose.landmarks.size() < 2 || !cv::checkRange(k) ||
      !cv::checkRange(distortion) || k(0, 0) < 100 || k(1, 1) < 100 || k(0, 2) < 0 ||
      k(0, 2) >= 1280 || k(1, 2) < 0 || k(1, 2) >= 720 || k(2, 2) != 1.)
    return {};
  const auto& fix = *pose.camera;
  for (int i = 0; i < 6; ++i)
    if (fix.covariance(i, i) <= 0)
      return {};
  return Lens{fix.pose.inv(), k, distortion, fix.covariance};
}

std::string SatelliteWire(const OpticalEvent& e,
                          const Lens& lens,
                          const std::string& registration,
                          const std::string& geometry)
{
  auto peaks = Json::array();
  for (int i = 0; i < e.count; ++i)
  {
    const auto& p = e.peaks[i];
    peaks.push_back({p.s, p.scale, p.score, p.shared, p.support});
  }
  return Json{{"schema", "oasis.satellite/1"},
              {"frame", SATELLITE_FRAME},
              {"geometry", geometry},
              {"exposure_ns", e.ns},
              {"image_receipt_ns", e.receipt},
              {"joined_ns", e.ready},
              {"measured_ns", e.done},
              {"registration", registration},
              {"k", lens.k.val},
              {"d", lens.d.val},
              {"peaks", peaks}}
      .dump();
}

std::optional<SatelliteSample> ReadSatellite(const std::string& bytes,
                                             const std::string& geometry,
                                             int64_t received)
{
  if (bytes.size() > 16384)
    return {};
  try
  {
    const auto row = Json::parse(bytes);
    if (row.at("schema") != "oasis.satellite/1" || row.at("frame") != SATELLITE_FRAME ||
        row.at("geometry") != geometry || geometry.empty())
      return {};
    SatelliteSample sample;
    auto& e = sample.event;
    e.source = SATELLITE;
    for (auto key : {"exposure_ns", "image_receipt_ns", "joined_ns", "measured_ns"})
      if (!row.at(key).is_number_unsigned() || row.at(key).get<uint64_t>() > INT64_MAX)
        return {};
    e.ns = row.at("exposure_ns");
    e.receipt = row.at("image_receipt_ns");
    e.ready = row.at("joined_ns");
    e.done = row.at("measured_ns");
    // Three seconds is the primary history horizon. Compare only exposure
    // against the receiving clock, preserving the producer's own ordering.
    if (received <= 0 || e.ns <= 0 || e.ns > received || received - e.ns > 3000000000LL ||
        e.receipt < e.ns || e.ready < e.receipt || e.done < e.ready)
      return {};
    RegistrationGate gate;
    const auto fix = gate.Add(row.at("registration").get<std::string>(), "satellite", received);
    const auto& k = row.at("k");
    const auto& d = row.at("d");
    if (!fix || fix->exposure != e.ns || k.size() != 9 || d.size() != 5 ||
        !SatelliteLens(*fix, cv::Matx33d(k.get<std::array<double, 9>>().data()),
                       cv::Vec<double, 5>(d.get<std::array<double, 5>>().data())))
      return {};
    sample.generation = fix->generation;
    sample.revision = fix->revision;
    sample.calibration = HallwayDigest(Json{k, d}.dump());
    const auto& peaks = row.at("peaks");
    if (!peaks.is_array() || peaks.size() > 2)
      return {};
    for (const auto& p : peaks)
    {
      if (!p.is_array() || p.size() != 5)
        return {};
      for (const auto& x : p)
        if (!x.is_number() || !std::isfinite(x.get<double>()))
          return {};
      e.peaks[e.count++] = {p[0], p[1], p[2], p[3], p[4]};
    }
    return sample;
  }
  catch (const Json::exception&)
  {
    return {};
  }
}

bool SatelliteHistory::Add(const SatelliteSample& sample)
{
  const auto ns = sample.event.ns;
  if (ns <= 0 || sample.event.source != SATELLITE || sample.event.provisional ||
      (!m_samples.empty() && ns <= m_samples.rbegin()->first))
    return false;
  m_samples.emplace(ns, sample);
  // Three seconds of 15 Hz history with room for delivery bursts.
  while (m_samples.size() > 64 || ns - m_samples.begin()->first > 3000000000LL)
    m_samples.erase(m_samples.begin());
  return true;
}

std::optional<double> SatelliteHistory::Apply(const OpticalHistory& history,
                                              double length,
                                              int64_t ns,
                                              State& view) const
{
  auto next = m_samples.upper_bound(ns);
  if (next == m_samples.begin() || (view.views & SATELLITE))
    return {};
  const auto& current = (--next)->second;
  // One frame at 15 Hz plus jitter. Do not bridge a missing frame or
  // carry a correction across a newer primary observation.
  constexpr int64_t interval = 100000000;
  if (next == m_samples.begin() || ns - current.event.ns >= interval ||
      view.observedNs > current.event.ns)
    return {};
  const auto& prior = (--next)->second;
  if (current.event.ns - prior.event.ns > interval || current.generation != prior.generation ||
      current.revision != prior.revision || current.calibration != prior.calibration)
    return {};

  // Refuse rival modes, partial stripes and large shared projection errors.
  // Require a primary fix within the same recent-view horizon at each
  // exposure. Test against its own predicted rear axle, including at J0.
  auto innovation = [&](const OpticalEvent& e) -> std::optional<double>
  {
    if (e.count != 1)
      return {};
    const auto& p = e.peaks[0];
    if (!(p.s >= -.012 && p.s <= length + .012 && p.support >= FULL_PANEL && p.support <= 1 &&
          p.score >= .64 && p.score <= 2 && p.scale > 0 && p.scale <= .032 && p.shared >= 0 &&
          p.shared <= .032))
      return {};
    const auto x = history.At(e.ns);
    if (!x || e.ns - x->observedNs > interval)
      return {};
    const double residual = Delta(p.s, x->mean[0], length);
    // One coarse search scale is a hard agreement limit, even with a
    // very uncertain primary. A bigger covariance must not widen it.
    if (!(std::abs(residual) <= .032))
      return {};
    return residual;
  };
  const auto before = innovation(prior.event), now = innovation(current.event);
  // Two exact registrations establish continuity. A preceding miss is
  // neutral. A competing or inconsistent earlier peak vetoes the update.
  if (!now || (prior.event.count && (!before || std::abs(*now - *before) > .016)))
    return {};
  const auto& p = current.event.peaks[0];
  const double spread = std::sqrt(view.cov(0, 0));
  if (!(spread > 0 && spread <= .36))
    return {};
  // HEVC, distance and the seeded lens have no independent absolute
  // calibration. Floor the influence scale at the coarse 32 mm search
  // scale. The pair is a consistency check, never two precision votes.
  const double scale = std::max(.032, p.scale) + p.shared;
  // Limit the visual shift to half a fine grid step and 2% of the
  // primary spread. Fade it to zero over the recent-view interval.
  const double cap = std::min(.001, .02 * spread);
  const double shift = std::clamp(.001 * (*now / scale), -cap, cap) *
                       (1. - double(ns - current.event.ns) / interval);
  if (spread + std::abs(shift) > .36)
    return {};
  view.mean[0] += shift;
  // Retain a conservative positional envelope under unknown correlation.
  // Never tighten the base covariance or feed this view into the next fix.
  view.cov(0, 0) += std::abs(shift) * (2. * spread + std::abs(shift));
  view.views |= SATELLITE;
  return shift;
}
} // namespace OASIS::TRAIN
