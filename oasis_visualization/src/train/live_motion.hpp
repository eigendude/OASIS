/*
 *  Copyright (C) 2026 Garrett Brown
 *  SPDX-License-Identifier: Apache-2.0
 */
#pragma once
#include "route_motion.hpp"

#include <deque>
#include <map>

namespace OASIS::TRAIN
{
// The tracker serializes all callbacks. Only append at receipt, never backdate
// a setting to a scan whose delivery the estimator could not yet have seen.
class LiveMotion final : public OpticalMotion
{
public:
  LiveMotion(const std::string& path, double length)
  {
    cv::FileStorage file(path, cv::FileStorage::READ);
    if (!file.isOpened() || file["id"].string() != "motor01-fixed-2j1" ||
        file["survey"].string() !=
            "bff741af50a4f206db0ad39fce23d43bda88df3ad78534b856487fac830d4bac" ||
        std::abs(file["period_m"].real() - length) > 1e-7)
      throw std::invalid_argument("Incompatible Motor 01 response or survey");
    file["field"] >> m_route.correction;
    file["p"] >> m_p;
    m_route.survey = file["survey"].string();
    m_route.period = length;
    m_route.step = 8000000;
    m_route.progress = file["progress"].real();
    m_route.diffusion = file["diffusion"].real();
    m_density = file["q"].real();
    m_stop = file["off_s"].real();
    if (m_route.correction.size() != 390 || m_p.size() != 8 ||
        !std::ranges::all_of(m_route.correction, [](double v) { return std::abs(v) < 1; }) ||
        !std::ranges::all_of(m_p, [](double v) { return std::abs(v) < 2; }) ||
        !(m_stop > .05 && m_stop < .5 && m_p[3] > .1 && m_p[3] < 1 && m_density > 0 &&
          m_density < 1 && m_route.progress > 0 && m_route.progress < .2 && m_route.diffusion > 0 &&
          m_route.diffusion < 1))
      throw std::invalid_argument("Invalid Motor 01 parameters");
  }
  std::string_view Id() const override { return "live-route-v1"; }
  std::string_view Configuration() const override { return "motor01-fixed-2j1"; }
  void Clear()
  {
    m_rows.clear();
    m_pairs.clear();
    m_power.clear();
    m_scan = m_meter = m_driving = 0;
  }
  // Same signed Timer0 checks as programmed.py. Ignore unrelated analog
  // estimates and commands. Invalid reports explicitly terminate support.
  static int Timer(std::span<const uint32_t> r)
  {
    if (r.size() != 22 || r[1] >= 1000000 || r[3] >= 1000000 || r[7] != 10 || r[19] != 2 ||
        r[5] < 1100 || r[5] >= r[6] || r[6] > 10000 || r[8] > 1023)
      return -1;
    const unsigned flags = r[9] >> 8, ocr = r[9] & 255;
    const bool pwm = flags & 8;
    if ((flags & ~0x78u) != 3 || (r[10] >> 8) != (pwm ? 0x23u : 3u) || ocr != (r[10] & 255) ||
        (pwm && (!ocr || ocr == 255)))
      return -1;
    const int duty = pwm ? int(ocr) : (flags & 32) ? 255 : 0;
    if (bool(flags & 64) != bool(duty))
      return -1;
    return (flags & 16) ? -duty : duty;
  }
  void Meter(int side, int64_t stamp, int64_t receipt, double watts, bool ok)
  {
    if (stamp <= m_meter || stamp > receipt || receipt - stamp > FRESH)
      return;
    auto& pair = m_pairs[stamp];
    pair.at(side) = ok ? watts : NAN;
    if (pair[0] && pair[1])
    {
      m_meter = stamp;
      const double total = *pair[0] + *pair[1];
      if (std::isfinite(total))
        m_power.emplace_back(stamp, total);
      else
        m_power.clear();
      m_pairs.erase(m_pairs.begin(), m_pairs.upper_bound(stamp));
      while (!m_power.empty() && m_power.front().first < stamp - FRESH)
        m_power.pop_front();
      if (!Pickup(receipt) && Mode(receipt) > 0)
        Add(receipt, receipt, -1);
    }
    while (m_pairs.size() > 16)
      m_pairs.erase(m_pairs.begin());
  }
  void Scan(std::span<const uint32_t> raw, int64_t receipt)
  {
    const int count = Timer(raw);
    if (raw.size() != 22)
    {
      Add(receipt, receipt, -1);
      return;
    }
    const int64_t scan = int64_t(raw[0]) * 1000000000 + raw[1] * 1000LL;
    const int64_t bridge = int64_t(raw[2]) * 1000000000 + raw[3] * 1000LL;
    if (scan <= m_scan)
      return;
    if (bridge < scan || bridge > receipt || receipt - scan > FRESH)
    {
      Add(receipt, receipt, -1);
      return;
    }
    m_scan = scan;
    const bool powered = count >= 59 && count <= 114 && raw[15] > raw[11] && Pickup(receipt);
    if (powered)
      m_driving = receipt;
    const bool coast = count == 0 && m_driving && receipt - m_driving <= 600000000;
    Add(receipt, powered ? std::min(scan, m_meter) + FRESH : scan + FRESH,
        powered || coast ? count : -1);
  }
  int Mode(int64_t ns) const
  {
    const auto it = After(ns);
    return it == m_rows.begin() || std::prev(it)->end <= ns ? -1 : std::prev(it)->count;
  }
  int64_t ScanTime() const { return m_scan; }
  int64_t MeterTime() const { return m_meter; }

  OpticalTransition Step(const State& x, int64_t from, int64_t to) const override
  {
    if (from >= to || from < 0 || m_rows.empty())
      return OpticalBaseline.Step(x, from, to);
    auto it = After(from);
    if (it != m_rows.begin())
      --it;
    std::vector<VelocityInterval> rows;
    auto cursor = from;
    for (; it != m_rows.end() && it->begin < to; ++it)
    {
      if (it->end <= cursor || it->count < 0)
        continue;
      if (it->begin > cursor)
        rows.push_back({cursor, it->begin, 0, 0, .021125});
      const double z = (it->count - 90) / 30.;
      const double target = it->count ? m_p[0] + z * (m_p[1] + z * m_p[2]) : 0;
      const auto end = std::min(it->end, to);
      // Keep white acceleration and add a conservative disturbance for
      // uncertain actuation time and feeder support. Never narrow the
      // calibrated model's process density.
      rows.push_back({std::max(cursor, it->begin), end, target, 1 / (it->count ? m_p[3] : m_stop),
                      m_density + .005});
      cursor = end;
    }
    if (rows.empty())
      return OpticalBaseline.Step(x, from, to);
    if (cursor < to)
      rows.push_back({cursor, to, 0, 0, .021125});
    return RouteMotion(std::string(Configuration()), std::move(rows), m_route).Step(x, from, to);
  }

private:
  static constexpr int64_t FRESH = 120000000;
  struct Row
  {
    int64_t begin, end;
    int count;
  };
  std::deque<Row>::const_iterator After(int64_t ns) const
  {
    return std::upper_bound(m_rows.begin(), m_rows.end(), ns,
                            [](int64_t t, const Row& r) { return t < r.begin; });
  }
  bool Pickup(int64_t ns) const
  {
    // Positive signed feeder power is only corroboration, not a contact
    // sensor. Demand recent forward optical progress in RouteMotion too.
    double sum = 0;
    int n = 0;
    for (auto [t, w] : m_power)
      if (ns >= t && ns - t <= FRESH)
      {
        sum += w;
        ++n;
      }
    return n >= 2 && sum > 0;
  }
  void Add(int64_t t, int64_t until, int count)
  {
    while (!m_rows.empty() && m_rows.front().end < t - 12000000000LL)
      m_rows.pop_front();
    if (!m_rows.empty())
    {
      auto& last = m_rows.back();
      if (t < last.begin)
        return;
      if (last.count == count && last.end >= t)
      {
        last.end = until;
        return;
      }
      last.end = std::min(t, last.end);
    }
    if (count >= 0 && until > t)
      m_rows.push_back({t, until, count});
  }
  RouteResponse m_route{};
  std::vector<double> m_p;
  double m_density{}, m_stop{};
  int64_t m_scan{}, m_meter{}, m_driving{};
  std::map<int64_t, std::array<std::optional<double>, 2>> m_pairs;
  std::deque<std::pair<int64_t, double>> m_power;
  std::deque<Row> m_rows;
};
} // namespace OASIS::TRAIN
