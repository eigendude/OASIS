/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "native_shadow.hpp"

#include "train/optical_trace.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace oasis_visualization
{
using namespace OASIS::TRAIN;

namespace
{
bool Digest(const std::string& s)
{
  return s.size() == 64 && s.find_first_not_of("0123456789abcdef") == std::string::npos;
}

// Convert raw position hypotheses only. Derived flow, smoothed posteriors
// and predictions cannot supply additional independent measurements.
const char* Convert(const NativeShadow::Packet& p, int64_t now, NativeUpdate& out)
{
  if (!p.native || p.version != p.VERSION || !Digest(p.digest) || !Digest(p.calibration) ||
      p.detector.empty() || p.clock_id.empty() || !p.revision ||
      (p.revision == 1 ? !p.parent.empty() : !Digest(p.parent)))
    return "metadata";
  // Same retention limits as the production input and provisional queue
  const bool preview = p.status == p.PROVISIONAL;
  if (p.exposure_ns <= 0 || p.done_ns < p.exposure_ns || p.received_ns < p.done_ns ||
      p.received_ns > now || now - p.exposure_ns > (preview ? 250000000 : 3000000000LL))
    return "timing";
  out.epoch = {p.generation, p.calibration, p.publisher_id};
  out.sequence = p.frame_sequence;
  out.sensorNs = p.sensor_ns;
  out.revision = p.revision;
  out.parent = p.parent;
  out.digest = p.digest;
  out.withdrawn = p.status == p.RETRACT || p.status == p.REJECTED;
  auto& e = out.event;
  e.ns = p.exposure_ns;
  e.source = p.source_bit;
  e.provisional = preview;
  e.receipt = p.received_ns;
  e.done = p.done_ns;
  e.ready = now;
  if (out.withdrawn)
    return nullptr;
  if (!p.registered || p.registration_id.empty())
  {
    out.withheld = true;
    return nullptr;
  }
  if (p.status != p.MISS && p.status != p.OBSERVED && p.status != p.AMBIGUOUS && !preview)
    return "status";
  if (p.status == p.MISS ? !p.candidates.empty() : !p.supported || p.candidates.empty())
    return "support";
  for (const auto& c : p.candidates)
  {
    if (!std::isfinite(c.variance_m2) || c.variance_m2 <= 0 || !std::isfinite(c.shared_m) ||
        c.shared_m < 0 || !std::isfinite(c.scale_m) || c.scale_m <= 0 ||
        !std::isfinite(c.support) || c.support < 0 || !std::isfinite(c.score) ||
        !std::isfinite(c.s_m))
    {
      out.withheld = true;
      return nullptr;
    }
    // A reported independent likelihood may widen a search scale.
    // Keep shared geometry in the history envelope across views.
    e.peaks[e.count++] = {c.s_m, std::max(c.scale_m, std::sqrt(c.variance_m2)), c.score, c.shared_m,
                          c.support};
  }
  const auto& strip = p.corridor;
  if (!strip.empty())
  {
    if (p.source_bit != p.DEPTH || strip.size() % 3 ||
        !std::ranges::all_of(strip, [](float v) { return v >= 0 && v <= 1; }))
      return "corridor";
    auto cells = std::make_shared<Strip>();
    cells->reserve(strip.size() / 3);
    for (size_t i = 0; i < strip.size(); i += 3)
      cells->push_back({strip[i], strip[i + 1], strip[i + 2]});
    e.corridor = cells;
  }
  return nullptr;
}
} // namespace

NativeShadow::NativeShadow(rclcpp::Node& node,
                           const History& initial,
                           const std::vector<std::string>& sources,
                           std::string survey)
  : m_node(node), m_survey(std::move(survey)), m_history(initial)
{
  if (!Digest(m_survey))
    throw std::invalid_argument("Missing native track digest");
  for (const auto& source : sources)
  {
    std::istringstream line(source);
    NativeEpoch epoch;
    unsigned bit;
    std::string extra;
    if (!(line >> bit >> epoch.generation >> epoch.calibration >> epoch.publisher) || bit > 16 ||
        !Digest(epoch.calibration) || line >> extra || !m_epochs.emplace(bit, epoch).second)
      throw std::invalid_argument("Expected source bit, generation, calibration, publisher");
  }
  Reset(initial);
  m_output = node.create_publisher<Text>("/oasis/boxcar/optical/native_shadow",
                                         rclcpp::SensorDataQoS().keep_last(32));
  m_input = node.create_subscription<Packet>("/oasis/boxcar/optical/native",
                                             rclcpp::SensorDataQoS().keep_last(32),
                                             [this](const Packet& p) { Receive(p); });
}

void NativeShadow::Reset(const History& initial)
{
  m_history = NativeHistory(initial);
  for (const auto& [source, epoch] : m_epochs)
    m_history.Enable(source, epoch);
}

void NativeShadow::Legacy(const OpticalEvent& event)
{
  m_history.Legacy(event);
}

void NativeShadow::Retract(int64_t ns, uint8_t source)
{
  m_history.Retract(ns, source);
}

void NativeShadow::Send(std::string data)
{
  Text msg;
  msg.data = std::move(data);
  m_output->publish(msg);
}

void NativeShadow::Receive(const Packet& packet)
{
  const int64_t arrival = m_node.now().nanoseconds();
  NativeUpdate update;
  const char* outcome =
      packet.track_sha256 != m_survey ? "survey" : Convert(packet, arrival, update);
  if (!outcome)
    outcome = m_history.Native(update);
  const auto done = m_node.now().nanoseconds();
  std::ostringstream out;
  out << std::setprecision(17) << "native " << int(packet.source_bit) << ' ' << packet.exposure_ns
      << ' ' << packet.digest << ' ' << packet.received_ns << ' ' << arrival << ' ' << done << ' '
      << outcome;
  if (const auto* r = m_history.History().Find(packet.exposure_ns, packet.source_bit))
    out << ' ' << r->reason << ' ' << r->selected << ' ' << r->residual << ' ' << r->variance << ' '
        << r->shared;
  Send(out.str());
}

void NativeShadow::Query(int64_t ns)
{
  if (!m_output->get_subscription_count())
    return;
  std::ostringstream out;
  out << std::setprecision(17) << "query " << ns;
  TraceState(out, m_history.History().At(ns));
  Send(out.str());
}
} // namespace oasis_visualization
