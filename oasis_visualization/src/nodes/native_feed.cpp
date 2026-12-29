/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "native_feed.hpp"

#include "train/optical_trace.hpp"

#include <cstdlib>
#include <sstream>
#include <string_view>

namespace oasis_visualization
{
using namespace OASIS::TRAIN;
namespace
{
std::string Setting(rclcpp::Node& node, const std::string& key, const char* name, bool fixed = true)
{
  const auto* value = std::getenv(name);
  rcl_interfaces::msg::ParameterDescriptor d;
  d.read_only = fixed;
  return node.declare_parameter<std::string>("native_" + key, value ? value : "", d);
}
std::string Writer(const rclcpp::MessageInfo& info)
{
  std::ostringstream out;
  out << std::hex << std::setfill('0');
  for (auto v : info.get_rmw_message_info().publisher_gid.data)
    out << std::setw(2) << int(v);
  return out.str();
}
} // namespace

NativeFeed::NativeFeed(rclcpp::Node& node, const History& initial, Apply apply, Cancel cancel)
  : m_node(node), m_apply(std::move(apply)), m_cancel(std::move(cancel)), m_trial(initial)
{
  auto add = [&](uint8_t bit, const std::string& name, const std::string& env)
  {
    const auto mode = Setting(node, name, env.c_str(), false);
    if (mode.empty() || mode == "off")
      return;
    if (mode != "shadow" && mode != "compare" && mode != "primary")
      throw std::invalid_argument("Expected native mode off, shadow, compare or primary");
    Source s;
    s.name = "native_" + name;
    s.calibration = Setting(node, name + "_calibration", (env + "_CALIBRATION").c_str());
    if (bit == 8)
      s.background = Setting(node, "depth_background", "OASIS_NATIVE_DEPTH_BACKGROUND");
    m_sources.emplace(bit, std::move(s));
  };
  add(1, "station", "OASIS_NATIVE_STATION");
  add(2, "color", "OASIS_NATIVE_COLOR");
  add(8, "depth", "OASIS_NATIVE_DEPTH");
  add(16, "desk", "OASIS_NATIVE_DESK");
  if (m_sources.empty())
    return;
  m_survey = Setting(node, "track", "OASIS_NATIVE_TRACK");
  m_geometry = Setting(node, "geometry", "OASIS_NATIVE_GEOMETRY");
  auto qos = rclcpp::SensorDataQoS().keep_last(32);
  m_log = node.create_publisher<Text>("/oasis/boxcar/optical/native_delivery", qos);
  auto subscribe = [&](uint8_t mask, const char* topic)
  {
    m_subs.push_back(node.create_subscription<Text>(
        topic, qos, [this, mask](const Text& text, const rclcpp::MessageInfo& info)
        { Receive(mask, text, info); }));
  };
  if (m_sources.contains(1))
    subscribe(1, "/station/optical/contact");
  if (m_sources.contains(2) || m_sources.contains(8))
    subscribe(10, "/nas/optical/hallway");
  if (m_sources.contains(16))
    subscribe(16, "/macbook/optical/desk");
}

void NativeFeed::Reset(const History& initial)
{
  m_trial = NativeHistory(initial);
  for (auto& [_, s] : m_sources)
    s.life = {};
}

void NativeFeed::Legacy(const Event& event)
{
  if (m_log)
    m_trial.Legacy(event);
}

void NativeFeed::Withdraw(uint8_t bit, int64_t from, int64_t through)
{
  if (m_log)
    m_trial.Expire(bit, from, through);
}

void NativeFeed::Report(const std::string& data)
{
  Text m;
  m.data = data;
  m_log->publish(m);
}

void NativeFeed::Receive(uint8_t mask, const Text& m, const rclcpp::MessageInfo& info)
{
  const auto now = m_node.now().nanoseconds();
  NativeContact row;
  try
  {
    row = ReadContact(m.data, mask, Writer(info), now);
  }
  catch (const std::exception&)
  {
    if (m_log->get_subscription_count())
      Report("invalid " + std::to_string(mask) + " " + std::to_string(now));
    return;
  }
  const auto decoded = m_node.now().nanoseconds();
  const auto& u = row.update;
  const auto& e = u.event;
  auto it = m_sources.find(e.source);
  if (it == m_sources.end())
    return;
  auto& s = it->second;
  const auto mode = m_node.get_parameter(s.name).as_string();
  if (mode != "shadow" && mode != "compare" && mode != "primary")
    return;
  ++s.count;
  const bool pinned = u.epoch.calibration == s.calibration && row.geometry == m_geometry &&
                      row.survey == m_survey && !m_survey.empty() && !m_geometry.empty() &&
                      (e.source != 8 || row.background == s.background);
  const bool active = pinned && mode != "shadow";
  const bool next = s.life.epoch != u.epoch;
  std::string_view result = "binding";
  bool used = false;
  if ((pinned || mode == "shadow") && s.life.Admit(u))
  {
    if (next)
    {
      if (active)
        m_cancel(e.source, 0, "native-generation");
      m_trial.Retire(e.source);
      m_trial.Enable(e.source, u.epoch);
    }
    result = m_trial.Native(u);
    if (active && (result == "withdrawn" || result == "withheld"))
      m_cancel(e.source, e.ns, "native-invalid");
    // Desk uses the exact same PTS and conditional measurement model
    // as the local detector. Compare clocks for diagnostics only. The
    // recipient's clock alone determines receipt and application.
    if (active && (e.source == 16 || (row.clocksOrdered && row.varianceReported)) && !u.withheld &&
        !u.withdrawn && (result == "exact" || result == "provisional"))
    {
      auto local = e;
      local.decoded = decoded;
      local.ready = local.done = m_node.now().nanoseconds();
      used = m_apply(local, mode == "primary", row.supportNs);
      if (used)
        ++s.incorporated;
    }
  }
  if (!m_log->get_subscription_count())
    return;
  const auto end = m_node.now().nanoseconds();
  std::ostringstream out;
  out << std::setprecision(17) << "contact " << int(e.source) << ' ' << e.ns << ' ' << u.digest
      << ' ' << u.revision << ' ' << u.epoch.generation << ' ' << u.epoch.publisher << ' '
      << u.sequence << ' ' << e.done << ' ' << now << ' ' << end << ' ' << mode << ' ' << pinned
      << ' ' << row.clocksOrdered << ' ' << row.varianceReported << ' ' << result << ' ' << used
      << ' ' << s.count << ' ' << s.incorporated;
  if (const auto* r = m_trial.History().Find(e.ns, e.source))
    out << ' ' << r->selected << ' ' << r->reason << ' ' << r->residual << ' ' << r->variance << ' '
        << r->shared;
  Report(out.str());
}

void NativeFeed::Query(int64_t ns)
{
  if (!m_log)
    return;
  m_trial.Expire(0, 0, ns - 250000001);
  if (!m_log->get_subscription_count())
    return;
  std::ostringstream out;
  out << std::setprecision(17) << "query " << ns;
  TraceState(out, m_trial.History().At(ns));
  Report(out.str());
}
} // namespace oasis_visualization
