/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "camera_history.hpp"
#include "train/native_wire.hpp"

#include <functional>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

namespace OASIS::ROOM
{
// All callbacks share the tracker's mutually exclusive callback group.
// Raw train observations remain independent of this projection history.
class RoomCameras
{
public:
  explicit RoomCameras(rclcpp::Node& node) : m_node(node)
  {
    m_output = node.create_publisher<State>("/oasis/world/cameras", 100);
    m_map = node.create_subscription<LOCALIZATION::Stamped>(
        "/oasis/world/j1", LOCALIZATION::MapQuality(),
        [this](const LOCALIZATION::Stamped& origin)
        {
          if (origin.header.frame_id != TRAIN::BASE_FRAME ||
              !LOCALIZATION::ReadPose(origin.pose.pose))
            return;
          if (m_revision != origin.header.stamp)
          {
            Reset();
            m_revision = origin.header.stamp;
            m_history.Map(m_revision);
          }
        });
    for (const std::string name : NAMES)
      m_inputs.push_back(node.create_subscription<State>("/oasis/" + name + "/localization", 10,
                                                         [this, name](const State& row)
                                                         {
                                                           if (row.camera == name)
                                                             Receive(row);
                                                         }));
    m_contact = node.create_subscription<Text>(
        "/station/optical/contact", rclcpp::SensorDataQoS(),
        [this](const Text& msg, const rclcpp::MessageInfo& info) { Contact(msg.data, info); });
    m_query = node.create_service<Cameras>("/oasis/world/cameras_at",
                                           [this](const std::shared_ptr<Cameras::Request> request,
                                                  std::shared_ptr<Cameras::Response> reply)
                                           {
                                             Clock();
                                             *reply = m_history.Snapshot(request->exposure);
                                           });
  }

  // The existing subscription is the sole room ingress. Consume a
  // native contact before waiting for a decoded pair or a scene call.
  using ContactHandler =
      std::function<void(const std::string&, const rclcpp::MessageInfo&, int64_t, int64_t)>;
  void StationInputs(ContactHandler contact,
                     std::function<void(const State&)> camera,
                     std::function<void()> retire)
  {
    m_native = std::move(contact);
    m_measured = std::move(camera);
    m_retire = std::move(retire);
  }
  State StationAt(int64_t ns) const { return m_history.At("station", ns); }

  void Apply(TRAIN::Query::Response& scene)
  {
    Clock();
    m_history.Apply(scene);
  }
  void Reset()
  {
    if (m_retire && Ns(m_revision) > 0)
      m_retire();
    m_history.Clear();
    m_checks.clear();
    m_station.clear();
  }

private:
  using Text = std_msgs::msg::String;
  struct Check
  {
    std::string raw;
    Stamp received;
    uint8_t grid;
  };

  int64_t Clock()
  {
    const auto ns = m_node.now().nanoseconds();
    if (ns < m_clock)
      Reset();
    m_clock = ns;
    return ns;
  }

  ContactHandler m_native;
  std::function<void(const State&)> m_measured;
  std::function<void()> m_retire;
  void Contact(const std::string& raw, const rclcpp::MessageInfo& info)
  {
    const auto receipt = Clock();
    if (m_native && Ns(m_revision) > 0)
      m_native(raw, info, receipt, Ns(m_revision));
    TRAIN::StationGridCheck check;
    try
    {
      check = TRAIN::ReadStationGrid(raw, receipt);
    }
    catch (const std::exception&)
    {
      return;
    }
    if (check.exposure < Ns(m_revision))
      return;
    auto [it, added] = m_checks.try_emplace(
        check.exposure, Check{raw, rclcpp::Time(receipt),
                              check.aligned ? State::GRID_ALIGNED : State::GRID_CONFLICT});
    if (!added && it->second.raw != raw)
      it->second = {{}, Stamp{}, State::GRID_UNKNOWN};
    auto row = m_station.find(check.exposure);
    if (row != m_station.end())
      Join(row->second);
    while (m_checks.size() > 256)
      m_checks.erase(m_checks.begin());
  }

  void Join(const State& original)
  {
    auto row = original;
    const auto it = m_checks.find(Ns(row.header.stamp));
    if (it != m_checks.end())
    {
      row.station_grid = it->second.grid;
      row.station_received = it->second.received;
      row.station_evidence = it->second.raw;
    }
    if (m_history.Annotate(row))
      m_output->publish(m_history.At("station", Ns(row.header.stamp)));
  }

  void Receive(State row)
  {
    const auto receipt = Clock(), t = Ns(row.header.stamp);
    // Match the native feed's three-second history admission limit.
    // Allow a 50 ms cross-host clock skew but never query future samples.
    if (t <= 0 || receipt - t > 3'000'000'000LL || Ns(row.published) > receipt + 50'000'000)
      return;
    row.received = rclcpp::Time(receipt);
    row.station_grid = State::GRID_UNKNOWN;
    row.station_received = Stamp{};
    row.station_evidence.clear();
    // A repeat from the producer is either identical or an explicit
    // conflict. Do not refresh its receipt or turn a withdrawal into a
    // usable pose via a late grid annotation.
    if (row.camera == "station" && row.header.frame_id == TRAIN::BASE_FRAME)
    {
      const auto existing = m_station.find(t);
      if (existing != m_station.end() && existing->second.generation == row.generation &&
          existing->second.map_revision == row.map_revision)
      {
        auto& original = existing->second;
        row.received = original.received;
        if (row == original || original.status == State::UNAVAILABLE)
          return;
        History::Withdraw(original);
        Join(original);
        if (m_measured)
          m_measured(m_history.At("station", t));
        return;
      }
    }
    if (!m_history.Add(row))
      return;
    if (row.camera == "station")
    {
      m_station[t] = row;
      Join(row);
      if (m_measured)
        m_measured(m_history.At("station", t));
      while (m_station.size() > 256)
        m_station.erase(m_station.begin());
    }
    else
      m_output->publish(m_history.At(row.camera, t));
  }

  rclcpp::Node& m_node;
  int64_t m_clock{};
  History m_history;
  Stamp m_revision;
  std::map<int64_t, Check> m_checks;
  std::map<int64_t, State> m_station;
  rclcpp::Subscription<LOCALIZATION::Stamped>::SharedPtr m_map;
  std::vector<rclcpp::Subscription<State>::SharedPtr> m_inputs;
  rclcpp::Subscription<Text>::SharedPtr m_contact;
  rclcpp::Publisher<State>::SharedPtr m_output;
  rclcpp::Service<Cameras>::SharedPtr m_query;
};
} // namespace OASIS::ROOM
