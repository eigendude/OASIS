// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#include "electrical.hpp"
#include "supervisor.hpp"

#include <charconv>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/wait_set.hpp>
#include <sys/socket.h>

using namespace std::chrono_literals;
namespace e = station::electric;
using station::ns;
namespace
{
struct Channel
{
  const char* name;
  const char* type;
};
constexpr Channel topics[e::Channels] = {
    {"conductor/analog_readings", "oasis_msgs/msg/AnalogReadings"},
    {"rail_scan", "std_msgs/msg/UInt32MultiArray"},
    {"power_meter_0/v3/unfiltered", "oasis_msgs/msg/PowerMeterV3"},
    {"power_meter_1/v3/unfiltered", "oasis_msgs/msg/PowerMeterV3"},
    {"station/power/power_meter_0/v3", "oasis_msgs/msg/PowerMeterV3"},
    {"station/power/power_meter_1/v3", "oasis_msgs/msg/PowerMeterV3"},
    {"station/conductor_state", "oasis_msgs/msg/ConductorState"},
    {"rail_uncertainty", "oasis_msgs/msg/RailUncertainty"}};
struct Record
{
  e::Packet packet;
  int64_t start, cpu, source, ready, version, rail, pair, flags, issue, graph;
};
struct Worker
{
  e::Intake bus;
  e::Pipe<Record, 2048> evidence;
  std::atomic<bool> done{false}, closing{false};
  int code = 0;
  bool monitor = false;
  uint64_t records = 0, queries = 0;
  void drain(std::ofstream& output, std::ofstream& trace)
  {
    Record r{};
    std::array<int64_t, 11> q{};
    while (!closing || !evidence.empty() || !bus.queries.empty())
    {
      bool found = false;
      if (evidence.pop(r))
      {
        if (!monitor || records < 300000)
          output.write(reinterpret_cast<const char*>(&r), sizeof r);
        ++records;
        found = true;
      }
      if (bus.queries.pop(q))
      {
        if (!monitor || queries < 45000)
          trace.write(reinterpret_cast<const char*>(&q), sizeof q);
        ++queries;
        found = true;
      }
      if (!trace || !output)
        bus.fault.fetch_or(e::Archive);
      if (!found)
        std::this_thread::sleep_for(2ms);
    }
  }
  void acquire(const std::shared_ptr<rclcpp::Node>& node)
  {
    int64_t generation = ns();
    rclcpp::WaitSet wait;
    std::array<std::shared_ptr<rclcpp::GenericSubscription>, e::Channels> readers;
    for (size_t k = 0; k < readers.size(); ++k)
    {
      readers[k] = node->create_generic_subscription(
          std::string("/oasis/") + topics[k].name, topics[k].type,
          rclcpp::QoS(e::reader_depth).best_effort(),
          [](std::shared_ptr<const rclcpp::SerializedMessage>) {});
      wait.add_subscription(readers[k]);
    }
    rclcpp::SerializedMessage data(e::max_payload);
    rclcpp::MessageInfo info;
    // In continuous read-only observation a nonzero sample is evidence,
    // not an idle assertion. The existing unpowered check stays strict.
    e::Join join(!monitor);
    int64_t graph = 0;
    bool ready = false;
    bool drain_all = false;
    while (!done && rclcpp::ok())
    {
      if (ns() - graph >= 50 * e::ms)
      {
        bool valid = true;
        for (const auto& sub : readers)
          valid &= sub->get_publisher_count() == 1;
        if (ready && !valid)
          bus.fault.fetch_or(e::Graph);
        ready |= valid;
        if (valid)
          graph = ns();
        else if (!ready)
        {
          std::this_thread::sleep_for(5ms);
          continue;
        }
      }
      auto signal = wait.wait(10ms);
      auto wake = ns();
      if (signal.kind() != rclcpp::WaitResultKind::Ready)
        continue;
      for (int round = 0; round < 8 && !done; ++round)
      {
        // At most one priority sweep before a full read if the lagging
        // branches have no queued data. Never spin or wait for a pair.
        auto backlog = drain_all ? 0u : join.initial_backlog();
        drain_all = false;
        bool any = false;
        for (size_t i = 0; i < readers.size(); ++i)
        {
          if (backlog && !(backlog & (1u << i)))
            continue;
          Record rec{};
          auto& p = rec.packet;
          p.begin = ns();
          if (!readers[i]->take_serialized(data, info))
            continue;
          any = true;
          p.taken = ns();
          p.wall = ns(CLOCK_REALTIME);
          p.notified = wake;
          p.generation = generation;
          p.channel = i;
          auto& m = info.get_rmw_message_info();
          p.published = m.source_timestamp;
          p.received = m.received_timestamp;
          p.sequence = m.publication_sequence_number;
          p.reception = m.reception_sequence_number;
          static_assert(sizeof(m.publisher_gid.data) <= 32);
          std::memcpy(p.gid.data(), m.publisher_gid.data, sizeof(m.publisher_gid.data));
          auto& msg = data.get_rcl_serialized_message();
          if (msg.buffer_length > p.data.size())
          {
            bus.fault.fetch_or(e::Overflow);
            continue;
          }
          p.size = msg.buffer_length;
          std::memcpy(p.data.data(), msg.buffer, p.size);
          auto cpu = ns(CLOCK_THREAD_CPUTIME_ID);
          rec.start = ns();
          auto result = join.accept(p);
          auto& s = result.snapshot;
          s.ready = rec.ready = ns();
          rec.cpu = ns(CLOCK_THREAD_CPUTIME_ID) - cpu;
          rec.source = result.source;
          rec.version = s.version;
          rec.rail = s.rail_ns;
          rec.pair = s.power_ns;
          rec.flags = s.flags;
          rec.issue = result.fault;
          rec.graph = graph;
          if (!evidence.offer(rec))
            bus.fault.fetch_or(e::Archive);
          bus.offer(s);
        }
        if (!any)
        {
          if (!backlog)
            break;
          drain_all = true;
        }
      }
    }
  }
};
} // namespace
int main(int argc, char** argv)
{
  bool monitor = argc == 6 && std::string(argv[5]) == "--monitor";
  if (!monitor && argc != 5)
    return 64;
  int fd[3]{};
  for (int i = 0; i < 3; ++i)
  {
    auto a = argv[i + 1];
    auto end = a + std::strlen(a);
    auto result = std::from_chars(a, end, fd[i]);
    if (result.ec != std::errc{} || result.ptr != end || fd[i] < 3)
      return 64;
  }
  bool discard = monitor && std::string(argv[4]) == "-";
  if (!discard && !std::filesystem::create_directory(argv[4]))
    return 65;
  auto dir = std::filesystem::path(argv[4]);
  std::ofstream data(discard ? "/dev/null" : dir / "input.bin", std::ios::binary),
      trace(discard ? "/dev/null" : dir / "decisions.bin", std::ios::binary);
  if (!data || !trace)
    return 66;
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<rclcpp::Node>("station_read_only_intake",
                                             rclcpp::NodeOptions()
                                                 .enable_rosout(false)
                                                 .start_parameter_services(false)
                                                 .start_parameter_event_publisher(false));
  auto w = std::make_unique<Worker>();
  w->monitor = monitor;
  std::thread archive([&] { w->drain(data, trace); });
  std::thread control(
      [&]
      {
        w->code = station::observe(fd[0], fd[1], fd[2], w->bus);
        w->done = true;
      });
  try
  {
    w->acquire(node);
  }
  catch (const std::exception& ex)
  {
    std::cerr << ex.what() << '\n';
    w->bus.fault.fetch_or(e::Invalid);
  }
  if (!w->done)
    shutdown(fd[0], SHUT_RDWR);
  control.join();
  w->closing = true;
  archive.join();
  data.close();
  trace.close();
  std::cout << "size " << sizeof(Record) << " records " << w->records << " requests " << w->queries
            << " stop " << w->code << " fault " << w->bus.fault.load() << '\n';
  rclcpp::shutdown();
  return data && trace && w->records && w->queries && !w->bus.fault && w->code == station::Operator
             ? 0
             : 1;
}
