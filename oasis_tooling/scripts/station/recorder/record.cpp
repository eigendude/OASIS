/*
 * Copyright (C) 2026 Garrett Brown
 * This file is part of OASIS - https://github.com/eigendude/OASIS
 * SPDX-License-Identifier: Apache-2.0
 */
// Passive serialized take loop with asynchronous recording.
// No traction writer, image decoding or storage waits on the acquisition path.
#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <mutex>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sys/socket.h>

namespace fs = std::filesystem;
using namespace std::chrono;
using namespace std::chrono_literals;
namespace
{
template<class Clock>
int64_t ns()
{
  return duration_cast<nanoseconds>(Clock::now().time_since_epoch()).count();
}

class Reader
{
public:
  std::ofstream stream;
  std::shared_ptr<rclcpp::GenericSubscription> sub;
  steady_clock::time_point last{};
  uint64_t packets = 0, gaps = 0, reordered = 0;
  int64_t sequence = 0;
};

// Single producer, one ordered storage thread. Limit both packet and byte
// backlog. Overflow invalidates the recording and stops its keepalive.
class Buffer
{
  using Item = std::pair<Reader*, std::vector<uint8_t>>;
  std::mutex lock;
  std::condition_variable readable;
  std::deque<Item> items;
  size_t bytes = 0;
  bool closing = false;
  std::thread consumer;
  void drain()
  {
    try
    {
      for (;;)
      {
        std::unique_lock guard(lock);
        readable.wait(guard, [&] { return closing || !items.empty(); });
        if (items.empty())
          return;
        Item item = std::move(items.front());
        items.pop_front();
        bytes -= item.second.size();
        guard.unlock();
        item.first->stream.write(reinterpret_cast<const char*>(item.second.data()),
                                 item.second.size());
        ++written;
      }
    }
    catch (const std::exception& error)
    {
      std::cerr << error.what() << std::endl;
      failed = true;
    }
  }

public:
  size_t peak = 0, written = 0;
  std::atomic<bool> failed{false};
  Buffer() : consumer() { consumer = std::thread(&Buffer::drain, this); }
  ~Buffer() { close(); }
  void close()
  {
    {
      std::lock_guard guard(lock);
      closing = true;
    }
    readable.notify_one();
    if (consumer.joinable())
      consumer.join();
  }
  bool offer(Reader& reader, std::vector<uint8_t> data)
  {
    std::lock_guard guard(lock);
    if (failed || items.size() >= 512 || bytes + data.size() > 32 * 1024 * 1024)
      return false;
    bytes += data.size();
    peak = std::max(peak, bytes);
    items.emplace_back(&reader, std::move(data));
    readable.notify_one();
    return true;
  }
};
} // namespace
int main(int argc, char** argv)
{
  if (argc != 4)
    return 2;
  const fs::path dir = argv[1];
  const int heartbeat = std::stoi(argv[3]);
  const auto total = seconds(std::stoi(argv[2]));
  if (total < 1s || total > 465s || !fs::create_directory(dir))
    return 2;
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("station_study_reader",
                                             rclcpp::NodeOptions()
                                                 .enable_rosout(false)
                                                 .start_parameter_services(false)
                                                 .start_parameter_event_publisher(false));
  std::map<std::string, Reader> readers;
  auto add = [&](std::string key, std::string type, std::string topic)
  {
    auto& r = readers[key];
    r.stream.exceptions(std::ios::failbit | std::ios::badbit);
    r.stream.open(dir / (key + ".cdr"), std::ios::binary);
    r.sub =
        node->create_generic_subscription("/oasis/" + topic, type, rclcpp::QoS(64).best_effort(),
                                          [](std::shared_ptr<const rclcpp::SerializedMessage>) {});
  };
  add("camera", "ffmpeg_image_transport_msgs/msg/FFMPEGPacket", "station/image_raw/h264");
  add("info", "sensor_msgs/msg/CameraInfo", "station/image_raw/h264/camera_info");
  for (std::string i : {"0", "1"})
  {
    add("direct" + i + ".v3", "oasis_msgs/msg/PowerMeterV3", "power_meter_" + i + "/v3/unfiltered");
    add("power" + i + ".v3", "oasis_msgs/msg/PowerMeterV3",
        "station/power/power_meter_" + i + "/v3");
  }
  add("rail", "std_msgs/msg/UInt32MultiArray", "rail_scan");
  add("analog", "oasis_msgs/msg/AnalogReadings", "conductor/analog_readings");
  add("uncertainty", "oasis_msgs/msg/RailUncertainty", "rail_uncertainty");
  add("joint.v3", "std_msgs/msg/String", "train_measurements/v3");
  add("state", "oasis_msgs/msg/ConductorState", "station/conductor_state");
  Buffer buffer;
  rclcpp::SerializedMessage data(131072);
  rclcpp::MessageInfo info;
  auto next = steady_clock::now();
  auto end = next + total;
  bool ready = false;
  bool camera_outage = false;
  size_t drops = 0;
  std::cout << "start_ns " << ns<system_clock>() << std::endl;
  while (rclcpp::ok() && steady_clock::now() < end && !fs::exists(dir / "end") && !drops &&
         !buffer.failed)
  {
    for (auto& [key, r] : readers)
    {
      for (int i = 0; i < 10 && r.sub->take_serialized(data, info); ++i)
      {
        const auto& s = data.get_rcl_serialized_message();
        const auto& m = info.get_rmw_message_info();
        // Little-endian Station format v2. DDS clocks are distinct from take.
        const uint32_t n = s.buffer_length;
        int64_t h[] = {ns<system_clock>(),
                       ns<steady_clock>(),
                       m.source_timestamp,
                       m.received_timestamp,
                       static_cast<int64_t>(m.publication_sequence_number),
                       static_cast<int64_t>(m.reception_sequence_number)};
        if (s.buffer_length != n || n > 1024 * 1024)
        {
          ++drops;
          break;
        }
        std::vector<uint8_t> packet(sizeof(n) + sizeof(h) + n);
        std::memcpy(packet.data(), &n, sizeof(n));
        std::memcpy(packet.data() + sizeof(n), h, sizeof(h));
        std::memcpy(packet.data() + sizeof(n) + sizeof(h), s.buffer, n);
        if (!buffer.offer(r, std::move(packet)))
        {
          ++drops;
          break;
        }
        if (r.packets && h[4] > r.sequence + 1)
          r.gaps += h[4] - r.sequence - 1;
        if (r.packets && h[4] <= r.sequence)
          ++r.reordered;
        r.sequence = h[4];
        ++r.packets;
        r.last = steady_clock::now();
      }
    }
    auto now = steady_clock::now();
    if (now >= next)
    {
      bool good = true;
      for (const auto& [key, r] : readers)
      {
        const bool live = r.packets && now - r.last < 215ms && r.sub->get_publisher_count() == 1;
        // Keep recording outages after discovery. Report incomplete camera
        // coverage at closure without interrupting the electrical heartbeat
        if (ready && (key == "camera" || key == "info"))
          camera_outage |= !live;
        else
          good &= live;
      }
      if (good && !drops && !buffer.failed)
      {
        // Never wait for filesystem metadata on the heartbeat path.
        // A full or lost control channel invalidates recorder health.
        const int64_t stamp = ns<steady_clock>();
        if (send(heartbeat, &stamp, sizeof(stamp), MSG_DONTWAIT | MSG_NOSIGNAL) != sizeof(stamp))
        {
          ++drops;
          break;
        }
        ready = true;
      }
      next = now + 65ms;
    }
    std::this_thread::sleep_for(30ms);
  }
  std::cout << "stop_ns " << ns<system_clock>() << std::endl;
  buffer.close();
  std::cout << "camera_outage " << camera_outage << std::endl;
  for (auto& [k, r] : readers)
  {
    r.stream.close();
    std::cout << k << " " << r.packets << " gaps " << r.gaps << " reordered " << r.reordered
              << std::endl;
  }
  std::cout << "peak_bytes " << buffer.peak << " written " << buffer.written << " dropped " << drops
            << " failed " << buffer.failed << std::endl;
  if (rclcpp::ok())
    rclcpp::shutdown();
  return ready && !camera_outage && !drops && !buffer.failed && fs::exists(dir / "end") ? 0 : 1;
}
