/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "camera/ros/DeskPublisher.hpp"

#include "camera/desk/Measurement.hpp"

#include <iomanip>
#include <sstream>

namespace OASIS::ROS
{
using namespace Camera;
using namespace Camera::Desk;
struct DeskPublisher::Worker
{
  Measurement detector;
};

DeskPublisher::DeskPublisher(rclcpp::Node& node,
                             const std::string& survey,
                             const CaptureStats& stats)
  : m_node(node), m_stats(stats)
{
  auto qos = rclcpp::SensorDataQoS().keep_last(8);
  m_publisher = node.create_publisher<String>("/macbook/optical/desk", qos);
  m_worker.reset(new Worker{Measurement(
      survey, [this] { return m_node.now().nanoseconds(); },
      [this](const std::string& row)
      {
        String msg;
        msg.data = row;
        m_publisher->publish(msg);
      })});
  m_registration =
      node.create_subscription<String>("/oasis/desk/registration", qos,
                                       [this](const String& row)
                                       {
                                         const auto received = m_node.now().nanoseconds();
                                         std::lock_guard lock(m_mutex);
                                         // Bound malformed status rows and bursts independently of camera rate
                                         if (row.data.size() > 16384 || m_fixes.size() >= 32)
                                         {
                                           ++m_lost;
                                           return;
                                         }
                                         m_fixes.emplace_back(received, row.data);
                                         m_ready.notify_one();
                                       });
  m_thread = std::thread(&DeskPublisher::Run, this);
}

DeskPublisher::~DeskPublisher()
{
  {
    std::lock_guard lock(m_mutex);
    m_stop = true;
    m_ready.notify_one();
  }
  m_thread.join();
}

void DeskPublisher::Offer(std::shared_ptr<const Frame> frame, const Info& info)
{
  Input next{std::move(frame), info, Tick()};
  std::unique_lock lock(m_mutex, std::try_to_lock);
  if (!lock || m_stop)
  {
    ++m_displaced;
    return;
  }
  if (m_next)
    ++m_displaced;
  m_next = std::move(next);
  m_ready.notify_one();
}

void DeskPublisher::Run()
{
  using namespace std::chrono_literals;
  auto& detector = m_worker->detector;
  BgrConverter unused;
  uint64_t lost = 0;
  for (;;)
  {
    std::optional<Input> input;
    decltype(m_fixes) fixes;
    {
      std::unique_lock lock(m_mutex);
      // Wake on idle expiry as well as frames and independent poses
      m_ready.wait_for(lock, 10ms, [&] { return m_stop || m_next || !m_fixes.empty(); });
      if (m_stop)
        break;
      fixes.swap(m_fixes);
      input.swap(m_next);
    }
    try
    {
      if (lost != m_lost)
      {
        lost = m_lost;
        detector.LostRegistration();
      }
      Exposure e;
      if (input)
      {
        const auto& cal = input->info;
        auto frame = std::move(input->frame);
        e.stamp = frame->stamp;
        e.clock = frame->clock;
        e.available = input->available;
        e.displaced = m_displaced;
        e.lost = m_lost;
        e.drops = m_stats.dropped;
        e.replaced = m_stats.replaced;
        e.taken = Tick();
        const auto cpu = CpuNs();
        e.aperture = frame->ExposureNs();
        const auto color = frame->GetColor();
        std::ostringstream key;
        key.imbue(std::locale::classic());
        key << std::setprecision(17) << cal.header.frame_id << ' ' << cal.width << ' ' << cal.height
            << ' ' << cal.distortion_model;
        for (auto x : cal.k)
          key << ' ' << x;
        for (auto x : cal.d)
          key << ' ' << x;
        for (auto x : cal.r)
          key << ' ' << x;
        for (auto x : cal.p)
          key << ' ' << x;
        key << ' ' << cal.binning_x << ' ' << cal.binning_y << ' ' << cal.roi.x_offset << ' '
            << cal.roi.y_offset << ' ' << cal.roi.width << ' ' << cal.roi.height << ' '
            << cal.roi.do_rectify;
        e.calibration = Sha256(key.str());
        if (Supported(color) && cal.header.frame_id == "desk_camera_optical_frame" &&
            cal.width == 1920 && cal.height == 1080 && cal.distortion_model == "plumb_bob" &&
            cal.d.size() == 5 && cal.binning_x <= 1 && cal.binning_y <= 1 && !cal.roi.width &&
            !cal.roi.height && !cal.roi.x_offset && !cal.roi.y_offset && !cal.roi.do_rectify &&
            std::all_of(cal.p.begin(), cal.p.end(), [](auto x) { return std::isfinite(x); }) &&
            std::all_of(cal.r.begin(), cal.r.end(), [](auto x) { return std::isfinite(x); }))
        {
          e.lens.k = cv::Matx33d(cal.k.data());
          e.lens.d = cv::Vec<double, 5>(cal.d.data());
          e.image.create(1620, 1920, CV_8UC1);
          // One stride-aware pack for delayed pose correction. No BGR branch.
          frame->Write({e.image.data, e.image.total()}, {}, unused, {});
        }
        frame.reset();
        e.packed = Tick();
        e.copyCpu = CpuNs() - cpu;
      }
      for (const auto& [received, row] : fixes)
        detector.Register(row, received);
      if (input)
        detector.Push(std::move(e));
      detector.Expire();
    }
    catch (const std::exception& error)
    {
      ++m_lost;
      RCLCPP_WARN_THROTTLE(m_node.get_logger(), *m_node.get_clock(), 5000, "Desk measurement: %s",
                           error.what());
    }
  }
  if (rclcpp::ok())
  {
    try
    {
      detector.Expire(true);
    }
    catch (const std::exception& error)
    {
      RCLCPP_WARN(m_node.get_logger(), "Desk closure: %s", error.what());
    }
  }
}
} // namespace OASIS::ROS
