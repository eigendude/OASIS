/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "optical_input.hpp"

#include "depth/metric.hpp"
#include "train/optical_trace.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <string_view>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

namespace oasis_visualization
{
using namespace OASIS::TRAIN;
using namespace std::chrono_literals;

OpticalInput::OpticalInput(rclcpp::Node& node,
                           const Scene& scene,
                           uint8_t source,
                           const cv::Mat& reference,
                           std::unique_ptr<MetricSurvey> survey,
                           bool fastFalcon,
                           bool promoted,
                           bool compare)
  : m_node(node),
    m_scene(scene),
    m_source(source),
    m_vision(scene, reference),
    m_survey(std::move(survey)),
    m_promoted(promoted),
    m_compare(compare)
{
  if ((fastFalcon && source == 4) || (promoted && source == 16))
    m_epoch.emplace(scene);
  const char* info = source == 16  ? "desk/hd/camera_info"
                     : source == 1 ? "station/image_raw/h264/camera_info"
                     : source == 2 ? "hallway/hd/camera_info"
                     : source == 4 ? "falcon/hd/camera_info"
                                   : "hallway/qhd/depth_camera_info";
  m_cal = node.create_subscription<Info>("/oasis/" + std::string(info), rclcpp::QoS(20),
                                         [this](Info::ConstSharedPtr m)
                                         {
                                           std::lock_guard lock(m_mutex);
                                           m_info.emplace(
                                               rclcpp::Time(m->header.stamp).nanoseconds(), m);
                                           if (m_info.size() > 96)
                                             m_info.erase(m_info.begin());
                                           m_wake.notify_one();
                                         });
  if (source == 1)
    m_video = node.create_subscription<Image>(
        "/oasis/station/sd/image_raw", rclcpp::QoS(4),
        [this](Image::ConstSharedPtr m)
        {
          if (m->width != 640 || m->height != 480 || m->encoding != "bgr8" || m->step < 1920 ||
              m->data.size() != 480ULL * m->step)
            return;
          Push(m->header,
               [m]()
               {
                 cv::Mat out;
                 cv::cvtColor(
                     cv::Mat(480, 640, CV_8UC3, const_cast<uchar*>(m->data.data()), m->step), out,
                     cv::COLOR_BGR2GRAY);
                 return out;
               });
        });
  else if (source == 8)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    const auto transport =
        node.declare_parameter<std::string>("depth_transport", "compressedDepth", descriptor);
    const bool metric = transport == "metric_qhd_v1";
    if (!metric && transport != "compressedDepth")
      throw std::invalid_argument("Unsupported registered depth transport: " + transport);
    RCLCPP_INFO(node.get_logger(), "Registered depth transport %s", transport.c_str());
    auto decoder = std::make_shared<OASIS::DEPTH::Decoder>();
    m_video = node.create_subscription<Depth>(
        "/oasis/hallway/qhd/image_depth_rect/" + transport, rclcpp::QoS(4),
        [this, metric, decoder](Depth::ConstSharedPtr m)
        {
          if (m->header.stamp.sec < 0 || m->header.stamp.nanosec >= 1000000000u)
            return;
          if (metric)
          {
            Push(m->header,
                 [m, decoder]
                 {
                   if (m->format != OASIS::DEPTH::FORMAT)
                     return cv::Mat{};
                   cv::Mat z(OASIS::DEPTH::HEIGHT, OASIS::DEPTH::WIDTH, CV_16UC1);
                   if (!decoder->Decode(m->data, rclcpp::Time(m->header.stamp).nanoseconds(),
                                        {z.data, z.total() * 2}))
                     return cv::Mat{};
                   if constexpr (std::endian::native == std::endian::big)
                     for (auto& v : cv::Mat_<uint16_t>(z))
                       v = (v >> 8) | (v << 8);
                   return z;
                 });
            return;
          }
          // compressedDepth prepends a 12 byte configuration block to 16UC1 PNG
          if (!m->format.starts_with("16UC1; compressedDepth png") || m->data.size() < 36 ||
              m->data.size() > 2000000)
            return;
          Push(m->header,
               [m]()
               {
                 cv::Mat z = cv::imdecode(cv::Mat(1, m->data.size() - 12, CV_8U,
                                                  const_cast<uchar*>(m->data.data() + 12)),
                                          cv::IMREAD_UNCHANGED);
                 return z.type() == CV_16UC1 && z.size() == cv::Size(960, 540) ? z : cv::Mat{};
               });
        });
  }
  else
    m_video = node.create_subscription<Packet>(
        source == 16  ? "/oasis/desk/hd/image_raw/h265"
        : source == 2 ? "/oasis/hallway/hd/image_color/h265"
                      : "/oasis/falcon/hd/image_raw/h264",
        rclcpp::QoS(8),
        [this](Packet::ConstSharedPtr m)
        {
          if (!m->encoding.starts_with(m_source == 4 ? "h264" : "hevc") || m->width != 1920 ||
              m->height != 1080)
            return;
          Push(m->header,
               [this, m]()
               {
                 auto frame = m_decoder.Read(m->data, m->flags & 1, m_source != 4,
                                             rclcpp::Time(m->header.stamp).nanoseconds());
                 if (!frame.empty())
                   RCLCPP_INFO_ONCE(m_node.get_logger(), "Optical VAAPI NV12 range %d",
                                    m_decoder.Range());
                 return frame;
               });
        });
  m_thread = std::thread(&OpticalInput::Run, this);
}
OpticalInput::~OpticalInput()
{
  {
    std::lock_guard lock(m_mutex);
    m_stop = true;
  }
  m_wake.notify_one();
  m_thread.join();
}
std::deque<std::string> OpticalInput::Diagnostics(bool enabled)
{
  std::deque<std::string> rows;
  std::lock_guard lock(m_mutex);
  m_trace = enabled;
  rows.swap(m_notes);
  return rows;
}
void OpticalInput::Note(std::string text)
{
  if (m_notes.size() >= 64)
    m_notes.pop_front();
  m_notes.push_back(std::move(text));
}
void OpticalInput::Reject(const OpticalEvent& e, const char* reason)
{
  if (!m_trace)
    return;
  std::ostringstream out;
  out << "drop " << e.ns << ' ' << int(m_source) << ' ' << e.receipt << ' ' << e.decoded << ' '
      << reason;
  Note(out.str());
}
bool OpticalInput::Registered(const Event& e, int64_t support, int64_t now)
{
  std::lock_guard lock(m_mutex);
  if (!m_registration.Active())
    return false;
  const auto pose = m_pose.find(e.ns);
  if (pose != m_pose.end() && !pose->second)
    return false;
  return e.provisional ? m_registration.Preview(e.ns, support, now)
                       : m_registration.Exact(e.ns, now);
}

// HEVC and metric predictors still need the packet chain for fallback.
// Skip only detector work for an exact, already incorporated native frame.
void OpticalInput::Covered(int64_t ns)
{
  std::lock_guard lock(m_mutex);
  m_pending.erase(ns);
  m_covered.insert(ns);
  while (m_covered.size() > 128)
    m_covered.erase(m_covered.begin());
}
void OpticalInput::Clear()
{
  std::lock_guard lock(m_mutex);
  m_covered.clear();
  ++m_generation;
  m_info.clear();
  m_pose.clear();
  m_registration = {};
  m_complete.clear();
  m_notes.clear();
  m_pending.clear();
  m_queue.clear();
  m_reset = true;
  m_last = 0;
}
std::optional<RegistrationGate::Snapshot> OpticalInput::Registration(const std::string& row,
                                                                     int64_t received)
{
  std::lock_guard lock(m_mutex);
  auto fix = m_registration.Add(row, m_source == 4 ? "falcon" : "desk", received);
  if (fix)
  {
    if (!RegistrationGate::Independent(*fix) || fix->moving || fix->reset)
      Cancel(fix->exposure);
    m_wake.notify_one();
  }
  return fix;
}
void OpticalInput::Cancel(int64_t ns)
{
  for (auto it = m_pending.lower_bound(ns); it != m_pending.end(); ++it)
    it->second.preview.reset();
  std::erase_if(m_complete,
                [ns](const auto& m) { return m.primary.provisional && m.primary.ns >= ns; });
}
void OpticalInput::InvalidPose(int64_t ns)
{
  std::lock_guard lock(m_mutex);
  Cancel(ns);
  m_registration.Invalidate(ns);
  m_pose.emplace(ns, nullptr);
  if (m_pose.size() > 96)
    m_pose.erase(m_pose.begin());
  m_wake.notify_one();
}
void OpticalInput::Pose(Camera::ConstSharedPtr m, bool expectRegistration)
{
  std::lock_guard lock(m_mutex);
  if (expectRegistration)
    m_registration.Expect();
  m_pose.emplace(rclcpp::Time(m->header.stamp).nanoseconds(), m);
  if (m_pose.size() > 96)
    m_pose.erase(m_pose.begin());
  m_wake.notify_one();
}
void OpticalInput::Complete(Measurement measurement)
{
  if (m_complete.size() >= 64)
  {
    Reject(m_complete.front().primary, "result-overflow");
    m_complete.pop_front();
  }
  m_complete.push_back(std::move(measurement));
}
std::deque<OpticalInput::Measurement> OpticalInput::Drain()
{
  std::deque<Measurement> events;
  std::lock_guard lock(m_mutex);
  events.swap(m_complete);
  return events;
}
void OpticalInput::Push(const std_msgs::msg::Header& header, std::function<cv::Mat()> read)
{
  const int64_t ns = rclcpp::Time(header.stamp).nanoseconds(), now = m_node.now().nanoseconds();
  std::lock_guard lock(m_mutex);
  Job job;
  job.event.ns = ns;
  job.event.receipt = now;
  job.event.source = m_source;
  if (ns <= 0 || ns > now + 50000000 || now - ns > 3000000000LL)
    return Reject(job.event, "clock");
  // Never feed an old or duplicate access unit to a live decoder
  if (m_source != 1 && ns <= m_last)
    return Reject(job.event, "order");
  m_last = ns;
  if (m_queue.size() >= 8)
  {
    for (const auto& item : m_queue)
      Reject(item.event, "overflow");
    m_queue.clear();
    m_reset = true;
    RCLCPP_WARN(m_node.get_logger(), "Optical queue overflow %d", m_source);
  }
  job.frame = header.frame_id;
  job.read = std::move(read);
  job.generation = m_generation;
  m_queue.push_back(std::move(job));
  m_wake.notify_one();
}
bool OpticalInput::Ready(Job& job, Lens& lens)
{
  const auto ns = job.event.ns;
  auto cal = m_info.find(ns);
  if (cal == m_info.end())
    return false;
  job.waiting = "invalid-calibration";
  const auto& info = *cal->second;
  const char* frame = m_source == 16  ? "desk_camera_optical_frame"
                      : m_source == 1 ? "camera"
                      : m_source == 4 ? "camera_link"
                                      : "kinect2_rgb_optical_frame";
  if (job.frame != frame || info.header.frame_id != frame ||
      info.width != unsigned(job.pixels.cols) ||
      info.height != (m_source == 1   ? 480U
                      : m_source == 8 ? 540U
                                      : 1080U) ||
      (m_source == 4 ? (info.distortion_model != "equidistant" || info.d.size() != 4)
                     : (info.distortion_model != "plumb_bob" || info.d.size() != 5)))
    return false;
  lens.k = cv::Matx33d(info.k.data());
  lens.fisheye = m_source == 4;
  std::copy(info.d.begin(), info.d.end(), lens.d.val);
  if (!cv::checkRange(lens.k) || !cv::checkRange(lens.d) || lens.k(0, 0) < 100 ||
      lens.k(1, 1) < 100)
    return false;
  if (m_source == 1)
  {
    if (cv::norm(lens.k - m_scene.stationK) > .1 ||
        cv::norm(cv::Mat(lens.d).reshape(1, 1), m_scene.stationD) > .0001)
      return false;
  }
  job.waiting = "pose-missing";
  // The exact pose wins if it arrived while scoring or awaiting CameraInfo
  if (job.preview)
    Release(job, lens);
  auto it = m_pose.upper_bound(ns);
  if (it == m_pose.begin())
    return false;
  --it;
  // Independent Kinect waits. Depth may hold the last confirmed fixed
  // mount for one color interval plus one lost frame.
  if (ns - it->first > (m_source == 8 ? 135000000 : 0))
    return false;
  if (m_registration.Active() && !m_registration.Exact(ns, m_node.now().nanoseconds()))
  {
    job.waiting = "registration-unsupported";
    return false;
  }
  job.waiting = "invalid-pose";
  job.poseNs = it->first;
  if (!it->second)
    return false;
  const auto& pose = it->second->pose;
  if (it->second->header.frame_id != BASE_FRAME)
    return false;
  lens.optical = Transform(pose).inv();
  lens.covariance = cv::Matx<double, 6, 6>(pose.covariance.data());
  if (!cv::checkRange(lens.optical.matrix) || !cv::checkRange(lens.covariance))
    return false;
  for (int i = 0; i < 6; i++)
    if (lens.covariance(i, i) <= 0)
      return false;
  return true;
}
void OpticalInput::Release(Job& job, const Lens& calibration)
{
  auto preview = std::move(*job.preview);
  job.preview.reset();
  auto& e = preview.event;
  if (preview.lens.k != calibration.k || preview.lens.d != calibration.d ||
      preview.lens.fisheye != calibration.fisheye || m_pose.contains(e.ns) ||
      !m_registration.Preview(e.ns, preview.anchor, m_node.now().nanoseconds()))
    return;
  if (m_trace)
    Note(TraceLens(m_scene, e, preview.anchor, preview.lens));
  Complete({std::move(e), {}});
}

void OpticalInput::Run()
{
  bool announced = false;
  std::unique_lock lock(m_mutex);
  while (!m_stop)
  {
    if (m_reset)
    {
      m_reset = false;
      m_decoder.Reset();
      if (m_epoch)
        m_epoch.emplace(m_scene);
    }
    if (!m_queue.empty())
    {
      Job job = std::move(m_queue.front());
      m_queue.pop_front();
      lock.unlock();
      try
      {
        job.pixels = job.read();
      }
      catch (const std::exception& ex)
      {
        RCLCPP_WARN_THROTTLE(m_node.get_logger(), *m_node.get_clock(), 5000,
                             "Optical decode %d: %s", m_source, ex.what());
      }
      job.event.decoded = m_node.now().nanoseconds();
      job.read = {};
      lock.lock();
      if (job.generation != m_generation || m_covered.erase(job.event.ns))
        continue;
      if (job.pixels.empty())
        Reject(job.event, "decode");
      else if (m_pending.contains(job.event.ns))
        Reject(job.event, "duplicate");
      else
        m_pending.emplace(job.event.ns, std::move(job));
    }
    const auto now = m_node.now().nanoseconds();
    // At 15 Hz up to 45 pending HD frames, each 3.11 MB. Never let one
    // missing registration block later frames or the other workers.
    while (!m_pending.empty() &&
           (m_pending.size() > 48 || now - m_pending.begin()->first > 3000000000LL))
    {
      const auto& pending = m_pending.begin()->second;
      Reject(pending.event, pending.waiting);
      m_pending.erase(m_pending.begin());
    }
    Lens lens;
    auto it = std::find_if(m_pending.begin(), m_pending.end(),
                           [&](auto& item) { return Ready(item.second, lens); });
    // An uncalibrated Desk still supplies pixels and landmarks to the HUD.
    // Retire unsupported exposures as soon as their own metadata arrives.
    if (m_source == 16)
      for (auto item = m_pending.begin(); item != it;)
      {
        if (std::string_view(item->second.waiting) == "invalid-calibration")
        {
          Reject(item->second.event, item->second.waiting);
          item = m_pending.erase(item);
        }
        else
          ++item;
      }
    if (it == m_pending.end() && m_epoch)
    {
      // Overlap the vehicle search with both registration and calibration
      // delivery. A speculative score stays private until this exposure's
      // frame, grid, distortion and all intrinsics match exactly.
      auto preview =
          std::find_if(m_pending.begin(), m_pending.end(),
                       [&](const auto& item)
                       {
                         const std::string_view wait = item.second.waiting;
                         return !item.second.attempted && item.first > m_epoch->Stamp() &&
                                !m_pose.contains(item.first) &&
                                (wait == "pose-missing" || wait == "calibration-missing");
                       });
      if (preview != m_pending.end())
      {
        auto& pending = preview->second;
        pending.attempted = true;
        if (!m_registration.Preview(pending.event.ns, m_epoch->Stamp(), now))
          continue;
        Lens calibration = m_epoch->Estimate();
        if (m_info.contains(pending.event.ns) &&
            (Ready(pending, calibration) || std::string_view(pending.waiting) != "pose-missing"))
          continue;
        auto job = pending;
        auto& e = job.event;
        e.provisional = true;
        e.backlog = m_queue.size() + m_pending.size() - 1;
        lock.unlock();
        try
        {
          double shift;
          auto held = m_epoch->Project(e.ns, calibration, job.pixels.rowRange(0, 1080), shift);
          if (held)
          {
            e.ready = m_node.now().nanoseconds();
            m_vision.Measure(e, *held, job.pixels);
            e.done = m_node.now().nanoseconds();
            lock.lock();
            // Clear may have discarded the pending job while unlocked
            if (job.generation == m_generation && e.count && !m_pose.contains(e.ns))
              pending.preview.emplace(Preview{std::move(e), *held, m_epoch->Stamp()});
          }
        }
        catch (const std::exception& ex)
        {
          RCLCPP_WARN_THROTTLE(m_node.get_logger(), *m_node.get_clock(), 5000,
                               "Optical preview %d: %s", m_source, ex.what());
        }
        if (!lock.owns_lock())
          lock.lock();
        continue;
      }
    }
    if (it == m_pending.end())
    {
      if (m_queue.empty())
        m_wake.wait_for(lock, 20ms);
      continue;
    }
    Job job = std::move(it->second);
    m_pending.erase(it);
    job.event.ready = m_node.now().nanoseconds();
    job.event.backlog = m_queue.size() + m_pending.size();
    const bool tracing = m_trace;
    lock.unlock();
    bool failed = false;
    const bool metric = m_source == 8 && (m_promoted || m_compare);
    const bool compatible = metric && m_survey && m_survey->Compatible(lens);
    const bool volume = !m_promoted || m_compare;
    try
    {
      if (!announced)
      {
        RCLCPP_INFO(m_node.get_logger(), "Optical source=%d frame=%s width=%d VAAPI=%d range=%d",
                    m_source, job.frame.c_str(), job.pixels.cols,
                    m_source == 2 || m_source == 4 || m_source == 16, m_decoder.Range());
        announced = true;
      }
      // Both detectors need the same RGB veto strip. Skip the volume
      // hypotheses entirely when only changed surfaces are requested.
      if (!metric || compatible || volume)
        m_vision.Measure(job.event, lens, job.pixels, volume);
    }
    catch (const std::exception& ex)
    {
      failed = true;
      job.event.count = 0;
      RCLCPP_WARN_THROTTLE(m_node.get_logger(), *m_node.get_clock(), 5000, "Optical measure %d: %s",
                           m_source, ex.what());
    }
    job.event.done = m_node.now().nanoseconds();
    Measurement result{std::move(job.event), {}};
    if (metric)
    {
      auto changed = result.primary;
      changed.count = 0;
      changed.peaks = {};
      if (compatible && !failed)
      {
        try
        {
          const auto pair = m_survey->Measure(job.pixels).hybrid;
          for (const auto& peak : {pair.first.peak, pair.rival.peak})
            if (peak.score > 0)
              changed.peaks[changed.count++] = peak;
          RCLCPP_INFO_ONCE(m_node.get_logger(), "Registered changed-depth sweep active");
        }
        catch (const std::exception& ex)
        {
          changed.corridor.reset();
          RCLCPP_WARN_THROTTLE(m_node.get_logger(), *m_node.get_clock(), 5000, "Changed depth: %s",
                               ex.what());
        }
      }
      else
      {
        changed.corridor.reset();
        RCLCPP_WARN_THROTTLE(m_node.get_logger(), *m_node.get_clock(), 5000,
                             "No compatible background, suppressing changed depth");
      }
      changed.done = m_node.now().nanoseconds();
      if (m_promoted)
        std::swap(changed, result.primary);
      if (m_compare)
        result.alternate = std::move(changed);
    }
    auto row = tracing ? TraceLens(m_scene, result.primary, job.poseNs, lens) : std::string{};
    lock.lock();
    if (job.generation != m_generation)
      continue;
    if (tracing)
      Note(std::move(row));
    if (failed)
      Reject(result.primary, "measurement-error");
    const auto ns = result.primary.ns;
    Complete(std::move(result));
    if (m_epoch && !failed)
    {
      const bool persistent = m_registration.Active();
      lock.unlock();
      try
      {
        m_epoch->Observe(ns, lens, job.pixels.rowRange(0, 1080), persistent);
      }
      catch (const std::exception& ex)
      {
        m_epoch.emplace(m_scene);
        RCLCPP_WARN_THROTTLE(m_node.get_logger(), *m_node.get_clock(), 5000, "Optical anchor: %s",
                             ex.what());
      }
      lock.lock();
    }
  }
}
} // namespace oasis_visualization
