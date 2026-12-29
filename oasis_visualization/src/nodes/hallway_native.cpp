/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "localization/exposure.hpp"
#include "train/hallway_wire.hpp"
#include "train/messages.hpp"

#include <atomic>
#include <bit>
#include <condition_variable>
#include <filesystem>
#include <fstream>
#include <thread>

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/string.hpp>

namespace oasis_visualization
{
using namespace OASIS::TRAIN;
namespace
{
using Image = sensor_msgs::msg::Image;
using Info = sensor_msgs::msg::CameraInfo;
using PoseMessage = geometry_msgs::msg::PoseWithCovarianceStamped;
using Text = std_msgs::msg::String;
constexpr std::string_view frame = "kinect2_rgb_optical_frame";
int64_t Nanos(clockid_t clock)
{
  timespec ts{};
  clock_gettime(clock, &ts);
  return ts.tv_sec * 1000000000LL + ts.tv_nsec;
}

int64_t Stamp(const std_msgs::msg::Header& h)
{
  if (h.stamp.sec < 0 || h.stamp.nanosec >= 1000000000)
    return 0;
  return rclcpp::Time(h.stamp).nanoseconds();
}

std::string Digest(const std::filesystem::path& path)
{
  std::ifstream in(path, std::ios::binary);
  if (!in)
    throw std::runtime_error("Missing " + path.string());
  return HallwayDigest(std::string(std::istreambuf_iterator<char>(in), {}));
}

bool Calibrate(const Image& image, const Info& i, const PoseMessage& p, bool depth, Lens& lens)
{
  const auto& q = p.pose.pose.orientation;
  const double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
  if (image.header.frame_id != frame || i.header.frame_id != frame ||
      p.header.frame_id != BASE_FRAME || i.width != image.width || i.height != image.height ||
      i.distortion_model != "plumb_bob" || i.d.size() != 5 || !std::isfinite(norm) ||
      std::abs(norm - 1) > .001 || image.width != (depth ? 960u : 1920u) ||
      image.height != (depth ? 540u : 1080u) || image.encoding != (depth ? "16UC1" : "bgr8") ||
      image.step < image.width * (depth ? 2u : 3u) ||
      image.data.size() != size_t(image.step) * image.height ||
      (depth &&
       (image.step % 2 || bool(image.is_bigendian) != (std::endian::native == std::endian::big))))
    return false;
  lens.optical = Transform(p.pose).inv();
  lens.covariance = decltype(lens.covariance)(p.pose.covariance.data());
  lens.k = cv::Matx33d(i.k.data());
  std::copy_n(i.d.data(), 5, lens.d.val);
  return true;
}
} // namespace

// Load once per sensor inside the existing Kinect component container
class HallwayNative final : public rclcpp::Node
{
  struct Frame
  {
    Image::ConstSharedPtr pixels; // Shared bridge buffer, no conversion
    HallwayRow row;
  };

public:
  explicit HallwayNative(const rclcpp::NodeOptions& options)
    : Node("hallway_native", options), m_scene(SurveyPath())
  {
    rcl_interfaces::msg::ParameterDescriptor startup;
    startup.read_only = true;
    const auto bit = declare_parameter<int>("source_id", 2, startup);
    m_stream.depth = bit == 8;
    m_stream.compact = declare_parameter<bool>("compact", true, startup);
    m_stream.track = declare_parameter<std::string>("track_sha256", "", startup);
    if ((bit != 2 && bit != 8) || m_stream.track.size() != 64 ||
        m_stream.track.find_first_not_of("0123456789abcdef") != std::string::npos ||
        !get_node_options().use_intra_process_comms())
      throw std::invalid_argument(
          "Expected intra-process Kinect, source 2 or 8 and survey SHA-256");
    m_stream.geometry = Digest(SurveyPath());
    m_stream.generation = now().nanoseconds();
    m_out = create_publisher<Text>("/nas/optical/hallway", rclcpp::QoS(8).best_effort());
    const auto qos = rclcpp::SensorDataQoS().keep_last(12);
    const auto topic =
        m_stream.depth ? "/oasis/hallway/qhd/image_depth_rect" : "/oasis/hallway/hd/image_color";
    m_image = create_subscription<Image>(topic, qos,
                                         [this](Image::ConstSharedPtr image)
                                         {
                                           Frame f;
                                           f.row.available = Nanos(CLOCK_MONOTONIC);
                                           f.row.receipt = now().nanoseconds();
                                           f.row.ns = Stamp(image->header);
                                           f.pixels = std::move(image);
                                           std::lock_guard lock(m_mutex);
                                           f.row.sequence = ++m_sequence;
                                           if (f.row.ns <= m_last ||
                                               f.row.ns > f.row.receipt + 50000000 ||
                                               f.row.receipt - f.row.ns > 3000000000LL)
                                           {
                                             ++m_dropped;
                                             return;
                                           }
                                           m_last = f.row.ns;
                                           if (m_input.size() == 8)
                                           {
                                             ++m_dropped;
                                             m_input.pop_front();
                                           }
                                           m_input.push_back(std::move(f));
                                           Wake();
                                         });
    m_info = create_subscription<Info>(m_stream.depth ? "/oasis/hallway/qhd/depth_camera_info"
                                                      : "/oasis/hallway/hd/camera_info",
                                       qos,
                                       [this](Info::ConstSharedPtr info)
                                       {
                                         std::lock_guard lock(m_mutex);
                                         Keep(m_infos, info);
                                       });
    m_pose = create_subscription<PoseMessage>("/oasis/hallway/optical_pose", qos,
                                              [this](PoseMessage::ConstSharedPtr msg)
                                              {
                                                std::lock_guard lock(m_mutex);
                                                Keep(m_poses, msg);
                                              });
    m_prediction = create_subscription<PoseMessage>("/oasis/hallway/optical_prediction", qos,
                                                    [this](PoseMessage::ConstSharedPtr msg)
                                                    {
                                                      std::lock_guard lock(m_mutex);
                                                      Keep(m_predictions, msg);
                                                    });
    m_trace = create_subscription<Text>("/oasis/hallway/optical_registration", qos,
                                        [this](Text::ConstSharedPtr msg)
                                        {
                                          std::lock_guard lock(m_mutex);
                                          if (m_traces.size() == 32)
                                          {
                                            m_traces.pop_front();
                                            ++m_dropped;
                                          }
                                          m_traces.push_back(std::move(msg));
                                          Wake();
                                        });
    m_worker = std::jthread([this](std::stop_token stop) { Run(stop); });
    m_sender = std::jthread([this](std::stop_token stop) { Send(stop); });
  }

private:
  void Wake()
  {
    m_dirty = true;
    m_wake.notify_one();
  }
  template<class Map, class Ptr>
  void Keep(Map& map, const Ptr& msg)
  {
    const auto ns = Stamp(msg->header);
    if (ns > 0)
    {
      if (!map.emplace(ns, msg).second)
        map[ns].reset();
      if (map.size() > 64)
        map.erase(map.begin());
      Wake();
    }
  }

  void Submit(HallwayRow row)
  {
    if (!row.done || !row.rejection.empty())
      row.done = now().nanoseconds();
    std::lock_guard lock(m_sendMutex);
    // Never block RGB, depth or registration on a slow DDS reader
    if (m_output.size() == 16)
    {
      ++m_dropped;
      return;
    }
    row.dropped = m_dropped;
    m_output.push_back(std::move(row));
    m_publish.notify_one();
  }

  void Send(std::stop_token stop)
  {
    std::map<int64_t, std::string> parents;
    while (!stop.stop_requested())
    {
      std::unique_lock lock(m_sendMutex);
      if (!m_publish.wait(lock, stop, [&] { return !m_output.empty(); }))
        break;
      auto row = std::move(m_output.front());
      m_output.pop_front();
      lock.unlock();
      try
      {
        auto prior = parents.extract(row.ns);
        if (row.replacement && prior.empty())
        {
          ++m_dropped;
          continue;
        }
        Text msg;
        msg.data = HallwayPayload(m_scene, m_stream, row, now().nanoseconds(),
                                  prior.empty() ? std::string() : prior.mapped());
        m_out->publish(msg);
        if (row.provisional)
          parents[row.ns] = HallwayDigest(msg.data);
        if (parents.size() > 32)
          parents.erase(parents.begin());
      }
      catch (const std::exception& ex)
      {
        ++m_dropped;
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Hallway output: %s", ex.what());
      }
    }
  }

  bool Process(Frame& job, HallwayDetector& detector)
  {
    auto& row = job.row;
    const auto ns = row.ns;
    const auto depth = m_stream.depth;
    auto reject = [&](const char* reason)
    {
      row.rejection = reason;
      row.provisional = false;
      if (!row.start)
        row.start = row.end = Nanos(CLOCK_MONOTONIC);
      Submit(std::move(row));
      return true;
    };
    // Bound retained image time even when the registration publisher stops
    if (Nanos(CLOCK_MONOTONIC) - row.available > 250000000)
      return reject("join-expired");
    const auto next = m_fixes.upper_bound(ns);
    if (next == m_fixes.begin())
      return false;
    const auto& prior = std::prev(next)->second;
    const bool closed = next != m_fixes.end();
    auto join = JoinHallway(ns, depth, prior, closed ? &next->second : nullptr);
    if (join == HallwayJoin::Wait)
      return false;
    if (closed)
      row.closing = next->second.ns;
    if (row.valid && prior.ns == row.fix.ns)
    {
      if (row.sample.changed && !m_background.Admit(prior.ns))
        return reject("background-epoch-ended");
      if (join == HallwayJoin::Preview && !closed)
        return false;
      row.provisional = false;
      if (join != HallwayJoin::Final)
        return reject("registration-withdrawn");
      Submit(std::move(row));
      return true;
    }
    // A newly arrived RGB frame may be nearer to a pending depth sample.
    // Wait for its causal bracket before issuing the single replacement.
    if (row.replacement && join == HallwayJoin::Preview && !closed)
      return false;
    row.fix = prior;
    if (join == HallwayJoin::Reject ||
        (join == HallwayJoin::Preview && (closed || row.replacement)))
      return reject("registration-unsupported");
    Info::ConstSharedPtr info;
    PoseMessage::ConstSharedPtr pose;
    {
      std::lock_guard lock(m_mutex);
      const auto& poses = prior.predicted ? m_predictions : m_poses;
      if (!m_infos.contains(ns) || !poses.contains(prior.ns))
        return false;
      info = m_infos.at(ns);
      pose = poses.at(prior.ns);
    }
    const auto& image = *job.pixels;
    if (!info || !pose || !Calibrate(image, *info, *pose, depth, row.lens))
      return reject("invalid-camera");
    // Registration uses the surveyed HD rectified camera. The bridge halves
    // both rows of K for QHD. Match the frozen field tolerance in pixels.
    auto expected = m_scene.hallwayK;
    if (depth)
    {
      expected *= .5;
      expected(2, 2) = 1.;
    }
    if (cv::norm(expected - row.lens.k) >= .1)
      return reject("registration-intrinsics");
    if (depth && ns > prior.ns)
    {
      // Carry the installed fixed-mount reachability allowance forward only
      // for the additional age since this measured color pose
      OASIS::LOCALIZATION::Estimate held;
      held.covariance = row.lens.covariance;
      OASIS::LOCALIZATION::ExposureHistory::Expand(held, ns - prior.ns, false);
      row.lens.covariance = held.covariance;
    }
    row.start = Nanos(CLOCK_MONOTONIC);
    const auto cpu = Nanos(CLOCK_THREAD_CPUTIME_ID);
    try
    {
      const cv::Mat pixels(image.height, image.width, depth ? CV_16UC1 : CV_8UC3,
                           const_cast<unsigned char*>(image.data.data()), image.step);
      row.sample =
          detector.Measure(ns, row.lens, pixels, depth, !depth || m_background.Admit(prior.ns));
      if (row.sample.reason == "incompatible-background")
        m_background.Invalidate();
      if (row.sample.changed)
        row.backgroundPose = m_background.Bound();
      row.valid = true;
    }
    catch (const std::exception& ex)
    {
      row.end = Nanos(CLOCK_MONOTONIC);
      return reject(ex.what());
    }
    row.cpu = Nanos(CLOCK_THREAD_CPUTIME_ID) - cpu;
    row.end = Nanos(CLOCK_MONOTONIC);
    row.done = now().nanoseconds();
    row.provisional = join == HallwayJoin::Preview;
    // The central receiver requires a provisional row to carry a peak.
    // Cache a conditional miss locally until the interval closes.
    if (row.provisional && !row.sample.event.count)
      return false;
    Submit(row);
    row.replacement = true;
    return !row.provisional;
  }

  void Run(std::stop_token stop)
  {
    std::unique_ptr<MetricSurvey> survey;
    if (m_stream.depth)
      try
      {
        const auto path = std::filesystem::path(SurveyPath()).parent_path() / "registered.yml.gz";
        m_stream.background = Digest(path);
        survey = MetricSurvey::Load(m_scene, path.string());
      }
      catch (const std::exception& ex)
      {
        RCLCPP_WARN(get_logger(), "Hallway occupancy only: %s", ex.what());
      }
    HallwayDetector detector(m_scene, std::move(survey));
    std::deque<Frame> pending;
    while (!stop.stop_requested())
    {
      std::unique_lock lock(m_mutex);
      m_wake.wait_for(lock, stop, std::chrono::milliseconds(20), [&] { return m_dirty; });
      m_dirty = false;
      std::deque<Text::ConstSharedPtr> traces;
      traces.swap(m_traces);
      while (!m_input.empty())
      {
        pending.push_back(std::move(m_input.front()));
        m_input.pop_front();
      }
      lock.unlock();
      for (const auto& msg : traces)
        try
        {
          auto f = HallwayTrace(msg->data);
          m_background.Observe(f);
          if (!m_fixes.emplace(f.ns, f).second)
            m_fixes.at(f.ns).outcome = "duplicate";
          if (m_fixes.size() > 64)
            m_fixes.erase(m_fixes.begin());
        }
        catch (const std::exception&)
        {
          m_fixes.clear();
          m_background.Invalidate();
          ++m_dropped;
        }
      // Eight frames cover 250 ms at 30 Hz. Expire previews explicitly.
      while (pending.size() > 8)
      {
        auto& row = pending.front().row;
        ++m_dropped;
        row.rejection = "overload";
        row.provisional = false;
        if (!row.start)
          row.start = row.end = Nanos(CLOCK_MONOTONIC);
        Submit(std::move(row));
        pending.pop_front();
      }
      std::erase_if(pending, [&](auto& job) { return Process(job, detector); });
    }
  }

  Scene m_scene;
  HallwayStream m_stream;
  HallwayBackground m_background;
  std::mutex m_mutex, m_sendMutex;
  std::condition_variable_any m_wake, m_publish;
  std::atomic<uint64_t> m_dropped{};
  uint64_t m_sequence{};
  int64_t m_last{};
  bool m_dirty{};
  std::deque<Frame> m_input;
  std::deque<HallwayRow> m_output;
  std::map<int64_t, Info::ConstSharedPtr> m_infos;
  std::map<int64_t, PoseMessage::ConstSharedPtr> m_poses, m_predictions;
  std::map<int64_t, HallwayFix> m_fixes;
  std::deque<Text::ConstSharedPtr> m_traces;
  rclcpp::SubscriptionBase::SharedPtr m_image, m_info, m_pose, m_prediction, m_trace;
  rclcpp::Publisher<Text>::SharedPtr m_out;
  std::jthread m_sender, m_worker;
};
} // namespace oasis_visualization
RCLCPP_COMPONENTS_REGISTER_NODE(oasis_visualization::HallwayNative)
