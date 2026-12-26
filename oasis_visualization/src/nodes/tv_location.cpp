/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "ros/landmarks.hpp"
#include "train/tv.hpp"

#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <map>
#include <sstream>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <opencv2/imgcodecs.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace
{
using namespace OASIS::TRAIN;
using namespace std::chrono_literals;
using Camera = geometry_msgs::msg::PoseWithCovarianceStamped;
using Location = geometry_msgs::msg::PoseStamped;
using Trigger = std_srvs::srv::Trigger;
using Color = sensor_msgs::msg::CompressedImage;
using Depth = sensor_msgs::msg::Image;

template<typename T>
int64_t Stamp(const T& msg)
{
  return rclcpp::Time(msg.header.stamp).nanoseconds();
}

// A Falcon pose can arrive almost a second after the exposure. Keep two
// seconds of each sensor's own clock, bounded at 64 samples (30 Hz Kinect).
constexpr auto history = 2s;
constexpr size_t maxSamples = 64;
template<typename T>
class Samples
{
public:
  Samples(rclcpp::Node& node, const std::string& topic, size_t limit = maxSamples)
  {
    m_sub = node.create_subscription<T>(
        topic, rclcpp::SensorDataQoS(),
        [this, limit](typename T::ConstSharedPtr message)
        {
          m_buffer[Stamp(*message)] = message;
          while (m_buffer.size() > limit ||
                 std::chrono::nanoseconds(m_buffer.rbegin()->first - m_buffer.begin()->first) >
                     history)
            m_buffer.erase(m_buffer.begin());
        });
  }

  typename T::ConstSharedPtr Nearest(int64_t stamp, std::chrono::nanoseconds skew) const
  {
    typename T::ConstSharedPtr result;
    auto best = skew.count();
    for (const auto& [key, value] : m_buffer)
    {
      const auto delta = std::abs(stamp - key);
      if (delta <= best)
      {
        best = delta;
        result = value;
      }
    }
    return result;
  }

  // A late fix or JPEG can land after the next exposure.
  template<typename U>
  typename T::ConstSharedPtr LatestMatch(const Samples<U>& other, int64_t tried) const
  {
    for (auto it = m_buffer.rbegin(); it != m_buffer.rend() && it->first > tried; ++it)
      if (other.Nearest(it->first, 0ns))
        return it->second;
    return {};
  }

private:
  typename rclcpp::Subscription<T>::SharedPtr m_sub;
  std::map<int64_t, typename T::ConstSharedPtr> m_buffer;
};

using Clock = std::chrono::steady_clock;
using Voltage = std_msgs::msg::Float32;
using Grid = std_msgs::msg::Bool;
constexpr auto voltageTopic = "/oasis/station/traction_voltage";

bool Idle(const Voltage& v)
{
  // Allow 0.1 V of zero noise on the HUD's measured rail voltage
  return std::abs(v.data) < .1f;
}

bool ValidDepth(const Depth::ConstSharedPtr& depth)
{
  return depth && depth->header.frame_id == "kinect2_rgb_optical_frame" &&
         depth->encoding == "16UC1" && !depth->is_bigendian && depth->width == 1920 &&
         depth->height == 1080 && depth->step >= 3840 && depth->step % 2 == 0 &&
         depth->data.size() == size_t(depth->step) * depth->height;
}

cv::Mat Millimetres(const Depth& depth)
{
  return {int(depth.height), int(depth.width), CV_16U, const_cast<uint8_t*>(depth.data.data()),
          depth.step};
}

// The default mutually exclusive callback group serializes automatic
// and manual surveys, including replacement of the saved measurement.
class Watch
{
public:
  explicit Watch(rclcpp::Node& node)
    : m_ranges(node, "/oasis/hallway/hd/image_depth_rect", 8),
      m_hallway(node, "/oasis/hallway/pose"),
      m_falcon(node, "/oasis/falcon/pose")
  {
    m_voltage = node.create_subscription<Voltage>(
        voltageTopic, rclcpp::SensorDataQoS(),
        [this](const Voltage& v) { m_idle = Idle(v) ? Clock::now() : Clock::time_point{}; });
  }

  void Calibrated(const DisplayFix& fix) { m_motion.Calibrated(fix.hallwayInT0); }

  std::optional<cv::Vec2d> Moved(int64_t now, const Scene& scene, const cv::Affine3d& panel)
  {
    using namespace std::chrono;
    // Allow the slower hallway pose to arrive before sampling depth
    const auto depth = m_ranges.Nearest(now - duration_cast<nanoseconds>(125ms).count(), 100ms);
    const auto falcon = m_falcon.Nearest(now, history);
    if (!ValidDepth(depth) || !falcon || falcon->header.frame_id != BASE_FRAME ||
        Clock::now() - m_idle > 1s)
    {
      m_motion.Interrupt();
      return {};
    }
    const auto stamp = Stamp(*depth);
    const auto eye = m_hallway.Nearest(stamp, 75ms);
    if (!eye || eye->header.frame_id != BASE_FRAME)
    {
      m_motion.Interrupt();
      return {};
    }
    const auto camera = Transform(eye->pose);
    const auto shift = BezelShift(panel, Millimetres(*depth), scene.hallwayK, camera);
    return m_motion.Update(nanoseconds(stamp), shift, panel, camera) ? shift : std::nullopt;
  }

private:
  Samples<Depth> m_ranges;
  Samples<Camera> m_hallway;
  Samples<Camera> m_falcon;
  rclcpp::Subscription<Voltage>::SharedPtr m_voltage;
  Clock::time_point m_idle{};
  DisplayMotion m_motion;
};

std::optional<DisplayFix> Measure(const Scene& scene,
                                  const std::optional<cv::Affine3d>& previousPanel,
                                  Location& location,
                                  rclcpp::Publisher<Grid>& grid,
                                  bool automatic)
{
  auto reader = std::make_shared<rclcpp::Node>("tv_survey");
  Samples<Color> frames(*reader, "/oasis/falcon/hd/image_rect_full/compressed");
  Samples<Camera> falcon(*reader, "/oasis/falcon/pose");
  Samples<Camera> hallway(*reader, "/oasis/hallway/pose");
  Samples<Depth> ranges(*reader, "/oasis/hallway/hd/image_depth_rect");
  // Renew only while a survey is running. Kodi expires the image even
  // if Cinder goes away before the final clear.
  auto nextPulse = Clock::now();
  const auto start = nextPulse;
  auto lastIdle = start;
  bool idle = !automatic;
  rclcpp::Subscription<Voltage>::SharedPtr voltage;
  if (automatic)
    voltage = reader->create_subscription<Voltage>(voltageTopic, rclcpp::SensorDataQoS(),
                                                   [&](const Voltage& v)
                                                   {
                                                     idle = Idle(v);
                                                     lastIdle =
                                                         idle ? Clock::now() : Clock::time_point{};
                                                   });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(reader);
  const auto deadline = std::chrono::steady_clock::now() + 9s;
  int64_t tried = reader->now().nanoseconds();
  size_t pairs = 0;
  size_t supported = 0;
  std::optional<DisplayFix> previous;
  while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline)
  {
    executor.spin_once(100ms);
    if (automatic && Clock::now() - lastIdle > 1s)
      return {};
    if (!idle)
      continue;
    if (Clock::now() >= nextPulse)
    {
      Grid request;
      request.data = true;
      grid.publish(request);
      nextPulse = Clock::now() + 200ms;
    }
    const auto pose = falcon.LatestMatch(frames, tried);
    if (!pose || pose->header.frame_id != BASE_FRAME)
      continue;
    const auto t = Stamp(*pose);
    // Do not consume stale queued observations after a detector stall
    if (std::chrono::nanoseconds(reader->now().nanoseconds() - t) > history)
    {
      tried = t;
      continue;
    }
    const auto color = frames.Nearest(t, 0ns);
    // Kinect depth has its own 30 Hz clock, independent of the 15 Hz poses
    const auto depth = ranges.Nearest(t, 150ms);
    if (!color || color->header.frame_id != "camera_link" || !ValidDepth(depth))
      continue;
    auto eye = hallway.Nearest(Stamp(*depth), 75ms);
    if (!eye || eye->header.frame_id != BASE_FRAME)
      continue;
    tried = t;
    if (color->data.empty())
      continue;
    cv::Mat jpeg(1, color->data.size(), CV_8U, const_cast<uint8_t*>(color->data.data()));
    const auto image = cv::imdecode(jpeg, cv::IMREAD_COLOR);
    if (image.size() != cv::Size(1920, 1080))
      continue;
    ++pairs;
    auto fix = LocateDisplay(image, scene.falconK, Transform(pose->pose), Millimetres(*depth),
                             scene.hallwayK, Transform(eye->pose), previousPanel);
    if (!fix)
      continue;
    ++supported;
    // Require independent fits within 4 cm and three degrees before saving
    if (previous)
    {
      const auto change = previous->inT0.inv() * fix->inT0;
      if (cv::norm(change.translation()) < .04 && cv::norm(change.rvec()) < CV_PI / 60)
      {
        location.header = pose->header;
        location.pose = Distribution(fix->inT0, cv::Matx33d::zeros(), 0.).pose;
        return fix;
      }
    }
    previous = fix;
  }
  RCLCPP_WARN(reader->get_logger(),
              "TV locate timed out with %zu paired exposures and %zu supported fits", pairs,
              supported);
  return {};
}

class TvLocation : public rclcpp::Node
{
public:
  TvLocation() : Node("tv_location")
  {
    m_file = declare_parameter<std::string>("state_file", "");
    if (!m_file.is_absolute())
      throw std::invalid_argument("Supply an absolute TV state_file");
    m_map = create_publisher<Location>("/oasis/world/tv", OASIS::LOCALIZATION::MapQuality());
    const std::filesystem::path legacy = declare_parameter<std::string>("legacy_j1_file", "");
    if (!legacy.empty() && (!legacy.is_absolute() || legacy == m_file))
      throw std::invalid_argument("Expected a separate, absolute legacy J1 TV path");
    const bool migrate = !std::filesystem::exists(m_file) && !legacy.empty();
    const auto& source = migrate ? legacy : m_file;
    if (std::filesystem::exists(source))
    {
      std::ifstream saved(source);
      const auto value = ReadDisplay(saved, migrate);
      Location location;
      location.header.stamp = rclcpp::Time(value.stamp);
      location.header.frame_id = BASE_FRAME;
      m_panel = value.panel;
      location.pose = Distribution(value.panel, cv::Matx33d::zeros(), 0.).pose;
      if (migrate)
        RCLCPP_INFO(get_logger(), "Restored legacy J1 TV pose in T0, preserving original file");
      m_map->publish(location);
    }
    m_grid = create_publisher<Grid>("/oasis/oceanplatform/tv_calibration", 1);
    m_locate =
        create_service<Trigger>("/oasis/world/locate_tv", [this](Trigger::Request::SharedPtr,
                                                                 Trigger::Response::SharedPtr reply)
                                { Locate(*reply, false); });
    if (declare_parameter("watch_motion", false))
    {
      m_watch.emplace(*this);
      m_timer = create_wall_timer(250ms, [this] { CheckMotion(); });
    }
  }

private:
  void CheckMotion()
  {
    if (!m_panel || Clock::now() < m_next || !m_grid->get_subscription_count())
      return;
    const auto shift = m_watch->Moved(now().nanoseconds(), m_scene, *m_panel);
    if (!shift)
      return;

    RCLCPP_INFO(get_logger(), "Settled TV edge shift in T0 (%.1f, %.1f) mm, requesting grid",
                (*shift)[0] * 1000, (*shift)[1] * 1000);
    Trigger::Response result;
    Locate(result, true);
    RCLCPP_INFO(get_logger(), "%s", result.message.c_str());
  }

  void Locate(Trigger::Response& reply, bool automatic)
  {
    try
    {
      Location update;
      const auto fix = Measure(m_scene, m_panel, update, *m_grid, automatic);
      if (fix)
        Save(update, *fix, reply);
      else
        reply.message = "No stable Falcon grid with Hallway edge support. Kept previous TV pose.";
    }
    catch (const std::exception& e)
    {
      reply.message = e.what();
    }
    m_grid->publish(Grid{});
    // A covered camera or failed measurement must not monopolize the HUD
    m_next = Clock::now() + (reply.success ? 3s : m_retry);
    m_retry = reply.success ? 60s : std::min(600s, m_retry * 2);
  }

  void Save(const Location& update, const DisplayFix& fix, Trigger::Response& reply)
  {
    const auto tmp = m_file.string() + ".new";
    std::ofstream out(tmp);
    out.exceptions(std::ios::badbit | std::ios::failbit);
    WriteDisplay(out, {Stamp(update), fix.inT0});
    out.close();
    std::filesystem::rename(tmp, m_file);
    m_panel = fix.inT0;
    if (m_watch)
      m_watch->Calibrated(fix);
    m_map->publish(update);
    std::ostringstream result;
    result << "T0 centre " << fix.inT0.translation() << " m, right axis "
           << fix.inT0.rotation().col(0).t() << ", " << fix.rms
           << " px Falcon RMS before correction, " << fix.samples << " side returns, shift "
           << fix.shift * 1000 << " mm in panel axes, front edge median residual "
           << fix.edge * 1000 << " mm";
    reply.message = result.str();
    reply.success = true;
  }

  std::optional<Watch> m_watch;
  std::optional<cv::Affine3d> m_panel;
  rclcpp::TimerBase::SharedPtr m_timer;
  rclcpp::Publisher<Grid>::SharedPtr m_grid;
  Clock::time_point m_next{};
  std::chrono::seconds m_retry{60};
  Scene m_scene{SurveyPath()};
  std::filesystem::path m_file;
  rclcpp::Publisher<Location>::SharedPtr m_map;
  rclcpp::Service<Trigger>::SharedPtr m_locate;
};
} // namespace

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TvLocation>());
  rclcpp::shutdown();
}
