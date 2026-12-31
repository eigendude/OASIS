/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "flow_writer.hpp"
#include "train/messages.hpp"
#include "train/registration.hpp"

#include <filesystem>

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

namespace oasis_visualization
{
using namespace OASIS::TRAIN;
using namespace std::chrono_literals;

namespace
{
struct Input
{
  uint8_t bit; // One optical source bit
  const char* frame; // Native optical frame
  int width, height; // Native grid in pixels
};

Input Describe(const std::string& id)
{
  if (id == "hallway")
    return {2, "kinect2_rgb_optical_frame", 1920, 1080};
  if (id == "falcon")
    return {4, "camera_link", 1920, 1080};
  if (id == "desk")
    return {16, "desk_camera_optical_frame", 1920, 1080};
  throw std::invalid_argument("Unexpected flow camera");
}

cv::Mat Reference(uint8_t source)
{
  if (source != 4)
    return {};
  const auto dir = std::filesystem::path(SurveyPath()).parent_path();
  auto image = cv::imread((dir / "end.pgm").string(), cv::IMREAD_GRAYSCALE);
  if (image.size() != cv::Size(15, 39))
    throw std::runtime_error("Missing boxcar panel reference");
  return image;
}
} // namespace

// One executor per feed. Header stamps identify native samples even when
// pose estimation or video decode finishes first.
class FlowNode final : public rclcpp::Node
{
  using Image = sensor_msgs::msg::Image;
  using Info = sensor_msgs::msg::CameraInfo;
  using Camera = geometry_msgs::msg::PoseWithCovarianceStamped;
  using Text = std_msgs::msg::String;

  struct Pending
  {
    cv::Mat pixels; // Native grid BGR8 or NV12
    Image::ConstSharedPtr owner; // Owns both planes of a borrowed image
    Info::ConstSharedPtr info; // Calibration at this exposure
    Camera::ConstSharedPtr pose; // Direct fixed-camera observation
    Text::ConstSharedPtr registration; // Independent laptop or Falcon fix
    int64_t receipt{}; // Image receipt on ROS clock, ns
  };

public:
  FlowNode() : Node("boxcar_flow")
  {
    auto qos = rclcpp::SensorDataQoS().keep_last(16);
    const std::string prefix = "/oasis/" + m_id + "/";
    m_info = create_subscription<Info>(prefix + "hd/camera_info", qos,
                                       [this](Info::ConstSharedPtr msg)
                                       {
                                         if (auto* frame = Get(msg->header))
                                           frame->info = msg;
                                       });
    if (m_input.bit == 2)
      m_pose = create_subscription<Camera>(prefix + "optical_pose", qos,
                                           [this](Camera::ConstSharedPtr msg)
                                           {
                                             if (auto* frame = Get(msg->header, BASE_FRAME))
                                               frame->pose = msg;
                                           });
    else
      m_registration = create_subscription<Text>(prefix + "registration", qos,
                                                 [this](Text::ConstSharedPtr msg)
                                                 {
                                                   int64_t ns;
                                                   if (msg->data.size() <= 8192 &&
                                                       (std::istringstream(msg->data) >> ns))
                                                     if (auto* frame = Get(ns))
                                                       frame->registration = msg;
                                                 });

    m_image = create_subscription<Image>(
        prefix + (m_input.bit == 2 ? "hd/image_color" : "hd/image_raw"), qos,
        [this](Image::ConstSharedPtr msg)
        {
          if (msg->width != unsigned(m_input.width) || msg->height != unsigned(m_input.height))
            return;
          auto pixels =
              FlowPixels(msg->encoding, m_input.width, m_input.height, msg->step, msg->data);
          if (pixels.empty())
            return;
          if (auto* frame = Get(msg->header))
          {
            frame->receipt = now().nanoseconds();
            frame->owner = msg;
            frame->pixels = pixels;
          }
        });
    m_timer = create_wall_timer(5ms, [this] { Drain(); });
  }

private:
  Pending* Get(const std_msgs::msg::Header& header, const char* frame = nullptr)
  {
    if (header.frame_id != (frame ? frame : m_input.frame) || header.stamp.sec < 0 ||
        header.stamp.nanosec >= 1000000000)
      return nullptr;
    return Get(rclcpp::Time(header.stamp).nanoseconds());
  }
  Pending* Get(int64_t ns)
  {
    const auto t = now().nanoseconds();
    if (ns <= m_last || ns > t || t - ns > 3000000000LL)
      return nullptr;
    // Bound memory even when a writer supplies only timestamps
    if (m_pending.size() >= 20 && !m_pending.contains(ns))
    {
      m_pending.erase(m_pending.begin());
      m_flow.Reset();
    }
    return &m_pending[ns];
  }
  void Drain()
  {
    const auto t = now().nanoseconds();
    if (t < m_clock)
    {
      m_flow.Reset();
      m_pending.clear();
      m_last = 0;
    }
    m_clock = t;
    while (!m_pending.empty())
    {
      auto it = m_pending.begin();
      const auto ns = it->first;
      const auto& frame = it->second;
      const bool ready = !frame.pixels.empty() && frame.info && (frame.registration || frame.pose);
      // Age an unmatched half by exposure, including normal codec delay.
      if (!ready && t - ns < 300000000 && m_pending.size() < 16)
        break;
      if (t - ns > 3000000000LL || !Process(ns, frame))
        m_flow.Reset();
      m_last = ns;
      m_pending.erase(it);
    }
  }

  bool Process(int64_t ns, const Pending& frame)
  {
    if (frame.pixels.empty() || !frame.info)
      return false;
    const auto& info = *frame.info;
    Lens lens{};
    lens.fisheye = m_input.bit == 4;
    if (info.width != unsigned(m_input.width) || info.height != unsigned(m_input.height) ||
        info.binning_x > 1 || info.binning_y > 1 || info.roi.x_offset || info.roi.y_offset ||
        (info.roi.width && info.roi.width != info.width) ||
        (info.roi.height && info.roi.height != info.height) ||
        (lens.fisheye ? (info.distortion_model != "equidistant" || info.d.size() != 4)
                      : (info.distortion_model != "plumb_bob" || info.d.size() != 5)))
      return false;
    lens.k = cv::Matx33d(info.k.data());
    std::copy(info.d.begin(), info.d.end(), lens.d.val);
    if (!cv::checkRange(lens.k) || !cv::checkRange(lens.d) || lens.k(0, 0) < 100 ||
        lens.k(1, 1) < 100)
      return false;
    int64_t generation = 0, revision = 0;
    if (frame.registration)
    {
      RegistrationGate gate;
      auto fix = gate.Add(frame.registration->data, m_id, now().nanoseconds());
      if (!fix || !RegistrationGate::Independent(*fix) || fix->exposure != ns || fix->moving ||
          fix->reset)
        return false;
      generation = fix->generation;
      revision = fix->revision;
      lens.optical = fix->camera->pose.inv();
      lens.covariance = fix->camera->covariance;
    }
    else if (frame.pose)
    {
      const auto& pose = frame.pose->pose;
      const auto& q = pose.pose.orientation;
      if (!(std::abs(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w - 1) < .001))
        return false;
      lens.optical = Transform(pose).inv();
      lens.covariance = cv::Matx<double, 6, 6>(pose.covariance.data());
    }
    else
      return false;
    if (!cv::checkRange(lens.optical.matrix) || !ValidCovariance(lens.covariance))
      return false;
    OpticalEvent event;
    event.ns = ns;
    event.source = m_input.bit;
    event.receipt = frame.receipt;
    m_vision.Measure(event, lens, frame.pixels);
    m_flow.Write({event, lens, generation, revision, ns, FlowLuma(frame.pixels),
                  frame.pixels.type() == CV_8UC1 ? frame.owner : nullptr});
    return true;
  }

  const std::string m_id = declare_parameter<std::string>("camera", "");
  const Input m_input = Describe(m_id);
  Scene m_scene{SurveyPath()};
  Vision m_vision{m_scene, Reference(m_input.bit)};
  FlowWriter m_flow{*this, m_scene, m_id, SatelliteGeometry(SurveyPath())};
  int64_t m_last{}, m_clock{};
  std::map<int64_t, Pending> m_pending;
  rclcpp::Subscription<Image>::SharedPtr m_image;
  rclcpp::Subscription<Info>::SharedPtr m_info;
  rclcpp::Subscription<Camera>::SharedPtr m_pose;
  rclcpp::Subscription<Text>::SharedPtr m_registration;
  rclcpp::TimerBase::SharedPtr m_timer;
};
} // namespace oasis_visualization

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<oasis_visualization::FlowNode>());
  rclcpp::shutdown();
}
