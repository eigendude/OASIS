/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "flow_writer.hpp"
#include "train/messages.hpp"
#include "train/satellite.hpp"

#include <algorithm>
#include <map>

#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/string.hpp>

namespace oasis_visualization
{
using namespace OASIS::TRAIN;

// Run separately on Precision. Reuse the local NVDEC output, with no
// subscription to the Wi-Fi camera, the annotated image or a prediction.
class SatelliteOptical final : public rclcpp::Node
{
  using Image = sensor_msgs::msg::Image;
  using Info = sensor_msgs::msg::CameraInfo;
  using Text = std_msgs::msg::String;
  struct Frame
  {
    Image::ConstSharedPtr image;
    Info::ConstSharedPtr info;
    std::string registration;
    int64_t receipt{};
  };

public:
  SatelliteOptical() : Node("satellite_optical")
  {
    const auto qos = rclcpp::SensorDataQoS().keep_last(8);
    m_output = create_publisher<Text>("/vision/optical/satellite", qos);
    m_images = create_subscription<Image>(
        "/oasis/satellite/hd/image_raw", qos,
        [this](Image::ConstSharedPtr image)
        {
          if (image->header.stamp.sec < 0 || image->header.stamp.nanosec >= 1000000000 ||
              image->header.frame_id != SATELLITE_FRAME || image->width != 1280 ||
              image->height != 720 || image->encoding != "bgr8" || image->step < 3840 ||
              image->data.size() != 720ULL * image->step)
            return;
          const auto ns = rclcpp::Time(image->header.stamp).nanoseconds();
          auto& frame = m_frames[ns];
          frame.image = image;
          frame.receipt = now().nanoseconds();
          Join(ns);
        });
    m_info = create_subscription<Info>(
        "/oasis/satellite/hd/camera_info", qos,
        [this](Info::ConstSharedPtr info)
        {
          if (info->header.stamp.sec < 0 || info->header.stamp.nanosec >= 1000000000 ||
              info->binning_x > 1 || info->binning_y > 1 || info->roi.x_offset ||
              info->roi.y_offset || (info->roi.width && info->roi.width != info->width) ||
              (info->roi.height && info->roi.height != info->height) ||
              info->header.frame_id != SATELLITE_FRAME || info->width != 1280 ||
              info->height != 720 || info->distortion_model != "plumb_bob" || info->d.size() != 5)
            return;
          const auto ns = rclcpp::Time(info->header.stamp).nanoseconds();
          m_frames[ns].info = info;
          Join(ns);
        });
    m_pose = create_subscription<Text>("/oasis/satellite/registration", qos,
                                       [this](const Text& row)
                                       {
                                         int64_t ns;
                                         if (row.data.size() > 8192 ||
                                             !(std::istringstream(row.data) >> ns) || ns <= 0)
                                           return;
                                         m_frames[ns].registration = row.data;
                                         Join(ns);
                                       });
  }

private:
  void Join(int64_t ns)
  {
    const auto stamp = now().nanoseconds();
    if (stamp < m_clock)
    {
      m_frames.clear();
      m_last = 0;
      m_flow.Reset();
    }
    m_clock = stamp;
    while (!m_frames.empty() && (m_frames.size() > 12 || m_frames.begin()->first <= m_last ||
                                 stamp - m_frames.begin()->first > 3000000000LL))
      m_frames.erase(m_frames.begin());
    auto it = m_frames.find(ns);
    if (it == m_frames.end() || !it->second.image || !it->second.info ||
        it->second.registration.empty())
      return;
    auto frame = std::move(it->second);
    m_frames.erase(m_frames.begin(), std::next(it));
    m_last = ns;
    RegistrationGate gate;
    auto pose = gate.Add(frame.registration, "satellite", stamp);
    if (!pose || pose->exposure != ns)
      return;
    const auto lens = SatelliteLens(*pose, cv::Matx33d(frame.info->k.data()),
                                    cv::Vec<double, 5>(frame.info->d.data()));
    if (!lens)
    {
      m_flow.Reset();
      return;
    }
    OpticalEvent event;
    event.source = SATELLITE;
    event.ns = ns;
    event.receipt = frame.receipt;
    event.ready = stamp;
    cv::Mat pixels(720, 1280, CV_8UC3, const_cast<unsigned char*>(frame.image->data.data()),
                   frame.image->step);
    m_vision.Measure(event, *lens, pixels);
    event.done = now().nanoseconds();
    Text message;
    message.data = SatelliteWire(event, *lens, frame.registration, m_geometry);
    m_output->publish(message);
    cv::Mat gray;
    cv::cvtColor(pixels, gray, cv::COLOR_BGR2GRAY);
    m_flow.Write({event, *lens, pose->generation, pose->revision, ns, gray});
  }
  Scene m_scene{SurveyPath()};
  Vision m_vision{m_scene, {}};
  const std::string m_geometry = SatelliteGeometry(SurveyPath());
  FlowWriter m_flow{*this, m_scene, "satellite", m_geometry};
  std::map<int64_t, Frame> m_frames;
  int64_t m_last{}, m_clock{};
  rclcpp::Subscription<Image>::SharedPtr m_images;
  rclcpp::Subscription<Info>::SharedPtr m_info;
  rclcpp::Subscription<Text>::SharedPtr m_pose;
  rclcpp::Publisher<Text>::SharedPtr m_output;
};
} // namespace oasis_visualization

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<oasis_visualization::SatelliteOptical>());
  rclcpp::shutdown();
}
