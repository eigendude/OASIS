/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "image/Rectification.h"

#include <bit>
#include <chrono>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <cv_bridge/cv_bridge.hpp>
#include <image_geometry/pinhole_camera_model.hpp>
#include <image_transport/image_transport.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/distortion_models.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

namespace oasis_perception
{
using OASIS::IMAGE::Framing;
using OASIS::IMAGE::Rectification;

class ImageRectifier final : public rclcpp::Node
{
public:
  explicit ImageRectifier(const rclcpp::NodeOptions& options) : Node("image_rectifier", options)
  {
    m_transport = declare_parameter<std::string>("image_transport", "raw");
    const auto base = declare_parameter<std::string>("output", "image_rect");
    m_views.emplace_back(Framing::Crop);
    if (declare_parameter<bool>("publish_full", true))
      m_views.emplace_back(Framing::Full);
    for (auto& view : m_views)
    {
      const std::string topic = base + (view.framing == Framing::Full ? "_full" : "_crop");
      view.image = image_transport::create_publisher(*this, topic, rclcpp::QoS(1));
      view.info = create_publisher<Info>(topic + "/camera_info", 1);
    }

    // Poll all transports together, including intra-process readers
    m_timer = create_wall_timer(std::chrono::milliseconds(100), [this] { UpdateDemand(); });
  }

private:
  using Image = sensor_msgs::msg::Image;
  using Info = sensor_msgs::msg::CameraInfo;

  struct View
  {
    explicit View(Framing mode) : framing(mode) {}

    bool Requested() const { return image.getNumSubscribers() || info->get_subscription_count(); }

    Framing framing;
    image_transport::Publisher image;
    rclcpp::Publisher<Info>::SharedPtr info;
    std::optional<Rectification> map;
    bool invalid = false;
  };

  void UpdateDemand()
  {
    bool active = false;
    for (auto& view : m_views)
    {
      if (view.Requested())
        active = true;
      else
        view.map.reset();
    }
    if (!active && m_input)
      m_input.shutdown();
    else if (active && !m_input)
      m_input = image_transport::create_camera_subscription(
          *this, "image",
          [this](const Image::ConstSharedPtr& image, const Info::ConstSharedPtr& info)
          { Rectify(image, info); }, m_transport, rclcpp::QoS(3).best_effort());
  }

  void Rectify(const Image::ConstSharedPtr& image, const Info::ConstSharedPtr& info)
  {
    namespace models = sensor_msgs::distortion_models;
    const cv::Size size(image->width, image->height);
    if (m_model.fromCameraInfo(info) || size != m_size)
    {
      m_size = size;
      for (auto& view : m_views)
      {
        view.map.reset();
        view.invalid = false;
      }
    }

    for (auto& view : m_views)
    {
      if (!view.Requested() || view.invalid)
        continue;
      try
      {
        if (!view.map)
        {
          const bool fisheye = info->distortion_model == models::EQUIDISTANT;
          if (!fisheye && info->distortion_model != models::PLUMB_BOB &&
              info->distortion_model != models::RATIONAL_POLYNOMIAL)
            throw std::invalid_argument("Unsupported distortion model");
          if (m_model.reducedResolution() != size)
            throw std::invalid_argument("Image dimensions disagree with camera calibration");
          view.map.emplace(size, m_model.intrinsicMatrix(), m_model.distortionCoeffs(),
                           m_model.rotationMatrix(), fisheye, view.framing);
        }
        if (view.image.getNumSubscribers())
        {
          const auto source = cv_bridge::toCvShare(image);
          // Write straight into the outgoing message. Each view owns its
          // pixels even while an intra-process reader retains a prior frame.
          auto output = std::make_shared<Image>();
          output->header = image->header;
          output->width = image->width;
          output->height = image->height;
          output->encoding = image->encoding;
          output->is_bigendian = std::endian::native == std::endian::big;
          output->step = output->width * source->image.elemSize();
          output->data.resize(static_cast<size_t>(output->step) * output->height);
          cv::Mat result(size, source->image.type(), output->data.data(), output->step);
          view.map->Apply(source->image, result);
          CV_Assert(result.data == output->data.data());
          view.image.publish(output);
        }
        if (view.info->get_subscription_count())
        {
          const auto& K = view.map->Intrinsics();
          Info output;
          output.header = image->header;
          output.width = image->width;
          output.height = image->height;
          output.distortion_model = models::PLUMB_BOB;
          output.d.assign(5, 0.0);
          output.r = {1, 0, 0, 0, 1, 0, 0, 0, 1};
          output.k = {K(0, 0), 0, K(0, 2), 0, K(1, 1), K(1, 2), 0, 0, 1};
          output.p = {K(0, 0), 0, K(0, 2), 0, 0, K(1, 1), K(1, 2), 0, 0, 0, 1, 0};
          view.info->publish(output);
        }
      }
      catch (const std::exception& error)
      {
        // Do not repeatedly try to invert a bad calibration on every exposure
        view.invalid = !view.map;
        RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "%s: %s",
                              view.image.getTopic().c_str(), error.what());
      }
    }
  }

  std::string m_transport;
  image_geometry::PinholeCameraModel m_model;
  cv::Size m_size;
  std::vector<View> m_views;
  image_transport::CameraSubscriber m_input;
  rclcpp::TimerBase::SharedPtr m_timer;
};
} // namespace oasis_perception

RCLCPP_COMPONENTS_REGISTER_NODE(oasis_perception::ImageRectifier)
