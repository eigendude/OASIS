/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "image/ImagePreview.h"

#include <algorithm>
#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <cv_bridge/cv_bridge.hpp>
#include <image_transport/image_transport.hpp>
#include <opencv2/imgcodecs.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>

namespace oasis_perception
{
class ImagePreviewPublisher final : public rclcpp::Node
{
public:
  explicit ImagePreviewPublisher(const rclcpp::NodeOptions& options)
    : Node("image_preview_publisher", options)
  {
    const auto topics =
        declare_parameter<std::vector<std::string>>("topics", std::vector<std::string>{});
    m_bounds.width = declare_parameter<int>("max_width", 200);
    m_bounds.height = declare_parameter<int>("max_height", 120);
    const int fps = declare_parameter<int>("frames_per_second", 5);
    if (topics.empty() || fps < 1 || m_bounds.width < 1 || m_bounds.height < 1)
      throw std::invalid_argument(
          "Image previews require topics, positive dimensions and frame rate");

    const bool enableVideo = declare_parameter<bool>("enable_video", false);
    if (enableVideo && (m_bounds.width < 2 || m_bounds.height < 2))
      throw std::invalid_argument("Video previews require bounds of at least two pixels");

    // 4:2:0 video needs even dimensions. Keep them fixed if a source changes size
    m_videoSize = {m_bounds.width & ~1, m_bounds.height & ~1};
    for (const auto& topic : topics)
    {
      const std::string output = "preview/" + topic;
      Feed feed{topic, create_publisher<Compressed>(output + "/compressed", 1), {}, {}};
      if (enableVideo)
      {
        std::string parameterPrefix = output;
        std::replace(parameterPrefix.begin(), parameterPrefix.end(), '/', '.');
        declare_parameter<std::vector<std::string>>(
            parameterPrefix + ".enable_pub_plugins",
            {"image_transport/h264", "image_transport/h265"},
            rcl_interfaces::msg::ParameterDescriptor{}, true);
        const auto encoder =
            declare_parameter<std::string>(parameterPrefix + ".h264.encoder", "libx264");
        const std::string encoderOptions =
            encoder == "libx264" ? "preset:ultrafast,tune:zerolatency,x264-params:threads=1" : "";
        declare_parameter<std::string>(parameterPrefix + ".h264.encoder_av_options",
                                       encoderOptions);

        // Send a keyframe once per target second so new readers can start promptly
        declare_parameter<int>(parameterPrefix + ".h264.gop_size", fps);
        declare_parameter<int>(parameterPrefix + ".h265.gop_size", fps);
        feed.videoOutput = image_transport::create_publisher(*this, output, rclcpp::QoS{1});
      }
      m_feeds.push_back(std::move(feed));
    }

    // The timer takes the newest sample directly. The input subscriptions must
    // not be dispatched by the executor at the full sensor rate
    m_inputGroup = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    const auto period = std::chrono::duration<double>(1.0 / fps / m_feeds.size());
    m_timer = create_wall_timer(period, [this] { PublishNext(); });
  }

private:
  using Image = sensor_msgs::msg::Image;
  using Compressed = sensor_msgs::msg::CompressedImage;
  struct Feed
  {
    std::string topic;
    rclcpp::Publisher<Compressed>::SharedPtr output;
    rclcpp::Subscription<Image>::SharedPtr input;
    image_transport::Publisher videoOutput;
  };

  void PublishNext()
  {
    Feed& feed = m_feeds[m_next];
    m_next = (m_next + 1) % m_feeds.size();
    const bool compressedRequested = feed.output->get_subscription_count() != 0;
    const bool videoRequested = feed.videoOutput.getNumSubscribers() != 0;
    if (!compressedRequested && !videoRequested)
    {
      feed.input.reset();
      return;
    }
    if (!feed.input)
    {
      rclcpp::SubscriptionOptions options;
      options.callback_group = m_inputGroup;
      feed.input = create_subscription<Image>(
          feed.topic, rclcpp::QoS(1).best_effort(), [](Image::ConstSharedPtr) {}, options);
      return;
    }

    rclcpp::MessageInfo info;
    if (!feed.input->take(m_image, info))
      return;
    try
    {
      namespace enc = sensor_msgs::image_encodings;
      const bool depth = m_image.encoding == enc::TYPE_16UC1;
      const bool lossless = depth || m_image.encoding == enc::MONO16;
      const bool color = enc::isColor(m_image.encoding);
      const auto source = cv_bridge::toCvShare(m_image, {}, color ? enc::BGR8 : m_image.encoding);
      const cv::Mat preview = OASIS::IMAGE::ResizePreview(source->image, m_bounds, depth);
      if (compressedRequested)
      {
        auto msg = std::make_unique<Compressed>();
        msg->header = m_image.header;
        msg->format = m_image.encoding + (lossless ? "; png compressed" : "; jpeg compressed");
        if (color)
          msg->format += " bgr8";
        if (cv::imencode(lossless ? ".png" : ".jpg", preview, msg->data,
                         lossless ? m_pngOptions : m_jpegOptions))
          feed.output->publish(std::move(msg));
      }
      if (videoRequested)
      {
        const cv::Mat frame = OASIS::IMAGE::MakeVideoPreview(preview, m_videoSize);
        auto msg = std::make_unique<Image>();
        cv_bridge::CvImage(m_image.header, enc::BGR8, frame).toImageMsg(*msg);
        feed.videoOutput.publish(std::move(msg));
      }
    }
    catch (const std::exception& e)
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Preview of %s failed: %s",
                           feed.topic.c_str(), e.what());
    }
  }

  cv::Size m_bounds;
  cv::Size m_videoSize;
  const std::vector<int> m_jpegOptions{cv::IMWRITE_JPEG_QUALITY, 75};
  const std::vector<int> m_pngOptions{cv::IMWRITE_PNG_COMPRESSION, 1};
  std::vector<Feed> m_feeds;
  size_t m_next{};
  Image m_image;
  rclcpp::CallbackGroup::SharedPtr m_inputGroup;
  rclcpp::TimerBase::SharedPtr m_timer;
};
} // namespace oasis_perception

RCLCPP_COMPONENTS_REGISTER_NODE(oasis_perception::ImagePreviewPublisher)
