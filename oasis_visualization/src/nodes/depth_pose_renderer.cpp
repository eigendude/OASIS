/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "pose/pose_overlay.hpp"

#include <chrono>
#include <condition_variable>
#include <deque>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <image_transport/image_transport.hpp>
#include <oasis_msgs/msg/pose_landmarks_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/image.hpp>

using namespace std::chrono_literals;

namespace
{
// A 30 Hz camera spans five capture intervals in 150 ms. Keep a few more
// results so early or out-of-order inference cannot hide a compatible pose
constexpr size_t POSE_HISTORY = 8;
constexpr auto DEMAND_INTERVAL = 200ms;

std::chrono::nanoseconds CaptureTime(const builtin_interfaces::msg::Time& stamp)
{
  return std::chrono::seconds{stamp.sec} + std::chrono::nanoseconds{stamp.nanosec};
}
} // namespace

namespace oasis_visualization
{
class DepthPoseRenderer final : public rclcpp::Node
{
public:
  explicit DepthPoseRenderer(const rclcpp::NodeOptions& options)
    : Node("depth_pose_renderer", options)
  {
    m_maxAge = std::chrono::milliseconds{declare_parameter<int>("max_pose_age_ms", 150)};
    if (m_maxAge < 0ms)
      throw std::invalid_argument("max_pose_age_ms must be nonnegative");
    m_output = image_transport::create_publisher(*this, "pose_image", rclcpp::QoS(1));
    m_demand = create_wall_timer(DEMAND_INTERVAL, [this] { UpdateSubscriptions(); });
    m_worker = std::thread([this] { RenderFrames(); });
  }

  ~DepthPoseRenderer() override
  {
    {
      std::lock_guard lock(m_mutex);
      m_stopping = true;
    }
    m_ready.notify_one();
    m_worker.join();
  }

private:
  using Image = sensor_msgs::msg::Image;
  using Poses = oasis_msgs::msg::PoseLandmarksArray;

  struct Overlay
  {
    std::chrono::nanoseconds stamp;
    std::string frame;
    std::vector<std::vector<cv::Point2f>> people;
  };

  void UpdateSubscriptions()
  {
    if (m_output.getNumSubscribers() == 0)
    {
      if (m_images)
      {
        m_images.reset();
        m_poses.reset();
        std::lock_guard lock(m_mutex);
        m_pending.reset();
        m_overlays.clear();
      }
    }
    else if (!m_images)
    {
      const auto qos = rclcpp::QoS(1).best_effort();
      m_poses = create_subscription<Poses>("pose_landmarks", qos,
                                           [this](Poses::ConstSharedPtr msg) { SavePose(*msg); });
      m_images = create_subscription<Image>("image", qos,
                                            [this](Image::UniquePtr image)
                                            {
                                              {
                                                std::lock_guard lock(m_mutex);
                                                m_pending = std::move(image);
                                              }
                                              m_ready.notify_one();
                                            });
    }
  }

  void SavePose(const Poses& message)
  {
    if (message.header.frame_id.empty())
      return;
    auto overlay = std::make_shared<Overlay>();
    overlay->stamp = CaptureTime(message.header.stamp);
    overlay->frame = message.header.frame_id;
    for (const auto& pose : message.poses)
    {
      auto& person = overlay->people.emplace_back();
      person.reserve(pose.landmarks.size());
      for (const auto& landmark : pose.landmarks)
        person.emplace_back(landmark.x, landmark.y);
    }
    std::lock_guard lock(m_mutex);
    m_overlays.push_front(std::move(overlay));
    if (m_overlays.size() > POSE_HISTORY)
      m_overlays.pop_back();
  }

  std::shared_ptr<const Overlay> SelectPose(const std_msgs::msg::Header& header) const
  {
    const auto stamp = CaptureTime(header.stamp);
    std::shared_ptr<const Overlay> newest;
    for (const auto& overlay : m_overlays)
    {
      const auto age = stamp - overlay->stamp;
      if (overlay->frame == header.frame_id && age >= 0ns && age <= m_maxAge &&
          (!newest || overlay->stamp > newest->stamp))
        newest = overlay;
    }
    return newest;
  }

  void RenderFrames()
  {
    while (true)
    {
      Image::UniquePtr image;
      std::shared_ptr<const Overlay> overlay;
      {
        std::unique_lock lock(m_mutex);
        m_ready.wait(lock, [this] { return m_stopping || m_pending; });
        if (m_stopping)
          return;
        image = std::move(m_pending);
        overlay = SelectPose(image->header);
      }

      try
      {
        if (m_output.getNumSubscribers() == 0)
          continue;
        if (image->encoding != sensor_msgs::image_encodings::RGB8 || image->width == 0 ||
            image->height == 0 || image->width > std::numeric_limits<int>::max() ||
            image->height > std::numeric_limits<int>::max() ||
            image->step < uint64_t{image->width} * 3 ||
            image->data.size() != uint64_t{image->height} * image->step)
          throw std::invalid_argument("expected a valid RGB8 depth visualization");

        if (overlay && !overlay->people.empty())
        {
          cv::Mat pixels(static_cast<int>(image->height), static_cast<int>(image->width), CV_8UC3,
                         image->data.data(), image->step);
          for (const auto& person : overlay->people)
            OASIS::POSE::DrawPose(pixels, person);
        }
        m_output.publish(std::move(image));
      }
      catch (const std::exception& e)
      {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Depth pose frame skipped: %s",
                             e.what());
      }
    }
  }

  std::chrono::milliseconds m_maxAge{};
  image_transport::Publisher m_output;
  rclcpp::Subscription<Image>::SharedPtr m_images;
  rclcpp::Subscription<Poses>::SharedPtr m_poses;
  rclcpp::TimerBase::SharedPtr m_demand;
  std::mutex m_mutex;
  std::condition_variable m_ready;
  Image::UniquePtr m_pending;
  std::deque<std::shared_ptr<const Overlay>> m_overlays;
  bool m_stopping{false};
  std::thread m_worker;
};
} // namespace oasis_visualization

RCLCPP_COMPONENTS_REGISTER_NODE(oasis_visualization::DepthPoseRenderer)
