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
// Bound retained HD buffers even if the source overruns the render thread
constexpr size_t MAX_BUFFERED_IMAGES = 10;
// Cover the display delay and the grace period at up to 30 pose results/s
constexpr size_t POSE_HISTORY = 16;
// Half of one 15 Hz color interval, for matching independent depth and RGB
constexpr auto MAX_POSE_LEAD = 34ms;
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
    m_delay = std::chrono::milliseconds{declare_parameter<int>("presentation_delay_ms", 85)};
    if (m_delay < 0ms || m_delay > 250ms)
      throw std::invalid_argument("presentation_delay_ms must be between 0 and 250");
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

  using Clock = std::chrono::steady_clock;

  struct BufferedImage
  {
    Clock::time_point due;
    Image::UniquePtr image;
  };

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
        m_imagesByDeadline.clear();
        m_overlays.clear();
      }
    }
    else if (!m_images)
    {
      const auto qos = rclcpp::QoS(1).best_effort();
      m_poses = create_subscription<Poses>("pose_landmarks", qos,
                                           [this](Poses::ConstSharedPtr msg) { SavePose(*msg); });
      m_images = create_subscription<Image>(
          "image", qos,
          [this](Image::UniquePtr image)
          {
            {
              std::lock_guard lock(m_mutex);
              // Preserve the oldest deadline under overload
              if (m_imagesByDeadline.size() == MAX_BUFFERED_IMAGES)
                m_imagesByDeadline.pop_back();
              m_imagesByDeadline.push_back({Clock::now() + m_delay, std::move(image)});
            }
            m_ready.notify_one();
          });
    }
  }

  void SavePose(const Poses& message)
  {
    // An isolated missed detection must not erase a still-fresh skeleton.
    // SelectPose expires the last positive result in capture time.
    if (message.header.frame_id.empty() || message.poses.empty())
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
    std::shared_ptr<const Overlay> closest;
    for (const auto& overlay : m_overlays)
    {
      const auto age = stamp - overlay->stamp;
      if (overlay->frame != header.frame_id || age < -MAX_POSE_LEAD || age > m_maxAge)
        continue;
      if (!closest || std::chrono::abs(age) < std::chrono::abs(stamp - closest->stamp))
        closest = overlay;
    }
    return closest;
  }

  void RenderFrames()
  {
    while (true)
    {
      Image::UniquePtr image;
      std::shared_ptr<const Overlay> overlay;
      {
        std::unique_lock lock(m_mutex);
        m_ready.wait(lock, [this] { return m_stopping || !m_imagesByDeadline.empty(); });
        if (m_stopping)
          return;
        const auto now = Clock::now();
        const auto due = m_imagesByDeadline.front().due;
        if (now < due)
        {
          m_ready.wait_until(lock, due);
          continue;
        }

        // After a slow render, submit only the freshest frame that is due
        do
        {
          image = std::move(m_imagesByDeadline.front().image);
          m_imagesByDeadline.pop_front();
        } while (!m_imagesByDeadline.empty() && m_imagesByDeadline.front().due <= now);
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
  std::chrono::milliseconds m_delay{};
  image_transport::Publisher m_output;
  rclcpp::Subscription<Image>::SharedPtr m_images;
  rclcpp::Subscription<Poses>::SharedPtr m_poses;
  rclcpp::TimerBase::SharedPtr m_demand;
  std::mutex m_mutex;
  std::condition_variable m_ready;
  std::deque<BufferedImage> m_imagesByDeadline;
  std::deque<std::shared_ptr<const Overlay>> m_overlays;
  bool m_stopping{false};
  std::thread m_worker;
};
} // namespace oasis_visualization

RCLCPP_COMPONENTS_REGISTER_NODE(oasis_visualization::DepthPoseRenderer)
