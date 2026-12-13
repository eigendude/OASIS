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
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <type_traits>
#include <vector>

#include <image_transport/image_transport.hpp>
#include <oasis_msgs/msg/combined_pose_array.hpp>
#include <oasis_msgs/msg/pose_landmarks_array.hpp>
#include <opencv2/imgproc.hpp>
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
    m_confirm = declare_parameter<bool>("confirm_new_pose", false);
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
  using Combined = oasis_msgs::msg::CombinedPoseArray;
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
    std::vector<OASIS::POSE::Person> people;
  };

  void UpdateSubscriptions()
  {
    if (m_output.getNumSubscribers() == 0)
    {
      if (m_images)
      {
        m_images.reset();
        m_poses.reset();
        m_combined.reset();
        std::lock_guard lock(m_mutex);
        m_imagesByDeadline.clear();
        m_overlays.clear();
        m_pending.reset();
      }
    }
    else if (!m_images)
    {
      const auto qos = rclcpp::QoS(1).best_effort();
      m_combined = create_subscription<Combined>(
          "combined_pose", qos, [this](Combined::ConstSharedPtr msg) { SavePose(*msg); });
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

    // A native worker publishes both topics with the same stamp. Use the body
    // topic only with the Python worker, which has no combined output.
    if (m_combined && m_combined->get_publisher_count() == 0)
    {
      if (!m_poses)
        m_poses = create_subscription<Poses>("pose_landmarks", rclcpp::QoS(1).best_effort(),
                                             [this](Poses::ConstSharedPtr msg) { SavePose(*msg); });
    }
    else
      m_poses.reset();
  }

  template<typename Message>
  void SavePose(const Message& message)
  {
    if (message.header.frame_id.empty())
      return;

    // A miss cancels a tentative detection but leaves confirmed poses to
    // expire in capture time. This avoids flashes at both ends of a track.
    if (message.poses.empty())
    {
      std::lock_guard lock(m_mutex);
      m_pending.reset();
      return;
    }
    auto overlay = std::make_shared<Overlay>();
    overlay->stamp = CaptureTime(message.header.stamp);
    overlay->frame = message.header.frame_id;
    auto points = [](const auto& group)
    {
      std::vector<cv::Point2f> result;
      result.reserve(group.size());
      for (const auto& landmark : group)
        result.emplace_back(landmark.x, landmark.y);
      return result;
    };
    for (const auto& pose : message.poses)
    {
      auto& person = overlay->people.emplace_back();
      if constexpr (std::is_same_v<Message, Combined>)
      {
        person.body = points(pose.body);
        person.face = points(pose.face);
        person.leftHand = points(pose.left_hand);
        person.rightHand = points(pose.right_hand);
      }
      else
        person.body = points(pose.landmarks);
    }
    std::lock_guard lock(m_mutex);
    if (m_confirm && !SelectPose(message.header))
    {
      // Require consecutive, distinct captures before drawing a new overlay
      if (!m_pending || m_pending->frame_id != overlay->frame ||
          overlay->stamp <= CaptureTime(m_pending->stamp) ||
          overlay->stamp - CaptureTime(m_pending->stamp) > m_maxAge)
      {
        m_pending = message.header;
        return;
      }
    }
    m_pending.reset();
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
        const bool rgb = image->encoding == sensor_msgs::image_encodings::RGB8;
        if ((!rgb && image->encoding != sensor_msgs::image_encodings::BGR8) || image->width == 0 ||
            image->height == 0 || image->width > std::numeric_limits<int>::max() ||
            image->height > std::numeric_limits<int>::max() ||
            image->step < uint64_t{image->width} * 3 ||
            image->data.size() != uint64_t{image->height} * image->step)
          throw std::invalid_argument("expected a valid RGB8 or BGR8 image");

        cv::Mat pixels(static_cast<int>(image->height), static_cast<int>(image->width), CV_8UC3,
                       image->data.data(), image->step);
        if (rgb)
        {
          cv::cvtColor(pixels, pixels, cv::COLOR_RGB2BGR);
          image->encoding = sensor_msgs::image_encodings::BGR8;
        }
        if (overlay && !overlay->people.empty())
        {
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

  bool m_confirm{false};
  std::optional<std_msgs::msg::Header> m_pending;
  std::chrono::milliseconds m_maxAge{};
  std::chrono::milliseconds m_delay{};
  image_transport::Publisher m_output;
  rclcpp::Subscription<Image>::SharedPtr m_images;
  rclcpp::Subscription<Poses>::SharedPtr m_poses;
  rclcpp::Subscription<Combined>::SharedPtr m_combined;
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
