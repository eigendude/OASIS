/*
 *  Copyright (C) 2025-2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "PoseLandmarkerNode.h"

#include "pose/PoseLandmarker.h"

#include <algorithm>
#include <chrono>
#include <iterator>
#include <limits>
#include <stdexcept>

#include <ament_index_cpp/get_package_share_path.hpp>
#include <cv_bridge/cv_bridge.hpp>
#include <sensor_msgs/image_encodings.hpp>

using namespace oasis_perception;

namespace
{
oasis_msgs::msg::Landmark ToMessage(const oasis_mp::Point& point)
{
  oasis_msgs::msg::Landmark landmark;
  landmark.x = point.x;
  landmark.y = point.y;
  landmark.z = point.z;
  return landmark;
}
} // namespace

PoseLandmarkerNode::PoseLandmarkerNode(rclcpp::Node& node) : m_node(node)
{
}

PoseLandmarkerNode::~PoseLandmarkerNode() = default;

bool PoseLandmarkerNode::Start()
{
  const bool lite = m_node.declare_parameter("use_lite_model", false);
  const auto model = m_node.declare_parameter<std::string>("pose_model", lite ? "lite" : "heavy");
  const bool gpu = m_node.declare_parameter("use_gpu", false);
  const bool cpuDetails = m_node.declare_parameter("cpu_refinement", false);
  const int people = m_node.declare_parameter<int>("num_poses", oasis_mp::MAX_PEOPLE);
  const bool lazy = m_node.declare_parameter("lazy_input", false);
  auto directory = m_node.declare_parameter<std::string>("model_directory", "");
  if (people < 1 || people > oasis_mp::MAX_PEOPLE)
  {
    RCLCPP_ERROR(m_node.get_logger(), "num_poses must be in [1, %d]", oasis_mp::MAX_PEOPLE);
    return false;
  }
  try
  {
    if (directory.empty())
      directory =
          (ament_index_cpp::get_package_share_path("oasis_perception_py") / "mediapipe").string();
    const auto backend = !gpu         ? PoseBackend::CPU
                         : cpuDetails ? PoseBackend::GPU_BODY_CPU_DETAILS
                                      : PoseBackend::GPU;
    m_landmarker = std::make_unique<PoseLandmarker>(directory, model, people, backend);
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(m_node.get_logger(), "%s", e.what());
    return false;
  }
  m_bodies = m_node.create_publisher<Bodies>("pose_landmarks", 1);
  m_combined = m_node.create_publisher<Combined>("combined_pose", 1);
  if (lazy)
    m_demandTimer =
        m_node.create_wall_timer(std::chrono::milliseconds(200), [this] { UpdateSubscription(); });
  UpdateSubscription();
  return true;
}

void PoseLandmarkerNode::Stop()
{
  m_demandTimer.reset();
  m_input.reset();
  m_landmarker.reset();
}

void PoseLandmarkerNode::UpdateSubscription()
{
  const auto hasSubscribers = [](const auto& publisher)
  {
    return publisher->get_subscription_count() || publisher->get_intra_process_subscription_count();
  };
  if (m_demandTimer && !hasSubscribers(m_bodies) && !hasSubscribers(m_combined))
  {
    m_input.reset();
    return;
  }
  // The mutually exclusive default group serializes the graph and demand timer.
  // Only retain the newest pending frame when inference is slower than capture.
  if (!m_input)
    m_input =
        m_node.create_subscription<Image>("image", rclcpp::SensorDataQoS().keep_last(1),
                                          [this](Image::ConstSharedPtr image) { OnImage(image); });
}

void PoseLandmarkerNode::OnImage(const Image::ConstSharedPtr& image)
{
  try
  {
    const auto frame = cv_bridge::toCvShare(image, sensor_msgs::image_encodings::RGBA8);
    const auto& pixels = frame->image;
    if (pixels.step[0] > std::numeric_limits<int>::max())
      throw std::invalid_argument("Image stride exceeds MediaPipe limit");

    // The graph consumes milliseconds. Publish the original nanosecond header.
    const auto timestamp = rclcpp::Time(image->header.stamp).nanoseconds() / 1000000;
    const auto people = m_landmarker->Detect(
        {pixels.data, pixels.cols, pixels.rows, static_cast<int>(pixels.step[0])}, timestamp);
    Combined combined;
    Bodies bodies;
    combined.header = bodies.header = image->header;
    for (const auto& person : people)
    {
      auto& out = combined.poses.emplace_back();
      std::ranges::transform(person.body, out.body.begin(), ToMessage);
      std::ranges::transform(person.face, std::back_inserter(out.face), ToMessage);
      std::ranges::transform(person.leftHand, std::back_inserter(out.left_hand), ToMessage);
      std::ranges::transform(person.rightHand, std::back_inserter(out.right_hand), ToMessage);
      bodies.poses.emplace_back().landmarks.assign(out.body.begin(), out.body.end());
    }
    m_bodies->publish(bodies);
    m_combined->publish(combined);
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR_THROTTLE(m_node.get_logger(), *m_node.get_clock(), 5000, "Skipping pose frame: %s",
                          e.what());
  }
}
