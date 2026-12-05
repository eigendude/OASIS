/*
 *  Copyright (C) 2025-2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "apriltag/AprilTagVisualizer.h"

#include "apriltag/AprilTagGenerator.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <map>
#include <memory>
#include <string_view>
#include <utility>
#include <vector>

#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/time.hpp>

using namespace OASIS;

namespace
{
// Drawing colours
const cv::Scalar OUTLINE_COLOR(255, 255, 0, 255); // Aqua in BGRA

// Keep outlines through brief detector misses without freezing the camera image
constexpr auto TAG_HOLD = std::chrono::milliseconds(500);

// Bound retained arrays even when camera timestamps stall or jump backwards.
// At 15 fps the hold window contains about eight frames.
constexpr size_t MAX_DETECTION_ARRAYS = 64;

constexpr int OUTLINE_THICKNESS = 16;

std::vector<cv::Point> CreateOutline(const std::array<cv::Point2f, 4>& corners,
                                     float offsetDistance)
{
  std::vector<cv::Point> outline;
  outline.reserve(corners.size());

  double area = 0.0;
  for (std::size_t index = 0; index < corners.size(); ++index)
  {
    const auto& current = corners[index];
    const auto& next = corners[(index + 1) % corners.size()];
    area += current.x * next.y - next.x * current.y;
  }

  const bool isCounterClockwise = area > 0.0;

  std::array<cv::Point2f, 4> outwardNormals{};
  for (std::size_t index = 0; index < corners.size(); ++index)
  {
    const auto& current = corners[index];
    const auto& next = corners[(index + 1) % corners.size()];

    const cv::Point2f edge = next - current;
    const float length = std::hypot(edge.x, edge.y);

    if (length == 0.0F)
      continue;

    if (isCounterClockwise)
      outwardNormals[index] = cv::Point2f(edge.y / length, -edge.x / length);
    else
      outwardNormals[index] = cv::Point2f(-edge.y / length, edge.x / length);
  }

  for (std::size_t index = 0; index < corners.size(); ++index)
  {
    const cv::Point2f combinedNormal =
        outwardNormals[index] + outwardNormals[(index + corners.size() - 1) % corners.size()];

    const float magnitude = std::hypot(combinedNormal.x, combinedNormal.y);

    const cv::Point2f direction =
        magnitude > 0.0F ? combinedNormal * (1.0F / magnitude) : outwardNormals[index];

    outline.emplace_back(
        static_cast<int>(std::round(corners[index].x + direction.x * offsetDistance)),
        static_cast<int>(std::round(corners[index].y + direction.y * offsetDistance)));
  }

  return outline;
}

} // namespace

AprilTagVisualizer::AprilTagVisualizer(const rclcpp::Logger& logger)
  : m_logger(logger), m_tagGenerator(std::make_unique<AprilTagGenerator>(logger))
{
}

AprilTagVisualizer::~AprilTagVisualizer() = default;

sensor_msgs::msg::Image::SharedPtr AprilTagVisualizer::ProcessImage(
    const sensor_msgs::msg::Image& imageMsg)
{
  try
  {
    auto output = cv_bridge::toCvCopy(imageMsg);
    RenderDetections(output->image, imageMsg.header);
    return output->toImageMsg();
  }
  catch (const cv_bridge::Exception& exception)
  {
    RCLCPP_ERROR(m_logger, "cv_bridge exception: %s", exception.what());
    return nullptr;
  }
}

void AprilTagVisualizer::ProcessDetections(
    const apriltag_msgs::msg::AprilTagDetectionArray::ConstSharedPtr& msg)
{
  if (!msg || msg->detections.empty())
    return;

  if (m_detectionHistory.size() == MAX_DETECTION_ARRAYS)
    m_detectionHistory.pop_front();
  m_detectionHistory.push_back(msg);
}

void AprilTagVisualizer::RenderDetections(cv::Mat& image, const std_msgs::msg::Header& cameraHeader)
{
  using Array = apriltag_msgs::msg::AprilTagDetectionArray;
  const rclcpp::Time frameTime(cameraHeader.stamp);
  std::vector<const Array*> recent;
  for (const auto& msg : m_detectionHistory)
  {
    const auto age =
        (frameTime - rclcpp::Time(msg->header.stamp)).to_chrono<std::chrono::nanoseconds>();
    if (msg->header.frame_id == cameraHeader.frame_id && age >= age.zero() && age <= TAG_HOLD)
      recent.push_back(msg.get());
  }

  // Detector and image callbacks can arrive in either order. Select by capture
  // time and keep all occurrences of an ID in its newest eligible array.
  std::stable_sort(recent.begin(), recent.end(), [](const Array* lhs, const Array* rhs)
                   { return rclcpp::Time(lhs->header.stamp) > rclcpp::Time(rhs->header.stamp); });
  std::map<std::pair<std::string_view, int32_t>, const Array*> latest;
  for (const Array* msg : recent)
  {
    for (const auto& detection : msg->detections)
    {
      const auto key = std::pair<std::string_view, int32_t>{detection.family, detection.id};
      if (latest.try_emplace(key, msg).first->second == msg)
        DrawTag(image, detection);
    }
  }
}

std::array<cv::Point2f, 4> AprilTagVisualizer::ToCvCorners(
    const std::array<apriltag_msgs::msg::Point, 4>& corners)
{
  std::array<cv::Point2f, 4> cvCorners{};
  for (std::size_t i = 0; i < corners.size(); ++i)
  {
    cvCorners[i].x = static_cast<float>(corners[i].x);
    cvCorners[i].y = static_cast<float>(corners[i].y);
  }
  return cvCorners;
}

void AprilTagVisualizer::DrawTag(cv::Mat& image, const apriltag_msgs::msg::AprilTagDetection& tag)
{
  const auto corners = ToCvCorners(tag.corners);
  cv::polylines(image, CreateOutline(corners, static_cast<float>(OUTLINE_THICKNESS)), true,
                OUTLINE_COLOR, OUTLINE_THICKNESS, cv::LINE_AA);

  const cv::Mat tagImage = m_tagGenerator->Generate(tag.family, tag.id);
  if (tagImage.empty())
    return;

  cv::Mat tagColor;
  if (image.channels() == 4)
    cv::cvtColor(tagImage, tagColor, cv::COLOR_GRAY2BGRA);
  else if (image.channels() == 3)
    cv::cvtColor(tagImage, tagColor, cv::COLOR_GRAY2BGR);
  else if (image.channels() == 1)
    tagColor = tagImage;
  else
    return;

  // The generated tag image has an inverted vertical axis relative to the detected corner
  // ordering, so map the bottom row of the tag image to the first corner to render the
  // tag right side up while preserving its left-right orientation.
  const std::array<cv::Point2f, 4> sourceCorners = {
      cv::Point2f(0.0F, static_cast<float>(tagColor.rows - 1)),
      cv::Point2f(static_cast<float>(tagColor.cols - 1), static_cast<float>(tagColor.rows - 1)),
      cv::Point2f(static_cast<float>(tagColor.cols - 1), 0.0F), cv::Point2f(0.0F, 0.0F)};

  const auto bounds = cv::boundingRect(cv::Mat(corners)) & cv::Rect(cv::Point(), image.size());
  if (bounds.empty())
    return;

  auto localCorners = corners;
  for (auto& corner : localCorners)
    corner -= cv::Point2f(bounds.tl());

  const cv::Mat homography = cv::getPerspectiveTransform(sourceCorners.data(), localCorners.data());
  cv::Mat tile = image(bounds);
  cv::warpPerspective(tagColor, tile, homography, tile.size(), cv::INTER_NEAREST,
                      cv::BORDER_TRANSPARENT);
}
