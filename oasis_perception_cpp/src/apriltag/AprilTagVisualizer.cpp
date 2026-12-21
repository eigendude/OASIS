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
#include <cstdint>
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
// Keep outlines through brief detector misses without freezing the camera image
constexpr auto TAG_HOLD = std::chrono::milliseconds(500);

// Bound retained arrays even when camera timestamps stall or jump backwards.
// At 15 fps the hold window contains about eight frames.
constexpr size_t MAX_DETECTION_ARRAYS = 64;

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
        DrawTag(image, detection, msg->header.stamp != cameraHeader.stamp);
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

void AprilTagVisualizer::DrawTag(cv::Mat& image,
                                 const apriltag_msgs::msg::AprilTagDetection& tag,
                                 bool held)
{
  // The square families have a one-cell white margin followed by one
  // cell of black ink. Map the detector's outside edge to the latter.
  // Leave the other families on their native generated grids.
  const bool square = tag.family == "tag36h11" || tag.family == "tag36h10" ||
                      tag.family == "tag25h9" || tag.family == "tag16h5";
  const cv::Mat bitmap = m_tagGenerator->Generate(tag.family, tag.id, 1);
  if (bitmap.empty())
    return;
  auto corners = ToCvCorners(tag.corners);
  if (square)
  {
    // Detector coordinates start at the pixel corner, OpenCV at its center
    for (auto& p : corners)
      p -= cv::Point2f(.5F, .5F);
  }
  if (!cv::isContourConvex(corners))
    return;

  // Allow room for a three-pixel exterior line and antialiasing
  auto bounds = cv::boundingRect(corners);
  bounds += cv::Size(10, 10);
  bounds -= cv::Point(5, 5);
  bounds &= cv::Rect(cv::Point(), image.size());
  if (bounds.empty())
    return;
  cv::Mat tile = image(bounds);
  std::array<cv::Point, 4> outline;
  for (size_t i = 0; i < corners.size(); ++i)
  {
    corners[i] -= cv::Point2f(bounds.tl());
    // Four fractional bits preserve oblique edges to 1/16 pixel
    outline[i] = corners[i] * 16.F;
  }

  // The 8x8 grid for 36h11 contains the 6x6 payload with a transparent
  // ink frame. Reserve distinct mask values for ink and outside paper.
  constexpr uint8_t ink = 1;
  constexpr uint8_t paper = 2;
  cv::Mat grid = bitmap;
  if (square)
  {
    grid = bitmap(cv::Rect(1, 1, bitmap.cols - 2, bitmap.rows - 2)).clone();
    cv::rectangle(grid, cv::Rect(cv::Point(), grid.size()), ink);
  }
  // Detector order starts at bottom left. Outer boundaries are half a
  // cell beyond the first and last pixel centers.
  const float right = grid.cols - .5F;
  const float bottom = grid.rows - .5F;
  const std::array<cv::Point2f, 4> source{
      {{-.5F, bottom}, {right, bottom}, {right, -.5F}, {-.5F, -.5F}}};
  cv::Mat mask;
  cv::warpPerspective(grid, mask, cv::getPerspectiveTransform(source.data(), corners.data()),
                      tile.size(), cv::INTER_NEAREST, cv::BORDER_CONSTANT, paper);
  if (held && square)
  {
    // A previous detection can differ by a fraction of a pixel. Preserve a
    // pixel of camera image on either side of the estimated ink boundary.
    cv::Mat keep;
    cv::dilate(mask == ink, keep, cv::Mat());
    mask.setTo(ink, keep);
  }
  cv::Mat stroke = cv::Mat::zeros(tile.size(), CV_8U);
  cv::polylines(stroke, outline, true, 255, 5, cv::LINE_AA, 4);
  tile.setTo(cv::Scalar(208, 224, 64, 255), (stroke > 127) & (mask == paper));
  tile.setTo(cv::Scalar(0, 0, 0, 255), mask == 0);
  tile.setTo(cv::Scalar::all(255), mask == 255);
}
