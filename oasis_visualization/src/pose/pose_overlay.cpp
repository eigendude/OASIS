/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "pose_overlay.hpp"

#include <algorithm>
#include <array>
#include <optional>
#include <span>
#include <utility>

#include <opencv2/imgproc.hpp>

namespace
{
// MediaPipe's 33 normalized pose landmarks and their skeletal connections
constexpr size_t LANDMARK_COUNT = 33;
constexpr std::pair<size_t, size_t> CONNECTIONS[]{
    {0, 1},   {1, 2},   {2, 3},   {3, 7},   {0, 4},   {4, 5},   {5, 6},   {6, 8},   {9, 10},
    {11, 12}, {11, 13}, {13, 15}, {15, 17}, {15, 19}, {15, 21}, {17, 19}, {12, 14}, {14, 16},
    {16, 18}, {16, 20}, {16, 22}, {18, 20}, {11, 23}, {12, 24}, {23, 24}, {23, 25}, {24, 26},
    {25, 27}, {26, 28}, {27, 29}, {28, 30}, {29, 31}, {30, 32}, {27, 31}, {28, 32}};

// Stroke width and joint radius are in output pixels. Colors use BGR order.
constexpr int JOINT_RADIUS = 4;
constexpr int LIMB_THICKNESS = 5;
const cv::Scalar JOINT_COLOR{0, 138, 255};
const cv::Scalar LIMB_COLOR{255, 255, 255};
// MediaPipe face oval, eyes, eyebrows, lips and nose. Use contours so the
// underlying face stays visible even when the subject is far from the camera.
constexpr int FACE_SIZE = 478;
constexpr int HAND_SIZE = 21;
const cv::Scalar DETAIL_COLOR{255, 238, 80};

std::optional<cv::Point> Pixel(const cv::Mat& bgr, const cv::Point3f& point)
{
  if (point.x >= 0 && point.x <= 1 && point.y >= 0 && point.y <= 1)
    return cv::Point{cvRound(point.x * (bgr.cols - 1)), cvRound(point.y * (bgr.rows - 1))};
  return {};
}

void DrawFace(cv::Mat& bgr, std::span<const cv::Point3f> face)
{
  if (face.size() != FACE_SIZE)
    return;
  auto contour = [&](std::initializer_list<size_t> path)
  {
    std::optional<cv::Point> previous;
    for (const size_t index : path)
    {
      const auto point = Pixel(bgr, face[index]);
      if (previous && point)
        cv::line(bgr, *previous, *point, DETAIL_COLOR, 1, cv::LINE_AA);
      previous = point;
    }
  };
  contour({10,  338, 297, 332, 284, 251, 389, 356, 454, 323, 361, 288, 397,
           365, 379, 378, 400, 377, 152, 148, 176, 149, 150, 136, 172, 58,
           132, 93,  234, 127, 162, 21,  54,  103, 67,  109, 10});
  contour({33, 160, 158, 133, 153, 144, 33});
  contour({263, 387, 385, 362, 380, 373, 263});
  contour({70, 63, 105, 66, 107});
  contour({336, 296, 334, 293, 300});
  contour({61, 37, 0, 267, 291, 314, 17, 84, 61});
  contour({168, 6, 1, 2});
  for (const size_t iris : {468, 473})
    if (const auto point = Pixel(bgr, face[iris]))
      cv::circle(bgr, *point, 2, JOINT_COLOR, cv::FILLED, cv::LINE_AA);
}

void DrawHand(cv::Mat& bgr, std::span<const cv::Point3f> hand)
{
  if (hand.size() != HAND_SIZE)
    return;
  // Each finger has four consecutive joints after the wrist at index zero
  for (size_t i = 1; i < hand.size(); ++i)
  {
    const auto point = Pixel(bgr, hand[i]);
    if (!point)
      continue;
    const size_t parent = i % 4 == 1 ? 0 : i - 1;
    if (const auto start = Pixel(bgr, hand[parent]))
      cv::line(bgr, *start, *point, DETAIL_COLOR, 2, cv::LINE_AA);
    cv::circle(bgr, *point, 2, JOINT_COLOR, cv::FILLED, cv::LINE_AA);
  }
}
} // namespace

void OASIS::POSE::DrawPose(cv::Mat& bgr, const Person& person)
{
  std::array<std::optional<cv::Point>, LANDMARK_COUNT> pixels{};
  for (size_t i = 0; i < std::min(person.body.size(), pixels.size()); ++i)
  {
    // Suppress coarse face and finger points when a detailed contour is present
    if ((i < 11 && person.face.size() == FACE_SIZE) ||
        (i >= 17 && i <= 22 && (i % 2 ? person.leftHand : person.rightHand).size() == HAND_SIZE))
      continue;
    pixels[i] = Pixel(bgr, person.body[i]);
  }
  for (const auto& [from, to] : CONNECTIONS)
  {
    if (pixels[from] && pixels[to])
      cv::line(bgr, *pixels[from], *pixels[to], LIMB_COLOR, LIMB_THICKNESS);
  }
  for (const auto& point : pixels)
  {
    if (point)
      cv::circle(bgr, *point, JOINT_RADIUS, JOINT_COLOR, cv::FILLED);
  }
  DrawFace(bgr, person.face);
  DrawHand(bgr, person.leftHand);
  DrawHand(bgr, person.rightHand);
}
