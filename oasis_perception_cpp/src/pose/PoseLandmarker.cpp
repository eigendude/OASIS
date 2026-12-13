/*
 *  Copyright (C) 2025-2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "PoseLandmarker.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

using namespace oasis_perception;

namespace
{
using namespace oasis_mp;

// Indices in the MediaPipe body model
constexpr int NOSE = 0;
constexpr int LEFT_SHOULDER = 11;
constexpr int RIGHT_SHOULDER = 12;
constexpr int LEFT_WRIST = 15;
constexpr int RIGHT_WRIST = 16;

float Distance(Image image, Point a, Point b)
{
  return std::hypot((a.x - b.x) * image.width, (a.y - b.y) * image.height);
}

// Crops can overlap. Accept the refined nose or wrist only for the nearest
// matching body joint, independent of detection order or camera mirroring.
bool BelongsTo(
    Image image, const Bodies& bodies, const Point& anchor, Point refined, bool face, float radius)
{
  const float distance = Distance(image, anchor, refined);

  // Reject candidates in the outer half of the crop
  if (!(distance < radius / 2))
    return false;
  for (int i = 0; i < bodies.count; ++i)
  {
    for (int joint : {NOSE, LEFT_WRIST, RIGHT_WRIST})
    {
      if ((joint == NOSE) != face)
        continue;
      const auto& other = bodies.landmarks[i][joint];
      if (&other != &anchor && Distance(image, other, refined) <= distance)
        return false;
    }
  }
  return true;
}

template<class Result>
std::vector<Point> Refine(Detector* detector,
                          bool (*detect)(Detector*, Image, Result*),
                          Image image,
                          const Bodies& bodies,
                          int person,
                          int joint,
                          int radius)
{
  const Point& anchor = bodies.landmarks[person][joint];
  if (!(anchor.x >= 0 && anchor.x <= 1 && anchor.y >= 0 && anchor.y <= 1))
    return {};

  const int x = std::lround(anchor.x * image.width);
  const int y = std::lround(anchor.y * image.height);
  const int left = std::max(0, x - radius);
  const int top = std::max(0, y - radius);

  // RGBA8 uses four bytes per pixel. Keep the original row stride.
  Image crop{image.data + static_cast<size_t>(top) * image.stride + left * 4,
             std::min(image.width, x + radius) - left, std::min(image.height, y + radius) - top,
             image.stride};
  Result result;
  if (!detect(detector, crop, &result))
    throw std::runtime_error("MediaPipe crop inference failed");
  if (!result.count)
    return {};

  // Inverse crop projection. MediaPipe scales relative depth by image width.
  auto& points = result.landmarks[0];
  for (auto& p : points)
  {
    p.x = (left + p.x * crop.width) / image.width;
    p.y = (top + p.y * crop.height) / image.height;
    p.z *= static_cast<float>(crop.width) / image.width;
  }

  // The face mesh nose tip is point 1. The hand wrist is point 0.
  const bool face = joint == NOSE;
  if (!BelongsTo(image, bodies, anchor, points[face ? 1 : 0], face, radius))
    return {};
  return {std::begin(points), std::end(points)};
}
} // namespace

PoseLandmarker::PoseLandmarker(const std::string& directory, bool lite, int people, bool gpu)
  : m_detector(
        oasis_mp::OasisMpCreate(
            (directory + (lite ? "/pose_landmarker_lite.task" : "/pose_landmarker.task")).c_str(),
            (directory + "/face_landmarker.task").c_str(),
            (directory + "/hand_landmarker.task").c_str(),
            people,
            gpu),
        oasis_mp::OasisMpDestroy)
{
  if (!m_detector)
    throw std::runtime_error("Cannot create MediaPipe landmarkers from " + directory);
}

std::vector<Person> PoseLandmarker::Detect(oasis_mp::Image image, int64_t timestampMs)
{
  if (!image.data || image.width <= 0 || image.height <= 0 || image.stride / 4 < image.width)
    throw std::invalid_argument("Expected an RGBA8 image");

  // Camera stamps may repeat or reset. Only advance the internal video clock.
  m_lastTimeMs = std::max(timestampMs, m_lastTimeMs + 1);
  oasis_mp::Bodies bodies;
  if (!OasisMpBodies(m_detector.get(), image, m_lastTimeMs, &bodies))
    throw std::runtime_error("MediaPipe body inference failed");
  std::vector<Person> output(bodies.count);
  for (int i = 0; i < bodies.count; ++i)
  {
    Person& person = output[i];
    const auto& body = bodies.landmarks[i];
    std::copy(std::begin(body), std::end(body), person.body.begin());

    // One shoulder span on either side gives the part detector context.
    // Use the neck length as a lower bound in profile views.
    const float span = Distance(image, body[LEFT_SHOULDER], body[RIGHT_SHOULDER]);
    const float neck = std::min(Distance(image, body[NOSE], body[LEFT_SHOULDER]),
                                Distance(image, body[NOSE], body[RIGHT_SHOULDER]));
    const float scale = std::max(span, neck);
    if (!std::isfinite(scale) || scale < 1)
      continue;
    const int radius = std::ceil(std::min<float>(scale, std::max(image.width, image.height)));
    person.face = Refine(m_detector.get(), OasisMpFace, image, bodies, i, NOSE, radius);
    person.leftHand = Refine(m_detector.get(), OasisMpHand, image, bodies, i, LEFT_WRIST, radius);
    person.rightHand = Refine(m_detector.get(), OasisMpHand, image, bodies, i, RIGHT_WRIST, radius);
  }
  return output;
}
