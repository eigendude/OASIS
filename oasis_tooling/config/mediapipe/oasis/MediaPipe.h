/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */
#pragma once

#include <cstdint>

// Only caller-owned plain data crosses the Bazel / ROS library boundary
namespace oasis_mp
{
struct Detector;

// Coordinates normalized to image width and height. Depth is model-relative.
struct Point
{
  float x, y, z;
};

// Borrowed RGBA8 image or crop, dimensions in pixels and row stride in bytes
struct Image
{
  const uint8_t* data;
  int width, height, stride;
};

// MediaPipe index order. Only the first count rows are valid
template<int Rows, int Points>
struct Detections
{
  int count;
  Point landmarks[Rows][Points];
};

constexpr int MAX_PEOPLE = 5;
using Bodies = Detections<MAX_PEOPLE, 33>;
using Face = Detections<1, 478>;
using Hand = Detections<1, 21>;

extern "C"
{
  Detector* OasisMpCreate(
      const char* pose, const char* face, const char* hand, int people, bool gpu);
  // Split mode runs pose on the GPU and three independent crop graphs
  // on the CPU. Each graph can process one crop at a time.
  Detector* OasisMpCreateSplit(const char* pose, const char* face, const char* hand, int people);
  void OasisMpDestroy(Detector* detector);
  // Use increasing milliseconds for the full frame. Crops are independent images.
  bool OasisMpBodies(Detector* detector, Image image, int64_t timeMs, Bodies* output);
  bool OasisMpFace(Detector* detector, Image crop, Face* output);
  bool OasisMpHand(Detector* detector, Image crop, Hand* output);
  // Split mode only. Safe to call concurrently with OasisMpFace and OasisMpHand
  bool OasisMpRightHand(Detector* detector, Image crop, Hand* output);
}
} // namespace oasis_mp
