/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "camera_model.hpp"
#include "kinect.hpp"

namespace OASIS::TRAIN
{
// One camera at the destination exposure. The model and guide share the
// same optical registration and may be unavailable independently.
class CameraView
{
public:
  CameraView(const CameraModel* model,
             const cv::Affine3d& opticalInT0,
             const CameraGuide* physical,
             cv::Vec3d tint);

  const CameraModel* hull; // Borrowed geometry in model metres
  cv::Affine3d inT0; // T0 from model, metres
  cv::Affine3d optical; // T0 from optical, metres
  const CameraGuide* guide; // Borrowed geometry in optical metres
  const CameraModel* part{}; // Optional keyboard or separate camera module
  cv::Affine3d partInT0; // T0 from secondary model, metres
  cv::Vec3d bgr; // Rim colour, 0 to 255

  cv::Rect Bounds(cv::Size size, const cv::Affine3d& view, const Lens& lens) const;
};

// Every exposure starts with an empty set. Draw opaque geometry first,
// then depth-test all guides against the same destination surfaces.
class CameraLayer
{
public:
  GuideOccluders desks;
  std::vector<CameraView> cameras;
  std::optional<Kinect> kinect;
  bool Empty() const { return cameras.empty() && !kinect; }
  void Draw(cv::Size size,
            const cv::Affine3d& view,
            const Lens& lens,
            std::span<uint64_t> pixels) const;
  void DrawLive(cv::Mat& image,
                const cv::Mat& depthMm,
                const HudDepth& paint,
                const cv::Affine3d& view,
                const Lens& lens) const;

private:
  friend class RawCameraLayer;
  cv::Mat DrawTiles(cv::Mat& image,
                    const cv::Mat& depthMm,
                    const HudDepth& paint,
                    const cv::Affine3d& view,
                    const Lens& lens,
                    const cv::Mat& nativePixels) const;
};

// Raw destinations require the inverse sample map as well as the forward
// lens map. Cache both and composite only changes to the camera layer.
class RawCameraLayer
{
public:
  void Draw(const CameraLayer& layer,
            cv::Mat& image,
            const HudDepth& paint,
            const cv::Affine3d& view,
            const Lens& native);

private:
  Lens m_lens{};
  cv::Mat m_toRaw, m_toRect, m_weights;
};
} // namespace OASIS::TRAIN
