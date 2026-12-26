/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "tv_cabinet.hpp"

#include "glb_asset.hpp"
#include "raster.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <stdexcept>

#include <assimp/Importer.hpp>
#include <assimp/postprocess.h>

namespace OASIS::TRAIN
{
TvCabinet::TvCabinet(const std::string& path)
{
  Assimp::Importer reader;
  const auto* scene =
      reader.ReadFile(path, aiProcess_Triangulate | aiProcess_ValidateDataStructure);
  if (!scene || !scene->mRootNode)
    throw std::runtime_error(reader.GetErrorString());
  const auto* body = scene->mRootNode->FindNode("VizioCabinet");
  const auto* face = scene->mRootNode->FindNode("VizioScreen");
  if (!body || !face || body->mParent != face->mParent)
    throw std::runtime_error("Expected sibling VizioCabinet and VizioScreen");

  const GlbAsset aperture(*scene, face);
  const auto span = aperture.high - aperture.low;
  // Metre tolerance for the nominal screen origin and its planar mesh
  constexpr float epsilon = 1e-6f;
  if (aperture.faces.size() != 2 || !(span[0] > 0 && span[1] > 0) || span[2] > epsilon ||
      cv::norm(aperture.high + aperture.low) > epsilon ||
      std::abs(span[0] * TV_HEIGHT - span[1] * TV_WIDTH) > epsilon)
    throw std::runtime_error("Invalid VIZIO screen datum");

  // Adapt the stand-free model to the locator's current active dimensions
  // in metres. Preserve physical thickness and the screen origin.
  GlbAsset shell(*scene, body);
  // The stand-free chassis is 1.75 inches deep and starts at the face
  constexpr float thickness = .04445f;
  if (std::abs(shell.high[2]) > epsilon || std::abs(shell.low[2] + thickness) > epsilon ||
      shell.low[0] >= aperture.low[0] || shell.high[0] <= aperture.high[0] ||
      shell.low[1] >= aperture.low[1] || shell.high[1] <= aperture.high[1])
    throw std::runtime_error("VIZIO case must extend behind its active face");
  const float sx = static_cast<float>(TV_WIDTH / span[0]);
  const float sy = static_cast<float>(TV_HEIGHT / span[1]);
  m_points = std::move(shell.points);
  m_faces = std::move(shell.faces);
  for (auto& point : m_points)
  {
    point[0] *= sx;
    point[1] *= sy;
  }
  size_t i = 0;
  for (const float x : {shell.low[0], shell.high[0]})
    for (const float y : {shell.low[1], shell.high[1]})
      for (const float z : {shell.low[2], shell.high[2]})
        m_box[i++] = {sx * x, sy * y, z};
}

void TvCabinet::Draw(cv::Mat& image,
                     const Display& display,
                     const cv::Matx33d& k,
                     const cv::Affine3d& fromT0,
                     const cv::Mat& depthMm,
                     std::span<uint64_t> orbit,
                     cv::Mat* paintedMm) const
{
  const auto valid = [&](const cv::Mat& m)
  { return m.type() == CV_16UC1 && m.size() == image.size(); };
  if (!display.inT0 || image.empty() || image.type() != CV_8UC3 ||
      (!depthMm.empty() && !valid(depthMm)) || (paintedMm && !valid(*paintedMm)) ||
      (!orbit.empty() && orbit.size() != image.total()))
    return;
  const auto panel = fromT0 * *display.inT0;
  if (!cv::checkRange(panel.matrix) || !cv::checkRange(k))
    return;
  const auto rotation = k * panel.rotation();
  const auto translation = k * panel.translation();
  const cv::Matx33f transform = rotation;
  const cv::Vec3f offset = translation;
  std::array<cv::Vec3f, 8> box;
  std::transform(m_box.begin(), m_box.end(), box.begin(),
                 [&](const auto& p) { return transform * p + offset; });
  const auto roi = ProjectedBounds(image.size(), box);
  if (roi.empty())
    return;

  // Clip actual shell triangles in the destination camera. Restrict
  // temporary depth and colour storage to the projected TV.
  std::vector<cv::Vec3f> projected(m_points.size());
  std::transform(m_points.begin(), m_points.end(), projected.begin(),
                 [&](const auto& p) { return transform * p + offset; });
  cv::Mat depth = cv::Mat::zeros(roi.size(), CV_32F);
  cv::Mat color(roi.size(), CV_8UC3);
  for (const auto& f : m_faces)
  {
    const cv::Vec3f face[]{projected[f[0]], projected[f[1]], projected[f[2]]};
    cv::Vec3f vertices[4];
    const int count = ClipNear(face, vertices);
    if (count < 3)
      continue;
    for (int i = 0; i < count; ++i)
    {
      vertices[i][0] -= roi.x;
      vertices[i][1] -= roi.y;
    }
    RasterFace(depth, vertices, count, &color, Color(f[3]));
  }

  // Keep the exact same aperture as DrawDisplay, including the readable
  // reverse view. No opaque model pixels may cover the active picture.
  const ScreenProjection projection(k, panel);
  const bool haveVideo = !display.bgr.empty() && display.bgr.type() == CV_8UC3;
  const bool mask = projection.invertible && (haveVideo || !projection.rear);
  for (int j = 0; j < roi.height; ++j)
  {
    const int y = roi.y + j;
    const auto* row = depth.ptr<float>(j);
    for (int i = 0; i < roi.width; ++i)
    {
      const float z = row[i];
      if (!(z > 0))
        continue;
      const int x = roi.x + i;
      if (mask && ScreenProjection::Contains(projection.inverse * cv::Vec3d(x, y, 1)))
        continue;
      const auto pixel = color.at<cv::Vec3b>(j, i);
      if (!orbit.empty())
      {
        auto& cell = orbit[y * image.cols + x];
        if (z > Depth(cell))
          cell = (uint64_t{std::bit_cast<uint32_t>(z)} << 32) | Pack(pixel);
        continue;
      }
      // Zero denotes missing Kinect depth. Never displace nearer live
      // geometry or a nearer surface already painted by the HUD.
      const auto mm = cv::saturate_cast<uint16_t>(1000.f / z);
      const auto nearer = [&](const cv::Mat& m)
      {
        const auto d = m.at<uint16_t>(y, x);
        return d && d < mm;
      };
      if ((!depthMm.empty() && nearer(depthMm)) || (paintedMm && nearer(*paintedMm)))
        continue;
      image.at<cv::Vec3b>(y, x) = pixel;
      if (paintedMm)
        paintedMm->at<uint16_t>(y, x) = mm;
    }
  }
}
} // namespace OASIS::TRAIN
