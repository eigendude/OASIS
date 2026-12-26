/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "camera_layer.hpp"

#include "raster.hpp"

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

namespace OASIS::TRAIN
{
CameraView::CameraView(const CameraModel* model,
                       const cv::Affine3d& opticalInT0,
                       const CameraGuide* physical,
                       cv::Vec3d tint)
  : hull(model),
    inT0(model ? opticalInT0 * model->ToOptical() : opticalInT0),
    optical(opticalInT0),
    guide(physical),
    bgr(tint)
{
}

cv::Rect CameraView::Bounds(cv::Size size, const cv::Affine3d& view, const Lens& lens) const
{
  cv::Rect bounds;
  if (hull)
    bounds = hull->Bounds(size, view * inT0, lens);
  if (part)
    bounds |= part->Bounds(size, view * partInT0, lens);
  if (guide)
    bounds |= guide->Bounds(size, view * optical, lens);
  return bounds;
}

void CameraLayer::Draw(cv::Size size,
                       const cv::Affine3d& view,
                       const Lens& lens,
                       std::span<uint64_t> pixels) const
{
  for (const auto& c : cameras)
  {
    if (c.hull)
      c.hull->Draw(size, view * c.inT0, lens, pixels);
    if (c.part)
      c.part->Draw(size, view * c.partInT0, lens, pixels);
  }
  if (kinect)
    kinect->Draw(size, view, lens, pixels, desks);
  for (const auto& c : cameras)
    if (c.guide)
      c.guide->Draw(size, view, c.optical, lens, pixels, c.bgr, 1., desks);
}

void CameraLayer::DrawLive(cv::Mat& image,
                           const cv::Mat& depthMm,
                           const HudDepth& paint,
                           const cv::Affine3d& view,
                           const Lens& lens) const
{
  DrawTiles(image, depthMm, paint, view, lens, {});
}

cv::Mat CameraLayer::DrawTiles(cv::Mat& image,
                               const cv::Mat& depthMm,
                               const HudDepth& paint,
                               const cv::Affine3d& view,
                               const Lens& lens,
                               const cv::Mat& nativePixels) const
{
  // Keep distant cameras in separate tiles. Merge overlaps so a single
  // packed depth key resolves foreground objects and all visible cameras.
  std::vector<cv::Rect> tiles;
  auto include = [&](cv::Rect bounds)
  {
    if (bounds.empty())
      return;
    for (size_t i = 0; i < tiles.size();)
    {
      if ((tiles[i] & bounds).empty())
        ++i;
      else
      {
        bounds |= tiles[i];
        tiles.erase(tiles.begin() + i);
        i = 0;
      }
    }
    tiles.push_back(bounds);
  };
  for (const auto& camera : cameras)
    include(camera.Bounds(image.size(), view, lens));
  if (kinect)
    include(kinect->Bounds(image.size(), view, lens));
  if (tiles.empty())
    return {};
  cv::Mat ink;
  // The mesh rasterizer uses pinhole rays. Look up just the background
  // samples covered by its tiles, leaving the native video in place.
  if (!nativePixels.empty())
    ink = cv::Mat::zeros(image.size(), CV_16SC3);
  const auto sample = [&](cv::Point q) -> cv::Point
  { return nativePixels.empty() ? q : cv::Point(nativePixels.at<cv::Point_<short>>(q)); };
  for (const auto& bounds : tiles)
  {
    std::vector<uint64_t> pixels(bounds.area());
    for (int y = 0; y < bounds.height; ++y)
      for (int x = 0; x < bounds.width; ++x)
      {
        const auto p = sample({x + bounds.x, y + bounds.y});
        if (!cv::Rect(cv::Point(), image.size()).contains(p))
          continue;
        const auto mm = paint.mm.at<uint16_t>(p);
        const int depth = mm || depthMm.empty() ? mm : depthMm.at<uint16_t>(p);
        const float inverse = depth ? 1000.f / depth : 0.f;
        const auto preserve = paint.surface.at<uint8_t>(p) != HudDepth::Scene;
        pixels[y * bounds.width + x] = (preserve ? KEEP_INK : 0) |
                                       (uint64_t{std::bit_cast<uint32_t>(inverse)} << 32) |
                                       Pack(image.at<cv::Vec3b>(p));
      }
    auto tile = lens;
    tile.k(0, 2) -= bounds.x;
    tile.k(1, 2) -= bounds.y;
    Draw(bounds.size(), view, tile, pixels);
    for (int y = 0; y < bounds.height; ++y)
      for (int x = 0; x < bounds.width; ++x)
      {
        const auto pixel = pixels[y * bounds.width + x];
        const cv::Vec3b color(uint8_t(pixel), uint8_t(pixel >> 8), uint8_t(pixel >> 16));
        const cv::Point q(x + bounds.x, y + bounds.y);
        if (nativePixels.empty())
          image.at<cv::Vec3b>(q) = color;
        else if (const auto p = sample(q); cv::Rect(cv::Point(), image.size()).contains(p))
          ink.at<cv::Vec3s>(q) = cv::Vec3s(color) - cv::Vec3s(image.at<cv::Vec3b>(p));
      }
  }
  return ink;
}

void RawCameraLayer::Draw(const CameraLayer& layer,
                          cv::Mat& image,
                          const HudDepth& paint,
                          const cv::Affine3d& view,
                          const Lens& native)
{
  if (layer.Empty())
    return;
  if (native.d == PlumbBob{})
  {
    layer.DrawLive(image, {}, paint, view, native);
    return;
  }
  if (m_lens.k != native.k || m_lens.d != native.d || m_toRect.size() != image.size())
  {
    m_lens = native;
    cv::Mat map;
    cv::initUndistortRectifyMap(native.k, native.d, cv::noArray(), native.k, image.size(), CV_32FC2,
                                map, cv::noArray());
    cv::convertMaps(map, {}, m_toRaw, cv::noArray(), CV_16SC2, true);
    cv::Mat grid(image.size(), CV_32FC2);
    for (int y = 0; y < image.rows; ++y)
      for (int x = 0; x < image.cols; ++x)
        grid.at<cv::Vec2f>(y, x) = cv::Vec2f(x, y);
    cv::undistortPoints(grid.reshape(2, 1), map, native.k, native.d, cv::noArray(), native.k);
    cv::convertMaps(map.reshape(2, image.rows), {}, m_toRect, m_weights, CV_16SC2);
  }
  const auto ink = layer.DrawTiles(image, {}, paint, view, Lens{native.k}, m_toRaw);
  if (ink.empty())
    return;
  // Warp only the signed change made by the camera graphics. A zero
  // change preserves even high-frequency native detail bit for bit.
  cv::Mat offset;
  cv::remap(ink, offset, m_toRect, m_weights, cv::INTER_LINEAR);
  cv::add(image, offset, image, cv::noArray(), CV_8U);
}
} // namespace OASIS::TRAIN
