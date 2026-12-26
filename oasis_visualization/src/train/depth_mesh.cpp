/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "depth_mesh.hpp"

#include "raster_bands.hpp"

#include <array>
#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <utility>

#include <opencv2/imgproc.hpp>

namespace OASIS::TRAIN
{
namespace
{
// White point in the Hallway Kinect bridge's reversed Viridis lookup
constexpr double MAX_DEPTH_MM = 4500.;

const std::array<cv::Vec3b, 256>& Palette()
{
  static const auto colors = []
  {
    std::array<cv::Vec3b, 256> result;
    cv::Mat ramp(1, 256, CV_8U);
    for (int i = 0; i < 256; ++i)
      ramp.at<uint8_t>(0, i) = 255 - i;
    cv::Mat bgr(1, 256, CV_8UC3, result.data());
    cv::applyColorMap(ramp, bgr, cv::COLORMAP_VIRIDIS);
    result[0] = {};
    return result;
  }();
  return colors;
}
} // namespace

cv::Mat DepthFromViridis(const cv::Mat& bgr)
{
  // Kinect maps 0..4500 mm to reversed Viridis bins, with bin zero black.
  // Index by green to limit the exact BGR comparison to at most four bins.
  static const auto byGreen = []
  {
    std::array<std::vector<std::pair<cv::Vec3b, uint16_t>>, 256> table;
    const auto& colors = Palette();
    // Exclude missing and saturated depths. For repeated colors use the
    // far edge of the farthest matching bin to avoid false occlusion.
    for (int i = 254; i > 0; --i)
    {
      const auto color = colors[i];
      table[color[1]].emplace_back(color, cvCeil((i + .5) * MAX_DEPTH_MM / 255.));
    }
    return table;
  }();

  cv::Mat depth = cv::Mat::zeros(bgr.size(), CV_16U);
  for (int y = 0; y < bgr.rows; ++y)
  {
    const auto* row = bgr.ptr<cv::Vec3b>(y);
    auto* mm = depth.ptr<uint16_t>(y);
    for (int x = 0; x < bgr.cols; ++x)
    {
      for (const auto& [color, z] : byGreen[row[x][1]])
      {
        if (row[x] == color)
        {
          mm[x] = z;
          break;
        }
      }
    }
  }
  return depth;
}

DepthMesh::DepthMesh(const std::string& path)
{
  std::ifstream input(path);
  std::string line;
  while (std::getline(input, line))
  {
    std::istringstream row(line);
    std::string token;
    if (!(row >> token) || token.front() == '#')
      continue;
    if (token == "v")
    {
      cv::Vec3d v;
      if (!(row >> v[0] >> v[1] >> v[2]) || !cv::checkRange(v))
        throw std::runtime_error("Invalid vertex in " + path);
      m_vertices.push_back(v);
    }
    else if (token == "f")
    {
      cv::Vec3i f;
      if (!(row >> f[0] >> f[1] >> f[2]))
        throw std::runtime_error("Invalid triangle in " + path);
      for (int& i : f.val)
        if (i < 1 || static_cast<size_t>(i) > m_vertices.size())
          throw std::runtime_error("Invalid index in " + path);
      m_triangles.push_back(f - cv::Vec3i::all(1));
    }
    else
      throw std::runtime_error("Unsupported OBJ record in " + path);
    if (row >> token)
      throw std::runtime_error("Unexpected OBJ field in " + path);
  }
  if (input.bad() || m_triangles.empty())
    throw std::runtime_error("Cannot load mesh " + path);
}

void DepthMesh::Rasterize(cv::Mat& nearest,
                          const cv::Affine3d& fromT0,
                          const Lens& lens,
                          std::span<const cv::Affine3d> poses) const
{
  RasterBands<4> bands(nearest.size(), m_triangles.size() * poses.size());
  std::vector<cv::Vec3f> projected(m_vertices.size());
  for (const auto& pose : poses)
  {
    const auto camera = fromT0 * pose;
    for (size_t i = 0; i < m_vertices.size(); ++i)
    {
      const auto p = camera * m_vertices[i];
      if (p[2] < NEAR_PLANE)
      {
        projected[i] = {};
        continue;
      }
      const auto uv = lens.Project(p);
      projected[i] = cv::Vec3f(uv.x, uv.y, 1. / p[2]);
    }
    for (const auto& f : m_triangles)
    {
      const cv::Vec3f triangle[]{projected[f[0]], projected[f[1]], projected[f[2]]};
      if (triangle[0][2] && triangle[1][2] && triangle[2][2])
      {
        bands.Add(triangle, 3);
        continue;
      }
      // A desk can straddle the eye. Clip crossing triangles before
      // division, or one vertex behind the camera opens a large hole.
      if (!triangle[0][2] && !triangle[1][2] && !triangle[2][2])
        continue;
      cv::Vec3f optical[3], face[4];
      for (int i = 0; i < 3; ++i)
        optical[i] = camera * m_vertices[f[i]];
      const int count = ClipNear(optical, face);
      if (count < 3)
        continue;
      for (int i = 0; i < count; ++i)
      {
        const auto uv = lens.Project({face[i][0], face[i][1], 1.});
        face[i][0] = uv.x;
        face[i][1] = uv.y;
      }
      bands.Add(face, count);
    }
  }
  bands.Draw(nearest, nullptr, [](cv::Range) {}, false);
}

cv::Mat DepthMesh::Draw(cv::Mat& image,
                        const cv::Affine3d& fromT0,
                        const Lens& lens,
                        std::span<const cv::Affine3d> poses,
                        const cv::Mat& depthMm,
                        double opacity,
                        HudDepth* capture) const
{
  const auto& colors = Palette();
  const bool registered = depthMm.type() == CV_16U && depthMm.size() == image.size();
  cv::Mat nearest = cv::Mat::zeros(image.size(), CV_32F);
  Rasterize(nearest, fromT0, lens, poses);

  // Compare the original Kinect pixel once against the closest surface
  // across all instances. Black is a missing return, even with metric data.
  auto shade = [&](const cv::Range& rows)
  {
    for (int y = rows.start; y < rows.end; ++y)
    {
      const auto* inverse = nearest.ptr<float>(y);
      const auto* measured = registered ? depthMm.ptr<uint16_t>(y) : nullptr;
      auto* row = image.ptr<cv::Vec3b>(y);
      for (int x = 0; x < image.cols; ++x)
      {
        if (inverse[x] <= 0)
          continue;
        // Quantize optical Z to whole mm before the Kinect bin
        const int mm = cvRound(1000. / inverse[x]);
        if (measured && measured[x] && measured[x] + FOREGROUND_MARGIN_MM < mm &&
            row[x] != cv::Vec3b())
          continue;
        if (capture)
          capture->mm.at<uint16_t>(y, x) = cv::saturate_cast<uint16_t>(mm);
        const auto bin = cv::saturate_cast<uint8_t>(mm * (255. / MAX_DEPTH_MM));
        if (opacity == 1.)
          row[x] = colors[bin];
        else
          row[x] = cv::Vec3d(row[x]) * (1. - opacity) + cv::Vec3d(colors[bin]) * opacity;
      }
    }
  };
  cv::parallel_for_(cv::Range(0, image.rows), shade);
  return nearest;
}
} // namespace OASIS::TRAIN
