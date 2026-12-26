/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "camera_model.hpp"

#include "glb_asset.hpp"
#include "raster.hpp"

#include <stdexcept>

#include <assimp/Importer.hpp>
#include <assimp/postprocess.h>

namespace OASIS::TRAIN
{
FalconModel::FalconModel(const std::string& path)
{
  cv::FileStorage file(path, cv::FileStorage::READ);
  if (!file.isOpened() || file["format"].string() != "oasis.falcon/1" ||
      file["levels"].size() != m_levels.size())
    throw std::runtime_error("Invalid Falcon asset " + path);
  file["anchor"] >> m_anchor;
  file["low"] >> m_low;
  file["high"] >> m_high;
  if (!cv::checkRange(m_anchor) || !cv::checkRange(m_low) || !cv::checkRange(m_high) ||
      m_anchor[1] != m_high[1])
    throw std::runtime_error("Invalid Falcon mount " + path);

  // Port and up become optical left and up. This half turn preserves
  // handedness and leaves the bow aligned with optical forward.
  const cv::Matx33d rotation(-1, 0, 0, 0, -1, 0, 0, 0, 1);
  m_toOptical = cv::Affine3d(rotation, -(rotation * m_anchor));

  int index = 0;
  for (const auto& node : file["levels"])
  {
    auto& level = m_levels[index++];
    level.pitch = static_cast<float>(node["pitch"]);
    cv::Mat points, faces;
    node["vertices"] >> points;
    node["faces"] >> faces;
    if (!(level.pitch > 0) || points.empty() || points.type() != CV_32FC3 || points.cols != 1 ||
        !cv::checkRange(points) || faces.empty() || faces.type() != CV_32SC4 || faces.cols != 1)
      throw std::runtime_error("Invalid Falcon level " + path);
    points.copyTo(level.points);
    level.faces.reserve(faces.rows);
    for (const auto& f : cv::Mat_<cv::Vec4i>(faces))
      level.Add({f[0], f[1], f[2]}, Color(f[3]));
  }
}

void CameraModel::Level::Add(cv::Vec3i f, cv::Vec3f color)
{
  const auto& a = points.at(f[0]);
  const auto normal = cv::normalize((points.at(f[1]) - a).cross(points.at(f[2]) - a));
  faces.push_back({f, normal, color});
}

StationModel::StationModel(const std::string& path)
{
  Assimp::Importer reader;
  const auto* scene =
      reader.ReadFile(path, aiProcess_Triangulate | aiProcess_ValidateDataStructure);
  if (!scene || !scene->mRootNode)
    throw std::runtime_error(reader.GetErrorString());
  GlbAsset asset(*scene);
  if (!asset.optical)
    throw std::runtime_error("Missing StationOptical marker");
  const auto& m = *asset.optical;
  const cv::Matx33d rotation(m.a1, m.a2, m.a3, m.b1, m.b2, m.b3, m.c1, m.c2, m.c3);
  m_anchor = {m.a4, m.b4, m.c4};
  if (!cv::checkRange(m_anchor) || !cv::checkRange(rotation) ||
      cv::norm(rotation.t() * rotation - cv::Matx33d::eye()) > 1e-6 ||
      cv::determinant(rotation) < 0)
    throw std::runtime_error("Non-rigid StationOptical marker");
  m_toOptical = cv::Affine3d(rotation, m_anchor).inv();
  Load(std::move(asset));
}

void CameraModel::Load(GlbAsset&& asset)
{
  m_low = asset.low;
  m_high = asset.high;
  auto& level = m_levels.front();
  level.points = std::move(asset.points);
  level.faces.reserve(asset.faces.size());
  for (const auto& f : asset.faces)
    level.Add({f[0], f[1], f[2]}, Color(f[3]));
}

DeskModel::DeskModel(const std::string& path)
{
  Assimp::Importer reader;
  const auto* scene =
      reader.ReadFile(path, aiProcess_Triangulate | aiProcess_ValidateDataStructure);
  if (!scene || !scene->mRootNode)
    throw std::runtime_error(reader.GetErrorString());
  const auto* rig = scene->mRootNode->FindNode("DeskRig");
  if (!rig)
    throw std::runtime_error("Missing DeskRig");
  const auto* keys = rig->FindNode("DeskBase");
  const auto* hinge = rig->FindNode("DeskHinge");
  const auto* lid = rig->FindNode("DeskPanel");
  const auto* marker = rig->FindNode("DeskOptical");
  if (!keys || !hinge || !lid || !marker || keys->mParent != rig || hinge->mParent != rig ||
      lid->mParent != hinge || marker->mParent != hinge)
    throw std::runtime_error("Missing Desk hinge or optical marker");
  const auto& m = marker->mTransformation;
  anchor = {m.a4, m.b4, m.c4};
  const cv::Matx33d axes(m.a1, m.a2, m.a3, m.b1, m.b2, m.b3, m.c1, m.c2, m.c3);
  if (!cv::checkRange(anchor) || axes != cv::Matx33d(-1, 0, 0, 0, -1, 0, 0, 0, 1))
    throw std::runtime_error("Unexpected Desk optical frame");
  // Start below the hinge to replace its illustrative 106 degree rotation
  base.Load(GlbAsset(*scene, keys));
  panel.Load(GlbAsset(*scene, lid));
}

cv::Rect CameraModel::Bounds(cv::Size size, const cv::Affine3d& camera, const Lens& lens) const
{
  std::array<cv::Vec3f, 8> box;
  for (int i = 0; i < 8; ++i)
  {
    cv::Vec3d p;
    for (int j = 0; j < 3; ++j)
      p[j] = (i & (1 << j)) ? m_high[j] : m_low[j];
    box[i] = lens.k * (camera * p);
  }
  return ProjectedBounds(size, box);
}

void CameraModel::Draw(cv::Size size,
                       const cv::Affine3d& camera,
                       const Lens& lens,
                       std::span<uint64_t> pixels) const
{
  const auto bounds = Bounds(size, camera, lens);
  if (bounds.empty())
    return;
  // Switch to fine detail once the room mesh's cells span
  // two output pixels. Supersample at quarter-pixel offsets like bridges.
  const auto& level = m_levels[!m_levels.back().faces.empty() &&
                               m_levels.front().pitch * lens.k(0, 0) > 2 * camera.translation()[2]];
  const cv::Matx33d tile(2, 0, .5 - 2 * bounds.x, 0, 2, .5 - 2 * bounds.y, 0, 0, 1);
  const auto intrinsics = tile * lens.k;
  const cv::Matx33f rays = intrinsics * camera.rotation();
  const cv::Vec3f offset = intrinsics * camera.translation();
  std::vector<cv::Vec3f> points(level.points.size());
  // Mark the four tile half-spaces and near plane before division.
  // A triangle sharing any outside bit cannot contribute a sample.
  constexpr uint8_t nearBit = 1 << 4;
  std::vector<uint8_t> outside(points.size());
  for (size_t i = 0; i < points.size(); ++i)
  {
    const auto p = rays * level.points[i] + offset;
    const bool near = p[2] < NEAR_PLANE;
    outside[i] = (p[0] < 0) | ((p[1] < 0) << 1) | ((p[0] >= 2 * bounds.width * p[2]) << 2) |
                 ((p[1] >= 2 * bounds.height * p[2]) << 3) | (near ? nearBit : 0);
    points[i] = near ? p : ProjectPixel(p);
  }
  cv::Mat inverse = cv::Mat::zeros(bounds.size() * 2, CV_32F), layer(inverse.size(), CV_8UC3);
  // Broad key from the viewer's upper left with ambient fill on the
  // underside. The kit's double-sided plastic also covers thin panels.
  const cv::Vec3f light = camera.rotation().t() * cv::Vec3d(-.42, -.70, -.57);
  for (const auto& face : level.faces)
  {
    const auto& f = face.index;
    const auto i = outside[f[0]], j = outside[f[1]], k = outside[f[2]];
    if (i & j & k)
      continue;
    cv::Vec3f q[4];
    int count = 3;
    if ((i | j | k) & nearBit)
    {
      const cv::Vec3f triangle[]{rays * level.points[f[0]] + offset,
                                 rays * level.points[f[1]] + offset,
                                 rays * level.points[f[2]] + offset};
      count = ClipNear(triangle, q);
      if (count < 3)
        continue;
    }
    else
    {
      for (int v = 0; v < 3; ++v)
        q[v] = points[f[v]];
      // Many studs are smaller than a sample at the far end of the room
      if (cvCeil(std::min({q[0][1], q[1][1], q[2][1]})) ==
              cvCeil(std::max({q[0][1], q[1][1], q[2][1]})) ||
          cvCeil(std::min({q[0][0], q[1][0], q[2][0]})) ==
              cvCeil(std::max({q[0][0], q[1][0], q[2][0]})))
        continue;
    }
    const auto a = q[1] - q[0], b = q[2] - q[0];
    const float sign = a[0] * b[1] < a[1] * b[0] ? 1.f : -1.f;
    // Ambient at 63% of base color plus up to 50% direct light
    const float shade = .63f + .50f * std::max(0.f, sign * face.normal.dot(light));
    RasterFace(inverse, q, count, &layer, face.color * shade);
  }

  auto resolve = [&](const cv::Range& rows)
  {
    for (int y = rows.start; y < rows.end; ++y)
      for (int x = 0; x < bounds.width; ++x)
      {
        auto& dst = pixels[(y + bounds.y) * size.width + x + bounds.x];
        const float behind = Depth(dst);
        float nearest = behind;
        cv::Vec3f sum{};
        int count = 0;
        for (int dy : {0, 1})
          for (int dx : {0, 1})
          {
            const float z = inverse.at<float>(2 * y + dy, 2 * x + dx);
            if (z > behind)
            {
              nearest = std::max(nearest, z);
              sum += cv::Vec3f(layer.at<cv::Vec3b>(2 * y + dy, 2 * x + dx));
              ++count;
            }
          }
        if (count)
        {
          // Only a visible hull sample replaces an underlying surface ID
          const cv::Vec3b color = (sum + cv::Vec3f(Color(dst)) * (4 - count)) * .25f;
          dst = (uint64_t{std::bit_cast<uint32_t>(nearest)} << 32) | Pack(color);
        }
      }
  };
  // Use at least 64 k output pixels per parallel stripe
  cv::parallel_for_(cv::Range(0, bounds.height), resolve, std::max(1, bounds.area() / 65536));
}

} // namespace OASIS::TRAIN
