/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "falcon_asset.hpp"
#include "raster.hpp"

#include <array>
#include <iostream>
#include <map>

#include <assimp/Importer.hpp>
#include <assimp/postprocess.h>

namespace OASIS::TRAIN
{
namespace
{
// Cluster vertices on a metre grid. Keep a real vertex nearest the cell
// center so large flat plates stay flat and adjacent bricks share seams.
void WriteLevel(cv::FileStorage& out, const FalconAsset& asset, float pitch)
{
  std::map<std::array<int, 3>, int> cells;
  std::vector<cv::Vec3f> points;
  std::vector<int> weld;
  for (const auto& p : asset.points)
  {
    std::array<int, 3> cell;
    cv::Vec3f center;
    for (int i = 0; i < 3; ++i)
    {
      cell[i] = cvRound(p[i] / pitch);
      center[i] = pitch * cell[i];
    }
    auto [it, added] = cells.try_emplace(cell, static_cast<int>(points.size()));
    if (added)
      points.push_back(p);
    auto& q = points[it->second];
    if ((p - center).dot(p - center) < (q - center).dot(q - center))
      q = p;
    weld.push_back(it->second);
  }
  std::vector<cv::Vec4i> faces;
  for (auto face : asset.faces)
  {
    for (int j = 0; j < 3; ++j)
      face[j] = weld[face[j]];
    if (face[0] != face[1] && face[0] != face[2] && face[1] != face[2])
      faces.push_back(face);
  }

  // Sample the exterior from the six faces, twelve edges and eight
  // corners of a cube. Record the winning triangle at each sample.
  // Use the same triangle rasterizer as the HUD with an orthographic
  // depth key (increasing toward the eye) instead of reciprocal Z.
  // Two samples per cluster along each axis, two pixels of padding
  // per side. Shift all depth values forward by the bounding diameter.
  const float step = pitch * .5f;
  const auto center = (asset.low + asset.high) * .5f;
  const float diameter = cv::norm(asset.high - asset.low);
  const int size = cvCeil(diameter / step) + 4;
  std::vector<bool> exposed(faces.size());
  std::vector<cv::Vec3f> projected(points.size());
  for (int x : {-1, 0, 1})
    for (int y : {-1, 0, 1})
      for (int z : {-1, 0, 1})
      {
        if (!x && !y && !z)
          continue;
        const auto normal = cv::normalize(cv::Vec3f(x, y, z));
        const auto right =
            cv::normalize(normal.cross(x || z ? cv::Vec3f(0, 1, 0) : cv::Vec3f(1, 0, 0)));
        const auto up = normal.cross(right);
        for (size_t i = 0; i < points.size(); ++i)
        {
          const auto p = points[i] - center;
          projected[i] = {size * .5f + p.dot(right) / step, size * .5f + p.dot(up) / step,
                          diameter + p.dot(normal)};
        }
        cv::Mat depth = cv::Mat::zeros(size, size, CV_32F);
        cv::Mat ids = cv::Mat::zeros(size, size, CV_8UC3);
        for (size_t i = 0; i < faces.size(); ++i)
        {
          const auto& f = faces[i];
          const cv::Vec3f triangle[]{projected[f[0]], projected[f[1]], projected[f[2]]};
          // Zero denotes empty space. Use all three channels for the ID.
          const unsigned id = i + 1;
          if (id > 0xffffff)
            throw std::runtime_error("Too many triangles for visibility map");
          const cv::Vec3b color(id & 255, (id >> 8) & 255, id >> 16);
          RasterFace(depth, triangle, 3, &ids, color);
        }
        for (const auto& p : cv::Mat_<cv::Vec3b>(ids))
        {
          const int id = p[0] | (p[1] << 8) | (p[2] << 16);
          if (id)
            exposed[id - 1] = true;
        }
      }

  std::vector<int> remap(points.size(), -1);
  std::vector<cv::Vec3f> vertices;
  std::vector<cv::Vec4i> exterior;
  for (size_t j = 0; j < faces.size(); ++j)
  {
    if (!exposed[j])
      continue;
    auto f = faces[j];
    for (int i = 0; i < 3; ++i)
    {
      auto& index = remap[f[i]];
      if (index < 0)
      {
        index = static_cast<int>(vertices.size());
        vertices.push_back(points[f[i]]);
      }
      f[i] = index;
    }
    exterior.push_back(f);
  }
  std::cout << pitch << " m: " << vertices.size() << " vertices, " << exterior.size()
            << " triangles\n";
  out << "{" << "pitch" << pitch << "vertices" << cv::Mat(vertices) << "faces" << cv::Mat(exterior)
      << "}";
}
} // namespace
} // namespace OASIS::TRAIN

int main(int argc, char** argv)
{
  using namespace OASIS::TRAIN;
  if (argc != 3)
  {
    std::cerr << "Usage: convert_falcon input.glb output.yml.gz\n";
    return 1;
  }
  Assimp::Importer reader;
  const auto* scene =
      reader.ReadFile(argv[1], aiProcess_Triangulate | aiProcess_ValidateDataStructure);
  if (!scene)
    throw std::runtime_error(reader.GetErrorString());
  const FalconAsset asset(*scene);
  std::cout << asset.faces.size() << " triangles, metres " << asset.low << " to " << asset.high
            << ", anchor " << asset.anchor << "\n";
  cv::FileStorage out(argv[2], cv::FileStorage::WRITE_BASE64);
  if (!out.isOpened())
    throw std::runtime_error("Cannot write Falcon mesh");
  out << "format" << "oasis.falcon/1" << "anchor" << asset.anchor << "low" << asset.low << "high"
      << asset.high << "levels" << "[";
  // Cluster at roughly half a stud diameter for distant silhouettes
  // and below the 0.8 mm wall detail in close views
  WriteLevel(out, asset, .0025f);
  WriteLevel(out, asset, .00075f);
  out << "]";
}
