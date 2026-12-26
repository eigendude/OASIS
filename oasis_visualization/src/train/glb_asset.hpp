/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

// Flatten each glTF node in its assembled frame, retaining linear materials
// until conversion to display colour. Skip nonphysical helper subtrees.
#include <algorithm>
#include <cctype>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include <assimp/scene.h>
#include <opencv2/core.hpp>

namespace OASIS::TRAIN
{
class GlbAsset
{
public:
  explicit GlbAsset(const aiScene& scene, const aiNode* root = nullptr)
  {
    Load(scene, root, [](const aiNode&, const aiMatrix4x4&) { return true; });
  }

  // Preserve the optical transform when flattening a rigid module
  GlbAsset(const aiScene& scene, std::string_view marker, aiMatrix4x4& optical)
  {
    bool found = false;
    Load(scene, nullptr,
         [&](const aiNode& node, const aiMatrix4x4& transform)
         {
           if (marker == node.mName.C_Str())
           {
             if (found)
               throw std::runtime_error("Duplicate optical marker");
             optical = transform;
             found = true;
           }
           return true;
         });
    if (!found)
      throw std::runtime_error("Missing " + std::string(marker));
  }

  // Physical extrema before reduction in GLB metres
  cv::Vec3f low = cv::Vec3f::all(std::numeric_limits<float>::max());
  cv::Vec3f high = -low;
  std::vector<cv::Vec3f> points; // Assembly positions in GLB metres
  std::vector<cv::Vec4i> faces; // Three point indices and sRGB 0xRRGGBB

protected:
  GlbAsset() = default;

  // Inspect a composed transform before accepting the node and its subtree
  template<typename Accept>
  void Load(const aiScene& scene, const aiNode* root, Accept accept)
  {
    Visit(scene, root ? *root : *scene.mRootNode, {}, accept);
    if (faces.empty())
      throw std::runtime_error("No physical triangles");
  }

private:
  static int Color(const aiMaterial& material, const aiColor4D& tint = aiColor4D(1, 1, 1, 1))
  {
    aiColor4D base(1, 1, 1, 1);
    material.Get(AI_MATKEY_BASE_COLOR, base);
    base = base * tint;
    // IEC sRGB transfer from glTF linear base color. Like the boxcar,
    // render even transparent plastic as a solid depth-writing surface.
    auto channel = [](float c)
    {
      const double linear = std::clamp(c, 0.f, 1.f);
      return cvRound(
          255 * (linear <= .0031308 ? 12.92 * linear : 1.055 * std::pow(linear, 1. / 2.4) - .055));
    };
    return (channel(base.r) << 16) | (channel(base.g) << 8) | channel(base.b);
  }

  static bool Helper(const aiString& label)
  {
    std::string name(label.C_Str());
    std::transform(name.begin(), name.end(), name.begin(),
                   [](unsigned char c) { return std::tolower(c); });
    return name.starts_with("debug") || name.starts_with("helper") || name.starts_with("studio") ||
           name.starts_with("nonphysical");
  }

  template<typename Accept>
  void Visit(const aiScene& scene, const aiNode& node, const aiMatrix4x4& parent, Accept& accept)
  {
    // Transform-only pivots, cameras and lights do not contribute points,
    // but their physical children still can. Ignore helper subtrees.
    if (Helper(node.mName))
      return;
    const auto world = parent * node.mTransformation;
    if (!accept(node, world))
      return;

    for (unsigned i = 0; i < node.mNumMeshes; ++i)
    {
      const auto& mesh = *scene.mMeshes[node.mMeshes[i]];
      if (Helper(mesh.mName))
        continue;
      const int color = Color(*scene.mMaterials[mesh.mMaterialIndex]);
      std::vector<int> indices(mesh.mNumVertices, -1);
      for (unsigned j = 0; j < mesh.mNumFaces; ++j)
      {
        const auto& triangle = mesh.mFaces[j];
        if (triangle.mNumIndices != 3)
          continue;
        cv::Vec4i face(0, 0, 0, color);
        for (int k = 0; k < 3; ++k)
        {
          const auto v = triangle.mIndices[k];
          auto& index = indices.at(v);
          if (index < 0)
          {
            const auto p = world * mesh.mVertices[v];
            const cv::Vec3f point(p.x, p.y, p.z);
            if (!cv::checkRange(point))
              throw std::runtime_error("Invalid model position");
            index = static_cast<int>(points.size());
            points.push_back(point);
            for (int axis = 0; axis < 3; ++axis)
            {
              low[axis] = std::min(low[axis], point[axis]);
              high[axis] = std::max(high[axis], point[axis]);
            }
          }
          face[k] = index;
        }
        if (mesh.HasVertexColors(0))
        {
          // This renderer shades flat triangles. Sample COLOR_0 at the
          // barycentre in linear light before the sRGB transfer.
          const auto* c = mesh.mColors[0];
          const auto* v = triangle.mIndices;
          face[3] = Color(*scene.mMaterials[mesh.mMaterialIndex],
                          (c[v[0]] + c[v[1]] + c[v[2]]) * (1.f / 3.f));
        }
        faces.push_back(face);
      }
    }
    for (unsigned i = 0; i < node.mNumChildren; ++i)
      Visit(scene, *node.mChildren[i], world, accept);
  }
};
} // namespace OASIS::TRAIN
