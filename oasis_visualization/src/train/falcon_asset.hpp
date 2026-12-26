/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "glb_asset.hpp"

#include <optional>
#include <string_view>

namespace OASIS::TRAIN
{
// Measure only the bare ship, before clustering or exterior selection
class FalconAsset : public GlbAsset
{
public:
  explicit FalconAsset(const aiScene& scene)
  {
    std::optional<cv::Vec3f> marker, top, base, pivot;
    Load(scene, nullptr,
         [&](const aiNode& node, const aiMatrix4x4& transform)
         {
           const std::string_view name(node.mName.C_Str());
           bool excluded = false;
           aiString part;
           uint64_t reference = 0;
           if (const auto* meta = node.mMetaData)
           {
             meta->Get("excludeFromHull", excluded);
             meta->Get("ldraw", part);
             int32_t number = 0;
             if (!meta->Get("reference", reference) && meta->Get("reference", number))
               reference = number;
           }
           std::string lower(name);
           std::transform(lower.begin(), lower.end(), lower.begin(),
                          [](unsigned char c) { return std::tolower(c); });
           if (excluded || lower.find("camera") != lower.npos || lower.find("mast") != lower.npos ||
               lower.find("fov") != lower.npos || lower.find("view polygon") != lower.npos ||
               lower.find("frustum") != lower.npos || lower.find("field of view") != lower.npos)
             return false;

           const cv::Vec3f p(transform.a4, transform.b4, transform.c4);
           if (name == "FalconTopTurret")
             marker = p;
           else if ((reference == 849 && part == aiString("3679.dat")) ||
                    name.starts_with("0849  3679 "))
             top = p;
           else if ((reference == 850 && part == aiString("3680.dat")) ||
                    name.starts_with("0850  3680 "))
             base = p;
           else if (name.starts_with("Pivot") && name.find("07.02 Upper quad laser") != name.npos)
             pivot = p;
           return true;
         });

    // The exported upper pivot is the high-precision assembly axis.
    // Check both turntable elements against it when present.
    const auto& datum = marker ? marker : pivot ? pivot : top ? top : base;
    if (!datum || !cv::checkRange(*datum))
      throw std::runtime_error("Missing Falcon top turret");
    // The stock turntable halves and upper pivot agree within one micron.
    for (const auto& part : {top, base, pivot})
      if (part && std::hypot((*part)[0] - (*datum)[0], (*part)[2] - (*datum)[2]) > 1e-6)
        throw std::runtime_error("Inconsistent Falcon turntable axis");
    anchor = {(*datum)[0], high[1], (*datum)[2]};
  }

  cv::Vec3f anchor; // Optical centre in bare hull metres, +Y up and +Z bow
};
} // namespace OASIS::TRAIN
