/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "glb_asset.hpp"

namespace OASIS::TRAIN
{
// The Falcon kit's origin is directly under the upper turret. Prefer its
// actual pivot in XZ when available and use the global maximum only in Y.
class FalconAsset : public GlbAsset
{
public:
  explicit FalconAsset(const aiScene& scene) : GlbAsset(scene), anchor(pivot[0], high[1], pivot[2])
  {
  }
  cv::Vec3f anchor; // Camera centre in GLB metres
};
} // namespace OASIS::TRAIN
