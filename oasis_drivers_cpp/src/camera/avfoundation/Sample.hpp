/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "camera/avfoundation/Capture.hpp"

#include <CoreMedia/CoreMedia.h>

namespace OASIS::Camera
{
// Internal Apple boundary. The returned frame retains the supplied sample
std::shared_ptr<const Frame> RetainFrame(CMSampleBufferRef sample,
                                         int64_t stamp,
                                         int width,
                                         int height,
                                         OSType format,
                                         FrameClock clock = {});
} // namespace OASIS::Camera
