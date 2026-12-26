/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "tilt.hpp"

namespace OASIS::LOCALIZATION::detail
{
// Stationary pixel factors already passed current-exposure consensus
std::optional<Estimate> FitMeans(const std::vector<Print>& prints,
                                 const cv::Matx33d& k,
                                 double tolerance);

double Peak(const Print& p, const cv::Matx33d& k, const Estimate& e);
Vector Difference(const Estimate& a, const Estimate& b);
} // namespace OASIS::LOCALIZATION::detail
