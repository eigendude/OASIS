// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <cstdint>

namespace station
{
enum class Reason : int32_t
{
  Missing,
  Grid,
  Ambiguous,
  Observed,
  Unsupported,
  Format
};
enum class Format : int32_t
{
  Bgr,
  Bt601Limited,
  Bt601Full,
  Bt709Limited,
  Bt709Full
};
struct Observation
{
  double u, v, side_m, s_m, median_px, worst_px, contrast, placement_m;
  Reason reason;
  int32_t candidates, stripes, grille;
  char registration[72];
};
constexpr int width = 640, height = 480, area = width * height;
constexpr int bytes = area * 3 / 2;
extern "C" bool station_detect(const uint8_t* data,
                               int length,
                               Format format,
                               Observation* out) noexcept;
} // namespace station
