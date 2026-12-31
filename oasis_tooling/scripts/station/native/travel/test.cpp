// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#include "travel.hpp"

#include <cmath>
#include <iostream>
#include <random>
#include <stdexcept>

using namespace station;
using namespace station::travel;
namespace
{
#include "calibration.inc"
void require(bool ok)
{
  if (!ok)
    throw std::runtime_error("Station travel check failed");
}

std::optional<Sample> view(int i, int shift, int anchor, int64_t lock = 1)
{
  Image image{};
  auto& e = image.e;
  e.version = e.generation = 1;
  e.sequence = e.ordinal = i + 1;
  e.sensor_ns = 1000000000LL + 40000000LL * i;
  e.header_ns = e.sensor_ns + 100;
  e.exposure_us = 3000;
  e.cols = e.crop_w = width;
  e.rows = e.crop_h = height;
  e.format = int(Format::Bt601Full);
  Observation p{};
  p.reason = Reason::Observed;
  p.stripes = 1;
  p.contrast = 70;
  std::memcpy(p.registration, registration, sizeof registration);
  p.u = 320 + anchor;
  p.v = 300 + panel_shift_px;
  p.side_m = (track_y_mm + 12) * .001;
  p.s_m = .2 - anchor * .00052;
  std::mt19937 noise(13);
  for (int y = 248; y < 340; ++y)
    for (int x = 245; x < 340; ++x)
      image.pixels[(y + panel_shift_px) * width + x + shift] = noise() % 256;
  // Unrelated chroma must have no effect.
  std::fill(image.pixels.begin() + area, image.pixels.end(), i % 2 ? 232 : 13);
  return crop(image, p, lock);
}
} // namespace
int main()
{
  Tracker t;
  auto a = view(0, 0, 0), b = view(1, 3, 3);
  require(a && b && !t.update(a));
  auto m = t.update(b);
  require(m && m->from.sequence == 1 && m->to.sequence == 2 && m->features.size() >= 4);
  require(std::abs(m->dx_px - 3) < .01 && m->displacement_m < 0 && m->dt_s == .04);
  require(std::abs(m->velocity_mps * m->dt_s - m->displacement_m) < 1e-10);
  auto q = m->scale_matrix;
  require(q[0] > 0 && q[1] == q[2] && std::abs(q[0] * q[3] - q[1] * q[2]) < 1e-18);
  std::cout << "3 px " << m->displacement_m << " m " << m->velocity_mps << " m/s\n";
  require(!t.update(b));
  require(!t.update({}));
  require(!t.update(a));
  auto sub = t.update(view(1, 2, 3));
  require(sub && std::abs(sub->dx_px - 2) < .1);
  for (int n = 0; n < 11; ++n)
  {
    Tracker cut;
    require(!cut.update(a));
    auto bad = *b;
    switch (n)
    {
      case 0:
        ++bad.e.sequence;
        break;
      case 1:
        ++bad.e.generation;
        break;
      case 2:
        bad.e.header_ns = a->e.header_ns;
        break;
      case 3:
        bad.e.sensor_ns = a->e.sensor_ns;
        break;
      case 4:
        ++bad.e.crop_y;
        break;
      case 5:
        bad.panel.reason = Reason::Grid;
        break;
      case 6:
        ++bad.lock;
        break;
      case 7:
        bad.panel.registration[0] = '?';
        break;
      case 8:
        bad.luma.fill(42);
        break;
      case 9:
        ++bad.e.dropped;
        break;
      case 10:
        bad.e.sensor_ns += 110000000;
        break;
    }
    require(!cut.update(bad));
  }
  require(!view(1, 0, 0, 0));
  require(!t.update(view(4, 0, 0)));
  auto still = t.update(view(5, 0, 0));
  require(still && std::abs(still->displacement_m) < 1e-6);
}
