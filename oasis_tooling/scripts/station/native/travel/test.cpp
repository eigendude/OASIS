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
  require(!t.update(view(2, 4, 4)));
  require(!t.update({}));
  require(!t.update(a));
  auto sub = t.update(view(1, 2, 3));
  require(sub && std::abs(sub->dx_px - 2) < .1);
  for (int n = 0; n < 13; ++n)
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
      case 11:
        bad.e.header_ns += 110000000;
        break;
      case 12:
        bad.e.frame_us = 33333;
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

  auto periodic = *a;
  for (int y = 0; y < periodic.rows; ++y)
    for (int x = 0; x < periodic.cols; ++x)
      periodic.luma[y * periodic.cols + x] = ((x / 4 + y / 4) % 2) * 255;
  Tracker rival;
  require(!rival.update(periodic));
  periodic.e = b->e;
  require(!rival.update(periodic));
  Tracker gap;
  auto anchor = *a;
  anchor.e.frame_us = 33333;
  require(!gap.update(anchor));
  auto skipped = *b;
  skipped.e.frame_us = 33333;
  skipped.e.sensor_ns += 33333000;
  skipped.e.header_ns += 33333000;
  require(!gap.update(skipped));
  Tracker background;
  require(!background.update(a));
  require(!background.update(view(1, 0, 3)));
  Tracker reverse;
  require(!reverse.update(b));
  auto negative = reverse.update(view(2, 0, 0));
  require(negative && negative->displacement_m > 0 &&
          negative->features.size() == negative->reverse.size());
  Channel channel;
  std::optional<Motion> result;
  Image buffer{};
  auto submit = [&](int i, int64_t lock)
  {
    const auto s = *view(i, 0, 0);
    buffer.e = s.e;
    for (int y = 0; y < s.rows; ++y)
      std::memcpy(buffer.pixels.data() + (s.y + y) * width + s.x, s.luma.data() + y * s.cols,
                  s.cols);
    const bool ok = channel.offer(buffer, s.panel, lock);
    buffer.pixels.fill(0);
    return ok;
  };
  require(!channel.poll(result) && !result);
  require(submit(0, 1));
  require(!submit(0, 0)); // withdrawal during a consumer stall
  require(channel.poll(result) && !result);
  require(submit(1, 1) && channel.poll(result) && !result);
  require(submit(2, 1) && channel.poll(result) && result && result->from.sequence == 2);
  require(!channel.poll(result) && !result);
  require(submit(3, 0) && channel.poll(result) && !result);
  require(submit(4, 1) && channel.poll(result) && !result);
  require(submit(5, 1) && channel.poll(result) && result);
}
