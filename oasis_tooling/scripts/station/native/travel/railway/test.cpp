// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#include "railway.hpp"

#include <array>
#include <cmath>
#include <cstdlib>
using namespace railway;
void require(bool x)
{
  if (!x)
    std::abort();
}
int main()
{
  double a[rows * parameters]{}, z[rows]{}, coeff[parameters], residual[rows], report[4];
  Pixel roles[rows]{};
  auto fit = [&](unsigned bits) { return rail_fit(a, z, roles, bits, coeff, residual, report); };
  require(!fit(7));
  for (int i = 0; i < 8; ++i)
  {
    roles[i] = i < 6 ? 1 : 2;
    a[i * parameters] = 1;
    a[i * parameters + 1] = i;
    z[i] = .15 - 2 * i;
  }
  require(fit(3) == 2 && std::abs(coeff[0] - .15) < 1e-12 && std::abs(coeff[1] + 2) < 1e-12);
  z[7] += 5;
  require(fit(3) == 2 && std::abs(report[3] - 5) < 1e-10 && std::abs(coeff[1] + 2) < 1e-12);
  require(!fit(7) && std::isnan(coeff[0]));
  z[7] = NAN;
  require(!fit(3));
  double p[sites * 2]{}, out[sites * 18];
  Pixel keep[sites]{1};
  std::array<Pixel, 640 * 480> pixels{};
  require(!rail_open(pixels.data(), p));
  for (int i = 0; i < sites; ++i)
  {
    p[i * 2] = 40 + i * 48;
    p[i * 2 + 1] = 401;
  }
  for (unsigned i = 0; i < pixels.size(); ++i)
    pixels[i] = Pixel(((i * 1664525u + 1013904223u) >> 17) ^ i);
  auto* r = rail_open(pixels.data(), p);
  require(r);
  auto frame = [&](bool next) { require(rail_measure(r, pixels.data(), keep, next, out)); };
  frame(true);
  require(std::isnan(out[12]) && std::isnan(out[18]));
  frame(true);
  require(std::abs(out[12]) < .01);
  rail_cut(r);
  frame(true);
  require(std::isnan(out[12]));
  frame(false);
  require(std::isnan(out[12]));
  keep[0] = 0;
  frame(true);
  keep[0] = 1;
  frame(true);
  require(std::isnan(out[12]));
  rail_close(r);
}
