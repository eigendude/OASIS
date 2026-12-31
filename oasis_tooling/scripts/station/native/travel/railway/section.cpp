// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#include "railway.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

#include <opencv2/imgproc.hpp>

namespace
{
using namespace cv;
using namespace railway;
// Only the two right-hand sleeper ends need the extra 12 x 128 strip.
// Assemble the 27 x 23 search in local memory. Never observe unstaged Y.
struct Region
{
  Pixel pixels[41 * 47];
  Mat get(const Pixel* y, const Pixel* tail, int x, int v, bool tip)
  {
    int w = tip ? 27 : 41, h = tip ? 23 : 47;
    x -= w / 2;
    v -= h / 2;
    if (x < 0 || x + w > 640 || v < 320 || v + h > 460 || (v + h > 448 && (x < 512 || !tail)))
      return {};
    for (int j = 0; j < h; ++j)
    {
      int row = j + v;
      auto* src = row < 448 ? y + 640 * row + x : tail + 128 * (row - 448) + (x - 512);
      std::memcpy(pixels + j * w, src, w);
    }
    return Mat(h, w, CV_8U, pixels);
  }
};
Point2d peak(const Mat& a, const Mat& b, int n, double& score)
{
  float values[17 * 17];
  Mat map(2 * n + 1, 2 * n + 1, CV_32F, values);
  matchTemplate(b, a(Rect(n, n, a.cols - 2 * n, a.rows - 2 * n)), map, TM_CCOEFF_NORMED);
  Point p;
  minMaxLoc(map, nullptr, &score, nullptr, &p);
  if (p.x == 0 || p.y == 0 || p.x == 2 * n || p.y == 2 * n)
    return {NAN, NAN};
  auto sub = [](double l, double m, double r)
  { return 2 * m > l + r ? .5 * (r - l) / (2 * m - l - r) : NAN; };
  auto z = [&](int i, int j) { return map.at<float>(p.y + i, p.x + j); };
  return {p.x - n + sub(z(0, -1), z(0, 0), z(0, 1)), p.y - n + sub(z(-1, 0), z(0, 0), z(1, 0))};
}
} // namespace

// Separate experiment only. Borrow packed luma before release, then provide
// a private strip to the optional consumer. A missing strip hides its sites.
extern "C" bool rail_tail(const Pixel* y, Pixel* tail)
{
  if (!y || !tail)
    return false;
  for (int j = 0; j < 12; ++j)
    std::memcpy(tail + 128 * j, y + (448 + j) * 640 + 512, 128);
  return true;
}
// The first four points are centres, the last four are tips. Each row is
// signed du, dv, symmetric closure, forward and reverse scores.
extern "C" bool rail_section(const Pixel* a,
                             const Pixel* at,
                             const Pixel* b,
                             const Pixel* bt,
                             const int* uv,
                             const Pixel* keep,
                             double* out)
{
  if (!a || !b || !uv || !keep || !out)
    return false;
  std::fill(out, out + 40, NAN);
  try
  {
    Region r, s;
    for (int i = 0; i < 8; ++i)
    {
      if (!keep[i])
        continue;
      int u = uv[2 * i], v = uv[2 * i + 1];
      if (u < 0 || v < 0 || u >= 640 || v >= 480)
        continue;
      auto first = r.get(a, at, u, v, i >= 4), last = s.get(b, bt, u, v, i >= 4);
      if (first.empty() || last.empty())
        continue;
      auto* z = out + 5 * i;
      auto f = peak(first, last, i < 4 ? 8 : 4, z[3]);
      auto back = peak(last, first, i < 4 ? 8 : 4, z[4]);
      z[0] = f.x;
      z[1] = f.y;
      z[2] = norm(f + back);
    }
    return true;
  }
  catch (...)
  {
    return false;
  }
}
