// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#include "railway.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>

#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>

namespace railway
{
using namespace cv;
constexpr int top = 320, height = 128;
struct Reader
{
  std::array<Point2f, sites> points;
  std::array<bool, sites> previous{};
  Mat ref, texture[3], floating, blur, window, search, score, a, b, ac, bc;
  Ptr<SparsePyrLKOpticalFlow> lk = SparsePyrLKOpticalFlow::create(Size(25, 31), 0);
  Mat high(const Mat& y, int index)
  {
    y.convertTo(floating, CV_32F);
    GaussianBlur(floating, blur, Size(), 3., 3., BORDER_DEFAULT);
    subtract(floating, blur, blur);
    blur.convertTo(texture[index], CV_8U, 1., 128.);
    return texture[index];
  }
  static double offset(float low, float peak, float high)
  {
    const double p = peak, l = low, h = high;
    return 2 * p > l + h ? (h - l) / (2 * (2 * p - l - h)) : NAN;
  }
  Point2f match(const Mat& src, const Mat& dst, Point2f p, double& quality)
  {
    getRectSubPix(src, Size(25, 31), p, window);
    getRectSubPix(dst, Size(41, 47), p, search);
    matchTemplate(search, window, score, TM_CCOEFF_NORMED);
    Point q;
    minMaxLoc(score, nullptr, &quality, nullptr, &q);
    if (q.x == 0 || q.x == 16 || q.y == 0 || q.y == 16)
      return {NAN, NAN};
    auto at = [&](int i, int j) { return score.at<float>(q.y + i, q.x + j); };
    return {float(q.x - 8 + offset(at(0, -1), at(0, 0), at(0, 1))),
            float(q.y - 8 + offset(at(-1, 0), at(0, 0), at(1, 0)))};
  }
  void correlate(const Mat& frame, Point2f p, double* out)
  {
    auto f = match(ref, frame, p, out[3]);
    if (!std::isfinite(f.x + f.y))
      return;
    auto r = match(frame, ref, p + f, out[4]);
    out[0] = f.x;
    out[1] = f.y;
    out[2] = norm(f + r);
    out[5] = 1 - out[3];
  }
  void patch(const Mat& src, Point2f p, Mat& work, Mat& normalized)
  {
    getRectSubPix(src, Size(55, 55), p, work);
    double dc = mean(work(Rect(15, 12, 25, 31)))[0];
    work.convertTo(normalized, CV_8U, 1., 128. - dc);
  }
  void optical(const Mat& src, const Mat& dst, Point2f p, double* out)
  {
    patch(src, p, a, ac);
    patch(dst, p, b, bc);
    Point2f start{27, 27}, x = start, y = start;
    Pixel st = 0, rev = 0;
    float e = 0, err = 0;
    Mat point(1, 1, CV_32FC2, &start), to(1, 1, CV_32FC2, &x), back(1, 1, CV_32FC2, &y);
    Mat s(1, 1, CV_8U, &st), t(1, 1, CV_8U, &rev), f(1, 1, CV_32F, &e), g(1, 1, CV_32F, &err);
    lk->calc(ac, bc, point, to, s, f);
    if (st)
      lk->calc(bc, ac, to, back, t, g);
    out[3] = st;
    out[4] = rev;
    if (!st || !rev)
      return;
    out[0] = x.x - start.x;
    out[1] = x.y - start.y;
    out[2] = norm(y - start);
    out[5] = e;
  }
};
Mat band(const Pixel* y)
{
  return Mat(height, 640, CV_8UC1, const_cast<Pixel*>(y + top * 640));
}
} // namespace railway
using namespace railway;
Reader* rail_open(const Pixel* y, const double* uv)
{
  try
  {
    if (!y || !uv)
      return nullptr;
    auto r = std::make_unique<Reader>();
    for (int i = 0; i < sites; ++i)
    {
      auto x = uv[2 * i], v = uv[2 * i + 1] - top;
      if (!(x >= 30 && x < 610 && v >= 40 && v < height - 40))
        return nullptr;
      r->points[i] = {float(x), float(v)};
    }
    r->ref = band(y).clone();
    r->high(r->ref, 0);
    return r.release();
  }
  catch (...)
  {
    return nullptr;
  }
}
void rail_close(Reader* r)
{
  delete r;
}
void rail_cut(Reader* r)
{
  if (r)
    r->previous.fill(false);
}
bool rail_measure(Reader* r, const Pixel* y, const Pixel* keep, bool adjacent, double* out)
{
  if (!r || !y || !keep || !out)
  {
    rail_cut(r);
    return false;
  }
  try
  {
    auto current = band(y);
    r->high(current, 1);
    std::fill(out, out + 18 * sites, NAN);
    for (int j = 0; j < sites; ++j)
    {
      if (keep[j])
      {
        auto p = r->points[j];
        auto v = out + 18 * j;
        r->correlate(current, p, v);
        r->optical(r->texture[0], r->texture[1], p, v + 6);
        if (adjacent && r->previous[j])
          r->optical(r->texture[2], r->texture[1], p, v + 12);
      }
      r->previous[j] = keep[j];
    }
    std::swap(r->texture[1], r->texture[2]);
    return true;
  }
  catch (...)
  {
    rail_cut(r);
    return false;
  }
}
