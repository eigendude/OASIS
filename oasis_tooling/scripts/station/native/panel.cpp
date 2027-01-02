// Copyright (C) 2026-2027 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#include "panel.hpp"

#include "sycc.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

namespace station
{
namespace
{
#include "calibration.inc"
using namespace cv;
using namespace std;
constexpr int band = 240;
int nearest(double x)
{
  return int(nearbyint(x));
}

// The held registration specifies OpenCV's full-range YCrCb transform
void convertCalibrated(const uint8_t* data, Mat& dest)
{
  auto* in = const_cast<uint8_t*>(data);
  Mat planes[3] = {Mat(height, width, CV_8U, in), Mat(), Mat()};
  for (int i = 1; i <= 2; ++i)
  {
    Mat src(height / 2, width / 2, CV_8U, in + area + (2 - i) * area / 4);
    resize(src, planes[i], planes[0].size(), 0, 0, INTER_NEAREST);
  }
  Mat ycrcb;
  merge(planes, 3, ycrcb);
  cvtColor(ycrcb, dest, COLOR_YCrCb2BGR);
}

// Y for the fiducial. Only convert the colour-sensitive search strip
// and any projected grip samples outside that strip.
struct Frame
{
  const uint8_t* data;
  Format format;
  Mat gray{};
  mutable Mat strip{}, rg{};
  mutable array<bool, 130> ready{};
  Mat calibrated = Mat();
  Vec3b pixel(int y, int x) const
  {
    if (!calibrated.empty())
      return calibrated.at<Vec3b>(y, x);
    const int p = y * width + x;
    if (format == Format::Bgr)
      return Vec3b(data + 3 * p);
    int i = y / 2 * (width / 2) + x / 2;
    int u = int(data[area + i]) - 128, v = int(data[area + area / 4 + i]) - 128;
    bool limited = format == Format::Bt601Limited || format == Format::Bt709Limited;
    bool rec709 = format == Format::Bt709Full || format == Format::Bt709Limited;
    int l = limited ? 298 * max(0, int(data[p]) - 16) : 256 * data[p];
    auto channel = [l](int c) { return saturate_cast<uchar>((l + c + 128) >> 8); };
    int b = rec709 ? (limited ? 541 : 475) : (limited ? 516 : 454);
    int gu = rec709 ? (limited ? 55 : 48) : (limited ? 100 : 88);
    int gv = rec709 ? (limited ? 136 : 120) : (limited ? 208 : 183);
    int r = rec709 ? (limited ? 459 : 403) : (limited ? 409 : 359);
    return {channel(b * u), channel(-gu * u - gv * v), channel(r * v)};
  }
  void prepare()
  {
    strip.create(130, width, CV_8UC3);
    rg.create(130, width, CV_32F);
    if (format == Format::Bgr)
      cvtColor(Mat(180, width, CV_8UC3, const_cast<uint8_t*>(data)), gray, COLOR_BGR2GRAY);
    else
    {
      Mat y(180, width, CV_8U, const_cast<uint8_t*>(data));
      if (format == Format::Bt601Limited || format == Format::Bt709Limited)
        y.convertTo(gray, CV_8U, 255. / 219, -16 * 255. / 219);
      else
        gray = y;
    }
    // The Motor Study references used full-range Y, Cr, Cb with nearest
    // chroma expansion. Keep original luma for the independent grid.
    if (calibrated.empty() && calibrated_ycrcb && format == Format::Bt601Full)
    {
      convertCalibrated(data, calibrated);
    }
  }

  // Convert each requested row once. Profiles need only two bands and many
  // frames have no edge that requires the full stripe or grille windows.
  void prepareRow(int y) const
  {
    if (ready[y - band])
      return;
    ready[y - band] = true;
    // Keep colour filters in strip coordinates. Fiducial and grip
    // pixels remain in the native frame, as do both optical rays.
    static_assert(band + panel_shift_px >= 0 && 370 + panel_shift_px <= height);
    const int row = y + panel_shift_px;
    auto* dest = strip.ptr<Vec3b>(y - band);
    float* val = rg.ptr<float>(y - band);
#ifdef __aarch64__
    if (!calibrated_ycrcb && format == Format::Bt601Full)
    {
      auto* chroma = data + area + (row / 2) * (width / 2);
      for (int x = 0; x < width; x += 16)
        sycc16(data + row * width + x, chroma + x / 2, chroma + area / 4 + x / 2,
               strip.ptr<uint8_t>(y - band) + 3 * x, val + x);
      return;
    }
#endif
    for (int x = 0; x < width; x++)
    {
      auto p = pixel(row, x);
      dest[x] = p;
      val[x] = (p[1] + p[2]) * 0.5f;
    }
  }
  Vec3b color(int y, int x) const
  {
    prepareRow(y);
    return strip.ptr<Vec3b>(y - band)[x];
  }
  float mean(int y, int h, int x, int w) const
  {
    float a = 0;
    for (int j = y; j < y + h; j++)
    {
      prepareRow(j);
      const auto* values = rg.ptr<float>(j - band);
      float b = 0;
      for (int i = x; i < x + w; i++)
        b += values[i];
      a += b / w;
    }
    return a / h;
  }
  Mat profile(int y, int n) const
  {
    // Keep each column's addition order, visiting adjacent pixels together
    Mat row = Mat::zeros(1, width, CV_32F);
    auto* sums = row.ptr<float>();
    for (int j = y; j < y + n; ++j)
    {
      prepareRow(j);
      const auto* values = rg.ptr<float>(j - band);
      for (int x = 0; x < width; ++x)
        sums[x] += values[x];
    }
    for (int x = 0; x < width; ++x)
      sums[x] /= n;
    GaussianBlur(row, row, Size(9, 1), 1.5);
    return row.colRange(0, width - 10) - row.colRange(10, width);
  }
};

bool grid(const Frame& f, Observation& o)
{
  vector<Point2f> corners;
  for (int i = 0; i < 24; i++)
    corners.emplace_back(grid_px[2 * i], grid_px[2 * i + 1]);
  auto original = corners;
  cornerSubPix(f.gray, corners, {6, 6}, {-1, -1},
               {TermCriteria::COUNT | TermCriteria::EPS, 12, 0.01});
  array<float, 24> err{};
  o.contrast = 256;
  for (int i = 0; i < 24; i++)
  {
    auto p = original[i];
    err[i] = float(norm(p - corners[i]));
    auto a = [&](int dx, int dy)
    {
      return int(f.gray.at<uchar>(nearest(p.y) + dy, nearest(p.x) + dx)) *
             ((i / 8 + i % 8) % 2 ? 1 : -1);
    };
    o.contrast = min(o.contrast, double(min(a(-7, -7), a(7, 7)) - max(a(-7, 7), a(7, -7))));
  }
  sort(err.begin(), err.end());
  o.median_px = (err[11] + err[12]) * 0.5;
  o.worst_px = err.back();
  return o.median_px <= 0.8 && o.worst_px <= 2 && o.contrast >= 20;
}

struct Geometry
{
  Matx33d k{K};
  Vec<double, 5> d{D};
  Matx44d camera{camera_from_T0_mm}, inverse = camera.inv();
  Vec3d origin{inverse(0, 3), inverse(1, 3), inverse(2, 3)};
  Vec3d ray(double u, double v) const
  {
    vector<Point2d> src{{u, v}}, dst;
    undistortPoints(src, dst, k, d);
    auto p = inverse * Vec4d(dst[0].x, dst[0].y, 1, 0);
    return {p[0], p[1], p[2]};
  }
};
bool grille(const Frame& f, int c)
{
  if (c >= 300)
    return false;
  double base = 0;
  int n = 0;
  for (int y = 241; y < 255; y++)
    for (int x = c - 31; x < c - 15; x++)
      base += f.color(y, x)[1];
  base /= 14 * 16;
  for (int y = 241; y < 255; y++)
    for (int x = c - 2; x < c + 12; x++)
    {
      auto p = f.color(y, x);
      n += p[2] > 80 && p[1] < 0.55 * base && p[2] - p[1] > 65;
    }
  return base > 32 && n > 18;
}
bool caps(const Frame& f, const Geometry& g, double edge, double side, float change, bool& valid)
{
  vector<Point3d> pts;
  for (int dx : {20, 60})
  {
    auto p = g.camera * Vec4d(edge + dx, side + 3.2, 121.2, 1);
    pts.emplace_back(p[0], p[1], p[2]);
  }
  vector<Point2d> uv;
  projectPoints(pts, Vec3d{}, Vec3d{}, g.k, g.d, uv);
  for (int i = 0; i < 2; i++)
  {
    int x = nearest(uv[i].x), y = nearest(uv[i].y) - 1;
    if (x < 26 || x > 614 || y < 3 || y > 476)
      return false;
    float a[51]{};
    for (int j = 0; j < 51; j++)
      for (int v = y - 3; v <= y + 3; v++)
      {
        auto p = f.pixel(v, x - 25 + j);
        a[j] += p[1] + p[2];
      }
    auto avg = [&](int j, int n)
    {
      float s = 0;
      for (int k = j; k < j + n; k++)
        s += a[k] / 14;
      return s / n;
    };
    float cap = 0;
    for (int j = 14; j < 30; j++)
      cap = max(cap, avg(j, 6));
    float grip = avg(i ? 43 : 0, 7), base = avg(i ? 3 : 40, 7);
    valid &= cap - grip > 0.22 * change && base - grip > 0.15 * change;
  }
  return true;
}
void corner(const Frame& f, int c, bool red, Observation& o)
{
  const int base = stripe_window_rows[c];
  float bar[64], d[61];
  for (int i = 0; i < 64; i++)
    bar[i] = f.mean(base + i, 1, c - 65, 38);
  for (int i = 0; i < 61; i++)
    d[i] = bar[i] - bar[i + 3];
  auto score = [&](int i) { return d[i] + 0.6f * d[i + 15] - 0.6f * d[i + 10]; };
  int j = 10;
  for (int i = 11; i < 30; i++)
    if (score(i) > score(j))
      j = i;
  double num = 0;
  float sum = 0;
  for (int i = -3; i <= 3; i++)
  {
    float w = max(0.f, d[j + i]);
    // The reference uses the double-precision dot product for the centroid.
    num += calibrated_ycrcb ? double(w) * i : w * i;
    sum += w;
  }
  if (!sum)
    return;
  double b = j + 1.5 + num / sum;
  int h = nearest(b);
  auto avg = [&](int i, int n)
  {
    float s = 0;
    for (int a = 0; a < n; a++)
      s += bar[h + i + a];
    return s / n;
  };
  float change = avg(-8, 5) - avg(2, 6);
  float continuation = f.mean(base + h - 8, 5, c - 13, 8) - f.mean(base + h + 3, 5, c - 13, 8);
  if (change < 24 || continuation < 0.52 * change || avg(11, 4) - avg(3, 5) < 0.15 * change ||
      avg(11, 4) - avg(17, 3) < 0.08 * change)
    return;
  Mat line(1, 22, CV_32F);
  for (int i = 0; i < 22; i++)
    line.at<float>(i) = f.mean(286, 12, c - 11 + i, 1);
  GaussianBlur(line, line, Size(7, 1), 1.2);
  num = 0;
  double weights = 0;
  for (int i = 0; i < 18; i++)
  {
    float w = max(0.f, line.at<float>(i + 1) - line.at<float>(i + 3));
    num += calibrated_ycrcb ? double(w) * i : i * w;
    weights += w;
  }
  if (!weights)
    return;
  double u = c - 9 + num / weights;
  static const Geometry g;
  auto r = g.ray(u - 46, b + base + panel_shift_px);
  double side = g.origin[1] + r[1] * (107.2 - g.origin[2]) / r[2];
  if (!(side >= track_y_mm + 3 && side <= track_y_mm + 25))
    return;
  r = g.ray(u, 291.5 + panel_shift_px);
  double edge = g.origin[0] + r[0] * (side - g.origin[1]) / r[1];
  bool valid = true;
  if (!isfinite(edge) || !caps(f, g, edge, side, change, valid))
    return;
  ++o.stripes;
  int context = 0;
  for (int y = 270; y < 324; y++)
    for (int x = c + 4; x < c + 25; x++)
    {
      auto p = f.color(y, x);
      context += p[0] + p[1] + p[2];
    }
  if (valid && context > 3 * 3 * 54 * 21)
  {
    o.u = u;
    o.v = b + base + panel_shift_px;
    o.side_m = side * .001;
    o.s_m = (edge + edge_to_contact_mm[0]) * .001;
    o.grille = red;
    o.reason = o.s_m >= observed_span_m[0] && o.s_m <= observed_span_m[1] ? Reason::Observed
                                                                          : Reason::Unsupported;
  }
}
void detect(Frame& f, Observation& o)
{
  f.prepare();
  bool aligned = grid(f, o);
  Mat d = f.profile(286, 12), td = f.profile(259, 15), maximum;
  dilate(d, maximum, Mat::ones(1, 15, CV_8U));
  for (int c = 76; c <= 590; c++)
  {
    float edge = d.at<float>(c - 5);
    if (edge <= 15 || edge != maximum.at<float>(c - 5))
      continue;
    int v = nearest(c + (c - 310) * 0.033) - 5;
    auto start = td.ptr<float>() + v - 6;
    float top = *max_element(start, start + 13);
    float floor = 256;
    for (int y = 301; y < 318; y++)
      floor = min(floor, f.mean(y, 1, c - 55, 28));
    float hi = f.mean(285, 12, c - 55, 28), lo = f.mean(332, 12, c - 55, 28);
    float outside = f.mean(287, 11, c + 28, 16), contrast = min(hi, lo) - floor;
    float yellow = 0;
    for (int y = 287; y < 296; y++)
      for (int x = c - 55; x < c - 27; x++)
      {
        auto p = f.color(y, x);
        yellow += p[2] - p[0];
      }
    yellow /= 9 * 28;
    if (contrast <= 25 || hi - outside <= 20 || yellow <= 25)
      continue;
    bool red = grille(f, c);
    if (top > 14 ||
        (red && edge > 22 && top > -255 && contrast > 30 && hi - outside > 24 && yellow > 35))
    {
      ++o.candidates;
      corner(f, c, red, o);
    }
  }
  if (!aligned)
    o.reason = Reason::Grid;
  else if (o.stripes > 1)
    o.reason = Reason::Ambiguous;
  if (o.reason != Reason::Observed && o.reason != Reason::Unsupported)
    o.s_m = o.u = o.v = o.side_m = NAN;
}
} // namespace
extern "C" bool station_bgr(const uint8_t* data, int length, uint8_t* out, int size) noexcept
{
  if (!data || length != bytes || !out || size != area * 3)
    return false;
  try
  {
    cv::Mat dest(height, width, CV_8UC3, out);
    if (calibrated_ycrcb)
      convertCalibrated(data, dest);
    else
    {
#ifdef __aarch64__
      for (int y = 0; y < height; ++y)
      {
        const auto* u = data + area + (y / 2) * (width / 2);
        for (int x = 0; x < width; x += 16)
          sycc16(data + y * width + x, u + x / 2, u + area / 4 + x / 2,
                 dest.ptr<uint8_t>(y) + 3 * x, nullptr);
      }
#else
      Frame f{data, Format::Bt601Full};
      for (int y = 0; y < height; ++y)
        for (int x = 0; x < width; ++x)
          dest.at<cv::Vec3b>(y, x) = f.pixel(y, x);
#endif
    }
    return true;
  }
  catch (...)
  {
    return false;
  }
}
static bool observe(
    const uint8_t* data, int length, Format format, Observation* out, uint8_t* bgr) noexcept
{
  if (!out)
    return false;
  *out = {};
  out->reason = Reason::Format;
  memcpy(out->registration, registration, sizeof registration);
  out->placement_m = placement_estimate_m[0];
  if (!data || format < Format::Bgr || format > Format::Bt709Full ||
      length != (format == Format::Bgr ? area * 3 : bytes))
    return false;
  try
  {
    Frame f{data, format};
    if (bgr)
      f.calibrated = cv::Mat(height, width, CV_8UC3, bgr);
    out->reason = Reason::Missing;
    detect(f, *out);
    return true;
  }
  catch (...)
  {
    out->reason = Reason::Format;
    return false;
  }
}
extern "C" bool station_detect(const uint8_t* data,
                               int length,
                               Format format,
                               Observation* out) noexcept
{
  return observe(data, length, format, out, nullptr);
}
extern "C" bool station_detect_bgr(
    const uint8_t* data, int length, uint8_t* bgr, int size, Observation* out) noexcept
{
  return out && station_bgr(data, length, bgr, size) &&
         observe(data, length, Format::Bt601Full, out, bgr);
}
} // namespace station
