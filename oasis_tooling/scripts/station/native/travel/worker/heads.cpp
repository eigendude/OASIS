// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: Apache-2.0

// Spatial measurement kernel for 2L.16 track_lock at 9b379eb. All
// projection, aperture and blur parameters are supplied by the owner.
// No data-dependent recentering and no accumulation across exposures.
namespace
{
using Pixel = unsigned char;
constexpr int sites = 59;
double absval(double x)
{
  return __builtin_fabs(x);
}
double minval(double x, double y)
{
  return x < y ? x : y;
}
double maxval(double x, double y)
{
  return x > y ? x : y;
}
double unit(double x)
{
  return minval(1, maxval(0, x));
}

double cdf(const double* table, double z)
{
  double u = minval(163839, maxval(0, z * 8192 + 81920));
  int i = int(u);
  return table[i] + (u - i) * (table[i + 1] - table[i]);
}

// The shoulders exclude all four possible crest pixels. Require the
// median of seven weaker-flank prominences to reach eleven Y counts.
bool prominent(const Pixel* y, int u, const double* offsets, double row, double half)
{
  int passes = 0;
  for (int i = 0; i < 7; ++i)
  {
    double v = row + offsets[i];
    if (!(v >= 177 && v < 440))
      return false;
    int b = int(v);
    auto p = y + b * 640 + u + i - 3;
    int left = 255, right = 255, peak = -1;
    for (int j = -7; j <= -2; ++j)
    {
      if (p[j * 640] < left)
        left = p[j * 640];
      if (p[(j + 10) * 640] < right)
        right = p[(j + 10) * 640];
    }
    for (int j = -1; j <= 2; ++j)
      if (absval(j - (v - b)) <= half && p[j * 640] > peak)
        peak = p[j * 640];
    passes += (peak - left >= 11 && peak - right >= 11);
  }
  return passes >= 4;
}

// Layout per site: rounded center, half-width, blur sigma, seam flag,
// seven fractional offsets, fifteen sample rows in 1/32 px, fifteen weights.
double fit(const Pixel* y, int u, const double* p, const double* table, bool seam)
{
  const double missing = __builtin_nan("");
  const double half = p[1], sigma = p[2];
  if (!(half >= 1 && half < 2 && sigma > 0 && sigma < 5 && p[0] >= 190 && p[0] < 428))
    return missing;
  double profile[19]{};
  int r = seam ? 7 : 3;
  for (int j = -r; j <= r; ++j)
  {
    double row = p[11 + 7 + j];
    if (!(row >= 180 * 32 && row < 438 * 32))
      return missing;
    int q = int(row);
    double sub = row - (q / 32) * 32;
    auto sample = y + (q / 32 - 9) * 640 + u + j;
    for (int k = 0; k < 19; ++k)
    {
      double value = float((sample[0] * (32 - sub) + sample[640] * sub) / 32.);
      profile[k] += seam ? value * p[26 + 7 + j] : value;
      sample += 640;
    }
  }
  if (!seam)
    for (auto& v : profile)
      v = float(v / 7);
  int k = 4;
  for (int j = 5; j <= 14; ++j)
    if (profile[j] > profile[k])
      k = j;
  double pk = profile[k], l = profile[k - 1], h = profile[k + 1], denom = 2 * (2 * pk - l - h);
  double shift = denom > 0 && pk >= l && pk >= h ? (h - l) / denom : 0;
  double low = pk, high = pk;
  for (int j = 2; j < k; ++j)
    low = minval(low, profile[j]);
  for (int j = k + 1; j <= 16; ++j)
    high = minval(high, profile[j]);
  low = (low + pk) * .5;
  high = (high + pk) * .5;
  int a = k - 1, b = k + 1;
  while (a >= 2 && profile[a] >= low)
    --a;
  while (b <= 16 && profile[b] >= high)
    ++b;
  if (a < 2 || b > 16)
    return missing;
  double start = a + (low - profile[a]) / (profile[a + 1] - profile[a]);
  double end = b - (high - profile[b]) / (profile[b - 1] - profile[b]);
  if (!(end - start > 1 && end - start < 9.5))
    return missing;

  // The moving aperture has compact support. Omit only zero weights.
  int spread = int(__builtin_ceil(half + sigma));
  double w[19], phi[19], z[19], total = 0;
  int first = 19, last = -1;
  for (int j = 0; j < 19; ++j)
  {
    z[j] = (j - k) - shift;
    w[j] = unit(spread + 1 - absval(z[j]));
    if (w[j] > 0)
    {
      if (first == 19)
        first = j;
      last = j;
      total += w[j];
    }
  }
  double best = -__builtin_inf();
  int index = 0;
  for (int i = -60; i <= 60; ++i)
  {
    double offset = i * .025, mean = 0;
    for (int j = first; j <= last; ++j)
    {
      double x = z[j] - offset;
      phi[j] = cdf(table, (x + half) / sigma) - cdf(table, (x - half) / sigma);
      mean += phi[j] * w[j];
    }
    mean /= total;
    double num = 0, den = 0;
    for (int j = first; j <= last; ++j)
    {
      double f = phi[j] - mean;
      num += f * profile[j] * w[j];
      den += f * f * w[j];
    }
    double score = num / __builtin_sqrt(den);
    if (score > best)
    {
      best = score;
      index = i;
    }
  }
  double pos = p[0] + k - 9 + shift + index * .025;
  return index > -60 && index < 60 && prominent(y, u, p + 4, pos, half) ? pos : missing;
}
} // namespace

// Caller supplies contiguous 640x480 Y, 2x59x41 calibration doubles,
// a frozen 163841-element CDF, 59 keep bytes and 2x59 output doubles.
// Missing measurements are NaNs. The independent owner applies limits.
extern "C" void station_heads(
    const Pixel* y, const double* model, const double* table, const Pixel* keep, double* out)
{
  for (int i = 0; i < 2 * sites; ++i)
  {
    const auto* p = model + i * 41;
    int j = i % sites, u = 32 + j * 10;
    double v = keep[j] ? fit(y, u, p, table, false) : __builtin_nan("");
    if (p[3] && __builtin_isfinite(v))
      v = fit(y, u, p, table, true);
    out[i] = v;
  }
}
