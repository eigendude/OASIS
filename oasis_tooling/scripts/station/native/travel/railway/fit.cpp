// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#include "railway.hpp"

namespace
{
using namespace railway;
double mag(double a)
{
  return __builtin_fabs(a);
}
double maximum(double a, double b)
{
  return a > b ? a : b;
}
} // namespace
int rail_fit(const double* design,
             const double* z,
             const Pixel* roles,
             unsigned modes,
             double* coeff,
             double* residual,
             double* report)
{
  if (!design || !z || !roles || !coeff || !residual || !report)
    return 0;
  for (int i = 0; i < rows; ++i)
    residual[i] = __builtin_nan("");
  for (int k = 0; k < parameters; ++k)
    coeff[k] = __builtin_nan("");
  for (int i = 0; i < 4; ++i)
    report[i] = 0;
  if (!modes || modes >= (1U << parameters))
    return 0;
  int ids[parameters], n = 0, index[rows], m = 0;
  for (int k = 0; k < parameters; ++k)
    if (modes & (1U << k))
      ids[n++] = k;
  for (int i = 0; i < rows; ++i)
  {
    if (!roles[i])
      continue;
    if (roles[i] > 2 || !__builtin_isfinite(z[i]))
      return 0;
    for (int j = 0; j < n; ++j)
      if (!__builtin_isfinite(design[i * parameters + ids[j]]))
        return 0;
    if (roles[i] == 1)
      index[m++] = i;
  }
  report[0] = m;
  if (m < n)
    return 0;
  double q[parameters][rows], r[parameters][parameters]{}, rhs[parameters]{}, sol[parameters]{};
  // Twice-orthogonalized thin QR. Never invert A^T A or regularize an
  // unobserved mode. Reuse one bounded workspace for all visible rows.
  for (int j = 0; j < n; ++j)
  {
    for (int i = 0; i < m; ++i)
      q[j][i] = design[index[i] * parameters + ids[j]];
    for (int pass = 0; pass < 2; ++pass)
      for (int k = 0; k < j; ++k)
      {
        double step = 0;
        for (int i = 0; i < m; ++i)
          step += q[j][i] * q[k][i];
        r[k][j] += step;
        for (int i = 0; i < m; ++i)
          q[j][i] -= step * q[k][i];
      }
    double norm = 0;
    for (int i = 0; i < m; ++i)
      norm += q[j][i] * q[j][i];
    norm = __builtin_sqrt(norm);
    if (!(norm > 1e-9) || !__builtin_isfinite(norm))
      return 0;
    report[1] = j + 1;
    r[j][j] = norm;
    for (int i = 0; i < m; ++i)
    {
      q[j][i] /= norm;
      rhs[j] += q[j][i] * z[index[i]];
    }
  }
  double rnorm = 0, inorm = 0, inv[parameters][parameters]{};
  for (int j = n - 1; j >= 0; --j)
  {
    double acc = rhs[j];
    for (int k = j + 1; k < n; ++k)
      acc -= r[j][k] * sol[k];
    sol[j] = acc / r[j][j];
    if (!__builtin_isfinite(sol[j]))
      return 0;
    double line = 0, back = 0;
    for (int k = j; k < n; ++k)
    {
      double x = (k == j);
      for (int l = j + 1; l < n; ++l)
        x -= r[j][l] * inv[l][k];
      inv[j][k] = x / r[j][j];
      line += mag(r[j][k]);
      back += mag(inv[j][k]);
    }
    rnorm = maximum(rnorm, line);
    inorm = maximum(inorm, back);
  }
  report[2] = rnorm * inorm;
  if (!__builtin_isfinite(report[2]))
    return 0;
  for (int j = 0; j < parameters; ++j)
    coeff[j] = 0;
  for (int j = 0; j < n; ++j)
    coeff[ids[j]] = sol[j];
  for (int i = 0; i < rows; ++i)
    if (roles[i])
    {
      double err = z[i];
      for (int j = 0; j < n; ++j)
        err -= design[i * parameters + ids[j]] * sol[j];
      residual[i] = err;
      if (roles[i] == 2)
        report[3] = maximum(report[3], mag(err));
    }
  return n;
}
