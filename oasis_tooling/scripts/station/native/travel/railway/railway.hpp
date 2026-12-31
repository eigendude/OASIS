// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#pragma once
// Experimental, single-consumer ABI for an immutable optical binding.
// Never supplies a credential, operator decision or controller input.
namespace railway
{
constexpr int sites = 12, columns = 59, rows = 2 * sites + 2 * columns, parameters = 9;
using Pixel = unsigned char;
struct Reader;
} // namespace railway
extern "C"
{
  // Input planes are 640 x 480 Y. uv gives the 12 independent projected
  // sleeper centres (x,y pixels). Invalid apertures reject the entire binding.
  railway::Reader* rail_open(const railway::Pixel* reference, const double* uv);
  void rail_close(railway::Reader* reader);
  void rail_cut(railway::Reader* reader);
  // visible[12] from independent mask. adjacent requires the caller's full
  // clock, epoch, calibration, counters and ordinal continuity checks.
  // out[12][18] = ZNCC, texture LK, previous-image LK. Each tuple holds
  // du,dv,closure in pixels, forward/backward quality and patch error.
  // Non-finite results are unavailable. No absolute fit uses a prediction.
  bool rail_measure(railway::Reader* reader,
                    const railway::Pixel* y,
                    const railway::Pixel* visible,
                    bool adjacent,
                    double* out);
  // Design has 142 rows (12 pairs of x,y then far and near heads), each
  // with nine signed pixel derivatives per millimetre of modal displacement.
  // Role is 0 unavailable, 1 fit or 2 independent check. Mode order is
  // XY, yaw at 208 mm, J0/1/2 lift, roll at 20 mm, heave, pitch at 208 mm.
  // disabled coefficients are exactly zero. Return zero for a failed fit.
  // residuals are signed observed minus predicted, with NaNs for hidden rows.
  // diagnostic[4] holds fit rows, rank, R condition estimate and largest
  // absolute held scalar residual. Thresholds stay with the independent gate.
  int rail_fit(const double* design,
               const double* observations,
               const railway::Pixel* roles,
               unsigned modes,
               double* coefficients,
               double* residuals,
               double* diagnostic);
}
