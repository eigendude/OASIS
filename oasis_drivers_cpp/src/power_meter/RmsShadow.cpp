/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "RmsShadow.hpp"

#include <cmath>

namespace OASIS::PowerMeter::Shadow
{
namespace
{
bool Valid(const Bracket& b)
{
  return b.first >= 0 && b.first <= b.last;
}
} // namespace

Comparison Compare(const Evidence& e)
{
  ValidateAcs37800Config(e.config);
  Comparison out{};
  out.original = e;
  // Rev. 4, Table 19 and IRMS paragraph. Test unsigned Q16 because the
  // stated maximum 0.84 cannot be represented by a signed 16-bit Q16.
  constexpr double denominator = 65536.0;
  constexpr double scale = 1.19;
  out.step_amps = e.config.current_sense_range_amps * scale / denominator;
  if (e.instantaneous && !e.instantaneous->clock.empty() && Valid(e.instantaneous->transfer))
    out.instantaneous = DecodeInstantaneous(e.instantaneous->word, e.config);

  if (e.source == Source::Register && e.rms)
  {
    out.code = static_cast<std::uint16_t>(*e.rms >> 16U);
    out.high_bit = (*out.code & 0x8000U) != 0;
    out.signed_q15_amps = DecodeLegacyRmsCurrent(*e.rms, e.config);
    out.unsigned_q16_amps = *out.code / denominator * e.config.current_sense_range_amps * scale;
    out.in_range = *out.code <= 0.84 * denominator;
    if (e.reported_amps && *e.reported_amps != *out.signed_q15_amps)
      return out;
  }
  else if ((e.source == Source::PublishedQ15 || e.source == Source::FilteredQ15) && !e.rms &&
           e.reported_amps && std::isfinite(*e.reported_amps) && *e.reported_amps >= 0.0 &&
           *e.reported_amps <= DecodeLegacyRmsCurrent(0x7fff0000U, e.config))
  {
    // Linear rescaling commutes with the original arithmetic mean. This
    // cannot reconstruct a register or a missing member of that mean.
    out.signed_q15_amps = e.reported_amps;
    out.unsigned_q16_amps = *e.reported_amps / 2.0;
    out.in_range = true;
  }
  else
    return out;

  if (out.high_bit || !out.in_range || e.status != Status::Ok || e.alarm ||
      (e.fault && DecodeOvercurrent(*e.fault)) || e.channel > 7 || e.sensor.empty() ||
      e.calibration.empty() || e.clock.empty() || e.stamp <= 0 ||
      (e.transfer && !Valid(*e.transfer)) || (e.support && !Valid(*e.support)) ||
      (e.window && *e.window <= 0))
    return out;
  if (e.variance)
  {
    if (!std::isfinite(*e.variance) || *e.variance < 0)
      return out;
    // ROS zero is the unknown-variance sentinel. Preserve common errors.
    if (*e.variance > 0)
      out.variance = *e.variance / 4.0;
  }
  out.usable = true;
  return out;
}
} // namespace OASIS::PowerMeter::Shadow
