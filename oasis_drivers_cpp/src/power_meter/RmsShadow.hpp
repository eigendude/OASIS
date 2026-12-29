/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "Acs37800Device.hpp"

#include <cstdint>
#include <optional>
#include <string>

namespace OASIS::PowerMeter::Shadow
{
//! Identifies unsigned IRMS Q16 arithmetic, never a calibration identifier
inline constexpr char REVISION[] = "ACS37800-IRMS-uQ16-shadow/1";

//! Inclusive uncertainty interval in integer nanoseconds
struct Bracket
{
  //! Earliest and latest possible epoch in the declared clock, ns
  std::int64_t first{-1}, last{-1};
};

//! Optional, independently acquired burst. No inferred simultaneity
struct Burst
{
  //! Original four bytes as a little-endian uint32
  std::uint32_t word{};
  //! Read start and completion in the named clock, ns
  Bracket transfer;
  //! Clock for this burst, possibly different from the scan clock
  std::string clock;
};

//! Legacy inputs must explicitly identify their historical scale
enum class Source
{
  Unknown,
  Register,
  PublishedQ15,
  FilteredQ15,
};

//! Immutable provenance supplied by an archive or a completed scan
struct Evidence
{
  //! Sensor and calibration/configuration revision, including nominal-only
  std::string sensor, calibration;
  //! Physical mux channel [0,7]
  unsigned channel{8};
  //! Physical device parameters at acquisition
  Acs37800Config config{};
  //! Original common scan timestamp in ns and clock identity
  std::int64_t stamp{};
  std::string clock;
  //! Actual read support if recorded, in the scan clock
  std::optional<Bracket> transfer;
  //! Envelope of possible integration times if known, in the scan clock
  std::optional<Bracket> support;
  //! Measured integration length in ns, or nominal if set from readback
  std::optional<std::int64_t> window;
  //! Unmodified source type and SI value. Absent is distinct from zero
  Source source{Source::Unknown};
  std::optional<double> reported_amps;
  //! Original 0x20, 0x21 and 0x2D words when recovered
  std::optional<std::uint32_t> rms, power, fault;
  //! Source status and independent hardware alarm
  Status status{Status::Disconnected};
  bool alarm{};
  //! Existing instantaneous word, if independently recorded
  std::optional<Burst> instantaneous;
  //! Optional variance of the reported current in A², unknown by default
  std::optional<double> variance;
};

//! Diagnostic record, deliberately unrelated to Sample or a controller input
struct Comparison
{
  //! Preserved original measurements and their timing
  Evidence original;
  //! Literal IRMS upper half-word when supplied
  std::optional<std::uint16_t> code;
  //! ADC conversion, before the operational negative-IRMS rejection, in A
  std::optional<double> signed_q15_amps;
  //! Arithmetic only, including high-bit diagnostics. Check usable separately
  std::optional<double> unsigned_q16_amps;
  //! Signed Q15 0x2A channels with separate validity, if available
  std::optional<Instantaneous> instantaneous;
  //! Nominal Q16 resolution in A per count, independent of sensor accuracy
  double step_amps{};
  //! Propagated statistical variance only, conditional on a linear rescale
  std::optional<double> variance;
  //! High bit conflicts with the deployed signed decoder
  bool high_bit{};
  //! Candidate is in the nominal 0 to 0.84 normalized input range
  bool in_range{};
  //! Consistent, valid diagnostic row. Never admits a controller operation
  bool usable{};
};

/** \brief Compare completed samples only. Throws on invalid device config.
 * Supply the original unfiltered sample, never the retained word of a moving
 * average. Filtered SI evidence must have no register attached.
 */
Comparison Compare(const Evidence& evidence);
} // namespace OASIS::PowerMeter::Shadow
