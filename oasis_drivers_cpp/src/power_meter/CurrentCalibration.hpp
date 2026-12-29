/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once
#include "Acs37800Device.hpp"

#include <array>
#include <span>
#include <string>

namespace OASIS::PowerMeter
{
// Offline only. Order is offset (A), gain (A/A), drift (A/K), drift (A/V).
using Gradient = std::array<double, 4>;
using Covariance = std::array<Gradient, 4>;

// One independently fitted calibration for a specific sensor and setup
struct CurrentCalibration
{
  //! Versioned format and immutable fit identifier
  unsigned schema{1};
  std::string revision;
  //! Hardware identifier including branch and physical board identity
  std::string sensor;
  //! Configuration, fit observations and independent validation SHA-256
  std::string configuration, source, holdout;
  //! UTC validity, inclusive start and exclusive end in ns
  std::int64_t start_ns{}, end_ns{};
  //! +1 for IP+ toward load, -1 for opposite wiring
  int polarity{};
  //! Linear model parameters and their shared SI covariance
  Gradient coefficients{};
  Covariance covariance{};
  //! Closed ranges in physical signed A, sensor K and board supply V
  std::array<double, 2> current{}, temperature{}, supply{};
  //! Drift reference point in K and V
  double reference_k{}, reference_v{};
};

struct CurrentObservation
{
  //! Physical meter and exact setup SHA-256 for this reading
  std::string sensor, configuration;
  //! Acquisition epoch in UTC ns
  std::int64_t utc_ns{};
  //! Actual sensor temperature (K) and VCC (V)
  double temperature_k{}, supply_v{};
  //! Empty for missing or failed reads
  std::optional<Instantaneous> sample;
  //! Joint observation covariance of (A,K,V) in SI, independent of fit
  std::array<std::array<double, 3>, 3> covariance{};
};

enum class CalibrationStatus
{
  Invalid,
  Missing,
  Stale,
  Saturated,
  Outside,
  Valid
};

struct CorrectedCurrent
{
  //! Only Valid permits numerical use
  CalibrationStatus status{CalibrationStatus::Invalid};
  //! Diagnostic point estimate in physical branch A
  double amperes{};
  //! Statistical variances in A². Systematic errors remain separate
  double shared{}, measurement{};
  //! Keep to propagate cross-sample covariance J_i C J_j^T
  Gradient gradient{};
};

// Does not change the original observation, RMS or hardware policy
CorrectedCurrent CorrectCurrent(const CurrentCalibration& fit,
                                const CurrentObservation& observation);

// Descriptive RMS of these exact samples only, including residual noise.
// Reject incomplete input. No imputation or chip window equivalence.
std::optional<double> SampleRms(std::span<const CorrectedCurrent> values);
} // namespace OASIS::PowerMeter
