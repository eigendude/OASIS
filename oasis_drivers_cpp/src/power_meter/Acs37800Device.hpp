/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "I2cRegisterDevice.hpp"
#include "PowerMeterCore.hpp"

#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>

namespace OASIS::PowerMeter
{
// ACS37800-DS Rev. 4 volatile memory map
constexpr std::uint8_t ACS37800_SHADOW_CURRENT_CONFIG_REGISTER = 0x1B;
constexpr std::uint8_t ACS37800_SHADOW_RMS_CONFIG_REGISTER = 0x1F;
constexpr std::uint8_t ACS37800_RMS_VOLTAGE_CURRENT_REGISTER = 0x20;
constexpr std::uint8_t ACS37800_ACTIVE_POWER_REGISTER = 0x21;
constexpr std::uint8_t ACS37800_INSTANTANEOUS_VOLTAGE_CURRENT_REGISTER = 0x2A;
constexpr std::uint8_t ACS37800_INSTANTANEOUS_POWER_REGISTER = 0x2C;
constexpr std::uint8_t ACS37800_FAULT_STATUS_REGISTER = 0x2D;

/** \brief Physical and expected hardware configuration for one ACS37800 */
struct Acs37800Config
{
  //! Physical current sensing range IPR in amperes: 15, 30, or 90
  double current_sense_range_amps;

  //! Sum of external RISO voltage-divider resistors in ohms
  double voltage_divider_resistance_ohms;

  //! External RSENSE voltage input resistance in ohms
  double voltage_sense_resistance_ohms;

  //! Expected crs_sns shadow-register value in [0, 7]
  //! Used only as a startup consistency check
  unsigned expected_crs_sns;

  //! Fixed RMS sample count in [4, 1023] at the 32 kHz metrology rate
  unsigned rms_sample_count{1023};

  //! Installation readback for EEPROM 0x0B..0x0F and active 0x1B..0x1F
  std::optional<std::array<std::uint32_t, 5>> expected_bank;
};

/** \brief Cumulative sampling diagnostics for one device instance */
struct Acs37800Diagnostics
{
  //! Total bracketed read attempts, including retries
  std::uint64_t coherent_read_attempts{0};

  //! Samples accepted on their first bracketed read attempt
  std::uint64_t successful_first_attempt_reads{0};

  //! Additional bracketed reads after a visible RMS mismatch
  std::uint64_t coherence_retries{0};

  //! Calls that exhausted all bracketed-read attempts
  std::uint64_t coherence_retry_exhaustions{0};
};

/** \brief One attempted bus transfer, in steady clock nanoseconds */
struct MeterTransfer
{
  //! Register address and unmodified 32-bit reply (only on success)
  std::uint8_t address{};
  std::uint32_t word{};
  //! Monotonic brackets around transport, independent of the IC aperture
  std::int64_t begin_ns{}, end_ns{};
  //! False on a failed transfer, even when a previous reply was valid
  bool success{};
};

/** \brief Read-only device configuration observed during startup */
struct Acs37800DeviceInfo
{
  //! Startup EEPROM and matching active readbacks, 0x0B..0x0F
  std::array<std::uint32_t, 5> bank{};
  //! False until locked inspection succeeds, permanently false on fault
  bool valid{};
  //! Last complete periodic inspection, in scans (zero at startup)
  std::uint64_t verified_scan{};

  //! crs_sns value decoded from register 0x1B bits 21:19
  unsigned crs_sns;

  //! Line-to-input voltage multiplier derived from RISO and RSENSE
  double voltage_multiplier;

  //! Read-back state of bypass_n_en from register 0x1F bit 24
  bool bypass_n_en;

  //! Read-back fixed RMS sample count from register 0x1F bits 23:14
  unsigned rms_sample_count;

  //! Fixed RMS measurement-window duration in milliseconds
  double rms_window_milliseconds;
  //! Two access checks surrounding the ten startup configuration reads
  std::array<MeterTransfer, 12> startup{};
  //! One audit, at most three RMS/power/RMS attempts and a fault read
  std::array<MeterTransfer, 11> scan{};
  //! Attempted transfers in scan, including any failure
  unsigned transfers{};
};

/** \brief Interface used by the node to sample one physical meter */
class IAcs37800Device
{
public:
  virtual ~IAcs37800Device() = default;
  //! One register burst on the scan thread. Absent for unsupported devices
  virtual std::optional<std::uint32_t> ReadInstantaneous() { return std::nullopt; }
  //! Unfiltered indication with Q16 IRMS. Independent signed power
  virtual Sample ReadSample() = 0;
  virtual const Acs37800DeviceInfo& GetInfo() const = 0;
  virtual const Acs37800Diagnostics& GetDiagnostics() const = 0;
};

/** \brief ROS-independent ACS37800 measurement decoder */
class Acs37800Device : public IAcs37800Device
{
public:
  //! Injectable startup wait, expressed in seconds
  using SleepFunction = std::function<void(double)>;

#ifdef __linux__
  Acs37800Device(std::string device_path, int device_address, const Acs37800Config& config);
#endif
  Acs37800Device(std::unique_ptr<II2cRegisterDevice> transport, const Acs37800Config& config);
  Acs37800Device(std::unique_ptr<II2cRegisterDevice> transport,
                 const Acs37800Config& config,
                 SleepFunction sleep);

  Sample ReadSample() override;
  std::optional<std::uint32_t> ReadInstantaneous() override;
  const Acs37800DeviceInfo& GetInfo() const override { return m_info; }
  const Acs37800Diagnostics& GetDiagnostics() const override { return m_diagnostics; }

private:
  std::uint32_t Read(std::uint8_t address);
  void Check(std::uint8_t address);
  std::uint32_t Trace(std::uint8_t address, MeterTransfer& transfer);
  void VerifyNext();
  std::uint64_t m_scan{};
  std::unique_ptr<II2cRegisterDevice> m_transport;
  Acs37800Config m_config;
  Acs37800DeviceInfo m_info{};
  Acs37800Diagnostics m_diagnostics{};
};

/** \brief Sign-extend an unsigned field of width 1 through 32 bits */
std::int32_t SignExtend(std::uint32_t value, unsigned width);

/** \brief Validate physical ACS37800 scaling configuration */
void ValidateAcs37800Config(const Acs37800Config& config);

//! One 0x2A burst. SI values include installed trim but no field correction
struct Instantaneous
{
  //! Unmodified register, ICODES in high half and VCODES in low half
  std::uint32_t word;
  //! Signed Q15 current and voltage codes
  std::int32_t icodes, vcodes;
  //! Sensor-positive current in A and divided line indication in V
  double amperes, volts;
  //! Inside the specified ±0.84 normalized range, separately per channel
  bool current_valid, voltage_valid;
};

Instantaneous DecodeInstantaneous(std::uint32_t raw, const Acs37800Config& config);

/** \brief Decode unsigned Q0.16 vrms to RMS line volts */
double DecodeRmsVoltage(std::uint32_t raw, const Acs37800Config& config);

//! Preserve all three words when the ambiguous upper half invalidates a scan
struct AmbiguousIrms : public std::runtime_error
{
  explicit AmbiguousIrms(const Sample& value)
    : std::runtime_error("ACS37800 IRMS bit 15 set"), original(value)
  {
  }
  //! Diagnostic words only. Status stays Error
  Sample original;
};

/** \brief Decode nonnegative Q16 IRMS to indicated amperes. Reject bit 15 */
double DecodeRmsCurrent(std::uint32_t raw, const Acs37800Config& config);

/** \brief Decode signed Q1.15 pactive to line watts */
double DecodeActivePower(std::uint32_t raw, const Acs37800Config& config);

/** \brief Return the explicit voltage-divider multiplier */
double Acs37800VoltageMultiplier(const Acs37800Config& config);

/** \brief Extract the live overcurrent flag from register 0x2D */
bool DecodeOvercurrent(std::uint32_t raw);
} // namespace OASIS::PowerMeter
