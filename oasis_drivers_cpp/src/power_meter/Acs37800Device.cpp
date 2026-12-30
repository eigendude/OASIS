/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "Acs37800Device.hpp"

#include <chrono>
#include <cmath>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <utility>

using OASIS::PowerMeter::Acs37800Config;
using OASIS::PowerMeter::Acs37800Device;

namespace
{
// ACS37800-DS Rev. 4, Electrical Characteristics: differential voltage input
// range is -250 mV through +250 mV
constexpr double VOLTAGE_INPUT_FULL_SCALE_VOLTS = 0.250;

// RMS outputs use normalized fixed-point values. A normalized magnitude of
// 0.84 corresponds to the physical ADC limit, hence the datasheet's 1.19
// conversion factor (1 / 0.84, rounded as documented)
constexpr double RMS_PHYSICAL_SCALE = 1.19;
// Table 20, PACTIVE is signed Q15 with MaxPow at 0.704, not unity
constexpr double ACTIVE_POWER_SCALE = 1.42;
constexpr double Q16_SCALE = 65536.0;
constexpr double Q15_SCALE = 32768.0;
constexpr double METROLOGY_SAMPLE_RATE_HZ = 32000.0;

// ACS37800-DS Rev. 4, Register 0x1B: crs_sns occupies bits 21:19
constexpr std::uint32_t CRS_SNS_MASK = 0x7U;
constexpr unsigned CRS_SNS_SHIFT = 19;

// Register 0x1F: n is bits 23:14 and bypass_n_en is bit 24
constexpr unsigned RMS_N_SHIFT = 14;
constexpr std::uint32_t RMS_N_MASK = 0x3FFU;
constexpr std::uint32_t BYPASS_N_EN_MASK = 1U << 24U;
constexpr unsigned MAX_COHERENCE_ATTEMPTS = 3;

// ACS37800-DS Rev. 4, Register 0x2D: faultout is bit 1
constexpr std::uint32_t FAULTOUT_MASK = 1U << 1U;

double VoltageMultiplier(const Acs37800Config& config)
{
  // ACS37800-DS Rev. 4, Figures 17 and 18:
  // VLINE / VIN = (sum(RISO) + RSENSE) / RSENSE
  return (config.voltage_divider_resistance_ohms + config.voltage_sense_resistance_ohms) /
         config.voltage_sense_resistance_ohms;
}
} // namespace

std::int32_t OASIS::PowerMeter::SignExtend(std::uint32_t value, unsigned width)
{
  if (width == 0 || width > 32)
    throw std::invalid_argument("signed field width must be in [1, 32]");
  if (width == 32)
    return static_cast<std::int32_t>(value);

  const std::uint32_t field_mask = (1U << width) - 1U;
  const std::uint32_t sign_bit = 1U << (width - 1U);
  value &= field_mask;
  return static_cast<std::int32_t>((value ^ sign_bit) - sign_bit);
}

void OASIS::PowerMeter::ValidateAcs37800Config(const Acs37800Config& config)
{
  if (!std::isfinite(config.current_sense_range_amps) ||
      (config.current_sense_range_amps != 15.0 && config.current_sense_range_amps != 30.0 &&
       config.current_sense_range_amps != 90.0))
  {
    throw std::invalid_argument("current_sense_range_amps must be 15, 30, or 90");
  }
  if (!std::isfinite(config.voltage_divider_resistance_ohms) ||
      config.voltage_divider_resistance_ohms <= 0.0)
  {
    throw std::invalid_argument("voltage_divider_resistance_ohms must be finite and positive");
  }
  if (!std::isfinite(config.voltage_sense_resistance_ohms) ||
      config.voltage_sense_resistance_ohms <= 0.0)
  {
    throw std::invalid_argument("voltage_sense_resistance_ohms must be finite and positive");
  }
  if (config.expected_crs_sns > CRS_SNS_MASK)
    throw std::invalid_argument("expected_crs_sns must be in [0, 7]");
  if (config.rms_sample_count < 4 || config.rms_sample_count > RMS_N_MASK)
    throw std::invalid_argument("rms_sample_count must be in [4, 1023]");
}

double OASIS::PowerMeter::Acs37800VoltageMultiplier(const Acs37800Config& config)
{
  ValidateAcs37800Config(config);
  return VoltageMultiplier(config);
}

OASIS::PowerMeter::Instantaneous OASIS::PowerMeter::DecodeInstantaneous(
    std::uint32_t raw, const Acs37800Config& config)
{
  ValidateAcs37800Config(config);
  // Tables 25 and 26. Both channels are signed Q15, unlike VRMS
  const auto i = SignExtend(raw >> 16, 16);
  const auto v = SignExtend(raw, 16);
  constexpr double limit = 0.84 * Q15_SCALE;
  return {raw,
          i,
          v,
          i / Q15_SCALE * config.current_sense_range_amps * RMS_PHYSICAL_SCALE,
          v / Q15_SCALE * VOLTAGE_INPUT_FULL_SCALE_VOLTS * RMS_PHYSICAL_SCALE *
              VoltageMultiplier(config),
          std::abs(i) <= limit,
          std::abs(v) <= limit};
}

double OASIS::PowerMeter::DecodeRmsVoltage(std::uint32_t raw, const Acs37800Config& config)
{
  ValidateAcs37800Config(config);
  const std::uint16_t field = static_cast<std::uint16_t>(raw & 0xFFFFU);
  return static_cast<double>(field) / Q16_SCALE * VOLTAGE_INPUT_FULL_SCALE_VOLTS *
         RMS_PHYSICAL_SCALE * VoltageMultiplier(config);
}

double OASIS::PowerMeter::DecodeRmsCurrent(std::uint32_t raw, const Acs37800Config& config)
{
  ValidateAcs37800Config(config);
  // Independent low-current DC reversals support Table 19's 16 fractional
  // bits. The high-bit region remains outside that evidence.
  const auto field = static_cast<std::uint16_t>(raw >> 16U);
  if (field & 0x8000U)
    throw AmbiguousIrms(Sample{raw});
  return field / Q16_SCALE * config.current_sense_range_amps * RMS_PHYSICAL_SCALE;
}

double OASIS::PowerMeter::DecodeActivePower(std::uint32_t raw, const Acs37800Config& config)
{
  ValidateAcs37800Config(config);
  const std::int32_t field = SignExtend(raw & 0xFFFFU, 16);
  return static_cast<double>(field) / Q15_SCALE * VOLTAGE_INPUT_FULL_SCALE_VOLTS *
         config.current_sense_range_amps * ACTIVE_POWER_SCALE * VoltageMultiplier(config);
}

bool OASIS::PowerMeter::DecodeOvercurrent(std::uint32_t raw)
{
  return (raw & FAULTOUT_MASK) != 0U;
}

Acs37800Device::Acs37800Device(std::unique_ptr<II2cRegisterDevice> transport,
                               const Acs37800Config& config)
  : Acs37800Device(std::move(transport),
                   config,
                   [](double seconds)
                   { std::this_thread::sleep_for(std::chrono::duration<double>(seconds)); })
{
}

Acs37800Device::Acs37800Device(std::unique_ptr<II2cRegisterDevice> transport,
                               const Acs37800Config& config,
                               SleepFunction sleep)
  : m_transport(std::move(transport)), m_config(config)
{
  if (!m_transport)
    throw std::invalid_argument("ACS37800 register transport must not be null");
  if (!sleep)
    throw std::invalid_argument("ACS37800 startup sleep function must not be empty");
  ValidateAcs37800Config(m_config);

  if (!config.expected_bank)
    throw std::invalid_argument("Missing locked ACS37800 expected bank 0x0B..0x0F");
  // DS Rev. 4 p. 31. A manifest contains data bits only. Even a
  // matching readback must never enroll a corrected or invalid word.
  for (const auto word : *config.expected_bank)
    if (word >> 26)
      throw std::invalid_argument("Expected 26-bit ACS37800 data without ECC or reserved bits");
  m_info.bank = *config.expected_bank;
  m_info.crs_sns = (m_info.bank[0] >> CRS_SNS_SHIFT) & CRS_SNS_MASK;
  m_info.voltage_multiplier = VoltageMultiplier(config);
  m_info.bypass_n_en = (m_info.bank[4] & BYPASS_N_EN_MASK) != 0;
  m_info.rms_sample_count = (m_info.bank[4] >> RMS_N_SHIFT) & RMS_N_MASK;
  if (m_info.crs_sns != config.expected_crs_sns)
    throw std::invalid_argument("Installation crs_sns " + std::to_string(m_info.crs_sns) +
                                ", expected " + std::to_string(config.expected_crs_sns));
  if (!m_info.bypass_n_en || m_info.rms_sample_count != config.rms_sample_count)
    throw std::invalid_argument(
        "Locked installation window (fixed=" + std::to_string(m_info.bypass_n_en) +
        ", n=" + std::to_string(m_info.rms_sample_count) +
        ") cannot supply fixed n=" + std::to_string(config.rms_sample_count));
  m_info.rms_window_milliseconds = m_info.rms_sample_count * 1000.0 / METROLOGY_SAMPLE_RATE_HZ;

  Check(0x30);
  for (unsigned base : {0x0B, 0x1B})
    for (unsigned i = 0; i < m_info.bank.size(); ++i)
      Check(base + i);
  Check(0x30);
  m_info.transfers = 0;

  // ACS37800-DS Rev. 4 requires 2*n samples before the first fixed-n result is
  // usable. Wait locally so the node cannot publish startup pipeline contents
  sleep(2.0 * static_cast<double>(m_info.rms_sample_count) / METROLOGY_SAMPLE_RATE_HZ);
  m_info.valid = true;
}

std::uint32_t Acs37800Device::Read(std::uint8_t address)
{
  try
  {
    return m_transport->ReadRegister(address);
  }
  catch (const std::exception& error)
  {
    // A lost transaction can hide power loss, even with identical trim
    m_info.valid = false;
    std::ostringstream message;
    message << "ACS37800 read 0x" << std::hex << unsigned(address)
            << " failed, epoch invalid: " << error.what();
    throw std::runtime_error(message.str());
  }
}

std::uint32_t Acs37800Device::Trace(std::uint8_t address, MeterTransfer& transfer)
{
  const auto now = []
  {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
  };
  transfer = {address, 0, now()};
  try
  {
    transfer.word = Read(address);
    transfer.success = true;
  }
  catch (...)
  {
    transfer.end_ns = now();
    throw;
  }
  transfer.end_ns = now();
  return transfer.word;
}

void Acs37800Device::Check(std::uint8_t address)
{
  const auto expected = address == 0x30 ? 0U : m_info.bank[(address & 15U) - 11U];
  std::uint32_t value;
  try
  {
    auto& transfer =
        m_info.valid ? m_info.scan.at(m_info.transfers++) : m_info.startup.at(m_info.transfers++);
    value = Trace(address, transfer);
  }
  catch (const std::exception& error)
  {
    std::ostringstream message;
    message << error.what() << ", expected " << (address == 0x30 ? "locked bit 0 = " : "") << "0x"
            << std::hex << expected;
    throw std::runtime_error(message.str());
  }
  const auto ecc = address < 0x10 ? (value >> 26) & 3U : 0U;
  if (ecc || (address == 0x30 ? value & 1U : value) != expected)
  {
    m_info.valid = false;
    std::ostringstream message;
    message << "ACS37800 register 0x" << std::hex << unsigned(address) << " observed 0x" << value
            << ", expected "
            << (address == 0x30 ? "customer access bit 0 clear, mask 0x1, value " : "") << "0x"
            << expected;
    if (ecc)
      message << ", EEPROM ECC " << ecc << ", expected 0";
    message << ". Verify locked installation hardware before restart";
    throw std::runtime_error(message.str());
  }
}

void Acs37800Device::VerifyNext()
{
  if (!m_info.valid)
    throw std::runtime_error("ACS37800 epoch revoked, locked inspection required");
  // One read per scan. The lock check closes one sweep and opens the
  // next. A transparent power cycle between reads cannot be excluded.
  constexpr std::array<std::uint8_t, 11> order{0x30, 0x1B, 0x1F, 0x1C, 0x1D, 0x1E,
                                               0x0B, 0x0F, 0x0C, 0x0D, 0x0E};
  const auto index = m_scan++ % order.size();
  Check(order[index]);
  if (!index && m_scan > 1)
    m_info.verified_scan = m_scan;
}

std::optional<std::uint32_t> Acs37800Device::ReadInstantaneous()
{
  if (!m_info.valid)
    return std::nullopt;
  return Read(ACS37800_INSTANTANEOUS_VOLTAGE_CURRENT_REGISTER);
}

OASIS::PowerMeter::Sample Acs37800Device::ReadSample()
{
  m_info.transfers = 0;
  VerifyNext();
  const auto read = [this](std::uint8_t address)
  { return Trace(address, m_info.scan.at(m_info.transfers++)); };
  // No result-ready flag, window counter, or multi-register snapshot is
  // documented. Bracketing pactive with RMS reads reduces the chance of
  // combining visibly different windows, but equal quantized RMS values do
  // not prove that all fields came from one metrology window
  std::uint32_t voltage_current = 0;
  std::uint32_t power = 0;
  bool coherent = false;
  for (unsigned attempt = 0; attempt < MAX_COHERENCE_ATTEMPTS; ++attempt)
  {
    ++m_diagnostics.coherent_read_attempts;
    const std::uint32_t before = read(ACS37800_RMS_VOLTAGE_CURRENT_REGISTER);
    power = read(ACS37800_ACTIVE_POWER_REGISTER);
    const std::uint32_t after = read(ACS37800_RMS_VOLTAGE_CURRENT_REGISTER);
    if (before == after)
    {
      voltage_current = after;
      coherent = true;
      if (attempt == 0)
        ++m_diagnostics.successful_first_attempt_reads;
      break;
    }
    ++m_diagnostics.coherence_retries;
  }
  if (!coherent)
  {
    ++m_diagnostics.coherence_retry_exhaustions;
    throw std::runtime_error("ACS37800 coherence retries exhausted");
  }
  const std::uint32_t fault = read(ACS37800_FAULT_STATUS_REGISTER);

  Sample sample;
  sample.raw_voltage_current_register = voltage_current;
  sample.raw_power_register = power;
  sample.raw_fault_register = fault;
  sample.overcurrent = DecodeOvercurrent(fault);
  sample.voltage = DecodeRmsVoltage(voltage_current, m_config);
  if (voltage_current & 0x80000000U)
    throw AmbiguousIrms(sample);
  sample.current = DecodeRmsCurrent(voltage_current, m_config);
  sample.power = DecodeActivePower(power, m_config);

  // OASIS scalar sensor messages use zero to represent unknown variance. The
  // ACS37800 accuracy limits are not a per-sample statistical covariance
  sample.voltage_variance = 0.0;
  sample.current_variance = 0.0;
  sample.power_variance = 0.0;
  sample.status = Status::Ok;
  return sample;
}
