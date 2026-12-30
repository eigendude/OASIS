/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "power_meter/Acs37800Device.hpp"
#include "power_meter/CurrentCalibration.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>

using OASIS::PowerMeter::Acs37800Config;
using OASIS::PowerMeter::Acs37800Device;
using OASIS::PowerMeter::DecodeActivePower;
using OASIS::PowerMeter::DecodeLegacyRmsCurrent;
using OASIS::PowerMeter::DecodeOvercurrent;
using OASIS::PowerMeter::DecodeRmsCurrent;
using OASIS::PowerMeter::DecodeRmsVoltage;
using OASIS::PowerMeter::II2cRegisterDevice;
using OASIS::PowerMeter::SignExtend;
using OASIS::PowerMeter::Status;
using OASIS::PowerMeter::ValidateAcs37800Config;

namespace
{
class FakeRegisterDevice : public II2cRegisterDevice
{
public:
  std::uint32_t ReadRegister(std::uint8_t address) override
  {
    reads.push_back(address);
    auto script = scripted_reads.find(address);
    if (script != scripted_reads.end() && !script->second.empty())
    {
      const std::uint32_t value = script->second.front();
      script->second.pop_front();
      return value;
    }
    const auto entry = registers.find(address);
    if (entry == registers.end())
      throw std::runtime_error("scripted transport error");
    return entry->second;
  }

  void WriteRegister(std::uint8_t address, std::uint32_t value) override
  {
    writes.emplace_back(address, value);
    if (address == 0x2F && value == 0x4F70656E)
      registers[0x30] = 1U;
    if (!ignore_writes && (!protected_shadow || registers.at(0x30) == 1U))
      registers[address] = value;
  }

  std::map<std::uint8_t, std::uint32_t> registers;
  std::map<std::uint8_t, std::deque<std::uint32_t>> scripted_reads;
  std::vector<std::uint8_t> reads;
  std::vector<std::pair<std::uint8_t, std::uint32_t>> writes;
  bool ignore_writes{false};
  bool protected_shadow{false};
};

Acs37800Config Config()
{
  return {
      .current_sense_range_amps = 30.0,
      .voltage_divider_resistance_ohms = 2000000.0,
      .voltage_sense_resistance_ohms = 8200.0,
      .expected_crs_sns = 4,
  };
}

void NoSleep(double)
{
}

std::uint32_t CurrentConfig(unsigned crs_sns)
{
  return crs_sns << 19U;
}
} // namespace

TEST(Acs37800Device, SignExtendsBoundaries)
{
  EXPECT_EQ(SignExtend(0x0000, 16), 0);
  EXPECT_EQ(SignExtend(0x7FFF, 16), 32767);
  EXPECT_EQ(SignExtend(0x8000, 16), -32768);
  EXPECT_EQ(SignExtend(0xFFFF, 16), -1);
  EXPECT_THROW(SignExtend(0, 0), std::invalid_argument);
}

TEST(Acs37800Device, DecodesRmsAndSignedActivePowerFields)
{
  const Acs37800Config config = Config();
  const double multiplier = 2008200.0 / 8200.0;

  EXPECT_DOUBLE_EQ(DecodeRmsVoltage(0, config), 0.0);
  EXPECT_NEAR(DecodeRmsVoltage(0xFFFFU, config), 0.25 * 1.19 * multiplier * 65535.0 / 65536.0,
              1.0e-12);
  EXPECT_GT(DecodeRmsVoltage(0x8000U, config), 0.0);
  EXPECT_DOUBLE_EQ(DecodeRmsCurrent(0, config), 0.0);
  EXPECT_NEAR(DecodeRmsCurrent(0x40000000U, config), 0.25 * 30.0 * 1.19, 1.0e-12);
  EXPECT_NEAR(DecodeRmsCurrent(0x7FFF0000U, config), 30.0 * 1.19 * 32767.0 / 65536.0, 1.0e-12);
  EXPECT_LT(DecodeLegacyRmsCurrent(0xFFFF0000U, config), 0.0);
  EXPECT_LT(DecodeLegacyRmsCurrent(0x80000000U, config), 0.0);
  EXPECT_EQ(DecodeRmsCurrent(0x40001234U, config), DecodeRmsCurrent(0x40000000U, config));
  EXPECT_DOUBLE_EQ(DecodeActivePower(0, config), 0.0);
  EXPECT_GT(DecodeActivePower(0x00007FFFU, config), 0.0);
  EXPECT_LT(DecodeActivePower(0x00008000U, config), 0.0);
  EXPECT_EQ(DecodeRmsVoltage(0xABCD0001U, config), DecodeRmsVoltage(1U, config));
  EXPECT_EQ(DecodeActivePower(0xABCD0001U, config), DecodeActivePower(1U, config));
}

TEST(Acs37800Device, UsesBipolarReferenceScaleAndRejectsAmbiguousHighBit)
{
  const auto config = Config();
  EXPECT_NEAR(DecodeRmsCurrent(42U << 16, config), 42.0 * 35.7 / 65536, 1e-14);
  EXPECT_NEAR(DecodeRmsCurrent((235U << 16) | 65535, config), 235.0 * 35.7 / 65536, 1e-14);
  EXPECT_THROW(DecodeRmsCurrent(0x80000000U, config), std::runtime_error);
  EXPECT_THROW(DecodeRmsCurrent(0xffffffffU, config), std::runtime_error);
}

TEST(Acs37800Device, ExtractsOnlyLiveFaultBit)
{
  EXPECT_FALSE(DecodeOvercurrent(0));
  EXPECT_TRUE(DecodeOvercurrent(1U << 1U));
  EXPECT_FALSE(DecodeOvercurrent(1U << 2U));
}

TEST(Acs37800Device, RejectsInvalidPhysicalConfiguration)
{
  Acs37800Config config = Config();
  config.current_sense_range_amps = 20.0;
  EXPECT_THROW(ValidateAcs37800Config(config), std::invalid_argument);
  config = Config();
  config.voltage_divider_resistance_ohms = 0.0;
  EXPECT_THROW(ValidateAcs37800Config(config), std::invalid_argument);
  config = Config();
  config.voltage_sense_resistance_ohms = NAN;
  EXPECT_THROW(ValidateAcs37800Config(config), std::invalid_argument);
  config = Config();
  config.expected_crs_sns = 8;
  EXPECT_THROW(ValidateAcs37800Config(config), std::invalid_argument);
  config = Config();
  config.rms_sample_count = 3;
  EXPECT_THROW(ValidateAcs37800Config(config), std::invalid_argument);
  config.rms_sample_count = 1024;
  EXPECT_THROW(ValidateAcs37800Config(config), std::invalid_argument);
  config.rms_sample_count = 4;
  EXPECT_NO_THROW(ValidateAcs37800Config(config));
  config.rms_sample_count = 1023;
  EXPECT_NO_THROW(ValidateAcs37800Config(config));
}

TEST(Acs37800Device, AcceptsExpectedCrsSnsAcrossRegisterFieldRange)
{
  Acs37800Config config = Config();
  for (unsigned crs_sns = 0; crs_sns <= 7; ++crs_sns)
  {
    config.expected_crs_sns = crs_sns;
    EXPECT_NO_THROW(ValidateAcs37800Config(config));
  }
}

TEST(Acs37800Device, CurrentRangeIsIndependentOfExpectedCrsSns)
{
  Acs37800Config config = Config();
  EXPECT_DOUBLE_EQ(config.current_sense_range_amps, 30.0);
  for (unsigned crs_sns = 0; crs_sns <= 7; ++crs_sns)
  {
    config.expected_crs_sns = crs_sns;
    EXPECT_GT(DecodeRmsCurrent(0x40000000U, config), 0.0);
  }
}

TEST(Acs37800Device, ReadsSequentialRegistersAndReturnsPhysicalSample)
{
  auto transport = std::make_unique<FakeRegisterDevice>();
  FakeRegisterDevice* observer = transport.get();
  transport->registers[OASIS::PowerMeter::ACS37800_SHADOW_CURRENT_CONFIG_REGISTER] =
      CurrentConfig(4);
  transport->registers[OASIS::PowerMeter::ACS37800_SHADOW_RMS_CONFIG_REGISTER] = 0;
  transport->registers[OASIS::PowerMeter::ACS37800_RMS_VOLTAGE_CURRENT_REGISTER] = 0x40004000U;
  transport->registers[OASIS::PowerMeter::ACS37800_ACTIVE_POWER_REGISTER] = 0x0000F000U;
  transport->registers[OASIS::PowerMeter::ACS37800_FAULT_STATUS_REGISTER] = 1U << 1U;

  Acs37800Device device(std::move(transport), Config(), NoSleep);
  EXPECT_EQ(device.GetInfo().crs_sns, 4U);
  EXPECT_EQ(device.GetInfo().rms_before, 0U);
  EXPECT_EQ(device.GetInfo().rms_readback,
            (1U << 24U) | (device.GetInfo().rms_sample_count << 14U));
  const auto sample = device.ReadSample();

  EXPECT_GT(sample.voltage, 0.0);
  EXPECT_DOUBLE_EQ(sample.current, 0.25 * 30.0 * 1.19);
  EXPECT_LT(sample.power, 0.0);
  EXPECT_TRUE(sample.overcurrent);
  EXPECT_EQ(sample.status, Status::Ok);
  EXPECT_DOUBLE_EQ(sample.voltage_variance, 0.0);
  EXPECT_EQ(observer->reads, (std::vector<std::uint8_t>{0x1B, 0x1F, 0x1F, 0x20, 0x21, 0x20, 0x2D}));
}

TEST(Acs37800Device, RejectsUnexpectedHardwareCrsSns)
{
  auto transport = std::make_unique<FakeRegisterDevice>();
  transport->registers[OASIS::PowerMeter::ACS37800_SHADOW_CURRENT_CONFIG_REGISTER] =
      CurrentConfig(2);
  try
  {
    Acs37800Device device(std::move(transport), Config(), NoSleep);
    FAIL() << "Expected startup crs_sns mismatch";
  }
  catch (const std::runtime_error& error)
  {
    EXPECT_STREQ(error.what(), "ACS37800 crs_sns is 2, expected 4");
  }
}

TEST(Acs37800Device, PropagatesTransportFailureWithoutStaleSample)
{
  auto transport = std::make_unique<FakeRegisterDevice>();
  transport->registers[OASIS::PowerMeter::ACS37800_SHADOW_CURRENT_CONFIG_REGISTER] =
      CurrentConfig(4);
  transport->registers[OASIS::PowerMeter::ACS37800_SHADOW_RMS_CONFIG_REGISTER] = 0;
  Acs37800Device device(std::move(transport), Config(), NoSleep);
  EXPECT_THROW(device.ReadSample(), std::runtime_error);
}

TEST(Acs37800Device, RetriesMismatchedRmsPairThenAcceptsCoherentSample)
{
  auto transport = std::make_unique<FakeRegisterDevice>();
  FakeRegisterDevice* observer = transport.get();
  transport->registers[OASIS::PowerMeter::ACS37800_SHADOW_CURRENT_CONFIG_REGISTER] =
      CurrentConfig(4);
  transport->registers[OASIS::PowerMeter::ACS37800_SHADOW_RMS_CONFIG_REGISTER] = 0;
  transport->scripted_reads[OASIS::PowerMeter::ACS37800_RMS_VOLTAGE_CURRENT_REGISTER] = {1U, 2U, 3U,
                                                                                         3U};
  transport->registers[OASIS::PowerMeter::ACS37800_ACTIVE_POWER_REGISTER] = 0;
  transport->registers[OASIS::PowerMeter::ACS37800_FAULT_STATUS_REGISTER] = 0;

  Acs37800Device device(std::move(transport), Config(), NoSleep);
  const auto sample = device.ReadSample();
  EXPECT_EQ(sample.raw_voltage_current_register, 3U);
  EXPECT_EQ(std::count(observer->reads.begin(), observer->reads.end(), 0x20), 4);
  EXPECT_EQ(device.GetDiagnostics().coherent_read_attempts, 2U);
  EXPECT_EQ(device.GetDiagnostics().successful_first_attempt_reads, 0U);
  EXPECT_EQ(device.GetDiagnostics().coherence_retries, 1U);
  EXPECT_EQ(device.GetDiagnostics().coherence_retry_exhaustions, 0U);
}

TEST(Acs37800Device, ExhaustsBoundedCoherenceRetriesWithoutReturningStaleData)
{
  auto transport = std::make_unique<FakeRegisterDevice>();
  FakeRegisterDevice* observer = transport.get();
  transport->registers[OASIS::PowerMeter::ACS37800_SHADOW_CURRENT_CONFIG_REGISTER] =
      CurrentConfig(4);
  transport->registers[OASIS::PowerMeter::ACS37800_SHADOW_RMS_CONFIG_REGISTER] = 0;
  transport->scripted_reads[OASIS::PowerMeter::ACS37800_RMS_VOLTAGE_CURRENT_REGISTER] = {
      1U, 2U, 3U, 4U, 5U, 6U};
  transport->registers[OASIS::PowerMeter::ACS37800_ACTIVE_POWER_REGISTER] = 0;

  Acs37800Device device(std::move(transport), Config(), NoSleep);
  EXPECT_THROW(device.ReadSample(), std::runtime_error);
  EXPECT_EQ(std::count(observer->reads.begin(), observer->reads.end(), 0x20), 6);
  EXPECT_EQ(std::count(observer->reads.begin(), observer->reads.end(), 0x21), 3);
  EXPECT_EQ(device.GetDiagnostics().coherent_read_attempts, 3U);
  EXPECT_EQ(device.GetDiagnostics().coherence_retries, 3U);
  EXPECT_EQ(device.GetDiagnostics().coherence_retry_exhaustions, 1U);
}

TEST(Acs37800Device, ChangesProtectedVolatileCountAndClearsAccessCode)
{
  auto transport = std::make_unique<FakeRegisterDevice>();
  auto* observer = transport.get();
  observer->registers = {{0x1B, CurrentConfig(4)}, {0x1F, 0x01FFC1FF}, {0x30, 0}};
  observer->protected_shadow = true;
  auto config = Config();
  config.rms_sample_count = 491;
  Acs37800Device device(std::move(transport), config, NoSleep);
  EXPECT_EQ(device.GetInfo().rms_sample_count, 491U);
  EXPECT_EQ(observer->registers.at(0x30), 1U);
  const std::uint32_t desired = 0x010001FF | (491U << 14U);
  const std::vector<std::pair<std::uint8_t, std::uint32_t>> expected{
      {0x1F, desired}, {0x2F, 0x4F70656E}, {0x1F, desired}, {0x2F, 0}};
  EXPECT_EQ(observer->writes, expected);
  EXPECT_EQ(observer->reads.back(), 0x1F);
}

TEST(Acs37800Device, RejectsFixedRmsConfigurationReadbackMismatch)
{
  auto transport = std::make_unique<FakeRegisterDevice>();
  transport->registers[OASIS::PowerMeter::ACS37800_SHADOW_CURRENT_CONFIG_REGISTER] =
      CurrentConfig(4);
  transport->registers[OASIS::PowerMeter::ACS37800_SHADOW_RMS_CONFIG_REGISTER] = 0;
  transport->registers[0x30] = 0;
  transport->ignore_writes = true;
  EXPECT_THROW(Acs37800Device(std::move(transport), Config(), NoSleep), std::runtime_error);
}

TEST(Acs37800Device, PreservesUnrelatedRmsConfigFieldsAndWaitsForTwoWindows)
{
  auto transport = std::make_unique<FakeRegisterDevice>();
  FakeRegisterDevice* observer = transport.get();
  transport->registers[OASIS::PowerMeter::ACS37800_SHADOW_CURRENT_CONFIG_REGISTER] =
      CurrentConfig(4);
  constexpr std::uint32_t unrelated_fields = 0x02003555U;
  transport->registers[OASIS::PowerMeter::ACS37800_SHADOW_RMS_CONFIG_REGISTER] = unrelated_fields;
  double slept_seconds = 0.0;

  Acs37800Device device(std::move(transport), Config(),
                        [&slept_seconds](double seconds) { slept_seconds = seconds; });

  ASSERT_EQ(observer->writes.size(), 1U);
  const std::uint32_t changed_mask = (0x3FFU << 14U) | (1U << 24U);
  EXPECT_EQ(observer->writes.front().second & ~changed_mask, unrelated_fields & ~changed_mask);
  EXPECT_EQ(observer->writes.front().second & changed_mask, (0x3FFU << 14U) | (1U << 24U));
  EXPECT_DOUBLE_EQ(slept_seconds, 2.0 * 1023.0 / 32000.0);
}

TEST(Acs37800Device, RejectsAmbiguousRmsCurrentAndPreservesWords)
{
  auto transport = std::make_unique<FakeRegisterDevice>();
  transport->registers[OASIS::PowerMeter::ACS37800_SHADOW_CURRENT_CONFIG_REGISTER] =
      CurrentConfig(4);
  transport->registers[OASIS::PowerMeter::ACS37800_SHADOW_RMS_CONFIG_REGISTER] = 0;
  transport->registers[OASIS::PowerMeter::ACS37800_RMS_VOLTAGE_CURRENT_REGISTER] = 0xFFFF0000U;
  transport->registers[OASIS::PowerMeter::ACS37800_ACTIVE_POWER_REGISTER] = 0x12345678U;
  transport->registers[OASIS::PowerMeter::ACS37800_FAULT_STATUS_REGISTER] = 6U;
  Acs37800Device device(std::move(transport), Config(), NoSleep);
  try
  {
    device.ReadSample();
    FAIL() << "high bit must invalidate the scan";
  }
  catch (const OASIS::PowerMeter::AmbiguousIrms& e)
  {
    EXPECT_EQ(e.original.raw_voltage_current_register, 0xffff0000U);
    EXPECT_EQ(e.original.raw_power_register, 0x12345678U);
    EXPECT_EQ(e.original.raw_fault_register, 6U);
    EXPECT_TRUE(e.original.overcurrent);
    EXPECT_EQ(e.original.status, Status::Error);
  }
}

TEST(Acs37800Device, MatchesThirtyAmpRegisterScales)
{
  auto config = Config();
  EXPECT_NEAR(DecodeActivePower(0xFFFF0001U, config), 0.079596282215, 1e-12);
  EXPECT_NEAR(DecodeActivePower(0x0000FFFFU, config), -0.079596282215, 1e-12);
  EXPECT_NEAR(DecodeActivePower(0x7FFF, config), 2608.13137933, 1e-8);
  EXPECT_NEAR(DecodeActivePower(0x8000, config), -2608.21097561, 1e-8);
  EXPECT_NEAR(DecodeRmsVoltage(0xFFFF0001U, config), 0.001111732111, 1e-12);
  EXPECT_NEAR(DecodeLegacyRmsCurrent(0x0001FFFFU, config), 0.001089477539, 1e-12);
  EXPECT_NEAR(DecodeLegacyRmsCurrent(178U << 16U, config) / 3, 0.064642333984, 1e-12);
  EXPECT_NEAR(DecodeLegacyRmsCurrent(179U << 16U, config) / 3, 0.065005493164, 1e-12);
  config.current_sense_range_amps = 15;
  EXPECT_NEAR(DecodeActivePower(2, config), 0.079596282215, 1e-12);
}

TEST(Acs37800Device, PassiveStartupAndSignedBurst)
{
  auto cfg = Config();
  cfg.verify_only = true;
  auto bus = std::make_unique<FakeRegisterDevice>();
  auto* p = bus.get();
  p->registers = {{0x1B, 0x0023e01f}, {0x0B, 0x0023e01f}, {0x1F, 0x01ffc1ff}, {0x2A, 0xff9c0002}};
  Acs37800Device device(std::move(bus), cfg, NoSleep);
  EXPECT_EQ(device.GetInfo().stored_trim, 0x0023e01fU);
  const auto x = OASIS::PowerMeter::DecodeInstantaneous(device.ReadInstantaneous().value(), cfg);
  EXPECT_EQ(p->reads.back(), 0x2A);
  EXPECT_TRUE(p->writes.empty());
  EXPECT_EQ(x.word, 0xff9c0002U);
  EXPECT_EQ(x.icodes, -100);
  EXPECT_EQ(x.vcodes, 2);
  EXPECT_TRUE(x.current_valid && x.voltage_valid);
  EXPECT_NEAR(x.amperes, -100 * 1.19 * 30 / 32768, 1e-12);
  EXPECT_NEAR(x.volts, 4 * DecodeRmsVoltage(1, cfg), 1e-12);
  auto y = OASIS::PowerMeter::DecodeInstantaneous(0x7fff8000, cfg);
  EXPECT_FALSE(y.current_valid);
  EXPECT_FALSE(y.voltage_valid);
  EXPECT_LT(y.volts, 0);
  EXPECT_GT(y.amperes, 0);
}

TEST(Acs37800Device, PassiveStartupRejectsWrongWindow)
{
  auto cfg = Config();
  cfg.verify_only = true;
  auto bus = std::make_unique<FakeRegisterDevice>();
  bus->registers = {{0x1B, 0x00245015}, {0x0B, 0x00245015}, {0x1F, 0}};
  EXPECT_THROW(Acs37800Device(std::move(bus), cfg, NoSleep), std::runtime_error);
}

TEST(Acs37800Device, SeparatesSharedCalibrationErrorAndChecksApplicability)
{
  using namespace OASIS::PowerMeter;
  CurrentCalibration f;
  f.revision = "fixture";
  f.sensor = "a";
  f.configuration = std::string(64, 'a');
  f.source = std::string(64, 'b');
  f.holdout = std::string(64, 'c');
  f.start_ns = 1;
  f.end_ns = 20;
  f.polarity = -1;
  f.current = {-0.45, 0.45};
  f.temperature = {290, 310};
  f.supply = {3.2, 3.4};
  f.reference_k = 300;
  f.reference_v = 3.3;
  f.coefficients = {0.1, 1.1, 0.002, 0.01};
  f.covariance[0][0] = 1e-6;
  auto raw = DecodeInstantaneous(0x00a00000, Config());
  CurrentObservation o{f.sensor, f.configuration, 5, 301, 3.35, raw};
  o.covariance[0][0] = 4e-6;
  auto x = CorrectCurrent(f, o);
  ASSERT_EQ(x.status, CalibrationStatus::Valid);
  EXPECT_NEAR(x.amperes, -(raw.amperes - 0.1025) / 1.1, 1e-12);
  EXPECT_NEAR(x.shared, 1e-6 / 1.21, 1e-16);
  EXPECT_NEAR(x.measurement, 4e-6 / 1.21, 1e-16);
  f.polarity = 1;
  auto y = CorrectCurrent(f, o);
  EXPECT_DOUBLE_EQ(y.amperes, -x.amperes);
  EXPECT_NEAR(*SampleRms(std::array{x, y}), y.amperes, 1e-12);
  f.covariance[0][1] = f.covariance[1][0] = 2e-6;
  EXPECT_EQ(CorrectCurrent(f, o).status, CalibrationStatus::Invalid);
  f.covariance = {};
  o.temperature_k = 312;
  EXPECT_EQ(CorrectCurrent(f, o).status, CalibrationStatus::Outside);
  o.temperature_k = 299;
  o.supply_v = 3.7;
  EXPECT_EQ(CorrectCurrent(f, o).status, CalibrationStatus::Outside);
  o.supply_v = 3.3;
  o.utc_ns = 20;
  EXPECT_EQ(CorrectCurrent(f, o).status, CalibrationStatus::Stale);
  o.utc_ns = 19;
  o.sensor = "b";
  EXPECT_EQ(CorrectCurrent(f, o).status, CalibrationStatus::Stale);
  o.sensor = "a";
  o.sample = DecodeInstantaneous(0x80000000, Config());
  EXPECT_EQ(CorrectCurrent(f, o).status, CalibrationStatus::Saturated);
  o.sample.reset();
  EXPECT_EQ(CorrectCurrent(f, o).status, CalibrationStatus::Missing);
  EXPECT_FALSE(SampleRms(std::array{x, CorrectCurrent(f, o)}));
}
