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

  // Any configuration write is a compile error on this read-only transport
  FakeRegisterDevice()
  {
    registers = {{0x30, 0},       {0x0B, 0x23e01f}, {0x0C, 0x1fe0000},
                 {0x0D, 0x8c000}, {0x0E, 0x82000},  {0x0F, 0x1ffc1ff}};
    for (int n = 11; n <= 15; ++n)
      registers[n + 16] = registers.at(n);
  }
  std::map<std::uint8_t, std::uint32_t> registers;
  std::map<std::uint8_t, std::deque<std::uint32_t>> scripted_reads;
  std::vector<std::uint8_t> reads;
};

Acs37800Config Config()
{
  return {
      .current_sense_range_amps = 30.0,
      .voltage_divider_resistance_ohms = 2000000.0,
      .voltage_sense_resistance_ohms = 8200.0,
      .expected_crs_sns = 4,
      .expected_bank = std::array{0x23e01fU, 0x1fe0000U, 0x8c000U, 0x82000U, 0x1ffc1ffU},
  };
}

void NoSleep(double)
{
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
  transport->registers[OASIS::PowerMeter::ACS37800_RMS_VOLTAGE_CURRENT_REGISTER] = 0x40004000U;
  transport->registers[OASIS::PowerMeter::ACS37800_ACTIVE_POWER_REGISTER] = 0x0000F000U;
  transport->registers[OASIS::PowerMeter::ACS37800_FAULT_STATUS_REGISTER] = 1U << 1U;

  Acs37800Device device(std::move(transport), Config(), NoSleep);
  EXPECT_EQ(device.GetInfo().crs_sns, 4U);
  const auto sample = device.ReadSample();

  EXPECT_GT(sample.voltage, 0.0);
  EXPECT_DOUBLE_EQ(sample.current, 0.25 * 30.0 * 1.19);
  EXPECT_LT(sample.power, 0.0);
  EXPECT_TRUE(sample.overcurrent);
  EXPECT_EQ(sample.status, Status::Ok);
  EXPECT_DOUBLE_EQ(sample.voltage_variance, 0.0);
  EXPECT_EQ(observer->reads, (std::vector<std::uint8_t>{0x30, 11, 12, 13, 14, 15, 27, 28, 29, 30,
                                                        31, 0x30, 0x30, 0x20, 0x21, 0x20, 0x2D}));
}

TEST(Acs37800Device, PropagatesTransportFailureWithoutStaleSample)
{
  auto transport = std::make_unique<FakeRegisterDevice>();
  Acs37800Device device(std::move(transport), Config(), NoSleep);
  EXPECT_THROW(device.ReadSample(), std::runtime_error);
}

TEST(Acs37800Device, RetriesMismatchedRmsPairThenAcceptsCoherentSample)
{
  auto transport = std::make_unique<FakeRegisterDevice>();
  FakeRegisterDevice* observer = transport.get();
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

TEST(Acs37800Device, RejectsAmbiguousRmsCurrentAndPreservesWords)
{
  auto transport = std::make_unique<FakeRegisterDevice>();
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
  config.current_sense_range_amps = 15;
  EXPECT_NEAR(DecodeActivePower(2, config), 0.079596282215, 1e-12);
}

TEST(Acs37800Device, PassiveStartupAndSignedBurst)
{
  auto cfg = Config();
  auto bus = std::make_unique<FakeRegisterDevice>();
  auto* p = bus.get();
  p->registers[0x2A] = 0xff9c0002;
  Acs37800Device device(std::move(bus), cfg, NoSleep);
  EXPECT_EQ(device.GetInfo().bank[0], 0x0023e01fU);
  const auto x = OASIS::PowerMeter::DecodeInstantaneous(device.ReadInstantaneous().value(), cfg);
  EXPECT_EQ(p->reads.back(), 0x2A);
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
  auto bus = std::make_unique<FakeRegisterDevice>();
  bus->registers[0x1F] = 0;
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

TEST(Acs37800Device, LockedFactoryNeverWrites)
{
  auto bus = std::make_unique<FakeRegisterDevice>();
  auto* p = bus.get();
  double delay = 0;
  Acs37800Device device(std::move(bus), Config(), [&](double s) { delay = s; });
  EXPECT_DOUBLE_EQ(delay, 2 * 1023.0 / 32000);
  EXPECT_TRUE(device.GetInfo().valid);
  EXPECT_EQ(p->reads.front(), 0x30);
  EXPECT_EQ(p->reads.back(), 0x30);
  EXPECT_EQ(p->reads.size(), 12);
}

TEST(Acs37800Device, RequiresCompleteIndependentReadbacksAndLockedBrackets)
{
  for (int address : {11, 12, 13, 14, 15, 27, 28, 29, 30, 31, 48})
    for (bool missing : {false, true})
    {
      auto bus = std::make_unique<FakeRegisterDevice>();
      if (missing)
        bus->registers.erase(address);
      else
        bus->registers[address] ^= 1;
      EXPECT_THROW(Acs37800Device(std::move(bus), Config(), NoSleep), std::runtime_error);
    }
  auto bus = std::make_unique<FakeRegisterDevice>();
  bus->scripted_reads[0x30] = {0, 1};
  EXPECT_THROW(Acs37800Device(std::move(bus), Config(), NoSleep), std::runtime_error);
  auto cfg = Config();
  cfg.rms_sample_count = 491;
  EXPECT_THROW(Acs37800Device(std::make_unique<FakeRegisterDevice>(), cfg, NoSleep),
               std::invalid_argument);
  cfg.expected_bank.reset();
  EXPECT_THROW(Acs37800Device(std::make_unique<FakeRegisterDevice>(), cfg, NoSleep),
               std::invalid_argument);
}

TEST(Acs37800Device, RevokesOnlyAffectedBoardEvenAfterApparentRecovery)
{
  for (int bad : {0, 1})
    for (int address : {0x30, 0x0B, 0x1C, 0x1F, 0x20, 0x2A})
    {
      std::unique_ptr<Acs37800Device> boards[2];
      FakeRegisterDevice* p = nullptr;
      for (int i : {0, 1})
      {
        auto cfg = Config();
        auto bus = std::make_unique<FakeRegisterDevice>();
        if (i)
        {
          (*cfg.expected_bank)[0] = bus->registers[11] = bus->registers[27] = 0x245015;
          (*cfg.expected_bank)[1] = bus->registers[12] = bus->registers[28] = 0;
        }
        for (int reg : {0x20, 0x21, 0x2A, 0x2D})
          bus->registers[reg] = 0;
        if (i == bad)
          p = bus.get();
        boards[i] = std::make_unique<Acs37800Device>(std::move(bus), cfg, NoSleep);
      }
      auto& d = *boards[bad];
      for (int i = 0; i < 12; ++i)
        d.ReadSample();
      EXPECT_EQ(d.GetInfo().verified_scan, 12);
      const auto saved = p->registers;
      if (address == 0x20 || address == 0x2A)
        p->registers.erase(address);
      else
        p->registers[address] ^= 1;
      if (address == 0x2A)
        EXPECT_THROW(d.ReadInstantaneous(), std::runtime_error);
      else
        EXPECT_THROW(
            {
              for (int i = 0; i < 11; ++i)
                d.ReadSample();
            },
            std::runtime_error);
      p->registers = saved;
      EXPECT_FALSE(d.GetInfo().valid);
      EXPECT_THROW(d.ReadSample(), std::runtime_error);
      EXPECT_FALSE(d.ReadInstantaneous());
      EXPECT_EQ(boards[1 - bad]->ReadSample().status, Status::Ok);
    }
}

TEST(Acs37800Device, ExhaustiveFieldAndAlarmIndependence)
{
  using namespace OASIS::PowerMeter;
  for (double range : {15., 30., 90.})
  {
    auto cfg = Config();
    cfg.current_sense_range_amps = range;
    auto bus = std::make_unique<FakeRegisterDevice>();
    auto* p = bus.get();
    Acs37800Device d(std::move(bus), cfg, NoSleep);
    const double mult = 2008200.0 / 8200;
    for (unsigned code = 0; code < 65536; ++code)
    {
      const std::uint32_t word = (code << 16) | code;
      const auto native = static_cast<std::int16_t>(code) / 32768.;
      const auto instant = DecodeInstantaneous(word, cfg);
      ASSERT_EQ(instant.amperes, native * range * 1.19);
      ASSERT_EQ(instant.volts, native * 0.25 * 1.19 * mult);
      ASSERT_EQ(DecodeActivePower(word, cfg), native * 0.25 * range * 1.42 * mult);
      ASSERT_EQ(DecodeRmsVoltage(word, cfg), code / 65536. * 0.25 * 1.19 * mult);
      p->registers[0x20] = p->registers[0x21] = word;
      for (unsigned fault : {0U, 6U})
      {
        p->registers[0x2D] = fault;
        Sample sample;
        try
        {
          sample = d.ReadSample();
          ASSERT_LT(code, 32768U);
          ASSERT_EQ(sample.current, code / 65536. * range * 1.19);
        }
        catch (const AmbiguousIrms& e)
        {
          ASSERT_GE(code, 32768U);
          sample = e.original;
          ASSERT_EQ(sample.status, Status::Error);
        }
        ASSERT_EQ(sample.raw_voltage_current_register, word);
        ASSERT_EQ(sample.raw_power_register, word);
        ASSERT_EQ(sample.raw_fault_register, fault);
        ASSERT_EQ(sample.overcurrent, fault != 0);
      }
      p->reads.clear();
    }
  }
}

TEST(Acs37800Device, OnlyExactInstallationBankIsAccepted)
{
  // These are mutually exclusive installation manifests. The second one
  // exists only in this test fixture until independently commissioned.
  for (const auto expected : {0x0023e01fU, 0x0023e021U})
    for (const auto eeprom : {0x0023e01fU, 0x0023e021U})
      for (const auto active : {0x0023e01fU, 0x0023e021U})
      {
        auto bus = std::make_unique<FakeRegisterDevice>();
        bus->registers[0x0B] = eeprom;
        bus->registers[0x1B] = active;
        auto config = Config();
        config.expected_bank.value()[0] = expected;
        if (expected == eeprom && expected == active)
        {
          Acs37800Device device(std::move(bus), config, NoSleep);
          EXPECT_TRUE(device.GetInfo().valid);
          EXPECT_EQ(device.GetInfo().bank[0], expected);
        }
        else
          EXPECT_THROW(Acs37800Device(std::move(bus), config, NoSleep), std::runtime_error);
      }
}

TEST(Acs37800Device, EccCannotBeEnrolledOrIgnored)
{
  for (unsigned index = 0; index < 5; ++index)
    for (unsigned ecc : {1U, 2U, 3U})
    {
      auto config = Config();
      auto bus = std::make_unique<FakeRegisterDevice>();
      bus->registers[0x0B + index] |= ecc << 26;
      bus->registers[0x1B + index] |= ecc << 26;
      config.expected_bank.value()[index] |= ecc << 26;
      EXPECT_THROW(Acs37800Device(std::move(bus), config, NoSleep), std::invalid_argument);
      bus = std::make_unique<FakeRegisterDevice>();
      bus->registers[0x0B + index] |= ecc << 26;
      try
      {
        Acs37800Device device(std::move(bus), Config(), NoSleep);
        FAIL() << "accepted faulty EEPROM";
      }
      catch (const std::runtime_error& error)
      {
        EXPECT_NE(std::string(error.what()).find("ECC"), std::string::npos);
      }
    }
}

TEST(Acs37800Device, RetainsOriginalBracketsAndRejectedAttemptsWithoutRereading)
{
  auto bus = std::make_unique<FakeRegisterDevice>();
  auto* fake = bus.get();
  const auto config = Config();
  Acs37800Device device(std::move(bus), config, NoSleep);
  const auto& info = device.GetInfo();
  ASSERT_EQ(fake->reads.size(), 12U);
  EXPECT_EQ(info.startup.back().address, 0x30);
  fake->scripted_reads[0x20] = {4, 5, 6, 6};
  fake->scripted_reads[0x21] = {0x1ffff, 2};
  fake->registers[0x2D] = 20;
  EXPECT_EQ(device.ReadSample().raw_power_register, 2U);
  ASSERT_EQ(info.transfers, 8U);
  EXPECT_EQ(fake->reads.size(), 20U);
  EXPECT_EQ(info.scan[1].word, 4U);
  EXPECT_EQ(info.scan[2].word, 0x1ffffU);
  EXPECT_EQ(info.scan[3].word, 5U);
  EXPECT_EQ(info.scan[7].word, 20U);
  for (unsigned i = 0; i < info.transfers; ++i)
  {
    EXPECT_TRUE(info.scan[i].success);
    EXPECT_LE(info.scan[i].begin_ns, info.scan[i].end_ns);
    if (i)
      EXPECT_LE(info.scan[i - 1].end_ns, info.scan[i].begin_ns);
  }
  EXPECT_THROW(device.ReadSample(), std::runtime_error);
  ASSERT_EQ(info.transfers, 2U);
  EXPECT_FALSE(info.scan[1].success);
  EXPECT_FALSE(info.valid);
  EXPECT_THROW(device.ReadSample(), std::runtime_error);
  EXPECT_EQ(info.transfers, 0U);
}
