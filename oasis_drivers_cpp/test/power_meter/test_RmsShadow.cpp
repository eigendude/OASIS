/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "power_meter/RmsShadow.hpp"
#include "power_meter/SampleMovingAverage.hpp"

#include <cmath>
#include <limits>
#include <type_traits>
#include <vector>

#include <gtest/gtest.h>

namespace
{
using namespace OASIS::PowerMeter;
using namespace OASIS::PowerMeter::Shadow;
static_assert(!std::is_convertible_v<Comparison, Sample>);

Evidence Row()
{
  Evidence e{};
  e.sensor = "meter";
  e.channel = 1;
  e.calibration = "nominal";
  e.config = {30., 2000000., 8200., 4, 1023, true};
  e.stamp = 123456789;
  e.clock = "source";
  e.source = Source::Register;
  e.status = Status::Ok;
  e.rms = 0;
  return e;
}

TEST(RmsShadow, ExhaustiveFieldsPreserveSignedRejection)
{
  auto e = Row();
  for (double range : {15., 30., 90.})
  {
    e.config.current_sense_range_amps = range;
    for (std::uint32_t i = 0; i < 65536; ++i)
    {
      e.rms = (i << 16) | (i ^ 0xffffU);
      const auto out = Compare(e);
      ASSERT_EQ(out.original.rms, e.rms);
      ASSERT_EQ(out.code, i);
      ASSERT_EQ(out.signed_q15_amps, DecodeLegacyRmsCurrent(*e.rms, e.config));
      ASSERT_EQ(out.unsigned_q16_amps, i / 65536.0 * range * 1.19);
      ASSERT_EQ(out.high_bit, i >= 32768);
      ASSERT_EQ(out.in_range, i <= 55050);
      ASSERT_EQ(out.usable, i < 32768);
      if (out.usable)
      {
        Sample v2;
        v2.current = DecodeRmsCurrent(*e.rms, e.config);
        v2.current_variance = 0.01;
        v2.power = -0.125;
        v2.overcurrent = true;
        v2.status = Status::Ok;
        const auto legacy = LegacyProtection(v2);
        ASSERT_EQ(v2.current, *out.unsigned_q16_amps);
        ASSERT_EQ(legacy.current, *out.signed_q15_amps);
        ASSERT_EQ(legacy.current_variance, 0.04);
        ASSERT_EQ(legacy.power, v2.power);
        ASSERT_TRUE(legacy.overcurrent);
      }
    }
  }
}

TEST(RmsShadow, CompatibilityCannotBeReappliedOrMixed)
{
  Sample sample{};
  sample.current = 0.175;
  const auto v1 = LegacyProtection(sample);
  EXPECT_EQ(v1.current, 0.350);
  EXPECT_THROW(LegacyProtection(v1), std::invalid_argument);
  SampleMovingAverage avg(3);
  avg.Update(sample);
  EXPECT_THROW(avg.Update(v1), std::invalid_argument);
  EXPECT_EQ(avg.Update(sample).current, 0.175);
}

TEST(RmsShadow, BoundaryAndFilteredCompatibility)
{
  auto e = Row();
  SampleMovingAverage avg(3);
  for (unsigned code : {321, 322, 323, 642, 643, 644, 0, 0, 0})
  {
    e.rms = code << 16;
    auto out = Compare(e);
    ASSERT_TRUE(out.usable);
    EXPECT_EQ(*out.signed_q15_amps >= 0.350, code >= 322);
    EXPECT_EQ(*out.unsigned_q16_amps >= 0.350, code >= 643);
    EXPECT_EQ(*out.unsigned_q16_amps >= 0.175, code >= 322);
    Sample raw{};
    raw.current = *out.unsigned_q16_amps;
    raw = LegacyProtection(raw);
    auto filtered = avg.Update(raw);
    auto legacy = e;
    legacy.source = Source::FilteredQ15;
    legacy.reported_amps = filtered.current;
    EXPECT_FALSE(Compare(legacy).usable);
    legacy.rms.reset();
    auto f = Compare(legacy);
    ASSERT_TRUE(f.usable);
    EXPECT_FALSE(f.code);
    EXPECT_EQ(*f.unsigned_q16_amps * 2, filtered.current);
  }
}

TEST(RmsShadow, PreserveProvenanceAndIndependentInstantaneous)
{
  auto e = Row();
  e.rms = 0x015e00ff;
  e.power = 0x1111ffff;
  e.fault = 0x10;
  e.instantaneous = Burst{0xfffe8000, {15, 19}, "monotonic"};
  e.transfer = Bracket{123456790, 123456791};
  e.support = Bracket{50000000, 123456791};
  e.window = 31968750;
  e.variance = 0.004;
  auto s = Compare(e);
  ASSERT_TRUE(s.usable);
  EXPECT_EQ(s.original.power, e.power);
  EXPECT_EQ(s.original.support->first, 50000000);
  EXPECT_EQ(s.original.window, e.window);
  EXPECT_EQ(s.original.transfer->last, 123456791);
  EXPECT_EQ(s.original.stamp, e.stamp);
  EXPECT_EQ(s.original.sensor, e.sensor);
  EXPECT_EQ(s.original.calibration, e.calibration);
  EXPECT_EQ(s.original.instantaneous->clock, "monotonic");
  ASSERT_TRUE(s.instantaneous);
  EXPECT_EQ(s.instantaneous->icodes, -2);
  EXPECT_EQ(s.instantaneous->vcodes, -32768);
  EXPECT_TRUE(s.instantaneous->current_valid);
  EXPECT_FALSE(s.instantaneous->voltage_valid);
  EXPECT_DOUBLE_EQ(s.instantaneous->amperes, -2 * 35.7 / 32768);
  EXPECT_EQ(s.variance, 0.001);
  e.variance = 0;
  EXPECT_FALSE(Compare(e).variance);
  e.instantaneous->transfer = {25, 24};
  EXPECT_FALSE(Compare(e).instantaneous);
  e.rms.reset();
  EXPECT_FALSE(Compare(e).usable);
  EXPECT_FALSE(Compare(e).code);
}

TEST(RmsShadow, MissingIdentityAndInvalidUncertainty)
{
  Evidence empty;
  EXPECT_THROW(Compare(empty), std::invalid_argument);
  auto e = Row();
  e.status = empty.status;
  EXPECT_FALSE(Compare(e).usable);
  e = Row();
  e.channel = empty.channel;
  EXPECT_FALSE(Compare(e).usable);
  e = Row();
  e.support = Bracket{};
  EXPECT_FALSE(Compare(e).usable);
  e = Row();
  e.clock.clear();
  EXPECT_FALSE(Compare(e).usable);
  e = Row();
  e.sensor.clear();
  EXPECT_FALSE(Compare(e).usable);
  e = Row();
  e.calibration.clear();
  EXPECT_FALSE(Compare(e).usable);
  e = Row();
  e.window = 0;
  EXPECT_FALSE(Compare(e).usable);
  e = Row();
  for (double v :
       {-1., std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()})
  {
    e.variance = v;
    EXPECT_FALSE(Compare(e).usable);
  }
}

TEST(RmsShadow, FailClosed)
{
  auto e = Row();
  for (auto status : {Status::Disconnected, Status::Stale, Status::Error})
  {
    e.status = status;
    EXPECT_FALSE(Compare(e).usable);
  }
  e = Row();
  e.reported_amps = 0.1;
  EXPECT_FALSE(Compare(e).usable);
  e = Row();
  e.alarm = true;
  EXPECT_FALSE(Compare(e).usable);
  e = Row();
  e.fault = 2;
  EXPECT_FALSE(Compare(e).usable);
  e = Row();
  e.transfer = Bracket{2, 1};
  EXPECT_FALSE(Compare(e).usable);
  e = Row();
  e.stamp = 0;
  EXPECT_FALSE(Compare(e).usable);
  e = Row();
  e.channel = 8;
  EXPECT_FALSE(Compare(e).usable);
  e = Row();
  e.source = Source::Unknown;
  EXPECT_FALSE(Compare(e).usable);
  e = Row();
  e.config.current_sense_range_amps = 31;
  EXPECT_THROW(Compare(e), std::invalid_argument);
  e = Row();
  e.source = Source::PublishedQ15;
  e.rms.reset();
  for (double x : {-1., std::numeric_limits<double>::infinity(),
                   std::numeric_limits<double>::quiet_NaN(), 36.})
  {
    e.reported_amps = x;
    EXPECT_FALSE(Compare(e).usable);
  }
}

class Meter : public II2cRegisterDevice
{
public:
  std::vector<unsigned> reads;
  std::uint32_t ReadRegister(std::uint8_t reg) override
  {
    reads.push_back(reg);
    switch (reg)
    {
      case 0x1b:
      case 0x0b:
        return 0x0023e01f;
      case 0x1f:
        return 0x01ffc1ff;
      case 0x20:
        return word;
      case 0x21:
        return 0x0000ffff;
      case 0x2d:
        return 0;
      default:
        throw std::runtime_error("unexpected read");
    }
  }
  void WriteRegister(std::uint8_t, std::uint32_t) override { FAIL(); }
  std::uint32_t word{0x015e00aa};
};

TEST(RmsShadow, ObservationIsPureAfterExistingScan)
{
  auto e = Row();
  auto t = std::make_unique<Meter>();
  auto* trace = t.get();
  Acs37800Device d(std::move(t), e.config, [](double) {});
  trace->reads.clear();
  const Sample a = d.ReadSample();
  e.rms = a.raw_voltage_current_register;
  e.power = a.raw_power_register;
  e.fault = a.raw_fault_register;
  e.reported_amps = LegacyProtection(a).current;
  const auto comparison = Compare(e);
  ASSERT_TRUE(comparison.usable);
  ASSERT_TRUE(comparison.unsigned_q16_amps);
  EXPECT_EQ(trace->reads, (std::vector<unsigned>{0x20, 0x21, 0x20, 0x2d}));
  EXPECT_GE(*e.reported_amps, 0.35);
  EXPECT_DOUBLE_EQ(*comparison.unsigned_q16_amps, a.current);
  EXPECT_LT(a.current, 0.35);
  const Sample b = d.ReadSample();
  EXPECT_EQ(a.current, b.current);
  EXPECT_EQ(a.voltage, b.voltage);
  EXPECT_EQ(a.power, b.power);
  EXPECT_EQ(a.overcurrent, b.overcurrent);
  EXPECT_EQ(a.status, b.status);
  trace->word = 0x80000000;
  EXPECT_THROW(d.ReadSample(), std::runtime_error);
}
} // namespace
