/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 */

#include "rail_burst.hpp"

#include "telemetrix/telemetrix_reports.hpp"

#include <Arduino.h>

namespace
{
// Keep the Uno stack clear. One tap per edge, 156 bytes of readings.
// 52 x 884 us spans about six nominal time constants and walks PWM phase.
constexpr uint8_t CAPACITY = 52;
constexpr uint16_t PERIOD_US = 884;
constexpr uint16_t LIMIT_US = 56000;
constexpr uint16_t DRAIN_US = 2200;

struct Sample
{
  uint8_t time;
  uint8_t low;
  uint8_t code;
};

Sample samples[CAPACITY];
uint32_t origin;
uint32_t due;
uint8_t pin;
uint8_t count;
uint8_t next;
uint8_t duty;
uint8_t sequence;
uint8_t check;
bool rising;
bool active;
bool filling;

void Report(uint8_t id, uint16_t value)
{
  const uint8_t record[] = {4, DEBUG_PRINT, id, highByte(value), lowByte(value)};
  Serial.write(record, sizeof(record));
}
} // namespace

void OASIS::RailBurst::ObserveWrite()
{
  // Read the state after the normal protected write. A refresh is not an edge.
  const uint32_t stamp = micros();
  const bool enabled = (TIMSK0 & _BV(OCIE0B)) != 0;
  if (active == enabled)
    return;

  active = enabled;
  if (enabled)
  {
    duty = OCR0B;
    pin = (PORTD & _BV(PD4)) ? A3 : A4;
  }

  // New edges supersede an unfinished burst. Discard incomplete records
  // at the receiver using the sequence, count and trailing check byte.
  ++sequence;
  origin = stamp;
  due = stamp;
  count = next = check = 0;
  rising = enabled;
  filling = true;
}

void OASIS::RailBurst::Poll()
{
  if (!filling && !count)
    return;

  const uint32_t now = micros();
  if (static_cast<int32_t>(now - due) < 0)
    return;

  if (filling)
  {
    const uint32_t elapsed = now - origin;
    if (elapsed < LIMIT_US)
    {
      // One read per visit. The upper 14 bits hold elapsed 4 us ticks,
      // the lower 10 bits preserve the raw ADC code. No catch-up samples.
      const uint16_t raw = analogRead(pin);
      Sample& s = samples[count++];
      s.time = elapsed >> 8;
      s.low = (elapsed & 0xfc) | highByte(raw);
      s.code = lowByte(raw);
      check ^= s.time ^ s.low ^ s.code;
      due += PERIOD_US;
      if (static_cast<int32_t>(now - due) >= 0)
        due = now + PERIOD_US;
      if (count < CAPACITY)
        return;
    }
    filling = false;
    if (!count)
      return;
  }

  // Never wait for UART space. Existing Telemetrix debug triples carry
  // sequence/duty, micros(), edge/tap flags, samples, count and XOR.
  if (Serial.availableForWrite() < 5)
    return;

  due = now + DRAIN_US;
  if (next == 0)
    Report(240, word(sequence, duty));
  else if (next == 1)
    Report(241, origin >> 16);
  else if (next == 2)
    Report(242, origin);
  else if (next == 3)
    Report(243, word(rising, pin == A3 ? 3 : 4));
  else if (next < count + 4)
  {
    const Sample& s = samples[next - 4];
    Report(s.time, word(s.low, s.code));
  }
  else
  {
    Report(244, word(count, check));
    count = 0;
  }
  ++next;
}
