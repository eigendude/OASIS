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
// Keep the Uno stack clear with one tap and 168 bytes of samples.
// After the transient, walk 11/16 of a PWM cycle per nominal sample.
constexpr uint8_t CAPACITY = 56;
constexpr uint8_t TRANSIENT = 24;
constexpr uint16_t EARLY_US = 1200;
constexpr uint16_t LATE_US = 704;
constexpr uint16_t LIMIT_US = 61000;
constexpr uint16_t DRAIN_US = 720;
constexpr uint8_t HEADER = 8;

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
uint8_t prior;
uint8_t requested;
uint8_t control;
uint8_t compare;
uint8_t flags;
uint8_t writeUs;
uint16_t conversionUs;
bool filling;

void Report(uint8_t id, uint16_t value)
{
  const uint8_t record[] = {4, DEBUG_PRINT, id, highByte(value), lowByte(value)};
  Serial.write(record, sizeof(record));
}
} // namespace

void OASIS::RailBurst::ObserveWrite(uint8_t request, uint32_t receivedUs)
{
  // Read the effective drive after protection. When OC0B is disconnected
  // analogWrite uses PORTD, leaving the previous OCR0B value in place.
  const uint32_t stamp = micros();
  const uint8_t mode = TCCR0A;
  const uint8_t port = PORTD;
  const uint8_t ocr = OCR0B;
  const uint8_t value = (mode & _BV(COM0B1)) ? ocr : ((port & _BV(PD5)) ? 255 : 0);
  if (value == duty && request == value)
    return;

  prior = duty;
  duty = value;
  requested = request;
  control = mode;
  compare = ocr;
  flags = (TCCR0B & 0x0f) | (port & 0x30) | ((TIMSK0 & _BV(OCIE0B)) ? 64 : 0) |
          ((DDRD & _BV(DDD5)) ? 128 : 0);
  writeUs = min(stamp - receivedUs, 255UL);
  conversionUs = 0;
  pin = (port & _BV(PD4)) ? A3 : A4;

  // New edges supersede an unfinished record. Renewals leave it intact.
  ++sequence;
  origin = stamp;
  due = stamp;
  count = next = check = 0;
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
      conversionUs += micros() - now;
      Sample& s = samples[count++];
      s.time = elapsed >> 8;
      s.low = (elapsed & 0xfc) | highByte(raw);
      s.code = lowByte(raw);
      check ^= s.time ^ s.low ^ s.code;
      const uint16_t spacing = count <= TRANSIENT ? EARLY_US : LATE_US;
      due += spacing;
      if (static_cast<int32_t>(now - due) >= 0)
        due = now + spacing;
      if (count < CAPACITY)
        return;
    }
    filling = false;
    if (!count)
      return;
  }

  // Never wait for UART space. Existing Telemetrix debug triples carry
  // sequence/duty, micros(), registers and tap, samples, count and XOR.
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
    Report(243, word(prior, pin == A3 ? 3 : 4));
  else if (next == 4)
    Report(245, word(control, compare));
  else if (next == 5)
    Report(246, word(flags, requested));
  else if (next == 6)
    Report(247, writeUs);
  else if (next == 7)
    Report(248, conversionUs);
  else if (next < count + HEADER)
  {
    const Sample& s = samples[next - HEADER];
    Report(s.time, word(s.low, s.code));
  }
  else
  {
    Report(244, word(count, check));
    count = 0;
  }
  ++next;
}
