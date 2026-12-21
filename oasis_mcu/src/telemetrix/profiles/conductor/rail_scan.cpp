/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 */

#include "rail_scan.hpp"

#include "motor_pwm_watchdog.hpp"

#include <Arduino.h>
#include <avr/interrupt.h>

#if !defined(__AVR_ATmega328P__) || F_CPU != 16000000UL
#error "Station ADC timing requires the 16 MHz Uno"
#endif

namespace
{
// One discarded conversion after each mux change, then ten at 13 * 8 us.
// The 1040 us boxcar nearly spans one 1024 us OC0B cycle. Do not touch
// Timer0, change AREF or busy-wait for the converter.
constexpr uint8_t N = 10;
constexpr uint8_t BANDGAP = 14;

// ATmega328/P table 32-11, typical total error at 4 V and 200 kHz.
// In ADC counts. An indicative scale, not a guaranteed limit or sigma.
constexpr uint8_t TYPICAL_LSB = 2;

struct Samples
{
  uint16_t sum;
  uint16_t low;
  uint16_t high;
  uint16_t span;
  // Ten 10-bit squares fit in 24 bits on the wire
  uint32_t squares;
};

volatile uint8_t remaining;
volatile uint16_t sum;
volatile uint32_t squares;
volatile uint16_t bottom;
volatile uint16_t top;
volatile uint32_t complete;
uint8_t channel;
Samples taps[2];
uint32_t started;
uint32_t first;
uint16_t separation;
uint16_t reference;
uint16_t output;
uint8_t generation;

uint16_t State()
{
  // Include polarity and endpoint levels. OCR0B retains its former value
  // during digital HIGH/LOW, so it alone cannot identify a transition.
  return word((PORTD & 0x30) | (TCCR0A & 0x03) | ((TCCR0A & _BV(COM0B1)) >> 2) |
                  ((TIMSK0 & _BV(OCIE0B)) << 4),
              OCR0B);
}

void Begin(uint8_t pin)
{
  channel = pin;
  ADMUX = _BV(REFS0) | pin;
  sum = top = 0;
  squares = 0;
  bottom = 1023;
  remaining = N + 1;
  started = micros();
  // ADTS defaults to free running on this profile. Clear any old ADIF.
  ADCSRA |= _BV(ADIF) | _BV(ADIE) | _BV(ADATE) | _BV(ADSC);
}

void Put(uint8_t*& data, uint16_t value)
{
  *data++ = highByte(value);
  *data++ = lowByte(value);
}
} // namespace

ISR(ADC_vect)
{
  const uint16_t code = ADC;
  const uint8_t left = remaining - 1;
  // The following conversion has already started.
  if (left == 1)
    ADCSRA &= ~_BV(ADATE);
  if (left < N)
  {
    sum += code;
    squares += static_cast<uint32_t>(code) * code;
    if (code < bottom)
      bottom = code;
    if (code > top)
      top = code;
  }
  if (!left)
  {
    ADCSRA &= ~_BV(ADIE);
    complete = micros();
  }
  remaining = left;
}

bool OASIS::RailScan::Poll(bool enabled, bool due)
{
  if (remaining)
    return false;
  if (!enabled)
  {
    channel = 0;
    return due;
  }
  if (!channel)
  {
    if (due)
      Begin(BANDGAP);
    return false;
  }
  if (channel == BANDGAP)
  {
    // Observe the internal reference as an input after >1 ms settling.
    // Its absolute tolerance precludes automatic calibration.
    reference = ADC;
    generation = MotorPwmWatchdog::Generation();
    output = State();
    Begin(3);
    first = started;
    return false;
  }

  const uint32_t span = complete - started;
  if (generation != MotorPwmWatchdog::Generation() || output != State() || span < 1100 ||
      span > 1300 || micros() - first > 8000)
  {
    channel = 0;
    return false;
  }
  taps[channel - 3] = {sum, bottom, top, static_cast<uint16_t>(span), squares};
  if (channel == 3)
  {
    Begin(4);
    separation = started - first;
    return false;
  }
  channel = 0;
  return true;
}

uint16_t OASIS::RailScan::Mean(uint8_t pin)
{
  const Samples& s = taps[pin - 3];
  // Never let a mean disguise full-scale clipping from a legacy reader.
  return s.high == 1023 ? 1023 : (s.sum + N / 2) / N;
}

bool OASIS::RailScan::Append(uint8_t* data)
{
  const uint32_t age = micros() - first;
  if (generation != MotorPwmWatchdog::Generation() || output != State() || age > 10000)
    return false;
  *data++ = 0xa2;
  *data++ = N;
  Put(data, first >> 16);
  Put(data, first);
  Put(data, separation);
  Put(data, age);
  Put(data, reference);
  Put(data, output);
  for (const Samples& tap : taps)
  {
    Put(data, tap.sum);
    Put(data, tap.low);
    Put(data, tap.high);
    Put(data, tap.span);
  }
  Put(data, word(TCCR0A, OCR0B));
  *data++ = TYPICAL_LSB;
  for (const Samples& tap : taps)
  {
    *data++ = tap.squares >> 16;
    Put(data, tap.squares);
  }
  return true;
}
