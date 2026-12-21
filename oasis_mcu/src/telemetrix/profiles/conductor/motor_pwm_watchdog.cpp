/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 */

#include "motor_pwm_watchdog.hpp"

#include <Arduino.h>
#include <avr/interrupt.h>
#include <util/atomic.h>

#if !defined(__AVR_ATmega328P__)
#error "Station traction requires the Uno OC0B output on D5"
#endif

namespace
{
constexpr uint32_t MOTOR_TIMEOUT_MS = 250;
uint32_t frameStartedMs = 0;
volatile bool frameExpired = true;
volatile bool inhibited = true;
volatile uint32_t lastMotorFrameMs = 0;
#ifdef ENABLE_RAIL_SCAN
volatile uint8_t generation;
uint8_t previousDuty;
#endif
} // namespace

#ifdef ENABLE_RAIL_SCAN
uint8_t OASIS::MotorPwmWatchdog::Generation()
{
  return generation;
}
#endif

void OASIS::MotorPwmWatchdog::Inhibit()
{
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
  {
#ifdef ENABLE_RAIL_SCAN
    ++generation;
#endif
    inhibited = true;
    frameExpired = true;
    digitalWrite(MOTOR_PIN, LOW);
    pinMode(MOTOR_PIN, OUTPUT);
    TIMSK0 &= ~_BV(OCIE0B);
  }
}

void OASIS::MotorPwmWatchdog::Direction(bool reverse)
{
  // Never change polarity under commanded duty, even if topics reorder
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
  {
    CheckFrameTimeout();
    if (frameExpired)
      return Inhibit();
    if (TIMSK0 & _BV(OCIE0B))
      Inhibit();
#ifdef ENABLE_RAIL_SCAN
    ++generation;
#endif
    digitalWrite(4, reverse ? HIGH : LOW);
  }
}

void OASIS::MotorPwmWatchdog::BeginFrame()
{
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
  {
    frameStartedMs = millis();
    frameExpired = false;
  }
}

void OASIS::MotorPwmWatchdog::CheckFrameTimeout()
{
  if (!frameExpired && millis() - frameStartedMs >= MOTOR_TIMEOUT_MS)
    frameExpired = true;
}

void OASIS::MotorPwmWatchdog::Write(uint8_t duty)
{
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
  {
    CheckFrameTimeout();
    if (frameExpired)
      inhibited = true;
    else if (duty == 0)
      inhibited = false;
    if (inhibited)
      duty = 0;
#ifdef ENABLE_RAIL_SCAN
    if (duty != previousDuty)
      ++generation;
    previousDuty = duty;
#endif
    analogWrite(MOTOR_PIN, duty);
    if (duty != 0)
    {
      lastMotorFrameMs = frameStartedMs;
      TIMSK0 |= _BV(OCIE0B);
    }
    else
      TIMSK0 &= ~_BV(OCIE0B);
  }
}

// Timer 0 already drives D5 PWM. Its compare interrupt also runs while the
// Telemetrix parser is waiting for a missing serial byte.
ISR(TIMER0_COMPB_vect)
{
  if (millis() - lastMotorFrameMs >= MOTOR_TIMEOUT_MS)
  {
    // A trailing byte from the interrupted frame must not reapply power
#ifdef ENABLE_RAIL_SCAN
    ++generation;
#endif
    inhibited = true;
    frameExpired = true;
    digitalWrite(OASIS::MotorPwmWatchdog::MOTOR_PIN, LOW);
    TIMSK0 &= ~_BV(OCIE0B);
  }
}
