/*
 *  Copyright (C) 2022-2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  This file is derived from Telemetrix4Arduino under the AGPL 3.0 License
 *  Copyright (c) 2020-2021 Alan Yorinks
 *
 *  SPDX-License-Identifier: Apache-2.0 AND AGPL-3.0
 *  See DOCS/LICENSING.md for more information.
 */

#include "telemetrix_pins.hpp"

#include "motor_pwm_watchdog.hpp"
#ifdef ENABLE_RAIL_BURST
#include "rail_burst.hpp"
#elif defined(ENABLE_RAIL_SCAN)
#include "rail_scan.hpp"
#endif
#include "telemetrix_reports.hpp"

#include <Arduino.h>
#include <HardwareSerial.h>

using namespace OASIS;

namespace
{
#if defined(ENABLE_ANALOG) || defined(ENABLE_ANALOG_BATCH)
#if defined(ARDUINO_ARCH_AVR) || defined(ARDUINO_ARCH_MEGAAVR)
// To translate a pin number from an integer value to its analog pin number
// equivalent, this array is used to look up the value to use for the pin.
static const int analogReadPins[16] = {A0, A1, A2,  A3,  A4,  A5,  A6,  A7,
                                       A8, A9, A10, A11, A12, A13, A14, A15};
#elif defined(ARDUINO_ARCH_ESP32)
#error "ESP32 analog pin mapping is not implemented yet"
#else
#error "Analog pin mapping is not implemented for this Arduino architecture"
#endif
#endif
} // namespace

TelemetrixPins::TelemetrixPins()
{
  MotorPwmWatchdog::Inhibit();
  InitPinStructures();
  SetupAnalogSubsystem();
}

void TelemetrixPins::SetupAnalogSubsystem()
{
#if defined(ENABLE_ANALOG) || defined(ENABLE_ANALOG_BATCH)
  // Allow the external reference to settle before sampling
  delay(5);
#endif
}

void TelemetrixPins::InitPinStructures()
{
#if defined(ENABLE_DIGITAL)
  // Initialize the digital pin array
  for (unsigned int i = 0; i < MAX_DIGITAL_PINS_SUPPORTED; i++)
  {
    the_digital_pins[i].pin_number = i;
    the_digital_pins[i].pin_mode = AT_MODE_NOT_SET;
    the_digital_pins[i].reporting_enabled = false;
    the_digital_pins[i].last_value = 0;
  }
#endif

#if defined(ENABLE_ANALOG) || defined(ENABLE_ANALOG_BATCH)
  // Initialize the analog pin array
  for (unsigned int i = 0; i < MAX_ANALOG_PINS_SUPPORTED; i++)
  {
    the_analog_pins[i].pin_number = i;
    the_analog_pins[i].pin_mode = AT_MODE_NOT_SET;
    the_analog_pins[i].reporting_enabled = false;
    the_analog_pins[i].last_value = 0;
    the_analog_pins[i].differential = 0;
  }
#endif
}

void TelemetrixPins::scan_digital_inputs()
{
#if defined(ENABLE_DIGITAL)
  //
  // Report message
  //
  // byte 0 = packet length
  // byte 1 = report type
  // byte 2 = pin number
  // byte 3 = value
  //
  uint8_t report_message[4] = {3, DIGITAL_REPORT, 0, 0};

  for (unsigned int i = 0; i < MAX_DIGITAL_PINS_SUPPORTED; ++i)
  {
    if (the_digital_pins[i].pin_mode == INPUT || the_digital_pins[i].pin_mode == INPUT_PULLUP)
    {
      if (the_digital_pins[i].reporting_enabled)
      {
        // If the value changed since last read
        const uint8_t value = static_cast<uint8_t>(digitalRead(the_digital_pins[i].pin_number));
        if (value != the_digital_pins[i].last_value)
        {
          the_digital_pins[i].last_value = value;

          report_message[2] = static_cast<uint8_t>(i);
          report_message[3] = value;
          Serial.write(report_message, 4);
        }
      }
    }
  }
#endif
}

void TelemetrixPins::scan_analog_inputs()
{
#ifdef ENABLE_RAIL_BURST
  RailBurst::Poll();
#endif
#if defined(ENABLE_ANALOG) || defined(ENABLE_ANALOG_BATCH)
#if defined(ENABLE_ANALOG)
  // Legacy per-pin reports are controlled by ENABLE_ANALOG
  //
  // byte 0 = packet length
  // byte 1 = report type
  // byte 2 = pin number
  // byte 3 = high order byte of value
  // byte 4 = low order byte of value
  //
  uint8_t report_message[5] = {4, ANALOG_REPORT, 0, 0, 0};
#endif

#if defined(ENABLE_ANALOG_BATCH)
  // Batch reports are controlled by ENABLE_ANALOG_BATCH
  //
  // The batch is additive when ENABLE_ANALOG is also defined
  //
  // byte 0 = packet length
  // byte 1 = report type
  // byte 2 = reading count
  // byte 3 = pin number
  // byte 4 = high order byte of value
  // byte 5 = low order byte of value
  // ...
#ifdef ENABLE_RAIL_SCAN
  constexpr uint8_t extra = RailScan::EXTRA;
#else
  constexpr uint8_t extra = 0;
#endif
  uint8_t batch_message[3 + (MAX_ANALOG_PINS_SUPPORTED * 3) + extra] = {0, ANALOG_BATCH_REPORT, 0};
  uint8_t batch_count = 0;
#endif

  const unsigned long current_millis = millis();
#ifdef ENABLE_RAIL_SCAN
  const auto continuous = [this](uint8_t i)
  {
    const auto& pin = the_analog_pins[i];
    return pin.pin_mode == AT_ANALOG && pin.reporting_enabled && !pin.differential;
  };
  const bool rails = continuous(3) && continuous(4);
  if (RailScan::Poll(rails, current_millis - previous_millis >= analog_sampling_interval))
  {
    // Skip missed slots after a pause. Do not send a catch-up train.
    if (current_millis - previous_millis >= 2UL * analog_sampling_interval)
      previous_millis = current_millis;
    else
      previous_millis += analog_sampling_interval;
#else
  if (current_millis - previous_millis > analog_sampling_interval)
  {
    previous_millis += analog_sampling_interval;
#endif

    for (unsigned int i = 0; i < MAX_ANALOG_PINS_SUPPORTED; ++i)
    {
      if (the_analog_pins[i].pin_mode == AT_ANALOG)
      {
        if (the_analog_pins[i].reporting_enabled)
        {
          // If the value changed since last read adjust pin number for the
          // actual read
          const uint8_t adjusted_pin_number = static_cast<uint8_t>(analogReadPins[i]);
#ifdef ENABLE_RAIL_SCAN
          const int value =
              rails && (i == 3 || i == 4) ? RailScan::Mean(i) : analogRead(adjusted_pin_number);
#else
          const int value = analogRead(adjusted_pin_number);
#endif
          const int differential = abs(value - the_analog_pins[i].last_value);

          if (differential >= the_analog_pins[i].differential)
          {
            // Trigger value achieved, send out the report
            the_analog_pins[i].last_value = value;

#if defined(ENABLE_ANALOG)
            report_message[2] = static_cast<uint8_t>(i);
            report_message[3] = static_cast<uint8_t>(highByte(value));
            report_message[4] = static_cast<uint8_t>(lowByte(value));
            Serial.write(report_message, 5);
#endif

#if defined(ENABLE_ANALOG_BATCH)
            const uint8_t batch_offset = static_cast<uint8_t>(3 + (batch_count * 3));
            batch_message[batch_offset] = static_cast<uint8_t>(i);
            batch_message[batch_offset + 1] = static_cast<uint8_t>(highByte(value));
            batch_message[batch_offset + 2] = static_cast<uint8_t>(lowByte(value));
            ++batch_count;
#endif
          }
        }
      }
    }

#if defined(ENABLE_ANALOG_BATCH)
    if (batch_count > 0)
    {
      uint8_t packet_length = static_cast<uint8_t>(2 + (batch_count * 3));
#ifdef ENABLE_RAIL_SCAN
      if (rails)
      {
        if (!RailScan::Append(batch_message + packet_length + 1))
          return;
        packet_length += extra;
        if (Serial.availableForWrite() < packet_length + 1)
          return;
      }
#endif
      batch_message[0] = packet_length;
      batch_message[2] = batch_count;
      Serial.write(batch_message, static_cast<size_t>(packet_length + 1));
    }
#endif
  }
#endif
}

void TelemetrixPins::DigitalWrite(uint8_t pin, uint8_t value)
{
  if (MotorPwmWatchdog::HandlesPin(pin))
    return MotorPwmWatchdog::Inhibit();
#if defined(ENABLE_DIGITAL)
  if (MotorPwmWatchdog::DirectionPin(pin))
    return MotorPwmWatchdog::Direction(value);
  digitalWrite(pin, value);
#endif
}

void TelemetrixPins::AnalogWrite(uint8_t pin, unsigned int value)
{
  if (MotorPwmWatchdog::HandlesPin(pin))
  {
    if (value > 255)
      return MotorPwmWatchdog::Inhibit();
#ifdef ENABLE_RAIL_BURST
    const uint32_t received = micros();
#endif
    MotorPwmWatchdog::Write(static_cast<uint8_t>(value));
#ifdef ENABLE_RAIL_BURST
    RailBurst::ObserveWrite(value, received);
#endif
    return;
  }
#if defined(ENABLE_DIGITAL)
  if (MotorPwmWatchdog::DirectionPin(pin))
    return MotorPwmWatchdog::Inhibit();
  analogWrite(pin, static_cast<int>(value));
#endif
}

void TelemetrixPins::set_pin_mode_input(uint8_t pin, bool reportingEnabled)
{
#if defined(ENABLE_DIGITAL)
  if (MotorPwmWatchdog::HandlesPin(pin) || MotorPwmWatchdog::DirectionPin(pin))
    return MotorPwmWatchdog::Inhibit();
  the_digital_pins[pin].pin_mode = INPUT;
  the_digital_pins[pin].reporting_enabled = reportingEnabled;
  pinMode(pin, INPUT);
#endif
}

void TelemetrixPins::set_pin_mode_input_pullup(uint8_t pin, bool reportingEnabled)
{
#if defined(ENABLE_DIGITAL)
  if (MotorPwmWatchdog::HandlesPin(pin) || MotorPwmWatchdog::DirectionPin(pin))
    return MotorPwmWatchdog::Inhibit();
  the_digital_pins[pin].pin_mode = INPUT_PULLUP;
  the_digital_pins[pin].reporting_enabled = reportingEnabled;
  pinMode(pin, INPUT_PULLUP);
#endif
}

void TelemetrixPins::set_pin_mode_output(uint8_t pin)
{
#if defined(ENABLE_DIGITAL)
  the_digital_pins[pin].pin_mode = OUTPUT;
  pinMode(pin, OUTPUT);
#endif
}

void TelemetrixPins::set_pin_mode_analog(uint8_t pin, int differential, bool reportingEnabled)
{
#if defined(ENABLE_ANALOG) || defined(ENABLE_ANALOG_BATCH)
  the_analog_pins[pin].pin_mode = AT_ANALOG;
  the_analog_pins[pin].differential = differential;
  the_analog_pins[pin].reporting_enabled = reportingEnabled;
#endif
}

void TelemetrixPins::set_analog_sampling_interval(uint8_t analogSamplingInterval)
{
#if defined(ENABLE_ANALOG) || defined(ENABLE_ANALOG_BATCH)
  analog_sampling_interval = analogSamplingInterval;
#endif
}

void TelemetrixPins::modify_reporting(uint8_t pin, uint8_t reporting)
{
  switch (reporting)
  {
    case REPORTING_DISABLE_ALL:
    {
#if defined(ENABLE_DIGITAL)
      for (unsigned int i = 0; i < MAX_DIGITAL_PINS_SUPPORTED; i++)
        the_digital_pins[i].reporting_enabled = false;
#endif
#if defined(ENABLE_ANALOG) || defined(ENABLE_ANALOG_BATCH)
      for (unsigned int i = 0; i < MAX_ANALOG_PINS_SUPPORTED; i++)
        the_analog_pins[i].reporting_enabled = false;
#endif
      break;
    }
    case REPORTING_ANALOG_ENABLE:
    {
#if defined(ENABLE_ANALOG) || defined(ENABLE_ANALOG_BATCH)
      if (the_analog_pins[pin].pin_mode != AT_MODE_NOT_SET)
        the_analog_pins[pin].reporting_enabled = true;
#endif
      break;
    }
    case REPORTING_ANALOG_DISABLE:
    {
#if defined(ENABLE_ANALOG) || defined(ENABLE_ANALOG_BATCH)
      if (the_analog_pins[pin].pin_mode != AT_MODE_NOT_SET)
        the_analog_pins[pin].reporting_enabled = false;
#endif
      break;
    }
    case REPORTING_DIGITAL_ENABLE:
    {
#if defined(ENABLE_DIGITAL)
      if (the_digital_pins[pin].pin_mode != AT_MODE_NOT_SET)
        the_digital_pins[pin].reporting_enabled = true;
#endif
      break;
    }
    case REPORTING_DIGITAL_DISABLE:
    {
#if defined(ENABLE_DIGITAL)
      if (the_digital_pins[pin].pin_mode != AT_MODE_NOT_SET)
        the_digital_pins[pin].reporting_enabled = false;
#endif
      break;
    }
    default:
      break;
  }
}

void TelemetrixPins::reset_data()
{
  MotorPwmWatchdog::Inhibit();
#if defined(ENABLE_ANALOG) || defined(ENABLE_ANALOG_BATCH)
  previous_millis = 0;
  analog_sampling_interval = 19;
#endif
}
