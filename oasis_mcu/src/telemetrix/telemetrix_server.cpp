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

#include "telemetrix_server.hpp"

#if defined(ARDUINO_AVR_UNO_WIFI_REV2)
#include "profiles/lab/lab_link.hpp"
#endif

#include "scheduler/task_scheduler.hpp"
#include "telemetrix_commands.hpp"
#include "telemetrix_cpu_fan.hpp"
#include "telemetrix_dht.hpp"
#include "telemetrix_effects.hpp"
#include "telemetrix_features.hpp"
#include "telemetrix_i2c.hpp"
#include "telemetrix_memory.hpp"
#include "telemetrix_one_wire.hpp"
#include "telemetrix_pins.hpp"
#include "telemetrix_servo.hpp"
#include "telemetrix_sonar.hpp"
#include "telemetrix_spi.hpp"
#include "telemetrix_stepper.hpp"

#include <Arduino.h>
#include <HardwareSerial.h>

using namespace OASIS;

void TelemetrixServer::Setup()
{
#if defined(ARDUINO_AVR_UNO_WIFI_REV2)
  // Door's mEDBG lost bytes at 115200. A report and uptime reply total
  // 27 bytes per second, well below the 960 bytes/s available at 8N1.
  Serial.begin(9600);
  LabLink::Begin();
#else
  Serial.begin(115200);
#endif

#if defined(ENABLE_CPU_FAN)
  static TelemetrixCPUFan cpuFan;
  m_cpuFan = &cpuFan;
#endif

  static TelemetrixMemory memory;
  m_memory = &memory;

  static TelemetrixPins pins;
  m_pins = &pins;

#if defined(ENABLE_DHT)
  static TelemetrixDHT dht;
  m_dht = &dht;
  m_features |= DHT_FEATURE;
#endif

#if defined(ENABLE_EFFECTS)
  static TelemetrixEffects effects;
  m_effects = &effects;
#endif

#if defined(ENABLE_I2C)
  static TelemetrixI2C i2c;
  m_i2c = &i2c;
  m_features |= I2C_FEATURE;
#endif

#if defined(ENABLE_ONE_WIRE)
  static TelemetrixOneWire oneWire;
  m_oneWire = &oneWire;
  m_features |= ONEWIRE_FEATURE;
#endif

#if defined(ENABLE_SERVO)
  static TelemetrixServo servo;
  m_servo = &servo;
  m_features |= SERVO_FEATURE;
#endif

#if defined(ENABLE_SONAR)
  static TelemetrixSonar sonar;
  m_sonar = &sonar;
  m_features |= SONAR_FEATURE;
#endif

#if defined(ENABLE_SPI)
  static TelemetrixSPI spi;
  m_spi = &spi;
  m_features |= SPI_FEATURE;
#endif

#if defined(ENABLE_STEPPER)
  static TelemetrixStepper stepper;
  m_stepper = &stepper;
  m_features |= STEPPERS_FEATURE;
#endif

  TelemetrixCommands::RegisterServer(this);
}

void TelemetrixServer::ProcessCommands()
{
  // Keep processing incoming commands
  TelemetrixCommands::GetNextCommand();
}

void TelemetrixServer::ScanSensors()
{
  if (m_stopReports)
    return;

  using ScanFunction = void (TelemetrixServer::*)();

  static const ScanFunction scanFunctions[] = {
      &TelemetrixServer::ScanCPUFans, &TelemetrixServer::ScanDHTs,
      &TelemetrixServer::ScanEffects, &TelemetrixServer::ScanI2C,
      &TelemetrixServer::ScanMemory,  &TelemetrixServer::ScanPins,
      &TelemetrixServer::ScanSonars,  &TelemetrixServer::ScanSteppers,
  };

  for (auto scanFunction : scanFunctions)
  {
    // If a command is in progress, don't emit spontaneous reports
    if (TelemetrixCommands::IsInCommand())
      continue;

    (this->*scanFunction)();

    // Let RX side breathe between reporters
    TaskSchedulerYield();
  }
}

void TelemetrixServer::ScanCPUFans()
{
#if defined(ENABLE_CPU_FAN)
  m_cpuFan->ScanTachometers();
#endif
}

void TelemetrixServer::ScanDHTs()
{
#if defined(ENABLE_DHT)
  m_dht->ScanDHTs();
#endif
}

void TelemetrixServer::ScanEffects()
{
#if defined(ENABLE_EFFECTS)
  m_effects->Scan();
#endif
}

void TelemetrixServer::ScanI2C()
{
#if defined(ENABLE_I2C)
  m_i2c->ScanSensors();
#endif
}

void TelemetrixServer::ScanMemory()
{
  m_memory->ScanMemory();
}

void TelemetrixServer::ScanPins()
{
#if defined(ENABLE_DIGITAL)
  m_pins->scan_digital_inputs();
#endif
#if defined(ENABLE_ANALOG) || defined(ENABLE_ANALOG_BATCH)
  m_pins->scan_analog_inputs();
#endif
}

void TelemetrixServer::ScanSonars()
{
#if defined(ENABLE_SONAR)
  m_sonar->ScanSonars();
#endif
}

void TelemetrixServer::ScanSteppers()
{
#if defined(ENABLE_STEPPER)
  m_stepper->RunSteppers();
#endif
}
