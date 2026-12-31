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

#include "telemetrix_memory.hpp"

#if defined(ARDUINO_AVR_UNO_WIFI_REV2)
#include "profiles/lab/lab_link.hpp"
#endif

#include "telemetrix_reports.hpp"
#include "utils/memory_utils.hpp"

#include <Arduino.h>
#include <HardwareSerial.h>

using namespace OASIS;

void TelemetrixMemory::ScanMemory()
{
#if defined(ARDUINO_AVR_UNO) || defined(ARDUINO_AVR_UNO_WIFI_REV2)
  // Learn the unloaded polling rate before the host configures effects
  if (m_load.BlockComplete())
    m_load.Observe(micros());
#endif

  // Include the same timer check in the baseline while reports are off
  if (!m_reportTimer.IsExpired() || m_reportIntervalMs == 0)
    return;

  m_reportTimer.SetTimeout(m_reportIntervalMs);

  const size_t totalRam = MemoryUtils::GetTotalRAM();
  const size_t staticDataSize = MemoryUtils::GetStaticDataSize();
  const size_t heapSize = MemoryUtils::GetHeapSize();
  const size_t stackSize = MemoryUtils::GetStackSize();
  const size_t freeRam = MemoryUtils::GetFreeRAM();
  const size_t freeHeap = MemoryUtils::GetFreeHeap();

  //
  // Report message
  //
  // byte 0 = packet length
  // byte 1 = report type
  //
  // byte 2 = high order byte of total RAM
  // byte 3 = middle byte of total RAM
  // byte 4 = low order byte of total RAM
  //
  // byte 5 = high order byte of static data size
  // byte 6 = middle byte of static data size
  // byte 7 = low order byte of static data size
  //
  // byte 8 = high order byte of heap size
  // byte 9 = middle byte of heap size
  // byte 10 = low order byte of heap size
  //
  // byte 11 = high order byte of stack size
  // byte 12 = middle byte of stack size
  // byte 13 = low order byte of stack size
  //
  // byte 14 = high order byte of free RAM
  // byte 15 = middle byte of free RAM
  // byte 16 = low order byte of free RAM
  //
  // byte 17 = high order byte of free heap
  // byte 18 = middle byte of free heap
  // byte 19 = low order byte of free heap
  //
  // Uno byte 20 = estimated CPU percent or 255 during warmup
#if defined(ARDUINO_AVR_UNO) || defined(ARDUINO_AVR_UNO_WIFI_REV2)
  constexpr uint8_t length = 20;
#else
  constexpr uint8_t length = 19;
#endif
  const uint8_t reportMessage[] = {
      length,
      MEMORY_REPORT,

      static_cast<uint8_t>((static_cast<uint32_t>(totalRam) >> 16) & 0xFF),
      static_cast<uint8_t>((totalRam >> 8) & 0xFF),
      static_cast<uint8_t>(totalRam & 0xFF),

      static_cast<uint8_t>((static_cast<uint32_t>(staticDataSize) >> 16) & 0xFF),
      static_cast<uint8_t>((staticDataSize >> 8) & 0xFF),
      static_cast<uint8_t>(staticDataSize & 0xFF),

      static_cast<uint8_t>((static_cast<uint32_t>(heapSize) >> 16) & 0xFF),
      static_cast<uint8_t>((heapSize >> 8) & 0xFF),
      static_cast<uint8_t>(heapSize & 0xFF),

      static_cast<uint8_t>((static_cast<uint32_t>(stackSize) >> 16) & 0xFF),
      static_cast<uint8_t>((stackSize >> 8) & 0xFF),
      static_cast<uint8_t>(stackSize & 0xFF),

      static_cast<uint8_t>((static_cast<uint32_t>(freeRam) >> 16) & 0xFF),
      static_cast<uint8_t>((freeRam >> 8) & 0xFF),
      static_cast<uint8_t>(freeRam & 0xFF),

      static_cast<uint8_t>((static_cast<uint32_t>(freeHeap) >> 16) & 0xFF),
      static_cast<uint8_t>((freeHeap >> 8) & 0xFF),
      static_cast<uint8_t>(freeHeap & 0xFF),
#if defined(ARDUINO_AVR_UNO) || defined(ARDUINO_AVR_UNO_WIFI_REV2)
      m_load.Sample(),
#endif
  };
  static_assert(sizeof(reportMessage) == length + 1, "memory report length");
#if defined(ARDUINO_AVR_UNO_WIFI_REV2)
  LabLink::WriteReport(reportMessage, sizeof(reportMessage));
#else
  Serial.write(reportMessage, sizeof(reportMessage));
#endif
}

void TelemetrixMemory::ResetData()
{
  m_reportTimer.Reset();
#if defined(ARDUINO_AVR_UNO_WIFI_REV2)
  // The bridge ends its handshake with RESET. Door has no peripheral
  // manager to request samples, so start 1 Hz reporting at that point.
  SetReportingInterval(1000);
#else
  SetReportingInterval(0);
#endif
}
