/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See DOCS/LICENSING.md for more information.
 */

#include "lab_link.hpp"

#include "telemetrix/telemetrix_reports.hpp"

#include <string.h>

#include <Arduino.h>
#include <EEPROM.h>
#include <SHA256.h>
#include <WiFiNINA.h>

// Telemetrix command macros overlap NINA enum names
#include "telemetrix/telemetrix_commands.hpp"

namespace OASIS
{
namespace LabLink
{
namespace
{
// Provisioned locally by Door. Leave the first EEPROM page untouched.
constexpr int CONFIG_OFFSET = 64;
struct Settings
{
  char magic[4];
  uint8_t door[4];
  uint8_t key[32];
  char ssid[33];
  char password[64];
};
static_assert(sizeof(Settings) == 137, "Unexpected lab EEPROM layout");

constexpr uint16_t BRIDGE_PORT = 31335;
constexpr uint32_t JOIN_RETRY_MS = 30000;
constexpr uint32_t CONNECT_RETRY_MS = 5000;
// Door pings every second. Allow time for a USB handshake during handoff.
constexpr uint32_t SILENCE_MS = 12000;
// Avoid an SPI transaction on every scheduler pass
constexpr uint32_t POLL_MS = 10;

WiFiClient client;
bool configured = false;
bool paired = false;
// A reconnect must complete RESET before receiving periodic reports.
// Otherwise a stale report can be mistaken for the board identity.
enum class ReportLink : uint8_t
{
  Disconnected,
  Usb,
  Wifi,
};
ReportLink reportLink = ReportLink::Disconnected;
uint32_t lastJoin = 0;
uint32_t lastConnect = 0;
uint32_t lastInput = 0;
uint32_t lastPoll = 0;
uint8_t received = 0;
// Either the initial 32-byte challenge or one length-prefixed command
uint8_t frame[MAX_COMMAND_LENGTH + 2];

void Join(const Settings& settings)
{
  lastJoin = millis();
  // Start association and check status later so USB stays responsive
  WiFi.setTimeout(0);
  WiFi.begin(settings.ssid, settings.password);
  // Keep the USB-powered radio awake for Door's once-per-second uptime ping
  WiFi.noLowPowerMode();
}

void Disconnect()
{
  if (reportLink == ReportLink::Wifi)
    reportLink = ReportLink::Disconnected;
  client.stop();
  received = 0;
  paired = false;
}

void Connect(uint32_t now)
{
  lastConnect = now;
  Settings settings;
  EEPROM.get(CONFIG_OFFSET, settings);
  if (WiFi.status() != WL_CONNECTED)
  {
    if (now - lastJoin >= JOIN_RETRY_MS)
      Join(settings);
    return;
  }

  // Only initiate connections to the provisioned bridge
  if (client.connect(IPAddress(settings.door), BRIDGE_PORT))
    lastInput = millis();
  else
    Disconnect();
}

void AnswerChallenge()
{
  uint8_t key[32];
  EEPROM.get(CONFIG_OFFSET + offsetof(Settings, key), key);
  uint8_t digest[32];
  hmac<SHA256>(digest, sizeof(digest), key, sizeof(key), frame, sizeof(frame));
  if (client.write(digest, sizeof(digest)) == sizeof(digest))
    paired = true;
  else
    Disconnect();
  received = 0;
}
} // namespace

void Begin()
{
  Settings settings;
  EEPROM.get(CONFIG_OFFSET, settings);
  if (memcmp(settings.magic, "LAB1", 4) != 0 || settings.ssid[32] || settings.password[63])
    return;

  WiFi.setHostname("lab");
  client.setConnectionTimeout(250);
  client.setRetry(false);
  configured = true;
  Join(settings);
}

bool ReadCommand(uint8_t& command, uint8_t* data, uint8_t& length)
{
  if (!configured)
    return false;
  const uint32_t now = millis();
  if (now - lastPoll < POLL_MS)
    return false;
  lastPoll = now;
  if (!client)
  {
    if (now - lastConnect >= CONNECT_RETRY_MS)
      Connect(now);
    return false;
  }
  if (now - lastInput >= SILENCE_MS || !client.connected())
  {
    Disconnect();
    return false;
  }

  // TCP may split or coalesce frames. Never wait here for the next byte.
  while (client.available())
  {
    const int value = client.read();
    if (value < 0)
      break;
    lastInput = now;
    frame[received++] = static_cast<uint8_t>(value);
    if (!paired)
    {
      if (received == sizeof(frame))
      {
        AnswerChallenge();
        return false;
      }
      continue;
    }
    if (frame[0] == 0 || frame[0] >= sizeof(frame))
    {
      Disconnect();
      return false;
    }
    if (received == frame[0] + 1)
    {
      received = 0;
      command = frame[1];
      length = frame[0] - 1;
      memset(data, 0, MAX_COMMAND_LENGTH);
      memcpy(data, frame + 2, length);
      return true;
    }
  }
  return false;
}

void Write(const uint8_t* data, size_t size)
{
  if (paired && client.write(data, size) != size)
    Disconnect();
}

void SelectReports(bool wifi)
{
  reportLink = wifi ? ReportLink::Wifi : ReportLink::Usb;
}

void WriteReport(const uint8_t* data, size_t size)
{
  if (reportLink == ReportLink::Wifi)
    Write(data, size);
  else if (reportLink == ReportLink::Usb)
    Serial.write(data, size);
}

void WriteStatus()
{
  // USB-only status query for commissioning, without credentials
  uint8_t report[] = {7, WIFI_STATUS_REPORT, 0, 0, 0, 0, 0, 0};
  if (configured)
  {
    report[2] = WiFi.status();
    const IPAddress ip = WiFi.localIP();
    for (uint8_t i = 0; i < 4; ++i)
      report[3 + i] = ip[i];
    report[7] = paired;
  }
  Serial.write(report, sizeof(report));
}
} // namespace LabLink
} // namespace OASIS
