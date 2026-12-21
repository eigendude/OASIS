/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <stdint.h>
namespace OASIS
{
namespace RailScan
{
// Only the Station's paired, continuously reporting A3/A4 configuration.
constexpr uint8_t EXTRA = 39;
bool Poll(bool enabled, bool due);
uint16_t Mean(uint8_t pin);
bool Append(uint8_t* data);
} // namespace RailScan
} // namespace OASIS
