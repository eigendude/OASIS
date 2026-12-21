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
namespace RailBurst
{
// Snapshot D5 timer state after a protected write. Never request output.
void ObserveWrite(uint8_t request, uint32_t receivedUs);
// Acquire or transmit at most one item without delaying the next deadline
void Poll();
} // namespace RailBurst
} // namespace OASIS
