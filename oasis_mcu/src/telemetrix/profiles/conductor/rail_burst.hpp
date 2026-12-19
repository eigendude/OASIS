/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 */

#pragma once

namespace OASIS
{
namespace RailBurst
{
// Snapshot D5 timer state after a protected write. Never request output.
void ObserveWrite();
// Acquire or transmit at most one item without delaying the next deadline
void Poll();
} // namespace RailBurst
} // namespace OASIS
