/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See DOCS/LICENSING.md for more information.
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace OASIS
{
namespace LabLink
{
void Begin();
bool ReadCommand(uint8_t& command, uint8_t* data, uint8_t& length);
void Write(const uint8_t* data, size_t size);
void SelectReports(bool wifi);
void WriteReport(const uint8_t* data, size_t size);
void WriteStatus();
} // namespace LabLink
} // namespace OASIS
