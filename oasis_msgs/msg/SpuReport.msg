# Copyright (C) 2026 Garrett Brown
# This file is part of OASIS - https://github.com/eigendude/OASIS
# SPDX-License-Identifier: Apache-2.0
# See the file LICENSE.txt for more information.

# Input evidence or lifecycle event. Stamp is receipt if source_valid is false.
std_msgs/Header header
string product
uint64 registry_id
uint64 generation
uint64 sequence
uint64 lost
uint32 status
uint32 report_id
bool source_valid
uint64 source_ticks
uint64 receipt_ticks
uint32 numer
uint32 denom
int64 receipt_ns
# Width of the Mach/realtime correlation bracket, excludes device latency.
uint64 bracket_ns
# input, poll, open, remove, error or unavailable
string event
uint8[<=1024] data
