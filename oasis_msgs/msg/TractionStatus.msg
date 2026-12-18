################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

# Companion to TractionState, preserving the original recording schema
std_msgs/Header header
bool enabled

# none, manual, reserved or autonomous. Identity is the pad address or pinned DDS GID
string owner
string owner_id
# idle, positioning, ready, pressed, confirmed or running
string phase
# Operator guidance and the controller bound to this reservation
string prompt
string operator_address
# A fresh stable placement signal is required through the first nonzero duty
bool placement_stable
# Existing free, park, kid or hold selection is independent of ownership
string mode
bool estop
bool awaiting_neutral
bool permitted

# Public correlation values, never authentication credentials
string epoch
string session

# Last autonomous protocol decision, retained across periodic snapshots
string writer_gid
uint8 operation
uint64 sequence
int64 command_stamp_ns
bool accepted
string reason
# Last manual input decision and most recent stop cause
string manual_reason
string stop_reason

# Signed volts at request, after limits, and at software output after ramp
float64 requested_voltage
float64 limited_voltage
float64 ramped_voltage
# Software duty in [-1, 1]. Physical voltage is valid only with fresh feedback
float64 duty_cycle
float64 measured_voltage
bool feedback_fresh
bool driver_fault
