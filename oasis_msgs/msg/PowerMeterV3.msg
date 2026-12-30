################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

# Measurement time and meter identity
# header.frame_id is the configured power meter ID
std_msgs/Header header

# Explicit wire boundary. Reject missing tags and incompatible recordings.
uint32 IRMS_Q16=3
uint32 contract

# RMS line voltage [V]
float64 voltage
# Variance [V^2], zero when unknown
float64 voltage_variance

# Unsigned IRMS [A], 0x20 high half / 65536 * range * 1.19
# Raw or arithmetic mean over filter_count scans. Bit 15 invalidates IRMS.
float64 current

# Current variance [A^2], or 0 when unknown
float64 current_variance

# Signed active power [W]
# Positive means power flowing in the configured forward direction
float64 power

# Power variance [W^2], or 0 when unknown
float64 power_variance

# Fast hardware overcurrent indication
bool overcurrent

uint8 STATUS_OK=0
uint8 STATUS_STALE=1
uint8 STATUS_DISCONNECTED=2
uint8 STATUS_ERROR=3

# Measurement validity and device state
uint8 status

# Installation identity and physical IPR in A
uint8 mux_channel
uint8 range_amperes
# Configured length and actual support in scans (zero for invalid samples)
uint8 filter_length
uint8 filter_count
bool filtered
bool words_present

# Driver startup system ns. Zero revokes this board's configuration evidence.
uint64 epoch_ns
# One-based shared scan number and last completed configuration sweep
# (0 for startup only). Checks are periodic and cannot exclude silent resets.
uint64 sequence
uint64 verified_scan
# Unmodified 0x20, 0x21, 0x2D from this scan even on filtered reports
uint32 voltage_current_word
uint32 active_power_word
uint32 fault_word
# Locked startup readback, identical at 0x0B..0x0F and 0x1B..0x1F
uint32[5] bank
