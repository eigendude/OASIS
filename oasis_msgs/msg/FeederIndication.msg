################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

# ACS37800 diagnostic v2. Both values share the original scan stamp and
# meter ID. Current is a Q16 indication in A, with no software correction.
# This distinct type cannot feed legacy PowerMeter protection subscriptions.
PowerMeter raw
PowerMeter filtered

# Per-process scan sequence, starting at 1. Gaps indicate missing evidence.
uint64 sequence
uint8 mux_channel
float64 range_amperes
uint32 filter_length

# Only the raw scan has these register words. Check validity and alarm
# separately. A rejected high-bit sample can still have all three words.
bool words_present
uint32 voltage_current_word
uint32 active_power_word
uint32 fault_word

# Startup evidence only. No claim of continuous verification or unique ID.
# UNKNOWN includes missing evidence. A match alone cannot authorize a fit.
uint8 UNKNOWN=0
uint8 FACTORY_AT_START=1
uint8 DIFFERENT_AT_START=2
uint8 calibration_state
uint32 stored_trim
uint32 startup_trim
uint32 startup_window
