################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#
################################################################################

# Physical radio name and channel statistics error (empty on success)
string name
string error

# Broadcom channel specification, e.g. 149l. Empty when unavailable.
string chanspec

# Airtime percentages (0 to 100). Only read values with a true has_* flag.
bool has_channel_busy_pct
uint8 channel_busy_pct
bool has_in_bss_pct
uint8 in_bss_pct
bool has_other_bss_pct
uint8 other_bss_pct
bool has_transmit_pct
uint8 transmit_pct

# Measured channel noise floor in dBm, when available
bool has_noise_dbm
int16 noise_dbm

# Primary and virtual BSS interfaces, even if channel statistics failed
WifiInterface[] interfaces
