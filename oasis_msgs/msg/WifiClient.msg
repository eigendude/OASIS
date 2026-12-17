################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#
################################################################################

# Associated MAC address and station query error (empty on success)
string mac
string error

# Only read values with a true has_* flag. TX and RX are router-relative.

# Smoothed received signal strength in dBm
bool has_rssi_dbm
int16 rssi_dbm

# Last transmit and receive PHY rates in kbps
bool has_last_tx_kbps
uint32 last_tx_kbps
bool has_last_rx_kbps
uint32 last_rx_kbps

# Cumulative byte counts, retries and packets that exhausted retries
# Counters may reset when a client reassociates
bool has_tx_unicast_bytes
uint64 tx_unicast_bytes
bool has_rx_data_bytes
uint64 rx_data_bytes
bool has_tx_retries
uint64 tx_retries
bool has_tx_retry_exhausted
uint64 tx_retry_exhausted
