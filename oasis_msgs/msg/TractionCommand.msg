################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

# Fresh command creation time in Unix time. DDS writer identity determines role
std_msgs/Header header

# The supervisor permits or withdraws an epoch. Only the driver can acquire,
# set voltage, refresh its heartbeat, release or cancel a session
# Request supervised positioning. Only send voltage after confirmation
uint8 ACQUIRE=1
uint8 SET_VOLTAGE=2
uint8 HEARTBEAT=3
uint8 RELEASE=4
uint8 CANCEL=5
uint8 PERMIT=6
uint8 WITHDRAW=7
uint8 operation

# Echo status.epoch for permit, withdraw and acquire, otherwise status.session
string token

# Strictly increasing, positive and independent per publisher
uint64 sequence

# Signed requested voltage in volts for SET_VOLTAGE, exactly zero otherwise
float64 voltage
