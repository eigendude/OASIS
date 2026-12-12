################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

# Conductor decision time, or snapshot time for a periodic update
std_msgs/Header header

# Triggering PeripheralInput identity and source stamp in ns. Empty and zero
# for periodic snapshots and stops without an input report
string input_address
int64 input_stamp_ns

# True if the input passed the driver gate. B can latch or clear the stop
# even when the report is rejected for driving
bool input_accepted

# Active selection (free, kid, park or hold). E-stop inhibits it separately
string mode
bool estop
bool awaiting_neutral

# Signed request after mode selection and before optional boost, in units
# of nominal voltage. A ramped park request already includes boost
float64 requested_command

# Signed target after limiting, boost and deadband, in V
float64 target_voltage

# Signed software output [-1, 1] and DIR state even at zero duty.
# These describe the motor command, without implying hardware feedback
float64 duty_cycle
bool reverse
