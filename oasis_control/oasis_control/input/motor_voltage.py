################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Motor voltage targets for Station's normalized controller commands."""

# Nominal motor-voltage target for cruise or full A-button input, in volts
NOMINAL_MOTOR_VOLTAGE: float = 7.30

# Maximum motor-voltage target allowed while X is pressed, in volts
MAX_MOTOR_VOLTAGE: float = 8.45
