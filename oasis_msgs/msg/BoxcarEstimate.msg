################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

# Observation exposure time or tracker prediction time. The rail coordinate
# increases from J0 toward J1. Positions are periodic in the surveyed loop.
std_msgs/Header header
float64 position_m
float64 velocity_mps
# Row-major covariance of [position, velocity] in SI units. A negative
# velocity variance marks a visual observation without valid optical flow.
float64[4] covariance

# Views with new evidence, also retained in the posterior. Station can
# provide a direct fix alone. Reused confirmations add no bits.
uint8 STATION=1
uint8 HALLWAY=2
uint8 FALCON=4
uint8 cameras

# Residual projection correction on the full rectified Falcon grid. These
# values have meaning only when FALCON contributed to the accepted fix.
float32 offset_u_px
float32 offset_v_px
