################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

# T0. Exposure time on a detector topic, publication time on the world
# topic. An empty list is valid negative evidence, never a stale map.
std_msgs/Header header
# Monotonic duration of the detector or association pass, seconds.
float64 processing_s
TrafficCone[] cones
