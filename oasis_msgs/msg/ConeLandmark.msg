################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

# Location ID is stable across short outages. Physical identity after
# handling can be unknown even if a location has been reoccupied.
uint64 id
string object_class
string state
bool identity_uncertain
int64 first_ns
int64 last_ns
int64 changed_ns
# ROS exposure times in ns. Desk, Falcon, Hallway. Zero means never.
int64[3] support_ns
uint32[3] hits
bool[3] visible
# Heuristic support fraction [0,1], then uncalibrated logit and utility
# differences. Lower and upper coincide on a certified margin.
float64 existence
float64 correspondence
float64 margin
float64 margin_upper
uint32 competitors
# Conditional T0 estimate with original source exposures and Jacobians.
TrafficCone estimate
# Best conflicting group(s), T0 base centres in metres.
geometry_msgs/Point[] alternatives
