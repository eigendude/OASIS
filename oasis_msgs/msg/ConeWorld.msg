################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

# T0 at publication, ROS clock. Evidence retains original exposure stamps.
std_msgs/Header header
string model_id
string calibration
float64 processing_s
uint32 hypotheses
uint32 components
uint32 search_nodes
float64 utility
float64 gap_bound
bool truncated
bool[3] registration_shift
ConeLandmark[] landmarks
