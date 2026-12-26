################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################


# T0. Exposure time on camera topics, publication time on the world topic.
std_msgs/Header header
# Versioned training artifact identifier shared by all contributors.
string model_id
# Monotonic detector or fusion duration in seconds.
float64 processing_s
NeuralCone[] cones
