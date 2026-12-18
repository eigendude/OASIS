################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

# First sample time in the Station wall clock, corrected for ALSA backlog
std_msgs/Header header

# Unique recording directory name and zero-based offset in archived PCM frames
string session_id
uint64 first_frame

# Native mono signed 16-bit little-endian PCM, rate in frames per second
uint32 sample_rate
uint8[] pcm
