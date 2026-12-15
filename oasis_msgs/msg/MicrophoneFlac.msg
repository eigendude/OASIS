################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

# First sample capture time (Station wall clock, corrected for ALSA backlog)
std_msgs/Header header

# Original recording directory name and zero-based mono sample offset
string session_id
uint64 first_frame

# Native 48 kHz signed 16-bit mono. One block of at most 20 ms
uint32 sample_rate
uint16 sample_count

# Cumulative discarded live blocks at the publisher, independent of DDS loss
uint64 dropped_blocks

# One self-contained FLAC stream, with its own STREAMINFO and audio frame
uint8[<=4096] flac
