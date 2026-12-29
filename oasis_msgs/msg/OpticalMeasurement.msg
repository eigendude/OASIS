################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

# One original exposure on a single camera channel. All times are integer
# nanoseconds. Zero for missing epochs, -1 for unknown durations, NaN for
# unknown floating-point quantities. This record grants no control authority.
uint8 VERSION=1
uint8 version
uint8 STATION=1
uint8 HALLWAY=2
uint8 FALCON=4
uint8 DEPTH=8
uint8 DESK=16
uint8 source_bit
bool native
# Camera generation, original sensor sequence and timestamp
uint64 generation
uint64 frame_sequence
int64 sensor_ns
string<=64 clock_id
string<=96 publisher_id
string<=96 detector
bool continuous
# Exposure mapped to the original video ROS header, Unix time
int64 exposure_ns
int64 aperture_ns
float64 timing_sd_ns
# SHA-256 of original payload and predecessor, empty parent for revision 1
string<=64 digest
string<=64 parent
uint32 revision
string<=64 calibration
string<=64 track_sha256
string<=96 registration_id
string<=128 registration_source
int64 registration_age_ns
bool registered
float64 confidence
# An exact miss differs from removal of a prior observation
uint8 OBSERVED=1
uint8 PROVISIONAL=2
uint8 MISS=3
uint8 AMBIGUOUS=4
uint8 REJECTED=5
uint8 RETRACT=6
uint8 status
bool supported
OpticalPeak[<=2] candidates
# Optional metric depth triples from J0 at 12 mm pitch. At most 2048
# triples of match, blocked and coverage fractions, each in [0,1].
float32[<=6144] corridor
bool quantized
# Producer monotonic processing interval
int64 available_mono_ns
int64 start_mono_ns
int64 done_mono_ns
# Unix time at completion, publication and original receiver callback
int64 done_ns
int64 published_ns
int64 received_ns
