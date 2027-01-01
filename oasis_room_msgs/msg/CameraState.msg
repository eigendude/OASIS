################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

# T0 from the optical frame at header.stamp (sensor exposure, ROS time).
# camera is hallway, falcon, desk, satellite or station.
std_msgs/Header header
string camera
uint8 UNAVAILABLE=0
uint8 MEASURED=1
uint8 MOUNT=2
uint8 STATIONARY=3
uint8 PREDICTED=4
uint8 status
# Translation in metres, rotation in radians. Covariance order XYZ, RPY.
# Undefined for UNAVAILABLE. Holds include a drift allowance, not a new fit.
geometry_msgs/PoseWithCovariance pose
# Last visual support, last causal IMU decision, and end of coverage.
# A zero time means absent. Neither propagation nor a query renews support.
builtin_interfaces/Time observation
builtin_interfaces/Time inertial
builtin_interfaces/Time valid_until
# Map revision, beginning of this sensor epoch, and localizer publication.
builtin_interfaces/Time map_revision
builtin_interfaces/Time generation
builtin_interfaces/Time published
# MP receipt of the source state. Zero before aggregation.
builtin_interfaces/Time received
# Station's independent check against its onboard calibration at header.stamp.
uint8 GRID_UNKNOWN=0
uint8 GRID_ALIGNED=1
uint8 GRID_CONFLICT=2
uint8 station_grid
builtin_interfaces/Time station_received
# Original Station optical/1 record for this exact source exposure if available.
# Includes writer generation, calibration, status, sensor and exposure clocks,
# grid residuals (px) and contrast. Empty for missing or conflicting evidence.
string station_evidence
