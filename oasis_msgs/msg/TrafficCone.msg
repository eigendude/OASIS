################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

# Zero for an unassociated candidate. Track IDs are local to a process.
uint64 id
geometry_msgs/Point base_m
float64 height_m
# 3x3 row-major T0 XYZ, m^2. Conditional on association, upright geometry
# and calibration. Camera term bounds unknown correlations between views.
float64[9] covariance
float64[9] pixel_covariance
# Single-view fixes condition on the T0 tabletop. Sensitivity to an
# unknown support elevation in m/m. No surveyed elevation error supplied.
bool tabletop
float64[3] support_jacobian
# Unresolved effects excluded from the statistical model.
string[] unresolved
# One exposure per distinct contributing camera.
ConeObservation[] observations
