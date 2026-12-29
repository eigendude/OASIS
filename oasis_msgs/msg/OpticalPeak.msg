################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

# Mutually exclusive T0 rear candidate. SI units, NaN means unknown.
float64 s_m
# Detector scale and conditional variance remain distinct
float64 scale_m
float64 variance_m2
# Common registration and geometric allowance, not a standard deviation
float64 shared_m
# Detector ranking, optional likelihood, panel fraction or depth point count
float64 score
float64 likelihood
float64 support
# Native image or depth support in pixels and metres
float64 u_px
float64 v_px
float64 depth_m
# Identifier shared across candidates affected by the same calibration error
string<=96 common_id
