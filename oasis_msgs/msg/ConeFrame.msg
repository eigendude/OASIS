################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

# Local camera evidence, even on empty frames. Pose and intrinsics refer
# to the same rectified grid and exposure as proposals. BGR in [0,255].
NeuralConeArray proposals
string camera
string optical_frame
string calibration
geometry_msgs/PoseWithCovariance camera_in_t0
float64[9] k
float32[3] mean_bgr
# Only fresh independently observed poses are sent. Zero epochs for
# legacy poses. Motion or reset prevents negative visibility votes.
bool unsettled
int64 generation_ns
int64 revision_ns
