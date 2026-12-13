################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See the file LICENSE.txt for more information.
#
################################################################################

# Original image stamp and optical frame, including frames with no detections
std_msgs/Header header

# One entry per detected body, in the same order as pose_landmarks
CombinedPose[] poses
