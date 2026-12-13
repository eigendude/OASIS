################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See the file LICENSE.txt for more information.
#
################################################################################

# Normalized image coordinates in MediaPipe index order for one person.
# Z is relative to each model's origin and cannot be compared across groups.
Landmark[33] body

# Empty if no nearby detection matched the nose or respective body wrist.
# Left and right are the subject's anatomical sides.
Landmark[<=478] face
Landmark[<=21] left_hand
Landmark[<=21] right_hand
