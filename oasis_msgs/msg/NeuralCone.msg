################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################


# One upright 35 mm cone hypothesis. The footprint, exposure support,
# geometry and error model follow TrafficCone. Each observation's score
# is the single-view neural logit in the model specified by the batch.
TrafficCone fix
# Classification logit from the set of contributing views, uncalibrated.
float32 logit
# Eight latent values per view, in the order of fix.observations.
# Keep the model identity with this array. Concatenate only once per eye.
float32[] features
