# Copyright (C) 2026 Garrett Brown
# This file is part of OASIS - https://github.com/eigendude/OASIS
# SPDX-License-Identifier: Apache-2.0
# See the file LICENSE.txt for more information.

# Shadow estimate. T0 from each frame, metres and fixed-axis radians.
std_msgs/Header header
builtin_interfaces/Time visual_stamp
builtin_interfaces/Time lid_stamp
uint64 generation
string calibration
geometry_msgs/PoseWithCovariance base
geometry_msgs/PoseWithCovariance optical
geometry_msgs/Pose panel
# Opening from closed, radians and rad/s. Rate requires two distinct samples.
float64 opening
float64 opening_rate
bool rate_valid
# Conditional covariance excludes unresolved systematic terms.
string unresolved
geometry_msgs/Vector3 velocity_t0
geometry_msgs/Vector3 angular_velocity_base
geometry_msgs/Vector3 gyro_bias
geometry_msgs/Vector3 accel_bias
bool stationary
