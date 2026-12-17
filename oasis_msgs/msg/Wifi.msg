################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#
################################################################################

# One Wi-Fi poll. The stamp is the ROS time at publication.
std_msgs/Header header

# Logical system ID used for the topic and router SSH destination
string system_id
string router

# Local time on the polling host (ISO 8601 with UTC offset) and weekday name
string local_time
string local_weekday

# Empty on success. A failed router poll has no radios.
string error
WifiRadio[] radios
