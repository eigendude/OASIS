#!/bin/bash
################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See the file LICENSE.txt for more information.
#
################################################################################

set -euo pipefail

# Launch Services starts the app outside the caller's shell environment.
# Forward the ROS overlay and the profile chosen by the Fast DDS launcher.
bundle="$1"
shift
options=()
for key in PATH LD_LIBRARY_PATH DYLD_LIBRARY_PATH PYTHONPATH AMENT_PREFIX_PATH \
           CMAKE_PREFIX_PATH COLCON_PREFIX_PATH ROS_DISTRO ROS_VERSION \
           ROS_NAMESPACE ROS_PYTHON_VERSION ROS_PACKAGE_PATH ROS_DOMAIN_ID \
           ROS_AUTOMATIC_DISCOVERY_RANGE ROS_STATIC_PEERS ROS_DISCOVERY_SERVER \
           ROS2_EASY_MODE ROS_LOCALHOST_ONLY RMW_IMPLEMENTATION \
           RMW_FASTRTPS_USE_QOS_FROM_XML FASTDDS_BUILTIN_TRANSPORTS \
           FASTDDS_DEFAULT_PROFILES_FILE FASTRTPS_DEFAULT_PROFILES_FILE \
           SKIP_DEFAULT_XML_FILE; do
  if [[ -n "${!key:-}" ]]; then
    options+=(--env "$key=${!key}")
  fi
done

exec /usr/bin/open -W -n "${options[@]}" "$bundle" --args "$@"
