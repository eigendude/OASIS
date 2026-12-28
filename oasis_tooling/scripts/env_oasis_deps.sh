#!/bin/bash
################################################################################
#
#  Copyright (C) 2022-2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See the file LICENSE.txt for more information.
#
################################################################################

# Enable strict mode
set -o errexit
set -o pipefail
set -o nounset

#
# Environment paths and configuration
#

# Get the absolute path to this script
SCRIPT_DIR="$(cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd -P)"

# Import ROS 2 paths and config
source "${SCRIPT_DIR}/env_ros2_desktop.sh"

#
# Directory definitions
#

# Directory for OASIS dependency build files
OASIS_DEPENDS_DIRECTORY="${BUILD_DIRECTORY}/oasis-depends-${ROS2_DISTRO}"

# Directory for OASIS dependency sources
OASIS_DEPENDS_SOURCE_DIRECTORY="${OASIS_DEPENDS_DIRECTORY}/src"

# Directory for OASIS dependency installed files
OASIS_DEPENDS_INSTALL_DIRECTORY="${OASIS_DEPENDS_DIRECTORY}/install"

# Match CMAKE_SYSTEM_NAME when evaluating platform dependencies in package.xml
OASIS_PLATFORM="$(uname -s)"
export OASIS_PLATFORM

export OASIS_ENABLE_PCL=ON
if [[ "${OSTYPE}" == "darwin"* ]]; then
  # Homebrew's PCL dependency chain builds Qt Multimedia with Xcode 15 or newer
  xcode_major="$(xcodebuild -version 2>/dev/null | awk -F'[ .]' '/^Xcode / {print $2}' || true)"
  if [[ -n "${xcode_major}" && "${xcode_major}" -lt 15 ]]; then
    export OASIS_ENABLE_PCL=OFF
  fi

  OPENCL_HPP_PREFIX="$(brew --prefix opencl-clhpp-headers)"
  export CMAKE_PREFIX_PATH="${OPENCL_HPP_PREFIX}${CMAKE_PREFIX_PATH:+:${CMAKE_PREFIX_PATH}}"
fi

#
# Package definitions
#

# C++ bindings for rolling cv_bridge, also used with the system Python
NANOBIND_VERSION=3.1.0
NANOBIND_DIRECTORY="${BUILD_DIRECTORY}/nanobind"

# libfreenect2 source directory
LIBFREENECT2_SOURCE_DIRECTORY="${OASIS_DEPENDS_SOURCE_DIRECTORY}/depends/libfreenect2"

# udev fules for libfreenect2
LIBFREENECT2_UDEV_DIRECTORY="${LIBFREENECT2_SOURCE_DIRECTORY}/platform/linux/udev"
