#!/bin/bash
################################################################################
#
#  Copyright (C) 2025-2026 Garrett Brown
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
# MediaPipe configuration
#

# Version
MEDIAPIPE_VERSION="1.4.0"

# URL
MEDIAPIPE_URL="https://github.com/google-ai-edge/mediapipe.git"

#
# Environment paths and config
#

# Get the absolute path to this script
SCRIPT_DIR="$(cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd -P)"

# Import common paths and config
source "${SCRIPT_DIR}/env_common.sh"

# Import OpenCV paths and config
source "${SCRIPT_DIR}/env_cv.sh"

#
# Directory and path definitions
#

# Subdirectory for MediaPipe build files
MEDIAPIPE_CONFIG_DIR="${CONFIG_DIRECTORY}/mediapipe"
MEDIAPIPE_DIRECTORY="${BUILD_DIRECTORY}/mediapipe"

# Define top-level directories
MEDIAPIPE_BIN_DIR="${MEDIAPIPE_DIRECTORY}/bin"
MEDIAPIPE_SOURCE_DIR="${MEDIAPIPE_DIRECTORY}/src/mediapipe-${MEDIAPIPE_VERSION}"
MEDIAPIPE_BUILD_DIR="${MEDIAPIPE_SOURCE_DIR}/bazel-bin"
MEDIAPIPE_INSTALL_DIR="${MEDIAPIPE_DIRECTORY}/install"
MEDIAPIPE_OPENCV_DIR="${MEDIAPIPE_DIRECTORY}/opencv"
MEDIAPIPE_WHEELHOUSE="${MEDIAPIPE_WHEELHOUSE:-${MEDIAPIPE_INSTALL_DIR}/wheels}"

# CI disables the local disk cache by setting an empty path
MEDIAPIPE_BAZEL_DISK_CACHE="${MEDIAPIPE_BAZEL_DISK_CACHE-${XDG_CACHE_HOME:-${HOME}/.cache}/oasis/mediapipe}"
if [[ -n "${MEDIAPIPE_BAZEL_DISK_CACHE}" && "${MEDIAPIPE_BAZEL_DISK_CACHE}" != /* ]]; then
  MEDIAPIPE_BAZEL_DISK_CACHE="${PWD}/${MEDIAPIPE_BAZEL_DISK_CACHE}"
fi

# Native library installed for ROS components
MEDIAPIPE_LIBRARY_SUFFIX="so"
if [[ "${OSTYPE}" == "darwin"* ]]; then
  MEDIAPIPE_LIBRARY_SUFFIX="dylib"
fi
MEDIAPIPE_LIBRARY="liboasis_mediapipe.${MEDIAPIPE_LIBRARY_SUFFIX}"

# Expose the MediaPipe install directories to CMake
if [ -n "${CMAKE_PREFIX_PATH:-}" ]; then
  export CMAKE_PREFIX_PATH="${MEDIAPIPE_INSTALL_DIR}:${CMAKE_PREFIX_PATH}"
else
  export CMAKE_PREFIX_PATH="${MEDIAPIPE_INSTALL_DIR}"
fi
