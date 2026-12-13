#!/bin/bash
################################################################################
#
#  Copyright (C) 2021-2026 Garrett Brown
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

# Import Rust paths and config
source "${SCRIPT_DIR}/env_rust.sh"

# Import CMake paths and config
source "${SCRIPT_DIR}/env_cmake.sh"

# Import ROS 2 paths and config
source "${SCRIPT_DIR}/env_ros2_desktop.sh"

#
# Build configuration
#

# Default values
MAKE_FLAGS="${MAKEFLAGS:-}"

# Use Release for nested CMake builds as well as colcon packages
export CMAKE_BUILD_TYPE=Release

# Re-detect the Qt bindings and qmake in existing Lyrical workspaces
COLCON_FLAGS="--merge-install \
  --cmake-args \
    -Upython_qt_binding_QT_MAJOR_VERSION \
    -Upython_qt_binding_QMAKE_EXECUTABLE \
    -DBUILD_TESTING=OFF \
    -DRMW_IMPLEMENTATION=${RMW_IMPLEMENTATION} \
    -DCMAKE_BUILD_TYPE=${CMAKE_BUILD_TYPE} \
    -DCMAKE_C_COMPILER_LAUNCHER=ccache \
    -DCMAKE_CXX_COMPILER_LAUNCHER=ccache \
    -DCMAKE_PREFIX_PATH=${ROS2_CMAKE_PREFIX_PATH}${CMAKE_PREFIX_PATH:+;${CMAKE_PREFIX_PATH}} \
"

if [[ -n "${CMAKE_BUILD_PARALLEL_LEVEL:-}" ]]; then
  MAKE_FLAGS+=" -j${CMAKE_BUILD_PARALLEL_LEVEL}"
fi

# macOS flags
if [[ "${OSTYPE}" == "darwin"* ]]; then
  if [[ ! -x "${PYTHON_VENV_DIRECTORY}/bin/colcon" ]]; then
    echo "Run depinstall_ros2_desktop.sh to install the macOS build tools" >&2
    exit 1
  fi

  # CMake 3.31 runs install_name_tool even when matching timestamps skip the
  # copy. Recopy files so each RPATH edit starts from the build artifact.
  export CMAKE_INSTALL_ALWAYS=ON

  # Keep yaml-0.1 include and library paths valid across Homebrew upgrades
  export PKG_CONFIG_YAML_0_1_PREFIX="$(brew --prefix libyaml)"

  # Refresh FindPkgConfig's cached YAML paths from earlier builds
  COLCON_FLAGS+=" \
    -U*YAML_PKG_CONFIG* \
    -DCMAKE_INSTALL_RPATH=${ROS2_INSTALL_DIRECTORY}/lib \
    -DCMAKE_INSTALL_RPATH_USE_LINK_PATH=ON \
    ${ROS2_PYTHON_CMAKE_ARGS} \
    -Dpybind11_DIR=$(python3 -m pybind11 --cmakedir) \
  "

  # Report independent package failures in the same build pass
  COLCON_FLAGS+=" --continue-on-error"
fi

# Uncomment these to force building in serial
#MAKE_FLAGS+=" -j1 -l1"
#COLCON_FLAGS+=" --executor sequential --event-handlers console_direct+"

#
# Build ROS 2 with colcon
#

echo "Building ROS 2..."

(
  cd "${ROS2_DESKTOP_DIRECTORY}"

  MAKEFLAGS="${MAKE_FLAGS}" \
    colcon build \
      ${COLCON_FLAGS}
)
