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

# Import OpenCV configuration so runtime libraries are on the search path
source "${SCRIPT_DIR}/env_cv.sh"

# Import OASIS dependency paths and config
source "${SCRIPT_DIR}/env_oasis_deps.sh"

#
# Directory definitions
#

# Directory for OASIS build files
OASIS_DIRECTORY="${BUILD_DIRECTORY}/oasis-${ROS2_DISTRO}"

# Directory for OASIS sources
OASIS_SOURCE_DIRECTORY="${OASIS_DIRECTORY}/src"

# Directory for OASIS installed files
OASIS_INSTALL_DIRECTORY="${OASIS_DIRECTORY}/install"

# Directory for OASIS installed data files
OASIS_DATA_DIRECTORY="${OASIS_INSTALL_DIRECTORY}/share"

if [[ "${OSTYPE}" == "darwin"* && "${OASIS_ENABLE_PCL}" == ON ]]; then
  # PCL uses Homebrew's keg-only OpenMP headers and runtime with Apple Clang
  export OpenMP_ROOT="${OpenMP_ROOT:-$(brew --prefix libomp)}"
fi

# Visualization needs std::bit_cast and ranges algorithms missing in Xcode 14
if [[ "${xcode_major:-}" == 14 && -z "${CXX:-}" ]]; then
  OASIS_LLVM_FORMULA=llvm@21
  export CXX="$(brew --prefix "${OASIS_LLVM_FORMULA}")/bin/clang++"
fi
