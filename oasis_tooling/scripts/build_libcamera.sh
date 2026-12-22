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

# Enable strict mode
set -o errexit
set -o pipefail
set -o nounset

# macOS cameras use AVFoundation. The libcamera pipelines use Linux devices.
if [[ "${OSTYPE}" != linux* ]]; then
  exit 0
fi

#
# Environment paths and configuration
#

# Get the absolute path to this script
SCRIPT_DIR="$(cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd -P)"

source "${SCRIPT_DIR}/env_cmake.sh"
source "${SCRIPT_DIR}/env_oasis_deps.sh"

LIBCAMERA_TAG="v0.8.0+rpt20261104"
LIBCAMERA_URL="https://github.com/raspberrypi/libcamera.git"

LIBCAMERA_DIRECTORY="$(realpath "${BUILD_DIRECTORY}")/libcamera"
LIBCAMERA_SOURCE_DIR="${LIBCAMERA_DIRECTORY}/src"
LIBCAMERA_BUILD_DIR="${LIBCAMERA_DIRECTORY}/build-${LIBCAMERA_TAG}"

#
# Prepare libcamera
#

# Keep generated version metadata and Meson downloads in the checkout
OASIS_SOURCE_OUTPUTS=(
  --exclude=/.tarball-version
  --exclude=/subprojects/libpisp/
  --exclude=/subprojects/libyuv/
  --exclude=/subprojects/packagecache/
  --exclude=/subprojects/.wraplock
)

prepare_git_source "${LIBCAMERA_SOURCE_DIR}" "${LIBCAMERA_URL}" \
  "refs/tags/${LIBCAMERA_TAG}" \
  "${CONFIG_DIRECTORY}/libcamera/0001-Serialize-RPi-request-completion.patch"

# git describe skips the lightweight Raspberry Pi tag. Write the version
# file that Meson uses for release tarballs.
printf '%s\n' "${LIBCAMERA_TAG#v}" > "${LIBCAMERA_SOURCE_DIR}/.tarball-version"

#
# Configure libcamera
#

meson_setup_args=(setup)
if [[ -f "${LIBCAMERA_BUILD_DIR}/meson-private/coredata.dat" ]]; then
  meson_setup_args+=(--reconfigure)
fi

# Use the pinned libpisp wrap so warm builds select the same PiSP source
# revision as a fresh build.
meson "${meson_setup_args[@]}" "${LIBCAMERA_BUILD_DIR}" "${LIBCAMERA_SOURCE_DIR}" \
  --prefix "$(realpath -m "${OASIS_DEPENDS_INSTALL_DIRECTORY}")" \
  --libdir lib \
  --buildtype release \
  --auto-features=disabled \
  --force-fallback-for=libpisp \
  -Dpipelines=all \
  -Dipas=rpi/vc4,rpi/pisp \
  -Dv4l2=enabled \
  -Dgstreamer=enabled \
  -Dtest=false \
  -Dlc-compliance=disabled \
  -Dcam=enabled \
  -Dqcam=disabled \
  -Dpython.platlibdir="lib/python${PYTHON_VERSION}/site-packages" \
  -Ddocumentation=disabled \
  -Dpycamera=enabled

#
# Build and install libcamera
#

meson compile -C "${LIBCAMERA_BUILD_DIR}" \
  --jobs "${CMAKE_BUILD_PARALLEL_LEVEL:-$(getconf _NPROCESSORS_ONLN)}"
meson install -C "${LIBCAMERA_BUILD_DIR}" --no-rebuild
