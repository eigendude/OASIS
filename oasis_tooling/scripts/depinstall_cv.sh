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
# Install build dependencies (everything but macOS)
#

if [[ "${OSTYPE}" != "darwin"* ]]; then
  # Refresh package metadata
  sudo apt update

  # Select the GStreamer development package for this Ubuntu release
  source /etc/os-release

  if dpkg --compare-versions "${VERSION_ID}" ge "26.04"; then
    GSTREAMER_PLUGINS_DEV_PACKAGE=libgstreamer-plugins-extra1.0-dev
  else
    GSTREAMER_PLUGINS_DEV_PACKAGE=libgstreamer-plugins-good1.0-dev
  fi

  # Packages to install via apt
  APT_PACKAGES=(
    # Core build tooling and compilers
    build-essential
    ccache
    cmake
    gfortran
    git
    make
    nasm
    pkg-config
    tar
    wget

    # Python support is needed for the OpenCV Python bindings that are built during
    # the compilation process
    python3-dev
    # python3-numpy # Provided by pip
    python3-pip
    python3-setuptools
    python3-wheel

    # Video codecs and media frameworks
    # Note that libgstreamer-plugins-bad1.0-dev depends on libopencv-dev, which we
    # do not want to install since we are building our own OpenCV
    libavcodec-dev
    libavformat-dev
    libavutil-dev
    libgstreamer-plugins-base1.0-dev
    "${GSTREAMER_PLUGINS_DEV_PACKAGE}"
    libgstreamer1.0-dev
    libswscale-dev

    # Image format libraries
    libavif-dev
    libjpeg-dev
    libopenexr-dev
    libopenjp2-7-dev
    libpng-dev
    libtiff-dev
    libwebp-dev
    zlib1g-dev

    # Useful camera / video I/O backends (often helpful for OpenCV)
    libdc1394-dev
    libv4l-dev

    # Math, optimization, and linear algebra backends
    libceres-dev
    libeigen3-dev
    libhdf5-dev
    liblapack-dev
    liblapacke-dev
    libmetis-dev
    libopenblas-dev
    libsuitesparse-dev

    # Google logging library and command-line flags
    libgflags-dev
    libgoogle-glog-dev

    # Protocol Buffers
    libprotobuf-dev
    protobuf-compiler

    # Text rendering and font support
    libfreetype6-dev
    libharfbuzz-dev

    # Optional modules and extras
    libleptonica-dev
    libtbb-dev
    libtesseract-dev
    libva-dev
  )

  sudo apt install -y --no-install-recommends "${APT_PACKAGES[@]}"
fi

#
# Install build dependencies (macOS)
#

if [[ "${OSTYPE}" == "darwin"* ]]; then
  SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"

  # Homebrew's build sandbox can deny access to a checkout under $HOME
  # Start outside it so tools like GMP's autoreconf can resolve $PWD
  cd /
  "${SCRIPT_DIR}/install_python.sh"

  brew install --formula \
    ccache \
    ceres-solver \
    eigen \
    ffmpeg \
    freetype \
    gflags \
    glog \
    harfbuzz \
    hdf5 \
    jpeg-turbo \
    libavif \
    libdc1394 \
    libpng \
    libtiff \
    openblas \
    openexr \
    openjpeg \
    pkgconf \
    protobuf \
    suite-sparse \
    tbb \
    tesseract \
    webp \
    wget \
    zlib
fi

#
# Remove PyPI OpenCV wheels
#

if [[ "${OSTYPE}" != "darwin"* ]]; then
  OPENCV_PIP_PACKAGES=(
    opencv-python
    opencv-contrib-python
    opencv-python-headless
  )

  sudo python3 -m pip uninstall -y \
    --break-system-packages \
    "${OPENCV_PIP_PACKAGES[@]}"
fi
