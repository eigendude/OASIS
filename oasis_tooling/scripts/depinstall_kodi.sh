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

# Import OASIS depends paths and config
source "${SCRIPT_DIR}/env_kodi.sh"

#
# Install Kodi dependencies
#

if [[ "${OSTYPE}" != "darwin"* ]]; then
  # Refresh package metadata
  sudo apt update

  # Packages to install via apt
  APT_PACKAGES=(
    # Kodi build dependencies
    autoconf
    automake
    autopoint
    autotools-dev
    bison
    ccache
    cmake
    curl
    debhelper
    default-jre
    doxygen
    gawk
    gcc
    gdc
    gettext
    git
    gperf
    libasound2-dev
    libass-dev
    libavahi-client-dev
    libavahi-common-dev
    libbluetooth-dev
    libbluray-dev
    libbz2-dev
    libcdio-dev
    libcrossguid-dev
    libcurl4-openssl-dev
    libcwiid-dev
    libdbus-1-dev
    libdisplay-info-dev
    libdrm-dev
    libegl1-mesa-dev
    libenca-dev
    libexiv2-dev
    libflac-dev
    libflatbuffers-dev
    libfmt-dev
    libfontconfig-dev
    libfreetype6-dev
    libfribidi-dev
    libfstrcmp-dev
    libgcrypt-dev
    libgif-dev
    libgl1-mesa-dev
    libgles2-mesa-dev
    libglu1-mesa-dev
    libgnutls28-dev
    libgpg-error-dev
    libgtest-dev
    libinput-dev
    libiso9660-dev
    libjpeg-dev
    liblcms2-dev
    liblirc-dev
    libltdl-dev
    liblzo2-dev
    libmicrohttpd-dev
    libmysqlclient-dev
    libnfs-dev
    libogg-dev
    libp8-platform-dev
    libpcre2-dev
    libplist-dev
    libpng-dev
    libpulse-dev
    libshairplay-dev
    libsmbclient-dev
    libspdlog-dev
    libsqlite3-dev
    libssl-dev
    libtag1-dev
    libtiff5-dev
    libtinyxml-dev
    libtinyxml2-dev
    libtool
    libudev-dev
    libunistring-dev
    libva-dev
    libvdpau-dev
    libvorbis-dev
    libxmu-dev
    libxrandr-dev
    libxslt1-dev
    libxt-dev
    lsb-release
    meson
    nasm
    ninja-build
    nlohmann-json3-dev
    python3-dev
    python3-pil
    python3-pip
    swig
    unzip
    uuid-dev
    zip
    zlib1g-dev

    # Wayland dependencies
    libglew-dev
    libwayland-dev
    libxkbcommon-dev
    wayland-protocols
    waylandpp-dev
  )

  if [ "${ENABLE_LLD}" = "ON" ]; then
    # Optional LLD linker
    APT_PACKAGES+=(
      lld
    )
  fi

  sudo apt install -y --no-install-recommends "${APT_PACKAGES[@]}"
else
  # Kodi builds its native libraries through tools/depends on Apple platforms
  brew install \
    autoconf \
    automake \
    ccache \
    gettext \
    libtool \
    m4 \
    make \
    nasm \
    pkgconf \
    wget

  if [[ ! -x "${KODI_JAVA_HOME}/bin/javac" ]]; then
    brew install --formula "${KODI_JDK_FORMULA}"
  fi
  "${KODI_JAVA_HOME}/bin/javac" -version

  if [[ -n "${OASIS_LLVM_FORMULA:-}" ]]; then
    brew install --formula "${OASIS_LLVM_FORMULA}"
  fi

  # The full Xcode SDK is required by the native Apple dependency toolchain
  xcodebuild -version
  xcrun --sdk macosx --find clang
fi
