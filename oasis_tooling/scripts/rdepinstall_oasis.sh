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

# Import OASIS paths and config
source "${SCRIPT_DIR}/env_oasis.sh"

#
# Load OASIS dependency environment
#

set +o nounset
source "${OASIS_DEPENDS_INSTALL_DIRECTORY}/setup.bash"
set -o nounset

#
# Install OASIS runtime dependencies
#

# Keep the NumPy build selected for this CPU when resolving transitive requirements
NUMPY_PYTHON_BIN="python3" "${SCRIPT_DIR}/install_numpy.sh"
numpy_constraint="$(mktemp "${TMPDIR:-/tmp}/oasis-numpy.XXXXXXXX")"
trap 'rm -f "${numpy_constraint}"' EXIT
python3 -c 'import numpy; print(f"numpy=={numpy.__version__}")' > "${numpy_constraint}"

if [[ "${OSTYPE}" == "darwin"* ]]; then
  # FLAC command for studies and libFLAC for live microphone packets
  brew install --formula flac
  python3 -m pip install --upgrade \
    --constraint "${numpy_constraint}" \
    black \
    Deprecated \
    flake8 \
    isort \
    matplotlib \
    mypy \
    paho-mqtt \
    psutil \
    pyobjc-framework-Cocoa \
    pyserial \
    semver \
    'sounddevice~=0.5' \
    'git+https://github.com/eigendude/pymata-express@master#egg=pymata-express' \
    telemetrix-aio \
    tox

  # Check installed OASIS runtime requirements when its packages are available
  if [[ -f "${OASIS_INSTALL_DIRECTORY}/local_setup.bash" ]]; then
    set +o nounset
    source "${OASIS_INSTALL_DIRECTORY}/local_setup.bash"
    set -o nounset
  fi
  python3 -m pip check
  exit 0
fi

# Refresh package metadata
sudo apt update

# Packages to install via apt
APT_PACKAGES=(
  # Needed for resolving hostnames for WoL
  avahi-daemon
  avahi-utils

  # The FLAC command also pulls in the native libFLAC runtime
  flac

  # Python dependencies
  python3-psutil
  python3-serial

  # WiFi and network management
  network-manager

  # Useful linux tools
  bmon
  htop

  # Python development tools
  black
  flake8
  isort
  mypy
  tox

  # I2C debugging tools
  i2c-tools

  # For hwclock to handle RTCs
  util-linux-extra
)

# Install display controllers
if [[ ${PLATFORM_ARCH} == i*86 ]] || [[ ${PLATFORM_ARCH} == x86_64 ]]; then
  APT_PACKAGES+=(
    cec-utils
    ddcutil
    vbetool
  )
fi

sudo apt install -y --no-install-recommends "${APT_PACKAGES[@]}"

# Packages to install via pip
PYTHON_PACKAGES=(
  pip \
  psutil \
  git+https://github.com/eigendude/pymata-express@master#egg=pymata-express \
  pyserial \
  setuptools \
  telemetrix-aio \
  tox \
)

# Install Matplotlib from pip to ensure Mediapipe's 3-D tooling has the newer
# wheel even when an older apt package is already present on the system.
PYTHON_PACKAGES+=(
  matplotlib
)

# Install into the management account used by the OASIS services. This lets
# pip reuse the verified system NumPy and leave APT-owned packages in place.
python3 -m pip install \
  --user \
  --upgrade \
  --constraint "${numpy_constraint}" \
  --break-system-packages \
  "${PYTHON_PACKAGES[@]}"
