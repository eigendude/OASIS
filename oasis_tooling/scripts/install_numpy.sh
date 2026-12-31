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

NUMPY_PYTHON_BIN="${NUMPY_PYTHON_BIN:-python3}"

# macOS dependencies belong to the repository's virtual environment
NUMPY_INSTALL_COMMAND=(sudo env PIP_ROOT_USER_ACTION=ignore)
if [[ "${OSTYPE}" == "darwin"* ]]; then
  if ! "${NUMPY_PYTHON_BIN}" -c \
    'import sys; sys.exit(sys.prefix == sys.base_prefix)'; then
    echo 'ERROR: load the OASIS Python environment before installing NumPy and SciPy' >&2
    exit 1
  fi
  NUMPY_INSTALL_COMMAND=(env)
fi

check_numpy() {
  "${NUMPY_PYTHON_BIN}" -c \
    'import numpy; print(numpy.__version__, numpy.__file__)'
}

install_numpy_without_simd() {
  echo "Installing NumPy without CPU SIMD dispatch..."

  "${NUMPY_INSTALL_COMMAND[@]}" \
    "${NUMPY_PYTHON_BIN}" -m pip install \
    --upgrade \
    --force-reinstall \
    --break-system-packages \
    --no-binary=numpy \
    --no-cache-dir \
    -Csetup-args=-Dcpu-baseline=none \
    -Csetup-args=-Dcpu-dispatch=none \
    numpy
}

echo "Checking for NumPy and SciPy upgrades..."

# Resolve compatible NumPy and SciPy releases together
"${NUMPY_INSTALL_COMMAND[@]}" \
  "${NUMPY_PYTHON_BIN}" -m pip install \
  --upgrade \
  --break-system-packages \
  numpy scipy

numpy_status=0
check_numpy || numpy_status=$?

if [[ "${numpy_status}" -eq 132 ]] &&
  [[ "$(uname -m)" == "x86_64" ]]
then
  echo "NumPy failed with SIGILL on x86-64."
  install_numpy_without_simd
  check_numpy
elif [[ "${numpy_status}" -ne 0 ]]; then
  echo "NumPy import failed with status ${numpy_status}." >&2
  exit "${numpy_status}"
fi

# Load a compiled SciPy module against the selected NumPy
"${NUMPY_PYTHON_BIN}" -c \
  'import scipy.linalg; print(scipy.__version__, scipy.__file__)'
