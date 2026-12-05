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

export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
export ROS_NAMESPACE="${ROS_NAMESPACE:-oasis}"

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
source "${SCRIPT_DIR}/env_kodi.sh"

if [[ ! -r "${OASIS_INSTALL_DIRECTORY}/setup.bash" ]]; then
  echo "Missing OASIS install at ${OASIS_INSTALL_DIRECTORY}. Run ${SCRIPT_DIR}/build_oasis.sh" >&2
  exit 1
fi

set +u
source "${OASIS_INSTALL_DIRECTORY}/setup.bash"
set -u

export FASTDDS_DEFAULT_PROFILES_FILE="${FASTDDS_DEFAULT_PROFILES_FILE:-${OASIS_INSTALL_DIRECTORY}/share/oasis_drivers_py/fastdds.xml}"

if [[ "${OSTYPE}" == "darwin"* ]]; then
  # Keep Fast DDS sends from blocking while Kodi removes camera subscriptions
  if [[ "${FASTDDS_BUILTIN_TRANSPORTS:-UDPv4}" == UDPv4 ]]; then
    export FASTDDS_BUILTIN_TRANSPORTS="UDPv4?non_blocking=true"
  fi

  # Use the local Kodi checkout's Debug build when present
  documents_directory="$(cd "${STACK_DIRECTORY}/.." && pwd -P)"
  debug_binary="${documents_directory}/kodi/build/Debug/Kodi.app/Contents/MacOS/Kodi"
  if [[ -x "${debug_binary}" ]]; then
    KODI_BINARY="${debug_binary}"
  fi
fi

kodi_executable="${OASIS_KODI_EXECUTABLE:-${KODI_BINARY}}"
if [[ ! -x "${kodi_executable}" ]]; then
  echo "Kodi executable unavailable at ${kodi_executable}. Run ${SCRIPT_DIR}/build_kodi.sh or set OASIS_KODI_EXECUTABLE." >&2
  exit 1
fi

exec "${kodi_executable}" "$@"
