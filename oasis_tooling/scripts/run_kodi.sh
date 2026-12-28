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

if [[ "${OSTYPE}" == "darwin"* ]]; then
  # Keep Fast DDS sends from blocking while Kodi removes camera subscriptions
  export FASTDDS_BUILTIN_TRANSPORTS="${FASTDDS_BUILTIN_TRANSPORTS:-DEFAULT?non_blocking=true}"

  # Use the local Kodi checkout's Release build when present
  documents_directory="$(cd "${STACK_DIRECTORY}/.." && pwd -P)"
  release_binary="${documents_directory}/kodi/build/Release/Kodi.app/Contents/MacOS/Kodi"
  if [[ -x "${release_binary}" ]]; then
    KODI_BINARY="${release_binary}"
  fi
fi

kodi_executable="${OASIS_KODI_EXECUTABLE:-${KODI_BINARY}}"
if [[ ! -x "${kodi_executable}" ]]; then
  echo "Kodi executable unavailable at ${kodi_executable}. Run ${SCRIPT_DIR}/build_kodi.sh or set OASIS_KODI_EXECUTABLE." >&2
  exit 1
fi

# Let macOS apply Local Network permission to the selected Kodi app
if [[ "${OSTYPE}" == darwin* && "${kodi_executable}" == *.app/Contents/MacOS/Kodi ]]; then
  exec python3 -m oasis_drivers.launch.fastdds /bin/bash \
    "${SCRIPT_DIR}/open_kodi_macos.sh" "${kodi_executable%/Contents/MacOS/Kodi}" "$@"
fi

exec python3 -m oasis_drivers.launch.fastdds "${kodi_executable}" "$@"
