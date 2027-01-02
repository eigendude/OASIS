#!/bin/bash
################################################################################
#
#  Copyright (C) 2022-2027 Garrett Brown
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

# Station owns a planned outage, including verification and recovery.
# Never fall through to the fleet-wide edit loop on a missing release.
if [[ $(hostname -s) == station ]]; then
  exec /bin/bash "$SCRIPT_DIR/station/replace.sh" uninstall "$@"
fi

# Import OASIS paths and config
source "${SCRIPT_DIR}/env_oasis.sh"

# Directory where systemd services are installed
SYSTEMD_SERVICE_DIRECTORY="/etc/systemd/system/"
FALCON_CPU_CAP_SERVICE="oasis_falcon_cpu_cap.service"

# Directory for udev rules
UDEV_RULE_DIRECTORY="/etc/udev/rules.d"

#
# Uninstall systemd services
#

if [[ "${OSTYPE}" != "darwin"* ]]; then
  shopt -s nullglob
  for OASIS_PACKAGE in \
    oasis_control \
    oasis_drivers_py \
    oasis_perception_py \
    oasis_visualization \
  ; do
    for SYSTEMD_SERVICE in "${OASIS_DATA_DIRECTORY}/${OASIS_PACKAGE}/systemd/"*.service; do
      SYSTEMD_TIMER="${SYSTEMD_SERVICE%.service}.timer"

      # Get service filename
      SERVICE_FILE="$(basename -- "${SYSTEMD_SERVICE}")"
      # Managed Station units and the retained tty move together through
      # a local release switch. Leave them intact on fleet installs
      if [[ $(hostname -s) == station && -f /etc/systemd/system/oasis_drivers@bridge.service.d/90-motor01-bridge.conf ]]; then
        case "$SERVICE_FILE" in
          oasis_control.service|oasis_drivers.service|oasis_drivers@.service) continue;;
        esac
      fi

      # Get timer filename
      TIMER_FILE="$(basename -- "${SYSTEMD_TIMER}")"

      # Skip files that weren't installed
      if [ ! -f "${SYSTEMD_SERVICE_DIRECTORY}/${SERVICE_FILE}" ]; then
        echo "Not installed: ${SERVICE_FILE}"
        continue
      fi

      echo "Uninstalling ${SERVICE_FILE}"
      if [[ "${SERVICE_FILE}" == oasis_i915.service ]]; then
        sudo rm -f /usr/local/libexec/oasis-i915.py
      fi

      if [[ "${SERVICE_FILE}" == "oasis_drivers@.service" ]]; then
        for instance in camera bridge; do
          sudo rm -f "${SYSTEMD_SERVICE_DIRECTORY}/multi-user.target.wants/oasis_drivers@${instance}.service"
        done
      fi

      # Disable systemd service/timer
      sudo rm -f "${SYSTEMD_SERVICE_DIRECTORY}/multi-user.target.wants/${SERVICE_FILE}"
      sudo rm -f "${SYSTEMD_SERVICE_DIRECTORY}/timers.target.wants/${TIMER_FILE}"

      # Remove systemd service/timer
      sudo rm -f "${SYSTEMD_SERVICE_DIRECTORY}/${SERVICE_FILE}"
      sudo rm -f "${SYSTEMD_SERVICE_DIRECTORY}/${TIMER_FILE}"
    done
  done

  if [[ -f "${SYSTEMD_SERVICE_DIRECTORY}/${FALCON_CPU_CAP_SERVICE}" ]]; then
    sudo systemctl disable --now "${FALCON_CPU_CAP_SERVICE}"
    sudo rm -f "${SYSTEMD_SERVICE_DIRECTORY}/${FALCON_CPU_CAP_SERVICE}"
  fi

  # Make updated service files take effect
  sudo systemctl daemon-reload
  shopt -u nullglob
fi

#
# Uninstall udev rules
#

if [[ "${OSTYPE}" != "darwin"* ]]; then
  shopt -s nullglob
  for DIRECTORY in \
    "${LIBFREENECT2_UDEV_DIRECTORY}" \
    "${OASIS_DATA_DIRECTORY}/oasis_mcu/udev" \
    "${OASIS_DATA_DIRECTORY}/oasis_drivers_py/udev" \
  ; do
    # Skip directories that don't exist
    if [ ! -d "${DIRECTORY}" ]; then
      echo "Doesn't exist: ${DIRECTORY}"
      continue
    fi

    # Process udev rules
    for UDEV_RULE in "${DIRECTORY}/"*.rules; do
      # Get filename
      FILE_NAME="$(basename -- "${UDEV_RULE}")"

      # Skip services that weren't installed
      if [ ! -f "${UDEV_RULE_DIRECTORY}/${FILE_NAME}" ]; then
        echo "Not installed: ${FILE_NAME}"
        continue
      fi

      echo "Uninstalling ${FILE_NAME}"

      sudo rm -f "${UDEV_RULE_DIRECTORY}/${FILE_NAME}"
    done
  done
  shopt -u nullglob
fi
