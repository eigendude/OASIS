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
  exec /bin/bash "$SCRIPT_DIR/station/replace.sh" install "$@"
fi

# Import Kodi paths and config
source "${SCRIPT_DIR}/env_kodi.sh"

# Directory where systemd services are installed
SYSTEMD_SERVICE_DIRECTORY="/etc/systemd/system/"
FALCON_CPU_CAP_SERVICE="oasis_falcon_cpu_cap.service"
ZENOH_SERVICE="oasis_zenoh.service"

# Directory for udev rules
UDEV_RULE_DIRECTORY="/etc/udev/rules.d"

#
# TODO: Hardware configuration
#

# Always enable drivers and hardware control
ENABLE_CONTROL=1
ENABLE_DRIVERS=1

# Machines for image processing
ENABLE_PERCEPTION=0
if \
  [ "${HOSTNAME}" = "bar" ] || \
  [ "${HOSTNAME}" = "cinder" ] || \
  [ "${HOSTNAME}" = "door" ] || \
  [ "${HOSTNAME}" = "falcon" ] || \
  [ "${HOSTNAME}" = "hallway" ] || \
  [ "${HOSTNAME}" = "kitchen" ] || \
  [ "${HOSTNAME}" = "megapegasus" ] || \
  [ "${HOSTNAME}" = "precision" ] || \
  [ "${HOSTNAME}" = "station" ] \
; then
  ENABLE_PERCEPTION=1
fi

# Read the systemd service policy supplied by the visualization package
KODI_HOST_CONFIG="${STACK_DIRECTORY}/oasis_visualization/config/kodi.conf"
KODI_HOST_MODE=
if [[ "${OSTYPE}" != "darwin"* && -f "${KODI_HOST_CONFIG}" ]]; then
  KODI_HOST_MODE="$(awk -v host="${HOSTNAME}" '$1 == host { print $2; exit }' "${KODI_HOST_CONFIG}")"
fi

# Machines with Home Assistant
ENABLE_HOME=0
if \
  [ "${HOSTNAME}" = "homeassistant" ] \
; then
  ENABLE_HOME=1
fi

# Get a list of enabled packages
ENABLED_PACKAGES=()
for OASIS_PACKAGE in \
    $([ "${ENABLE_CONTROL}" = "0" ] || echo "oasis_control") \
    $([ "${ENABLE_DRIVERS}" = "0" ] || echo "oasis_drivers_cpp") \
    $([ "${ENABLE_DRIVERS}" = "0" ] || echo "oasis_drivers_py") \
    $([ "${ENABLE_HOME}" = "0" ] || echo "oasis_home") \
    $([ "${ENABLE_PERCEPTION}" = "0" ] || echo "oasis_perception_py") \
    $([ "${KODI_HOST_MODE}" != "enabled" ] || echo "oasis_visualization") \
; do
  # Skip packages that weren't built
  if [ ! -d "${OASIS_DATA_DIRECTORY}/${OASIS_PACKAGE}" ]; then
    echo "Skipping package ${OASIS_PACKAGE}"
    continue
  fi

  # Skip oasis_visualization if Kodi wasn't built
  if [ "${OASIS_PACKAGE}" = "oasis_visualization" ] && [ ! -e "${KODI_BINARY}" ]; then
    echo "Skipping package ${OASIS_PACKAGE} (Kodi not built)"
    continue
  fi

  ENABLED_PACKAGES+=("${OASIS_PACKAGE}")
done

#
# Install camera and sensor info files
#

if [[ "${OSTYPE}" != "darwin"* ]]; then
  # Parent directory for ROS metadata
  ROS_DIRECTORY=~/".ros"
  CAMERA_INFO_LINK="${ROS_DIRECTORY}/camera_info"
  CAMERA_INFO_TARGET=""
  IMU_INFO_LINK="${ROS_DIRECTORY}/imu_info"
  IMU_INFO_TARGET=""
  MAG_INFO_LINK="${ROS_DIRECTORY}/magnetometer_info"
  MAG_INFO_TARGET=""
  MOUNT_INFO_LINK="${ROS_DIRECTORY}/mount_info"
  MOUNT_INFO_TARGET=""

  # Ensure ~/.ros exists for the symlink
  install -m 0755 -d "${ROS_DIRECTORY}"

  # Get camera info directory
  for OASIS_PACKAGE in "${ENABLED_PACKAGES[@]}"; do
    DIRECTORY="${OASIS_DATA_DIRECTORY}/${OASIS_PACKAGE}/camera_info"

    # Skip directories that don't exist
    if [ ! -d "${DIRECTORY}" ]; then
      continue
    fi

    CAMERA_INFO_TARGET="${DIRECTORY}"
    break
  done

  # Link camera info directory
  if [ -n "${CAMERA_INFO_TARGET}" ]; then
    echo "Linking camera info directory to ${CAMERA_INFO_TARGET}"

    # Remove any existing directory
    rm -rf "${CAMERA_INFO_LINK}"

    ln -sfn "${CAMERA_INFO_TARGET}" "${CAMERA_INFO_LINK}"
  fi

  # Get imu info directory
  for OASIS_PACKAGE in "${ENABLED_PACKAGES[@]}"; do
    DIRECTORY="${OASIS_SOURCE_DIRECTORY}/${OASIS_PACKAGE}/config/imu_info"

    # Skip directories that don't exist
    if [ ! -d "${DIRECTORY}" ]; then
      continue
    fi

    IMU_INFO_TARGET="${DIRECTORY}"
    break
  done

  # Link imu info directory
  if [ -n "${IMU_INFO_TARGET}" ]; then
    echo "Linking imu info directory to ${IMU_INFO_TARGET}"

    # Remove any existing directory
    rm -rf "${IMU_INFO_LINK}"

    ln -sfn "${IMU_INFO_TARGET}" "${IMU_INFO_LINK}"
  fi

  # Get magnetometer info directory
  for OASIS_PACKAGE in "${ENABLED_PACKAGES[@]}"; do
    DIRECTORY="${OASIS_SOURCE_DIRECTORY}/${OASIS_PACKAGE}/config/magnetometer_info"

    # Skip directories that don't exist
    if [ ! -d "${DIRECTORY}" ]; then
      continue
    fi

    MAG_INFO_TARGET="${DIRECTORY}"
    break
  done

  # Link magnetometer info directory
  if [ -n "${MAG_INFO_TARGET}" ]; then
    echo "Linking magnetometer info directory to ${MAG_INFO_TARGET}"

    # Remove any existing directory
    rm -rf "${MAG_INFO_LINK}"

    ln -sfn "${MAG_INFO_TARGET}" "${MAG_INFO_LINK}"
  fi

  # Get mount info directory
  for OASIS_PACKAGE in "${ENABLED_PACKAGES[@]}"; do
    DIRECTORY="${OASIS_SOURCE_DIRECTORY}/${OASIS_PACKAGE}/config/mount_info"

    # Skip directories that don't exist
    if [ ! -d "${DIRECTORY}" ]; then
      continue
    fi

    MOUNT_INFO_TARGET="${DIRECTORY}"
    break
  done

  # Link mount info directory
  if [ -n "${MOUNT_INFO_TARGET}" ]; then
    echo "Linking mount info directory to ${MOUNT_INFO_TARGET}"

    # Remove any existing directory
    rm -rf "${MOUNT_INFO_LINK}"

    ln -sfn "${MOUNT_INFO_TARGET}" "${MOUNT_INFO_LINK}"
  fi
elif [[ "$(sysctl -n hw.model)" == "Mac14,9" ||
        ( "$(sysctl -n hw.model)" == "MacBookPro14,1" && "$(hostname -s)" == "satellite" ) ]]; then
  # Seed the built-in FaceTime camera once. Keep later local calibrations.
  CAMERA_NAME=macbook
  if [[ "$(sysctl -n hw.model)" == "MacBookPro14,1" ]]; then
    CAMERA_NAME=satellite
  fi
  CAMERA_INFO_SOURCE="${OASIS_DATA_DIRECTORY}/oasis_drivers_py/camera_info/${CAMERA_NAME}.yaml"
  CAMERA_INFO_DIRECTORY="${ROS_HOME:-$HOME/.ros}/camera_info"
  CAMERA_INFO_FILE="${CAMERA_INFO_DIRECTORY}/${CAMERA_NAME}.yaml"
  if [[ -f "$CAMERA_INFO_SOURCE" && ! -e "$CAMERA_INFO_FILE" && ! -L "$CAMERA_INFO_FILE" ]]; then
    mkdir -p "$CAMERA_INFO_DIRECTORY"
    cp -n "$CAMERA_INFO_SOURCE" "$CAMERA_INFO_FILE"
  fi
fi

#
# Install systemd services
#

if [[ "${OSTYPE}" != "darwin"* ]]; then
  # Disable the router enabled by earlier installs
  if [[ -e "${SYSTEMD_SERVICE_DIRECTORY}/${ZENOH_SERVICE}" ]]; then
    sudo systemctl disable --now "${ZENOH_SERVICE}"
  fi

  # Stop Kodi if an earlier revision installed it on a disabled host
  if [[ "${KODI_HOST_MODE}" == "disabled" && -e "${SYSTEMD_SERVICE_DIRECTORY}/kodi_visualizer.service" ]]; then
    sudo systemctl disable --now kodi_visualizer.service
  fi

  for OASIS_PACKAGE in "${ENABLED_PACKAGES[@]}"; do
    OASIS_SYSTEMD_DIRECTORY="${OASIS_DATA_DIRECTORY}/${OASIS_PACKAGE}/systemd"

    # Skip systemd directories that don't exist
    if [ ! -d "${OASIS_SYSTEMD_DIRECTORY}" ]; then
      echo "Skipping systemd directory for package: ${OASIS_PACKAGE}"
      continue
    fi

    for SYSTEMD_SERVICE in "${OASIS_SYSTEMD_DIRECTORY}/"*.service; do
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

      if [[ "${SERVICE_FILE}" == "oasis_drivers@.service" && "${HOSTNAME}" != station ]]; then
        continue
      fi

      # Keep the isolated perf helper root-owned and outside the ROS overlay
      if [[ "${SERVICE_FILE}" == oasis_i915.service ]]; then
        sudo install -D -m 0644 "${STACK_DIRECTORY}/oasis_drivers_py/oasis_drivers/system/i915.py" /usr/local/libexec/oasis-i915.py
      fi

      # Install systemd service
      echo "Installing ${SERVICE_FILE}"
      sudo install -m 0644 "${SYSTEMD_SERVICE}" "${SYSTEMD_SERVICE_DIRECTORY}"

      # Installer timer, if present
      if [ -e "${SYSTEMD_TIMER}" ]; then
        echo "Installing ${TIMER_FILE}"
        sudo install -m 0644 "${SYSTEMD_TIMER}" "${SYSTEMD_SERVICE_DIRECTORY}"
      fi
    done
  done

  if [[ "${HOSTNAME}" == "falcon" ]]; then
    sudo install -m 0644 \
      "${SCRIPT_DIR}/../config/systemd/${FALCON_CPU_CAP_SERVICE}" \
      "${SYSTEMD_SERVICE_DIRECTORY}"
  fi

  # Make updated service files take effect
  sudo systemctl daemon-reload

  if [[ "${HOSTNAME}" == "falcon" ]]; then
    sudo systemctl restart "${FALCON_CPU_CAP_SERVICE}"
    sudo systemctl enable "${FALCON_CPU_CAP_SERVICE}"
  fi

  for OASIS_PACKAGE in "${ENABLED_PACKAGES[@]}"; do
    OASIS_SYSTEMD_DIRECTORY="${OASIS_DATA_DIRECTORY}/${OASIS_PACKAGE}/systemd"

    # Skip systemd directories that don't exist
    if [ ! -d "${OASIS_SYSTEMD_DIRECTORY}" ]; then
      echo "Skipping systemd directory for package: ${OASIS_PACKAGE}"
      continue
    fi

    for SYSTEMD_SERVICE in "${OASIS_SYSTEMD_DIRECTORY}/"*.service; do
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

      if [[ "${SERVICE_FILE}" == "${ZENOH_SERVICE}" ]]; then
        continue
      fi

      # Enable systemd timer if present
      if [ -e "${SYSTEMD_TIMER}" ]; then
        echo "Enabling ${TIMER_FILE}"
        sudo systemctl enable "${TIMER_FILE}"
        if [[ "${TIMER_FILE}" == "autoupdate.timer" ]]; then
          sudo systemctl start "${TIMER_FILE}"
        fi
      else
        # Otherwise enable the service (unless it's a template unit)
        if [[ "${SERVICE_FILE}" == "oasis_drivers@.service" ]]; then
          if [[ "${HOSTNAME}" == station ]]; then
            sudo systemctl enable oasis_drivers@camera.service
            # The Station bridge receives a retained tty at runtime.
            # A cold boot has no descriptor and must never auto-open it.
          fi
        elif [[ "${SERVICE_FILE}" == *@.service ]]; then
          echo "Skipping template unit ${SERVICE_FILE}"
        else
          echo "Enabling ${SERVICE_FILE}"
          sudo systemctl enable "${SERVICE_FILE}"
        fi
      fi
    done
  done
fi

#
# Install udev rules
#

if [[ "${OSTYPE}" != "darwin"* ]]; then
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

      echo "Installing ${FILE_NAME}"

      if [[ "${FILE_NAME}" == "99-oasis-rapl.rules" ]]; then
        # Give only the configured drivers account access to platform energy
        DRIVERS_USER="$(systemctl show --property=User --value oasis_drivers.service)"
        sudo groupadd --system --force oasis-rapl
        test -n "${DRIVERS_USER}"
        sudo gpasswd --members "${DRIVERS_USER}" oasis-rapl
      fi

      sudo install -m 0644 "${UDEV_RULE}" "${UDEV_RULE_DIRECTORY}/${FILE_NAME}"
    done
  done

  # Apply the rules to connected devices before returning to the caller
  sudo udevadm control --reload-rules
  sudo udevadm trigger --action=change --settle
fi
