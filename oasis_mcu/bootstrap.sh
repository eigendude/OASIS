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

#
# This is a script to bootstrap the Arduino toolchain needed to build the MCU
# package.
#
# Dependencies:
#
#   * bash
#   * curl
#   * git
#   * tar (except on macOS)
#   * unzip (only on macOS)
#

# Enable strict mode
set -o errexit
set -o pipefail
set -o nounset

################################################################################
# Dependency configuration
################################################################################

# Version of the Arduino IDE to use
ARDUINO_IDE_VERSION="1.8.19"

# Version of the Arduino CLI to use
ARDUINO_CLI_VERSION="1.6.1"

# Arduino ESP32 package index URL
ESP32_PACKAGE_INDEX_URL="https://espressif.github.io/arduino-esp32/package_esp32_index.json"

# Version of the ESP32 Arduino core to use
ESP32_CORE_VERSION="4.0.0"

# Version of the ESP32 Servo library to use
ESP32_SERVO_LIBRARY_VERSION="6.0.0"

################################################################################
# Environment paths
################################################################################

# Get the absolute path to this script
SCRIPT_DIR="$(cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd -P)"

# Location of the ROS workspace build directory
STACK_DIR="${SCRIPT_DIR}/.."
BUILD_DIR="${STACK_DIR}/ros-ws"

# Location of the Arduino IDE archive
ARDUINO_IDE_DOWNLOAD_DIR="${BUILD_DIR}/arduino-ide"

# Location of the Arduino CLI archive and binary
ARDUINO_CLI_DIR="${BUILD_DIR}/arduino-cli/${ARDUINO_CLI_VERSION}"

# Location of the Arduino CMake toolchain
TOOLCHAIN_DIR="${SCRIPT_DIR}/cmake/Arduino-CMake-Toolchain"

# Location of dependency source code
LIBRARY_DIR="${SCRIPT_DIR}/libraries"

# Location of dependency patches
PATCH_DIR="${LIBRARY_DIR}/patches"

################################################################################
# Import functions
################################################################################

source "${SCRIPT_DIR}/scripts/get_arduino_platform.sh"

################################################################################
# Arduino IDE configuration
################################################################################

ARDUINO_IDE_PLATFORM="$(get_arduino_ide_platform)"

if [[ "${OSTYPE}" != "darwin"* ]]; then
  ARDUINO_IDE_ARCHIVE="arduino-${ARDUINO_IDE_VERSION}-${ARDUINO_IDE_PLATFORM}.tar.xz"
else
  ARDUINO_IDE_ARCHIVE="arduino-${ARDUINO_IDE_VERSION}-${ARDUINO_IDE_PLATFORM}.zip"
fi

ARDUINO_IDE_URL="https://downloads.arduino.cc/${ARDUINO_IDE_ARCHIVE}"
ARDUINO_IDE_ARCHIVE_PATH="${ARDUINO_IDE_DOWNLOAD_DIR}/${ARDUINO_IDE_ARCHIVE}"

# Location of the extracted Arduino IDE and toolchain
ARDUINO_IDE_DIR="${SCRIPT_DIR}/arduino-${ARDUINO_IDE_VERSION}"

################################################################################
# Arduino CLI configuration
################################################################################

# Location of the extracted Arduino CLI archive
ARDUINO_CLI_PLATFORM="$(get_arduino_cli_platform)"

if [ -z "${ARDUINO_CLI_PLATFORM}" ]; then
  echo "Unsupported platform for Arduino CLI: $(uname -s) $(uname -m)" >&2
  exit 1
fi

ARDUINO_CLI_ARCHIVE="arduino-cli_${ARDUINO_CLI_VERSION}_${ARDUINO_CLI_PLATFORM}.tar.gz"
ARDUINO_CLI_URL="https://downloads.arduino.cc/arduino-cli/${ARDUINO_CLI_ARCHIVE}"
ARDUINO_CLI_ARCHIVE_PATH="${ARDUINO_CLI_DIR}/${ARDUINO_CLI_ARCHIVE}"
ARDUINO_CLI_BIN="${ARDUINO_CLI_DIR}/arduino-cli"

# Configure the network inactivity timeout via the documented environment
# variable. Default to 0 so local/intermittent-network bootstraps can
# resume when the connection comes back; CI can override this, e.g.
# ARDUINO_NETWORK_CONNECTION_TIMEOUT=10m.
export ARDUINO_NETWORK_CONNECTION_TIMEOUT="${ARDUINO_NETWORK_CONNECTION_TIMEOUT:-0}"

################################################################################
# Library configuration
################################################################################

# Location of the Adafruit BluefruitLE nRF15 library
ADAFRUIT_BLE_DIR="${LIBRARY_DIR}/Adafruit_BluefruitLE_nRF51"

# Location of the Adafruit Circuit Playground library included in the Arduino IDE
ADAFRUIT_CP_DIR="${ARDUINO_IDE_DIR}/libraries/Adafruit_Circuit_Playground"

# Location of the Firmata library included in the Arduino IDE
FIRMATA_DIR="${ARDUINO_IDE_DIR}/libraries/Firmata"

# Location of the FirmataExpress library
FIRMATA_EXPRESS_DIR="${LIBRARY_DIR}/FirmataExpress"

# Location of the TaskScheduler library
TASK_SCHEDULER_DIR="${LIBRARY_DIR}/TaskScheduler"

# Location of the i2cdevlib repo
I2CDEVLIB_DIR="${LIBRARY_DIR}/i2cdevlib"

################################################################################
# Toolchain setup
################################################################################

# Ensure working directories exist
mkdir -p "${BUILD_DIR}"
mkdir -p "${ARDUINO_IDE_DOWNLOAD_DIR}"
mkdir -p "${ARDUINO_CLI_DIR}"

# Enter working directory
cd "${SCRIPT_DIR}"

echo "Updating git submodules..."
(
  cd "${SCRIPT_DIR}"
  git submodule update --init --recursive --force .
)

################################################################################
# Arduino IDE setup
################################################################################

if [ -f "${ARDUINO_IDE_ARCHIVE_PATH}" ]; then
  echo "Using existing Arduino IDE archive ${ARDUINO_IDE_ARCHIVE}..."
else
  echo "Downloading Arduino IDE v${ARDUINO_IDE_VERSION}..."
  curl --fail --location --show-error "${ARDUINO_IDE_URL}" --output "${ARDUINO_IDE_ARCHIVE_PATH}"
fi

if [ ! -d "${ARDUINO_IDE_DIR}" ]; then
  echo "Setting up Arduino IDE v${ARDUINO_IDE_VERSION}..."

  if [[ "${OSTYPE}" != "darwin"* ]]; then
    tar -xJf "${ARDUINO_IDE_ARCHIVE_PATH}" --directory "${SCRIPT_DIR}"
  else
    # Not as graceful as piping to tar...
    # TODO: Add gnu-tar brew package to dependencies and use "gtar"
    unzip -o "${ARDUINO_IDE_ARCHIVE_PATH}"
    mv "${SCRIPT_DIR}/Arduino.app/Contents/Java" "${ARDUINO_IDE_DIR}"
    rm -rf "${SCRIPT_DIR}/Arduino.app"
  fi
fi

if [ ! -d "${ARDUINO_IDE_DIR}" ]; then
  echo "Failed to set up Arduino IDE" >&2
  exit 1
fi

################################################################################
# Arduino CLI setup
################################################################################

if [ -f "${ARDUINO_CLI_ARCHIVE_PATH}" ]; then
  echo "Using existing Arduino CLI archive ${ARDUINO_CLI_ARCHIVE}..."
else
  echo "Downloading Arduino CLI v${ARDUINO_CLI_VERSION}..."
  curl --fail --location --show-error "${ARDUINO_CLI_URL}" --output "${ARDUINO_CLI_ARCHIVE_PATH}"
fi

if [ ! -x "${ARDUINO_CLI_BIN}" ]; then
  echo "Setting up Arduino CLI v${ARDUINO_CLI_VERSION}..."
  tar -xzf "${ARDUINO_CLI_ARCHIVE_PATH}" --directory "${ARDUINO_CLI_DIR}"
fi

if [ ! -x "${ARDUINO_CLI_BIN}" ]; then
  echo "Failed to set up Arduino CLI" >&2
  exit 1
fi

################################################################################
# Arduino core setup
################################################################################

ARDUINO_CONFIG_DIRECTORY="${HOME}/.arduino15"
if [[ "${OSTYPE}" == "darwin"* ]]; then
  ARDUINO_CONFIG_DIRECTORY="${HOME}/Library/Arduino15"
fi

if [ ! -f "${ARDUINO_CONFIG_DIRECTORY}/arduino-cli.yaml" ]; then
  echo "Initializing Arduino CLI configuration..."
  "${ARDUINO_CLI_BIN}" config init
else
  echo "Using existing Arduino CLI configuration..."
fi

if ! "${ARDUINO_CLI_BIN}" config dump | grep -qF "${ESP32_PACKAGE_INDEX_URL}"; then
  echo "Adding ESP32 Arduino core package index..."
  "${ARDUINO_CLI_BIN}" config add board_manager.additional_urls "${ESP32_PACKAGE_INDEX_URL}"
else
  echo "ESP32 Arduino core package index already configured"
fi

if ! "${ARDUINO_CLI_BIN}" core list | grep -q '^arduino:megaavr[[:space:]]'; then
  echo "Updating Arduino core index..."
  "${ARDUINO_CLI_BIN}" core update-index
  echo "Installing Arduino megaAVR core..."
  "${ARDUINO_CLI_BIN}" core install arduino:megaavr
else
  echo "Arduino megaAVR core already installed"
fi

INSTALLED_ESP32_CORE_VERSION="$(
  "${ARDUINO_CLI_BIN}" core list |
    awk '$1 == "esp32:esp32" { print $2 }'
)"

if [ -n "${INSTALLED_ESP32_CORE_VERSION}" ] &&
   [ "${INSTALLED_ESP32_CORE_VERSION}" != "${ESP32_CORE_VERSION}" ]; then
  echo "Removing ESP32 Arduino core v${INSTALLED_ESP32_CORE_VERSION}..."
  "${ARDUINO_CLI_BIN}" core uninstall esp32:esp32
  INSTALLED_ESP32_CORE_VERSION=""
fi

if [ -z "${INSTALLED_ESP32_CORE_VERSION}" ]; then
  echo "Updating Arduino core index..."
  "${ARDUINO_CLI_BIN}" core update-index
  echo "Installing ESP32 Arduino core v${ESP32_CORE_VERSION}..."
  "${ARDUINO_CLI_BIN}" core install "esp32:esp32@${ESP32_CORE_VERSION}"
else
  echo "ESP32 Arduino core v${ESP32_CORE_VERSION} already installed"
fi

################################################################################
# Arduino library setup
################################################################################

echo "Updating Arduino library index..."
"${ARDUINO_CLI_BIN}" lib update-index

# The lab profile uses the Uno WiFi Rev2 radio and HMAC-SHA256
"${ARDUINO_CLI_BIN}" lib install "WiFiNINA@2.1.1" "Arduino_SpiNINA@0.0.2" "Crypto@0.4.0"

INSTALLED_ESP32_SERVO_LIBRARY_VERSION="$(
  "${ARDUINO_CLI_BIN}" lib list |
    awk '$1 == "ESP32Servo" { print $2 }'
)"

if [ -n "${INSTALLED_ESP32_SERVO_LIBRARY_VERSION}" ] &&
   [ "${INSTALLED_ESP32_SERVO_LIBRARY_VERSION}" != "${ESP32_SERVO_LIBRARY_VERSION}" ]; then
  echo "Removing ESP32Servo library v${INSTALLED_ESP32_SERVO_LIBRARY_VERSION}..."
  "${ARDUINO_CLI_BIN}" lib uninstall ESP32Servo
  INSTALLED_ESP32_SERVO_LIBRARY_VERSION=""
fi

if [ -z "${INSTALLED_ESP32_SERVO_LIBRARY_VERSION}" ]; then
  echo "Installing ESP32Servo library v${ESP32_SERVO_LIBRARY_VERSION}..."
  "${ARDUINO_CLI_BIN}" lib install "ESP32Servo@${ESP32_SERVO_LIBRARY_VERSION}"
else
  echo "ESP32Servo library v${ESP32_SERVO_LIBRARY_VERSION} already installed"
fi

################################################################################
# Patch dependencies
################################################################################

# Patch Arduino-CMake-Toolchain
patch \
  -p1 \
  --reject-file="/dev/null" \
  --no-backup-if-mismatch \
  --directory="${TOOLCHAIN_DIR}" \
  < "${PATCH_DIR}/Arduino-CMake-Toolchain/0001-PR-55-Add-variable-ARDUINO_BOARD_RAM_SIZE.patch"
patch \
  -p1 \
  --reject-file="/dev/null" \
  --no-backup-if-mismatch \
  --directory="${TOOLCHAIN_DIR}" \
  < "${PATCH_DIR}/Arduino-CMake-Toolchain/0002-Fix-Arduino-toolchain-compatibility-with-CMake-4.0.patch"
patch \
  -p1 \
  --reject-file="/dev/null" \
  --no-backup-if-mismatch \
  --directory="${TOOLCHAIN_DIR}" \
  < "${PATCH_DIR}/Arduino-CMake-Toolchain/0003-Resolve-nested-Arduino-property-placeholders.patch"

# Patch Adafruit BluefruitLE_nRF51 library
patch \
  -p1 \
  --reject-file="/dev/null" \
  --no-backup-if-mismatch \
  --directory="${ADAFRUIT_BLE_DIR}" \
  < "${PATCH_DIR}/Adafruit_BluefruitLE_nRF51/0001-Fix-library-not-located-by-Arduino-CMake-Toolchain.patch"
patch \
  -p1 \
  --reject-file="/dev/null" \
  --no-backup-if-mismatch \
  --directory="${ADAFRUIT_BLE_DIR}" \
  < "${PATCH_DIR}/Adafruit_BluefruitLE_nRF51/0001-Add-function-to-get-Bluefruit-info.patch"
patch \
  -p1 \
  --reject-file="/dev/null" \
  --no-backup-if-mismatch \
  --directory="${ADAFRUIT_BLE_DIR}" \
  < "${PATCH_DIR}/Adafruit_BluefruitLE_nRF51/0001-Fix-hang.patch"

# Patch FirmataExpress
patch \
  -p1 \
  --reject-file="/dev/null" \
  --no-backup-if-mismatch \
  --directory="${FIRMATA_EXPRESS_DIR}" \
  < "${PATCH_DIR}/FirmataExpress/0001-Remove-deprecated-pin-modes-due-to-define-conflicts.patch"

# Because we use FirmataExpress instead of Firmata, remove the Firmata library
# to avoid confusing IDEs
if [ -d "${FIRMATA_DIR}" ]; then
  echo "Removing ${FIRMATA_DIR}"
  rm -rf "${FIRMATA_DIR}"
fi

# Similarly, Adafruit Circuit Playground bundles a modified Firmata
if [ -d "${ADAFRUIT_CP_DIR}" ]; then
  echo "Removing ${ADAFRUIT_CP_DIR}"
  rm -rf "${ADAFRUIT_CP_DIR}"
fi

# TaskSheduler includes and Arduino.h with its tests
if [ -f "${TASK_SCHEDULER_DIR}/tests/Arduino.h" ]; then
  echo "Removing ${TASK_SCHEDULER_DIR}/tests/Arduino.h"
  rm -f "${TASK_SCHEDULER_DIR}/tests/Arduino.h"
fi

# Remove unused platforms that can confuse IDEs
for dir in \
  "${I2CDEVLIB_DIR}/BeagleBoneBlack/" \
  "${I2CDEVLIB_DIR}/dsPIC30F" \
  "${I2CDEVLIB_DIR}/EFM32" \
  "${I2CDEVLIB_DIR}/ESP32_ESP-IDF" \
  "${I2CDEVLIB_DIR}/Jennic" \
  "${I2CDEVLIB_DIR}/LinuxI2CDev" \
  "${I2CDEVLIB_DIR}/MSP430" \
  "${I2CDEVLIB_DIR}/nRF51" \
  "${I2CDEVLIB_DIR}/PIC18" \
  "${I2CDEVLIB_DIR}/RaspberryPi_bcm2835" \
  "${I2CDEVLIB_DIR}/RP2040" \
  "${I2CDEVLIB_DIR}/STM32" \
  "${I2CDEVLIB_DIR}/STM32HAL" \
; do
  if [ -d "${dir}" ]; then
    echo "Removing ${dir}"
    rm -rf "${dir}"
  fi
done
