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

if [[ "${OSTYPE}" == "darwin"* ]]; then
  # Avoid sandbox denials when build tools inspect the checkout under $HOME
  cd /
  brew update
  "${SCRIPT_DIR}/install_python.sh"
fi

# Import ROS 2 paths and config
source "${SCRIPT_DIR}/env_ros2_desktop.sh"

# Upstream branch used by the camera-supplied JPEG patch
IMAGE_COMMON_BRANCH="rolling"
IMAGE_COMMON_SOURCE_DIRECTORY="${ROS2_SOURCE_DIRECTORY}/ros-perception/image_common"

# rosdep keys to ignore
ROSDEP_IGNORE_KEYS=" \
  fastcdr \
  rti-connext-dds-7.7.0 \
  urdfdom_headers \
"

# Testing/development ignorables
ROSDEP_IGNORE_KEYS+=" \
  clang-format \
  launch_testing \
  launch_testing_ament_cmake \
  launch_testing_ros \
  osrf_testing_tools_cpp \
  performance_test_fixture \
  python3-matplotlib \
  python3-numpy \
  ros2cli_test_interfaces \
  ros2lifecycle_test_fixtures \
  ros_testing \
  rosbag2_test_common \
  rosbag2_test_msgdefs \
  rosbag2_tests \
  rviz_rendering_tests \
  rviz_visual_testing_framework \
  test_msgs \
"

# Ignore old releases of Rust and Cargo on older Ubuntu
if [[ "${OSTYPE}" != "darwin"* ]]; then
  source /etc/os-release
  if dpkg --compare-versions "${VERSION_ID}" lt "26.04"; then
    ROSDEP_IGNORE_KEYS+=" \
      cargo \
      rustc \
    "
  fi
fi

#
# Setup ROS 2 sources
#

if [[ "${OSTYPE}" != "darwin"* ]]; then
  "${SCRIPT_DIR}/setup_ros2_desktop.sh"
fi

#
# Install build dependencies (everything but macOS)
#

if [[ "${OSTYPE}" != "darwin"* ]]; then
  # Packages to install via apt
  APT_PACKAGES=(
    # General development tools
    build-essential
    ccache
    cmake
    git
    wget

    # ROS development tools
    python3-flake8-blind-except
    python3-flake8-class-newline
    python3-flake8-deprecated
    python3-lark
    python3-mypy
    python3-pip
    python3-pytest
    python3-pytest-cov
    python3-pytest-mock
    python3-pytest-repeat
    python3-pytest-rerunfailures
    python3-pytest-runner
    python3-pytest-timeout
    ros-dev-tools

    # Qt and SIP development files used by qt_gui_cpp
    pyqt6-dev
    python3-pyqt6
    python3-pyqtbuild
    qt6-base-dev
  )

  sudo apt install -y --no-install-recommends "${APT_PACKAGES[@]}"

  # NumPy is needed by rosidl_generator_py and cv_bridge.
  NUMPY_PYTHON_BIN="python3" \
    "${SCRIPT_DIR}/install_numpy.sh"
fi

#
# Install build dependencies (macOS)
#

if [[ "${OSTYPE}" == "darwin"* ]]; then
  # Install build utilities
  brew install \
    ccache \
    rust \
    wget

  # Install ROS dependencies
  brew install \
    asio \
    assimp \
    bison \
    bullet \
    console_bridge \
    cppcheck \
    cunit \
    eigen \
    freetype \
    graphviz \
    libyaml \
    nlohmann-json \
    openssl \
    orocos-kdl \
    pcre \
    poco \
    spdlog \
    tinyxml2 \
    yaml-cpp

  # Homebrew PyQt pulls in qtmultimedia, which needs Xcode 15 to build.
  # Keep an existing workspace SDK paired with the matching PyQt runtime.
  xcode_major="$(xcodebuild -version 2>/dev/null | awk -F'[ .]' '/^Xcode / {print $2}' || true)"
  if [[ -x "${ROS2_QT_PREFIX}/bin/qmake" || ( -n "${xcode_major}" && "${xcode_major}" -lt 15 ) ]]; then
    if [[ ! -f "${ROS2_QT_PREFIX}/.oasis-installed" || ! -x "${ROS2_QT_PREFIX}/bin/qmake" ]]; then
      (
        cd "${BUILD_DIRECTORY}"
        python3 -m venv aqt
        aqt/bin/python3 -m pip install aqtinstall==3.3.0
        aqt/bin/aqt install-qt mac desktop "${ROS2_QT_VERSION}" clang_64 \
          -O "${PWD}/qt" --archives qtbase qtsvg qttools
        touch "${ROS2_QT_PREFIX}/.oasis-installed"
      )
    fi
    python3 -m pip install --only-binary=:all: PyQt6==6.8.1 "PyQt6-Qt6==${ROS2_QT_VERSION}"
    qt_version="$("${ROS2_QT_PREFIX}/bin/qmake" -query QT_VERSION)"
    if [[ "$(python3 -c 'from PyQt6.QtCore import qVersion; print(qVersion())')" != "${qt_version}" ]]; then
      echo "PyQt6 and qmake must use the same Qt version" >&2
      exit 1
    fi
  else
    brew install --formula pyqt qtbase

    # Let workspace Python load the bindings built against Homebrew's Qt
    venv_site_packages="$(python3 -c 'import sysconfig; print(sysconfig.get_path("purelib"))')"
    echo "$(brew --prefix pyqt)/lib/python${PYTHON_VERSION}/site-packages" \
      > "${venv_site_packages}/homebrew-pyqt.pth"
  fi

  # Graphviz headers and libraries are needed when pygraphviz builds from source
  CFLAGS="-I$(brew --prefix graphviz)/include ${CFLAGS:-}" \
    LDFLAGS="-L$(brew --prefix graphviz)/lib ${LDFLAGS:-}" \
    python3 -m pip install --upgrade \
      --requirement "${CONFIG_DIRECTORY}/ros2/requirements-macos.txt"

  # Verify that installed Python packages have compatible dependencies
  python3 -m pip check
fi

#
# Directory setup
#

# Fetch the manifest before resetting any previously patched checkouts
mkdir -p "${ROS2_SOURCE_DIRECTORY}"
(
  cd "${ROS2_SOURCE_DIRECTORY}"
  manifest="$(mktemp .ros2.repos.XXXXXXXX)"
  trap 'rm -f -- "${manifest}"' EXIT

  # The raw content host can return 503 while the GitHub API still serves
  # the same file from the requested branch
  wget --tries=3 --retry-on-http-error=429,500,502,503,504 -O "${manifest}" \
    "https://raw.githubusercontent.com/ros2/ros2/${ROS2_DISTRO}/ros2.repos" ||
    wget --tries=3 --header="Accept: application/vnd.github.raw+json" -O "${manifest}" \
      "https://api.github.com/repos/ros2/ros2/contents/ros2.repos?ref=${ROS2_DISTRO}"
  mv "${manifest}" ros2.repos
)

# Ensure a clean slate for source code without deleting directories
if [[ -d "${ROS2_SOURCE_DIRECTORY}" ]]; then
  find "${ROS2_SOURCE_DIRECTORY}" -name .git -type d | while read -r git_dir; do
    repo_dir="$(dirname "${git_dir}")"
    git -C "${repo_dir}" reset --hard HEAD
    git -C "${repo_dir}" clean -fdx
  done
fi
mkdir -p "${ROS2_INSTALL_DIRECTORY}"

if [[ "${OSTYPE}" != "darwin"* ]]; then
  # After updating to Ubuntu 22.04, ament packages couldn't be found because
  # they were installed to a different directory
  if [ ! -L "${AMENT_INSTALL_DIRECTORY}" ]; then
    rm -rf "${AMENT_INSTALL_DIRECTORY}"
    ln -s "${ROS2_INSTALL_DIRECTORY}" "${AMENT_INSTALL_DIRECTORY}"
  fi
fi

#
# Download the ROS 2 source code
#

echo "Downloading ROS 2 source code..."
(
  cd "${ROS2_SOURCE_DIRECTORY}"

  # Override only image_common while keeping the downloaded manifest as-is
  python3 - "${IMAGE_COMMON_BRANCH}" <<'PY' | \
    vcs import --force "${ROS2_SOURCE_DIRECTORY}"
import sys

import yaml

with open("ros2.repos", encoding="utf-8") as manifest_file:
    manifest: dict[str, dict[str, dict[str, str]]] = yaml.safe_load(manifest_file)
manifest["repositories"]["ros-perception/image_common"]["version"] = sys.argv[1]
yaml.safe_dump(manifest, sys.stdout, sort_keys=False)
PY
)

# Use the fetched branch tip even when the local branch is behind
git -C "${IMAGE_COMMON_SOURCE_DIRECTORY}" checkout --detach "origin/${IMAGE_COMMON_BRANCH}"

# LOCALHOST must not append an unrestricted UDP transport to an explicit set
git -C "${ROS2_SOURCE_DIRECTORY}/ros2/rmw_fastrtps" apply \
  "${CONFIG_DIRECTORY}/rmw_fastrtps/0001-Respect-explicit-transports-for-localhost.patch"

# Allow camera publishers to supply their native JPEG alongside lazy raw pixels
git -C "${IMAGE_COMMON_SOURCE_DIRECTORY}" apply \
  "${CONFIG_DIRECTORY}/image_common/0001-PR-480-Allow-camera-supplied-JPEG-frames.patch"

if [[ "${OSTYPE}" == "darwin"* ]]; then
  git -C "${IMAGE_COMMON_SOURCE_DIRECTORY}" apply \
    "${CONFIG_DIRECTORY}/image_common/0002-Use-std-equal-on-macOS.patch"

  patch -p1 --directory="${ROS2_SOURCE_DIRECTORY}/eProsima/Fast-DDS" \
    < "${CONFIG_DIRECTORY}/fastdds/0001-Use-bundled-Boost-headers-for-all-macOS-targets.patch"

  patch -p1 --directory="${ROS2_SOURCE_DIRECTORY}/ros/class_loader" \
    < "${CONFIG_DIRECTORY}/class_loader/0001-Keep-console-bridge-alive-through-loader-teardown.patch"

  # Use the Homebrew Qt bindings and native Ogre build settings on macOS
  patch -p1 --directory="${ROS2_SOURCE_DIRECTORY}/ros-visualization/python_qt_binding" \
    < "${CONFIG_DIRECTORY}/python_qt_binding/0001-Select-PyQt-for-the-SIP-bindings-on-macOS.patch"
  patch \
    -p1 \
    --reject-file="/dev/null" \
    --no-backup-if-mismatch \
    --directory="${ROS2_SOURCE_DIRECTORY}/ros2/rviz" \
    < "${CONFIG_DIRECTORY}/rviz/0001-Fix-Ogre-SDK-and-architecture-on-macOS.patch"
fi

#
# Disable examples, demos, tutorials, benchmarks and tests
#

touch "${ROS2_SOURCE_DIRECTORY}/osrf/osrf_testing_tools_cpp/COLCON_IGNORE"
touch "${ROS2_SOURCE_DIRECTORY}/ros/ros_tutorials/COLCON_IGNORE"
touch "${ROS2_SOURCE_DIRECTORY}/ros2/demos/COLCON_IGNORE"
touch "${ROS2_SOURCE_DIRECTORY}/ros2/example_interfaces/COLCON_IGNORE"
touch "${ROS2_SOURCE_DIRECTORY}/ros2/examples/COLCON_IGNORE"
touch "${ROS2_SOURCE_DIRECTORY}/ros2/geometry2/examples_tf2_py/COLCON_IGNORE"
touch "${ROS2_SOURCE_DIRECTORY}/ros2/geometry2/test_tf2/COLCON_IGNORE"
touch "${ROS2_SOURCE_DIRECTORY}/ros2/launch/launch_pytest/COLCON_IGNORE"
touch "${ROS2_SOURCE_DIRECTORY}/ros2/launch/launch_testing/COLCON_IGNORE"
touch "${ROS2_SOURCE_DIRECTORY}/ros2/launch/launch_testing_ament_cmake/COLCON_IGNORE"
touch "${ROS2_SOURCE_DIRECTORY}/ros2/launch/test_launch_testing/COLCON_IGNORE"
touch "${ROS2_SOURCE_DIRECTORY}/ros2/launch_ros/launch_testing_ros/COLCON_IGNORE"
touch "${ROS2_SOURCE_DIRECTORY}/ros2/launch_ros/test_launch_ros/COLCON_IGNORE"
touch "${ROS2_SOURCE_DIRECTORY}/ros2/performance_test_fixture/COLCON_IGNORE"
touch "${ROS2_SOURCE_DIRECTORY}/ros2/rcl_interfaces/test_msgs/COLCON_IGNORE"
touch "${ROS2_SOURCE_DIRECTORY}/ros2/realtime_support/rttest/COLCON_IGNORE"
touch "${ROS2_SOURCE_DIRECTORY}/ros2/rmw_implementation/test_rmw_implementation/COLCON_IGNORE"
touch "${ROS2_SOURCE_DIRECTORY}/ros2/rmw_zenoh/test_rmw_zenoh_cpp/COLCON_IGNORE"
touch "${ROS2_SOURCE_DIRECTORY}/ros2/ros2_tracing/test_ros2trace/COLCON_IGNORE"
touch "${ROS2_SOURCE_DIRECTORY}/ros2/ros2_tracing/test_tracetools/COLCON_IGNORE"
touch "${ROS2_SOURCE_DIRECTORY}/ros2/ros2_tracing/test_tracetools_launch/COLCON_IGNORE"
touch "${ROS2_SOURCE_DIRECTORY}/ros2/ros2_tracing/tracetools_test/COLCON_IGNORE"
touch "${ROS2_SOURCE_DIRECTORY}/ros2/ros2cli/ros2cli_test_interfaces/COLCON_IGNORE"
touch "${ROS2_SOURCE_DIRECTORY}/ros2/ros2cli/ros2lifecycle_test_fixtures/COLCON_IGNORE"
touch "${ROS2_SOURCE_DIRECTORY}/ros2/ros_testing/COLCON_IGNORE"
touch "${ROS2_SOURCE_DIRECTORY}/ros2/rosbag2/rosbag2_examples/COLCON_IGNORE"
touch "${ROS2_SOURCE_DIRECTORY}/ros2/rosbag2/rosbag2_performance/COLCON_IGNORE"
touch "${ROS2_SOURCE_DIRECTORY}/ros2/rosbag2/rosbag2_test_common/COLCON_IGNORE"
touch "${ROS2_SOURCE_DIRECTORY}/ros2/rosbag2/rosbag2_test_msgdefs/COLCON_IGNORE"
touch "${ROS2_SOURCE_DIRECTORY}/ros2/rosbag2/rosbag2_tests/COLCON_IGNORE"
touch "${ROS2_SOURCE_DIRECTORY}/ros2/rosidl/rosidl_generator_tests/COLCON_IGNORE"
touch "${ROS2_SOURCE_DIRECTORY}/ros2/rosidl/rosidl_typesupport_introspection_tests/COLCON_IGNORE"
touch "${ROS2_SOURCE_DIRECTORY}/ros2/rosidl_typesupport/rosidl_typesupport_tests/COLCON_IGNORE"
touch "${ROS2_SOURCE_DIRECTORY}/ros2/rviz/rviz_rendering_tests/COLCON_IGNORE"
touch "${ROS2_SOURCE_DIRECTORY}/ros2/rviz/rviz_visual_testing_framework/COLCON_IGNORE"
touch "${ROS2_SOURCE_DIRECTORY}/ros2/system_tests/COLCON_IGNORE"

# Disable rviz on systems with <= 4GiB memory
if (( $(echo "${PHYSICAL_MEMORY_GB} <= 4" | bc -l) )); then
  echo "Disabling rviz with ${PHYSICAL_MEMORY_GB} GiB of RAM"
  touch "${ROS2_SOURCE_DIRECTORY}/ros2/rviz/COLCON_IGNORE"
fi

#
# Install rosdep packages
#

if [[ "${OSTYPE}" != "darwin"* ]]; then
  # Install rosdep
  [ -f "/etc/ros/rosdep/sources.list.d/20-default.list" ] || sudo rosdep init

  # Update rosdep
  rosdep update

  # Install rosdep packages
  echo "Installing rosdep packages..."
  rosdep install \
    --os=ubuntu:${CODENAME} \
    --from-paths "${ROS2_SOURCE_DIRECTORY}" \
    --ignore-src \
    --rosdistro ${ROS2_DISTRO} \
    --as-root=pip:false \
    --default-yes \
    --skip-keys "${ROSDEP_IGNORE_KEYS}"
fi
