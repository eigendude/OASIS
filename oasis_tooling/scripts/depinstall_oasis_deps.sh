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

# Import OASIS depends paths and config
source "${SCRIPT_DIR}/env_oasis_deps.sh"

# rosdep keys to ignore
ROSDEP_IGNORE_KEYS=" \
  ament_black \
  ament_cmake_black \
  clang-format \
  image_view \
  launch_testing \
  launch_testing_ament_cmake \
  launch_testing_ros \
  libavfilter-dev \
  libcamera \
  libopencv-core \
  libopencv-dev \
  libopencv-imgcodecs \
  libopencv-imgproc \
  libopencv-imgproc-dev \
  nanobind-dev \
  python_cmake_module \
  python3-matplotlib \
  python3-numpy \
  python3-opencv \
  ros_testing \
"

#
# Load ROS 2 environment
#

# Load ROS 2 Desktop
set +o nounset
source "${ROS2_DESKTOP_DIRECTORY}/install/setup.bash"
set -o nounset

# Rolling cv_bridge exports ament_ros_defaults from the ROS desktop underlay
if [[ ! -f "${ROS2_INSTALL_DIRECTORY}/share/ament_cmake_ros_core/cmake/ament_cmake_ros_coreConfig.cmake" ]]; then
  echo "Rebuild the ROS desktop underlay with ament_cmake_ros_core before installing cv_bridge" >&2
  exit 1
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
    # Development tools and ROS tools
    bc
    build-essential
    ccache
    cmake
    git
    ros-dev-tools
    python3-pip

    # Needed for ROS message generation
    python3-lark

    # Needed by cv_bridge, dev dependency of tracetools package in ros2_tracing stack
    liblttng-ust-dev

    # Needed by image_pipeline
    liborocos-kdl-dev

    # Needed by image_transport and plugins
    libconsole-bridge-dev
    libspdlog-dev
    libtinyxml2-dev

    # FFmpeg filter headers have no Ubuntu rosdep key
    libavfilter-dev

    # Needed for image_view
    libavif-dev

    # Needed for v4l2_camera
    libyaml-cpp-dev

    # Needed for custom OpenCV build
    libopenblas-dev
    libopenexr-dev
    libprotobuf-dev

    # Needed for libfreenect2
    libturbojpeg0-dev
    libusb-1.0-0-dev
    ocl-icd-opencl-dev

    # libcec dependencies
    libudev-dev
    libxrandr-dev
    swig

    # Pinned libcamera, its PiSP pipeline, cam, Python and GStreamer bindings
    libatomic1
    libevent-dev
    libglib2.0-dev
    libgnutls28-dev
    libgstreamer-plugins-base1.0-dev
    libjpeg-dev
    libssl-dev
    libtiff-dev
    libyaml-dev
    meson
    ninja-build
    nlohmann-json3-dev
    openssl
    pkg-config
    pybind11-dev
    python3-dev
    python3-jinja2
    python3-ply
    python3-yaml
    v4l-utils
  )

  # Needed for OpenCL support for oasis_kinect2
  APT_PACKAGES+=(
    clinfo
    ocl-icd-opencl-dev
    opencl-clhpp-headers
  )
  if [[ "${ARCH}" == amd64 ]]; then
    # Intel GPU depth processing and VAAPI JPEG decoding
    APT_PACKAGES+=(
      intel-opencl-icd
      libjpeg-dev
      libva-dev
    )
  else
    # Portable OpenCL implementation
    APT_PACKAGES+=(
      pocl-opencl-icd
    )
  fi

  sudo apt install -y --no-install-recommends "${APT_PACKAGES[@]}"

  # Keep build-only headers outside the system Python installation
  "${PYTHON_BASE_EXECUTABLE}" -m pip install --no-deps --upgrade \
    --target "${NANOBIND_DIRECTORY}" "nanobind==${NANOBIND_VERSION}"

  # NumPy is needed by cv_bridge's CMake configure step.
  NUMPY_PYTHON_BIN="python3" \
    "${SCRIPT_DIR}/install_numpy.sh"
fi

#
# Install build dependencies (macOS)
#

if [[ "${OSTYPE}" == "darwin"* ]]; then
  brew update

  brew install \
    boost \
    glew \
    glfw \
    googletest \
    jpeg-turbo \
    libogg \
    libusb \
    meson \
    opencl-clhpp-headers \
    openssl@3 \
    pkgconf \
    swig \
    theora \
    yaml-cpp \
    zstd

  if [[ "${OASIS_ENABLE_PCL}" == ON ]]; then
    brew install --formula pcl
  else
    echo "Disabling PCL and the mesh viewer on Xcode ${xcode_major}"
  fi

  "${PYTHON_VENV_DIRECTORY}/bin/python3" -m pip install "nanobind==${NANOBIND_VERSION}"
fi

#
# Directory setup
#

# Ensure a clean slate for source code without deleting directories
mkdir -p "${OASIS_DEPENDS_SOURCE_DIRECTORY}"
if [[ -d "${OASIS_DEPENDS_SOURCE_DIRECTORY}" ]]; then
  # Retired checkouts may contain user edits. Keep the entire tree in place
  retired_openni="${OASIS_DEPENDS_SOURCE_DIRECTORY}/depends/OpenNI2"
  retired_libcamera="${OASIS_DEPENDS_SOURCE_DIRECTORY}/ros-perception/oasis_libcamera_cmake"
  if [[ -d "${retired_libcamera}" ]]; then
    touch "${retired_libcamera}/COLCON_IGNORE"
  fi
  if [[ -d "${retired_openni}" ]]; then
    touch "${retired_openni}/COLCON_IGNORE"
  fi
  find "${OASIS_DEPENDS_SOURCE_DIRECTORY}" \( -path "${retired_openni}" -o -path "${retired_libcamera}" \) -prune -o \
    -name .git -type d -print | while IFS= read -r git_dir; do
    repo_dir="$(dirname "${git_dir}")"
    git -C "${repo_dir}" reset --hard HEAD
    git -C "${repo_dir}" clean -fdx
  done
fi

#
# Download OASIS dependency source code
#

vcs import --force "${OASIS_DEPENDS_SOURCE_DIRECTORY}" < "${PACKAGE_DIRECTORY}/config/depends.repos"

# vcs import fetches branch updates but leaves existing local branches in place
for dependency in \
  depends/ORB_SLAM_OASIS \
  depends/libfreenect2 \
  ros-perception/apriltag_ros \
  ros-perception/camera_ros \
  ros-perception/ffmpeg_encoder_decoder \
  ros-perception/image_pipeline \
  ros-perception/image_transport_plugins \
  ros-perception/oasis_kinect2 \
  ros-perception/ros2_v4l2_camera \
  ros-perception/vision_opencv
do
  repo_dir="${OASIS_DEPENDS_SOURCE_DIRECTORY}/${dependency}"
  if git -C "${repo_dir}" symbolic-ref --quiet HEAD > /dev/null; then
    git -C "${repo_dir}" merge --ff-only '@{upstream}'
  fi
done

#
# Patch dependency sources
#

apply_dependency_patches() {
  local repository="$1"
  local patch_directory="${2:-${repository##*/}}"
  local dependency_patch
  for dependency_patch in "${CONFIG_DIRECTORY}/${patch_directory}/"*.patch; do
    echo "Applying ${patch_directory}/${dependency_patch##*/}"
    git -C "${OASIS_DEPENDS_SOURCE_DIRECTORY}/${repository}" apply "${dependency_patch}"
  done
}

# Apply the upstream patch on a detached HEAD so master stays clean for vcs import
(
  cd "${OASIS_DEPENDS_SOURCE_DIRECTORY}/ros-perception/ffmpeg_image_transport"
  patch_dir="${CONFIG_DIRECTORY}/ffmpeg_image_transport"
  git checkout --detach origin/master
  if ! git -c user.name="OASIS dependency installer" -c user.email=oasis@localhost \
    am --committer-date-is-author-date "${patch_dir}/0001-PR-66-Keep-the-default-bitrate-for-unconfigured-camera-streams.patch"; then
    git am --abort
    exit 1
  fi
  git apply "${patch_dir}/0002-PR-67-Expose-VAAPI-RGB-conversion.patch"
  git apply "${patch_dir}/0003-Default-CPU-H264-to-ultrafast.patch"
  git apply "${patch_dir}/0004-Expose-H264-and-hardware-H265-transports.patch"
)

# Keep background subtraction headless on both platforms
apply_dependency_patches ros-perception/bgslibrary

# Enable packed RGB conversion in the VAAPI encoder on both platforms
apply_dependency_patches ros-perception/ffmpeg_encoder_decoder

# Forward camera JPEGs through the configured compressed transport publisher
apply_dependency_patches ros-perception/image_transport_plugins compressed_image_transport

# Optional same-exposure local tag search on rectified images
apply_dependency_patches ros-perception/apriltag_ros

# Register libcec with ament
apply_dependency_patches depends/libcec

if [[ "${OSTYPE}" == "darwin"* ]]; then
  apply_dependency_patches ros-perception/ffmpeg_encoder_decoder ffmpeg_encoder_decoder/macos
  for repository in \
    depends/pangolin \
    ros-perception/image_pipeline \
    ros-perception/image_transport_plugins
  do
    apply_dependency_patches "${repository}"
  done
else
  # Optional CUDA and OpenCL front ends for the reference AprilTag detector
  apply_dependency_patches ros-perception/apriltag

  # Apply the Linux libcamera driver patches
  apply_dependency_patches ros-perception/camera_ros
fi

# Disable image_view on systems with <= 4GiB memory
if (( $(echo "${PHYSICAL_MEMORY_GB} <= 4" | bc -l) )); then
  echo "Disabling image_view with ${PHYSICAL_MEMORY_GB} GiB of RAM"
  touch "${OASIS_DEPENDS_SOURCE_DIRECTORY}/ros-perception/image_pipeline/image_view/COLCON_IGNORE"
fi

# Install the colcon package metadata and build definitions
cp -v \
  "${CONFIG_DIRECTORY}/i2cdevlib/CMakeLists.txt" \
  "${CONFIG_DIRECTORY}/i2cdevlib/package.xml" \
  "${OASIS_DEPENDS_SOURCE_DIRECTORY}/depends/i2cdevlib"

# libcec
cp -v \
  "${CONFIG_DIRECTORY}/libcec/colcon.pkg" \
  "${CONFIG_DIRECTORY}/libcec/package.xml" \
  "${OASIS_DEPENDS_SOURCE_DIRECTORY}/depends/libcec"

# libfreenect2
cp -v \
  "${CONFIG_DIRECTORY}/libfreenect2/colcon.pkg" \
  "${CONFIG_DIRECTORY}/libfreenect2/package.xml" \
  "${OASIS_DEPENDS_SOURCE_DIRECTORY}/depends/libfreenect2"

# Enable GPU depth processing and hardware JPEG decoding on x86 Linux.
# libfreenect2 falls back to TurboJPEG if VAAPI cannot initialize
if [[ "${OSTYPE}" == linux* && "${ARCH}" == amd64 ]]; then
  sed -i -e 's/-DENABLE_OPENCL=OFF/-DENABLE_OPENCL=ON/' \
    -e 's/-DENABLE_VAAPI=OFF/-DENABLE_VAAPI=ON/' \
    "${OASIS_DEPENDS_SOURCE_DIRECTORY}/depends/libfreenect2/colcon.pkg"
fi

# ORB_SLAM_OASIS
cp -v \
  "${CONFIG_DIRECTORY}/ORB_SLAM_OASIS/package.xml" \
  "${OASIS_DEPENDS_SOURCE_DIRECTORY}/depends/ORB_SLAM_OASIS"

# Disable ORB_SLAM_OASIS on systems with <= 4GiB memory
if (( $(echo "${PHYSICAL_MEMORY_GB} <= 4" | bc -l) )); then
  echo "Disabling ORB_SLAM_OASIS with ${PHYSICAL_MEMORY_GB} GiB of RAM"
  touch "${OASIS_DEPENDS_SOURCE_DIRECTORY}/depends/ORB_SLAM_OASIS/COLCON_IGNORE"
fi

# Disable pangolin on systems with <= 4GiB memory
if (( $(echo "${PHYSICAL_MEMORY_GB} <= 4" | bc -l) )); then
  echo "Disabling pangolin with ${PHYSICAL_MEMORY_GB} GiB of RAM"
  touch "${OASIS_DEPENDS_SOURCE_DIRECTORY}/depends/pangolin/COLCON_IGNORE"
fi

# vision_opencv
echo "Disabling vision_opencv's OpenCV tests..."
touch "${OASIS_DEPENDS_SOURCE_DIRECTORY}/ros-perception/vision_opencv/opencv_tests/COLCON_IGNORE"

#
# Install rosdeps packages (except on macOS)
#

if [[ "${OSTYPE}" != "darwin"* ]]; then
  # Install rosdep
  [ -f "/etc/ros/rosdep/sources.list.d/20-default.list" ] || sudo rosdep init

  # Update rosdep
  rosdep update

  # Download dependencies
  echo "Downloading dependency rosdeps..."

  # Install dependency rosdeps
  rosdep install \
    --os=ubuntu:${CODENAME} \
    --from-paths "${OASIS_DEPENDS_SOURCE_DIRECTORY}" \
    --ignore-src \
    --rosdistro "${ROS2_DISTRO}" \
    --as-root=pip:false \
    --default-yes \
    --skip-keys="${ROSDEP_IGNORE_KEYS}"
else
  # These backends require Linux I2C, libcamera, or V4L2 kernel interfaces
  for unsupported_backend in \
    depends/i2cdevlib \
    ros-perception/camera_ros \
    ros-perception/ros2_v4l2_camera
  do
    echo "Disabling ${unsupported_backend} on macOS"
    touch "${OASIS_DEPENDS_SOURCE_DIRECTORY}/${unsupported_backend}/COLCON_IGNORE"
  done
fi
