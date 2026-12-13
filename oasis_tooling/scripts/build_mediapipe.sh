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

#
# Environment paths and configuration
#

# Get the absolute path to this script
SCRIPT_DIR="$(cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd -P)"

# Import MediaPipe and OpenCV paths and config
source "${SCRIPT_DIR}/env_mediapipe.sh"

if [[ ! -x "${MEDIAPIPE_BIN_DIR}/bazelisk" || ! -x "${MEDIAPIPE_BIN_DIR}/bazel" ]]; then
  echo "Run depinstall_mediapipe.sh to install Bazelisk" >&2
  exit 1
fi

export PATH="${MEDIAPIPE_BIN_DIR}:${PATH}"
export MEDIAPIPE_VERSION
MEDIAPIPE_PYTHON_BIN="$(command -v "${MEDIAPIPE_PYTHON_BIN:-python3}")"

#
# Directory setup
#

mkdir -p "${MEDIAPIPE_OPENCV_DIR}"
mkdir -p "${MEDIAPIPE_INSTALL_DIR}/include/oasis_mp"
mkdir -p "${MEDIAPIPE_INSTALL_DIR}/lib"
mkdir -p "${MEDIAPIPE_WHEELHOUSE}"

#
# Prepare MediaPipe
#

mediapipe_patches=(
  "${MEDIAPIPE_CONFIG_DIR}/0001-Use-prebuilt-Bazel-outputs.patch"
  "${MEDIAPIPE_CONFIG_DIR}/0002-Omit-incompatible-SQLite-retriever.patch"
)

if [[ "${OSTYPE}" == "darwin"* ]]; then
  mediapipe_patches+=("${MEDIAPIPE_CONFIG_DIR}/0003-Include-Abseil-cleanup-for-Metal.patch")
fi

OASIS_SOURCE_OUTPUTS=(
  --exclude='/bazel-*'
  --exclude=/MODULE.bazel.lock
  --exclude=/mediapipe/tasks/oasis
  --exclude=/build/
  --exclude=/dist/
  --exclude=/mediapipe.egg-info/
  --exclude=__pycache__/
)
prepare_git_source "${MEDIAPIPE_SOURCE_DIR}" "${MEDIAPIPE_URL}" "refs/tags/v${MEDIAPIPE_VERSION}" \
  "${mediapipe_patches[@]}"

# Let Bazel track the OASIS adapter and the same OpenCV used by cv_bridge
ln -sfn "${MEDIAPIPE_CONFIG_DIR}/oasis" "${MEDIAPIPE_SOURCE_DIR}/mediapipe/tasks/oasis"
touch "${MEDIAPIPE_OPENCV_DIR}/WORKSPACE"
ln -sfn "${MEDIAPIPE_CONFIG_DIR}/opencv.BUILD" "${MEDIAPIPE_OPENCV_DIR}/BUILD"
ln -sfn "${OPENCV_INSTALL_DIR}/include" "${MEDIAPIPE_OPENCV_DIR}/include"
ln -sfn "${OPENCV_INSTALL_DIR}/lib" "${MEDIAPIPE_OPENCV_DIR}/lib"

#
# Configure MediaPipe
#

# Bazel tools use the upstream Python 3.12 lockfile
export HERMETIC_PYTHON_VERSION=3.12
bazel_args=(
  --compilation_mode=opt
  --copt=-DNDEBUG
  --define=ENABLE_ODML_CONVERTER=0
  --action_env=PYTHON_BIN_PATH="${MEDIAPIPE_PYTHON_BIN}"
  --repo_env=HERMETIC_PYTHON_VERSION="${HERMETIC_PYTHON_VERSION}"
  --linkopt="-Wl,-rpath,${OPENCV_INSTALL_DIR}/lib"
  --jobs="${MEDIAPIPE_BUILD_JOBS:-$(getconf _NPROCESSORS_ONLN)}"
  # Large upstream archives can exceed Bazel's default read timeout on CI
  --http_timeout_scaling=4
  --experimental_repository_downloader_retries=3
)

if [[ -n "${MEDIAPIPE_BAZEL_DISK_CACHE}" ]]; then
  bazel_args+=(
    --disk_cache="${MEDIAPIPE_BAZEL_DISK_CACHE}"
    --experimental_disk_cache_gc_max_size=8G
  )
fi

if [[ "${ARCH}" =~ ^(arm|armhf|arm64|aarch64)$ ]]; then
  export CC=clang
  export CXX=clang++
  bazel_args+=(
    --action_env=CC=clang
    --action_env=CXX=clang++
  )
elif [[ "${ARCH}" == amd64* ]] && c++ -dM -E -x c++ /dev/null | grep '^#define __BMI2__ ' > /dev/null; then
  # Abseil includes bmi2intrin.h directly on x86-64-v3. GCC requires its
  # parent header first, both for build tools and for the target library.
  bazel_args+=(
    --host_cxxopt=-includex86gprintrin.h
    --cxxopt=-includex86gprintrin.h
  )
fi

if [[ "${OSTYPE}" == "darwin"* ]]; then
  export MACOSX_DEPLOYMENT_TARGET="${MACOSX_DEPLOYMENT_TARGET:-$(sw_vers -productVersion | cut -d. -f1,2)}"
  bazel_args+=(
    --override_repository="macos_opencv=${MEDIAPIPE_OPENCV_DIR}"
    --cpu="darwin_$(uname -m)"
    --macos_minimum_os="${MACOSX_DEPLOYMENT_TARGET}"
    --copt=-DMEDIAPIPE_GPU_BUFFER_USE_CV_PIXEL_BUFFER
  )
else
  bazel_args+=(--override_repository="linux_opencv=${MEDIAPIPE_OPENCV_DIR}")
fi

if [[ "${MEDIAPIPE_ENABLE_GPU:-1}" != 1 ]]; then
  bazel_args+=(--define=MEDIAPIPE_DISABLE_GPU=1)
elif [[ "${OSTYPE}" == "linux"* ]]; then
  bazel_args+=('--per_file_copt=gl_context_egl\.cc$@-DMEDIAPIPE_OMIT_EGL_WINDOW_BIT')
fi

#
# Build the C++ library and Python wheel
#

echo "Building MediaPipe ${MEDIAPIPE_VERSION}..."
(
  cd "${MEDIAPIPE_SOURCE_DIR}"
  bazelisk build "${bazel_args[@]}" \
    //mediapipe/tasks/oasis:oasis_mediapipe \
    "//mediapipe/tasks/c:libmediapipe.${MEDIAPIPE_LIBRARY_SUFFIX}" \
    //mediapipe/tasks/metadata:image_segmenter_metadata_schema_py \
    //mediapipe/tasks/metadata:metadata_schema_py \
    //mediapipe/tasks/metadata:object_detector_metadata_schema_py \
    //mediapipe/tasks/metadata:schema_py

  rm -rf build dist mediapipe.egg-info
  "${MEDIAPIPE_PYTHON_BIN}" setup.py build_py --link-opencv bdist_wheel
)

#
# Install MediaPipe
#

echo "Installing MediaPipe..."
install -m 755 "${MEDIAPIPE_BUILD_DIR}/mediapipe/tasks/oasis/${MEDIAPIPE_LIBRARY}" "${MEDIAPIPE_INSTALL_DIR}/lib/"
install -m 644 "${MEDIAPIPE_CONFIG_DIR}/oasis/MediaPipe.h" "${MEDIAPIPE_INSTALL_DIR}/include/oasis_mp/"

# The LiteRT source archive contains an LFS pointer for the Linux GPU delegate.
# Match MediaPipe's @litert revision and verify the object before loading it.
if [[ "${ARCH}" == amd64 && "${MEDIAPIPE_ENABLE_GPU:-1}" == 1 ]]; then
  litert_commit="f3c8f18acbf1563e0f8f91d1d0b69f872d45202b"
  accelerator="libLiteRtWebGpuAccelerator.so"
  accelerator_sha256="b67f193ae6eb8ad3a15349f54aba696c97d6f981c92bc2eb1096cbe9e2835b25"
  target="${MEDIAPIPE_INSTALL_DIR}/lib/${accelerator}"
  if [[ ! -f "${target}" ]] || ! sha256sum --check --status <<<"${accelerator_sha256}  ${target}"; then
    download="$(mktemp "${target}.XXXXXXXX")"
    trap 'rm -f -- "${download}"' EXIT
    curl -fsSL --retry 3 \
      "https://media.githubusercontent.com/media/google-ai-edge/LiteRT/${litert_commit}/litert/prebuilt/linux_x86_64/${accelerator}" \
      -o "${download}"
    sha256sum --check <<<"${accelerator_sha256}  ${download}"
    chmod 755 "${download}"
    mv -f -- "${download}" "${target}"
  fi
fi

wheels=("${MEDIAPIPE_SOURCE_DIR}"/dist/mediapipe-"${MEDIAPIPE_VERSION}"-*.whl)
cp "${wheels[@]}" "${MEDIAPIPE_WHEELHOUSE}/"

# Preserve the NumPy ABI used by OpenCV and cv_bridge
NUMPY_PYTHON_BIN="${MEDIAPIPE_PYTHON_BIN}" "${SCRIPT_DIR}/install_numpy.sh"
NUMPY_VERSION="$("${MEDIAPIPE_PYTHON_BIN}" -c 'import numpy; print(numpy.__version__)')"
"${MEDIAPIPE_PYTHON_BIN}" -m pip install \
  --break-system-packages \
  "numpy==${NUMPY_VERSION}" \
  -r "${MEDIAPIPE_SOURCE_DIR}/requirements.txt"
"${MEDIAPIPE_PYTHON_BIN}" -m pip install \
  --break-system-packages \
  --force-reinstall \
  --no-deps \
  "${wheels[@]}"

#
# Verify MediaPipe
#

# The wheel and the C++ library register separate Metal classes on macOS
echo "Verifying MediaPipe..."
if [[ "${OSTYPE}" == "darwin"* ]]; then
  "${MEDIAPIPE_PYTHON_BIN}" -m pip check
fi
"${MEDIAPIPE_PYTHON_BIN}" "${SCRIPT_DIR}/verify_mediapipe.py" python
"${MEDIAPIPE_PYTHON_BIN}" "${SCRIPT_DIR}/verify_mediapipe.py" cpp \
  "${MEDIAPIPE_INSTALL_DIR}/lib/${MEDIAPIPE_LIBRARY}" \
  "${STACK_DIRECTORY}/oasis_perception_py/mediapipe"
