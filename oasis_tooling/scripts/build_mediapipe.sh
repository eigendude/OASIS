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
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
source "${SCRIPT_DIR}/env_mediapipe.sh"

config="${CONFIG_DIRECTORY}/mediapipe"
prefix="${MEDIAPIPE_INSTALL_DIR}"
wheelhouse="${MEDIAPIPE_WHEELHOUSE:-${prefix}/wheels}"
python="$(command -v "${MEDIAPIPE_PYTHON_BIN:-python3}")"
cache="${MEDIAPIPE_BAZEL_DISK_CACHE-${XDG_CACHE_HOME:-${HOME}/.cache}/oasis/mediapipe}"
export PATH="${MEDIAPIPE_BIN_DIR}:${PATH}"
export MEDIAPIPE_VERSION
# The pinned release has hermetic Python lockfiles through 3.12
export HERMETIC_PYTHON_VERSION=3.12
if [[ ! -x "${MEDIAPIPE_BIN_DIR}/bazelisk" || ! -x "${MEDIAPIPE_BIN_DIR}/bazel" ]]; then
  echo "Run depinstall_mediapipe.sh first" >&2
  exit 1
fi

patches=("${config}"/000{1,3,6}-*.patch)
flags=(
  -c opt --copt=-DNDEBUG --define=ENABLE_ODML_CONVERTER=0
  --action_env=PYTHON_BIN_PATH="${python}"
  --repo_env=HERMETIC_PYTHON_VERSION="${HERMETIC_PYTHON_VERSION}"
  "--linkopt=-Wl,-rpath,${OPENCV_INSTALL_DIR}/lib"
)
if [[ -n "${cache}" ]]; then
  [[ "${cache}" == /* ]] || cache="${PWD}/${cache}"
  flags+=(--disk_cache="${cache}" --experimental_disk_cache_gc_max_size=8G)
fi
if [[ "${ARCH}" =~ ^(arm|armhf|arm64|aarch64)$ ]]; then
  export CC=clang CXX=clang++
  flags+=(--action_env=CC=clang --action_env=CXX=clang++)
fi
suffix=so
repository=linux_opencv
if [[ "${OSTYPE}" == darwin* ]]; then
  suffix=dylib
  repository=macos_opencv
  patches+=("${config}"/000{4,5}-*.patch)
  export MACOSX_DEPLOYMENT_TARGET="${MACOSX_DEPLOYMENT_TARGET:-$(sw_vers -productVersion | cut -d. -f1,2)}"
  flags+=(
    --apple_crosstool_top=@local_config_apple_cc//:toolchain
    --crosstool_top=@local_config_apple_cc//:toolchain
    --host_crosstool_top=@local_config_apple_cc//:toolchain
    --cpu="darwin_$(uname -m)" --macos_minimum_os="${MACOSX_DEPLOYMENT_TARGET}"
    --copt=-DMEDIAPIPE_GPU_BUFFER_USE_CV_PIXEL_BUFFER
  )
fi
if [[ "${MEDIAPIPE_ENABLE_GPU:-1}" != 1 ]]; then
  flags+=(--define=MEDIAPIPE_DISABLE_GPU=1)
elif [[ "${OSTYPE}" == linux* ]]; then
  flags+=('--per_file_copt=gl_context_egl\.cc$@-DMEDIAPIPE_OMIT_EGL_WINDOW_BIT')
fi
flags+=(--jobs="${MEDIAPIPE_BUILD_JOBS:-$(getconf _NPROCESSORS_ONLN)}")

# Supply OpenCV as a Bazel repository without rewriting upstream paths
opencv="${MEDIAPIPE_DIRECTORY}/opencv"
mkdir -p "${opencv}" "${prefix}/include/oasis_mp" "${prefix}/lib" "${wheelhouse}"
touch "${opencv}/WORKSPACE"
ln -sfn "${config}/opencv.BUILD" "${opencv}/BUILD"
for dir in include lib; do
  ln -sfn "${OPENCV_INSTALL_DIR}/${dir}" "${opencv}/${dir}"
done
flags+=(--override_repository="${repository}=${opencv}")

prepare_adapter() {
  cp -R "${config}/oasis" mediapipe/tasks/
}
OASIS_SOURCE_OUTPUTS=(--exclude='/bazel-*' --exclude=/build/ --exclude=/dist/
  --exclude=/mediapipe.egg-info/ --exclude=__pycache__/)
OASIS_SOURCE_KEY="$(git hash-object -- "${config}"/oasis/* | git hash-object --stdin)"
OASIS_SOURCE_CONFIGURE=prepare_adapter prepare_git_source "${MEDIAPIPE_SOURCE_DIR}" \
  "${MEDIAPIPE_URL}" "refs/tags/v${MEDIAPIPE_VERSION}" "${patches[@]}"

# One analysis and compilation for the ROS shared library and Python wheel
(
  cd "${MEDIAPIPE_SOURCE_DIR}"
  bazelisk build "${flags[@]}" \
    //mediapipe/tasks/oasis:oasis_mediapipe \
    "//mediapipe/tasks/c:libmediapipe.${suffix}" \
    //mediapipe/tasks/metadata:{image_segmenter_metadata,metadata,object_detector_metadata}_schema_py \
    //mediapipe/tasks/metadata:schema_py

  rm -rf build dist mediapipe.egg-info
  "${python}" setup.py build_py --link-opencv bdist_wheel
)

library="liboasis_mediapipe.${suffix}"
install -m 755 "${MEDIAPIPE_BUILD_DIR}/mediapipe/tasks/oasis/${library}" "${prefix}/lib/"
install -m 644 "${MEDIAPIPE_SOURCE_DIR}/mediapipe/tasks/oasis/MediaPipe.h" "${prefix}/include/oasis_mp/"
wheel=("${MEDIAPIPE_SOURCE_DIR}"/dist/mediapipe-"${MEDIAPIPE_VERSION}"-*.whl)
cp "${wheel[@]}" "${wheelhouse}/"

# Use OASIS OpenCV and keep the NumPy ABI shared with cv_bridge
NUMPY_PYTHON_BIN="${python}" "${SCRIPT_DIR}/install_numpy.sh"
constraint="$(mktemp)"
trap 'rm -f "${constraint}"' EXIT
"${python}" -c 'import numpy; print(f"numpy=={numpy.__version__}")' > "${constraint}"
"${python}" -m pip install --break-system-packages -c "${constraint}" -r "${MEDIAPIPE_SOURCE_DIR}/requirements.txt"
"${python}" -m pip install --break-system-packages --force-reinstall --no-deps "${wheel[@]}"
if [[ "${OSTYPE}" == darwin* ]]; then
  "${python}" -m pip check
fi

# The wheel and the ROS adapter each embed their own Metal classes.
# Exercise them in separate processes, just like the installed nodes.
"${python}" - <<'PY'
import os
import sys
from pathlib import Path

import cv2
import mediapipe as mp
from mediapipe.tasks.python.core.mediapipe_c_bindings import load_raw_library

opencv = Path(os.environ["OPENCV_PYTHON_INSTALL_DIR"]).resolve()
if not Path(cv2.__file__).resolve().is_relative_to(opencv):
    sys.exit(f"Unexpected OpenCV module: {cv2.__file__}")
if mp.__version__ != os.environ["MEDIAPIPE_VERSION"]:
    sys.exit(f"Unexpected MediaPipe version: {mp.__version__}")
load_raw_library()
print("MediaPipe", mp.__version__, mp.__file__)
PY

"${python}" - "${prefix}/lib/${library}" <<'PY'
import ctypes
import sys

hello = ctypes.CDLL(sys.argv[1]).OasisMpHelloWorld
hello.restype = ctypes.c_bool
if not hello():
    sys.exit("MediaPipe graph failed")
PY
