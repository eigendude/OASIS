# Copyright (C) 2026 Garrett Brown
# This file is part of OASIS - https://github.com/eigendude/OASIS
# SPDX-License-Identifier: Apache-2.0
# See the file LICENSE.txt for more information.

include(FindPackageHandleStandardArgs)

# Expose only the OASIS adapter. Bazel owns all MediaPipe dependencies.
find_path(MediaPipe_ADAPTER_INCLUDE NAMES oasis_mp/MediaPipe.h)
find_library(MediaPipe_ADAPTER_LIBRARY NAMES oasis_mediapipe)
find_package_handle_standard_args(MediaPipe REQUIRED_VARS
  MediaPipe_ADAPTER_INCLUDE MediaPipe_ADAPTER_LIBRARY)
mark_as_advanced(MediaPipe_ADAPTER_INCLUDE MediaPipe_ADAPTER_LIBRARY)

if(MediaPipe_FOUND AND NOT TARGET MediaPipe::MediaPipe)
  get_filename_component(MediaPipe_LIBRARY_DIR "${MediaPipe_ADAPTER_LIBRARY}" DIRECTORY)
  add_library(MediaPipe::MediaPipe SHARED IMPORTED)
  set_target_properties(MediaPipe::MediaPipe PROPERTIES
    IMPORTED_LOCATION "${MediaPipe_ADAPTER_LIBRARY}"
    INTERFACE_INCLUDE_DIRECTORIES "${MediaPipe_ADAPTER_INCLUDE}"
  )
endif()
