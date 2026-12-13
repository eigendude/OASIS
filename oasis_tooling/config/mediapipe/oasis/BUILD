# Copyright (C) 2026 Garrett Brown
# This file is part of OASIS - https://github.com/eigendude/OASIS
# SPDX-License-Identifier: Apache-2.0
# See the file LICENSE.txt for more information.

load("@rules_cc//cc:cc_binary.bzl", "cc_binary")

# Keep all calculator registrations, protobuf and Abseil private to one DSO
cc_binary(
    name = "oasis_mediapipe",
    srcs = ["HelloWorld.cpp", "MediaPipe.cpp", "MediaPipe.h"],
    linkopts = select({
        "@platforms//os:macos": [
            "-Wl,-exported_symbol,_OasisMp*",
            "-Wl,-install_name,@rpath/liboasis_mediapipe.dylib",
        ],
        "//conditions:default": [
            "-Wl,--version-script=$(location :exports.lds)",
            "-Wl,-soname,liboasis_mediapipe.so",
        ],
    }),
    linkshared = True,
    linkstatic = True,
    visibility = ["//visibility:public"],
    deps = [
        ":exports.lds",
        "//mediapipe/calculators/core:pass_through_calculator",
        "//mediapipe/framework:calculator_graph",
        "//mediapipe/framework/formats:image_frame",
        "//mediapipe/framework/port:parse_text_proto",
        "//mediapipe/framework/port:status",
        "//mediapipe/tasks/cc/vision/face_landmarker",
        "//mediapipe/tasks/cc/vision/hand_landmarker",
        "//mediapipe/tasks/cc/vision/pose_landmarker",
        "@com_google_absl//absl/status",
    ],
)
