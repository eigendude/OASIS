# Copyright (C) 2026 Garrett Brown
# This file is part of OASIS - https://github.com/eigendude/OASIS
# SPDX-License-Identifier: Apache-2.0
# See the file LICENSE.txt for more information.

load("@rules_cc//cc:cc_library.bzl", "cc_library")

MODULES = [
    "calib3d",
    "core",
    "features2d",
    "highgui",
    "imgcodecs",
    "imgproc",
    "video",
    "videoio",
]

# The local repository root is the OpenCV installation shared with OASIS
cc_library(
    name = "opencv",
    srcs = select({
        "@platforms//os:macos": ["lib/libopencv_" + name + ".dylib" for name in MODULES],
        "//conditions:default": ["lib/libopencv_" + name + ".so" for name in MODULES],
    }),
    hdrs = glob(["include/opencv4/opencv2/**/*.h*"]),
    includes = ["include/opencv4"],
    visibility = ["//visibility:public"],
)
