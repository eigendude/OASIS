# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0

import cv2
import numpy as np


# Maximum height of the depth-masked image sent to the pose detector, in pixels
INFERENCE_HEIGHT: int = 240


def prepare_masked_pose(
    rgb: np.ndarray, depth_mm: np.ndarray
) -> tuple[np.ndarray, np.ndarray]:
    """Return full-size masked RGB and a proportional copy for inference."""
    if depth_mm.dtype != np.uint16 or depth_mm.shape != rgb.shape[:2]:
        raise ValueError(
            "Expected a registered 16-bit depth map matching the color image"
        )

    # Kinect registered depth is zero wherever the sensor has no return
    valid: np.ndarray = cv2.compare(depth_mm, 0, cv2.CMP_GT)
    masked: np.ndarray = cv2.copyTo(rgb, valid)
    height: int
    width: int
    height, width = depth_mm.shape
    if height <= INFERENCE_HEIGHT:
        return masked, masked
    size: tuple[int, int] = (
        max(1, width * INFERENCE_HEIGHT // height),
        INFERENCE_HEIGHT,
    )
    return masked, cv2.resize(masked, size, interpolation=cv2.INTER_AREA)
