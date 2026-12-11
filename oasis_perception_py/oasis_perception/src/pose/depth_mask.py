# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0

import cv2
import numpy as np


# Maximum height of the depth-masked image sent to the pose detector, in pixels
INFERENCE_HEIGHT: int = 240

# White point for the Kinect depth preview, in millimeters
DEPTH_WHITE_MM: int = 4500

# OpenCV supplies BGR. Publish RGB and keep the missing-depth bin black.
VIRIDIS_RGB: np.ndarray = cv2.applyColorMap(
    np.arange(256, dtype=np.uint8), cv2.COLORMAP_VIRIDIS
)[:, :, ::-1].copy()
VIRIDIS_RGB[0] = 0


def prepare_masked_inference(color: np.ndarray, depth_mm: np.ndarray) -> np.ndarray:
    """Mask invalid depth in color and scale proportionally for inference."""
    if depth_mm.dtype != np.uint16 or depth_mm.shape != color.shape[:2]:
        raise ValueError(
            "Expected a registered 16-bit depth map matching the color image"
        )

    # Kinect registered depth is zero wherever the sensor has no return
    valid: np.ndarray = cv2.compare(depth_mm, 0, cv2.CMP_GT)
    masked: np.ndarray = cv2.copyTo(color, valid)
    height: int
    width: int
    height, width = depth_mm.shape
    if height <= INFERENCE_HEIGHT:
        return masked
    size: tuple[int, int] = (
        max(1, width * INFERENCE_HEIGHT // height),
        INFERENCE_HEIGHT,
    )
    return cv2.resize(masked, size, interpolation=cv2.INTER_AREA)


def render_registered_depth(depth_mm: np.ndarray, rgb: np.ndarray) -> None:
    """Write Viridis directly into the RGB destination for landmark drawing."""
    gray: np.ndarray = cv2.convertScaleAbs(depth_mm, alpha=255.0 / DEPTH_WHITE_MM)
    cv2.applyColorMap(gray, VIRIDIS_RGB, dst=rgb)
