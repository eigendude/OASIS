################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################


from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np
from oasis_perception.battery_gauge.sequence import FlashCalibration
from oasis_perception.battery_gauge.sequence import GaugeSequence


# Housing templates cover 97 camera pixels, sampled every third pixel
STRIDE: int = 3
HOUSING_AXIS: np.ndarray = np.arange(-48, 49, STRIDE, dtype=np.float32)
HOUSING_GRID: np.ndarray = np.stack(np.meshgrid(HOUSING_AXIS, HOUSING_AXIS), axis=-1)

# Across the LEDs, sample every quarter pitch including a 1.5-pitch margin.
# Along each stroke sample 13 points from -2 to +2 half-stroke lengths.
PITCH_SAMPLES: int = 4
APERTURE_GRID: np.ndarray = np.stack(
    np.meshgrid(np.arange(-6, 19) / PITCH_SAMPLES, np.linspace(-2, 2, 13)), axis=-1
).astype(np.float32)


def housing_channel(image: np.ndarray) -> np.ndarray:
    """Antialias the camera's red channel before subsampling the pack."""
    return cv2.GaussianBlur(image[:, :, 2], (7, 7), 1.6)


def sample_pixels(image: np.ndarray, points: np.ndarray) -> np.ndarray:
    """Bilinearly sample native camera pixels at the given (x, y) positions."""
    # OpenCV's packed CV_32FC2 map carries both coordinates. Its Python
    # type stub requires a second array even though the native API accepts None.
    return cv2.remap(image, points, None, cv2.INTER_LINEAR)  # type: ignore[call-overload]


def _unit_contrast(values: np.ndarray) -> np.ndarray:
    centered: np.ndarray = values - values.mean(axis=-1, keepdims=True)
    length: np.ndarray = np.linalg.norm(centered, axis=-1, keepdims=True)
    return centered / np.maximum(length, 1e-6)


@dataclass(frozen=True)
class GaugeObservation:
    """Visible slot count and four ordered LED centers in camera pixels."""

    bars: int
    slots: np.ndarray
    # Normalized housing correlation and corresponding calibration view
    score: float
    pose: int


class BatteryGaugeDetector:
    """Register the housing, then fit adjacent copies of its measured LED."""

    def __init__(
        self, reference_path: str, flash: FlashCalibration | None = None
    ) -> None:
        self._sequence: GaugeSequence = GaugeSequence(flash)
        with np.load(reference_path, allow_pickle=False) as data:
            if not {"housing", "emitter", "basis"}.issubset(data.files):
                raise ValueError(
                    "Gauge calibration requires housing, emitter and basis arrays; rebuild with calibrate_battery_gauge.py"
                )
            housing: np.ndarray = np.log1p(data["housing"].astype(np.float32))
            # Older calibration files store an equal number of lighting
            # examples per view. New files pack them in view order.
            counts: np.ndarray = (
                data["housing_counts"]
                if "housing_counts" in data
                else np.full(housing.shape[0], housing.shape[1], dtype=int)
            )
            housing = housing.reshape(-1, *housing.shape[-2:])
            self._basis: np.ndarray = data["basis"]
            emitters: np.ndarray = data["emitter"]

        # At the oblique limit, adjacent emitters project within one half-
        # stroke of each other perpendicular to their long axes. The observed
        # two-bar and one-bar footprints can then be indistinguishable.
        stroke: np.ndarray = self._basis[:, 1]
        self._separated: np.ndarray = np.abs(np.linalg.det(self._basis)) >= (
            stroke * stroke
        ).sum(axis=1)

        # A 23-pixel disk encloses all four LEDs and their halo in every view.
        # Only the printed case and surrounding LEGO can locate the gauge.
        self._mask: np.ndarray = (
            np.linalg.norm(HOUSING_GRID - [8, -8], axis=-1) > 23
        ).astype(np.float32)
        self._area: float = float(self._mask.sum())
        mean: np.ndarray = (housing * self._mask).sum(
            axis=(-1, -2), keepdims=True
        ) / self._area
        centered: np.ndarray = (housing - mean) * self._mask
        normalized: np.ndarray = centered / np.maximum(
            np.linalg.norm(centered, axis=(-1, -2), keepdims=True), 1e-6
        )

        self._housing: list[np.ndarray] = np.split(normalized, np.cumsum(counts)[:-1])

        # Each hypothesis adds one emitter at the next physical slot. This
        # same projection accounts for the LEDs merging at oblique angles.
        patterns: np.ndarray = np.zeros(
            (len(emitters), 4, *APERTURE_GRID.shape[:2]), dtype=np.float32
        )
        for slot in range(4):
            start: int = slot * PITCH_SAMPLES
            patterns[:, slot:, :, start : start + emitters.shape[-1]] += emitters[
                :, None
            ]
        self._patterns: np.ndarray = _unit_contrast(
            patterns.reshape(len(emitters), 4, -1)
        )
        # Allow half a registration cell of displacement in quarter-cell steps
        axis: np.ndarray = np.linspace(-STRIDE / 2, STRIDE / 2, 5, dtype=np.float32)
        self._shifts: np.ndarray = np.stack(np.meshgrid(axis, axis), axis=-1).reshape(
            -1, 2
        )
        self._offsets: np.ndarray = APERTURE_GRID.reshape(-1, 2) @ self._basis

    def _locate(self, image: np.ndarray) -> tuple[int, np.ndarray, float] | None:
        field: np.ndarray = np.log1p(
            housing_channel(image)[::STRIDE, ::STRIDE].astype(np.float32)
        )

        def correlate(kernel: np.ndarray) -> np.ndarray:
            return cv2.matchTemplate(field, kernel, cv2.TM_CCORR)

        # All reference views share the same mask. Compute the local contrast
        # once, with a floor of 0.04 log intensity units per housing pixel.
        energy: np.ndarray = cv2.matchTemplate(field * field, self._mask, cv2.TM_CCORR)
        contrast: np.ndarray = np.sqrt(
            np.maximum(
                energy - correlate(self._mask) ** 2 / self._area, self._area * 0.04**2
            )
        )
        maps: np.ndarray = (
            np.stack(
                [
                    np.maximum.reduce([correlate(reference) for reference in view])
                    for view in self._housing
                ]
            )
            / contrast
        )
        view, y, x = np.unravel_index(maps.argmax(), maps.shape)
        peak: float = float(maps[view, y, x])
        if peak < 0.77:
            return None

        # Exclude the same housing within 24 pixels. A competing match at
        # another location within 0.05 correlation makes the pack ambiguous.
        locations: np.ndarray = maps.max(axis=0)
        cv2.circle(locations, (int(x), int(y)), 8, -1, cv2.FILLED)
        if locations.max() > max(0.77, peak - 0.05):
            return None

        def refine(line: np.ndarray, index: int) -> float:
            if index == 0 or index + 1 == line.size:
                return float(index)
            left, right = float(line[index - 1]), float(line[index + 1])
            # Vertex of the parabola through the peak and its two neighbors
            return index + (left - right) / min(-1e-4, 2 * (left + right - 2 * peak))

        peak_xy: np.ndarray = np.array(
            [refine(maps[view, y, :], int(x)), refine(maps[view, :, x], int(y))],
            np.float32,
        )
        origin: np.ndarray = STRIDE * peak_xy - HOUSING_AXIS[0]
        return int(view), origin, peak

    def observe(self, image: np.ndarray) -> GaugeObservation | None:
        """Read one native-resolution BGR frame; return None on uncertainty."""
        if (
            image.ndim != 3
            or image.shape[2] != 3
            or image.dtype != np.uint8
            or min(image.shape[:2]) < 2 * int(HOUSING_AXIS[-1]) + 1
        ):
            return None
        located: tuple[int, np.ndarray, float] | None = self._locate(image)
        if located is None:
            return None
        view, origin, housing_score = located
        points: np.ndarray = origin + self._shifts[:, None, :] + self._offsets[view]
        # Green preserves LED contrast when the red LED cores saturate
        pixels: np.ndarray = sample_pixels(image, points)
        samples: np.ndarray = pixels[:, :, 1].astype(np.float32)
        patterns: np.ndarray = self._patterns[view]
        fits: np.ndarray = _unit_contrast(samples) @ patterns.T
        peaks: np.ndarray = fits.max(axis=0)
        runner_up, best = np.argsort(peaks)[-2:]
        shift: int = int(fits[:, best].argmax())
        measured: np.ndarray = samples[shift]
        low, high = np.quantile(measured, [0.10, 0.98])
        count: int
        if samples.max() <= 26:
            # Dark across the entire registered aperture and both guard regions
            count = 0
        else:
            # Test absolute shape, count separation and the local fit. The
            # last term rejects an occluding edge or a solid amber reflection
            # even when the best count matches the overall bright silhouette.
            if (
                high - low < 35
                or peaks[best] < 0.91
                or peaks[best] - peaks[runner_up] < 0.015
            ):
                return None
            profile: np.ndarray = patterns[best]
            signal: np.ndarray = measured - measured.mean()
            residual: np.ndarray = signal - (signal @ profile) * profile
            # Even a narrow obstruction can erase half of one stroke. Require
            # every sampled point to agree within half the lit-dark contrast.
            if np.abs(residual).max() > 0.5 * (high - low):
                return None
            # Measure the emitter color above its local background. All
            # calibration views have more red than blue LED contrast, even
            # under blue illumination. Leave headroom for camera noise.
            blue, green, red = profile @ pixels[shift]
            if red - blue < 0.35 * green:
                return None
            count = int(best) + 1
            origin = origin + self._shifts[shift]
        slots: np.ndarray = origin + np.arange(4)[:, None] * self._basis[view, 0]
        return GaugeObservation(count, slots, housing_score, view)

    def update(self, image: np.ndarray | None, stamp_seconds: float) -> int | None:
        """Return the indicated percentage confirmed at this camera timestamp."""
        reading: GaugeObservation | None = (
            self.observe(image) if image is not None else None
        )
        if reading is None or (reading.bars == 1 and not self._separated[reading.pose]):
            return self._sequence.update(None, stamp_seconds, None)
        x, y = reading.slots.mean(axis=0)
        width: float = 4 * float(np.linalg.norm(self._basis[reading.pose, 0]))
        return self._sequence.update(
            reading.bars, stamp_seconds, (float(x), float(y)), width
        )
