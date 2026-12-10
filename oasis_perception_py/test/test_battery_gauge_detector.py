################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

from pathlib import Path

import cv2
import numpy as np
import pytest
from oasis_perception.battery_gauge.detector import BatteryGaugeDetector
from oasis_perception.battery_gauge.detector import GaugeObservation
from oasis_perception.battery_gauge.sequence import FlashCalibration


TEST_DIR: Path = Path(__file__).parent
CALIBRATION: str = str(TEST_DIR.parent / "config" / "falcon_battery_gauge.npz")

# Timing bounds used by the synthetic flash tests
FLASH: FlashCalibration = FlashCalibration(0.9, 1.1, 0.32)


@pytest.fixture
def three_bars() -> np.ndarray:
    # Station stamp 1796895005401013126 ns, distinct from the calibration
    # exposure. Native 145 x 144 crop starting at (460, 286) in the full frame.
    image: np.ndarray | None = cv2.imread(
        str(TEST_DIR / "fixtures" / "falcon_gauge_three.png")
    )
    assert image is not None and image.shape == (144, 145, 3)
    return image


def synthetic_slots(image: np.ndarray, lit: tuple[int, ...]) -> np.ndarray:
    """Simulate selected LEDs on the real camera background and housing."""
    # In this crop the first LED is at (66.7, 77.6). Columns of this local basis
    # give the pitch and the half-stroke vector, in source-image pixels.
    y, x = np.indices(image.shape[:2])
    basis: np.ndarray = np.array([[6.65, 2.3], [-4.8, 5.3]])
    u, v = np.linalg.solve(
        basis, np.array([x - 66.7, y - 77.6]).reshape(2, -1)
    ).reshape((2,) + image.shape[:2])
    result: np.ndarray = image.astype(float)
    inside: np.ndarray = (u > -1.7) & (u < 4.65) & (np.abs(v) < 3.0)
    result[inside] = (20, 5, 23)
    for slot in lit:
        # Approximate each emitter's narrow amber core and its wider glow
        core: np.ndarray = np.exp(
            -0.5 * ((u - slot) / 0.24) ** 2 - 0.5 * (v / 0.99) ** 6
        )
        glow: np.ndarray = np.exp(
            -0.5 * ((u - slot) / 0.55) ** 2 - 0.5 * (v / 1.28) ** 2
        )
        result += core[:, :, None] * [43, 103, 112] + glow[:, :, None] * [18, 51, 102]
    return np.clip(result, 0, 255).astype(np.uint8)


@pytest.mark.parametrize("count", [2, 3, 4])
def test_indicated_percent(three_bars: np.ndarray, count: int) -> None:
    detector: BatteryGaugeDetector = BatteryGaugeDetector(CALIBRATION)
    image: np.ndarray = (
        three_bars if count == 3 else synthetic_slots(three_bars, tuple(range(count)))
    )
    observed: GaugeObservation | None = detector.observe(image)
    assert observed is not None and observed.bars == count
    readings: list[int | None] = [detector.update(image, i / 15) for i in range(4)]
    assert readings == [None, None, 25 * count, 25 * count]


def test_absent_gauge_and_distractors(three_bars: np.ndarray) -> None:
    # Station stamp 1796895424053681015 ns, operator moved gauge out of view.
    # Native crop starts at (495, 174) and includes the remaining train body.
    negative: np.ndarray | None = cv2.imread(
        str(TEST_DIR / "fixtures" / "falcon_gauge_out.png")
    )
    assert negative is not None and negative.shape == three_bars.shape
    # Paste the authentic illuminated bars without the surrounding housing
    bright: np.ndarray = negative.copy()
    bright[52:93, 51:90] = three_bars[52:93, 51:90]
    obscured: np.ndarray = three_bars.copy()
    obscured[44:111, 69:76] = 0
    for image in (
        negative,
        bright,
        obscured,
        three_bars[:, :71],
        synthetic_slots(three_bars, (0, 2)),
        np.hstack((three_bars, three_bars)),
    ):
        detector: BatteryGaugeDetector = BatteryGaugeDetector(CALIBRATION)
        assert detector.observe(image) is None
        assert all(detector.update(image, i / 15) is None for i in range(5))


@pytest.mark.parametrize("cover_first", [True, False])
def test_outer_lit_bar_partial_occlusion(
    three_bars: np.ndarray, cover_first: bool
) -> None:
    # An obstruction at either end covers an illuminated bar with texture
    # copied from the same housing. A visible obstruction invalidates the count.
    occluded: np.ndarray = three_bars.copy()
    if cover_first:
        occluded[72:87, 61:72] = three_bars[20:35, 61:72]
    else:
        occluded[55:75, 75:87] = three_bars[20:40, 75:87]
    detector: BatteryGaugeDetector = BatteryGaugeDetector(CALIBRATION)
    # Cover each sampling-grid phase, including the original native-frame
    # origin. Cropping alone can shift the registration by a fraction of a pixel.
    for top in range(285, 288):
        for left in range(459, 462):
            frame: np.ndarray = np.zeros((480, 640, 3), dtype=np.uint8)
            frame[top : top + occluded.shape[0], left : left + occluded.shape[1]] = (
                occluded
            )
            assert detector.observe(frame) is None


def test_dark_or_single_bar_without_calibration(three_bars: np.ndarray) -> None:
    detector: BatteryGaugeDetector = BatteryGaugeDetector(CALIBRATION)
    on: np.ndarray = synthetic_slots(three_bars, (0,))
    dark: np.ndarray = synthetic_slots(three_bars, ())
    for frame in range(60):
        image: np.ndarray = on if frame >= 30 or frame % 10 >= 5 else dark
        assert detector.update(image, frame / 15) is None


def test_calibrated_synthetic_blink_and_steady(three_bars: np.ndarray) -> None:
    on: np.ndarray = synthetic_slots(three_bars, (0,))
    off: np.ndarray = synthetic_slots(three_bars, ())
    detector: BatteryGaugeDetector = BatteryGaugeDetector(CALIBRATION, FLASH)
    readings: list[int | None] = [
        detector.update(on if i % 20 >= 8 else off, i / 20) for i in range(80)
    ]
    assert all(reading is None for reading in readings[:50])
    assert set(readings) == {None, 0}
    assert all(readings[i] is None for i in range(80) if i % 20 < 8)

    steady: BatteryGaugeDetector = BatteryGaugeDetector(CALIBRATION, FLASH)
    assert all(steady.update(on, i / 20) is None for i in range(22))
    assert steady.update(on, 1.15) == 25


def test_blanks_and_bad_images_cannot_confirm_blinks(three_bars: np.ndarray) -> None:
    on: np.ndarray = synthetic_slots(three_bars, (0,))
    for bad in (
        None,
        np.zeros_like(on),
        np.empty((0, 0, 3), dtype=np.uint8),
        on[:, :, 0],
        on.astype(float),
        on[:24, :24],
    ):
        detector: BatteryGaugeDetector = BatteryGaugeDetector(CALIBRATION, FLASH)
        for i in range(60):
            assert detector.update(on if i % 20 >= 8 else bad, i / 20) is None


def test_gap_requires_new_agreement(three_bars: np.ndarray) -> None:
    detector: BatteryGaugeDetector = BatteryGaugeDetector(CALIBRATION)
    stamps: list[float] = [0.0, 0.05, 0.10, 0.75, 0.80, 0.85]
    assert [detector.update(three_bars, stamp) for stamp in stamps] == [
        None,
        None,
        75,
        None,
        None,
        75,
    ]


def splice_far_bar(image: np.ndarray, shift: int, join: int) -> np.ndarray:
    """Insert or remove a real blurred LED period in the far-angle aperture."""
    # First LED center, pitch and half-stroke in pixels of the native crop
    origin: np.ndarray = np.array([62.79, 78.91], dtype=np.float32)
    pitch: np.ndarray = np.array([4.89, -5.50], dtype=np.float32)
    stroke: np.ndarray = np.array([0.63, 6.18], dtype=np.float32)
    y, x = np.indices(image.shape[:2], dtype=np.float32)
    coordinates: np.ndarray = np.stack((x - origin[0], y - origin[1])).reshape(2, -1)
    u, v = np.linalg.solve(np.column_stack((pitch, stroke)), coordinates).reshape(
        (2,) + x.shape
    )
    # Splice at a matching emitter and feather at the aperture margin. The
    # source pixels carry the observed optical blur and ambient illumination.
    weight: np.ndarray = (
        np.clip((u - join + 0.10) / 0.30, 0, 1)
        * np.clip((3.0 - np.abs(v)) / 0.65, 0, 1)
        * np.clip((4.9 - u) / 0.55, 0, 1)
    )[:, :, None]
    shifted: np.ndarray = cv2.remap(
        image, x + shift * pitch[0], y + shift * pitch[1], cv2.INTER_LINEAR
    )
    return np.rint(image * (1 - weight) + shifted * weight).astype(np.uint8)


@pytest.mark.parametrize(
    ("case", "expected"),
    [
        ("real_three", 75),
        ("real_two", 50),
        ("synthetic_one", None),
        ("synthetic_four", 100),
        ("obstruction", None),
        ("solid_amber", None),
    ],
)
def test_far_limit_gauge(case: str, expected: int | None) -> None:
    # Two native 145 x 145 crops from (258, 276), at Station sensor stamps
    # 1796897426736571941 ns (three lit) and 1796898042618414163 ns (two lit).
    fixture: str = (
        "falcon_gauge_far_two.png"
        if case in ("real_two", "synthetic_one")
        else "falcon_gauge_far.png"
    )
    image: np.ndarray | None = cv2.imread(str(TEST_DIR / "fixtures" / fixture))
    assert image is not None and image.shape == (145, 145, 3)
    if case == "synthetic_one":
        image = splice_far_bar(image, 1, 0)
    elif case == "synthetic_four":
        image = splice_far_bar(image, -1, 1)
    elif case == "obstruction":
        image[58:75, 68:78] = image[24:41, 68:78]
    elif case == "solid_amber":
        # An uninterrupted amber reflection on the real housing
        image[54:95, 49:87] = image[14:55, 49:87].copy()
        cv2.ellipse(
            image, (68, 74), (5, 15), 30, 0, 360, (24, 108, 221), -1, cv2.LINE_AA
        )

    detector: BatteryGaugeDetector = BatteryGaugeDetector(CALIBRATION)
    assert [detector.update(image, i / 15) for i in range(4)] == [
        None,
        None,
        expected,
        expected,
    ]


def test_oblique_two_bar_pass() -> None:
    # Native frame 1796899777754163163. The operator held two bars throughout
    # this pass; beyond the centered limit the earlier reader published three.
    image: np.ndarray | None = cv2.imread(
        str(TEST_DIR / "fixtures" / "falcon_gauge_edge_two.jpg")
    )
    assert image is not None
    observation: GaugeObservation | None = BatteryGaugeDetector(CALIBRATION).observe(
        image
    )
    assert observation is None or observation.bars == 2


def test_aperture_reflecting_white_light(three_bars: np.ndarray) -> None:
    reflected: np.ndarray = three_bars.copy()
    aperture: np.ndarray = reflected[52:93, 51:90]
    aperture[:, :, 0] = aperture[:, :, 2]
    assert BatteryGaugeDetector(CALIBRATION).observe(reflected) is None


def test_physically_confirmed_steady_one_bar_waits_for_flash_calibration() -> None:
    # Native Station exposure 1796902139101201830. The operator confirmed
    # continuous light at one bar and parked the gauge at the lower right.
    image: np.ndarray | None = cv2.imread(
        str(TEST_DIR / "fixtures" / "falcon_gauge_one.jpg")
    )
    assert image is not None
    detector: BatteryGaugeDetector = BatteryGaugeDetector(CALIBRATION)
    observation: GaugeObservation | None = detector.observe(image)
    assert observation is not None and observation.bars == 1
    assert all(detector.update(image, frame / 15) is None for frame in range(30))


def test_calibrated_steady_level_requires_resolved_slots() -> None:
    # At the center-limit view, the operator's two-bar and one-bar recordings
    # can both match the one-emitter footprint for several seconds
    image: np.ndarray | None = cv2.imread(
        str(TEST_DIR / "fixtures" / "falcon_gauge_oblique_low.jpg")
    )
    assert image is not None
    reader: BatteryGaugeDetector = BatteryGaugeDetector(CALIBRATION, FLASH)
    assert all(reader.update(image, i / 15) != 25 for i in range(35))


def test_real_flash_exposures_and_terminal_dark() -> None:
    # Station captured these two phases on the same parked battery. Replay
    # the observed half-second phases with a 15 Hz camera sampling grid.
    lit: np.ndarray | None = cv2.imread(
        str(TEST_DIR / "fixtures" / "falcon_flash_lit.jpg")
    )
    dark: np.ndarray | None = cv2.imread(
        str(TEST_DIR / "fixtures" / "falcon_flash_dark.jpg")
    )
    assert lit is not None and dark is not None
    reader: BatteryGaugeDetector = BatteryGaugeDetector(CALIBRATION, FLASH)
    values: list[int | None] = [
        reader.update(lit if i % 15 >= 7 else dark, i / 15) for i in range(75)
    ]
    assert set(values) == {0, None}
    assert all(reader.update(dark, i / 15) is None for i in range(75, 105))
