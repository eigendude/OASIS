################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

import math
import runpy
from collections.abc import Callable
from collections.abc import Mapping
from pathlib import Path
from unittest.mock import Mock
from unittest.mock import patch

import cv2
import numpy as np
import pytest
from oasis_perception.nodes.battery_gauge_node import BatteryGaugeNode
from oasis_perception.battery_gauge.sequence import FlashCalibration
from sensor_msgs.msg import BatteryState
from sensor_msgs.msg import CompressedImage

from oasis_home.utils.smarthome_config import SmarthomeConfig


def test_flash_overrides_require_a_complete_measured_calibration() -> None:
    node: Mock = Mock()

    def configure(values: tuple[float, float, float]) -> None:
        params: list[Mock] = [Mock() for _ in values]
        for parameter, value in zip(params, values):
            parameter.get_parameter_value.return_value.double_value = value
        node.declare_parameter.side_effect = params

    configure((0.0, 0.0, 0.0))
    assert BatteryGaugeNode._flash_calibration(node) is None
    assert [call.args[0] for call in node.declare_parameter.call_args_list] == [
        "flash_min_period_s",
        "flash_max_period_s",
        "flash_min_phase_s",
    ]
    assert all(call.args[2].read_only for call in node.declare_parameter.call_args_list)
    configure((0.7, 1.0, 0.2))
    assert BatteryGaugeNode._flash_calibration(node) == FlashCalibration(0.7, 1.0, 0.2)
    configure((0.7, 0.0, 0.2))
    with pytest.raises(ValueError):
        BatteryGaugeNode._flash_calibration(node)


def test_gauge_only_publishes_observed_states_with_capture_timestamp() -> None:
    node: Mock = Mock()
    node._fresh.side_effect = lambda stamp: BatteryGaugeNode._fresh(node, stamp)
    node._detector.update.side_effect = [100, None, 0, None, None]
    # Encode a red patch to check BGR channel order without JPEG artifacts
    pixels: np.ndarray = np.full((16, 24, 3), (0, 0, 255), dtype=np.uint8)
    data: np.ndarray = cv2.imencode(".png", pixels)[1]
    frame: CompressedImage = CompressedImage()
    frame.header.frame_id = "station_camera"
    frame.format = "png"
    frame.data = data.tobytes()
    for sec, count in [(100, 1), (101, 1), (102, 2)]:
        frame.header.stamp.sec = sec
        frame.header.stamp.nanosec = 125_000_000
        node.get_clock().now().nanoseconds = sec * 1_000_000_000 + 200_000_000
        BatteryGaugeNode._observe(node, frame)
        assert node._publisher.publish.call_count == count
        observation: tuple[np.ndarray, float] = node._detector.update.call_args.args
        np.testing.assert_array_equal(observation[0], pixels)
        assert observation[1] == sec + 0.125
        if sec != 101:
            reading: BatteryState = node._publisher.publish.call_args.args[0]
            assert reading.header == frame.header
            assert reading.present and reading.percentage == (
                1.0 if sec == 100 else 0.0
            )
            for field in (
                "voltage",
                "current",
                "temperature",
                "charge",
                "capacity",
                "design_capacity",
            ):
                assert math.isnan(getattr(reading, field))

    # Damaged transport frames cannot establish a reading
    for payload in (b"", b"invalid"):
        frame.data = payload
        BatteryGaugeNode._observe(node, frame)
        node._detector.update.assert_called_with(None, 102.125)
    assert node._publisher.publish.call_count == 2


@pytest.mark.parametrize("arrival_ns", [19_000_000_000, 22_000_000_000])
def test_invalid_capture_clock_clears_confirmation_before_publication(
    arrival_ns: int,
) -> None:
    node: Mock = Mock()
    frame: CompressedImage = CompressedImage()
    frame.header.stamp.sec = 20
    frame.data = cv2.imencode(".png", np.zeros((12, 20, 3), np.uint8))[1].tobytes()
    node._fresh.side_effect = lambda stamp: BatteryGaugeNode._fresh(node, stamp)
    clock: Mock = node.get_clock().now
    clock.side_effect = [
        Mock(nanoseconds=arrival_ns),
        Mock(nanoseconds=20_100_000_000),
        Mock(nanoseconds=21_100_000_000),
    ]
    node._detector.update.side_effect = [None, 100, None]
    BatteryGaugeNode._observe(node, frame)
    pixels, timestamp = node._detector.update.call_args.args
    assert pixels is None and math.isnan(timestamp)
    BatteryGaugeNode._observe(node, frame)
    assert isinstance(node._detector.update.call_args_list[1].args[0], np.ndarray)
    node._detector.update.assert_called_with(None, 20.0)
    node._publisher.publish.assert_not_called()


@pytest.mark.parametrize("hostname", ["megapegasus", "station", "falcon"])
def test_gauge_runs_only_on_megapegasus_and_observes_falcons_battery(
    hostname: str,
) -> None:
    launch_path: Path = Path(__file__).parents[1] / "launch" / "perception_launch.py"
    with patch.object(SmarthomeConfig, "HOSTNAME", hostname):
        generate: Callable[[], object] = runpy.run_path(str(launch_path))[
            "generate_launch_description"
        ]
        with patch.dict(generate.__globals__, Node=Mock()) as launch_globals:
            node: Mock = launch_globals["Node"]
            generate()
    matches: list[Mapping[str, object]] = [
        call.kwargs
        for call in node.call_args_list
        if call.kwargs.get("executable") == "battery_gauge"
    ]
    if hostname == "megapegasus":
        (gauge,) = matches
        assert gauge["namespace"] == "/oasis/station"
        assert gauge["package"] == "oasis_perception_py"
        assert gauge["parameters"] == [
            {
                "flash_min_period_s": 0.86,
                "flash_max_period_s": 1.08,
                "flash_min_phase_s": 0.39,
            }
        ]
        assert gauge["remappings"] == [
            ("image/compressed", "sd/image_raw/compressed"),
            ("visual_battery_state", "/oasis/falcon/visual_battery_state"),
        ]
    else:
        assert not matches
