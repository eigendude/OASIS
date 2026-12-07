################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

import subprocess
import sys
import time
from unittest.mock import Mock

import pytest

from oasis_drivers.system.input_voltage import InputVoltageReader


COMMAND: list[str] = ["vcgencmd", "pmic_read_adc"]


@pytest.fixture
def run(monkeypatch: pytest.MonkeyPatch) -> Mock:
    runner: Mock = Mock()
    monkeypatch.setattr(sys, "platform", "linux")
    monkeypatch.setattr(subprocess, "run", runner)
    return runner


def reading(output: bytes) -> subprocess.CompletedProcess[bytes]:
    return subprocess.CompletedProcess(COMMAND, 0, output)


def test_samples_fresh_channel_voltage(run: Mock) -> None:
    run.side_effect = [
        reading(b"     EXT5V_V volt(24)=4.71546000V\n"),
        reading(b"HDMI_V volt(22)=4.9V\n     EXT5V_V volt(24)=4.50000000V\n"),
    ]
    reader: InputVoltageReader = InputVoltageReader()

    assert reader.read() == pytest.approx(4.71546)
    assert reader.read() == 4.5
    assert run.call_args.args == (COMMAND,)
    assert not run.call_args.kwargs.get("shell", False)
    assert 0 < run.call_args.kwargs["timeout"] < 0.5


def test_macos_skips_command(run: Mock, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(sys, "platform", "darwin")
    reader: InputVoltageReader = InputVoltageReader()

    assert reader.read() is None
    run.assert_not_called()


@pytest.mark.parametrize(
    "failure",
    [
        FileNotFoundError(),
        PermissionError(),
        reading(b'error=1 error_msg="Command not registered"'),
        reading(b"HDMI_V volt(22)=4.7V"),
    ],
)
def test_unsupported_reader_only_probes_once(
    run: Mock, failure: Exception | subprocess.CompletedProcess[bytes]
) -> None:
    run.side_effect = [failure]
    reader: InputVoltageReader = InputVoltageReader()

    assert reader.read() is None
    assert reader.read() is None
    run.assert_called_once()


@pytest.mark.parametrize(
    "failure",
    [
        subprocess.TimeoutExpired(COMMAND, 0.2),
        subprocess.CalledProcessError(1, COMMAND),
        OSError("Resource temporarily unavailable"),
        reading(b"EXT5V_V volt(24)=brokenV"),
        reading(b"\xff"),
    ],
)
def test_inconclusive_probe_backs_off_then_recovers(
    run: Mock,
    monkeypatch: pytest.MonkeyPatch,
    failure: Exception | subprocess.CompletedProcess[bytes],
) -> None:
    clock: Mock = Mock(return_value=100.0)
    monkeypatch.setattr(time, "monotonic", clock)
    run.side_effect = [failure, reading(b"EXT5V_V volt(24)=4.7V")]
    reader: InputVoltageReader = InputVoltageReader()

    assert reader.read() is None
    clock.return_value += 0.5
    assert reader.read() is None
    run.assert_called_once()
    clock.return_value += 60.0
    assert reader.read() == 4.7


@pytest.mark.parametrize(
    "failure",
    [
        subprocess.TimeoutExpired(COMMAND, 0.2),
        subprocess.CalledProcessError(1, COMMAND),
        reading(b"EXT5V_V volt(24)=brokenV"),
        reading(b"EXT5V_V volt(24)=4.7A"),
        reading(b"EXT5V_V volt(24)=4.7V trailing garbage"),
        reading(b"\xff"),
    ],
)
def test_failed_sample_on_supported_hardware_recovers(
    run: Mock, failure: Exception | subprocess.CompletedProcess[bytes]
) -> None:
    run.side_effect = [
        reading(b"EXT5V_V volt(24)=4.7V"),
        failure,
        reading(b"EXT5V_V volt(24)=4.6V"),
    ]
    reader: InputVoltageReader = InputVoltageReader()

    assert reader.read() == 4.7
    assert reader.read() is None
    assert reader.read() == 4.6


def test_rail_power_requires_a_complete_fresh_sample(run: Mock) -> None:
    rails: list[bytes] = (
        b"3V7_WL_SW 3V3_SYS 1V8_SYS DDR_VDD2 DDR_VDDQ 1V1_SYS 0V8_SW "
        b"VDD_CORE 3V3_DAC 3V3_ADC 0V8_AON HDMI"
    ).split()
    voltage: bytes = b"EXT5V_V volt(24)=4.7V\n"
    output: bytes = voltage + b"".join(
        rail + b"_V volt(1)=2.5V\n" + rail + b"_A current(2)=0.1A\n" for rail in rails
    )
    run.side_effect = [
        reading(output),
        reading(output.replace(b"HDMI_A current(2)=0.1A\n", b"")),
        reading(output.replace(b"0.1A", b"0.1V")),
        reading(output + b"HDMI_A current(2)=0.1A\n"),
        reading(output.replace(b"0.1A", b"0A")),
        subprocess.TimeoutExpired(COMMAND, 0.2),
    ]
    reader: InputVoltageReader = InputVoltageReader()
    assert reader.read() == 4.7
    assert reader.rail_power_watts == pytest.approx(3.0)
    for _ in range(3):
        assert reader.read() == 4.7
        assert reader.rail_power_watts is None
    assert reader.read() == 4.7
    assert reader.rail_power_watts == 0.0
    assert reader.read() is None
    assert reader.rail_power_watts is None
