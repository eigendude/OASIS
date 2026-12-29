# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Replay Station exposure clocks without a camera or motor."""

from collections import deque
from hashlib import sha256
from pathlib import Path

import pytest

from oasis_control.measurement.optical import Optical
from oasis_control.measurement.support import Row
from oasis_control.nodes.station_capture import BINNED_CALIBRATION
from oasis_control.nodes.station_capture import BINNED_PROJECTION
from oasis_control.nodes.station_capture import camera_model
from oasis_control.nodes.station_capture import paired_frame
from oasis_control.train import contact
from oasis_control.train.drive_profile import PROFILE
from oasis_control.train.jog import Interlock
from oasis_control.train.observations import retain
from oasis_control.train.operation import NS
from oasis_control.train.operation import Point
from oasis_control.train.operation import rest
from oasis_control.train.operation import window
from oasis_control.train.vision import Progress
from oasis_control.train.vision import advancing
from oasis_drivers.hardware.station_camera import BINNED_FRAME

from .test_station_contact import physical
from .test_station_contact import trial


POLICY: Row = PROFILE["policy"]


@pytest.mark.parametrize("hz", [15, 20, 30])
@pytest.mark.parametrize("direction", ["forward", "reverse"])
def test_direct_rest_and_withdrawal(hz: int, direction: str) -> None:
    op: Interlock = Interlock(trial(direction), POLICY, NS)
    op.bridge = True
    t: int = NS
    dt: int = round(NS / hz)
    for i in range(1, 2 * hz + 1):
        t += dt
        op.observe([physical(t, 176)], t)
        enough: bool = i >= 6 and (i - 1) * dt >= 333_333_334
        assert (op.rest() is not None) == enough
    assert len(op.points) == {15: 8, 20: 10, 30: 15}[hz]
    op.origin = op.rest()
    op.points.clear()
    op.issued = op.powered = t
    op.screen = {"required_mm": 60}
    assert op.view_limit_ns() == 200_000_000
    x: float = 176
    for i in range(1, 5):
        t += dt
        x = 176 + op.sign * i * 6
        op.observe([physical(t, x)], t)
    assert op.motion["velocity_m_s"] * op.sign > 0
    op.off = t
    for i in range(1, hz + 1):
        t += dt
        op.observe([physical(t, x)], t)
        if (i - 1) * dt < 333_333_334:
            assert op.rest() is None
    assert op.rest() == pytest.approx(x)
    with pytest.raises(ValueError, match="reordering"):
        op.observe([physical(t, x)], t)
    with pytest.raises(ValueError, match="gap"):
        op.observe([physical(t + 200_000_001, x)], t + 200_000_001)


def test_irregular_and_historical() -> None:
    samples: deque[Point] = window(POLICY)
    t: int = NS
    for dt in [32, 34, 35, 66, 33, 30, 34, 32, 34, 34, 35]:
        t += dt * 1_000_000
        samples.append((t, 40.0))
        retain(samples, POLICY)
    assert rest(list(samples), POLICY) == 40
    assert rest([*samples, (t, 40.0)], POLICY) is None
    assert rest([*samples, (t + 200_000_001, 40.0)], POLICY) is None
    old: Row = dict(POLICY, frames=8)
    del old["history_s"]
    historical: deque[Point] = window(old)
    historical.extend(samples)
    assert rest(list(historical), old) is None
    for i in range(1, 100):
        historical.append((t + i * 66_666_667, 40.0))
    assert rest(list(historical), old) == 40


def test_progress_and_recovery() -> None:
    optical: Optical = Optical()
    progress: Progress = Progress()
    for i in range(30):
        t: int = NS + i * 33_333_333
        assert progress.observe(t, t + 100_000_000)
        row: Row = optical.observe(t, 0.176, t + 100_000_000)
    assert row["n"] == 5
    assert not progress.observe(t, t + 1)
    assert not advancing(progress.caught_up, t + NS)
    assert optical.observe(t, 0.176, t + 1)["quality"] == "timing"
    assert optical.observe(t + NS, 0.176, t + NS)["n"] == 1
    assert progress.observe(t + NS, t + NS)
    assert advancing(progress.caught_up, t + NS)
    assert optical.observe(t + 2 * NS, 0.176, t + 2 * NS)["n"] == 1


def test_optical_identity() -> None:
    assert not paired_frame(BINNED_FRAME, {})
    assert not paired_frame("legacy", {"frame_id": BINNED_FRAME})
    assert paired_frame(BINNED_FRAME, {"frame_id": BINNED_FRAME})
    assert paired_frame("legacy", {})


def test_search_edge_speed() -> None:
    pytest.importorskip("cv2")
    from oasis_control.train.camera import edge_speed

    assert edge_speed(200, 190, 1 / 30) == pytest.approx(edge_speed(200, 180, 1 / 15))
    assert edge_speed(190, 200, 1 / 30) == pytest.approx(-300)
    for dt in (0, -1, 0.201):
        assert edge_speed(200, 190, dt) == 0


def test_transfer_requires_exact_registration() -> None:
    prior: Row = {"frame": "camera"}
    for key in (None, "other"):
        assert camera_model("camera", prior, key, BINNED_PROJECTION) is prior
    assert camera_model("camera", prior, contact.DIGEST, ()) is prior
    assert camera_model(BINNED_FRAME, prior, contact.DIGEST, BINNED_PROJECTION) is prior
    current: Row = camera_model("camera", prior, contact.DIGEST, BINNED_PROJECTION)
    assert current is not prior and current["p"] == BINNED_PROJECTION
    assert current["camera_calibration"] == BINNED_CALIBRATION
    assets: Path = Path(__file__).resolve().parents[2] / "oasis_tooling/scripts/station"
    if assets.is_dir():
        asset: Path = next(assets.glob("imx219*1640x1232*.yaml"))
        assert sha256(asset.read_bytes()).hexdigest() == BINNED_CALIBRATION
