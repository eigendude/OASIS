# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Camera-triggered inspection can neither dispatch nor reuse an admission."""

from __future__ import annotations

import json
import socket
import threading
import time
from pathlib import Path
from typing import Any
from unittest.mock import Mock

import pytest

from oasis_control.measurement.support import Row
from oasis_control.nodes.station_experiment import Experiment
from oasis_control.nodes.station_frame import SHADOW
from oasis_control.nodes.station_frame import FramePreview
from oasis_control.nodes.station_frame import Wake
from oasis_control.nodes.station_frame import mode
from oasis_control.train import cruise

from .test_cruise import installation as installed
from .test_station_contact import physical


installation = installed


def test_wake_is_passive() -> None:
    event = threading.Event()
    rx, tx = socket.socketpair(type=socket.SOCK_DGRAM)
    with rx, tx:
        signal = Wake(rx, event.set)
        try:
            signal.request.set()
            tx.send(b"frame")
            assert event.wait(1)
            assert rx.recv(20) == b"frame"
        finally:
            signal.close()
        assert not signal.thread.is_alive()


def query(key: str, digest: str) -> Row:
    return {
        "action": "preview",
        "resident_preview": True,
        "next_frame": True,
        "sent": time.monotonic(),
        "drive": key,
        "digest": digest,
    }


def test_only_passive() -> None:
    for key in (SHADOW, "drive-118-0-0", "drive-station-forward-run"):
        q = query(key, "a" * 64)
        assert mode(q) == "combined"
        for extra in (
            {"action": "run"},
            {"next_frame": False},
            {"resident": "abc"},
            {"shadow": "poll"},
        ):
            assert not mode({**q, **extra})
    assert mode({"action": "status", "shadow": "event", "sent": 0.0}) == "event"


def fixture(root: Path, shadow: bool) -> tuple[FramePreview, Any, Row]:
    (root / "cruise.json").unlink()
    service: Any = Mock()
    service.root = root
    pad = service.station
    pad.supervisor = "" if shadow else "pad"
    pad.interlock_generation = 7
    pad.manual_owner = ""
    pad.leased = False
    pad.estop = shadow
    pad._connections.return_value = ("scan",)
    pad.stop_path.return_value.status.return_value = {"session": 0}
    service.manager.motor_duty_cycle = 0
    service.manager.join.latest.programmed = 0
    service.manager.join.latest.volts = 0
    service.last_period = 0.05
    service.view = physical(time.time_ns() - 180000000, 143.4)
    service.experiment = Experiment(root, pad, service.manager)
    service.experiment.verify_zero = Mock()
    service.fusion.direct.until = 0
    service.fusion.direct.snapshot.return_value = {}
    service.status.side_effect = lambda audit: {
        "view": service.view,
        "phase": "idle",
        "duty": 0,
        "programmed": 0,
        "volts": 0,
        "estop": pad.estop,
        "supervisor": pad.supervisor,
        "manual_owner": "",
        "autonomous": False,
        "electrical_ready": True,
        "firmware_direction": "forward",
        "endpoint": True,
        "fault": "",
    }
    f: FramePreview = object.__new__(FramePreview)
    f.service = service
    f.notify = Mock()
    f.pending = None
    q: Row = query(SHADOW, cruise.digest(cruise.itinerary(root, SHADOW)))
    if shadow:
        (root / "estop").touch()
        q = {"action": "status", "shadow": "combined", "sent": time.monotonic()}
    return f, service, q


@pytest.mark.parametrize(
    "failure",
    [
        "stop",
        "manual",
        "generation",
        "interlock",
        "replay",
        "timeout",
        "invalid",
        "limits",
        "stale",
        "cancel",
        "ok",
        "shadow",
    ],
)
def test_one_frame(installation: Path, failure: str) -> None:
    f, s, q = fixture(installation, failure == "shadow")
    f.offer(q, "reader", time.thread_time_ns(), time.time_ns())
    assert f.pending is not None
    f.advance(time.thread_time_ns(), time.time_ns(), "task", {"rows": []})
    assert not s.commands.sendto.called
    view = physical(time.time_ns() - 120000000, 143.5)
    if failure == "stop":
        s.station.estop = True
    if failure == "manual":
        s.station.manual_owner = "pad"
    if failure == "generation":
        s.experiment.generation += 1
    if failure == "interlock":
        s.station.interlock_generation += 1
    if failure == "replay":
        view = s.view
    if failure == "timeout":
        q["sent"] -= 0.26
    if failure == "invalid":
        view["pipeline_valid"] = False
    if failure == "limits":
        (installation / "equipment.json").write_text("{}")
    if failure == "cancel":
        f.cancel("operator")
    if failure == "stale":
        f.pending.source = time.time_ns() - 300000000
        view = physical(time.time_ns() - 210000000, 143.5)
    s.view = view
    s.camera_timing = {"done": time.time_ns()}
    for _ in range(2):
        f.advance(time.thread_time_ns(), time.time_ns(), "task", {"rows": [view]})
    assert f.pending is None
    s.commands.sendto.assert_called_once()
    answer = json.loads(s.commands.sendto.call_args.args[0])
    if failure == "ok":
        assert not answer["plan"]["issues"] and answer["stop_path"]
        assert (
            answer["source_evidence"]["decision_ns"]
            <= answer["preview_wire"]["payload_encoded_ns"]
        )
    elif failure == "shadow":
        assert answer["shadow"] and not answer["ready"] and answer["estop"]
        assert "plan" not in answer and "stop_path" not in answer
        s.station.stop_path.assert_not_called()
    elif failure == "stale":
        assert "Stale Station T0 observation" in answer["plan"]["issues"]
    else:
        assert answer["error"]
    assert not s.experiment.trace and not s.experiment.active
    assert not (installation / "operation.pending").exists()


def test_frame_executor() -> None:
    """Run the installed Station callback loop without a bridge or ROS traffic."""
    rclpy = pytest.importorskip("rclpy")
    events = pytest.importorskip("rclpy.experimental.events_executor")
    with rclpy.init():
        node = rclpy.create_node(
            "offline_frame_test", enable_rosout=False, start_parameter_services=False
        )
        camera, sender = socket.socketpair(type=socket.SOCK_DGRAM)
        service: Any = Mock()
        service.manager._node = node
        service.camera = camera
        seen: list[int] = []

        class Probe(FramePreview):
            def wake(self) -> None:
                seen.append(threading.get_ident())

        with camera, sender:
            observer = Probe(service)
            try:
                with events.EventsExecutor() as executor:
                    executor.add_node(node)
                    observer.notify.request.set()
                    sender.send(b"direct")
                    deadline = time.monotonic() + 1
                    while not seen and time.monotonic() < deadline:
                        executor.spin_once(timeout_sec=0.05)
                    assert seen == [threading.get_ident()]
                    assert camera.recv(20) == b"direct"
                    executor.remove_node(node)
            finally:
                observer.notify.close()
                node.destroy_node()


@pytest.mark.parametrize("overflow", [True, False])
def test_wake_with_queued_support(installation: Path, overflow: bool) -> None:
    from collections import deque

    f, s, q = fixture(installation, True)
    rail = {"kind": "uno", "ns": 125}
    meter = {"kind": "raw", "ns": 128}
    half = {"kind": "filtered", "ns": 128}
    s.experiment.observe_sources([half])
    s.manager.support = deque([meter, rail])
    check = (2, (1.0, 0.0, 0.0, True))
    s.manager.branch_checks = deque([check], maxlen=64)

    def collect(state: Row, batch: Row) -> None:
        if not s.manager.support:
            return
        s.view = physical(time.time_ns() - 100000000, 143.4)
        s.camera_timing = {"done": time.time_ns()}
        batch["rows"].extend([*s.manager.support, s.view])
        batch["overflow"] = overflow
        s.manager.support.clear()

    s.collect.side_effect = collect
    rx, tx = socket.socketpair(type=socket.SOCK_DGRAM)
    with rx, tx:
        s.commands.fileno.return_value = rx.fileno()
        f.offer(q, "reader", time.thread_time_ns(), time.time_ns())
        tx.send(b"pending")
        f.wake()
        assert f.pending and s.manager.support and rx.recv(10) == b"pending"
        f.wake()
        assert f.pending is None
    s.commands.sendto.assert_called_once()
    answer = json.loads(s.commands.sendto.call_args.args[0])
    assert s.experiment.latest == {"raw": meter, "filtered": half, "uno": rail}
    assert list(s.manager.branch_checks) == [check]
    if overflow:
        assert "overflow" in answer["error"]
    else:
        assert answer["shadow"] and not answer["ready"]
        assert s.experiment.checks == [check]
    assert not s.experiment.trace and not s.experiment.active
