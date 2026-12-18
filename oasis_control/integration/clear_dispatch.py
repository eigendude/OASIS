################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Exercise polling order on the ROS adapter without publishing anything."""

import gc
from unittest.mock import Mock
from unittest.mock import patch

import pytest

from oasis_control.nodes.clear_experiment import REPOSITION_INPUTS
from oasis_control.nodes.clear_experiment import Participant
from oasis_control.nodes.clear_experiment import _drive_loop
from oasis_control.nodes.traction_endpoint import TractionEndpoint
from oasis_control.train import topics
from oasis_control.train.clear import REQUIRED
from oasis_control.train.clear import WAIT_NS
from oasis_control.train.initialization import CAMPAIGN_STANDBY_NS
from oasis_control.train.reposition import MOTION


def test_capture_yields_under_load() -> None:
    # Only replace the DDS handles. Use a deterministic clock so a busy
    # interpreter cannot turn the scheduling test into a timing benchmark.
    participant = Participant.__new__(Participant)
    participant.required = REQUIRED
    participant.pending = None
    participant.stopped = 0
    participant.role = Mock(reason="")
    participant._wait = Mock()
    start = len(REQUIRED)
    calls: list[int] = []
    now = 0

    def stream(index: int) -> Mock:
        def receive() -> None:
            nonlocal now
            calls.append(index)
            now += 3_000_000

        sub = Mock(callback=receive)
        sub.handle.take_message.return_value = ()
        return sub

    participant._inputs = tuple(stream(i) for i in range(start + 4))
    participant._capture_index = start
    participant._wait.is_ready.side_effect = lambda kind, i: i != start + 1
    safety = list(range(start))
    with patch("time.monotonic_ns", lambda: now):
        for extra in (start, start + 2, start + 3, start):
            participant.dispatch(Mock())
            assert calls == [*safety, extra]
            calls.clear()
        participant.role.reason = "cancel"
        participant.dispatch(Mock())
        assert calls == [0]
        calls.clear()
        participant.stopped = 1
        participant.dispatch(Mock())
        assert calls == [*safety, start + 2, start + 3, start]


def test_queued_board_edge_precedes_zero_status() -> None:
    assert REPOSITION_INPUTS[:3] == (MOTION, topics.CHECKERBOARD, topics.STATUS)
    assert len(REPOSITION_INPUTS) == 1 + len(REQUIRED)
    assert set(REPOSITION_INPUTS) == {MOTION, *REQUIRED}


@pytest.mark.parametrize("enabled", [True, False])
@pytest.mark.parametrize("mode", ["clear", "reposition"])
def test_defer_collection_only_during_reposition(enabled: bool, mode: str) -> None:
    initial: bool = gc.isenabled()
    participant: Mock = Mock(stopped=0, role=None, experiment=mode)
    observations: list[bool] = []

    def dispatch(executor: Mock) -> None:
        observations.append(gc.isenabled())
        if participant.role:
            raise RuntimeError("reader failed")
        participant.role = Mock()

    participant.dispatch.side_effect = dispatch
    participant.stop.side_effect = lambda reason: observations.append(gc.isenabled())
    try:
        (gc.enable if enabled else gc.disable)()
        with pytest.raises(RuntimeError, match="reader failed"):
            _drive_loop(participant, Mock(), lambda: "")
        active: bool = enabled and mode == "clear"
        assert observations == [enabled, active, active]
        participant.stop.assert_called_once_with("runtime_error")
        assert gc.isenabled() == enabled
    finally:
        (gc.enable if initial else gc.disable)()


@pytest.mark.parametrize("entry", ["", "clear", "covered"])
def test_standby_is_bounded_before_approval(entry: str) -> None:
    participant = Participant.__new__(Participant)
    participant.entry = entry
    participant.reason = ""
    participant.began = 10
    limit: int = CAMPAIGN_STANDBY_NS if entry else WAIT_NS
    assert CAMPAIGN_STANDBY_NS > WAIT_NS
    participant.next_check = participant.began + limit + 1
    participant._standby(participant.began + limit - 1)
    assert not participant.reason
    participant._standby(participant.began + limit)
    assert participant.reason == "standby_timeout"


def test_abandoned_campaign_drops_unused_permission() -> None:
    endpoint = TractionEndpoint.__new__(TractionEndpoint)
    control = Mock(session="", permitted=True)
    endpoint.control = control
    endpoint._standby_until = 100
    endpoint.entry = ""
    assert not endpoint._expire_standby(100)
    endpoint.entry = "clear"
    assert not endpoint._expire_standby(99)
    control.session = "running"
    assert not endpoint._expire_standby(100)
    control.revoke.assert_not_called()
    control.session = ""
    assert endpoint._expire_standby(100)
    control.revoke.assert_called_once_with("standby_timeout")
    assert not control.limits.enabled
    assert not control.limits.driver and not control.limits.supervisor
    assert not endpoint._expire_standby(101)


def test_motion_arriving_during_sweep() -> None:
    p = Participant.__new__(Participant)
    p.required = REPOSITION_INPUTS
    p.stopped = 0
    p.role = Mock(reason="")
    p.role.plan.view.until = 250_000_000
    sub = Mock()
    p._inputs = (sub,)
    sub.handle.take_message.side_effect = [
        (b"frame", {"received_timestamp": 230_000_000}),
        None,
    ]
    with patch("time.monotonic_ns", return_value=200_000_000):
        p._check_arrival()
    sub.handle.take_message.assert_not_called()
    with patch("time.monotonic_ns", return_value=249_000_000):
        p._check_arrival()
        p._check_arrival()
        p.role.reason = "operator_estop"
        p._check_arrival()
    assert sub.handle.take_message.call_count == 2
    sub.callback.assert_called_once_with(b"frame", {"received_timestamp": 230_000_000})
    assert p.role.plan.view.until == 250_000_000


@pytest.mark.parametrize(
    "topic,elapsed,expected",
    [
        (topics.INPUT, 4_000_000, [1, 2]),
        (topics.INPUT, 10_000_000, [1]),
        (topics.INPUT, 100_000, list(range(1, 9))),
        (topics.STATUS, 4_000_000, [1]),
    ],
)
def test_fifo_after_preemption(topic: str, elapsed: int, expected: list[int]) -> None:
    from unittest.mock import MagicMock

    p = Participant.__new__(Participant)
    p.role = Mock(reason="")
    p.stopped = 0
    sub = MagicMock()
    sub.handle.take_message.side_effect = [(bytes([n]), {}) for n in range(2, 12)]
    p.streams = {topic: sub}
    samples: list[int] = []
    with (
        patch.object(p, "_listener", return_value=lambda n, _: samples.append(n[0])),
        patch("time.monotonic_ns", lambda: len(samples) * elapsed),
    ):
        p._batch(topic, bytes)(bytes([1]), {})
    assert samples == expected


def test_queued_stop_precedes_neutral() -> None:
    from unittest.mock import MagicMock

    p = Participant.__new__(Participant)
    p.role = Mock(reason="")
    p.stopped = 0
    sub = MagicMock()
    sub.handle.take_message.side_effect = [(b"B", {}), (b"neutral", {}), None]
    p.streams = {topics.INPUT: sub}
    samples: list[bytes] = []

    def receive(raw: bytes, info: object) -> None:
        samples.append(raw)
        if raw == b"B":
            assert p.role is not None
            p.role.reason = "operator_estop"

    with (
        patch.object(p, "_listener", return_value=receive),
        patch("time.monotonic_ns", return_value=0),
    ):
        p._batch(topics.INPUT, bytes)(b"neutral", {})
    assert samples == [b"neutral", b"B"]
