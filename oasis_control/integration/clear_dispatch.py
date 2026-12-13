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
from oasis_control.train import topics
from oasis_control.train.clear import REQUIRED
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
