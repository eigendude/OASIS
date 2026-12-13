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

from unittest.mock import Mock
from unittest.mock import patch

from oasis_control.nodes.clear_experiment import REPOSITION_INPUTS
from oasis_control.nodes.clear_experiment import Participant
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
