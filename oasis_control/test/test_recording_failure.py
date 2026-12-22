# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Combined startup, interruption and closure faults in a private root."""

from __future__ import annotations

import json
from pathlib import Path
from unittest.mock import Mock

import pytest

from oasis_control.cli import station_electrical as api
from oasis_control.train.failures import Cleanup
from oasis_drivers.cli import record_microphone


@pytest.mark.parametrize(
    "failure",
    [
        TimeoutError("Authorization expired before entry"),
        KeyboardInterrupt(),
        RuntimeError("Owner failed"),
    ],
)
@pytest.mark.parametrize("reader", ["true", "false"])
@pytest.mark.parametrize("audio", [True, False])
def test_admission_failure(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    failure: BaseException,
    reader: str,
    audio: bool,
) -> None:
    monkeypatch.setenv("OASIS_CAPTURE_DIR", str(tmp_path))
    sender: Mock = Mock(side_effect=AssertionError("No physical endpoint"))
    monkeypatch.setattr(api, "send", sender)
    monkeypatch.setattr(
        record_microphone,
        "record",
        Mock(side_effect=OSError("audio") if audio else None),
    )
    msg: api.Row = {
        "action": "run",
        "plan": {"seconds": 1, "request": {}},
        "pre_roll_s": 0,
    }
    failure = type(failure)(*failure.args)
    with pytest.raises(type(failure)) as raised:
        api.capture(
            tmp_path, Path("/usr/bin") / reader, msg, attend=Mock(side_effect=failure)
        )
    assert raised.value is failure
    sender.assert_not_called()
    last: api.Row = json.loads(
        (tmp_path / str(msg["session"]) / "events.jsonl").read_text().splitlines()[-1]
    )
    assert last["closed"] and bool(last["audio_error"]) == audio
    assert last["reader_exit"] == int(reader == "false")
    assert last["failure"] == repr(failure)
    assert bool(getattr(failure, "__notes__", [])) == (audio or reader == "false")


def test_independent_cleanup() -> None:
    with pytest.raises(TimeoutError) as raised:
        cleanup: Cleanup = Cleanup()
        with cleanup.attempt("owner"):
            raise TimeoutError("owner")
        with cleanup.attempt("status"):
            raise OSError("status")
        cleanup.finish()
    assert "status" in raised.value.__notes__[0]
