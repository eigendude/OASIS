################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Build a metadata-only snapshot of a host's live agent sessions."""

import json
import os
from pathlib import Path
from typing import Any

import psutil

from oasis_drivers.process.screen_sessions import session_role


CODEX_MAX_AGE_SECONDS: float = 5.0

DEFAULT_EMOJI: dict[str, str] = {
    "general": "🧑‍💻",
    "sleeper": "🛏️",
    "status": "✅",
    "health": "❤️",
}


def metadata_directory() -> Path:
    root: str = os.environ.get("XDG_STATE_HOME") or str(Path.home() / ".local/state")
    return Path(root) / "oasis/agents"


def _number(value: object) -> bool:
    return (
        isinstance(value, (float, int))
        and not isinstance(value, bool)
        and 0 <= value < float("inf")
    )


def _read_json(path: Path) -> dict[str, Any] | None:
    try:
        data: Any = json.loads(path.read_bytes())
    except (OSError, UnicodeError, ValueError):
        return None
    return data if isinstance(data, dict) else None


def _entry(path: Path, *, completed: bool = False) -> dict[str, Any] | None:
    data: dict[str, Any] | None = _read_json(path)
    if data is None:
        return None
    fields: tuple[str, ...] = ("id", "role", "emoji", "label")
    if not all(isinstance(data.get(key), str) and data[key] for key in fields):
        return None
    if not _number(data.get("started")):
        return None
    entry: dict[str, Any] = {key: data[key] for key in (*fields, "started")}
    if completed:
        if not _number(data.get("finished")) or type(data.get("code")) is not int:
            return None
        entry.update(finished=data["finished"], code=data["code"])
        _add_evidence(entry, data.get("evidence"))
    return entry


def _add_evidence(entry: dict[str, Any], evidence: object) -> None:
    if not isinstance(evidence, dict) or not isinstance(evidence.get("stream"), str):
        return
    if not _number(evidence.get("observed")):
        return
    metrics: dict[str, Any] = {
        "stream": evidence["stream"],
        "observed": evidence["observed"],
    }
    for key in ("frame_age_s", "max_gap_s"):
        metrics[key] = evidence[key] if _number(evidence.get(key)) else None
    for key in ("frames", "fps", "window_s"):
        if _number(evidence.get(key)):
            metrics[key] = evidence[key]
    entry["evidence"] = metrics


def activity_snapshot(
    sessions: list[tuple[int, str]],
    directory: Path,
    now: float,
    previous: dict[tuple[int, str], dict[str, Any]],
) -> dict[str, Any]:
    for expired in previous.keys() - set(sessions):
        del previous[expired]
    active: list[dict[str, Any]] = []
    for pid, task in sessions:
        entry: dict[str, Any] | None = None
        if Path(task).name == task:
            for key in (f"{pid}.oasis-agent-{task}", task):
                entry = _entry(directory / "active" / f"{key}.json")
                if entry is not None:
                    _add_evidence(
                        entry, _read_json(directory / "active" / f"{key}.evidence.json")
                    )
                    break
        # The marker can unlink its files between screen -ls and the read
        if entry is not None:
            previous[(pid, task)] = entry
        else:
            entry = previous.get((pid, task))
        if entry is None:
            role: str = session_role(task)
            try:
                started: float = psutil.Process(pid).create_time()
            except psutil.Error:
                started = 0.0
            entry = {
                "id": f"{pid}.{task}",
                "role": role,
                "emoji": DEFAULT_EMOJI[role],
                "label": task,
                "started": started,
            }
        active.append(entry)
    active.sort(key=lambda entry: (entry["started"], entry["id"]))
    snapshot: dict[str, Any] = {
        "stamp": now,
        "active": active,
        "last": _entry(directory / "last.json", completed=True),
    }
    codex: dict[str, Any] | None = _read_json(directory / "codex.json")
    if codex is not None and _number(codex.get("stamp")):
        age: float = now - codex["stamp"]
        fields: tuple[str, ...] = ("rss_kib", "thinking")
        if 0 <= age <= CODEX_MAX_AGE_SECONDS and all(
            type(codex.get(key)) is int and codex[key] >= 0 for key in fields
        ):
            snapshot["codex"] = {key: codex[key] for key in fields}
            unread: Any = codex.get("unread")
            if type(unread) is int and unread >= 0:
                snapshot["codex"]["unread"] = unread
    return snapshot
