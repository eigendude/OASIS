# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""One attended process and at most one unresolved recorded trial."""

from __future__ import annotations

import argparse
import fcntl
import hashlib
import json
import os
import secrets
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from typing import Any


Row = dict[str, Any]
ROOT: Path = Path.home() / ".local/state/oasis/train-console"


def read(path: Path) -> Row:
    return json.loads(path.read_bytes())


def save(path: Path, state: Row) -> None:
    with tempfile.NamedTemporaryFile("w", dir=path.parent, delete=False) as f:
        json.dump(state, f, allow_nan=False)
        f.flush()
        os.fsync(f.fileno())
    os.replace(f.name, path)
    fd: int = os.open(path.parent, os.O_RDONLY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def sha(path: Path) -> str:
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def closure(base: Path, key: str, digest: str, profile: str) -> Row:
    """Verify the complete local seal and match the one dispatched ticket."""
    if base.name != key or base.resolve() != base:
        raise ValueError("Wrong acquisition identity")
    seal: Path = base / "SHA256SUMS"
    seen: set[str] = set()
    for line in seal.read_text().splitlines():
        expected, name = line.split("  ", 1)
        p: Path = base / name
        if not (
            p.resolve() == p
            and p.is_relative_to(base)
            and name not in seen
            and sha(p) == expected
        ):
            raise ValueError("Invalid acquisition seal")
        seen.add(name)
    if not {
        "manifest.json",
        "ticket.json",
        "terminal.json",
        "integrity.json",
        "rest.json",
        "edges.csv",
        "profile.json",
        "recorder.jsonl",
        "owner.jsonl.gz",
        "optical.jsonl.gz",
        "v3.txt.gz",
    }.issubset(seen):
        raise ValueError("Incomplete acquisition")
    m: Row = read(base / "manifest.json")
    t: Row = read(base / "ticket.json")
    end: Row = read(base / "terminal.json")
    if not (
        t["resident"] == end["resident"] == m["id"] == key
        and t["session"] == end["session"] == m["session"]
        and t["digest"] == end["digest"] == m["digest"] == digest
        and t["operation"] == end["operation"]
        and end["reason"] == "completed"
        and end["protected"] is False
        and sha(base / "profile.json") == m["profile_sha256"] == profile
        and t["outcome"] == m["outcome"] == "completed"
        and t["stage"] == "closed"
        and t["booking"] == "archived"
        and t["stopped"] == "programmed coast"
        and t["withdrawn"] is True
        and t["aux"]["result"] in ("already_on", "restored_off")
        and not any(t["owner"][k] for k in ("estop", "protected", "diagnostic_loss"))
        and end["phase"] == "idle"
        and end["pwm"] == end["zero_scan"]["pwm"] == 0
        and end["zero_scan"]["firmware_reported"] is True
        and end["zero_scan"]["ns"] == end["zero_ns"]
        and abs(end["zero_scan"]["v"]) <= 0.05
        and len(end["zero_scan"]["tap_v"]) == 2
        and all(0 <= v <= 0.05 for v in end["zero_scan"]["tap_v"])
        and 0 < end["stop_ns"] < end["zero_ns"] == t["owner"]["zero_ns"]
        and m["eligible"] is True
        and m["rest_verified"] is True
        and read(base / "rest.json")["resolved"] is True
    ):
        raise ValueError("Interrupted or unverified trial")
    return {"id": key, "path": str(base), "sha256": sha(seal), "session": m["session"]}


def run(config: Path, preview: bool) -> None:
    adapter: Path = Path(os.environ["OASIS_TRAIN_CAMPAIGN_ADAPTER"])
    if not adapter.is_absolute() or not adapter.is_file():
        raise ValueError("Install a local acquisition adapter")
    spec: Row = read(config)
    limit: int = spec["max_trials"]
    seconds: int = spec["session_s"]
    if (
        type(limit) is not int
        or not 1 <= limit <= 12
        or type(seconds) is not int
        or not 1 <= seconds <= 3420
    ):
        raise ValueError("Invalid trial or elapsed-time limit")
    state: Row = {
        "id": secrets.token_hex(16),
        "config": str(config),
        "sha256": sha(config),
        "adapter": sha(adapter),
        "attempts": 0,
        "completed": [],
        "phase": "planning",
        "pid": os.getpid(),
        "expires": time.monotonic() + seconds,
    }
    journal: Path = ROOT / "campaign.json"
    stop: Path = ROOT / "campaign.stop"
    outstanding: Path = ROOT / "outstanding.json"
    stamp: int = stop.stat().st_mtime_ns if stop.exists() else 0
    state["stop_ns"] = stamp

    def check() -> None:
        if (
            time.monotonic() >= state["expires"]
            or (stop.stat().st_mtime_ns if stop.exists() else 0) != stamp
            or sha(config) != state["sha256"]
            or sha(adapter) != state["adapter"]
            or os.path.lexists(outstanding)
        ):
            raise RuntimeError("Campaign stopped, expired, changed or unresolved")

    def exchange(action: str) -> Row:
        with tempfile.TemporaryDirectory() as folder:
            result: Path = Path(folder) / "reply.json"
            subprocess.run(
                [str(adapter), action, str(config), str(result)],
                input=json.dumps(state).encode(),
                check=True,
            )
            return read(result)

    if preview:
        print(json.dumps(exchange("preview"), allow_nan=False))
        return
    with (ROOT / "campaign.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        check()
        try:
            for i in range(limit):
                check()
                state.update(phase="planning")
                save(journal, state)
                plan: Row = exchange("plan")
                check()
                if not plan.get("eligible"):
                    state.update(phase="ineligible", reason=plan["reason"])
                    print(plan["reason"], flush=True)
                    return
                profile: Path = Path(plan["profile"])
                spec_program: Row = read(profile)
                if not (
                    spec_program.get("entry")
                    and spec_program["end"] == "coast"
                    and sha(profile) == plan["profile_sha256"]
                    and plan["max_s"] + time.monotonic() < state["expires"]
                ):
                    raise ValueError("Unbounded, changed or expired program")
                state.update(
                    phase="recording",
                    attempts=i + 1,
                    plan=plan,
                    nonce=secrets.token_hex(16),
                )
                save(journal, state)
                print(
                    f"Trial {i + 1}/{limit} · {plan['family']} · {plan['reason']}",
                    flush=True,
                )
                os.environ["OASIS_TRAIN_CAMPAIGN_NONCE"] = state["nonce"]
                result: Row = exchange("record")
                token: Row = read(ROOT / ("submitted-" + state["nonce"]))
                if (
                    token["id"] != state["id"]
                    or read(outstanding)["key"] != token["key"]
                ):
                    raise ValueError("Unmatched campaign ticket")
                receipt: Row = closure(
                    Path(result["path"]),
                    token["key"],
                    plan["digest"],
                    plan["profile_sha256"],
                )
                state.update(phase="sealed")
                state["completed"].append(receipt)
                save(journal, state)
                subprocess.run(
                    [str(Path(__file__).with_name("train")), "attach"], check=True
                )
                check()
                state["analysis"] = exchange("learn")
                if state["analysis"].get("verified") is not True:
                    raise RuntimeError("Incomplete evidence review")
                save(journal, state)
            state.update(phase="complete")
        except BaseException as error:
            state.update(phase="interrupted", reason=str(error))
            raise
        finally:
            state.update(closed_ns=time.time_ns())
            save(journal, state)
            save(ROOT / ("campaign-" + state["id"] + ".json"), state)


def main() -> None:
    if sys.argv[1:] == ["campaign-status"]:
        print(
            (ROOT / "campaign.json").read_text()
            if (ROOT / "campaign.json").exists()
            else '{"phase":"idle"}'
        )
        return
    parser: argparse.ArgumentParser = argparse.ArgumentParser(allow_abbrev=False)
    parser.add_argument("command", choices=("campaign", "preview-campaign"))
    parser.add_argument("config", type=Path)
    parser.add_argument("--attended", action="store_true")
    args: argparse.Namespace = parser.parse_args()
    if args.attended != (args.command == "campaign"):
        parser.error("Use --attended only for physical campaigns")
    ROOT.mkdir(mode=0o700, parents=True, exist_ok=True)
    run(args.config.resolve(strict=True), not args.attended)


if __name__ == "__main__":
    main()
