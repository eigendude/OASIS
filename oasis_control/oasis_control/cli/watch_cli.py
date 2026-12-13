################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Local shadow observer management, annotation queue and offline entry point."""

from __future__ import annotations

import argparse
import fcntl
import json
import math
import os
import signal
import time
import uuid
from pathlib import Path
from types import FrameType
from typing import Any

from oasis_control.train import session
from oasis_control.train.incidents import Thresholds
from oasis_control.train.watch import SECOND
from oasis_control.train.watch import Watch
from oasis_control.train.watch import replay


def configure(commands: Any) -> None:
    watch: argparse.ArgumentParser = commands.add_parser(
        "watch", help="passively log train incidents or replay a session offline"
    )
    mark: argparse.ArgumentParser = commands.add_parser(
        "mark", help="annotate the live local watch and save context"
    )
    for parser in (watch, mark):
        parser.add_argument(
            "--data-dir", type=Path, default=os.getenv("TRAIN_DATA_DIR", "~/train-data")
        )
    mark.add_argument("note", nargs="+")
    mode: argparse._MutuallyExclusiveGroup = watch.add_mutually_exclusive_group()
    mode.add_argument(
        "--replay",
        type=Path,
        metavar="SESSION",
        help="read a closed session without ROS",
    )
    mode.add_argument("--status", action="store_true")
    mode.add_argument("--stop", action="store_true")
    mode.add_argument("--duration", type=float, help="live duration in seconds")
    watch.add_argument("--config", type=Path, help="JSON threshold overrides")
    watch.add_argument("--pre-seconds", type=int, default=45)
    watch.add_argument("--post-seconds", type=int, default=15)


def _mark(directory: Path, note: str) -> None:
    stamp: int = time.time_ns()
    if not note.strip():
        raise ValueError("Enter a nonempty operator observation")
    with (directory / ".queue").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        if (directory / ".closed").exists():
            raise RuntimeError("Watch is stopping")
        path: Path = directory / f"mark-{stamp}-{uuid.uuid4().hex}.json"
        temp: Path = path.with_suffix(".tmp")
        temp.write_text(json.dumps({"stamp": stamp, "note": note}))
        temp.replace(path)


def _drain(watch: Watch, closing: bool = False) -> None:
    # Close the queue before the final read so no mark can be stranded
    if closing:
        with (watch.directory / ".queue").open("a") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            (watch.directory / ".closed").touch()
    for path in sorted(watch.directory.glob("mark-*.json")):
        item: dict[str, Any] = json.loads(path.read_text())
        watch.advance(time.time_ns())
        watch.mark(item["stamp"], item["note"])
        path.unlink()


def _live(root: Path, args: argparse.Namespace, limits: Thresholds) -> None:
    from oasis_control.nodes.train_watch_node import observe

    stop: bool = False

    def request_stop(signum: int, frame: FrameType | None) -> None:
        nonlocal stop
        stop = True

    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, request_stop)
    with session.recording(root, watch=True) as directory:
        watch: Watch = Watch(
            directory, time.time_ns(), limits, args.pre_seconds, args.post_seconds
        )
        start: float = time.monotonic()
        next_check: int = 0
        next_report: int = 0

        def stopped() -> bool:
            nonlocal next_check, next_report
            now: int = time.time_ns()
            if stop or (
                args.duration is not None and time.monotonic() - start >= args.duration
            ):
                return True
            if now >= next_check:
                # Poll the local operator queue ten times per second
                next_check = now + SECOND // 10
                _drain(watch)
                if (directory / session.STOP).exists():
                    return True
            if now >= next_report:
                watch.snapshot()
                next_report = now + SECOND
            return False

        status: str = "interrupted"
        try:
            print(
                f"Watching passively in {directory}. Press Ctrl-C to finish.",
                flush=True,
            )
            observe(watch, stopped)
            status = "complete"
        finally:
            try:
                watch.advance(time.time_ns())
                _drain(watch, closing=True)
            finally:
                watch.finish(status)


def run(root: Path, args: argparse.Namespace) -> None:
    if args.action == "mark" or args.status or args.stop:
        directory: Path | None = session.active(root, watch=True)
        if directory is None:
            if args.action == "mark":
                raise RuntimeError("No active train watch")
            print("No active train watch")
        elif args.action == "mark":
            _mark(directory, " ".join(args.note))
            print(f"Queued operator note in {directory}")
        elif args.stop:
            (directory / session.STOP).touch()
            print(f"Requested watch stop for {directory}")
        else:
            print(directory)
            report: Path = directory / "report.json"
            if report.exists():
                print(report.read_text())
        return
    if args.duration is not None and (
        not math.isfinite(args.duration) or args.duration <= 0
    ):
        raise ValueError("Duration must be positive and finite")
    if min(args.pre_seconds, args.post_seconds) < 0:
        raise ValueError("Clip durations must be nonnegative")
    try:
        overrides: dict[str, Any] = (
            json.loads(args.config.expanduser().read_text()) if args.config else {}
        )
        limits: Thresholds = Thresholds(**overrides)
    except (TypeError, OverflowError) as error:
        raise ValueError(f"Invalid threshold configuration ({error})") from error
    if args.replay is not None:
        path: Path = args.replay.expanduser().resolve()
        session.prepare(root)
        output: Path = (
            session.destination(root, True)
            / f"{path.name}-replay-{uuid.uuid4().hex[:8]}"
        )
        output.mkdir(parents=True)
        replay(path, output, limits, args.pre_seconds, args.post_seconds)
        print(output)
    else:
        _live(root, args, limits)
