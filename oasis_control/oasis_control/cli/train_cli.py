################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Record, watch or reprocess train telemetry and request a latched E-stop."""

from __future__ import annotations

import argparse
import json
import math
import os
import signal
import sys
import time
import uuid
from pathlib import Path
from types import FrameType
from typing import Any

from oasis_control.cli import watch_cli
from oasis_control.train import session
from oasis_control.train.analysis import derive
from oasis_control.train.passages import DEFAULT_DEBOUNCE
from oasis_control.train.passages import DEFAULT_GAP_NS


def _parser() -> argparse.ArgumentParser:
    parser: argparse.ArgumentParser = argparse.ArgumentParser(
        prog="train", description=__doc__
    )
    commands: Any = parser.add_subparsers(dest="action", required=True)
    for role in ("test", "supervise"):
        experiment: argparse.ArgumentParser = commands.add_parser(
            role, help="Stand by for a supervised experiment"
        )
        experiment.add_argument(
            "experiment",
            choices=(
                "clear",
                "reposition",
                "lap",
                "dock_left",
                "flyby",
                "flying",
                "wall_return",
                "covered_step",
            ),
        )
        experiment.add_argument(
            "--park-after",
            type=int,
            choices=range(1, 7),
            default=0,
            help="Flying only. Stop at Station after this many witnessed returns",
        )
        experiment.add_argument(
            "--auto-trials",
            type=int,
            choices=range(1, 6),
            help="Reposition only. Preapprove a batch instead of confirming with A",
        )
        experiment.add_argument(
            "--mode", choices=("disconnected", "live"), required=True
        )
        experiment.add_argument(
            "--campaign-start",
            choices=("covered", "clear"),
            default="",
            help="Reposition campaign entry or lap start (covered for a circuit, "
            "clear for a right-side approach). Use dock_left for a clear left start or wall_return for a registered Hallway start",
        )
        experiment.add_argument(
            "--timing",
            type=Path,
            help="Save camera dispatch and decision ages to a new CSV at shutdown",
        )
        experiment.add_argument("--approval", required=True, type=Path)
        if role == "supervise":
            experiment.add_argument("--motor", default="")
        if role == "test":
            experiment.add_argument(
                "--defer-analysis",
                action="store_true",
                help="Close a verified native CDR spool for offline bag conversion",
            )
            experiment.add_argument("--motor", required=True)
            experiment.add_argument("--wagon", required=True)
            experiment.add_argument("--data-dir", type=Path, default=None)
    commands.add_parser("estop", help="Engage the latched Station emergency stop")
    for action in ("start", "stop", "status"):
        command: argparse.ArgumentParser = commands.add_parser(
            action, help="Stop recording only" if action == "stop" else None
        )
        command.add_argument(
            "--data-dir", type=Path, default=os.getenv("TRAIN_DATA_DIR", "~/train-data")
        )
        if action == "start":
            command.add_argument(
                "--motor", action="append", help="motor ID, repeat in order"
            )
            command.add_argument(
                "--wagon", action="append", help="wagon description, repeat in order"
            )
            for field in (
                "direction",
                "purpose",
                "hardware",
                "calibration",
                "notes",
                "station-revision",
            ):
                command.add_argument("--" + field)
            command.add_argument(
                "--debounce",
                type=int,
                default=DEFAULT_DEBOUNCE,
                help="consecutive checkerboard frames",
            )
            command.add_argument(
                "--gap-ms", type=int, default=DEFAULT_GAP_NS // 1_000_000
            )
            command.add_argument(
                "--duration", type=float, help="stop after this many seconds"
            )
    watch_cli.configure(commands)
    replay: argparse.ArgumentParser = commands.add_parser(
        "derive", help="regenerate reports offline without replaying onto ROS"
    )
    replay.add_argument("session", type=Path)
    return parser


def _export(directory: Path, output: Path, settings: dict[str, Any]) -> None:
    from oasis_control.ros.train_bag import read_bag

    bag: Path = directory / "telemetry"
    if settings.get("state") == "captured":
        from oasis_control.nodes.clear_recording import materialize
        from oasis_control.train.reposition import MOTION

        bag = output / "telemetry"
        materialize(directory / "capture.sqlite3", bag, MOTION in settings["topics"])
    summary: dict[str, Any] = derive(
        read_bag(bag),
        output,
        settings["debounce_frames"],
        settings["maximum_gap_ns"],
        settings["ended_ns"],
    )
    if (
        settings.get("state") == "captured"
        and sum(summary["samples"].values()) != settings["deferred_samples"]
    ):
        raise RuntimeError("Deferred recording sample count mismatch")
    print(f"Saved {sum(summary['samples'].values())} samples in {output}")
    for topic in summary["missing_streams"]:
        print(f"No samples from {topic}", file=sys.stderr)
    for fault, count in summary["observed_faults"].items():
        print(f"{fault} increased by {count}", file=sys.stderr)
    if summary["supply_adc_saturated_samples"]:
        print(
            "Supply ADC saturated. Treat clipped readings as invalid.", file=sys.stderr
        )


def _start(root: Path, args: argparse.Namespace) -> None:
    from oasis_control.nodes.train_observer_node import observe
    from oasis_control.ros.train_topics import capture_topics

    if args.debounce < 1 or args.gap_ms < 1:
        raise ValueError("Debounce and gap must be positive")
    if args.duration is not None and (
        not math.isfinite(args.duration) or args.duration <= 0
    ):
        raise ValueError("Duration must be positive and finite")
    metadata: dict[str, Any] = {
        "motor_ids": args.motor,
        "wagons_in_order": args.wagon,
        "direction": args.direction,
        "purpose": args.purpose,
        "hardware": args.hardware,
        "calibration": args.calibration,
        "notes": args.notes,
        "station_revision": args.station_revision,
    }
    reason: str | None = None

    def stop(signum: int, frame: FrameType | None) -> None:
        nonlocal reason
        reason = signal.Signals(signum).name

    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, stop)

    with session.recording(root) as directory:
        settings: dict[str, Any] = session.manifest(
            directory, args.debounce, args.gap_ms * 1_000_000, metadata
        )
        settings["topics"] = capture_topics()
        session.save(directory, settings)
        print(directory, flush=True)
        start: float = time.monotonic()

        def stopped() -> bool:
            nonlocal reason
            if (directory / session.STOP).exists():
                reason = "stop"
            elif (
                args.duration is not None and time.monotonic() - start >= args.duration
            ):
                reason = "duration"
            return reason is not None

        try:
            observe(directory / "telemetry", stopped)
        finally:
            settings.update(
                ended_ns=time.time_ns(),
                state="closed" if reason else "interrupted",
                stop_reason=reason,
            )
            session.save(directory, settings)
        _export(directory, directory, settings)


def _run(args: argparse.Namespace) -> None:
    if args.action in ("test", "supervise"):
        if args.auto_trials and args.experiment != "reposition":
            raise ValueError("Only reposition supports preapproved batches")
        if args.action == "test" and args.data_dir is None:
            args.data_dir = Path("~/train-data/experiments") / args.experiment
        from oasis_control.nodes.clear_experiment import run

        run(args)
        return
    if args.action == "estop":
        from oasis_control.ros.train_estop import engage

        print(engage())
        return
    if args.action == "derive":
        directory: Path = args.session.expanduser().resolve()
        settings: dict[str, Any] = json.loads(
            (directory / session.MANIFEST).read_text()
        )
        root: Path = directory.parent.parent
        if directory == session.active(root):
            raise RuntimeError("Finish recording before deriving reports")
        output: Path = root / "reports" / f"{directory.name}-{uuid.uuid4().hex[:8]}"
        output.mkdir(parents=True)
        _export(directory, output, settings)
        return
    root = args.data_dir.expanduser().resolve()
    if args.action in ("watch", "mark"):
        watch_cli.run(root, args)
        return
    if args.action == "start":
        _start(root, args)
        return
    current: Path | None = session.active(root)
    if current is None:
        print("No active train recording")
    elif args.action == "stop":
        (current / session.STOP).touch()
        print(f"Requested stop for {current}")
    else:
        print(f"Recording {current}")


def main() -> int:
    args: argparse.Namespace = _parser().parse_args()
    try:
        _run(args)
    except (OSError, RuntimeError, ValueError, ImportError) as error:
        print(f"train: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
