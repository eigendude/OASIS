################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Station train commands. A stop needs only the standard library."""

from __future__ import annotations

import argparse
import json
import math
import os
import socket
import tempfile
import time
from collections.abc import Callable
from pathlib import Path
from typing import Any


def directory() -> Path:
    return Path(
        os.environ.get("OASIS_MOTOR01_DIR", "~/.local/state/oasis/motor01")
    ).expanduser()


def readiness(
    root: Path,
    motor: str,
    send: Callable[[dict[str, Any]], dict[str, Any]],
    *,
    seconds: float | None = None,
    supervised: bool = False,
) -> dict[str, Any]:
    """Run the actual previews. No clearance or positive request."""
    records: dict[str, Any] = {}
    for name in ("equipment", "limits", "exposure", "check", "motion", "study"):
        path: Path = (root if name == "equipment" else root / motor) / f"{name}.json"
        try:
            records[name] = json.loads(path.read_text())
        except (OSError, ValueError) as exc:
            records[name] = None
            if not isinstance(exc, FileNotFoundError):
                records[name + "_error"] = str(exc)
    operations: dict[str, Any] = {}
    modes: tuple[str, ...] = ("check", "return", "lap", "park", "pair", "study")
    if seconds is not None:
        modes = ("check",)
    for mode in modes:
        key: str = (
            "study"
            if mode in ("pair", "study")
            else "check" if mode == "check" else "motion"
        )
        if not records[key]:
            operations[mode] = [f"need {motor}/{key}.json"]
            continue
        preview: dict[str, Any] = send(
            {
                "action": "preview",
                "mode": mode,
                "motor": motor,
                "profile": records[key],
                "amount": seconds if seconds is not None else int(mode == "lap"),
                "supervised": supervised,
            }
        )
        operations[mode] = [
            reason
            for reason in preview.get("admission_issues") or []
            if not reason.startswith("request lacks current")
        ]
        if preview["error"]:
            operations[mode].append(preview["error"])
    return {
        "motor": motor,
        "check_seconds": seconds,
        "supervised": supervised,
        "records": records,
        "blocked_by": operations,
        "eligible_with_fresh_clearance": [k for k, v in operations.items() if not v],
        "measurements": {
            "equipment": "Protected load. Verify rail, both feeder scales and bias, supply, command loss and containment. Verify automatic trip and pad or supervised check cutoff",
            "limits": "Bound current and stationary time independently. No cooling credit until measured",
            "check": "Bound one direct start. Measure voltage, breakaway, load and coast with audio",
            "motion": "Measure sustained roll, loaded return, stopping spread and relative pose error before lap",
            "study": "Qualify continuous drive and non-aliasing timing. Pair needs only 59 on the ladder",
        },
        "clearance": "Check installed motor, conditions, route, independent stop and thermal headroom now",
    }


def main() -> None:
    parser: argparse.ArgumentParser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "action",
        choices=(
            "check",
            "study",
            "pair",
            "status",
            "ready",
            "stop",
            "observe",
            "lap",
            "return",
            "drive",
            "move",
            "accelerate",
            "park",
        ),
    )
    parser.add_argument(
        "amount", nargs="?", type=float, help="circuits, seconds or millimeters"
    )
    parser.add_argument(
        "--motor", default="01", choices=[f"{n:02d}" for n in range(1, 10)]
    )
    parser.add_argument(
        "--supervised",
        action="store_true",
        help="Timed check only. Attendant at the verified common power cutoff now",
    )
    parser.add_argument("--pwm", type=int)
    parser.add_argument(
        "--audio", action="store_true", help="include native Station microphone"
    )
    parser.add_argument("--profile", type=Path)
    parser.add_argument(
        "--through",
        action="store_true",
        help="lap only, stop after ordered finish without docking",
    )
    parser.add_argument(
        "--preview",
        action="store_true",
        help="List failed admission checks without claiming the motor",
    )
    parser.add_argument(
        "--clear",
        action="store_true",
        help="Confirm selected motor, clear route and available exposure budget",
    )
    args: argparse.Namespace = parser.parse_args()
    if args.action in ("check", "ready") and args.amount is not None:
        if not math.isfinite(args.amount) or args.amount <= 0:
            parser.error("check duration must be positive and finite")
    if args.supervised and (args.action not in ("check", "ready") or not args.amount):
        parser.error("--supervised requires a timed check or its readiness preview")
    if args.through and args.action != "lap":
        parser.error("--through requires lap")
    root: Path = directory()
    request: dict[str, Any] = {
        "action": args.action,
        "clear": args.clear,
        "supervised": args.supervised,
        "audio": args.audio,
        "through": args.through,
        "motor": args.motor,
        "pwm": args.pwm,
        "amount": args.amount if args.amount is not None else int(args.action == "lap"),
    }
    if (
        args.action in ("drive", "observe", "move", "accelerate")
        and args.amount is None
    ):
        parser.error("specify duration or distance")
    if args.action in ("status", "ready", "stop", "observe"):
        if args.preview or args.profile or args.pwm is not None:
            parser.error("no motion profile for this operation")
    else:
        if args.preview:
            request.update(action="preview", mode=args.action)
        elif not args.clear:
            parser.error("supply current clearance with --clear")
        name: str = (
            "study"
            if args.action in ("study", "pair")
            else "check" if args.action == "check" else "motion"
        )
        path: Path = args.profile or root / args.motor / f"{name}.json"
        try:
            request["profile"] = json.loads(path.read_text())
            if len(json.dumps(request, allow_nan=False).encode()) > 16000:
                parser.error("profile too large")
        except FileNotFoundError:
            if args.profile or not args.preview:
                parser.error(f"missing profile {path}")
        except (OSError, ValueError) as exc:
            parser.error(f"invalid profile ({exc})")
    if not (root / "control.sock").is_socket():
        parser.error("Station commissioning is inactive")
    with tempfile.TemporaryDirectory(dir=root) as folder, socket.socket(
        socket.AF_UNIX, socket.SOCK_DGRAM
    ) as sock:
        sock.bind(str(Path(folder) / "reply"))
        sock.settimeout(1)

        def send(data: dict[str, Any]) -> dict[str, Any]:
            data["sent"] = time.monotonic()
            try:
                body: bytes = json.dumps(data, allow_nan=False).encode()
                if len(body) > 16384:
                    raise ValueError("request too large")
                sock.sendto(body, str(root / "control.sock"))
                return dict(json.loads(sock.recv(16384)))
            except (OSError, ValueError) as exc:
                parser.error(f"no confirmation ({exc}), check output independently")

        result: dict[str, Any]
        if args.action == "ready":
            result = send({"action": "status"})
            result["commissioning"] = readiness(
                root, args.motor, send, seconds=args.amount, supervised=args.supervised
            )
        else:
            result = send(request)
        print(json.dumps(result, indent=2))
        if result["error"]:
            raise SystemExit(1)


if __name__ == "__main__":
    main()
