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
import os
import socket
import tempfile
import time
from pathlib import Path
from typing import Any


def directory() -> Path:
    return Path(
        os.environ.get("OASIS_MOTOR01_DIR", "~/.local/state/oasis/motor01")
    ).expanduser()


def main() -> None:
    parser: argparse.ArgumentParser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "action",
        choices=(
            "check",
            "study",
            "pair",
            "status",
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
    if args.through and args.action != "lap":
        parser.error("--through requires lap")
    root: Path = directory()
    request: dict[str, Any] = {
        "action": args.action,
        "clear": args.clear,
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
    if args.action in ("status", "stop", "observe"):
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
        request["sent"] = time.monotonic()
        try:
            sock.sendto(
                json.dumps(request, allow_nan=False).encode(),
                str(root / "control.sock"),
            )
            result: dict[str, Any] = json.loads(sock.recv(16384))
        except OSError as exc:
            parser.error(f"no confirmation ({exc}), check output independently")
        print(json.dumps(result, indent=2))
        if result["error"]:
            raise SystemExit(1)


if __name__ == "__main__":
    main()
