################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Local Motor 01 commands. A stop needs only the standard library."""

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
    parser.add_argument("action", choices=("check", "study", "status", "stop"))
    parser.add_argument("--profile", type=Path)
    parser.add_argument(
        "--preview",
        action="store_true",
        help="List failed admission checks without claiming the motor",
    )
    parser.add_argument(
        "--clear",
        action="store_true",
        help="Confirm Motor 01, clear route and available exposure budget",
    )
    args: argparse.Namespace = parser.parse_args()
    request: dict[str, Any] = {"action": args.action, "clear": args.clear}
    if args.action in ("check", "study"):
        if args.preview:
            request.update(action="preview", mode=args.action)
        elif not args.profile or not args.clear:
            parser.error("supply the measured profile and --clear")
    elif args.preview:
        parser.error("--preview requires check or study")
    if args.profile and args.action in ("check", "study"):
        # Validate the measured settings once, at the owner. No ROS
        # environment, vision imports or numerical runtime on the client
        try:
            request["profile"] = json.loads(args.profile.read_text())
            if len(json.dumps(request, allow_nan=False).encode()) > 16000:
                parser.error("profile too large")
        except (OSError, ValueError) as exc:
            parser.error(f"invalid profile ({exc})")
    root: Path = directory()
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
