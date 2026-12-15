################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""A disposable observer with no role in recorder or traction readiness."""

from __future__ import annotations

import os
import socket
import subprocess
import sys
from pathlib import Path


class Microphone:
    def __init__(self, path: Path) -> None:
        self.worker: subprocess.Popen[bytes] | None = None
        if sys.platform != "linux" or socket.gethostname().split(".")[0] != "station":
            return
        try:
            self.worker = subprocess.Popen(
                [
                    sys.executable,
                    "-m",
                    "oasis_control.nodes.train_microphone",
                    str(path),
                ],
                stdin=subprocess.PIPE,
                start_new_session=True,
            )
        except OSError as exc:
            print(f"Microphone unavailable: {exc}", file=sys.stderr)

    def approve(self) -> None:
        # A single byte on a fresh pipe cannot fill its buffer
        if self.worker and self.worker.stdin:
            try:
                os.write(self.worker.stdin.fileno(), b"A")
            except OSError:
                pass

    def finish(self) -> None:
        if self.worker and self.worker.stdin:
            try:
                self.worker.stdin.close()
                try:
                    self.worker.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    self.worker.kill()
                    self.worker.wait(timeout=1)
            except (OSError, subprocess.TimeoutExpired):
                pass
