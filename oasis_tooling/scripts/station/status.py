################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Probe the common local status request without importing any controller."""
import json
import socket
import sys
import tempfile
import time
from pathlib import Path
from typing import Any


def status(root: Path) -> dict[str, Any]:
    with tempfile.TemporaryDirectory(dir=root) as tmp, socket.socket(
        socket.AF_UNIX, socket.SOCK_DGRAM
    ) as client:
        client.bind(tmp + "/s")
        client.settimeout(1)
        client.sendto(
            json.dumps({"action": "status", "sent": time.monotonic()}).encode(),
            str(root / "control.sock"),
        )
        return dict(json.loads(client.recv(65536)))


if __name__ == "__main__":
    state: dict[str, Any] = status(Path(sys.argv[1]))
    print(json.dumps(state))
    if "--idle" in sys.argv and (
        state["duty"] != 0
        or state["programmed"] != 0
        or abs(state["volts"]) > 0.05
        or not state["endpoint"]
        or not 0 <= state["adc_age"] < 0.25
        or not 0 <= state["feed_age"] < 0.25
        or state["feed"]["alarm"]
        or any(
            state.get(k)
            for k in (
                "audio",
                "manual_owner",
                "autonomous",
                "pending",
                "preparing",
                "park",
                "cruise",
                "child",
                "fault",
                "error",
            )
        )
    ):
        sys.exit("Station is not idle and healthy")
