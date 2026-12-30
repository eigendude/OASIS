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


def idle(state: dict[str, Any]) -> bool:
    """Require fresh feedback even while a protective stop is latched."""
    # A revoked meter epoch removes the pair and its age from live status
    feed: Any = state.get("feed")
    if not isinstance(feed, dict) or feed.get("alarm") is not False:
        return False
    for key in ("duty", "programmed", "volts", "adc_age", "feed_age"):
        if type(state.get(key)) not in (int, float):
            return False
    return (
        state["duty"] == 0
        and state["programmed"] == 0
        and abs(state["volts"]) <= 0.05
        and state.get("endpoint") is True
        and 0 <= state["adc_age"] < 0.25
        and 0 <= state["feed_age"] < 0.25
        and not any(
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
    )


if __name__ == "__main__":
    state: dict[str, Any] = status(Path(sys.argv[1]))
    print(json.dumps(state))
    if "--idle" in sys.argv and not idle(state):
        sys.exit("Station is not idle and healthy")
