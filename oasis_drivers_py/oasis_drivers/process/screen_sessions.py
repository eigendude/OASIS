################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""List live GNU Screen sessions named with the reserved oasis-agent- prefix.

Agents start detached jobs with `screen -dmS oasis-agent-<task> command ...`
under the same account that runs the OASIS drivers.
"""

import os
import re
import subprocess


AGENT_SESSION: re.Pattern[str] = re.compile(
    r"\s*(?P<pid>\d+)\.oasis-agent-(?P<task>\S+)\s+(?:\([^)]*\)\s+)?"
    r"\((?i:(?:Multi, )?(?:Attached|Detached))\)\s*"
)
QUERY_TIMEOUT_SECONDS: float = 1.5


def read_agent_sessions() -> list[tuple[int, str]]:
    try:
        result: subprocess.CompletedProcess[str] = subprocess.run(
            ["screen", "-ls"],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            errors="replace",
            env={**os.environ, "LC_ALL": "C"},
            timeout=QUERY_TIMEOUT_SECONDS,
            check=False,
        )
    except FileNotFoundError:
        return []

    # macOS Screen can exit 1 for a valid listing, including an empty one
    if result.returncode == 1 and result.stdout.startswith("No Sockets found in "):
        return []
    if result.returncode != 1 or not result.stdout.startswith(
        ("There are screens on:", "There is a screen on:")
    ):
        result.check_returncode()
    return [
        (int(match["pid"]), match["task"])
        for line in result.stdout.splitlines()
        if (match := AGENT_SESSION.fullmatch(line)) is not None
    ]


def session_role(task: str) -> str:
    kind: str = task.partition("-")[0]
    if kind in ("sleep", "sleeper") or task == "ready":
        return "sleeper"
    return kind if kind in ("status", "health") else "general"
