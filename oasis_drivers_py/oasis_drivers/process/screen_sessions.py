################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Count live GNU Screen sessions named with the reserved oasis-agent- prefix.

Agents start detached jobs with `screen -dmS oasis-agent-<task> command ...`
under the same account that runs the OASIS drivers.
"""

import os
import re
import subprocess
from dataclasses import dataclass


AGENT_SESSION: re.Pattern[str] = re.compile(
    r"\s*\d+\.oasis-agent-(?P<task>\S+)\s+(?:\([^)]*\)\s+)?"
    r"\((?i:(?:Multi, )?(?:Attached|Detached))\)\s*"
)
QUERY_TIMEOUT_SECONDS: float = 1.5


@dataclass(frozen=True)
class AgentCounts:
    general: int = 0
    sleeper: int = 0
    status: int = 0
    health: int = 0

    @property
    def total(self) -> int:
        return self.general + self.sleeper + self.status + self.health


def read_agent_counts() -> AgentCounts:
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
        return AgentCounts()

    # macOS Screen can exit 1 for a valid listing, including an empty one
    if result.returncode == 1 and result.stdout.startswith("No Sockets found in "):
        return AgentCounts()
    if result.returncode != 1 or not result.stdout.startswith(
        ("There are screens on:", "There is a screen on:")
    ):
        result.check_returncode()
    general: int = 0
    sleeper: int = 0
    status: int = 0
    health: int = 0
    for line in result.stdout.splitlines():
        match: re.Match[str] | None = AGENT_SESSION.fullmatch(line)
        if match is None:
            continue
        task: str = match["task"]
        kind: str = task.partition("-")[0]
        # The original readiness sleepers were named oasis-agent-ready.
        if kind in ("sleep", "sleeper") or task == "ready":
            sleeper += 1
        elif kind == "status":
            status += 1
        elif kind == "health":
            health += 1
        else:
            general += 1
    return AgentCounts(general=general, sleeper=sleeper, status=status, health=health)


def count_agent_sessions() -> int:
    return read_agent_counts().total
