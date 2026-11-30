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


AGENT_SESSION: re.Pattern[str] = re.compile(
    r"\s*\d+\.oasis-agent-\S+\s+(?:\([^)]*\)\s+)?"
    r"\((?i:(?:Multi, )?(?:Attached|Detached))\)\s*"
)
QUERY_TIMEOUT_SECONDS: float = 1.5


def count_agent_sessions() -> int:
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
        return 0

    # macOS Screen can exit 1 for a valid listing, including an empty one
    if result.returncode == 1 and result.stdout.startswith("No Sockets found in "):
        return 0
    if result.returncode != 1 or not result.stdout.startswith(
        ("There are screens on:", "There is a screen on:")
    ):
        result.check_returncode()
    return sum(
        1 for line in result.stdout.splitlines() if AGENT_SESSION.fullmatch(line)
    )
