################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Classify completed and interrupted experiments independently of bag health."""

from __future__ import annotations


def outcome(
    reason: str, *, verified: bool, recording_error: str = ""
) -> dict[str, str]:
    """Preserve the raw reason alongside a coarse cause for incident review."""
    success: bool = reason in {
        "checkerboard_clear",
        "repositioned",
        "lap_complete",
        "docked",
        "flyby_complete",
        "flying_complete",
    }
    cause: str
    if success and verified and not recording_error:
        return {"outcome": "success", "failure_class": ""}
    if recording_error:
        cause = "technical"
    elif reason in {
        "approval_withdrawn",
        "standby_timeout",
        "session_timeout",
        "authorization_consumed",
        "administrative_interruption",
        "policy_changed",
        "approval_expired",
    }:
        cause = "administrative"
    elif reason in {
        "manual_takeover",
        "manual_input",
        "operator_cancel",
        "SIGINT",
        "held_confirmation",
    }:
        cause = "operator"
    elif any(
        word in reason
        for word in (
            "estop",
            "emergency",
            "overcurrent",
            "driver_fault",
            "high_load",
            "load_limit",
            "contact_loss",
            "pickup_loss",
            "track_load_loss",
            "load_unverified",
            "contact_unverified",
            "polarity",
            "displacement_limit",
            "unexpected_motion",
            "limits",
            "collision",
            "derailment",
            "3 foot failure",
        )
    ):
        cause = "safety"
    else:
        cause = "technical"
    return {"outcome": "failure", "failure_class": cause}
