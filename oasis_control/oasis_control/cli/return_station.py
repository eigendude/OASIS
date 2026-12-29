# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Passive inspection for the resident Station return."""

from __future__ import annotations

import time
from collections import deque
from pathlib import Path

from oasis_control.cli.station_electrical import send
from oasis_control.measurement.support import Row
from oasis_control.train import departure
from oasis_control.train import feasibility
from oasis_control.train import home
from oasis_control.train import returning
from oasis_control.train.drive_profile import PROFILE
from oasis_control.train.observations import retain
from oasis_control.train.operation import Point
from oasis_control.train.operation import check_files
from oasis_control.train.operation import rest
from oasis_control.train.operation import window
from oasis_control.train.vision import live


def inspect(root: Path) -> Row:
    """No lighting, request ticket, owner, controller bind or motor lease."""
    from oasis_control.cli.train import idle
    from oasis_control.cli.train import prepare
    from oasis_control.cli.train import source_failure
    from oasis_control.cli.train import survey

    out: Row = {
        "station": True,
        "ready": False,
        "phase": "establishing position",
        "target_m": home.DOCK.target if home.DOCK else None,
        "window_mm": home.DOCK.window_mm if home.DOCK else None,
        "motion": "unresolved",
        "orientation": "Motor 01 yellow, physical rear fixed, forward toward increasing s",
    }
    try:
        s: Row = survey(root)
        now: int = time.time_ns()
        view: Row = s.get("view", {})
        out.update(
            optical=departure.location(s, now),
            view=view,
            direct=s.get("direct", {}),
            selected_pin=s.get("firmware_direction"),
            volts=s.get("volts"),
            programmed=s.get("programmed"),
        )
        # A local bridge contact has a different axis, calibration and
        # support contract from the historical panel. Report both swept
        # screens without allowing a return or interpreting a single frame
        # as rest. Reuse the resident commissioning point without a trial.
        if "contact" in view:
            # A passive location display is outside motion admission.
            if (
                type(view.get("ns")) is not int
                or not 0 <= now - view["ns"] <= 200_000_000
            ):
                raise ValueError("Stale Station T0 observation")
            screens: list[Row] = [
                feasibility.evaluate(
                    s, {"direction": d, "pwm": 59, "pulse_ms": 150}, now
                )
                for d in home.DIRECTIONS
            ]
            out.update(
                bridge_screens=screens,
                registration="Station return registration withheld",
            )
            if not all("contact" in item for item in screens):
                raise ValueError(screens[0]["limiting"])
            # The physical study target is 22 nominal eight-mm pitches
            # from J0. It is never exposed as a commissioned destination.
            study: float = 22 * 0.008
            out.update(
                reference_m=study,
                contact_error_m=view["contact"]["s_m"] - study,
                motion="single contact, rest unverified",
            )
            raise ValueError(
                "Direct contact only. Return and parked recognition withheld"
            )
        if home.DOCK is None and not view.get("registration_valid"):
            out["registration"] = "Station return registration withheld"
        origin: Row = home.pose(s, now)
        out.update(home.plan(origin, home.REVIEWED), phase="planning route")
        dock: home.Registration = home.registration()
        dock.require(view)
        check_files(root, PROFILE)
        idle(s, None, now)
        if not s["sources_ready"] or not live(s, now):
            raise ValueError("Station sources unavailable" + source_failure(s))
        if origin["stripe_m"] is not None:
            samples: deque[Point] = window(home.POLICY)
            proof: deque[Row] = deque(maxlen=samples.maxlen)
            end: float = time.monotonic() + 2
            while time.monotonic() < end:
                idle(s, None, now)
                if not s["sources_ready"] or not live(s, now):
                    raise ValueError("Lost source at zero" + source_failure(s))
                x, radius = home.stripe(s["view"], now)
                if abs(x - dock.target) <= dock.half and not dock.inside(x, radius):
                    raise ValueError("Unresolved parking boundary")
                t: int = s["view"]["ns"]
                row: Row = home.observation(s["view"], now, x, radius)
                if samples and samples[-1][0] == t:
                    if home.conflicting(proof[-1], row):
                        raise ValueError("Conflicting Station exposure")
                else:
                    if (
                        samples
                        and not 0 < t - samples[-1][0] <= home.POLICY["gap_s"] * home.NS
                    ):
                        raise ValueError("Inconsistent rest exposures")
                    samples.append((t, x * 1000))
                    retain(samples, home.POLICY)
                    proof.append(row)
                if (
                    max(y for _, y in samples) - min(y for _, y in samples)
                    > home.POLICY["spread_mm"]
                ):
                    raise ValueError("Motion or inconsistent Station position")
                parked: float | None = rest(list(samples), home.POLICY)
                if parked is not None:
                    origin = home.pose(s, now)
                    out.update(
                        home.plan(origin, home.REVIEWED),
                        motion="Station rest",
                        samples=list(samples),
                        rest_exposures=list(proof)[-len(samples) :],
                        shared_m=dock.shared,
                        view=s["view"],
                    )
                    low, high = dock.window_mm
                    if time.monotonic() >= end:
                        raise ValueError("Expired Station rest window")
                    if low <= parked <= high and all(
                        low <= v <= high for _, v in samples
                    ):
                        out.update(
                            ready=True,
                            phase="already parked",
                            selected=None,
                            parked_mm=parked,
                            error_m=parked / 1000 - dock.target,
                            rear_m=dock.rear(parked / 1000),
                            rear_error_m=dock.rear(parked / 1000) - dock.goal,
                            rationale="Verified idle zero and fresh stripe rest. No traction.",
                        )
                        return out
                    break
                s = send(root, {"action": "status"})
                now = time.time_ns()
            else:
                raise ValueError("No independent rest window")
        else:
            out["motion"] = "exact color rest"
        selected: Row | None = out["selected"]
        if not selected:
            raise ValueError(
                " / ".join(
                    f"{q['direction']} {', '.join(q['reasons'])}"
                    for q in out["candidates"]
                )
            )
        operation: str = returning.key(selected)
        checked: Row = prepare(root, operation, resident=True)
        idle(checked, None, time.time_ns())
        req: Row = checked["plan"]["request"]
        out.update(
            ready=True,
            phase="planned",
            operation=operation,
            route=req["route"],
            generation=checked["generation"],
            digest=checked["plan"]["digest"],
            stop_path=checked["stop_path"],
            **req["drive"],
        )
    except (
        KeyError,
        TypeError,
        ValueError,
        RuntimeError,
        OSError,
        OverflowError,
    ) as error:
        out.update(phase="blocked", blocked=str(error), ready=False, selected=None)
    return out
