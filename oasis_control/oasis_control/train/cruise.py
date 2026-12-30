# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Resident cruise with optional goals and independent operating limits."""

from __future__ import annotations

import hashlib
import json
import math
import os
import re
from copy import deepcopy
from dataclasses import asdict
from pathlib import Path

from oasis_control.measurement.support import Row
from oasis_control.train import contact
from oasis_control.train import home
from oasis_control.train import jog
from oasis_control.train import positioning
from oasis_control.train import production
from oasis_control.train import regulation
from oasis_control.train import stripe
from oasis_control.train import trajectory
from oasis_control.train.drive_profile import PROFILE
from oasis_control.train.experiment import DISPATCH
from oasis_control.train.experiment import LEASE
from oasis_control.train.experiment import MAX_DRIVE_SECONDS
from oasis_control.train.observations import ADMISSION_NS
from oasis_control.train.operation import check_files


def readonly(path: Path) -> bytes:
    if path.is_symlink() or not path.is_file() or path.stat().st_mode & 0o222:
        raise ValueError(f"Missing or writable installation file {path.name}")
    return path.read_bytes()


AMBIENT_SUFFIX: str = "-ambient"

# Only a reviewed fixed-106 installation may pair local geometry with
# the departure, crossing and stopping policy. No CLI or packet override.
FIXED_106_STRIPE: str | None = None

# Signed A4 minus A3, median of loaded flying interval means in volts.
# Motor 01 yellow dual feeder. See station-operation.md for limits.
VOLTS: dict[int, float] = {102: 4.749, 106: 4.945, 110: 5.140, 114: 5.335, 118: 5.530}
# Retain the lower reviewed ceiling in volts for each acceleration endpoint
CEILING: dict[int, float] = {102: 4.9, 106: 5.1, 110: 5.3, 114: 5.5, 118: 5.7}
# Provenance and compatibility with optional restrictions from older installs
TEMPLATE: str = "fd6b46b340d6a4c94634b52799b2a0ff69445cc232ea46650ca17660d62227f4"
CIRCUIT_M: float = 9.909238597


def limits(root: Path) -> Row:
    """Use installed load data. An older bounded installation can only tighten it."""
    equipment: Row = json.loads((root / "equipment.json").read_bytes())
    installation: Row = equipment.get("installation", {})
    duty: Row | None = installation.get("traction_duty")
    if "traction_duty" in installation and not duty:
        raise ValueError("Invalid installation load limits")
    path: Path = root / "cruise.json"
    installed: bool = os.path.lexists(path)
    q: Row = json.loads(readonly(path)) if installed else {}
    if installed and (not isinstance(q, dict) or q.get("template") != TEMPLATE):
        raise ValueError("Changed cruise installation")
    # The retired campaign allowance has no role in the drive or its digest
    q.pop("budget_s", None)
    if "traction_duty" in q:
        # A load data addendum may supply missing ratings for the pinned
        # hardware without changing any shared experimental equipment files.
        if duty or set(q) != {"template", "traction_duty"} or not q["traction_duty"]:
            raise ValueError("Conflicting cruise installation")
        duty = q["traction_duty"]
        q = {}
    policy: Row = {
        "pwm": sorted(VOLTS),
        "max_s": MAX_DRIVE_SECONDS,
        "continuous_s": None,
        "endurance": "unknown",
    }
    if duty:
        if not isinstance(duty, dict) or set(duty) != {
            "pwm",
            "configuration",
            "motor",
            "contacts",
            "motor_s",
            "contacts_s",
        }:
            raise ValueError("Review installed load data")
        policy["load"] = digest(duty)
        counts: list[int] = duty["pwm"]
        if (
            not isinstance(counts, list)
            or not counts
            or any(type(n) is not int or n not in VOLTS for n in counts)
            or any(
                not isinstance(duty.get(k), str) or not duty[k].strip()
                for k in ("configuration", "motor", "contacts")
            )
        ):
            raise ValueError("Invalid installed traction duty")
        session: int = MAX_DRIVE_SECONDS
        for component in ("motor_s", "contacts_s"):
            rating: int | str = duty[component]
            if type(rating) is int and rating > 1:
                session = min(session, rating)
            elif rating != "continuous":
                raise ValueError("Invalid load rating")
        policy.update(pwm=sorted(counts), max_s=session, endurance="configured")
    if not q:
        return policy
    if (
        any(
            not isinstance(q.get(k), str) or not q[k].strip()
            for k in ("configuration_evidence", "duration_evidence")
        )
        or type(q.get("max_s")) is not int
        or not 1 < q["max_s"] <= MAX_DRIVE_SECONDS
        or type(q.get("continuous_s")) is not int
        or not 1 <= q["continuous_s"] <= q["max_s"]
        or not isinstance(q.get("pwm"), list)
        or not q["pwm"]
        or any(type(n) is not int or n not in VOLTS for n in q["pwm"])
    ):
        raise ValueError("Invalid legacy cruise limits")
    enabled: list[int] = sorted(set(policy["pwm"]).intersection(q["pwm"]))
    if not enabled:
        raise ValueError("No common cruise settings")
    policy.update(
        pwm=enabled,
        legacy=digest(q),
        max_s=min(policy["max_s"], q["max_s"]),
        continuous_s=q["continuous_s"],
    )
    return policy


def select(
    root: Path,
    pwm: int | None,
    voltage: float | None,
    seconds: int | None,
    laps: int | None,
    *,
    ambient: bool = False,
    speed: float | None = None,
    commissioning: bool = False,
    reverse: bool = False,
    pulse_ms: int | None = None,
) -> str:
    if type(reverse) is not bool or type(commissioning) is not bool:
        raise ValueError("Invalid direction or commissioning flag")
    if reverse or pulse_ms is not None:
        if any(x is not None for x in (speed, seconds, laps)) or ambient:
            raise ValueError("Unsupported local motion combination")
        return jog.key(
            "reverse" if reverse else "forward", pwm, voltage, pulse_ms, commissioning
        )
    choices: list[int] = limits(root)["pwm"]
    if commissioning and (speed is None or speed * 1000 not in regulation.PILOTS):
        raise ValueError("Supervised commissioning requires a pilot target")
    if speed is not None:
        if (
            pwm is not None
            or voltage is not None
            or type(speed) not in (int, float)
            or speed * 1000 not in (*regulation.COMMISSIONED, *regulation.PILOTS)
        ):
            raise ValueError("Unsupported or ambiguous Motor 01 speed in m/s")
        pwm = regulation.MAXIMUM
    if voltage is not None:
        if (
            pwm is not None
            or not math.isfinite(voltage)
            or not min(VOLTS.values()) <= voltage <= max(VOLTS.values())
        ):
            raise ValueError("Voltage outside calibrated cruise range")
        pwm = min(choices, key=lambda n: abs(VOLTS[n] - voltage))
    if pwm is None:
        pwm = choices[0]
    if (
        type(pwm) is not int
        or pwm not in choices
        or (seconds is not None and laps is not None)
    ):
        raise ValueError("Unsupported cruise setting")
    if any(
        x is not None and (type(x) is not int or not 1 <= x <= MAX_DRIVE_SECONDS)
        for x in (seconds, laps)
    ):
        raise ValueError("Invalid cruise duration or lap count")
    suffix: str = AMBIENT_SUFFIX if ambient else ""
    if speed is not None:
        if commissioning:
            suffix = "-trial" + suffix
        return f"drive-v1-{round(speed * 1000)}-{seconds or 0}-{laps or 0}{suffix}"
    return f"drive-{pwm}-{seconds or 0}-{laps or 0}{suffix}"


def fixed(key: str) -> bool:
    """Identify ordinary drive previews before constructing the plan."""
    return bool(re.fullmatch(r"drive-\d{3}-\d{1,4}-\d{1,3}(-ambient)?", key))


def fixed_view(request: Row, view: Row, now: int) -> Row:
    """An occupied-only bridge cannot supply the required td5 return."""
    stream: stripe.Stream = stripe.Stream(request["policy"])
    if (
        request["drive"]["pwm"] == 106
        and view.get("registration_valid") is False
        and not stream.enabled
    ):
        raise ValueError("No reviewed td5 rear stripe for this bridge")
    return stream.read(view, now)


def itinerary(root: Path, key: str) -> Row:
    """Station and worker independently reconstruct the same cruise controls."""
    if key.startswith("drive-station-"):
        return station_route(root, key)
    if key.startswith("drive-j1-"):
        return local_route(root, key)
    if key.startswith("drive-v1-"):
        return velocity_route(root, key)
    if "-p1-" in key:
        return program(root, key)
    match: re.Match[str] | None = re.fullmatch(
        r"drive-(\d{3})-(\d{1,4})-(\d{1,3})", key.removesuffix(AMBIENT_SUFFIX)
    )
    if not match:
        raise ValueError("Invalid drive key")
    pwm, seconds, laps = map(int, match.groups())
    suffix: str = AMBIENT_SUFFIX if key.endswith(AMBIENT_SUFFIX) else ""
    q: Row = limits(root)
    if (
        pwm not in q["pwm"]
        or (seconds and laps)
        or f"drive-{pwm}-{seconds}-{laps}{suffix}" != key
    ):
        raise ValueError("Noncanonical drive key")
    request: Row = deepcopy(PROFILE)
    check_files(root, request)
    if pwm == 106 and FIXED_106_STRIPE is not None:
        request["policy"]["stripe_registration"] = FIXED_106_STRIPE
    maximum: int = q["max_s"]
    ramp: list[int] = [0, 63, 68, 75, 81, 84, 87, 90, 94, 98, 102, 106, 110, 114, 118]
    i: int = ramp.index(pwm)
    legs: list[Row] = request["legs"][:2]
    # Allow six nominal 50 ms owner cycles after each timer confirmation.
    # Keep the original count increments without waiting for intermediate laps.
    for _ in ramp[2:i]:
        legs.append({"kind": "hold", "hold_s": 0.3, "budget_s": 3})
    flight: Row = {"kind": "cruise", "budget_s": 27 if pwm == 102 else 26}
    if laps:
        flight["count"] = laps
    # Follow D's observed return at 118, with one supported passage
    # per reduction. Never request another acceleration after park.
    tail: list[int] = [114, 89, 63, 0] if pwm == 118 else [63, 0]
    returning: list[Row] = [
        {"kind": "cross", "budget_s": 26 if n == 114 else 27} for n in tail[:-2]
    ] + [request["legs"][-1]]
    reserve: int = sum(x["budget_s"] for x in returning) + 2
    continuous: int = q["continuous_s"] or maximum
    if maximum <= reserve or (
        seconds
        and (
            seconds + flight["budget_s"] + reserve > maximum
            or seconds + flight["budget_s"] + 1 > continuous
        )
    ):
        raise ValueError("Insufficient session time for controlled return")
    if laps and (laps + 1) * request["policy"]["min_lap_s"] >= min(
        continuous, maximum - reserve
    ):
        raise ValueError("Lap count exceeds session capacity")
    request.update(
        operation=key,
        basis="Attended Motor 01 cruise",
        seconds=maximum,
        route=ramp[: i + 1] + tail,
        legs=legs + [flight] + returning,
        drive={
            "departure_s": legs[1]["budget_s"],
            "pwm": pwm,
            "expected_rail_v": VOLTS[pwm],
            "seconds": seconds,
            "laps": laps,
            "continuous_s": q["continuous_s"],
            "template": TEMPLATE,
            "limits": digest(q),
            "endurance": q["endurance"],
        },
    )
    # Keep existing operation keys and digests valid for interrupted bookings
    if suffix:
        request["drive"]["ambient"] = True
    request["stops"]["rail_v"] = CEILING[pwm]
    return request


def station_route(root: Path, key: str) -> Row:
    """Bind all permitted movement and correction choices into the digest."""
    match: re.Match[str] | None = re.fullmatch(
        r"drive-station-(forward|reverse)-(run|dock)", key
    )
    if not match:
        raise ValueError("Invalid return key")
    e: home.Envelope = home.profile(match[1], home.REVIEWED)
    q: Row = limits(root)
    if "load" in q or "legacy" in q or e.budget_s > q["max_s"]:
        raise ValueError("Review installed return duty")
    r: Row = deepcopy(PROFILE)
    check_files(root, r)
    dock: home.Registration = home.registration()
    r["policy"].update(park_mm=dock.window_mm, station_installation=e.installation)
    route: list[int] = (
        [0]
        + ([e.run_pwm] if match[2] == "run" else [])
        + [e.dock_pwm, 0, e.dock_pwm, 0]
    )
    legs: list[Row] = [r["legs"][0]] + [
        {"kind": k, "budget_s": e.budget_s}
        for k in (
            (["return"] if match[2] == "run" else []) + ["dock", "rest", "correct"]
        )
    ]
    r.update(
        operation=key,
        basis="Attended Station return",
        seconds=e.budget_s,
        legs=legs,
        route=route,
        drive={
            "station": True,
            "direction": e.direction,
            "pwm": route[1],
            "continuous_s": None,
            "limits": digest(q),
            "endurance": q["endurance"],
            "assembly_revision": production.ASSEMBLY,
            "geometry_sha256": regulation.GEOMETRY,
            "envelope": e.revision,
            "station_installation": e.installation,
            "window_mm": dock.window_mm,
            "target_m": dock.target,
            "profiles": digest({"entries": [asdict(p) for p in home.REVIEWED]}),
        },
    )
    return r


def local_route(root: Path, key: str) -> Row:
    match: re.Match[str] | None = re.fullmatch(
        r"drive-j1-(reverse|forward)-([1-9][0-9]{0,2})-([1-9][0-9]{0,2})(-trial)?", key
    )
    if not match:
        raise ValueError("Invalid local drive key")
    direction: str = match[1]
    count: int = int(match[2])
    pulse: int = int(match[3])
    trial: bool = bool(match[4])
    q: Row = limits(root)
    if (
        key != jog.key(direction, count, None, pulse, trial)
        or "legacy" in q
        or "load" in q
        or pulse >= LEASE * 1000
    ):
        raise ValueError("Review local motion limits")
    r: Row = deepcopy(PROFILE)
    check_files(root, r)
    # Four seconds to qualify, one lease for motion and a one-second
    # withdrawal trace. Reserve the existing expiry margin as well.
    r.update(
        operation=key,
        basis="Attended local Motor 01 pulse",
        seconds=7,
        legs=[r["legs"][0], {"kind": "pulse", "budget_s": LEASE}],
        route=[0, count, 0],
        drive={
            "direction": direction,
            "pulse_ms": pulse,
            "trial": trial,
            "pwm": count,
            "withdraw_clock": "monotonic_ns",
            "band_mm": list(jog.BAND),
            "contact_registration": contact.DIGEST,
            "contact_span_m": list(contact.SPAN),
            "admission_ns": ADMISSION_NS,
            "expected_rail_v": jog.CALIBRATED.get((direction, count, pulse)),
            "continuous_s": None,
            "limits": digest(q),
            "endurance": q["endurance"],
        },
    )
    # Stricter than the normal rail guard. Count 59 at 13.2 V is
    # 3.094 V ideal mean, leaving 0.41 V of measurement headroom.
    r["stops"]["rail_v"] = 3.5
    r["policy"].pop("origin_mm")
    r["policy"]["park_mm"] = list(jog.BAND)
    r["policy"]["contact_registration"] = contact.DIGEST
    return r


def specialized(request: Row) -> None:
    """Preserve the original speed and program budgets and digests."""
    request["drive"].pop("departure_s")
    request["drive"]["acquire_s"] = request["legs"][-1]["budget_s"]


def velocity_route(root: Path, key: str) -> Row:
    match: re.Match[str] | None = re.fullmatch(
        r"drive-v1-(\d{3})-(\d{1,4})-(\d{1,3})(-trial)?",
        key.removesuffix(AMBIENT_SUFFIX),
    )
    if not match:
        raise ValueError("Invalid speed key")
    target, seconds, laps = map(int, match.groups()[:3])
    commissioning: bool = bool(match[4])
    speed: float = target / 1000
    ambient: bool = key.endswith(AMBIENT_SUFFIX)
    if key != select(
        root,
        None,
        None,
        seconds or None,
        laps or None,
        speed=speed,
        ambient=ambient,
        commissioning=commissioning,
    ):
        raise ValueError("Noncanonical speed key")
    q: Row = limits(root)
    if "load" in q or "legacy" in q:
        raise ValueError("Variable PWM outside installed duty settings")
    # Keep the strictest passage budget, rail limit, expiry and reserve
    request: Row = itinerary(
        root,
        select(
            root,
            regulation.MAXIMUM,
            None,
            seconds or None,
            laps or None,
            ambient=ambient,
        ),
    )
    specialized(request)
    if commissioning:
        # Pilot recorder covers 445 s, including at least 100 s for setup
        # and closure. Limit the actual resident session independently.
        request["seconds"] = min(request["seconds"], 340)
        reserve: int = request["drive"]["acquire_s"] + 2
        if (
            seconds
            and seconds + request["drive"]["acquire_s"] + reserve > request["seconds"]
        ):
            raise ValueError("Insufficient trial session")
    if (
        laps
        and (laps + 1) * regulation.CIRCUIT / speed + request["drive"]["acquire_s"] + 2
        > request["seconds"]
    ):
        raise ValueError("Insufficient speed session")
    request.update(
        operation=key,
        basis="Attended Motor 01 velocity",
        route=[0, 63, 68, 63, 0],
        legs=[*request["legs"][:2], *request["legs"][-2:]],
    )
    nominal: int = round(regulation.nominal(speed))
    request["drive"].update(
        speed_m_s=speed,
        pwm=nominal,
        expected_rail_v=nominal * 11.912038928491494 / 255,
        **production.configuration(),
        commissioned=target in regulation.COMMISSIONED,
        trial=commissioning,
        global_departure=commissioning,
        predicted_lap_s=regulation.CIRCUIT / speed,
        pwm_bounds=[regulation.MINIMUM, regulation.MAXIMUM],
        max_step=regulation.SLEW,
        dwell_ns=regulation.DWELL_NS,
        delay_s=regulation.DELAY,
        passage_s=request["legs"][2]["budget_s"],
        loss_ns=regulation.LOSS,
        finish="coast",
        passive_damping="unidentified",
    )
    return request


def digest(request: Row) -> str:
    return hashlib.sha256(
        json.dumps(request, sort_keys=True, allow_nan=False).encode()
    ).hexdigest()


def check_drive(root: Path, request: Row) -> None:
    """Check only the current operation and the installation it was built for."""
    if os.path.lexists(root / "operation.pending"):
        raise ValueError("Previous operation pending")
    if request["drive"]["limits"] != digest(limits(root)):
        raise ValueError("Changed operating limits")


def guard(root: Path, identifier: str) -> None:
    claim: Row = json.loads((root.parent / "train-fleet/train.json").read_bytes())
    if claim.get("host") != "station" or claim.get("request") != identifier:
        raise ValueError("Cruise requires the matching maintenance claim")


def record_lap(state: Row, lap: Row) -> None:
    """Keep status constant size. The journal preserves every crossing."""
    elapsed: int = lap.get("duration_ns", 0)
    if (
        type(elapsed) is not int
        or elapsed <= 0
        or lap.get("number") != state["lap_count"] + 1
    ):
        raise ValueError("Invalid cruise lap")
    state.update(
        laps=[lap], lap_count=lap["number"], speed_m_s=CIRCUIT_M * 1e9 / elapsed
    )


def expiring(state: Row, now: float) -> bool:
    """Retire before the last possible dispatch and firmware lease.

    The operation also reserves its final second for withdrawal. Keep
    another dispatch interval ahead of that independent decision limit.
    """
    if now + 1 + DISPATCH >= state["route_deadline"]:
        return True
    return bool(
        "cruise_deadline" in state
        and now + LEASE + DISPATCH >= state["cruise_deadline"]
    )


def program_key(root: Path, spec: Row) -> str:
    profile: Row = dict(spec)
    prefix: str = positioning.encode(profile.pop("entry")) if "entry" in profile else ""
    if "breakaway" in profile:
        if (
            profile.pop("breakaway") is not True
            or not prefix
            or spec["entry"]["travel_mm"]
            or profile.get("end") != "coast"
            or profile.get("steps") != [{"op": "hold", "pwm": 63, "ms": 400}]
        ):
            raise ValueError("Expected standing T0 breakaway with one 63/400 hold")
        # Keep this distinct from the post-departure dwell in every old key
        prefix += "k"
    payload: str = trajectory.encode(profile)
    peak: int = max(p for p, _, _ in trajectory.decode(payload)[2])
    limit: int = next((n for n in limits(root)["pwm"] if n >= peak), 0)
    if not limit:
        raise ValueError("No enabled ceiling for program")
    return f"drive-{limit}-0-0-p1-{prefix}{payload}"


def program(root: Path, key: str) -> Row:
    base, payload = key.split("-p1-", 1)
    entry: Row = {}
    if payload.startswith("g"):
        entry = positioning.decode(payload[:25])
        payload = payload[25:]
    breakaway: bool = payload.startswith("k")
    seed, finish, points = trajectory.decode(payload.removeprefix("k"))
    if breakaway and (not entry or entry["travel_mm"] or points != [(63, 400, 0)]):
        raise ValueError("Invalid breakaway program")
    if entry and (finish != "coast" or any(plane for _, _, plane in points)):
        raise ValueError("T0 programs require timed excitation and terminal coast")
    peak: int = max(p for p, _, _ in points)
    q: Row = limits(root)
    ceiling: int = next((n for n in q["pwm"] if n >= peak), 0)
    if not ceiling or base != f"drive-{ceiling}-0-0":
        raise ValueError("Changed program ceiling")
    # A list of approved cruise settings cannot confer arbitrary load duty
    if ("legacy" in q or "load" in q) and any(p not in q["pwm"] for p, _, _ in points):
        raise ValueError("Program outside installed duty settings")
    request: Row = itinerary(root, base)
    specialized(request)
    if finish == "coast":
        # Direct Station rear fixes span the zero plane. A coast program
        # needs no parking clearance. Keep the full local rest and departure
        # tests, including the one-second deadline, even below +15 mm
        request["policy"]["origin_mm"][0] = 0
    first: int = points[0][0]
    route: list[int] = [0, 63]
    legs: list[Row] = request["legs"][:2]
    if entry:
        request["drive"].update(
            entry=entry,
            assembly_revision=production.configuration()["assembly_revision"],
            geometry_sha256=regulation.GEOMETRY,
        )
    if entry.get("travel_mm"):
        if "load" in q or "legacy" in q or first == 68:
            raise ValueError("Incompatible regulated positioning route")
        request["drive"].update(
            positioning=True, controller=regulation.CONTROLLER, trial=True
        )
        route.append(68)
        legs.append({"kind": "position", "budget_s": 27})
    for count in (
        []
        if entry.get("travel_mm")
        else request["route"][2 : request["route"].index(ceiling) + 1]
    ):
        if count >= first:
            break
        route.append(count)
        legs.append({"kind": "hold", "hold_s": 0.3, "budget_s": 3})
    # Use the strictest passage clock touched, including during short dwells
    budget: int = 26 if peak > 102 else 27 if peak >= 89 else 55
    reserve: int = sum(leg["budget_s"] for leg in legs) + 2
    for pwm, ms, plane in points:
        route.append(pwm)
        legs.append({"kind": "program", "ms": ms, "plane": plane, "budget_s": budget})
        reserve += (ms + 999) // 1000 + (budget if plane else 0)
    if peak > 114:
        route.extend([114, 89])
        legs.extend(
            [{"kind": "cross", "budget_s": 26}, {"kind": "cross", "budget_s": 27}]
        )
        reserve += 53
    route.extend([63, 0])
    legs.append(request["legs"][-1])
    reserve += budget + legs[-1]["budget_s"]
    if reserve > min(q["max_s"], q["continuous_s"] or q["max_s"]):
        raise ValueError("Insufficient installed time for program and return")
    # Adjacent logical steps at the same setting share one real confirmation
    visits: list[int] = []
    commands: list[int] = []
    for p in route:
        if not commands or p != commands[-1]:
            commands.append(p)
        visits.append(len(commands) - 1)
    if len(commands) > trajectory.CAPACITY:
        raise ValueError("Program exceeds physical visit capacity")
    request.update(
        operation=key,
        basis="Resident timed forward program",
        legs=legs,
        visits=visits,
        route=commands,
        seconds=reserve,
    )
    if breakaway:
        request["drive"]["breakaway"] = True
        request["basis"] = (
            "400 ms confirmed at PWM 63 and measured departure, then coast"
        )
    request["drive"].update(program=True, seed=seed, finish=finish, peak=peak)
    return request
