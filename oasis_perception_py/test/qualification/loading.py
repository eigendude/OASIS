################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Read-only J0 load challenge. No image processing, lock, or recovered pose."""

from __future__ import annotations

import argparse
import json
from hashlib import sha256
from pathlib import Path

import numpy as np
from oasis_perception.qualification.codec import Record
from oasis_perception.qualification.codec import decode
from oasis_perception.qualification.exports import lines
from oasis_perception.qualification.geometry import check
from oasis_perception.qualification.geometry import project
from oasis_perception.qualification.loading import excitation


SEAL: str = "6ca9d6f926443e62e1b96b7eca1c99bcd04499a2d4e5fa6d46bf6d463610390f"
COLUMNS: np.ndarray = np.arange(32, 613, 10)
HEADS: tuple[str, str] = ("far", "near")


def unit(v: np.ndarray) -> np.ndarray:
    return v / np.linalg.norm(v, axis=-1, keepdims=True)


def bends(joints: np.ndarray, rise: np.ndarray, kind: str) -> np.ndarray:
    """Rotation of the J0 endpoint about J77--J1, allowing free joint angles.

    Preserve both chords exactly. The near branch is continuous at zero.
    Open variants preserve only J0--J1, solely for falsification.
    """
    a, o, b = joints
    if kind == "closed":
        axis: np.ndarray = unit(b - a)
        centre: np.ndarray = a + axis * ((o - a) @ axis)
        radius: np.ndarray = o - centre
        vertical: np.ndarray = np.cross(axis, radius)
        check(np.all(np.abs(rise) < abs(vertical[2])), "Impossible fold")
        s: np.ndarray = rise[:, None] / vertical[2]
        return centre + radius * np.sqrt(1 - s * s) + vertical * s
    check(kind in ("lateral", "vertical"), "Unknown scenario")
    result: np.ndarray = np.tile(o, (len(rise), 1))
    result[:, 1 if kind == "lateral" else 2] += rise
    result[:, 0] = b[0] - np.sqrt((b[0] - o[0]) ** 2 - rise**2)
    return result


def orientation(p: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Rigid straight member. Horizontal transverse vector implies zero bank."""
    tangent: np.ndarray = unit(b - p)
    side: np.ndarray = unit(np.cross([0.0, 0.0, 1.0], tangent))
    return np.stack([tangent, side, np.cross(tangent, side)], axis=2)


def move(points: np.ndarray, pivot: np.ndarray, rotations: np.ndarray) -> np.ndarray:
    """Forward displacement around a fixed J1 pivot in optical track mm."""
    shifted: np.ndarray = pivot + (points - pivot) @ rotations.transpose(0, 2, 1)
    return np.where(points[None, :, 0:1] < pivot[0], shifted, points)


def grid(spec: Record, pivot: np.ndarray, rotation: np.ndarray) -> np.ndarray:
    # Match the frozen five-mm running-head interpolation and V at fixed U.
    rail: np.ndarray = np.array(
        [[x, y, 19.2] for y in (148, 188) for x in range(-35, 500, 5)]
    )
    moved: np.ndarray = move(rail, pivot, rotation[None])[0]
    uv: np.ndarray = project(spec, moved).reshape(2, -1, 2)
    rows: list[np.ndarray] = []
    for path in uv:
        u, v = path[::-1].T
        check(np.all(np.diff(u) > 0) and u[0] < 32 and u[-1] > 612, "Unsupported head")
        rows.append(np.interp(COLUMNS, u, v))
    return np.array(rows)


def readings(root: Path, name: str, prior: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    indices: list[list[int]] = []
    errors: list[float] = []
    for row in lines(root / "results" / name / "measurements.jsonl"):
        for i, key in enumerate(("native", "decoded")):
            for c in row["diagnostic"][key]["rails"]:
                if c["state"] != "visible":
                    continue
                j: int = HEADS.index(c["head"])
                k: int = (c["U"] - 32) // 10
                check(
                    COLUMNS[k] == c["U"] and abs(prior[j, k] - c["expected_V"]) < 1e-8,
                    "Head projection",
                )
                indices.append([i, j, k])
                errors.append(c["signed_px"])
    return np.array(indices), np.array(errors)


def challenge(
    spec: Record,
    joints: np.ndarray,
    groups: Record,
    rows: tuple[np.ndarray, np.ndarray],
    prior: np.ndarray,
    kind: str,
    nonpositive: bool,
) -> Record:
    # No rail, decoded, or vehicle measurements select the exploratory mode.
    a, o, b = joints
    sample: np.ndarray = np.arange(-500, 1 if nonpositive else 501, dtype=float) / 100
    displacement: np.ndarray = bends(joints, sample, kind)
    rotations: np.ndarray = orientation(displacement, b)
    x: list[float] = groups["120"]["x_mm"]
    check(x == [32.0, 64.0, 352.0, 384.0], "Changed exposed sleeper set")
    xyz: np.ndarray = np.array([[s, 168, 12.8] for s in x])
    initial: np.ndarray = project(spec, xyz)
    check(
        np.max(np.abs(initial - np.asarray(groups["120"]["uv"]))) < 0.0001,
        "Sleeper projection",
    )
    shifted: np.ndarray = move(xyz, b, rotations)
    predicted: np.ndarray = (
        project(spec, shifted.reshape(-1, 3)).reshape(len(sample), 4, 2) - initial
    )
    observed: np.ndarray = np.array(groups["120"]["zncc"])[:, :2]
    norm: np.ndarray = np.linalg.norm(predicted - observed, axis=2)
    i: int = int(np.argmin(np.sum(norm**2, axis=1)))
    r: np.ndarray = rotations[i]
    motion: np.ndarray = displacement[i] - o
    delta: np.ndarray = grid(spec, b, r) - prior
    indices, raw = rows
    route, head, col = indices.T
    err: np.ndarray = raw - delta[head, col]
    metrics: Record = {}
    for group, mask in (
        ("all", route >= 0),
        ("native", route == 0),
        ("decoded", route == 1),
        ("near", head == 1),
        ("far", head == 0),
    ):
        v: np.ndarray = np.abs(err[mask])
        metrics[group] = {
            "n": len(v),
            "over_2": int(np.sum(v > 2)),
            "peak_px": float(v.max()),
        }
    check(
        abs(np.linalg.norm(b - displacement[i]) - 128) < 1e-9, "Straight changed length"
    )
    closure: float = float(np.linalg.norm(a - displacement[i]) - np.linalg.norm(a - o))
    if kind == "closed":
        check(abs(closure) < 1e-9, "Lost J77 closure")
    # Compare the two independent shapes at the hinge, where join integrity
    # would also need evidence. Nominal centre is relative, never clearance.
    ends: np.ndarray = np.array([[128.0, y, 19.2] for y in (148.0, 188.0)])
    gap: np.ndarray = (ends - b) @ (r - np.eye(3)).T
    red_team: Record = {}
    if kind == "closed" and not nonpositive:
        # Only after freezing the sleeper prediction, characterize ambiguity
        # on the already inspected heads. Never reuse this as validation.
        points: list[Record] = []
        for j, trial in enumerate(rotations):
            change: np.ndarray = grid(spec, b, trial) - prior
            worst: np.ndarray = np.abs(raw - change[head, col])
            points.append(
                {
                    "rise_mm": float(sample[j]),
                    "sleeper_peak_px": float(norm[j].max()),
                    "near_px": float(worst[head == 1].max()),
                    "far_px": float(worst[head == 0].max()),
                }
            )
        compatible: list[float] = [
            q["rise_mm"]
            for q in points
            if max(q["near_px"], q["far_px"], q["sleeper_peak_px"]) <= 2
        ]
        peak: float = min(max(q["near_px"], q["far_px"]) for q in points)
        red_team = {
            "diagnostic_only": True,
            "step_mm": 0.01,
            "best_heads_px": peak,
            "count": len(compatible),
            "rise_grid_mm": compatible,
            "sweep": points,
        }
    return {
        "sensitivity": red_team,
        "change_J0_mm": motion.tolist(),
        "angle_mrad": float(
            np.arccos(np.clip((np.trace(r) - 1) / 2, -1.0, 1.0)) * 1000
        ),
        "J77_chord_change_mm": closure,
        "J1_head_end_change_mm": float(np.linalg.norm(gap, axis=1).max()),
        "nominal_min_centre_mm": float(
            min(o[1], displacement[i, 1]) + spec["survey_from_track_mm"][1][3]
        ),
        "sleepers_peak_px": float(norm[i].max()),
        "other_sleeper_peak_px": {
            k: float(
                np.linalg.norm(
                    predicted[i] - np.array(groups[k]["zncc"])[:, :2], axis=1
                ).max()
            )
            for k in ("decoded-pos1", "120-unjoined")
        },
        "boundary": bool(i == 0 or (not nonpositive and i == len(sample) - 1)),
        "rail": metrics,
    }


def run(root: Path, archive: Path) -> Record:
    from history import world
    from oasis_perception.world.archive import replay

    manifest: bytes = (root / "SHA256SUMS").read_bytes()
    check(sha256(manifest).hexdigest() == SEAL, "Changed original session")
    pins: Record = {
        line[66:].removeprefix("./"): line[:64]
        for line in manifest.decode().splitlines()
    }
    sources: Record = {}
    for key in (
        "post/separation.json",
        "results/clear/measurements.jsonl",
        "results/pos1/measurements.jsonl",
        "results/pos1/candidate.json",
        "results/clear/candidate.json",
    ):
        value: str = sha256((root / key).read_bytes()).hexdigest()
        check(value == pins[key], "Missing sealed data " + key)
        sources[key] = value
    identity: Record = world(archive)
    _, entry = replay(archive / "world.db", identity["revision"])
    survey: np.ndarray = 1000 * np.asarray(entry["world"]["rail"]["rows"])[:, 1:4]
    check(
        np.allclose(survey[0], survey[78])
        and np.allclose(survey[[77, 0, 1], 2], 9.6)
        and np.allclose(survey[:2, :2], [[0, 168], [128, 168]]),
        "Unexpected Station joints",
    )
    joints: np.ndarray = survey[[77, 0, 1]]
    # Use sleeper plane as the diagnostic joint axis. The 9.6 mm survey
    # height is distinct. Apply one constant 3.2 mm datum offset here.
    joints[:, 2] += 3.2
    groups: Record = decode((root / "post/separation.json").read_bytes())
    spec: Record = decode((root / "results/pos1/candidate.json").read_bytes())
    check(
        sources["results/pos1/candidate.json"]
        == sources["results/clear/candidate.json"],
        "Mixed registrations",
    )
    prior: np.ndarray = grid(spec, joints[2], np.eye(3))
    _, empty = readings(root, "clear", prior)
    rows = readings(root, "pos1", prior)
    check(len(empty) == 10620 and len(rows[1]) == 3780, "Visibility changed")
    results: Record = {}
    for kind in ("lateral", "vertical", "closed"):
        results[kind] = challenge(spec, joints, groups, rows, prior, kind, False)
    results["closed_down"] = challenge(
        spec, joints, groups, rows, prior, "closed", True
    )
    return {
        "schema": "station.load-challenge/1",
        "source": sources,
        "manifest": SEAL,
        "survey": identity["survey"],
        "world": identity["revision"],
        "joints_77_0_1_mm": joints.tolist(),
        "original_clear_peak_px": float(np.max(abs(empty))),
        "original_occupied_peak_px": float(np.max(abs(rows[1]))),
        "original_occupied_over_2": int(np.sum(abs(rows[1]) > 2)),
        "groups": results,
        "exposure_design": excitation([0.0, 1.0], [0.0, 1.0], 1),
        "repeat_same_load": excitation([0.0, 1.0, 1.0], [0.0, 1.0, 2.0], 1),
        "alternating_example": excitation(
            [0.0, 1.0, 0.0, 1.0], [0.0, 1.0, 2.0, 3.0], 1
        ),
        "result": "hold",
        "release": False,
        "motion": False,
        "placements_saved": 0,
    }


if __name__ == "__main__":
    parser: argparse.ArgumentParser = argparse.ArgumentParser()
    parser.add_argument("output", type=Path)
    args: argparse.Namespace = parser.parse_args()
    data: Record = run(
        Path.home() / "Datasets/Train/Vision/20261231T065821Z-Station-stationary-v2",
        Path.home() / ".local/state/oasis/2L.17e/transfer/v1",
    )
    with args.output.open("x") as out:
        out.write(json.dumps(data, indent=2, allow_nan=False) + "\n")
