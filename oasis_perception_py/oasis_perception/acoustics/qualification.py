################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Summarize evidence and uncertainty from one ordinary experiment."""

from __future__ import annotations

import csv
import html
from pathlib import Path
from typing import Any

import numpy as np
from oasis_perception.acoustics.recording import NS
from oasis_perception.acoustics.shadow import MARGIN
from oasis_perception.acoustics.shadow import write_rows
from oasis_perception.acoustics.spectrum import FREQ
from oasis_perception.acoustics.telemetry import Row


def overhead(meta: Row) -> Row:
    seconds: float = meta["elapsed_s"]
    before: Row = meta["before"]
    after: Row = meta["after"]
    usb: list[int] = [
        after[k] - v for k, v in before.items() if k.endswith("urbnum") and k in after
    ]
    return {
        "elapsed_s": seconds,
        "cpu_percent_one_core": 100 * meta["cpu_s"] / seconds,
        "usb_requests": sum(usb) if usb else None,
        "archived_bytes_excluding_metadata": meta["storage_bytes"],
        "submitted_pcm_mbps": 8 * meta["published_bytes"] / seconds / 1e6,
        "publication_complete": meta["publisher"]
        and meta["published_bytes"] == 2 * meta["frames"]
        and not meta.get("publisher_error"),
        "host_network_bytes": {
            k: after[k] - v for k, v in before.items() if "net/" in k and k in after
        },
    }


def assessment(
    rows: list[Row],
    fits: list[Row],
    output: Path,
    zero: int,
    reason: str,
    spectra: np.ndarray,
) -> str:
    by_phase: list[Row] = []
    columns: dict[str, np.ndarray] = {"hz": FREQ}
    index: dict[int, int] = {r["stamp_ns"]: i for i, r in enumerate(rows)}
    for label in dict.fromkeys(
        [*(r["phase"] for r in rows), "Station pass-by", "load interruption candidate"]
    ):
        selected: list[Row] = [
            r
            for r in rows
            if r["phase"] == label
            or (label == "Station pass-by" and r["pass_by"])
            or (label == "load interruption candidate" and r["contact_candidate"])
        ]
        if not selected:
            continue
        clean = [index[r["stamp_ns"]] for r in selected if not r["clipped"]]
        if clean:
            columns[label] = np.median(spectra[clean], axis=0)
        by_phase.append(
            {
                "phase": label,
                "motors": selected[0]["motors"],
                "windows": len(selected),
                "first_s": round((selected[0]["stamp_ns"] - zero) / NS, 3),
                "median_rms_dbfs": round(
                    float(np.median([r["rms_dbfs"] for r in selected])), 1
                ),
                "median_pwm_over_idle_p95_db": round(
                    float(np.median([r["h1_over_idle_db"] for r in selected])), 1
                ),
                "pwm_sideband_windows": sum(
                    r["h1_side_hz"] is not None for r in selected
                ),
            }
        )
    write_rows(output / "phases.csv", by_phase)
    with (output / "phase-fingerprint.csv").open("w", newline="") as stream:
        writer: Any = csv.writer(stream)
        writer.writerow(columns)
        writer.writerows(zip(*columns.values()))
    table: str = "".join(
        "<tr>"
        + "".join(f"<td>{html.escape(str(v))}</td>" for v in r.values())
        + "</tr>"
        for r in by_phase
    )
    estimates: list[Row] = sorted(
        [r for r in fits if r["partial_r"] is not None],
        key=lambda r: -abs(r["partial_r"]),
    )
    results: str = "".join(
        f"<li>{r['feature']} · {r['target']} · {r['landmark']} · {r['controls']} · r {r['partial_r']:+.2f} across {r['windows']} windows</li>"
        for r in estimates[:4]
    )
    stationary: list[Row] = [
        r for r in rows if r["phase"] == "loaded stationary candidate"
    ]
    interrupted: list[Row] = [r for r in rows if r["contact_candidate"]]
    quiet: int = sum(r["h1_over_idle_db"] < MARGIN for r in interrupted)
    tones: int = sum(r["independent_hz"] is not None for r in stationary)
    return f"""<h2>Shadow observations</h2>
<p>Recorded stop reason · {html.escape(reason or 'unavailable')}. The columns count overlapping 128 ms windows. Pass-by and interruption flags can overlap motion phases.</p>
<div style="overflow:auto"><table style="width:100%;text-align:left"><thead><tr><th>Observation</th><th>Motors</th><th>Windows</th><th>First (s)</th><th>RMS (dBFS)</th><th>PWM vs idle p95 (dB)</th><th>Sideband pairs</th></tr></thead><tbody>{table}</tbody></table></div>
<p>{len(interrupted)} powered windows showed a change back toward idle current. Of these, {quiet} lacked clear PWM excess. Persistent idle-like current from the start gives no evidence that a load was established. A later drop could reflect a loss of pickup. Inspect both meters and original voltage around the transition.</p>
<p>{len(stationary)} loaded low-motion windows included {tones} with a non-PWM peak above the idle threshold. Rotation-like tones without car travel could suggest slip. Wheel rotation needs independent observation. Limited torque and binding can both produce load with little movement.</p>
<h2>Velocity after adjusting for voltage</h2><ul>{results or '<li>Insufficient independent variation or camera coverage.</li>'}</ul>
<p>Exploratory associations only. Position is a proxy for changing distance. The 10 cm table reference cannot correct for vibration or changing orientation. Check persistent tones against the idle distribution and repeat trials before assigning a motor fault.</p>
<p><a href="shadow.csv">All windows</a> · <a href="phase-fingerprint.csv">Motor fingerprint</a> · <a href="velocity.csv">Adjusted correlations</a> · <a href="idle-range.csv">Idle distribution</a> · <a href="overhead.json">Recorder cost</a></p>"""
