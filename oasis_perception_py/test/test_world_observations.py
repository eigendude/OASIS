################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Local observers retain full original evidence without a network graph."""

from __future__ import annotations

import json
import sqlite3
import zlib
from collections.abc import Iterator
from dataclasses import replace
from hashlib import sha256
from pathlib import Path

import pytest
from oasis_perception.world.archive import Record
from oasis_perception.world.archive import digest
from oasis_perception.world.archive import encode
from oasis_perception.world.evidence import Evidence
from oasis_perception.world.observations import Calibration
from oasis_perception.world.observations import Noise
from oasis_perception.world.observations import StationObserver
from oasis_perception.world.observations import Weights
from oasis_perception.world.retention import History
from oasis_perception.world.runtime import authority
from oasis_perception.world.survey import load
from oasis_perception.world.travel import Provenance
from test_world_flow import NS
from test_world_flow import anchor
from test_world_flow import pair
from test_world_flow import stamp
from test_world_recovery import tracker


@pytest.fixture(scope="module")
def runtime(tmp_path_factory: pytest.TempPathFactory) -> Iterator[Evidence]:
    file = (
        Path(__file__).resolve().parents[2] / "oasis_visualization/config/train.yml.gz"
    )
    with authority(
        tmp_path_factory.mktemp("observation") / "world.db", load(file)
    ) as owner:
        yield Evidence(owner, NS - 1)


def test_compact_and_restart(tmp_path: Path, runtime: Evidence) -> None:
    f = tracker(runtime)
    t = stamp(1).stamp_ns
    with History(tmp_path, max_entries=3, max_bytes=1000000) as store:
        assert store.query(f, NS) is None
        f.insert(anchor(0), NS)
        assert store.query(f, NS) is None
        proof = Provenance(encode({"locator": "original", "time": t}))
        for r in [pair(0), anchor(1)]:
            f.insert(replace(r, provenance=proof), t)
        view = store.query(f, t + 1)
        assert view and view["absolute_covariance"] is None and view["prediction"]
        assert view["observed_ns"] == t and view["query_ns"] == t + 1
        assert view["current_observation"] is False
        assert "fusion" not in view and "covariance" not in view
        ref = view["evidence_sha256"]
        full = store.load(ref)
        assert encode(full) == encode(f.query(t + 1) or {})
        assert sha256(encode(full)).hexdigest() == ref
        assert view["conditional_covariance"] == full["covariance"]
        assert full["fusion"]["source_evidence_utf8"] == {
            proof.digest: proof.payload.decode()
        }
        assert (
            sum(
                r.get("source_sha256") == proof.digest
                for r in full["fusion"]["observations"]
            )
            == 2
        )
        assert len(encode(view)) < len(encode(full)) / 5
        full["state"][0] = 0
        assert store.query(f, t + 1) == view and store.usage()[0] == 1
        f.cut("station")
        assert store.query(f, t + 2) is None
    with History(tmp_path, max_entries=3, max_bytes=1000000) as again:
        assert again.load(ref)["state"] == view["state"]
        assert again.query(tracker(runtime), t + 3) is None


def test_fifo_and_corruption(tmp_path: Path) -> None:
    with History(tmp_path, max_entries=2, max_bytes=2000) as store:
        a = store.save({"n": 1})
        b = store.save({"n": 2})
        assert store.save({"n": 1}) == a
        c = store.save({"n": 3})
        with pytest.raises(KeyError):
            store.load(a)
        assert store.load(c) == {"n": 3} and store.load(b) == {"n": 2}
        with sqlite3.connect(store.path) as db:
            db.execute(
                "UPDATE snapshots SET payload=? WHERE digest=?",
                (zlib.compress(b"{}"), b),
            )
        with pytest.raises(ValueError):
            store.load(b)
        with pytest.raises(ValueError):
            store.save({"n": 2})
        with pytest.raises(ValueError):
            store.save({"n": list(range(5000))})
        assert store.load(c) == {"n": 3}
    with History(tmp_path, max_entries=3, max_bytes=20) as again:
        assert again.usage()[0] == 1 and again.load(c) == {"n": 3}
        again.save({"n": 4})
        assert again.usage()[1] <= 20
        with pytest.raises(KeyError):
            again.load(c)


def original(runtime: Evidence) -> Record:
    # Minimal post-validation view, independent of the transport test suite.
    return {
        "source": "station",
        "kind": "station",
        "boot": "b" * 32,
        "survey": runtime.owner.survey,
        "shared_unresolved": ["lens distortion", "clock residual"],
        "factor_kind": "delete-one sensitivity",
        "placement_id": "shared",
        "generation": 1,
    }


def packet(basis: Record, i: int) -> Record:
    def point(j: int) -> Record:
        e = stamp(j)
        return {
            "header_ns": e.stamp_ns,
            "sensor_ns": e.sensor_ns,
            "sequence": j,
            "exposure_us": 4000,
            "expires_ns": e.stamp_ns + 100000000,
            "panel": {"contact_m": 0.4 + 0.02 * j},
        }

    return {
        "schema": "oasis.station.native/1",
        "basis": basis,
        "motion_authority": False,
        "valid": True,
        "to": point(i),
        "from": point(i - 1) if i else None,
        "motion": (
            {
                "axis": "contact+s",
                "displacement_m": 0.02,
                "velocity_mps": 0.4,
                "conditional_scale_matrix": [1.0, 20.0, 20.0, 400.0],
            }
            if i
            else None
        ),
    }


def receipt(view: Record) -> Record:
    t = view["to"]["header_ns"]
    return {
        "packet": encode(view),
        "sha256": digest(view),
        "received_ns": t,
        "used_ns": t,
    }


def model(basis: Record) -> Calibration:
    return Calibration(digest(basis), "a" * 64, "b" * 64, NS, 5 * NS)


def weights(view: Record, c: Calibration) -> Weights:
    key = "pixels/" + digest(view["to"])
    contact = Noise(
        {key: (0.001,), "rail": (0.004,)}, {"survey": 0.003}, frozenset(["yaw"])
    )
    flow = None
    if view["motion"] and c.displacement_sha256:
        flow = Noise(
            {
                "pixels/" + digest(view["from"]): (-0.0003,),
                key: (0.0003,),
                "pair/" + key: (0.0005,),
            },
            {},
            frozenset(["blur"]),
        )
    return Weights(
        digest(view), c, {"clock": (0.0001,)}, frozenset(["timing"]), contact, flow
    )


@pytest.mark.parametrize("mode", ["diagnostic", "contacts", "joint"])
def test_native_qualification(tmp_path: Path, runtime: Evidence, mode: str) -> None:
    b = original(runtime)
    c = model(b) if mode != "diagnostic" else None
    if c and mode == "contacts":
        c = replace(c, displacement_sha256=None)
    f = tracker(runtime)
    with History(tmp_path, max_entries=2, max_bytes=1000000) as h:
        adapter = StationObserver(f, h, b, offset_m=0.0, calibration=c)
        for i in range(3):
            v = packet(b, i)
            now = stamp(i).stamp_ns
            status = adapter.accept(
                receipt(v), v, now, weights=weights(v, c) if c else None
            )
            assert status and status["absolute_covariance"] is None
            assert status["diagnostic_flow"] == (i > 0 and mode != "joint")
            assert status["displacement_inserted"] == (i > 0 and mode == "joint")
            assert (
                h.load(status["evidence_sha256"])["packet_utf8"] == encode(v).decode()
            )
        summary = h.query(f, now)
        if not c:
            assert not f.window.rows and summary is None
            return
        assert summary and summary["state"] == pytest.approx([0.44, 0.4])
        assert summary["absolute_covariance"] is None
        assert "lens distortion" in summary["unresolved"]
        full = h.load(summary["evidence_sha256"])
        obs = full["fusion"]["observations"]
        assert len(obs) == (5 if mode == "joint" else 3)
        sources = full["fusion"]["source_evidence_utf8"]
        assert len(sources) == 3
        for r in obs:
            raw = sources[r["source_sha256"]]
            assert digest(json.loads(raw)) == r["source_sha256"]
        assert f.query(now + 100000000) is None


@pytest.mark.parametrize(
    "error",
    [
        "altered",
        "survey",
        "epoch",
        "packet",
        "model",
        "deadline",
        "previous",
        "duplicate",
        "withdraw",
        "uncalibrated",
        "failure",
    ],
)
def test_failure_only_cuts_station(
    tmp_path: Path, runtime: Evidence, error: str
) -> None:
    f = tracker(runtime)
    b = original(runtime)
    c = model(b)
    if error == "uncalibrated":
        c = replace(c, displacement_sha256=None)
    with History(tmp_path, max_entries=4, max_bytes=1000000) as h:
        adapter = StationObserver(f, h, b, offset_m=0.0, calibration=c)
        first = packet(b, 0)
        f.insert(anchor(0, "hallway"), NS)
        adapter.accept(receipt(first), first, NS, weights=weights(first, c))
        t = stamp(1).stamp_ns
        v = packet(b, 1)
        if error == "duplicate":
            v = first
        if error == "survey":
            v["basis"] = b | {"survey": "foreign"}
        if error == "epoch":
            v["basis"] = b | {"generation": 2}
        if error == "previous":
            v["from"]["sequence"] = 4
        if error == "deadline":
            t = first["to"]["expires_ns"]
        response = receipt(v)
        w = weights(v, c)
        if error == "altered":
            response["packet"] += b" "
        if error == "model":
            w = replace(w, calibration=replace(c, contact_sha256="d" * 64))
        if error == "packet":
            w = replace(w, packet_sha256="9" * 64)
        if error == "uncalibrated":
            w = replace(w, displacement=weights(v, model(b)).displacement)
        if error == "failure":
            h.max_bytes = 1
        if error == "withdraw":
            assert adapter.accept(None, None, t) is None
            assert adapter.last_withdrawal
            assert h.load(adapter.last_withdrawal)["last_terminal"] == digest(
                first["to"]
            )
        else:
            with pytest.raises(ValueError):
                adapter.accept(response, v, t, weights=w)
        s = f.solve(t)
        assert s and s.rows == (anchor(0, "hallway"),)
        assert f.query(t) is None


def test_recovery_skips_missing_predecessor(tmp_path: Path, runtime: Evidence) -> None:
    f = tracker(runtime)
    b = original(runtime)
    c = model(b)
    with History(tmp_path, max_entries=5, max_bytes=1000000) as h:
        with pytest.raises(ValueError):
            StationObserver(f, h, b | {"kind": "synthetic"}, offset_m=0.0)
        with pytest.raises(ValueError):
            StationObserver(f, h, b | {"boot": None}, offset_m=0.0)
        owner = StationObserver(f, h, b, offset_m=0.0, calibration=c)
        for i in range(5):
            t = stamp(i).stamp_ns
            if i == 2:
                owner.accept(None, None, t)
                assert h.query(f, t) is None
                continue
            v = packet(b, i)
            answer = owner.accept(receipt(v), v, t, weights=weights(v, c))
            assert answer and answer["displacement_inserted"] == (i in (1, 4))
            assert bool(h.query(f, t)) == (i in (1, 4))
