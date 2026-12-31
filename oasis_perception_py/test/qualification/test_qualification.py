################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Adversarial tests. Synthetic certificates never enter the Station archive."""

from __future__ import annotations

import sqlite3
from contextlib import closing
from copy import deepcopy
from pathlib import Path
from typing import Any

import numpy as np
import pytest
from compatibility import record
from compatibility import verify
from oasis_perception.qualification.codec import Record
from oasis_perception.qualification.codec import decode
from oasis_perception.qualification.codec import digest
from oasis_perception.qualification.codec import encode
from oasis_perception.qualification.continuity import impacted
from oasis_perception.qualification.continuity import opportunities
from oasis_perception.qualification.design import SITES
from oasis_perception.qualification.design import basis
from oasis_perception.qualification.design import design
from oasis_perception.qualification.design import verify_plan
from oasis_perception.qualification.geometry import transfer
from oasis_perception.qualification.invalidation import Barrier
from oasis_perception.qualification.ledger import GENESIS
from oasis_perception.qualification.ledger import Ledger
from oasis_perception.qualification.review import SHAPE
from oasis_perception.qualification.review import bind
from oasis_perception.qualification.review import decision
from synthetic import observation
from synthetic import samples


POSITIVE: set[str] = {"automatic", "railway", "camera", "combined"}


def assess(base: Record, fresh: Record) -> Record:
    result: Record = decision(base, fresh, 201, 1, "now")
    assert result["release"] is result["motion"] is False
    assert result["dynamic"] == "expired"
    return result


@pytest.mark.parametrize(
    "x,y,action",
    [
        (0.0, 0.0, "automatic"),
        (8.0, 0.0, "camera"),
        (0.0, 4.0, "railway"),
        (-9.0, 3.0, "combined"),
    ],
)
def test_rigid(x: float, y: float, action: str) -> None:
    b, f = samples(x, y)
    out: Record = assess(b, f)
    assert out["action"] == action and out["verified"] == list(SITES)
    assert out["until_ns"] == 400 and "physical" not in out["affected"]
    assert out["registration"] != b["binding"]
    before: Record = transfer(b["spec"], 144)
    after: Record = transfer(f["spec"], 144)
    assert before["box_mm"] == after["box_mm"] and not after["fresh"]
    assert (before["uv"] == after["uv"]) == (action == "automatic")


@pytest.mark.parametrize(
    "path,value",
    [
        ("unknown", ["sag"]),
        ("continuity", False),
        ("withdrawn", True),
        ("clock", "boot"),
        ("absolute_center_mm", [167, 169]),
        ("absolute_center_mm", [150, 167]),
        ("absolute_center_mm", None),
        ("from_ns", 0),
        ("observed_ns", 202),
        ("until_ns", 201),
        ("ids.survey", "bc58"),
        ("ids.epoch", "old"),
        ("ids.world", "other"),
        ("ids.bridge", "wrong"),
        ("ids.turn", "wrong"),
        ("ids.crop", "shift"),
        ("ids.lens", "new"),
        ("ids.pose", "fake"),
        ("ids.configuration", "unreviewed"),
        ("qualification", "wrong"),
        ("spec.camera_from_T0_mm", np.eye(4).tolist()),
        ("spec.D", [0.01, 0.0, 0.0, 0.0, 0.0]),
        ("spec.K", np.eye(3).tolist()),
        ("proposal.exposures", ["original/120"]),
        ("clear.stamps_ns", list(range(45))),
        ("clear.decoded_clear", False),
        ("clear.minimum_bilateral", 10),
        ("occupied.rejected", 1),
        ("occupied.pairs", 44),
        ("occupied.direct_both", 44),
        ("occupied.decoded.wall.median", 0.81),
        ("occupied.native.wall.contrast", 19),
        ("occupied.native.missing", [[1, 32]]),
        ("occupied.native.mask.known", False),
        ("occupied.native.supports", [32, 48, 64]),
        ("occupied.decoded.worst_px", 2.00001),
        ("occupied.native.valid", False),
        ("cells.160.source", "controller"),
        ("cells.160.source", "flow"),
        ("cells.144.source", "posterior"),
        ("cells.144.source", "reprojected"),
        ("cells.144.witness_pixels", ["144/stripe"]),
        ("cells.144.witness_pixels", ["tie fit"]),
        ("cells.144.unknown", ["registration"]),
        ("cells.144.effects_mm.common", [0.4, -0.4]),
        ("cells.144.observed_mm", [-11.0, 94.0]),
        ("cells.144.effects_mm", {}),
        ("cells.return.source_key", "wrong"),
        ("cells.208.direct_mm", float("nan")),
        ("held.near.pixels", ["tie fit", "a", "b"]),
        ("held.far.uv", [[2.0, 2.0]] * 3),
        ("held.print.uv", [[0.0, 0.0]] * 3),
        ("held.sleepers.pixels", ["far0", "b", "a"]),
        ("modes_mm.scale", [0.5, 1.0]),
        ("modes_mm", {}),
    ],
)
def test_adversary(path: str, value: Any) -> None:
    b, f = samples(2.0, 0.8)
    target: Record = f
    parts: list[str] = path.split(".")
    for name in parts[:-1]:
        target = target[name]
    target[parts[-1]] = value
    if path.startswith("ids."):
        f["binding"] = bind(f)
    out: Record = assess(b, f)
    assert out["action"] not in POSITIVE and out["reason"]


@pytest.mark.parametrize("key", SHAPE)
def test_shape(key: str) -> None:
    b, f = samples()
    f["delta"][key] = [-0.101, 0.0]
    assert key in assess(b, f)["reason"]


def test_software_and_identity() -> None:
    b, f = samples()
    f["ids"]["binary"] = "replacement"
    f["binding"] = bind(f)
    for row in [
        f["clear"],
        f["occupied"],
        f["proposal"],
        f["confirmation"],
        *f["cells"].values(),
    ]:
        row["binding"] = f["binding"]
    f["equivalence"] = digest(
        {"before": b["binding"], "after": f["binding"], "cases": b["regressions"]}
    )
    assert assess(b, f)["action"] == "hold"
    b["reviewed_upgrades"].append(f["equivalence"])
    f["qualification"] = digest(b)
    assert assess(b, f)["action"] == "automatic"
    f["ids"]["wheelbase"] = "modified"
    f["binding"] = bind(f)
    assert assess(b, f)["action"] == "full"


def test_reuse_and_partial_support() -> None:
    b, f = samples()
    f["cells"].pop("176")
    out: Record = assess(b, f)
    assert out["action"] == "observe" and "176" not in out["verified"]
    assert "support_mm" not in out
    f["occupied"]["exposures"][0] = f["confirmation"]["exposures"][0]
    assert "Reused" in assess(b, f)["reason"]
    b["accepted"] = False
    assert assess(b, f)["action"] == "hold"


def test_minimum() -> None:
    b, f = samples()
    for n, key in enumerate(("bias", "scale", "bow", "return"), 1):
        f["modes_mm"][key] = None
        out: Record = assess(b, f)
        assert out["action"] == ("one" if n == 1 else "subset")
        assert len(out["sites"]) == n
    f["eligible"] = ["120", "128", "144", "160", "208"]
    assert assess(b, f)["action"] == "hold"


def test_shared_modes() -> None:
    common: np.ndarray = np.ones((8, 1))
    assert design(["bias"], common, 0.9, 20.0)["action"] == "hold"
    assert (
        design(["bias", "scale"], common, 2.0, 3.0, ("120", "128"))["action"] == "hold"
    )
    assert (
        design(["bias", "scale"], common, 2.0, 20.0, ("144", "return"))["action"]
        == "hold"
    )
    assert design(["local_" + s for s in SITES], common, 2.0, 20.0)["action"] == "full"
    assert (
        len(design(["bias", "scale"], common, 2.0, 20.0, redundant=True)["sites"]) == 3
    )
    with pytest.raises(ValueError):
        basis(["bias", "bias"])


def test_ledger(tmp_path: Path) -> None:
    b, f = samples(1.0, 1.0)
    path: Path = tmp_path / "sidecar.db"
    data: Ledger = Ledger(path)
    head: str = GENESIS
    keys: list[str] = []
    for site in SITES:
        head = data.append(head, "observation", observation(site), [])
        keys.append(head)
    certificate: str = data.append(head, "certificate", b, keys)
    verified: str = data.append(certificate, "verification", f, [certificate])
    assert data.evaluate(verified, 201, 1, "now")["action"] == "combined"
    assert data.evaluate(verified, 400, 1, "now")["action"] == "hold"
    restored: Ledger = Ledger(path)
    assert restored.evaluate(verified, 210, 202, "now")["action"] == "hold"
    with pytest.raises(ValueError):
        restored.append(certificate, "diagnostic", {"x": 1}, [])
    rolled: str = restored.append(
        verified, "rollback", {"reason": "review"}, [certificate]
    )
    assert restored.evaluate(rolled, 210, 1, "now")["action"] == "hold"
    end: str = restored.append(rolled, "revoke", {"reason": "corruption"}, [keys[0]])
    rows, revoked = restored.read(end)
    assert {verified, certificate, rolled} <= revoked and rows[verified]["value"] == f
    with pytest.raises(ValueError):
        restored.append(end, "verification", f, [certificate])
    with closing(sqlite3.connect(path)) as db, db:
        db.execute("delete from events where id=?", (keys[2],))
    assert restored.evaluate(end, 210, 1, "now")["action"] == "hold"


def test_no_circular_learning() -> None:
    def item(i: int) -> Record:
        return {
            "origin": "raw",
            "kind": "independent_view",
            "pixels": [str(i)],
            "witness_pixels": ["side/" + str(i)],
            "ns": i,
            "until_ns": 20,
            "registration": "a",
            "valid": True,
            "phase": "crossing",
            "attended": True,
            "effects": {"bias": [1.0]},
            "unknown": ["alignment"],
            "rear_mm": [44, 45] if i % 2 else [34, 35],
        }

    r: Record = opportunities(
        [
            item(1),
            item(2),
            item(3),
            item(3),
            dict(item(4), origin="posterior"),
            dict(item(5), kind="flow"),
            dict(item(6), kind="decoded"),
        ]
    )
    assert not r["qualification"] and len(r["crossings"]) == 2
    assert len(r["rejected"]) == len(r["diagnostics"]) == 2
    a: Record = samples()[1]
    b: Record = samples(1.0, 2.0)[1]
    assert len(impacted([a, b], a["ids"]["survey"])) == 2
    assert len(impacted([a, b], a["ids"]["placement_id"])) == 1
    assert not impacted([deepcopy(b)], "unrelated")


def test_lossless_input() -> None:
    for raw in (b'{"id":1,"id":2}', b'{"id":NaN}', b'{"id":1e999}'):
        with pytest.raises(ValueError):
            decode(raw)


def test_targeted_verification() -> None:
    factors: np.ndarray = np.column_stack((np.eye(8) * 0.1, np.full(8, 0.2)))
    plan: Record = design(["bias", "scale"], factors, 0.5, 4.0)
    ok: Record = verify_plan(plan, {"120": 0.1, "208": -0.05}, factors, 0.5)
    assert ok["consistent"] and ok["within_budget"]
    assert not verify_plan(plan, {"120": 0.3, "208": 0.1}, factors, 0.5)[
        "within_budget"
    ]
    redundant: Record = design(["bias"], factors, 0.5, 4.0, redundant=True)
    conflict: dict[str, float] = dict(zip(redundant["sites"], [1.0, -1.0]))
    assert not verify_plan(redundant, conflict, factors, 3.0)["consistent"]
    with pytest.raises(ValueError):
        verify_plan(plan, {"120": 0.0}, factors, 0.5)


@pytest.mark.parametrize("path,value", [("160", 42.0), ("176", 38.0)])
def test_strict_side(path: str, value: float) -> None:
    b, f = samples()
    b["original_checker"]["sites"][path]["interval_mm"] = [value, value]
    f["qualification"] = digest(b)
    assert assess(b, f)["action"] == "hold"


def test_release_separation() -> None:
    b, f = samples()
    f["ids"]["assembly"] = "updated"
    assert bind(f) == f["binding"]
    assert assess(b, f)["action"] == "automatic"
    f["ids"]["epoch"] = "other"
    assert assess(b, f)["action"] == "hold"


def test_interrupted_write_and_lost_external_file(tmp_path: Path) -> None:
    from hashlib import sha256

    file: Path = tmp_path / "observations"
    file.write_bytes(b"original")
    log: Ledger = Ledger(tmp_path / "evidence.sqlite")
    event: Record = {"files": {file.name: sha256(file.read_bytes()).hexdigest()}}
    head: str = log.append(GENESIS, "observation", event, [])
    with closing(sqlite3.connect(log.path)) as db:
        db.execute("BEGIN IMMEDIATE")
        db.execute("DELETE FROM events")
        # Uncommitted writer exits
    assert log.audit(head, tmp_path) == 1
    file.write_bytes(b"changed")
    with pytest.raises(ValueError):
        log.audit(head, tmp_path)
    file.unlink()
    with pytest.raises(FileNotFoundError):
        log.audit(head, tmp_path)


def test_compatibility() -> None:
    verify(decode(encode(record())))


def test_invalidation_barrier() -> None:
    data: Record = record()
    r: Record = assess(data["certificate"], data["inputs"]["reuse"])
    b: Record = data["binding"]
    gate: Barrier = Barrier(b, r, data["links"])
    cut: Record = data["events"][0]
    stale: Record = deepcopy(cut)
    stale["body"]["binding"]["epoch"] = "previous"
    stale["event"] = digest(stale["body"])
    assert gate.consume(stale, 202, lambda event: False)["status"] == "stale"
    assert gate.eligible(202, "test_ns", r["registration"])

    def remove(body: Record) -> bool:
        assert not gate.eligible(203, "test_ns", r["registration"])
        return body["evidence"] == ["e1", "e2"]

    ack: Record = gate.consume(cut, 203, remove)
    assert gate.consume(cut, 204, lambda event: False) == ack
    assert gate.eligible(399, "test_ns", r["registration"])
    assert not gate.eligible(400, "test_ns", r["registration"])
    assert not gate.eligible(399, "test_ns", r["registration"])


@pytest.mark.parametrize(
    "fault",
    ["gap", "partial", "digest", "scope", "nack", "conflict", "wrong_clock", "history"],
)
def test_invalidation_conflict(fault: str) -> None:
    data: Record = record()
    r: Record = assess(data["certificate"], data["inputs"]["reuse"])
    gate: Barrier = Barrier(data["binding"], r, data["links"])
    cut: Record = data["events"][0]
    body: Record = cut["body"]
    if fault == "gap":
        body["sequence"] = 2
    if fault == "partial":
        body["evidence"].pop()
    if fault == "scope":
        body["scope"] = "camera"
    if fault == "conflict":
        gate.consume(cut, 202, lambda _: True)
        body["decision"] = "other"
    if fault == "wrong_clock":
        body["binding"]["review_clock"] = "other"
    if fault == "history":
        cut = data["events"][2]
        cut["body"]["sequence"] = 1
        cut["event"] = digest(cut["body"])
        gate.consume(cut, 205, lambda _: True)
    else:
        cut["event"] = "malformed" if fault == "digest" else digest(body)
        with pytest.raises(ValueError):
            gate.consume(cut, 203, lambda _: fault != "nack")
    assert not gate.eligible(210, "test_ns", r["registration"])


def test_owner_applies_withdrawal(tmp_path: Path) -> None:
    """Real owner cuts and retraction with the owner's synthetic flow rows."""
    import runpy

    pytest.importorskip("cv2")
    from compatibility import route
    from oasis_perception.qualification.invalidation import event
    from oasis_perception.world.evidence import Evidence
    from oasis_perception.world.factors import Estimate
    from oasis_perception.world.runtime import authority
    from oasis_perception.world.survey import load

    tests: Path = Path(__file__).resolve().parents[1]
    examples: Record = runpy.run_path(str(tests / "test_world_flow.py"))
    anchor, pair, stamp = (examples[n] for n in ("anchor", "pair", "stamp"))
    t: int = examples["NS"]
    now: int = t + 110000000
    spec = load(tests.parents[1] / "oasis_visualization/config/train.yml.gz")
    with authority(tmp_path / "fixture.db", spec) as owner:
        base, fresh = samples()
        for item in (base, fresh):
            item["ids"]["world"] = owner.revision
            item["until_ns"] = 2 * t
        fresh["ids"]["epoch"] = stamp(1).epoch
        base["binding"] = bind(base)
        fresh["binding"] = bind(fresh)
        fresh["qualification"] = digest(base)
        for block in ("proposal", "confirmation", "clear", "occupied"):
            fresh[block]["binding"] = fresh["binding"]
        for cell in fresh["cells"].values():
            cell["binding"] = fresh["binding"]
        review: Record = decision(base, fresh, t, 1, stamp(1).epoch)
        assert review["action"] == "automatic"
        binding, _ = route(review)
        clock: str = binding["review_clock"]
        active: str = binding["registration"]
        tracker = Evidence(owner, t - 1).fusion(
            examples["POLICY"], binding["association"], Estimate(np.array([0.16]))
        )
        tracker.bind(
            binding["camera"],
            binding["epoch"],
            survey=owner.survey,
            confirmed_ns=t,
            until_ns=2 * t,
            now=t,
        )
        for reading in (anchor(0), anchor(1), anchor(2), pair(0), pair(1)):
            assert tracker.insert(reading, now)
        keys: list[str] = [stamp(i).pixels for i in range(3)]
        mount: str = fresh["ids"]["mount_revision"]
        gate: Barrier = Barrier(
            binding, review, {keys[1]: ("endpoint", [keys[1]]), mount: ("camera", keys)}
        )
        assert gate.eligible(now, clock, active) and tracker.query(now) is not None

        def apply(body: Record) -> bool:
            assert not gate.eligible(now, clock, active)
            if body["scope"] == "endpoint":
                assert body["evidence"] == [stamp(1).pixels]
                tracker.retract(stamp(1), now)
            else:
                assert body["scope"] == "camera"
                tracker.cut(body["binding"]["camera"])
            return True

        for seq, (dependency, scope, evidence) in enumerate(
            ((keys[1], "endpoint", [keys[1]]), (mount, "camera", keys)), 1
        ):
            withdrawal: Record = event(
                binding,
                seq,
                digest({"withdraw": dependency}),
                dependency,
                scope,
                evidence,
                now,
            )
            ack: Record = gate.consume(decode(encode(withdrawal)), now, apply)
            assert ack["status"] == "applied"
            if seq == 1:
                assert gate.eligible(now, clock, active)
                remaining = tracker.solve(now)
                assert remaining is not None and len(remaining.rows) == 2
                with pytest.raises(ValueError):
                    tracker.insert(pair(0), now)
        assert not gate.eligible(now, clock, active)
        assert tracker.query(now) is None
        with pytest.raises(ValueError):
            tracker.bind(
                binding["camera"],
                binding["epoch"],
                survey=owner.survey,
                confirmed_ns=now,
                until_ns=2 * t,
                now=now,
            )
