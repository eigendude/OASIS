################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Reference comparisons on signed factors and complete retained histories."""

from __future__ import annotations

import sqlite3
import threading
import time
from collections.abc import Iterator
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest
from oasis_perception.world.accelerated import supported
from oasis_perception.world.accelerated import terminal
from oasis_perception.world.archive import encode
from oasis_perception.world.blocks import Builder
from oasis_perception.world.blocks import Frame
from oasis_perception.world.evidence import Evidence
from oasis_perception.world.fusion import Fusion
from oasis_perception.world.journal import Journal
from oasis_perception.world.runtime import authority
from oasis_perception.world.smoothing import Conflict
from oasis_perception.world.smoothing import fit
from oasis_perception.world.stream import Stream
from oasis_perception.world.survey import load
from oasis_perception.world.travel import Provenance
from oasis_perception.world.travel import Reading
from test_world_flow import NS
from test_world_flow import POLICY
from test_world_flow import anchor
from test_world_flow import pair
from test_world_flow import stamp
from test_world_recovery import tracker


@pytest.mark.parametrize("seed", range(6))
def test_dense_equivalence(seed: int) -> None:
    rng = np.random.default_rng(seed)
    rows: list[Reading] = []
    for i in range(18):
        x: float = 0.4 + 0.02 * i + rng.normal() * 0.0003
        rows.extend([anchor(i, x=x), anchor(i, "hallway", x + 0.0002)])
        if i:
            rows.append(pair(i - 1, ds=0.02 + rng.normal() * 0.0002))
    rng.shuffle(rows)
    policy = replace(POLICY, max_rows=64)
    a = fit(rows, policy)
    b = supported(rows, policy)
    assert a.times == b.times and a.rows == b.rows and a.rank == b.rank
    assert a.nis == pytest.approx(b.nis, rel=1e-9)
    np.testing.assert_allclose(a.weights, b.weights, atol=1e-10)
    np.testing.assert_allclose(a.joint.mean, b.joint.mean, atol=1e-12)
    for key, block in a.joint.factors.items():
        np.testing.assert_allclose(block, b.joint.factors[key], atol=1e-12)
    np.testing.assert_allclose(
        a.joint.cross(a.joint), b.joint.cross(b.joint), atol=1e-13
    )
    t = b.observed_ns + 10000000
    state, gain = terminal(b, t)
    future = a.predict(t)
    expected = future.state(t)
    np.testing.assert_allclose(gain, future.weights[-2:], atol=1e-10)
    np.testing.assert_allclose(state.cross(state), expected.cross(expected), atol=1e-13)
    assert (
        state.cross(state)[0, 0]
        > b.state(b.observed_ns).cross(b.state(b.observed_ns))[0, 0]
    )


def test_exact_and_singular_clocks() -> None:
    rows: list[Reading] = [anchor(i) for i in range(4)]
    for i, r in enumerate(rows.copy()):
        h = anchor(i, "hallway")
        rows.append(replace(h, factors={h.end.pixels: (0.0,), **r.factors}))
    a = fit(rows, POLICY)
    b = supported(rows, POLICY)
    assert b.rank == a.rank < len(rows) - 2
    np.testing.assert_array_equal(a.weights, b.weights)
    rows[-1] = replace(rows[-1], metres=1.1)
    for solve in (supported, fit):
        with pytest.raises(Conflict):
            solve(rows, POLICY)


@pytest.fixture(scope="module")
def survey_world(tmp_path_factory: pytest.TempPathFactory) -> Iterator[Evidence]:
    spec = load(
        Path(__file__).resolve().parents[2] / "oasis_visualization/config/train.yml.gz"
    )
    with authority(tmp_path_factory.mktemp("world") / "world.db", spec) as owner:
        yield Evidence(owner, NS - 1)


def acquired(runtime: Evidence) -> Fusion:
    f = tracker(runtime)
    evidence = Provenance(b'{"sensor_ns":1800000000000000001,"original":true}')
    f.insert(replace(anchor(0), provenance=evidence), NS)
    f.insert(replace(pair(0), provenance=evidence), stamp(1).stamp_ns)
    return f


@pytest.mark.parametrize("level", [0, 1, 6])
def test_delta_checkpoint(tmp_path: Path, survey_world: Evidence, level: int) -> None:
    f = acquired(survey_world)
    now = stamp(1).stamp_ns
    with Journal(tmp_path, max_entries=2, max_bytes=1000000) as db:
        db.builder = Builder(level)
        full = f.query(now)
        assert full
        reply = db.query(f, now)
        assert reply and reply["schema"] == "oasis.world.query/2"
        key = reply["evidence_sha256"]
        assert encode(db.load(key)) == encode(full)
        assert db.query(f, now) == reply
        assert db.usage()[0] == 1
        second = db.query(f, now + 1)
        assert second and second["prediction"]
        predicted = f.query(now + 1)
        assert predicted
        assert db.db.execute("SELECT count(*) FROM blocks").fetchone() == (3,)
        f.insert(pair(1), stamp(2).stamp_ns)
        last = db.query(f, stamp(2).stamp_ns)
        assert last and db.usage()[0] == 2
        with pytest.raises(KeyError):
            db.load(key)
        size = db.usage()[1]
    with Journal(tmp_path, max_entries=2, max_bytes=size) as db:
        assert encode(db.load(second["evidence_sha256"])) == encode(predicted)
        assert db.query(tracker(survey_world), now) is None
        with db.db:
            db.db.execute("UPDATE blocks SET payload=x'00'")
        with pytest.raises(ValueError, match="digest"):
            db.load(last["evidence_sha256"])
        with pytest.raises(ValueError, match="Corrupt"):
            db.query(f, stamp(2).stamp_ns)
    with Journal(tmp_path, max_entries=1, max_bytes=1) as db:
        with pytest.raises(ValueError, match="budget"):
            db.query(f, stamp(2).stamp_ns)
        assert db.usage() == (0, 0)


def test_interrupted_commit(tmp_path: Path, survey_world: Evidence) -> None:
    f = acquired(survey_world)
    now = stamp(1).stamp_ns
    with Journal(tmp_path, max_entries=1, max_bytes=1000000) as db:
        full = f.query(now)
        solution = f.solve(now)
        assert full and solution
        frame = db.builder.prepare(full, solution)
        for damaged in (
            replace(frame, reply=b"{}"),
            replace(frame, parts=frame.parts[:-1]),
            replace(frame, root=replace(frame.root, key="f" * 64)),
        ):
            with pytest.raises(ValueError):
                db.commit(damaged)
        reply = db.commit(frame)
        before = db.usage()
        db.db.execute(
            "CREATE TEMP TRIGGER interrupt BEFORE DELETE ON snapshots BEGIN SELECT RAISE(ABORT,'interrupted'); END"
        )
        with pytest.raises(sqlite3.IntegrityError, match="interrupted"):
            db.query(f, now + 1)
        assert db.usage() == before
    with Journal(tmp_path, max_entries=1, max_bytes=1000000) as db:
        assert encode(db.load(reply["evidence_sha256"])) == encode(full)


def wait_for_commit(stream: Stream) -> None:
    end = time.monotonic() + 5
    while not stream.ready and time.monotonic() < end:
        time.sleep(0.001)
    assert stream.ready


def writer(f: Fusion, path: Path) -> Stream:
    return Stream(
        f,
        path,
        max_entries=5,
        max_bytes=1000000,
        max_age_ns=100000000,
        source_capacity=2,
        source_bytes=200000,
    )


def test_stream_pressure(
    tmp_path: Path, survey_world: Evidence, monkeypatch: pytest.MonkeyPatch
) -> None:
    ready = threading.Event()
    release = threading.Event()
    real = Journal.commit

    def delayed(db: Journal, frame: Frame) -> dict:
        ready.set()
        assert release.wait(5)
        return real(db, frame)

    monkeypatch.setattr(Journal, "commit", delayed)
    f = acquired(survey_world)
    now = stamp(1).stamp_ns
    later = stamp(2).stamp_ns
    with writer(f, tmp_path) as stream:
        assert stream.tick(now)
        assert ready.wait(5)
        try:
            assert stream.poll(now) is None
            stream.save({"original": 1})
            stream.save({"original": 2})
            with pytest.raises(BufferError):
                stream.save({"original": 3})
            assert not stream.receipts()
            for t in range(1, 101):
                assert not stream.tick(now + t)
            assert stream.busy == 100 and stream.rejected_sources == 1
            assert f.insert(pair(1), later)
        finally:
            release.set()
        wait_for_commit(stream)
        reply = stream.poll(later)
        assert reply and reply["query_ns"] == now and not reply["current_observation"]
        assert stream.tick(later)
        wait_for_commit(stream)
        assert len(stream.receipts()) == 2
        f.retract(stamp(1), later)
        assert stream.poll(later) is None and stream.stale == 1
        assert not stream.tick(later + 1)
        assert stream.poll(9 * NS) is None and not f.active
    with Journal(tmp_path, max_entries=5, max_bytes=1000000) as db:
        assert db.load(reply["evidence_sha256"])["query_ns"] == now


@pytest.mark.parametrize("cut", ["deadline", "registration", "failure", "silence"])
def test_stream_late(
    tmp_path: Path, survey_world: Evidence, cut: str, monkeypatch: pytest.MonkeyPatch
) -> None:
    f = acquired(survey_world)
    now = stamp(1).stamp_ns

    def fail(db: Journal, frame: Frame) -> dict:
        raise sqlite3.OperationalError("injected disk failure")

    if cut == "failure":
        monkeypatch.setattr(Journal, "commit", fail)
    with writer(f, tmp_path) as stream:
        assert stream.tick(now)
        wait_for_commit(stream)
        if cut == "failure":
            with pytest.raises(sqlite3.OperationalError):
                stream.poll(now)
            with pytest.raises(RuntimeError):
                stream.tick(now + 1)
            return
        if cut == "registration":
            f.cut("station")
        if cut == "deadline":
            now += 100000000
        if cut == "silence":
            now = 9 * NS
        assert stream.poll(now) is None and stream.stale == 1
