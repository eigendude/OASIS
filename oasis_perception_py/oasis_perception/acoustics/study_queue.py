################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Local diagnostics spool. No network access, uploader or web server."""

from __future__ import annotations

import hashlib
import json
import re
import shutil
import tempfile
from pathlib import Path

from oasis_perception.acoustics import lossless
from oasis_perception.acoustics.telemetry import Row


IDLE: str = "20261215T033543Z-station-idle"
DEST: str = "root@abn-007000:/data/aclima/audio/"
RAW: tuple[str, ...] = (
    "microphone/audio.json",
    "microphone/audio.jsonl",
    "manifest.yaml",
    "experiment.jsonl",
    "samples.jsonl",
)
MEDIA: tuple[str, ...] = (
    "index.html",
    "station.mp4",
    "environment.json",
    "shadow.csv",
    "phase-fingerprint.csv",
    "velocity.csv",
    "idle-range.csv",
    "overhead.json",
)


def digest(path: Path) -> str:
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def write(path: Path, text: str) -> None:
    temp: Path = path.with_suffix(path.suffix + ".new")
    temp.write_text(text)
    temp.replace(path)


def stage(source: Path, target: Path) -> str:
    sha: str = digest(source)
    if target.is_symlink():
        raise ValueError("Unexpected spool link")
    if source == target:
        return sha
    if not target.exists() or digest(target) != sha:
        target.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=target.parent) as scratch:
            tmp: Path = Path(scratch) / target.name
            shutil.copyfile(source, tmp)
            if digest(tmp) != sha:
                raise OSError("Staging checksum mismatch")
            tmp.replace(target)
    return sha


def verify_destination(queue: Path, mounted_audio: Path, session_id: str) -> None:
    """Verify an independently mounted destination after a future transfer."""
    if session_id != IDLE and not re.fullmatch(
        r"[0-9]{8}T[0-9]{6}[.][0-9]{6}Z-[a-f0-9]{8}", session_id
    ):
        raise ValueError("Invalid session")
    record: Path = queue / (session_id + ".json")
    entry: Row = json.loads(record.read_text())
    local: Path = queue / session_id
    remote: Path = mounted_audio / session_id
    required: tuple[str, ...] = (
        (
            "idle-baseline/manifest.yaml",
            "idle-baseline/microphone/audio.json",
            "idle-baseline/microphone/audio.jsonl",
            "idle-baseline/microphone/audio.flac",
            "idle-review/fingerprint.csv",
        )
        if session_id == IDLE
        else RAW + MEDIA
    )
    if (
        entry["destination"] != DEST + session_id + "/"
        or entry["state"] not in ("pending", "verified")
        or session_id != IDLE
        and not any(
            n in entry["files"]
            for n in ("microphone/audio.pcm", "microphone/audio.flac")
        )
        or not set(required + ("SHA256SUMS",)).issubset(entry["files"])
    ):
        raise ValueError("Invalid verification target")
    entry["state"] = "pending"
    write(record, json.dumps(entry, indent=2))
    if remote.is_symlink() or remote.samefile(local):
        raise ValueError("Require independent files")
    for name, sha in entry["files"].items():
        path: Path = remote / name
        if (
            not path.resolve().is_relative_to(remote.resolve())
            or path.samefile(local / name)
            or digest(path) != sha
            or digest(local / name) != sha
        ):
            raise ValueError("Destination mismatch: " + name)
    entry["state"] = "verified"
    write(record, json.dumps(entry, indent=2))


def spool_audio(native: Path, mic: Path) -> None:
    """Stage legacy PCM or native FLAC without mutating the source."""
    target: Path = mic / lossless.FLAC
    pcm: Path = mic / lossless.PCM
    sidecar: Path = native.parent / lossless.RECEIPT
    if mic.is_symlink() or pcm.is_symlink() or target.is_symlink():
        raise ValueError("Unexpected microphone spool link")
    # Upgrade a previous PCM spool only after verifying its own samples
    if pcm.exists():
        if digest(pcm) != hashlib.sha256(lossless.read(native.parent)).hexdigest():
            raise ValueError("Conflicting native spool")
        lossless.archive(mic, retire=True)
    if native.name == lossless.FLAC:
        if not target.exists() or digest(native) != digest(target):
            lossless.read(native.parent)
        stage(native, target)
        if sidecar.exists():
            stage(sidecar, mic / lossless.RECEIPT)
    elif not target.exists():
        for name in ("audio.json", "audio.jsonl", lossless.PCM):
            stage(native.parent / name, mic / name)
        lossless.archive(mic, retire=True)
    else:
        lossless.verify(target, native.stat().st_size, digest(native))


def stage_unreviewed(state: Path, sessions: list[Path]) -> None:
    """Keep audio without complete telemetry separate from ready diagnostics."""
    queue: Path = state / "abn-queue"
    for source in sessions:
        name: str = source.name
        if (source / "samples.jsonl").is_file() or not re.fullmatch(
            r"[0-9]{8}T[0-9]{6}[.][0-9]{6}Z-[a-f0-9]{8}", name
        ):
            continue
        session: Row = json.loads((source / "manifest.yaml").read_text())
        if (
            session.get("state") != "captured"
            or session.get("session_id") != name
            or not session.get("ended_ns")
            or session["metadata"].get("mode") != "live"
        ):
            continue
        record: Path = queue / (name + ".json")
        if record.exists() and json.loads(record.read_text()).get("state") in (
            "pending",
            "verified",
        ):
            continue
        target: Path = queue / name
        spool_audio(lossless.payload(source / "microphone"), target / "microphone")
        names: list[str] = [
            n
            for n in (*RAW, "microphone/audio.flac", "microphone/audio.flac.json")
            if (source / n).is_file() and n != "microphone/audio.pcm"
        ]
        files: dict[str, str] = {n: stage(source / n, target / n) for n in names}
        for n in ("microphone/audio.flac", "microphone/audio.flac.json"):
            if (target / n).is_file():
                files[n] = digest(target / n)
        write(
            target / "SHA256SUMS",
            "".join(f"{sha}  {n}\n" for n, sha in sorted(files.items())),
        )
        files["SHA256SUMS"] = digest(target / "SHA256SUMS")
        write(
            record,
            json.dumps(
                {
                    "destination": DEST + name + "/",
                    "files": files,
                    "state": "held",
                    "reason": "Missing exported telemetry",
                    "run": source.parents[2].name,
                },
                indent=2,
            ),
        )


def stage_idle(state: Path) -> None:
    """Stage the original calibration recording and its baseline review locally."""
    source: Path = state / "idle-baseline"
    if not (source / "microphone/audio.json").is_file():
        return
    name: str = IDLE
    if (
        json.loads((source / "manifest.yaml").read_text())["started_ns"]
        != 1797305742897285000
    ):
        raise ValueError("Unrecognized idle reference")
    target: Path = state / "abn-queue" / name
    record: Path = target.with_suffix(".json")
    old: Row = json.loads(record.read_text()) if record.exists() else {}
    folder: Path = target / "idle-baseline/microphone"
    spool_audio(lossless.payload(source / "microphone"), folder)
    files: dict[str, str] = {}
    for root in (source, state / "idle-review"):
        for item in sorted(root.rglob("*")):
            if (
                not item.is_file()
                or item.name.startswith(".")
                or item.name == "audio.pcm"
            ):
                continue
            key: str = str(item.relative_to(state))
            files[key] = stage(item, target / key)
    for item in (folder / lossless.FLAC, folder / lossless.RECEIPT):
        if item.is_file():
            files[str(item.relative_to(target))] = digest(item)
    write(
        target / "SHA256SUMS",
        "".join(f"{sha}  {n}\n" for n, sha in sorted(files.items())),
    )
    files["SHA256SUMS"] = digest(target / "SHA256SUMS")
    entry: Row = {
        "destination": DEST + name + "/",
        "files": files,
        "state": "pending",
        "run": "idle",
    }
    if old.get("state") == "verified" and old == {**entry, "state": "verified"}:
        return
    write(record, json.dumps(entry, indent=2))


def enqueue(state: Path, root: Path, sessions: list[Path], study: Row) -> None:
    queue: Path = state / "abn-queue"
    queue.mkdir(mode=0o700, exist_ok=True)
    sources: dict[str, Path] = {s.name: s for s in sessions}
    for run in study["runs"]:
        name: str = run["id"]
        if not re.fullmatch(r"[0-9]{8}T[0-9]{6}[.][0-9]{6}Z-[a-f0-9]{8}", name):
            raise ValueError("Invalid session")
        source: Path = sources[name]
        report: Path = root / name
        session: Row = json.loads((source / "manifest.yaml").read_text())
        if (
            session["state"] != "captured"
            or session["session_id"] != name
            or not session.get("ended_ns")
            or session["metadata"]["mode"] != "live"
        ):
            raise ValueError("Session not closed")
        metadata: Row = json.loads((source / "microphone/audio.json").read_text())
        native: Path = lossless.payload(source / "microphone")
        if metadata["frames"] * 2 != lossless.native_size(native):
            raise ValueError("Incomplete PCM transfer")
        target: Path = queue / name
        record: Path = queue / (name + ".json")
        old: Row = json.loads(record.read_text()) if record.exists() else {}
        entry: Row = {
            "destination": DEST + name + "/",
            "run": run["run"],
            "state": "staging",
        }
        write(record, json.dumps(entry))
        inputs: dict[str, Path] = {n: source / n for n in RAW}
        mic: Path = target / "microphone"
        spool_audio(native, mic)
        for filename in (lossless.FLAC, lossless.RECEIPT):
            item: Path = mic / filename
            if item.is_file():
                inputs["microphone/" + filename] = item
        inputs.update({n: report / n for n in MEDIA})
        for p in report.iterdir():
            if p.suffix in (".csv", ".npz", ".npy", ".wav", ".flac"):
                inputs[p.name] = p
        context: Path = state / "context" / (name + ".jsonl")
        if context.is_file():
            inputs["context.jsonl"] = context
        files: dict[str, str] = {
            n: stage(p, target / n) for n, p in sorted(inputs.items())
        }
        write(
            target / "SHA256SUMS", "".join(f"{sha}  {n}\n" for n, sha in files.items())
        )
        files["SHA256SUMS"] = digest(target / "SHA256SUMS")
        entry.update(
            files=files,
            state="held" if metadata.get("error") else "pending",
            capture_error=metadata.get("error"),
        )
        if (
            old.get("state") == "verified"
            and old.get("files") == files
            and old.get("destination") == entry["destination"]
        ):
            entry["state"] = "verified"
        write(record, json.dumps(entry, indent=2))
    stage_idle(state)
    parked: str = "parked.flac" if (root / "parked.flac").is_file() else "parked.wav"
    stage(root / parked, queue / parked)
    stage(root / "room.html", queue / "index.html")
