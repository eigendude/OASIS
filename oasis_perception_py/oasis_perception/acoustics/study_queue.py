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

from oasis_perception.acoustics.telemetry import Row


DEST: str = "root@abn-007000:/data/aclima/audio/"
RAW: tuple[str, ...] = (
    "microphone/audio.json",
    "microphone/audio.jsonl",
    "microphone/audio.pcm",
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
    if not re.fullmatch(r"[0-9]{8}T[0-9]{6}[.][0-9]{6}Z-[a-f0-9]{8}", session_id):
        raise ValueError("Invalid session")
    record: Path = queue / (session_id + ".json")
    entry: Row = json.loads(record.read_text())
    local: Path = queue / session_id
    remote: Path = mounted_audio / session_id
    if (
        entry["destination"] != DEST + session_id + "/"
        or entry["state"] not in ("pending", "verified")
        or not set(RAW + MEDIA + ("SHA256SUMS",)).issubset(entry["files"])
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
        if metadata["frames"] * 2 != (source / "microphone/audio.pcm").stat().st_size:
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
        inputs.update({n: report / n for n in MEDIA})
        for p in report.iterdir():
            if p.suffix in (".csv", ".npz", ".npy", ".wav"):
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
    stage(root / "parked.wav", queue / "parked.wav")
    stage(root / "room.html", queue / "index.html")
