################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Lossless storage for closed 48 kHz mono Station microphone recordings."""

from __future__ import annotations

import fcntl
import hashlib
import json
import os
import shutil
import subprocess
import sys
import time
from pathlib import Path
from typing import Any


RATE: int = 48000
PCM: str = "audio.pcm"
FLAC: str = "audio.flac"
RECEIPT: str = "audio.flac.json"
# Use the native encoder on macOS and preserve standalone Station installs
NATIVE: str | None = shutil.which("flac") if sys.platform == "darwin" else None
RAW: tuple[str, ...] = ("--force-raw-format", "--endian=little", "--sign=signed")
FFMPEG: tuple[str, ...] = ("ffmpeg", "-nostdin", "-v", "error", "-xerror")


def digest(path: Path) -> str:
    with path.open("rb") as src:
        return hashlib.file_digest(src, "sha256").hexdigest()


def payload(folder: Path) -> Path:
    """Prefer published FLAC. Never select a pending encode."""
    path: Path = folder / FLAC
    return path if path.is_file() else folder / PCM


def native_size(path: Path) -> int:
    """Read FLAC STREAMINFO without resampling or expanding the audio."""
    if path.name == PCM:
        return path.stat().st_size
    with path.open("rb") as source:
        header: bytes = source.read(42)
    if (
        len(header) != 42
        or header[:4] != b"fLaC"
        or header[4] & 127
        or int.from_bytes(header[5:8], "big") != 34
    ):
        raise ValueError("Invalid FLAC STREAMINFO")
    # Sample rate (20 bits), channels minus one (3), depth minus one (5)
    # and total frame count (36) occupy one big-endian field
    field: int = int.from_bytes(header[18:26], "big")
    if field >> 36 != (RATE << 8) | 15:
        raise ValueError("Expected 48 kHz mono 16-bit FLAC")
    return 2 * (field & ((1 << 36) - 1))


def decode(path: Path) -> bytes:
    """Return original mono S16_LE. Reject decoder errors and short output."""
    size: int = native_size(path)
    if path.name == PCM:
        return path.read_bytes()
    if NATIVE:
        cmd: list[str] = [NATIVE, "-s", "-dc", *RAW, str(path)]
    else:
        cmd = [
            *FFMPEG,
            "-threads",
            "1",
            "-i",
            str(path),
            "-c:a",
            "pcm_s16le",
            "-f",
            "s16le",
            "pipe:1",
        ]
    try:
        data: bytes = subprocess.check_output(cmd)
    except subprocess.CalledProcessError as exc:
        raise ValueError("Invalid FLAC stream") from exc
    if len(data) != size or not size:
        raise ValueError("Truncated FLAC")
    return data


def read(folder: Path) -> bytes:
    """Accept legacy PCM and check the native digest of migrated audio."""
    path: Path = payload(folder)
    try:
        data: bytes = decode(path)
    except FileNotFoundError:
        if path.name != PCM or not (folder / FLAC).is_file():
            raise
        path = folder / FLAC
        data = decode(path)
    receipt: Path = folder / RECEIPT
    if path.name == FLAC and receipt.exists():
        row: dict[str, Any] = json.loads(receipt.read_text())
        if (
            row["pcm_bytes"] != len(data)
            or row["pcm_sha256"] != hashlib.sha256(data).hexdigest()
        ):
            raise ValueError("Decoded audio does not match the original")
    return data


def evidence(folder: Path) -> dict[str, Any]:
    """Validate the closed capture and the unchanged native index."""
    meta: dict[str, Any] = json.loads((folder / "audio.json").read_text())
    if not meta.get("elapsed_s") or (
        meta["rate"],
        meta["channels"],
        meta["format"],
    ) != (RATE, 1, "S16_LE"):
        raise ValueError("Unfinished or unsupported microphone capture")
    count: int = 0
    with (folder / "audio.jsonl").open() as index:
        for line in index:
            block: dict[str, int] = json.loads(line)
            if (
                block["first"] != count
                or block["frames"] <= 0
                or block["stamp_ns"] <= 0
            ):
                raise ValueError("Incomplete microphone index")
            count += block["frames"]
    if not count or count != meta["frames"]:
        raise ValueError("Microphone index length mismatch")
    return {
        "pcm_bytes": count * 2,
        "metadata_sha256": digest(folder / "audio.json"),
        "index_sha256": digest(folder / "audio.jsonl"),
        "capture_error": meta.get("error"),
    }


def verify(path: Path, size: int, sha: str) -> None:
    """Compare independent decode against a specific original recording."""
    raw: bytes = decode(path)
    if len(raw) != size or hashlib.sha256(raw).hexdigest() != sha:
        raise ValueError(f"Lossless verification failed for {path}")


def _sync(path: Path) -> None:
    with path.open("rb") as stream:
        os.fsync(stream.fileno())


def _encode(pcm: Path, pending: Path) -> None:
    """Encode a closed recording for subsequent full PCM verification."""
    if NATIVE:
        # The default single thread minimizes CPU cost for background archiving
        cmd: list[str] = [
            NATIVE,
            "-s",
            "-5",
            "--no-padding",
            "--no-seektable",
            *RAW,
            f"--sample-rate={RATE}",
            "--channels=1",
            "--bps=16",
            "-o",
            str(pending),
            str(pcm),
        ]
    else:
        cmd = [
            *FFMPEG,
            "-n",
            "-f",
            "s16le",
            "-ar",
            str(RATE),
            "-ac",
            "1",
            "-i",
            str(pcm),
            "-c:a",
            "flac",
            "-compression_level",
            "5",
            "-threads",
            "1",
            "-bitexact",
            str(pending),
        ]
    subprocess.run(cmd, check=True)


def _archive(
    folder: Path, lock: int, retire: bool, shared: Path | None
) -> dict[str, Any]:
    pcm: Path = folder / PCM
    target: Path = folder / FLAC
    receipt: Path = folder / RECEIPT
    pending: Path = folder / ".audio.pending.flac"
    temp: Path = folder / ".receipt.pending"
    for p in (pcm, target, receipt, pending, temp):
        if p.is_symlink():
            raise ValueError("Unexpected archive symlink")
    pending.unlink(missing_ok=True)
    temp.unlink(missing_ok=True)
    info: dict[str, Any] = evidence(folder)
    previous: dict[str, Any] = (
        json.loads(receipt.read_text()) if receipt.exists() else {}
    )
    if not pcm.exists():
        if (
            not previous
            or not target.is_file()
            or digest(target) != previous["flac_sha256"]
        ):
            raise ValueError("Missing source or unverified FLAC")
        if any(previous[k] != v for k, v in info.items()):
            raise ValueError("Metadata changed after archival")
        verify(target, info["pcm_bytes"], previous["pcm_sha256"])
        return previous
    before: os.stat_result = pcm.stat()
    if before.st_size != info["pcm_bytes"]:
        raise ValueError("PCM length differs from native index")
    sha: str = digest(pcm)
    if previous and (
        previous["pcm_sha256"] != sha or any(previous[k] != v for k, v in info.items())
    ):
        raise ValueError("Conflicting archive receipt")
    elapsed: float | None = previous.get("encode_seconds")
    candidate: Path = target
    if not target.exists():
        candidate = pending
        if shared is not None:
            os.link(shared, pending)
        else:
            start: float = time.monotonic()
            _encode(pcm, pending)
            elapsed = time.monotonic() - start
            pending.chmod(0o600)
        _sync(pending)
    verify(candidate, before.st_size, sha)
    info.update(
        pcm_sha256=sha,
        decoded_sha256=sha,
        decoded_bytes=before.st_size,
        flac_sha256=digest(candidate),
        flac_bytes=candidate.stat().st_size,
        encode_seconds=elapsed,
        format="S16_LE",
        channels=1,
        rate=RATE,
    )
    if candidate == pending:
        pending.replace(target)
        os.fsync(lock)
    temp.write_text(json.dumps(info, indent=2) + "\n")
    temp.chmod(0o600)
    _sync(temp)
    temp.replace(receipt)
    os.fsync(lock)
    if retire:
        after: os.stat_result = pcm.stat()
        if (
            not os.path.samestat(before, after)
            or before.st_mtime_ns != after.st_mtime_ns
            or digest(pcm) != sha
            or digest(target) != info["flac_sha256"]
            or any(info[k] != v for k, v in evidence(folder).items())
        ):
            raise ValueError("Archive changed during conversion")
        pcm.unlink()
        os.fsync(lock)
    return info


def archive(
    folder: Path, *, retire: bool = False, shared: Path | None = None
) -> dict[str, Any]:
    """Lock one closed directory and publish verified FLAC before retiring PCM."""
    fd: int = os.open(folder, os.O_RDONLY | os.O_DIRECTORY)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX)
        return _archive(folder, fd, retire, shared)
    finally:
        os.close(fd)
