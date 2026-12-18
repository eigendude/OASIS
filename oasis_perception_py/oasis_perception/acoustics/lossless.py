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

import hashlib
import json
import shutil
import subprocess
import tempfile
from pathlib import Path
from typing import Any


RATE: int = 48000
PCM: str = "audio.pcm"
FLAC: str = "audio.flac"
RECEIPT: str = "audio.flac.json"
# FFmpeg can also read existing archives on hosts without the FLAC CLI.
NATIVE: str | None = shutil.which("flac")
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
        for key, name in (
            ("metadata_sha256", "audio.json"),
            ("index_sha256", "audio.jsonl"),
            ("flac_sha256", FLAC),
        ):
            if key in row and digest(folder / name) != row[key]:
                raise ValueError(f"Changed recording file {name}")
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


def encode(pcm: Path, pending: Path) -> None:
    """Encode a closed recording for subsequent full PCM verification."""
    if NATIVE:
        # The default single thread minimizes CPU cost for background archiving
        cmd: list[str] = [
            NATIVE,
            "-s",
            "-5",
            "--verify",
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


def archive(source: Path, destination: Path) -> None:
    """Create a separate portable copy, with the receipt written last."""
    stats: dict[str, Any] = evidence(source)
    pcm: Path = source / PCM
    if pcm.stat().st_size != stats["pcm_bytes"]:
        raise ValueError("PCM size differs from the index")
    sha: str = digest(pcm)
    destination.mkdir(parents=True)
    for name in ("audio.json", "audio.jsonl"):
        shutil.copyfile(source / name, destination / name)
    with tempfile.TemporaryDirectory(dir=destination) as tmp:
        pending: Path = Path(tmp) / FLAC
        encode(pcm, pending)
        verify(pending, stats["pcm_bytes"], sha)
        if (
            stats != evidence(destination)
            or stats != evidence(source)
            or sha != digest(pcm)
        ):
            raise ValueError("Recording changed during encoding")
        stats.update(
            pcm_sha256=sha,
            flac_sha256=digest(pending),
            flac_bytes=pending.stat().st_size,
        )
        pending.rename(destination / FLAC)
    (destination / RECEIPT).write_text(json.dumps(stats, indent=2))
