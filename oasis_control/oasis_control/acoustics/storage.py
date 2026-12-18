################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Local audio storage shared by approved recorders."""

from __future__ import annotations

import errno
import shutil
import socket
from collections.abc import Iterator
from contextlib import contextmanager
from pathlib import Path


def audio_root() -> Path:
    """Use persistent Aclima storage on ABNs and the recorder's home elsewhere."""
    host: str = socket.gethostname().partition(".")[0].lower()
    if host.startswith("abn-"):
        return Path("/data/aclima/audio")
    return Path.home() / "Documents" / "audio"


def _include(source: Path, target: Path) -> None:
    """Keep exports self-contained without a second PCM allocation on one disk."""
    try:
        target.hardlink_to(source)
    except OSError as exc:
        if exc.errno != errno.EXDEV:
            raise
        with source.open("rb") as src, target.open("xb") as dst:
            shutil.copyfileobj(src, dst)


@contextmanager
def microphone_archive(session: Path) -> Iterator[Path]:
    """Write to the audio volume and include closed files in the train session."""
    root: Path = audio_root()
    root.mkdir(mode=0o700, parents=True, exist_ok=True)
    destination: Path = root / session.name
    local: Path = session / "microphone"
    if destination.resolve() == session.resolve():
        local.mkdir(mode=0o700)
        yield local
        return
    destination.mkdir(mode=0o700)
    folder: Path = destination / "microphone"
    folder.mkdir(mode=0o700)
    try:
        yield folder
    finally:
        local.mkdir(mode=0o700)
        for name in ("audio.json", "audio.jsonl", "audio.pcm"):
            source: Path = folder / name
            if source.is_file():
                _include(source, local / name)
