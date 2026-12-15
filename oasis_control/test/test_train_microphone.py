################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Only an approved recorder may start the optional Station microphone."""

from __future__ import annotations

import errno
import json
import os
from pathlib import Path
from unittest.mock import Mock
from unittest.mock import patch

import pytest

from oasis_control.acoustics import alsa
from oasis_control.acoustics import archive
from oasis_control.acoustics import storage
from oasis_control.acoustics.session import Microphone
from oasis_control.nodes import train_microphone


def device(root: Path) -> Path:
    card: Path = root / "card7"
    card.mkdir()
    (card / "usbid").write_text("046d:0a03\n")
    (card / "stream0").write_text(
        "Capture:\n Altset 1\n Format: S16_LE\n Channels: 1\n Rates: 44100, 48000\n"
    )
    (card / "usbmixer").write_text(
        'Control: name="Mic Capture Volume"\nControl: name="Mic Capture Switch"'
    )
    return card


def test_require_exact_native_mode_and_unprocessed_controls(tmp_path: Path) -> None:
    card: Path = device(tmp_path)
    assert alsa.discover(tmp_path) == card
    with (card / "usbmixer").open("a") as out:
        out.write('\nControl: name="Auto Gain Control"')
    with pytest.raises(ValueError, match="mixer"):
        alsa.discover(tmp_path)
    (card / "stream0").write_text(
        "Capture: Altset 1 Format: S16_LE Channels: 2 Rates: 48000"
    )
    with pytest.raises(ValueError, match="native"):
        alsa.discover(tmp_path)
    (card / "usbid").write_text("1234:5678")
    with pytest.raises(ValueError, match="Expected one"):
        alsa.discover(tmp_path)


@pytest.mark.parametrize("token", [b"", b"A"])
def test_gate_and_closed_parent(tmp_path: Path, token: bytes) -> None:
    reader, writer = os.pipe()
    os.write(writer, token)
    os.close(writer)
    root: Path = tmp_path / "audio"
    with patch.object(storage, "audio_root", return_value=root), os.fdopen(
        reader, "rb"
    ), patch.object(os, "nice"), patch.object(os, "umask"), patch.object(
        alsa, "discover"
    ), patch.object(
        train_microphone, "publisher", side_effect=ImportError
    ), patch.object(
        train_microphone, "record"
    ) as record:
        train_microphone.run(tmp_path, reader)
        assert record.call_count == int(bool(token))
        assert root.exists() == bool(token)
        if token:
            assert not record.call_args.args[1]()
            assert record.call_args.args[2] is None


def test_launch_failure_does_not_escape(tmp_path: Path) -> None:
    with patch("sys.platform", "linux"), patch(
        "socket.gethostname", return_value="station"
    ), patch("subprocess.Popen", side_effect=OSError):
        worker: Microphone = Microphone(tmp_path)
        worker.approve()
        worker.finish()


def test_native_samples_survive_publisher_loss(tmp_path: Path) -> None:
    card: Path = device(tmp_path)
    (card / "pcm0c/sub0").mkdir(parents=True)
    (card / "pcm0c/sub0/hw_params").write_text("test")
    data: bytes = b"\x00\x80\x00\x00\xff\x7f"
    sender: Mock = Mock(side_effect=RuntimeError("DDS unavailable"))
    with patch.object(alsa, "discover", return_value=card), patch.object(
        alsa, "gain", return_value=8
    ), patch("ctypes.CDLL"), patch.object(alsa, "capture"), patch.object(
        alsa, "read", side_effect=[(123, 1, data), (456, 2, data)]
    ), patch(
        "shutil.disk_usage", return_value=Mock(free=2**34)
    ):
        archive.record(tmp_path, Mock(side_effect=[True, True, True, False]), sender)
    assert (tmp_path / "audio.pcm").read_bytes() == data * 2
    assert [
        json.loads(line)["first"]
        for line in (tmp_path / "audio.jsonl").read_text().splitlines()
    ] == [0, 3]
    assert json.loads((tmp_path / "audio.json").read_text())["frames"] == 6
    sender.assert_called_once_with(123, 0, data)


def test_storage_roots(tmp_path: Path) -> None:
    with patch("socket.gethostname", return_value="station"), patch.object(
        Path, "home", return_value=tmp_path
    ):
        assert storage.audio_root() == tmp_path / "Documents/audio"
    with patch("socket.gethostname", return_value="abn-007000.local"):
        assert storage.audio_root() == Path("/data/aclima/audio")


def test_keep_portable_audio_on_failure(tmp_path: Path) -> None:
    session: Path = tmp_path / "sessions/run1"
    session.mkdir(parents=True)
    root: Path = tmp_path / "audio"
    with patch.object(storage, "audio_root", return_value=root):
        with pytest.raises(ValueError, match="unplug"):
            with storage.microphone_archive(session) as folder:
                assert folder == root / "run1/microphone"
                (folder / "audio.pcm").write_bytes(b"original")
                raise ValueError("unplug")
        saved: Path = session / "microphone/audio.pcm"
        assert not saved.is_symlink()
        assert saved.samefile(root / "run1/microphone/audio.pcm")
        with pytest.raises(FileExistsError), storage.microphone_archive(session):
            pytest.fail("Reused an audio session")
        assert saved.read_bytes() == b"original"


def test_audio_on_separate_volume(tmp_path: Path) -> None:
    session: Path = tmp_path / "session"
    session.mkdir()
    with patch.object(
        storage, "audio_root", return_value=tmp_path / "audio"
    ), patch.object(
        Path, "hardlink_to", side_effect=OSError(errno.EXDEV, "separate volume")
    ):
        with storage.microphone_archive(session) as folder:
            (folder / "audio.jsonl").write_bytes(b"index")
    assert (session / "microphone/audio.jsonl").read_bytes() == b"index"
