################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Scientific archive and review checks with known tones and clock gaps."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import numpy as np
import pytest
from oasis_perception.acoustics.recording import NS
from oasis_perception.acoustics.recording import RATE
from oasis_perception.acoustics.recording import load
from oasis_perception.acoustics.report import report
from oasis_perception.acoustics.review import soundtrack
from oasis_perception.acoustics.spectrum import PWM
from oasis_perception.acoustics.spectrum import SIZE
from oasis_perception.acoustics.spectrum import analyze
from oasis_perception.acoustics.spectrum import features


ZERO: int = 1797305743252404312


def fixture(root: Path, gap: int = 0) -> np.ndarray:
    path: Path = root / "microphone"
    path.mkdir(parents=True)
    (root / "manifest.yaml").write_text('{"metadata":{"motor_ids":["01"]}}')
    seconds: np.ndarray = np.arange(RATE) / RATE
    pcm: np.ndarray = np.rint(
        16000 * np.sin(2 * np.pi * PWM * seconds)
        + 4000 * np.sin(2 * np.pi * 500 * seconds)
    ).astype("<i2")
    pcm.tofile(path / "audio.pcm")
    (path / "audio.json").write_text(
        '{"rate":48000,"format":"S16_LE","channels":1,"frames":48000}'
    )
    with (path / "audio.jsonl").open("w") as out:
        for i in range(50):
            stamp: int = ZERO + i * 20000000 + (gap if i >= 25 else 0)
            out.write(
                json.dumps({"stamp_ns": stamp, "first": 960 * i, "frames": 960}) + "\n"
            )
    return pcm


def test_tones_and_silence(tmp_path: Path) -> None:
    pcm: np.ndarray = fixture(tmp_path)
    row, _ = features(pcm[:SIZE])
    assert row["dominant_hz"] == PWM
    assert row["other_hz"] == 500
    assert row["pwm1_dbfs"] == pytest.approx(20 * np.log10(16000 / 32768), abs=0.001)
    assert row["pwm2_dbfs"] < -90
    assert features(np.zeros(SIZE))[0]["dominant_hz"] is None


def test_clock_step_and_chapter_silence(tmp_path: Path) -> None:
    pcm: np.ndarray = fixture(tmp_path / "a", NS // 4)
    chapters: list[dict[str, str]] = [
        {"source": "missing", "end_frame": "15", "local_zero_ns": str(ZERO)},
        {"source": "a", "end_frame": "45", "local_zero_ns": str(ZERO - NS // 4)},
    ]
    result = soundtrack(tmp_path, tmp_path, chapters, tmp_path / "output")
    assert result is not None
    mix, data = result
    assert len(mix) == RATE * 3
    assert np.all(mix[:60000] == 0)
    np.testing.assert_array_equal(mix[60000:84000], pcm[:24000])
    assert np.all(mix[84000:96000] == 0)
    np.testing.assert_array_equal(mix[96000:120000], pcm[24000:])
    assert np.all(mix[120000:] == 0)
    assert data[0][0] == 1.314
    assert data[0][10] == str(ZERO + 64000000)
    assert (tmp_path / "a/microphone/audio.pcm").read_bytes() == pcm.tobytes()


def test_refuse_ambiguous_and_truncated_pcm(tmp_path: Path) -> None:
    fixture(tmp_path, -NS // 4)
    with pytest.raises(ValueError, match="backwards"):
        load(tmp_path)
    (tmp_path / "microphone/audio.pcm").write_bytes(b"")
    with pytest.raises(ValueError, match="Incomplete"):
        load(tmp_path)


def test_correlate_exposures_and_controller(tmp_path: Path) -> None:
    fixture(tmp_path)
    output: Path = tmp_path / "report"
    with (tmp_path / "samples.jsonl").open("w") as out:

        def sample(name: str, ms: int, msg: dict[str, Any]) -> None:
            out.write(
                json.dumps(
                    {"topic": name, "received_ns": ZERO + ms * 1000000, "message": msg}
                )
                + "\n"
            )

        for ms in (50, 100):
            sample(
                "boxcar_motion",
                ms + 33,
                {"data": json.dumps({"stamp_ns": ZERO + ms * 1000000, "mm": ms / 10})},
            )
            sample(
                "input", ms, {"digital_buttons": [{"name": "a", "pressed": ms == 100}]}
            )
        sample("traction_voltage", 64, {"data": 2.1})
        sample("power_meter_0", 60, {"current": 0.12, "status": 0})
        sample("power_meter_1", 60, {"current": 0.05, "status": 1})
    rows, _ = analyze(tmp_path, load(tmp_path), output)
    assert rows[0]["motors"] == "01"
    assert rows[0]["speed_mm_s"] == 100
    assert rows[0]["volts"] == 2.1
    assert rows[0]["station_ma"] == 120
    assert rows[0]["far_ma"] is None
    assert rows[0]["state"] == "moving"
    assert rows[-1]["speed_mm_s"] is None
    assert rows[-1]["volts"] is None
    assert "4800,a down" in (output / "controller.csv").read_text()


def test_study_template_uses_muxed_video(tmp_path: Path) -> None:
    source: Path = tmp_path / "study.html"
    source.write_text('<body><video id="player" src="original.mp4"></video></body>')
    target: Path = tmp_path / "review.html"
    report(target, tmp_path / "new video.mp4", 5, [], source)
    assert 'src="new%20video.mp4"' in target.read_text()
    assert "ac-track" in target.read_text()
    assert "original.mp4" in source.read_text()


@pytest.mark.parametrize("native", ["flac", None])
def test_archival_roundtrip(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, native: str | None
) -> None:
    from oasis_perception.acoustics import lossless

    monkeypatch.setattr(lossless, "NATIVE", native)
    original: np.ndarray = fixture(tmp_path, gap=80_000_000)
    mic: Path = tmp_path / "microphone"
    info: Path = mic / "audio.json"
    meta: dict[str, Any] = json.loads(info.read_text())
    with pytest.raises(ValueError):
        lossless.archive(mic, retire=True)
    meta.update(elapsed_s=1, error="incomplete session", gain_step=8)
    info.write_text(json.dumps(meta))
    index: bytes = (mic / "audio.jsonl").read_bytes()
    before: list[int] = [s.stamp(0) for s in load(tmp_path)]
    (mic / ".audio.pending.flac").write_bytes(b"interrupted")
    first: dict[str, Any] = lossless.archive(mic)
    assert (mic / "audio.pcm").is_file()
    assert first["pcm_bytes"] == original.nbytes
    assert lossless.archive(mic, retire=True) == first
    assert not (mic / "audio.pcm").exists()
    assert lossless.archive(mic, retire=True) == first
    assert lossless.read(mic) == original.tobytes()
    # Both decoders must accept archives created by either backend
    monkeypatch.setattr(lossless, "NATIVE", None if native else "flac")
    assert lossless.read(mic) == original.tobytes()
    assert [s.stamp(0) for s in load(tmp_path)] == before
    assert json.loads(info.read_text()) == meta
    assert index == (mic / "audio.jsonl").read_bytes()


def test_wrong_flac_keeps_original(tmp_path: Path) -> None:
    from oasis_perception.acoustics import lossless

    original: np.ndarray = fixture(tmp_path)
    mic: Path = tmp_path / "microphone"
    path: Path = mic / "audio.json"
    meta: dict[str, Any] = json.loads(path.read_text())
    meta.update(elapsed_s=1)
    path.write_text(json.dumps(meta))
    lossless.archive(mic)
    (mic / lossless.RECEIPT).unlink()
    source: Path = mic / lossless.PCM
    source.write_bytes(bytes(original.nbytes))
    with pytest.raises(ValueError):
        lossless.archive(mic, retire=True)
    assert source.read_bytes() == bytes(original.nbytes)
    source.write_bytes(original.tobytes())
    lossless.archive(mic, retire=True)
    assert lossless.read(mic) == original.tobytes()
