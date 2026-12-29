# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Mac-only recorder witness. No ROS imports or train command authority."""

from __future__ import annotations

import gzip
import hashlib
import json
import os
import re
import shlex
import socket
import subprocess
import sys
import threading
import time
from collections import deque
from pathlib import Path
from typing import Any


def relay_command(key: str, seconds: int, source: str) -> list[str]:
    if not re.fullmatch("[0-9a-f]{32}", key) or not 1 <= seconds <= 3600:
        raise ValueError("Invalid recorder identity or duration")
    # Keep the script and duration as distinct argv entries, including
    # the long acquisition path. There is no short diagnostic variant.
    run: str = shlex.join(["python3", "-uB", "-c", source, str(seconds)])
    shell: str = (
        "source ~/Documents/oasis/ros-ws/oasis-lyrical/install/setup.bash >&2 && exec "
        + run
    )
    remote: str = shlex.join(
        [
            ".local/bin/oasis-agent-run",
            "--emoji",
            "🚉",
            "--label",
            "train-v3",
            "--train-owner",
            key,
            "bash",
            "-c",
            shell,
        ]
    )
    return [
        "ssh",
        "-o",
        "BatchMode=yes",
        "-o",
        "ConnectTimeout=5",
        "-T",
        "oasis-oceanplatform",
        remote,
    ]


class Trace:
    """Require fresh flushed copies of a common sequence on both paths."""

    def __init__(self, root: Path, *, pulse: bool = False) -> None:
        self.root = root
        self.pulse = pulse
        self.first_rx: int | None = None
        self.rows: deque[tuple[int, int, str]] = deque(maxlen=512)
        self.lock = threading.Lock()
        self.count = 0
        self.gaps = 0
        self.error = ""
        self.last_proof = 0
        self.flushed = -1

    def receive(self, child: subprocess.Popen[bytes]) -> None:
        assert child.stdout
        try:
            with gzip.open(self.root / "v3.txt.gz", "xb", compresslevel=1) as f:
                for line in child.stdout:
                    seq, stamp, kind, _ = line.split(maxsplit=3)
                    number = int(seq)
                    int(stamp)
                    if not line.endswith(b"\n"):
                        raise ValueError("Partial evidence row")
                    f.write(line)
                    now = time.monotonic_ns()
                    with self.lock:
                        if self.rows and number != self.rows[-1][0] + 1:
                            self.gaps += 1
                            self.rows.clear()
                        if self.first_rx is None:
                            self.first_rx = now
                        self.count += 1
                        self.rows.append(
                            (number, now, hashlib.sha256(line.strip()).hexdigest())
                        )
                        if self.count % 8 == 0:
                            f.flush()
                            self.flushed = number
        except Exception as exc:
            self.error = repr(exc)

    def check(
        self, stage: str, child: subprocess.Popen[bytes]
    ) -> dict[str, Any] | None:
        if self.error or child.poll() is not None:
            raise RuntimeError(self.error or "Relay exited")
        try:
            r = json.loads((self.root / "progress.json").read_bytes())
        except FileNotFoundError:
            return None
        now = time.monotonic_ns()
        if not 0 <= now - r["monotonic_ns"] <= 400_000_000:
            return None
        os.kill(r["pid"], 0)
        topics = (
            "track",
            "observation",
            "v3",
            "status",
            "evidence",
            "lagged",
            "motion",
        )
        if r["counts"].get("survey") != 1 or any(
            r["publishers"].get(k) != 1 for k in (*topics, "survey")
        ):
            return None
        if any(not 0 <= now - r["steady"].get(k, 0) <= 800_000_000 for k in topics):
            return None
        if self.pulse and (
            # Mac best-effort v3 skips are retained. The independent relay
            # must stay consecutive and agree with the Mac at both checks.
            # A reset, publisher change or other stream loss is different.
            r.get("issues") != r.get("relay_check_required", 0)
            or any(
                not 0 < r.get("first", {}).get(k, 0) <= r["steady"][k] - 2_000_000_000
                for k in topics
            )
        ):
            return None
        seq, digest = r["v3"]
        with self.lock:
            if len(self.rows) < 32 or now - self.rows[-1][1] > 250_000_000:
                return None
            # Bound the pre-launch interval on the Mac recorder clock.
            # This cannot certify physical rest or exposure completeness.
            if self.pulse:
                if self.gaps:
                    raise RuntimeError("Discontinuous pulse relay")
                if (
                    self.first_rx is None
                    or self.rows[-1][1] - self.first_rx < 2_000_000_000
                ):
                    return None
            common = next((x for x in self.rows if x[0] == seq), None)
            if (
                common is None
                or seq > self.flushed
                or seq <= self.last_proof
                or now - common[1] > 500_000_000
            ):
                return None
            if digest != common[2]:
                raise ValueError("Conflicting v3 copies")
            self.last_proof = seq
            return {
                "stage": stage,
                "monotonic_ns": now,
                "common": seq,
                "sha256": digest,
                "latest": self.rows[-1][0],
                "consecutive": len(self.rows),
                "gaps": self.gaps,
                "mac_gaps_to_check": r.get("relay_check_required", 0),
            }


def request(peer: socket.socket, stage: str, digest: str) -> tuple[bytes, str]:
    peer.settimeout(1.0)
    data = b""
    while not data.endswith(b"\n") and len(data) < 256:
        chunk = peer.recv(256)
        if not chunk:
            break
        data += chunk
    version, phase, key, reported, nonce = data.decode("ascii").split()
    if (
        version != "v1"
        or phase != stage
        or reported != digest
        or not re.fullmatch("[a-f0-9]{32}", nonce)
    ):
        raise ValueError("Recorder request mismatch")
    return data, key


def witness(
    listener: socket.socket,
    root: Path,
    digest: str,
    seconds: int,
    source: str,
    *,
    pulse: bool = False,
) -> None:
    trace = Trace(root, pulse=pulse)
    listener.settimeout(0.2)
    end = time.monotonic() + 100
    while not (root / "STOP").exists():
        if time.monotonic() > end:
            raise TimeoutError("No recorder request")
        try:
            peer, _ = listener.accept()
            break
        except TimeoutError:
            continue
    else:
        return
    with peer:
        probe, key = request(peer, "prepare", digest)
        cmd = relay_command(key, seconds, source)
        with subprocess.Popen(
            cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE
        ) as child:
            worker = threading.Thread(target=trace.receive, args=(child,), daemon=True)
            worker.start()
            try:
                with (root / "recorder.jsonl").open("x") as log:

                    def answer(
                        conn: socket.socket, msg: bytes, stage: str, limit: float
                    ) -> None:
                        start = time.monotonic()
                        while time.monotonic() - start < limit:
                            if not worker.is_alive() or (root / "STOP").exists():
                                raise RuntimeError(trace.error or "Recording stopped")
                            proof = trace.check(stage, child)
                            if proof:
                                log.write(
                                    json.dumps(dict(proof, key=key, digest=digest))
                                    + "\n"
                                )
                                log.flush()
                                os.fsync(log.fileno())
                                conn.sendall(b"ready " + msg)
                                return
                            time.sleep(0.01)
                        raise TimeoutError("Missing live dual v3 evidence")

                    answer(peer, probe, "prepare", 10)
                    while not (root / "STOP").exists() and worker.is_alive():
                        try:
                            confirm, _ = listener.accept()
                            break
                        except TimeoutError:
                            continue
                    else:
                        raise RuntimeError("No launch confirmation")
                    with confirm:
                        msg, other = request(confirm, "confirm", digest)
                        if key != other:
                            raise ValueError("Recorder identity changed")
                        answer(confirm, msg, "confirm", 0.18)
                    while not (root / "STOP").exists():
                        if not worker.is_alive():
                            raise RuntimeError(
                                trace.error or "Relay ended before closure"
                            )
                        time.sleep(0.1)
            finally:
                assert child.stdin
                child.stdin.close()
                try:
                    child.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    child.kill()
                    child.wait()
                worker.join(5)
                with (root / "relay-end.json").open("x") as final:
                    json.dump(
                        {
                            "rows": trace.count,
                            "gaps": trace.gaps,
                            "error": trace.error,
                            "exit": child.returncode,
                            "joined": not worker.is_alive(),
                        },
                        final,
                    )
            if trace.error or child.returncode or worker.is_alive():
                raise RuntimeError("Incomplete relay")


def main() -> None:
    root = Path(sys.argv[1])
    sock = Path(sys.argv[2])
    preview = json.loads((root / "preview.json").read_bytes())
    seconds = int(sys.argv[3])
    if seconds < int(preview["max_s"]) + 100 or seconds > 3600:
        raise ValueError("Recorder cannot cover this preview")
    source = (
        Path(__file__).resolve().parent.parent / "nodes" / "v3_relay.py"
    ).read_text()
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as listener:
        listener.bind(str(sock))
        try:
            listener.listen(1)
            witness(
                listener,
                root,
                preview["digest"],
                seconds,
                source,
                pulse="pulse_ms" in preview,
            )
        finally:
            sock.unlink(missing_ok=True)


if __name__ == "__main__":
    main()
