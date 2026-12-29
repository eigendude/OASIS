################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Archive native optical v1 packets and optionally bridge to the shadow."""

from __future__ import annotations

import argparse
import base64
import hashlib
import json
import math
import time
from pathlib import Path
from typing import Any


TOPICS = {
    "/station/optical/contact": ("station", (1,)),
    "/nas/optical/hallway": ("hallway", (2, 8)),
    "/falcon/optical/contact": ("falcon", (4,)),
    "/macbook/optical/desk": ("desk", (16,)),
}
STATUS = {
    "observed": 1,
    "provisional": 2,
    "missing": 3,
    "miss": 3,
    "ambiguous": 4,
    "unsupported": 5,
    "rejected": 5,
    "retract": 6,
}


def integer(value: Any, low: int = 0, high: int = 2**63 - 1) -> int:
    if type(value) is not int or not low <= value <= high:
        raise ValueError("integer outside wire range")
    return value


def number(value: Any) -> float:
    if value is None:
        return math.nan
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError("invalid physical quantity")
    return float(value)


def text(value: Any, limit: int = 96) -> str:
    if not isinstance(value, str) or len(value.encode()) > limit or "\0" in value:
        raise ValueError("invalid bounded identifier")
    return value


def digest(value: Any) -> str:
    key = text(value, 64)
    if len(key) != 64 or any(c not in "0123456789abcdef" for c in key):
        raise ValueError("invalid digest")
    return key


def flag(value: Any) -> bool:
    if type(value) is not bool:
        raise ValueError("invalid flag")
    return value


def unique(pairs: list[tuple[str, Any]]) -> dict[str, Any]:
    out = dict(pairs)
    if len(out) != len(pairs):
        raise ValueError("repeated field")
    return out


def fields(topic: str, payload: str, receipt: int, gid: str) -> dict[str, Any]:
    """Read integer clocks and bind the parent to the original UTF-8 bytes."""
    raw = payload.encode()
    if len(raw) > 65536:
        raise ValueError("oversize v1 envelope")
    row = json.loads(payload, object_pairs_hook=unique)
    camera, channels = TOPICS[topic]
    if (
        not isinstance(row, dict)
        or row["camera"] != camera
        or row["schema"] != f"oasis.{camera}.optical/1"
        or row["source"] not in ("native", "decoded")
        or row.get("received_ns") is not None
    ):
        raise ValueError("wrong channel or version")
    bit = integer(row.get("source_id", row.get("source_bit", 1)))
    if bit not in channels or integer(row.get("source_bit", bit)) != bit:
        raise ValueError("wrong sensor")
    revision = integer(row["revision"], 1, 2**32 - 1)
    if (row["parent"] is None) != (revision == 1):
        raise ValueError("missing or unexpected parent")
    stamp = integer(row["exposure_ns"], 1)
    done = integer(row["done_ns"], stamp)
    published = row.get("publication_ns", row.get("published_ns"))
    available = integer(row["available_mono_ns"], 1)
    start = integer(row["start_mono_ns"], available)
    registration = row.get("registration", {})
    if not isinstance(registration, dict):
        raise ValueError("registration")
    status = STATUS[row["status"]]
    candidates = row.get("candidates", [])
    if camera == "station" and type(candidates) is int:
        # Station v1 counts hypotheses. Keep its sole reported point, even
        # when physical variance is unavailable and fusion must abstain.
        candidates = [dict(row, support=None)] if row.get("s_m") is not None else []
    if not isinstance(candidates, list) or len(candidates) > 2:
        raise ValueError("candidate count")
    peaks = []
    for c in candidates:
        if not isinstance(c, dict):
            raise ValueError("candidate")
        peak: dict[str, Any] = {
            k: number(c.get(k))
            for k in (
                "s_m",
                "scale_m",
                "variance_m2",
                "shared_m",
                "score",
                "likelihood",
                "support",
                "u_px",
                "v_px",
                "depth_m",
            )
        }
        peak["common_id"] = text(c.get("common_id") or "")
        peaks.append(peak)
    packed = row.get("corridor_u8")
    corridor = row.get("corridor", [])
    if packed is not None:
        if corridor:
            raise ValueError("competing occupancy encodings")
        corridor = [v / 255.0 for v in base64.b64decode(packed, validate=True)]
    if (
        not isinstance(corridor, list)
        or len(corridor) > 6144
        or len(corridor) % 3
        or (corridor and bit != 8)
        or any(not 0 <= number(v) <= 1 for v in corridor)
    ):
        raise ValueError("invalid depth corridor")
    survey = row.get("track_sha256")
    return {
        "version": 1,
        "source_bit": bit,
        "native": row["source"] == "native",
        "generation": integer(row["generation"], 0, 2**64 - 1),
        "frame_sequence": integer(row["sequence"], 0, 2**64 - 1),
        "sensor_ns": integer(row["sensor_ns"], 1),
        "clock_id": text(row.get("clock", "unspecified"), 64),
        "publisher_id": text(row.get("publisher") or gid),
        "detector": text(row["detector"]),
        "continuous": flag(row["continuous"]),
        "exposure_ns": stamp,
        "aperture_ns": (
            -1 if row.get("aperture_ns") is None else integer(row["aperture_ns"], 1)
        ),
        "timing_sd_ns": number(row.get("timing_sd_ns")),
        "digest": hashlib.sha256(raw).hexdigest(),
        "parent": digest(row["parent"]) if revision > 1 else "",
        "revision": revision,
        "calibration": digest(row["calibration"]),
        "track_sha256": digest(survey) if survey is not None else "",
        "registration_id": text(registration.get("id") or ""),
        "registration_source": text(registration.get("provenance") or "", 128),
        "registration_age_ns": (
            -1
            if registration.get("age_ns") is None
            else integer(registration["age_ns"])
        ),
        "registered": flag(registration.get("valid", False)),
        "confidence": number(registration.get("confidence")),
        "status": status,
        "supported": flag(row["support"]),
        "candidates": peaks,
        "corridor": list(map(float, corridor)),
        "quantized": packed is not None,
        "available_mono_ns": available,
        "start_mono_ns": start,
        "done_mono_ns": integer(row["done_mono_ns"], start),
        "done_ns": done,
        "published_ns": integer(published, done) if published is not None else 0,
        "received_ns": integer(receipt, 1),
    }


def packet(values: dict[str, Any]) -> Any:
    from oasis_msgs.msg import OpticalMeasurement
    from oasis_msgs.msg import OpticalPeak

    peaks = [OpticalPeak(**c) for c in values["candidates"]]
    return OpticalMeasurement(**dict(values, candidates=peaks))


def main() -> None:
    import rclpy
    from rclpy.qos import QoSProfile
    from rclpy.qos import ReliabilityPolicy
    from std_msgs.msg import String

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path)
    parser.add_argument("--seconds", type=int, required=True)
    parser.add_argument("--topic", action="append", choices=TOPICS, required=True)
    parser.add_argument("--bridge", action="store_true")
    args = parser.parse_args()
    if args.seconds <= 0:
        parser.error("Provide a positive duration")
    with args.archive.open("x", encoding="utf-8") as output, rclpy.init(args=[]):
        node = rclpy.create_node(
            "train_optical_receiver",
            enable_rosout=False,
            start_parameter_services=False,
        )
        qos = QoSProfile(depth=8, reliability=ReliabilityPolicy.BEST_EFFORT)
        pub = None
        if args.bridge:
            from oasis_msgs.msg import OpticalMeasurement

            pub = node.create_publisher(
                OpticalMeasurement,
                "/oasis/boxcar/optical/native",
                QoSProfile(depth=32, reliability=ReliabilityPolicy.BEST_EFFORT),
            )

        def on_topic(topic: str) -> Any:
            def receive(message: String, info: Any) -> None:
                now = time.time_ns()
                gid = bytes(info["publisher_gid"]["data"]).hex()
                row = {
                    "topic": topic,
                    "received_ns": now,
                    "gid": gid,
                    "payload": message.data,
                    "dds_source_ns": info["source_timestamp"],
                    "dds_received_ns": info["received_timestamp"],
                    "publication_sequence": info.get("publication_sequence_number"),
                }
                try:
                    values = fields(topic, message.data, now, gid)
                    row.update(digest=values["digest"], source_bit=values["source_bit"])
                    if pub:
                        pub.publish(packet(values))
                        row.update(bridged_ns=time.time_ns())
                except (
                    KeyError,
                    TypeError,
                    AssertionError,
                    ValueError,
                    OverflowError,
                    RecursionError,
                ) as exc:
                    row.update(rejection=str(exc))
                print(json.dumps(row, separators=(",", ":")), file=output)

            return receive

        try:
            for topic in dict.fromkeys(args.topic):
                node.create_subscription(String, topic, on_topic(topic), qos)
            end = time.monotonic() + args.seconds
            while rclpy.ok() and time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.1)
        finally:
            node.destroy_node()


if __name__ == "__main__":
    main()
