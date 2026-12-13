################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Report observed state changes and data quality without issuing commands."""

from __future__ import annotations

import json
import math
from collections import Counter
from typing import Any
from typing import TextIO

from oasis_control.train import topics
from oasis_control.train.passages import PassageDetector
from oasis_control.train.passages import Transition
from oasis_control.train.record import Record
from oasis_control.train.record import encode


# All periodic Station signals are normally at least 10 Hz. Allow ten
# nominal periods for discovery stalls and transport delays
SILENCE_NS: int = 1_000_000_000

# The supply divider is wired to A0. A normalized full-scale ADC reading
# provides only a bound, even if the conductor reports zero uncertainty
SUPPLY_PIN: int = 0


class Monitor:
    """Inspect native records once, in recorder order."""

    def __init__(self, events: TextIO, detector: PassageDetector) -> None:
        self.events: TextIO = events
        self.detector: PassageDetector = detector
        self.counts: Counter[str] = Counter()
        self.event_counts: Counter[str] = Counter()
        self.last: dict[str, Record] = {}
        self.values: dict[tuple[str, str], Any] = {}
        self.max_gap_ns: dict[str, int] = {}
        self.saturated: int = 0
        self.faults: Counter[str] = Counter()
        self.first_fault_counts: dict[str, int] = {}
        self.first_ns: dict[str, int] = {}
        self.breaks: list[int] = []
        self.motion: list[tuple[int, str]] = []

    def emit(
        self,
        kind: str,
        topic: str,
        received_ns: int,
        source_ns: int | None,
        **details: Any,
    ) -> None:
        self.event_counts[kind] += 1
        self.events.write(
            encode(
                dict(
                    kind=kind,
                    topic=topic,
                    received_ns=received_ns,
                    source_ns=source_ns,
                    **details,
                )
            )
            + "\n"
        )

    def _transition(self, edge: Transition) -> None:
        self.emit(
            f"checkerboard_{edge.kind}",
            topics.CHECKERBOARD,
            edge.received_ns,
            edge.source_ns,
        )
        if edge.kind not in (
            "visible",
            "obscured",
            "initial_visible",
            "initial_obscured",
            "debounced",
        ):
            self.breaks.append(edge.received_ns)

    def _change(self, record: Record, name: str, value: Any) -> None:
        key: tuple[str, str] = (record.topic, name)
        if key not in self.values or value != self.values[key]:
            self.emit(
                name,
                record.topic,
                record.received_ns,
                record.source_ns,
                previous=self.values.get(key),
                value=value,
                initial=key not in self.values,
            )
            self.values[key] = value

    def _timing(self, record: Record) -> None:
        topic: str = record.topic
        now: int = record.received_ns
        stamp: int | None = record.source_ns
        previous: Record | None = self.last.get(topic)
        if topic == topics.TRACTION and (not stamp or abs(now - stamp) > SILENCE_NS):
            self.breaks.append(now)
        if not stamp:
            self.emit("missing_source_stamp", topic, now, stamp)
        elif abs(now - stamp) > SILENCE_NS:
            self.emit("stale_or_clock_skew", topic, now, stamp, age_ns=now - stamp)
        if previous is None:
            return
        gap: int = now - previous.received_ns
        self.max_gap_ns[topic] = max(self.max_gap_ns.get(topic, 0), gap)
        reason: str | None = None
        if record.publisher != previous.publisher:
            reason = "publisher_changed"
        elif (
            record.sequence is not None
            and previous.sequence is not None
            and record.sequence != previous.sequence + 1
        ):
            reason = "sequence_discontinuity"
        elif gap < 0 or (stamp and previous.source_ns and stamp <= previous.source_ns):
            reason = "clock_discontinuity"
        if reason:
            self.emit(
                reason,
                topic,
                now,
                stamp,
                previous_sequence=previous.sequence,
                sequence=record.sequence,
            )
            if topic == topics.CHECKERBOARD:
                self._transition(self.detector.interrupt(reason, now))
        if topic not in topics.EVENT_TOPICS and gap > SILENCE_NS:
            self.emit("silence", topic, now, stamp, gap_ns=gap)
        if topic == topics.TRACTION and (reason or gap > SILENCE_NS):
            self.breaks.append(now)

    def observe(self, record: Record) -> None:
        self._timing(record)
        topic: str = record.topic
        self.first_ns.setdefault(topic, record.received_ns)
        self.last[topic] = record
        self.counts[topic] += 1
        msg: dict[str, Any] = record.message

        if topic == topics.CHECKERBOARD:
            for edge in self.detector.observe(
                msg["data"], record.source_ns, record.received_ns
            ):
                self._transition(edge)
        elif topic == topics.TRACTION_EVENT:
            try:
                event: dict[str, Any] = json.loads(msg["data"])
                self.emit(
                    "traction_event",
                    topic,
                    record.received_ns,
                    record.source_ns,
                    transition=event,
                )
            except (KeyError, ValueError, TypeError):
                self.emit(
                    "invalid_traction_event",
                    topic,
                    record.received_ns,
                    record.source_ns,
                )
        elif topic == topics.STATUS:
            for field in ("owner", "owner_id", "permitted", "reason", "stop_reason"):
                self._change(record, field, msg[field])
        elif topic == topics.TRACTION:
            for field in ("mode", "estop", "awaiting_neutral", "reverse"):
                self._change(record, field, msg[field])
            if record.source_ns:
                state: str = "reverse" if msg["reverse"] else "forward"
                if (
                    msg["estop"]
                    or msg["awaiting_neutral"]
                    or msg["mode"] == "park"
                    or not msg["duty_cycle"]
                ):
                    state = "inhibited_or_stopped"
                self.motion.append((record.source_ns, state))
        elif topic in (topics.ESTOP, topics.KID):
            self._change(record, topic.rsplit("/", 1)[1], msg["data"])
        elif topic == topics.CONDUCTOR:
            for field in ("motor_ff1_count", "motor_ff2_count"):
                count: int = msg[field]
                self.first_fault_counts.setdefault(field, count)
                previous: int = self.values.get((topic, field), count)
                if count > previous:
                    self.faults[field] += count - previous
                elif count < previous:
                    self.emit(
                        "counter_reset",
                        topic,
                        record.received_ns,
                        record.source_ns,
                        field=field,
                    )
                self._change(record, field, count)
        elif topic in topics.METERS:
            if msg["overcurrent"]:
                self.faults[f"{topic}/overcurrent_samples"] += 1
            if msg["status"] != 0:
                self.faults[f"{topic}/non_ok_samples"] += 1
            self._change(record, "meter_status", msg["status"])
            self._change(record, "overcurrent", msg["overcurrent"])
            self._change(
                record,
                "nonfinite_meter",
                not all(
                    math.isfinite(msg[key]) for key in ("current", "voltage", "power")
                ),
            )
        elif topic == topics.ADC:
            for reading in msg["readings"]:
                if reading["analog_pin"] == SUPPLY_PIN:
                    clipped: bool = reading["analog_value"] >= 1.0
                    self.saturated += int(clipped)
                    self._change(record, "supply_adc_saturated", clipped)

    def finish(self, end_ns: int) -> None:
        for edge in self.detector.finish(end_ns):
            self._transition(edge)
        for topic in sorted(topics.TOPICS.keys() - topics.EVENT_TOPICS):
            last: Record | None = self.last.get(topic)
            if last is None:
                self.emit("missing_stream", topic, end_ns, None)
            elif end_ns - last.received_ns > SILENCE_NS:
                self.emit(
                    "stale_stream",
                    topic,
                    end_ns,
                    last.source_ns,
                    gap_ns=end_ns - last.received_ns,
                )
