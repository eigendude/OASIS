################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Causal shadow supervision of plain observation records. No ROS or control."""

from __future__ import annotations

import math
from collections import deque
from typing import Any

from oasis_control.train import topics
from oasis_control.train.electrical import Electrical
from oasis_control.train.electrical import Pair
from oasis_control.train.incidents import MS
from oasis_control.train.incidents import Conditions
from oasis_control.train.incidents import Incident
from oasis_control.train.incidents import Thresholds
from oasis_control.train.record import Record


# Streams used to establish safety evidence. Pin writes are event driven
REQUIRED: tuple[str, ...] = tuple(
    name for name in topics.TOPICS if name not in topics.EVENT_TOPICS
)
# Match the Station deadband of one thousandth of full travel
INPUT_EPSILON: float = 0.001

ReportKey = tuple[str, int]


def _number(value: Any) -> float:
    if type(value) not in (float, int) or not math.isfinite(value):
        raise ValueError("missing or nonfinite reading")
    return float(value)


def _flag(value: Any) -> bool:
    if not isinstance(value, bool):
        raise ValueError("invalid flag")
    return value


def _stamp(message: dict[str, Any]) -> int:
    stamp: dict[str, int] = message["header"]["stamp"]
    sec: int = stamp["sec"]
    nano: int = stamp["nanosec"]
    if (
        not isinstance(sec, int)
        or not isinstance(nano, int)
        or not 0 <= nano < 1_000_000_000
    ):
        raise ValueError("invalid header stamp")
    return sec * 1_000_000_000 + nano


class _Controllers:
    """Join by original device and report stamp, including decision-first arrival."""

    def __init__(self, cfg: Thresholds, events: Conditions) -> None:
        self.cfg: Thresholds = cfg
        self.events: Conditions = events
        self.last: dict[str, int] = {}
        self.seen: dict[str, int] = {}
        self.ready: int = events.now + cfg.discovery_ms * MS
        self.pending: deque[tuple[int, ReportKey, bool]] = deque()
        self.decisions: dict[ReportKey, tuple[int, bool, str]] = {}

    def report(self, msg: dict[str, Any], stamp: int) -> None:
        address: str = msg["address"]
        buttons: set[str] = {
            b["name"] for b in msg["digital_buttons"] if b["pressed"] == 1
        }
        trigger: bool = any(
            abs(_number(b["magnitude"])) > INPUT_EPSILON
            for b in msg["analog_buttons"]
            if b["name"] in ("lefttrigger", "righttrigger")
        )
        stick: bool = self.events.mode == "kid" and any(
            abs(_number(s["y"])) > INPUT_EPSILON for s in msg.get("analog_sticks", [])
        )
        if not isinstance(address, str) or not address:
            raise ValueError("missing controller identity")
        if stamp <= self.seen.get(address, 0):
            raise ValueError("non-increasing report stamp")
        self.seen[address] = stamp
        self.events.end(("controller_gap", address), "reports_resumed")
        # Initial discovery can deliver a backlog of old idle reports
        fresh: bool = self.events.now - stamp < self.cfg.controller_ms * MS
        if fresh and (
            trigger
            or stick
            or buttons.intersection(("a", "x"))
            or self.events.mode in ("hold", "park")
        ):
            self.last[address] = stamp
        else:
            self.last.pop(address, None)
        self.pending.append((self.events.now, (address, stamp), trigger or stick))

    def decision(self, msg: dict[str, Any], inhibited: bool) -> None:
        address: str = msg["input_address"]
        if address:
            if not isinstance(address, str) or not isinstance(
                msg["input_stamp_ns"], int
            ):
                raise ValueError("invalid decision identity")
            key: ReportKey = (address, msg["input_stamp_ns"])
            accepted: bool = _flag(msg["input_accepted"])
            reason: str = (
                "estop" if msg["estop"] else "neutral" if inhibited else "driver_gate"
            )
            self.decisions[key] = (self.events.now, accepted, reason)

    def advance(self) -> None:
        now: int = self.events.now
        for address, ts in self.last.items():
            deadline: int = ts + self.cfg.controller_ms * MS
            if now >= max(self.ready, deadline):
                self.events.check(
                    "controller_gap", address, True, deadline, last_report_ns=ts
                )
        cutoff: int = now - self.cfg.decision_ms * MS
        while self.pending:
            receipt, key, requested = self.pending[0]
            result: tuple[int, bool, str] | None = self.decisions.get(key)
            if result is None and receipt > cutoff:
                break
            self.pending.popleft()
            address, stamp = key
            if not requested:
                if result is not None and result[1]:
                    self.events.end(("command_rejected", address), "accepted")
                    self.events.end(("decision_missing", address), "accepted")
                continue
            self.events.check(
                "decision_missing",
                address,
                result is None,
                stamp,
                count=self.cfg.rejected_reports,
            )
            if result is None:
                self.events.pending.pop(("command_rejected", address), None)
            else:
                _, accepted, reason = result
                self.events.check(
                    "command_rejected",
                    address,
                    not accepted,
                    stamp,
                    count=self.cfg.rejected_reports,
                    gate=reason,
                )
        while self.decisions:
            first: ReportKey = next(iter(self.decisions))
            if self.decisions[first][0] > cutoff:
                break
            del self.decisions[first]


class TrainDetector:
    """Feed records in receipt order and advance during silence, in Unix ns.

    Each update returns only new and closed incidents. A negative or skipped
    observation is never a measured zero. Independent detectors can follow
    different trains or logs without shared state.
    """

    def __init__(self, start_ns: int, limits: Thresholds = Thresholds()) -> None:
        self.cfg: Thresholds = limits
        self.state: Conditions = Conditions()
        self.state.now = start_ns
        self.electrical: Electrical = Electrical(limits, self.state)
        self._controllers: _Controllers = _Controllers(limits, self.state)
        self._ready_ns: int = start_ns + limits.discovery_ms * MS
        self._last: dict[str, int] = {}
        self._previous: dict[str, Record] = {}
        self._stamps: dict[str, int] = {}
        self._meters: dict[int, dict[str, float]] = {}
        self._paired: int | None = None
        self._faults: dict[str, int] = {}
        self.saturated: int = 0
        self.pairs: int = 0

    def _invalidate(self, topic: str) -> None:
        if topic in topics.METERS:
            self._meters.clear()
            self.electrical.break_pairs("evidence_lost")
            self.state.end(("high_current", topic), "evidence_lost")
        elif topic in (topics.TRACTION, topics.CONDUCTOR):
            self.electrical.reset()
        elif topic == topics.ADC:
            self.electrical.lose_voltage()

    def _advance(self, now: int) -> None:
        if now < self.state.now:
            raise ValueError("Observer clock moved backwards")
        self.state.now = now
        for topic in REQUIRED:
            if topic == topics.INPUT and self._controllers.last:
                continue
            timeout: int = (
                self.cfg.idle_controller_ms
                if topic in (topics.INPUT, topics.IMU)
                else self.cfg.stale_ms
            )
            stamp: int | None = self._last.get(topic)
            deadline: int = self._ready_ns if stamp is None else stamp + timeout * MS
            if now > deadline and ("telemetry_gap", topic) not in self.state.active:
                self._invalidate(topic)
                self.state.check(
                    "telemetry_gap", topic, True, deadline, last_received_ns=stamp
                )
        self._controllers.advance()
        if self._meters and now - min(self._meters) > self.cfg.stale_ms * MS:
            oldest: int = min(self._meters)
            self._meters = {
                ts: row
                for ts, row in self._meters.items()
                if now - ts <= self.cfg.stale_ms * MS
            }
            self.electrical.break_pairs("evidence_lost")
            self.state.check("unpaired_meters", "feeders", True, oldest)

    def advance(self, now_ns: int) -> list[Incident]:
        """Check timeouts even if every publisher is silent."""
        self._advance(now_ns)
        return self.state.changes()

    def update(self, record: Record) -> list[Incident]:
        topic: str = record.topic
        now: int = record.received_ns
        self._advance(now)
        if topic not in REQUIRED:
            return self.state.changes()
        prev: Record | None = self._previous.get(topic)
        self._previous[topic] = record
        if prev:
            discontinuity: bool = record.publisher != prev.publisher or (
                record.sequence is not None
                and prev.sequence is not None
                and record.sequence != prev.sequence + 1
            )
            if discontinuity:
                self._invalidate(topic)
                if prev.publisher != record.publisher:
                    self._stamps.pop(topic, None)
                    if topic in topics.METERS:
                        self._paired = None
                    if topic == topics.CONDUCTOR:
                        self._faults.clear()
            self.state.check(
                "stream_break",
                topic,
                discontinuity,
                now,
                previous_sequence=prev.sequence,
                sequence=record.sequence,
            )
        try:
            # Scalar snapshots have no header. Prefer DDS publication time
            # and use receipt for freshness if the middleware omits it
            scalar: bool = topic in (
                topics.CHECKERBOARD,
                topics.KID,
                topics.ESTOP,
                topics.SUPPLY,
                topics.VOLTAGE,
            )
            stamp: int = (record.source_ns or now) if scalar else _stamp(record.message)
            if stamp <= 0 or abs(now - stamp) > self.cfg.stale_ms * MS:
                raise ValueError("stale sample or clock skew")
            if topic != topics.INPUT and stamp <= self._stamps.get(topic, 0):
                raise ValueError("duplicate or out-of-order stamp")
            self._sample(topic, stamp, record.message)
        except (
            KeyError,
            TypeError,
            ValueError,
            OverflowError,
            AttributeError,
        ) as error:
            self._invalidate(topic)
            self.state.check("invalid_telemetry", topic, True, now, detail=str(error))
        else:
            self._last[topic] = now
            self._stamps[topic] = stamp
            self.state.end(("invalid_telemetry", topic), "valid_sample")
            self.state.end(("telemetry_gap", topic), "reports_resumed")
        self._controllers.advance()
        return self.state.changes()

    def _sample(self, topic: str, stamp: int, msg: dict[str, Any]) -> None:
        if topic == topics.INPUT:
            self._controllers.report(msg, stamp)
        elif topic in (topics.CHECKERBOARD, topics.ESTOP, topics.KID):
            _flag(msg["data"])
        elif topic in (topics.SUPPLY, topics.VOLTAGE):
            _number(msg["data"])
        elif topic == topics.IMU:
            # Only continuity is used for the independent input heartbeat
            return
        elif topic == topics.TRACTION:
            mode: str = msg["mode"]
            if mode not in ("park", "kid", "hold", "free"):
                raise ValueError("unknown mode")
            stop: bool = _flag(msg["estop"]) or _flag(msg["awaiting_neutral"])
            _number(msg["requested_command"])
            if abs(_number(msg["duty_cycle"])) > 1:
                raise ValueError("invalid signed duty")
            target: float = _number(msg["target_voltage"])
            self._controllers.decision(msg, stop)
            self.electrical.command(stamp, target, mode, stop)
        elif topic == topics.CONDUCTOR:
            for name in ("motor_ff1_count", "motor_ff2_count"):
                count: int = msg[name]
                if type(count) is not int or count < 0:
                    raise ValueError("invalid fault counter")
                old: int = self._faults.get(name, count)
                self._faults[name] = count
                self.state.check(
                    "driver_fault",
                    name,
                    count > old,
                    stamp,
                    severity="critical",
                    resolution="counter_stable",
                    increase=count - old,
                )
                self.state.check("counter_reset", name, count < old, stamp)
            voltage: float = _number(msg["motor_voltage"])
            # A freshly republished snapshot can still hold a stale ADC value
            if not any(
                (kind, topics.ADC) in self.state.active
                for kind in ("telemetry_gap", "invalid_telemetry")
            ):
                self.electrical.rail(stamp, voltage)
        elif topic == topics.ADC:
            # Known A0 clipping is a quality count, never a voltage input
            readings: dict[int, float] = {
                r["analog_pin"]: _number(r["analog_value"]) for r in msg["readings"]
            }
            self.saturated += int(readings[0] >= 1.0)
            # A3 and A4 are the normalized negative and positive rail legs
            if not all(0 <= readings[pin] < 1.0 for pin in (3, 4)):
                raise ValueError("invalid or clipped differential ADC")
        else:
            self._meter(topic, stamp, msg)

    def _meter(self, topic: str, stamp: int, msg: dict[str, Any]) -> None:
        cfg: Thresholds = self.cfg
        self.state.check(
            "overcurrent", topic, _flag(msg["overcurrent"]), stamp, severity="critical"
        )
        if msg["status"] != 0:
            raise ValueError("meter status " + str(msg["status"]))
        current: float = _number(msg["current"])
        if current < 0 or _number(msg["voltage"]) < 0:
            raise ValueError("negative RMS magnitude")
        _number(msg["power"])
        high: float = (
            cfg.station_high_a if topic == topics.METERS[0] else cfg.far_high_a
        )
        if stamp - self._stamps.get(topic, stamp) > cfg.continuity_ms * MS:
            self.state.end(("high_current", topic), "evidence_lost")
        self.state.check(
            "high_current",
            topic,
            current > high,
            stamp,
            count=cfg.high_samples,
            current_a=current,
            limit_a=high,
        )
        values: dict[str, float] = self._meters.setdefault(stamp, {})
        values[topic] = current
        if len(values) == 2:
            del self._meters[stamp]
            if self._paired is not None and stamp <= self._paired:
                raise ValueError("non-increasing pair")
            self._paired = stamp
            # Once both ordered streams have advanced, older orphans
            # cannot acquire a partner. Do not join across the gap
            orphans: list[int] = [ts for ts in self._meters if ts < stamp]
            if orphans:
                self.electrical.break_pairs("evidence_lost")
                self.state.check("unpaired_meters", "feeders", True, min(orphans))
                for ts in orphans:
                    del self._meters[ts]
            self.state.end(("unpaired_meters", "feeders"), "pair_received")
            self.pairs += 1
            self.electrical.pair(
                Pair(stamp, values[topics.METERS[0]], values[topics.METERS[1]])
            )
