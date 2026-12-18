################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Two independent foreground roles for a single supervised clearance."""

from __future__ import annotations

import argparse
import gc
import hashlib
import json
import os
import re
import signal
import time
import uuid
from collections.abc import Callable
from contextlib import nullcontext
from pathlib import Path
from types import FrameType
from typing import Any

import rclpy
from rcl_interfaces.srv import GetParameters
from rclpy.client import Client
from rclpy.executors import SingleThreadedExecutor
from rclpy.impl.implementation_singleton import rclpy_implementation as _rclpy
from rclpy.node import Node
from rclpy.parameter import parameter_value_to_python
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from rclpy.serialization import deserialize_message
from rclpy.signals import SignalHandlerOptions
from rclpy.subscription import MessageInfo
from rclpy.subscription import Subscription
from rclpy.task import Future
from rosidl_runtime_py.utilities import get_message

from oasis_control.nodes.clear_recording import POST_NS
from oasis_control.nodes.clear_recording import PRE_NS
from oasis_control.nodes.clear_recording import ClearRecording
from oasis_control.ros.traction_client import TractionClient
from oasis_control.ros.train_topics import capture_topics
from oasis_control.train import session
from oasis_control.train import topics
from oasis_control.train.campaign import Campaign
from oasis_control.train.clear import COMMAND
from oasis_control.train.clear import REQUIRED
from oasis_control.train.clear import TARGET
from oasis_control.train.clear import WAIT_NS
from oasis_control.train.clear import Clearance
from oasis_control.train.clear import Request
from oasis_control.train.delivery import DecisionTrace
from oasis_control.train.delivery import pending_control
from oasis_control.train.drive import Profile
from oasis_control.train.drive import RouteDrive
from oasis_control.train.falcon import FALCON
from oasis_control.train.falcon import FalconArcReturn
from oasis_control.train.falcon import FalconReturn
from oasis_control.train.falcon import FrontReturn
from oasis_control.train.flying import Flying
from oasis_control.train.grant import Grant
from oasis_control.train.grant import mission_matches
from oasis_control.train.grant import purpose_matches
from oasis_control.train.grant import release_position
from oasis_control.train.initialization import CAMPAIGN_STANDBY_NS
from oasis_control.train.initialization import ZERO_VOLTS
from oasis_control.train.lap import Dock
from oasis_control.train.lap import Lap
from oasis_control.train.lap import LeftDock
from oasis_control.train.mission import StationMission
from oasis_control.train.outcome import outcome
from oasis_control.train.pace import Pace
from oasis_control.train.placement import FRESH_NS
from oasis_control.train.record import Record
from oasis_control.train.record import encode
from oasis_control.train.recovery import Handoff
from oasis_control.train.recovery import Pickup
from oasis_control.train.reposition import MOTION
from oasis_control.train.reposition import REVERSE
from oasis_control.train.reposition import RoundTrip
from oasis_control.train.step import CoveredStep
from oasis_control.train.wall import WALL
from oasis_control.train.wall import ApexReturn
from oasis_control.train.wall import BarrierReturn
from oasis_control.train.wall import BendReturn
from oasis_control.train.wall import BendWatch
from oasis_control.train.wall import CrossoverReturn
from oasis_control.train.wall import CurveReturn
from oasis_control.train.wall import FinalTurnRelease
from oasis_control.train.wall import FinalTurnReturn
from oasis_control.train.wall import OutboundReturn
from oasis_control.train.wall import SpacecraftReturn
from oasis_control.train.wall import WallReturn
from oasis_msgs.msg import TractionStatus


# Check all deadlines at least every 10 ms under a responsive executor
POLL: float = 0.01
# The camera crosses the decoder and LAN first. Then take a queued board
# transition before the status acknowledging the driver's zero setpoint.
# A zero without a delivered transition still terminates the experiment.
REPOSITION_INPUTS: tuple[str, ...] = (MOTION, topics.CHECKERBOARD) + tuple(
    key for key in REQUIRED if key != topics.CHECKERBOARD
)


def _fields(msg: Any) -> dict[str, Any]:
    """Extract only native fields needed by the gate, retaining original CDR."""
    if hasattr(msg, "digital_buttons"):
        # The PS5 is the fastest required stream. Avoid reflecting over
        # every nested ROS type on every report. Preserve the original CDR
        # and extract all fields consumed by Evidence, including B and A.
        stamp = msg.header.stamp
        return {
            "header": {"stamp": {"sec": stamp.sec, "nanosec": stamp.nanosec}},
            "address": msg.address,
            "digital_buttons": [
                {"name": b.name, "pressed": b.pressed} for b in msg.digital_buttons
            ],
            "analog_buttons": [
                {"name": a.name, "magnitude": a.magnitude} for a in msg.analog_buttons
            ],
            "analog_sticks": [{"x": a.x, "y": a.y} for a in msg.analog_sticks],
        }
    fields: dict[str, Any] = {
        name: getattr(msg, name) for name in msg.get_fields_and_field_types()
    }
    if "header" in fields:
        stamp = msg.header.stamp
        fields["header"] = {"stamp": {"sec": stamp.sec, "nanosec": stamp.nanosec}}
    if "readings" in fields:
        fields["readings"] = [
            {k: getattr(item, k) for k in item.get_fields_and_field_types()}
            for item in fields["readings"]
        ]
    return fields


class Participant:
    """An approved pair shares only native observations and Station decisions."""

    trace: DecisionTrace | None = None

    def __init__(
        self,
        node: Node,
        supervising: bool,
        mode: str,
        approval: Path,
        recording: ClearRecording | None = None,
        prefix: str = "",
        experiment: str = "clear",
        batch: int = 0,
        entry: str = "",
        motor: str = "",
        park_after: int = 0,
    ) -> None:
        self.motors = tuple(x.strip() for x in motor.split(",") if x.strip().isdigit())
        if len(self.motors) != len(motor.split(",")):
            self.motors = ()
        self.handoff: Handoff | None = None
        self.pickup_reported = False
        self.needs_nudge = False
        self.entry: str = entry
        self.experiment: str = experiment
        self.batch: int = batch
        self.park_after: int = park_after
        self.release_x = 0
        token = os.getenv("OASIS_TRAIN_PACE", "")
        self.pace = Pace.parse(token) if token else None
        self.drive_profile: Profile | None = None
        if digest := os.getenv("OASIS_DRIVE_SHA256"):
            if self.motors != ("01",) or experiment not in ("wall_return", "flying"):
                raise ValueError("Wrong motor or plan for route profile")
            blob: bytes = Path(os.environ["OASIS_DRIVE_PROFILE"]).read_bytes()
            if hashlib.sha256(blob).hexdigest() != digest:
                raise ValueError("Drive profile changed before standby")
            self.drive_profile = Profile(json.loads(blob))
        if self.pace:
            self.pace.validate_returns(park_after)
        if self.pace and self.motors != (self.pace.motor,):
            raise ValueError("Wrong motor or missing pace interval")
        self.voted: str = ""
        self.required: tuple[str, ...] = (
            REPOSITION_INPUTS if experiment != "clear" else REQUIRED
        )
        self.optional_pad = bool(
            entry and approval.suffix == ".active" and mode == "live"
        )
        if self.optional_pad:
            self.required = tuple(k for k in self.required if k != topics.INPUT)
        self.bend_watch = BendWatch()
        self.waiting_vision = False
        # For pace trials Hallway may veto a loaded cruise, never clear a
        # fault, establish a crossing or extend a motion deadline.
        if experiment == "wall_return" or self.pace:
            if (
                os.getenv("OASIS_TRAIN_CURVE") in ("falcon", "arc", "front")
                and experiment == "wall_return"
            ):
                self.required += (FALCON,)
            else:
                self.required += (WALL,)
                if self.pace:
                    self.required += (FALCON,)
        self.node: Node = node
        self.prefix: str = prefix
        self.last_board: int = 0
        self.last_output: int = 0
        self.supervising: bool = supervising
        self.mode: str = mode
        self.approval: Path = approval
        self.recording: ClearRecording | None = recording
        self.began: int = time.monotonic_ns()
        self.identity: str = ""
        self.approved: str = ""
        self.role: Clearance | None = None
        self.last: tuple[Any, ...] = ()
        self.reason: str = ""
        self.stopped: int = 0
        self.status: TractionStatus | None = None
        self.streams: dict[str, Subscription[Any]] = {}
        self.client: TractionClient = TractionClient(
            node,
            self._batch(topics.STATUS, TractionStatus),
            prefix + "/oasis/station",
            raw_status=True,
        )
        self.streams[topics.STATUS] = self.client.status
        self.parameters: (
            Client[GetParameters.Request, GetParameters.Response] | None
        ) = None
        self.pending: Future[Any] | None = None
        self.expected: dict[str, Any] = {}
        self.status_gid: str = ""
        self.decisions: dict[int, tuple[int, int]] = {}
        self.next_check: int = 0
        self.zero_requested: bool = False
        self.zero_measured: bool = False
        self.visible: bool = False
        qos: QoSProfile = QoSProfile(
            depth=256, reliability=ReliabilityPolicy.BEST_EFFORT
        )
        for topic, name in {
            **capture_topics(),
            **({FALCON: "std_msgs/msg/String"} if FALCON in self.required else {}),
            **({WALL: "std_msgs/msg/String"} if WALL in self.required else {}),
            COMMAND: "oasis_msgs/msg/TractionCommand",
            **({MOTION: "std_msgs/msg/String"} if experiment != "clear" else {}),
        }.items():
            if topic != topics.STATUS and (self.recording or topic in self.required):
                cls: type[Any] = get_message(name)
                self.streams[topic] = node.create_subscription(
                    cls,
                    prefix + topic,
                    self._batch(topic, cls),
                    qos,
                    raw=True,
                )

        # These raw subscriptions stay fixed for the participant's lifetime.
        # Only the one-shot parameter RPC needs an executor. Rebuilding an
        # executor wait set for every packet starved an already received
        # feeder sample on Station during READY.
        self._inputs: tuple[Subscription[Any], ...] = tuple(
            self.streams[key] for key in self.required
        ) + tuple(sub for key, sub in self.streams.items() if key not in self.required)
        self._capture_index: int = len(self.required)
        self._next_capture: int = 0
        self._due_wall: int = 0
        self._wait = _rclpy.WaitSet(
            len(self.required), 0, 0, 0, 0, 0, node.context.handle
        )

    def dispatch(self, executor: SingleThreadedExecutor) -> None:
        """Process ready safety inputs before recorder-only streams or renewal."""
        if self.pending is not None and not self.role and not self.stopped:
            # Waiting for the parameter response must not turn a burst of
            # standby traffic into an old input FIFO at role construction.
            # The executor and raw wait set share one thread. Spin for the
            # service, then perform a complete nonblocking-ready sweep.
            executor.spin_once(timeout_sec=0.0)
        # L94 had both halves of a scan in DDS before the sweep but
        # reached them after processing the camera and input burst.
        # Drain the earliest expiring control FIFO before the wait snapshot.
        if self.role and self.role.epoch and not self.stopped:
            self._refresh_due()
            if self.role.reason:
                return
        # As in rclpy.wait_for_message, wait() clears non-ready handles.
        # The executor and this wait set never take messages concurrently.
        self._wait.clear_entities()
        for sub in self._inputs[: len(self.required)]:
            self._wait.add_subscription(sub.handle)
        self._wait.wait(int(POLL * 1e9))
        # L83 spent 125 ms between input batches despite continuous
        # reception. Check the ordered FIFO during a long sweep instead
        # of waiting for all remaining sensors and the recorder. At most
        # two extra batches per sweep, each with the ordinary poll budget.
        # R55 had two Falcon exposures in DDS during a long sensor
        # sweep. Station and checkerboard freshness cannot tell us
        # whether the independent curve observation is about to expire.
        curve_checked = False
        checks = 2
        for index, channel in enumerate(self.required):
            if checks and channel != topics.INPUT and self._input_due():
                checks -= 1
                self._take(self.streams[topics.INPUT])
                if self.role and self.role.reason:
                    return
            if not curve_checked and FALCON in self.required and self._curve_due():
                curve_checked = True
                self._take(self.streams[FALCON])
                if self.role and self.role.reason:
                    return
            self._take_ready(index)
            if index == 0:
                self._check_arrival()
            if self.role and self.role.reason and not self.stopped:
                return

        self._check_arrival()

    def capture(self) -> None:
        """Drain only archive FIFOs after decisions, without waking the loop."""
        if not self.recording:
            return
        now: int = time.monotonic_ns()
        if now < self._next_capture:
            return
        if self.role and self.role.epoch and not self.stopped:
            # A slow synchronous publish may leave a backlog. Let the next
            # control sweep go first. The recorder FIFO stays intact.
            if any(
                self.role.inputs.deadlines.get(key, now) - now <= 100_000_000
                for key in (
                    topics.INPUT,
                    topics.STATUS,
                    topics.ADC,
                    topics.CONDUCTOR,
                    *topics.METERS,
                )
                if key in self.required
            ):
                return
        # At 15 ms the busiest archive topic usually holds one or two
        # reports. Leave the bounded raw FIFO intact across slow passes.
        self._next_capture = now + 15_000_000
        until: int = now + 3_000_000
        for _ in range(len(self._inputs) - len(self.required)):
            index = self._capture_index
            self._capture_index += 1
            if self._capture_index == len(self._inputs):
                self._capture_index = len(self.required)
            if self._take(self._inputs[index]) and time.monotonic_ns() >= until:
                self._next_capture = 0
                break

    def _curve_due(self) -> bool:
        role = self.role
        if not role or self.stopped or role.reason or not role.epoch:
            return False
        plan = role.plan
        if not isinstance(plan, FalconReturn) or not plan.launched or plan.exit_time:
            return False
        now = time.monotonic_ns()
        return plan.fresh_until - now <= 100_000_000 and all(
            end > now + int(POLL * 1e9) for _, end in self.decisions.values()
        )

    def _input_due(self) -> bool:
        role = self.role
        if not role or self.stopped or role.reason or not role.epoch:
            return False
        deadline = role.inputs.deadlines.get(topics.INPUT)
        if not deadline:
            return False
        now = time.monotonic_ns()
        return deadline - now <= 150_000_000 and all(
            end > now + int(POLL * 1e9) for _, end in self.decisions.values()
        )

    def _check_arrival(self) -> None:
        # The wait set is a snapshot. A frame can arrive during the sweep,
        # especially while processing a burst of manual reports. Check once
        # without sleeping before declaring an exposure gap. Keep FIFO order
        # and all ordinary callback, source and previous-receipt checks.
        if (
            self.required[0] != MOTION
            or self.stopped
            or not self.role
            or self.role.reason
            or not self.role.plan
            or min(
                self.role.plan.view.until,
                self.role.inputs.deadlines.get(topics.CHECKERBOARD, 0),
            )
            - time.monotonic_ns()
            > 30_000_000
        ):
            return
        # DDS readiness was sampled before the other callbacks. A status
        # callback itself evaluates clearance, before the renewal tick.
        # Read queued observations without waiting at BOTH decision points.
        for topic in (MOTION, topics.CHECKERBOARD, WALL, FALCON):
            if self.role.reason or self.stopped:
                break
            if topic in self.required:
                self._take(self.streams[topic])

    def _refresh_due(self) -> None:
        """Bound a nonblocking catch-up pass by the poll and command deadlines."""
        role = self.role
        if not role or not role.epoch or self.stopped or role.reason:
            return
        now = time.monotonic_ns()
        cutoff = min(
            now + int(POLL * 1e9),
            min((d for _, d in self.decisions.values()), default=now + FRESH_NS),
        )
        evidence = role.inputs
        # In L84 a late pass spent the budget on a newer stream while
        # the older half of a received pair waited. Service the earliest
        # expiring stream first. Do not backdate samples or extend leases.
        channels = (
            topics.INPUT,
            topics.STATUS,
            topics.ADC,
            topics.CONDUCTOR,
            *topics.METERS,
        )
        urgent = pending_control(evidence.deadlines, now, role.renew)
        ordered = sorted(
            (k for k in channels if k in self.required),
            key=lambda k: evidence.deadlines.get(k, 0),
        )
        # Service the affected input/status FIFO ahead of routine extra
        # scans, in the same 10 ms budget. Never skip an older report.
        for channel in (*urgent, *(k for k in ordered if k not in urgent)):
            now = time.monotonic_ns()
            if now >= cutoff or role.reason or self.stopped:
                return
            until = evidence.deadlines.get(channel, 0)
            if channel in topics.METERS and until <= min(
                evidence.deadlines.get(m, 0) for m in topics.METERS
            ):
                until = min(until, evidence.paired_until)
            # Leave time to drain a burst before the last poll. Prefer
            # the missing half, not an extra scan on the leading side.
            if channel in urgent or until - now <= 100_000_000:
                self._take(self.streams[channel])
        # A blocked publish in L90 stranded more than one ordered status.
        # Drain oldest-first, rotating streams within the same poll budget.
        # Run the normal callbacks, including every revoke and takeover.
        while urgent and not role.reason and not self.stopped:
            remaining = []
            for channel in urgent:
                now = time.monotonic_ns()
                if now >= cutoff or role.reason or self.stopped:
                    return
                if evidence.deadlines.get(channel, 0) - now <= 200_000_000:
                    # _batch drains at most eight records. Do not starve
                    # other streams or revisit low-frequency feeds.
                    if channel in (topics.STATUS, topics.INPUT) and self._take(
                        self.streams[channel]
                    ):
                        remaining.append(channel)
            urgent = tuple(remaining)

    def _take_ready(self, index: int) -> bool:
        if not self._wait.is_ready("subscription", index):
            return False
        return self._take(self._inputs[index])

    @staticmethod
    def _take(sub: Subscription[Any]) -> bool:
        pair: Any = sub.handle.take_message(sub.msg_type, True)
        if pair is None:
            return False
        sub.callback(*pair)
        return True

    def event(self, kind: str, **values: Any) -> None:
        if self.recording:
            self.recording.event(kind, **values)
        else:
            print(
                encode({"received_ns": time.time_ns(), "event": kind, **values}),
                flush=True,
            )

    def _batch(
        self, topic: str, cls: type[Any]
    ) -> Callable[[bytes, MessageInfo], None]:
        """Drain small bursts on this raw subscription on its sole executor."""
        callback = self._listener(topic, cls)

        def receive(raw: bytes, info: MessageInfo) -> None:
            start = time.time_ns()
            callback(raw, info)
            if self.trace:
                self.trace.dispatch(
                    topic,
                    int(info.get("source_timestamp") or 0),
                    int(info.get("received_timestamp") or 0),
                    start,
                    time.time_ns(),
                )

        def process(raw: bytes, info: MessageInfo) -> None:
            # ROS dispatches one sample per ready entity per round. A busy
            # status stream can otherwise lag behind several slower feeds.
            # Under contention the first PS5 callback can use up 3 ms,
            # limiting a 63 Hz stream to the loop rate. A two-report cap
            # cannot catch up after a 40 ms scheduling delay. Drain the
            # FIFO within the same 10 ms poll. L66 also saw timely
            # status receipts age out waiting behind queued status.
            # Preserve every acknowledgment in order. Never coalesce button edges
            # or change the source deadline to compensate for a backlog.
            start: int = time.monotonic_ns()
            receive(raw, info)
            stream: Subscription[Any] = self.streams[topic]
            with stream.handle:
                for _ in range(7):
                    budget: int = (
                        10_000_000
                        if topic in (topics.INPUT, topics.STATUS)
                        else 3_000_000
                    )
                    if time.monotonic_ns() - start >= budget or (
                        self.role and self.role.reason and not self.stopped
                    ):
                        break
                    pair: Any = stream.handle.take_message(cls, True)
                    if pair is None:
                        break
                    receive(*pair)

        return process

    def _listener(
        self, topic: str, cls: type[Any]
    ) -> Callable[[bytes, MessageInfo], None]:
        def receive(raw: bytes, info: MessageInfo) -> None:
            now: int = time.monotonic_ns()
            wall: int = time.time_ns()
            if self.recording:
                self.recording.observe(topic, raw, info, wall)
            if topic == topics.STATUS and not self.role:
                self.status = deserialize_message(raw, TractionStatus)
            if topic not in self.required or not self.role:
                return
            data: dict[str, Any] = _fields(deserialize_message(raw, cls))
            source: int = int(info.get("source_timestamp") or 0)
            gid: Any = info.get("publisher_gid")
            writer: str = bytes(gid["data"]).hex() if gid else ""
            if topic in (WALL, FALCON) and self.trace:
                self.trace.alternate(
                    "falcon" if topic == FALCON else "hallway",
                    data["data"],
                    source,
                    int(info.get("received_timestamp") or 0),
                    wall,
                )
            if topic == FALCON:
                track = self.role.plan
                if isinstance(track, FalconReturn) and not self.stopped:
                    issue = track.wall_frame(writer, data["data"], source, wall, now)
                    if issue:
                        self.role.stop(issue)
                elif (
                    isinstance(track, StationMission)
                    and track.exit_time
                    and not self.stopped
                ):
                    track.coverage.optical(
                        writer, data["data"], source, wall, now, track.exit_time
                    )
                return
            if topic == WALL:
                track = self.role.plan
                if isinstance(track, Flying) and track.drive and not self.stopped:
                    try:
                        match: dict[str, Any] = json.loads(data["data"])
                    except (ValueError, TypeError):
                        match = {}
                    track.drive.view.observe(writer, match, source, wall)
                if isinstance(track, StationMission) and not self.stopped:
                    track.coverage.hallway(writer, data["data"], source, wall, now)
                if isinstance(track, WallReturn) and not self.stopped:
                    issue = track.wall_frame(writer, data["data"], source, wall, now)
                    if issue:
                        self.role.stop(issue)
                if (
                    isinstance(track, (StationMission, OutboundReturn))
                    or (isinstance(track, BarrierReturn) and track.exit_time)
                ) and not self.stopped:
                    if (
                        track.active
                        and track.view.away
                        and not track.hold
                        and track.route.stage == 3
                        and not track.route.idle
                        and track.route.last
                        and 0 <= wall - track.route.last < FRESH_NS
                    ):
                        if self.bend_watch.stationary(
                            writer, data["data"], source, wall
                        ):
                            self.role.stop("bend_no_progress")
                    else:
                        self.bend_watch.window.clear()
                return
            if topic == topics.STATUS and writer != self.status_gid:
                self.role.stop("unexpected_conductor")
                return
            if self.stopped:
                if not 0 <= wall - source < FRESH_NS:
                    return
                if topic == topics.CHECKERBOARD:
                    if source <= self.role.inputs.stamps.get(topic, 0):
                        return
                    self.role.inputs.stamps[topic] = source
                    self.last_board = now + FRESH_NS - (wall - source)
                    self.visible = data["data"]
                if topic == topics.STATUS:
                    self.last_output = now + FRESH_NS - (wall - source)
                    self.zero_requested = not (
                        data["session"]
                        or data["permitted"]
                        or data["requested_voltage"]
                        or data["limited_voltage"]
                        or data["ramped_voltage"]
                        or data["duty_cycle"]
                    )
                    self.zero_measured = (
                        data["feedback_fresh"]
                        and abs(data["measured_voltage"]) <= ZERO_VOLTS
                    )
                    if (
                        self.handoff
                        and self.zero_requested
                        and self.zero_measured
                        and data["owner"] == "none"
                        and not data["estop"]
                        and not data["driver_fault"]
                        and data["epoch"] != self.handoff.epoch
                    ):
                        if self.handoff.notify_once(
                            self.approval.parent, released=True
                        ):
                            self.event(
                                "pickup_handoff",
                                motor=self.handoff.evidence.motor,
                                epoch=self.handoff.epoch,
                                zero=True,
                                released=True,
                                rear_mm=self.handoff.rear_mm,
                                needs_nudge=self.needs_nudge,
                            )
                        self.handoff = None
                return
            if topic == topics.STATUS and data["writer_gid"] == self.identity:
                expected: tuple[int, int] | None = self.decisions.pop(
                    data["sequence"], None
                )
                if expected and (
                    now >= expected[1]
                    or data["operation"] != expected[0]
                    or not data["accepted"]
                ):
                    self.role.stop(
                        data["reason"]
                        if not data["accepted"]
                        else "invalid_acknowledgment"
                    )
            if topic not in (MOTION, topics.CHECKERBOARD) and not (
                topic == topics.INPUT
                and any(b["pressed"] for b in data["digital_buttons"])
            ):
                self._check_arrival()
                now = time.monotonic_ns()
                wall = time.time_ns()
            previous = self.role.plan.view.stamp if self.role.plan else 0
            self.role.observe(
                Record(
                    topic,
                    wall,
                    data,
                    source,
                    dds_received_ns=info.get("received_timestamp"),
                    publisher=writer,
                ),
                now,
            )
            if (
                self.role.plan
                and (not self.role.start or self.role.plan.hold)
                and self.role.plan.view.waiting != self.waiting_vision
            ):
                self.waiting_vision = self.role.plan.view.waiting
                self.event(
                    "vision_wait" if self.waiting_vision else "vision_ready",
                    condition=(
                        "waiting for fresh vision"
                        if self.waiting_vision
                        else "fresh vision"
                    ),
                )
            if self.role.pickup and self.role.pickup.loss and not self.stopped:
                self.stop(self.role.pickup.loss.reason)
                return
            if (
                self.role.pickup
                and self.role.pickup.verified
                and not self.pickup_reported
            ):
                self.pickup_reported = True
                self.event("paired_load", scan_ns=self.role.pickup.verified)
            if (
                topic == MOTION
                and self.trace
                and self.role.plan
                and self.role.plan.view.stamp > previous
            ):
                self.trace.receive(
                    self.role.plan.view.stamp,
                    source,
                    int(info.get("received_timestamp") or 0),
                    wall,
                    time.time_ns(),
                )
            if topic == topics.STATUS and not self.role.reason:
                current: tuple[Any, ...] = tuple(
                    data[k]
                    for k in (
                        "epoch",
                        "session",
                        "permitted",
                        "phase",
                        "owner",
                        "owner_id",
                    )
                )
                if current != self.last:
                    self.last = current
                    if self.recording and data["phase"] == "ready":
                        self.recording.trigger()
                    self.event(
                        "station",
                        **{
                            k: data[k]
                            for k in (
                                "epoch",
                                "session",
                                "permitted",
                                "phase",
                                "owner",
                                "owner_id",
                                "prompt",
                                "stop_reason",
                            )
                        },
                    )

        return receive

    def _standby(self, now: int) -> None:
        limit: int = CAMPAIGN_STANDBY_NS if self.entry else WAIT_NS
        if now - self.began >= limit:
            self.reason = "standby_timeout"
            return
        if now < self.next_check:
            return
        # Poll discovery at 5 Hz only before any lease is created
        self.next_check = now + 200_000_000
        endpoints: dict[str, str] = {
            bytes(p.endpoint_gid).hex(): p.node_name
            for p in self.node.get_publishers_info_by_topic(self.prefix + COMMAND)
        }
        if not self.identity:
            matches: list[str] = [
                gid for gid, name in endpoints.items() if name == self.node.get_name()
            ]
            if len(matches) != 1:
                return
            self.identity = matches[0]
            self.event(
                "standby",
                gid=self.identity,
                mode=self.mode,
                role="supervisor" if self.supervising else "driver",
            )
        if self.approved and not self.approval.exists():
            self.reason = "approval_withdrawn"
            return
        if not self.approval.exists() or now - self.began < PRE_NS:
            return
        line: str = self.approval.read_text().strip()
        fields: list[str] = line.split()
        local: bool = bool(self.entry and self.approval.suffix == ".active")
        if local:
            grant: Grant = Grant.parse(line, self.approval.stem, now)
            if not self.status or self.status.epoch != grant.epoch:
                raise ValueError("Station epoch changed during admission")
            if not self.status.enabled:
                return
            if grant.study != (self.pace.elevated_wire if self.pace else ""):
                raise ValueError("Rolling plan differs from Station grant")
            fields = fields[:7]
        if (
            self.experiment
            in ("lap", "dock_left", "flyby", "flying", "wall_return", "covered_step")
            and not local
        ):
            raise ValueError("Lap requires a single-use local Station grant")
        if local and self.park_after:
            self.release_x = release_position(self.approval)
            if self.release_x and (self.motors != ("01",) or self.entry != "covered"):
                raise ValueError("Wrong consist or pose for bridge release")
        if local and not (
            purpose_matches(self.approval, line, self.experiment)
            and mission_matches(
                self.approval, line, self.park_after, self.pace, self.release_x
            )
        ):
            raise ValueError("Grant purpose mismatch")
        reposition: bool = self.experiment != "clear"
        if self.entry:
            if not fields or fields.pop() != self.entry:
                raise ValueError("Approval does not match campaign entry")
        if len(fields) != (6 if reposition else 4) or fields[:2] != [
            "reposition" if local and self.experiment != "flying" else self.experiment,
            self.mode,
        ]:
            raise ValueError("Expected approval for this exact experiment and mode")
        driver, supervisor = fields[2:4]
        if reposition:
            cameras: list[str] = [
                bytes(p.endpoint_gid).hex()
                for p in self.node.get_publishers_info_by_topic(self.prefix + MOTION)
            ]
            if fields[4] != str(self.batch) or cameras != [fields[5]]:
                raise ValueError(
                    "Check the approved trial count and unique camera writer"
                )
        if (
            self.identity != (supervisor if self.supervising else driver)
            or set(endpoints) != {driver, supervisor}
            or self.node.count_publishers(self.prefix + topics.STATUS) != 1
            or self.client.publisher.get_subscription_count() < 1
        ):
            raise ValueError("Check both approved writers and the single Station")
        # Verify the read-only policy on the actual status writer before acquiring
        (endpoint,) = self.node.get_publishers_info_by_topic(
            self.prefix + topics.STATUS
        )
        gid: str = bytes(endpoint.endpoint_gid).hex()
        if not self.parameters:
            self.status_gid = gid
            self.approved = line
            self.expected = {
                "autonomy.enabled": True,
                "autonomy.driver_gid": driver,
                "autonomy.supervisor_gid": supervisor,
                "autonomy.max_voltage": abs(REVERSE) if reposition else TARGET,
                "autonomy.batch_limit": self.batch,
                "autonomy.immediate_zero": reposition,
                "autonomy.acceleration": 1.0,
                "autonomy.deceleration": 2.0,
                "autonomy.settle_seconds": 2.0,
                "use_sim_time": False,
            }
            if self.entry:
                self.expected.update(
                    {"autonomy.campaign_start": self.entry, "autonomy.max_voltage": 3.0}
                )
            if local:
                # Only Station can acknowledge the hosts' private grant.
                # Startup parameters remain passive across all sessions.
                self.expected = {
                    "autonomy.grant_directory": str(self.approval.parent),
                    "autonomy.enabled": False,
                    "autonomy.settle_seconds": 2.0,
                    "use_sim_time": False,
                }
            self.parameters = self.node.create_client(
                GetParameters,
                endpoint.node_namespace.rstrip("/")
                + "/"
                + endpoint.node_name
                + "/get_parameters",
            )

        if self.status_gid != gid or line != self.approved:
            raise ValueError("Approval or conductor changed during verification")
        if self.pending is None:
            if self.parameters.service_is_ready():
                self.pending = self.parameters.call_async(
                    GetParameters.Request(names=list(self.expected))
                )
            return
        if not self.pending.done():
            return
        response: Any = self.pending.result()
        self.node.destroy_client(self.parameters)
        values: list[Any] = [parameter_value_to_python(v) for v in response.values]
        if values != list(self.expected.values()):
            raise ValueError("Station policy does not match this clearance")
        if (
            not self.status
            or not self.status.enabled
            or not self.status.feedback_fresh
            or self.status.driver_fault
            or self.status.estop
            or self.status.session
            or (self.supervising and self.status.permitted)
        ):
            raise ValueError("Expected idle, enabled, healthy Station")
        plan: RoundTrip | None = None
        if self.experiment == "wall_return":
            cameras = [
                bytes(p.endpoint_gid).hex()
                for p in self.node.get_publishers_info_by_topic(
                    self.prefix + (FALCON if FALCON in self.required else WALL)
                )
                if p.node_name
                == (
                    "registered_falcon_curve"
                    if FALCON in self.required
                    else "lap_hall_recorder"
                )
            ]
            if len(cameras) != 1 or cameras[0] == fields[5]:
                raise ValueError("Expected the dedicated Hallway source")
            recovery = (
                BendReturn
                if os.environ.get("OASIS_TRAIN_CURVE") == "bend"
                else (
                    CurveReturn
                    if os.environ.get("OASIS_TRAIN_CURVE") == "release"
                    else WallReturn
                )
            )
            if os.environ.get("OASIS_TRAIN_CURVE") == "outbound":
                recovery = OutboundReturn
            elif os.environ.get("OASIS_TRAIN_CURVE") == "spacecraft":
                recovery = SpacecraftReturn
            elif os.environ.get("OASIS_TRAIN_CURVE") == "final":
                recovery = FinalTurnReturn
            elif os.environ.get("OASIS_TRAIN_CURVE") == "final-release":
                recovery = FinalTurnRelease
            if os.getenv("OASIS_TRAIN_CURVE") == "falcon":
                recovery = FalconReturn
            elif os.getenv("OASIS_TRAIN_CURVE") == "arc":
                recovery = FalconArcReturn
            elif os.getenv("OASIS_TRAIN_CURVE") == "front":
                recovery = FrontReturn
            elif os.getenv("OASIS_TRAIN_CURVE") == "barrier":
                recovery = BarrierReturn
            elif os.getenv("OASIS_TRAIN_CURVE") == "apex":
                recovery = ApexReturn
            elif os.getenv("OASIS_TRAIN_CURVE") == "crossover":
                recovery = CrossoverReturn
            plan = recovery(fields[5], cameras[0])
        elif self.experiment == "covered_step":
            plan = CoveredStep(fields[5])
        elif self.experiment == "dock_left":
            plan = LeftDock(fields[5])
        elif self.experiment in ("flyby", "flying"):
            plan = (StationMission if self.park_after else Flying)(
                fields[5],
                single=self.experiment == "flyby",
                park_after=self.park_after,
                pace=self.pace,
            )
            if isinstance(plan, StationMission):
                plan.release_x = self.release_x
        elif self.experiment == "lap":
            plan = Dock(fields[5]) if self.entry == "clear" else Lap(fields[5])
        elif self.entry:
            plan = Campaign(fields[5], self.entry)
        elif reposition:
            plan = RoundTrip(self.batch, fields[5])
        if isinstance(plan, Flying) and self.drive_profile:
            plan.drive = RouteDrive(self.drive_profile)
        reseat_mm = None
        if local and self.mode == "live":
            if (
                self.approval.parent / "pickup.hold"
            ).exists() or self.approval.with_suffix(".recovery").exists():
                raise ValueError("Unresolved pickup loss")
            reseat = self.approval.with_suffix(".reseat")
            if reseat.exists():
                reseat_mm = float(reseat.read_text())
                if self.experiment != "flying" or not -200 <= reseat_mm <= 200:
                    raise ValueError("Invalid reseated position")
        self.role = Clearance(
            self.supervising,
            driver,
            supervisor,
            now,
            plan,
            pickup=Pickup(self.motors) if self.mode == "live" else None,
            reseat_mm=reseat_mm,
            optional_pad=self.optional_pad,
        )
        self.approved = line
        self.event("approved", driver=driver, supervisor=supervisor, mode=self.mode)

    def _send(self, request: Request) -> None:
        deadline: int = time.monotonic_ns() + FRESH_NS
        decision = time.time_ns()
        sequence: int = self.client.send(
            request.operation, request.token, request.voltage
        )
        self.decisions[sequence] = (request.operation, deadline)
        if self.trace and self.role:
            self.trace.renewal(
                sequence,
                request.operation.name,
                self._due_wall,
                decision,
                time.time_ns(),
            )
            self.trace.command(
                "supervisor" if self.supervising else "driver",
                request.operation.name,
                request.voltage,
                self.role.reason
                or (self.role.plan.phase if self.role.plan else "initialization"),
                decision,
                time.time_ns(),
            )

    def _agreement(self, role: Clearance) -> None:
        """Require matching rest decisions before a fresh direction request."""
        plan: RoundTrip | None = role.plan
        if not plan:
            return
        while plan.events:
            self.event("sequence", **plan.events.pop(0))
        if not plan.vote or plan.agreed or role.reason:
            return
        if not re.fullmatch("[0-9a-f]{32}", role.session):
            role.stop("invalid_session")
            return
        # On Station both processes share the private approval directory.
        # Votes only veto progress. The leases and actual setpoints stay on DDS
        stem: str = f"{role.session}-{plan.vote}"
        driver: Path = self.approval.with_name(stem + ".driver")
        supervisor: Path = self.approval.with_name(stem + ".supervisor")
        if self.supervising:
            if not driver.exists() or self.voted == stem:
                return
            self.voted = stem
            supervisor.touch(exist_ok=False)
            plan.agreed = True
            plan.await_release = plan.final_vote
        else:
            if self.voted != stem:
                self.voted = stem
                driver.touch(exist_ok=False)
            if supervisor.exists():
                plan.agreed = True

    def step(self) -> None:
        now: int = time.monotonic_ns()
        if self.stopped:
            return
        if self.recording and (
            self.recording.error or not self.recording.writer.is_alive()
        ):
            self.reason = "recorder_failure"
        if not self.reason and not self.role:
            self._standby(now)
        if self.role:
            self._agreement(self.role)
            if any(now >= deadline for _, deadline in self.decisions.values()):
                self.role.stop("decision_timeout")
            if (
                now >= self.role.renew
                and not self.role.reason
                and (
                    not self.approval.exists()
                    or self.approval.read_text().strip() != self.approved
                    or (
                        self.entry
                        and not (
                            purpose_matches(
                                self.approval, self.approved, self.experiment
                            )
                            and mission_matches(
                                self.approval,
                                self.approved,
                                self.park_after,
                                self.pace,
                                self.release_x,
                            )
                        )
                    )
                )
            ):
                self.reason = "approval_withdrawn"
            if self.reason:
                self.role.stop(self.reason)
            self._check_arrival()
            self._refresh_due()
            if any(
                time.monotonic_ns() >= deadline
                for _, deadline in self.decisions.values()
            ):
                self.role.stop("decision_timeout")
            if self.trace:
                self.trace.decision(time.time_ns())
            tick_ns: int = time.monotonic_ns()
            self._due_wall = (
                time.time_ns() + self.role.renew - tick_ns if self.role.renew else 0
            )
            for request in self.role.tick(tick_ns):
                self._send(request)
            self.reason = self.role.reason
        if self.reason:
            self.stop(self.reason)

    def stop(self, reason: str) -> None:
        if self.stopped:
            return
        self.stopped = time.monotonic_ns()
        self.reason = reason
        if self.role:
            self.role.stop(reason)
            for request in self.role.tick(self.stopped):
                self._send(request)
        # CANCEL or WITHDRAW already went out. No logging, file operation,
        # camera or post-roll is on the path to the first zero command.
        if self.role and self.role.pickup and self.role.pickup.loss:
            loss = self.role.pickup.loss
            rear = None
            plan = self.role.plan
            if (
                isinstance(plan, Flying)
                and not plan.departed
                and not plan.view.away
                and not plan.view.approach
                and self.stopped < plan.view.until
            ):
                rear = plan.view.mm
            self.needs_nudge = (
                isinstance(plan, StationMission)
                and loss.source == "paired_feeders"
                and plan.needs_nudge(self.stopped, bool(self.role.pickup.verified))
            )
            self.handoff = Handoff(self.role.epoch, rear, loss)
            self.handoff.block(self.approval.parent)
            self.event(
                "pickup_evidence",
                scan_ns=loss.stamp_ns,
                motor=loss.motor,
                source=loss.source,
                station_a=loss.station_a,
                far_a=loss.far_a,
                rear_mm=rear,
            )
        if self.recording:
            self.recording.trigger()
        if self.role and isinstance(self.role.plan, Lap):
            lap = self.role.plan
            self.event(
                "feeder_summary",
                reason=reason,
                phase=lap.phase,
                section=lap.route.stage,
                station_exposure_ns=lap.view.stamp,
                station_age_ms=max(0, self.stopped + FRESH_NS - lap.view.until) / 1e6,
                station_landmark=None if lap.view.away else lap.view.x,
                curve_history=(
                    list(lap.coverage.arc) if isinstance(lap, StationMission) else []
                ),
                hallway_history=(
                    list(lap.coverage.turn) if isinstance(lap, StationMission) else []
                ),
                coast_unobserved=True,
                forward=lap.forward,
                bridge=lap.bridge_load,
                effective_ms=(
                    (self.stopped - lap.effective_since) / 1e6
                    if lap.effective_since
                    else None
                ),
                no_advance_ms=(
                    (self.stopped - lap.advance_since) / 1e6
                    if lap.advance_since
                    else None
                ),
                progress_mm=lap.progress,
                camera_ns=lap.view.stamp,
                target_v=lap.target,
                station=lap.feeders[topics.METERS[0]].report(),
                far=lap.feeders[topics.METERS[1]].report(),
            )
        self.event("stop", reason=reason)

    def finish(self) -> None:
        self._wait.destroy_when_not_in_use()
        if time.monotonic_ns() >= self.last_board:
            self.visible = False
            self.last_board = 0
        if time.monotonic_ns() >= self.last_output:
            self.zero_requested = self.zero_measured = False
        if self.trace:
            try:
                self.trace.save()
            except OSError as exc:
                self.event("timing_error", detail=str(exc))
        verified: bool = bool(
            self.zero_requested
            and self.zero_measured
            and self.last_board
            and self.visible == (self.experiment == "clear")
        )
        if self.recording:
            self.recording.settings.update(
                verified_stop=verified,
                zero_requested=self.zero_requested,
                measured_near_zero=self.zero_measured,
                board_visible=self.visible,
            )
            self.recording.finish(self.reason)
        self.event(
            "finished",
            reason=self.reason,
            **outcome(self.reason, verified=verified),
            zero_requested=self.zero_requested,
            measured_near_zero=self.zero_measured,
            board_visible=self.visible,
            physical_rest="unobserved",
        )


def _drive_loop(
    participant: Participant,
    executor: SingleThreadedExecutor,
    interrupt: Callable[[], str],
) -> None:
    # A full cyclic scan took 44–50 ms on Station without the pre-trigger
    # buffer. Defer it only in this short-lived reposition CLI process
    # during the bounded role. Reference counting and all clocks stay live.
    deferred: bool = False
    # Only the Station worker places both non-RT study roles on cores
    # 0..2. Keep the two control threads apart. DDS and recording workers
    # retain the inherited mask and the conductor stays on its own core.
    set_affinity = getattr(os, "sched_setaffinity", None)
    if (
        os.getenv("OASIS_STUDY_QUEUE")
        and set_affinity is not None
        and hasattr(os, "sched_getaffinity")
        and os.sched_getaffinity(0) == {0, 1, 2}
    ):
        set_affinity(0, {2 if participant.supervising else 1})
    try:
        while not participant.stopped:
            if (
                (participant.role or participant.pending is not None)
                and participant.experiment != "clear"
                and not deferred
                and gc.isenabled()
            ):
                gc.disable()
                deferred = True
            participant.dispatch(executor)
            if reason := interrupt():
                participant.reason = reason
            participant.step()
            participant.capture()
    finally:
        try:
            participant.stop("runtime_error")
        finally:
            if deferred:
                gc.enable()


def run(args: argparse.Namespace, *, prefix: str = "") -> None:
    supervising: bool = args.action == "supervise"
    experiment: str = getattr(args, "experiment", "clear")
    batch: int = getattr(args, "auto_trials", None) or 0
    entry: str = getattr(args, "campaign_start", "")
    if (
        entry
        and experiment
        not in ("lap", "dock_left", "flyby", "flying", "wall_return", "covered_step")
        and (
            entry not in ("covered", "clear")
            or batch != 5
            or experiment != "reposition"
        )
    ):
        raise ValueError("A campaign requires reposition --auto-trials 5")
    if (
        experiment
        not in (
            "clear",
            "reposition",
            "lap",
            "dock_left",
            "flyby",
            "flying",
            "wall_return",
            "covered_step",
        )
        or not 0 <= batch <= 5
        or (batch and experiment != "reposition")
    ):
        raise ValueError("Invalid experiment approval")
    # Use the existing Station reservation envelope. Each lap plan only
    # consumes one run and requires a second, purpose-bound record.
    if experiment in ("dock_left", "wall_return"):
        if entry != "clear":
            raise ValueError("Recovery needs a witnessed clear start")
        batch = 5
    if experiment in ("flyby", "flying", "covered_step") and entry not in (
        "",
        "covered",
    ):
        raise ValueError("Continuous motion starts covered")
    if experiment in ("lap", "flyby", "flying", "covered_step"):
        batch, entry = 5, entry or "covered"
    park_after: int = getattr(args, "park_after", 0)
    if park_after and experiment != "flying":
        raise ValueError("Station missions require flying authorization")
    approval: Path = args.approval.expanduser().absolute()
    if approval.exists():
        raise ValueError("Choose an unused approval path before starting either role")
    interrupted: str = ""

    def signal_handler(number: int, frame: FrameType | None) -> None:
        nonlocal interrupted
        interrupted = signal.Signals(number).name

    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, signal_handler)
    with rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO):
        role_name: str = "supervisor" if supervising else "driver"
        node: Node = Node(
            "train_" + experiment + "_" + role_name + "_" + uuid.uuid4().hex[:8],
            start_parameter_services=False,
        )
        executor: SingleThreadedExecutor = SingleThreadedExecutor()
        executor.add_node(node)
        try:
            with (
                nullcontext(None)
                if supervising
                else session.recording(args.data_dir.expanduser().resolve())
            ) as path:
                recording: ClearRecording | None = None
                if path:
                    print(path, flush=True)
                    recording = ClearRecording(
                        path,
                        {
                            "purpose": experiment,
                            "park_after": park_after,
                            "auto_trials": (
                                1
                                if experiment
                                in (
                                    "lap",
                                    "dock_left",
                                    "flyby",
                                    "flying",
                                    "wall_return",
                                    "covered_step",
                                )
                                else batch
                            ),
                            "campaign_start": entry,
                            "mode": args.mode,
                            "motor_ids": [args.motor],
                            "wagons_in_order": [args.wagon],
                            "direction": {
                                "reposition": "left-right",
                                "dock_left": "right",
                            }.get(experiment, "left"),
                        },
                        defer=getattr(args, "defer_analysis", False),
                    )
                participant: Participant | None = None
                try:
                    participant = Participant(
                        node,
                        supervising,
                        args.mode,
                        approval,
                        recording,
                        prefix,
                        experiment,
                        batch,
                        entry,
                        getattr(args, "motor", ""),
                        park_after,
                    )
                    if getattr(args, "timing", None):
                        participant.trace = DecisionTrace(args.timing)
                    _drive_loop(participant, executor, lambda: interrupted)
                finally:
                    if participant:
                        try:
                            while time.monotonic_ns() - participant.stopped < POST_NS:
                                participant.dispatch(executor)
                                participant.capture()
                        finally:
                            participant.finish()
                    elif recording:
                        recording.finish("initialization_error")
                if (
                    participant.reason
                    != (
                        (
                            "flyby_complete"
                            if experiment == "flyby"
                            else (
                                Flying.success
                                if experiment == "flying"
                                else (
                                    Dock.success
                                    if entry == "clear" or experiment == "covered_step"
                                    else Lap.success
                                )
                            )
                        )
                        if experiment
                        in (
                            "lap",
                            "dock_left",
                            "flyby",
                            "flying",
                            "wall_return",
                            "covered_step",
                        )
                        else (
                            "repositioned"
                            if experiment == "reposition"
                            else "checkerboard_clear"
                        )
                    )
                    or not participant.zero_requested
                    or not participant.zero_measured
                    or participant.visible != (experiment == "clear")
                    or not participant.last_board
                ):
                    raise RuntimeError(
                        "Clearance unverified. Inspect both role logs and the recording"
                    )
        finally:
            executor.shutdown()
            node.destroy_node()
