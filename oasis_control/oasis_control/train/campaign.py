################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""One adaptive local campaign with independently reproducible stop votes."""

from __future__ import annotations

from collections import deque
from typing import Any

from oasis_control.train import topics
from oasis_control.train.initialization import ZERO_VOLTS
from oasis_control.train.placement import FRESH_NS
from oasis_control.train.reposition import CEILING
from oasis_control.train.reposition import FORWARD
from oasis_control.train.reposition import LOAD_COUNT
from oasis_control.train.reposition import LOAD_GAP_NS
from oasis_control.train.reposition import LOAD_LIMIT
from oasis_control.train.reposition import PROGRESS_MM
from oasis_control.train.reposition import REST_NS
from oasis_control.train.reposition import REVERSE
from oasis_control.train.reposition import STOP_NS
from oasis_control.train.reposition import RoundTrip


# Magnitudes in volts. Try a lower launch after two proven cycles. Return
# to the reference, then test only the remaining 50 mV of policy headroom.
LAUNCH: tuple[float, ...] = (2.70, abs(REVERSE), CEILING)
# Ease off after 5 mm of measured uphill travel, beyond jitter. The first
# moving return peaked at 2.47 V measured. This is a command, not feedback.
CRUISE: float = 2.45
# At 1 V/s the largest launch reaches its plateau after about 3 s.
# Allow another 750 ms for the filtered feedback and movement evidence.
START_NS: int = 3_750_000_000
# At most two independently verified stationary restarts per approved batch
MAX_RETRIES: int = 2


class Campaign(RoundTrip):
    """Run up to five verified trips. A clear entry is recovery number zero."""

    def __init__(self, writer: str, entry: str) -> None:
        super().__init__(5, writer)
        if entry not in ("clear", "covered"):
            raise ValueError("Expected a known board state")
        self.start_clear = entry == "clear"
        if self.start_clear:
            self.forward = False
            self.trial = 0
        self.level: int = 1
        self.retries: int = 0
        self.attempt: int = 0
        self.retry: bool = False
        self.cruising: bool = False
        self._tapered: bool = False
        self._unsafe: bool = False
        self._pending: dict[str, deque[tuple[int, float]]] = {
            t: deque() for t in topics.METERS
        }
        self._pairs: deque[tuple[int, float, float, float]] = deque(maxlen=LOAD_COUNT)

    def launch(self, now: int) -> str:
        # Verified right edge in rectified pixels. Keep the clear start
        # inside the local approach and covered starts near the bridge.
        # A rotated camera changes which wall column the car overlaps.
        # Admit a shallow covered start only after a full dwell of geometric
        # evidence in addition to the independent hidden board requirement.
        shallow: bool = (
            210 < self.view.x < 245
            and self.view.overlap_since > 0
            and self.view.stamp - self.view.overlap_since >= REST_NS
        )
        if not (
            100 <= self.view.x <= 210
            if self.start_clear
            else shallow or 245 <= self.view.x <= 460
        ):
            return "campaign_pose_unknown"
        return super().launch(now)

    @property
    def goal(self) -> float:
        return FORWARD if self.forward else -LAUNCH[self.level]

    @property
    def target(self) -> float:
        if self.hold:
            return 0.0
        return -CRUISE if self.cruising else self.goal

    @property
    def final_vote(self) -> bool:
        return not self.retry and super().final_vote

    def _begin(self, now: int) -> None:
        self.attempt += 1
        self.cruising = self._tapered = self.retry = self._unsafe = False
        for queue in self._pending.values():
            queue.clear()
        self._pairs.clear()
        super()._begin(now)
        self.events[-1].update(attempt=self.attempt, launch_v=self.goal)

    def _vote_name(self) -> str:
        # A stale vote from another attempt cannot authorize a retry
        return f"{self.attempt}-{self.level}-{super()._vote_name()}"

    def _allowed(self, request: float) -> bool:
        if request == -CRUISE and not self.forward:
            # The other subscriber can observe the taper one camera frame
            # earlier. It can only reduce the bound, never restore launch.
            self._tapered = True
            return True
        return request == 0 or (not self._tapered and request == self.goal)

    def load_stop(self, topic: str, stamp: int, current: float) -> str:
        issue: str = super().load_stop(topic, stamp, current)
        if issue or not self.active:
            return issue
        if current >= LOAD_LIMIT[topic]:
            self._unsafe = True
            if self.retry:
                return "excessive_load_during_stop"
        if self.hold:
            return ""
        # Both ACS reports use the same scan header. Unlike a plot, a torque
        # decision may not interpolate, reuse or borrow a neighboring scan.
        # DDS preserves order per writer, but the poller may drain several
        # samples from one writer before taking the other. Keep unmatched
        # scans until the opposite writer actually passes their timestamp.
        stream: deque[tuple[int, float]] = self._pending[topic]
        if len(stream) >= 8:
            stream.popleft()
            self._unsafe = True
            self._pairs.clear()
        stream.append((stamp, current))
        left, right = (self._pending[key] for key in topics.METERS)
        while left and right:
            a, station = left[0]
            b, far = right[0]
            if a != b:
                self._unsafe = True
                self._pairs.clear()
                (left if a < b else right).popleft()
                continue
            if self._pairs and a - self._pairs[-1][0] > LOAD_GAP_NS:
                self._pairs.clear()
            self._pairs.append((a, station, far, self.view.mm))
            left.popleft()
            right.popleft()
        return ""

    def _stop_reason(self, visible: bool, now: int, measured: float) -> str:
        if not self.forward and self.progress >= 5 and not self.cruising:
            self.cruising = True
            self.events.append(
                {
                    "trial": self.trial,
                    "attempt": self.attempt,
                    "phase": "cruise",
                    "target_v": -CRUISE,
                    "position_mm": self.view.mm,
                    "x": self.view.x,
                    "camera_ns": self.view.stamp,
                    "monotonic_ns": now,
                }
            )
        full: bool = len(self._pairs) == LOAD_COUNT
        # The idle floors in A include substantial offset. A moving car
        # can register less current than idle, particularly downhill.
        if (
            full
            and abs(measured) >= 1.5
            and abs(self.view.mm - self._pairs[0][3]) < PROGRESS_MM
        ):
            if all(s <= 0.14 and f <= 0.06 for _, s, f, _ in self._pairs):
                return "possible_contact_loss"
        if now - self.since < START_NS or self.progress >= PROGRESS_MM:
            return ""
        if self.forward:
            return "forward_no_progress"
        if self._unsafe:
            return "load_or_pairing_uncertain"
        # Require meaningful but moderate load at both feeders, fresh pairs
        # and adequate differential response without any resolved motion.
        if (
            not full
            or measured > -2.2
            or abs(self.view.stamp - self._pairs[-1][0]) >= FRESH_NS
            or not all(
                0.18 <= s <= 0.40 and 0.07 <= f <= 0.18 for _, s, f, _ in self._pairs
            )
        ):
            return "reverse_start_inconclusive"
        if self.retries >= MAX_RETRIES or self.level + 1 >= len(LAUNCH):
            return "launch_envelope_exhausted"
        self.hold = self.retry = True
        self.until = now + STOP_NS
        self._enter("start_failed", now)
        self.events[-1].update(
            attempt=self.attempt,
            measured_v=measured,
            next_launch_v=-LAUNCH[self.level + 1],
            reason="possible_low_starting_torque",
        )
        return ""

    def _settle(
        self,
        s: dict[str, Any],
        visible: bool,
        board_ns: int,
        now: int,
        wall: int,
        powered: bool,
        delta: float,
    ) -> str:
        if not self.retry:
            return super()._settle(s, visible, board_ns, now, wall, powered, delta)
        if not visible or self.progress >= PROGRESS_MM or abs(delta) >= PROGRESS_MM:
            return "recovery_pose_lost"
        if powered:
            if self.zero or now - self.since >= FRESH_NS:
                return "stop_not_acknowledged"
            return ""
        self.zero = self.zero or wall
        if abs(s["measured_voltage"]) > ZERO_VOLTS:
            return "voltage_returned" if self.rest else ""
        self.rest = self.rest or wall
        if not self.view.still(self.rest):
            return "rest_lost" if self.vote else ""
        if not self.vote:
            self.vote = self._vote_name()
            self._enter("retry_rest_verified", now)
        if self.agreed and not self.await_release:
            self.retries += 1
            self.level += 1
            self._begin(now)
        return ""

    def _advance(self, now: int) -> str:
        if self.forward:
            # A cropped exit or implausible clear position is not a launch
            if not 60 <= self.view.x <= 215:
                return "return_pose_unknown"
        elif not 230 <= self.view.x <= 400:
            return "placement_pose_unknown"
        elif not self.trial:
            self._enter("recovered", now)
            self.trial = 1
            self.forward = True
            self._begin(now)
            return ""
        elif self.trial == 2 and not self.retries:
            self.level = 0
        return super()._advance(now)
