################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Release the fixed microphone when no compatible listeners remain."""

from __future__ import annotations

from queue import Empty
from queue import Queue
from threading import Event
from threading import Thread

from rclpy.guard_condition import GuardCondition
from rclpy.node import Node
from rclpy.publisher import Publisher
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy

from oasis_drivers.audio import core_audio
from oasis_drivers.audio.internal_mic import NS
from oasis_drivers.audio.internal_mic import capture
from oasis_drivers.audio.live_flac import RATE
from oasis_drivers.audio.live_flac import WIDTH
from oasis_drivers.audio.live_flac import encode
from oasis_drivers.audio.stream import Block
from oasis_drivers.audio.stream import pump
from oasis_msgs.msg import MicrophoneFlac


# Four 20 ms blocks bound capture backlog independently of DDS
CAPACITY: int = 4


class MicrophoneNode(Node):
    def __init__(self) -> None:
        super().__init__("microphone")
        self._card: str = self.declare_parameter("card", "").value
        self._frame: str = self.declare_parameter("frame_id", "microphone").value
        # Resolve libFLAC and initialize callbacks before ALSA starts buffering
        encode(bytes(2))
        self._writer: Publisher = self.create_publisher(
            MicrophoneFlac,
            "microphone",
            QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        self._stop: Event = Event()
        self._pending: Queue[Block] = Queue(CAPACITY)
        self._ready: GuardCondition = self.create_guard_condition(self._publish)
        self._worker: Thread = Thread(target=self._run, name="microphone_capture")
        self._worker.start()

    def _active(self) -> bool:
        return not self._stop.is_set() and self._writer.get_subscription_count() > 0

    def _run(self) -> None:
        while not self._stop.wait(0.1):
            if not self._active():
                continue
            try:
                with (
                    core_audio.capture()
                    if self._card == core_audio.CARD
                    else capture(self._card)
                ) as blocks:
                    pump(blocks, self._active, self._pending, self._ready.trigger)
            except (OSError, ValueError, ImportError) as exc:
                self.get_logger().warning(
                    f"Microphone unavailable: {exc}", throttle_duration_sec=10.0
                )
                self._stop.wait(1.0)
            finally:
                # Never send queued PCM from an earlier connection to a new one
                self._pending = Queue(CAPACITY)

    def _publish(self) -> None:
        for _ in range(CAPACITY):
            try:
                block: Block = self._pending.get_nowait()
            except Empty:
                return
            if not self._active():
                return
            msg: MicrophoneFlac = MicrophoneFlac()
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(block.stamp, NS)
            msg.header.frame_id = self._frame
            msg.session_id = block.session
            msg.first_frame = block.first
            msg.sample_rate = RATE
            msg.sample_count = len(block.pcm) // WIDTH
            msg.dropped_blocks = block.drops
            msg.flac = encode(block.pcm)
            self._writer.publish(msg)

    def destroy_node(self) -> None:
        self._stop.set()
        self._worker.join()
        super().destroy_node()
