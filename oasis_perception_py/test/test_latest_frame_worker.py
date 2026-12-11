# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0

from threading import Event

from oasis_perception.utils.latest_frame_worker import LatestFrameWorker


def test_only_newest_waiting_frame_is_rendered() -> None:
    entered: Event = Event()
    resume: Event = Event()
    done: Event = Event()
    rendered: list[int] = []

    def render(frame: int) -> None:
        rendered.append(frame)
        if frame == 1:
            entered.set()
            resume.wait(timeout=3)
        if frame == 3:
            done.set()

    worker: LatestFrameWorker[int] = LatestFrameWorker(render)
    try:
        worker.submit(1)
        assert entered.wait(timeout=2)
        worker.submit(2)
        worker.submit(3)
        resume.set()
        assert done.wait(timeout=2)
    finally:
        resume.set()
        worker.stop()
    worker.submit(4)
    assert rendered == [1, 3]
