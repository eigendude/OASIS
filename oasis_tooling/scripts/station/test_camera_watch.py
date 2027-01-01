# Copyright (C) 2027 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Fault injection for the passive camera monitor. No live imports or sockets."""

import unittest

from camera_watch import CameraWatch


class TestCameraWatch(unittest.TestCase):
    def setUp(self):
        self.h = (91, 0x31564C534953414F, 98, 0, 7, 0, 56, 42)
        self.t = 4000000000
        self.gid = "ab" * 16
        self.watch = CameraWatch(5, self.gid, self.h)

    def sample(self, n=0):
        t = self.t + n * 210000000
        h = (*self.h[:2], self.h[2] + n, *self.h[3:])
        s = dict(
            observer=True,
            sources_ready=True,
            electrical_ready=True,
            generation=5,
            camera_info_progress_ns=t + 13000000,
            view=dict(
                kind="station",
                ns=t,
                sequence=n + 1,
                callback=n + 22,
                pipeline_valid=False,
            ),
            camera_timing=dict(
                source=t,
                publish=t + 10000000,
                receipt=t + 13000000,
                entry=t + 16000000,
                done=t + 18000000,
                owner_rx_ns=t + 19000000,
                owner=t + 20000000,
                gid=self.gid,
                counts=[1, 1],
                sequence=n + 1,
                callback=n + 22,
                native_grid=dict(
                    generation=42, header_ns=t, dropped=0, failed=7, ordinal=h[2]
                ),
            ),
        )
        return s, h, t + 50000000

    def test_raw_delivery_only(self):
        for i in range(4):
            s, h, w = self.sample(i)
            self.assertEqual((), self.watch.observe(s, h, w))
            self.assertFalse(s["view"]["pipeline_valid"])
        s, h, w = self.sample(4)
        del s["camera_timing"]["native_grid"]
        a = s["camera_timing"]
        a.update(decoded_ns=a["entry"], pixels_ns=a["entry"], detected_ns=a["done"])
        self.assertEqual((), self.watch.observe(s, h, w))

    def test_repeat_with_predicted_state_and_new_info_latches(self):
        self.watch.observe(*self.sample())
        s, _, w = self.sample()
        s.update(fused=dict(ns=w, state="recent"), camera_info_progress_ns=w)
        fault = self.watch.observe(s, self.sample(1)[1], w + 1)
        self.assertIn("image_not_advancing", fault)
        self.assertEqual(fault, self.watch.observe(*self.sample(2)))
        self.assertEqual((), CameraWatch(5, self.gid, self.h).observe(*self.sample(2)))

    def test_stale_even_if_source_advances(self):
        self.watch.observe(*self.sample())
        s, h, w = self.sample(1)
        t = s["camera_timing"]["source"]
        self.assertEqual((), self.watch.observe(s, h, t + CameraWatch.FRAME))
        s, h, w = self.sample(2)
        self.assertIn(
            "image_stale",
            self.watch.observe(s, h, s["view"]["ns"] + CameraWatch.FRAME + 1),
        )

    def test_info_deadline(self):
        s, h, w = self.sample()
        s["camera_info_progress_ns"] = w - CameraWatch.STALL
        self.assertIn("info_stale", self.watch.observe(s, h, w))

    def test_independent_counters(self):
        for k in ("sequence", "callback", "info", "ring"):
            guard = CameraWatch(5, self.gid, self.h)
            guard.observe(*self.sample())
            s, h, w = self.sample(1)
            if k == "info":
                s["camera_info_progress_ns"] = self.sample()[0][
                    "camera_info_progress_ns"
                ]
            elif k == "ring":
                h = self.h
            else:
                for name in ("view", "camera_timing"):
                    s[name][k] -= 1
            self.assertIn(k + "_not_advancing", guard.observe(s, h, w))

    def test_invalid_identity_or_missing(self):
        for path, value in [
            ("camera_timing.gid", "ba" * 16),
            ("generation", 4),
            ("camera_timing.counts", [2, 1]),
            ("camera_timing.native_grid.generation", 10),
            ("camera_timing.native_grid.header_ns", 1),
            ("view.kind", "predicted"),
            ("view.sequence", 2),
            ("view.callback", None),
            ("camera_timing.entry", True),
            ("camera_timing.owner", self.t + 90000000),
            ("camera_timing", {}),
            ("electrical_ready", False),
            ("observer", False),
            ("sources_ready", False),
            ("camera_info_progress_ns", self.t + 60000000),
        ]:
            with self.subTest(path=path):
                s, h, w = self.sample()
                row = s
                *prefix, last = path.split(".")
                for name in prefix:
                    row = row[name]
                row[last] = value
                self.assertTrue(CameraWatch(5, self.gid, self.h).observe(s, h, w))

    def test_ring_faults(self):
        for k in (1, 3, 4, 5, 6, 7):
            s, h, w = self.sample()
            b = list(h)
            b[k] += 1
            self.assertTrue(CameraWatch(5, self.gid, self.h).observe(s, tuple(b), w))

    def test_grid_missing_no_decode(self):
        s, h, w = self.sample()
        del s["camera_timing"]["native_grid"]
        self.assertTrue(self.watch.observe(s, h, w))
