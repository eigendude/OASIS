################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################
"""Check maintenance status without contacting the Station owner."""

import unittest
from typing import Any

import status


class StatusTest(unittest.TestCase):
    def setUp(self) -> None:
        self.state: dict[str, Any] = {
            "duty": 0,
            "programmed": 0,
            "volts": 0.0,
            "endpoint": True,
            "adc_age": 0.03,
            "feed_age": 0.04,
            "feed": {"alarm": False},
            "estop": True,
        }

    def test_latched_idle(self) -> None:
        self.assertTrue(status.idle(self.state))
        for key in ("duty", "programmed", "fault", "manual_owner", "pending"):
            with self.subTest(key=key):
                self.assertFalse(status.idle(self.state | {key: 1}))

    def test_revoked_pair(self) -> None:
        self.state.update(feed=None, feed_age=None, fault="Station alarm")
        self.assertFalse(status.idle(self.state))
        self.assertFalse(status.idle(self.state | {"fault": "", "feed_age": 0.0}))

    def test_missing_or_invalid_feedback(self) -> None:
        for key in ("adc_age", "feed_age"):
            for value in (None, True, "0", -0.01, 0.25, float("nan")):
                with self.subTest(key=key, value=value):
                    self.assertFalse(status.idle(self.state | {key: value}))
        for volts in (None, float("nan"), -0.051, 0.051):
            with self.subTest(volts=volts):
                self.assertFalse(status.idle(self.state | {"volts": volts}))
        for feed in ({}, {"alarm": True}, {"alarm": None}):
            with self.subTest(feed=feed):
                self.assertFalse(status.idle(self.state | {"feed": feed}))
