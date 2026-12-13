################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Localize independent near-side edges on the Station straight."""

from __future__ import annotations

import cv2
import numpy as np
from oasis_perception.motion.edge import PANEL_ROW
from oasis_perception.motion.edge import Panel


def front(image: np.ndarray) -> int | None:
    """Find the leading face from the right. Never extrapolate across a crop."""
    # The black wall below the board is visible in front of the car.
    # Require a broad double stripe, allowing for the bridge grade and
    # foreshortening. The upper surface alone includes checkerboard cells.
    band: np.ndarray = image[310:400, :, 1:].mean(axis=2, dtype=np.float32)
    band = cv2.blur(band, (9, 5))
    top: np.ndarray = band[0:22].max(axis=0)
    low: np.ndarray = band[50:85].mean(axis=0)
    stripe: np.ndarray = band[18:52].min(axis=0)
    yellow: np.ndarray = (np.minimum(top, low) - stripe >= 6) & (low >= 11)
    # Discard isolated LEDs, studs and cables. The registered view ends
    # near column 600. Need 30 px of continuous support on the body.
    votes: np.ndarray = np.convolve(yellow, np.ones(30, np.int32), "valid")
    candidates: np.ndarray = np.flatnonzero(votes[:570] >= 24)
    if not candidates.size:
        return None
    x: int = int(candidates[0]) + 6
    if x < 40:
        return None
    # Refine the corner against the lower panel. The approach sees the
    # end face too, so this is a local landmark, not a body centre.
    gradient: np.ndarray = low[8:] - low[:-8]
    peak: int = int(gradient[x - 22 : x + 8].argmax()) + x - 22
    if (
        gradient[peak] < 6
        or low[x - 35 : x - 18].mean() > 0.8 * low[x + 5 : x + 28].mean()
    ):
        return None
    return peak + 4


class LapPanel(Panel):
    """An absent edge is normal off camera. Keep recording every exposure."""

    def sample(self, stamp: int, pixels: np.ndarray) -> dict[str, int | float | None]:
        reading = super().sample(stamp, pixels)
        leading: int | None = front(self.view.rectify(pixels))
        # First column with enough pixels to verify a trailing stripe.
        reading["exit_mm"] = self.view.panel_xyz(35, PANEL_ROW)[0]
        reading.update(
            front_x=leading,
            front_mm=(
                self.view.panel_xyz(leading, PANEL_ROW)[0]
                if leading is not None
                else None
            ),
        )
        return reading
