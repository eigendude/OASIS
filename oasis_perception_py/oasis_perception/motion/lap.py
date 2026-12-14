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
    # The front platform rises out of the lower right crop first.
    # Its yellow end rail converges toward the principal point.
    band: np.ndarray = image[350:440, :, 1:].mean(axis=2, dtype=np.float32)
    band = cv2.blur(band, (5, 5))
    x: np.ndarray = np.arange(222, 589)
    ys: np.ndarray = np.array([366, 374, 384, 394, 402, 414, 422])[:, None]
    slant: np.ndarray = np.rint((ys - 394) * (x - 320) / 600).astype(int)
    xx: np.ndarray = x + slant
    ridge: np.ndarray = np.minimum(band[ys - 350, xx - 3], band[ys - 350, xx + 3])
    outside: np.ndarray = (band[ys - 350, xx - 17] + band[ys - 350, xx + 17]) / 2
    delta: np.ndarray = ridge - outside
    strength: np.ndarray = np.minimum(delta, 50).mean(axis=0)
    strength[(delta > 8).sum(axis=0) < 5] = -1
    # A weaker ridge on the body can enter the crop to the right of
    # the moving rail. Rank the entire band before deciding on a peak.
    peak: int = int(strength.argmax())
    return int(x[peak]) if strength[peak] >= 10 else None


class LapPanel(Panel):
    """An absent edge is normal off camera. Keep recording every exposure."""

    def sample(self, stamp: int, pixels: np.ndarray) -> dict[str, int | float | None]:
        registered: np.ndarray = self.view.rectify(pixels)
        reading = self._measure(stamp, pixels, registered)
        leading: int | None = front(registered)
        # First column with enough pixels to verify a trailing stripe.
        reading["exit_mm"] = self.view.panel_xyz(35, PANEL_ROW)[0]
        reading.update(
            # Approximate rail x on the registered side plane. Keep this
            # landmark distinct from the rear. The platform is wider.
            rail_version=1,
            front_x=leading,
            front_mm=(
                self.view.panel_xyz(leading, 394)[0] if leading is not None else None
            ),
        )
        return reading
