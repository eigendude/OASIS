################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""ADC contributions for a single Station acquisition."""

from __future__ import annotations

from dataclasses import dataclass
from typing import TYPE_CHECKING


if TYPE_CHECKING:
    from oasis_drivers.mcu.rail_scan import RailScan


@dataclass(frozen=True)
class RailUncertainty:
    """Separate ADC scale, within-window variability and stream variability."""

    firmware_reported: bool
    adc_typical_lsb: float
    supply_typical_v: float | None
    rail_typical_v: float
    blue_sd_v: float | None
    green_sd_v: float | None
    rail_sd_ceiling_v: float | None
    rail_excursion_v: float
    blue_at_zero: bool
    green_at_zero: bool
    supply_stream_sd_v: float | None
    rail_stream_sd_v: float | None
    proxy_current_a: float | None
    proxy_typical_w: float | None
    proxy_excursion_w: float | None

    def influence_v(self, samples_per_tap: int) -> float:
        """Bound the change in mean differential from omitting one code per tap.

        Removing x shifts a mean m by (m - x) / (n - 1). The sum of
        both taps' maximum excursions bounds either differential polarity.
        No distribution, independent sampling or ADC accuracy is assumed.
        """
        if samples_per_tap < 2:
            raise ValueError("One reading has no leave-one-out mean")
        return self.rail_excursion_v / (samples_per_tap - 1)


@dataclass(frozen=True)
class Conversion:
    """Source volts per ADC code and online estimates at analog receipt."""

    blue: float
    green: float
    supply: float | None
    supply_sd: float | None
    rail_sd: float
    current: float | None

    def propagate(self, scan: RailScan) -> RailUncertainty:
        # The taps are sequential and share AVCC. No independence or
        # white noise assumption, even when all ten samples agree.
        typical: float = float(scan.typical_lsb)
        rail_scale: float = typical * (self.blue + self.green)
        blue: float | None = scan.spread(0)
        green: float | None = scan.spread(1)
        ceiling: float | None = None
        if blue is not None and green is not None:
            blue *= self.blue
            green *= self.green
            ceiling = blue + green

        excursion: float = 0.0
        for (total, lo, hi, _), scale in zip(scan.taps, (self.blue, self.green)):
            mean: float = total / 10
            excursion += max(mean - lo, hi - mean) * scale

        return RailUncertainty(
            firmware_reported=bool(scan.moments),
            adc_typical_lsb=typical,
            supply_typical_v=None if self.supply is None else typical * self.supply,
            rail_typical_v=rail_scale,
            blue_sd_v=blue,
            green_sd_v=green,
            rail_sd_ceiling_v=ceiling,
            rail_excursion_v=excursion,
            blue_at_zero=scan.taps[0][1] == 0,
            green_at_zero=scan.taps[1][1] == 0,
            supply_stream_sd_v=self.supply_sd,
            rail_stream_sd_v=self.rail_sd,
            proxy_current_a=self.current,
            proxy_typical_w=None if self.current is None else self.current * rail_scale,
            proxy_excursion_w=(
                None if self.current is None else self.current * excursion
            ),
        )
