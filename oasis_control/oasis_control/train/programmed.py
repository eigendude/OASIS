################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Join two views of the identical Uno conversion batch by ROS stamp."""

from __future__ import annotations

from dataclasses import dataclass
from dataclasses import field
from dataclasses import replace

from oasis_control.measurement.scatter import Scatter
from oasis_control.measurement.support import Row
from oasis_control.measurement.support import Voltage
from oasis_control.measurement.uno import Conversion
from oasis_control.measurement.uno import RailUncertainty
from oasis_control.train.observations import Rail
from oasis_drivers.mcu.rail_scan import RailScan


def programmed(state: int, timer: int) -> int:
    """Decode signed D5 command, not pin voltage. D4 high means reverse."""
    flags, ocr = divmod(state, 256)
    mode, compare = divmod(timer, 256)
    pwm: bool = bool(flags & 8)
    if (
        flags & ~0x78 != 3
        or mode != (0x23 if pwm else 3)
        or ocr != compare
        or (pwm and ocr in (0, 255))
    ):
        raise ValueError("invalid Timer0 configuration")
    # PORTD5 is disconnected from the pin during PWM. At digital
    # endpoints analogWrite leaves the old OCR0B in place
    duty: int = ocr if pwm else 255 if flags & 32 else 0
    if bool(flags & 64) != bool(duty):
        raise ValueError("inconsistent watchdog interrupt")
    return -duty if flags & 16 else duty


@dataclass(frozen=True)
class Batch:
    volts: float
    supply: float | None
    blue: float
    green: float
    conversion: Conversion | None = None


@dataclass
class RailJoin:
    """Hold unmatched halves and recent duplicates for >2 freshness spans."""

    scatter: Scatter = field(default_factory=lambda: Scatter(25))
    voltage: Voltage = field(default_factory=Voltage)
    support: Row | None = None
    adc: dict[int, Batch] = field(default_factory=dict)
    snapshots: dict[int, tuple[tuple[int, ...], RailScan]] = field(default_factory=dict)
    stamps: set[int] = field(default_factory=set)
    last: int = -1
    latest: Rail | None = None
    missed: int = 0
    missing_adc: int = 0
    missing_timer: int = 0
    last_missing_ns: int | None = None

    settings: dict[int, int] = field(default_factory=dict)

    def preceding(self, ns: int) -> int | None:
        """Last joined count before meter stamp, within two scan periods."""
        stamp: int = max((t for t in self.settings if t <= ns), default=-1)
        if stamp < 0 or ns - stamp >= 80_000_000:
            return None
        return self.settings[stamp]

    def snapshot(self, raw: tuple[int, ...]) -> Rail | None:
        if (
            len(raw) not in (19, 22)
            or raw[7] != 10
            or raw[1] >= 1000000
            or raw[3] >= 1000000
            or not all(0 <= x <= 0xFFFFFFFF for x in raw)
        ):
            raise ValueError("malformed rail snapshot")
        stamp: int = raw[0] * 1000000000 + raw[1] * 1000
        if (raw[2] * 1000000 + raw[3]) * 1000 < stamp:
            raise ValueError("impossible receipt")
        if stamp in self.snapshots:
            if raw != self.snapshots[stamp][0]:
                raise ValueError("conflicting timer snapshots")
            return None
        scan: RailScan | None = RailScan.from_snapshot(raw)
        if scan is None or 1023 in (raw[13], raw[17]):
            raise ValueError("invalid rail acquisition")
        programmed(raw[9], raw[10])
        self.snapshots[stamp] = raw, scan
        return self.join(stamp)

    def analog(self, stamp: int, batch: Batch) -> Rail | None:
        if stamp in self.adc:
            if batch != self.adc[stamp]:
                raise ValueError("conflicting ADC batches")
            return None
        self.adc[stamp] = batch
        return self.join(stamp)

    def join(self, stamp: int) -> Rail | None:
        self.stamps.add(stamp)
        if len(self.stamps) > 16:
            oldest = min(self.stamps)
            self.stamps.remove(oldest)
            if oldest not in self.adc or oldest not in self.snapshots:
                self.missed += 1
                self.missing_adc += int(oldest not in self.adc)
                self.missing_timer += int(oldest not in self.snapshots)
                self.last_missing_ns = oldest
            self.adc.pop(oldest, None)
            self.snapshots.pop(oldest, None)
        snapshot = self.snapshots.get(stamp)
        batch = self.adc.get(stamp)
        if not snapshot or not batch:
            return None
        raw, scan = snapshot
        if not (
            abs(batch.blue * 10230 - raw[11]) < 0.001
            and abs(batch.green * 10230 - raw[15]) < 0.001
        ):
            raise ValueError("ADC and snapshot disagree")
        uncertainty: RailUncertainty | None = (
            batch.conversion.propagate(scan) if batch.conversion else None
        )
        setting: int = programmed(raw[9], raw[10])
        self.settings[stamp] = setting
        if len(self.settings) > 16:
            self.settings.pop(min(self.settings))
        self.support = None
        code: float | None = None
        if uncertainty and batch.conversion:
            # Use the matched means before zero suppression. A common
            # polarity reversal does not change the SD of the difference
            differential: float = (
                raw[15] * batch.conversion.green - raw[11] * batch.conversion.blue
            ) / raw[7]
            c: Conversion = batch.conversion
            code = c.green if setting >= 0 else c.blue
            self.support = self.voltage.measure(
                raw,
                setting,
                raw[11] * c.blue / raw[7],
                raw[15] * c.green / raw[7],
                batch.supply,
                (c.blue, c.green, c.supply),
                uncertainty.influence_v(raw[7]),
            )
            self.support.update(
                snapshot=raw,
                firmware_reported=uncertainty.firmware_reported,
                supply_typical_v=uncertainty.supply_typical_v,
                rail_typical_v=uncertainty.rail_typical_v,
                tap_v=(raw[11] * c.blue / raw[7], raw[15] * c.green / raw[7]),
            )
            # The joint row uses the same paired epochs and gap policy.
            # Preserve independent rail support on missing supply
            sd = self.scatter.update(stamp / 1e9, setting, (differential,))
            joint_sd = self.support.get("sample_sd")
            uncertainty = replace(
                uncertainty,
                rail_stream_sd_v=sd[0] if sd else None,
                supply_stream_sd_v=joint_sd[3] if joint_sd else None,
            )
        rail = Rail(
            None,
            batch.volts,
            programmed=setting,
            supply_v=batch.supply,
            snapshot=raw,
            code_v=code,
            uncertainty=uncertainty,
            influence_v=uncertainty.influence_v(raw[7]) if uncertainty else None,
        )
        if stamp > self.last:
            self.last, self.latest = stamp, rail
        return rail
