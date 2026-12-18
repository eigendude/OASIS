################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Single-use local authority for two independent Station writers."""

from __future__ import annotations

import os
import re
import stat
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from oasis_control.traction.control import Limits
from oasis_control.train.pace import Pace


# Time for Station to consume a local request and both pinned roles to acquire.
# This is never a motor deadline and cannot extend a permit or session.
ADMISSION_NS: int = 15_000_000_000


@dataclass(frozen=True)
class Grant:
    """An idle Station epoch, local monotonic deadline and exact publisher set."""

    epoch: str
    expires: int
    mode: str
    driver: str
    supervisor: str
    camera: str
    entry: str
    flying: bool = False
    study: str = ""

    def __post_init__(self) -> None:
        """Keep the camera and command roles distinct."""
        if self.mode not in ("live", "disconnected") or self.entry not in (
            "clear",
            "covered",
        ):
            raise ValueError("Invalid campaign mode or initial pose")
        if type(self.flying) is not bool or self.flying and self.entry != "covered":
            raise ValueError("A flying session must begin covered")
        if self.study:
            pace = Pace.parse(self.study)
            pace.validate_returns(2 * (len(pace.steps) + 1))
            if (
                not self.flying
                or self.mode != "live"
                or pace.elevated_wire != self.study
            ):
                raise ValueError("Expected a live rolling study")
        ids: set[str] = {self.epoch, self.driver, self.supervisor, self.camera}
        if len(ids) != 4 or not all(
            re.fullmatch("[a-f0-9]{32}", i) and int(i, 16) for i in ids
        ):
            raise ValueError("Expected distinct Station epoch and publisher IDs")

    @property
    def limits(self) -> Limits:
        return Limits(
            enabled=True,
            driver=self.driver,
            supervisor=self.supervisor,
            immediate_zero=True,
            max_voltage=max(Pace.parse(self.study).steps) / 1000 if self.study else 3.0,
            rolling_only=bool(self.study),
            acceleration=1.0,
            deceleration=2.0,
        )

    @property
    def line(self) -> str:
        name: str = "flying" if self.flying else "reposition"
        return (
            f"{name} {self.mode} {self.driver} {self.supervisor} "
            f"5 {self.camera} {self.entry} {self.epoch} {self.expires}"
            + (" " + self.study if self.study else "")
        )

    @classmethod
    def parse(cls, line: str, epoch: str, now: int) -> Grant:
        f: list[str] = line.split()
        if (
            len(f) not in (9, 10)
            or f[0] not in ("reposition", "flying")
            or f[4] != "5"
            or f[7] != epoch
        ):
            raise ValueError("Wrong campaign or expired Station epoch")
        result: Grant = cls(
            epoch,
            int(f[8]),
            f[1],
            f[2],
            f[3],
            f[5],
            f[6],
            f[0] == "flying",
            f[9] if len(f) == 10 else "",
        )
        if result.line != line or not 0 < result.expires - now <= ADMISSION_NS:
            raise ValueError("Invalid or expired local grant")
        return result


def private_directory(root: Path) -> None:
    """Require an existing absolute private directory owned by this account."""
    info: os.stat_result = root.lstat()
    if (
        not root.is_absolute()
        or not stat.S_ISDIR(info.st_mode)
        or info.st_uid != os.geteuid()
        or info.st_mode & 0o077
    ):
        raise ValueError("Expected private Station authorization directory")


def issue(root: Path, grant: Grant, now: int) -> None:
    """Publish a complete request without replacing an existing grant."""
    private_directory(root)
    Grant.parse(grant.line, grant.epoch, now)
    if grant.mode == "live" and (root / "pickup.hold").exists():
        raise ValueError("Pickup loss requires a changed pose")
    pending: Path = root / (grant.epoch + ".pending")
    if pending.with_suffix(".active").exists():
        raise FileExistsError("Epoch already authorized")
    temp: Path = pending.with_suffix(".writing")
    with temp.open("x", encoding="ascii") as stream:
        temp.chmod(0o600)
        stream.write(grant.line)
    try:
        os.link(temp, pending)
    finally:
        temp.unlink()


def accept(root: Path, epoch: str, now: int, ready: bool) -> Grant | None:
    """Claim once, even on rejection. Never follow an authorization symlink."""
    pending: Path = root / (epoch + ".pending")
    claimed: Path = pending.with_suffix(".claimed")
    try:
        pending.lstat()
        private_directory(root)
        pending.replace(claimed)
    except FileNotFoundError:
        return None
    info: os.stat_result = claimed.lstat()
    active: Path = pending.with_suffix(".active")
    if (
        not ready
        or not stat.S_ISREG(info.st_mode)
        or info.st_mode & 0o077
        or info.st_uid != os.geteuid()
        or info.st_size > 512
        or active.exists()
    ):
        raise ValueError("Ineligible Station or invalid grant file")
    grant: Grant = Grant.parse(claimed.read_text(encoding="ascii"), epoch, now)
    if grant.flying and not purpose_matches(active, grant.line, "flying"):
        raise ValueError("Missing continuous circuit authorization")
    if grant.study:
        mission = active.with_suffix(".mission")
        info = mission.lstat()
        if (
            not stat.S_ISREG(info.st_mode)
            or info.st_mode & 0o077
            or info.st_uid != os.geteuid()
            or info.st_size > 640
        ):
            raise ValueError("Missing private rolling plan")
        plan = mission.read_text(encoding="ascii")
        if (
            not plan.endswith(" " + grant.line)
            or ("pace-v1 " + grant.study + " ") not in plan
        ):
            raise ValueError("Wrong rolling plan")
    claimed.replace(active)
    return grant


def _purpose(line: str, experiment: str) -> str:
    # Bind the narrower client plan to every byte of Station's existing
    # envelope, including both writers, camera, admission deadline and boot.
    from oasis_control.train.lap import LAP_NS
    from oasis_control.train.lap import RUN_V
    from oasis_control.train.reposition import FORWARD

    if experiment in ("flyby", "flying"):
        from oasis_control.train.flying import RETURNS

        count: int = RETURNS if experiment == "flying" else 1
        return f"{experiment}-v1 covered forward {count} {FORWARD} {RUN_V} per-circuit {LAP_NS} {line}"

    from oasis_control.train.bridge_load import profile
    from oasis_control.train.campaign import CRUISE
    from oasis_control.train.lap import BREAKAWAY_NS
    from oasis_control.train.lap import LEFT_DOCK_V
    from oasis_control.train.lap import TAPER_MM
    from oasis_control.train.reposition import LEG_NS
    from oasis_control.train.reposition import PROGRESS_MM

    if experiment == "covered_step":
        return (
            f"covered-step-v4 covered forward 1 {FORWARD} 75 near {abs(LEFT_DOCK_V)} "
            f"{BREAKAWAY_NS} {PROGRESS_MM} {profile()} {LEG_NS} {line}"
        )
    if experiment == "wall_return":
        from oasis_control.train.wall import CURVE_V
        from oasis_control.train.wall import RETURN_NS

        if os.environ.get("OASIS_TRAIN_CURVE") == "spacecraft":
            return (
                f"spacecraft-v1 rest1460-1488 left20 forward 1 "
                f"{FORWARD} {RUN_V} {RETURN_NS} {line}"
            )
        if os.environ.get("OASIS_TRAIN_CURVE") == "outbound":
            return f"outbound-v1 at-1412-1416 until-1394 clear forward 1 {FORWARD} {RUN_V} {RETURN_NS} {line}"
        if os.environ.get("OASIS_TRAIN_CURVE") == "front":
            return f"front-v6 lower452-465-loaded2.99 strong24-5s sustained-5mm restore-once x452-495-or-503-508-dual mm55-82 registered forward 1 {FORWARD} loaded {CURVE_V} {BREAKAWAY_NS} 5mm run {RUN_V} moving-500ms handoff-3s {line}"
        if os.environ.get("OASIS_TRAIN_CURVE") == "arc":
            return f"arc-v4 index24-48-or-56-or-64-dual clear forward 1 {FORWARD} loaded {CURVE_V} {BREAKAWAY_NS} handoff-70 8s approach-3s {line}"
        if os.environ.get("OASIS_TRAIN_CURVE") == "falcon":
            return f"falcon-v3 at-y308-313 clear forward 1 {FORWARD} loaded {CURVE_V} {BREAKAWAY_NS} handoff-23px 8s approach-3s {line}"
        prefix = "wall-v2"
        if os.environ.get("OASIS_TRAIN_CURVE") == "crossover":
            prefix = "crossover-v1 at-812-816 until-831 forward-only"
        if os.environ.get("OASIS_TRAIN_CURVE") == "apex":
            prefix = "apex-v1 at-y560 until-y555 forward-only approach-22s"
        if os.environ.get("OASIS_TRAIN_CURVE") == "barrier":
            prefix = "barrier-v2 at-1089-1095 rejoin-1124 or-1121-1130 advance-16 forward-only"
        if os.environ.get("OASIS_TRAIN_CURVE") == "final":
            prefix = "final-turn-v1 at-1608-1612 rejoin-1626 approach-11s"
        if os.environ.get("OASIS_TRAIN_CURVE") in ("release", "bend", "final-release"):
            from oasis_control.train.reposition import REVERSE

            prefix = f"wall-v3 at-668-674 back-once {REVERSE} until-6 max-25"
            if os.environ["OASIS_TRAIN_CURVE"] == "bend":
                prefix = f"bend-v2 at-1295-1305 carry-until-1314 progress-250ms-after-3750ms max-4750ms back-once {REVERSE} until-6 max-25 rejoin-1314"
            if os.environ["OASIS_TRAIN_CURVE"] == "final-release":
                prefix = f"final-release-v1 at-1608-1612 back-once {REVERSE} until-6 min-x1589 rejoin-1626 approach-11s"
        return f"{prefix} clear forward 1 {FORWARD} {RUN_V} loaded-curve {CURVE_V} {BREAKAWAY_NS} {RETURN_NS} {line}"
    if line.split()[6:7] == ["clear"]:
        if experiment == "dock_left":
            return (
                f"dock-left-v5 clear reverse 1 {LEFT_DOCK_V} {BREAKAWAY_NS} "
                f"{TAPER_MM} {-CRUISE} {profile()} {LEG_NS} {line}"
            )

        return (
            f"dock-v5 clear forward 1 {FORWARD} near {abs(LEFT_DOCK_V)} "
            f"{BREAKAWAY_NS} {PROGRESS_MM} {profile()} {LEG_NS} {line}"
        )
    return f"lap-v3 covered forward 1 {FORWARD} {RUN_V} {LAP_NS} {line}"


def release_position(active: Path) -> int:
    """Read an optional start coordinate. Still require an exact plan match."""
    path = active.with_suffix(".mission")
    if not path.is_file():
        return 0
    parts = path.read_text(encoding="ascii").split()
    return int(parts[1]) if parts and parts[0] == "release-v1" else 0


def _station_plan(
    line: str, laps: int, pace: Pace | None = None, release_x: int = 0
) -> str:
    # This record can only narrow the running conductor's flying envelope
    from oasis_control.train.flying import COMMAND_TO_ZERO_S
    from oasis_control.train.flying import DISPATCH_S
    from oasis_control.train.flying import FAST
    from oasis_control.train.flying import PARK_MAX
    from oasis_control.train.flying import PARK_MIN
    from oasis_control.train.flying import RETURNS
    from oasis_control.train.flying import SLOW

    if (
        not line.startswith("flying ")
        or type(laps) is not int
        or not 1 <= laps <= RETURNS
    ):
        raise ValueError("Invalid park mission")
    if pace:
        pace.validate_returns(laps)
    prefix = f"pace-v1 {pace.wire} " if pace else ""
    if release_x:
        if (
            type(release_x) is not int
            or not 451 <= release_x <= PARK_MAX
            or (laps != 1 and not pace)
        ):
            raise ValueError("Invalid loaded start pose")
        prefix = f"release-v1 {release_x} reverse-6mm max-x510 once " + prefix
    elif laps == 1 or pace:
        prefix += "loaded-edge-v1 early-cruise "
    return (
        f"{prefix}station-v4 one-bridge-return {laps} {PARK_MIN} {PARK_MAX} "
        f"{SLOW} {FAST} {DISPATCH_S} {COMMAND_TO_ZERO_S} {line}"
    )


def mission_matches(
    active: Path, line: str, laps: int, pace: Pace | None = None, release_x: int = 0
) -> bool:
    """Check the same optional stop instruction at admission and renewal."""
    path = active.with_suffix(".mission")
    try:
        info = path.lstat()
    except FileNotFoundError:
        return laps == 0 and pace is None and not release_x
    return bool(
        laps
        and stat.S_ISREG(info.st_mode)
        and info.st_uid == os.geteuid()
        and not info.st_mode & 0o077
        and info.st_size <= 640
        and path.read_text(encoding="ascii")
        == _station_plan(line, laps, pace, release_x)
    )


def _study_lease(wall_ns: int) -> None:
    """Recovery gates must also observe cancellation between grants."""
    key = os.environ.get("OASIS_STUDY_QUEUE")
    if key is None:
        return
    if not re.fullmatch("q[0-9a-f]{16}", key):
        raise ValueError("Invalid study identity")
    lease = Path(os.environ["K"]) / key / "observed"
    if not lease.is_file() or not 0 <= wall_ns - lease.stat().st_mtime_ns < 250_000_000:
        raise RuntimeError("Study cancelled or operator observation expired")


def issue_lap(
    root: Path,
    grant: Grant,
    now: int,
    *,
    experiment: str = "lap",
    park_after: int = 0,
    release_x: int = 0,
    pace: Pace | None = None,
    reseated: list[dict[str, Any]] | None = None,
    recheck: Path | None = None,
    operator: tuple[Path, Path] | None = None,
) -> None:
    """Publish a bounded plan before enabling the pinned clients."""
    if grant.mode == "live":
        _study_lease(time.time_ns())
    private_directory(root)
    Grant.parse(grant.line, grant.epoch, now)

    if (
        grant.flying != (experiment == "flying")
        or experiment in ("flyby", "flying", "covered_step")
        and grant.entry != "covered"
    ):
        raise ValueError("Wrong crossing grant")
    if experiment not in (
        "lap",
        "dock_left",
        "flyby",
        "flying",
        "wall_return",
        "covered_step",
    ) or (experiment in ("dock_left", "wall_return") and grant.entry != "clear"):
        raise ValueError("Invalid approach direction or start")
    path: Path = root / (grant.epoch + ".lap")
    if path.with_suffix(".active").exists() or path.with_suffix(".pending").exists():
        raise FileExistsError("Epoch already authorized")
    if release_x and (
        experiment != "flying"
        or grant.entry != "covered"
        or (park_after != 1 and not pace)
        or reseated is not None
    ):
        raise ValueError("Release requires a dedicated covered return")
    if grant.study != (pace.elevated_wire if pace else ""):
        raise ValueError("Rolling authority must match the exact plan")
    if pace and not park_after:
        raise ValueError("Pace needs a final park")
    # Validate the final exposure before claiming any single-use paths.
    # A stale frame must leave the pickup hold and the idle epoch intact.
    prior: Handoff | None = None
    hold = root / "pickup.hold"
    if operator is not None and (recheck is not None or not hold.is_file()):
        raise ValueError("Expected one held alarm")
    if (operator is not None or recheck is not None) and not (
        grant.mode == "live" and reseated and pace and pace.motor == "01" and park_after
    ):
        raise ValueError("Recheck requires a live Motor 01 study")
    if grant.mode == "live" and (hold.exists() or reseated is not None):
        from oasis_control.train.recovery import Handoff

        if experiment != "flying" or not reseated:
            raise ValueError("Pickup loss requires a verified new pose")
        prior = Handoff.read(root)
        if prior.epoch == grant.epoch:
            raise ValueError("Stale pickup epoch")
        if recheck is not None:
            prior.witnessed_start(recheck)
            if (root / (prior.epoch + ".previous-loss")).exists() or (
                recheck / "post-idle.epoch"
            ).read_text().strip() != grant.epoch:
                raise ValueError("Recheck already consumed or ownership changed")
        mm = prior.repositioned(
            reseated,
            time.time_ns(),
            same_pose=recheck is not None,
            operator=operator,
            evidence_root=root if pace and pace.motor == "01" and park_after else None,
            epoch=grant.epoch,
        )
    if park_after:
        plan = _station_plan(grant.line, park_after, pace, release_x)
        mission = path.with_suffix(".mission")
        with mission.open("x", encoding="ascii") as output:
            mission.chmod(0o600)
            output.write(plan)
    if prior is not None:
        if operator is not None:
            with path.with_suffix(".operator-motion").open("x") as report:
                report.write((operator[1] / "plan.json").read_text())
        if recheck is not None:
            with path.with_suffix(".recheck").open("x") as note:
                note.write(prior.epoch)
        with path.with_suffix(".reseat").open("x") as record:
            record.write(str(mm))
        os.link(hold, path.with_suffix(".previous-loss"))
    with path.open("x", encoding="ascii") as out:
        path.chmod(0o600)
        out.write(_purpose(grant.line, experiment))
    if grant.mode != "live" or reseated is None:
        issue(root, grant, now)
        return
    # Keep the hold throughout validation and file preparation. Restore it
    # on publication failure without replacing a concurrent incident.
    previous = path.with_suffix(".previous-loss")
    if not hold.samefile(previous):
        raise ValueError("Pickup evidence changed")
    hold.unlink()
    try:
        issue(root, grant, now)
    except BaseException:
        try:
            os.link(previous, hold)
        except FileExistsError:
            pass
        raise


def purpose_matches(active: Path, line: str, experiment: str) -> bool:
    """Legacy reposition authority alone can never admit a circuit."""
    if line.startswith("flying ") != (experiment == "flying") or (
        experiment in ("flyby", "flying", "covered_step")
        and line.split()[6:7] != ["covered"]
    ):
        return False
    path: Path = active.with_suffix(".lap")
    try:
        info: os.stat_result = path.lstat()
    except FileNotFoundError:
        return experiment == "reposition"
    return (
        experiment
        in ("lap", "dock_left", "flyby", "flying", "wall_return", "covered_step")
        and (
            experiment not in ("dock_left", "wall_return")
            or line.split()[6:7] == ["clear"]
        )
        and stat.S_ISREG(info.st_mode)
        and info.st_uid == os.geteuid()
        and not info.st_mode & 0o077
        and info.st_size <= 640
        and path.read_text(encoding="ascii") == _purpose(line, experiment)
    )
