# Copyright (C) 2027 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Disconnected Station producer. Read one owned I420 slot, never a video packet."""

from __future__ import annotations

import ctypes
import hashlib
import math
import struct
from copy import deepcopy
from dataclasses import dataclass
from pathlib import Path
from typing import Any
from typing import Callable

import numpy as np

from oasis_control.measurement.panel import Panel
from oasis_control.measurement.support import Row
from oasis_control.nodes.station_capture import BINNED_CALIBRATION
from oasis_control.nodes.station_capture import BINNED_PROJECTION
from oasis_control.nodes.station_capture import registered_value
from oasis_control.train import contact
from oasis_control.train.camera import Camera
from oasis_control.train.drive_profile import PROFILE
from oasis_control.train.observations import FRAME_GAP
from oasis_control.train.observations import View
from oasis_control.train.station_grade import SURVEY
from oasis_control.train.station_grade import XYZ


HEADER: struct.Struct = struct.Struct("<32q")
RESULT: struct.Struct = struct.Struct("<8d4i72s")
PIXELS: int = 640 * 480 * 3 // 2
GAP_NS: int = round(FRAME_GAP * 1e9)
Witness = Callable[[int, int, np.ndarray, Row, np.ndarray], Row]


@dataclass(frozen=True)
class Evidence:
    """Provisional pixel result. Never enough to assert continuity or authority."""

    header: tuple[int, ...]
    view: View
    panel: Row
    detail: Row

    def payload(self) -> Row:
        """Preserve the historical rear and exit only on their own survey."""
        value: list[Any]
        fit: Row
        value, fit = registered_value(
            [self.view.rear, self.view.clear, self.view.exit_px], SURVEY
        )
        return dict(
            producer_pid=self.header[28],
            crop=list(self.header[10:14]),
            format="I420 BT.601 full",
            survey=SURVEY,
            clear=value[1],
            exit_px=value[2],
            fit=fit,
            detail=self.detail,
        )


def exposure(raw: np.ndarray) -> tuple[int, ...]:
    """Validate the original mapping even though the reader sees packed rows."""
    if (
        raw.shape != (HEADER.size + PIXELS,)
        or raw.dtype != np.uint8
        or not raw.flags.c_contiguous
    ):
        raise ValueError("Station plane length or layout")
    e: tuple[int, ...] = HEADER.unpack_from(raw)
    stride: int = e[17]
    if not (
        e[0] == 1
        and e[1] > 0
        and e[2] >= 0
        and e[4] > 0
        and 0 < e[3] <= e[5] <= e[6] <= e[7]
        and 0 < e[8] <= e[9]
        and e[10:17] == (8, 8, 3280, 2460, 640, 480, 2)
        and 640 <= stride <= 8192
        and not stride % 2
        and e[18] in (1, 3)
        and e[19:22] == (0, stride * 480, stride * 600)
        and stride * 720 <= e[22] <= e[23]
        and min(e[24:27]) >= 0
        and e[27] == e[3]
        and e[29] >= 0
        and e[28] > 0
        and e[31] > 0
    ):
        raise ValueError("Station exposure, mode or planes")
    return e


class PlaneObserver:
    """One reader, one calibration. No retained image slot or DMA reference."""

    def __init__(
        self, library: Path, calibration: Path, witness: Witness | None = None
    ) -> None:
        self.registered: bool = "print_in_T0_mm" in contact.SPEC
        if not contact.paired(SURVEY, (calibration / "intrinsics.json").read_bytes()):
            raise ValueError("Unpaired Station lens or survey")
        if self.registered and contact.SPEC["track_y_mm"] != XYZ[1][1] * 1000:
            raise ValueError("Station track offset mismatch")
        if not self.registered:
            name: str
            digest: str
            for name, digest in PROFILE["calibration"].items():
                if (
                    hashlib.sha256((calibration / name).read_bytes()).hexdigest()
                    != digest
                ):
                    raise ValueError("Station departure calibration")
        self.camera: Camera = Camera(
            calibration, registration=contact.SPEC if self.registered else None
        )
        self.panel: Panel = Panel(contact.SPEC)
        self.witness: Witness | None = witness
        self.bgr: np.ndarray = np.empty((480, 640, 3), np.uint8)
        self.lib: Any = ctypes.CDLL(str(library))
        self.lib.station_detect.argtypes = [
            ctypes.c_void_p,
            ctypes.c_int,
            ctypes.c_int,
            ctypes.c_void_p,
        ]
        self.lib.station_detect.restype = ctypes.c_bool
        self.lib.station_bgr.argtypes = [
            ctypes.c_void_p,
            ctypes.c_int,
            ctypes.c_void_p,
            ctypes.c_int,
        ]
        self.lib.station_bgr.restype = ctypes.c_bool
        self.lib.station_detect_bgr.argtypes = [
            *self.lib.station_bgr.argtypes,
            ctypes.c_void_p,
        ]
        self.lib.station_detect_bgr.restype = ctypes.c_bool
        self.result: Any = ctypes.create_string_buffer(RESULT.size)

    def interrupt(self) -> None:
        # A prior departure template cannot span an unseen or vetoed image
        self.camera.edge = None
        self.camera.face = None
        self.camera.exit_patch.remaining = 0
        self.camera.exit_patch.template = None
        self.camera.last_ns = 0
        self.camera.speed_px_s = 0.0

    def inspect(self, raw: np.ndarray) -> Evidence:
        """Inspect one original slot. Shared code tracks the measured exit."""
        e: tuple[int, ...] = exposure(raw)
        pixels: np.ndarray = raw[HEADER.size :]
        # The held survey is bound to a single generation and camera mode.
        if self.registered and (
            e[1] != contact.SPEC["stream_generation"]
            or (e[8], e[9], e[17]) != (7996, 33326, 640)
        ):
            self.interrupt()
            raise ValueError("Station registration generation or camera mode")
        colour: bool = self.registered or self.witness is not None
        detected: bool = (
            self.lib.station_detect_bgr(
                pixels.ctypes.data,
                PIXELS,
                self.bgr.ctypes.data,
                self.bgr.nbytes,
                self.result,
            )
            if colour
            else self.lib.station_detect(pixels.ctypes.data, PIXELS, 2, self.result)
        )
        if not detected:
            raise ValueError("Native detector failure")
        r: tuple[Any, ...] = RESULT.unpack(self.result.raw)
        if r[12].rstrip(b"\0") != contact.DIGEST.encode():
            raise ValueError("Native optical revision")
        if not (
            r[8] in (0, 1, 2, 3, 4)
            and 0 <= r[10] <= r[9]
            and all(map(math.isfinite, r[4:8]))
            and r[7] == contact.SPEC["placement_estimate_m"]
            and (
                all(map(math.isfinite, r[:4])) and r[10] == 1
                if r[8] in (3, 4)
                else all(map(math.isnan, r[:4]))
            )
        ):
            raise ValueError("Invalid native observation")
        detail: Row = dict(
            sensor_ns=e[3],
            request=e[26],
            frame_ns=e[27],
            gain_micro=e[30],
            copy_cpu_ns=e[29],
            format="I420 BT.601 full",
            header_ns=e[4],
            generation=e[1],
            sequence=e[2],
            ordinal=e[31],
            dropped=e[24],
            failed=e[25],
            stride=e[17],
            exposure_us=e[8],
            frame_us=e[9],
            ready_ns=e[7],
            complete_ns=e[5],
            available_ns=e[6],
            registration=contact.DIGEST,
            intrinsics=contact.SPEC["intrinsics"],
            candidates=r[9],
            stripes=r[10],
            native_status=r[8],
            grid=dict(median_px=r[4], max_px=r[5], contrast=r[6]),
        )
        if r[9] or r[8] != 0 or not 0 < e[4] - self.camera.last_ns <= GAP_NS:
            self.interrupt()
        invalid_grid: bool = r[8] == 1 or not (
            0 <= r[4] <= 0.8 and r[4] <= r[5] <= 2 and 20 <= r[6] <= 255
        )
        if invalid_grid and self.witness is None:
            return Evidence(e, View(None, None), dict(status="grid", s_m=None), detail)
        # The installed single direct match already contains the checked
        # native geometry. No second image conversion or detector is needed.
        if not self.registered and self.witness is None and r[8:11] == (3, 1, 1):
            if not contact.SPAN[0] <= r[3] <= contact.SPAN[1]:
                raise ValueError("Native support")
            direct: Row = dict(
                status="observed",
                s_m=r[3],
                grid=dict(detail["grid"], aligned=True),
                camera_frame="camera",
                camera_calibration=BINNED_CALIBRATION,
                candidates=[
                    dict(
                        u_px=r[0],
                        v_px=r[1],
                        side_y_m=r[2],
                        s_m=r[3],
                        striped=True,
                        valid=True,
                    )
                ],
            )
            self.panel.native_edge(direct)
            if "edge_m" not in direct["candidates"][0]:
                return Evidence(
                    e, View(None, None), dict(status="ray", s_m=None), detail
                )
            return Evidence(e, View(None, False), direct, detail)
        # Only reconstruct colour from this same uncompressed exposure. The
        # independent print check, panel and exit use their original algorithms.
        if not colour and not self.lib.station_bgr(
            pixels.ctypes.data, PIXELS, self.bgr.ctypes.data, self.bgr.nbytes
        ):
            raise ValueError("Native colour conversion")
        p: Row = self.panel.observe(self.bgr)
        p.update(camera_frame="camera", camera_calibration=BINNED_CALIBRATION)
        y: np.ndarray = pixels[: 640 * 480].reshape(480, 640)
        proof: Row = {}
        if self.witness is not None:
            proof = self.witness(e[4], e[1], self.bgr, p, y)
            detail["witness"] = proof
        if invalid_grid:
            self.interrupt()
            p.update(status="grid", s_m=None)
            return Evidence(e, View(None, None), p, detail)
        view: View = self.resolve(e, r, p, proof)
        if self.registered and p["status"] == "observed":
            self.check_endpoint(p, detail)
        return Evidence(e, view, p, detail)

    def check_endpoint(self, p: Row, detail: Row) -> None:
        """Withhold a held edge whose sample cell crosses registered support.

        Project the four corners around the measured horizontal and vertical
        centroids with the original geometry. This sensitivity check is neither
        a confidence interval nor a bound on lens, placement or codec error.
        Preserve the independent occupied view and raw candidates on a veto.
        """
        hit: Row = next(
            h for h in p["candidates"] if h.get("striped") and h.get("valid")
        )
        probe: list[float] = [
            (
                self.panel.intersection(hit["u_px"] + du, hit["v_px"] + dv)[0]
                + self.panel.offset
            )
            * 0.001
            for du in (-0.5, 0.5)
            for dv in (-0.5, 0.5)
        ]
        if not all(map(math.isfinite, probe)):
            raise ValueError("Non-finite Station endpoint projection")
        detail["sample_cell_m"] = probe
        if not all(contact.SPAN[0] <= x <= contact.SPAN[1] for x in probe):
            detail["endpoint_candidate_m"] = p["s_m"]
            p.update(status="ambiguous", s_m=None)
            self.interrupt()

    def resolve(
        self, e: tuple[int, ...], r: tuple[Any, ...], p: Row, proof: Row
    ) -> View:
        """An empty search is never a positive observation of the print."""

        def reject(why: str, occupied: bool = False) -> View:
            self.interrupt()
            p.update(status=why, s_m=None)
            return View(None, False if occupied else None)

        if p["status"] != "missing" or p["candidates"]:
            self.interrupt()
        if p["status"] == "grid" or (
            (self.registered or self.witness is not None)
            and proof.get("valid") is not True
        ):
            return reject("unregistered")
        if r[8] == 2 or p["status"] == "ambiguous":
            return reject("ambiguous", proof.get("occupied") is True)
        if r[8] in (3, 4) or p["status"] == "observed":
            hits: list[Row] = [
                h for h in p["candidates"] if h.get("striped") and h.get("valid")
            ]
            if not (
                r[8] in (3, 4)
                and r[10] == 1
                and p["status"] == "observed"
                and len(hits) == 1
                and math.hypot(hits[0]["u_px"] - r[0], hits[0]["v_px"] - r[1]) <= 2
                and (
                    not (self.registered or self.witness is not None)
                    or proof.get("occupied") is True
                )
            ):
                return reject("conflict")
            if r[8] == 4 or not all(
                contact.SPAN[0] <= x <= contact.SPAN[1] for x in (r[3], p["s_m"])
            ):
                return reject("unsupported", True)
            # Keep native subpixel precision on a unique original. Several
            # proposals require the full cap and rival checks above.
            if r[9] == 1:
                peak: Row = hits[0]
                peak.update(u_px=r[0], v_px=r[1], side_y_m=r[2], s_m=r[3])
                peak.pop("edge_m", None)
                p["s_m"] = r[3]
                self.panel.native_edge(p)
                if "edge_m" not in peak:
                    return reject("ray")
            return View(None, False)
        if (p["candidates"] or r[9] or r[10]) and proof.get("occupied") is False:
            return reject("conflict")
        if p["candidates"] or r[9] or r[10] or proof.get("occupied") is True:
            return reject("partial", True)
        if (self.registered or self.witness is not None) and proof.get(
            "occupied"
        ) is not False:
            return reject("visibility")
        if p["status"] != "missing" or p["s_m"] is not None:
            return reject("conflict")
        view: View = self.camera.observe(self.bgr, source_ns=e[4])
        if view.clear is False and view.rear is None and view.exit_px is None:
            p["status"] = "partial"
        return view


class Continuity:
    """A terminal discontinuity retires this epoch, including any exit template."""

    def __init__(self, generation: int, pid: int, info: Row) -> None:
        self.generation: int = generation
        self.pid: int = pid
        self.info: Row = deepcopy(info)
        self.last: tuple[int, ...] | None = None
        self.retired: bool = False

    def check(self, e: tuple[int, ...], now_ns: int, mono_ns: int) -> None:
        previous: tuple[int, ...] | None = self.last
        if self.retired or not (
            e[1] == self.generation
            and e[28] == self.pid
            and e[4] <= now_ns < e[4] + GAP_NS
            and e[7] <= mono_ns < e[3] + GAP_NS
            and (
                previous is None
                or (
                    e[2] == previous[2] + 1
                    and e[31] == previous[31] + 1
                    and e[26] == previous[26] + 1
                    and e[24:26] == previous[24:26]
                    and e[9:24] == previous[9:24]
                    and 0 < e[3] - previous[3] <= GAP_NS
                    and 0 < e[4] - previous[4] <= GAP_NS
                )
            )
        ):
            self.retired = True
            raise ValueError("Withdraw Station plane epoch")
        self.last = e

    def paired(self, info: Row, stamp: int) -> bool:
        """Require the original CameraInfo for use, independent of I420 arrival."""
        header: Row = info["header"]
        t: Row = header["stamp"]
        roi: Row = info["roi"]
        return bool(
            t["sec"] * 10**9 + t["nanosec"] == stamp
            and 0 <= t["nanosec"] < 10**9
            and header["frame_id"] == self.info["frame"] == "camera"
            and info["distortion_model"] == self.info["model"]
            and (info["width"], info["height"]) == (640, 480)
            and all(tuple(info[k]) == tuple(self.info[k]) for k in ("k", "d", "r"))
            and tuple(info["p"]) == BINNED_PROJECTION
            and info["binning_x"] in (0, 1)
            and info["binning_y"] in (0, 1)
            and not (roi["x_offset"] or roi["y_offset"] or roi.get("do_rectify"))
            and (roi["width"], roi["height"]) in ((0, 0), (640, 480))
        )
