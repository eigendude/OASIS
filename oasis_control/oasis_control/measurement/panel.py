# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Direct rear contact of the Motor 01 boxcar in native Station colour."""

from __future__ import annotations

import cv2 as cv
import numpy as np

from oasis_control.measurement.support import Row


def stripe_windows(mapping: Row) -> tuple[int, ...]:
    """Use the predetermined aperture, independent of observed contrast."""
    rows: list[int] = mapping.get("stripe_window_rows", [280] * 640)
    if (
        not isinstance(rows, list)
        or len(rows) != 640
        or any(type(i) is not int or i not in (277, 280) for i in rows)
    ):
        raise ValueError("Invalid Station stripe windows")
    return tuple(rows)


# Keep the same reduction axes and rounding as each individual window.
_CAPS: np.ndarray = np.arange(14, 30)[:, None] + np.arange(6)
_INSIDE: np.ndarray = np.arange(-55, -27)
_OUTSIDE: np.ndarray = np.arange(28, 44)


class Panel:
    """A single optical geometry, with no predicted or carried observations."""

    def __init__(self, mapping: Row) -> None:
        self.k: np.ndarray = np.array(mapping["K"])
        self.d: np.ndarray = np.array(mapping["D"])
        self.camera: np.ndarray = np.array(mapping["camera_from_T0_mm"])
        self.inverse: np.ndarray = np.linalg.inv(self.camera)
        self.anchor: np.ndarray = np.array(mapping["grid_px"], np.float32)
        self.sign: np.ndarray = np.array(
            [1 if (j // 8 + j % 8) % 2 else -1 for j in range(24)]
        )
        self.offset: float = mapping["edge_to_contact_mm"]
        # Move the fixed-size colour search only. Grid and grip tests
        # always use raw coordinates, including when the band moves.
        self.shift: int = mapping.get("panel_shift_px", 0)
        if type(self.shift) is not int or not 0 <= 240 + self.shift <= 480 - 130:
            raise ValueError("Clipped Station colour strip")
        # Same 22 mm guard measured from the surveyed centre of the
        # Station straight. Older artifacts used the 180 mm bridge.
        self.track_y: float = mapping.get("track_y_mm", 180.0)
        if self.track_y not in (168.0, 180.0):
            raise ValueError("Unknown Station straight")

        self.windows: tuple[int, ...] = stripe_windows(mapping)

    def grid(self, im: np.ndarray) -> Row:
        """Require saddle polarity as well as convergence at the upper 3 rows."""
        gray: np.ndarray = cv.cvtColor(im[:180], cv.COLOR_BGR2GRAY)
        corners: np.ndarray = cv.cornerSubPix(
            gray,
            self.anchor.copy(),
            (6, 6),
            (-1, -1),
            (cv.TERM_CRITERIA_EPS + cv.TERM_CRITERIA_COUNT, 12, 0.01),
        )
        err: np.ndarray = np.linalg.norm(corners - self.anchor, axis=1)
        u, v = self.anchor.round().astype(int).T

        # Seven pixels reaches the interior of each neighbouring quadrant
        def a(i: int, j: int) -> np.ndarray:
            return gray[v + j * 7, u + i * 7].astype(float) * self.sign

        contrast: np.ndarray = np.minimum(a(-1, -1), a(1, 1)) - np.maximum(
            a(-1, 1), a(1, -1)
        )
        med: float = float(np.median(err))
        maximum: float = float(err.max())
        floor: float = float(contrast.min())
        # Preserve a subpixel median and stay within two pixels everywhere.
        # A half-contrast print must still have 20 counts of separation
        return {
            "median_px": med,
            "worst_px": maximum,
            "contrast": floor,
            "aligned": med <= 0.8 and maximum <= 2 and (floor >= 20),
        }

    def ray(self, u: float, v: float) -> np.ndarray:
        pt: np.ndarray = cv.undistortPoints(
            np.array([[[u, v]]], np.float64), self.k, self.d
        )[0, 0]
        return self.inverse[:3, :3] @ np.r_[pt, 1.0]

    @staticmethod
    def peaks(im: np.ndarray, shift: int = 0) -> list[Row]:
        """Screen falling edges in two yellow bands and the red end grille."""
        blue, green, red = cv.split(im[240 + shift : 370 + shift])
        gray: np.ndarray = cv.addWeighted(red, 0.5, green, 0.5, 0.0, dtype=cv.CV_32F)

        def profile(lo: int, hi: int) -> np.ndarray:
            return cv.GaussianBlur(
                gray[lo - 240 : hi - 240].mean(0)[None, :], (9, 1), 1.5
            )[0]

        line: np.ndarray = profile(286, 298)
        d: np.ndarray = line[:-10] - line[10:]
        top: np.ndarray = profile(259, 274)
        td: np.ndarray = top[:-10] - top[10:]
        cand: list[Row] = []
        # Differences span ten pixels. Leave space for the full grip and
        # background checks. Both branches need at least 15 counts
        edges: np.ndarray = 5 + np.flatnonzero(
            (d == cv.dilate(d[None, :], np.ones((1, 15), "uint8"))[0]) & (d > 15)
        )
        edges = edges[(edges >= 76) & (edges <= 590)]
        if not edges.size:
            return cand
        # Evaluate all candidates, including possible rivals. Half-integer
        # intensities sum exactly over these windows in float32. Preserve
        # the per-row mean before averaging across rows.
        inside: np.ndarray = edges[:, None] + _INSIDE
        exterior: np.ndarray = edges[:, None] + _OUTSIDE
        bands: np.ndarray = gray[16:123, inside].mean(2)
        floors: np.ndarray = bands[45:62].min(0)
        upper: np.ndarray = bands[29:41].mean(0)
        lower: np.ndarray = bands[76:88].mean(0)
        chroma: np.ndarray = np.subtract(
            red[47:56, inside], blue[47:56, inside], dtype=np.float32
        ).mean((0, 2))
        background: np.ndarray = gray[47:58, exterior].mean((0, 2))
        for index, edge in enumerate(edges):
            c: int = int(edge)
            j: int = c - 5
            # Perspective shifts the upper edge away from the principal ray
            v: int = round(c + (c - 310) * 0.033) - 5
            match: int = int(np.argmax(td[v - 6 : v + 7])) + v - 6
            floor: float = float(floors[index])
            hi: float = float(upper[index])
            low: float = float(lower[index])
            yellow: float = float(chroma[index])
            outside: float = float(background[index])
            detail: list[float] = [
                float(d[j]),
                float(td[match]),
                min(hi, low) - floor,
                hi - outside,
                yellow,
            ]
            # Require yellow above and below a dark band and a darker
            # exterior. At oblique angles the red grille can replace the
            # upper drop only with increased lower contrast
            if not all(a > b for a, b in zip(detail, [15, -256, 25, 20, 25])):
                continue
            grille: bool = False
            if c < 300:
                tile: np.ndarray = im[241 + shift : 255 + shift, c - 2 : c + 12].astype(
                    np.float32
                )
                base: np.ndarray = im[
                    241 + shift : 255 + shift, c - 31 : c - 15
                ].astype(np.float32)
                redtile: np.ndarray = (
                    (tile[:, :, 2] > 80)
                    & (tile[:, :, 1] < 0.55 * base[:, :, 1].mean())
                    & (tile[:, :, 2] - tile[:, :, 1] > 65)
                )
                grille = bool(
                    np.count_nonzero(redtile) > 18 and np.mean(base[:, :, 1]) > 32
                )
            if detail[1] > 14 or (
                grille and all(a > b for a, b in zip(detail, [22, -255, 30, 24, 35]))
            ):
                cand.append(
                    {
                        "u": c,
                        "grille": grille,
                        "upper": match + 5,
                        "check": [round(a, 1) for a in detail],
                    }
                )
        return cand

    @staticmethod
    def center(im: np.ndarray, u: int, shift: int = 0) -> float | None:
        """Subpixel centroid of falling gradients along the panel end."""
        line: np.ndarray = (
            im[286 + shift : 298 + shift, u - 11 : u + 11, 1:]
            .astype(np.float32)
            .mean(axis=(0, 2))
        )
        g: np.ndarray = cv.GaussianBlur(line[None, :], (7, 1), 1.2)[0]
        wt: np.ndarray = np.maximum(g[1:-3] - g[3:-1], 0)
        return (
            float(u - 9 + np.average(np.arange(len(wt)), weights=wt))
            if wt.sum()
            else None
        )

    def intersection(self, u: float, v: float) -> tuple[float, float]:
        """Return the physical edge and side depth in T0 millimetres."""
        # Top of the black band at rail + 88 mm. The vertical gradient
        # sample is centered 46 pixels inboard. Its depth changes with yaw
        origin: np.ndarray = self.inverse[:3, 3]
        ray: np.ndarray = self.ray(u - 46, v)
        side: float = float(origin[1] + ray[1] * (107.2 - origin[2]) / ray[2])
        ray = self.ray(u, 291.5 + self.shift)
        edge: float = float(origin[0] + ray[0] * (side - origin[1]) / ray[1])
        return edge, side

    def native_edge(self, measured: Row) -> None:
        """Recover the omitted edge from native pixels, never from chainage."""
        if measured["status"] == "observed":
            peak: Row = measured["candidates"][0]
            edge, side = self.intersection(peak["u_px"], peak["v_px"])
            # Agreement to one nanometre is a numerical consistency check.
            # Native and decoded rays use identical geometry and units.
            if abs(side * 0.001 - peak["side_y_m"]) < 1e-9:
                peak["edge_m"] = edge * 0.001

    def corner(self, im: np.ndarray, c: int) -> Row | None:
        """Intersect the end edge with the side plane inferred on this frame."""
        window: int = self.windows[c]
        y: np.ndarray = cv.addWeighted(
            im[window + self.shift : window + 64 + self.shift, c - 65 : c + 34, 1],
            0.5,
            im[window + self.shift : window + 64 + self.shift, c - 65 : c + 34, 2],
            0.5,
            0.0,
            dtype=cv.CV_32F,
        )
        bar: np.ndarray = y[:, 0:38].mean(1)
        contrast: np.ndarray = bar[:-3] - bar[3:]
        # Two-plate dark band, yellow separator and single-plate stripe.
        # The second drop is about 15 px below the first
        candidates: np.ndarray = np.arange(10, 30)
        score: np.ndarray = (
            contrast[candidates]
            + 0.6 * contrast[candidates + 15]
            - 0.6 * contrast[candidates + 10]
        )
        j: int = int(candidates[np.argmax(score)])
        w: np.ndarray = np.maximum(0, contrast[j - 3 : j + 4])
        if w.sum() <= 0:
            return None
        b: float = j + 1.5 + float(w @ np.arange(-3, 4)) / float(w.sum())
        h: int = int(round(b))
        change: float = float(bar[h - 8 : h - 3].mean() - bar[h + 2 : h + 8].mean())
        inside: float = float(y[h + 3 : h + 8, 52:60].mean())
        continuation: float = float(y[h - 8 : h - 3, 52:60].mean() - inside)
        bright: float = float(bar[h + 11 : h + 15].mean() - bar[h + 3 : h + 8].mean())
        band: float = float(bar[h + 11 : h + 15].mean() - bar[h + 17 : h + 20].mean())
        u: float | None = self.center(im, c, self.shift)
        if u is None:
            return None
        edge, side = self.intersection(u, b + window + self.shift)
        if not self.track_y + 3 <= side <= self.track_y + 25:
            return None
        striped: bool = bool(
            change >= 24
            and continuation >= 0.52 * change
            and bright >= 0.15 * change
            and band >= 0.08 * change
        )
        # The handle caps are 20 and 60 mm from the physical panel end.
        # Project the two samples on the outside face of the grab bar
        pts: np.ndarray = (
            np.array([[edge + x, side + 3.2, 121.2] for x in (20, 60)])
            @ self.camera[:3, :3].T
            + self.camera[:3, 3]
        )
        px: np.ndarray = cv.projectPoints(
            pts, np.zeros(3), np.zeros(3), self.k, self.d
        )[0].reshape(-1, 2)
        guards: list[list[float]] = []
        passed: bool = striped
        for i, (u0, v0) in enumerate(px):
            x0, y0 = round(u0), round(v0) - 1
            if not 26 <= x0 <= 614 or not 3 <= y0 <= 476:
                return None
            p: np.ndarray = (
                im[y0 - 3 : y0 + 4, x0 - 25 : x0 + 26, 1:]
                .astype(np.float32)
                .mean(axis=(0, 2))
            )
            # Bright yellow cap between the dark grip and the panel
            cap: float = p[_CAPS].mean(1).max()
            grip: float = (p[0:7] if i == 0 else p[43:50]).mean()
            base: float = (p[40:47] if i == 0 else p[3:10]).mean()
            guards.append([round(float(z), 2) for z in (cap, grip, base)])
            passed = bool(
                passed and cap - grip > 0.22 * change and base - grip > 0.15 * change
            )
        context: float = float(
            im[270 + self.shift : 324 + self.shift, c + 4 : c + 25]
            .astype(np.float32)
            .mean()
        )
        return {
            "striped": striped,
            "caps": guards,
            "cap_px": px.tolist(),
            "outside": context,
            "u_px": u,
            "v_px": b + window + self.shift,
            "side_y_m": side * 0.001,
            "edge_m": edge * 0.001,
            "s_m": (edge + self.offset) * 0.001,
            "band_contrast": [change, continuation, bright, band],
            "valid": passed and context > 3,
        }

    def observe(self, image: np.ndarray) -> Row:
        """One raw BGR frame. A second matching stripe vetoes the fix."""
        if image.shape != (480, 640, 3) or image.dtype != np.uint8:
            raise ValueError("Unregistered camera buffer")
        grid: Row = self.grid(image)
        candidates: list[Row] = self.peaks(image, self.shift)
        matches: list[Row] = []
        for p in candidates:
            hit: Row | None = self.corner(image, p["u"])
            if hit:
                p.update(hit)
                if hit["striped"]:
                    matches.append(hit)
        reason: str = "missing"
        s: float | None = None
        if not grid["aligned"]:
            reason = "grid"
        elif len(matches) > 1:
            reason = "ambiguous"
        elif matches and matches[0]["valid"]:
            s = matches[0]["s_m"]
            reason = "observed"
        return {"grid": grid, "candidates": candidates, "status": reason, "s_m": s}
