################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Freeze the J76 child survey and test gradients on both adjacent curves."""

from __future__ import annotations

import json
from hashlib import sha256
from pathlib import Path

import numpy as np
import pytest
from oasis_perception.train import installation
from oasis_perception.train import station_turn
from oasis_perception.train.bridge import controller
from oasis_perception.train.track import Track


def test_station_return(tmp_path: Path) -> None:
    base: Path = Path(__file__).parents[1] / "config/track.npz"
    parent: Path = tmp_path / "straight.npz"
    child: Path = tmp_path / "turn.npz"
    installation.rebuild(base, parent)
    station_turn.rebuild(parent, child)
    key: str = sha256(child.read_bytes()).hexdigest()
    assert key == "82df62189e373a4999d15475155ee4b2adfe829083510337bef37134750d01a1"
    with np.load(child) as archive:
        assert str(archive["parent_sha256"]) == station_turn.PARENT
        assert str(archive["edition"]) == station_turn.EDITION
    a, b = Track(parent), Track(child)
    for name in ("along", "turn", "bank", "plan_derivative", "from_survey", "hallway"):
        np.testing.assert_array_equal(getattr(a, name), getattr(b, name))
    delta: np.ndarray = np.zeros_like(a.joints)
    delta[76, 2] = 3.2
    np.testing.assert_allclose(b.joints - a.joints, delta)
    np.testing.assert_allclose(b.joints[73:, 2], [3.2, 3.2, 3.2, 6.4, 9.6, 9.6])
    np.testing.assert_array_equal(b.joints[0], b.joints[-1])
    np.testing.assert_allclose(b.joints[:31, 1], 168.0)
    np.testing.assert_allclose(b.joints[27:31, 2], [3.2, 9.6, 9.6, 3.2])
    np.testing.assert_array_equal(b.contact_centers[:75], a.contact_centers[:75])
    np.testing.assert_array_equal(b.contact_centers[78:], a.contact_centers[78:])
    np.testing.assert_allclose(b.contact_centers[75:78, 2], [12.8, 15.99708306, 19.2])
    grade: np.ndarray = np.diff(b.contact_centers[:, 2]) / np.diff(b.along)
    np.testing.assert_allclose(
        grade[73:], [0, 0, 0.025441578617698, 0.025488003171708, 0], atol=1e-12
    )
    for j in range(73, 79):
        rise: np.ndarray = b.contact_centers[j] - b.joints[j]
        for incoming in (True, False):
            axes: np.ndarray = b.joint(j, incoming=incoming)[:3, :3]
            assert rise @ axes[:, 2] == pytest.approx(9.6)
            assert (axes[2, 0] > 0) == (j - int(incoming) in (75, 76))
        s: float = float(b.along[j])
        left, right = b.contacts(np.array([s - 1.0e-6, s + 1.0e-6]))
        assert np.linalg.norm(left - right) < 3.0e-6
    # Independent reconstruction from December plate changes and rebuilt
    # supports, including the three changed rows in the earlier far span
    keep: np.ndarray = np.arange(79) != 76
    np.testing.assert_array_equal(
        b.extra_z[np.ix_(keep, keep)], a.extra_z[np.ix_(keep, keep)]
    )
    np.testing.assert_array_equal(b.covariance[keep], a.covariance[keep])
    assert b.covariance[76, 2, 2] - a.covariance[76, 2, 2] == pytest.approx(0.6436)
    counts: np.ndarray = np.zeros(79)
    counts[[0, 3, 4, 5, 27, 28, 29, 30, 76, 77, 78]] = [2, 2, 3, 1, 1, 3, 3, 1, 1, 2, 2]
    np.testing.assert_allclose(
        b.extra_z[76], counts * 0.06**2 + np.eye(79)[76] * 0.8**2, atol=1e-12
    )
    np.testing.assert_array_equal(b.extra_z[0], b.extra_z[-1])
    assert np.linalg.eigvalsh(b.extra_z).min() > -1.0e-12
    payload: bytes = controller(child)
    assert json.loads(payload)["survey"] == key
    assert (
        sha256(payload).hexdigest()
        == "ea2b4b43ca54b5c35d9c395496d9dfdd3725409b3b9980ae62371c7d5dcdf302"
    )
    with pytest.raises(ValueError):
        station_turn.rebuild(child, tmp_path / "repeat.npz")
    with pytest.raises(FileExistsError):
        station_turn.rebuild(parent, child)


def test_correlated_grades() -> None:
    from oasis_perception.world.factors import stack
    from oasis_perception.world.survey import load
    from oasis_perception.world.survey import track

    path: Path = Path(__file__).parents[2] / "oasis_visualization/config/train.yml.gz"
    world = load(path)
    route = track(world)
    dz: np.ndarray = np.diff(np.eye(79), axis=0) / np.diff(route.distances)[:, None]
    basis: np.ndarray = np.asarray(world["rail"]["basis"])[2::3]
    grades = stack(*(route.grade(i) for i in range(78)))
    cov: np.ndarray = grades.cross(grades)
    np.testing.assert_allclose(cov, dz @ (basis @ basis.T) @ dz.T, atol=1.0e-14)
    assert grades.covariance is None
    np.testing.assert_allclose(np.diff(route.distances) @ cov, 0, atol=1e-13)
    with pytest.raises(IndexError):
        route.grade(78)
