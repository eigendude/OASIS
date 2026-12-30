# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Only the construction moves in T0."""

import json
from hashlib import sha256
from pathlib import Path

import numpy as np
import pytest
from oasis_perception.train.bridge import controller
from oasis_perception.train.installation import PARENT
from oasis_perception.train.installation import rebuild
from oasis_perception.train.track import Track


def test_construction_keeps_the_closed_route_and_wall(tmp_path: Path) -> None:
    source: Path = Path(__file__).parents[1] / "config/track.npz"
    target: Path = tmp_path / "survey.npz"
    rebuild(source, target)
    old: Track = Track(source)
    new: Track = Track(target)
    np.testing.assert_allclose(new.tabletop(0), np.eye(4))
    np.testing.assert_array_equal(new.from_survey, old.from_survey)
    np.testing.assert_array_equal(new.hallway, old.hallway)
    np.testing.assert_allclose(new.joints[:31, 1], 168)
    np.testing.assert_allclose(
        new.joints[:31, 2], [9.6] * 5 + [3.2] + [0] * 21 + [3.2, 9.6, 9.6, 3.2]
    )
    np.testing.assert_allclose(new.joints[77:, 2], 9.6)
    np.testing.assert_allclose(new.contact_centers[1], [128, 168, 19.2])
    np.testing.assert_allclose(
        np.diff(new.joints[:, :2], axis=0),
        np.diff(old.joints[:, :2], axis=0),
        atol=1e-9,
    )
    for i in (0, 4, 5, 26, 27, 28, 29, 30, 31, 77, 78):
        s: float = float(new.along[i])
        a, b = new.contacts(np.array([s - 1e-6, s + 1e-6]))
        assert np.linalg.norm(a - b) < 3e-6
        np.testing.assert_allclose(
            new.pose(s)[:3, :3].T @ new.pose(s)[:3, :3], np.eye(3), atol=1e-10
        )
    assert new.joint(30)[2, 0] < 0
    assert new.joint(30, incoming=True)[2, 0] < 0
    np.testing.assert_allclose(new.extra_z[0], new.extra_z[78], atol=1e-12)
    np.testing.assert_allclose(new.extra_z[:6, :6], old.extra_z[:6, :6])
    assert np.linalg.eigvalsh(new.extra_z).min() > -1e-10
    assert (
        json.loads(controller(target))["survey"]
        == sha256(target.read_bytes()).hexdigest()
    )
    assert sha256(source.read_bytes()).hexdigest() == PARENT
    with pytest.raises(ValueError):
        rebuild(target, tmp_path / "again")
    with pytest.raises(ValueError):
        rebuild(source, source)
