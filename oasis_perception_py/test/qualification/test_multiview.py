################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Independent support tests for the offline multiview analysis."""

import numpy as np
import pytest
from oasis_perception.qualification.codec import Record
from oasis_perception.qualification.multiview import head_row
from oasis_perception.qualification.multiview import resolution


def test_normal_removes_unlabelled_tangent() -> None:
    j: np.ndarray = np.array([[3, 1, 4], [4, 3, 2]])
    # The unit normal is (-4, 3) / 5. Positive bank raises the near head
    np.testing.assert_allclose(head_row(j, 1), [1, -2, -1])
    np.testing.assert_allclose(head_row(j, -1), [1, -2, 1])
    j[:, 1] += 6 * j[:, 0]
    np.testing.assert_allclose(head_row(j, 1), [1, -2, -1])
    np.testing.assert_allclose(head_row(np.eye(2, 3)[::-1], 1), [-1, 0, 0])


@pytest.mark.parametrize("bad", [np.zeros((2, 3)), np.ones(3), np.eye(2, 3) * np.nan])
def test_bad_projection(bad: np.ndarray) -> None:
    with pytest.raises(ValueError):
        head_row(bad, -1)
    with pytest.raises(ValueError):
        head_row(np.eye(2, 3), 0)


def test_one_hidden_head_prevents_roll_claim() -> None:
    # Even two independent directions cannot separate mean and difference
    j: np.ndarray = np.array([[1, 0, 0], [0, 1, 1]])
    k: np.ndarray = np.array([[1, 0, 0], [0, -1, 1]])
    near: np.ndarray = np.vstack([head_row(v, 1) for v in [j, k]])
    a: np.ndarray = np.vstack([near, head_row(k, -1)])
    assert resolution(near)["rank"] == 2
    assert resolution(near)["gain"] is None
    assert resolution(np.vstack([near, near]))["hidden_mode"]
    assert not resolution(a)["hidden_mode"]
    assert resolution(a)["gain"] == pytest.approx(1 / np.linalg.svd(a)[1][-1])


def test_one_unseen_local_mode_and_t0_contrast() -> None:
    # Fixed frame body motion = material motion + local carrier motion
    body: np.ndarray = np.array([[1, 1]])
    assert resolution(body, body)["gain"] == pytest.approx(1)
    assert resolution(body)["gain"] is None
    assert resolution(np.vstack([body, [0, 1]]))["rank"] == 2
    h: np.ndarray = np.column_stack([np.eye(3), np.zeros(3)])
    assert resolution(h)["hidden_mode"]
    assert resolution(h, h)["gain"] == pytest.approx(1)
    assert resolution(h, np.array([[0, 1, 0, 1]]))["gain"] is None


def test_zero_support_and_weak_direction() -> None:
    assert resolution(np.zeros((2, 3)))["gain"] is None
    assert resolution(np.diag([1, 1e-8]))["gain"] == pytest.approx(1e8)
    for bad in [np.empty((0, 2)), np.array([1]), np.array([[np.inf]])]:
        with pytest.raises(ValueError):
            resolution(bad)


def test_requested_row_scale_cannot_hide_a_missing_mode() -> None:
    for scale in (1e-18, 1.0, 1e18):
        measured: np.ndarray = np.array([[scale, 0.0]])
        target: np.ndarray = np.diag([1.0, 1e-18])
        assert resolution(measured, target)["gain"] is None
        assert resolution(measured, target[:1])["gain"] == pytest.approx(1 / scale)


def test_camera_nuisance_and_independent_reference() -> None:
    # Equal and opposite camera and track shifts cancel on rail pixels.
    # The fixed witness constrains the otherwise free camera component.
    rail: np.ndarray = np.array([[1.0, -1.0]])
    track: np.ndarray = np.array([[1.0, 0.0]])
    assert resolution(rail, track)["hidden_mode"]
    with_reference: np.ndarray = np.vstack([rail, [0.0, -1.0]])
    observed: Record = resolution(with_reference, track)
    assert observed["gain"] == pytest.approx(np.sqrt(2.0))
    assert resolution(with_reference, track * 1e18)["required_rank"] == 2


def test_twist_between_two_sections_needs_both_sides() -> None:
    # Three physical modes at each end. One hidden side at the second
    # section removes the bound on cross-level change across the span.
    full: np.ndarray = np.array([[1, 0, 0], [0, 1, -0.5], [0, 1, 0.5]])
    two: np.ndarray = np.kron(np.eye(2), full)
    twist: np.ndarray = np.array([[0, 0, -1, 0, 0, 1]])
    assert resolution(two, twist)["gain"] == pytest.approx(2)
    assert resolution(two[:-1], twist)["gain"] is None
