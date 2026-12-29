# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0

"""Offline observation and provenance checks."""

import numpy as np
import pytest

from oasis_control.measurement.feeder_rms import MeterReceipt
from oasis_control.measurement.feeder_rms import branch_rms
from oasis_control.measurement.feeder_rms import decode_pair
from oasis_control.measurement.feeder_rms import possible_rms


def test_high_bit_and_scale() -> None:
    assert decode_pair(344, 32.0) == (344 / 1024, 344 / 2048)
    assert decode_pair(32768, 32.0) == (-32, 16)
    with pytest.raises(ValueError):
        decode_pair(-1, 32.0)


def test_switched_moments_with_shared_bias() -> None:
    signal: np.ndarray = np.array([0, 0, 0, 0.4])
    bias: np.ndarray = np.array([[-0.064], [0.003]])
    sign: np.ndarray = np.array([1, -1])
    predicted: np.ndarray = branch_rms(sign * 0.1, 0.04, 1.1, bias, 0.023)
    direct: np.ndarray = 1.1 * signal * sign[:, None] + bias[:, :, None]
    np.testing.assert_allclose(predicted**2, (direct**2).mean(axis=-1) + 0.023**2)
    np.testing.assert_allclose(
        possible_rms(predicted, sign * 0.5, 1.1, bias, 0.023)[1], 0.2
    )
    assert predicted[0, 0] < predicted[0, 1]
    assert predicted[1, 0] > predicted[1, 1]


def test_ambiguous_and_impossible() -> None:
    np.testing.assert_allclose(possible_rms(0.02, 1, 1, -0.06, 0), [0.04, 0.08])
    assert np.isnan(possible_rms(0.02, 0, 1, -0.06, 0)).all()
    with pytest.raises(ValueError):
        possible_rms(0.02, 2, 1, -0.06, 0)
    with pytest.raises(ValueError):
        branch_rms(0.1, 0.005, 1, 0, 0)


def test_missing_late_and_misordered() -> None:
    sample: MeterReceipt = MeterReceipt(100, 112, 121, 132)
    assert sample.support(32) == (36, 112)
    assert sample.available(132) and not sample.available(131)
    assert not MeterReceipt(100, 112, None, 132).available(999)
    assert not MeterReceipt(100, 112, 113, None).available(999)
    assert not MeterReceipt(100, 112, 111, 132).available(999)
    with pytest.raises(ValueError):
        MeterReceipt(100, 99, None, None).support(32)
