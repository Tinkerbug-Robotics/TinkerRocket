"""Qbar/V^2 scaling for the guided accel->fin map."""
import pytest

from tinkerrocket_sim.physics.qbar_schedule import (
    effective_accel_limit_mps2, qbar_accel_to_fin_scale)


def test_reference_condition_is_unity():
    assert qbar_accel_to_fin_scale(35.0, 1.225, 35.0) == pytest.approx(1.0)


def test_speed_and_density_scaling():
    assert qbar_accel_to_fin_scale(47.0, 1.225, 35.0) == pytest.approx((35.0 / 47.0) ** 2)
    # Thinner air at the same speed needs more fin.
    assert qbar_accel_to_fin_scale(35.0, 0.8, 35.0) == pytest.approx(1.225 / 0.8)


def test_minimum_speed_and_max_scale():
    assert qbar_accel_to_fin_scale(0.0, 1.225, 35.0, max_scale=4.0) == 4.0
    # Below v_min the scale uses v_min, then the max_scale cap.
    assert qbar_accel_to_fin_scale(10.0, 1.225, 35.0, v_min_mps=15.0,
                                   max_scale=4.0) == pytest.approx(4.0)
    assert qbar_accel_to_fin_scale(10.0, 1.225, 35.0, v_min_mps=15.0,
                                   max_scale=10.0) == pytest.approx((35.0 / 15.0) ** 2)


def test_invalid_conditions_saturate():
    assert qbar_accel_to_fin_scale(35.0, 0.0, 35.0, max_scale=5.0) == 5.0
    assert qbar_accel_to_fin_scale(35.0, 1.225, 0.0, max_scale=5.0) == 5.0


def test_accel_limit_follows_the_fin_authority():
    # At low qbar the map is larger, so the same physical fin travel represents
    # less acceleration; the limit is min(max_accel, max_fin / map).
    assert effective_accel_limit_mps2(20.0, 15.0, 4.0) == pytest.approx(3.75)
    assert effective_accel_limit_mps2(20.0, 15.0, 1.0) == pytest.approx(15.0)
    assert effective_accel_limit_mps2(20.0, 15.0, 2.0) == pytest.approx(7.5)
    assert effective_accel_limit_mps2(20.0, 15.0, 0.0) == pytest.approx(20.0)
