"""The control-fin normal force and geometry roll damping are in the equations."""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from tinkerrocket_sim.physics.sixdof import SixDOF, quat_to_dcm  # noqa: E402
from tinkerrocket_sim.rocket.definition import MotorConfig, RocketDefinition  # noqa: E402


def _coasting_rocket():
    rd = RocketDefinition()
    rd.dry_mass = 1.0
    rd.body_diameter = 0.067
    rd.reference_area = 0.0035
    rd.body_length = 0.8
    rd.nose_length = 0.18
    rd.CNa_total = 0.0
    rd.Cd = 0.0
    rd.cg_from_nose = 0.55
    rd.cp_from_nose = 0.75
    rd.I_roll_launch = 0.002
    rd.I_roll_burnout = 0.002
    rd.I_transverse_launch = 0.05
    rd.I_transverse_burnout = 0.05
    rd.motor = MotorConfig()
    return rd


def test_fin_normal_force_enters_translation():
    state = np.zeros(13)
    state[2] = 100.0
    state[5] = 50.0  # ENU up; body x is up for the vertical initial state
    state[6] = 1.0
    rd0 = _coasting_rocket()
    rd1 = _coasting_rocket()
    rd0.cruciform_fins.Kt_pitch = rd0.cruciform_fins.Kt_yaw = 0.0
    rd1.cruciform_fins.Kt_pitch = rd1.cruciform_fins.Kt_yaw = 0.0
    rd0.cruciform_fins.Kf_pitch = rd0.cruciform_fins.Kf_yaw = 0.0
    rd1.cruciform_fins.Kf_pitch = rd1.cruciform_fins.Kf_yaw = 0.1
    # pitch difference d1-d3 = 2 degrees; no yaw.
    fins = np.array([0.0, 1.0, 0.0, -1.0])
    d0 = SixDOF(rd0).derivatives(state, 0.0, fin_deflections=fins)
    d1 = SixDOF(rd1).derivatives(state, 0.0, fin_deflections=fins)
    a_diff = d1[3:6] - d0[3:6]
    expected = 0.1 * (50.0 / 95.0) ** 2 * 2.0 / 1.0
    assert np.linalg.norm(a_diff) == pytest.approx(expected, rel=1e-5)


def test_geometry_roll_damping_is_selected():
    state = np.zeros(13)
    state[2] = 100.0
    state[5] = 50.0
    state[6] = 1.0
    state[10] = 1.0  # 1 rad/s roll
    rd_fit = _coasting_rocket()
    rd_geo = _coasting_rocket()
    rd_fit.cruciform_fins.Kt_roll = 0.0
    rd_geo.cruciform_fins.Kt_roll = 0.0
    rd_fit.roll_damping_K = 0.0
    rd_fit.roll_damping_source = "fitted"
    rd_geo.roll_damping_K = 0.0
    rd_geo.roll_damping_K_geom = 0.001
    rd_geo.roll_damping_source = "geometry"
    d_fit = SixDOF(rd_fit).derivatives(state, 0.0)
    d_geo = SixDOF(rd_geo).derivatives(state, 0.0)
    # The geometry term is the only difference in the roll equation.
    assert d_geo[10] - d_fit[10] < -1.0
    assert np.isfinite(d_geo).all()
