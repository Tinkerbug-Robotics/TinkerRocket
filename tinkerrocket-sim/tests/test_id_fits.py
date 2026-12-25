"""The system-ID fits recover a known plant from clean synthetic data."""
import sys
from pathlib import Path

import numpy as np
import pytest

SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
sys.path.insert(0, str(SCRIPTS))

from id_pitch_fit import _simulate, fit_pitch  # noqa: E402
from id_roll_fit import fit_roll  # noqa: E402


def test_pitch_second_order_with_zero_recovers_known_plant():
    dt = 1 / 500
    t = np.arange(0, 4, dt)
    rng = np.random.default_rng(1)
    from scipy.signal import butter, filtfilt
    b, a = butter(2, 5 / 250)
    u = filtfilt(b, a, rng.normal(0, 1, t.size) * 0.5)
    q = _simulate([3.0, 8.0, 25.0, 0.4, 0.03], t, u)
    data = dict(
        time=t, q=q, qbar=np.full_like(t, 500.0), speed=np.full_like(t, 30.0),
        pitch_cmd_flight_stabilization=u, pitch_cmd_fins=None, source="synthetic",
    )
    r = fit_pitch(data, command="flight_stabilization", qbar_ref=500.0)
    assert r["K"] == pytest.approx(3.0, rel=1e-3)
    assert r["z_rad_s"] == pytest.approx(8.0, rel=1e-3)
    assert r["wn_rad_s"] == pytest.approx(25.0, rel=1e-3)
    assert r["zeta"] == pytest.approx(0.4, rel=1e-3)
    assert r["delay_s"] == pytest.approx(0.03, abs=0.003)
    assert r["r2"] > 0.999
    assert r["identifiable"]


def test_roll_qbar_fit_recovers_authority_and_damping():
    dt = 1 / 500
    t = np.arange(0, 4, dt)
    rng = np.random.default_rng(2)
    from scipy.signal import butter, filtfilt
    b, a = butter(2, 5 / 250)
    u = filtfilt(b, a, rng.normal(0, 1, t.size) * 0.5)
    qbar = np.full_like(t, 500.0)
    speed = np.full_like(t, 30.0)
    p = np.zeros_like(t)
    for i in range(1, t.size):
        pdot = 0.002 * qbar[i] * u[i] - 0.01 * speed[i] * p[i - 1] + 0.2 * qbar[i]
        p[i] = p[i - 1] + pdot * dt
    data = dict(
        time=t, p=p, qbar=qbar, speed=speed, roll_cmd=u,
        roll_only=np.zeros(t.size, dtype=bool), source="synthetic",
    )
    r = fit_roll(data)
    assert r["a"] == pytest.approx(0.002, rel=1e-2)
    assert r["b"] == pytest.approx(-0.01, rel=1e-2)
    assert r["c"] == pytest.approx(0.2, rel=1e-2)
    assert r["r2"] > 0.999
    # The command mean is near zero here; bias_equiv_deg is still allowed to be
    # large because the fit has a free qbar bias term.
