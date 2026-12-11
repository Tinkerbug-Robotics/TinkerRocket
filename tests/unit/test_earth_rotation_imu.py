"""The Earth's rotation on a simulated IMU, where the sensors are made for the raw filter's replays and the rig (#1529).

The flight computer's raw filter takes the Earth's rotation off its IMU (TR_RawGnssEKF earth_rate), so a simulated
IMU must read it: the gyro the Earth's rate, the accelerometer the Coriolis force 2 W_ie x v that holds the path over
the turning ground. Three tools put it on a flat-earth flight's IMU, each with its own few lines (none imports the
others): sim_events.py (the sim grid's events), px_events.py (a PX1105R rig capture's events) and sim_replay_blob.py
(the TR_SIM_REPLAY file). They must agree, and the two that take a sensors CSV add it only to one whose header says it
has none (sim_flight_3d.py's), never to one that has it already (signalsim_sensors.py's).
"""
import gzip
import math
import sys
import unittest
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
REPO_ROOT = HERE.parents[1]
for p in (HERE, REPO_ROOT / "tools", REPO_ROOT / "tools" / "raw_replay"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import px_events  # noqa: E402
import sim_replay_blob as srb  # noqa: E402
from test_sim_replay_blob import tiny_flight  # noqa: E402

try:
    import sim_events  # noqa: E402
    HAVE_SIM_EVENTS = True
except ImportError:  # pragma: no cover - only where the gnss repo's model is on PYTHONPATH
    HAVE_SIM_EVENTS = False

OMEGA = 7.2921151467e-5


def flight(n=50, seed=4):
    """n rows of made-up attitudes (body FRD -> NED, scalar first) and velocities (NED, m/s)."""
    rng = np.random.default_rng(seed)
    q = rng.normal(size=(n, 4))
    q /= np.linalg.norm(q, axis=1)[:, None]
    v = rng.normal(0.0, 400.0, size=(n, 3))
    return q, v


def dcm_b2n(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def expected(lat_deg, q, v):
    lat = math.radians(lat_deg)
    w_n = OMEGA * np.array([math.cos(lat), 0.0, -math.sin(lat)])
    C = np.stack([dcm_b2n(x).T for x in q])               # NED -> body
    return np.einsum("nij,nj->ni", C, 2.0 * np.cross(w_n, v)), np.einsum("nij,j->ni", C, w_n)


class EarthRotationImuTest(unittest.TestCase):

    def test_px_events_terms(self):
        q, v = flight()
        da, dg = px_events.earth_rotation_imu(38.0, q, v)
        ea, eg = expected(38.0, q, v)
        np.testing.assert_allclose(da, ea, atol=1e-12)
        np.testing.assert_allclose(dg, eg, atol=1e-15)
        np.testing.assert_allclose(np.linalg.norm(dg, axis=1), OMEGA, rtol=1e-12)

    def test_the_blobs_terms(self):
        q, v = flight()
        n = len(q)
        cols = {"qw": q[:, 0], "qx": q[:, 1], "qy": q[:, 2], "qz": q[:, 3],
                "vn_mps": v[:, 0], "ve_mps": v[:, 1], "vd_mps": v[:, 2]}
        for c in ("fx_mps2", "fy_mps2", "fz_mps2", "wx_rps", "wy_rps", "wz_rps"):
            cols[c] = np.full(n, 0.25)
        out = srb.with_earth_rotation(cols, -33.0)
        ea, eg = expected(-33.0, q, v)
        np.testing.assert_allclose(np.stack([out[c] for c in ("fx_mps2", "fy_mps2", "fz_mps2")], 1) - 0.25, ea,
                                   atol=1e-12)
        np.testing.assert_allclose(np.stack([out[c] for c in ("wx_rps", "wy_rps", "wz_rps")], 1) - 0.25, eg,
                                   atol=1e-15)
        self.assertIs(out["qw"], cols["qw"])               # the rest as it was
        np.testing.assert_array_equal(cols["fx_mps2"], 0.25)   # and the caller's columns untouched

    @unittest.skipUnless(HAVE_SIM_EVENTS, "sim_events needs the gnss repo's model on PYTHONPATH")
    def test_sim_events_terms(self):
        q, v = flight()
        C = np.stack([sim_events.quat2dcm(x) for x in q])
        da, dg = sim_events.earth_rotation_imu(51.0, C, v)
        ea, eg = expected(51.0, q, v)
        np.testing.assert_allclose(da, ea, atol=1e-12)
        np.testing.assert_allclose(dg, eg, atol=1e-15)

    def test_a_climb_on_the_equator(self):
        # 1 km/s straight up on the equator, the nose up: the Coriolis force is 2 Omega v = 0.146 m/s^2, east
        nose_up = np.array([[math.cos(math.pi / 4), 0.0, math.sin(math.pi / 4), 0.0]])
        da, _ = px_events.earth_rotation_imu(0.0, nose_up, np.array([[0.0, 0.0, -1000.0]]))
        self.assertAlmostEqual(float(np.linalg.norm(da)), 2.0 * OMEGA * 1000.0, places=9)
        R = dcm_b2n(nose_up[0])
        self.assertAlmostEqual(float((R @ da[0])[1]), 0.14584, places=5)    # east, in NED

    def test_the_blob_needs_the_velocity(self):
        cols, scen = tiny_flight()                        # no vn/ve/vd columns: nothing to give the Coriolis force
        with self.assertRaises(ValueError):
            srb.build(cols, scen, t_from=-2.0, pad_loop_s=1.0, land_loop_s=0.5, earth_rate=True)
        _, s = srb.build(cols, scen, t_from=-2.0, pad_loop_s=1.0, land_loop_s=0.5)
        self.assertFalse(s["earth_rate"])

    def test_only_a_csv_that_says_it_has_none_gets_it(self):
        import tempfile
        with tempfile.TemporaryDirectory() as d:
            flat = Path(d) / "sim_x_sensors.csv.gz"
            with gzip.open(flat, "wt") as f:
                f.write("# Simulated X (sim_flight_3d.py, tinkerrocket-sim 6-DOF): one physics model, 1 kHz.\n"
                        "# Frames: NED at the pad (flat earth, g = 9.80665 m/s^2 down, no earth rate); body FRD\n"
                        "t_s,fx_mps2\n0.0,1.0\n")
            has = Path(d) / "scene_sensors.csv.gz"
            with gzip.open(has, "wt") as f:
                f.write("# scene: signalsim_sensors.py from x.json, body FRD, NED at the pad\nt_s,fx_mps2\n0.0,1.0\n")
            plain = Path(d) / "plain.csv"
            plain.write_text("t_s,fx_mps2\n0.0,1.0\n# no earth rate (after the header: not the file's word)\n")
            self.assertTrue(srb.says_flat_earth(flat))
            self.assertFalse(srb.says_flat_earth(has))
            self.assertFalse(srb.says_flat_earth(plain))


if __name__ == "__main__":
    unittest.main()
