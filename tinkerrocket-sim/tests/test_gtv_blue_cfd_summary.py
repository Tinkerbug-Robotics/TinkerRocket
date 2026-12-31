"""The CFD-to-sim arithmetic in scripts/build_gtv_blue_cfd_summary.py."""
import importlib.util
import json
from pathlib import Path

import numpy as np
import pytest

SIM = Path(__file__).resolve().parents[1]
_spec = importlib.util.spec_from_file_location(
    "build_gtv_blue_cfd_summary", SIM / "scripts" / "build_gtv_blue_cfd_summary.py")
cfd = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(cfd)


def _write_case(root: Path, name: str, func: str, start: str, rows):
    """rows: (iteration, F xyz, M xyz); pressure carries 3/4 of F, viscous 1/4."""
    out = root / name / "postProcessing" / func / start
    out.mkdir(parents=True)
    force = ["# Time total_x total_y total_z pressure_x ... viscous_z"]
    moment = ["# Time total_x total_y total_z pressure_x ... viscous_z"]
    for it, f, m in rows:
        f, m = np.asarray(f, float), np.asarray(m, float)
        force.append(" ".join(f"{v:.8e}" for v in [it, *f, *(0.75 * f), *(0.25 * f)]))
        moment.append(" ".join(f"{v:.8e}" for v in [it, *m, *(0.75 * m), *(0.25 * m)]))
    (out / "force.dat").write_text("\n".join(force) + "\n")
    (out / "moment.dat").write_text("\n".join(moment) + "\n")


def test_history_merges_a_restart_and_keeps_the_later_rows(tmp_path):
    _write_case(tmp_path, "c", "forces_all", "0", [(i, (0, 1, 2), (0, 0, 0)) for i in range(1, 121)])
    _write_case(tmp_path, "c", "forces_all", "100", [(i, (0, 5, 6), (0, 0, 0)) for i in range(101, 201)])
    h = cfd.history(tmp_path / "c", "forces_all")
    assert h["it"][0] == 1 and h["it"][-1] == 200 and len(h["it"]) == 200
    assert h["F"][99] == pytest.approx([0, 1, 2])       # iteration 100: first run
    assert h["F"][100] == pytest.approx([0, 5, 6])      # iteration 101: the restart wins
    avg = cfd.window_mean(h, 50)
    assert avg["iterations"] == [151, 200] and avg["samples"] == 50
    assert avg["F_N"] == pytest.approx([0, 5, 6])
    assert avg["F_pressure_N"] == pytest.approx([0, 3.75, 4.5])
    assert avg["F_drift_N"] == pytest.approx([0, 0, 0], abs=1e-12)


def test_derive_recovers_a_known_tab_force_and_where_it_acts():
    """One force of known size at a known place comes back as force, arm and moment."""
    profile = json.loads(cfd.sc.PROFILE_PATH.read_text())
    tab = next(f for f in profile["airframe"]["fin_sets"] if f["id"] == "tail.tab")
    mass = next(m for m in profile["mass_cases"] if m["motor"] == "F67W")
    cg = 0.5 * (mass["launch"]["cg_from_nose_m"] + mass["burnout"]["cg_from_nose_m"])
    area = profile["aerodynamics"]["reference"]["area_m2"]
    q_s = 0.5 * cfd.RHO * cfd.U_MPS ** 2 * area

    # The +X tab pushes 8 N toward -y from a point 20 mm ahead of its leading
    # edge and 70 mm off the axis, and adds 0.5 N of axial force.
    z_cp, x_cp = cfd.GEOMETRY["tab_z_m"][0] - 0.020, 0.070
    force = np.array([0.0, -8.0, 0.5])
    moment = np.cross([x_cp, 0.0, z_cp], force)
    base_f, base_m = np.array([0.1, 0.3, 6.0]), np.array([0.2, -0.1, 0.05])

    def case(f, m):
        return {"F_N": f, "M_Nm": m, "F_pressure_N": 0.75 * f, "F_viscous_N": 0.25 * f,
                "iterations": [1, 2]}

    avg = {"0deg": {"all": case(base_f, base_m), "tab": case(0 * base_f, 0 * base_m)},
           "10deg": {"all": case(base_f + force, base_m + moment),
                     "tab": case(0.4 * force, 0.4 * moment)}}
    out = cfd.derive(avg, profile)
    whole = out["whole_vehicle_per_tab"]
    assert whole["force_N_per_deg"] == pytest.approx(0.8)
    assert whole["cp_z_cfd_m"] == pytest.approx(z_cp)
    assert whole["cp_radius_m"] == pytest.approx(x_cp)
    arm = tab["root_le_from_nose_m"] - 0.020 - cg
    assert whole["cp_from_nose_m"] == pytest.approx(z_cp - cfd.GEOMETRY["nose_tip_z_m"])
    assert whole["profile_arm_m"] == pytest.approx(arm)
    assert whole["profile_moment_Nm_per_deg"] == pytest.approx(0.8 * arm)
    assert whole["roll_moment_Nm_per_deg"] == pytest.approx(0.8 * x_cp)
    assert out["whole_over_tab_only_force"] == pytest.approx(2.5)
    assert out["axial"]["CA_zero_deflection"] == pytest.approx(6.0 / q_s)
    assert out["axial"]["tab_drag_per_deg2"] == pytest.approx(0.5 / q_s / 100.0)
    # What the 6-DOF takes: per degree of one tab; the profile's pair/four-tab coefficients.
    assert out["sim"]["Kf_N_per_deg"] == pytest.approx(0.8)
    assert out["sim"]["control_cp_from_nose_m"] == pytest.approx(whole["cp_from_nose_m"])
    assert out["sim"]["profile_Kt_Nm_per_deg"] == pytest.approx(0.8 * arm)
    assert out["sim"]["Kt_roll_Nm_per_deg"] == pytest.approx(4 * 0.8 * x_cp)
    lin = out["profile_linearized"]
    assert lin["C3c_N_per_rad"] * np.pi / 360.0 == pytest.approx(0.8)
    assert lin["C1c_Nm_per_rad"] * np.pi / 360.0 == pytest.approx(0.8 * arm)
    assert lin["C1z_Nm_per_rad"] * np.pi / 180.0 == pytest.approx(4 * 0.8 * x_cp)
