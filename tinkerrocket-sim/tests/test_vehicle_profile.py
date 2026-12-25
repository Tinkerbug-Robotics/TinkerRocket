"""Vehicle-profile generation from the provided OpenRocket model."""
import json
from pathlib import Path

import pytest

from tinkerrocket_sim.rocket.vehicle_profile import (
    build_profile,
    load_profile,
    profile_sha256,
    seal_profile,
    to_rocket_definition,
)

REPO = Path(__file__).resolve().parents[2]
ORK = REPO / "vehicles" / "models" / "67mm Guidance Testbed.ork"


def test_profile_geometry_and_talk_coefficients():
    p = build_profile(ORK, "test", motors=["G74W", "F67W"])
    assert p["schema_version"] == 1
    assert p["id"] == "test"
    fins = p["airframe"]["fin_sets"]
    assert len(fins) == 1
    f = fins[0]
    assert f["count"] == 4
    # Freeform finpoints: trailing root point is 11.5 mm below the body
    # surface (a through-wall mounting tab); the tip leading point is 0.37 mm
    # below the trailing point.  The planform must use y=0/root intersections
    # and both tip points, not exact y matches.
    assert f["root_chord_m"] == pytest.approx(0.10585143345999719)
    assert f["tip_chord_m"] == pytest.approx(0.06480969712426163)
    assert f["semi_span_m"] == pytest.approx(0.09533188663110763)
    assert f["sweep_m"] == pytest.approx(0.04488726831427319)
    assert f["fin_area_m2"] == pytest.approx(0.008134723776597607)
    assert f["aspect_ratio"] == pytest.approx(4.468827145571517)
    assert f["role"] == "stabilizing"
    assert f["actuated"] is False
    a = p["aerodynamics"]["computed"]["fin_sets"]["tail"]
    assert a["C_Naf1_per_rad"] == pytest.approx(9.450455539307445)
    assert a["C_NaTf_per_rad"] == pytest.approx(18.90091107861489)
    assert a["C_NaRf_per_rad"] == pytest.approx(37.80182215722978)
    assert a["K_TBf"] == pytest.approx(1.2594597299423007)
    assert a["L_CPf_m"] == pytest.approx(0.7625228199181607)
    assert a["C_ARf_m"] == pytest.approx(0.07724593445225125)
    assert a["C_MRf_m"] == pytest.approx(0.0819126465493694)
    # Barrowman CP agrees with the talk's fin CP formula.
    assert a["barrowman_cp_from_nose_m"] == pytest.approx(a["L_CPf_m"])


def test_control_tab_is_a_separate_fin_tab():
    p = build_profile(
        ORK, "test", motors=["G74W"],
        control_tabs={
            "count": 4, "span_m": 0.056, "chord_m": 0.04744,
            "thickness_m": 0.01299, "root_radius_m": 0.03368,
            "source": "Fusion OGS tab body",
        },
    )
    fins = {f["id"]: f for f in p["airframe"]["fin_sets"]}
    assert set(fins) == {"tail", "tail.tab"}
    assert fins["tail"]["role"] == "stabilizing"
    assert fins["tail"]["actuated"] is False
    tab = fins["tail.tab"]
    assert tab["parent_fin_id"] == "tail"
    assert tab["role"] == "control"
    assert tab["surface_kind"] == "fin_tab"
    assert tab["count"] == 4
    assert tab["root_chord_m"] == pytest.approx(0.04744)
    assert tab["tip_chord_m"] == pytest.approx(0.04744)
    assert tab["semi_span_m"] == pytest.approx(0.056)
    assert tab["sweep_m"] == 0.0
    assert tab["actuated"] is True
    # If no hinge station is supplied, it is derived by trailing-edge alignment.
    assert tab["root_le_from_nose_m"] == pytest.approx(
        fins["tail"]["root_le_from_nose_m"] + fins["tail"]["root_chord_m"] - 0.04744)
    assert tab["placement_note"].startswith("trailing edge assumed aligned")
    # The isolated-talk tab estimate is kept only as a warning/reference, not
    # as control aero: the parent-fin interference makes it unusable.
    assert "tail.tab" in p["aerodynamics"]["computed"]["control_surface_geometry_estimate"]
    assert "tail.tab" not in p["aerodynamics"]["computed"]["fin_sets"]
    assert "tail.tab" not in p["aerodynamics"]["computed"]["linearized"]
    assert [a["surface_id"] for a in p["actuators"]] == [
        f"tail.tab.surface_{i}" for i in range(4)]
    assert any("Control surface is the trailing-edge tab" in w for w in p["warnings"])
    with pytest.raises(ValueError, match="no computed control aero"):
        to_rocket_definition(p, "G74W", use_control_aero=True)
    # No control surface => the simulator must not silently use the full fin.
    plain = build_profile(ORK, "no-tabs", motors=["G74W"])
    with pytest.raises(ValueError, match="no control surface"):
        to_rocket_definition(plain, "G74W", use_control_aero=True)


def test_mass_case_motor_resolution_and_missing_motors():
    p = build_profile(ORK, "test", motors=["G74W", "F67W", "I200W"])
    assert [c["motor"] for c in p["mass_cases"]] == ["G74W", "F67W"]
    assert p["unresolved_motors"] == ["I200W"]
    c = p["mass_cases"][0]
    # Component sum vs the stored OpenRocket simulation (which includes the
    # ~35 g fin-fillet/subcomponent mass the parser ignores).
    assert c["component_airframe_dry_mass_kg"] == pytest.approx(0.91501)
    assert c["airframe_dry_mass_kg"] == pytest.approx(0.95)
    assert c["launch"]["total_mass_kg"] == pytest.approx(1.037)
    assert c["burnout"]["total_mass_kg"] == pytest.approx(0.998)
    assert c["simulation"] == "Simulation 7"
    assert "OpenRocket stored simulation" in c["source"]
    assert c["launch"]["I_roll_kg_m2"] == pytest.approx(0.002)
    assert c["launch"]["I_transverse_kg_m2"] == pytest.approx(0.054)
    assert c["motor_data"]["thrust_curve_ref"].endswith("AeroTech_G74W.eng")
    f67 = next(x for x in p["mass_cases"] if x["motor"] == "F67W")
    assert f67["launch"]["total_mass_kg"] == pytest.approx(1.03)
    assert f67["burnout"]["total_mass_kg"] == pytest.approx(1.0)
    assert f67["launch"]["I_roll_kg_m2"] == pytest.approx(0.002)
    assert f67["launch"]["I_transverse_kg_m2"] == pytest.approx(0.054)
    assert f67["motor_data"]["burn_time_s"] == pytest.approx(0.9)
    assert f67["motor_data"]["thrust_curve_ref"].endswith("AeroTech_F67W.eng")


def test_stored_ork_simulation_reference_is_read():
    from tinkerrocket_sim.rocket.ork_simulation import read_ork_simulations

    sims = read_ork_simulations(ORK, motors=["F67W"])
    assert len(sims) == 1
    f67 = sims[0]
    assert f67["name"] == "Simulation 9"
    assert f67["status"] == "loaded"
    assert f67["flightdata"]["maxaltitude"] == pytest.approx(147.587)
    assert f67["flightdata"]["maxvelocity"] == pytest.approx(52.002)
    assert f67["launch"]["mass_kg"] == pytest.approx(1.03)
    assert f67["launch"]["longitudinal_inertia_kg_m2"] == pytest.approx(0.054)
    assert f67["launch"]["rotational_inertia_kg_m2"] == pytest.approx(0.002)
    assert f67["launch"]["cg_from_nose_m"] == pytest.approx(0.555)
    assert f67["burnout"]["mass_kg"] == pytest.approx(1.0)
    assert f67["events_s"]["burnout"] == pytest.approx(0.92)


def test_profile_self_hash_is_canonical_and_stable():
    p = build_profile(ORK, "test", motors=["G74W"])
    assert p["profile_sha256"] == profile_sha256(p)
    assert len(p["profile_sha256"]) == 64
    # A JSON round trip (the profile file) does not change it.
    assert profile_sha256(json.loads(json.dumps(p))) == p["profile_sha256"]
    # Re-sealing an already-sealed profile keeps the same hash.
    assert seal_profile(p)["profile_sha256"] == p["profile_sha256"]
    # Any flying-content change changes it.
    q = json.loads(json.dumps(p))
    q["airframe"]["fin_sets"][0]["root_chord_m"] += 0.001
    assert profile_sha256(q) != p["profile_sha256"]


def test_linearized_grouping_is_generated_and_left_for_measurement():
    p = build_profile(ORK, "test", motors=["G74W"])
    lin = p["aerodynamics"]["computed"]["linearized"]["tail"]
    a = p["aerodynamics"]["computed"]["fin_sets"]["tail"]
    launch_cg = p["mass_cases"][0]["launch"]["cg_from_nose_m"]
    # C1 and C1c differ only by K_TBf/k_TBf; the moment arm is L_CP - launch CG.
    assert lin["moment_arm_m"] == pytest.approx(a["L_CPf_m"] - launch_cg)
    assert lin["C1c_Nm_per_rad"] * a["K_TBf"] == pytest.approx(lin["C1_Nm_per_rad"])
    assert lin["C3c_N_per_rad"] * a["K_TBf"] == pytest.approx(lin["C3_N"])
    # Optional/measured groups stay empty/null.
    assert p["aerodynamics"]["overrides"] == {}
    assert p["control_defaults"] == {}
    assert p["actuators"] and all(x["dynamics"]["tau_s"] is None for x in p["actuators"])
    assert p["identification"] == {"bench": {}, "flights": []}


def test_profile_loader_maps_mass_inertia_motor():
    p = load_profile(REPO / "vehicles" / "67mm-guidance-testbed.json")
    rd = to_rocket_definition(p, "F67W")
    assert rd.body_diameter == pytest.approx(0.066802)
    assert rd.fin_count == 4
    assert rd.fin_root_chord == pytest.approx(0.10585143345999719)
    assert rd.motor.designation == "F67W"
    assert rd.dry_mass == pytest.approx(1.0)
    assert rd.total_mass_launch == pytest.approx(1.03)
    assert rd.I_roll_launch == pytest.approx(0.002)
    assert rd.I_transverse_launch == pytest.approx(0.054)
    assert rd.cg_from_nose == pytest.approx(0.548)
    # Control authority is opt-in and now comes from the 4-fin tab CFD
    # coefficients; the geometry-only estimate remains recorded for comparison.
    tab = p["airframe"]["fin_sets"][1]
    assert tab["surface_kind"] == "fin_tab"
    assert "tail.tab" in p["aerodynamics"]["computed"]["control_surface_geometry_estimate"]
    assert "tail.tab" in p["aerodynamics"]["computed"]["linearized"]
    fd = to_rocket_definition(p, "F67W", use_control_aero=True)
    assert fd.cruciform_fins.Kt_pitch > 0 and fd.cruciform_fins.Kt_roll > 0
    assert fd.cruciform_fins.Kf_pitch > 0 and fd.cruciform_fins.Kf_yaw > 0
    cfd = p["aerodynamics"]["computed"]["linearized"]["tail.tab"]
    import math
    assert fd.cruciform_fins.Kt_pitch == pytest.approx(cfd["C1c_Nm_per_rad"] * math.pi / 360.0)
    assert fd.cruciform_fins.Kf_pitch == pytest.approx(cfd["C3c_N_per_rad"] * math.pi / 360.0)
    assert fd.cruciform_fins.Kt_roll == pytest.approx(cfd["C1z_Nm_per_rad"] * math.pi / 180.0)
    assert fd.roll_damping_source == "geometry"
    assert fd.roll_damping_K_geom > 0
    # The geometry estimate is still available as an explicit comparison path.
    geo = to_rocket_definition(p, "F67W", use_control_aero=True, use_geometry_control=True)
    assert geo.cruciform_fins.Kt_pitch > fd.cruciform_fins.Kt_pitch


def test_profile_records_control_defaults_and_20261206_flight():
    p = load_profile(REPO / "vehicles" / "67mm-guidance-testbed.json")
    g = p["control_defaults"]["guidance"]
    assert g["law"] == "station_keep"
    assert g["kp_pos_per_s2"] == pytest.approx(0.8)
    assert g["kd_vel_per_s"] == pytest.approx(1.5)
    assert g["max_accel_mps2"] == pytest.approx(20.0)
    assert g["max_fin_deg"] == pytest.approx(15.0)
    assert g["min_speed_mps"] == pytest.approx(15.0)
    assert g["tilt_limit_coast_deg"] is None
    assert "27.19" in g["tilt_limit_note"]
    py = p["control_defaults"]["pitch_yaw"]
    assert py["angle_kp_pitch"] == pytest.approx(4.0)
    assert py["rate_kp_pitch"] == pytest.approx(0.04)
    assert py["use_angle_control"] is False
    assert p["control_defaults"]["roll"]["min_speed_mps"] == pytest.approx(25.0)
    flight = p["identification"]["flights"][0]
    assert flight["id"] == "20261206-180635-gtv-blue-f67"
    assert flight["guidance_law"] == "station_keep"
    assert "tilt_limit_boost_deg" in flight["guidance_settings_missing"]
    assert flight["tilt_max_steering_deg"] == pytest.approx(27.1919833910285)
