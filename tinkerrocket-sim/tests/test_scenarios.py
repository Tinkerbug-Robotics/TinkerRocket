"""Canonical closed-loop regression scenarios (#170).

Four end-to-end scenarios with pass/fail thresholds, running the real firmware
controllers (TR_ServoControl / TR_FlightStabilization) against the validated RollyPolly
III plant:

  (a) nominal coast flight stabilization to an overhead aim point — CPA improvement
  (b) roll-angle profile tracking, no disturbance
  (c) roll tracking under a boost-roll perturbation (2026-05-17-like regression)
  (d) sensor degradation — gyro full-scale clipping + GNSS dropout
  (e) the 2026-08-29 Rolly Polly 54 mm flight on a plant FITTED to its log
      (#549) — thresholds are the flown numbers plus the fit residual

Thresholds are grounded in observed behavior with margin; runs are seeded so
CI is deterministic.  Roll pass/fail is stated on the body roll RATE, which is
free of the body-Z azimuth artifact that inflates the angle error near apogee.
"""
import dataclasses

import numpy as np
import pytest

from tinkerrocket_sim.simulation.closed_loop_sim import run_closed_loop
from tinkerrocket_sim.simulation import scenarios as S
from tinkerrocket_sim.simulation import metrics as M


def _run_to_apogee(cfg):
    df = run_closed_loop(S.build_rollypolly_iii(), cfg).df
    apogee_idx = int(df['altitude'].idxmax())
    return df.iloc[:apogee_idx + 1].reset_index(drop=True)


def _coast(df, t0=4.0, t1=7.0):
    return df[(df['time'] > t0) & (df['time'] < t1)]


# --- (b) roll-angle tracking, no disturbance ---------------------------------

def test_scenario_b_roll_tracking_clean():
    df = _run_to_apogee(S.roll_tracking_clean_config())
    s = M.summarize_roll(df)

    assert 300.0 < df['altitude'].max() < 420.0        # sane G80T flight
    assert s['peak_roll_rate_dps'] < 60.0               # no disturbance -> modest
    assert abs(s['final_roll_rate_dps']) < 8.0          # controller nulls
    assert _coast(df)['roll_rate_dps'].abs().median() < 6.0
    assert s['fin_saturation_pct'] == 0.0               # never pinned
    assert s['peak_fin_deg'] < 10.0


# --- (c) roll tracking under a boost-roll perturbation (05-17-like) -----------

def test_scenario_c_boost_roll_disturbance():
    cfg = S.roll_boost_disturbance_config()
    df = _run_to_apogee(cfg)
    s = M.summarize_roll(df)

    # The 120 dps kick shows up in the true rate, and is NOT amplified.
    assert 115.0 < s['peak_roll_rate_dps'] < 150.0
    # Controller nulls the kick back down and holds through coast.
    assert abs(s['final_roll_rate_dps']) < 8.0
    # #1281/#1282: the two GNSS heading aids ship OFF, and this is what that
    # costs here. Measured on this scenario, rigid linkage:
    #     aids fused   coast median 1.34 dps, settle 4.54 s, final 1.46 dps
    #     aids off     coast median 6.41 dps, settle 5.69 s, final 0.35 dps
    # The loop still nulls the kick — it ends TIGHTER than before — but it
    # converges more slowly and holds a looser median through coast, because in
    # the sim the course aid is genuinely informative about roll near vertical.
    # On the four 2026-08-29 flights the same measurement is not: Rolly Polly V
    # was fusing a frozen 3.4 m/s velocity solution through a 6 g boost. The
    # sim's GNSS velocity has no noise model, which is exactly what #1281 exists
    # to fix; until it does, the vehicle's configuration wins here.
    assert _coast(df)['roll_rate_dps'].abs().median() < 7.5
    # Settles to within 5 dps within a few seconds of the kick.
    settle = M.settling_time(df['time'].to_numpy(), df['roll_rate_dps'].to_numpy(),
                             target=0.0, tol=5.0,
                             start_time=cfg.roll_kick_time_s + 0.05)
    assert settle is not None and settle < 6.5
    assert s['fin_saturation_pct'] == 0.0


# --- (d) sensor degradation: gyro saturation + GNSS dropout ------------------

def test_scenario_d_sensor_degradation():
    cfg = S.sensor_degradation_config()
    df = _run_to_apogee(cfg)

    # The gyro actually clipped: logged rate pinned at the range while the true
    # body rate exceeded it.
    logged_gyro_peak = df['imu_gyro_x'].abs().max()
    true_rate_peak = df['roll_rate_dps'].abs().max()
    assert logged_gyro_peak <= cfg.gyro_full_scale_dps + 1.0
    assert true_rate_peak > cfg.gyro_full_scale_dps + 5.0   # clip genuinely bit

    # GNSS dropped out under the high-g / high-spin boost.
    assert (df['gnss_valid'] == False).any()

    # Despite the degraded gyro, the controller still nulls and stays bounded.
    s = M.summarize_roll(df)
    assert abs(s['final_roll_rate_dps']) < 10.0
    assert s['peak_roll_rate_dps'] < 150.0
    assert np.isfinite(df['altitude'].max()) and 300.0 < df['altitude'].max() < 420.0


# --- (a) nominal coast flight stabilization to an overhead aim point ----------------------

def test_scenario_a_flight_stabilization_cpa_improvement():
    pytest.importorskip(
        "tinkerrocket_sim._flight_stabilization",
        reason="TR_FlightStabilization submodule not initialized — _flight_stabilization extension "
               "not built. Enable: git submodule update --init "
               "tinkerrocket-idf/components/TR_FlightStabilization",
    )
    cfg = S.flight_stabilization_coast_config()
    df_g = _run_to_apogee(cfg)
    df_u = _run_to_apogee(dataclasses.replace(cfg, flight_stabilization_enabled=False))

    assert 300.0 < df_g['altitude'].max() < 420.0

    # Flight stabilization engaged for the bulk of coast and stayed well within its tilt cap.
    assert (df_g['flight_stabilization_active'] == True).mean() > 0.5
    guided = df_g[df_g['flight_stabilization_active'] == True]
    assert guided['pn_los_angle'].abs().max() < 20.0

    # CPA: flight stabilization must materially reduce horizontal drift off the pad axis
    # vs. the otherwise-identical ballistic (unguided) coast.
    final_g = float(np.hypot(df_g['x'].iloc[-1], df_g['y'].iloc[-1]))
    final_u = float(np.hypot(df_u['x'].iloc[-1], df_u['y'].iloc[-1]))
    assert final_g < 0.6 * final_u


# --- (a2) station-keep A/B: #534 acceptance pin -------------------------------

def test_scenario_a2_station_keep_beats_pn_no_cpa():
    """#534 acceptance: station-keep <= PN drift on the canonical guided
    scenario, with no CPA (singularity-path) quit.  Invariants, not constants:
    the full 144-run study lives in docs/plans/534-station-keep-sim-ab.md and
    scripts/ab534_pn_vs_station_keep.py regenerates it."""
    pytest.importorskip(
        "tinkerrocket_sim._flight_stabilization",
        reason="TR_FlightStabilization submodule not initialized — _flight_stabilization extension "
               "not built. Enable: git submodule update --init "
               "tinkerrocket-idf/components/TR_FlightStabilization",
    )
    cfg = S.flight_stabilization_coast_config()
    df_pn = _run_to_apogee(cfg)
    df_sk = _run_to_apogee(dataclasses.replace(cfg, flight_stabilization_mode='station_keep'))

    assert 300.0 < df_sk['altitude'].max() < 420.0

    # Both laws guided for the bulk of coast (neither latched out).
    assert (df_sk['flight_stabilization_active'] == True).mean() > 0.5
    assert (df_pn['flight_stabilization_active'] == True).mean() > 0.5

    # Station-keep must not do worse than PN on apogee drift (the #534
    # criterion), and must in fact materially beat it on this scenario
    # (study: 3.0 m median vs 13.8 m over 5 seeds; margin below is generous).
    final_sk = float(np.hypot(df_sk['x'].iloc[-1], df_sk['y'].iloc[-1]))
    final_pn = float(np.hypot(df_pn['x'].iloc[-1], df_pn['y'].iloc[-1]))
    assert final_sk <= final_pn
    assert final_sk < 0.6 * final_pn

    # No singularity behavior: station-keep never rides the closing-velocity
    # CPA path (the library hard-codes cpa_reached_ False in this law), so its
    # guided window must run to the low-speed gate near apogee, and its late
    # accel commands stay far from the 20 m/s^2 clamp that a 1/range blow-up
    # pins (study: PN with a reachable target pins 20.0; SK shows ~2.7).
    guided_sk = df_sk[df_sk['flight_stabilization_active'] == True]
    late = guided_sk[guided_sk['time'] > guided_sk['time'].iloc[-1] - 1.5]
    late_a = np.hypot(late['pn_a_e'], late['pn_a_n']).max()
    assert late_a < 10.0
    assert float(guided_sk['speed'].iloc[-1]) < 12.0  # exited via the speed gate


# --- (a3) station-keep with an OFFSET aim point: #435 SIL pin ------------------

def test_scenario_a3_station_keep_offset_target():
    """#435 SIL: station-keep converges toward a commanded off-pad aim point
    (the sim-side twin of BLE cmd 28 -> LLA->ENU -> setHorizontalTarget).
    This is the mutation of a2's fixed-(0,0)-target assumption: a regression
    that ignores the target and converges on the pad fails the toward-target
    invariants below.  Invariants, not constants."""
    pytest.importorskip(
        "tinkerrocket_sim._flight_stabilization",
        reason="TR_FlightStabilization submodule not initialized — _flight_stabilization extension "
               "not built. Enable: git submodule update --init "
               "tinkerrocket-idf/components/TR_FlightStabilization",
    )
    # r = 15 m: inside the FC's 100 m aim-radius gate, large vs a2's ~3 m
    # overhead residual, well inside the vehicle's coast authority.
    target_e, target_n = 12.0, -9.0
    cfg = S.flight_stabilization_coast_config()
    df = _run_to_apogee(dataclasses.replace(
        cfg, flight_stabilization_mode='station_keep',
        pn_target_e_m=target_e, pn_target_n_m=target_n))

    # Same flight sanity as a2.
    assert 300.0 < df['altitude'].max() < 420.0
    assert (df['flight_stabilization_active'] == True).mean() > 0.5

    # Load-bearing pair: it converged toward the POINT, not the pad.
    dist_to_target = float(np.hypot(df['x'].iloc[-1] - target_e,
                                    df['y'].iloc[-1] - target_n))
    dist_to_pad = float(np.hypot(df['x'].iloc[-1], df['y'].iloc[-1]))
    assert dist_to_target < 7.5           # 0.5*r (a2 overhead residual ~3 m)
    assert dist_to_target < dist_to_pad   # demonstrably steered off-vertical

    # Redundant magnitude bracket on the pad-relative offset (~= r = 15 m).
    assert 7.5 < dist_to_pad < 22.5

    # No CPA/singularity path (a2 pattern): late guided accel stays far from
    # the clamp and the guided window runs to low speed near apogee (observed:
    # coast tilt latch at 20 deg fires at ~10 m/s — an offset target demands
    # more tilt as speed drops; that is a low-speed exit, NOT an early
    # CPA/singularity quit, which the speed bound below would catch).
    guided = df[df['flight_stabilization_active'] == True]
    late = guided[guided['time'] > guided['time'].iloc[-1] - 1.5]
    assert np.hypot(late['pn_a_e'], late['pn_a_n']).max() < 10.0
    assert float(guided['speed'].iloc[-1]) < 12.0


# --- (e) the 2026-08-29 RP-54 flight on the fitted plant (#549) --------------

def test_scenario_e_rp54_flight_20260829():
    """The regression #549 asked for: a plant fitted to a logged flight of the
    current vehicle, pass/fail from what was observed rather than picked.

    Every bracket is [flown value − fit residual, flown value + fit residual]
    with the residual from scripts/fit_roll_flight.py's closed-loop fit
    (recorded next to RP54_FLIGHT_20260829), widened to a round number, and
    with a LOWER edge as well as an upper one: a scenario that stopped
    exercising the loop — a kick that no longer arrives, a controller that no
    longer sees the rate — must fail too, not pass by being quiet.  Sensor
    seeds move these numbers by well under 1 dps (the dynamics are
    deterministic), so the residual, not the seed, is the tolerance.
    """
    cfg = S.roll_flight_20260829_config()
    df = run_closed_loop(S.build_rollypolly_54(), cfg).df
    t = df['time'].to_numpy()
    p = df['roll_rate_dps'].to_numpy()
    cmd = df['fin_tab_cmd'].to_numpy()

    def window(lo, hi):
        w = (t >= lo) & (t < hi)
        return p[w], cmd[w]

    # Sane F52C flight at the 66 deg trajectory proxy (flown 71 m/s; altitude
    # is not matched by design — the angle buys the coast airspeed, not the apogee).
    assert 60.0 < df['speed'].max() < 85.0
    assert 150.0 < df['altitude'].max() < 230.0

    # The burn-phase kick is felt at full size and the tab pins against it, as
    # flown (+892 dps peak at T+0.50 s, tab at +20 deg from 0.36 s).
    pk, ck = window(0.15, 0.62)
    assert 700.0 < np.abs(pk).max() < 1100.0
    assert M.saturation_pct(ck, -20.0, 20.0) > 10.0

    # The first counter-swing.  Flown RMS 104 dps; the fit under-swings by
    # 69 dps, so the bracket admits both, and refuses a loop that no longer
    # swings back at all.
    ps, _ = window(0.62, 1.2)
    assert 40.0 < M.rms(ps) < 130.0

    # Ring-down: flown 20.1 dps RMS, residual 7.5.
    pr, _ = window(1.2, 2.5)
    assert 10.0 < M.rms(pr) < 30.0

    # Coast: flown 8.7 dps RMS, residual 3.5; late coast flown 2.8, residual 1.1.
    pc, _ = window(2.5, 4.5)
    assert 4.0 < M.rms(pc) < 13.0
    pl, cl = window(4.5, 7.7)
    assert M.rms(pl) < 5.0

    # The standing trim that cancels the built-in roll misalignment: the
    # flight held +1.3..+2.3 deg of tab through the coast.
    assert 1.0 < cl.mean() < 3.0

    # Once the kick is over the loop never pins again — flown: saturated only
    # between T+0.03 and T+0.65 s.
    _, c_after = window(1.0, 7.7)
    assert M.saturation_pct(c_after, -20.0, 20.0) == 0.0

