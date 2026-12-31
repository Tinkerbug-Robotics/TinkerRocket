"""#2157: the offline copy of the detector calls a launch, and holds the pitch and GNSS apogee tests, as the C++ does.

Data_Analysis/sim_kinematic_checks.py is what the replay and the flight report run. It has to agree with
tinkerrocket-idf/components/TR_KinematicChecks on two things #2157 changed:

- a launch is called on 10 m/s of speed gained over one push (the barometer has no part), with the 3 g fallback
  behind it;
- the pitch and GNSS apogee tests are held at zero until there is evidence of flight.

The numbers are read out of the C++ here, so a change there that is not carried over fails this file. The
behaviour checks are the Python twins of tests in tests_cpp/test_kinematic_checks.cpp, named beside each.
"""
import os
import re
import sys

ROOT = os.path.join(os.path.dirname(__file__), "..", "..")
DA = os.path.join(ROOT, "Data_Analysis")
KC = os.path.join(ROOT, "tinkerrocket-idf", "components", "TR_KinematicChecks")
sys.path.insert(0, DA)

import sim_kinematic_checks as sim  # noqa: E402
from sim_kinematic_checks import KinematicChecks  # noqa: E402

G = 9.80665


def cpp_constant(name):
    with open(os.path.join(KC, "TR_KinematicChecks.cpp")) as fh:
        found = re.findall(r"constexpr\s+\w+\s+" + name + r"\s*=\s*([0-9.]+)f?\s*;", fh.read())
    assert len(found) == 1, (name, found)
    return float(found[0])


def test_the_numbers_are_the_firmwares():
    for name in ("LAUNCH_ACCEL_MS2", "LAUNCH_ACCEL_HOLD_MS", "LAUNCH_SPEED_MPS", "LAUNCH_PUSH_MS2",
                 "LAUNCH_PUSH_GAP_MS", "LAUNCH_PUSH_MAX_MS", "LAUNCH_SPEED_DT_MAX_MS",
                 "LAUNCH_ACCEL_FALLBACK_MS2", "LAUNCH_ACCEL_FALLBACK_HOLD_MS",
                 "LANDING_IMPACT_HOLD_MS", "LANDING_IMPACT_MIN_PASSES",
                 "APOGEE_FLOWN_ALT_M", "APOGEE_FLOWN_BARO_MS", "G_MS2"):
        assert getattr(sim, name) == cpp_constant(name), name


def test_the_launch_paths_are_the_firmwares():
    with open(os.path.join(KC, "TR_KinematicChecks.h")) as fh:
        body = re.search(r"enum class LaunchPath[^{]*\{([^}]*)\}", fh.read()).group(1)
    paths = {k: int(v) for k, v in re.findall(r"(\w+)\s*=\s*(\d+)", body)}
    assert paths["None"] == sim.LAUNCH_PATH_NONE
    assert paths["AccelOnly"] == sim.LAUNCH_PATH_ACCEL_ONLY
    assert paths["Speed"] == sim.LAUNCH_PATH_SPEED
    assert 1 not in paths.values()          # the barometric climb is retired


class Rig:
    """Drives the copy one sample at a time, 1 ms apart unless told otherwise."""

    def __init__(self):
        self.kc = KinematicChecks()
        self.t = 0

    def step(self, acc, palt=0.0, dt_ms=1, pos_u=0.0, pitch=1.5, burnout=False,
             new_gps=False, gps_vel_u=0.0, baro_healthy=True):
        self.t += dt_ms
        self.kc.kinematic_checks(
            pressure_altitude=palt, acc_mag=acc, position=(0.0, 0.0, pos_u), velocity=(0.0, 0.0, 0.0),
            roll_rate=0.0, new_baro=True, gps_altitude=0.0, new_gps=new_gps, pitch_rad=pitch,
            burnout_detected=burnout, baro_locked_out=False, now_ms=self.t,
            gps_vel_u=gps_vel_u, baro_healthy=baro_healthy)
        return self.kc

    def rest(self, ms, **kw):
        for _ in range(ms):
            self.step(G, **kw)

    def boost(self, acc=100.0, ms=400, **kw):
        for _ in range(ms):
            if self.step(acc, **kw).launch_flag:
                return self.t
        return None


# ── Launch ──────────────────────────────────────────────────────────────────

def test_sustained_thrust_latches_on_speed_with_the_barometer_flat():
    """Launch_SustainedThrust_LatchesOnSpeed: 10 g adds 10 m/s in about 111 ms."""
    rig = Rig()
    rig.rest(200)
    start = rig.t
    latched = rig.boost(acc=100.0)
    assert latched is not None
    assert 105 <= latched - start <= 118, latched - start
    assert rig.kc.launch_path == sim.LAUNCH_PATH_SPEED
    assert rig.kc.launch_speed > sim.LAUNCH_SPEED_MPS


def test_a_tug_while_being_raised_is_not_a_launch():
    """Launch_TugWhileBeingRaised_NoLaunch: 2.5 g for 80 ms on a barometer climbing 2 m/s.

    The rule this replaced (2 g for 50 samples with the filtered climb over 1 m/s) called this a launch."""
    rig = Rig()
    for ms in range(2000):
        acc = 24.5 if 300 <= ms < 380 else G
        rig.step(acc, palt=2.0 * ms / 1000.0)
        assert not rig.kc.launch_flag, ms
    assert rig.kc.d_alt_est_ > 1.0          # the old rule's barometer condition did hold
    assert rig.kc.launch_speed == 0.0       # and the push was forgotten when it ended


def test_a_short_shock_worth_ten_metres_a_second_is_not_a_launch():
    """Launch_ShortShockWorthTenMetresASecond_NoLaunch: 60 g for 20 ms never holds 2 g for 50 samples."""
    rig = Rig()
    rig.rest(100)
    for _ in range(20):
        rig.step(60.0 * G)
    assert rig.kc.launch_speed > sim.LAUNCH_SPEED_MPS
    assert not rig.kc.launch_flag
    rig.rest(500)
    assert not rig.kc.launch_flag
    assert rig.kc.launch_speed == 0.0


def test_vibration_dips_inside_the_gap_do_not_end_the_push():
    """Launch_ThrustWithVibrationDips_StillLatchesOnSpeed, and ..._BrokenLongerThanTheGap_NeverAddsUp."""
    rig = Rig()
    rig.rest(100)
    for ms in range(400):                    # 10 g with 10 ms at 1 g in every 100
        if rig.step(G if ms % 100 >= 90 else 100.0).launch_flag:
            break
    assert rig.kc.launch_flag and rig.kc.launch_path == sim.LAUNCH_PATH_SPEED

    rig = Rig()
    rig.rest(100)
    for ms in range(3000):                   # 60 ms of 10 g (5.4 m/s), then 30 ms at 1 g: over the gap,
        rig.step(100.0 if ms % 90 < 60 else G)   # so each burst starts from nothing
        assert rig.kc.launch_speed < 6.0
    assert not rig.kc.launch_flag


def test_a_push_kept_alive_by_vibration_is_forgotten():
    """Launch_APushKeptAliveByVibration_IsForgotten: 1.3 g after a bump would reach 10 m/s at 3.1 s."""
    rig = Rig()
    rig.rest(100)
    for _ in range(60):
        rig.step(25.0)
    for _ in range(5000):
        rig.step(12.8)
        assert not rig.kc.launch_flag
    assert rig.kc.launch_speed == 0.0


def test_a_stalled_pass_is_not_credited_with_the_stall():
    """Launch_StalledPasses_AreNotCreditedWithTheStall: 2.5 g seen once every 100 ms earns 10 ms each."""
    rig = Rig()
    rig.rest(100)
    for _ in range(60):
        rig.step(24.5, dt_ms=100)
    assert not rig.kc.launch_flag
    assert rig.kc.launch_speed < sim.LAUNCH_SPEED_MPS


def test_three_g_held_latches_on_the_fallback_first():
    """Launch_AccelOnlyFallback: 3.2 g gains 10 m/s only after 460 ms; the fallback calls it at 251 samples."""
    rig = Rig()
    rig.rest(100)
    start = rig.t
    latched = rig.boost(acc=3.2 * G, ms=600)
    assert latched is not None and 250 <= latched - start <= 256, latched
    assert rig.kc.launch_path == sim.LAUNCH_PATH_ACCEL_ONLY


def test_two_and_a_half_g_for_300_ms_is_not_a_launch():
    """Launch_HealthyFlatBaro_BelowFallbackBar: under 3 g the fallback does not count, and 4.4 m/s is not 10."""
    rig = Rig()
    rig.rest(100)
    for _ in range(300):
        rig.step(2.5 * G)
        assert not rig.kc.launch_flag
    assert 4.0 < rig.kc.launch_speed < 5.0
    rig.rest(500)
    assert not rig.kc.launch_flag


def test_reset_forgets_a_push():
    rig = Rig()
    rig.rest(50)
    for _ in range(80):
        rig.step(100.0)
    assert rig.kc.launch_speed > 0.0 and not rig.kc.launch_flag
    rig.kc.reset()
    assert rig.kc.launch_speed == 0.0 and rig.kc.launch_path == sim.LAUNCH_PATH_NONE
    assert not rig.kc.launch_run_ and not rig.kc.flown_flag
    start = rig.t
    latched = rig.boost(acc=100.0)
    assert latched is not None and latched - start >= 105      # from nothing, not from the 80 ms before


# ── Evidence of flight ──────────────────────────────────────────────────────

def launched_on_the_ground():
    """A launch called with the rocket still on the ground: barometer and filter both at zero height."""
    rig = Rig()
    rig.rest(100)
    assert rig.boost(acc=100.0) is not None
    return rig


def test_nose_down_and_descending_gnss_call_nothing_without_evidence_of_flight():
    """Apogee_FalseLaunch_NoseDownAndLowered_ByFilter_NoApogee."""
    rig = launched_on_the_ground()
    for ms in range(1500):
        rig.step(G, pitch=-0.6, burnout=True, new_gps=(ms % 50 == 0), gps_vel_u=-5.0)
        assert not rig.kc.flown_flag
        assert not rig.kc.pitch_apogee_flag and rig.kc.pitch_apogee_count_ == 0
        assert not rig.kc.gps_apogee_flag and rig.kc.gps_apogee_count_ == 0
        assert not rig.kc.apogee_flag


def test_the_barometer_over_15_m_for_a_quarter_second_is_evidence():
    """FlightEvidence_BarometerNeeds15mForAQuarterSecond."""
    rig = launched_on_the_ground()
    palt = 0.0
    while palt < 30.0:                       # climb at 100 m/s: inside the barometer's spike gate
        palt += 0.1
        rig.step(G, palt=palt)
    over_since = None
    for _ in range(600):
        rig.step(G, palt=30.0)
        if over_since is None and rig.kc.alt_est > sim.APOGEE_FLOWN_ALT_M:
            over_since = rig.t
        if rig.kc.flown_flag:
            break
    assert rig.kc.flown_flag
    # Then the two tests run as before.
    for ms in range(400):
        rig.step(G, palt=30.0, pitch=-0.6, burnout=True, new_gps=(ms % 50 == 0), gps_vel_u=-5.0)
    assert rig.kc.pitch_apogee_flag and rig.kc.gps_apogee_flag


def ms_over_15_m(peak_m, times=1):
    """Up to peak_m and back at 10 m/s, `times` over; how long in all the filtered height stayed over 15 m."""
    rig = launched_on_the_ground()
    palt, over = 0.0, 0
    for step in (0.01, -0.01) * times:
        while (palt < peak_m) if step > 0 else (palt > 0.0):
            palt += step
            over += rig.step(G, palt=palt).alt_est > sim.APOGEE_FLOWN_ALT_M
    rig.rest(500)
    return over, rig.kc


def test_a_reading_over_15_m_counts_only_once_it_has_lasted_a_quarter_second():
    over, kc = ms_over_15_m(15.6)
    assert 150 < over < sim.APOGEE_FLOWN_BARO_MS, over     # it did read over 15 m, for too short a time
    assert not kc.flown_flag
    over, kc = ms_over_15_m(15.8)
    assert sim.APOGEE_FLOWN_BARO_MS <= over < 300, over
    assert kc.flown_flag


def test_two_short_readings_over_15_m_do_not_add_up():
    over, kc = ms_over_15_m(15.6, times=2)
    assert over > sim.APOGEE_FLOWN_BARO_MS, over            # a quarter second in all, in two visits
    assert not kc.flown_flag


def test_an_unhealthy_barometer_is_no_evidence():
    """FlightEvidence_AnUnhealthyBarometerIsNone."""
    rig = launched_on_the_ground()
    palt = 0.0
    while palt < 30.0:
        palt += 0.1
        rig.step(G, palt=palt, baro_healthy=False)
    for _ in range(600):
        rig.step(G, palt=30.0, baro_healthy=False)
    assert not rig.kc.flown_flag


def test_the_filters_height_over_15_m_is_evidence_at_once():
    """FlightEvidence_ByFilterInTheBoost_AndClearedByReset."""
    rig = launched_on_the_ground()
    rig.step(G, pos_u=14.9)
    assert not rig.kc.flown_flag
    rig.step(G, pos_u=15.1)
    assert rig.kc.flown_flag
    rig.kc.reset()
    assert not rig.kc.flown_flag


def test_no_evidence_is_taken_before_a_launch():
    rig = Rig()
    for _ in range(600):
        rig.step(G, palt=0.0, pos_u=40.0)
    assert not rig.kc.launch_flag and not rig.kc.flown_flag
