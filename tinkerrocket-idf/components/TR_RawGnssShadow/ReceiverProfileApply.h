// ReceiverProfileApply.h — a receiver's profile (TR_GNSSRaw/ReceiverProfile.h)
// into the raw-GNSS filter's configs (#1600): the measurement builder's
// (RawMeasBuilder::Config), the EKF's (RawGnssEKFParams) and the shadow's,
// which holds both (RawGnssShadow::Config, and through it the GNSS task's
// stage: RawGnssShadow::stageConfig). The flight computer picks the board's
// receiver's profile and applies it before any bench override (main.cpp's
// startRawShadow); the sim's bindings apply one to a builder or a filter.
//
// Header-only: built where it is asked for (on the flight computer once, at
// start, in flash).
#ifndef RAW_GNSS_RECEIVER_PROFILE_APPLY_H
#define RAW_GNSS_RECEIVER_PROFILE_APPLY_H

#include <cmath>

#include "RawGnssShadow.h"
#include "RawMeasBuilder.h"
#include "ReceiverProfile.h"
#include "TR_RawGnssEKF.h"

namespace gnss_raw
{

// The period the filter's epochs come at: the fused grid's where the profile
// has one, else the receiver's own.
inline double fusedEpochPeriod(const GnssReceiverProfile& p)
{
    return p.fuse_epoch_period_s > 0.0 ? p.fuse_epoch_period_s : p.raw_epoch_period_s;
}

// reject_persist_s in epochs of period_s, at least 1 and at most what the
// EKF's per-satellite count (a uint8_t) reaches
inline int persistEpochs(double persist_s, double period_s)
{
    const long n = std::lround(persist_s / period_s);
    return n < 1 ? 1 : (n > 255 ? 255 : static_cast<int>(n));
}

inline void applyReceiverProfile(const GnssReceiverProfile& p, RawMeasBuilder::Config& c)
{
    for (int k = 0; k < kProfileSys; ++k)
    {
        c.sig[k] = p.sig[k];
        c.sig_l5[k] = p.sig_l5[k];
    }
    c.pr_white_a = p.pr_white_a;
    c.pr_white_b = p.pr_white_b;
    c.pr_corr_a = p.pr_corr_a;
    c.pr_corr_b = p.pr_corr_b;
    c.pr_tau_s = p.pr_tau_s;
    c.rr_white_a = p.rr_white_a;
    c.rr_white_b = p.rr_white_b;
    c.rr_tau_s = p.rr_tau_s;
    c.doppler_step_hz = p.doppler_step_hz;
    c.pr_corr_scale = p.pr_corr_scale;
    c.rr_scale = p.rr_scale;
    c.relock_sigma_m = p.relock_sigma_m;
    c.relock_tau_s = p.relock_tau_s;
    c.relock_gap_s = p.relock_gap_s;
    c.rr_dyn_sigma = p.rr_dyn_sigma;
    c.rr_relock_sigma = p.rr_relock_sigma;
    c.rr_l5_hold_ms = p.rr_l5_hold_ms;
    c.carrier = p.cr_mode != kCarrierOff;
    c.cr_min_lock_ms = p.cr_min_lock_ms;
    // the epochs it builds: consecutive ones are the fused grid's apart
    c.epoch_period_s = fusedEpochPeriod(p);
    c.cr_max_interval_s = p.cr_max_interval_s;
    c.cr_sigma_floor_mps = p.cr_sigma_floor_mps;
    // the cheaper build: the atmosphere once in each period the code is fused in
    c.lite = p.build_lite;
    c.atmo_period_s = p.build_lite ? p.pr_period_s : 0.0;
    // the troposphere's rate off each Doppler
    c.tropo_rate = p.rr_tropo_rate;
}

inline void applyReceiverProfile(const GnssReceiverProfile& p, RawGnssEKFParams& e)
{
    e.clk_bias_psd = p.clk_bias_psd;
    e.clk_drift_psd = p.clk_drift_psd;
    e.isb_psd = p.isb_psd;
    e.clock_step_m = p.clock_step_m;
    e.clock_step_spread_m = p.clock_step_spread_m;
    e.drift_step_mps = p.drift_step_mps;
    e.drift_step_spread_mps = p.drift_step_spread_mps;
    e.p0_clk_bias = p.p0_clk_bias;
    e.p0_clk_drift = p.p0_clk_drift;
    e.p0_isb = p.p0_isb;
    e.rr_lag_s = p.rr_lag_s;
    e.rr_lag_l5_s = p.rr_lag_l5_s;
    e.share_los = p.share_los;
    e.rr_float = p.rr_float;
    // the Dopplers in pairs: the mean of two raw_epoch_period_s apart is the
    // range rate halfway between them, before the fused epoch's tag -- on the
    // epochs handed over in pairs (TimedRawEpoch::rr_paired); the rest keep
    // rr_lag_s
    e.rr_pair_lag_s = p.rr_pair_avg && dopplerPairsFit(p) ? 0.5 * p.raw_epoch_period_s : 0.0;
    e.cr_mode = p.cr_mode;
    e.cr_sigma_per_rev_s = p.cr_sigma_per_rev_s;
    e.cr_common_sigma_mps = p.cr_common_sigma_mps;
    e.cr_screen_k = p.cr_screen_k;
    e.cr_screen_floor_mps = p.cr_screen_floor_mps;
    e.cr_half_cycle = p.cr_half_cycle;
    for (int k = 0; k < kProfileSys; ++k)
    {
        e.cr_carrier_hz[k] = p.sig[k].carrier_hz;
        e.cr_half_cycle_unflagged[k] = p.sig[k].half_cycle_unflagged;
        e.l5_carrier_hz[k] = p.sig_l5[k].carrier_hz;
    }
    // A refusal's let-in in time, not epochs: the Doppler counts every fused
    // epoch, the pseudorange only those it is fused on (pr_period_s)
    const double fused = fusedEpochPeriod(p);
    if (p.reject_persist_s > 0.0 && fused > 0.0)
    {
        e.reject_persist = persistEpochs(p.reject_persist_s, p.pr_period_s > fused ? p.pr_period_s : fused);
        e.reject_persist_rr = persistEpochs(p.reject_persist_s, fused);
    }
}

// The one call: the shadow's own settings, its builder's (the GNSS task's
// stage takes them through stageConfig) and its EKF's. Not the slice
// (epoch_slice_us): the navigation filter's start takes it (main.cpp), a
// shadow works an epoch at once.
inline void applyReceiverProfile(const GnssReceiverProfile& p, RawGnssShadow::Config& c)
{
    c.epoch_latency_s = p.epoch_latency_s;
    c.max_epoch_age_s = p.max_epoch_age_s;
    c.epoch_job_max_s = p.epoch_job_max_s;
    c.pr_period_s = p.pr_period_s;
    c.rr_dyn_window_s = p.rr_dyn_window_s;
    c.heading_fit_period_s = p.heading_fit_period_s;
    c.sat_cap = p.sat_cap;
    c.sat_cap_max = static_cast<int16_t>(p.sat_cap_max);
    c.row_cap = p.row_cap;
    c.level.min_dt_s = p.level_min_dt_s;
    c.windup_k = p.windup_k;
    c.windup_monitor = p.windup_monitor;
    applyReceiverProfile(p, c.meas);
    applyReceiverProfile(p, c.ekf);
}

// The mosaic-only image's flight profile (the owner's 10/24 set, 2026-10-19),
// beside its safeguards below: what of the receiver's profile the image flies
// other than mosaicG5Profile(), which the profile's other users keep (the
// replay built without the image's safeguards, the simulator's bindings).
// main.cpp's startRawShadow calls it under TR_RAW_NAV_MOSAIC right after it
// picks the profile and before any bench override, so each override still
// turns its own off (TR_BENCH_RAW_BUILD_LITE=0, TR_BENCH_RAW_SHARE_LOS=0,
// TR_BENCH_RAW_DOP_AVG=0: the high-roll-only twin), and tools/raw_replay's
// --receiver mosaic calls it in the same place (--build-lite 0,
// --share-los 0, --rr-pair-avg 0). On the profile, not with the safeguards in
// the shadow's config: the driver's Doppler pairs are set from the same
// profile (main.cpp rawPairsStart) before applyReceiverProfile takes the
// filter's pair lag from it, and a driver that cannot pair turns the
// profile's off first, so the two never disagree; the bench overrides act on
// the profile too, before the safeguards.
//   - The cheaper epoch build (RawMeasBuilder.h, lite): each satellite's
//     elevation and atmosphere once in each pr_period_s, its orbit solves
//     spread over their 5 s, the noise on one exp.
//   - The epoch's geometry taken once and shared by its units, with the
//     Doppler's prediction in float (TR_RawGnssEKF.h share_los, rr_float: the
//     bench's TR_BENCH_RAW_SHARE_LOS level 2, which the open-sky bench and the
//     composition runs flew). With the pairs on, the float prediction acts
//     only on the epochs handed over as they came: an epoch in pairs has a
//     lag and takes the double one (RawGnssEKFUpdate.h).
//   - The Dopplers in pairs (rr_pair_avg): the driver averages each 10 Hz
//     grid epoch's Doppler with the receiver's epoch 50 ms before it
//     (MosaicRawEpoch.h), and the filter takes those means 25 ms further back
//     (rr_pair_lag_s, from dopplerPairsFit's grid).
//   - At most 16 satellites an epoch, the cap fixed (sat_cap_max 0: the
//     governor off).
// The open-sky bench (2026-10-19, all three on at 16 satellites): the epoch's
// age at close 83 ms median and 101 at most against the high-roll image's 110
// and 145, the build 5.2 ms, core 0 44 % idle, 99.9 % of the Dopplers
// averaged (gnss-attitude-study/v9-mosaic-filter-plan/evidence/sat-rate/
// bench/results_20261019.md). This set against the high-roll-only twin
// offline (evidence/candidate-1024/report.md, every change from the pairs):
// the real V9 logs' static velocity noise 25.8-28.8 % lower in the
// GNSS-only arm and 28.3-29.2 % in the pad arm; Grid B with the magnetometer
// exact, the boost p90's median 0.43 -> 0.31 deg and the coast's 0.29 ->
// 0.27; every adopted bar met in every arm and roll rate. Its costs, inside
// the bars: a fault starting between a pair's halves (the worst boost over
// unaided +1.76 -> +2.04 deg, 5 -> 9 of 512 runs over 1 deg), a roll of
// 1.5-5 rev/s with the antenna offset not given, and 10 rev/s or more with
// it given. On the RF rig (evidence/candidate-1024/rig.md) every clean run
// met the bars, and the same logs through both filters came out equal on
// three of four, this set better on the fourth.
inline void applyMosaicFlightProfile(GnssReceiverProfile& p)
{
    p.build_lite = true;
    p.share_los = true;
    p.rr_float = true;
    p.rr_pair_avg = true;
    p.sat_cap = 16;
    p.sat_cap_max = 0;
}

// The V10's gnss-sdr-dev image's flight profile (main.cpp startRawShadow
// under TR_RAW_NAV_SDR, before any bench override, and tools/raw_replay's
// --receiver sdr in the same place): the mosaic image's 10/24 set -- the
// cheaper epoch build, the epoch's geometry shared with the Doppler's
// prediction in float, at most 16 satellites with the cap fixed -- and the
// epochs between the fused ones averaged in (rr_pair_avg): on the board each
// fused epoch's Doppler is the mean of its satellite's Dopplers over the
// board's epochs since the last fused one (SdrRawEpoch.h, ten at 10 Hz), the
// mosaic's pairs widened to the fused period. The 16 satellites at 10 Hz are
// what the RF rig's runs were scored on offline (2026-11-09). And the
// troposphere's rate off each Doppler (rr_tropo_rate, RawMeasBuilder.h): on
// the RF rig's hotshot the board's Dopplers alone read the climb 0.5-1.5 m/s
// slow from late boost until the scene's troposphere ended at 10 km, which
// the filter followed as +0.7-0.8 m/s of vertical velocity to T+12; offline
// (2026-11-12, bench-backups v10-sdr-logs/rate-study) taking it off cut that
// to 0.25 m/s (p90). The mosaic's image has not flown it: the Goblin's climb
// is a fifth as fast, and its image is verified as it is.
//
// And the board's output delay (epoch_latency_s). The V10 places each epoch
// on its clock by the line its 4001 records' arrivals give (SdrRawFeed.h), so
// each sits late by the transport -- the board's latch to that record's last
// byte -- and by the lag of the board's own Dopplers. Calibrated on the RF rig
// (2026-11-13, bench-backups v10-sdr-logs rfrig-20261110/p2/hil RESULTS_hil.md):
//   - the transport about 2.5 ms: the V10's frames, stamped off that line,
//     reach the board 2.6-3.2 ms late at the least, the trip back included,
//     and an epoch's ~500 bytes take 2.2-2.7 ms at 2 Mbaud;
//   - the whole about 5 ms: offline on ten of the rig's flights with that
//     transport, the early coast's vertical velocity was best there (p90
//     0.150 to 0.061 m/s; the boost's 0.039 to 0.018).
// A rig replay's clock carries the transport too (main.cpp takes it off
// there: kSdrTransportS).
constexpr double kSdrEpochLatencyS = 0.005;
constexpr double kSdrTransportS = 0.0025;
inline void applySdrFlightProfile(GnssReceiverProfile& p)
{
    p.build_lite = true;
    p.share_los = true;
    p.rr_float = true;
    p.rr_pair_avg = true;
    p.sat_cap = 16;
    p.sat_cap_max = 0;
    p.rr_tropo_rate = true;
    p.epoch_latency_s = kSdrEpochLatencyS;
}

// The gnss-sdr-dev board's Doppler means (SdrRawEpoch.h, the profile's
// rr_pair_avg): how many of the board's epochs each fused epoch's mean takes
// (the fused period over the board's, 0 with them off or a period that is not
// at least two of the board's), and where their mean falls: the window's
// middle, (n - 1) / 2 of the board's periods before the fused epoch's tag
// (45 ms at ten 10 ms epochs) -- the filter's rr_pair_lag_s on an epoch
// handed over with them (TimedRawEpoch::rr_paired); one handed over as it came
// keeps rr_lag_s. applyReceiverProfile's pair lag is the mosaic's (two
// epochs); this one replaces it on the gnss-sdr-dev image, after it.
inline int sdrDopplerMeanEpochs(const GnssReceiverProfile& p)
{
    if (!p.rr_pair_avg || !(p.raw_epoch_period_s > 0.0))
        return 0;
    const long n = std::lround(fusedEpochPeriod(p) / p.raw_epoch_period_s);
    return n >= 2 ? static_cast<int>(n) : 0;
}
inline double sdrDopplerMeanLag(const GnssReceiverProfile& p)
{
    const int n = sdrDopplerMeanEpochs(p);
    return n >= 2 ? 0.5 * static_cast<double>(n - 1) * p.raw_epoch_period_s : 0.0;
}
inline void applySdrDopplerMeans(const GnssReceiverProfile& p, RawGnssShadow::Config& c)
{
    c.ekf.rr_pair_lag_s = sdrDopplerMeanLag(p);
}

// The mosaic-only image's flight safeguards (wave 3, 2026-10-18), in one place:
// main.cpp's startRawShadow calls it under TR_RAW_NAV_MOSAIC after the profile
// and before any bench override, and tools/raw_replay's --receiver mosaic calls
// it too, so a replay flies the image's settings by construction. The LC86G
// and generic paths never call it: every field below defaults off, the
// Beetle's filter. Each of the first three fails toward unaided -- the check
// holds Dopplers out, the share lowers GNSS's heading gain, the allowance
// widens the Dopplers' sigma -- and none needs the antenna's offset, which is
// never measured before a flight (a bound only).
//   - The Doppler change check (RawGnssShadow.h), acting in flight only: each
//     Doppler's change between epochs against the IMU's velocity change along
//     its line of sight, summed over a leaky 1 s window, the epoch's change
//     at 4 sigmas with a 10 deg attitude allowance, and a failed epoch's
//     latch let go at 5. Grid B: a loop settling after the thrust, a stale
//     receiver and the slow ramps no longer turn the coast's heading (worst
//     pre-apogee excess over the unaided twin 62 -> 1.3 deg on the settling
//     pattern), with no-fault runs unchanged run for run. A launch with no
//     magnetometer heading (the V9's until its magnetometer is calibrated in
//     flight configuration) takes any heading about the vertical as well
//     (dv_hdg_unset_deg 180): with a pad heading 120-180 deg off, the 10 deg
//     allowance alone held the Dopplers out of no-fault flights. A latch an
//     epoch's own test began (a step) lets go on that test and the level
//     alone, and the window starts over then (dv_window_restart,
//     2026-11-22): the window had carried the step for its whole memory and
//     held the V10's 11-21 boost Dopplers 1.3 s past the board's 0.3 s jump
//     (RawGnssShadow.h). A latch the window began (a slow ramp) is as before.
//   - GNSS's heading gain by how well the moment observes it (TR_RawGnssEKF.h
//     hdg_obs_mode): the rows' gain on the attitude about the vertical and the
//     gyro bias along it scaled by the 1 s mean horizontal specific force over
//     5 m/s^2, open whenever the IMU read past 2 g within 0.2 s, everywhere
//     (the pad too). It ends the real logs' heading walk on a slowly turning
//     pad and halves the consistent ramps the check cannot see.
//   - The turning body's Doppler allowance: each Doppler's sigma takes what
//     an antenna up to 0.3 m along the nose and 0.03 m across it could move
//     while the body turns, on an epoch whose rate across the nose reached
//     2 rad/s (the drogue's snatch, not a boost's weathercocking), at any time
//     (motor ejection can snatch before the apogee call). The hold and the
//     skip stay off.
//   - The spinning body (the high-roll port, fc/v9-highroll; the windup
//     study, 2026-10-18), none needing the offset either:
//     - the covariance's exact attitude transition (TR_RawGnssEKF.h
//       att_exact): first order stretched the tilt's variance by
//       1 + (|w| dt)^2 a step under a roll, x1.5 a second at 1 rev/s and to
//       its cap within a second at 5, and Doppler noise then turned the
//       attitude;
//     - the change check's lever allowance on the nose's own turn
//       (dv_lever_mode 1), no radial bound: the arm (dv_lever_allow_m, or
//       with the offset known knownLeverArm's) times the nose's turn, not
//       the whole rate, which with the roll in it allowed 1.1 m/s over the
//       window at 0.3 rev/s and 1.9 at 0.5 (the Goblin's past flights held
//       0.32-0.85 rev/s): by the model no slow ramp was caught there. It
//       fails toward unaided too: an antenna off the roll axis that nothing
//       predicts holds the coast's Dopplers at a fast roll;
//     - the carrier wind-up taken off each Doppler from the gyro's roll
//       (windup_k 0.99: the Goblin's helix on the 10/16 spin rig). The clock
//       drift takes the common part either way (no ascent median moved more
//       than 0.03 deg); taken off, the drift the flight logs stays the
//       receiver's own. k belongs to the antenna: it lives here, with the
//       flight images' settings (the V9's and the V8's alike: the V8 is
//       taken to fly the Goblin's helix too, boresight along the nose), not
//       in the mosaic's profile, which the replay and the simulator take
//       too.
//   - The vertical check's coast release (vert_coast_release_s, 1 s; #1767):
//     past the boost, outside the IMU-free descent, a latch with no
//     barometer fused for a second, held at least 5 s, and fits steady to
//     1 m/s lets the filter take GNSS's velocity. Without it a boost that
//     left the IMU's vertical over 20 m/s off, or a restore in the coast from
//     a stale velocity, kept GNSS out until the barometer came back in range
//     (below about 10.4 km). #1706 meant it for every receiver; it shared the
//     IMU-free release's switch, which this set leaves off, so the mosaic had
//     none. The gnss-sdr-dev's and the PX1105R's sets take it from here.
//   - The Earth's rotation (TR_RawGnssEKF.h earth_rate, #1529): Coriolis and
//     the transport rate in the velocity, the Earth's and the transport rate
//     off the gyro, the pad's still mean seeding the bias without the
//     Earth's rate. Without it a vertical climb at 1 km/s integrates the
//     0.146 m/s^2 that holds its ground track straight: 10 m/s east after a
//     minute with no GNSS (8.75 of it Coriolis); on the COCOM bench's 82 km
//     spaceshot (the sim's Python mirror, 61 s of GNSS lost at ignition) the
//     horizontal RMS over the gap went 67.7 -> 17.6 m. Not a receiver's or
//     an airframe's: every image takes it.
inline void applyMosaicFlightSafeguards(RawGnssShadow::Config& c)
{
    // the Earth's rotation (#1529)
    c.ekf.earth_rate = true;
    // the vertical check's coast release (#1767)
    c.vert_coast_release_s = 1.0;
    // the Doppler change check
    c.dv_check = RawGnssShadow::kDvAct;
    c.dv_window_s = 1.0;
    c.dv_window_restart = true;
    c.dv_att_allow_deg = 10.0;
    c.dv_epoch_k = 4.0;
    c.dv_latch_k = 5.0;
    c.dv_ground = false;
    c.dv_sat_k = 5.0;
    c.dv_floor_mps = 0.03;
    c.dv_sigma_per_g = 0.1;
    c.dv_scale_allow = 0.01;
    c.dv_bias_allow_mps2 = 0.1;
    c.dv_lever_allow_m = 0.3;   // a bound on the offset, not a measured one
    c.dv_hold_s = 1.0;
    c.dv_epoch_hold_s = 0.5;
    c.dv_deweight = false;
    c.dv_noise_tau_s = 0.0;
    c.dv_hold_all_frac = 0.5;
    c.dv_hdg_unset_deg = 180.0;   // no magnetometer heading at launch: any heading
    // GNSS's heading gain by its observability
    c.ekf.hdg_obs_mode = kHdgObsForce;
    c.ekf.hdg_obs_fh_mps2 = 5.0;
    c.ekf.hdg_obs_tau_s = 1.0;
    c.ekf.hdg_obs_open_g = 2.0;
    c.ekf.hdg_obs_open_hold_s = 0.2;
    c.ekf.hdg_obs_floor = 0.0;
    c.heading_obs_scope = RawGnssShadow::kObsEverywhere;
    // the turning body's Doppler allowance (bounds on the antenna's offset,
    // not measured ones); its attitude hold and its epoch skip stay off
    c.rot_lever_axial_m = 0.30;
    c.rot_lever_radial_m = 0.03;
    c.rot_lever_min_rps = 2.0;
    c.rot_after_apogee = false;
    c.att_hold_rate_rps = 0.0;
    c.att_hold_s = 0.0;
    c.rot_skip_rate_rps = 0.0;
    c.rot_skip_s = 0.0;
    // where the owner measured the antenna's offset (applyAntennaOffset, below):
    // what it could be off by, in place of the bounds above (Grid B, 0.10 m up
    // the nose: 3 to 10 cm all take the snatch's worst excess from 13 deg to
    // 3; 5 and 2 cm keep an offset given 5 cm short the closest to it)
    c.antenna_sigma_axial_m = 0.05;
    c.antenna_sigma_radial_m = 0.02;
    c.antenna_min_rps = 0.0;
    c.antenna_att_mode = kLeverAttObserve;
    // the spinning body: the exact attitude transition, the change check's
    // lever on the nose's own turn with no radial bound, and the Goblin's
    // helix's carrier wind-up taken off each Doppler (the monitor and Wu's
    // whole rate stay off)
    c.ekf.att_exact = true;
    c.dv_lever_mode = 1;
    c.dv_lever_radial_m = 0.0;
    c.windup_k = 0.99;
}

// The V10's gnss-sdr-dev image's flight safeguards (main.cpp's startRawShadow
// under TR_RAW_NAV_SDR, tools/raw_replay's --receiver sdr): the mosaic image's
// above, with two of its own.
//   - No carrier wind-up taken off (windup_k 0): 0.99 is the Goblin helix's,
//     measured on the spin rig; the board's antenna's is not measured. The
//     clock drift takes the common part.
//   - The Doppler change check stands down in the IMU-free descent
//     (dv_imu_free_off): there the filter's velocity is a random walk and its
//     history holds no acceleration, so the check measured every Doppler
//     against no change at all. On the V10's RF-rig run of 2026-11-12 (hil1,
//     the hotshot scene's ballistic fall from 26 km) it held every Doppler
//     from the apogee call on, the latch never let go, and the vertical
//     velocity rode the 1 Hz pseudoranges 20-25 m/s off for 30 s. GNSS
//     reaches no attitude or bias in the mode, which is what the check is
//     there to protect; a bad Doppler meets the update's own gate.
//   - WGS84 normal gravity with height (RawGnssEKFParams::gravity_wgs84), in
//     place of the flight filter's constant 9.807: gravity is 0.06 m/s^2
//     weaker at 20 km and 0.08 at 26 km, and with GNSS lost the coast
//     integrates the difference. On the V10's rig run rs2 (2026-11-13, the
//     GNSS board rebooted after burnout and never re-acquired) that was
//     the coast's 3.6 m/s and 87 m of vertical error (p90); offline, the
//     same with it 0.02 m/s and 5 m, the GNSS-absent filter's. GpsInsEKF
//     has flown it since #1530. With GNSS it changes nothing measurable. The
//     mosaic's image and the Beetle's do not take it: their climbs are a
//     kilometre, where the height term is 0.003 m/s^2.
//   - The vertical check's latch lets go in the IMU-free descent
//     (vert_imu_free_release_s, 1 s): there a chute's opening the filter
//     cannot follow is dropped and latched like a stale receiver, and with
//     no barometer to bring it back GNSS stayed out for the rest of the
//     descent (the host test AChutesOpeningInTheImuFreeDescent: 40 m/s at
//     6.8 g, 69 at 9.9 g). With the barometer the latch let go by itself
//     (1.0 s, 1.75 s). The mosaic's image is verified as it is and does
//     not take it (yet); the Beetle V2 flies the PX1105R's set, which does.
//     The coast release (vert_coast_release_s) is every receiver's
//     (applyMosaicFlightSafeguards); on the mosaic it stays out of the
//     descent once the IMU-free mode has begun.
inline void applySdrFlightSafeguards(RawGnssShadow::Config& c)
{
    applyMosaicFlightSafeguards(c);
    c.windup_k = 0.0;
    c.dv_imu_free_off = true;
    c.ekf.gravity_wgs84 = true;
    c.vert_imu_free_release_s = 1.0;
}

// The PX1105R image's flight profile: the mosaic-only image's (the cheaper
// build, the shared geometry, the Doppler's float prediction, its pairs, 16
// satellites, the cap fixed), and an L5-band cell its receiver flags as
// slipped gives no Doppler and no code that epoch (l5_slip_hold,
// Px1105rRawEpoch.h). Its receiver has the mosaic's 50 ms epochs on the 100 ms
// grid, so the pairs fit (dopplerPairsFit).
//
// The slip hold (2026-12-22; the Tinker-Beetle V3's alone before that): enough
// slipped L5-band Dopplers in an epoch fail the Doppler change check
// (dv_check), whose latch then keeps every Doppler out, the L1 band's too,
// until they agree with the filter's velocity again: seconds after a launch.
// Replayed, the V9's and V10's filter flies the 2026-12-13 flight's coast
// closer to its reference velocity with the hold, and no part of a flight
// worse by the limit set beforehand; as many unflagged L5-band Dopplers left
// out in the flagged ones' place made that flight worse.
inline void applyPx1105rFlightProfile(GnssReceiverProfile& p)
{
    applyMosaicFlightProfile(p);
    p.l5_slip_hold = true;
}

// The Tinker-Beetle V3's flight profile (its PX100 on an ESP32-S3; main.cpp's
// startRawShadow under TR_BOARD_M2, tools/raw_replay's --receiver beetle): the
// PX1105R image's with the rows an epoch may have held to what the S3 has time
// for, the L1 band's first (RawGnssMeasStage.h, the row budget). The V9's and
// V10's ESP32-P4 fuses 16 satellites on both their bands, up to 32 rows an
// epoch, each a Doppler and once a second a code too. The S3 takes about
// twice as long over a row: estimated from the V1's logs and the M2 image's
// own code, 12 rows an epoch just fit its core 0 through a boost and 16 do
// not, and an epoch that does not fit is dropped whole, its L1 band with it.
// So:
//   - at most 12 satellites by their L1-band rows, the same ones as with no
//     L5 band (replayed, 12 did as well as 16 on both of the PX1105R's
//     flights);
//   - 12 rows in all. Under an open sky the L1 band fills them, as an image
//     without the L5 band would; where it is short (a boost, a coast, an
//     antenna turned away) the L5 band's rows take the places left, first
//     from satellites the L1 band has lost.
// And one rule for the L5 band's cells, which slip more than the L1 band's,
// beside the slip hold it has with the V9's and V10's image (above):
//   - the L1 band's Dopplers alone decide whether an epoch goes in pairs, so
//     its rows are averaged, or not, as with no L5 band (rr_pair_l1_decides,
//     MosaicRawEpoch.h). The V9's and V10's image does not have it: replayed,
//     it added nothing to the slip hold there.
// And the troposphere's rate off each Doppler as the rocket climbs
// (rr_tropo_rate, RawMeasBuilder.h), as the gnss-sdr-dev image has it
// (applySdrFlightProfile, above). Replayed 2026-12-24, never flown; the
// vertical velocity's RMS error over T+1.1-4.0 s, the mean of twelve wrong
// starts: the 2026-12-13 flight 0.38 to 0.35 m/s against its reference (0.36
// to 0.34 against a second one), better from every start. That flight stayed
// under 100 m/s, and the rate grows with the climb: in simulated climbs to
// 290-656 m/s, 0.12-0.58 m/s without it and 0.001-0.04 with it. The V9's and
// V10's PX1105R image is left as it is.
// The caps are ESTIMATES, not measured on a Beetle V3: its bench measures them
// (TR_BENCH_RAW_SAT_CAP, TR_BENCH_RAW_ROW_CAP; #1966).
constexpr int kBeetleSatCap = 12;
constexpr int kBeetleRowCap = 12;
inline void applyBeetlePx100FlightProfile(GnssReceiverProfile& p)
{
    applyPx1105rFlightProfile(p);
    p.sat_cap = kBeetleSatCap;
    p.row_cap = kBeetleRowCap;
    p.rr_pair_l1_decides = true;
    p.rr_tropo_rate = true;
}

// The PX1105R image's flight safeguards: the mosaic-only image's (none needs
// the receiver: they are the airframe's and the filter's), with this carrier's
// antenna's wind-up. Its Taoglas GVLB208.A is a right-hand circularly
// polarised patch, one cycle a turn about its boresight: k = 1, UNMEASURED,
// and right only with the patch facing up the nose (the carrier standing on
// J1 as the SAM-M10Q carrier does). The clock drift takes the common part
// either way (the windup study: no ascent median moved more than 0.03 deg).
// On the pad the pseudoranges set the position: the cold start's seed is the
// receiver's first 3-D fix, 5-35 m off on the RF rig's flights and up to 169 m
// and 325 m, so it starts 100 m unsure (p0_pos; 10 m took over two minutes to
// give way, 15 m still off at launch), and the barometer, which would hold it,
// only learns its offset to it there (baro_pad_fuse).
// In a boost: its Dopplers lag 60 ms more above 12 g of specific force
// (rr_dyn_lag_s, the step at 11.5-12.5 g), so taken at their own instant they
// are trusted more than the LC86G's, 0.25 m/s per g past 1 g (rr_dyn_sigma,
// 0.5); and the accelerometer's noise grows 0.5 % of the specific force past
// 1 g (a_noise_per_g). The three together on the RF rig's 31 flights
// (2026-10-23, the replay at the latency its events were built with): Hotshot
// coast and apogee 5.1 -> 1.7 m, its two-band coast above 515 m/s 56 -> 9 m;
// the Traveler's boost 6.5 -> 5.7 m, after its block 13.8 -> 12.2 m; the rp5
// twin unchanged; at a cost of the Traveler's coast above 515 m/s 8.9 -> 10.6 m
// and the Eagle Claw twin's boost velocity 1.25 -> 1.46 m/s. Either alone does
// worse: the lag taken without more trust in the Dopplers leaves a long boost
// to an IMU that drifts (the rig's simulated one, +2.6 m/s by the Traveler's
// burnout, which the lagging Dopplers had hidden), and more trust without the
// lag pulls the filter onto the lagging Dopplers (Hotshot two-band 56 -> 62 m).
// All at the 20 ms output delay the replay's events were built with: with no
// delay (epoch_latency_s 0, as the profile has it) the Traveler's boost goes
// 6.0 -> 14.7 m and its coast above 515 m/s 13.5 -> 22.2 m, so the receiver's
// real delay wants measuring before this flies.
// And the gnss-sdr-dev image's three descent and coast safeguards
// (applySdrFlightSafeguards, where each is measured), none of them the
// receiver's: the Doppler change check stands down in the IMU-free descent
// (dv_imu_free_off), the vertical check's latch lets go there after 1 s
// (vert_imu_free_release_s), and gravity is WGS84's with height
// (gravity_wgs84). Owner's call 2026-11-13; not replayed on a PX1105R flight
// (its rig captures are on the RF rig's Pi).
// And, this receiver's and the PX100's alone, one satellite steadily wrong kept
// from holding every Doppler out and from moving the filter (stuck_sat_guard,
// RawGnssShadow.h; 2026-12-23): it can lock a channel on a false frequency in
// a boost and report it, a steady few m/s off, as good. Replayed with one
// satellite made wrong, the velocity's RMS error from then on went from 0.80
// to 0.61 m/s (1,338 replays: 405 better by over 0.1 m/s, 18 worse, the most by
// 1.9); with none, 27 of 518 were better by over 0.1 m/s and none worse. Not
// flown.
// With it, from the apogee call on, such a satellite is not let back in against
// the others (the EKF's rr_let_in_vote_s; 2026-12-24): there it used to be, every
// 3 s, and with few in view it could take the filter with it. The velocity's
// RMS error after the call, better / worse by over 1 m/s than letting it in:
// 738 / 173 of 32,400 simulated descents, 66 / 28 of 5,040 replays with a fault
// put in; simulated with no fault, none. The cost is where the filter itself was
// pushed 5-100 m/s off by the IMU (24 of the 28, 13 of them with every satellite
// right): few in view, it can be later taking the good ones back. Not run on a
// board, nor flown.
// And one of its own, the PX100's with it: the Doppler change check's latch has
// a coast release (dv_coast_release_s, 1 s with no barometer, 5 s held;
// RawGnssShadow.h). An IMU a few m/s off after a hard boost otherwise kept
// every Doppler out until the barometer was fused again, near apogee, and with
// none until the apogee call. The mosaic's and the gnss-sdr-dev's images do not take it.
// Simulated and replayed only: not run on a board yet.
inline void applyPx1105rFlightSafeguards(RawGnssShadow::Config& c)
{
    applyMosaicFlightSafeguards(c);
    c.windup_k = 1.0;
    c.baro_pad_fuse = false;
    c.ekf.p0_pos = 100.0;
    c.ekf.rr_dyn_lag_s = 0.060;
    c.ekf.rr_dyn_lag_g0 = 11.5;
    c.ekf.rr_dyn_lag_g1 = 12.5;
    c.meas.rr_dyn_sigma = 0.25;
    c.ekf.a_noise_per_g = 0.005;
    c.dv_coast_release_s = 1.0;
    c.dv_imu_free_off = true;
    c.vert_imu_free_release_s = 1.0;
    c.ekf.gravity_wgs84 = true;
    c.stuck_sat_guard = true;
    c.ekf.rr_let_in_vote_s = 3.0;
}

// The antenna's offset from the IMU, where the rocket's owner measured it: an
// optional per-rocket setting (the apps' Antenna offset, BLE cmd 81), unknown
// unless set.
struct AntennaOffset
{
    bool   known = false;
    double b_m[3] = {0.0, 0.0, 0.0};   // body FRD (the filter's frame), the IMU to the antenna's phase centre, m
};

// The owner's setting (BLE cmd 81, AntennaOffsetConfigData: the board's own
// frame, FLU, mm) in the filter's: turned into the rocket's frame by the
// mounting the flight computer turns the IMU by (b2r: row-major, v_rocket = R
// v_board, both FLU), then FRD (y and z negated), in metres. Unknown, or a
// setting that is no setting (antennaOffsetValid), is unknown.
inline AntennaOffset antennaOffsetInBody(const AntennaOffsetConfigData& s, const float b2r[9])
{
    AntennaOffset a;
    if (s.known != 1 || !antennaOffsetValid(s))
        return a;
    const double rb[3] = {s.x_mm * 1.0e-3, s.y_mm * 1.0e-3, s.z_mm * 1.0e-3};
    double rr[3];
    for (int i = 0; i < 3; ++i)
        rr[i] = static_cast<double>(b2r[3 * i]) * rb[0] + static_cast<double>(b2r[3 * i + 1]) * rb[1] +
                static_cast<double>(b2r[3 * i + 2]) * rb[2];
    a.known = true;
    a.b_m[0] = rr[0];
    a.b_m[1] = -rr[1];
    a.b_m[2] = -rr[2];
    return a;
}

// The offset on the filter (RawGnssShadow.h, the antenna's offset): known,
// every Doppler and pseudorange is predicted at the antenna, and what the
// offset could be off by (antenna_sigma_*, applyMosaicFlightSafeguards)
// takes the place of the bounds on the Dopplers and in the change check.
// Unknown changes nothing: the filter as the image flies it without one.
// After the safeguards; RawGnssShadow::setAntenna does the same on the ground.
inline void applyAntennaOffset(const AntennaOffset& a, RawGnssShadow::Config& c)
{
    if (!a.known)
        return;
    c.ekf.lever_on = true;
    for (int i = 0; i < 3; ++i)
        c.ekf.lever_b_m[i] = a.b_m[i];
    c.ekf.lever_att_mode = c.antenna_att_mode;
}

}  // namespace gnss_raw

#endif  // RAW_GNSS_RECEIVER_PROFILE_APPLY_H
