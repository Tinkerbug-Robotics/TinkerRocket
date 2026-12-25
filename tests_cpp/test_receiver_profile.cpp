// Host tests for the receiver profiles (#1600): TR_GNSSRaw/ReceiverProfile.h
// and TR_RawGnssShadow/ReceiverProfileApply.h. The LC86G's profile, applied,
// is exactly what the builder and the filter flew with before there were
// profiles -- and the configs' own defaults, so a default-constructed builder
// or filter is the LC86G's; the stubs are its numbers, marked UNMEASURED; the
// mosaic-G5's v0, every number pinned, and the mosaic-only image's flight
// profile and safeguards over it; the carrier phase's sigma between its C/N0
// anchors. And the Beetle's tripwires: every config's size (a new field must
// join the comparators), every RawGnssShadow::Config default pinned, the raw
// epoch's and the ephemeris store's capacities.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <cstring>
#include <type_traits>

#include "EphemerisStore.h"
#include "RawGnssShadow.h"
#include "RawMeas.h"
#include "RawMeasBuilder.h"
#include "ReceiverProfile.h"
#include "ReceiverProfileApply.h"
#include "TR_RawGnssEKF.h"
#include "gnss/types.h"

using gnss_raw::GnssReceiverProfile;
using gnss_raw::GnssSignalProfile;
using gnss_raw::RawGnssEKFParams;
using gnss_raw::RawGnssShadow;
using gnss_raw::RawMeasBuilder;

namespace
{

void expectSameSignal(const GnssSignalProfile& a, const GnssSignalProfile& b)
{
    EXPECT_EQ(a.carrier_hz, b.carrier_hz);
    EXPECT_EQ(a.cn0_min_pr, b.cn0_min_pr);
    EXPECT_EQ(a.cn0_min_rr, b.cn0_min_rr);
    EXPECT_EQ(a.cn0_min_cr, b.cn0_min_cr);
    EXPECT_EQ(a.phase_sigma35_m, b.phase_sigma35_m);
    EXPECT_EQ(a.phase_sigma45_m, b.phase_sigma45_m);
    EXPECT_EQ(a.half_cycle_unflagged, b.half_cycle_unflagged);
    EXPECT_EQ(a.pr_fused, b.pr_fused);
    EXPECT_EQ(a.pr_needs_eph_rates, b.pr_needs_eph_rates);
    EXPECT_EQ(a.rr_sigma_scale, b.rr_sigma_scale);
    EXPECT_EQ(a.pr_needs_gd5, b.pr_needs_gd5);
    EXPECT_EQ(a.pr_white_scale, b.pr_white_scale);
    EXPECT_EQ(a.pr_corr_scale, b.pr_corr_scale);
    EXPECT_EQ(a.pr_corr_add_m, b.pr_corr_add_m);
}

void expectSameBuilder(const RawMeasBuilder::Config& a, const RawMeasBuilder::Config& b)
{
    EXPECT_EQ(a.el_mask_deg, b.el_mask_deg);
    EXPECT_EQ(a.troposphere, b.troposphere);
    EXPECT_EQ(a.tropo_rate, b.tropo_rate);
    for (int k = 0; k < gnss_raw::kProfileSys; ++k)
    {
        SCOPED_TRACE(testing::Message() << "sys " << k);
        expectSameSignal(a.sig[k], b.sig[k]);
        SCOPED_TRACE("its L5 band");
        expectSameSignal(a.sig_l5[k], b.sig_l5[k]);
    }
    EXPECT_EQ(a.bridge_sigma_m, b.bridge_sigma_m);
    EXPECT_EQ(a.own_code_without_iono, b.own_code_without_iono);
    EXPECT_EQ(a.pr_white_a, b.pr_white_a);
    EXPECT_EQ(a.pr_white_b, b.pr_white_b);
    EXPECT_EQ(a.pr_corr_a, b.pr_corr_a);
    EXPECT_EQ(a.pr_corr_b, b.pr_corr_b);
    EXPECT_EQ(a.pr_tau_s, b.pr_tau_s);
    EXPECT_EQ(a.rr_white_a, b.rr_white_a);
    EXPECT_EQ(a.rr_white_b, b.rr_white_b);
    EXPECT_EQ(a.rr_tau_s, b.rr_tau_s);
    EXPECT_EQ(a.doppler_step_hz, b.doppler_step_hz);
    EXPECT_EQ(a.pr_corr_scale, b.pr_corr_scale);
    EXPECT_EQ(a.rr_scale, b.rr_scale);
    EXPECT_EQ(a.relock_sigma_m, b.relock_sigma_m);
    EXPECT_EQ(a.relock_tau_s, b.relock_tau_s);
    EXPECT_EQ(a.relock_gap_s, b.relock_gap_s);
    EXPECT_EQ(a.rr_dyn_sigma, b.rr_dyn_sigma);
    EXPECT_EQ(a.rr_relock_sigma, b.rr_relock_sigma);
    EXPECT_EQ(a.rr_l5_hold_ms, b.rr_l5_hold_ms);
    EXPECT_EQ(a.sat_refresh_s, b.sat_refresh_s);
    EXPECT_EQ(a.carrier, b.carrier);
    EXPECT_EQ(a.cr_min_lock_ms, b.cr_min_lock_ms);
    EXPECT_EQ(a.epoch_period_s, b.epoch_period_s);
    EXPECT_EQ(a.cr_max_interval_s, b.cr_max_interval_s);
    EXPECT_EQ(a.cr_sigma_floor_mps, b.cr_sigma_floor_mps);
    EXPECT_EQ(a.lite, b.lite);
    EXPECT_EQ(a.atmo_period_s, b.atmo_period_s);
    EXPECT_EQ(a.lite_solves, b.lite_solves);
}

void expectSameEkf(const RawGnssEKFParams& a, const RawGnssEKFParams& b)
{
    EXPECT_EQ(a.a_noise, b.a_noise);
    EXPECT_EQ(a.a_markov_sigma, b.a_markov_sigma);
    EXPECT_EQ(a.a_markov_tau, b.a_markov_tau);
    EXPECT_EQ(a.w_noise, b.w_noise);
    EXPECT_EQ(a.w_markov_sigma, b.w_markov_sigma);
    EXPECT_EQ(a.w_markov_tau, b.w_markov_tau);
    EXPECT_EQ(a.accel_var, b.accel_var);
    EXPECT_EQ(a.a_noise_per_g, b.a_noise_per_g);
    EXPECT_EQ(a.level_heading_free, b.level_heading_free);
    EXPECT_EQ(a.level_bias_hold, b.level_bias_hold);
    EXPECT_EQ(a.mag_sigma_ut, b.mag_sigma_ut);
    EXPECT_EQ(a.mag_tilt_sigma_mps2, b.mag_tilt_sigma_mps2);
    EXPECT_EQ(a.mag_r_floor, b.mag_r_floor);
    EXPECT_EQ(a.mag_r_ceiling, b.mag_r_ceiling);
    EXPECT_EQ(a.mag_bias_nis, b.mag_bias_nis);
    EXPECT_EQ(a.clk_bias_psd, b.clk_bias_psd);
    EXPECT_EQ(a.clk_drift_psd, b.clk_drift_psd);
    EXPECT_EQ(a.isb_psd, b.isb_psd);
    EXPECT_EQ(a.gate_chi2, b.gate_chi2);
    EXPECT_EQ(a.reject_persist, b.reject_persist);
    EXPECT_EQ(a.reject_persist_rr, b.reject_persist_rr);
    EXPECT_EQ(a.rr_let_in_vote_s, b.rr_let_in_vote_s);
    EXPECT_EQ(a.clock_step_m, b.clock_step_m);
    EXPECT_EQ(a.clock_step_spread_m, b.clock_step_spread_m);
    EXPECT_EQ(a.drift_step_mps, b.drift_step_mps);
    EXPECT_EQ(a.drift_step_spread_mps, b.drift_step_spread_mps);
    EXPECT_EQ(a.rr_median_order, b.rr_median_order);
    EXPECT_EQ(a.clock_recenter, b.clock_recenter);
    EXPECT_EQ(a.rr_lag_s, b.rr_lag_s);
    EXPECT_EQ(a.rr_lag_l5_s, b.rr_lag_l5_s);
    for (int k = 0; k < gnss_raw::kProfileSys; ++k)
        EXPECT_EQ(a.l5_carrier_hz[k], b.l5_carrier_hz[k]);
    EXPECT_EQ(a.rr_pair_lag_s, b.rr_pair_lag_s);
    EXPECT_EQ(a.rr_dyn_lag_s, b.rr_dyn_lag_s);
    EXPECT_EQ(a.rr_dyn_lag_g0, b.rr_dyn_lag_g0);
    EXPECT_EQ(a.rr_dyn_lag_g1, b.rr_dyn_lag_g1);
    EXPECT_EQ(a.f_lp_tau_s, b.f_lp_tau_s);
    EXPECT_EQ(a.att_gate_cos4, b.att_gate_cos4);
    EXPECT_EQ(a.att_gate_vertical, b.att_gate_vertical);
    EXPECT_EQ(a.att_gnss_off, b.att_gnss_off);
    EXPECT_EQ(a.hdg_obs_mode, b.hdg_obs_mode);
    EXPECT_EQ(a.hdg_obs_fh_mps2, b.hdg_obs_fh_mps2);
    EXPECT_EQ(a.hdg_obs_tau_s, b.hdg_obs_tau_s);
    EXPECT_EQ(a.hdg_obs_sigma_v, b.hdg_obs_sigma_v);
    EXPECT_EQ(a.hdg_obs_window_s, b.hdg_obs_window_s);
    EXPECT_EQ(a.hdg_obs_open_g, b.hdg_obs_open_g);
    EXPECT_EQ(a.hdg_obs_open_hold_s, b.hdg_obs_open_hold_s);
    EXPECT_EQ(a.hdg_obs_floor, b.hdg_obs_floor);
    EXPECT_EQ(a.p0_pos, b.p0_pos);
    EXPECT_EQ(a.p0_vel, b.p0_vel);
    EXPECT_EQ(a.p0_att, b.p0_att);
    EXPECT_EQ(a.p0_hdg, b.p0_hdg);
    EXPECT_EQ(a.p0_abias, b.p0_abias);
    EXPECT_EQ(a.p0_wbias, b.p0_wbias);
    EXPECT_EQ(a.p0_clk_bias, b.p0_clk_bias);
    EXPECT_EQ(a.p0_clk_drift, b.p0_clk_drift);
    EXPECT_EQ(a.p0_isb, b.p0_isb);
    EXPECT_EQ(a.gravity_wgs84, b.gravity_wgs84);
    EXPECT_EQ(a.earth_rate, b.earth_rate);
    EXPECT_EQ(a.hist_spacing_s, b.hist_spacing_s);
    EXPECT_EQ(a.att_exact, b.att_exact);
    EXPECT_EQ(a.imu_free_acc_psd, b.imu_free_acc_psd);
    EXPECT_EQ(a.imu_free_vel_sigma, b.imu_free_vel_sigma);
    EXPECT_EQ(a.imu_free_pos_sigma, b.imu_free_pos_sigma);
    EXPECT_EQ(a.cr_mode, b.cr_mode);
    EXPECT_EQ(a.cr_sigma_per_rev_s, b.cr_sigma_per_rev_s);
    EXPECT_EQ(a.cr_common_sigma_mps, b.cr_common_sigma_mps);
    EXPECT_EQ(a.cr_screen_k, b.cr_screen_k);
    EXPECT_EQ(a.cr_screen_floor_mps, b.cr_screen_floor_mps);
    EXPECT_EQ(a.cr_half_cycle, b.cr_half_cycle);
    EXPECT_EQ(a.lever_on, b.lever_on);
    for (int k = 0; k < 3; ++k)
        EXPECT_EQ(a.lever_b_m[k], b.lever_b_m[k]) << k;
    EXPECT_EQ(a.lever_att_mode, b.lever_att_mode);
    EXPECT_EQ(a.share_los, b.share_los);
    EXPECT_EQ(a.rr_float, b.rr_float);
    for (int k = 0; k < gnss_raw::kProfileSys; ++k)
    {
        EXPECT_EQ(a.cr_carrier_hz[k], b.cr_carrier_hz[k]) << "sys " << k;
        EXPECT_EQ(a.cr_half_cycle_unflagged[k], b.cr_half_cycle_unflagged[k]) << "sys " << k;
    }
}

// The shadow's own settings a profile sets (the rest are its builder's and
// its EKF's, above).
void expectSameShadowSettings(const RawGnssShadow::Config& a, const RawGnssShadow::Config& b)
{
    EXPECT_EQ(a.epoch_latency_s, b.epoch_latency_s);
    EXPECT_EQ(a.max_epoch_age_s, b.max_epoch_age_s);
    EXPECT_EQ(a.epoch_job_max_s, b.epoch_job_max_s);
    EXPECT_EQ(a.pr_period_s, b.pr_period_s);
    EXPECT_EQ(a.rr_dyn_window_s, b.rr_dyn_window_s);
    EXPECT_EQ(a.heading_fit_period_s, b.heading_fit_period_s);
    EXPECT_EQ(a.sat_cap, b.sat_cap);
    EXPECT_EQ(a.row_cap, b.row_cap);
    EXPECT_EQ(a.sat_cap_max, b.sat_cap_max);
    EXPECT_EQ(a.level.min_dt_s, b.level.min_dt_s);
    EXPECT_EQ(a.descent_imu_free, b.descent_imu_free);
    EXPECT_EQ(a.imu_free_gnss_s, b.imu_free_gnss_s);
    EXPECT_EQ(a.windup_k, b.windup_k);
    EXPECT_EQ(a.windup_monitor, b.windup_monitor);
}

// Every field of a profile but its name, type and measured mark.
void expectSameNumbers(const GnssReceiverProfile& a, const GnssReceiverProfile& b)
{
    for (int k = 0; k < gnss_raw::kProfileSys; ++k)
    {
        expectSameSignal(a.sig[k], b.sig[k]);
        expectSameSignal(a.sig_l5[k], b.sig_l5[k]);
    }
    EXPECT_EQ(a.rr_lag_l5_s, b.rr_lag_l5_s);
    EXPECT_EQ(a.rr_l5_hold_ms, b.rr_l5_hold_ms);
    RawMeasBuilder::Config ca, cb;
    gnss_raw::applyReceiverProfile(a, ca);
    gnss_raw::applyReceiverProfile(b, cb);
    expectSameBuilder(ca, cb);
    RawGnssEKFParams ea, eb;
    gnss_raw::applyReceiverProfile(a, ea);
    gnss_raw::applyReceiverProfile(b, eb);
    expectSameEkf(ea, eb);
    EXPECT_EQ(a.epoch_latency_s, b.epoch_latency_s);
    EXPECT_EQ(a.raw_epoch_period_s, b.raw_epoch_period_s);
    EXPECT_EQ(a.share_los, b.share_los);
    EXPECT_EQ(a.rr_float, b.rr_float);
    EXPECT_EQ(a.cr_mode, b.cr_mode);
    EXPECT_EQ(a.cr_half_cycle, b.cr_half_cycle);
    EXPECT_EQ(a.fuse_epoch_period_s, b.fuse_epoch_period_s);
    EXPECT_EQ(a.pr_period_s, b.pr_period_s);
    EXPECT_EQ(a.sat_cap, b.sat_cap);
    EXPECT_EQ(a.row_cap, b.row_cap);
    EXPECT_EQ(a.reject_persist_s, b.reject_persist_s);
    EXPECT_EQ(a.level_min_dt_s, b.level_min_dt_s);
    EXPECT_EQ(a.heading_fit_period_s, b.heading_fit_period_s);
    EXPECT_EQ(a.rr_dyn_window_s, b.rr_dyn_window_s);
    EXPECT_EQ(a.max_epoch_age_s, b.max_epoch_age_s);
    EXPECT_EQ(a.epoch_job_max_s, b.epoch_job_max_s);
    EXPECT_EQ(a.windup_k, b.windup_k);
    EXPECT_EQ(a.windup_monitor, b.windup_monitor);
    EXPECT_EQ(a.build_lite, b.build_lite);
    EXPECT_EQ(a.rr_pair_avg, b.rr_pair_avg);
    EXPECT_EQ(a.rr_pair_l1_decides, b.rr_pair_l1_decides);
    EXPECT_EQ(a.l5_slip_hold, b.l5_slip_hold);
    EXPECT_EQ(a.rr_pair_max_diff_mps, b.rr_pair_max_diff_mps);
    EXPECT_EQ(a.rr_tropo_rate, b.rr_tropo_rate);
    EXPECT_EQ(a.epoch_slice_us, b.epoch_slice_us);
    EXPECT_EQ(a.sat_cap_max, b.sat_cap_max);
    RawGnssShadow::Config sa, sb;
    gnss_raw::applyReceiverProfile(a, sa);
    gnss_raw::applyReceiverProfile(b, sb);
    expectSameShadowSettings(sa, sb);
}

// The Beetle's tripwires. A field added to any of these configs must join
// the comparators above (and, for the shadow's, the pins in
// TheShadowSafeguardDefaultsAreTheBeetles) before its size goes in here: the
// Beetle's filter is its defaults, and the M1 build applies the LC86G's
// profile over them. The sizes are a 64-bit host's (macOS and Linux alike).
// (2026-11-22: GLONASS's slot, gnss_sys_t 4, grew the per-system arrays the
// comparators already loop over -- sig[], cr_carrier_hz[],
// cr_half_cycle_unflagged[] -- by one each; no field was added.)
// (2026-11-24: the L5 band -- GnssSignalProfile::rr_sigma_scale, the
// profile's sig_l5[] and rr_lag_l5_s, the builder's sig_l5[] and
// bridge_sigma_m, the EKF's rr_lag_l5_s and l5_carrier_hz[], each in its
// comparator above; the shadow's Config grew only by the builder's and the
// EKF's, which it holds: no field of its own.)
// (2026-12-03: RawGnssEKFParams::rr_median_order, #1626 E2, in expectSameEkf;
// the shadow's Config grew by it alone. RawGnssEKFParams::clock_recenter,
// #1626 E3, in expectSameEkf: it took the padding after rr_median_order.)
// (2026-12-03: RawGnssShadow::Config::shock_settle_s, #1626 N9, pinned in
// TheShadowSafeguardDefaultsAreTheBeetles.)
// (2026-12-05: RawGnssShadow::Config::roll, the roll through a railed gyro
// (RollThrough.h), off by default: pinned in
// TheShadowSafeguardDefaultsAreTheBeetles, its Beetle V2 values in
// test_roll_through.cpp. 2026-12-07: the turn counter's anchor, check and
// magnetometer-offset values, 2568 -> 2624, pinned there too.)
// (2026-12-14: RawGnssEKFParams::level_bias_hold, the levelling off the
// accelerometer bias across the vertical, in expectSameEkf and pinned in
// TheShadowSafeguardDefaultsAreTheBeetles: it took the padding after
// level_heading_free. p0_abias 0.981 -> 0.1, pinned there: both are every
// board's, the Beetle's too -- its four flight logs left the pad 0.5 to 3.2
// deg off their own accelerometers.)
// (2026-12-21: the row budget, the Beetle V3's row_cap: the profile's in its
// padding, the shadow's Config 8 more.)
// (2026-12-22: its two rules for the L5 band's cells, rr_pair_l1_decides and
// l5_slip_hold: the profile's, in its padding; the driver's to act on, so none
// in the shadow's Config.)
// (2026-12-21: an L5-band code fused as its own band's -- GnssSignalProfile's
// pr_needs_gd5 (in its padding), pr_white_scale, pr_corr_scale and
// pr_corr_add_m, in expectSameSignal: 40 -> 48, and the ten signals each of
// the builder's Config and the profile hold 80 more, the builder's own_code_without_iono 8; the shadow's Config grew
// by the builder's alone. Nothing changes for a profile that fuses none
// (sig_l5[].pr_fused false, every profile's as it stands).)
// (2026-12-22: rr_l5_hold_ms, how long an L5-band Doppler keeps its lag: the
// profile's and the builder's, 8 each with its padding, in expectSameNumbers
// and expectSameBuilder; the shadow's Config grew by the builder's alone.)
// (2026-12-23: the change check's coast release, dv_coast_release_s, 8 in the
// shadow's Config: the PX1105R's and the PX100's alone.)
// (2026-12-24: the let-in asked of the other satellites, rr_let_in_vote_s, 8 in
// the EKF's params and so in the shadow's Config: the PX1105R's and the PX100's
// alone.)
static_assert(sizeof(void*) != 8 || sizeof(RawGnssEKFParams) == 616,
              "RawGnssEKFParams changed: add the field to expectSameEkf, then update this size");
static_assert(sizeof(void*) != 8 || sizeof(RawMeasBuilder::Config) == 712,
              "RawMeasBuilder::Config changed: add the field to expectSameBuilder, then update this size");
static_assert(sizeof(void*) != 8 || sizeof(GnssSignalProfile) == 48,
              "GnssSignalProfile changed: add the field to expectSameSignal, then update this size");
static_assert(sizeof(void*) != 8 || sizeof(GnssReceiverProfile) == 944,
              "GnssReceiverProfile changed: add the field to expectSameNumbers, then update this size");
static_assert(sizeof(void*) != 8 || sizeof(RawGnssShadow::Config) == 2744,
              "RawGnssShadow::Config changed: pin the field in TheShadowSafeguardDefaultsAreTheBeetles, then update "
              "this size");

}  // namespace

TEST(ReceiverProfile, TheLc86gProfileIsWhatTheFilterFlewWith)
{
    // The values every builder and filter took before profiles (a921aa41),
    // literally: the profile applied must give them
    RawMeasBuilder::Config b;
    gnss_raw::applyReceiverProfile(gnss_raw::lc86gProfile(), b);
    EXPECT_EQ(b.el_mask_deg, 3.0);
    EXPECT_TRUE(b.troposphere);
    EXPECT_EQ(b.doppler_step_hz, 0.0);
    EXPECT_EQ(b.pr_corr_scale, 0.5);
    EXPECT_EQ(b.rr_scale, 1.0);
    EXPECT_EQ(b.relock_sigma_m, 40.0);
    EXPECT_EQ(b.relock_tau_s, 10.0);
    EXPECT_EQ(b.relock_gap_s, 2.5);
    EXPECT_EQ(b.rr_dyn_sigma, 0.5);
    EXPECT_EQ(b.rr_relock_sigma, 3.0);
    EXPECT_EQ(b.sat_refresh_s, 5.0);
    EXPECT_FALSE(b.lite);                 // the full build, as the Beetle flies it
    // the noise model's fit, the builder's constants
    EXPECT_EQ(b.pr_white_a, 0.026);
    EXPECT_EQ(b.pr_white_b, 0.157);
    EXPECT_EQ(b.pr_corr_a, 1.94);
    EXPECT_EQ(b.pr_corr_b, 3.5);
    EXPECT_EQ(b.pr_tau_s, 15.0);
    EXPECT_EQ(b.rr_white_a, 0.0);
    EXPECT_EQ(b.rr_white_b, 0.2);
    EXPECT_EQ(b.rr_tau_s, 0.1);
    EXPECT_EQ(b.pr_white_a, RawMeasBuilder::kPrWhiteA);
    EXPECT_EQ(b.rr_white_b, RawMeasBuilder::kRrWhiteB);
    // the carriers it scaled the ionosphere and the Doppler's step by: L1 C/A, E1, B1I
    EXPECT_EQ(b.sig[GNSS_SYS_GPS].carrier_hz, GNSS_FREQ_L1_HZ);
    EXPECT_EQ(b.sig[GNSS_SYS_GAL].carrier_hz, GNSS_FREQ_L1_HZ);
    EXPECT_EQ(b.sig[GNSS_SYS_BDS].carrier_hz, 1561.098e6);
    // no C/N0 floor on the code or the Doppler
    for (int k = 0; k < gnss_raw::kProfileSys; ++k)
    {
        EXPECT_EQ(b.sig[k].cn0_min_pr, 0.0f);
        EXPECT_EQ(b.sig[k].cn0_min_rr, 0.0f);
    }

    RawGnssEKFParams e;
    gnss_raw::applyReceiverProfile(gnss_raw::lc86gProfile(), e);
    EXPECT_EQ(e.rr_lag_s, 0.0555);
    EXPECT_EQ(e.rr_pair_lag_s, 0.0);
    EXPECT_EQ(e.clk_bias_psd, 0.009);
    EXPECT_EQ(e.clk_drift_psd, 100.0);
    EXPECT_EQ(e.isb_psd, 1.0e-4);
    EXPECT_EQ(e.clock_step_m, 1000.0);
    EXPECT_EQ(e.clock_step_spread_m, 200.0);
    EXPECT_EQ(e.drift_step_mps, 10.0);
    EXPECT_EQ(e.drift_step_spread_mps, 2.0);
    EXPECT_TRUE(e.rr_median_order);                  // #1626 E2: every receiver's
    EXPECT_TRUE(e.clock_recenter);                   // #1626 E3: every receiver's
    EXPECT_EQ(e.p0_clk_bias, 30.0);
    EXPECT_EQ(e.p0_clk_drift, 5.0);
    EXPECT_EQ(e.p0_isb, 30.0);
    EXPECT_EQ(e.gate_chi2, 10.83);
    EXPECT_EQ(e.reject_persist, 3);

    RawGnssShadow::Config s;
    s.epoch_latency_s = 0.25;                 // anything: the profile's is the old default, 0
    gnss_raw::applyReceiverProfile(gnss_raw::lc86gProfile(), s);
    EXPECT_EQ(s.epoch_latency_s, 0.0);
    EXPECT_EQ(s.meas.relock_sigma_m, 40.0);
    EXPECT_EQ(s.ekf.rr_lag_s, 0.0555);
}

TEST(ReceiverProfile, TheConfigsDefaultsAreTheLc86gProfile)
{
    // Applied to a default config, the LC86G's profile changes nothing: the
    // defaults are its values, the new ones (the carrier's) included
    const GnssReceiverProfile p = gnss_raw::lc86gProfile();
    RawMeasBuilder::Config b0, b1;
    gnss_raw::applyReceiverProfile(p, b1);
    expectSameBuilder(b1, b0);
    RawGnssEKFParams e0, e1;
    gnss_raw::applyReceiverProfile(p, e1);
    expectSameEkf(e1, e0);
    RawGnssShadow::Config s0, s1;
    gnss_raw::applyReceiverProfile(p, s1);
    EXPECT_EQ(s1.epoch_latency_s, s0.epoch_latency_s);
    expectSameBuilder(s1.meas, s0.meas);
    expectSameEkf(s1.ekf, s0.ekf);
    // and the shadow's own: the 10 Hz switches off, its epoch ages its own
    expectSameShadowSettings(s1, s0);
    // and the GNSS task's stage takes the builder's through the shadow's config
    expectSameBuilder(RawGnssShadow::stageConfig(s1).meas, b0);
}

TEST(ReceiverProfile, TheLc86gCarrierSettings)
{
    const GnssReceiverProfile p = gnss_raw::lc86gProfile();
    EXPECT_STREQ(p.name, "LC86G");
    EXPECT_EQ(p.type, gnss_raw::kRxLc86g);
    EXPECT_TRUE(p.measured);
    EXPECT_EQ(p.cr_mode, gnss_raw::kCarrierObserve);      // observed, never fused, by default
    EXPECT_EQ(p.cr_half_cycle, gnss_raw::kHalfCycleReject);
    EXPECT_EQ(p.raw_epoch_period_s, 1.0);
    EXPECT_EQ(p.cr_min_lock_ms, 1000u);
    EXPECT_EQ(p.cr_max_interval_s, 1.5);
    EXPECT_EQ(p.cr_sigma_floor_mps, 0.008);
    EXPECT_EQ(p.cr_sigma_per_rev_s, 0.023);
    EXPECT_EQ(p.cr_common_sigma_mps, 5.0);
    EXPECT_EQ(p.cr_screen_k, 4.0);
    EXPECT_EQ(p.cr_screen_floor_mps, 0.03);
    const int sys[4] = {GNSS_SYS_GPS, GNSS_SYS_GAL, GNSS_SYS_BDS, GNSS_SYS_QZS};
    const float floor_cr[4] = {32.5f, 35.0f, 32.5f, 32.5f};
    const float s35[4] = {0.0045f, 0.0024f, 0.0045f, 0.0045f};
    const float s45[4] = {0.0014f, 0.0011f, 0.0014f, 0.0014f};
    const bool unflagged[4] = {true, false, true, true};
    for (int i = 0; i < 4; ++i)
    {
        const GnssSignalProfile& g = p.sig[sys[i]];
        EXPECT_EQ(g.cn0_min_cr, floor_cr[i]) << "sys " << sys[i];
        EXPECT_EQ(g.phase_sigma35_m, s35[i]) << "sys " << sys[i];
        EXPECT_EQ(g.phase_sigma45_m, s45[i]) << "sys " << sys[i];
        EXPECT_EQ(g.half_cycle_unflagged, unflagged[i]) << "sys " << sys[i];
    }
    // off: nothing built
    GnssReceiverProfile off = p;
    off.cr_mode = gnss_raw::kCarrierOff;
    RawMeasBuilder::Config b;
    gnss_raw::applyReceiverProfile(off, b);
    EXPECT_FALSE(b.carrier);
    RawGnssEKFParams e;
    gnss_raw::applyReceiverProfile(off, e);
    EXPECT_EQ(e.cr_mode, gnss_raw::kCarrierOff);
}

TEST(ReceiverProfile, TheStubsAreTheLc86gsNumbersMarkedUnmeasured)
{
    const GnssReceiverProfile lc = gnss_raw::lc86gProfile();
    struct
    {
        GnssReceiverProfile p;
        gnss_raw::GnssReceiverType type;
        const char* name;
    } stubs[] = {{gnss_raw::neoM8tProfile(), gnss_raw::kRxNeoM8t, "NEO-M8T"},
                 {gnss_raw::genericProfile(), gnss_raw::kRxGeneric, "generic"}};
    for (const auto& s : stubs)
    {
        SCOPED_TRACE(s.name);
        EXPECT_FALSE(s.p.measured);
        EXPECT_EQ(s.p.type, s.type);
        EXPECT_STREQ(s.p.name, s.name);
        expectSameNumbers(s.p, lc);
        EXPECT_EQ(gnss_raw::profileFor(s.type).type, s.type);
    }
    EXPECT_EQ(gnss_raw::profileFor(gnss_raw::kRxLc86g).type, gnss_raw::kRxLc86g);
    EXPECT_TRUE(gnss_raw::profileFor(gnss_raw::kRxLc86g).measured);
}

// The PX1105R's v0: the mosaic-G5's design with its own receiver's numbers.
TEST(ReceiverProfile, ThePx1105rIsTheMosaicsDesignWithItsOwnReceiver)
{
    const GnssReceiverProfile p = gnss_raw::px1105rProfile();
    const GnssReceiverProfile m = gnss_raw::mosaicG5Profile();
    EXPECT_EQ(p.type, gnss_raw::kRxPx1105r);
    EXPECT_STREQ(p.name, "PX1105R");
    EXPECT_FALSE(p.measured);
    EXPECT_EQ(gnss_raw::profileFor(gnss_raw::kRxPx1105r).type, gnss_raw::kRxPx1105r);
    // the same epochs, grid and fusion as the mosaic's
    EXPECT_EQ(p.raw_epoch_period_s, m.raw_epoch_period_s);
    EXPECT_EQ(p.fuse_epoch_period_s, m.fuse_epoch_period_s);
    EXPECT_EQ(p.pr_period_s, m.pr_period_s);
    EXPECT_EQ(p.sat_cap, m.sat_cap);
    EXPECT_EQ(p.relock_gap_s, m.relock_gap_s);
    EXPECT_EQ(p.cr_mode, gnss_raw::kCarrierOff);
    EXPECT_TRUE(gnss_raw::dopplerPairsFit(p));
    for (int k = 0; k < GNSS_SYS_GLO; ++k)
    {
        EXPECT_EQ(p.sig[k].carrier_hz, m.sig[k].carrier_hz) << k;
        EXPECT_EQ(p.sig[k].cn0_min_pr, m.sig[k].cn0_min_pr) << k;
        EXPECT_EQ(p.sig[k].cn0_min_rr, m.sig[k].cn0_min_rr) << k;
        EXPECT_TRUE(p.sig[k].pr_fused) << k;
    }
    // and GLONASS, which only it gives (Px1105rRawEpoch.h glonass): k = 0's carrier, the mosaic's floors, its
    // Doppler alone fused (the filter has no GLONASS clock offset), no carrier
    const gnss_raw::GnssSignalProfile& g = p.sig[GNSS_SYS_GLO];
    EXPECT_EQ(g.carrier_hz, 1602.0e6);
    EXPECT_EQ(g.cn0_min_pr, 25.0f);
    EXPECT_EQ(g.cn0_min_rr, 25.0f);
    EXPECT_EQ(g.cn0_min_cr, 99.0f);
    EXPECT_FALSE(g.pr_fused);
    // and its own receiver: the Doppler a carrier change over the epoch before,
    // in whole hertz; the code its own fit, unscaled; no 1PPS (no latency known)
    EXPECT_DOUBLE_EQ(p.rr_lag_s, 0.025);
    EXPECT_DOUBLE_EQ(p.doppler_step_hz, 1.0);
    EXPECT_DOUBLE_EQ(p.pr_corr_scale, 1.0);
    EXPECT_DOUBLE_EQ(p.pr_white_a, 0.026);
    EXPECT_DOUBLE_EQ(p.pr_white_b, 0.157);
    EXPECT_DOUBLE_EQ(p.epoch_latency_s, 0.0);
    EXPECT_DOUBLE_EQ(p.windup_k, 0.0);   // the antenna's: the image's safeguards set it
    // the image's safeguards: the mosaic's, its antenna's wind-up, and on the
    // pad the pseudoranges setting the position (the seed 100 m unsure, the
    // barometer not fused there)
    RawGnssShadow::Config px, mo;
    gnss_raw::applyPx1105rFlightSafeguards(px);
    gnss_raw::applyMosaicFlightSafeguards(mo);
    EXPECT_EQ(px.windup_k, 1.0);
    EXPECT_FALSE(px.baro_pad_fuse);
    EXPECT_TRUE(mo.baro_pad_fuse);
    EXPECT_EQ(px.ekf.p0_pos, 100.0);
    EXPECT_EQ(mo.ekf.p0_pos, 10.0);
    // and in a boost: its Dopplers' lag under thrust, more trust in them taken
    // at it, and the accelerometer's noise grown past 1 g; the mosaic's none
    EXPECT_EQ(px.ekf.rr_dyn_lag_s, 0.060);
    EXPECT_EQ(px.ekf.rr_dyn_lag_g0, 11.5);
    EXPECT_EQ(px.ekf.rr_dyn_lag_g1, 12.5);
    EXPECT_EQ(px.meas.rr_dyn_sigma, 0.25);
    EXPECT_EQ(px.ekf.a_noise_per_g, 0.005);
    EXPECT_EQ(mo.ekf.rr_dyn_lag_s, 0.0);
    EXPECT_EQ(mo.meas.rr_dyn_sigma, 0.5);
    EXPECT_EQ(mo.ekf.a_noise_per_g, 0.0);
    // and the gnss-sdr-dev image's descent and coast safeguards, the same
    // values; the mosaic's none of them
    RawGnssShadow::Config sd;
    gnss_raw::applySdrFlightSafeguards(sd);
    EXPECT_TRUE(px.dv_imu_free_off);
    EXPECT_EQ(px.vert_imu_free_release_s, 1.0);
    EXPECT_TRUE(px.ekf.gravity_wgs84);
    EXPECT_EQ(px.dv_imu_free_off, sd.dv_imu_free_off);
    EXPECT_EQ(px.vert_imu_free_release_s, sd.vert_imu_free_release_s);
    EXPECT_EQ(px.ekf.gravity_wgs84, sd.ekf.gravity_wgs84);
    EXPECT_FALSE(mo.dv_imu_free_off);
    EXPECT_EQ(mo.vert_imu_free_release_s, 0.0);
    EXPECT_FALSE(mo.ekf.gravity_wgs84);
    // one satellite steadily wrong: this receiver's and the PX100's alone
    EXPECT_TRUE(px.stuck_sat_guard);
    EXPECT_FALSE(mo.stuck_sat_guard);
    EXPECT_FALSE(sd.stuck_sat_guard);
    // and the let-in in the IMU-free descent asked of the other satellites
    EXPECT_EQ(px.ekf.rr_let_in_vote_s, 3.0);
    EXPECT_EQ(mo.ekf.rr_let_in_vote_s, 0.0);
    EXPECT_EQ(sd.ekf.rr_let_in_vote_s, 0.0);
    // #1767: the coast release is every receiver's, the mosaic's included
    EXPECT_EQ(mo.vert_coast_release_s, 1.0);
    // #1529: and the Earth's rotation
    EXPECT_TRUE(mo.ekf.earth_rate);
    EXPECT_TRUE(px.ekf.earth_rate);
    EXPECT_TRUE(sd.ekf.earth_rate);
    EXPECT_EQ(px.vert_coast_release_s, 1.0);
    EXPECT_EQ(sd.vert_coast_release_s, 1.0);
    // the change check's latch let go in the coast: the PX1105R's (and the PX100's, the same set) alone
    EXPECT_EQ(px.dv_coast_release_s, 1.0);
    EXPECT_EQ(mo.dv_coast_release_s, 0.0);
    EXPECT_EQ(sd.dv_coast_release_s, 0.0);
}

// The PX1105R's Doppler sigma as its profile gives it to the builder, on a settled lock with no stress: the
// mosaic's C/N0 model and its 1.5 for an unrounded frame's Dopplers (the e5weak images': RawEpoch::rr_unrounded),
// and the 1 Hz step's rounding joined to that for a stock frame's. At the middle of each bin of the profile's
// "12-10 static" (32 / 38 / 42 / 45 dB-Hz), where the measured robust sigma was 0.068 / 0.040 / 0.025 / 0.020 m/s:
// the unrounded sigma is 1.9-2.4 times that, the rounded one 2.7-4.5 times.
TEST(ReceiverProfile, ThePx1105rsDopplerSigmaTakesItsStepForARoundedFrameAlone)
{
    RawMeasBuilder::Config c;
    gnss_raw::applyReceiverProfile(gnss_raw::px1105rProfile(), c);
    EXPECT_EQ(c.doppler_step_hz, 1.0);
    EXPECT_EQ(c.rr_white_a, 0.01);     // the mosaic's fit, kept
    EXPECT_EQ(c.rr_white_b, 0.075);
    EXPECT_EQ(c.rr_scale, 1.5);
    struct Row
    {
        double cn0, unrounded_mps, rounded_mps;
    };
    const Row rows[] = {{32.0, 0.1596, 0.1797}, {38.0, 0.0810, 0.1156}, {42.0, 0.0525, 0.0977}, {45.0, 0.0385, 0.0910}};
    for (const Row& r : rows)
    {
        SCOPED_TRACE(r.cn0);
        float pr, corr, unrounded, rounded, unsaid;
        RawMeasBuilder::liteSigmas(c, r.cn0, 3600.0, GNSS_FREQ_L1_HZ, 0.0, pr, corr, unrounded, true);
        RawMeasBuilder::liteSigmas(c, r.cn0, 3600.0, GNSS_FREQ_L1_HZ, 0.0, pr, corr, rounded, false);
        RawMeasBuilder::liteSigmas(c, r.cn0, 3600.0, GNSS_FREQ_L1_HZ, 0.0, pr, corr, unsaid);
        EXPECT_NEAR(unrounded, r.unrounded_mps, 5e-4);
        EXPECT_NEAR(rounded, r.rounded_mps, 5e-4);
        EXPECT_EQ(unsaid, rounded);    // a caller that says nothing (a sim's epochs): the step as it is
    }
    // every other receiver's Doppler has no step: the mark changes nothing of theirs
    for (const gnss_raw::GnssReceiverProfile& q :
         {gnss_raw::lc86gProfile(), gnss_raw::mosaicG5Profile(), gnss_raw::sdrDevProfile()})
    {
        SCOPED_TRACE(q.name);
        RawMeasBuilder::Config o;
        gnss_raw::applyReceiverProfile(q, o);
        EXPECT_EQ(o.doppler_step_hz, 0.0);
        for (double cn0 : {25.0, 35.0, 45.0})
        {
            float pr, corr, unrounded, rounded;
            RawMeasBuilder::liteSigmas(o, cn0, 3600.0, GNSS_FREQ_L1_HZ, 0.0, pr, corr, unrounded, true);
            RawMeasBuilder::liteSigmas(o, cn0, 3600.0, GNSS_FREQ_L1_HZ, 0.0, pr, corr, rounded, false);
            EXPECT_EQ(unrounded, rounded);
        }
    }
}

TEST(ReceiverProfile, ThePhaseSigmaIsLogLinearInCn0)
{
    const GnssSignalProfile gps = gnss_raw::lc86gProfile().sig[GNSS_SYS_GPS];
    const GnssSignalProfile gal = gnss_raw::lc86gProfile().sig[GNSS_SYS_GAL];
    // the anchors
    EXPECT_NEAR(gnss_raw::phaseSigmaM(gps, 35.0f), 0.0045f, 1e-7f);
    EXPECT_NEAR(gnss_raw::phaseSigmaM(gps, 45.0f), 0.0014f, 1e-7f);
    EXPECT_NEAR(gnss_raw::phaseSigmaM(gal, 35.0f), 0.0024f, 1e-7f);
    EXPECT_NEAR(gnss_raw::phaseSigmaM(gal, 45.0f), 0.0011f, 1e-7f);
    // halfway in dB: the anchors' geometric mean
    EXPECT_NEAR(gnss_raw::phaseSigmaM(gps, 40.0f), std::sqrt(0.0045f * 0.0014f), 1e-7f);
    EXPECT_NEAR(gnss_raw::phaseSigmaM(gal, 40.0f), std::sqrt(0.0024f * 0.0011f), 1e-7f);
    // held above 45
    EXPECT_EQ(gnss_raw::phaseSigmaM(gps, 52.0f), 0.0014f);
    // extrapolated below 35, on the anchors' own slope -- GPS's close to
    // 1/sqrt(C/N0)'s (3.2 over 10 dB for its 3.16), so 5 dB down is about 10^(5/20) up
    EXPECT_NEAR(gnss_raw::phaseSigmaM(gps, 30.0f), 0.0045f * std::pow(0.0045f / 0.0014f, 0.5f), 1e-7f);
    EXPECT_NEAR(gnss_raw::phaseSigmaM(gps, 30.0f), 0.0045f * std::pow(10.0f, 0.25f), 1e-4f);
    // monotone
    float last = 1.0f;
    for (float c = 20.0f; c <= 50.0f; c += 0.5f)
    {
        const float s = gnss_raw::phaseSigmaM(gps, c);
        EXPECT_LE(s, last) << c;
        last = s;
    }
    // no anchors: no sigma
    EXPECT_EQ(gnss_raw::phaseSigmaM(GnssSignalProfile{}, 40.0f), 0.0f);
}

// ---- a receiver fused faster than 1 Hz (the mosaic-G5, fc/v9-raw-primary)

TEST(ReceiverProfile, TheLc86gFusesEveryEpochOnItsOwnCounts)
{
    // the LC86G's new numbers are what the filter flies without them: every
    // epoch fused, each safeguard on its count, its epoch ages the config's
    const GnssReceiverProfile p = gnss_raw::lc86gProfile();
    EXPECT_EQ(p.fuse_epoch_period_s, 0.0);
    EXPECT_EQ(p.pr_period_s, 0.0);
    EXPECT_EQ(p.sat_cap, 0);
    EXPECT_EQ(p.reject_persist_s, 0.0);
    EXPECT_EQ(p.level_min_dt_s, 0.0);
    EXPECT_EQ(p.heading_fit_period_s, 0.0);
    EXPECT_EQ(p.rr_dyn_window_s, 0.0);
    EXPECT_EQ(p.max_epoch_age_s, 0.6);
    EXPECT_EQ(p.epoch_job_max_s, 0.3);
    EXPECT_EQ(p.sat_cap_max, 0);                          // no cap governor
    EXPECT_EQ(p.epoch_slice_us, 2500.0);                  // main.cpp's slice on the M1 (it keeps its own)
    RawMeasBuilder::Config b;
    gnss_raw::applyReceiverProfile(p, b);
    EXPECT_EQ(b.epoch_period_s, 1.0);                     // its raw epochs' period
    RawGnssEKFParams e;
    e.reject_persist = 4;                                 // a bench's: no reject_persist_s, kept
    gnss_raw::applyReceiverProfile(p, e);
    EXPECT_EQ(e.reject_persist, 4);
    EXPECT_EQ(e.reject_persist_rr, -1);
    RawGnssShadow::Config s;
    gnss_raw::applyReceiverProfile(p, s);
    EXPECT_EQ(s.max_epoch_age_s, 0.6);
    EXPECT_EQ(s.epoch_job_max_s, 0.3);
    EXPECT_EQ(s.pr_period_s, 0.0);
    EXPECT_EQ(s.level.min_dt_s, 0.0);
}

TEST(ReceiverProfile, TheSdrDevV0Profile)
{
    // the gnss-sdr-dev board (ReceiverProfile.h sdrDevProfile): the mosaic's
    // shape, its own signals, rate and Doppler
    const GnssReceiverProfile p = gnss_raw::sdrDevProfile();
    const GnssReceiverProfile m = gnss_raw::mosaicG5Profile();
    EXPECT_STREQ(p.name, "gnss-sdr-dev");
    EXPECT_EQ(p.type, gnss_raw::kRxSdrDev);
    EXPECT_FALSE(p.measured);
    EXPECT_EQ(gnss_raw::profileFor(gnss_raw::kRxSdrDev).type, gnss_raw::kRxSdrDev);
    // BeiDou's B1C pilot on L1's carrier, every system on L1; the pilots flag
    // their half cycles; the mosaic's 25 dB-Hz floors (review, 2026-11-12);
    // BeiDou's pseudoranges fused, but only by an ephemeris that has its
    // B-CNAV1 rates (RTCM 1042 has no Adot for B1C's orbit: the board's 4001
    // sub-type 9 brings it) -- a rule no other receiver's profile has
    for (int k = 0; k < gnss_raw::kProfileSys; ++k)
    {
        SCOPED_TRACE(testing::Message() << "sys " << k);
        EXPECT_EQ(p.sig[k].carrier_hz, GNSS_FREQ_L1_HZ);
        EXPECT_EQ(p.sig[k].cn0_min_pr, 25.0f);
        EXPECT_EQ(p.sig[k].cn0_min_rr, 25.0f);
        EXPECT_EQ(p.sig[k].cn0_min_pr, m.sig[k].cn0_min_pr);
        EXPECT_EQ(p.sig[k].cn0_min_rr, m.sig[k].cn0_min_rr);
        EXPECT_TRUE(p.sig[k].pr_fused);
        EXPECT_EQ(p.sig[k].pr_needs_eph_rates, k == GNSS_SYS_BDS);
        EXPECT_TRUE(m.sig[k].pr_fused);   // the mosaic's (and every other profile's) fused, whatever its ephemeris
        for (const GnssReceiverProfile& o : {gnss_raw::lc86gProfile(), m, gnss_raw::px1105rProfile()})
        {
            EXPECT_FALSE(o.sig[k].pr_needs_eph_rates) << o.name;
            EXPECT_FALSE(o.sig_l5[k].pr_needs_eph_rates) << o.name;
        }
        EXPECT_FALSE(p.sig_l5[k].pr_needs_eph_rates);   // (its L5-band code is not fused at all)
    }
    EXPECT_FALSE(p.sig[GNSS_SYS_GAL].half_cycle_unflagged);
    EXPECT_FALSE(p.sig[GNSS_SYS_BDS].half_cycle_unflagged);
    // 100 Hz epochs fused at 10 Hz, the Doppler the tag's, no pairs (the grid
    // is ten epochs, not two)
    EXPECT_EQ(p.raw_epoch_period_s, 0.01);
    EXPECT_EQ(p.fuse_epoch_period_s, 0.1);
    EXPECT_EQ(p.rr_lag_s, 0.0);
    EXPECT_FALSE(gnss_raw::dopplerPairsFit(p));
    // its Doppler from the bench, quieter than the mosaic's v0; the mosaic's
    // flight margin, code model, clock and safeguards' counts
    EXPECT_EQ(p.rr_white_a, 0.03);
    EXPECT_EQ(p.rr_white_b, 0.03);
    EXPECT_LT(p.rr_white_a * p.rr_white_a + p.rr_white_b * p.rr_white_b,
              m.rr_white_a * m.rr_white_a + m.rr_white_b * m.rr_white_b);
    EXPECT_EQ(p.rr_scale, m.rr_scale);
    EXPECT_EQ(p.pr_white_a, m.pr_white_a);
    EXPECT_EQ(p.pr_period_s, m.pr_period_s);
    EXPECT_EQ(p.clk_drift_psd, m.clk_drift_psd);
    EXPECT_EQ(p.clock_step_m, m.clock_step_m);   // its steps go back in before the filter (SdrRawEpoch.h)
    EXPECT_EQ(p.sat_cap, m.sat_cap);
    EXPECT_EQ(p.cr_mode, gnss_raw::kCarrierOff);
    // its L5 band (GPS L5, Galileo E5a, BeiDou B2a), for the Dopplers its
    // epoch reader hands over only where asked (SdrRawEpoch.h l5_rates): the
    // L1 band's floor on the Doppler, the code read and never fused, no
    // carrier, and each L5-band Doppler 8 ms behind its L1-band one (the
    // 2026-12-13 flight's coast). The mosaic's has none of these
    for (int k = GNSS_SYS_GPS; k <= GNSS_SYS_BDS; ++k)
    {
        SCOPED_TRACE(testing::Message() << "L5 sys " << k);
        EXPECT_EQ(p.sig_l5[k].carrier_hz, GNSS_FREQ_L5_HZ);
        EXPECT_EQ(p.sig_l5[k].cn0_min_rr, p.sig[k].cn0_min_rr);
        EXPECT_EQ(p.sig_l5[k].cn0_min_pr, 25.0f);
        EXPECT_FALSE(p.sig_l5[k].pr_fused);
        EXPECT_EQ(p.sig_l5[k].cn0_min_cr, 99.0f);
        EXPECT_EQ(m.sig_l5[k].cn0_min_rr, 0.0f);
    }
    EXPECT_EQ(p.rr_lag_l5_s, 0.008);
    EXPECT_EQ(m.rr_lag_l5_s, 0.0);
}

TEST(ReceiverProfile, TheSdrImagesFlightProfileAndItsDopplerMeans)
{
    // the V10's gnss-sdr-dev image (ReceiverProfileApply.h): the mosaic's
    // 10/24 set with the Doppler means; their window the fused period over
    // the board's, their lag its middle
    GnssReceiverProfile p = gnss_raw::sdrDevProfile();
    EXPECT_FALSE(p.rr_pair_avg);
    EXPECT_EQ(p.rr_pair_max_diff_mps, 5.0);     // 500 m/s^2 over the board's 10 ms
    EXPECT_EQ(gnss_raw::sdrDopplerMeanEpochs(p), 0);   // off in the profile
    EXPECT_EQ(gnss_raw::sdrDopplerMeanLag(p), 0.0);
    gnss_raw::applySdrFlightProfile(p);
    GnssReceiverProfile m = gnss_raw::mosaicG5Profile();
    gnss_raw::applyMosaicFlightProfile(m);
    EXPECT_EQ(p.build_lite, m.build_lite);
    EXPECT_EQ(p.share_los, m.share_los);
    EXPECT_EQ(p.rr_float, m.rr_float);
    EXPECT_EQ(p.rr_pair_avg, m.rr_pair_avg);
    EXPECT_EQ(p.sat_cap, 16);
    EXPECT_EQ(p.sat_cap_max, 0);
    // and the troposphere's rate off each Doppler, which the mosaic's image does not fly
    EXPECT_FALSE(gnss_raw::sdrDevProfile().rr_tropo_rate);
    EXPECT_TRUE(p.rr_tropo_rate);
    EXPECT_FALSE(m.rr_tropo_rate);
    // and the board's output delay (the rig's calibration, 2026-11-13): the
    // transport and the Dopplers' lag, which the mosaic's 1PPS has neither of
    EXPECT_EQ(gnss_raw::sdrDevProfile().epoch_latency_s, 0.0);
    EXPECT_EQ(p.epoch_latency_s, 0.005);
    EXPECT_DOUBLE_EQ(gnss_raw::kSdrEpochLatencyS - gnss_raw::kSdrTransportS, 0.0025);
    EXPECT_EQ(m.epoch_latency_s, 0.0);
    {
        RawGnssShadow::Config sc;
        gnss_raw::applyReceiverProfile(p, sc);
        EXPECT_EQ(sc.epoch_latency_s, 0.005);
    }
    {
        RawMeasBuilder::Config bc;
        EXPECT_FALSE(bc.tropo_rate);                      // the builder's default
        gnss_raw::applyReceiverProfile(p, bc);
        EXPECT_TRUE(bc.tropo_rate);
        RawMeasBuilder::Config mbc;
        gnss_raw::applyReceiverProfile(m, mbc);
        EXPECT_FALSE(mbc.tropo_rate);
    }
    EXPECT_EQ(gnss_raw::sdrDopplerMeanEpochs(p), 10);
    EXPECT_NEAR(gnss_raw::sdrDopplerMeanLag(p), 0.045, 1e-12);
    // the fused rate raised to 20 Hz: five epochs, 20 ms back; to 100 Hz: none
    p.fuse_epoch_period_s = 0.05;
    EXPECT_EQ(gnss_raw::sdrDopplerMeanEpochs(p), 5);
    EXPECT_NEAR(gnss_raw::sdrDopplerMeanLag(p), 0.02, 1e-12);
    p.fuse_epoch_period_s = 0.01;
    EXPECT_EQ(gnss_raw::sdrDopplerMeanEpochs(p), 0);
    // into the filter's config, after applyReceiverProfile (whose pair lag is
    // the mosaic's two-epoch one: 0 here, the grid not two of the board's)
    p.fuse_epoch_period_s = 0.1;
    RawGnssShadow::Config c;
    gnss_raw::applyReceiverProfile(p, c);
    EXPECT_EQ(c.ekf.rr_pair_lag_s, 0.0);
    gnss_raw::applySdrDopplerMeans(p, c);
    EXPECT_NEAR(c.ekf.rr_pair_lag_s, 0.045, 1e-12);
    // and the mosaic's pair lag is untouched by any of it
    RawGnssShadow::Config mc;
    gnss_raw::applyReceiverProfile(m, mc);
    EXPECT_EQ(mc.ekf.rr_pair_lag_s, 0.025);
}

TEST(ReceiverProfile, TheSdrImagesSafeguardsAreTheMosaicsLessTheWindupAndTheChangeCheckInTheImuFreeDescentWithGravity)
{
    // applySdrFlightSafeguards: the mosaic image's set, with no carrier
    // wind-up taken off and the change check standing down in the IMU-free
    // descent (the RF rig's hil1, 2026-11-12); the mosaic's own unchanged
    RawGnssShadow::Config s, m, d;
    gnss_raw::applySdrFlightSafeguards(s);
    gnss_raw::applyMosaicFlightSafeguards(m);
    EXPECT_FALSE(d.dv_imu_free_off);       // off unless an image sets it
    EXPECT_FALSE(m.dv_imu_free_off);       // the mosaic image: as before
    EXPECT_TRUE(s.dv_imu_free_off);
    EXPECT_FALSE(d.stuck_sat_guard);       // the PX1105R's and the PX100's alone (applyPx1105rFlightSafeguards)
    EXPECT_FALSE(m.stuck_sat_guard);
    EXPECT_FALSE(s.stuck_sat_guard);
    EXPECT_EQ(d.ekf.rr_let_in_vote_s, 0.0);
    EXPECT_EQ(m.ekf.rr_let_in_vote_s, 0.0);
    EXPECT_EQ(s.ekf.rr_let_in_vote_s, 0.0);
    EXPECT_EQ(m.windup_k, 0.99);
    EXPECT_EQ(s.windup_k, 0.0);
    // the Earth's rotation, every image's (#1529); off unless an image sets it
    EXPECT_FALSE(d.ekf.earth_rate);
    EXPECT_TRUE(m.ekf.earth_rate);
    EXPECT_TRUE(s.ekf.earth_rate);
    // and WGS84 normal gravity, which the mosaic's and the Beetle's do not fly
    EXPECT_FALSE(d.ekf.gravity_wgs84);
    EXPECT_FALSE(m.ekf.gravity_wgs84);
    EXPECT_TRUE(s.ekf.gravity_wgs84);
    // and the vertical check's latch let go in the IMU-free descent (1 s), which they do not fly either
    EXPECT_EQ(d.vert_imu_free_release_s, 0.0);
    EXPECT_EQ(m.vert_imu_free_release_s, 0.0);
    EXPECT_EQ(s.vert_imu_free_release_s, 1.0);
    // #1767: but the coast release past the boost is both's (and off unless an image sets it)
    EXPECT_EQ(d.vert_coast_release_s, 0.0);
    EXPECT_EQ(m.vert_coast_release_s, 1.0);
    EXPECT_EQ(s.vert_coast_release_s, m.vert_coast_release_s);
    // everything else the mosaic's
    s.dv_imu_free_off = m.dv_imu_free_off;
    s.windup_k = m.windup_k;
    s.ekf.gravity_wgs84 = m.ekf.gravity_wgs84;
    s.vert_imu_free_release_s = m.vert_imu_free_release_s;
    EXPECT_EQ(s.dv_check, m.dv_check);
    EXPECT_EQ(s.dv_latch_k, m.dv_latch_k);
    EXPECT_EQ(s.dv_window_s, m.dv_window_s);
    EXPECT_EQ(s.dv_window_restart, m.dv_window_restart);
    EXPECT_EQ(s.ekf.hdg_obs_mode, m.ekf.hdg_obs_mode);
    EXPECT_EQ(s.rot_lever_axial_m, m.rot_lever_axial_m);
    EXPECT_EQ(s.ekf.att_exact, m.ekf.att_exact);
    EXPECT_EQ(s.dv_lever_mode, m.dv_lever_mode);
}

TEST(ReceiverProfile, TheMosaicG5V0Profile)
{
    // every number of v0 (ReceiverProfile.h: each one's run beside it)
    const GnssReceiverProfile p = gnss_raw::mosaicG5Profile();
    EXPECT_STREQ(p.name, "mosaic-G5");
    EXPECT_EQ(p.type, gnss_raw::kRxMosaicG5);
    EXPECT_FALSE(p.measured);                             // not in flight
    EXPECT_EQ(gnss_raw::profileFor(gnss_raw::kRxMosaicG5).type, gnss_raw::kRxMosaicG5);
    // signals: L1 C/A, E1, B1I (and QZSS as GPS), the code and Doppler floored
    // at 25 dB-Hz; the carrier's as the LC86G's (off)
    const GnssReceiverProfile lc = gnss_raw::lc86gProfile();
    const double hz[gnss_raw::kProfileSys] = {GNSS_FREQ_L1_HZ, GNSS_FREQ_L1_HZ, 1561.098e6, GNSS_FREQ_L1_HZ,
                                              GNSS_FREQ_L1_HZ};   // GLONASS: the default, no mosaic GLONASS
    for (int k = 0; k < gnss_raw::kProfileSys; ++k)
    {
        SCOPED_TRACE(testing::Message() << "sys " << k);
        EXPECT_EQ(p.sig[k].carrier_hz, hz[k]);
        EXPECT_EQ(p.sig[k].cn0_min_pr, 25.0f);
        EXPECT_EQ(p.sig[k].cn0_min_rr, 25.0f);
        EXPECT_EQ(p.sig[k].cn0_min_cr, lc.sig[k].cn0_min_cr);
        EXPECT_EQ(p.sig[k].phase_sigma35_m, lc.sig[k].phase_sigma35_m);
        EXPECT_EQ(p.sig[k].phase_sigma45_m, lc.sig[k].phase_sigma45_m);
        EXPECT_EQ(p.sig[k].half_cycle_unflagged, lc.sig[k].half_cycle_unflagged);
    }
    // timing
    EXPECT_EQ(p.rr_lag_s, 0.0);
    EXPECT_EQ(p.epoch_latency_s, 0.0);
    EXPECT_EQ(p.raw_epoch_period_s, 0.05);
    EXPECT_EQ(p.fuse_epoch_period_s, 0.1);
    // the code
    EXPECT_EQ(p.pr_white_a, 0.10);
    EXPECT_EQ(p.pr_white_b, 0.30);
    EXPECT_EQ(p.pr_corr_a, 1.94);
    EXPECT_EQ(p.pr_corr_b, 3.5);
    EXPECT_EQ(p.pr_corr_scale, 0.5);
    EXPECT_EQ(p.pr_tau_s, 15.0);
    EXPECT_EQ(p.pr_period_s, 1.0);
    // a whole number of fused epochs: the code on the same epoch of each second
    EXPECT_EQ(std::llround(p.pr_period_s * 1000.0) % std::llround(p.fuse_epoch_period_s * 1000.0), 0);
    // the Doppler
    EXPECT_EQ(p.rr_white_a, 0.01);
    EXPECT_EQ(p.rr_white_b, 0.075);
    EXPECT_EQ(p.rr_scale, 1.5);
    EXPECT_EQ(p.rr_tau_s, 0.0);
    EXPECT_EQ(p.doppler_step_hz, 0.0);
    EXPECT_EQ(p.rr_dyn_sigma, 0.5);
    EXPECT_EQ(p.rr_dyn_window_s, 1.0);
    EXPECT_EQ(p.rr_relock_sigma, 3.0);
    // a relock
    EXPECT_EQ(p.relock_sigma_m, 40.0);
    EXPECT_EQ(p.relock_tau_s, 10.0);
    EXPECT_EQ(p.relock_gap_s, 0.5);
    // the clock: the LC86G's, its drift's walk 100
    EXPECT_EQ(p.clk_bias_psd, 0.009);
    EXPECT_EQ(p.clk_drift_psd, 100.0);
    EXPECT_EQ(p.isb_psd, 1.0e-4);
    EXPECT_EQ(p.clock_step_m, 1000.0);
    EXPECT_EQ(p.clock_step_spread_m, 200.0);
    EXPECT_EQ(p.drift_step_mps, 10.0);
    EXPECT_EQ(p.drift_step_spread_mps, 2.0);
    EXPECT_EQ(p.p0_clk_bias, 30.0);
    EXPECT_EQ(p.p0_clk_drift, 5.0);
    EXPECT_EQ(p.p0_isb, 30.0);
    // the carrier off (the rest of it the LC86G's)
    EXPECT_EQ(p.cr_mode, gnss_raw::kCarrierOff);
    EXPECT_EQ(p.cr_min_lock_ms, lc.cr_min_lock_ms);
    EXPECT_EQ(p.cr_max_interval_s, lc.cr_max_interval_s);
    EXPECT_EQ(p.cr_sigma_floor_mps, lc.cr_sigma_floor_mps);
    EXPECT_EQ(p.cr_sigma_per_rev_s, lc.cr_sigma_per_rev_s);
    EXPECT_EQ(p.cr_common_sigma_mps, lc.cr_common_sigma_mps);
    EXPECT_EQ(p.cr_screen_k, lc.cr_screen_k);
    EXPECT_EQ(p.cr_screen_floor_mps, lc.cr_screen_floor_mps);
    EXPECT_EQ(p.cr_half_cycle, lc.cr_half_cycle);
    // the limits
    EXPECT_EQ(p.sat_cap, 16);
    EXPECT_EQ(p.sat_cap_max, 0);                          // the cap fixed: the governor is a bench's
    EXPECT_EQ(p.epoch_slice_us, 2500.0);                  // the slice main.cpp set before the profile had it
    EXPECT_EQ(p.reject_persist_s, 3.0);
    EXPECT_EQ(p.max_epoch_age_s, 0.3);
    EXPECT_EQ(p.epoch_job_max_s, 0.2);
    EXPECT_EQ(p.level_min_dt_s, 0.95);
    EXPECT_EQ(p.heading_fit_period_s, 1.0);
    // the cheaper epoch build: off (a bench image's TR_BENCH_RAW_BUILD_LITE)
    EXPECT_FALSE(p.build_lite);

    // applied: the builder's epochs the fused grid's apart, no carrier, the
    // full build
    RawMeasBuilder::Config b;
    gnss_raw::applyReceiverProfile(p, b);
    EXPECT_EQ(b.epoch_period_s, 0.1);
    EXPECT_FALSE(b.carrier);
    EXPECT_FALSE(b.lite);
    EXPECT_EQ(b.atmo_period_s, 0.0);
    // ... and with build_lite, the atmosphere once in each period the code is
    // fused in
    GnssReceiverProfile pl = p;
    pl.build_lite = true;
    RawMeasBuilder::Config bl;
    gnss_raw::applyReceiverProfile(pl, bl);
    EXPECT_TRUE(bl.lite);
    EXPECT_EQ(bl.atmo_period_s, 1.0);
    EXPECT_EQ(bl.lite_solves, 4);         // after a gap, four orbit solves an epoch (RawMeasBuilder.h)
    EXPECT_EQ(b.relock_gap_s, 0.5);
    EXPECT_EQ(b.rr_tau_s, 0.0);
    // the EKF's: the Beetle's 3 s of refusals, the Doppler's 30 epochs at 10
    // Hz, the pseudorange's 3 at its 1 Hz
    RawGnssEKFParams e;
    gnss_raw::applyReceiverProfile(p, e);
    EXPECT_EQ(e.reject_persist, 3);
    EXPECT_EQ(e.reject_persist_rr, 30);
    EXPECT_EQ(e.rr_lag_s, 0.0);
    EXPECT_EQ(e.cr_mode, gnss_raw::kCarrierOff);
    EXPECT_FALSE(e.att_gnss_off);                         // the harness's switch, never a profile's
    EXPECT_FALSE(e.att_exact);                            // the flight image's (applyMosaicFlightSafeguards)
    // the shadow's
    RawGnssShadow::Config s;
    gnss_raw::applyReceiverProfile(p, s);
    // the carrier wind-up: off in the profile, which every build with the mosaic driver takes (k is the antenna's:
    // the mosaic-only flight image sets 0.99 with its safeguards)
    EXPECT_EQ(p.windup_k, 0.0);
    EXPECT_FALSE(p.windup_monitor);
    EXPECT_EQ(s.windup_k, 0.0);
    EXPECT_FALSE(s.windup_monitor);
    EXPECT_EQ(s.epoch_latency_s, 0.0);
    EXPECT_EQ(s.max_epoch_age_s, 0.3);
    EXPECT_EQ(s.epoch_job_max_s, 0.2);
    EXPECT_EQ(s.pr_period_s, 1.0);
    EXPECT_EQ(s.rr_dyn_window_s, 1.0);
    EXPECT_EQ(s.heading_fit_period_s, 1.0);
    EXPECT_EQ(s.sat_cap, 16);
    EXPECT_EQ(s.sat_cap_max, 0);
    EXPECT_EQ(s.epoch_slice_us, 0.0);                     // the slice is main.cpp's to take, not the apply's
    EXPECT_EQ(s.level.min_dt_s, 0.95);
    EXPECT_EQ(s.meas.epoch_period_s, 0.1);
    EXPECT_EQ(s.ekf.reject_persist_rr, 30);
    // what main.cpp sets on the mosaic build, not the profile
    EXPECT_FALSE(s.level_on_fused_epochs);
    EXPECT_EQ(s.restore_pos_sigma_m, 0.0);
    EXPECT_FALSE(s.restore_seed_bias);
}

TEST(ReceiverProfile, TheDopplersInPairsMoveTheLagOnlyWhereSet)
{
    // off in every profile; the Doppler's lag is the profile's own
    const GnssReceiverProfile m = gnss_raw::mosaicG5Profile();
    EXPECT_FALSE(m.rr_pair_avg);
    EXPECT_EQ(m.rr_pair_max_diff_mps, 15.0);
    EXPECT_FALSE(gnss_raw::lc86gProfile().rr_pair_avg);
    EXPECT_FALSE(gnss_raw::genericProfile().rr_pair_avg);
    gnss_raw::RawGnssEKFParams e;
    applyReceiverProfile(m, e);
    EXPECT_EQ(e.rr_lag_s, 0.0);
    EXPECT_EQ(e.rr_pair_lag_s, 0.0);
    // the mosaic's grid is two of its epochs: on, an epoch in pairs at the pairs' middle, 25 ms before the
    // epoch; one as it came keeps the profile's own lag
    EXPECT_TRUE(gnss_raw::dopplerPairsFit(m));
    GnssReceiverProfile on = m;
    on.rr_pair_avg = true;
    applyReceiverProfile(on, e);
    EXPECT_EQ(e.rr_lag_s, 0.0);
    EXPECT_DOUBLE_EQ(e.rr_pair_lag_s, 0.025);
    // on top of a receiver's own lag
    on.rr_lag_s = 0.004;
    applyReceiverProfile(on, e);
    EXPECT_EQ(e.rr_lag_s, 0.004);
    EXPECT_DOUBLE_EQ(e.rr_pair_lag_s, 0.025);
    // every epoch fused (20 Hz), or a 5 Hz grid: no epoch between to pair with, no pair lag
    for (double fuse : {0.05, 0.2, 0.0})
    {
        GnssReceiverProfile g = m;
        g.rr_pair_avg = true;
        g.fuse_epoch_period_s = fuse;
        EXPECT_FALSE(gnss_raw::dopplerPairsFit(g)) << fuse;
        applyReceiverProfile(g, e);
        EXPECT_EQ(e.rr_lag_s, 0.0) << fuse;
        EXPECT_EQ(e.rr_pair_lag_s, 0.0) << fuse;
    }
    // the LC86G (one epoch a second, every one fused) never pairs
    GnssReceiverProfile lc = gnss_raw::lc86gProfile();
    lc.rr_pair_avg = true;
    EXPECT_FALSE(gnss_raw::dopplerPairsFit(lc));
    applyReceiverProfile(lc, e);
    EXPECT_EQ(e.rr_lag_s, 0.0555);
    EXPECT_EQ(e.rr_pair_lag_s, 0.0);
}

TEST(ReceiverProfile, ARefusalsLetInIsKeptInTime)
{
    // reject_persist_s in each kind's fused epochs: the Doppler every fused
    // epoch, the pseudorange on its own period; at least one, at most what
    // the EKF's per-satellite count reaches
    GnssReceiverProfile p = gnss_raw::mosaicG5Profile();
    RawGnssEKFParams e;
    p.fuse_epoch_period_s = 0.05;                         // all 20 Hz
    gnss_raw::applyReceiverProfile(p, e);
    EXPECT_EQ(e.reject_persist_rr, 60);
    EXPECT_EQ(e.reject_persist, 3);
    p.fuse_epoch_period_s = 0.2;                          // the ladder's 5 Hz
    p.pr_period_s = 0.0;                                  //   the code every epoch too
    gnss_raw::applyReceiverProfile(p, e);
    EXPECT_EQ(e.reject_persist_rr, 15);
    EXPECT_EQ(e.reject_persist, 15);
    p.fuse_epoch_period_s = 0.0;                          // the raw epochs' own period
    gnss_raw::applyReceiverProfile(p, e);
    EXPECT_EQ(e.reject_persist_rr, 60);
    p.reject_persist_s = 30.0;                            // past the count's 255
    gnss_raw::applyReceiverProfile(p, e);
    EXPECT_EQ(e.reject_persist_rr, 255);
    p.reject_persist_s = 0.01;
    gnss_raw::applyReceiverProfile(p, e);
    EXPECT_EQ(e.reject_persist_rr, 1);
}

// The flight safeguards' fields (applyMosaicFlightSafeguards sets these and
// nothing else): r takes each from b.
void takeFlightSafeguards(RawGnssShadow::Config& r, const RawGnssShadow::Config& b)
{
    r.vert_coast_release_s = b.vert_coast_release_s;   // #1767
    r.ekf.earth_rate = b.ekf.earth_rate;               // #1529
    r.dv_check = b.dv_check;
    r.dv_window_s = b.dv_window_s;
    r.dv_window_restart = b.dv_window_restart;
    r.dv_att_allow_deg = b.dv_att_allow_deg;
    r.dv_epoch_k = b.dv_epoch_k;
    r.dv_latch_k = b.dv_latch_k;
    r.dv_ground = b.dv_ground;
    r.dv_sat_k = b.dv_sat_k;
    r.dv_floor_mps = b.dv_floor_mps;
    r.dv_sigma_per_g = b.dv_sigma_per_g;
    r.dv_scale_allow = b.dv_scale_allow;
    r.dv_bias_allow_mps2 = b.dv_bias_allow_mps2;
    r.dv_lever_allow_m = b.dv_lever_allow_m;
    r.dv_hold_s = b.dv_hold_s;
    r.dv_epoch_hold_s = b.dv_epoch_hold_s;
    r.dv_deweight = b.dv_deweight;
    r.dv_noise_tau_s = b.dv_noise_tau_s;
    r.dv_hold_all_frac = b.dv_hold_all_frac;
    r.dv_hdg_unset_deg = b.dv_hdg_unset_deg;
    r.ekf.hdg_obs_mode = b.ekf.hdg_obs_mode;
    r.ekf.hdg_obs_fh_mps2 = b.ekf.hdg_obs_fh_mps2;
    r.ekf.hdg_obs_tau_s = b.ekf.hdg_obs_tau_s;
    r.ekf.hdg_obs_open_g = b.ekf.hdg_obs_open_g;
    r.ekf.hdg_obs_open_hold_s = b.ekf.hdg_obs_open_hold_s;
    r.ekf.hdg_obs_floor = b.ekf.hdg_obs_floor;
    r.heading_obs_scope = b.heading_obs_scope;
    r.rot_lever_axial_m = b.rot_lever_axial_m;
    r.rot_lever_radial_m = b.rot_lever_radial_m;
    r.rot_lever_min_rps = b.rot_lever_min_rps;
    r.rot_after_apogee = b.rot_after_apogee;
    r.att_hold_rate_rps = b.att_hold_rate_rps;
    r.att_hold_s = b.att_hold_s;
    r.rot_skip_rate_rps = b.rot_skip_rate_rps;
    r.rot_skip_s = b.rot_skip_s;
    r.antenna_sigma_axial_m = b.antenna_sigma_axial_m;
    r.antenna_sigma_radial_m = b.antenna_sigma_radial_m;
    r.antenna_min_rps = b.antenna_min_rps;
    r.antenna_att_mode = b.antenna_att_mode;
    r.ekf.att_exact = b.ekf.att_exact;
    r.dv_lever_mode = b.dv_lever_mode;
    r.dv_lever_radial_m = b.dv_lever_radial_m;
    r.windup_k = b.windup_k;
}

TEST(ReceiverProfile, TheMosaicFlightSafeguards)
{
    // gnss_raw::applyMosaicFlightSafeguards: every value the mosaic-only image
    // flies its safeguards at, from one place (main.cpp's startRawShadow
    // under TR_RAW_NAV_MOSAIC, and tools/raw_replay's --receiver mosaic)
    static_assert(std::is_trivially_copyable<RawGnssShadow::Config>::value,
                  "the byte comparison below copies the config whole");
    RawGnssShadow::Config base;
    gnss_raw::applyReceiverProfile(gnss_raw::mosaicG5Profile(), base);
    RawGnssShadow::Config c;
    std::memcpy(&c, &base, sizeof(c));
    gnss_raw::applyMosaicFlightSafeguards(c);
    // the Doppler change check: acting, in flight only, a 1 s window, the
    // epoch at 4 sigmas with a 10 deg attitude allowance, the latch at 5; the
    // rest at the check's own defaults (dv_lever_allow_m a bound, not the
    // antenna's offset)
    EXPECT_EQ(c.dv_check, RawGnssShadow::kDvAct);
    EXPECT_EQ(c.dv_window_s, 1.0);
    EXPECT_TRUE(c.dv_window_restart);   // a failed epoch's step left to the latch
    EXPECT_EQ(c.dv_att_allow_deg, 10.0);
    EXPECT_EQ(c.dv_epoch_k, 4.0);
    EXPECT_EQ(c.dv_latch_k, 5.0);
    EXPECT_FALSE(c.dv_ground);
    EXPECT_FALSE(c.dv_imu_free_off);   // the gnss-sdr-dev image's own (applySdrFlightSafeguards)
    EXPECT_EQ(c.dv_sat_k, 5.0);
    EXPECT_EQ(c.dv_floor_mps, 0.03);
    EXPECT_EQ(c.dv_sigma_per_g, 0.1);
    EXPECT_EQ(c.dv_scale_allow, 0.01);
    EXPECT_EQ(c.dv_bias_allow_mps2, 0.1);
    EXPECT_EQ(c.dv_lever_allow_m, 0.3);
    EXPECT_EQ(c.dv_hold_s, 1.0);
    EXPECT_EQ(c.dv_epoch_hold_s, 0.5);
    EXPECT_FALSE(c.dv_deweight);
    EXPECT_EQ(c.dv_noise_tau_s, 0.0);
    EXPECT_EQ(c.dv_hold_all_frac, 0.5);
    // and after a launch with no magnetometer heading, any heading about the
    // vertical (the start's guess can be any distance off)
    EXPECT_EQ(c.dv_hdg_unset_deg, 180.0);
    // GNSS's heading gain by its observability: the rows' heading part
    // scaled by the 1 s mean horizontal specific force over 5 m/s^2, open past
    // 2 g within 0.2 s, no floor, everywhere (the pad included)
    EXPECT_EQ(c.ekf.hdg_obs_mode, gnss_raw::kHdgObsForce);
    EXPECT_EQ(c.ekf.hdg_obs_fh_mps2, 5.0);
    EXPECT_EQ(c.ekf.hdg_obs_tau_s, 1.0);
    EXPECT_EQ(c.ekf.hdg_obs_open_g, 2.0);
    EXPECT_EQ(c.ekf.hdg_obs_open_hold_s, 0.2);
    EXPECT_EQ(c.ekf.hdg_obs_floor, 0.0);
    EXPECT_EQ(c.heading_obs_scope, RawGnssShadow::kObsEverywhere);
    // the turning body: each Doppler allowed what an antenna up to 0.3 m along
    // the nose and 0.03 m across it could move, from 2 rad/s across the nose,
    // at any time (motor ejection can snatch before the call); no hold, no skip
    EXPECT_EQ(c.rot_lever_axial_m, 0.30);
    EXPECT_EQ(c.rot_lever_radial_m, 0.03);
    EXPECT_EQ(c.rot_lever_min_rps, 2.0);
    EXPECT_FALSE(c.rot_after_apogee);
    EXPECT_EQ(c.att_hold_rate_rps, 0.0);
    EXPECT_EQ(c.att_hold_s, 0.0);
    EXPECT_EQ(c.rot_skip_rate_rps, 0.0);
    EXPECT_EQ(c.rot_skip_s, 0.0);
    // where the owner measured the antenna (applyAntennaOffset): 5 cm along
    // the nose and 2 cm across it, from any rate, its roll observed
    EXPECT_EQ(c.antenna_sigma_axial_m, 0.05);
    EXPECT_EQ(c.antenna_sigma_radial_m, 0.02);
    EXPECT_EQ(c.antenna_min_rps, 0.0);
    EXPECT_EQ(c.antenna_att_mode, gnss_raw::kLeverAttObserve);
    EXPECT_FALSE(c.ekf.lever_on);                  // unknown until applyAntennaOffset
    // the spinning body (the high-roll port): the exact attitude transition, the change check's lever on the nose's
    // own turn with no radial bound, the Goblin's helix's wind-up (0.99) taken off each Doppler; Wu's whole rate and
    // the monitor off
    EXPECT_TRUE(c.ekf.att_exact);
    EXPECT_EQ(c.dv_lever_mode, 1);
    EXPECT_EQ(c.dv_lever_radial_m, 0.0);
    EXPECT_EQ(c.windup_k, 0.99);
    EXPECT_FALSE(c.windup_geom);
    EXPECT_FALSE(c.windup_monitor);
    // the vertical check's coast release past the boost (1 s, #1767), not the
    // IMU-free descent's (the gnss-sdr-dev's and the PX1105R's own)
    EXPECT_EQ(c.vert_coast_release_s, 1.0);
    EXPECT_EQ(c.vert_imu_free_release_s, 0.0);
    // and nothing else: the profile's settings, the builder's, the EKF's, the
    // vertical check (20 m/s), the boost screen and the heading gate as they
    // were, byte for byte once the safeguards' own fields are put back
    RawGnssShadow::Config back;
    std::memcpy(&back, &c, sizeof(back));
    takeFlightSafeguards(back, base);
    EXPECT_EQ(0, std::memcmp(&back, &base, sizeof(back)));
    EXPECT_EQ(c.vert_check_mps, 20.0);
    EXPECT_EQ(c.heading_gate, RawGnssShadow::kGateFullLaunch);
    expectSameShadowSettings(back, base);          // the profile's own (its wind-up k is the safeguards' here)

    // The Beetle's: its defaults and the LC86G's profile keep them all off
    // (main.cpp never calls the function on M1)
    RawGnssShadow::Config m1;
    gnss_raw::applyReceiverProfile(gnss_raw::lc86gProfile(), m1);
    for (const RawGnssShadow::Config* d : {&m1, &base})
    {
        EXPECT_EQ(d->dv_check, RawGnssShadow::kDvOff);
        EXPECT_EQ(d->dv_hdg_unset_deg, 0.0);
        EXPECT_EQ(d->ekf.hdg_obs_mode, gnss_raw::kHdgObsOff);
        EXPECT_EQ(d->rot_lever_axial_m, 0.0);
        EXPECT_EQ(d->rot_lever_radial_m, 0.0);
        EXPECT_EQ(d->rot_lever_min_rps, 0.0);
        EXPECT_EQ(d->att_hold_rate_rps, 0.0);
        EXPECT_EQ(d->rot_skip_rate_rps, 0.0);
        EXPECT_FALSE(d->ekf.att_exact);
        EXPECT_EQ(d->dv_lever_mode, 0);
        EXPECT_EQ(d->windup_k, 0.0);
    }
    const RawGnssEKFParams params;
    EXPECT_EQ(params.hdg_obs_mode, gnss_raw::kHdgObsOff);
}

// The bench integration's four switches (exp/v9-moredata-bench) in one
// mosaic profile -- the cheaper build (build_lite), the shared geometry with
// the Doppler in float (share_los, rr_float), the Dopplers in pairs
// (rr_pair_avg) and the cap governor's ceiling (sat_cap_max) -- under the
// image's flight safeguards, the high-roll port's among them. Each sets only
// its own fields: applied over the profile with none, with those fields put
// back, the config is the none's byte for byte, alone or all four at once;
// and all four at once set what each sets alone. The safeguards go on top of
// all four as of none. The slice (epoch_slice_us) is main.cpp's to take, not
// applyReceiverProfile's: none of them moves it.
TEST(ReceiverProfile, TheFourBenchSwitchesEachSetTheirOwnFieldsAlongsideTheSafeguards)
{
    static_assert(std::is_trivially_copyable<RawGnssShadow::Config>::value,
                  "the byte comparison below copies the config whole");
    const GnssReceiverProfile none = gnss_raw::mosaicG5Profile();
    EXPECT_FALSE(none.build_lite);
    EXPECT_FALSE(none.share_los);
    EXPECT_FALSE(none.rr_float);
    EXPECT_FALSE(none.rr_pair_avg);
    EXPECT_EQ(none.sat_cap_max, 0);
    RawGnssShadow::Config c0;
    gnss_raw::applyReceiverProfile(none, c0);
    gnss_raw::applyMosaicFlightSafeguards(c0);
    enum
    {
        kLite = 1,
        kLos = 2,
        kPairs = 4,
        kGov = 8
    };
    // each switch's fields, put back to the none's
    auto putBack = [&](RawGnssShadow::Config& c) {
        c.meas.lite = c0.meas.lite;
        c.meas.atmo_period_s = c0.meas.atmo_period_s;
        c.ekf.share_los = c0.ekf.share_los;
        c.ekf.rr_float = c0.ekf.rr_float;
        c.ekf.rr_pair_lag_s = c0.ekf.rr_pair_lag_s;
        c.sat_cap_max = c0.sat_cap_max;
    };
    for (int on = 1; on <= 15; ++on)
    {
        SCOPED_TRACE(testing::Message() << "switches " << on);
        GnssReceiverProfile p = none;
        p.build_lite = (on & kLite) != 0;
        p.share_los = p.rr_float = (on & kLos) != 0;
        p.rr_pair_avg = (on & kPairs) != 0;
        p.sat_cap_max = (on & kGov) != 0 ? 24 : 0;
        RawGnssShadow::Config c;
        std::memcpy(&c, &c0, sizeof(c));
        gnss_raw::applyReceiverProfile(p, c);
        gnss_raw::applyMosaicFlightSafeguards(c);
        // each its own
        EXPECT_EQ(c.meas.lite, (on & kLite) != 0);
        EXPECT_EQ(c.meas.atmo_period_s, (on & kLite) != 0 ? 1.0 : 0.0);
        EXPECT_EQ(c.ekf.share_los, (on & kLos) != 0);
        EXPECT_EQ(c.ekf.rr_float, (on & kLos) != 0);
        EXPECT_DOUBLE_EQ(c.ekf.rr_pair_lag_s, (on & kPairs) != 0 ? 0.025 : 0.0);
        EXPECT_EQ(c.ekf.rr_lag_s, 0.0);
        EXPECT_EQ(c.sat_cap, 16);
        EXPECT_EQ(c.sat_cap_max, (on & kGov) != 0 ? 24 : 0);
        // the stage the GNSS task builds with: the cheaper build and the floor
        const gnss_raw::RawGnssMeasStage::Config st = RawGnssShadow::stageConfig(c);
        EXPECT_EQ(st.meas.lite, (on & kLite) != 0);
        EXPECT_EQ(st.sat_cap, 16);
        // the safeguards as with none: the high-roll port's too
        EXPECT_TRUE(c.ekf.att_exact);
        EXPECT_EQ(c.dv_lever_mode, 1);
        EXPECT_EQ(c.dv_lever_radial_m, 0.0);
        EXPECT_EQ(c.windup_k, 0.99);
        EXPECT_EQ(c.dv_check, RawGnssShadow::kDvAct);
        // and nothing else
        putBack(c);
        EXPECT_EQ(0, std::memcmp(&c, &c0, sizeof(c)));
        EXPECT_EQ(p.epoch_slice_us, 2500.0);
    }
}

// The mosaic-only image's flight profile (applyMosaicFlightProfile, the
// owner's 10/24 set): on the image's profile, the cheaper build, the shared
// geometry with the Doppler's prediction in float (the bench's level 2), the
// Dopplers in pairs, 16 satellites and the cap fixed -- those six fields and
// nothing else, so the image flies the four switches' composition above
// (build, geometry, pairs on, governor off) by construction. Each bench
// override's 0 (main.cpp, after the flight profile) turns its own off, and
// all three at 0 are the high-roll-only twin, the profile alone, byte for
// byte. The profile's other users never take it: the mosaic's own profile,
// the LC86G's (M1), the stubs' and the generic's keep every one off.
TEST(ReceiverProfile, TheMosaicFlightProfileIsTheOwnersSetAndNothingElse)
{
    static_assert(std::is_trivially_copyable<GnssReceiverProfile>::value &&
                      std::is_trivially_copyable<RawGnssShadow::Config>::value,
                  "the byte comparisons below copy the profile and the config whole");
    const GnssReceiverProfile base = gnss_raw::mosaicG5Profile();
    GnssReceiverProfile fp;
    std::memcpy(&fp, &base, sizeof(fp));
    gnss_raw::applyMosaicFlightProfile(fp);
    // the owner's set
    EXPECT_TRUE(fp.build_lite);
    EXPECT_TRUE(fp.share_los);
    EXPECT_TRUE(fp.rr_float);
    EXPECT_TRUE(fp.rr_pair_avg);
    EXPECT_TRUE(gnss_raw::dopplerPairsFit(fp));          // the 100 ms grid over the receiver's 50
    EXPECT_EQ(fp.sat_cap, 16);
    EXPECT_EQ(fp.sat_cap_max, 0);                         // the governor off
    // and nothing else of the profile
    GnssReceiverProfile back;
    std::memcpy(&back, &fp, sizeof(back));
    back.build_lite = base.build_lite;
    back.share_los = base.share_los;
    back.rr_float = base.rr_float;
    back.rr_pair_avg = base.rr_pair_avg;
    back.sat_cap = base.sat_cap;
    back.sat_cap_max = base.sat_cap_max;
    EXPECT_EQ(0, std::memcmp(&back, &base, sizeof(back)));
    expectSameNumbers(back, base);

    // The image's filter, in main.cpp's order: the profile (with the flight
    // profile), then the safeguards. The high-roll-only twin: the same
    // without the flight profile.
    RawGnssShadow::Config def;
    RawGnssShadow::Config twin, img;
    std::memcpy(&twin, &def, sizeof(twin));
    std::memcpy(&img, &def, sizeof(img));
    gnss_raw::applyReceiverProfile(base, twin);
    gnss_raw::applyMosaicFlightSafeguards(twin);
    gnss_raw::applyReceiverProfile(fp, img);
    gnss_raw::applyMosaicFlightSafeguards(img);
    EXPECT_TRUE(img.meas.lite);
    EXPECT_EQ(img.meas.atmo_period_s, 1.0);               // the atmosphere once in each pr_period_s
    EXPECT_TRUE(img.ekf.share_los);
    EXPECT_TRUE(img.ekf.rr_float);
    EXPECT_EQ(img.ekf.rr_lag_s, 0.0);                     // an epoch as it came: at its own instant
    EXPECT_DOUBLE_EQ(img.ekf.rr_pair_lag_s, 0.025);       //   one in pairs: 25 ms further back
    EXPECT_EQ(img.sat_cap, 16);
    EXPECT_EQ(img.sat_cap_max, 0);
    const gnss_raw::RawGnssMeasStage::Config st = RawGnssShadow::stageConfig(img);
    EXPECT_TRUE(st.meas.lite);
    EXPECT_EQ(st.sat_cap, 16);
    // the high-roll port's safeguards as on the twin
    EXPECT_TRUE(img.ekf.att_exact);
    EXPECT_EQ(img.dv_lever_mode, 1);
    EXPECT_EQ(img.dv_lever_radial_m, 0.0);
    EXPECT_EQ(img.windup_k, 0.99);
    EXPECT_EQ(img.dv_check, RawGnssShadow::kDvAct);
    // with the flight profile's fields put back, the twin byte for byte
    RawGnssShadow::Config put;
    std::memcpy(&put, &img, sizeof(put));
    put.meas.lite = twin.meas.lite;
    put.meas.atmo_period_s = twin.meas.atmo_period_s;
    put.ekf.share_los = twin.ekf.share_los;
    put.ekf.rr_float = twin.ekf.rr_float;
    put.ekf.rr_pair_lag_s = twin.ekf.rr_pair_lag_s;
    EXPECT_EQ(0, std::memcmp(&put, &twin, sizeof(put)));

    // Each bench override at 0 over the flight profile, as main.cpp applies
    // them (TR_BENCH_RAW_BUILD_LITE, TR_BENCH_RAW_SHARE_LOS, TR_BENCH_RAW_DOP_AVG):
    // its own off, the others on; all three off, the twin
    enum
    {
        kLiteOff = 1,
        kLosOff = 2,
        kPairsOff = 4
    };
    for (int off = 1; off <= 7; ++off)
    {
        SCOPED_TRACE(testing::Message() << "bench off " << off);
        GnssReceiverProfile b;
        std::memcpy(&b, &fp, sizeof(b));
        if (off & kLiteOff)
            b.build_lite = false;
        if (off & kLosOff)
            b.share_los = b.rr_float = false;
        if (off & kPairsOff)
            b.rr_pair_avg = false;
        RawGnssShadow::Config c;
        std::memcpy(&c, &def, sizeof(c));
        gnss_raw::applyReceiverProfile(b, c);
        gnss_raw::applyMosaicFlightSafeguards(c);
        EXPECT_EQ(c.meas.lite, (off & kLiteOff) == 0);
        EXPECT_EQ(c.ekf.share_los, (off & kLosOff) == 0);
        EXPECT_EQ(c.ekf.rr_float, (off & kLosOff) == 0);
        EXPECT_DOUBLE_EQ(c.ekf.rr_pair_lag_s, (off & kPairsOff) == 0 ? 0.025 : 0.0);
        EXPECT_EQ(c.sat_cap, 16);
        EXPECT_EQ(c.sat_cap_max, 0);
        if (off == (kLiteOff | kLosOff | kPairsOff))
            EXPECT_EQ(0, std::memcmp(&c, &twin, sizeof(c)));
    }

    // The profile's other users keep every one off: the mosaic's own (the
    // replay without the image's safeguards, the simulator's bindings), the
    // LC86G's (M1: main.cpp calls the flight profile only under
    // TR_RAW_NAV_MOSAIC), the stubs' and the generic's
    for (const GnssReceiverProfile& p : {gnss_raw::mosaicG5Profile(), gnss_raw::lc86gProfile(),
                                         gnss_raw::neoM8tProfile(), gnss_raw::px1105rProfile(),
                                         gnss_raw::genericProfile()})
    {
        SCOPED_TRACE(p.name);
        EXPECT_FALSE(p.build_lite);
        EXPECT_FALSE(p.share_los);
        EXPECT_FALSE(p.rr_float);
        EXPECT_FALSE(p.rr_pair_avg);
        EXPECT_EQ(p.sat_cap_max, 0);
    }
    // and the Beetle's filter: the LC86G's profile applied leaves every epoch
    // setting at the configs' defaults (all satellites, its own 55.5 ms lag)
    RawGnssShadow::Config m1;
    std::memcpy(&m1, &def, sizeof(m1));
    gnss_raw::applyReceiverProfile(gnss_raw::lc86gProfile(), m1);
    EXPECT_FALSE(m1.meas.lite);
    EXPECT_EQ(m1.meas.atmo_period_s, 0.0);
    EXPECT_FALSE(m1.ekf.share_los);
    EXPECT_FALSE(m1.ekf.rr_float);
    EXPECT_EQ(m1.ekf.rr_pair_lag_s, 0.0);
    EXPECT_EQ(m1.ekf.rr_lag_s, 0.0555);
    EXPECT_EQ(m1.sat_cap, 0);
    EXPECT_EQ(m1.sat_cap_max, 0);
    EXPECT_FALSE(def.meas.lite);
    EXPECT_FALSE(def.ekf.share_los);
    EXPECT_FALSE(def.ekf.rr_float);
    EXPECT_EQ(def.ekf.rr_pair_lag_s, 0.0);
    EXPECT_EQ(def.sat_cap, 0);
}

TEST(ReceiverProfile, OnlyThePx1105rsL5BandDopplersSettle)
{
    // rr_l5_hold_ms, on to the builder that marks the rows (RawMeas::rr_settled),
    // the one the GNSS task flies too (RawGnssShadow::stageConfig):
    // the PX1105R's, as the V9 and V10 board fly it and as the Tinker-Beetle
    // V3 does. Every other receiver's L5-band Dopplers keep the lag their
    // profile gives them, the gnss-sdr-dev board's its own 8 ms.
    GnssReceiverProfile px = gnss_raw::px1105rProfile(), be = px, mo = gnss_raw::mosaicG5Profile(),
                        sd = gnss_raw::sdrDevProfile();
    gnss_raw::applyPx1105rFlightProfile(px);
    gnss_raw::applyBeetlePx100FlightProfile(be);
    gnss_raw::applyMosaicFlightProfile(mo);
    gnss_raw::applySdrFlightProfile(sd);
    for (const GnssReceiverProfile& p : {px, be, gnss_raw::lc86gProfile(), mo, sd})
    {
        SCOPED_TRACE(p.name);
        const bool ours = p.type == gnss_raw::kRxPx1105r;
        RawGnssShadow::Config c;
        c.meas.rr_l5_hold_ms = 1;             // whatever it held before
        gnss_raw::applyReceiverProfile(p, c);
        EXPECT_EQ(c.meas.rr_l5_hold_ms, ours ? 800u : 0u);
        EXPECT_EQ(RawGnssShadow::stageConfig(c).meas.rr_l5_hold_ms, ours ? 800u : 0u);
        EXPECT_EQ(c.ekf.rr_lag_l5_s, ours ? 0.040 : p.type == sd.type ? 0.008 : 0.0);
    }
    EXPECT_EQ(RawMeasBuilder::Config().rr_l5_hold_ms, 0u);
}

TEST(ReceiverProfile, TheBeetleV3sIsThePx1105rImagesWithItsRowsHeld)
{
    // applyBeetlePx100FlightProfile: the PX1105R image's flight profile in
    // every field but the two caps, the pairs' rule and the troposphere's
    // rate, and no other image has any of the first three. The rate is the
    // gnss-sdr-dev image's too. The slip hold is the PX1105R image's own, the
    // V9's and V10's as the Beetle's, and no other receiver's
    GnssReceiverProfile px = gnss_raw::px1105rProfile(), b = gnss_raw::px1105rProfile();
    gnss_raw::applyPx1105rFlightProfile(px);
    gnss_raw::applyBeetlePx100FlightProfile(b);
    EXPECT_EQ(b.sat_cap, 12);
    EXPECT_EQ(b.row_cap, 12);
    EXPECT_EQ(b.sat_cap_max, 0);                          // no governor: it steps satellites, not rows
    RawGnssShadow::Config c;
    gnss_raw::applyReceiverProfile(b, c);
    EXPECT_EQ(c.sat_cap, 12);
    EXPECT_EQ(c.row_cap, 12);
    // and on to the stage the GNSS task builds with, the governor off
    // whatever ceiling a bench image gives it
    EXPECT_EQ(RawGnssShadow::stageConfig(c).sat_cap, 12);
    EXPECT_EQ(RawGnssShadow::stageConfig(c).row_cap, 12);
    c.external_build = true;
    c.sat_cap_max = 24;
    EXPECT_FALSE(std::unique_ptr<RawGnssShadow>(new RawGnssShadow(c))->capGovernor().on());
    c.row_cap = 0;
    EXPECT_TRUE(std::unique_ptr<RawGnssShadow>(new RawGnssShadow(c))->capGovernor().on());
    EXPECT_TRUE(b.l5_slip_hold);
    EXPECT_TRUE(px.l5_slip_hold);
    EXPECT_FALSE(gnss_raw::px1105rProfile().l5_slip_hold);   // the flight profile's, not the receiver's
    EXPECT_TRUE(b.rr_pair_l1_decides);
    // the troposphere's rate, on to the builder and to the stage the GNSS task
    // builds with, and not in the V9's and V10's image
    EXPECT_TRUE(b.rr_tropo_rate);
    EXPECT_FALSE(px.rr_tropo_rate);
    EXPECT_FALSE(gnss_raw::px1105rProfile().rr_tropo_rate);
    EXPECT_TRUE(c.meas.tropo_rate);
    EXPECT_TRUE(RawGnssShadow::stageConfig(c).meas.tropo_rate);
    RawGnssShadow::Config cpx;
    gnss_raw::applyReceiverProfile(px, cpx);
    EXPECT_FALSE(RawGnssShadow::stageConfig(cpx).meas.tropo_rate);
    b.sat_cap = px.sat_cap;
    b.row_cap = px.row_cap;
    b.rr_pair_l1_decides = false;
    b.rr_tropo_rate = false;
    expectSameNumbers(px, b);
    GnssReceiverProfile mo = gnss_raw::mosaicG5Profile(), sd = gnss_raw::sdrDevProfile();
    gnss_raw::applyMosaicFlightProfile(mo);
    gnss_raw::applySdrFlightProfile(sd);
    for (const GnssReceiverProfile& p : {gnss_raw::lc86gProfile(), mo, sd, px})
    {
        SCOPED_TRACE(p.name);
        EXPECT_EQ(p.row_cap, 0);
        EXPECT_EQ(p.l5_slip_hold, p.type == gnss_raw::kRxPx1105r);
        EXPECT_FALSE(p.rr_pair_l1_decides);
        EXPECT_EQ(p.rr_tropo_rate, p.type == sd.type);
    }
}

TEST(ReceiverProfile, EveryImagesHistoryFloorIsUnderItsStep)
{
    // #1626 E8: RawGnssShadow spaces the IMU history to reach its oldest
    // epoch (withHistoryReach). On every image's set, layered as main.cpp
    // layers them, that spacing is under the navigation filter's 10 ms step
    // (main.cpp min_step_s), so the history is still an entry a step there:
    // the flight images are as they were.
    auto shadowFor = [](GnssReceiverProfile p, int image) {
        if (image == 1)
            gnss_raw::applyMosaicFlightProfile(p);
        if (image == 2)
            gnss_raw::applySdrFlightProfile(p);
        if (image == 3)
            gnss_raw::applyPx1105rFlightProfile(p);
        RawGnssShadow::Config c;
        c.primary = true;
        c.min_step_s = 0.01;
        gnss_raw::applyReceiverProfile(p, c);
        if (image == 1)
            gnss_raw::applyMosaicFlightSafeguards(c);
        if (image == 2)
        {
            gnss_raw::applySdrDopplerMeans(p, c);
            gnss_raw::applySdrFlightSafeguards(c);
        }
        if (image == 3)
            gnss_raw::applyPx1105rFlightSafeguards(c);
        return RawGnssShadow::withHistoryReach(c);
    };
    const RawGnssShadow::Config lc = shadowFor(gnss_raw::lc86gProfile(), 0);
    const RawGnssShadow::Config mo = shadowFor(gnss_raw::mosaicG5Profile(), 1);
    const RawGnssShadow::Config sd = shadowFor(gnss_raw::sdrDevProfile(), 2);
    const RawGnssShadow::Config px = shadowFor(gnss_raw::px1105rProfile(), 3);
    for (const RawGnssShadow::Config* c : {&lc, &mo, &sd, &px})
    {
        EXPECT_GE(c->ekf.hist_spacing_s, 0.004);
        EXPECT_LT(c->ekf.hist_spacing_s, 0.008);   // 2 ms under the step: a step 10 ms less its jitter
        const double back = std::max(c->max_epoch_age_s, c->epoch_job_max_s) + c->ekf.rr_lag_s
                          + c->ekf.rr_pair_lag_s + c->ekf.rr_dyn_lag_s + c->ekf.rr_lag_l5_s;
        EXPECT_GE(126.0 * c->ekf.hist_spacing_s, back);
    }
    EXPECT_EQ(mo.ekf.hist_spacing_s, 0.004);       // the mosaic's 0.3 s reaches inside the default
}

TEST(ReceiverProfile, TheShadowSafeguardDefaultsAreTheBeetles)
{
    // Every RawGnssShadow::Config default, literally: the Beetle's navigation
    // filter is these (main.cpp sets primary, min_step_s, epoch_slice_us,
    // external_build and heading_mode over them on M1, and applies the
    // LC86G's profile, which changes none). A new field joins this list and
    // the size beside the comparators.
    const RawGnssShadow::Config c;
    EXPECT_EQ(c.epoch_latency_s, 0.0);
    EXPECT_EQ(c.max_epoch_age_s, 0.6);
    EXPECT_EQ(c.epoch_slice_us, 0.0);
    EXPECT_EQ(c.epoch_job_max_s, 0.3);
    EXPECT_EQ(c.log_period_s, 0.1);
    EXPECT_EQ(c.min_step_s, 0.04);
    EXPECT_EQ(c.resync_period_s, 1.0);
    EXPECT_EQ(c.seed_max_age_s, 2.0);
    EXPECT_EQ(c.max_gap_s, 0.5);
    EXPECT_EQ(c.pad_reset_m, 500.0);
    EXPECT_EQ(c.default_week, 2440);
    EXPECT_EQ(c.iono_max_age_days, 30);
    EXPECT_EQ(c.survey.tau_s, 120.0);
    EXPECT_EQ(c.survey.settle_s, 50.0);
    EXPECT_EQ(c.survey.min_span_s, 30.0);
    EXPECT_EQ(c.survey.gap_s, 2.5);
    EXPECT_EQ(c.survey.max_resid_m, 30.0);
    EXPECT_EQ(c.survey.pad_move_m, 20.0);
    EXPECT_EQ(c.survey.max_pad_offset_m, 30.0);
    EXPECT_EQ(c.survey.iono_zenith_m, 5.0f);
    EXPECT_EQ(c.sat_check.jump_m, 20.0);
    EXPECT_EQ(c.sat_check.min_sats, 5);
    EXPECT_EQ(c.sat_check.max_dt_s, 1.6);
    EXPECT_EQ(c.fix_check.pos_m, 3.0);
    EXPECT_EQ(c.fix_check.vel_mps, 0.6);
    EXPECT_EQ(c.fix_check.jitter_s, 0.02);
    EXPECT_EQ(c.fix_check.time_s, 0.05);
    EXPECT_EQ(c.fix_check.acc_err, 0.5);
    EXPECT_EQ(c.fix_check.acc_frac, 0.035);
    EXPECT_EQ(c.fix_check.max_span_s, 4.0);
    EXPECT_EQ(c.acc_window_s, 0.08);
    EXPECT_EQ(c.level.accel_max_mps2, 0.5);
    EXPECT_EQ(c.level.steady_epochs, 2);
    EXPECT_EQ(c.level.g_tol_mps2, 0.5);
    EXPECT_EQ(c.level.max_gap_s, 2.5);
    EXPECT_EQ(c.level.outage_s, 2.0);
    EXPECT_EQ(c.level.g_hold_s, 5.0);
    EXPECT_EQ(c.level.min_dt_s, 0.0);
    EXPECT_EQ(c.baro_sigma_m, 2.0);
    EXPECT_EQ(c.baro_port_k, 0.0075);
    EXPECT_EQ(c.baro_offset_tau_s, 30.0);
    EXPECT_EQ(c.baro_offset_min_s, 10.0);
    EXPECT_EQ(c.baro_pad_fuse, true);
    EXPECT_EQ(c.baro_hold_port_m, 2.0);
    EXPECT_EQ(c.baro_hold_max_s, 30.0);
    EXPECT_FALSE(c.descent_imu_free);                    // fc/raw-descent-mode: off until a build turns it on
    EXPECT_EQ(c.imu_free_gnss_s, 2.0);                   // and only while GNSS or the barometer holds it
    EXPECT_EQ(c.ekf.imu_free_acc_psd, 16.0);
    EXPECT_EQ(c.ekf.imu_free_vel_sigma, 5.0);
    EXPECT_EQ(c.ekf.imu_free_pos_sigma, 100.0);
    EXPECT_EQ(c.zupt_sigma_mps, 0.5);
    EXPECT_EQ(c.zupt_period_s, 0.1);
    EXPECT_TRUE(c.pad_zupt);
    EXPECT_EQ(c.still_rate_rps, 0.05);
    EXPECT_FALSE(c.primary);
    EXPECT_EQ(c.mag_field_tol, 0.15);
    EXPECT_EQ(c.mag_legacy_min_ut, 15.0);   // #1788: with no model, GpsInsEKF's legacy window
    EXPECT_EQ(c.mag_legacy_max_ut, 80.0);
    EXPECT_EQ(c.mag_dip_tol_deg, 6.0);
    EXPECT_EQ(c.max_bridge_s, 5.0);
    EXPECT_EQ(c.shock_settle_s, 0.05);      // #1626 N9: GpsInsEKF's settle window (config::EKF_SHOCK_SETTLE_MS)
    // the roll through a railed gyro: off; the Beetle V2's board flag
    // (ROLL_THROUGH_RAIL) applies rollThroughBeetleV2() in startRawShadow
    EXPECT_FALSE(c.roll.on);
    EXPECT_FALSE(c.roll.mag_on);
    EXPECT_FALSE(c.roll.cen_on);
    EXPECT_FALSE(c.roll.tc_on);
    EXPECT_EQ(c.pad_context_delay_s, 6.0);
    EXPECT_FALSE(c.external_build);
    EXPECT_EQ(c.heading_mode, RawGnssShadow::kHeadingOff);
    EXPECT_EQ(c.heading_fit.bias_sigma_mps2, 0.09807);
    EXPECT_EQ(c.heading_fit.drift_mps2, 0.02);
    EXPECT_EQ(c.heading_fit.cut_chi2, 13.8);
    EXPECT_EQ(c.heading_fit.min_speed_mps, 1.0);
    EXPECT_EQ(c.heading_fit.tau_s, 1.0);
    EXPECT_EQ(c.heading_seed_max_s, 3.0);
    EXPECT_EQ(c.heading_fit_max_s, 60.0);
    EXPECT_EQ(c.heading_handoff_deg, -1.0);
    EXPECT_EQ(c.heading_handoff_unset_deg, 10.0);
    EXPECT_EQ(c.heading_handoff_rival, 25.0);
    EXPECT_EQ(c.heading_handoff_min_epochs, 0);
    EXPECT_EQ(c.heading_handoff_apart, 2.0);
    EXPECT_EQ(c.heading_handoff_sure_deg, 3.0);
    EXPECT_EQ(c.heading_pad_sigma_deg, 10.0);
    EXPECT_EQ(c.heading_pad_sigma_fallback_deg, 30.0);
    EXPECT_EQ(c.heading_pad_sigma_unset_deg, 180.0);
    EXPECT_EQ(c.heading_mag_recent_s, 5.0);
    EXPECT_EQ(c.heading_launch_tilt_sigma_deg, 0.6);
    EXPECT_EQ(c.heading_gate, RawGnssShadow::kGateFullLaunch);
    EXPECT_EQ(c.heading_handoff_vel_mps, 3.0);
    EXPECT_EQ(c.heading_obs_scope, RawGnssShadow::kObsEverywhere);   // where the EKF's hdg_obs_mode (off) applies
    EXPECT_EQ(c.boost_screen, RawGnssShadow::kScreenAct);
    EXPECT_EQ(c.boost_screen_g, 2.0);
    EXPECT_EQ(c.boost_screen_window_s, 1.5);
    EXPECT_EQ(c.vert_check_mps, 20.0);
    EXPECT_EQ(c.vert_release_mps, 5.0);
    EXPECT_EQ(c.vert_imu_free_release_s, 0.0);   // the gnss-sdr-dev image's own (applySdrFlightSafeguards)
    EXPECT_EQ(c.vert_coast_release_s, 0.0);      // every flight safeguards set's (applyMosaicFlightSafeguards, #1767)
    // the Doppler change check: off (exp/v9-dvcheck); its settings act only when it is on
    EXPECT_EQ(c.dv_check, RawGnssShadow::kDvOff);
    EXPECT_EQ(c.dv_sat_k, 5.0);
    EXPECT_EQ(c.dv_epoch_k, 5.0);
    EXPECT_EQ(c.dv_floor_mps, 0.03);
    EXPECT_EQ(c.dv_sigma_per_g, 0.1);
    EXPECT_EQ(c.dv_att_allow_deg, 30.0);
    EXPECT_EQ(c.dv_scale_allow, 0.01);
    EXPECT_EQ(c.dv_bias_allow_mps2, 0.1);
    EXPECT_EQ(c.dv_lever_allow_m, 0.3);
    EXPECT_EQ(c.dv_hold_s, 1.0);
    EXPECT_EQ(c.dv_epoch_hold_s, 0.5);
    EXPECT_EQ(c.dv_window_s, 0.0);
    EXPECT_FALSE(c.dv_window_restart);
    EXPECT_FALSE(c.dv_deweight);
    EXPECT_FALSE(c.dv_ground);
    EXPECT_FALSE(c.dv_imu_free_off);
    EXPECT_FALSE(c.stuck_sat_guard);
    EXPECT_EQ(c.ekf.rr_let_in_vote_s, 0.0);
    EXPECT_EQ(c.dv_noise_tau_s, 0.0);
    EXPECT_EQ(c.dv_hold_all_frac, 0.5);
    EXPECT_EQ(c.dv_latch_k, 0.0);
    EXPECT_EQ(c.dv_coast_release_s, 0.0);
    EXPECT_EQ(c.dv_hdg_unset_deg, 0.0);
    // a receiver fused faster than 1 Hz, and a restored flight: all off
    EXPECT_EQ(c.pr_period_s, 0.0);
    EXPECT_EQ(c.rr_dyn_window_s, 0.0);
    EXPECT_EQ(c.heading_fit_period_s, 0.0);
    EXPECT_FALSE(c.level_on_fused_epochs);
    EXPECT_EQ(c.sat_cap, 0);
    EXPECT_EQ(c.sat_cap_max, 0);                          // the cap governor: off
    EXPECT_EQ(c.row_cap, 0);                              // no row budget
    const gnss_raw::CapGovernor::Config g;                // its thresholds, its own (the shadow sets the rest)
    EXPECT_EQ(g.floor, 0);
    EXPECT_EQ(g.ceiling, 0);
    EXPECT_EQ(g.hard_age_s, 0.2);
    EXPECT_EQ(g.cut_frac, 0.8);
    EXPECT_EQ(g.cut_count, 2);
    EXPECT_EQ(g.cut_window, 4);
    EXPECT_EQ(g.cut_step, 2);
    EXPECT_EQ(g.raise_frac, 0.6);
    EXPECT_EQ(g.raise_epochs, 10);
    EXPECT_EQ(g.settle_epochs, 2);
    EXPECT_EQ(g.backoff_s, 10.0);
    EXPECT_EQ(g.backoff_max_s, 80.0);
    EXPECT_EQ(g.boost_hold_s, 2.0);
    EXPECT_EQ(g.gap_s, 0.15);
    EXPECT_FALSE(RawGnssShadow(c).capGovernor().on());
    EXPECT_EQ(c.restore_pos_sigma_m, 0.0);
    EXPECT_EQ(c.restore_vel_sigma_mps, 0.0);
    EXPECT_EQ(c.restore_att_sigma_deg, 0.0);
    EXPECT_FALSE(c.restore_seed_bias);
    // the turning body's allowances: off
    EXPECT_EQ(c.rot_lever_axial_m, 0.0);
    EXPECT_EQ(c.rot_lever_radial_m, 0.0);
    EXPECT_EQ(c.rot_lever_min_rps, 0.0);
    EXPECT_EQ(c.att_hold_rate_rps, 0.0);
    EXPECT_EQ(c.att_hold_s, 0.0);
    EXPECT_EQ(c.rot_skip_rate_rps, 0.0);
    EXPECT_EQ(c.rot_skip_s, 0.0);
    EXPECT_FALSE(c.rot_after_apogee);
    // the antenna's offset, known: what it could be off by (the EKF's lever_on, below, is off)
    EXPECT_EQ(c.antenna_sigma_axial_m, 0.05);
    EXPECT_EQ(c.antenna_sigma_radial_m, 0.02);
    EXPECT_EQ(c.antenna_min_rps, 0.0);
    EXPECT_EQ(c.antenna_att_mode, gnss_raw::kLeverAttObserve);
    // the spinning body (the windup study): the wind-up off, its monitor off, the change check's lever on the
    // whole rate
    EXPECT_EQ(c.windup_k, 0.0);
    EXPECT_FALSE(c.windup_geom);
    EXPECT_FALSE(c.windup_monitor);
    EXPECT_EQ(c.windup_monitor_k, 0.99);
    EXPECT_EQ(c.windup_monitor_tau_s, 1.0);
    EXPECT_EQ(c.dv_lever_mode, 0);
    EXPECT_EQ(c.dv_lever_radial_m, 0.0);

    // its EKF's, literally (the profile's part is the LC86G's, above)
    const RawGnssEKFParams& e = c.ekf;
    EXPECT_EQ(e.a_noise, 0.20);
    EXPECT_EQ(e.a_markov_sigma, 0.01);
    EXPECT_EQ(e.a_markov_tau, 100.0);
    EXPECT_EQ(e.w_noise, 0.00175);
    EXPECT_EQ(e.w_markov_sigma, 0.00025);
    EXPECT_EQ(e.w_markov_tau, 50.0);
    EXPECT_EQ(e.accel_var, 0.25);
    EXPECT_TRUE(e.level_heading_free);
    EXPECT_TRUE(e.level_bias_hold);
    EXPECT_EQ(e.mag_sigma_ut, 0.5);
    EXPECT_EQ(e.mag_tilt_sigma_mps2, 0.05);
    EXPECT_EQ(e.mag_r_floor, 0.0027);
    EXPECT_EQ(e.mag_r_ceiling, 0.06);
    EXPECT_EQ(e.mag_bias_nis, 9.0);
    EXPECT_EQ(e.gate_chi2, 10.83);
    EXPECT_EQ(e.reject_persist, 3);
    EXPECT_EQ(e.reject_persist_rr, -1);
    EXPECT_TRUE(e.att_gate_cos4);
    EXPECT_FALSE(e.att_gate_vertical);
    EXPECT_FALSE(e.att_gnss_off);
    // the heading's share by its observability (exp/v9-observ): off, and its settings
    EXPECT_EQ(e.hdg_obs_mode, gnss_raw::kHdgObsOff);
    EXPECT_EQ(e.hdg_obs_fh_mps2, 2.0);
    EXPECT_EQ(e.hdg_obs_tau_s, 1.0);
    EXPECT_EQ(e.hdg_obs_sigma_v, 0.1);
    EXPECT_EQ(e.hdg_obs_window_s, 3.0);
    EXPECT_EQ(e.hdg_obs_open_g, 2.0);
    EXPECT_EQ(e.hdg_obs_open_hold_s, 0.2);
    EXPECT_EQ(e.hdg_obs_floor, 0.0);
    EXPECT_EQ(e.p0_pos, 10.0);
    EXPECT_EQ(e.p0_vel, 1.0);
    EXPECT_EQ(e.p0_att, 0.34906);
    EXPECT_EQ(e.p0_hdg, 0.5);
    EXPECT_EQ(e.p0_abias, 0.1);
    EXPECT_EQ(e.p0_wbias, 0.01745);
    EXPECT_FALSE(e.gravity_wgs84);
    EXPECT_EQ(e.hist_spacing_s, 0.004);
    // the antenna's offset: unknown (the antenna taken at the IMU)
    EXPECT_FALSE(e.lever_on);
    for (int k = 0; k < 3; ++k)
        EXPECT_EQ(e.lever_b_m[k], 0.0) << k;
    EXPECT_EQ(e.lever_att_mode, gnss_raw::kLeverAttOff);
    EXPECT_FALSE(e.att_exact);
    RawGnssEKFParams lc;
    gnss_raw::applyReceiverProfile(gnss_raw::lc86gProfile(), lc);
    expectSameEkf(e, lc);
    RawMeasBuilder::Config lb;
    gnss_raw::applyReceiverProfile(gnss_raw::lc86gProfile(), lb);
    expectSameBuilder(c.meas, lb);
}

TEST(ReceiverProfile, TheRawEpochAndTheEphemerisStoreHoldTheBeetles)
{
    // the Beetle's capacities: a raw epoch's 48 observations, the store's 64
    // ephemerides (two each for 32 satellites) on a default build
    EXPECT_EQ(gnss_raw::RawEpoch::kMaxObs, 48);
    EXPECT_EQ(gnss_raw::EphemerisStore::kCapacity, 64u);
    EXPECT_EQ(gnss_raw::EphemerisStore::kPerSat, 2);
}
