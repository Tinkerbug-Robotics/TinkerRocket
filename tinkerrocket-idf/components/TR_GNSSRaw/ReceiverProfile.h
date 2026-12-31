// ReceiverProfile.h — what the raw-GNSS filter takes from the receiver it has
// (#1600): every gate, threshold, noise model and feature mode that is the
// receiver's behaviour rather than physics, in one place, chosen by the
// board's receiver and overridable per build.
//
// The Beetle's LC86G is the one measured. The mosaic-G5's is v0: its numbers
// from the receiver's own logs on the V9 spin rig and the COCOM rig, still
// UNMEASURED in flight. The NEO-M8T and PX1105R profiles are stubs, the
// LC86G's numbers as placeholders, marked UNMEASURED: a board that carries one
// starts from them and measures its own. The generic profile is the same
// placeholders for a receiver with none.
//
// One function puts a profile into the filter's configs (RawGnssShadow's
// ReceiverProfileApply.h: the shadow's, the builder's and the EKF's). The
// configs' own defaults are the LC86G profile's values, so a default-
// constructed builder or filter is the LC86G's (tests_cpp pins the two
// together).
//
// The carrier range rate (cr_*). The change in a satellite's carrier phase
// over an epoch, as a range rate: millimetres a second where the Doppler is
// centimetres to decimetres (RawMeasBuilder builds it, TR_RawGnssEKF screens
// and fuses it). A new feature: it starts in observe (computed, screened and
// counted against the filter, never fused) and is fused where data shows a
// gain -- a profile setting.
//
// Header-only and pure: the profiles are built where they are asked for (on
// the flight computer, once at start, in flash), not in the builder's archive
// (TR_GNSSRaw runs from internal RAM on the Tinker-Beetle V2, raw_gnss_iram.lf).
#ifndef GNSS_RECEIVER_PROFILE_H
#define GNSS_RECEIVER_PROFILE_H

#include <cmath>
#include <cstdint>

#include "gnss/types.h"

namespace gnss_raw
{

// The receivers a profile is for.
enum GnssReceiverType : uint8_t
{
    kRxGeneric = 0,
    kRxLc86g = 1,      // Quectel LC86G (the Beetle)
    kRxNeoM8t = 2,     // u-blox NEO-M8T
    kRxPx1105r = 3,    // SkyTraq PX1105R
    kRxMosaicG5 = 4,   // Septentrio mosaic-G5
    kRxSdrDev = 5,     // TinkerRocket's gnss-sdr-dev board (its RTCM3: SdrRawEpoch.h)
};

// What the carrier range rates are for.
enum CarrierMode : uint8_t
{
    kCarrierOff = 0,       // not built
    kCarrierObserve = 1,   // built, screened and counted against the filter; the state never moves
    kCarrierFuse = 2,      // and the screened ones fused
};

// What the screen does with a rate a half-cycle step explains.
enum HalfCycleAction : uint8_t
{
    kHalfCycleReject = 0,  // drop it
    kHalfCycleRepair = 1,  // take the half cycle back out and keep it
};

// gnss_sys_t's systems: GPS, Galileo, BeiDou, QZSS.
constexpr int kProfileSys = GNSS_SYS_COUNT;
static_assert(kProfileSys == 5, "GnssReceiverProfile::sig_l5's initializer names every system");

// One system's signal as the receiver tracks it.
struct GnssSignalProfile
{
    double carrier_hz = GNSS_FREQ_L1_HZ;  // its carrier: the wavelength (a half-cycle step, the Doppler's
                                          // resolution) and the ionosphere's scale
    float  cn0_min_pr = 0.0f;             // dB-Hz: a pseudorange under this is not used (0: no floor)
    float  cn0_min_rr = 0.0f;             //   a Doppler
    float  cn0_min_cr = 0.0f;             //   a carrier phase, at either end of a carrier range rate
    float  phase_sigma35_m = 0.0f;        // the carrier phase's 1-sigma at 35 dB-Hz, m
    float  phase_sigma45_m = 0.0f;        //   and at 45 dB-Hz (phaseSigmaM)
    bool   half_cycle_unflagged = true;   // a half-cycle step can come with its flag (DF420) clear: a data
                                          // channel's Costas loop, not a pilot's PLL
    bool   pr_fused = true;               // its pseudorange fused; false: still read for the transmit time
                                          // its Doppler is built at, never fused (RawMeas::has_pr false)
    bool   pr_needs_eph_rates = false;    // ... and then only by an ephemeris that has its B-CNAV1 rates
                                          // (gps_eph_t::rates): a receiver whose ephemerides reach the filter
                                          // through a message with no field for them (sdrDevProfile)
    bool   pr_needs_gd5 = false;          // an L5-band code fused as its own band's (below): only by an
                                          // ephemeris that has the satellite's L5 group delay (Galileo, BeiDou;
                                          // GPS's is in CNAV alone, and its satellites share one offset). In
                                          // the padding before rr_sigma_scale
    float  rr_sigma_scale = 1.0f;         // its Doppler's sigma over the profile's model (rr_white_*), which is
                                          // the L1 band's: a loop's noise is the same in hertz, so a longer
                                          // wavelength's is that much more in m/s (the L5 band's 1.339)
    // An L5-band signal's code fused as its own band's (pr_fused on a sig_l5 entry; RawMeas::pr_own): the
    // ionosphere at its carrier, the satellite's L5 group delay (gnss/eph.h gps_eph_gd5; pr_needs_gd5 above),
    // and the receiver's delay between the bands from the pairs of an epoch (L5CodeBias.h). Its noise:
    float  pr_white_scale = 1.0f;         // its code's white sigma over the profile's model (pr_white_*)
    float  pr_corr_scale = 1.0f;          //   and its time-correlated one's (pr_corr_*, after pr_corr_scale)
    float  pr_corr_add_m = 0.0f;          //   and more of that, in quadrature: what no message corrects (a GPS
                                          //   satellite's own L5 group delay about its system's mean)
};

// The L5 band's signal of a system (RawObs band 1) where no profile names
// one: 1176.45 MHz (GPS L5, Galileo E5a and BeiDou B2a all sit there), a
// pilot's carrier (no unflagged half cycle), its Doppler's sigma the
// wavelength's ratio to L1's over the model's, and nothing fused (its code
// never, its Doppler under no floor but the receiver's) -- only a profile that
// takes the band (px1105rProfile) sets floors. An epoch reader gives band 1 only
// when its caller asks.
inline GnssSignalProfile l5SignalDefault()
{
    GnssSignalProfile s;
    s.carrier_hz = GNSS_FREQ_L5_HZ;
    s.cn0_min_cr = 99.0f;                 // no carrier range rate on this band
    s.half_cycle_unflagged = false;
    s.pr_fused = false;
    s.rr_sigma_scale = static_cast<float>(GNSS_FREQ_L1_HZ / GNSS_FREQ_L5_HZ);
    return s;
}

// The gnss-sdr-dev board's L5-band codes fused as their own band's (TR_RAW_SDR_L5_PR; gnss/docs
// l5-range-fusion-plan.md in the gnss repo): what l5SignalDefault leaves off. The numbers are the board's own
// recordings' of 2026-12-19 and 12-21 (a V2 board under the sky, four power-ups; the RF rig, two flights):
//   - the code's noise against its own Doppler, 1 s means about a line over 60 s: 0.19-0.24 m where the L1
//     band's is 1.1-1.8 m (the sky, reflections near), 0.08-0.12 m for 0.12-0.45 m (the rig, none). A fifth of
//     the model's time-correlated term is the sky's ratio; the white term is the model's as it is;
//   - Galileo's and BeiDou's satellites agree on the board's delay within 0.9 and 1.7 m once each one's
//     broadcast group delay is taken off (BeiDou's 11.3 m before it), so those two take the delay from their
//     message and are fused only with it; GPS's, with none to take, spread 2.0-2.7 m about their mean, which
//     goes in as that much more time-correlated sigma;
//   - BeiDou's needs its ephemeris's rates as its L1-band code does.
// UNMEASURED: anything in a real flight, and the delay over temperature.
inline void enableL5Ranges(GnssSignalProfile sig_l5[])
{
    for (int k = 0; k <= GNSS_SYS_BDS; ++k)
    {
        sig_l5[k].pr_fused = true;
        sig_l5[k].pr_corr_scale = 0.2f;
    }
    sig_l5[GNSS_SYS_GPS].pr_corr_add_m = 2.5f;
    sig_l5[GNSS_SYS_GAL].pr_needs_gd5 = true;
    sig_l5[GNSS_SYS_GAL].pr_corr_add_m = 1.0f;
    sig_l5[GNSS_SYS_BDS].pr_needs_gd5 = true;
    sig_l5[GNSS_SYS_BDS].pr_needs_eph_rates = true;
    sig_l5[GNSS_SYS_BDS].pr_corr_add_m = 1.0f;
}

struct GnssReceiverProfile
{
    GnssReceiverType type = kRxGeneric;
    const char*      name = "generic";
    bool             measured = false;    // false: UNMEASURED, every number a placeholder

    GnssSignalProfile sig[kProfileSys];   // by gnss_sys_t
    // each system's L5-band signal (RawObs band 1), where the receiver's epoch
    // reader is asked for it (the PX1105R's TR_RAW_L5): l5SignalDefault's
    // unless the profile names its own
    GnssSignalProfile sig_l5[kProfileSys] = {l5SignalDefault(), l5SignalDefault(), l5SignalDefault(),
                                             l5SignalDefault(), l5SignalDefault()};

    // timing
    double rr_lag_s = 0.0;                // the Doppler is the range rate this long before the epoch's tag
    double rr_lag_l5_s = 0.0;             //   and an L5-band Doppler this much longer before it
    uint32_t rr_l5_hold_ms = 0;           //   until its channel has held its carrier this long (RawObs::lock_ms,
                                          //   counted from its last slip): from there on it is taken at the
                                          //   L1-band one's instant. 0: rr_lag_l5_s on every one
    double epoch_latency_s = 0.0;         // the delay the receiver's time sync leaves in
    double raw_epoch_period_s = 0.0;      // its raw epochs come this often

    // Its epochs as the filter fuses them. A receiver faster than the LC86G's
    // once a second is fused on a coarser grid, and the safeguards that count
    // epochs keep the time they had at 1 Hz (RawGnssShadow.h, "A receiver
    // fused faster than 1 Hz"). 0: every epoch, as the LC86G's.
    double fuse_epoch_period_s = 0.0;     // the GNSS task builds only the epochs on this GPS-time grid
    double pr_period_s = 0.0;             // the pseudoranges fused once in each this long of GPS time (the
                                          //   Dopplers every epoch)
    int    sat_cap = 0;                   // at most this many satellites built an epoch (0: all)
    int    sat_cap_max = 0;               //   and the cap governor raises that to at most this while the filter
                                          //   keeps up (CapGovernor.h); at or under sat_cap: off, the cap fixed
    int    row_cap = 0;                   // with sat_cap, the L1 band first: the satellites picked from their
                                          //   L1-band rows alone, as with no L5 band, then L5-band rows up to this
                                          //   many rows in all (RawGnssMeasStage.h; the governor is off then).
                                          //   0: a satellite picked on either band brings every row it has
    bool   share_los = false;             // an epoch's geometry taken once and shared by its units, and
    bool   rr_float = false;              //   with it the Doppler's prediction in float (RawGnssEKFParams)
    double reject_persist_s = 0.0;        // a satellite refused this long running is let back in: the EKF's
                                          //   reject_persist and reject_persist_rr in fused epochs (0: theirs)
    double level_min_dt_s = 0.0;          // the levelling's steady test takes epochs this far apart (LevelGate)
    double heading_fit_period_s = 0.0;    // the heading fit takes an epoch at most this often
    double rr_dyn_window_s = 0.0;         // the Doppler's stress on the IMU's peak over this long (0: since the
                                          //   epoch before)
    double max_epoch_age_s = 0.6;         // an epoch later than this is dropped (RawGnssShadow)
    double epoch_job_max_s = 0.3;         //   and one this old is worked at once, not a slice a step
    // The cheaper epoch build (RawMeasBuilder.h, Config::lite): each
    // satellite's elevation and atmosphere once in each pr_period_s, its orbit
    // solves spread over their 5 s, the noise on one exp. Off in every profile;
    // the mosaic-only image turns it on (ReceiverProfileApply.h
    // applyMosaicFlightProfile), a bench image off again
    // (TR_BENCH_RAW_BUILD_LITE=0).
    bool   build_lite = false;
    // The receiver's epochs between the fused ones: each fused epoch's Doppler
    // averaged with the one raw_epoch_period_s before it, where the two are a
    // pair (the mosaic's MosaicRawEpoch.h says when), and the filter taking the
    // pairs' means at their middle (the filter's rr_pair_lag_s: half
    // raw_epoch_period_s more than rr_lag_s, on an epoch handed over in pairs;
    // one handed over as it came keeps rr_lag_s). Only where the fused grid is
    // exactly two of the receiver's epochs (dopplerPairsFit); the sigmas stay
    // the profile's. Off in every profile: the mosaic-only image turns it on
    // (applyMosaicFlightProfile), a bench image off again
    // (TR_BENCH_RAW_DOP_AVG=0).
    bool   rr_pair_avg = false;
    // Two rules for a receiver that gives both bands:
    bool   rr_pair_l1_decides = false;    // an epoch goes in pairs as its L1 band alone would (MosaicRawEpoch.h; the
                                          //   Tinker-Beetle's alone, applyBeetlePx100FlightProfile); false: as all
                                          //   its Dopplers, both bands' together
    bool   l5_slip_hold = false;          // an L5-band cell flagged as slipped gives no Doppler and no code that epoch
                                          //   (every PX1105R image's, applyPx1105rFlightProfile; Px1105rRawEpoch.h);
                                          //   false: it goes as it came
    double rr_pair_max_diff_mps = 15.0;   // the pair at most this far apart (300 m/s^2 over 50 ms)
    // The troposphere's rate off each Doppler as the receiver climbs
    // (RawMeasBuilder::Config::tropo_rate): the delay thins upward, and a
    // climb puts that rate in every measured range rate. Off in every profile:
    // the V10's gnss-sdr-dev image (applySdrFlightProfile) and the
    // Tinker-Beetle V3's (applyBeetlePx100FlightProfile) turn it on, a bench
    // image off again (TR_BENCH_RAW_TROPO_RATE=0).
    bool   rr_tropo_rate = false;
    double epoch_slice_us = 2500.0;       // the navigation filter works an epoch at most this long a 10 ms step
                                          //   (RawGnssShadow's epoch_slice_us; main.cpp's primary filter takes it,
                                          //   not applyReceiverProfile: a shadow works an epoch at once)

    // its measurements' noise (RawMeasBuilder): sigma^2 = a^2 + b^2 * 10^(-(C/N0 - 35)/10)
    double pr_white_a = 0.0, pr_white_b = 0.0;   // the pseudorange's white part, m
    double pr_corr_a = 0.0, pr_corr_b = 0.0;     //   its time-correlated part (first-order Gauss-Markov), m
    double pr_corr_scale = 0.0;                  //   that part scaled
    double pr_tau_s = 0.0;                       //   its correlation time
    double rr_white_a = 0.0, rr_white_b = 0.0;   // the Doppler's, m/s
    double rr_scale = 0.0;
    double rr_tau_s = 0.0;
    double doppler_step_hz = 0.0;                // the Doppler's resolution, whose rounding joins its sigma
    // a relock (a satellite missing longer than relock_gap_s): the pseudorange
    // relock_sigma_m more, decaying over relock_tau_s, the Doppler rr_relock_sigma;
    // a tracking loop under stress: the Doppler rr_dyn_sigma per g above 1 g
    double relock_sigma_m = 0.0, relock_tau_s = 0.0, relock_gap_s = 0.0;
    double rr_dyn_sigma = 0.0, rr_relock_sigma = 0.0;

    // its clock (RawGnssEKFParams): white frequency (bias) and random-walk
    // frequency (drift) noise, the system offsets' walk; a step every satellite
    // agrees on; and the start's sigmas
    double clk_bias_psd = 0.0, clk_drift_psd = 0.0, isb_psd = 0.0;
    double clock_step_m = 0.0, clock_step_spread_m = 0.0;
    double drift_step_mps = 0.0, drift_step_spread_mps = 0.0;
    double p0_clk_bias = 0.0, p0_clk_drift = 0.0, p0_isb = 0.0;

    // the carrier range rate
    uint8_t  cr_mode = kCarrierOff;       // CarrierMode
    uint32_t cr_min_lock_ms = 0;          // both ends' lock time at least this (and the interval)
    double   cr_max_interval_s = 0.0;     // the epochs at most this far apart (and more than half a period)
    double   cr_sigma_floor_mps = 0.0;    // the rate's 1-sigma at least this
    double   cr_sigma_per_rev_s = 0.0;    // and this much more per rev/s of roll (the gyro's), in quadrature
    double   cr_common_sigma_mps = 0.0;   // the epoch's common rate: its prior 1-sigma
    double   cr_screen_k = 0.0;           // the screen: a rate off the epoch's median by more than this
    double   cr_screen_floor_mps = 0.0;   //   many sigmas, and this much, is suspect
    uint8_t  cr_half_cycle = kHalfCycleReject;   // HalfCycleAction

    // the carrier wind-up (RawGnssShadow's windup_*; TR_RawGnssEKF/RawGnssWindup.h): cycles a turn about
    // the antenna's boresight (the nose) its Dopplers carry, taken off from the gyro (0: off), and the
    // observe-only monitor of the roll rate they imply against the gyro's
    double   windup_k = 0.0;
    bool     windup_monitor = false;
};

// Whether a profile's Dopplers can go in pairs: its fused grid exactly two of
// the receiver's epochs (the mosaic's 100 ms over its 50), so each fused
// epoch has one of the receiver's between it and the last.
inline bool dopplerPairsFit(const GnssReceiverProfile& p)
{
    return p.raw_epoch_period_s > 0.0 &&
           std::fabs(p.fuse_epoch_period_s - 2.0 * p.raw_epoch_period_s) < 1.0e-3 * p.raw_epoch_period_s;
}

// The carrier phase's 1-sigma (m) at cn0 (dB-Hz): interpolated in dB --
// log-linear between the 35 and 45 dB-Hz anchors, as a thermal-noise sigma
// goes as 1/sqrt(C/N0) (the LC86G's GPS anchors, 4.5 and 1.4 mm, are close
// to that law's 10 dB step: 3.2 for its 3.16) -- held at the 45 dB-Hz value
// above it, extrapolated below 35 on the anchors' slope.
inline float phaseSigmaM(const GnssSignalProfile& s, float cn0)
{
    if (!(s.phase_sigma35_m > 0.0f) || !(s.phase_sigma45_m > 0.0f))
        return 0.0f;
    if (cn0 >= 45.0f)
        return s.phase_sigma45_m;
    return s.phase_sigma35_m * std::pow(s.phase_sigma45_m / s.phase_sigma35_m, (cn0 - 35.0f) / 10.0f);
}

// The Quectel LC86G (the Beetle, U5). Each number's source:
//   "existing default": the value the filter flew before profiles (its own
//     measurement noted beside it);
//   "spin rig 2026-10-15": the Beetle itself on the spin rig, static and
//     turning at 0.25-1.5 rev/s;
//   "rig r21/r23/r25": rig replays against truth (coast, drogue, main);
//   "sim (cloud session)": the carrier simulation.
inline GnssReceiverProfile lc86gProfile()
{
    GnssReceiverProfile p;
    p.type = kRxLc86g;
    p.name = "LC86G";
    p.measured = true;

    // One signal per system: GPS L1 C/A, Galileo E1, BeiDou B1I (MSM signal 2,
    // Lc86RawEpoch.h), QZSS L1 C/A (not decoded yet). No C/N0 floor on the code
    // or the Doppler (existing default: none). The carrier's floors: 32.5 dB-Hz
    // (rig r21/r23/r25), Galileo's 35 (rig r21/r23/r25). The phase's sigma
    // anchors (rig r21/r23/r25). A half-cycle step unflagged on the data
    // channels -- GPS, BeiDou, QZSS -- not on Galileo's E1 pilot (spin rig
    // 2026-10-15).
    p.sig[GNSS_SYS_GPS] = GnssSignalProfile{GNSS_FREQ_L1_HZ, 0.0f, 0.0f, 32.5f, 0.0045f, 0.0014f, true};
    p.sig[GNSS_SYS_GAL] = GnssSignalProfile{GNSS_FREQ_L1_HZ, 0.0f, 0.0f, 35.0f, 0.0024f, 0.0011f, false};
    p.sig[GNSS_SYS_BDS] = GnssSignalProfile{1561.098e6, 0.0f, 0.0f, 32.5f, 0.0045f, 0.0014f, true};
    p.sig[GNSS_SYS_QZS] = GnssSignalProfile{GNSS_FREQ_L1_HZ, 0.0f, 0.0f, 32.5f, 0.0045f, 0.0014f, true};

    // timing
    p.rr_lag_s = 0.0555;            // existing default (MSM7 against the rig's truth, boost and coast, 2026-10-12)
    p.epoch_latency_s = 0.0;        // existing default (uncalibrated)
    p.raw_epoch_period_s = 1.0;     // existing default (MSM7 once a second at any fix rate, 2026-09-25..27)

    // its epochs as fused: every one, each safeguard on its count -- all
    // existing default
    p.fuse_epoch_period_s = 0.0;
    p.pr_period_s = 0.0;
    p.sat_cap = 0;
    p.sat_cap_max = 0;
    p.reject_persist_s = 0.0;       // the EKF's 3 epochs: 3 s
    p.level_min_dt_s = 0.0;
    p.heading_fit_period_s = 0.0;
    p.rr_dyn_window_s = 0.0;        // the peak since the epoch before: a second
    p.max_epoch_age_s = 0.6;
    p.epoch_job_max_s = 0.3;
    p.epoch_slice_us = 2500.0;      // existing default (main.cpp's, rig r9: 14 satellites in one pass held the
                                    //   state 40 ms)

    // noise: the PX1105R's C/N0 fit (20 min static, 2026-09-26), the LC86G's
    // scale on it (COCOM rig, 2026-10-12) -- all existing default
    p.pr_white_a = 0.026;
    p.pr_white_b = 0.157;
    p.pr_corr_a = 1.94;
    p.pr_corr_b = 3.5;
    p.pr_corr_scale = 0.5;          // its correlated pseudorange error half the PX1105R's
    p.pr_tau_s = 15.0;
    p.rr_white_a = 0.0;
    p.rr_white_b = 0.2;
    p.rr_scale = 1.0;
    p.rr_tau_s = 0.1;
    p.doppler_step_hz = 0.0;        // its Doppler is not rounded to a step (SkyTraq's: 1 Hz)
    p.relock_sigma_m = 40.0;        // existing default
    p.relock_tau_s = 10.0;          // existing default
    p.relock_gap_s = 2.5;           // existing default: 2.5 epochs
    p.rr_dyn_sigma = 0.5;           // existing default: m/s per g above 1 g
    p.rr_relock_sigma = 3.0;        // existing default

    // the clock: it steers to its own solution, in steps (+124 m/s of drift
    // within seconds of a 15 g ignition; -2629 km and -71 m/s at its first fix)
    p.clk_bias_psd = 0.009;         // existing default, m^2/s
    p.clk_drift_psd = 100.0;        // existing default, m^2/s^3 (a free TCXO's: 0.036)
    p.isb_psd = 1.0e-4;             // existing default
    p.clock_step_m = 1000.0;        // existing default
    p.clock_step_spread_m = 200.0;  // existing default
    p.drift_step_mps = 10.0;        // existing default
    p.drift_step_spread_mps = 2.0;  // existing default
    p.p0_clk_bias = 30.0;           // existing default
    p.p0_clk_drift = 5.0;           // existing default
    p.p0_isb = 30.0;                // existing default

    // the carrier range rate
    p.cr_mode = kCarrierObserve;    // a new feature: observed until data shows a gain
    p.cr_min_lock_ms = 1000;        // a lock at least an epoch old at both ends (sim (cloud session))
    p.cr_max_interval_s = 1.5;      // consecutive epochs only (one a second)
    p.cr_sigma_floor_mps = 0.008;   // spin rig 2026-10-15 (static: 8.8 mm/s; rig r21/r23/r25: 5.5-12)
    p.cr_sigma_per_rev_s = 0.023;   // spin rig 2026-10-15 (25 mm/s at 1 rev/s)
    p.cr_common_sigma_mps = 5.0;    // sim (cloud session): clock white FM ~0.1 m/s a second, the common wind-up
    p.cr_screen_k = 4.0;            // sim (cloud session): a 3-sigma gate missed 23-27 % of half-cycle steps
    p.cr_screen_floor_mps = 0.03;   // sim (cloud session)
    p.cr_half_cycle = kHalfCycleReject;   // sim (cloud session)
    return p;
}

// The stubs: UNMEASURED. Every number is the LC86G's, a placeholder until the
// receiver is measured on a board that carries it.
inline GnssReceiverProfile placeholderProfile(GnssReceiverType type, const char* name)
{
    GnssReceiverProfile p = lc86gProfile();
    p.type = type;
    p.name = name;
    p.measured = false;
    return p;
}

// u-blox NEO-M8T: UNMEASURED (its UBX-RXM-RAWX would carry the phase).
inline GnssReceiverProfile neoM8tProfile() { return placeholderProfile(kRxNeoM8t, "NEO-M8T"); }


// Septentrio mosaic-G5 (the Goblin, V8/V9 J1), v0: UNMEASURED in flight. Set
// up as the driver sets it (High dynamics, 20 Hz MeasEpoch, no smoothing) and
// fused at 10 Hz, one signal a system, the carrier off. Each number's source:
//   "V9 rig 10/16": the V9, the mosaic and the Goblin's helix on the spin rig,
//     2026-10-16, runs 20261016-140427 (nose cone off) and 20261016-163239
//     (on), the receiver's own SBF;
//   "COCOM rig": the mosaic through the COCOM rig's 10-40 g hotshot (gnss
//     repo, b4989e8 and 1701bbd);
//   "the LC86G's": its number kept, for the reason given;
//   "plan": the 10/24 build plan's choice, the bench's to change (its CPU
//     ladder: 10 Hz x 16 satellites, then 5 x 16, then 5 x 12).
// The rest (the carrier's floors, anchors, flags and intervals) are the
// LC86G's, unused with the carrier off.
inline GnssReceiverProfile mosaicG5Profile()
{
    GnssReceiverProfile p = placeholderProfile(kRxMosaicG5, "mosaic-G5");

    // One signal per system: GPS L1 C/A, Galileo E1 and BeiDou B1I -- its group
    // delay is BDSNav's TGD1, as the RTCM path's (plan); QZSS as GPS (dropped).
    // A C/N0 floor of 25 dB-Hz on the code and the Doppler: below 30 the L1
    // lost lock 9-436 times an hour and its Doppler scattered 0.17-0.18 m/s
    // (V9 rig 10/16); 25 trims only that tail.
    p.sig[GNSS_SYS_GPS].carrier_hz = GNSS_FREQ_L1_HZ;
    p.sig[GNSS_SYS_GAL].carrier_hz = GNSS_FREQ_L1_HZ;
    p.sig[GNSS_SYS_BDS].carrier_hz = 1561.098e6;
    p.sig[GNSS_SYS_QZS].carrier_hz = GNSS_FREQ_L1_HZ;
    for (int k = 0; k < kProfileSys; ++k)
    {
        p.sig[k].cn0_min_pr = 25.0f;
        p.sig[k].cn0_min_rr = 25.0f;
    }

    // timing
    p.rr_lag_s = 0.0;               // V9 rig 10/16: the Doppler against the carrier, 0 +- 2-4 ms on every
                                    //   signal (the LC86G's lags 55.5 ms)
    p.epoch_latency_s = 0.0;        // the 1PPS line: an edge is its GPS second
    p.raw_epoch_period_s = 0.05;    // V9 rig 10/16: every MeasEpoch 50 ms after the last
    p.fuse_epoch_period_s = 0.1;    // plan: 10 Hz, on the GPS-time grid
    p.rr_pair_avg = false;          // the epochs between the grid's averaged in: off here, on in the
                                    //   mosaic-only image (applyMosaicFlightProfile; the driver's
                                    //   pairs, MosaicRawEpoch.h; TR_BENCH_RAW_DOP_AVG=0 turns it off)

    // the code: sigma^2 = a^2 + b^2 * 10^(-(C/N0 - 35)/10)
    p.pr_white_a = 0.10;            // V9 rig 10/16: 0.144 m at 44 dB-Hz, above the receiver's own
    p.pr_white_b = 0.30;            //   L1 C/A CodeVar (0.12-0.13 m)
    p.pr_corr_a = 1.94;             // the LC86G's: mostly the sky's (the ionosphere's residual, the
    p.pr_corr_b = 3.5;              //   broadcast orbits and clocks, multipath), not the receiver's; its
    p.pr_corr_scale = 0.5;          //   PVT agrees (V9 rig 10/16: height sd 1.2 m, HAcc 2.9-3.9 m at 95 %)
    p.pr_tau_s = 15.0;              // the LC86G's, and fused once a second (below): the Beetle's code
    p.pr_period_s = 1.0;            //   weighting and gate exactly (plan)

    // the Doppler
    p.rr_white_a = 0.01;            // V9 rig 10/16: fitted to the L1 C/N0 bins, 176/99/56/32/18 mm/s
    p.rr_white_b = 0.075;           //   against 176/105/57/28/18.6 measured
    p.rr_scale = 1.5;               // plan: a margin for flight vibration and the TCXO's phase noise,
                                    //   neither measured
    p.rr_tau_s = 0.0;               // V9 rig 10/16: white -- lag-1 correlation ~0, lag-2 -0.56 to -0.61
    p.doppler_step_hz = 0.0;        // its resolution is 0.1 mHz
    p.rr_dyn_sigma = 0.5;           // the LC86G's until the hotshot is replayed (COCOM rig: High left
                                    //   0.12-0.26 m/s at 10-40 g, its 4-6 ms lag out)
    p.rr_dyn_window_s = 1.0;        // the LC86G's: its one epoch a second, in time
    p.rr_relock_sigma = 3.0;        // the LC86G's, conservative

    // a relock
    p.relock_sigma_m = 40.0;        // the LC86G's, conservative (the mosaic does no smoothing: its
    p.relock_tau_s = 10.0;          //   relock bias is likely small)
    p.relock_gap_s = 0.5;           // plan: 10 of its epochs (at 2.5, a 150 ms hiccup would relock every
                                    //   satellite and blind the Doppler for 10 s)

    // the clock: the LC86G's, its drift's walk 100 on purpose. Standing still
    // the mosaic's drift walks only 0.001-0.01 m^2/s^3 (V9 rig 10/16), but in
    // flight the TCXO's g-sensitivity, the roll's wind-up and burnout step
    // every Doppler at once: at 0.01 a 1 g step would be refused on every row
    // and the boost screen would drop the boost
    p.clk_bias_psd = 0.009;
    p.clk_drift_psd = 100.0;
    p.isb_psd = 1.0e-4;
    p.clock_step_m = 1000.0;        // its 1 ms jumps the EKF's whole-millisecond branch takes
    p.clock_step_spread_m = 200.0;
    p.drift_step_mps = 10.0;
    p.drift_step_spread_mps = 2.0;
    p.p0_clk_bias = 30.0;
    p.p0_clk_drift = 5.0;           // the first epoch's median sets its 76-86 m/s (V9 rig 10/16)
    p.p0_isb = 30.0;

    // the carrier: off -- at 0.1 s a carrier rate only matches the Doppler;
    // the SBF is logged (0x95) for offline work (plan)
    p.cr_mode = kCarrierOff;

    // the carrier wind-up: measured on the Goblin's helix at +0.991 / +0.994
    // cycles per clockwise turn from above, nose up, every band within 0.5 %
    // (V9 rig 10/16): k = 0.99 turns the correction on. Off in this profile:
    // k belongs to the antenna, not the receiver, so the mosaic-only images
    // (the V9's and the V8's, the only firmware that takes this profile) set
    // it with their other flight settings (ReceiverProfileApply.h
    // applyMosaicFlightSafeguards, 0.99) until a per-rocket antenna setting
    // exists; the profile's other users, raw_replay without the image's
    // safeguards and the simulator's bindings, keep 0. With the drift's walk
    // at 100 the clock takes the common part (the windup study, 2026-10-18,
    // Grid B with a roll laid over it: the coast's drift moved by the L1
    // wind-up within 0.01 m/s from 1 to 15 rev/s, and with the exact attitude
    // transition, taking it off moved no ascent median by more than
    // 0.03 deg); it is the prerequisite for a tighter clock.
    p.windup_k = 0.0;
    p.windup_monitor = false;

    // the safeguards that count epochs, in the LC86G's time
    p.sat_cap = 16;                 // plan: the CPU ladder's first rung (the L1 sky peaks at 28)
    p.sat_cap_max = 0;              // existing default: the cap fixed (CapGovernor, a bench's to try)
    p.epoch_slice_us = 2500.0;      // existing default: 25 ms of an epoch's work in each 100 ms (open-sky
                                    //   bench 2026-10-18: 16 satellites closed at 109 ms median, 149 at most)
    p.reject_persist_s = 3.0;       // the LC86G's 3 epochs: the Doppler 30 at 10 Hz, the pseudorange 3
    p.max_epoch_age_s = 0.3;        // plan: 3 epochs at 10 Hz (MeasEpoch reaches the V9 20 ms after its
    p.epoch_job_max_s = 0.2;        //   epoch, p95 26 ms: V9 rig 10/16), 2 to work at once
    // the epoch's geometry once, shared by its units, and the Doppler's
    // prediction in float (TR_RawGnssEKF.h share_los, rr_float): off here;
    // the mosaic-only image flies both (applyMosaicFlightProfile, with the
    // cheaper build and the Doppler pairs; TR_BENCH_RAW_SHARE_LOS=0 turns them
    // off), the profile's other users (the replay without the image's
    // safeguards, the simulator's bindings) neither
    p.share_los = false;
    p.rr_float = false;
    p.level_min_dt_s = 0.95;        // the LC86G's steady test, epochs a second apart
    p.heading_fit_period_s = 1.0;   // the LC86G's: the fit's 64 epochs a minute (it only logs in act)
    return p;
}

// TinkerRocket's gnss-sdr-dev board (V9/V10 J1, its RTCM3 at 2 Mbaud), v0:
// UNMEASURED in flight. Its MSM7 at 100 Hz in the measurement mode, one
// signal a system (GPS L1 C/A, Galileo E1-C, BeiDou B1C pilot), each epoch
// made whole by its 4001 and put on the board's unstepped clock
// (SdrRawEpoch.h). Fused as the mosaic is, at 10 Hz on the GPS-time grid.
// Its L5-band cells (GPS L5, Galileo E5a, BeiDou B2a) come with a C/N0 alone,
// for the app's GNSS page, unless the epoch reader is asked for their
// Dopplers (SdrRawEpoch.h l5_rates, the image's TR_RAW_SDR_L5; on): the
// L5-band signals named here are for those.
// Each number's source:
//   "bench 11/02": the V10's OC log of 2026-11-02 (flight_20261102_213043,
//     52 s, the board on its bench antenna, static);
//   "the mosaic's": its number kept, for the reason given there;
//   "the board": what its firmware does (gnss repo, receiver/README.md);
//   "flight 12/13": the V10's OC log of 2026-12-13 (flight_20261213_165816,
//     the board's stream through a flight: 13 satellites with both bands on
//     the pad, about 5 from the ignition to the apogee, none from there until
//     just before the landing).
inline GnssReceiverProfile sdrDevProfile()
{
    GnssReceiverProfile p = mosaicG5Profile();
    p.type = kRxSdrDev;
    p.name = "gnss-sdr-dev";
    p.measured = false;

    // BeiDou's B1C pilot shares L1's carrier (the board), not B1I's 1561.098
    // MHz; its group delay against the ephemeris's B1I TGD1 is one more common
    // BeiDou offset, which the filter's inter-system bias takes.
    p.sig[GNSS_SYS_BDS].carrier_hz = GNSS_FREQ_L1_HZ;
    p.sig[GNSS_SYS_GAL].half_cycle_unflagged = false;   // pilots, with a PLL (the board)
    p.sig[GNSS_SYS_BDS].half_cycle_unflagged = false;
    for (int k = 0; k < kProfileSys; ++k)
    {
        p.sig[k].cn0_min_pr = 25.0f;   // the mosaic's floors (its v0): the rig's runs sat at 34-39 dB-Hz,
        p.sig[k].cn0_min_rr = 25.0f;   //   the bench's 20-52
    }
    // BeiDou's pseudorange fused only by an ephemeris that has its rates:
    // the board sends its B1C ephemerides (B-CNAV1) as RTCM 1042, which has
    // no field for the semi-major axis's rate (Adot) or the mean motion's
    // (delta-n dot), so the orbit built from the 1042 alone misses
    // Adot x (t - toe) -- up to ~18 m in range (review, 2026-11-12). The
    // board sends the two behind each 1042 in its own message (4001 sub-type
    // 9, RtcmEphemeris.h decodeBdsRates; a board from before sends none, and
    // its BeiDou ranges stay out as they were). The Dopplers are fused either
    // way: without the rates the range rate is off by about Adot, a fraction
    // of a mm/s. The pseudorange is read either way too, for the transmit
    // time each Doppler is built at (RawMeasBuilder).
    p.sig[GNSS_SYS_BDS].pr_needs_eph_rates = true;

    // The L5 band, where the epoch reader hands its Dopplers over
    // (SdrRawEpoch.h l5_rates): 1176.45 MHz, the L1 band's floors, the
    // Doppler's sigma the wavelength's ratio over the L1 band's model (flight
    // 12/13, the pad: the two bands' fused Dopplers' second differences
    // 100 ms apart, 0.010 against 0.013 m/s). Their code never: it carries
    // the board's delay between the bands and each system's group delay,
    // which the filter has no state for, and it is read for the transmit
    // time alone. No carrier on this band.
    for (int k = 0; k <= GNSS_SYS_BDS; ++k)
    {
        p.sig_l5[k] = l5SignalDefault();
        p.sig_l5[k].cn0_min_pr = 25.0f;
        p.sig_l5[k].cn0_min_rr = 25.0f;
    }

    // timing: each observable carried to the whole millisecond along its own
    // Doppler (the board), so the Doppler is the tag's; 100 epochs a second,
    // fused every 10th
    p.rr_lag_s = 0.0;
    p.rr_lag_l5_s = 0.008;          // flight 12/13, the coast (T+3 s to the apogee, 5 satellites, 1867 pairs of
                                    //   the board's epochs): each satellite's L5-band Doppler is its L1-band one
                                    //   8.4 +- 0.4 ms later, by satellite 0 to 14 (a fit of their difference to the
                                    //   L1 Doppler's own rate; the same fit reads an L1 Doppler one epoch late as
                                    //   10.0 ms). The cells with 5 s of lock alone, as l5_rates hands them over:
                                    //   6.2 +- 0.8 ms (508 pairs, 2 satellites). One flight: UNMEASURED on a
                                    //   bench, and through a burn
    p.epoch_latency_s = 0.0;        // the time sync's line (uncalibrated: no 1PPS on the V1 board)
    p.raw_epoch_period_s = 0.01;    // the board's measurement mode, 100 Hz
    p.fuse_epoch_period_s = 0.1;    // the mosaic's: 10 Hz
    // the epochs between the fused ones averaged in (SdrRawEpoch.h's Doppler
    // means, the mosaic's pairs widened to the fused period): off here, on in
    // the V10's gnss-sdr-dev image (ReceiverProfileApply.h
    // applySdrFlightProfile); two consecutive Dopplers at most 5 m/s apart
    // (500 m/s^2 over the board's 10 ms: a slip or a false lock beyond it)
    p.rr_pair_avg = false;
    p.rr_pair_max_diff_mps = 5.0;
    p.relock_gap_s = 0.5;           // the mosaic's: 5 fused epochs

    // the Doppler at the fused 10 Hz (bench 11/02: second differences of each
    // satellite's range rate 100 ms apart, robust sigma, the common clock's
    // part included): 0.032 / 0.042 / 0.025 / 0.023 / 0.015 m/s in the
    // 20-30 / 30-35 / 35-40 / 40-45 / 45-52 dB-Hz bins; by system GPS 0.034,
    // Galileo 0.039, BeiDou's B1C pilot 0.010. sigma^2 = a^2 + b^2 * 10^(-(C/N0
    // - 35)/10) with these over every bin; the mosaic's 1.5 kept on top for
    // flight (vibration and the TCXO's phase noise, neither measured standing)
    p.rr_white_a = 0.03;
    p.rr_white_b = 0.03;
    // the code: the mosaic's. Its white part measured smaller (bench 11/02,
    // code minus carrier: 0.20 / 0.14 / 0.07 / 0.06 / 0.05 m in those bins),
    // but the board's delay loop smooths it, so most of its error is the
    // correlated part this model gives the mosaic's numbers for
    return p;
}

// SkyTraq PX1105R (the V9's PX1105R carrier, hardware/gnss-px1105r-18mm-hv),
// v0: UNMEASURED in flight. The mosaic-G5's profile -- the same design, set up
// the same way (20 Hz raw epochs fused at 10 Hz on the GPS-time grid, one
// L1-band signal a system, the code once a second, the carrier off) -- with
// what this receiver does differently. Each number's source:
//   "09-26 static": the PX1105R's 20-minute open-sky run at 20 Hz, 2026-09-26
//     (bench-backups/px1105r_outdoor_20hz_1200s_2026-09-26), its own 0xE5;
//   "rig flights": the PX1105R on the RF rig's eagleclaw and gtv67 skies in
//     airborne mode (gnss repo cocom-rig/sdr/captures), its 0xE5's Doppler
//     against its own carrier, 2026-10-21;
//   "the mosaic's": the mosaic-G5 profile's number kept, for the reason given
//     there (most are the plan's or the airframe's, not the receiver's).
inline GnssReceiverProfile px1105rProfile()
{
    GnssReceiverProfile p = mosaicG5Profile();
    p.type = kRxPx1105r;
    p.name = "PX1105R";
    p.measured = false;

    // One signal per system, signal type 0 of 0xE5: GPS L1 C/A, Galileo E1,
    // BeiDou B1I (TGD1 from its D1 subframes); its L5-band signals are left
    // out. C/N0 floors of 25 dB-Hz on the code and the Doppler: the mosaic's
    // (the PX1105R's whole dB-Hz on the same scale, unmeasured against it).
    // GLONASS L1OF where the epoch reader takes it (Px1105rRawEpoch.h,
    // glonass): the same floors; k = 0's carrier for the ionosphere (each
    // satellite's Doppler on its own); its Dopplers alone fused -- the code
    // places the satellite at its transmit time, but a GLONASS pseudorange
    // needs a clock offset (and per-frequency biases) the filter does not
    // carry yet: 11-21's pad read GLONASS 26-47 m off GPS's clock -- and no
    // carrier (its floor out of reach).
    p.sig[GNSS_SYS_GLO] = GnssSignalProfile{1602.0e6, 25.0f, 25.0f, 99.0f, 0.0045f, 0.0014f, true, false};
    // The L5 band where the epoch reader takes it (Px1105rRawEpoch.h, l5):
    // GPS L5, Galileo E5a, BeiDou B2a at 1176.45 MHz, the L1 band's floors.
    // Their Dopplers fused (the receiver's clock drift is one in m/s on both
    // bands); their code never as it comes (it carries the receiver's
    // inter-band delay, which the filter has no state for, and B2a's group
    // delay comes in no message this receiver forwards) -- only where
    // CodeBridge has moved it onto its satellite's L1-band code (RawObs
    // pr_l1), fused then as that code. No carrier on this band.
    for (int k = GNSS_SYS_GPS; k <= GNSS_SYS_BDS; ++k)
    {
        p.sig_l5[k] = l5SignalDefault();
        p.sig_l5[k].cn0_min_pr = 25.0f;
        p.sig_l5[k].cn0_min_rr = 25.0f;
    }

    // timing
    p.rr_lag_l5_s = 0.040;          // An L5-band Doppler's delay behind its satellite's L1-band one follows how
    p.rr_l5_hold_ms = 800;          //   long its channel has held its carrier since its last slip (2026-12-22):
                                    //   next to none from 0.8 s on (a step of its lock time indicator) at
                                    //   30 dB-Hz and up -- the few held that long below it were still 48 to
                                    //   80 ms late -- and before that a spread of delays, for which the
                                    //   40 ms every one took until then is kept. Its code has no such delay
    p.rr_lag_s = 0.025;             // rig flights: its Doppler is its carrier's change over the 50 ms before
                                    //   the tag, whole hertz (residual 0.047 m/s median = the step's at 25 ms,
                                    //   0.08 at 0 and 50 ms)
    p.epoch_latency_s = 0.0;        // Kept 0. The epochs are placed by when their 0xE5's first byte arrived
                                    //   (#1771: not its last, whose wire time moves with the signal count).
                                    //   On the Beetle V2 the PX100's 1PPS (GPIO47) measures the receiver's
                                    //   own delay to that frame and the driver's line takes it off
                                    //   (Px1105rPps.h): a delay here would be taken off twice. On the V9's
                                    //   and V10's carrier no 1PPS reaches the FC (J3 pin 5 is the
                                    //   receiver's RXD2), and the epochs stay late by that delay,
                                    //   unmeasured (a scope on the PPS LED, D1, against the UART measures
                                    //   it, or a Beetle V2's log: its GNSS_CLOCK_MSG latency_s)
    p.raw_epoch_period_s = 0.05;    // 09-26 static: every 0xE5 50 ms after the last (period field 50 ms)

    // the code: this receiver's own C/N0 fit (09-26 static; the LC86G's
    // numbers were this fit scaled), its correlated part unscaled
    p.pr_white_a = 0.026;
    p.pr_white_b = 0.157;
    p.pr_corr_a = 1.94;
    p.pr_corr_b = 3.5;
    p.pr_corr_scale = 1.0;
    p.pr_tau_s = 15.0;

    // the Doppler: its carrier's own change over the 50 ms before the tag.
    // The stock image sends it in whole hertz, truncated toward zero (the
    // driver moves it to the middle of its step: SkyTraqBinary.h dopplerHz),
    // and that rounding joins its sigma (0.055 m/s at L1). The e5weak images
    // send it unrounded: each 0xE5 frame says which it is (dopplersTruncated),
    // its epoch carries that (RawEpoch::rr_unrounded), and the builder leaves
    // the step out of an unrounded frame's sigma. The thermal part and the
    // 1.5 on top are the mosaic's, kept after "12-10 static": the V10's PX100
    // on e5weak v2, standing still for 290 s (IMU, barometer and its own fix
    // agree), 2,895 fused epochs, each pair's mean against the broadcast
    // orbits less the epoch's median (the clock). Robust sigma by C/N0, the
    // 30-35 / 35-40 / 40-45 / 45+ dB-Hz bins of every satellite but one:
    // 68 / 40 / 25 / 20 mm/s, against this model's 92 / 55 / 35 / 25 before
    // the 1.5 (0.70-0.80 of it) and 107 / 78 / 65 / 60 with the step in (1.6
    // to 3 times too much: the step alone is 55). The one other, BeiDou C41
    // at 25-33 dB-Hz, read 1.4 times the model, and nothing else was under
    // 30 dB-Hz: unmeasured there but for it. A fit from 35 dB-Hz up (a 0.005
    // to 0.010, b 0.053-0.056) would cut the sigma another quarter on one
    // unit's 290 s; not taken. The tails are heavy: 0.1-2 % of the means lie
    // beyond 5 sigma (the carrier's half-cycle steps and slips, which this
    // Doppler is made of), for the filter's checks, not this sigma. A Doppler
    // alone, off its pair (an epoch handed over as it came: 2 of the 2,895),
    // is 1.6-1.9 times a pair's mean from 35 dB-Hz up and takes the same
    // sigma. Unmeasured in flight.
    p.doppler_step_hz = 1.0;

    // the carrier: off, as the mosaic's. (Its 50 ms carrier change is the
    // Doppler before the rounding: a carrier rate would take the step out, a
    // feature for the offline harness first.)
    p.cr_mode = kCarrierOff;
    return p;
}

// A receiver with no profile of its own: UNMEASURED.
inline GnssReceiverProfile genericProfile() { return placeholderProfile(kRxGeneric, "generic"); }

// The profile of a receiver type.
inline GnssReceiverProfile profileFor(GnssReceiverType type)
{
    switch (type)
    {
    case kRxLc86g:
        return lc86gProfile();
    case kRxNeoM8t:
        return neoM8tProfile();
    case kRxPx1105r:
        return px1105rProfile();
    case kRxMosaicG5:
        return mosaicG5Profile();
    case kRxSdrDev:
        return sdrDevProfile();
    default:
        return genericProfile();
    }
}

inline const char* carrierModeName(uint8_t mode)
{
    return mode == kCarrierFuse ? "fuse" : (mode == kCarrierObserve ? "observe" : "off");
}

}  // namespace gnss_raw

#endif  // GNSS_RECEIVER_PROFILE_H
