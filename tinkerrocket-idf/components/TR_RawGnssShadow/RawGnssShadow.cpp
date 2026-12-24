// RawGnssShadow.cpp — see RawGnssShadow.h
#include "RawGnssShadow.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#include "RtcmEphemeris.h"
#include "gnss/atmo.h"
#include "gnss/types.h"

namespace gnss_raw
{

namespace
{

constexpr double kRad2Deg = 57.29577951308232;

uint16_t sat16(double v)
{
    if (!(v > 0.0))
        return 0;
    return v >= 65535.0 ? 65535 : static_cast<uint16_t>(std::lround(v));
}

int16_t sats16(double v)
{
    if (!std::isfinite(v))
        return 0;
    return v >= 32767.0 ? 32767 : (v <= -32767.0 ? -32767 : static_cast<int16_t>(std::lround(v)));
}

int32_t sat32(double v)
{
    if (!std::isfinite(v))
        return 0;
    if (v >= 2147483647.0)
        return 2147483647;
    if (v <= -2147483647.0)
        return -2147483647;
    return static_cast<int32_t>(std::llround(v));
}

// The period of GPS time of week a time falls in (pr_period_s: each whole
// second of a 10 Hz stream), on the millisecond the receivers tag their
// epochs on
int64_t periodIndex(double tow_s, double period_s)
{
    const long long p = std::llround(period_s * 1000.0);
    const long long ms = std::llround(tow_s * 1000.0);
    if (p <= 0)
        return ms;
    return ms >= 0 ? ms / p : -((p - 1 - ms) / p);
}

// v (body) into NED by q (scalar first, body -> NED): q v q*
void bodyToNed(const float q[4], const double v[3], double out[3])
{
    const double qw = q[0], qx = q[1], qy = q[2], qz = q[3];
    const double t[3] = {2.0 * (qy * v[2] - qz * v[1]), 2.0 * (qz * v[0] - qx * v[2]), 2.0 * (qx * v[1] - qy * v[0])};
    out[0] = v[0] + qw * t[0] + (qy * t[2] - qz * t[1]);
    out[1] = v[1] + qw * t[1] + (qz * t[0] - qx * t[2]);
    out[2] = v[2] + qw * t[2] + (qx * t[1] - qy * t[0]);
}

// heading_fit_period_s: an epoch this much early still counts as the period's
// (half a 20 Hz epoch: the epochs' own times jitter)
constexpr double kFitPeriodSlackS = 0.025;

}  // namespace

RawGnssMeasStage::Config RawGnssShadow::stageConfig(const Config& c)
{
    RawGnssMeasStage::Config s;
    s.meas = c.meas;
    s.default_week = c.default_week;
    s.iono_max_age_days = c.iono_max_age_days;
    s.sat_cap = c.sat_cap;  // the profile's cap (the mosaic's 16; the LC86G's 0, none)
    s.row_cap = c.row_cap;  // and its row budget (the Beetle V3's; 0, none, elsewhere)
    return s;
}

RawGnssShadow::RawGnssShadow() : RawGnssShadow(Config()) {}

// The cap governor's settings from the shadow's: between the stage's cap and
// sat_cap_max, its hard age the at-once point, a gap 1.5 of the builder's
// epoch period (the fused grid's), its thresholds its own defaults. Off
// without external_build: only the GNSS task's stage caps an epoch. Off with
// a row budget too (row_cap): that one is the rows the core has time for.
CapGovernor::Config RawGnssShadow::capGovConfig(const Config& c)
{
    CapGovernor::Config g;
    g.floor = c.sat_cap;
    g.ceiling = c.external_build && c.row_cap <= 0 ? c.sat_cap_max : 0;
    g.hard_age_s = c.epoch_job_max_s;
    if (c.meas.epoch_period_s > 0.0)
        g.gap_s = 1.5 * c.meas.epoch_period_s;
    return g;
}

RawGnssShadow::Config RawGnssShadow::withHistoryReach(const Config& c)
{
    Config r = c;
    const RawGnssEKFParams& e = c.ekf;
    const double back = std::max(c.max_epoch_age_s, c.epoch_job_max_s) + e.rr_lag_s + e.rr_pair_lag_s
                      + e.rr_dyn_lag_s + e.rr_lag_l5_s + kHistoryReachSlackS;
    // every entry but the newest spans hist_spacing_s or more, and the oldest
    // entry's start is not kept: the ring reaches (kHist - 2) spacings
    const double spacing = back / (RawGnssEKF<float>::kHist - 2);
    if (r.ekf.hist_spacing_s < spacing)
        r.ekf.hist_spacing_s = spacing;
    return r;
}

RawGnssShadow::RawGnssShadow(const Config& cfg)
    : cfg_(withHistoryReach(cfg)), ekf_(cfg_.ekf), stage_(stageConfig(cfg)), survey_(cfg.survey), satcheck_(cfg.sat_check),
      fixcheck_(cfg.fix_check), level_gate_(cfg.level), fit_(cfg.heading_fit), gov_(capGovConfig(cfg))
{
    // the turning body's allowances read the filter's rate; without them it
    // keeps none, and steps as the Beetle's always has
    ekf_.setTrackRate(rotOn());
}

double RawGnssShadow::rotLeverSigma(double axial_m, double radial_m, double rate_rps, double across_rps)
{
    const double a = axial_m > 0.0 && across_rps > 0.0 ? axial_m * across_rps : 0.0;
    const double r = radial_m > 0.0 && rate_rps > 0.0 ? radial_m * rate_rps : 0.0;
    return a + r;
}

void RawGnssShadow::setAntenna(bool known, const double b_m[3])
{
    ant_known_ = known;
    for (int i = 0; i < 3; ++i)
        ant_b_m_[i] = known ? b_m[i] : 0.0;
    ant_pending_ = true;
    st_.antenna_pending = 1;
    if (!(imu_flags_ & kShadowInFlight))
        applyAntenna();
}

// The offset on the filter (and in the config: its allowances read it, and a
// scratch copy of the filter takes the filter's own)
void RawGnssShadow::applyAntenna()
{
    cfg_.ekf.lever_on = ant_known_;
    for (int i = 0; i < 3; ++i)
        cfg_.ekf.lever_b_m[i] = ant_b_m_[i];
    cfg_.ekf.lever_att_mode = ant_known_ ? cfg_.antenna_att_mode : static_cast<uint8_t>(kLeverAttOff);
    ekf_.setLever(ant_known_, ant_b_m_, cfg_.antenna_att_mode);
    ekf_.setTrackRate(rotOn());
    ant_pending_ = false;
    st_.antenna_pending = 0;
    st_.antenna_sets++;
}

void RawGnssShadow::reset()
{
    if (running_)
        stop(kStopNone);
    job_.active = false;
    npending_ = 0;
    npend_built_ = 0;
    nfix_ = 0;
    have_seed_ = false;
}

void RawGnssShadow::onBaro(const ShadowBaro& b)
{
    st_.baro++;
    baro_ = b;
    have_baro_ = true;
}

void RawGnssShadow::onMag(const ShadowMag& m)
{
    st_.mags++;
    mag_ = m;
    have_mag_ = true;
    // the roll through a railed gyro: in flight, each sample kept until the
    // filter's time reaches it (rollAfter), the oldest given way
    if (cfg_.roll.on && cfg_.roll.mag_on && (imu_flags_ & kShadowInFlight))
    {
        if (rr_nmag_ == kRollMags)
        {
            for (int k = 1; k < kRollMags; ++k)
                rr_mag_[k - 1] = rr_mag_[k];
            rr_nmag_--;
        }
        rr_mag_[rr_nmag_++] = m;
    }
}

// Each refused sample is counted once, by the first gate it fails: the
// calibration, the size, then the dip. onImu calls this only on the ground at
// g's size, where the specific force is gravity: the dip takes it as down.
void RawGnssShadow::applyMag(double t, const float acc[3])
{
    if (!have_seed_ || !seed_.have_declination)
        return;                           // no north to set it against
    // A hard iron the calibration has not taken out is no heading, whatever
    // the field's size says (#1590). An uncalibrated Beetle carries ~40 uT
    // of it and reads 10-90 uT by attitude: at about a fifth of attitudes |B|
    // lands within mag_field_tol of the model's, and there it turns the
    // heading by tens of degrees, past 90 at some. A sim's or the rig
    // replay's field is the truth's: nothing to take out.
    if ((mag_.flags & (kShadowMagCalibrated | kShadowMagSim)) == 0)
    {
        st_.mag_uncal++;
        return;
    }
    const float* m = mag_.mag;
    const double mm = std::sqrt(static_cast<double>(m[0]) * m[0] + static_cast<double>(m[1]) * m[1]
                                + static_cast<double>(m[2]) * m[2]);
    if (!std::isfinite(mm))
        return;
    float err = -1.0f;
    if (seed_.field_ut > 1.0f)
    {
        err = static_cast<float>(std::fabs(mm - seed_.field_ut));
        if (err > cfg_.mag_field_tol * seed_.field_ut)
        {
            st_.mag_suspect++;            // a hard iron that size: no heading in it (#1304)
            return;
        }
    }
    else if (mm < cfg_.mag_legacy_min_ut || mm > cfg_.mag_legacy_max_ut)
    {
        // #1788: no model at the pad (a start with no pad datum): GpsInsEKF's
        // legacy window, so a field no Earth gives is still no heading
        st_.mag_suspect++;
        return;
    }
    // The dip: the field's part along the accelerometer's down, as an angle
    // below the horizontal, against the model's (#1590). A hard iron the size
    // test passes has to lie across the field, and that tips the field's
    // direction as well as its heading (mag_dip_tol_deg).
    if (seed_.have_dip && cfg_.mag_dip_tol_deg > 0.0)
    {
        const double an = std::sqrt(static_cast<double>(acc[0]) * acc[0] + static_cast<double>(acc[1]) * acc[1]
                                    + static_cast<double>(acc[2]) * acc[2]);
        if (an > 0.1 && mm > 0.1)
        {
            // down is -acc: the specific force of a body at rest points up
            double s = -(static_cast<double>(m[0]) * acc[0] + static_cast<double>(m[1]) * acc[1]
                         + static_cast<double>(m[2]) * acc[2]) / (an * mm);
            s = s > 1.0 ? 1.0 : (s < -1.0 ? -1.0 : s);
            const double d_err = std::asin(s) - static_cast<double>(seed_.dip_rad);
            st_.mag_dip_err_deg = static_cast<float>(d_err * kRad2Deg);
            if (std::fabs(d_err) * kRad2Deg > cfg_.mag_dip_tol_deg)
            {
                st_.mag_dip++;
                return;
            }
        }
    }
    if (ekf_.updateMagHeading(acc, m, true, seed_.declination_rad, err))
    {
        st_.mag_fused++;
        mag_fused_run_++;
        last_mag_fused_t_ = t;
    }
}

void RawGnssShadow::navStatus(RawNavStatusData& out) const
{
    std::memset(&out, 0, sizeof(out));
    if (!running_)
    {
        out.pr_resid_cm = RNS_NO_RESID;
        out.rr_resid_mmps = RNS_NO_RESID;
        return;
    }
    const double t = ekf_.time();
    out.time_us = static_cast<uint32_t>(static_cast<int64_t>(std::llround(t * 1.0e6)));
    out.flags = static_cast<uint8_t>(RNS_RUNNING | (t - last_aided_t_ <= 2.0 ? RNS_AIDED : 0)
                                     | (headingUnset() ? RNS_HDG_UNSET : 0));
    const RawGnssStats& rs = st_.last;          // the Dopplers: the last epoch's
    const RawGnssStats& cs = last_code_;        // the ranges: the last epoch that took any
    auto u8 = [](int x) { return static_cast<uint8_t>(x < 0 ? 0 : (x > 255 ? 255 : x)); };
    out.used_pr = u8(cs.used_pr);
    out.rejected_pr = u8(cs.rejected_pr);
    out.used_rr = u8(rs.used_rr);
    out.rejected_rr = u8(rs.rejected_rr);
    double p2 = 0.0, v2 = 0.0;
    for (int i = 0; i < 3; ++i)
    {
        const double sp = ekf_.sigma(RawGnssEKF<float>::kPos + i), sv = ekf_.sigma(RawGnssEKF<float>::kVel + i);
        p2 += sp * sp;
        v2 += sv * sv;
    }
    // RNS_NO_RESID is the fields' "none": a value saturates one below it
    auto u16 = [](double x) {
        return static_cast<uint16_t>(!(x > 0.0) ? 0 : (x >= 65534.0 ? 65534 : std::lround(x)));
    };
    out.pos_sigma_cm = u16(std::sqrt(p2) * 100.0);
    out.vel_sigma_mmps = u16(std::sqrt(v2) * 1000.0);
    float att_sig[3];
    ekf_.attSigmaNed(att_sig);
    out.hdg_sigma_cdeg = u16(static_cast<double>(att_sig[2]) * kRad2Deg * 100.0);
    out.pr_resid_cm = cs.used_pr > 0 ? u16(std::sqrt(cs.pr_y2 / cs.used_pr) * 100.0) : RNS_NO_RESID;
    out.rr_resid_mmps = rs.used_rr > 0 ? u16(std::sqrt(rs.rr_y2 / rs.used_rr) * 1000.0) : RNS_NO_RESID;
}

void RawGnssShadow::navState(ShadowNav& out) const
{
    out = ShadowNav{};
    out.running = running_ ? 1 : 0;
    if (!running_)
        return;
    const double t = ekf_.time();
    out.time_us = static_cast<uint32_t>(static_cast<int64_t>(std::llround(t * 1.0e6)));
    for (int i = 0; i < 3; ++i)
    {
        out.lla[i] = ekf_.lla()[i];
        out.vel_ned[i] = ekf_.velNed()[i];
        out.accel_bias[i] = ekf_.accelBias()[i];
    }
    ekf_.gyroBiasImu(out.gyro_bias);   // the IMU's, the one kept aside while the roll runs through a rail
    if (ekf_.rollThrough())
    {
        out.roll_through = static_cast<uint8_t>(kNavRollThrough
                                                | (t - rr_.t_meas > cfg_.roll.no_meas_s ? kNavRollNoseOnly : 0));
        out.roll_rate = ekf_.rollRate();
    }
    for (int i = 0; i < 4; ++i)
        out.quat[i] = ekf_.quat()[i];
    for (int i = 0; i < 15; ++i)
        out.var[i] = ekf_.P(i, i);
    out.gnss_aided = t - last_aided_t_ <= 2.0 ? 1 : 0;
    out.baro_aided = t - last_baro_fused_t_ <= 1.0 ? 1 : 0;
    out.in_flight = (imu_flags_ & kShadowInFlight) ? 1 : 0;
    out.epochs = st_.epochs_applied;
    out.clock = ekf_.clockReady() ? 1 : 0;
    out.heading = headingUnset() ? kNavHdgUnset : 0;
    if (gov_.on())
        out.sat_cap = static_cast<uint8_t>(gov_.cap());
}

void RawGnssShadow::applyBaro(double t, uint8_t imu_flags)
{
    const double h_baro = static_cast<double>(baro_.height_m);
    if (!std::isfinite(h_baro))
        return;
    const bool in_flight = (imu_flags & kShadowInFlight) != 0;
    const double dt = last_baro_t_ >= 0.0 ? std::fmin(t - last_baro_t_, 1.0) : 0.0;
    last_baro_t_ = t;
    // On the pad, once the raw measurements lead: the offset from the
    // barometer's height to the filter's, a running mean for its first
    // baro_offset_tau_s, then a low-pass that slow. Frozen at launch.
    if (!baro_frozen_ && !in_flight && have_seed_ && seed_.on_pad && (own_fix_ || cfg_.primary)
        && dt >= 0.0)
    {
        const double d = ekf_.lla()[2] - h_baro;
        baro_learn_s_ += dt;
        const double span = std::fmin(baro_learn_s_, cfg_.baro_offset_tau_s);
        const double w = span > 0.0 ? std::fmin(1.0, dt / span) : 1.0;
        baro_offset_ += w * (d - baro_offset_);
        baro_seen_ = true;
    }
    // In flight, frozen: what was learned however short the pad was (a
    // sim's 5 s, a start just before launch), or with nothing learned -- a
    // flight restored after a reboot -- the pad's height its seed gave (the
    // barometer reads above the pad), else this sample at the filter's own
    // height. That height is the snapshot's when the restore could not rebase
    // it on a barometer (main.cpp rawRestoreSeedReady): as old as the reboot,
    // tens of meters to over 100 m under a drogue, and frozen in for the rest
    // of the flight (#1626 N1). The hold-out is timed from the launch the seed
    // gave, not from the restore. A restart in flight keeps what this boot
    // learned (start(), #1795). A flight without the barometer has an
    // unbounded vertical.
    if (in_flight && !baro_frozen_)
    {
        if (!baro_seen_)
            baro_offset_ = restore_pad_ ? restore_pad_h_ : ekf_.lla()[2] - h_baro;
        baro_seen_ = true;
        baro_learn_s_ = std::fmax(baro_learn_s_, cfg_.baro_offset_min_s);
        baro_frozen_ = true;
        baro_launch_t_ = restore_launch_ ? restore_launch_t_ : t;
    }
    if (baro_learn_s_ < cfg_.baro_offset_min_s)
        return;                           // on the pad: not learned long enough yet
    st_.baro_offset_m = baro_offset_;
    st_.baro_offset_frozen = baro_frozen_ ? 1 : 0;
    // On the pad with baro_pad_fuse off, the barometer only learns its offset
    // (above): the pseudoranges set the height. Its offset is the filter's own
    // height, so fused it says nothing absolute, yet each sample counts as an
    // independent 2 m: a hundred of them (two seconds, before the first
    // pseudorange) took the height's 1-sigma from 10 m to 0.3 m, and the seed's
    // height -- the receiver's first 3-D fix, 5-35 m off on the RF rig's
    // Traveler and Hotshot flights and once 325 m, where the receiver itself
    // came within 0.5-5 m ten seconds later -- held to launch against two
    // minutes of pseudoranges (2026-10-23). The pad's zero-velocity updates
    // hold the vertical still; in flight it is fused as before.
    if (!in_flight && !cfg_.baro_pad_fuse)
    {
        st_.baro_pad_skipped++;
        return;
    }

    // Its variance: the barometer's own, and the static port's error at the
    // dynamic pressure the filter's speed and height give (#1579)
    const float* v = ekf_.velNed();
    const double spd2 = static_cast<double>(v[0]) * v[0] + static_cast<double>(v[1]) * v[1]
                        + static_cast<double>(v[2]) * v[2];
    const double rho = 1.225 * std::exp(-ekf_.lla()[2] / 8500.0);
    const double port_m = cfg_.baro_port_k * 0.5 * rho * spd2;
    // In flight, while that error is large, not at all: it is a bias, not
    // noise. On the rig replay (r3) the barometer read 1.4 times the term low
    // through boost and coast, 67 m at burnout, and fifty samples a second at
    // that sigma weigh as one a second at a seventh of it: the raw epochs'
    // vertical lost to it, the filter 21 m low at the top of the coast (6-8 m
    // without the barometer, r1). Judged on the vertical speed -- drifting
    // with the wind under a chute moves no air past the port -- and for no
    // longer than baro_hold_max_s after launch, so a wrong speed cannot keep
    // the barometer out for good. Never in the IMU-free descent: the
    // barometer is the vertical's one reference then, and its speed the
    // barometer's own and GNSS's. And only while climbing (#1626 N5): a 23-30
    // m/s drogue descent, with 3-4 m of port error, held it out from apogee to
    // T+30 s, just when the opening shock had disturbed the attitude and the
    // receiver may have lost the sky (the rig's r2 drifted 70 m in 20 s
    // without it), and the vertical stepped when it came back.
    const double vd = static_cast<double>(v[2]);
    if (in_flight && !ekf_.imuFree() && vd < 0.0
        && cfg_.baro_port_k * 0.5 * rho * vd * vd > cfg_.baro_hold_port_m
        && t - baro_launch_t_ < cfg_.baro_hold_max_s)
    {
        st_.baro_held++;
        return;
    }
    const double var = cfg_.baro_sigma_m * cfg_.baro_sigma_m + port_m * port_m;
    ekf_.updateHeight(h_baro + baro_offset_, static_cast<float>(var));
    st_.baro_fused++;
    last_baro_fused_t_ = t;
}

void RawGnssShadow::onFix(const TimedFix& f)
{
    st_.fixes++;
    if (f.fix_mode < 3 || !running_)
        return;                           // what the flight filter would take, while there is an IMU history
    if (f.mcu_us == 0)
    {
        st_.fixes_untimed++;
        return;
    }
    if (nfix_ == kFixQ)
    {
        for (int i = 1; i < kFixQ; ++i)
            fixq_[i - 1] = fixq_[i];
        nfix_--;
        st_.fixes_dropped++;
    }
    fixq_[nfix_++] = f;
}

void RawGnssShadow::applyDueFixes(double t)
{
    while (nfix_ > 0)
    {
        const double tf = static_cast<double>(fixq_[0].mcu_us) * 1.0e-6;
        if (tf > t)
            return;                       // the IMU has not reached it yet
        judge(fixq_[0], tf);
        for (int i = 1; i < nfix_; ++i)
            fixq_[i - 1] = fixq_[i];
        nfix_--;
    }
}

void RawGnssShadow::judge(const TimedFix& f, double t_fix)
{
    double ta = 0.0;
    float dv[3], dp[3], dva[3], dpa[3], acc[3];
    const bool have = fixcheck_.anchorTime(ta) && ekf_.imuMotion(ta, t_fix, dv, dp);
    const bool have_acc = ekf_.imuMotion(t_fix - cfg_.acc_window_s, t_fix, dva, dpa);
    if (have_acc)
        for (int i = 0; i < 3; ++i)
            acc[i] = dva[i] / static_cast<float>(cfg_.acc_window_s);
    const FixCheck::Result r = fixcheck_.onFix(f, t_fix, have ? dv : nullptr, have ? dp : nullptr,
                                               have_acc ? acc : nullptr);
    GnssCheckData d = {};
    d.time_us = static_cast<uint32_t>(f.mcu_us);
    d.verdict = r.verdict;
    d.sats_jumped = static_cast<uint8_t>(st_.last_sats_jumped > 255 ? 255 : st_.last_sats_jumped);
    d.span_ms = sat16(static_cast<double>(r.span_s) * 1000.0);
    d.pos_err_m = r.pos_err_m;
    d.pos_tol_m = r.pos_tol_m;
    d.vel_err_mps = r.vel_err_mps;
    d.vel_tol_mps = r.vel_tol_mps;
    if (nchk_ == kFixQ)
    {
        for (int i = 1; i < kFixQ; ++i)
            chk_[i - 1] = chk_[i];
        nchk_--;
    }
    chk_[nchk_++] = d;
}

bool RawGnssShadow::takeHeadingLog(HeadingFitData& out)
{
    if (nhdg_ == 0)
        return false;
    out = hdg_[0];
    for (int i = 1; i < nhdg_; ++i)
        hdg_[i - 1] = hdg_[i];
    nhdg_--;
    return true;
}

bool RawGnssShadow::takeCheckLog(GnssCheckData& out)
{
    if (nchk_ == 0)
        return false;
    out = chk_[0];
    for (int i = 1; i < nchk_; ++i)
        chk_[i - 1] = chk_[i];
    nchk_--;
    return true;
}

void RawGnssShadow::onSeed(const ShadowSeed& s)
{
    // the navigation filter: the flight computer started over on the pad
    if (cfg_.primary && running_ && s.on_pad && s.start_gen != start_gen_)
        stop(kStopNone);
    seed_ = s;
    have_seed_ = true;
}

void RawGnssShadow::onEphemeris(const uint8_t* payload, size_t len)
{
    // as sent (the PX1105R's: as the GNSS task encoded it), for the pad context
    eph_frames_.add(payload, len);
    if (cfg_.external_build)
        return;                              // the GNSS task's stage decodes it
    (void)stage_.onEphemeris(payload, len);
    st_.eph_added = stage_.stats().eph_added;
    st_.eph_bad = stage_.stats().eph_bad;
}

void RawGnssShadow::setIono(const ShadowIono& io)
{
    iono_in_ = io;
    have_iono_ = true;
    st_.iono_sets++;
    if (!cfg_.external_build)
        stage_.setIono(io);
}

bool RawGnssShadow::ionoAgeDays(int& days) const
{
    if (!cfg_.external_build)
        return stage_.ionoAgeDays(days);
    days = meas_st_.iono_age_days;
    return meas_st_.iono_age_known != 0;
}

void RawGnssShadow::padStatus(ShadowPadStatus& out) const
{
    auto u8 = [](int x) { return static_cast<uint8_t>(x < 0 ? 0 : (x > 255 ? 255 : x)); };
    const PadSurvey::Summary& sv = survey_.summary();
    out.running = running_ ? 1 : 0;
    out.tracked = u8(st_.tracked);
    out.no_eph = u8(st_.tracked_no_eph);
    out.settling = sv.settling;
    out.corrected = sv.corrected;
    out.iono_source = ionoSource();
    out.iono_changes = static_cast<uint16_t>(st_.iono_changes);
    int age = 0;
    out.iono_age_known = ionoAgeDays(age) ? 1 : 0;
    out.iono_age_days = static_cast<int16_t>(age < -32767 ? -32767 : (age > 32767 ? 32767 : age));
    out.iono_from_rx = (have_iono_ && iono_in_.from_rx != 0) ? 1 : 0;
    out.corr_rms_m = sv.rms_m;
    // the raw measurements put the pad far from the receiver's average
    out.pad_mismatch = (sv.corrected > 0 && !sv.pad_ok && sv.pad_offset_m > 0.0f) ? 1 : 0;
    out.pad_offset_m = sv.pad_offset_m;
    out.fix_suspect = fixcheck_.last().verdict == FixCheck::kFlagged ? 1 : 0;
    double v = 0.0;
    if (running_)
        for (int i = 0; i < 3; ++i)
        {
            const double s = static_cast<double>(ekf_.sigma(RawGnssEKF<float>::kPos + i));
            v += s * s;
        }
    out.pos_sigma_m = static_cast<float>(std::sqrt(v));
}

uint8_t RawGnssShadow::ionoSource() const
{
    if (use_broadcast_)
        return kIonoBroadcast;
    const PadSurvey::Summary& sv = survey_.summary();
    return (sv.corrected > 0 && sv.pad_ok) ? kIonoPad : kIonoNone;
}

void RawGnssShadow::onEpoch(const TimedRawEpoch& e)
{
    if (cfg_.external_build)
        return;                           // the GNSS task's stage sees it (onBuilt)
    st_.epochs++;
    stage_.see(e);
    st_.tracked = stage_.stats().tracked;
    st_.tracked_no_eph = stage_.stats().tracked_no_eph;
    last_timed_ = e.mcu_us != 0;
    // an epoch the filter will not take still tells which satellites are tracked
    if (e.mcu_us == 0)
    {
        st_.epochs_untimed++;
        stage_.noteEpoch(e.epoch);
        return;
    }
    if (!running_)
    {
        st_.epochs_idle++;
        stage_.noteEpoch(e.epoch);
        return;
    }
    if (npending_ == 2)
    {
        dropFront();
        st_.epochs_stale++;
        pend_flags_ |= RGE_STALE;
    }
    pending_[npending_++] = e;
}

// Into the two waiting (the older dropped stale when both are taken): true
// if one was dropped. Inline, so onBuilt still ends in the copy.
__attribute__((always_inline)) inline bool RawGnssShadow::pushBuilt(const BuiltEpoch& b)
{
    const bool full = npend_built_ == 2;
    if (full)
    {
        dropFront();
        st_.epochs_stale++;
        pend_flags_ |= RGE_STALE;
    }
    pend_built_[(pb_head_ + npend_built_) & 1] = b;
    npend_built_++;
    return full;
}

void RawGnssShadow::onBuilt(const BuiltEpoch& b)
{
    if (!cfg_.external_build)
        return;
    if (!running_)
    {
        st_.epochs_stale++;               // built for a filter that has since stopped
        return;
    }
    if (gov_.on())
    {
        govBuilt(b);                      // the cap governor's look at it, then the same as below
        return;
    }
    pushBuilt(b);
}

// The cap governor, an epoch handed over: one on the grid between it and the
// last never came (the handoff or the driver's queue was full, or it was not
// built), and one dropped for it (the two before it not yet taken) is lost
// too.
__attribute__((noinline, cold)) void RawGnssShadow::govBuilt(const BuiltEpoch& b)
{
    if (gov_last_tow_ >= 0.0 && gps_time_diff(b.tow_s, gov_last_tow_) > gov_.config().gap_s)
        gov_.onLoss(t_tick_);
    gov_last_tow_ = b.tow_s;
    if (pushBuilt(b))
        gov_.onLoss(t_tick_);
}

void RawGnssShadow::onMeasStats(const ShadowMeasStats& m)
{
    meas_st_ = m;
    st_.epochs = m.epochs;
    st_.epochs_untimed = m.untimed;
    st_.epochs_idle = m.idle;
    st_.tracked = m.tracked;
    st_.tracked_no_eph = m.tracked_no_eph;
    st_.eph_added = m.eph_added;
    st_.eph_bad = m.eph_bad;
    last_timed_ = m.last_timed != 0;
}

bool RawGnssShadow::takeRelock(ShadowRelock& out)
{
    if (nrelock_ == 0)
        return false;
    out = relock_[0];
    for (int i = 1; i < nrelock_; ++i)
        relock_[i - 1] = relock_[i];
    nrelock_--;
    return true;
}

void RawGnssShadow::relock(int sys, int prn, double tow)
{
    if (!cfg_.external_build)
    {
        stage_.markRelock(sys, prn, tow);
        return;
    }
    if (nrelock_ == kRelockQ)
    {
        for (int i = 1; i < kRelockQ; ++i)
            relock_[i - 1] = relock_[i];
        nrelock_--;
    }
    ShadowRelock& r = relock_[nrelock_++];
    r.sys = static_cast<uint8_t>(sys);
    r.prn = static_cast<uint8_t>(prn);
    r.tow_s = tow;
}

void RawGnssShadow::dropFront()
{
    if (cfg_.external_build)
    {
        pb_head_ ^= 1;                    // its satellites' lock ages were taken when it was built
        npend_built_--;
        return;
    }
    stage_.noteEpoch(pending_[0].epoch);
    pending_[0] = pending_[1];
    npending_--;
}

void RawGnssShadow::gyroOffsets(uint32_t n, const float total[3])
{
    gyro_n_now_ = n;
    for (int i = 0; i < 3; ++i)
        gyro_total_now_[i] = total[i];
}

// The filter's gyro bias was just taken from the seed: in the seed's terms.
void RawGnssShadow::gyroBiasFromSeed()
{
    gyro_n_ = seed_.gyro_shift_n;
    for (int i = 0; i < 3; ++i)
        gyro_total_[i] = seed_.gyro_shift_total[i];
}

// The ticks' offsets are later than the filter's bias: the difference comes
// off it, and off the copies of it (the pad's, the heading fit's).
void RawGnssShadow::gyroBiasCatchUp()
{
    if (!running_ || gyro_n_now_ <= gyro_n_)
        return;
    float d[3];
    for (int i = 0; i < 3; ++i)
    {
        d[i] = gyro_total_now_[i] - gyro_total_[i];
        gyro_total_[i] = gyro_total_now_[i];
        pad_wb_[i] -= d[i];
    }
    gyro_n_ = gyro_n_now_;
    ekf_.shiftGyroBias(d);
    fit_.shiftGyroBias(d);
}

void RawGnssShadow::onImu(const ShadowImu& s, int64_t time64_us)
{
    st_.imu++;
    imu_flags_ = s.flags;
    gyroBiasCatchUp();
    // The launch edge: the pad context, once a flight (PAD_CONTEXT_MSG). Only
    // after a ground tick, so a flight restored in the air takes none.
    if (s.flags & kShadowInFlight)
    {
        if (pcx_armed_)
        {
            pcx_armed_ = false;
            capturePadContext(s.time_us);
        }
    }
    else
    {
        pcx_armed_ = true;
        if (ant_pending_)
            applyAntenna();               // an offset set in flight: back on the ground
    }
    const double t = static_cast<double>(time64_us) * 1.0e-6;
    // A sensor sim's IMU is not the sky's: the shadow stops. The navigation
    // filter flies it -- the sim drops the receiver's raw output, so it has
    // the sim's IMU and barometer and nothing to disagree with them.
    if ((s.flags & kShadowSim) && !cfg_.primary)
    {
        if (running_)
            stop(kStopSim);
        return;
    }
    if (running_)
    {
        if (t <= t_tick_)
        {
            // a repeated stamp (the flight filter skips those too, #440) is
            // not a step; time running back by a second or more is a restart
            if (t_tick_ - t < 1.0)
            {
                st_.imu_repeats++;
                return;
            }
            stop(kStopGap);
        }
        else if (t - t_tick_ > cfg_.max_gap_s)
        {
            // The navigation filter bridges a hole with one long step (on the
            // next tick's specific force and rate, as GpsInsEKF's clamped
            // step does): stopped in flight it could not start again. The
            // shadow stops.
            if (cfg_.primary && t - t_tick_ <= cfg_.max_bridge_s)
                st_.gaps_bridged++;
            else
                stop(kStopGap);
        }
    }
    if (!running_)
    {
        // From the pad, on a tick that says ground; the navigation filter also
        // from a restored flight. The seed comes once a second, so its on-pad
        // flag can lag the launch by up to a second: from it a start in boost
        // took the pad's velocity, about 0, and the vertical was short by the
        // speed at the restart from there on (#1626 N3).
        if (have_seed_ && ((seed_.on_pad && !(s.flags & kShadowInFlight)) || (cfg_.primary && seed_.restore)))
        {
            const double ts = static_cast<double>(unwrap32(seed_.time_us, time64_us)) * 1.0e-6;
            if (std::fabs(t - ts) <= cfg_.seed_max_age_s)
                start(t);
        }
        return;
    }

    // Each tick's specific force and rate, weighted by its time, until
    // min_step_s has passed: the filter steps on their mean (the ticks are
    // themselves boxcar means of the raw IMU, so this is one longer boxcar).
    const double w = t - t_tick_;
    for (int i = 0; i < 3; ++i)
    {
        acc_sum_[i] += w * static_cast<double>(s.acc[i]);
        gyro_sum_[i] += w * static_cast<double>(s.gyro[i]);
    }
    t_tick_ = t;
    if (s.flags & (kShadowGyroRailed | kShadowAccelRailed))
    {
        st_.shock_trips++;
        if (rollTick(s))
        {
            // the roll's rail: the roll runs through it (Config::roll)
            rr_.step_roll = true;
            rr_.step_lost |= s.gyro_lost;
            rr_.t_roll = t;
        }
        else
        {
            shock_step_ = true;
            shock_t_ = t;
        }
    }
    if (t - t_prev_ < cfg_.min_step_s - 1.0e-6)   // a microsecond's slack: 4 x 5 ms is 0.02 s
        return;
    const double span = t - t_prev_;
    float acc[3], gyro[3];
    for (int i = 0; i < 3; ++i)
    {
        acc[i] = static_cast<float>(acc_sum_[i] / span);
        gyro[i] = static_cast<float>(gyro_sum_[i] / span);
        acc_sum_[i] = gyro_sum_[i] = 0.0;
    }

    if (cfg_.dv_check != kDvOff)
    {
        // the Doppler change check's lever-arm allowance: the body's rate now, and its largest since the check
        const float wn = std::sqrt(gyro[0] * gyro[0] + gyro[1] * gyro[1] + gyro[2] * gyro[2]);
        for (int i = 0; i < 3; ++i)
            dv_w_now_[i] = gyro[i];
        if (wn > dv_w_peak_)
            dv_w_peak_ = wn;
    }
    // #1190, #1626 N9: a railed tick in the step, or one up to shock_settle_s
    // before its end: the step's rate is not the body's, so the attitude holds
    bool shock_hold = shock_step_ || t - shock_t_ < cfg_.shock_settle_s;
    shock_step_ = false;
    // the roll through a railed gyro: the mode's form for this step, which
    // holds nothing (Config::roll)
    if (cfg_.roll.on && (rr_.step_roll || ekf_.rollThrough()))
        shock_hold = rollStep(t, shock_hold);
    if (shock_hold)
        st_.shock_held++;
    const int64_t c0 = now();
    ekf_.propagate(acc, gyro, static_cast<float>(span), shock_hold);
    if (cfg_.roll.on)
    {
        if (cfg_.roll.tc_on)
        {
            // the filter's turns at this step, for the counter's roll at an epoch's time (rollAt)
            rr_hist_t_[rr_hist_i_] = t;
            rr_hist_turn_[rr_hist_i_] = ekf_.rollTurned();
            rr_hist_i_ = (rr_hist_i_ + 1) % kRollHist;
            if (rr_hist_n_ < kRollHist)
                rr_hist_n_++;
        }
        rollAfter(t, span, acc, shock_hold, s.flags, time64_us);
    }
    if (static_cast<double>(ekf_.gExcess()) + 1.0 > cfg_.boost_screen_g)
        boost_seen_t_ = ekf_.time();      // the boost screen's window (startJob)
    t_prev_ = t;
    // The descent without the IMU (descent_imu_free): from the apogee call on,
    // while GNSS or the barometer holds its velocity (imu_free_gnss_s); with
    // neither the IMU-coupled filter, and the mode again when one returns
    if (cfg_.descent_imu_free && (s.flags & kShadowInFlight) && (s.flags & kShadowApogee))
    {
        const bool live = cfg_.imu_free_gnss_s <= 0.0 || t - last_meas_t_ <= cfg_.imu_free_gnss_s
                          || t - last_baro_fused_t_ <= cfg_.imu_free_gnss_s;
        if (!ekf_.imuFree() && live)
        {
            ekf_.setImuFree(true);
            st_.imu_free = 1;
            st_.imu_free_t = ekf_.time();
            imu_free_begun_ = true;
        }
        else if (ekf_.imuFree() && !live)
        {
            ekf_.setImuFree(false);
            st_.imu_free = 0;
            st_.imu_free_exits++;
        }
    }
    if (windupRingOn() || (cfg_.dv_check != kDvOff && cfg_.dv_lever_mode == 1))
    {
        // the body's rate over the step (the gyro less its bias): the carrier wind-up's history
        const float* wb = ekf_.gyroBias();
        float wr[3] = {gyro[0] - wb[0], gyro[1] - wb[1], gyro[2] - wb[2]};
        if (ekf_.rollThrough())
        {
            // through a rail: the rate the attitude turned by (the roll's estimate)
            for (int i = 0; i < 3; ++i)
                wr[i] = ekf_.bodyRate()[i];
        }
        if (windupRingOn())
            wu_ring_.push(t, wr);   // the MCU's clock, as each epoch's instant (te)
        if (cfg_.dv_check != kDvOff && cfg_.dv_lever_mode == 1)
        {
            // the change check's lever allowance (dv_lever_mode 1): the nose's own rate in NED, R (w x x), and
            // how fast it changes -- a roll about the nose changes neither (in float: a bound's input)
            dv_nose_.step(ekf_.quat(), wr, static_cast<float>(span));
            const float wp = std::sqrt(wr[1] * wr[1] + wr[2] * wr[2]);
            if (wp > dv_wp_peak_)
                dv_wp_peak_ = wp;
        }
    }
    if (gov_.on())
        govImu(s.flags, t);
    // Where the flight filter levels: on the ground at g's size (not on a
    // motor burning before the launch detector says so); in flight (under a
    // chute) only once steady and at g's size (LevelGate.h)
    levelled_ = false;
    const bool ground = !(s.flags & kShadowInFlight);
    if (!ground) flown_ = true;   // the coast release acts only in flight (#1767)
    level_gate_.onStep(t, acc);
    if (s.flags & kShadowLevel)
    {
        if (ground ? level_gate_.gSized(acc) : level_gate_.allow(t, acc))
        {
            ekf_.updateAccelLevel(acc);
            levelled_ = true;
            st_.levels++;
        }
        else
        {
            st_.levels_held++;
        }
    }
    // The barometer's latest sample
    if (have_baro_)
    {
        have_baro_ = false;
        applyBaro(t, s.flags);
    }
    // The navigation filter on the ground: the magnetometer as a heading
    if (have_mag_)
    {
        have_mag_ = false;
        // the accelerometer is its tilt reference: gravity only, g's size
        if (cfg_.primary && ground && level_gate_.gSized(acc))
            applyMag(t, acc);
    }
    // The Doppler change check's heading allowance (dv_hdg_unset_deg): on the
    // pad, whether the heading is the magnetometer's as the launch edge judges
    // it (stepHeading); in flight, and once landed, as the launch left it
    if (cfg_.dv_check != kDvOff && cfg_.dv_hdg_unset_deg > 0.0)
    {
        if (ground && !(s.flags & kShadowLanded))
            dv_hdg_known_ = cfg_.primary && mag_fused_run_ > 0 && t - last_mag_fused_t_ <= cfg_.heading_mag_recent_s;
        st_.dv_hdg_unset = dv_hdg_known_ ? 0 : 1;
    }
    // Zero velocity once landed, and the navigation filter's on the pad while
    // still: on the rig (r4) the receiver lost the sky 87 s before launch and,
    // with nothing to hold it, the filter's horizontal velocity drifted to
    // 1.5 m/s on the pad, 150 m before it left. Still is the levelling's g's
    // size (not a motor burning before the launch verdict) and little rotation
    // (not the rocket being carried to the rail).
    const bool landed = (s.flags & kShadowLanded) != 0;
    const bool still_on_pad = cfg_.primary && cfg_.pad_zupt && ground && !landed && level_gate_.gSized(acc)
                              && gyro[0] * gyro[0] + gyro[1] * gyro[1] + gyro[2] * gyro[2]
                                     < static_cast<float>(cfg_.still_rate_rps * cfg_.still_rate_rps);
    if ((landed || still_on_pad) && t >= next_zupt_t_)
    {
        // on a schedule, so the steps' own spacing averages out
        ekf_.updateZeroVelocity(static_cast<float>(cfg_.zupt_sigma_mps));
        next_zupt_t_ = t - next_zupt_t_ > cfg_.zupt_period_s ? t + cfg_.zupt_period_s
                                                            : next_zupt_t_ + cfg_.zupt_period_s;
        if (landed)
            st_.zupts++;
        else
            st_.pad_zupts++;
    }
    const int64_t c1 = now();
    const uint32_t step_us = static_cast<uint32_t>(c1 - c0);
    st_.step_us_sum += step_us;
    st_.step_n++;
    if (step_us > st_.step_us_max)
        st_.step_us_max = step_us;
    prop_sum_ += step_us;
    prop_n_++;

    stepHeading(t, acc, gyro, static_cast<float>(span), s.flags);
    // The EKF's hdg_obs_mode where its scope says, before this step's epochs
    if (cfg_.ekf.hdg_obs_mode != 0 && cfg_.heading_obs_scope != kObsEverywhere)
    {
        if (ground)
            obs_apogee_ = false;
        else if (s.flags & kShadowApogee)
            obs_apogee_ = true;
        ekf_.setHdgObsOn(!ground && (cfg_.heading_obs_scope == kObsFlight || !obs_apogee_));
    }

    // the pad: the flight filter's attitude (and, before an epoch of our
    // own, its position and velocity), once a resync_period_s
    if (!cfg_.primary && have_seed_ && seed_.on_pad && !(s.flags & kShadowInFlight)
        && t - last_resync_t_ >= cfg_.resync_period_s)
    {
        const double ts = static_cast<double>(unwrap32(seed_.time_us, time64_us)) * 1.0e-6;
        if (std::fabs(t - ts) <= cfg_.seed_max_age_s)
            resync(t);
    }

    applyDueEpochs(t, s.flags);
    applyDueFixes(t);

    const double* lla = ekf_.lla();
    const float* v = ekf_.velNed();
    if (!std::isfinite(lla[0]) || !std::isfinite(lla[1]) || !std::isfinite(lla[2])
        || !std::isfinite(v[0]) || !std::isfinite(v[1]) || !std::isfinite(v[2]))
    {
        stop(kStopNotFinite);
        return;
    }
    if (have_seed_ && seed_.on_pad && !(s.flags & kShadowInFlight))
    {
        // a rough distance: the pad is never near a pole
        const double dn = (lla[0] - seed_.lla[0]) * 6.371e6;
        const double de = (lla[1] - seed_.lla[1]) * 6.371e6 * std::cos(seed_.lla[0]);
        const double dd = lla[2] - seed_.lla[2];
        if (dn * dn + de * de + dd * dd > cfg_.pad_reset_m * cfg_.pad_reset_m)
        {
            // The navigation filter's seed is the receiver's fix at its init,
            // never updated: with that fix 500 m off, the raw epochs pulling
            // the filter to the truth stopped it, and it started again from
            // the same fix, over and over (#1626 N3). Counted, not stopped. The
            // shadow starts again from the flight filter's next seed.
            if (cfg_.primary)
            {
                st_.far_steps++;
            }
            else
            {
                stop(kStopFar);
                return;
            }
        }
    }

    if (t >= next_log_t_)
    {
        fillLog(s.time_us, s.flags);
        next_log_t_ += cfg_.log_period_s;
        if (next_log_t_ <= t)
            next_log_t_ = t + cfg_.log_period_s;
    }
}

// ---- The roll through a railed gyro (Config::roll, RollThrough.h)

// A railed tick that is the roll's: in flight, the gyro railed on body x
// (the nose) and not on body z, no accelerometer rail. Anything else (a
// shock, a tumble railing chip z, no axes known) holds as before.
__attribute__((noinline, cold)) bool RawGnssShadow::rollTick(const ShadowImu& s) const
{
    return cfg_.roll.on && (s.flags & kShadowInFlight) && (s.flags & kShadowGyroRailed)
           && !(s.flags & kShadowAccelRailed) && (s.gyro_lost & 0x01) && !(s.gyro_lost & 0x04);
}

// The step's form while a roll's rail lasts; returns the step's shock hold
// (false while the mode runs: it holds nothing).
__attribute__((noinline, cold)) bool RawGnssShadow::rollStep(double t, bool shock_hold)
{
    const RollThroughProfile& p = cfg_.roll;
    constexpr double kTwoPi = 6.283185307179586;
    const bool roll = rr_.step_roll;
    const uint8_t lost = rr_.step_lost;
    rr_.step_roll = false;
    rr_.step_lost = 0;
    if (!ekf_.rollThrough())
    {
        if (!roll)
            return shock_hold;
        if (!rr_.have_rate)
        {
            // no good rate to start from (a rail at the launch, after a
            // shock): held as before
            st_.roll_no_rate++;
            return true;
        }
        ekf_.enterRollThrough(rr_.rate, static_cast<float>(p.rate_sigma0_revs * kTwoPi),
                              static_cast<float>(p.rate_walk_revs * kTwoPi),
                              static_cast<float>(p.rate_cap_revs * kTwoPi),
                              static_cast<float>(p.roll_walk_deg / kRad2Deg));
        rr_.seed = rr_.rate;
        rr_.t_meas = t;
        rr_.rej_mag = rr_.rej_cen = 0;
        rr_.next_mag_t = -1.0e9;
        rr_.cen_sum = rr_.cen_t = 0.0;
        rr_.cen_ok = p.cen_on && rr_fit_.solve(p);
        // the turn counter carries on from the last epoch before the rail
        // (tc_t_prev and tc_roll_prev kept): its counts start from the gyro's
        // roll there; the magnetometer's offset against it starts over
        rr_.t_tc_ok = -1.0e9;
        rr_.mag_d = rr_.mag_d_s = rr_.mag_d_w = rr_.mag_d_f = rr_.mag_off = 0.0;
        rm_hist_n_ = rm_hist_i_ = 0;
        st_.roll_mag_off_deg = st_.roll_mag_off_sigma_deg = 0.0f;
        if (p.tc_on)
        {
            const RollTurnCounter::Check& c = rr_tc_.check();
            const int ready = rr_tc_.learnedSats(t, 0.5);
            st_.roll_tc_ready = static_cast<uint8_t>(ready > 255 ? 255 : ready);
            st_.roll_tc_agree = c.agree;
            st_.roll_tc_against = c.against;
            st_.roll_tc_neither = c.neither;
            st_.roll_tc_bad = c.excluded;
            double k = 0.0, sk = 0.0;
            const bool fit = RollTurnCounter::kFit(p, c.sxx, c.sxy, k, sk);
            st_.roll_tc_k = fit ? static_cast<float>(k) : 0.0f;
            st_.roll_tc_k_sigma = fit ? static_cast<float>(sk) : 0.0f;
        }
        st_.roll_entries++;
        st_.roll_seed_revs = static_cast<float>(rr_.rate / kTwoPi);
        st_.roll_fit_r_mm = rr_.cen_ok ? static_cast<float>(rr_fit_.r * 1000.0) : 0.0f;
        st_.roll_fit_res = rr_.cen_ok ? static_cast<float>(rr_fit_.res_rms) : 0.0f;
    }
    else if (!roll && !shock_hold && t - rr_.t_roll >= p.exit_settle_s)
    {
        // the gyro back under its rail: its rate is a measurement again
        ekf_.exitRollThrough();
        rr_.have_rate = false;   // the next good step's
        st_.roll_exits++;
        return false;
    }
    // a shock besides (an accelerometer's rail, chip z's): both transverse
    // axes lost, at the shock hold's rate
    const bool nose_only = t - rr_.t_meas > p.no_meas_s;
    if (shock_hold)
    {
        ekf_.setRollStep(0x06, static_cast<float>(RawGnssEKF<float>::kShockHoldRateSigma), nose_only);
        st_.roll_shock_steps++;
    }
    else
        ekf_.setRollStep(static_cast<uint8_t>(lost & 0x06), static_cast<float>(p.lost_rate_dps / kRad2Deg),
                         nose_only);
    st_.roll_steps++;
    if (nose_only)
        st_.roll_nose_only++;
    return false;
}

// The magnetometer's angle against the counter's at an epoch te: both rolls
// less the filter's turns at their times (rollTurned, which no correction
// moves), the magnetometer's taken between its samples either side of te
// (over those 50 ms a rate's error turns it nearly in a line), so the
// difference is the magnetometer's against the counter's whatever the filter
// has made of either. Averaged over tc_mag_tau_s; the offset, once it has run
// tc_mag_min_s, kept only as far as it stands out of its noise (tc_mag_z).
__attribute__((noinline, cold)) void RawGnssShadow::rollMagOffset(double te, double x_c, double w, double f,
                                                                  double dt)
{
    const RollThroughProfile& p = cfg_.roll;
    constexpr double kPi = 3.14159265358979323846;
    if (!(dt > 0.0) || !std::isfinite(x_c))
        return;
    int j0 = -1, j1 = -1;   // the samples either side of te
    for (int k = 0; k < rm_hist_n_; ++k)
    {
        if (rm_hist_t_[k] <= te && (j0 < 0 || rm_hist_t_[k] > rm_hist_t_[j0]))
            j0 = k;
        if (rm_hist_t_[k] >= te && (j1 < 0 || rm_hist_t_[k] < rm_hist_t_[j1]))
            j1 = k;
    }
    if (j0 < 0 || j1 < 0 || rm_hist_t_[j1] - rm_hist_t_[j0] > 2.5 * p.mag_period_s)
        return;   // none either side, or one missed past a sample's gap
    const auto wrapPi = [&](double a) {
        while (a > kPi)
            a -= 2.0 * kPi;
        while (a < -kPi)
            a += 2.0 * kPi;
        return a;
    };
    const double span = rm_hist_t_[j1] - rm_hist_t_[j0];
    const double fr = span > 0.0 ? (te - rm_hist_t_[j0]) / span : 0.0;
    const double x0 = static_cast<double>(rm_hist_x_[j0]);
    const double x = x0 + fr * wrapPi(static_cast<double>(rm_hist_x_[j1]) - x0) - x_c;
    double d = x - rr_.mag_d;
    while (d > kPi)
        d -= 2.0 * kPi;
    while (d < -kPi)
        d += 2.0 * kPi;
    rr_.mag_d_s += dt;
    const double k = std::fmin(1.0, rr_.mag_d_s < p.tc_mag_tau_s ? dt / rr_.mag_d_s : dt / p.tc_mag_tau_s);
    rr_.mag_d += k * d;
    while (rr_.mag_d > kPi)
        rr_.mag_d -= 2.0 * kPi;
    while (rr_.mag_d < -kPi)
        rr_.mag_d += 2.0 * kPi;
    // the epoch's noise (the counter's and the sample's own) as an average
    // of independent epochs leaves it; the anchors' as they stand
    const double sm = p.mag_sigma_deg * kPi / 180.0;
    rr_.mag_d_w = (1.0 - k) * (1.0 - k) * rr_.mag_d_w + k * k * (w + sm * sm);
    rr_.mag_d_f = f;
    if (rr_.mag_d_s < p.tc_mag_min_s)
        return;
    const double D = rr_.mag_d;
    const double s2 = rr_.mag_d_w + rr_.mag_d_f;
    const double zs2 = p.tc_mag_z * p.tc_mag_z * s2;
    const double D2 = D * D;
    rr_.mag_off = D2 > zs2 ? D * (1.0 - zs2 / D2) : 0.0;
    st_.roll_mag_off_deg = static_cast<float>(rr_.mag_off * 180.0 / kPi);
    st_.roll_mag_off_sigma_deg = static_cast<float>(std::sqrt(s2) * 180.0 / kPi);
}

// The roll at te as the filter now has it (rad, rollAngle's): its roll now
// less the turns its steps made since te (rollTurned, interpolated from the
// steps' history), so a rate that changed since te is what turned it, not the
// rate now held back over age = now - te; that only past the history.
__attribute__((noinline, cold)) double RawGnssShadow::rollAt(double te) const
{
    const double now = ekf_.rollAngle();
    const double age = ekf_.time() - te;
    double turned = 0.0;
    bool found = false;
    for (int k = 0; k + 1 < rr_hist_n_ && !found; ++k)
    {
        // newest first: entries j1 (newer) and j0 (the one before it)
        const int j1 = (rr_hist_i_ - 1 - k + 2 * kRollHist) % kRollHist;
        const int j0 = (j1 - 1 + kRollHist) % kRollHist;
        const double t1 = rr_hist_t_[j1], t0 = rr_hist_t_[j0];
        if (k == 0 && te >= t1)
        {
            turned = static_cast<double>(ekf_.rollRate()) * (te - t1) + rr_hist_turn_[j1];   // past the last step
            found = true;
        }
        else if (te >= t0 && te <= t1 && t1 > t0)
        {
            const double f = (te - t0) / (t1 - t0);
            turned = rr_hist_turn_[j0] + f * (rr_hist_turn_[j1] - rr_hist_turn_[j0]);
            found = true;
        }
    }
    if (!found)
        return now - static_cast<double>(ekf_.rollRate()) * age;
    return now - (ekf_.rollTurned() - turned);
}

__attribute__((noinline, cold)) int RawGnssShadow::rollApplied(int r, int& rej, double t)
{
    if (r == 1)
    {
        rej = 0;
        rr_.t_meas = t;
    }
    else if (r == 0)
        rej++;
    return r;
}

// After the step: outside the mode, the gyro's roll rate and the
// centripetal's fit; in it, the centripetal rate and the magnetometer.
__attribute__((noinline, cold)) void RawGnssShadow::rollAfter(double t, double span, const float acc[3], bool held,
                                                              uint8_t flags, int64_t time64_us)
{
    const RollThroughProfile& p = cfg_.roll;
    constexpr double kTwoPi = 6.283185307179586;
    const bool in_flight = (flags & kShadowInFlight) != 0;
    const double across = std::sqrt(static_cast<double>(acc[1]) * acc[1] + static_cast<double>(acc[2]) * acc[2]);
    if (!ekf_.rollThrough())
    {
        if (!in_flight)
        {
            rr_.have_rate = false;
            rr_fit_.reset();
        }
        else if (!held)
        {
            // a good step: its roll rate (the mode's seed), and the fit
            rr_.rate = ekf_.rollRate();
            rr_.have_rate = std::isfinite(rr_.rate);
            const double w = std::fabs(static_cast<double>(rr_.rate));
            if (p.cen_on && w >= p.cen_fit_lo_revs * kTwoPi)
                rr_fit_.add(w, across);
        }
        // samples older than the mode could take
        while (rr_nmag_ > 0
               && t - static_cast<double>(unwrap32(rr_mag_[0].time_us, time64_us)) * 1.0e-6 > 0.1)
        {
            for (int k = 1; k < rr_nmag_; ++k)
                rr_mag_[k - 1] = rr_mag_[k];
            rr_nmag_--;
        }
        return;
    }
    const float gate = static_cast<float>(p.gate_chi2);
    const double walk = p.rate_walk_revs * kTwoPi;
    float nis = 0.0f;
    // the centripetal rate over its window, signed as the rate it started from
    rr_.cen_sum += across * span;
    rr_.cen_t += span;
    if (rr_.cen_t >= p.cen_period_s)
    {
        const double a = rr_.cen_sum / rr_.cen_t;
        rr_.cen_sum = rr_.cen_t = 0.0;
        const double w = rr_.cen_ok ? rr_fit_.rate(a) : 0.0;
        if (w >= p.cen_min_revs * kTwoPi)
        {
            const float z = static_cast<float>(rr_.seed < 0.0f ? -w : w);
            // its noise, and the walk over the window it is the mean of
            const double sc = p.cen_sigma_revs * kTwoPi;
            const float R = static_cast<float>(sc * sc + walk * walk * p.cen_period_s / 3.0);
            int r = rollApplied(ekf_.updateRollRate(z, R, gate, &nis), rr_.rej_cen, t);
            if (r == 0 && rr_.rej_cen >= p.reject_persist)
            {
                const double cap = p.rate_cap_revs * kTwoPi;
                ekf_.widenRoll(0.0f, static_cast<float>(cap * cap));
                st_.roll_widen++;
                r = rollApplied(ekf_.updateRollRate(z, R, gate, &nis), rr_.rej_cen, t);
            }
            if (r == 1)
                st_.roll_cen++;
            else if (r == 0)
                st_.roll_cen_rej++;
        }
    }
    // the magnetometer's samples the filter's time has reached, in order
    while (rr_nmag_ > 0)
    {
        const ShadowMag m = rr_mag_[0];
        const double ts = static_cast<double>(unwrap32(m.time_us, time64_us)) * 1.0e-6 - p.mag_delay_s;
        const double age = t - ts;
        if (age < 0.0)
            break;
        for (int k = 1; k < rr_nmag_; ++k)
            rr_mag_[k - 1] = rr_mag_[k];
        rr_nmag_--;
        if (age > 0.1 || ts < rr_.next_mag_t)
            continue;
        rr_.next_mag_t = ts + p.mag_period_s;
        rollMag(m, age, t);
    }
}

// One magnetometer sample as the roll's angle: the field across the nose
// against the pad's model turned into the body
__attribute__((noinline, cold)) void RawGnssShadow::rollMag(const ShadowMag& m, double age, double t)
{
    const RollThroughProfile& p = cfg_.roll;
    // a field model (the pad's), a hard iron taken out, no pyro current
    if (!have_seed_ || !seed_.have_declination || !seed_.have_dip || !(seed_.field_ut > 1.0f)
        || (m.flags & (kShadowMagCalibrated | kShadowMagSim)) == 0 || (m.flags & kShadowMagCurrent))
    {
        st_.roll_mag_skip++;
        return;
    }
    const double F = seed_.field_ut;
    const double mm = std::sqrt(static_cast<double>(m.mag[0]) * m.mag[0] + static_cast<double>(m.mag[1]) * m.mag[1]
                                + static_cast<double>(m.mag[2]) * m.mag[2]);
    if (!(std::fabs(mm - F) <= cfg_.mag_field_tol * F))
    {
        st_.roll_mag_skip++;
        return;
    }
    const double cd = std::cos(static_cast<double>(seed_.dip_rad));
    const float b[3] = {static_cast<float>(F * cd * std::cos(static_cast<double>(seed_.declination_rad))),
                        static_cast<float>(F * cd * std::sin(static_cast<double>(seed_.declination_rad))),
                        static_cast<float>(F * std::sin(static_cast<double>(seed_.dip_rad)))};
    // the sample referred to the turn counter: turned about the nose by the
    // offset learned against it (the field's angle psi grows by mag_off, so
    // the roll it implies drops by it)
    float mc[3] = {m.mag[0], m.mag[1], m.mag[2]};
    if (rr_.mag_off != 0.0)
    {
        const double co = std::cos(rr_.mag_off), so = std::sin(rr_.mag_off);
        mc[1] = static_cast<float>(co * m.mag[1] - so * m.mag[2]);
        mc[2] = static_cast<float>(so * m.mag[1] + co * m.mag[2]);
    }
    // the angle's noise, the hard iron left across the field, the delay's error at the rate
    const double rho = std::sqrt(static_cast<double>(m.mag[1]) * m.mag[1] + static_cast<double>(m.mag[2]) * m.mag[2]);
    const double sm = p.mag_sigma_deg / kRad2Deg;
    const double hi = rho > 0.0 ? p.mag_hard_iron_ut / rho : 1.0;
    const double dr = p.mag_delay_sigma_s * static_cast<double>(ekf_.rollRate());
    const float R = static_cast<float>(sm * sm + hi * hi + dr * dr);
    const float gate = static_cast<float>(p.gate_chi2);
    const float min_cross = static_cast<float>(p.mag_min_cross_ut);
    const float along = static_cast<float>(cfg_.mag_field_tol * F);
    float nis = 0.0f, y = 0.0f;
    const double corr = ekf_.rollAngle() - ekf_.rollTurned();   // the filter's corrections so far
    int r = ekf_.updateRollMag(b, mc, static_cast<float>(age), R, gate, min_cross, along, &nis, &y);
    if (r < 0)
    {
        st_.roll_mag_skip++;
        return;
    }
    if (p.tc_on)
    {
        // the roll the raw sample implies (a roll error turns the field's
        // angle the other way) less the filter's turns at its time: the
        // filter's roll then is its turns plus its corrections
        rm_hist_t_[rm_hist_i_] = ekf_.time() - age;
        rm_hist_x_[rm_hist_i_] = static_cast<float>(corr + rr_.mag_off - static_cast<double>(y));
        rm_hist_i_ = (rm_hist_i_ + 1) % kRollMagHist;
        if (rm_hist_n_ < kRollMagHist)
            rm_hist_n_++;
    }
    r = rollApplied(r, rr_.rej_mag, t);
    if (r == 0 && rr_.rej_mag >= p.reject_persist)
    {
        if (p.tc_on && t - rr_.t_tc_ok <= p.no_meas_s)
        {
            // the turn counter running, and the field refused against it: the
            // field is what is off (its delay, a hard iron, a current), not the
            // roll the counter carries from the gyro's
            st_.roll_mag_no_widen++;
            rr_.rej_mag = 0;
        }
        else
        {
            // the roll lost (a spin-up the walk could not follow): taken from
            // the field again, as unknown
            const double h = 0.5 * 3.14159265358979323846;
            ekf_.widenRoll(static_cast<float>(h * h), 0.0f);
            st_.roll_widen++;
            r = rollApplied(ekf_.updateRollMag(b, mc, static_cast<float>(age), R, gate, min_cross, along, &nis),
                            rr_.rej_mag, t);
        }
    }
    if (r == 1)
        st_.roll_mag++;
    else if (r == 0)
        st_.roll_mag_rej++;
}

// The two-band carrier turn counter (RollTurnCounter), an epoch age old:
// outside the mode each near-axis satellite's count is anchored on the gyro's
// roll (its offset and its ionosphere drift learned against the gyro's turns,
// the wind-up's sign and size checked); in it, each anchored satellite's
// count is a roll at the epoch. A satellite the gate refuses reject_persist
// times running is anchored again; the counter never widens the roll. Its
// gyro-anchored rolls are what the magnetometer's offset is learned against.
__attribute__((noinline, cold)) void RawGnssShadow::rollTurns(double age, double t)
{
    // the nose in ECEF: body x into NED by the attitude, NED into ECEF at the filter's place
    const float* q = ekf_.quat();
    const double w = q[0], x = q[1], y = q[2], z = q[3];
    const double nn[3] = {1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y + w * z), 2.0 * (x * z - w * y)};
    const double* lla = ekf_.lla();
    const double sp = std::sin(lla[0]), cp = std::cos(lla[0]), sl = std::sin(lla[1]), cl = std::cos(lla[1]);
    const double nose[3] = {-sp * cl * nn[0] - sl * nn[1] - cp * cl * nn[2],
                            -sp * sl * nn[0] + cl * nn[1] - cp * sl * nn[2], cp * nn[0] - sp * nn[2]};
    double r[3] = {built_.r_approx[0], built_.r_approx[1], built_.r_approx[2]};
    if (r[0] == 0.0 && r[1] == 0.0 && r[2] == 0.0)
        geo_to_ecef(lla[0], lla[1], lla[2], r);
    RollTurnCounter::In ins[TimedRawEpoch::kMaxL5];
    int n = 0;
    for (int i = 0; i < built_.n_gf && n < TimedRawEpoch::kMaxL5; ++i)
    {
        const GfStep& g = built_.gf[i];
        const RawMeas* m = nullptr;
        for (int k = 0; k < built_.n; ++k)
            if (built_.meas[k].sys == g.sys && built_.meas[k].prn == g.prn && built_.meas[k].band == kBandL1)
            {
                m = &built_.meas[k];
                break;
            }
        if (m == nullptr)
            continue;   // no orbit for it this epoch (capped out): no line of sight
        double los[3] = {m->sat_pos[0] - r[0], m->sat_pos[1] - r[1], m->sat_pos[2] - r[2]};
        const double ln = std::sqrt(los[0] * los[0] + los[1] * los[1] + los[2] * los[2]);
        if (!(ln > 0.0))
            continue;
        RollTurnCounter::In& in = ins[n++];
        in.sys = g.sys;
        in.prn = g.prn;
        in.gf_d_m = g.gf_d_m;
        in.dt_s = g.dt_s;
        in.cos_alpha = (los[0] * nose[0] + los[1] * nose[1] + los[2] * nose[2]) / ln;
    }
    rollTurnsOn(ins, n, age, t);
}

// The counter's intervals of one epoch (rollTurns' lines of sight on the
// nose), an epoch age old
__attribute__((noinline, cold)) void RawGnssShadow::rollTurnsOn(const RollTurnCounter::In* ins, int n, double age,
                                                                double t)
{
    const RollThroughProfile& p = cfg_.roll;
    if (!p.on || !p.tc_on)
        return;
    const double te = t - age;
    // the roll at the epoch's time as the filter has it (rollAt); the
    // EKF's update holds the rate back over age, so a roll measured at te is
    // handed over shifted by the difference
    const auto rollThen = [&]() { return rollAt(te); };
    const auto heldBack = [&]() { return ekf_.rollAngle() - static_cast<double>(ekf_.rollRate()) * age; };
    const double then0 = rollThen();
    const double turned0 = then0 - ekf_.rollAngle() + ekf_.rollTurned();   // the filter's turns at te
    const double var0 = static_cast<double>(ekf_.rollVar());
    const bool have_prev = rr_.tc_t_prev > -1.0e8;
    const float gate = static_cast<float>(p.gate_chi2);
    double lt_sum = 0.0, lt_dt = 0.0;   // the gyro-anchored rolls less the turns at te, for the magnetometer's offset
    double lt_w = 0.0, lt_f = 0.0;      //   their variances' parts (Out's white_var, fixed_var)
    int lt_n = 0;
    for (int i = 0; i < n; ++i)
    {
        const RollTurnCounter::In& in = ins[i];
        // the roll over the interval, as the filter turned it: only where
        // the last epoch's end is this interval's start
        const bool same = have_prev && std::fabs(te - rr_.tc_t_prev - in.dt_s) <= 0.05;
        const double droll = turned0 - rr_.tc_roll_prev;   // the filter's turns over it, no correction's
        if (!ekf_.rollThrough())
        {
            rr_tc_.learn(p, in, same, droll, then0, var0, te);
            continue;
        }
        const RollTurnCounter::Out o =
            rr_tc_.step(p, in, same ? droll : 0.0, rollThen(), static_cast<double>(ekf_.rollVar()), te);
        if (o.repaired)
            st_.roll_tc_repairs++;
        if (o.kind == RollTurnCounter::Out::kExcluded)
            st_.roll_tc_excluded++;
        else if (o.kind == RollTurnCounter::Out::kAnchored)
        {
            st_.roll_tc_anchors++;
            if (o.slip)
                st_.roll_tc_slips++;
        }
        if (o.kind != RollTurnCounter::Out::kRoll)
            continue;
        float nis = 0.0f;
        const float R = static_cast<float>(o.sigma_rad * o.sigma_rad);
        int dummy = 0;   // the counter keeps its refusals by satellite
        const double z = o.roll_rad + (heldBack() - rollThen());
        const int res = rollApplied(ekf_.updateRollAngle(z, static_cast<float>(age), R, gate, &nis), dummy, t);
        if (res == 1)
        {
            // no widening on the counter's refusals: a satellite refused
            // running is anchored again (its count is what is off)
            rr_tc_.accepted(in.sys, in.prn);
            rr_.t_tc_ok = t;
            st_.roll_tc++;
            if (o.learned)
            {
                st_.roll_tc_learned++;
                lt_sum += o.roll_rad - turned0;
                lt_w += o.white_var;
                lt_f += o.fixed_var;
                lt_dt = in.dt_s;
                lt_n++;
            }
        }
        else if (res == 0)
        {
            st_.roll_tc_rej++;
            if (rr_tc_.refused(p, in.sys, in.prn))
                st_.roll_tc_reanchors++;
        }
    }
    if (lt_n > 0 && p.mag_on)
    {
        // the epoch's mean, its noise into the average's as an average of
        // independent epochs takes it; the anchors' (fixed) as they stand,
        // all averaged over the satellites (each its own anchor)
        const double nn = static_cast<double>(lt_n) * lt_n;
        rollMagOffset(te, lt_sum / lt_n, lt_w / nn, lt_f / nn, lt_dt);
    }
    rr_.tc_roll_prev = turned0;
    rr_.tc_t_prev = te;
}

// The cap governor's boost, each IMU step: armed on the pad (PRELAUNCH, so
// no epoch built for the launch's first jobs is above the floor), the launch
// edge, and the boost screen's own test (the IMU past boost_screen_g within
// its window, before the apogee call) whether the screen runs or not.
__attribute__((noinline, cold)) void RawGnssShadow::govImu(uint8_t imu_flags, double t)
{
    const bool in_flight = (imu_flags & kShadowInFlight) != 0;
    if ((in_flight && !gov_in_flight_) || (!in_flight && (imu_flags & kShadowPrelaunch))
        || (!(imu_flags & kShadowApogee) && cfg_.boost_screen_g > 0.0
            && ekf_.time() - boost_seen_t_ <= cfg_.boost_screen_window_s))
        gov_.onBoost(t);
    gov_in_flight_ = in_flight;
}

void RawGnssShadow::start(double t)
{
    const double t_stopped = t_tick_;     // the last step before a stop, for a restart's hold-out (#1795)
    const float v[3] = {seed_.vel_ned[0], seed_.vel_ned[1], seed_.vel_ned[2]};
    ekf_.init(seed_.lla, v, seed_.quat, t);
    // The flight filter's attitude is taken as known. The navigation filter's
    // seed on the pad is only the accelerometer's tilt and a guess at the
    // heading: its covariance stays the start's (p0_att about north and east,
    // p0_hdg about the seed's vertical, #1626 N10) for the levelling and the
    // magnetometer to settle.
    restored_ = cfg_.primary && !seed_.on_pad && seed_.restore;
    start_gen_ = seed_.start_gen;
    // A reboot's restore: the pad's height and the launch (applyBaro), kept
    // here because the seed is overwritten each second (#1626 N1)
    restore_pad_ = restored_ && seed_.has_pad_height && std::isfinite(seed_.pad_height_m);
    restore_pad_h_ = restore_pad_ ? seed_.pad_height_m : 0.0;
    restore_launch_ = restored_ && seed_.has_since_launch && std::isfinite(seed_.since_launch_s)
                      && seed_.since_launch_s >= 0.0f;
    restore_launch_t_ = 0.0;
    if (restore_launch_)
    {
        const double ts =
            static_cast<double>(unwrap32(seed_.time_us, static_cast<int64_t>(t * 1.0e6))) * 1.0e-6;
        restore_launch_t_ = ts - static_cast<double>(seed_.since_launch_s);
    }
    fit_.reset();
    fit_ground_ = !restored_;
    fit_flight_ = false;
    handed_ = false;
    hdg_unset_ = false;
    hdg_apogee_ = false;
    launch_seen_ = false;
    imu_free_begun_ = false;
    flown_ = false;
    // Act's attitude gate: on the pad the ground's (whatever a run that
    // stopped in flight left); a restored flight, with no launch edge to set
    // it, the flight's -- whole from launch, else the heading's, and the
    // apogee call (which the snapshot restores) opens it whole at the first
    // step after.
    gate_full_ = false;
    obs_apogee_ = false;
    boost_seen_t_ = -1.0e9;
    vert_latch_ = false;
    vert_steady_n_ = 0;
    vert_doubt_until_ = -1.0e9;
    dvReset();
    dv_coast_fused_ = false;
    dv_taken_[0] = dv_taken_[1] = dv_taken_[2] = 0.0;
    wu_ring_.reset();
    wu_mon_.reset();
    wu_mon_.setTau(cfg_.windup_monitor_tau_s);
    n_g_held_ = 0;
    att_hold_until_ = -1.0e9;
    rot_skip_until_ = -1.0e9;
    pr_period_k_ = -1;
    last_code_ = RawGnssStats();
    fit_last_te_ = -1.0;
    if (cfg_.heading_mode == kHeadingAct)
    {
        if (restored_)
            setFlightGate(cfg_.heading_gate == kGateFullLaunch);
        else
            setGroundGate();
    }
    if (!cfg_.primary || restored_)
        ekf_.setQuaternion(seed_.quat);
    ekf_.seedGyroBias(seed_.gyro_bias, seed_.gyro_bias_still != 0);
    gyroBiasFromSeed();
    if (restored_)
    {
        st_.restores++;
        // A restored flight is the snapshot's state seconds later: the reboot's
        // gap was flown on nothing, so where it is, how fast and its attitude
        // are only roughly the snapshot's (restore_*_sigma), not known to the
        // start's p0 or setQuaternion's 1e-6. Its accelerometer bias is the
        // snapshot's, not zero (restore_seed_bias).
        if (cfg_.restore_pos_sigma_m > 0.0 || cfg_.restore_vel_sigma_mps > 0.0 || cfg_.restore_att_sigma_deg > 0.0)
            ekf_.inflateRestoreSigmas(static_cast<float>(cfg_.restore_pos_sigma_m),
                                      static_cast<float>(cfg_.restore_vel_sigma_mps),
                                      static_cast<float>(cfg_.restore_att_sigma_deg / kRad2Deg));
        if (cfg_.restore_seed_bias && seed_.has_accel_bias)
            ekf_.setAccelBias(seed_.accel_bias);
    }
    running_ = true;
    own_fix_ = false;
    t_prev_ = t;
    t_tick_ = t;
    for (int i = 0; i < 3; ++i)
        acc_sum_[i] = gyro_sum_[i] = 0.0;
    shock_step_ = false;                  // a hold belongs to the run that tripped it
    shock_t_ = -1.0e9;
    rr_ = RollRun();                      // and a roll through a rail, and its fit
    rr_fit_.reset();
    rr_hist_n_ = rr_hist_i_ = 0;
    rm_hist_n_ = rm_hist_i_ = 0;
    rr_nmag_ = 0;
    rr_tc_.reset();
    last_resync_t_ = t;
    next_log_t_ = t;
    job_.active = false;
    npending_ = 0;
    npend_built_ = 0;
    nfix_ = 0;
    satcheck_.reset();                    // a new filter: nothing to take differences from
    fixcheck_.reset();
    level_gate_.reset();
    levelled_ = false;
    have_baro_ = false;
    // #1795: a restart in flight (the navigation filter stopped and started
    // again on its last good state, RawNavAdapter::restartFromLastGood) is a
    // restore to this object, which lives on through it. It keeps the
    // barometer's offset this object already has (learned on the pad, or
    // taken at a reboot's restore) and, once frozen, the hold-out's time since
    // launch. Taken afresh, at the first sample after the restart, the offset
    // took in the static port's error at that speed (about 90 m at 150 m/s
    // near 1,000 m, by the issue's estimate) and the height kept it to
    // landing, and the hold-out ran 30 s from the restart. A stop on the IMU
    // clock running back starts again at an earlier time: the launch time
    // moves back with it, so the time since launch at the stop carries over.
    // With no offset yet (a reboot's restore: a new object; or a filter that
    // stopped before its first sample) it is taken at the first sample, as
    // before; a start on the pad learns it again.
    if (!(restored_ && baro_seen_))
    {
        baro_offset_ = 0.0;
        baro_learn_s_ = 0.0;
        baro_frozen_ = false;
        baro_launch_t_ = 0.0;
        baro_seen_ = false;
    }
    else if (baro_frozen_ && t < t_stopped)
    {
        baro_launch_t_ -= t_stopped - t;
    }
    last_baro_t_ = -1.0;
    next_zupt_t_ = 0.0;
    have_mag_ = false;
    mag_fused_run_ = 0;
    last_mag_fused_t_ = -1.0e9;
    last_aided_t_ = -1.0e9;
    last_meas_t_ = -1.0e9;
    last_baro_fused_t_ = -1.0e9;
    prop_sum_ = 0;
    prop_n_ = 0;
    gov_.reset();
    gov_last_tow_ = -1.0;
    gov_in_flight_ = false;
    st_.starts++;
}

void RawGnssShadow::stop(uint8_t why)
{
    running_ = false;
    job_.active = false;
    for (int i = 0; i < npending_; ++i)
        stage_.noteEpoch(pending_[i].epoch);
    npending_ = 0;
    npend_built_ = 0;
    log_ready_ = false;
    att_log_ready_ = false;
    st_.stops++;
    st_.last_stop = why;
}

void RawGnssShadow::resync(double t)
{
    if (!own_fix_)
    {
        // nothing of its own yet: the whole state from the flight filter, and
        // nothing for the satellite check to take a difference across
        const float v[3] = {seed_.vel_ned[0], seed_.vel_ned[1], seed_.vel_ned[2]};
        ekf_.init(seed_.lla, v, seed_.quat, t);
        satcheck_.reset();
        level_gate_.reset();
    }
    ekf_.setQuaternion(seed_.quat);
    ekf_.seedGyroBias(seed_.gyro_bias, seed_.gyro_bias_still != 0);
    gyroBiasFromSeed();
    last_resync_t_ = t;
    pend_flags_ |= RGE_RESYNC;
    st_.resyncs++;
}

void RawGnssShadow::applyDueEpochs(double t, uint8_t imu_flags)
{
    for (;;)
    {
        if (job_.active)
        {
            workJob(t);
            if (job_.active)
                return;                   // the rest of it at the next step
        }
        int64_t mcu_us = 0;
        if (cfg_.external_build)
        {
            if (npend_built_ == 0)
                return;
            mcu_us = pend_built_[pb_head_].mcu_us;
        }
        else
        {
            if (npending_ == 0)
                return;
            mcu_us = pending_[0].mcu_us;
        }
        const double te = static_cast<double>(mcu_us) * 1.0e-6 - cfg_.epoch_latency_s;
        if (te > t)
            return;                       // the IMU has not reached it yet
        if (t - te > cfg_.max_epoch_age_s)
        {
            st_.epochs_stale++;
            pend_flags_ |= RGE_STALE;
            dropFront();
            if (gov_.on())
                govLoss(t);
            continue;
        }
        startJob(te, imu_flags);
        if (gov_.on())
            govJobStart(t);
    }
}

// The cap governor: an epoch lost on the way (dropped as too late).
__attribute__((noinline, cold)) void RawGnssShadow::govLoss(double t)
{
    gov_.onLoss(t);
}

// The cap governor at a job's start, before any of its units: an epoch the
// boost screen judges is a boost sign (the floor), and a job that starts
// while the boost holds the cap keeps only what a build at the floor would
// have made of an epoch built above it (trimToFloor).
__attribute__((noinline, cold)) void RawGnssShadow::govJobStart(double t)
{
    if (job_.screen)
        gov_.onBoost(t);
    if (built_.floor_trim && gov_.boostHeld(t))
        trimToFloor();
}

// An epoch built at the governor's cap above the floor, its job started in
// the boost: only the measurements of the cap's first sat_cap picks are kept
// (BuiltEpoch::floor_keep), in their order -- the epoch a build at the floor
// would have handed over, measurement for measurement. Nothing of the others
// has reached the filter's per-satellite state yet (the change check's
// previous epoch, the satellite check, the rejection counts, the
// pseudorange's last update): they are left out as the cap leaves out a
// satellite.
__attribute__((noinline, cold)) void RawGnssShadow::trimToFloor()
{
    int k = 0;
    for (int i = 0; i < built_.n; ++i)
    {
        if (((built_.floor_keep >> i) & 1u) == 0)
            continue;
        if (k != i)
        {
            built_.meas[k] = built_.meas[i];
            built_.lock_age_s[k] = built_.lock_age_s[i];
        }
        k++;
    }
    gov_.onTrim(built_.n - k);
    built_.n = k;
    built_.floor_trim = 0;
    built_.floor_keep = 0;
}

// An epoch's work is a job of units: each observation built (here, unless a
// GNSS task built it: external_build), each satellite's line of sight
// (share_los), the checks on the built sky (each satellite's Doppler change
// and their fit, each satellite against the IMU, each piece of the pad
// survey, each measurement's correction: #1626 K3),
// the receiver clock, each satellite fused, and the close. The navigation
// filter does it a slice a step (epoch_slice_us), so the state it publishes
// keeps up with the IMU however many satellites there are: on the rig
// (r7-r9) one pass over 14 satellites held the state 40 ms, a sky of 30
// would be 90 ms. Every unit takes the epoch back by the age it has when it
// runs, which the IMU history covers (1.28 s at 100 steps a second); a job
// epoch_job_max_s old is finished at once.
void RawGnssShadow::startJob(double te, uint8_t imu_flags)
{
    job_.te = te;
    job_.in_flight = (imu_flags & kShadowInFlight) != 0;
    job_.g_peak = static_cast<double>(ekf_.takeGPeak());
    job_.fit_rr = 0;
    // the turning body (RawGnssShadow.h): the rate since the epoch before
    // sets this epoch's allowance on its Dopplers (jobChecks), whether GNSS
    // is held off the attitude for it -- on the filter itself, so the boost
    // screen's scratch copy takes the hold along -- and whether it is fused at
    // all (kJobClock). With rot_after_apogee, none of them before the apogee
    // call (the rate is still taken, so the first epoch after it reads only
    // its own interval's)
    job_.rot_sigma = 0.0;
    job_.rot_skip = false;
    job_.rot_dropped = false;
    if (rotOn())
    {
        float all = 0.0f, across = 0.0f;
        ekf_.takeRatePeak(all, across);
        const bool acts = !cfg_.rot_after_apogee || (imu_flags & kShadowApogee) != 0;
        if (acts && static_cast<double>(across) >= leverMinRps())
            job_.rot_sigma = rotLeverSigma(leverAxialM(), leverRadialM(), static_cast<double>(all),
                                           static_cast<double>(across));
        // the offset known and the heading unset: what any heading does to the predicted lever's velocity,
        // from the rate the bounds start at (RawGnssShadow.h)
        if (acts && cfg_.ekf.lever_on && !dv_hdg_known_ && static_cast<double>(across) >= cfg_.rot_lever_min_rps)
            job_.rot_sigma += rotLeverSigma(leverUnsetM(true), leverUnsetM(false), static_cast<double>(all),
                                            static_cast<double>(across));
        st_.rot_last_sigma_mps = static_cast<float>(job_.rot_sigma);
        if (st_.rot_last_sigma_mps > st_.rot_max_sigma_mps)
            st_.rot_max_sigma_mps = st_.rot_last_sigma_mps;
        st_.rot_last_across_rps = across;
        bool hold = false;
        if (cfg_.att_hold_rate_rps > 0.0 && acts)
        {
            if (static_cast<double>(across) >= cfg_.att_hold_rate_rps)
                att_hold_until_ = te + cfg_.att_hold_s;
            hold = te <= att_hold_until_;
        }
        ekf_.setAttHold(hold);
        st_.att_last_held = hold;
        if (hold)
            st_.att_held++;
        if (cfg_.rot_skip_rate_rps > 0.0 && acts)
        {
            if (static_cast<double>(across) >= cfg_.rot_skip_rate_rps)
                rot_skip_until_ = te + cfg_.rot_skip_s;
            job_.rot_skip = te <= rot_skip_until_;
        }
    }
    // the boost screen judges this epoch: no apogee call yet (a drogue's
    // snatch is no boost), and the IMU past boost_screen_g within the last
    // boost_screen_window_s (0 g: every epoch)
    const bool screening = cfg_.boost_screen == kScreenOn
                           || (cfg_.boost_screen == kScreenAct && cfg_.heading_mode == kHeadingAct);
    job_.screen = screening && !(imu_flags & kShadowApogee)
                  && (cfg_.boost_screen_g <= 0.0 || ekf_.time() - boost_seen_t_ <= cfg_.boost_screen_window_s);
    job_.vcheck = cfg_.vert_check_mps > 0.0;   // every epoch, every phase
    if (cfg_.external_build)
    {
        built_ = pend_built_[pb_head_];
        pb_head_ ^= 1;
        npend_built_--;
        job_.phase = afterBuild();
        job_.build_us = built_.build_us;  // the GNSS task's (wall), then the checks here
    }
    else
    {
        job_.e = pending_[0];
        pending_[0] = pending_[1];
        npending_--;
        double r[3], v[3];
        ekf_.receiverEcef(r, v);
        stage_.setClimbRate(-static_cast<double>(ekf_.velNed()[2]));   // the troposphere's rate (tropo_rate)
        stage_.begin(job_.e, r, job_.in_flight, built_);
        job_.phase = kJobBuild;
        job_.build_us = 0;
    }
    // the Dopplers in pairs (the params' rr_pair_lag_s, the receiver
    // profile's rr_pair_avg): whether this epoch's are pairs' means, taken at
    // the pairs' middle by every consumer (RawGnssEKF::setRrPaired); an epoch
    // handed over as it came takes its Dopplers at its own instant. Never
    // called without a pair lag: every other receiver's epochs as before
    if (ekf_.params().rr_pair_lag_s > 0.0)
        ekf_.setRrPaired(built_.rr_paired != 0);
    // and under thrust further back again (the params' rr_dyn_lag_s): by the
    // IMU's specific force now, every consumer after this taking it
    // (RawGnssEKF::setRrDynLag). Never called without it: every other
    // receiver's epochs as before
    if (ekf_.params().rr_dyn_lag_s > 0.0)
        ekf_.setRrDynLag(ekf_.dynLagFor(static_cast<double>(ekf_.specificForceLpG())));
    // the carrier wind-up on an epoch the GNSS task built, here, after the
    // pairs' mark just above: it takes each Doppler at its own instant
    // (applyWindup; one built here takes it once built, jobUnit)
    if (cfg_.external_build && windupRingOn())
        applyWindup(t_prev_ - te);
    // the pseudoranges once in each pr_period_s (RawGnssShadow.h): on this
    // epoch if none in its period was fused yet (closeJob); the boost
    // screen's scratch copy takes the switch along
    if (cfg_.pr_period_s > 0.0)
    {
        job_.pr_k = periodIndex(built_.tow_s, cfg_.pr_period_s);
        ekf_.setFusePr(job_.pr_k != pr_period_k_);
    }
    job_.fused = 0;
    job_.k = 0;
    job_.cr_screened = false;
    job_.late = false;
    job_.rs = RawGnssStats();
    job_.update_us = 0;
    job_.slices = 0;
    job_.t0_us = now();
    job_.active = true;
}

const char* RawGnssShadow::jobUnitName(int kind)
{
    static const char* const kNames[kJobPhases] = {
        "build", "los", "dv check", "dv sat", "dv fit", "checks", "sat check", "sat verdict", "survey", "correct",
        "heading", "heading fit", "clock", "screen", "screen dry", "fuse", "carrier", "carrier fuse", "close"};
    return kind >= 0 && kind < kJobPhases ? kNames[kind] : nullptr;
}

void RawGnssShadow::workJob(double t)
{
    const bool sliced = cfg_.epoch_slice_us > 0.0 && clock_ != nullptr && t - job_.te <= cfg_.epoch_job_max_s;
    // the cap governor: an epoch past epoch_job_max_s is worked at once
    if (gov_.on() && !sliced && cfg_.epoch_slice_us > 0.0 && clock_ != nullptr)
        job_.late = true;
    const int64_t s0 = now();
    int64_t u0 = s0;
    job_.slices++;
    while (job_.active)
    {
        const int phase = job_.phase;
        jobUnit(t);
        const int64_t u1 = now();
        const uint32_t unit = static_cast<uint32_t>(u1 - u0);
        if (unit > st_.unit_us_max[phase])
            st_.unit_us_max[phase] = unit;
        if (phase <= kJobCorrect)
            job_.build_us += static_cast<uint32_t>(u1 - u0);
        else if (phase != kJobHeading && phase != kJobHeadingFit)   // the fit times itself
            job_.update_us += static_cast<uint32_t>(u1 - u0);
        u0 = u1;
        if (sliced && static_cast<double>(u1 - s0) >= cfg_.epoch_slice_us)
            break;
    }
    const uint32_t slice = static_cast<uint32_t>(u0 - s0);
    if (slice > st_.slice_us_max)
        st_.slice_us_max = slice;
    if (!job_.active)
    {
        st_.build_us = job_.build_us;
        st_.update_us = job_.update_us;
        if (st_.build_us > st_.build_us_max)
            st_.build_us_max = st_.build_us;
        if (st_.update_us > st_.update_us_max)
            st_.update_us_max = st_.update_us;
        st_.epoch_slices = job_.slices;
        st_.epoch_wall_us = static_cast<uint32_t>(u0 - job_.t0_us);
    }
}

void RawGnssShadow::jobUnit(double t)
{
    const double age = t - job_.te;
    switch (job_.phase)
    {
    case kJobBuild:
        if (stage_.next(built_, 1))
        {
            if (windupRingOn())
                applyWindup(age);
            job_.phase = afterBuild();
        }
        break;
    case kJobLos:
        // share_los: the epoch's lines of sight, a satellite a unit, where its
        // first unit back-dates to (#1626 K3)
        if (job_.k == 0)
            ekf_.losStart(built_.n, age);
        job_.k = 1;
        if (ekf_.losTake(built_.meas))
            job_.phase = dvJobOn() ? kJobDvCheck : kJobChecks;
        break;
    case kJobDvCheck:
        jobDvStart(age);
        job_.k = 0;
        job_.phase = job_.dv_mode == kDvJobNone ? kJobChecks : kJobDvSat;
        break;
    case kJobDvSat:
        if (job_.k < built_.n)
            ekf_.dopplerChangeOne(built_.meas, built_.n, job_.k++, dv_ref_, dv_next_, dv_rows_, job_.dv_imu);
        if (job_.k >= built_.n)
            job_.phase = kJobDvFit;
        break;
    case kJobDvFit:
        jobDvFinish(age);
        job_.phase = kJobChecks;
        break;
    case kJobChecks:
        jobChecks(age);
        job_.k = 0;
        job_.phase = kJobSatCheck;
        break;
    case kJobSatCheck:
        if (job_.k < built_.n)
            jobSatCheck(job_.k++, age);
        if (job_.k >= built_.n)
            job_.phase = kJobSatJudge;
        break;
    case kJobSatJudge:
        jobSatJudge(t);
        break;
    case kJobSurvey:
        if (!survey_.observeStep())
        {
            job_.k = -1;
            job_.phase = kJobCorrect;
        }
        break;
    case kJobCorrect:
        jobCorrect();
        break;
    case kJobHeading:
        job_.phase = jobHeading(age) ? kJobHeadingFit : kJobClock;
        break;
    case kJobHeadingFit:
        jobHeadingFit();
        job_.phase = kJobClock;
        break;
    case kJobClock:
        // a skipped epoch (startJob: the body turning) takes its clock's step,
        // and nothing else: closed as a dropped one
        if (!ekf_.beginGnssRaw(built_.meas, built_.n, age, job_.rs))
            job_.phase = kJobClose;
        else if (job_.rot_skip)
        {
            job_.rot_dropped = true;
            job_.phase = kJobClose;
        }
        else
            job_.phase = job_.screen || job_.vcheck ? kJobScreen : kJobFuse;
        break;
    case kJobScreen:
        jobScreen(age);
        break;
    case kJobScreenDry:
        jobScreenDry();
        break;
    case kJobFuse:
        if (job_.fused < built_.n)
        {
            ekf_.updateGnssRawPart(built_.meas, job_.fused, job_.fused + 1, age, job_.rs);
            job_.fused++;
        }
        if (job_.fused >= built_.n)
            job_.phase = ekf_.params().cr_mode == kCarrierFuse ? kJobCarrier : kJobClose;
        break;
    case kJobCarrier:
        // fuse mode: the screen, then every screened rate at once in the next unit
        job_.cr_screened = true;
        job_.phase = ekf_.beginCarrier(built_.meas, built_.n, age, job_.rs) > 0 ? kJobCarrierFuse : kJobClose;
        break;
    case kJobCarrierFuse:
        ekf_.fuseCarrier(built_.meas, job_.rs);
        job_.phase = kJobClose;
        break;
    default:
        closeJob(age, t);
        break;
    }
}

// rr_dyn_window_s: the largest g excess an epoch carried within the window,
// this one's included -- the window's peak, however the thrust fell inside it.
// Kept are the epochs that could still be it: those the window has not left,
// each larger than every one after it. With more of them in the window than
// there is room for (kGHeld), the newest takes the last one's larger excess:
// held a little longer, never let go early.
double RawGnssShadow::holdGExcess(double te, double g)
{
    int n = 0;
    for (int i = 0; i < n_g_held_; ++i)
        if (te - g_held_[i].te <= cfg_.rr_dyn_window_s)
            g_held_[n++] = g_held_[i];
    while (n > 0 && g_held_[n - 1].g <= g)
        n--;
    if (n < kGHeld)
        g_held_[n++] = {te, g};
    else
        g_held_[n - 1].te = te;
    n_g_held_ = n;
    return g_held_[0].g;
}

// The carrier wind-up (windup_k; RawGnssShadow.h, RawGnssWindup.h): the
// gyro's rate at the Doppler's own instant, an L5-band one's rr_lag_l5_s
// further back until it is settled (RawMeas::rr_settled), and with windup_k
// each Doppler less what the roll about the nose (or, with windup_geom, the
// whole rate toward that satellite) put on it at its system's wavelength, each
// carrier rate less what the roll angle over its interval put on its phase.
// Before anything judges the epoch. An instant the history no longer holds
// leaves the epoch as it came (counted), an L5-band Doppler's alone takes the
// L1 band's; a carrier interval it does not hold drops that rate.
void RawGnssShadow::applyWindup(double age)
{
    job_.wu_ok = false;
    job_.wu_p = 0.0;
    // the Doppler's instant: rr_lag_s before the epoch, and on an epoch in
    // pairs rr_pair_lag_s more, the pair's middle (RawGnssEKF::rrLag; startJob
    // marks the epoch before this is called)
    const double td = job_.te - ekf_.rrLag();
    float w[3];
    if (!wu_ring_.rateAt(td, w))
    {
        if (cfg_.windup_k > 0.0)
            st_.windup_misses++;
        return;
    }
    job_.wu_ok = true;
    job_.wu_p = static_cast<double>(w[0]);
    const double k = cfg_.windup_k;
    if (!(k > 0.0))
        return;
    const double wd[3] = {static_cast<double>(w[0]), static_cast<double>(w[1]), static_cast<double>(w[2])};
    // and at the instant of the L5-band Dopplers not yet settled, where the update predicts them (RawGnssEKFUpdate.h)
    double wd5[3] = {wd[0], wd[1], wd[2]};
    const double lag5 = ekf_.params().rr_lag_l5_s;
    float w5[3];
    if (lag5 > 0.0 && wu_ring_.rateAt(td - lag5, w5))
        for (int a = 0; a < 3; ++a)
            wd5[a] = static_cast<double>(w5[a]);
    // windup_geom: each line of sight in the body, at the receiver the epoch is taken back to
    double r_e[3] = {}, ne[3][3] = {};
    if (cfg_.windup_geom)
    {
        double v_e[3];
        ekf_.receiverEcefAt(age, r_e, v_e);
        const double* lla = ekf_.lla();
        const double sl = std::sin(lla[0]), cl = std::cos(lla[0]), so = std::sin(lla[1]), co = std::cos(lla[1]);
        const double rows[3][3] = {{-sl * co, -sl * so, cl}, {-so, co, 0.0}, {-cl * co, -cl * so, -sl}};
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                ne[i][j] = rows[i][j];
    }
    const float* q = ekf_.quat();
    const float qc[4] = {q[0], -q[1], -q[2], -q[3]};   // NED -> body
    for (int i = 0; i < built_.n; ++i)
    {
        RawMeas& m = built_.meas[i];
        const int sys = m.sys < kProfileSys ? m.sys : 0;
        // its own band's wavelength: an L5-band Doppler winds up 1.339 times an L1 one
        const double lam = GNSS_C / (m.band == kBandL5 ? cfg_.ekf.l5_carrier_hz[sys] : cfg_.ekf.cr_carrier_hz[sys]);
        if (m.has_rr)
        {
            const double* wi = m.band == kBandL5 && !m.rr_settled ? wd5 : wd;
            double c = -windup::rollRate(lam, k, wi[0]);
            if (cfg_.windup_geom)
            {
                double d[3], dn[3], eb[3];
                double n2 = 0.0;
                for (int a = 0; a < 3; ++a)
                {
                    d[a] = m.sat_pos[a] - r_e[a];
                    n2 += d[a] * d[a];
                }
                const double inv = n2 > 0.0 ? 1.0 / std::sqrt(n2) : 0.0;
                for (int a = 0; a < 3; ++a)
                    dn[a] = (ne[a][0] * d[0] + ne[a][1] * d[1] + ne[a][2] * d[2]) * inv;
                bodyToNed(qc, dn, eb);
                c = -windup::wuRate(lam, k, wi, eb);
            }
            m.rr += c;
        }
        if (m.has_cr)
        {
            double dphi = 0.0;
            if (wu_ring_.rollOver(td - static_cast<double>(m.cr_dt), td, dphi))
                m.cr_dphi_m += k * lam * dphi / windup::kTwoPi;
            else
            {
                m.has_cr = false;
                st_.windup_cr_misses++;
            }
        }
    }
    st_.windup_epochs++;
    const float l1 = static_cast<float>(-windup::rollRate(GNSS_C / GNSS_FREQ_L1_HZ, k, wd[0]));
    st_.windup_last_p_rps = w[0];
    st_.windup_last_l1_mps = l1;
    if (std::fabs(l1) > st_.windup_max_l1_mps)
        st_.windup_max_l1_mps = std::fabs(l1);
}

// windup_monitor (observe): this epoch's Dopplers at the prior (the change
// check's dv_next_: each less its prediction at the filter's velocity, the
// clock's drift in it) fitted for a velocity, a clock rate and the roll rate
// whose wind-up differs between wavelengths (RawGnssWindup.h's InterbandFit,
// L1/E1 the reference): what is left after windup_k's correction, plus what
// it took off, against the gyro's at the same instant. Nothing changes.
void RawGnssShadow::windupMonitor()
{
    if (!job_.wu_ok)
        return;
    const double km = cfg_.windup_monitor_k > 0.0 ? cfg_.windup_monitor_k : 1.0;
    const double lam_ref = GNSS_C / GNSS_FREQ_L1_HZ;
    // each Doppler's sigma as built, and the loop's stress the update will add (jobChecks: the builder's
    // rr_dyn_sigma per g of the IMU's peak since the epoch before)
    const double g_ex = job_.g_peak > 0.0 ? job_.g_peak : 0.0;
    const double s_dyn = cfg_.meas.rr_dyn_sigma * g_ex;
    windup::InterbandFit fit;
    for (int i = 0; i < dv_next_.n; ++i)
    {
        const int sys = dv_next_.sys[i] < kProfileSys ? dv_next_.sys[i] : 0;
        const double lam = GNSS_C / cfg_.ekf.cr_carrier_hz[sys];
        const double u[3] = {dv_next_.u[i][0], dv_next_.u[i][1], dv_next_.u[i][2]};
        const double si = static_cast<double>(dv_next_.s[i]);
        fit.add(u, dv_next_.y[i], std::sqrt(si * si + s_dyn * s_dyn), -km * (lam - lam_ref) / windup::kTwoPi);
    }
    double p_res = 0.0, sig = 0.0;
    if (!fit.solve(p_res, sig))
        return;
    const double p_wu = p_res + (cfg_.windup_k > 0.0 ? cfg_.windup_k / km : 0.0) * job_.wu_p;
    wu_mon_.add(job_.te, p_wu, sig, job_.wu_p);
    st_.wumon_epochs++;
    st_.wumon_last_p_rps = static_cast<float>(p_wu);
    st_.wumon_last_sig_rps = static_cast<float>(sig);
    st_.wumon_last_gyro_rps = static_cast<float>(job_.wu_p);
    st_.wumon_dp_rps = static_cast<float>(wu_mon_.diff());
    st_.wumon_dp_sig_rps = static_cast<float>(wu_mon_.diffSigma());
    if (wu_mon_.count() >= 10 && wu_mon_.diffSigma() > 0.0)
    {
        const float z = static_cast<float>(std::fabs(wu_mon_.diff()) / wu_mon_.diffSigma());
        if (z > st_.wumon_max_z)
            st_.wumon_max_z = z;
    }
}

// The checks on the built sky (#1626 K3: a satellite a unit, as the build
// and the update are; on the RF rig a whole sky's in one unit held the state
// up to 11.4 ms at once, 14 satellites with the pad survey on). Their start:
// what every satellite's check takes.
void RawGnssShadow::jobChecks(double age)
{
    // The Doppler of a loop under stress: the IMU's largest specific force
    // since the last epoch (RawMeasBuilder's rr_dyn_sigma), added here, where
    // the IMU is, whoever built the epoch. With rr_dyn_window_s, the largest
    // any epoch carried within that long (holdGExcess), so at 10 Hz the
    // epochs after burnout keep the boost's weighting for the second the
    // LC86G's one epoch kept it.
    double g_ex = job_.g_peak > 0.0 ? job_.g_peak : 0.0;
    if (cfg_.rr_dyn_window_s > 0.0)
        g_ex = holdGExcess(job_.te, g_ex);
    job_.s_dyn = cfg_.meas.rr_dyn_sigma * g_ex;
    // the ionosphere chosen anew on the pad: the survey's residuals were
    // against the other model
    if (built_.iono_changed)
        survey_.reset();
    // how many times so far, for the FC's height datum: the count each epoch
    // carries, so an epoch dropped on its way here loses no change
    st_.iono_changes = built_.iono_choices;
    use_broadcast_ = built_.use_broadcast != 0;
    // each satellite against the IMU since the last epoch (#1508), from the
    // receiver at the epoch as the prior has it
    double v_prior[3];
    ekf_.receiverEcefAt(age, job_.r_prior, v_prior);
    satcheck_.checkBegin();
}

// A satellite's checks: its Doppler's stress and the turning body's
// allowance (startJob: what an antenna off the IMU can add to every Doppler
// while the body turns), and its pseudorange against the IMU (share_los: its
// range from the epoch's lines of sight, the filter's).
void RawGnssShadow::jobSatCheck(int i, double age)
{
    RawMeas* m = built_.meas;
    if (job_.s_dyn > 0.0)
    {
        const double s = static_cast<double>(m[i].sigma_rr);
        m[i].sigma_rr = static_cast<float>(std::sqrt(s * s + job_.s_dyn * job_.s_dyn));
    }
    if (job_.rot_sigma > 0.0)
    {
        const double s = static_cast<double>(m[i].sigma_rr);
        m[i].sigma_rr = static_cast<float>(std::sqrt(s * s + job_.rot_sigma * job_.rot_sigma));
    }
    double rng = 0.0;
    const bool shared = ekf_.sharedRange(m, built_.n, i, age, job_.r_prior, rng);
    satcheck_.checkOne(m, i, built_.tow_s, job_.r_prior, jumped_, shared ? &rng : nullptr);
}

// The satellite check's verdict -- one that jumped is taken as relocked, its
// sigma the builder's relock sigma -- and the pad survey's start, against the
// launch site the seed carries (a fresh one).
void RawGnssShadow::jobSatJudge(double t)
{
    const int n = built_.n;
    RawMeas* m = built_.meas;
    const double tow = built_.tow_s;
    const int jumped = satcheck_.checkEnd(jumped_);
    for (int i = 0; i < n && jumped > 0; ++i)
    {
        if (!jumped_[i])
            continue;
        relock(m[i].sys, m[i].prn, tow);
        built_.lock_age_s[i] = 0.0;
        m[i].sigma_pr_corr = static_cast<float>(
            std::hypot(static_cast<double>(m[i].sigma_pr_corr), cfg_.meas.relock_sigma_m));
    }
    st_.last_sats_jumped = jumped;
    st_.sats_jumped += static_cast<uint32_t>(jumped);
    job_.k = -1;
    job_.phase = kJobCorrect;
    if (!job_.in_flight && have_seed_ && seed_.on_pad && seed_.pad_valid)
    {
        const double ts = static_cast<double>(unwrap32(seed_.time_us, static_cast<int64_t>(t * 1.0e6))) * 1.0e-6;
        if (std::fabs(t - ts) <= cfg_.seed_max_age_s)
        {
            double pad[3];
            geo_to_ecef(seed_.pad_lla[0], seed_.pad_lla[1], seed_.pad_lla[2], pad);
            survey_.observeBegin(m, n, built_.lock_age_s, tow, pad);
            st_.survey_epochs++;
            job_.phase = kJobSurvey;
        }
    }
}

// The pad survey's corrections, a measurement a unit (none with the
// broadcast ionosphere, or none in use): its first unit says whether any.
void RawGnssShadow::jobCorrect()
{
    if (job_.k < 0)
    {
        job_.corrected = 0;
        job_.correct = !use_broadcast_ && survey_.correctBegin(built_.meas, built_.n);
        const double* r = built_.r_approx;
        job_.rn = std::sqrt(r[0] * r[0] + r[1] * r[1] + r[2] * r[2]);
        job_.k = 0;
    }
    else if (job_.correct && job_.k < built_.n)
    {
        job_.corrected += survey_.correctOne(built_.meas[job_.k], built_.r_approx, job_.rn);
        job_.k++;
    }
    if (!job_.correct || job_.k >= built_.n)
    {
        st_.last_pad_corrected = job_.corrected;
        job_.phase = kJobHeading;
    }
}

void RawGnssShadow::dvReset()
{
    dv_ref_.valid = false;
    dv_ref_.n = 0;
    n_dv_hold_ = 0;
    dv_epoch_until_ = -1.0e9;
    dv_epoch_excess_ = 0.0f;
    for (int i = 0; i < 3; ++i)
        dv_w_now_[i] = dv_w_ref_[i] = 0.0f;
    dv_w_peak_ = 0.0f;
    for (int i = 0; i < RawEpoch::kMaxObs; ++i)
        dv_S_[i] = dv_V_[i] = 0.0;
    for (int i = 0; i < 3; ++i)
    {
        dv_SW_[i] = dv_SF_[i] = 0.0;
        for (int j = 0; j < 3; ++j)
            dv_CW_[i][j] = 0.0;
    }
    dv_SB_ = dv_SL_ = 0.0;
    dv_wwin_ = 0.0;
    dv_noise_var_ = 0.0;
    dv_noise_te_ = 0.0;
    dv_latch_ = false;
    dv_latch_step_ = false;
    dv_latch_t_ = 0.0;
    dv_held_t_ = 0.0;
    dv_held_last_t_ = -1.0e9;
    dv_steady_n_ = 0;
    dv_hdg_known_ = false;    // a flight restored in the air never knows
    lev_ref_ok_ = false;
    dv_nose_ = dvc::NoseTurn<float>();
    dv_wp_peak_ = 0.0f;
    dv_wpwin_ = 0.0;
    wu_ref_ok_ = false;
    wu_ref_p_ = 0.0;
}

// The lever roll: this end's lever velocity and nose (the Doppler's instant),
// the other end's kept by the epoch before; g = n2 x v2 - n1 x v1 + n x dv_sf
// (n the two ends' mean nose); then g' C^-1 w and g' C^-1 g by C's Cholesky.
void RawGnssShadow::leverRoll(double age, const double w[3], const double C[3][3], const DopplerChangeImu& imu)
{
    float p2[3], v2[3], n2[3];
    ekf_.leverAt(age + ekf_.rrLag(), p2, v2, n2);
    double a1[3], a2[3], nm[3];
    for (int i = 0; i < 3; ++i)
    {
        a1[i] = lev_ref_v_[i];
        a2[i] = v2[i];
        nm[i] = 0.5 * (static_cast<double>(lev_ref_n_[i]) + n2[i]);
    }
    auto cross = [](const double a[3], const double b[3], double o[3]) {
        o[0] = a[1] * b[2] - a[2] * b[1];
        o[1] = a[2] * b[0] - a[0] * b[2];
        o[2] = a[0] * b[1] - a[1] * b[0];
    };
    const double n1d[3] = {lev_ref_n_[0], lev_ref_n_[1], lev_ref_n_[2]};
    const double n2d[3] = {n2[0], n2[1], n2[2]};
    const double sf[3] = {imu.dv_sf[0], imu.dv_sf[1], imu.dv_sf[2]};
    double c1[3], c2[3], c3[3], g[3];
    cross(n2d, a2, c2);
    cross(n1d, a1, c1);
    cross(nm, sf, c3);
    for (int i = 0; i < 3; ++i)
        g[i] = c2[i] - c1[i] + c3[i];
    // C = L L' (C is the fit's covariance: symmetric, positive definite)
    double L[3][3] = {};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j <= i; ++j)
        {
            double sum = C[i][j];
            for (int k = 0; k < j; ++k)
                sum -= L[i][k] * L[j][k];
            if (i == j)
            {
                if (!(sum > 0.0))
                    return;
                L[i][i] = std::sqrt(sum);
            }
            else
            {
                L[i][j] = sum / L[j][j];
            }
        }
    // L^-1 g and L^-1 w: g' C^-1 g = |L^-1 g|^2, g' C^-1 w = (L^-1 g) . (L^-1 w)
    double lg[3], lw[3];
    for (int i = 0; i < 3; ++i)
    {
        double sg = g[i], sw = w[i];
        for (int k = 0; k < i; ++k)
        {
            sg -= L[i][k] * lg[k];
            sw -= L[i][k] * lw[k];
        }
        lg[i] = sg / L[i][i];
        lw[i] = sw / L[i][i];
    }
    const double info = lg[0] * lg[0] + lg[1] * lg[1] + lg[2] * lg[2];
    const double hy = lg[0] * lw[0] + lg[1] * lw[1] + lg[2] * lw[2];
    st_.lever_roll_epochs++;
    st_.lever_roll_info += info;
    st_.lever_roll_hy += hy;
    st_.lever_roll_last_deg = info > 0.0 ? static_cast<float>(hy / info * kRad2Deg) : 0.0f;
    st_.lever_roll_last_sigma_deg = info > 0.0 ? static_cast<float>(kRad2Deg / std::sqrt(info)) : 0.0f;
}

// dv_latch_k's level test (DopplerChange.h levelChi2): this epoch's Dopplers
// as they stand (dv_next_: each less its prediction at the filter's velocity,
// the clock's drift in it), the satellites on hold kept out, fitted for one
// velocity offset and one clock rate -- the offset's chi-square against the
// fit's covariance, the filter's velocity covariance and the floor; -1 with
// no fit. Each row's 1-sigma is its own and row_var in quadrature. The rows
// go in dv_rows_: the change check is done with them by then. With the offset
// known each prediction took the lever's velocity at the filter's attitude
// (v_lev: this end's, as dopplerChange took it); where the heading is unset
// that attitude's heading can be any, so v_lev goes back on the fitted
// offset, as on the epoch test's change (knownLeverArm's wu): the antenna's
// velocity less the filter's, unknown's level. The Dopplers it lets go to
// the update allow for that heading too (leverUnsetM). guard: the fit chooses
// as stuck_sat_guard has it; agree, then: the satellites it kept, five or
// more, agree with one another.
// The fit and that offset go back in f and off, for the coast release
// (dvCoastRelease).
double RawGnssShadow::dvLevelChi2(double row_var, const float v_lev[3], bool guard, bool& agree, dvc::Fit& f,
                                  double off[3])
{
    agree = false;
    const double te = job_.te;
    int n = 0;
    for (int i = 0; i < dv_next_.n && n < RawEpoch::kMaxObs; ++i)
    {
        dvc::Row& r = dv_rows_[n++];
        for (int a = 0; a < 3; ++a)
            r.u[a] = static_cast<double>(dv_next_.u[i][a]);
        r.z = dv_next_.y[i];
        const double s = static_cast<double>(dv_next_.s[i]);
        r.s = std::sqrt(s * s + row_var);
        r.im = r.iref = r.iout = -1;
        r.e = 0.0;
        bool held = false;
        for (int h = 0; h < n_dv_hold_ && !held; ++h)
            held = dv_hold_[h].sys == dv_next_.sys[i] && dv_hold_[h].prn == dv_next_.prn[i] && dv_hold_[h].until >= te;
        r.in = !held;
    }
    if (n < 5)
        return -1.0;
    f = dvc::fit(dv_rows_, n, cfg_.dv_sat_k, 6, true, guard ? kDvAgreeK : 0.0);
    if (!f.ok)
        return -1.0;
    agree = guard && f.nin > 4 && f.chi2 <= kDvAgreeK * kDvAgreeK * (f.nin - 4);
    const bool unlever = cfg_.ekf.lever_on && !dv_hdg_known_;
    double Cw[3][3], Pv[3][3];
    for (int i = 0; i < 3; ++i)
    {
        off[i] = unlever ? f.x[i] + static_cast<double>(v_lev[i]) : f.x[i];
        for (int j = 0; j < 3; ++j)
        {
            Cw[i][j] = f.C[i][j];
            Pv[i][j] = static_cast<double>(ekf_.P(RawGnssEKF<float>::kVel + i, RawGnssEKF<float>::kVel + j));
        }
    }
    return dvc::levelChi2(off, Cw, Pv, cfg_.dv_floor_mps * cfg_.dv_floor_mps);
}

int RawGnssShadow::dvHeld(uint8_t sys, uint8_t prn) const
{
    int h = 0;
    while (h < n_dv_hold_ && !(dv_hold_[h].sys == sys && dv_hold_[h].prn == prn))
        h++;
    return h;
}

// A satellite's Dopplers held out to until; with every place taken, the one
// whose hold ends first gives way
void RawGnssShadow::dvHoldOut(uint8_t sys, uint8_t prn, double until, double excess)
{
    int h = dvHeld(sys, prn);
    if (h == n_dv_hold_)
    {
        if (n_dv_hold_ == kDvHold)
        {
            h = 0;
            for (int j = 1; j < n_dv_hold_; ++j)
                if (dv_hold_[j].until < dv_hold_[h].until)
                    h = j;
        }
        else
        {
            n_dv_hold_++;
        }
        dv_hold_[h].sys = sys;
        dv_hold_[h].prn = prn;
    }
    dv_hold_[h].until = until;
    dv_hold_[h].excess = static_cast<float>(excess);
}

// stuck_sat_guard, as the latch lets go: what its fit (dvLevelChi2: dv_rows_,
// in dv_next_'s order) found goes with it. A satellite left out and past
// dv_sat_k is held out like one that failed its own test -- else its Doppler,
// steady and so passing that test, goes to the update with the rest. One held
// from before that is within dv_sat_k of a fit that agrees with itself is let
// back in, its window's sum begun again: the sum still has what another's
// fault charged it with, and would hold it out again at the next epoch.
void RawGnssShadow::dvReleaseHolds(double te, bool agree)
{
    for (int i = 0; i < dv_next_.n && i < RawEpoch::kMaxObs; ++i)
    {
        const dvc::Row& r = dv_rows_[i];
        const double e = std::fabs(r.e);
        if (e <= cfg_.dv_sat_k)
        {
            const int h = dvHeld(dv_next_.sys[i], dv_next_.prn[i]);
            if (agree && h < n_dv_hold_)
            {
                dv_hold_[h] = dv_hold_[--n_dv_hold_];
                dv_S_[i] = dv_V_[i] = 0.0;
                st_.dv_release_frees++;
            }
        }
        else if (!r.in)
        {
            dvHoldOut(dv_next_.sys[i], dv_next_.prn[i], te + cfg_.dv_hold_s, e * r.s);
            st_.dv_release_holds++;
        }
    }
}

// The latch's coast release (dv_coast_release_s, RawGnssShadow.h), a latched
// epoch's. fitted: its Dopplers were fitted for their offset (dvLevelChi2: f,
// off, its rows in dv_rows_). passed: its change passed, the window's sum with
// it. In flight past the boost, outside the IMU-free descent, with no barometer
// fused for dv_coast_release_s and none of the coast's Dopplers fused before
// the latch, the latch waits until it has held Dopplers for
// kVertCoastReleaseHoldS (or the switch's, if longer; the boost's count) with
// no gap -- time without any is no evidence for them, so after a loss the wait
// starts over -- the last kVertSteadyFits offsets stand still, and the
// satellites agree, most of the epoch's among them. Then the filter's velocity
// and clock rate go to the fit's (RawGnssEKF::reanchorVelocity, as the vertical
// check's release does it) and both latches let go: this epoch's Dopplers go
// in.
//
// Undone, once: latched again after it, with the offset back at the one taken
// the other way about, the receiver is where the IMU alone had it. Two that do
// not know of each other agree, so it was the receiver that had been wrong:
// taken at once, with no hold, and beside a live barometer too (it sees the
// vertical alone). Where the epoch's own test began the latch, on that test
// alone: the window still carries the step back.
void RawGnssShadow::dvCoastRelease(bool fitted, bool passed, const dvc::Fit& f, const double off[3])
{
    if (dv_next_.n >= 5)                  // as many as a level fit takes
    {
        if (job_.te - dv_held_last_t_ > kDvCoastGapS)
            dv_held_t_ = job_.te;
        dv_held_last_t_ = job_.te;
    }
    double taken = 0.0, apart = 0.0;
    for (int i = 0; i < 3; ++i)
    {
        taken += dv_taken_[i] * dv_taken_[i];
        apart += (off[i] + dv_taken_[i]) * (off[i] + dv_taken_[i]);
    }
    taken = std::sqrt(taken);
    const bool undo = std::sqrt(apart) < std::min(0.5 * taken, std::max(kDvCoastUndoMps, kDvCoastUndoShare * taken));
    if (!fitted || !(passed || undo) || !(cfg_.dv_coast_release_s > 0.0) || !(flown_ || restored_) || ekf_.imuFree()
        || (dv_coast_fused_ && !undo) || ekf_.time() - boost_seen_t_ <= cfg_.boost_screen_window_s
        || (!undo && ekf_.time() - last_baro_fused_t_ <= cfg_.dv_coast_release_s))
    {
        dv_steady_n_ = 0;
        return;
    }
    bool still = dv_steady_n_ > 0;
    for (int i = 0; i < 3; ++i)
    {
        still = still && std::fabs(off[i] - dv_last_off_[i]) <= kVertCoastSteadyMps;
        dv_last_off_[i] = off[i];
    }
    dv_steady_n_ = still ? dv_steady_n_ + 1 : 1;
    if (dv_steady_n_ < kVertSteadyFits
        || (!undo && job_.te - dv_held_t_ < std::max(cfg_.dv_coast_release_s, kVertCoastReleaseHoldS))
        || f.nin < kDvCoastMinSats || f.nin < kDvCoastMinShare * dv_next_.n || f.chi2 > kDvCoastChi2PerRow * (f.nin - 4)
        || dvc::largestPull(dv_rows_, dv_next_.n, f) > kDvCoastPullMps)
        return;
    // the fit's clock rate is the receiver's whole one (dv_next_ keeps it in); the position's opened by the drift
    // the latch let build, and 20 m besides
    const double mps = std::sqrt(off[0] * off[0] + off[1] * off[1] + off[2] * off[2]);
    ekf_.reanchorVelocity(off, f.x[3] - static_cast<double>(ekf_.clockDrift()),
                          static_cast<float>(kDvCoastVelSigmaMps),
                          static_cast<float>(mps * (job_.te - dv_latch_t_) + 20.0));
    for (int i = 0; i < 3; ++i)
        dv_taken_[i] = undo ? 0.0 : off[i];
    dv_latch_ = false;
    vert_latch_ = false;
    dv_steady_n_ = 0;
    dvWindowReset();
    st_.dv_latch_releases++;
    st_.dv_coast_releases++;
}

// The Doppler change check (RawGnssShadow.h, DopplerChange.h), the epoch's
// first check: before the stress term goes on the Dopplers (jobChecks), whose
// own allowance here is the IMU's peak since the epoch before (dv_sigma_per_g)
// -- a loop's error under stress changes with the stress, not the window's
// hold. Then, acting, the Dopplers held out are no Dopplers for the rest of
// the epoch: the heading fit, the vertical check, the boost screen and the
// update all see the rest.
void RawGnssShadow::jobDvStart(double age)
{
    job_.dv_mode = kDvJobFull;
    if (cfg_.dv_check == kDvOff)
    {
        // the wind-up monitor alone (windup_monitor): this epoch's Dopplers at the prior, no change taken
        // (dv_ref_ stays as dvReset left it, invalid: the check is off)
        job_.dv_mode = kDvJobMonitor;
    }
    else if (cfg_.dv_imu_free_off && ekf_.imuFree())
    {
        // The IMU-free descent (descent_imu_free, dv_imu_free_off): the
        // filter's velocity is a random walk there and its history records no
        // acceleration (RawGnssEKF::propagate), so the IMU's change this check
        // holds each Doppler's against is zero -- a free fall's 9.8 m/s^2
        // reads as a failure on every epoch, the latch never lets go, and only
        // the 1 Hz pseudoranges are left to carry the velocity (the V10's RF
        // rig run of 2026-11-12, hil1: 20-25 m/s off from the apogee call).
        // Nor is there anything for it to protect: GNSS reaches no attitude or
        // bias in the mode. So it neither runs nor acts: whatever it held is
        // let go, and its reference dropped (a restarted filter starts anew).
        if (dv_ref_.valid || dv_latch_ || n_dv_hold_ > 0 || dv_epoch_until_ > -1.0e9)
            dvReset();
        job_.dv_mode = cfg_.windup_monitor ? kDvJobMonitor : kDvJobNone;
    }
    // each satellite's row a unit of its own (kJobDvSat, #1626 K3): from
    // what the start takes here, whatever the filter does between
    job_.dv_age = age;
    if (job_.dv_mode != kDvJobNone)
        ekf_.dopplerChangeBegin(age, dv_ref_, dv_next_, job_.dv_imu);
}

// The rest of the check, its last unit: the fit over the rows, and what it
// decides. The filter's history is read at the epoch's instant (age, now);
// the nose's allowance is for the rows as they were taken (dv_age).
void RawGnssShadow::jobDvFinish(double age)
{
    if (job_.dv_mode == kDvJobMonitor)
    {
        windupMonitor();
        return;
    }
    const double te = job_.te;
    const DopplerChangeImu& imu = job_.dv_imu;
    const int nr = ekf_.dopplerChangeRows();
    if (cfg_.windup_monitor)
        windupMonitor();
    const double g_ex = job_.g_peak > 0.0 ? job_.g_peak : 0.0;
    const double dyn = cfg_.dv_sigma_per_g * g_ex;
    // the measured noise, as the epochs before left it (each change has two Dopplers' worth)
    const bool noise = cfg_.dv_noise_tau_s > 0.0;
    double nvar = 0.0;
    if (noise)
    {
        const double dt_n = te - dv_noise_te_;
        nvar = dv_noise_var_ * (dt_n > 0.0 ? std::exp(-dt_n / cfg_.dv_noise_tau_s) : 1.0);
    }
    double model2[RawEpoch::kMaxObs];     // each change's variance as the model gives it (scratch)
    for (int k = 0; k < nr; ++k)
    {
        const double s = dv_rows_[k].s;
        model2[k] = s * s + cfg_.dv_floor_mps * cfg_.dv_floor_mps + dyn * dyn;
        dv_rows_[k].s = std::sqrt(model2[k] + 2.0 * nvar);
    }
    // a satellite on hold stays out of the fit (its slow bias would pass into the receiver's change, and
    // the epoch's test would hold the whole sky for it): judged against the rest
    for (int k = 0; k < nr; ++k)
    {
        const RawMeas& mk = built_.meas[dv_rows_[k].im];
        bool held = false;
        for (int h = 0; h < n_dv_hold_ && !held; ++h)
            held = dv_hold_[h].sys == mk.sys && dv_hold_[h].prn == mk.prn && dv_hold_[h].until >= te;
        dv_rows_[k].in = !held;
    }
    // four unknowns and one to spare
    dvc::Fit f;
    if (nr >= 5)
        f = dvc::fit(dv_rows_, nr, cfg_.dv_sat_k, 6, true);
    if (noise)
    {
        // this epoch's excess, the median's (half the rows can be off on their own): a change's residual has
        // its two Dopplers' variance, and chi-square(1)'s median is 0.455
        if (f.ok)
        {
            double r2[RawEpoch::kMaxObs], m2[RawEpoch::kMaxObs];
            for (int k = 0; k < nr; ++k)
            {
                const double r = dv_rows_[k].e * dv_rows_[k].s;
                r2[k] = r * r;
                m2[k] = model2[k];
            }
            const double ex = 0.5 * (ekf_detail::medianOf(r2, nr) / 0.455 - ekf_detail::medianOf(m2, nr));
            if (ex > nvar)
                nvar = ex;
        }
        dv_noise_var_ = nvar;
        dv_noise_te_ = te;
        st_.dv_noise_mps = static_cast<float>(std::sqrt(nvar));
        if (st_.dv_noise_mps > st_.dv_noise_max_mps)
            st_.dv_noise_max_mps = st_.dv_noise_mps;
    }
    const bool win = cfg_.dv_window_s > 0.0;
    const double lam = win && imu.ok ? std::exp(-imu.dt / cfg_.dv_window_s) : 0.0;
    for (int i = 0; i < dv_next_.n; ++i)
        dv_S2_[i] = dv_V2_[i] = 0.0;
    bool epoch_fail = false;
    bool step_fail = false;   // the epoch failed its own test (its change, or over half its satellites), not the window's
    int sat_fails = 0;
    if (f.ok)
    {
        st_.dv_checks++;
        // the clock rate's change it fitted, and (the gyro's history kept) the L1 wind-up's change over the
        // same interval: with windup_k off, the one should carry the other
        st_.dv_last_c_mps = static_cast<float>(f.x[3]);
        st_.dv_last_wu_dc_mps = 0.0f;
        if (windupRingOn() && job_.wu_ok && wu_ref_ok_)
        {
            const double k = cfg_.windup_k > 0.0 ? cfg_.windup_k : cfg_.windup_monitor_k;
            const double lam = GNSS_C / GNSS_FREQ_L1_HZ;
            st_.dv_last_wu_dc_mps =
                static_cast<float>(windup::rollRate(lam, k, job_.wu_p) - windup::rollRate(lam, k, wu_ref_p_));
        }
        const double k2 = cfg_.dv_sat_k * cfg_.dv_sat_k;
        for (int k = 0; k < nr; ++k)
        {
            dvc::Row& r = dv_rows_[k];
            bool fail = r.e * r.e > k2;
            const double ae = std::fabs(r.e);
            if (static_cast<float>(ae) > st_.dv_max_e)
                st_.dv_max_e = static_cast<float>(ae);
            double excess = ae * r.s;
            if (win && r.iout >= 0)
            {
                // The satellite's residual summed, leaky: a drift adds up, an epoch's noise does not -- each
                // change is this epoch's Doppler less the one before, so the sum is this epoch's less a
                // weighted mean of the earlier ones (the weights summing to 1), whatever the noise's own
                // correlation. Its variance at most this end's plus that mean's, each half a change's
                // (dv_V_: the changes' variance, its leaky mean -- the first change's alone).
                const double s2 = r.s * r.s;
                const double Vm = dv_V_[r.iref] > 0.0 ? lam * dv_V_[r.iref] + (1.0 - lam) * s2 : s2;
                const double S = lam * dv_S_[r.iref] + r.e * r.s;
                const double V = 0.5 * (s2 + Vm);
                dv_S2_[r.iout] = S;
                dv_V2_[r.iout] = Vm;
                if (!fail && S * S > k2 * V)
                {
                    fail = true;
                    excess = std::fabs(S);
                    st_.dv_sat_win_fails++;
                }
            }
            if (!fail)
                continue;
            sat_fails++;
            st_.dv_sat_fails++;
            // held out from this epoch to dv_hold_s after it
            dvHoldOut(built_.meas[r.im].sys, built_.meas[r.im].prn, te + cfg_.dv_hold_s, excess);
        }
        // the epoch: its change against the IMU's, the allowances in
        const double w[3] = {f.x[0], f.x[1], f.x[2]};
        double Cw[3][3];
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                Cw[i][j] = f.C[i][j];
        const double sf[3] = {imu.dv_sf[0], imu.dv_sf[1], imu.dv_sf[2]};
        double dw2 = 0.0;
        for (int i = 0; i < 3; ++i)
        {
            const double d = static_cast<double>(dv_w_now_[i]) - static_cast<double>(dv_w_ref_[i]);
            dw2 += d * d;
        }
        const double wp = static_cast<double>(dv_w_peak_);
        dvc::Allow a;
        a.att_rad = cfg_.dv_att_allow_deg / kRad2Deg;
        // the lever arm the allowance takes: the bound, or with the offset known what its prediction can be
        // off by (DopplerChange.h knownLeverArm) -- where the heading is unset, the prediction taken back out
        // of the change (wu) and the whole offset allowed. The lever roll reads the change as fitted (w).
        double arm = dvLeverM();
        double wu[3] = {w[0], w[1], w[2]};
        if (cfg_.ekf.lever_on)
        {
            const double* r = cfg_.ekf.lever_b_m;
            double dv_lev[3];
            for (int i = 0; i < 3; ++i)
            {
                const float ref = lev_ref_ok_ ? lev_ref_v_[i] : 0.0f;
                dv_lev[i] = static_cast<double>(imu.v_lev[i]) - static_cast<double>(ref);
            }
            arm = dvc::knownLeverArm(w, dv_lev, std::sqrt(r[0] * r[0] + r[1] * r[1] + r[2] * r[2]), dvLeverM(),
                                     dv_hdg_known_, a.att_rad, wu);
        }
        // the arm times the whole rate's change, and the turn the peak rate can make in a step; or (dv_lever_mode
        // 1) an antenna on the nose's axis moves only as the nose turns: its velocity change between the two
        // checks' steps, and what the nose's turn can add between each step and its Dopplers' instant (the
        // epoch's, rrLag() before it: an epoch in pairs 25 ms further back); one across the axis
        // (dv_lever_radial_m) turns with the whole rate, its velocity's change at most twice its speed
        double lever = arm * (std::sqrt(dw2) + wp * wp * imu.dt);
        if (cfg_.dv_lever_mode == 1)
        {
            const double ax = arm * (static_cast<double>(dv_nose_.change())
                                     + 2.0 * (job_.dv_age + ekf_.rrLag())
                                           * static_cast<double>(dv_nose_.ndd_peak));
            const double turn = std::fmin(2.0 * wp, wp * wp * imu.dt);
            lever = ax + cfg_.dv_lever_radial_m * (std::sqrt(dw2) + turn);
        }
        st_.dv_last_lever_mps = static_cast<float>(lever);
        a.scale = cfg_.dv_scale_allow;
        a.bias_mps = cfg_.dv_bias_allow_mps2 * imu.dt;
        a.lever_mps = lever;
        // no magnetometer heading at launch: the heading is the start's guess,
        // any distance off, and the horizontal change only as sure as that
        if (cfg_.dv_hdg_unset_deg > 0.0 && !dv_hdg_known_)
            a.hdg_rad = cfg_.dv_hdg_unset_deg / kRad2Deg;
        const double chi2 = dvc::epochChi2(wu, Cw, sf, a);
        // the lever roll (RawGnssShadow.h): the fitted change against the roll a turning antenna points to
        if (cfg_.ekf.lever_on && cfg_.ekf.lever_att_mode == kLeverAttObserve && lev_ref_ok_ && imu.ok)
            leverRoll(age, w, Cw, imu);
        const double ke2 = cfg_.dv_epoch_k * cfg_.dv_epoch_k;
        st_.dv_last_chi2 = static_cast<float>(chi2);
        st_.dv_last_along = static_cast<float>(dvc::alongSf(wu, sf));
        if (static_cast<float>(chi2) > st_.dv_max_chi2)
            st_.dv_max_chi2 = static_cast<float>(chi2);
        double excess = std::sqrt(wu[0] * wu[0] + wu[1] * wu[1] + wu[2] * wu[2]);
        epoch_fail = chi2 < 0.0 || chi2 > ke2 || 2 * sat_fails > nr;
        step_fail = epoch_fail;
        if (win)
        {
            // the change summed as each satellite's (above): its noise this epoch's covariance and the leaky
            // mean's, each half; what the IMU can be off by adds up as it goes (the specific force's change
            // summed, the bias's and the lever arm's allowances summed)
            const bool first = !(dv_CW_[0][0] > 0.0);
            double Cs[3][3];
            for (int i = 0; i < 3; ++i)
            {
                dv_SW_[i] = lam * dv_SW_[i] + wu[i];
                dv_SF_[i] = lam * dv_SF_[i] + sf[i];
                for (int j = 0; j < 3; ++j)
                {
                    dv_CW_[i][j] = first ? Cw[i][j] : lam * dv_CW_[i][j] + (1.0 - lam) * Cw[i][j];
                    Cs[i][j] = 0.5 * (Cw[i][j] + dv_CW_[i][j]);
                }
            }
            dv_SB_ = lam * dv_SB_ + a.bias_mps;
            dv_SL_ = lam * dv_SL_ + a.lever_mps;
            // an antenna off the IMU: its velocity's changes telescope like the Dopplers' -- the sum is its
            // lever velocity now less a weighted mean of the earlier ones, at most the arm times the rate now
            // and the largest in the window -- so the summed allowance is capped there (summed alone, a
            // weathercocking coast's turns add up to a window that misses a slow ramp)
            dv_wwin_ = std::fmax(lam * dv_wwin_, wp);
            const double wn = std::sqrt(static_cast<double>(dv_w_now_[0]) * dv_w_now_[0]
                                        + static_cast<double>(dv_w_now_[1]) * dv_w_now_[1]
                                        + static_cast<double>(dv_w_now_[2]) * dv_w_now_[2]);
            dvc::Allow aw = a;
            aw.bias_mps = dv_SB_;
            aw.lever_mps = std::fmin(dv_SL_, arm * (wn + dv_wwin_));
            if (cfg_.dv_lever_mode == 1)
            {
                // the axial antenna's speed is the arm times the rate across the nose; the radial one's, the
                // whole rate's
                dv_wpwin_ = std::fmax(lam * dv_wpwin_, static_cast<double>(dv_wp_peak_));
                const double wpn = std::sqrt(static_cast<double>(dv_w_now_[1]) * dv_w_now_[1]
                                             + static_cast<double>(dv_w_now_[2]) * dv_w_now_[2]);
                aw.lever_mps =
                    std::fmin(dv_SL_, arm * (wpn + dv_wpwin_) + cfg_.dv_lever_radial_m * (wn + dv_wwin_));
            }
            st_.dv_last_lever_win_mps = static_cast<float>(aw.lever_mps);
            const double chi2w = dvc::epochChi2(dv_SW_, Cs, dv_SF_, aw);
            st_.dv_last_chi2_win = static_cast<float>(chi2w);
            if (!epoch_fail && chi2w > ke2)
            {
                epoch_fail = true;
                excess = std::sqrt(dv_SW_[0] * dv_SW_[0] + dv_SW_[1] * dv_SW_[1] + dv_SW_[2] * dv_SW_[2]);
                st_.dv_epoch_win_fails++;
            }
        }
        if (epoch_fail)
        {
            st_.dv_epoch_fails++;
            dv_epoch_until_ = te + cfg_.dv_epoch_hold_s;
            dv_epoch_excess_ = static_cast<float>(excess);
        }
    }
    else
    {
        // nothing to sum across: the window starts over
        dvWindowReset();
    }
    // this epoch is the next one's start: its Dopplers, and (lever_on) the lever's velocity they were predicted
    // with, as dopplerChange took it, and the nose then (the lever roll's); a reference taken with the offset
    // unknown has none
    dv_ref_ = dv_next_;
    lev_ref_ok_ = cfg_.ekf.lever_on;
    if (lev_ref_ok_)
    {
        float lp[3], lv[3];
        ekf_.leverAt(age + ekf_.rrLag(), lp, lv, lev_ref_n_);
        for (int i = 0; i < 3; ++i)
            lev_ref_v_[i] = imu.v_lev[i];
    }
    for (int i = 0; i < dv_ref_.n; ++i)
    {
        dv_S_[i] = dv_S2_[i];
        dv_V_[i] = dv_V2_[i];
    }
    for (int i = 0; i < 3; ++i)
        dv_w_ref_[i] = dv_w_now_[i];
    dv_w_peak_ = std::sqrt(dv_w_now_[0] * dv_w_now_[0] + dv_w_now_[1] * dv_w_now_[1] + dv_w_now_[2] * dv_w_now_[2]);
    if (cfg_.dv_lever_mode == 1)
    {
        dv_nose_.rebase();
        dv_wp_peak_ = std::sqrt(dv_w_now_[1] * dv_w_now_[1] + dv_w_now_[2] * dv_w_now_[2]);
    }
    wu_ref_p_ = job_.wu_p;
    wu_ref_ok_ = job_.wu_ok;
    // the holds that have run out
    int nh = 0;
    for (int h = 0; h < n_dv_hold_; ++h)
        if (dv_hold_[h].until >= te)
            dv_hold_[nh++] = dv_hold_[h];
    n_dv_hold_ = nh;
    // dv_latch_k: a failed epoch latches, and the latch holds every Doppler until the epoch's Dopplers as they
    // stand agree with the filter's velocity, which the IMU, the barometer and the pseudoranges carried
    // meanwhile (in flight, or on the ground with dv_ground)
    if (cfg_.dv_latch_k > 0.0)
    {
        dvc::Fit lf;
        double loff[3] = {};
        double c2 = -1.0;                 // this epoch's level: -1, not taken or no fit
        const bool guard = cfg_.stuck_sat_guard && te - boost_seen_t_ > kDvThrustClearS;
        bool agree = false;
        if (!(job_.in_flight || cfg_.dv_ground))
        {
            dv_latch_ = false;
        }
        else if (epoch_fail && !dv_latch_)
        {
            dv_latch_ = true;
            dv_latch_step_ = step_fail;
            dv_latch_t_ = te;
            dv_held_last_t_ = -1.0e9;
            st_.dv_latches++;
        }
        else if (dv_latch_ && (!epoch_fail || (dv_latch_step_ && cfg_.dv_window_restart && !step_fail)))
        {
            // each Doppler's noise as the change's model gives it (one Doppler's, not two). With
            // dv_window_restart, a latch the epoch's own test began lets go on that test and the level alone, and
            // the window starts over then: it carried the step the latch was judging (RawGnssShadow.h)
            c2 = dvLevelChi2(cfg_.dv_floor_mps * cfg_.dv_floor_mps + dyn * dyn + nvar, imu.v_lev, guard, agree, lf, loff);
            st_.dv_last_level_chi2 = static_cast<float>(c2);
            if (c2 >= 0.0 && c2 <= cfg_.dv_latch_k * cfg_.dv_latch_k)
            {
                dv_latch_ = false;
                st_.dv_latch_releases++;
                if (guard)
                    dvReleaseHolds(te, agree);
                if (dv_latch_step_ && cfg_.dv_window_restart && win)
                {
                    dvWindowReset();
                    st_.dv_window_restarts++;
                }
            }
        }
        // still on: the filter's velocity may be the one that is wrong (observing, nothing is touched)
        if (dv_latch_ && cfg_.dv_check == kDvAct)
        {
            dvCoastRelease(c2 >= 0.0, !epoch_fail, lf, loff);
            if (!dv_latch_ && guard)
                dvReleaseHolds(te, agree);
        }
        if (dv_latch_)
            st_.dv_latch_epochs++;
    }
    if (cfg_.dv_check != kDvAct || !(job_.in_flight || cfg_.dv_ground))
        return;
    // acting: held out (or de-weighted) for the rest of the epoch; the measured noise on every Doppler
    bool all = cfg_.dv_latch_k > 0.0 ? dv_latch_ : te <= dv_epoch_until_;
    if (!all && cfg_.dv_hold_all_frac < 1.0)
    {
        int nrr = 0, nheld = 0;
        for (int i = 0; i < built_.n; ++i)
        {
            const RawMeas& mi = built_.meas[i];
            if (!mi.has_rr)
                continue;
            nrr++;
            for (int h = 0; h < n_dv_hold_; ++h)
                if (dv_hold_[h].sys == mi.sys && dv_hold_[h].prn == mi.prn)
                {
                    nheld++;
                    break;
                }
        }
        if (nheld > 0 && static_cast<double>(nheld) > cfg_.dv_hold_all_frac * static_cast<double>(nrr))
        {
            all = true;
            st_.dv_all_held++;
        }
    }
    const float nsig2 = static_cast<float>(nvar);
    // heading_fit_latched: on a launch with no magnetometer heading, until the hand-off, the heading fit still takes
    // the Dopplers the latch holds out of the update (jobHeading) -- not a failed epoch's, nor one its own
    // satellite's test holds (RawGnssShadow.h)
    static_assert(RawEpoch::kMaxObs <= 64, "Job::fit_rr has a bit for each measurement");
    const bool fit_takes = cfg_.heading_fit_latched && dv_latch_ && !epoch_fail && cfg_.heading_mode == kHeadingAct
                           && hdg_unset_ && !handed_ && !hdg_apogee_;
    int held = 0;
    for (int i = 0; i < built_.n; ++i)
    {
        RawMeas& mi = built_.meas[i];
        if (!mi.has_rr)
            continue;
        if (nsig2 > 0.0f)
            mi.sigma_rr = std::sqrt(mi.sigma_rr * mi.sigma_rr + nsig2);
        float excess = 0.0f;
        bool hold = false;
        if (all)
        {
            hold = true;
            excess = dv_epoch_excess_;
        }
        bool own = false;
        for (int h = 0; h < n_dv_hold_; ++h)
            if (dv_hold_[h].sys == mi.sys && dv_hold_[h].prn == mi.prn)
            {
                hold = true;
                own = true;
                if (dv_hold_[h].excess > excess)
                    excess = dv_hold_[h].excess;
                break;
            }
        if (!hold)
            continue;
        held++;
        if (cfg_.dv_deweight)
        {
            mi.sigma_rr = std::sqrt(mi.sigma_rr * mi.sigma_rr + excess * excess);
        }
        else
        {
            mi.has_rr = false;
            if (fit_takes && !own)
                job_.fit_rr |= uint64_t(1) << i;
        }
    }
    st_.dv_held_rr += static_cast<uint32_t>(held);
    if (held > 0)
        st_.dv_held_epochs++;
}

// The vertical check and the boost screen (RawGnssShadow.h), their first
// unit. The Dopplers at the state as the clock's step left it: with the
// vertical check on, an epoch it can fit (four Dopplers or more) whose fitted
// vertical is too far off is dropped (closeJob). Then a boost epoch, fitted or
// not: half or more of its Dopplers refused, it is dropped; else the filter is
// copied, and the epoch worked through on the copy a satellite a unit
// (jobScreenDry). The screen's Dopplers also set the order the epoch is
// fused in (#1626 E2, orderRangeRates): those nearest the epoch's median
// first, so the clock drift is theirs and not one bad satellite's. The dry
// run's copy takes the same order.
void RawGnssShadow::jobScreen(double age)
{
    RawGnssStats& rs = job_.rs;
    ekf_.screenRangeRates(built_.meas, built_.n, age, rs, cfg_.stuck_sat_guard);
    ekf_.orderRangeRates(built_.n);
    // after a vertical drop, an epoch is dropped too unless its fit is back
    // within vert_release_mps: too thin to fit, it is not
    bool reanchored = false;
    if (vert_latch_)
    {
        const bool back = rs.screen_fit_n >= 4
                          && std::fabs(static_cast<double>(rs.screen_dv_down_mps)) <= cfg_.vert_release_mps;
        if (!back && !(reanchored = imuFreeLatchRelease(rs)))
        {
            st_.vert_latched++;
            rs.screen_dropped = true;
            job_.phase = kJobClose;
            return;
        }
        if (reanchored && cfg_.stuck_sat_guard)
            dropFitLeftOut();
        vert_latch_ = false;
    }
    // stuck_sat_guard: the velocity an unchecked fit gave the filter is checked
    // once an epoch's fit keeps more satellites than such a one, its vertical is
    // near the filter's and more agree with the filter
    if (cfg_.stuck_sat_guard && vert_doubt_until_ >= kVertDoubtOpen && rs.screen_fit_n > kVertUncheckedN
        && std::fabs(static_cast<double>(rs.screen_dv_down_mps)) <= cfg_.vert_release_mps
        && ekf_.dopplersWithFilter(kVertVoteMps) > kVertUncheckedN)
        vert_doubt_until_ = -1.0e9;
    if (job_.vcheck && rs.screen_fit_n >= 4 && !reanchored)
    {
        const float dv = rs.screen_dv_down_mps;
        const bool drop = std::fabs(static_cast<double>(dv)) > cfg_.vert_check_mps;
        st_.vert_checked++;
        st_.vert_last_dv_down = dv;
        if (drop)
        {
            st_.vert_dropped++;
            vert_latch_ = cfg_.vert_release_mps > 0.0;
            vert_latch_t_ = ekf_.time();
            vert_steady_n_ = 0;
        }
        else if (std::fabs(dv) > std::fabs(st_.vert_worst_dv_down))
            st_.vert_worst_dv_down = dv;
        if (drop || !job_.screen)
        {
            rs.screen_dropped = drop;
            job_.phase = drop ? kJobClose : kJobFuse;
            return;
        }
    }
    if (!job_.screen)
    {
        job_.phase = kJobFuse;            // no boost epoch, and the vertical check passed it or could not fit it
        return;
    }
    st_.boost_screened++;
    st_.boost_last_rr = rs.screen_rr;
    st_.boost_last_refused = rs.screen_refused;
    st_.boost_last_dry_used = -1;
    st_.boost_last_dry_refused = 0;
    st_.boost_last_g = static_cast<float>(job_.g_peak + 1.0);
    if (rs.screen_refused > 0 && 2 * rs.screen_refused >= rs.screen_rr)
    {
        screenVerdict(true, false);
        return;
    }
    dry_ = ekf_;
    job_.dry_k = 0;
    job_.dry_age = age;
    job_.dry_rs = RawGnssStats();
    job_.phase = kJobScreenDry;
}

// The latch in the IMU-free descent (vert_imu_free_release_s, RawGnssShadow.h)
// and, in flight past the boost, outside it (vert_coast_release_s, its own
// switch since #1767; its hold, steadiness and gates are in the header). In
// the IMU-free descent:
// a latched epoch's fit, judged for letting the latch go. True when no
// barometer was fused for vert_imu_free_release_s, the latch has held that
// long, and its last kVertSteadyFits fits agree within vert_release_mps: the
// filter's velocity and clock rate are then set to the fit's
// (RawGnssEKF::reanchorVelocity: the velocity's 1-sigma vert_release_mps, the
// position's opened by the drift the latch let build) and the epoch fused.
//
// Not only in the IMU-free descent (V10 pre-flight review, 2026-11-18): a boost
// that leaves the IMU's vertical more than vert_check_mps wrong latches the
// check, and above 10.4 km (out of the barometer's range) or in the mach
// lockout no barometer reaches the filter to bring it back -- and the IMU-free
// mode, which needs GNSS or the barometer to start, never begins. The latch
// then held GNSS out of the whole coast and descent above 10.4 km. So outside
// the IMU-free mode too, once past the boost (no specific force over
// boost_screen_g for boost_screen_window_s: never a fit from under thrust),
// after a longer hold and with steadier fits (kVertCoastReleaseHoldS,
// kVertCoastSteadyMps), so a receiver still recovering from the boost is not
// taken for a steady one.
// stuck_sat_guard: and not where the filter's own velocity has nearly as many
// satellites behind it (releaseOutvoted); the fits go on being counted, and
// the next epoch is asked again.
bool RawGnssShadow::imuFreeLatchRelease(const gnss_raw::RawGnssStats& rs)
{
    // which release applies, by its own switch (#1767): the IMU-free
    // descent's, or outside it the coast's -- in flight, past the boost, and
    // once the IMU-free descent has begun only where its release is set
    const bool imu_free = ekf_.imuFree();
    const bool past_boost = ekf_.time() - boost_seen_t_ > cfg_.boost_screen_window_s;
    const bool coast = past_boost && (flown_ || restored_)
                       && (!imu_free_begun_ || cfg_.vert_imu_free_release_s > 0.0);
    const double switch_s = imu_free ? cfg_.vert_imu_free_release_s : cfg_.vert_coast_release_s;
    // where the barometer is fused it judges: it brings a right fit back within
    // vert_release_mps, and keeps the filter on a wrong one's side
    const bool baro_live = ekf_.time() - last_baro_fused_t_ <= switch_s;
    if (!(switch_s > 0.0) || !(imu_free || coast) || rs.screen_fit_n < 4 || baro_live)
    {
        vert_steady_n_ = 0;
        return false;
    }
    const double steady_mps = imu_free ? cfg_.vert_release_mps
                                       : std::min(cfg_.vert_release_mps, kVertCoastSteadyMps);
    const double hold_s = imu_free ? switch_s : std::max(switch_s, kVertCoastReleaseHoldS);
    const float dv = rs.screen_dv_down_mps;
    const bool steady = vert_steady_n_ > 0
                        && std::fabs(static_cast<double>(dv - vert_last_dv_)) <= steady_mps;
    vert_steady_n_ = steady ? vert_steady_n_ + 1 : 1;
    vert_last_dv_ = dv;
    double x[4];
    if (vert_steady_n_ < kVertSteadyFits || ekf_.time() - vert_latch_t_ < hold_s
        || !ekf_.lastVelocityFit(x))
        return false;
    if (cfg_.stuck_sat_guard && releaseOutvoted(rs, x))
    {
        st_.vert_release_refused++;
        return false;
    }
    // the drift the latch let build: the fit's speed off the filter's over the latch, and 20 m besides
    const double off = std::sqrt(x[0] * x[0] + x[1] * x[1] + x[2] * x[2]);
    ekf_.reanchorVelocity(x, x[3], static_cast<float>(cfg_.vert_release_mps),
                          static_cast<float>(off * (ekf_.time() - vert_latch_t_) + 20.0));
    if (imu_free)
        st_.vert_imu_free_releases++;
    else
        st_.vert_coast_releases++;
    vert_doubt_until_ = rs.screen_fit_n + rs.screen_fit_out > kVertUncheckedN ? ekf_.time() + kVertDoubtS
                                                                              : kVertDoubtOpen;
    vert_steady_n_ = 0;
    return true;
}

// stuck_sat_guard (RawGnssShadow.h): a due release refused. The epoch's fit
// (x: lastVelocityFit's) must hold kVertVoteMargin more satellites than agree
// with the filter's own velocity -- one more, where it left any out and that
// velocity is in doubt: a release took it from a fit just before the latch came
// on (kVertDoubtS), or at any time from an unchecked one (four or five
// satellites, none left out), until six have agreed with it (jobScreen). Such a
// fit can have had a wrong satellite in it and given the filter a wrong
// velocity, and the four or five that agree with that one then outvote every
// right fit to the landing; so in doubt one more is enough. Once six agree the
// doubt is over: left on, two satellites that go wrong later could move a right
// filter. And until the apogee call, where the fit left any out, the ones it
// kept must fix a velocity: four or five close together turn a small error of
// theirs into a large one of its. In the descent the filter has nothing better:
// in the IMU-free mode, out of it for want of GNSS, or not yet in it, the latch
// on since GNSS came back.
// A fit within kVertNoVoteMps of the filter's velocity is asked neither: every
// satellite can agree with both (a vertical error moves their innovations apart
// by itself times the spread of their elevations' sines, under the vote's 6 m/s
// for one up to 6-7 m/s), so no number of good ones could win, and taking a
// wrong one costs no more than that.
bool RawGnssShadow::releaseOutvoted(const gnss_raw::RawGnssStats& rs, const double x[4]) const
{
    if (x[0] * x[0] + x[1] * x[1] + x[2] * x[2] <= kVertNoVoteMps * kVertNoVoteMps)
        return false;
    const bool doubt = rs.screen_fit_out > 0 && vert_latch_t_ < vert_doubt_until_;
    if (rs.screen_fit_n < ekf_.dopplersWithFilter(kVertVoteMps) + (doubt ? 1 : kVertVoteMargin))
        return true;
    return !(imu_flags_ & kShadowApogee) && rs.screen_fit_out > 0 && !(ekf_.velocityFitSpread() <= kVertSpreadMax);
}

// stuck_sat_guard, as a release takes the fit's velocity: the satellites that
// fit left out give the epoch no Doppler, on either band. The re-anchor opens
// the velocity to vert_release_mps and clears the refusal counts, and one 10-30
// m/s off then passed its own test in the same epoch and took the filter with
// it. From the next epoch the filter's velocity is the others', and refuses it
// (until reject_persist_rr refusals running let it in, as without the guard: in
// the IMU-free descent only if the others agree, the EKF's rr_let_in_vote_s).
void RawGnssShadow::dropFitLeftOut()
{
    for (int i = 0; i < built_.n; ++i)
    {
        if (!ekf_.velocityFitLeftOut(i))
            continue;
        for (int k = 0; k < built_.n; ++k)
            if (built_.meas[k].sys == built_.meas[i].sys && built_.meas[k].prn == built_.meas[i].prn)
                built_.meas[k].has_rr = false;
    }
}

// The epoch's next measurement on the scratch copy, as the update fuses it --
// at the age the epoch had when copied: the copy does not step -- and, the
// last done, the verdict on its Dopplers' refusals.
void RawGnssShadow::jobScreenDry()
{
    if (job_.dry_k < built_.n)
    {
        dry_.updateGnssRawPart(built_.meas, job_.dry_k, job_.dry_k + 1, job_.dry_age, job_.dry_rs);
        job_.dry_k++;
    }
    if (job_.dry_k < built_.n)
        return;
    const RawGnssStats& d = job_.dry_rs;
    job_.rs.screen_seq_used = d.used_rr;
    job_.rs.screen_seq_refused = d.rejected_rr;
    st_.boost_last_dry_used = d.used_rr;
    st_.boost_last_dry_refused = d.rejected_rr;
    screenVerdict(d.rejected_rr > 0 && d.rejected_rr >= d.used_rr, true);
}

void RawGnssShadow::screenVerdict(bool drop, bool dry)
{
    job_.rs.screen_dropped = drop;
    if (drop)
    {
        st_.boost_dropped++;
        if (dry)
            st_.boost_dropped_dry++;
    }
    job_.phase = drop ? kJobClose : kJobFuse;
}

// The cap governor: an epoch closed, age old, some of it worked at once or not.
__attribute__((noinline, cold)) void RawGnssShadow::govClose(double age, double t)
{
    gov_.onClose(age, job_.late, t);
}

void RawGnssShadow::closeJob(double age, double t)
{
    const int n = built_.n;
    RawGnssStats& rs = job_.rs;
    // dv_coast_release_s: the coast's Dopplers fused (four or more), so the filter's velocity was right, or, after
    // a coast release, the receiver's as it was taken
    if (!job_.in_flight)
    {
        dv_coast_fused_ = false;
        dv_taken_[0] = dv_taken_[1] = dv_taken_[2] = 0.0;
    }
    else if ((flown_ || restored_) && !dv_latch_ && !vert_latch_ && rs.used_rr >= 4
             && ekf_.time() - boost_seen_t_ > kDvCoastFusedAfterS)
        dv_coast_fused_ = true;
    // the roll through a railed gyro's turn counter: the epoch's
    // geometry-free carrier, whatever becomes of its other measurements
    if (cfg_.roll.on && cfg_.roll.tc_on && built_.n_gf > 0)
        rollTurns(age, t);
    if (gov_.on())
        govClose(age, t);                 // the cap governor: how far behind the filter closed it
    if (rotOn())
    {
        st_.rot_last_skipped = job_.rot_dropped;
        if (job_.rot_dropped)
            st_.rot_skipped++;
    }
    if (rs.screen_dropped || job_.rot_dropped)
    {
        // Dropped by the vertical check or the boost screen, or skipped while
        // the body turned (rot_skip_rate_rps): none of it fused, and nothing
        // of it kept -- its receiver is no carrier rate's earlier end (the next
        // epoch's rates across it go unmatched), its pseudoranges no satellite
        // check's reference, its velocity no levelling epoch. The clock's step
        // (beginGnssRaw) stands: every satellite agreed on it.
        ekf_.dropEpoch();
        if (ekf_.params().cr_mode != kCarrierOff)
            ekf_.endCarrier(rs);
        st_.last = rs;
        st_.last_age_s = age;
        st_.last_meas = n;
        st_.last_tow_ms = static_cast<uint32_t>(std::llround(std::fmod(built_.tow_s, 604800.0) * 1000.0));
        if (rs.clock_jump_ms != 0 || rs.clock_step_m != 0.0 || rs.drift_step_mps != 0.0)
            pend_flags_ |= RGE_CLOCK_STEP;
        job_.active = false;
        return;
    }
    // the carrier: observe screens here, in the unit that closes the epoch
    // (the state untouched, no step falls differently); the epoch closed
    if (ekf_.params().cr_mode != kCarrierOff)
    {
        if (!job_.cr_screened)
            (void)ekf_.beginCarrier(built_.meas, n, age, rs);
        ekf_.endCarrier(rs);
        if (rs.cr_built > 0)
        {
            st_.cr_epochs++;
            if (rs.cr_too_few)
                st_.cr_too_few++;
        }
        st_.cr_built += static_cast<uint32_t>(rs.cr_built);
        st_.cr_unmatched += static_cast<uint32_t>(rs.cr_unmatched);
        st_.cr_in += static_cast<uint32_t>(rs.cr_in);
        st_.cr_half += static_cast<uint32_t>(rs.cr_half);
        st_.cr_repaired += static_cast<uint32_t>(rs.cr_repaired);
        st_.cr_other += static_cast<uint32_t>(rs.cr_other);
        st_.cr_used += static_cast<uint32_t>(rs.used_cr);
        if (rs.cr_in > 0)
        {
            st_.cr_last_rms_mps = rs.cr_rms_mps;
            st_.cr_last_fit_rms_mps = rs.cr_fit_rms_mps;
            st_.cr_last_dv_mps = rs.cr_dv_mps;
            st_.cr_last_common_mps = rs.cr_common_mps;
            st_.cr_last_roll_rev_s = rs.cr_roll_rev_s;
        }
    }
    double r_post[3], v_post[3];
    ekf_.receiverEcefAt(age, r_post, v_post);
    satcheck_.commit(built_.meas, n, built_.tow_s, r_post, ekf_.sharedRanges(built_.meas, n, age, r_post));
    st_.last = rs;
    st_.last_age_s = age;
    st_.last_meas = n;
    st_.last_tow_ms = static_cast<uint32_t>(std::llround(std::fmod(built_.tow_s, 604800.0) * 1000.0));
    st_.epochs_applied++;
    // the GNSS page's range rows: on a receiver fused faster than its code
    // (pr_period_s, the sdr-dev board's 10 Hz) most epochs carry Dopplers
    // only, and the once-a-second status would read "0 fused" nine times in ten
    if (rs.used_pr + rs.rejected_pr > 0)
        last_code_ = rs;
    // level_on_fused_epochs: an epoch that fused nothing says nothing of the
    // velocity's steadiness, nor that there are satellites (the outage)
    if (!cfg_.level_on_fused_epochs || rs.used_pr + rs.used_rr > 0)
        level_gate_.onEpoch(t, ekf_.velNed());
    if (rs.used_pr > 0)
    {
        own_fix_ = true;
        last_aided_t_ = t;
    }
    if (rs.used_pr + rs.used_rr > 0)
        last_meas_t_ = t;                 // GNSS live (the IMU-free descent's imu_free_gnss_s)
    // pr_period_s: its pseudoranges went through the update (fused or
    // refused), the period's code -- an epoch whose clock could not be taken
    // fused none, and one dropped never comes here
    if (cfg_.pr_period_s > 0.0 && job_.fused > 0)
        pr_period_k_ = job_.pr_k;
    if (rs.clock_jump_ms != 0 || rs.clock_step_m != 0.0 || rs.drift_step_mps != 0.0)
        pend_flags_ |= RGE_CLOCK_STEP;
    job_.active = false;
}

// The heading from thrust, each step: seeded again at every still step on the
// pad (the filter's attitude and gyro bias, and the IMU biases the hand-off
// puts back), on the gyro alone from the last one; at launch it takes epochs
// if that seed is fresh, and in act mode the filter's heading is let go.
void RawGnssShadow::stepHeading(double t, const float acc[3], const float gyro[3], float span, uint8_t imu_flags)
{
    if (cfg_.heading_mode == kHeadingOff)
        return;
    const int64_t c0 = now();
    const bool ground = !(imu_flags & kShadowInFlight);
    const bool landed = (imu_flags & kShadowLanded) != 0;
    const bool still = ground && !landed && level_gate_.gSized(acc)
                       && gyro[0] * gyro[0] + gyro[1] * gyro[1] + gyro[2] * gyro[2]
                              < static_cast<float>(cfg_.still_rate_rps * cfg_.still_rate_rps);
    if (still)
    {
        fit_.start(ekf_.quat(), ekf_.gyroBias(), t);
        for (int i = 0; i < 3; ++i)
        {
            pad_ab_[i] = ekf_.accelBias()[i];
            pad_wb_[i] = ekf_.gyroBias()[i];
        }
        for (int i = 0; i < 4; ++i)
            pad_q_[i] = ekf_.quat()[i];
        pad_ll_[0] = ekf_.lla()[0];
        pad_ll_[1] = ekf_.lla()[1];
        ekf_.biasCovariance(pad_Pb_);
        st_.heading_seeds++;
    }
    else if (fit_.started())
    {
        fit_.imu(acc, gyro, span);
    }
    if (!ground && fit_ground_)
    {
        // the launch edge
        fit_launch_t_ = t;
        fit_last_te_ = -1.0;
        launch_seen_ = true;
        fit_flight_ = fit_.started() && t - fit_.t0() <= cfg_.heading_seed_max_s;
        handed_ = false;
        if (fit_flight_)
            st_.heading_flights++;
        // the heading the pad leaves (#1590): its own 1-sigma, and whether a
        // magnetometer heading was ever fused -- if not, the heading is the
        // start's guess, and act's prior below is claimed about it. (A
        // shadow's pad heading is the flight filter's, magnetometer and all.)
        float sig[3];
        ekf_.attSigmaNed(sig);
        st_.heading_launch_sigma_deg = static_cast<float>(static_cast<double>(sig[2]) * kRad2Deg);
        hdg_unset_ = cfg_.primary && mag_fused_run_ == 0;
        hdg_apogee_ = false;
        if (hdg_unset_)
            st_.heading_unset_launches++;
        // the pad's heading is the magnetometer's: a sample through its gates
        // fused within heading_mag_recent_s of this edge (RawGnssShadow.h)
        const bool primary_mag = cfg_.primary && mag_fused_run_ > 0;
        st_.heading_launch_mag_age_s = primary_mag ? static_cast<float>(t - last_mag_fused_t_) : -1.0f;
        const bool mag_heading = primary_mag && t - last_mag_fused_t_ <= cfg_.heading_mag_recent_s;
        if (cfg_.heading_mode == kHeadingAct)
        {
            // from here GNSS turns the heading, and only the heading -- or,
            // with the full gate from launch, the whole attitude (from the
            // apogee call: below) -- from the launch prior: the
            // magnetometer's, any heading where the pad fused none, else the
            // fallback (a magnetometer heading gone stale)
            setFlightGate(cfg_.heading_gate == kGateFullLaunch);
            const double prior = mag_heading ? cfg_.heading_pad_sigma_deg
                                 : hdg_unset_ ? cfg_.heading_pad_sigma_unset_deg
                                              : cfg_.heading_pad_sigma_fallback_deg;
            ekf_.setHeadingSigma(static_cast<float>(prior / kRad2Deg));
            st_.heading_act_launches++;
            if (mag_heading)
                st_.heading_mag_launches++;
            st_.heading_launch_prior_deg = static_cast<float>(prior);
            st_.heading_launch_mag = mag_heading ? 1 : 0;
            // and, if asked, the tilt let go to at least its floor
            if (cfg_.heading_launch_tilt_sigma_deg > 0.0)
                ekf_.setTiltSigmaFloor(static_cast<float>(cfg_.heading_launch_tilt_sigma_deg / kRad2Deg));
        }
    }
    else if (ground && !fit_ground_)
    {
        fit_flight_ = false;              // back on the ground
        if (cfg_.heading_mode == kHeadingAct)
            setGroundGate();
    }
    // the apogee call ends the fit's hand-off for the flight (RawGnssShadow.h)
    if (!ground && (imu_flags & kShadowApogee))
        hdg_apogee_ = true;
    // Act, kGateFullApogee: the flight computer's apogee call opens the whole
    // attitude to GNSS, latched to the ground. Through the ascent the gate is
    // the heading's, so a wrong heading cannot reach the tilt (on the rig the
    // full gate there pulled gross magnetometer errors into 1-2 deg of pitch);
    // under the drogue GNSS corrects the tilt as well. Only the gate changes:
    // the prior, the tilt floor and the hand-off are the launch edge's.
    if (cfg_.heading_mode == kHeadingAct && cfg_.heading_gate == kGateFullApogee && !ground && !gate_full_
        && (imu_flags & kShadowApogee))
    {
        setFlightGate(true);
        st_.heading_gate_apogee++;
        st_.heading_gate_apogee_s = launch_seen_ ? static_cast<float>(t - fit_launch_t_) : -1.0f;
    }
    fit_ground_ = ground;
    const uint32_t us = static_cast<uint32_t>(now() - c0);
    if (us > st_.heading_step_us_max)
        st_.heading_step_us_max = us;
}

// Act's gate in flight: the whole attitude (neither the vertical gate nor
// cos^4), or the heading only (the vertical gate wins over cos^4, which is
// left the config's).
void RawGnssShadow::setFlightGate(bool full)
{
    ekf_.setAttGateVertical(!full);
    ekf_.setAttGateCos4(full ? false : cfg_.ekf.att_gate_cos4);
    gate_full_ = full;
}

// The ground's: the EKF config's.
void RawGnssShadow::setGroundGate()
{
    ekf_.setAttGateVertical(cfg_.ekf.att_gate_vertical);
    ekf_.setAttGateCos4(cfg_.ekf.att_gate_cos4);
    gate_full_ = false;
}

// An epoch's part in the fit, in two units: its Doppler velocity, at the
// instant the Doppler describes, into the fit (true when it was taken); then
// the fit again, and in act mode the hand-off once it is sure -- before this
// epoch is fused.
bool RawGnssShadow::jobHeading(double age)
{
    if (cfg_.heading_mode == kHeadingOff || !fit_flight_ || !job_.in_flight)
        return false;
    if (job_.te - fit_launch_t_ > cfg_.heading_fit_max_s)
        return false;
    // at most one epoch a heading_fit_period_s: the fit holds 64, a minute of
    // the LC86G's, 6.4 s at 10 Hz
    if (cfg_.heading_fit_period_s > 0.0 && fit_last_te_ >= 0.0
        && job_.te - fit_last_te_ < cfg_.heading_fit_period_s - kFitPeriodSlackS)
        return false;
    const int64_t c0 = now();
    double r[3], v[3];
    ekf_.receiverEcefAt(age, r, v);
    double v_ned[3] = {}, var_h = 0.0;
    int used = 0;
    // in the pad's NED, where the fit integrates the IMU (the receiver's own
    // is turned from it by the Earth's curve, 1.6e-4 rad a kilometre). With
    // heading_fit_latched, the Dopplers the latch holds out of the update are
    // the fit's too (jobDvFinish), and out of the update again after it
    const uint64_t latched = job_.fit_rr;
    int n_latched = 0;
    for (int i = 0; i < built_.n && latched != 0; ++i)
        if ((latched >> i) & 1u)
        {
            built_.meas[i].has_rr = true;
            n_latched++;
        }
    const bool vel = dopplerVelocityNed(built_.meas, built_.n, r, pad_ll_[0], pad_ll_[1], v_ned, var_h, used);
    for (int i = 0; i < built_.n && latched != 0; ++i)
        if ((latched >> i) & 1u)
            built_.meas[i].has_rr = false;
    // and the filter's own north and east velocity there, for a hand-off under the latch (handOverHeading)
    {
        const double sl = std::sin(pad_ll_[0]), cl = std::cos(pad_ll_[0]);
        const double so = std::sin(pad_ll_[1]), co = std::cos(pad_ll_[1]);
        job_.hdg_fv[0] = -sl * co * v[0] - sl * so * v[1] + cl * v[2];
        job_.hdg_fv[1] = -so * v[0] + co * v[1];
    }
    const int64_t c1 = now();
    st_.heading_vel_us = static_cast<uint32_t>(c1 - c0);
    if (st_.heading_vel_us > st_.heading_vel_us_max)
        st_.heading_vel_us_max = st_.heading_vel_us;
    if (!vel)
    {
        st_.heading_vel_fails++;
        return false;
    }
    const double td = job_.te - ekf_.rrLag();   // the Dopplers' instant
    if (!fit_.gnss(td, v_ned, var_h))
        return false;                     // too slow sideways yet, or past the fit's history
    fit_last_te_ = job_.te;
    st_.heading_epochs++;
    if (n_latched > 0)
    {
        st_.heading_fit_latched_epochs++;
        st_.heading_fit_latched_rr += static_cast<uint32_t>(n_latched);
    }
    for (int i = 0; i < 3; ++i)
        job_.hdg_v[i] = v_ned[i];
    job_.hdg_var = var_h;
    job_.hdg_t = td;
    job_.hdg_sats = used;
    return true;
}

void RawGnssShadow::jobHeadingFit()
{
    const int64_t c1 = now();
    const HeadingFit::Result res = fit_.solve();
    const int64_t c2 = now();
    const double* v_ned = job_.hdg_v;
    const double var_h = job_.hdg_var, td = job_.hdg_t;
    const int used = job_.hdg_sats;
    st_.heading_solve_us = static_cast<uint32_t>(c2 - c1);
    if (st_.heading_solve_us > st_.heading_solve_us_max)
        st_.heading_solve_us_max = st_.heading_solve_us;
    st_.heading_last = res;

    double filt = 0.0;                    // the filter's heading less the fit's
    if (res.ok)
    {
        float qf[4];
        fit_.attitude(res.psi, qf);
        filt = headingBetween(ekf_.quat(), qf);
    }
    const bool act = cfg_.heading_mode == kHeadingAct;
    HeadingFitData d = {};
    d.time_us = static_cast<uint32_t>(static_cast<int64_t>(std::llround(td * 1.0e6)));
    d.psi_cdeg = sats16(res.psi * kRad2Deg * 100.0);
    d.sigma_cdeg = res.ok && res.sigma > 0.0 ? sat16(res.sigma * kRad2Deg * 100.0) : HFT_NO_SIGMA;
    d.filt_cdeg = sats16(filt * kRad2Deg * 100.0);
    d.bias_mmps2[0] = sats16(res.bias[0] * 1000.0);
    d.bias_mmps2[1] = sats16(res.bias[1] * 1000.0);
    d.speed_cmps = sat16(std::hypot(v_ned[0], v_ned[1]) * 100.0);
    d.vel_sigma_mmps = sat16(std::sqrt(var_h > 0.0 ? var_h : 0.0) * 1000.0);
    d.rms_c = sat16(res.rms * 100.0);
    d.n = static_cast<uint8_t>(res.n > 255 ? 255 : res.n);
    d.n_cut = static_cast<uint8_t>(res.n_cut > 255 ? 255 : res.n_cut);
    d.sats = static_cast<uint8_t>(used > 255 ? 255 : used);
    const bool rival = res.ok && res.rival >= 0.0 && res.rival < cfg_.heading_handoff_rival;
    if (rival)
        st_.heading_rivals++;
    d.flags = static_cast<uint8_t>((act ? HFT_ACT : 0) | (res.ok ? HFT_SOLVED : 0) | (handed_ ? HFT_HANDED : 0) |
                                   (rival ? HFT_RIVAL : 0));
    d.vel_us = sat16(static_cast<double>(st_.heading_vel_us));
    d.solve_us = sat16(static_cast<double>(st_.heading_solve_us));
    d.seed_ms = sat16((fit_launch_t_ - fit_.t0()) * 1000.0);
    // (not in the IMU-free descent: its velocity is GNSS's, and the attitude navigates nothing; nor after the apogee
    // call at all: under a chute the fit is no heading to hand over. A launch with no magnetometer heading arms it.)
    const double handoff_deg = hdg_unset_ ? cfg_.heading_handoff_unset_deg : cfg_.heading_handoff_deg;
    if (act && !handed_ && !hdg_apogee_ && !ekf_.imuFree() && res.ok && res.sigma > 0.0 &&
        res.sigma * kRad2Deg <= handoff_deg && !rival &&
        res.n >= cfg_.heading_handoff_min_epochs &&
        (res.sigma * kRad2Deg <= cfg_.heading_handoff_sure_deg || headingsApart(res, filt)))
    {
        handOverHeading(res, filt);
        d.flags |= HFT_HANDED_NOW;
        d.turn_cdeg = sats16(-filt * kRad2Deg * 100.0);
    }
    if (nhdg_ < kHdgQ)
        hdg_[nhdg_++] = d;
}

// Whether the filter's heading is further from the fit's than
// heading_handoff_apart of their combined 1-sigmas: lost, not just unsure.
// Always, with it 0.
bool RawGnssShadow::headingsApart(const HeadingFit::Result& r, double filt_minus_fit) const
{
    if (cfg_.heading_handoff_apart <= 0.0)
        return true;
    float s[3];
    ekf_.attSigmaNed(s);
    const double sd = static_cast<double>(s[2]);
    return std::fabs(filt_minus_fit) > cfg_.heading_handoff_apart * std::sqrt(r.sigma * r.sigma + sd * sd);
}

// The fit's heading to the filter: its attitude turned about the vertical
// onto the fit's, its heading's sigma the fit's, and what the old heading
// left behind undone -- the IMU biases as the pad left them, the velocity
// let go (its value kept), the satellites refused under it forgotten.
// With earth_rate (#1529) the pad's gyro bias is the still gyro's less the
// Earth's rate at the pad's heading: the pad's heading was off by the turn
// too, so the rate comes out at the turned one (pad_wb_ + e(q_pad) -
// e(turned q_pad)); up to 2 Omega cos(lat) sin(turn / 2), 6e-5 rad/s at
// 38 deg N for a 60 deg turn.
// Under the change check's latch (heading_fit_latched; the fit took the
// Dopplers it holds) no Doppler has held the velocity since the latch began,
// so the north and east velocity go by the epoch's offset from the
// Dopplers', and the position by that offset over the time since launch: the
// latch then judges the Dopplers against what the old heading left as
// unsure as it is, and the pseudoranges take the position back. The vertical
// is left as it was, for the latch to judge: let go to
// heading_handoff_vel_mps, a standing bias up to 5 of those would pass it.
void RawGnssShadow::handOverHeading(const HeadingFit::Result& r, double filt_minus_fit)
{
    const float turn = static_cast<float>(-filt_minus_fit);
    ekf_.turnHeading(turn);
    ekf_.setHeadingSigma(static_cast<float>(r.sigma));
    float wb[3], d[3];
    ekf_.earthRateTurnChange(pad_q_, pad_ll_[0], turn, d);
    for (int i = 0; i < 3; ++i)
        wb[i] = pad_wb_[i] + d[i];
    ekf_.setBiases(pad_ab_, wb, pad_Pb_);
    if (cfg_.heading_fit_latched && dv_latch_ && cfg_.dv_check == kDvAct && !cfg_.dv_deweight)
    {
        const double off = std::hypot(job_.hdg_v[0] - job_.hdg_fv[0], job_.hdg_v[1] - job_.hdg_fv[1]);
        const double s_v = std::hypot(off, cfg_.heading_handoff_vel_mps);
        const double s_p = off * std::max(0.0, job_.hdg_t - fit_launch_t_);
        ekf_.releaseHorizontal(static_cast<float>(s_v), static_cast<float>(s_p));
        st_.heading_handoff_latched++;
        st_.heading_handoff_vel_ne_mps = static_cast<float>(s_v);
        st_.heading_handoff_pos_ne_m = static_cast<float>(s_p);
    }
    else
    {
        ekf_.releaseVelocity(static_cast<float>(cfg_.heading_handoff_vel_mps));
    }
    ekf_.clearRejects();
    handed_ = true;
    st_.heading_handoffs++;
    st_.heading_turn_deg = static_cast<float>(-filt_minus_fit * kRad2Deg);
    st_.heading_handoff_s = static_cast<float>(t_prev_ - fit_launch_t_);
}

void RawGnssShadow::fillLog(uint32_t time_us, uint8_t imu_flags)
{
    RawGnssEkfData& d = log_;
    std::memset(&d, 0, sizeof(d));
    const double* lla = ekf_.lla();
    const float* v = ekf_.velNed();
    const float* q = ekf_.quat();
    d.time_us = time_us;
    d.lat_e7 = sat32(lla[0] * kRad2Deg * 1.0e7);
    d.lon_e7 = sat32(lla[1] * kRad2Deg * 1.0e7);
    d.alt_mm = sat32(lla[2] * 1000.0);
    for (int i = 0; i < 3; ++i)
    {
        d.vel_ned[i] = v[i];
        d.pos_sigma_cm[i] = sat16(static_cast<double>(ekf_.sigma(RawGnssEKF<float>::kPos + i)) * 100.0);
        d.vel_sigma_mmps[i] = sat16(static_cast<double>(ekf_.sigma(RawGnssEKF<float>::kVel + i)) * 1000.0);
    }
    for (int i = 0; i < 4; ++i)
        d.quat[i] = q[i];
    d.clk_bias_m = static_cast<float>(ekf_.clockBias());
    d.clk_drift_mps = ekf_.clockDrift();
    d.isb_gal_m = ekf_.isb(GNSS_SYS_GAL);
    d.isb_bds_m = ekf_.isb(GNSS_SYS_BDS);
    d.epoch_tow_ms = st_.last_tow_ms;
    const double age_ms = st_.last_age_s * 1000.0;
    d.epoch_age_ms = static_cast<int16_t>(age_ms > 32767.0 ? 32767 : std::lround(age_ms));
    auto u8 = [](int x) { return static_cast<uint8_t>(x < 0 ? 0 : (x > 255 ? 255 : x)); };
    d.used_pr = u8(st_.last.used_pr);
    d.used_rr = u8(st_.last.used_rr);
    d.rejected_pr = u8(st_.last.rejected_pr);
    d.rejected_rr = u8(st_.last.rejected_rr);
    d.eph_sats = u8(ephemerisSatellites());
    d.flags = static_cast<uint8_t>(RGE_RUNNING | (ekf_.clockReady() ? RGE_CLOCK : 0)
                                   | (last_timed_ ? RGE_TIMED : 0)
                                   | (levelled_ ? RGE_LEVEL : 0)
                                   | ((imu_flags & kShadowInFlight) ? RGE_IN_FLIGHT : 0) | pend_flags_);
    pend_flags_ = 0;
    d.build_us = sat16(st_.build_us);
    d.update_us = sat16(st_.update_us);
    d.prop_us = sat16(prop_n_ ? static_cast<double>(prop_sum_) / prop_n_ : 0.0);
    prop_sum_ = 0;
    prop_n_ = 0;
    log_ready_ = true;

    // its companion: the attitude's 1-sigma in NED and the IMU's biases
    RawGnssAttData& a = att_log_;
    std::memset(&a, 0, sizeof(a));
    a.time_us = time_us;
    float att_sig[3];
    ekf_.attSigmaNed(att_sig);
    const float* ab = ekf_.accelBias();
    float wb[3];
    ekf_.gyroBiasImu(wb);   // the IMU's, also through a rail (the roll's state holds the rate then)
    for (int i = 0; i < 3; ++i)
    {
        a.att_sigma_cdeg[i] = sat16(static_cast<double>(att_sig[i]) * kRad2Deg * 100.0);
        a.acc_bias_mps2[i] = ab[i];
        a.gyro_bias_dps[i] = static_cast<float>(static_cast<double>(wb[i]) * kRad2Deg);
        a.acc_bias_sigma_mmps2[i] =
            sat16(static_cast<double>(ekf_.sigma(RawGnssEKF<float>::kAccBias + i)) * 1000.0);
        a.gyro_bias_sigma_mdps[i] =
            sat16(static_cast<double>(ekf_.sigma(RawGnssEKF<float>::kGyroBias + i)) * kRad2Deg * 1000.0);
    }
    att_log_ready_ = true;
}

bool RawGnssShadow::takeLog(RawGnssEkfData& out)
{
    if (!log_ready_)
        return false;
    out = log_;
    log_ready_ = false;
    return true;
}

bool RawGnssShadow::takeAttLog(RawGnssAttData& out)
{
    if (!att_log_ready_)
        return false;
    out = att_log_;
    att_log_ready_ = false;
    return true;
}

static_assert(RawGnssEKF<float>::N == PCX_COV_N, "PCX_COV carries the filter's whole covariance");
static_assert(EphemerisFrames::kMaxPayload + EphemerisFrames::kFrameOverhead <= PCX_EPH_MAX_FRAME,
              "a held ephemeris, framed, must fit one PCX_EPH record");
static_assert(RawEpoch::kMaxObs <= 255, "PCX_NAV's epoch_meas and epoch_fused are a byte");

RawGnssShadow::EpochInState RawGnssShadow::epochInState() const
{
    EpochInState e;
    // the phases up to kJobClock build and check it without touching the
    // state (a heading hand-over at kJobHeadingFit turns the attitude, but
    // only in flight: never at the launch tick, which comes before it)
    if (!job_.active || job_.phase <= kJobClock)
        return e;
    switch (job_.phase)
    {
    case kJobScreen:
    case kJobScreenDry:
        e.stage = PCE_CLOCK;
        break;
    case kJobFuse:
        e.stage = PCE_FUSING;
        break;
    case kJobCarrier:
    case kJobCarrierFuse:
        e.stage = PCE_CARRIER;
        break;
    default:
        e.stage = PCE_CLOSING;
        break;
    }
    e.tow_ms = static_cast<uint32_t>(std::llround(std::fmod(built_.tow_s, 604800.0) * 1000.0));
    e.meas = static_cast<uint8_t>(built_.n);
    e.fused = static_cast<uint8_t>(job_.fused);
    return e;
}

void RawGnssShadow::capturePadContext(uint32_t tick_us)
{
    PadContextNav& n = pcx_nav_;
    std::memset(&n, 0, sizeof(n));
    n.filter_time_us = tick_us;
    // the state as this tick finds it: at the filter's last step (this tick's
    // is still to come; the step's IMU stamp, not the filter's own sum of its
    // float steps), and part-way through an epoch if it was working one
    // (#1626 K6)
    if (running_)
        n.state_time_us = static_cast<uint32_t>(static_cast<uint64_t>(std::llround(t_prev_ * 1.0e6)));
    const EpochInState ep = epochInState();
    n.epoch_stage = ep.stage;
    n.epoch_tow_ms = ep.tow_ms;
    n.epoch_meas = ep.meas;
    n.epoch_fused = ep.fused;
    const double* lla = ekf_.lla();
    const float* v = ekf_.velNed();
    const float* q = ekf_.quat();
    const float* ab = ekf_.accelBias();
    float wb[3];
    ekf_.gyroBiasImu(wb);   // the IMU's, also through a rail
    for (int i = 0; i < 3; ++i)
    {
        n.lla[i] = lla[i];
        n.vel_ned[i] = v[i];
        n.acc_bias_mps2[i] = ab[i];
        n.gyro_bias_rps[i] = wb[i];
    }
    for (int i = 0; i < 4; ++i)
        n.quat[i] = q[i];
    n.clk_bias_m = ekf_.clockBias();
    n.clk_drift_mps = ekf_.clockDrift();
    n.isb_gal_m = ekf_.isb(GNSS_SYS_GAL);
    n.isb_bds_m = ekf_.isb(GNSS_SYS_BDS);
    n.baro_offset_m = static_cast<float>(baro_offset_);
    const bool decl = have_seed_ && seed_.have_declination;
    if (decl)
    {
        n.declination_rad = seed_.declination_rad;
        n.field_ut = seed_.field_ut;
    }
    if (have_iono_)
    {
        std::memcpy(n.iono, iono_in_.raw, sizeof(n.iono));
        n.iono_gps_day = iono_in_.gps_day;
    }
    n.iono_source = ionoSource();
    n.flags = static_cast<uint8_t>((running_ ? PCN_RUNNING : 0) | (ekf_.clockReady() ? PCN_CLOCK : 0)
                                   | (baro_seen_ ? PCN_BARO : 0) | (have_iono_ ? PCN_IONO : 0)
                                   | (decl ? PCN_DECLINATION : 0) | (cfg_.primary ? PCN_PRIMARY : 0)
                                   | (ep.stage != PCE_NONE ? PCN_MID_EPOCH : 0)
                                   | (cfg_.ekf.earth_rate ? PCN_EARTH_RATE : 0));
    // the covariance's upper triangle, row by row
    int k = 0;
    for (int i = 0; i < PCX_COV_N; ++i)
        for (int j = i; j < PCX_COV_N; ++j)
            pcx_cov_[k++] = ekf_.P(i, j);
    // the pad survey's corrections, GPS, Galileo, BeiDou
    pcx_nsurvey_ = 0;
    for (int sys = GNSS_SYS_GPS; sys <= GNSS_SYS_BDS; ++sys)
    {
        for (int prn = 1; prn < 64 && pcx_nsurvey_ < kPcxSurveyMax; ++prn)
        {
            double corr = 0.0;
            if (survey_.correction(sys, prn, corr))
                pcx_survey_[pcx_nsurvey_++] = PadSurveyEntry{static_cast<uint8_t>(sys), static_cast<uint8_t>(prn),
                                                             static_cast<float>(corr)};
        }
    }
    pcx_sum_ = survey_.summary();
    pcx_due_us_ = tick_us + static_cast<uint32_t>(cfg_.pad_context_delay_s * 1.0e6);
    pcx_stage_ = 0;
    pcx_eph_next_ = 0;
    pcx_neph_ = eph_frames_.count();
    pcx_pending_ = true;
    st_.pad_contexts++;
}

bool RawGnssShadow::takePadContext(uint8_t* out, size_t cap, size_t& len, uint32_t now_us)
{
    if (!pcx_pending_ || static_cast<int32_t>(now_us - pcx_due_us_) < 0 || out == nullptr)
        return false;
    constexpr int kCovParts = (PCX_COV_VALUES + PCX_COV_PER_PART - 1) / PCX_COV_PER_PART;
    const int survey_parts = pcx_nsurvey_ == 0 ? 1 : (pcx_nsurvey_ + PCX_SURVEY_PER_PART - 1) / PCX_SURVEY_PER_PART;
    PadContextHeader h = {now_us, 0, 0, 1};
    uint8_t* body = out + sizeof(h);
    size_t body_len = 0;
    if (pcx_stage_ == 0)
    {
        h.kind = PCX_NAV;
        body_len = sizeof(PadContextNav);
        if (sizeof(h) + body_len > cap)
            return false;
        std::memcpy(body, &pcx_nav_, body_len);
    }
    else if (pcx_stage_ <= kCovParts)
    {
        const int part = pcx_stage_ - 1;
        PadContextCov c = {};
        c.first = static_cast<uint16_t>(part * PCX_COV_PER_PART);
        const int left = PCX_COV_VALUES - c.first;
        c.n = static_cast<uint8_t>(left < PCX_COV_PER_PART ? left : PCX_COV_PER_PART);
        for (int i = 0; i < c.n; ++i)
            c.p[i] = pcx_cov_[c.first + i];
        h.kind = PCX_COV;
        h.part = static_cast<uint8_t>(part);
        h.parts = static_cast<uint8_t>(kCovParts);
        body_len = padContextCovWireSize(c.n);
        if (sizeof(h) + body_len > cap)
            return false;
        std::memcpy(body, &c, body_len);
    }
    else if (pcx_stage_ <= kCovParts + survey_parts)
    {
        const int part = pcx_stage_ - 1 - kCovParts;
        PadContextSurvey sv = {};
        sv.tracked = pcx_sum_.tracked;
        sv.settling = pcx_sum_.settling;
        sv.corrected = pcx_sum_.corrected;
        sv.pad_ok = pcx_sum_.pad_ok ? 1 : 0;
        sv.rms_m = pcx_sum_.rms_m;
        sv.pad_offset_m = pcx_sum_.pad_offset_m;
        const int first = part * PCX_SURVEY_PER_PART;
        const int left = pcx_nsurvey_ - first;
        sv.n = static_cast<uint8_t>(left < 0 ? 0 : (left < PCX_SURVEY_PER_PART ? left : PCX_SURVEY_PER_PART));
        for (int i = 0; i < sv.n; ++i)
            sv.e[i] = pcx_survey_[first + i];
        h.kind = PCX_SURVEY;
        h.part = static_cast<uint8_t>(part);
        h.parts = static_cast<uint8_t>(survey_parts);
        body_len = padContextSurveyWireSize(sv.n);
        if (sizeof(h) + body_len > cap)
            return false;
        std::memcpy(body, &sv, body_len);
    }
    else
    {
        // then each ephemeris held at the launch tick, framed as the receiver
        // framed it, or would have (a satellite's newer one, since, in its
        // place)
        if (pcx_eph_next_ >= pcx_neph_ || cap < sizeof(h))
        {
            pcx_pending_ = false;
            return false;
        }
        h.kind = PCX_EPH;
        h.part = static_cast<uint8_t>(pcx_eph_next_);
        h.parts = static_cast<uint8_t>(pcx_neph_);
        body_len = eph_frames_.frame(pcx_eph_next_, body, cap - sizeof(h));
        if (body_len == 0)
            return false;
        pcx_eph_next_++;
        std::memcpy(out, &h, sizeof(h));
        len = sizeof(h) + body_len;
        return true;
    }
    pcx_stage_++;
    std::memcpy(out, &h, sizeof(h));
    len = sizeof(h) + body_len;
    return true;
}

}  // namespace gnss_raw
