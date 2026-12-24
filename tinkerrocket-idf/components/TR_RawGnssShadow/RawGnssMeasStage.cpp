// RawGnssMeasStage.cpp — see RawGnssMeasStage.h
#include "RawGnssMeasStage.h"

#include <cmath>

#include "RtcmEphemeris.h"
#include "eph_week_check.h"
#include "gnss/atmo.h"
#include "gnss/types.h"

namespace gnss_raw
{

namespace
{

int16_t sat16s(int v)
{
    return static_cast<int16_t>(v < -32767 ? -32767 : (v > 32767 ? 32767 : v));
}

// an observation in capEpoch: not one the builder would build, a candidate,
// picked, a candidate under the elevation mask (the L1 band's with a row
// budget), an L5-band one for the budget to fill with
constexpr int8_t kNot = -1, kCand = 0, kPicked = 1, kMasked = 2, kFill = 3;

// the cap's order: by score, a tie to the lower system, then the lower PRN
bool capBetter(const RawEpoch& in, const float* score, int a, int b)
{
    if (score[a] != score[b])
        return score[a] > score[b];
    if (in.obs[a].sys != in.obs[b].sys)
        return in.obs[a].sys < in.obs[b].sys;
    return in.obs[a].prn < in.obs[b].prn;
}

}  // namespace

RawGnssMeasStage::RawGnssMeasStage() : RawGnssMeasStage(Config()) {}

RawGnssMeasStage::RawGnssMeasStage(const Config& cfg)
    : cfg_(withBudget(cfg)), builder_(cfg_.meas), l5_bias_(cfg_.l5_bias), cap_(cfg.sat_cap)
{
}

// What a row budget changes beside the rows (the header's): the orbits after a
// gap solved for the L1 band's satellites first, the delay between the bands
// taken from kBudgetBiasPairs satellites or more, and an own-band L5 code
// fused only beside its satellite's L1-band one.
RawGnssMeasStage::Config RawGnssMeasStage::withBudget(const Config& cfg)
{
    Config c = cfg;
    if (c.sat_cap > 0 && c.row_cap > 0)
    {
        c.meas.lite_l1_first = true;
        if (c.l5_bias.min_pairs < kBudgetBiasPairs)
            c.l5_bias.min_pairs = kBudgetBiasPairs;
        c.l5_bias.alone = false;
    }
    return c;
}

bool RawGnssMeasStage::onEphemeris(const uint8_t* payload, size_t len)
{
    // The gnss-sdr-dev board's BeiDou rates (its 4001 sub-type 9, behind each
    // 1042): onto their ephemeris, whose pseudorange the board's profile
    // fuses only with them (GnssSignalProfile::pr_needs_eph_rates).
    BdsRates br;
    if (decodeBdsRates(payload, len, br))
    {
        if (store_.addBdsRates(br.prn, br.week, br.toe, br.iode, br.adot, br.delta_n_dot, br.has_tgd5, br.tgd5))
            st_.eph_rates++;
        return true;
    }
    gps_eph_t e;
    if (!decodeEphemeris(payload, len, week_ != 0 ? week_ : cfg_.default_week, e))
    {
        st_.eph_bad++;
        return false;
    }
    // #1792: where the last epoch named its week, the same check as a
    // driver's (addEphemeris), the week RTCM's: of transmission
    if (last_week_ != 0 && !EphWeek::nearReceiver(e, last_week_, last_tow_s_, kEphMaxOffsetS, /*transmit_week=*/true))
    {
        st_.eph_bad++;
        return false;
    }
    file(e);
    return true;
}

void RawGnssMeasStage::file(const gps_eph_t& e)
{
    if (store_.add(e))
    {
        st_.eph_added++;
        countSatellites();
    }
}

void RawGnssMeasStage::countSatellites()
{
    st_.eph_sats = sat16s(store_.satellites(GNSS_SYS_GPS) + store_.satellites(GNSS_SYS_GAL)
                          + store_.satellites(GNSS_SYS_BDS));
}

bool RawGnssMeasStage::addEphemeris(const gps_eph_t& e)
{
    // The RTCM decode gives only what the builder can place, and a driver's
    // is held to the same: a GPS, Galileo or BeiDou MEO/IGSO satellite
    // (gnss/eph.h has no GEO orbit), PRN 1-63, or a GLONASS slot 1-24.
    bool ok = e.valid != 0 && stageSys(e.sys) && e.prn >= 1 && e.prn < kPrns
              && !(e.sys == GNSS_SYS_BDS && (e.prn <= 5 || e.prn >= 59)) && !(e.sys == GNSS_SYS_GLO && e.prn > 24);
    // And, where the last epoch named its week, its toe within
    // kEphMaxOffsetS of the receiver's time: the store goes by second of week
    // alone, so one a whole number of weeks old (a receiver's stored copy)
    // would be taken as today's. (That epoch's own week, not the last one
    // named: past the week's turn the two differ.) A driver's week is the
    // toe's own (eph_week_check.h).
    if (ok && last_week_ != 0)
        ok = EphWeek::nearReceiver(e, last_week_, last_tow_s_, kEphMaxOffsetS, /*transmit_week=*/false);
    if (!ok)
    {
        st_.eph_bad++;
        return false;
    }
    file(e);
    return true;
}

bool RawGnssMeasStage::hasEphemeris(int sys, int prn, double tow_gps) const
{
    const double to_sys = sys == GNSS_SYS_BDS ? BDT_MINUS_GPST : 0.0;   // as the builder picks
    return store_.select(sys, prn, tow_gps + to_sys) != nullptr;
}

const gps_eph_t* RawGnssMeasStage::padEphemeris(int sys, int prn) const
{
    if (!timeKnown())
        return nullptr;
    const double to_sys = sys == GNSS_SYS_BDS ? BDT_MINUS_GPST : 0.0;   // as the builder picks
    return store_.standIn(sys, prn, last_tow_s_ + to_sys);
}

void RawGnssMeasStage::setIono(const ShadowIono& io)
{
    iono_in_ = io;
    have_iono_ = true;
    iono_dirty_ = true;
}

bool RawGnssMeasStage::ionoAgeDays(int& days) const
{
    if (!have_iono_ || week_ == 0 || last_tow_s_ < 0.0)
        return false;
    const int today = static_cast<int>(week_) * 7 + static_cast<int>(last_tow_s_ / 86400.0);
    days = today - static_cast<int>(iono_in_.gps_day);
    return true;
}

void RawGnssMeasStage::see(const TimedRawEpoch& e)
{
    st_.epochs++;
    if (e.gps_week != 0)
        week_ = e.gps_week;
    // #1792: the first epoch to name its week, or one that names another
    // (after untimed epochs, or a receiver that corrects its week): what was
    // filed before it with no week to check by, or by another week (a
    // receiver's stored copies, sent at its start), is checked now, before
    // this epoch picks by it. A copy a day or more off goes: the store would
    // take one a whole number of weeks off as today's, and one merely hours
    // old is the store's to replace, not a bad copy. RTCM's week rule, the
    // lenient one: the store does not say which path filed what.
    if (e.gps_week != 0 && e.gps_week != last_week_)
    {
        const int week = e.gps_week;
        const double tow = e.epoch.tow_s;
        const size_t gone = store_.removeIf([week, tow](const gps_eph_t& h) {
            return EphWeek::offsetS(h, week, tow, /*transmit_week=*/true) >= kEphStaleS;
        });
        if (gone != 0)
        {
            st_.eph_bad += static_cast<uint32_t>(gone);
            countSatellites();
        }
    }
    last_week_ = e.gps_week;
    last_tow_s_ = e.epoch.tow_s;
    st_.last_timed = e.mcu_us != 0 ? 1 : 0;
    // which satellites the receiver tracks that it has not sent the ephemeris of
    // (the cheaper build keeps each one found, for offer)
    const bool lite = cfg_.meas.lite;
    int tracked = 0, no_eph = 0;
    for (int i = 0; i < e.epoch.n; ++i)
    {
        const RawObs& o = e.epoch.obs[i];
        if (lite && i < RawEpoch::kMaxObs)
            eph_of_[i] = nullptr;
        if (!o.has_pr || !stageSys(o.sys))
            continue;
        const double to_sys = o.sys == GNSS_SYS_BDS ? BDT_MINUS_GPST : 0.0;   // as the builder picks
        const gps_eph_t* eph = store_.select(o.sys, o.prn, e.epoch.tow_s + to_sys);
        if (lite && i < RawEpoch::kMaxObs)
            eph_of_[i] = eph;
        // a satellite once, whichever bands it has: an L5-band signal counts
        // only where its satellite has no L1-band one in the epoch
        if (o.band != kBandL1)
        {
            bool l1 = false;
            for (int j = 0; j < e.epoch.n && !l1; ++j)
                l1 = e.epoch.obs[j].band == kBandL1 && e.epoch.obs[j].sys == o.sys && e.epoch.obs[j].prn == o.prn
                     && e.epoch.obs[j].has_pr;
            if (l1)
                continue;
        }
        tracked++;
        if (eph == nullptr)
            no_eph++;
    }
    st_.tracked = sat16s(tracked);
    st_.tracked_no_eph = sat16s(no_eph);
    int age = 0;
    st_.iono_age_known = ionoAgeDays(age) ? 1 : 0;
    st_.iono_age_days = sat16s(age);
}

void RawGnssMeasStage::chooseIono(bool in_flight, BuiltEpoch& out)
{
    out.iono_changed = 0;
    // made on the pad and kept through the flight: a change there would
    // start the survey over with no pad left to survey
    if (!in_flight)
    {
        int age = 0;
        // #1626 T5: a set dated after the receiver's date is not today's either
        // (on the rig the NVS set was from a pad 45 days after the scenario's
        // sky, and its Klobuchar was applied to that sky)
        const bool use = have_iono_ && (!ionoAgeDays(age) || (age >= 0 && age <= cfg_.iono_max_age_days));
        if (iono_dirty_ || use != use_broadcast_)
        {
            builder_.setIono(use ? RawMeasBuilder::ionoFromBroadcast(iono_in_.raw) : gps_iono_t{});
            use_broadcast_ = use;
            iono_dirty_ = false;
            out.iono_changed = 1;         // the pad survey's residuals were against the other model
            iono_choices_++;
        }
    }
    out.use_broadcast = use_broadcast_ ? 1 : 0;
    out.iono_choices = iono_choices_;
}

void RawGnssMeasStage::begin(const TimedRawEpoch& e, const double* r_approx, bool in_flight, BuiltEpoch& out)
{
    e_ = &e;
    chooseIono(in_flight, out);
    // No stress on the Doppler here: the filter adds it from the IMU's own
    // largest specific force since the last epoch (RawGnssShadow's checks).
    builder_.begin(e.epoch, r_approx, 0.0);
    out.mcu_us = e.mcu_us;
    out.tow_s = e.epoch.tow_s;
    out.gps_week = e.gps_week;
    out.rr_paired = e.rr_paired;
    out.n = 0;
    for (int k = 0; k < 3; ++k)
        out.r_approx[k] = r_approx != nullptr ? r_approx[k] : 0.0;
    out.build_us = 0;
}

bool RawGnssMeasStage::next(BuiltEpoch& out, int max_obs)
{
    if (e_ == nullptr)
        return true;
    const int n0 = out.n;
    out.n = builder_.next(e_->epoch, store_, out.meas, out.n, RawEpoch::kMaxObs, max_obs);
    for (int i = n0; i < out.n; ++i)
        out.lock_age_s[i] = builder_.relockAge(out.meas[i].sys, out.meas[i].prn, out.tow_s);
    if (!builder_.done(e_->epoch))
        return false;
    // the epoch is whole: its own-band L5 codes onto the L1 band's clock (L5CodeBias.h)
    l5_bias_.apply(out.meas, out.n, out.tow_s);
    e_ = nullptr;
    return true;
}

void RawGnssMeasStage::build(const TimedRawEpoch& e, const double* r_approx, bool in_flight, BuiltEpoch& out)
{
    const int64_t c0 = now();
    begin(e, r_approx, in_flight, out);
    while (!next(out, RawEpoch::kMaxObs))
    {
    }
    out.build_us = static_cast<uint32_t>(now() - c0);
    st_.build_us = out.build_us;
    if (out.build_us > st_.build_us_max)
        st_.build_us_max = out.build_us;
}

bool RawGnssMeasStage::offer(const TimedRawEpoch& e, const ShadowNav& nav, BuiltEpoch& out)
{
    see(e);
    // an epoch the filter will not take still tells which satellites are tracked
    if (e.mcu_us == 0)
    {
        st_.untimed++;
        builder_.noteEpoch(e.epoch);
        return false;
    }
    if (!nav.running)
    {
        st_.idle++;
        builder_.noteEpoch(e.epoch);
        return false;
    }
    double r[3];
    geo_to_ecef(nav.lla[0], nav.lla[1], nav.lla[2], r);
    // the filter's vertical velocity, for the troposphere's rate (the builder's tropo_rate)
    builder_.setClimbRate(-static_cast<double>(nav.vel_ned[2]));
    // the turn counter's geometry-free carrier (none without the L5 band's carriers)
    out.n_gf = e.n_l5 > 0 ? gf_.step(e, out.gf, TimedRawEpoch::kMaxL5) : 0;
    if (cfg_.meas.lite)
    {
        offerLite(e, nav, r, out);
        st_.built++;
        return true;
    }
    if (cfg_.sat_cap > 0)
    {
        useNavCap(nav);
        // every satellite's lock age from the whole sky, then the build from
        // the cap's picks (begin() notes them again at the same time: no gap)
        builder_.noteEpoch(e.epoch);
        capEpoch(e);
        build(sel_, r, nav.in_flight != 0, out);
        capBuilt(out);
    }
    else
    {
        build(e, r, nav.in_flight != 0, out);
    }
    st_.built++;
    return true;
}

// offer()'s build in the cheaper build: the same epoch built from the same
// picks, with the filter's geodetic position as it has it, each
// observation's ephemeris as see() looked it up, and the picks' lock ages
// noted once (with the whole sky's, at the same time). Once the filter has
// taken its receiver clock (nav.clock: from its first epoch with a code since
// it started, the whole sky), the orbits that come due at once are solved a
// few an epoch (spread).
void RawGnssMeasStage::offerLite(const TimedRawEpoch& e, const ShadowNav& nav, const double r[3], BuiltEpoch& out)
{
    builder_.noteEpoch(e.epoch);
    const TimedRawEpoch* use = &e;
    const gps_eph_t* const* eph = eph_of_;
    if (cfg_.sat_cap > 0)
    {
        useNavCap(nav);                  // the cap governor's cap, as offer() takes it
        capEpoch(e);
        use = &sel_;
        eph = sel_eph_;
    }
    const int64_t c0 = now();
    chooseIono(nav.in_flight != 0, out);
    builder_.beginWith(use->epoch, r, nav.lla, 0.0, true, nav.clock != 0);
    out.mcu_us = use->mcu_us;
    out.tow_s = use->epoch.tow_s;
    out.gps_week = use->gps_week;
    out.rr_paired = use->rr_paired;   // the Dopplers in pairs' mark, as begin() takes it
    for (int k = 0; k < 3; ++k)
        out.r_approx[k] = r[k];
    out.n = builder_.nextWith(use->epoch, store_, eph, out.meas, 0, RawEpoch::kMaxObs, RawEpoch::kMaxObs);
    for (int i = 0; i < out.n; ++i)
        out.lock_age_s[i] = builder_.relockAge(out.meas[i].sys, out.meas[i].prn, out.tow_s);
    l5_bias_.apply(out.meas, out.n, out.tow_s);   // as next() does it
    out.build_us = static_cast<uint32_t>(now() - c0);
    st_.build_us = out.build_us;
    if (out.build_us > st_.build_us_max)
        st_.build_us_max = out.build_us;
    if (cfg_.sat_cap > 0)
        capBuilt(out);
}

// The governor's cap (RawGnssShadow's, in its navigation state) where it
// gives one and the stage caps at all: the Beetle's stage, with none, never
// takes one.
void RawGnssMeasStage::useNavCap(const ShadowNav& nav)
{
    cap_ = cfg_.sat_cap;
    if (cfg_.sat_cap > 0 && nav.sat_cap > 0)
        cap_ = nav.sat_cap < RawEpoch::kMaxObs ? nav.sat_cap : RawEpoch::kMaxObs;
    st_.sat_cap = static_cast<int16_t>(cap_);
}

// The cap's picks from e into sel_: of the satellites the builder would build
// (a pseudorange at or above its system's C/N0 floor, an ephemeris), up to
// kCapGps GPS ones first, then any, to the cap in use (cap_: sat_cap, or the
// governor's). Each by its C/N0, kCapHoldDb more if it was built the last
// epoch; a tie goes to the lower system, then the lower PRN, so the same sky
// always gives the same picks. The cap knows
// no elevations: a satellite its build dropped under the mask (capBuilt) is
// picked only after every other, and not among the GPS ones, until it is
// tried again. sel_ keeps e's order. Above the stage's own sat_cap (the
// governor's), its first sat_cap picks are the ones a build at sat_cap
// makes, each pass taking the same satellites in the same order up to it:
// floor_picked_. With a row budget (row_cap) all of that is the L1 band's
// rows alone, and fillL5 then adds the L5 band's.
void RawGnssMeasStage::capEpoch(const TimedRawEpoch& e)
{
    const bool l1_first = l1First();
    const RawEpoch& in = e.epoch;
    const int n = in.n < RawEpoch::kMaxObs ? in.n : RawEpoch::kMaxObs;
    // a satellite rises through the mask in minutes: those under it are
    // tried again, as any other, kCapMaskRetryS after the first of them
    if (any(masked_) && std::fabs(gps_time_diff(in.tow_s, masked_tow_)) >= kCapMaskRetryS)
        for (int s = 0; s < kStageSys; ++s)
            masked_[s] = 0;
    if (any(masked_l5_) && std::fabs(gps_time_diff(in.tow_s, masked_l5_tow_)) >= kCapMaskRetryS)
        for (int s = 0; s < kStageSys; ++s)
            masked_l5_[s] = 0;
    float score[RawEpoch::kMaxObs];
    int8_t state[RawEpoch::kMaxObs];
    int cand_sats = 0;                    // the candidates not under the mask
    for (int i = 0; i < n; ++i)
    {
        const RawObs& o = in.obs[i];
        state[i] = kNot;
        score[i] = 0.0f;
        if (!o.has_pr || !stageSys(o.sys) || o.prn >= kPrns || o.cn0_dbhz < cfg_.meas.signal(o.sys, o.band).cn0_min_pr
            || !(cfg_.meas.lite ? eph_of_[i] != nullptr : hasEphemeris(o.sys, o.prn, in.tow_s)))
            continue;
        if (l1_first && o.band != kBandL1)
        {
            // the budget's to fill with, once the L1 band has its picks --
            // where it has a Doppler to fuse, or a code moved onto the L1
            // band's: a place is not for a row with at most its own code
            if (!o.pr_l1 && !(o.has_rate && !(o.cn0_dbhz < cfg_.meas.signal(o.sys, o.band).cn0_min_rr)))
                continue;
            state[i] = kFill;
            score[i] = o.cn0_dbhz + (((picked_l5_[o.sys] >> o.prn) & 1u) != 0 ? kCapHoldDb : 0.0f);
            continue;
        }
        bool first = true;                // a satellite's first observation counts it
        for (int j = 0; j < i; ++j)
            if (state[j] != kNot && state[j] != kFill && in.obs[j].sys == o.sys && in.obs[j].prn == o.prn)
                first = false;
        const bool masked = ((masked_[o.sys] >> o.prn) & 1u) != 0;
        cand_sats += first && !masked ? 1 : 0;
        state[i] = masked ? kMasked : kCand;
        score[i] = o.cn0_dbhz + (((picked_[o.sys] >> o.prn) & 1u) != 0 ? kCapHoldDb : 0.0f);
    }
    auto better = [&](int a, int b) { return capBetter(in, score, a, b); };
    uint64_t picked[kStageSys] = {};
    int sats = 0, kept = 0;               // picked; of them, not under the mask
    for (int pass = 0; pass < 3; ++pass)
    {
        // GPS first, then any, then those under the mask
        const int want = pass == 0 ? (cap_ < kCapGps ? cap_ : kCapGps) : cap_;
        const int8_t from = pass < 2 ? kCand : kMasked;
        while (sats < want)
        {
            int best = -1;
            for (int i = 0; i < n; ++i)
                if (state[i] == from && (pass != 0 || in.obs[i].sys == GNSS_SYS_GPS) && (best < 0 || better(i, best)))
                    best = i;
            if (best < 0)
                break;
            const uint8_t sys = in.obs[best].sys, prn = in.obs[best].prn;
            for (int i = 0; i < n; ++i)   // the satellite, every observation of it
                if (state[i] == from && in.obs[i].sys == sys && in.obs[i].prn == prn)
                    state[i] = kPicked;
            picked[sys] |= uint64_t{1} << prn;
            sats++;
            kept += from == kCand ? 1 : 0;
            if (sats == cfg_.sat_cap)
                for (int s = 0; s < kStageSys; ++s)
                    floor_picked_[s] = picked[s];
        }
    }
    if (sats < cfg_.sat_cap)
        for (int s = 0; s < kStageSys; ++s)
            floor_picked_[s] = picked[s];
    if (l1_first)
    {
        // the rows the build is expected to make of the picks: those under
        // the mask it drops
        int rows = 0;
        for (int i = 0; i < n; ++i)
            rows += state[i] == kPicked && ((masked_[in.obs[i].sys] >> in.obs[i].prn) & 1u) == 0 ? 1 : 0;
        cand_sats += fillL5(in, n, state, score, rows);
    }
    sel_.epoch.tow_s = in.tow_s;
    sel_.epoch.rr_unrounded = in.rr_unrounded;   // the epoch's own, not a pick's: the builder's Doppler step
    int k = 0;
    for (int i = 0; i < n; ++i)
        if (state[i] == kPicked)
        {
            if (cfg_.meas.lite)
                sel_eph_[k] = eph_of_[i];   // see()'s, for the cheaper build
            sel_.epoch.obs[k++] = in.obs[i];
        }
    sel_.epoch.n = k;
    sel_.mcu_us = e.mcu_us;
    sel_.arrival_us = e.arrival_us;
    sel_.gps_week = e.gps_week;
    sel_.rr_paired = e.rr_paired;
    for (int s = 0; s < kStageSys; ++s)
        picked_[s] = picked[s];
    st_.capped_out += static_cast<uint32_t>(cand_sats - kept);
}

// The row budget's fill, after the L1 band's picks (state; rows of them
// expected built): L5-band rows into state up to row_cap rows in all -- the
// satellites with no L1-band row to pick first, then the picked ones' second
// band -- best C/N0 first, one built the epoch before counting kCapHoldDb
// more (score). Not a satellite known to be under the elevation mask on
// either band. Returns the satellites it left out that have no L1-band row
// (capped_out's: the L1 band counted its own).
int RawGnssMeasStage::fillL5(const RawEpoch& in, int n, int8_t* state, const float* score, int rows)
{
    // the satellites with an L1-band row to pick, and of them the picked
    uint64_t l1[kStageSys] = {}, l1_picked[kStageSys] = {};
    for (int i = 0; i < n; ++i)
        if (state[i] != kNot && state[i] != kFill)
        {
            const uint64_t bit = uint64_t{1} << in.obs[i].prn;
            l1[in.obs[i].sys] |= bit;
            l1_picked[in.obs[i].sys] |= state[i] == kPicked ? bit : 0;
        }
    int left = 0;                         // satellites left out
    for (int s = 0; s < kStageSys; ++s)
        picked_l5_[s] = 0;
    for (int pass = 0; pass < 2; ++pass)
    {
        // those a row of this pass may be of: none on the L1 band, then the picked
        uint64_t may[kStageSys];
        for (int s = 0; s < kStageSys; ++s)
            may[s] = (pass == 0 ? ~l1[s] : l1_picked[s]) & ~(masked_[s] | masked_l5_[s]);
        for (;;)
        {
            int best = -1, waiting = 0;
            for (int i = 0; i < n; ++i)
            {
                if (state[i] != kFill || ((may[in.obs[i].sys] >> in.obs[i].prn) & 1u) == 0)
                    continue;
                waiting++;
                if (best < 0 || capBetter(in, score, i, best))
                    best = i;
            }
            if (best < 0)
                break;
            if (rows >= cfg_.row_cap)
            {
                st_.l5_left_out += static_cast<uint32_t>(waiting);
                left += pass == 0 ? waiting : 0;
                break;
            }
            state[best] = kPicked;
            picked_l5_[in.obs[best].sys] |= uint64_t{1} << in.obs[best].prn;
            rows++;
            st_.l5_rows++;
        }
    }
    return left;
}

// After the build of the cap's picks: the hold is for the satellites built,
// and a pick the build dropped -- under the elevation mask, the one test the
// cap cannot make -- is picked last from now on (capEpoch), so it does not
// keep a place a satellite that can be built is waiting for. A pick the
// cheaper build left out while its orbit's solve waits (RawMeasBuilder::
// waiting) was not dropped: it keeps its hold. Built at the governor's cap
// above sat_cap, the epoch says which of its measurements a build at sat_cap
// would have made, where it has others (floor_keep).
void RawGnssMeasStage::capBuilt(BuiltEpoch& out)
{
    // with a row budget, each band's rows for its own holds and masks
    const bool l1_first = l1First();
    uint64_t built[kStageSys] = {}, built_l5[kStageSys] = {};
    for (int i = 0; i < out.n; ++i)
        if (stageSys(out.meas[i].sys) && out.meas[i].prn < kPrns)
            (l1_first && out.meas[i].band != kBandL1 ? built_l5 : built)[out.meas[i].sys] |= uint64_t{1}
                                                                                             << out.meas[i].prn;
    if (cfg_.meas.lite)
        for (int s = 0; s < kStageSys; ++s)
        {
            const uint64_t waiting = builder_.waiting(s);
            built[s] |= l1_first ? waiting & picked_[s] : waiting;
            built_l5[s] |= waiting & picked_l5_[s];
        }
    const bool none = !any(masked_), none_l5 = !any(masked_l5_);
    for (int s = 0; s < kStageSys; ++s)
    {
        masked_[s] = (masked_[s] | picked_[s]) & ~built[s];
        picked_[s] = built[s];
        masked_l5_[s] = (masked_l5_[s] | picked_l5_[s]) & ~built_l5[s];
        picked_l5_[s] = built_l5[s];
    }
    if (none && any(masked_))
        masked_tow_ = out.tow_s;
    if (none_l5 && any(masked_l5_))
        masked_l5_tow_ = out.tow_s;
    out.floor_trim = 0;
    out.floor_keep = 0;
    if (cap_ > cfg_.sat_cap)
        floorKeep(out);
}

// Built above sat_cap: its measurements of the floor's picks (floor_picked_),
// and whether it has others.
__attribute__((noinline)) void RawGnssMeasStage::floorKeep(BuiltEpoch& out) const
{
    int kept = 0;
    for (int i = 0; i < out.n; ++i)
        if (stageSys(out.meas[i].sys) && out.meas[i].prn < kPrns
            && ((floor_picked_[out.meas[i].sys] >> out.meas[i].prn) & 1u) != 0)
        {
            out.floor_keep |= uint64_t{1} << i;
            kept++;
        }
    out.floor_trim = kept < out.n ? 1 : 0;
}

#ifdef TR_EPH_CAPACITY
bool RawGnssMeasStage::ephCapacityAgrees(size_t caller_capacity)
{
    return caller_capacity == EphemerisStore::kCapacity && EphemerisStore::builtCapacity() == EphemerisStore::kCapacity;
}
#endif

void RawGnssMeasStage::skip(const TimedRawEpoch& e)
{
    see(e);
    st_.dropped++;
    builder_.noteEpoch(e.epoch);
}

}  // namespace gnss_raw
