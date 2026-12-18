#pragma once

// The maxima the comms side puts on LoRa and BLE as the flight happens: max
// altitude, the pad reference under it, and max speed.  These are the field's
// numbers -- the dashboard shows them and the app speaks "Apogee, ..." from
// them -- long before any log is downloaded.
//
// Monarch, BARC 2026-12-13 (FC 3219a8df): the out computer reported 1,059 m
// for a flight the report puts at 1,126 m, and 1,288 m/s for a 215 m/s one.
//
//  1. Its pad reference was the last baro sample before the FC's INFLIGHT
//     arrived, and that was the motor lighting: the bay's pressure started
//     falling 90 ms before launch detection (6.7 kPa down at its deepest),
//     so the reference was 99,064 Pa on a 102,510 Pa pad.  Every altitude the
//     OC sent, pressure_alt included, was 287 m low for the whole flight.
//  2. max_alt was the plain maximum of every sample, so the ejection charge's
//     pressure pulse (+240 m for a 2 ms sample, +/-150 m for a second after)
//     became the apogee.  1 and 2 nearly cancelled.
//  3. max_speed paused only while a per-detector apogee flag was up.  Those
//     are leaky counters that let go on the descent (Monarch: both by T+38 s),
//     and the filter's unaided speed under canopy got in.
//
// The flight report fixed the same numbers after the fact (#2066, #2068): a
// reference from the pad, and each charge's pulse cut from the barometer,
// -0.3 s to +1.25 s around it, before the peak is taken.  These are the same
// rules, applied as the samples arrive:
//
//   PadReference  The reference never uses the newest 0.5 s of pad samples:
//                 it is the median of 0.25 s block means from the 2 s before
//                 that.  An ignition transient starts tens of milliseconds
//                 before launch detection; 0.5 s leaves room for a slow one.
//   ChargeCutMax  Each 50 ms bin of altitude becomes its median, and a bin
//                 raises the maximum only once it is 0.6 s old and outside
//                 every charge's window.  The FC reports a charge after the
//                 fact -- its deployment detector's edge, or a pyro channel's
//                 fired bit, which it sets at the END of the 200 ms pulse --
//                 so the 0.6 s wait lets the window reach back over bins
//                 already measured.  The maximum shown runs 0.6 s behind the
//                 climb; at apogee the altitude moves centimetres in that time.
//   SpeedMax      Stops for good once the FC's master apogee flag is seen,
//                 as the app's own log summary already does.
//
// Everything runs on the FC's clock (each frame's time_us), so a backlog on
// the link cannot stretch or squeeze a window.  A large step back in that
// clock is an FC reboot: what is pending is dropped rather than guessed at.
//
// Pure, so the host suite can pin it (tests_cpp/test_live_maxima_policy.cpp).

#include <stdint.h>

#include "ground_baseline_policy.h"

namespace live_maxima
{

/// Signed span between two FC micros() stamps; wrap-safe for spans < 35 min.
inline int32_t usSince(uint32_t now_us, uint32_t then_us)
{
    return (int32_t)(now_us - then_us);
}

/// A step back in the FC's clock larger than this is a reboot, not jitter.
inline constexpr int32_t kClockBackUs = 1000000;

/// Median of n floats, sorting them in place (n is small: <= 48).
inline float medianInPlace(float* v, uint8_t n)
{
    for (uint8_t i = 1; i < n; ++i)
    {
        const float x = v[i];
        uint8_t j = i;
        while (j > 0 && v[j - 1] > x)
        {
            v[j] = v[j - 1];
            --j;
        }
        v[j] = x;
    }
    return (n & 1u) ? v[n / 2] : 0.5f * (v[n / 2 - 1] + v[n / 2]);
}

// ---------------------------------------------------------------------------
// PadReference
// ---------------------------------------------------------------------------
class PadReference
{
public:
    static constexpr uint32_t kBlockUs   = 250000;   // one block mean per 0.25 s
    static constexpr uint32_t kHoldoffUs = 500000;   // the newest 0.5 s is never used
    static constexpr uint32_t kSpanUs    = 2000000;  // blocks ending 0.5-2.5 s ago
    static constexpr uint8_t  kRing      = 16;       // 4 s of blocks

    void reset() { *this = PadReference(); }

    /// A pad sample (FC time_us, Pa) that the caller may track from.
    void add(uint32_t t_us, float p_pa)
    {
        // The band the FC and OC hold every pressure to; the negated form
        // turns NaN away too.
        if (!(p_pa >= BMP_PRESSURE_MIN_PA && p_pa <= BMP_PRESSURE_MAX_PA))
            return;
        if (open_ && usSince(t_us, last_us_) < -kClockBackUs)
            reset();                                   // the FC rebooted
        if (open_ && (usSince(t_us, start_us_) >= (int32_t)kBlockUs ||
                      usSince(t_us, last_us_) >= (int32_t)kBlockUs))
            closeBlock();
        if (!open_)
        {
            open_     = true;
            start_us_ = t_us;
            p0_       = p_pa;
            dev_sum_  = 0.0f;
            n_        = 0;
        }
        if (usSince(t_us, last_us_) > 0 || n_ == 0)
            last_us_ = t_us;
        dev_sum_ += p_pa - p0_;
        ++n_;
    }

    /// The reference as of now_us: the median of the block means that ended
    /// between kHoldoffUs and kHoldoffUs + kSpanUs ago.  false when none did
    /// (the first 0.75 s of pad samples after a reset): the caller keeps its
    /// own fallback.
    bool reference(uint32_t now_us, float& out_pa) const
    {
        float v[kRing];
        uint8_t n = 0;
        for (uint8_t i = 0; i < count_; ++i)
        {
            const Block& b = ring_[i];
            const int32_t age = usSince(now_us, b.end_us);
            if (age >= (int32_t)kHoldoffUs && age <= (int32_t)(kHoldoffUs + kSpanUs))
                v[n++] = b.mean_pa;
        }
        if (n == 0)
            return false;
        out_pa = medianInPlace(v, n);
        return true;
    }

private:
    struct Block
    {
        uint32_t end_us;
        float    mean_pa;
    };

    void closeBlock()
    {
        if (n_ > 0)
        {
            ring_[head_] = Block{last_us_, p0_ + dev_sum_ / (float)n_};
            head_ = (uint8_t)((head_ + 1u) % kRing);
            if (count_ < kRing)
                ++count_;
        }
        open_ = false;
    }

    Block    ring_[kRing] = {};
    uint8_t  head_        = 0;
    uint8_t  count_       = 0;
    bool     open_        = false;
    uint32_t start_us_    = 0;
    uint32_t last_us_     = 0;
    float    p0_          = 0.0f;   // the block's first sample: a deviation sum keeps float precision
    float    dev_sum_     = 0.0f;
    uint32_t n_           = 0;
};

// ---------------------------------------------------------------------------
// ChargeCutMax
// ---------------------------------------------------------------------------
class ChargeCutMax
{
public:
    static constexpr uint32_t kBinUs         = 50000;    // one median per 50 ms
    static constexpr uint32_t kCommitDelayUs = 600000;   // a bin counts once this old
    // Data_Analysis/flight_report/events.py CHARGE_SKIP_S: the ejection marker
    // can trail the pulse by 0.25 s, and a bay rings for up to 1.23 s.
    static constexpr uint32_t kCutBeforeUs   = 300000;
    static constexpr uint32_t kCutAfterUs    = 1250000;
    // config::PYRO_FIRE_DURATION_MS on the FC: the fired bit is set when the
    // pulse ENDS, so the charge lit this long before the bit's edge.
    static constexpr uint32_t kPyroPulseUs   = 200000;
    static constexpr uint8_t  kBinSamples    = 48;       // a 50 ms bin at up to 960 Hz
    static constexpr uint8_t  kPending       = 16;       // > kCommitDelayUs / kBinUs + 1
    static constexpr uint8_t  kWindows       = 8;        // four pyros and a deployment, with room

    /// A new flight: no maximum, nothing pending, no charges.
    void reset() { *this = ChargeCutMax(); }

    /// An altitude above the pad (m) on the FC's clock.  Outside the policy
    /// band (ground_baseline::kMaxAlt*) or not finite, it is not a sample.
    void addSample(uint32_t t_us, float alt_m)
    {
        if (!(alt_m > ground_baseline::kMaxAltMinM && alt_m < ground_baseline::kMaxAltMaxM))
            return;
        advanceClock(t_us);
        if (bin_n_ > 0 && usSince(t_us, bin_start_us_) >= (int32_t)kBinUs)
            closeBin();
        if (bin_n_ == 0)
            bin_start_us_ = t_us;
        if (bin_n_ < kBinSamples)
            bin_[bin_n_++] = alt_m;
        bin_end_us_ = t_us;
        commit();
    }

    /// The clock moving on without a sample (every NonSensor frame), so a
    /// barometer that stops still has its last bins counted.
    void tick(uint32_t now_us)
    {
        advanceClock(now_us);
        if (bin_n_ > 0 && usSince(now_us, bin_start_us_) >= (int32_t)kBinUs)
            closeBin();
        commit();
    }

    /// A charge lit at charge_us (FC clock): nothing from kCutBeforeUs before
    /// it to kCutAfterUs after it may raise the maximum.
    void chargeAt(uint32_t charge_us)
    {
        win_[win_head_] = Window{charge_us - kCutBeforeUs, charge_us + kCutAfterUs};
        win_head_ = (uint8_t)((win_head_ + 1u) % kWindows);
        if (win_count_ < kWindows)
            ++win_count_;
    }

    /// The FC's pyro fired bit rose at edge_us: the pulse began kPyroPulseUs earlier.
    void pyroFiredAt(uint32_t edge_us) { chargeAt(edge_us - kPyroPulseUs); }

    /// A maximum from elsewhere (the FC's snapshot, after an OC reset).
    void foldIn(float alt_m)
    {
        if (alt_m > ground_baseline::kMaxAltMinM && alt_m < ground_baseline::kMaxAltMaxM &&
            alt_m > max_)
            max_ = alt_m;
    }

    float max() const { return max_; }

private:
    struct Bin
    {
        uint32_t start_us;
        uint32_t end_us;
        float    median;
    };
    struct Window
    {
        uint32_t lo_us;
        uint32_t hi_us;
    };

    // The clock only moves forward.  A step back past kClockBackUs is an FC
    // reboot: drop what is pending (its windows were on the old clock), keep
    // the maximum, and start again from here.
    void advanceClock(uint32_t t_us)
    {
        if (!clock_set_)
        {
            clock_set_ = true;
            now_us_    = t_us;
            return;
        }
        const int32_t d = usSince(t_us, now_us_);
        if (d < -kClockBackUs)
        {
            const float keep = max_;
            reset();
            max_       = keep;
            clock_set_ = true;
            now_us_    = t_us;
            return;
        }
        if (d > 0)
            now_us_ = t_us;
    }

    void closeBin()
    {
        const float m = medianInPlace(bin_, bin_n_);
        if (pend_count_ == kPending)
            commitOldest();             // never happens at kCommitDelayUs; never lose a bin
        const uint8_t tail = (uint8_t)((pend_head_ + pend_count_) % kPending);
        pend_[tail] = Bin{bin_start_us_, bin_end_us_, m};
        ++pend_count_;
        bin_n_ = 0;
    }

    bool cut(const Bin& b) const
    {
        for (uint8_t i = 0; i < win_count_; ++i)
        {
            const Window& w = win_[i];
            if (usSince(b.end_us, w.lo_us) >= 0 && usSince(w.hi_us, b.start_us) >= 0)
                return true;
        }
        return false;
    }

    void commitOldest()
    {
        const Bin& b = pend_[pend_head_];
        if (!cut(b) && b.median > max_)
            max_ = b.median;
        pend_head_ = (uint8_t)((pend_head_ + 1u) % kPending);
        --pend_count_;
    }

    void commit()
    {
        while (pend_count_ > 0 &&
               usSince(now_us_, pend_[pend_head_].end_us) >= (int32_t)kCommitDelayUs)
            commitOldest();
    }

    float    bin_[kBinSamples] = {};
    uint8_t  bin_n_            = 0;
    uint32_t bin_start_us_     = 0;
    uint32_t bin_end_us_       = 0;
    Bin      pend_[kPending]   = {};
    uint8_t  pend_head_        = 0;
    uint8_t  pend_count_       = 0;
    Window   win_[kWindows]    = {};
    uint8_t  win_head_         = 0;
    uint8_t  win_count_        = 0;
    bool     clock_set_        = false;
    uint32_t now_us_           = 0;
    float    max_              = 0.0f;
};

// ---------------------------------------------------------------------------
// SpeedMax
// ---------------------------------------------------------------------------
class SpeedMax
{
public:
    void reset() { *this = SpeedMax(); }

    /// One NonSensor frame's speed (m/s) and apogee flags.  master_apogee is
    /// NSF2_MASTER_APOGEE (latched on the FC); detector_apogee is either
    /// per-detector flag (NSF_ALT_APOGEE / NSF_VEL_APOGEE), which still pauses
    /// tracking while it is up, as before.
    void add(float speed_mps, bool master_apogee, bool detector_apogee)
    {
        if (master_apogee)
            ascent_over_ = true;
        if (ascent_over_ || detector_apogee)
            return;
        if (!(speed_mps >= 0.0f && speed_mps <= ground_baseline::kMaxSpeedMps))
            return;
        if (speed_mps > max_)
            max_ = speed_mps;
    }

    /// A maximum from elsewhere (the FC's snapshot, after an OC reset).
    void foldIn(float speed_mps)
    {
        if (speed_mps >= 0.0f && speed_mps <= ground_baseline::kMaxSpeedMps && speed_mps > max_)
            max_ = speed_mps;
    }

    float max() const { return max_; }
    bool  ascentOver() const { return ascent_over_; }

private:
    float max_         = 0.0f;
    bool  ascent_over_ = false;
};

}  // namespace live_maxima
