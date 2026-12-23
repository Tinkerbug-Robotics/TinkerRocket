// PadEphRelay.h — a subframe receiver's ephemerides, on their way to the
// flight log's pad context
//
// After launch the pad context (RawGnssShadow::takePadContext) writes the
// broadcast ephemerides the filter's task holds (EphemerisFrames.h) into the
// flight log, each a whole RTCM3 frame, so a replay of the log's raw
// measurements has every satellite's orbit. The LC86G and the gnss-sdr-dev
// board send RTCM3, and the GNSS task passes each message on as it came. The
// PX1105R sends navigation subframes, which its driver decodes
// (SkyTraqNav.h): there was no message to pass on, so its flight logs held no
// ephemerides, and too few subframes to make any (a Mantis V10's flight of
// 2026-12-13: 19 navigation frames in 64 s, no satellite's set whole) -- its
// replay fused nothing until another receiver's recording supplied them.
//
// So the GNSS task encodes them. Each set its driver hands over marks its
// satellite due (note), and a due satellite's set goes on as the RTCM3
// message of its system (RtcmEphemeris.h encodeEphemeris: 1019, 1046, 1042,
// exact) while the ring to the filter's task has room (pump). From there on
// it is an ephemeris like any other receiver's: the same pad context records
// (PCX_EPH), the same log reader, the same replay.
//
// Marked, not queued: the driver's sets come a dozen at once (every
// satellite's subframes end together, each 30 s) and the ring holds 8, so a
// push a set would drop the same ones every time. A satellite stays due
// until its frame is in the ring; a full ring is a wait, never a drop, and
// nothing here can hold up the filing of a set in the stage, which the caller
// does first.
//
// What goes for a satellite is the stage's own pick for it at that moment
// (RawGnssMeasStage::padEphemeris), not the set just handed over: the pad
// context keeps one frame a satellite where the stage's store keeps two, and
// the one the stage places the satellite by is the one a replay must have --
// for the first hour after a GPS upload that is the issue before, which a
// "latest" rule would leave out. The driver hands each set over again every
// 30 s (SkyTraqNav.h), so a satellite's frame follows the pick within that.
//
// GPS, Galileo and BeiDou. A GLONASS set (TR_RAW_GLONASS) is not encoded:
// RtcmEphemeris.h reads no 1020, so a replay could not take it back.
// Pure C++, the GNSS task's alone but for its two counts
// (tests_cpp/test_pad_eph_relay.cpp).
#ifndef PAD_EPH_RELAY_H
#define PAD_EPH_RELAY_H

#include <atomic>
#include <cstddef>
#include <cstdint>

#include "RawGnssMeasStage.h"
#include "RtcmEphemeris.h"
#include "ShadowLink.h"
#include "gnss/types.h"

namespace gnss_raw
{

class PadEphRelay
{
public:
    // A set the stage took from the driver (addEphemeris true), new or a
    // repeat: its satellite is due. Anything but a GPS, Galileo or BeiDou PRN
    // 1-63 is not marked.
    void note(int sys, int prn)
    {
        if (sys >= GNSS_SYS_GPS && sys < kSys && prn >= 1 && prn <= kMaxPrn)
            due_[sys] |= 1ULL << prn;
    }

    // The next due satellite's frame, and the satellite no longer due. False
    // with none due -- or before the stage has an epoch's time to pick by (the
    // receiver's first with a satellite in it, fix or no fix): they stay due. A satellite the store no longer holds is passed over; so
    // is a set that does not encode (none of a subframe decode's: counted).
    bool take(const RawGnssMeasStage& st, ShadowEphFrame& out)
    {
        if (!st.timeKnown())
            return false;
        for (int sys = GNSS_SYS_GPS; sys < kSys; ++sys)
        {
            for (int prn = 1; prn <= kMaxPrn && due_[sys] != 0; ++prn)
            {
                const uint64_t bit = 1ULL << prn;
                if ((due_[sys] & bit) == 0)
                    continue;
                due_[sys] &= ~bit;
                const gps_eph_t* e = st.padEphemeris(sys, prn);
                if (e == nullptr)
                    continue;
                const size_t n = encodeEphemeris(*e, out.data, sizeof(out.data));
                if (n == 0)
                {
                    refused_.fetch_add(1, std::memory_order_relaxed);
                    continue;
                }
                out.len = static_cast<uint16_t>(n);
                sent_.fetch_add(1, std::memory_order_relaxed);
                return true;
            }
        }
        return false;
    }

    // take() into the ring to the filter's task while it has room: how many
    // went. What is left stays due for the next call.
    template <uint32_t N>
    int pump(const RawGnssMeasStage& st, SpscRing<ShadowEphFrame, N>& ring)
    {
        int n = 0;
        ShadowEphFrame ef;
        while (!ring.full() && take(st, ef))
        {
            (void)ring.push(ef);
            n++;
        }
        return n;
    }

    int due() const
    {
        int n = 0;
        for (int sys = GNSS_SYS_GPS; sys < kSys; ++sys)
            for (uint64_t m = due_[sys]; m != 0; m &= m - 1)
                n++;
        return n;
    }
    // Frames handed on, and sets that did not encode. Counts another task may
    // read (the filter's, for its console line): atomic for that alone.
    uint32_t sent() const { return sent_.load(std::memory_order_relaxed); }
    uint32_t refused() const { return refused_.load(std::memory_order_relaxed); }

private:
    static constexpr int kSys = GNSS_SYS_BDS + 1;   // GPS, Galileo, BeiDou: gnss_sys_t 0-2
    static constexpr int kMaxPrn = 63;              // a bit a PRN, as the stage keeps them
    static_assert(GNSS_SYS_GPS == 0 && GNSS_SYS_GAL == 1 && GNSS_SYS_BDS == 2, "due_ is indexed by gnss_sys_t");
    static_assert(sizeof(ShadowEphFrame::data) >= kEphemerisPayloadMax, "the ring's frame holds the longest message");

    uint64_t due_[kSys] = {};
    std::atomic<uint32_t> sent_{0};
    std::atomic<uint32_t> refused_{0};
};

}  // namespace gnss_raw

#endif  // PAD_EPH_RELAY_H
