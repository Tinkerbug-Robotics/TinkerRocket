// Host tests for the search of a base station whose region was picked by hand
// (bs_region_sweep.h), with the real region table.
#include <gtest/gtest.h>

#include <vector>

#include "LoraKeptChannel.h"
#include "LoraRegion.h"
#include "bs_region_sweep.h"

using namespace bs_region_sweep;

namespace {
constexpr uint8_t US = 1, EU = 9, IREC = 23;

// The list serviceRegionSweep builds: every rendezvous but its own, the region
// used before the pick first, then the phone's.
std::vector<LoraRendezvousPreset> looks(uint8_t own, uint8_t saved, uint8_t phone)
{
    LoraRendezvousPreset all[LORA_RENDEZVOUS_PRESETS_MAX];
    const uint8_t n = loraRendezvousPresets(all, LORA_RENDEZVOUS_PRESETS_MAX);
    const LoraRegionProfile* me = loraRegionProfile(own);
    std::vector<LoraRendezvousPreset> v;
    for (uint8_t i = 0; i < n; i++)
        if (all[i].mhz != me->rendezvous_mhz || all[i].bw_khz != me->rendezvous_bw_khz) v.push_back(all[i]);
    size_t at = 0;
    for (uint8_t c : {saved, phone})
        if (const LoraRegionProfile* p = loraRegionProfile(c))
            at = bringForward(v.data(), v.size(), at, p->rendezvous_mhz, p->rendezvous_bw_khz);
    return v;
}

// Milliseconds of silence until the look that lands on `rocket`'s rendezvous.
uint32_t foundAfter(uint8_t own, uint8_t saved, uint8_t phone, uint8_t rocket, bool on_kept)
{
    const auto v = looks(own, saved, phone);
    const LoraRegionProfile* r = loraRegionProfile(rocket);
    uint32_t t = 20000;                       // REGION_SWEEP_SILENCE_MS
    size_t cursor = 0;
    for (size_t k = 0; k < 2 * v.size(); k++)
    {
        const size_t i = lookIndex(cursor, v.size(), false);
        if (v[i].mhz == r->rendezvous_mhz && v[i].bw_khz == r->rendezvous_bw_khz) return t;
        cursor = i + 1;
        t += 3000 + pickedHomeMs(on_kept);    // REGION_SWEEP_DWELL_MS
    }
    return UINT32_MAX;
}
}  // namespace

// Bench 2026-12-28: base station picked to IREC, used in the US before; the
// Mantis on US. Neither ever heard the other.
TEST(BsRegionSweep, ABaseStationPickedToIrecFindsAUsRocketOnItsFirstLook)
{
    EXPECT_EQ(foundAfter(IREC, US, 0, US, false), 20000u);
    EXPECT_EQ(foundAfter(IREC, US, 0, US, true), 20000u);    // on an assigned channel too
}

TEST(BsRegionSweep, ThePhonesRegionComesNext)
{
    EXPECT_EQ(foundAfter(IREC, 0, US, US, false), 20000u);
    EXPECT_EQ(foundAfter(IREC, EU, US, US, false), 35000u);
}

TEST(BsRegionSweep, EveryRegionIsFoundFromEveryPick)
{
    for (uint8_t own = 1; own <= LORA_REGION_COUNT; own++)
        for (uint8_t rocket = 1; rocket <= LORA_REGION_COUNT; rocket++)
        {
            const LoraRegionProfile* a = loraRegionProfile(own);
            const LoraRegionProfile* b = loraRegionProfile(rocket);
            if (!a || !b) continue;
            if (a->rendezvous_mhz == b->rendezvous_mhz && a->rendezvous_bw_khz == b->rendezvous_bw_khz) continue;
            EXPECT_LE(foundAfter(own, 0, 0, rocket, false), 180000u) << int(own) << " looking for " << int(rocket);
        }
}

// A rocket in the picked region is not waiting for a look to end for long.
TEST(BsRegionSweep, ItIsHomeMostOfTheTime)
{
    EXPECT_GE(pickedHomeMs(false), 4u * 3000u);
    // On a saved channel the silence recovery also leaves: 10 s in every 40.
    const double away = 3000.0 / (3000.0 + pickedHomeMs(true)) + double(BS_KEPT_DWELL_MS) / (BS_KEPT_HOME_MS + BS_KEPT_DWELL_MS);
    EXPECT_LT(away, 0.30);
}

TEST(BsRegionSweep, TheCursorGoesRoundAndStartsOverAfterARocketAtHome)
{
    EXPECT_EQ(lookIndex(0, 3, false), 0u);
    EXPECT_EQ(lookIndex(2, 3, false), 2u);
    EXPECT_EQ(lookIndex(3, 3, false), 0u);
    EXPECT_EQ(lookIndex(2, 3, true), 0u);
    EXPECT_EQ(lookIndex(5, 0, false), 0u);
}

TEST(BsRegionSweep, BringForwardKeepsTheRestInOrder)
{
    LoraRendezvousPreset v[4] = {{1, 1}, {2, 1}, {3, 1}, {4, 1}};
    EXPECT_EQ(bringForward(v, 4, 0, 3.0f, 1.0f), 1u);
    EXPECT_EQ(v[0].mhz, 3.0f); EXPECT_EQ(v[1].mhz, 1.0f); EXPECT_EQ(v[2].mhz, 2.0f); EXPECT_EQ(v[3].mhz, 4.0f);
    EXPECT_EQ(bringForward(v, 4, 1, 3.0f, 1.0f), 1u);    // already in front: nothing moves
    EXPECT_EQ(bringForward(v, 4, 1, 9.0f, 1.0f), 1u);
    EXPECT_EQ(v[1].mhz, 1.0f);
}

// The pick stands: only Automatic, or the picked region itself, moves the session.
TEST(BsRegionSweep, ARocketInAnotherRegionIsReportedNotFollowed)
{
    EXPECT_EQ(onReport(true, US, IREC), OnReport::Report);
    EXPECT_EQ(onReport(true, IREC, IREC), OnReport::Follow);
    EXPECT_EQ(onReport(false, US, IREC), OnReport::Follow);
}
