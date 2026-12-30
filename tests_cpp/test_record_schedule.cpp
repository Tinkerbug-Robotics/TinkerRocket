// When the flight loop's 500 Hz record is due (flight_computer/main/record_schedule.h).
#include <gtest/gtest.h>

#include <algorithm>
#include <cstdint>
#include <vector>

#include "config.h"          // flight_computer/main/config.h
#include "record_schedule.h"

namespace
{
constexpr uint32_t kPeriodUs = 1000000u / config::NON_SENSOR_UPDATE_RATE;

// The rule before: the next record a period after the last was SENT
struct FromTheSend
{
    uint32_t sent_us = 0;
    bool due(uint32_t now_us, uint32_t period_us)
    {
        if ((uint32_t)(now_us - sent_us) < period_us) return false;
        sent_us = now_us;
        return true;
    }
};

// The times records go out, for passes of these lengths repeated for `secs`
template <class Rule>
std::vector<uint32_t> sends(const std::vector<uint32_t>& passes, double secs, uint32_t start_us = 5000000u)
{
    Rule rule;
    rule.due(start_us, kPeriodUs);   // the first pass, long after 0
    rule.due(start_us, kPeriodUs);
    std::vector<uint32_t> out;
    uint32_t t = start_us, run = 0;
    for (size_t i = 0; run < secs * 1e6; ++i)
    {
        t += passes[i % passes.size()];
        run += passes[i % passes.size()];
        if (rule.due(t, kPeriodUs)) out.push_back(t);
    }
    return out;
}

template <class Rule>
double rate(const std::vector<uint32_t>& passes)
{
    return (double)sends<Rule>(passes, 20.0).size() / 20.0;
}

// The most records in any one second
size_t worstSecond(const std::vector<uint32_t>& t)
{
    size_t worst = 0;
    for (size_t a = 0, b = 0; b < t.size(); ++b)
    {
        while (t[b] - t[a] >= 1000000u) ++a;
        worst = std::max(worst, b - a + 1);
    }
    return worst;
}
}  // namespace

TEST(RecordSchedule, TheSettingIsFiveHundredASecond)
{
    EXPECT_EQ(kPeriodUs, 2000u);
}

TEST(RecordSchedule, ALoopNearTheRecordsRateSendsNearlyEveryPass)
{
    // passes of 1.9 and 2.3 ms: 476 a second, a Beetle's with its navigation filter running
    const std::vector<uint32_t> passes{1900u, 2300u};
    EXPECT_NEAR(rate<RecordSchedule>(passes), 476.2, 1.0);
    EXPECT_LT(rate<FromTheSend>(passes), 330.0);   // what it replaces
}

TEST(RecordSchedule, ALoopJustFasterThanTheRecordKeepsItsRate)
{
    // 1.95 ms passes: counted from the send, every record waited for a second pass
    EXPECT_NEAR(rate<RecordSchedule>({1950u}), 500.0, 1.0);
    EXPECT_LT(rate<FromTheSend>({1950u}), 260.0);
}

TEST(RecordSchedule, ASlowLoopSendsOneAPass)
{
    EXPECT_NEAR(rate<RecordSchedule>({2500u}), 400.0, 1.0);
    EXPECT_NEAR(rate<RecordSchedule>({1000u, 5000u}), 1e6 / 3000.0, 1.0);
}

TEST(RecordSchedule, AFastLoopSendsTheSettingAndNoMore)
{
    // a Mantis: ~974 passes a second, an uneven one, and a pass every 200 us
    for (const std::vector<uint32_t>& passes : {std::vector<uint32_t>{1027u}, {900u, 1300u, 1000u}, {200u}})
    {
        EXPECT_NEAR(rate<RecordSchedule>(passes), 500.0, 1.0);
        EXPECT_LE(worstSecond(sends<RecordSchedule>(passes, 20.0)), 502u);
    }
}

TEST(RecordSchedule, AStallIsNotMadeUpInABurst)
{
    RecordSchedule s;
    uint32_t t = 5000000u;
    s.due(t, kPeriodUs);
    // 300 ms with no pass at all, then a pass every 100 us
    t += 300000u;
    int in_first_10ms = 0;
    for (int i = 0; i < 100; ++i, t += 100u) in_first_10ms += s.due(t, kPeriodUs) ? 1 : 0;
    EXPECT_LE(in_first_10ms, 6);   // the five of the setting, and one
    EXPECT_GE(in_first_10ms, 5);
}

TEST(RecordSchedule, TheClocksWrapChangesNothing)
{
    // starts 3 s before the 32-bit microsecond clock wraps
    const std::vector<uint32_t> t = sends<RecordSchedule>({1900u, 2300u}, 6.0, 0u - 3000000u);
    EXPECT_NEAR((double)t.size() / 6.0, 476.2, 1.0);
    for (size_t i = 1; i < t.size(); ++i) ASSERT_LE((uint32_t)(t[i] - t[i - 1]), 4200u);
}
