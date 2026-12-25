// roll_readback_policy.h — which copy of roll control ("sen") and the gain
// schedule ("gs") the OC's config readback serves (#1708): the FC's own from
// its config report once nothing the OC staged for the setting is still on
// its way, the OC's cache otherwise.
//
// The apps take the FC's copy into the rocket's profile when they connect, so
// it must never be served while a command the OC staged is still on its way:
// the FC's first report after its rail comes on predates the command.

#include <gtest/gtest.h>

#include <cstdint>

#include "RocketComputerTypes.h"
#include "roll_readback_policy.h"

using RollReadbackPolicy::Inputs;
using RollReadbackPolicy::reportedOn;
using RollReadbackPolicy::serveFc;
using RollReadbackPolicy::Settle;
using RollReadbackPolicy::settingStillQueued;
using RollReadbackPolicy::Stage;

namespace
{
Inputs current()
{
    Inputs in;
    in.rail_on = true;
    in.report_valid = true;
    in.report_has_roll = true;
    in.staged_unconfirmed = false;
    return in;
}

struct Entry
{
    uint8_t cmd;
};

constexpr uint8_t kServoOn = (uint8_t)(1U << ConfigReportData::RC_SERVO_ENABLED);
constexpr uint8_t kGsOn = (uint8_t)(1U << ConfigReportData::RC_GAIN_SCHED);

Stage servoStaged(bool on)
{
    return {SERVO_CTRL_ENABLE, SERVO_CTRL_DISABLE, ConfigReportData::RC_SERVO_ENABLED, "roll control", true, on};
}

// A small queue as the OC holds it: a ring, its head, its count, the serving
// slot and the command still on its way.
struct Queue
{
    Entry ring[5] = {};
    size_t head = 3;   // entries at 3, 4, 0, ...: the scan wraps
    size_t count = 0;
    uint8_t serving = 0;
    uint8_t retiring = 0;
    void push(uint8_t c) { ring[(head + count++) % 5].cmd = c; }
    Settle settle(Stage& st, uint8_t reported)
    {
        return RollReadbackPolicy::settle(st, reported, ring, head, count, serving, retiring);
    }
};
}  // namespace

TEST(RollReadbackPolicy, ACurrentReportIsServed)
{
    EXPECT_TRUE(serveFc(current()));
}

TEST(RollReadbackPolicy, NothingOfTheFcsWithoutARailAReportOrTheByte)
{
    Inputs in = current();
    in.rail_on = false;
    EXPECT_FALSE(serveFc(in));
    in = current();
    in.report_valid = false;
    EXPECT_FALSE(serveFc(in));
    in = current();
    in.report_has_roll = false;   // a 213-byte report: its zero is not a setting
    EXPECT_FALSE(serveFc(in));
}

TEST(RollReadbackPolicy, AnUnsettledCommandKeepsTheCache)
{
    Inputs in = current();
    in.staged_unconfirmed = true;
    EXPECT_FALSE(serveFc(in));
}

TEST(RollReadbackPolicy, EachSettingReadsItsOwnBit)
{
    EXPECT_TRUE(reportedOn(kServoOn, ConfigReportData::RC_SERVO_ENABLED));
    EXPECT_FALSE(reportedOn(kServoOn, ConfigReportData::RC_GAIN_SCHED));
    EXPECT_TRUE(reportedOn(kGsOn, ConfigReportData::RC_GAIN_SCHED));
    EXPECT_FALSE(reportedOn(kGsOn, ConfigReportData::RC_SERVO_ENABLED));
}

TEST(RollReadbackPolicy, ACommandIsStillQueuedInTheRingTheSlotOrOnTheWire)
{
    Queue q;
    q.push(PID_CONFIG_PENDING);
    q.push(FLIGHT_STABILIZATION_ENABLE);
    q.push(SERVO_CTRL_DISABLE);   // slot 0, past the wrap
    EXPECT_TRUE(settingStillQueued(q.ring, q.head, q.count, 0, 0, SERVO_CTRL_ENABLE, SERVO_CTRL_DISABLE));
    EXPECT_FALSE(settingStillQueued(q.ring, q.head, q.count, 0, 0, GAIN_SCHED_ENABLE, GAIN_SCHED_DISABLE));
    EXPECT_FALSE(settingStillQueued(q.ring, q.head, 2, 0, 0, SERVO_CTRL_ENABLE, SERVO_CTRL_DISABLE));
    // either half in the serving slot, or still on its way, with nothing queued
    EXPECT_TRUE(settingStillQueued(q.ring, q.head, 0, GAIN_SCHED_ENABLE, 0, GAIN_SCHED_ENABLE, GAIN_SCHED_DISABLE));
    EXPECT_TRUE(settingStillQueued(q.ring, q.head, 0, 0, SERVO_CTRL_ENABLE, SERVO_CTRL_ENABLE, SERVO_CTRL_DISABLE));
    EXPECT_TRUE(settingStillQueued(q.ring, q.head, 0, 0, SERVO_CTRL_DISABLE, SERVO_CTRL_ENABLE, SERVO_CTRL_DISABLE));
    EXPECT_FALSE(settingStillQueued(q.ring, q.head, 0, FLIGHT_STABILIZATION_DISABLE, FLIGHT_STABILIZATION_ENABLE,
                                    SERVO_CTRL_ENABLE, SERVO_CTRL_DISABLE));
}

TEST(RollReadbackPolicy, NothingSettlesWhileACommandForTheSettingIsWithTheOc)
{
    Queue q;
    Stage st = servoStaged(false);
    q.push(SERVO_CTRL_DISABLE);
    EXPECT_EQ(q.settle(st, 0), Settle::NONE);         // queued
    q.count = 0;
    q.serving = SERVO_CTRL_DISABLE;
    EXPECT_EQ(q.settle(st, 0), Settle::NONE);         // being served
    q.serving = 0;
    q.retiring = SERVO_CTRL_DISABLE;
    EXPECT_EQ(q.settle(st, kServoOn), Settle::NONE);  // its last delivery not yet read
    EXPECT_TRUE(st.unconfirmed);
}

TEST(RollReadbackPolicy, AReportThatHoldsTheValueWaitsForTheOtherHalf)
{
    // The rule must not rely on one command per setting: while ENABLE and
    // DISABLE were separate operations in the OC's queue (#1708), taps ON then
    // OFF with the rail off left [ENABLE, DISABLE]. A report from before either
    // landed already says OFF, the value staged; settled then, the FC's OFF
    // would be served while the ENABLE still runs first.
    Queue q;
    Stage st = servoStaged(false);
    q.push(SERVO_CTRL_ENABLE);
    q.push(SERVO_CTRL_DISABLE);
    EXPECT_EQ(q.settle(st, 0), Settle::NONE);
    EXPECT_TRUE(st.unconfirmed);
}

TEST(RollReadbackPolicy, OnceGoneAReportConfirmsOrGivesUp)
{
    Queue q;
    Stage st = servoStaged(false);
    EXPECT_EQ(q.settle(st, 0), Settle::CONFIRMED);
    EXPECT_FALSE(st.unconfirmed);
    EXPECT_EQ(q.settle(st, kServoOn), Settle::NONE);  // nothing staged any more

    Stage on = servoStaged(true);
    EXPECT_EQ(q.settle(on, 0), Settle::GAVE_UP);      // refused, never got, or undone
    EXPECT_FALSE(on.unconfirmed);
}

// The operator's sequence, step by step, as the OC's handler and readback
// run it: the rail off, roll control turned off, the rail on.
TEST(RollReadbackPolicy, ATapWithTheRailOffIsShownUntilTheFcHasTakenIt)
{
    const bool cache = false;   // the tap: roll control OFF
    uint8_t fc = kServoOn;      // the FC's NVS: on
    Queue q;
    Stage st = servoStaged(false);
    q.push(SERVO_CTRL_DISABLE); // held: the rail is off

    auto shown = [&](bool rail, bool report) {
        Inputs in;
        in.rail_on = rail;
        in.report_valid = report;
        in.report_has_roll = report;
        in.staged_unconfirmed = st.unconfirmed;
        return serveFc(in) ? reportedOn(fc, st.bit) : cache;
    };
    EXPECT_FALSE(shown(false, false));   // rail off: the tap

    // rail on: the FC's boot report, before it polls the command
    EXPECT_EQ(q.settle(st, fc), Settle::NONE);
    EXPECT_FALSE(shown(true, true)) << "the FC's old ON must not be shown";

    // served three times, then on the wire for a poll: still not settled
    q.count = 0;
    q.serving = SERVO_CTRL_DISABLE;
    EXPECT_EQ(q.settle(st, fc), Settle::NONE);
    q.serving = 0;
    q.retiring = SERVO_CTRL_DISABLE;
    EXPECT_EQ(q.settle(st, fc), Settle::NONE);
    EXPECT_FALSE(shown(true, true));

    // the FC took it; the next report says OFF, and the FC's own OFF is shown
    q.retiring = 0;
    fc = 0;
    EXPECT_EQ(q.settle(st, fc), Settle::CONFIRMED);
    EXPECT_FALSE(shown(true, true));
    EXPECT_TRUE(serveFc(current()));
}

TEST(RollReadbackPolicy, AnFcThatRefusesShowsItsOwnOnceTheCommandIsGone)
{
    // A board with no servo pins keeps roll control off whatever it is sent.
    Queue q;
    Stage st = servoStaged(true);   // the tap: ON
    q.serving = SERVO_CTRL_ENABLE;
    EXPECT_EQ(q.settle(st, 0), Settle::NONE);
    q.serving = 0;
    EXPECT_EQ(q.settle(st, 0), Settle::GAVE_UP);
    Inputs in = current();
    in.staged_unconfirmed = st.unconfirmed;
    EXPECT_TRUE(serveFc(in));       // the FC's OFF, not the tap's ON
}
