#pragma once
#include <stdint.h>

// When the flight loop's periodic record (NonSensorData, 500 a second) is due.
//
// The next one is due a period after the last was DUE, not after it was sent.
// The loop looks once a pass, so a record always goes out late by part of a
// pass; counted from the send, that lateness was added to every period. A loop
// near the record's own rate paid most: passes of just under 2 ms sent every
// second one. A Beetle V3 making 467-479 passes a second logged 333.
//
// - A loop faster than the period sends one a period, on average.
// - A slower loop sends one a pass, the most it can.
// - Time lost in a stall is not made up: one extra record at most follows it.
//   So any stretch of T holds at most T / period + 2 records, and the link and
//   flash budgets (test_i2s_link_budget.cpp) hold.
//
// Unsigned differences: the 32-bit microsecond clock's wrap is harmless.
struct RecordSchedule
{
    uint32_t due_us = 0;   // when the last record was due

    // Asked once a pass. True: send one now.
    bool due(uint32_t now_us, uint32_t period_us)
    {
        if ((uint32_t)(now_us - due_us) < period_us) return false;
        due_us += period_us;
        if ((uint32_t)(now_us - due_us) > period_us) due_us = now_us - period_us;
        return true;
    }
};
