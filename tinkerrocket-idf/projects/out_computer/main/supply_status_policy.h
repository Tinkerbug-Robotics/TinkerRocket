#pragma once

#include <stdint.h>
#include <RocketComputerTypes.h>   // SupplyStatusData (#1409)

// #1593: the Tinker-Mantis V10's two supply-status inputs on the out computer.
//
//   PG_RAIL  (S3 GPIO17) U19 eFuse power-good. High = VBATT on; low = the
//            eFuse has cut the pack (trip or UVLO).
//   VBUCK_OK (S3 GPIO34) V_BUCK through a divider. High = the buck supplies;
//            low = the board is running on the hold-up capacitor.
//
// Both read high when all is well, and both pull-ups/dividers sit on rails
// that stay up through the event (the supercap-backed +3V3), so the level is
// truthful while it matters. The console reports the level at boot, every
// change, and the counts in the stats lines (Line, below).
//
// #1409 adds the flight log (SupplyStatusData, SUPPLY_STATUS_MSG) on every
// board, and the latch behind it (Latch, Rtc): the falls are counted by an
// interrupt as well as by the poll (100 Hz with the FC rail on, 1 Hz with it
// off), so a fall shorter than the poll still counts, and kept in RTC memory,
// so the boot after a reset knows how the run before it ended (Previous).
//
// Pure so the edge counting is host-testable; main.cpp owns the pins.

namespace SupplyStatus {

struct Line
{
    bool     seen       = false;  // the first sample has been taken
    bool     high       = false;  // the last level read
    uint32_t falls      = 0;      // high -> low since boot
    uint32_t rises      = 0;      // low -> high since boot
    uint32_t changed_ms = 0;      // millis() of the last change or the first sample
};

enum class Change : uint8_t
{
    None  = 0,  // same level as last time
    First = 1,  // the first sample: report the level, count nothing
    Fell  = 2,  // went low: the supply this line watches went away
    Rose  = 3,  // came back
};

// Feed one reading. Returns what changed, and keeps the counts.
inline Change sample(Line& l, bool high, uint32_t now_ms)
{
    if (!l.seen)
    {
        l.seen       = true;
        l.high       = high;
        l.changed_ms = now_ms;
        return Change::First;
    }
    if (high == l.high) return Change::None;
    l.high       = high;
    l.changed_ms = now_ms;
    if (high)
    {
        ++l.rises;
        return Change::Rose;
    }
    ++l.falls;
    return Change::Fell;
}

// ---------------------------------------------------------------------------
// #1409: the latch.
//
// A fall counts once per high level seen. The interrupt counts the falling
// edge it fires on and the poll counts a low it reads, whichever comes first;
// only a high reading re-arms the count. So a slow edge's bounces count one,
// a fall shorter than the poll still counts, and a line that is low at boot
// counts nothing until it has been high. The caller holds one lock around
// each call, the poll's GPIO read included, so the interrupt cannot land
// between a high reading and the re-arm.
//
// uint8_t rather than bool: this lives in RTC memory, which holds garbage on a
// cold boot, and reading a bool that is neither 0 nor 1 is undefined.
struct Latch
{
    uint8_t  armed;     // a fall counts: the line has read high since the last one
    uint16_t falls;     // counted falls since boot, saturating
    uint32_t fell_ms;   // uptime at the last counted fall; meaningful once falls > 0
};

// One fall, from the interrupt or the poll. always_inline: the out computer's
// interrupt runs from IRAM, and an out-of-line copy in flash would fault when
// it fires during a flash write.
__attribute__((always_inline)) inline bool fall(Latch& l, uint32_t now_ms)
{
    if (!l.armed) return false;
    l.armed   = 0;
    l.fell_ms = now_ms;
    if (l.falls < 0xFFFFu) ++l.falls;
    return true;
}

// One poll reading. Returns true when it counted a fall the interrupt had not.
inline bool level(Latch& l, bool high, uint32_t now_ms)
{
    if (high)
    {
        l.armed = 1;
        return false;
    }
    return fall(l, now_ms);
}

// Milliseconds from the last counted fall to now_ms; SUPPLY_MS_NONE before
// the first. 0 when the interrupt stamped the fall after the caller read its
// clock.
inline uint32_t fallAge(const Latch& l, uint32_t now_ms)
{
    if (l.falls == 0) return SUPPLY_MS_NONE;
    const int32_t d = (int32_t)(now_ms - l.fell_ms);
    return d < 0 ? 0u : (uint32_t)d;
}

// What the out computer keeps in RTC memory for the boot after a reset.
struct Rtc
{
    uint32_t magic;      // kRtcMagic once this run has started it
    uint32_t alive_ms;   // uptime at the last poll
    Latch    pg_rail;
    Latch    vbuck_ok;
    uint16_t scap_mv;    // the last V_SCAP reading; SUPPLY_SCAP_NONE when none
    uint8_t  lines;      // SUP_* bits at the last poll
};
static constexpr uint32_t kRtcMagic = 0x53555031u;  // "SUP1"

// The run before this boot, as its latch left it.
struct Previous
{
    bool     valid           = false;            // the latch survived the reset
    uint8_t  lines           = 0;                // SUP_* bits at its last poll
    uint32_t run_ms          = 0;                // its uptime at its last sign of life
    uint16_t pg_rail_falls   = 0;
    uint16_t vbuck_ok_falls  = 0;
    uint32_t pg_rail_lead_ms  = SUPPLY_MS_NONE;  // its last PG_RAIL fall to its end
    uint32_t vbuck_ok_lead_ms = SUPPLY_MS_NONE;  // its last VBUCK_OK fall to its end
    uint16_t scap_mv         = SUPPLY_SCAP_NONE; // its last V_SCAP reading
};

// At boot, before the interrupt is installed: what the run before left, and a
// fresh latch for this run. The run's end is its last poll, or a fall the
// interrupt stamped after it: the out computer was alive to take that one.
inline Previous takePrevious(Rtc& rtc)
{
    Previous p;
    if (rtc.magic == kRtcMagic)
    {
        uint32_t end = rtc.alive_ms;
        if (rtc.pg_rail.falls  && (int32_t)(rtc.pg_rail.fell_ms  - end) > 0) end = rtc.pg_rail.fell_ms;
        if (rtc.vbuck_ok.falls && (int32_t)(rtc.vbuck_ok.fell_ms - end) > 0) end = rtc.vbuck_ok.fell_ms;
        p.valid            = true;
        p.lines            = (uint8_t)(rtc.lines & ~SUP_PREV_VALID);
        p.run_ms           = end;
        p.pg_rail_falls    = rtc.pg_rail.falls;
        p.vbuck_ok_falls   = rtc.vbuck_ok.falls;
        p.pg_rail_lead_ms  = fallAge(rtc.pg_rail, end);
        p.vbuck_ok_lead_ms = fallAge(rtc.vbuck_ok, end);
        p.scap_mv          = rtc.scap_mv;
    }
    rtc         = Rtc{};
    rtc.magic   = kRtcMagic;
    rtc.scap_mv = SUPPLY_SCAP_NONE;
    return p;
}

// V_SCAP in volts (NaN: no reading) as the record's millivolts.
inline uint16_t scapMv(float volts)
{
    if (!(volts >= 0.0f)) return SUPPLY_SCAP_NONE;   // NaN, or a negative nonsense
    const float mv = volts * 1000.0f + 0.5f;
    return mv >= 65534.0f ? (uint16_t)65534u : (uint16_t)mv;
}

// The flight-log record: this run's latch at now_ms, and the run before.
inline SupplyStatusData record(uint32_t time_us, uint32_t now_ms, uint8_t cause,
                               const Rtc& rtc, uint8_t holdup_state,
                               uint8_t reset_reason, const Previous& prev)
{
    SupplyStatusData r = {};
    r.time_us              = time_us;
    r.version              = SUPPLY_STATUS_VERSION;
    r.cause                = cause;
    r.lines                = rtc.lines;
    r.holdup_state         = holdup_state;
    r.scap_mv              = rtc.scap_mv;
    r.pg_rail_falls        = rtc.pg_rail.falls;
    r.vbuck_ok_falls       = rtc.vbuck_ok.falls;
    r.reset_reason         = reset_reason;
    r.prev_flags           = prev.valid ? (uint8_t)(SUP_PREV_VALID | prev.lines) : 0;
    r.pg_rail_fall_age_ms  = fallAge(rtc.pg_rail, now_ms);
    r.vbuck_ok_fall_age_ms = fallAge(rtc.vbuck_ok, now_ms);
    if (prev.valid)
    {
        r.prev_run_ms           = prev.run_ms;
        r.prev_pg_rail_lead_ms  = prev.pg_rail_lead_ms;
        r.prev_vbuck_ok_lead_ms = prev.vbuck_ok_lead_ms;
        r.prev_pg_rail_falls    = prev.pg_rail_falls;
        r.prev_vbuck_ok_falls   = prev.vbuck_ok_falls;
        r.prev_scap_mv          = prev.scap_mv;
    }
    else
    {
        r.prev_pg_rail_lead_ms  = SUPPLY_MS_NONE;
        r.prev_vbuck_ok_lead_ms = SUPPLY_MS_NONE;
        r.prev_scap_mv          = SUPPLY_SCAP_NONE;
    }
    return r;
}

}  // namespace SupplyStatus
