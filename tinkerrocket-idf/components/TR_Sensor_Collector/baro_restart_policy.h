#ifndef BARO_RESTART_POLICY_H
#define BARO_RESTART_POLICY_H

#include <stdint.h>

// When to restart a barometer that has stopped converting.
//
// The collector reads the BMP585 only on its data-ready pulse.  The chip has
// no FIFO and nothing else asks it anything, so a chip that stops pulsing --
// reset into standby by a glitch, or wedged -- is never read again.  Monarch
// (BARC 2026-12-13): the apogee charge's pressure (past the part's 125 kPa
// range) and heat reached the sensor, and 2.2 s later its pulses stopped for
// the rest of the flight while the IMU, magnetometer and power logged on.  The
// same chip read normally on the bench five days later, so a restart would
// most likely have brought it back.
//
// The restart is the boot bring-up again, split across two passes of the
// sensor task so the IMU is never held up for the chip's reset time:
//   * Reset: one throwaway read (a chip back from a power-on reset listens for
//     I2C until it sees its chip select) and the soft-reset command.
//   * Reinit, kSettleUs later: the Bosch init and the boot's own
//     configuration (oversampling, filter, data-ready pulse, continuous mode).
// While a reset is out the caller reads nothing: a frame read mid-reset is
// the reset chip's, not a conversion.
//
// Silence is the time since the last frame read.  The caller reads first and
// steps after, so a sensor task resumed after a suspension (calibrateGyro)
// reads the pulse banked meanwhile before this sees the old stamp.  Once
// silent, it stays silent until a frame is read; restarts repeat every
// kRetryUs from the last, so a chip that never answers costs a few SPI
// transactions twice a second.
//
// Header-only and IDF-free (tests_cpp/test_baro_restart_policy.cpp).  The
// clock is the 32-bit microsecond one; every test is a difference, and the
// latched silence keeps one longer than the clock's 71.6 min wrap from
// reading as fresh.
namespace baro_restart
{
// No frame for this long: the chip has stopped.  Its pulses come every
// ~2.04 ms (OSR x1/x1, ~490 Hz) and the longest gap seen in a healthy log is
// 6.5 ms, so 50 ms is some 24 missed conversions -- and far inside the flight
// loop's 0.5 s staleness gate, so a chip that comes back on the first restart
// never reads as stale there.
inline constexpr uint32_t kSilentUs = 50000u;
// After the soft reset, before the chip is spoken to again: the driver's own
// reset wait (the datasheet's is 2 ms).
inline constexpr uint32_t kSettleUs = 5000u;
// From one restart to the next while the chip stays silent.
inline constexpr uint32_t kRetryUs = 500000u;

enum class Action : uint8_t
{
    None,     // nothing to do
    Reset,    // send the soft reset (TR_BMP585::restartBegin)
    Reinit,   // init and configure (TR_BMP585::restartFinish, then the boot's configuration)
};

struct State
{
    bool     started       = false;  // the first step() has seeded the clock
    bool     silent        = false;  // no frame for kSilentUs; cleared by heard()
    bool     resetting     = false;  // a soft reset is out, settling
    bool     attempted     = false;  // a restart has been made since the last frame
    uint32_t last_frame_us = 0;
    uint32_t reset_us      = 0;      // the soft reset's send time
    uint32_t attempt_us    = 0;      // the last restart's start
};

// A frame was read.
inline void heard(State &s, uint32_t now_us)
{
    s.started       = true;
    s.silent        = false;
    s.attempted     = false;
    s.last_frame_us = now_us;
}

// True while a soft reset is settling: read nothing, the chip is not converting.
inline bool resetting(const State &s) { return s.resetting; }

// Once per sensor-task pass, after that pass's read.
inline Action step(State &s, uint32_t now_us)
{
    if (!s.started)
    {
        s.started       = true;
        s.last_frame_us = now_us;
        return Action::None;
    }
    if (s.resetting)
    {
        if ((uint32_t)(now_us - s.reset_us) < kSettleUs) return Action::None;
        s.resetting = false;
        return Action::Reinit;
    }
    if (!s.silent)
    {
        if ((uint32_t)(now_us - s.last_frame_us) <= kSilentUs) return Action::None;
        s.silent = true;
    }
    if (s.attempted && (uint32_t)(now_us - s.attempt_us) < kRetryUs) return Action::None;
    s.attempted  = true;
    s.attempt_us = now_us;
    s.resetting  = true;
    s.reset_us   = now_us;
    return Action::Reset;
}
}  // namespace baro_restart

#endif  // BARO_RESTART_POLICY_H
