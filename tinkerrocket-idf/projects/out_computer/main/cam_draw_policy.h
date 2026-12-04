#pragma once

#include <stdint.h>

// Is the camera running, and is a GoPro recording? Read from the camera rail's
// current (#850), not from the camera, and reported to the FC in the status
// byte (OUT_STATUS_CAM_MONITORED_BIT / OUT_STATUS_CAM_DRAWING_BIT /
// OUT_STATUS_CAM_REC_DRAW_BIT).
//
// CENJARS 2026-11-01: neither GTV RunCam ever answered the FC's readiness probe.
// Both were running (each recorded on its own from power-up), but the FC could
// only see silence, so it walked its power-cycle ladder: power-on, a silent boot
// window, 3 s off, twice. Each cut ended a recording, and White's last power-on
// came about 1 s before liftoff, so its video missed the boost. The ladder exists
// for a camera that comes up DARK (the V8 battery cold start), and the rail
// current tells dark from running without the camera's cooperation.
//
// Camera rail current, A, from the 10 Hz monitor reads in the logs:
//   gate off                0.000
//   RunCam booting          0.085   (one sample)
//   RunCam recording        0.10-0.32 (GTV Blue/White in flight, p1 0.11-0.14)
//   GoPro booted, idle      0.17-0.35
//   GoPro recording         0.59-1.09
// A RunCam that is powered but NOT recording was not seen: these units record
// at power-up. Running vs dark is the whole question here, and 50 mA sits well
// clear of both sides. The monitor's gain spreads +-13 % over temperature
// (#850), which these margins absorb uncalibrated.
//
// Hysteresis plus a half-second debounce at the 10 Hz read, so a boot-current
// dip or one noisy read cannot flip the answer. A read that is not a number (no
// monitor, or the ADC failed) drops both facts at once: "unknown" never reads
// as "dark", which would bring back the power-cycle this exists to avoid.
//
// Pure so the thresholds and the debounce are host-testable, in the house style
// of supply_status_policy.h.

namespace CamDrawPolicy {

constexpr float   kOnAmps  = 0.050f;  // at or above: counts toward running
constexpr float   kOffAmps = 0.030f;  // below: counts toward dark
constexpr uint8_t kReads   = 5;       // consecutive reads to change state (0.5 s at 10 Hz)

// ── Recording draw (2026-12-04) ──
// A GoPro's draw tells recording from idle: 0.59-1.09 A recording against
// 0.17-0.35 A booted and idle (table above). Rolly Polly V's HERO10 on 11-21,
// LoRa cam_a: 0.17-0.25 A from power-on to the start of recording, then
// 0.67-1.19 A for the whole flight. The FC's GoPro start and stop are a toggle
// press with no other feedback, so this is how it learns whether a press took.
// The band sits between the two: the highest idle reading, +13 % monitor gain,
// is 0.40 A, under OFF; the lowest recording one, -13 %, is 0.51 A, over ON.
// A RunCam records at 0.10-0.32 A and never reaches it, which is the point:
// this level means "a GoPro recording", not "a camera recording".
constexpr float kRecOnAmps  = 0.48f;  // at or above: counts toward recording
constexpr float kRecOffAmps = 0.42f;  // below: counts toward not recording

class Debounce
{
public:
    constexpr Debounce(float on_amps = kOnAmps, float off_amps = kOffAmps)
        : on_amps_(on_amps), off_amps_(off_amps) {}

    // One camera-rail reading, in amps; NaN when the monitor did not read.
    void update(float amps)
    {
        if (!(amps == amps))
        {
            monitored_ = false;
            drawing_ = false;
            run_ = 0;
            return;
        }
        monitored_ = true;
        const bool toward_on  = !drawing_ && amps >= on_amps_;
        const bool toward_off =  drawing_ && amps <  off_amps_;
        if (!(toward_on || toward_off))
        {
            run_ = 0;
            return;
        }
        if (++run_ >= kReads)
        {
            drawing_ = !drawing_;
            run_ = 0;
        }
    }

    // The last reading was a number.
    bool monitored() const { return monitored_; }
    // Above the on level for the last kReads reads (held through the hysteresis band).
    bool drawing() const { return monitored_ && drawing_; }

private:
    float   on_amps_;
    float   off_amps_;
    bool    monitored_ = false;
    bool    drawing_   = false;
    uint8_t run_       = 0;
};

// Both verdicts from the same 10 Hz reading, as the status byte carries them:
// running (OUT_STATUS_CAM_DRAWING_BIT) and recording draw
// (OUT_STATUS_CAM_REC_DRAW_BIT). Recording draw never without running.
class RailVerdict
{
public:
    void update(float amps)
    {
        running_.update(amps);
        recording_.update(amps);
    }

    bool monitored() const { return running_.monitored(); }
    bool drawing() const { return running_.drawing(); }
    bool recordingDraw() const { return running_.drawing() && recording_.drawing(); }

private:
    Debounce running_{kOnAmps, kOffAmps};
    Debounce recording_{kRecOnAmps, kRecOffAmps};
};

}  // namespace CamDrawPolicy
