#pragma once
// Small deliberate fin movements in the coast, so a flight measures how hard
// the fins turn the rocket, how fast it damps and how late the servos are.
// OFF at a size of zero, the factory value.
//
// Six pairs, back to back, from 2.9 s after launch: pitch, yaw, pitch, yaw,
// pitch, yaw. A pair is +size for 0.25 s, then -size for 0.25 s, so it leaves
// little drift behind. The pair replaces the steering of its own axis only;
// the other axis and roll steer on. (docs/analysis/
// 3in-testbed-characterization: three such pairs per axis cut the doubt in
// fin force from 13 % to 6 % in the simulator.)
//
// A pair is given up, and not taken up again, the moment one of these fails:
// the motor has burnt out, the speed is within 30 to 70 m/s, the lean is at
// most 20 deg. The upper speed matters: fin load grows with speed squared, so
// a size chosen for a slow motor must never be flown on a fast one. A pair
// whose start was missed, or that steering dropped out of, is not flown
// either: half a pair is a kick. Pure, so it is host-tested.

#include <cstdint>

namespace TabPulse {

constexpr uint32_t FIRST_START_MS = 2900;   // after launch
constexpr uint32_t PAIR_MS        = 500;
constexpr uint32_t PAIRS          = 6;      // pitch and yaw in turn
constexpr uint32_t MAX_GAP_MS     = 50;     // a longer gap between passes ends the pair
constexpr float    MIN_SPEED_MPS  = 30.0f;
constexpr float    MAX_SPEED_MPS  = 70.0f;
constexpr float    MAX_LEAN_DEG   = 20.0f;

enum class Axis : uint8_t { None, Pitch, Yaw };

struct Inputs
{
    float    size_deg;
    bool     burnout;
    uint32_t since_launch_ms;
    float    speed_mps;
    float    lean_deg;
};

struct Command
{
    Axis  axis;   // the axis whose steering this pass replaces
    float deg;    // with this fin command
};

class Sequence
{
public:
    void reset() { *this = Sequence(); }

    // Call on every guided pass.
    Command step(const Inputs& in)
    {
        const Command none = {Axis::None, 0.0f};
        if (!(in.size_deg > 0.0f) || in.since_launch_ms < FIRST_START_MS) return none;
        const uint32_t t    = in.since_launch_ms - FIRST_START_MS;
        const uint32_t pair = t / PAIR_MS;
        const uint32_t into = t % PAIR_MS;
        if (pair >= PAIRS) return none;

        if (pair != pair_)                      // a new pair: only from its start
        {
            pair_  = pair;
            flown_ = into <= MAX_GAP_MS;
        }
        else if (in.since_launch_ms - last_ms_ > MAX_GAP_MS)
        {
            flown_ = false;
        }
        last_ms_ = in.since_launch_ms;

        const bool safe = in.burnout &&
                          in.speed_mps >= MIN_SPEED_MPS && in.speed_mps <= MAX_SPEED_MPS &&
                          in.lean_deg <= MAX_LEAN_DEG;   // false for NaN
        if (!safe) flown_ = false;
        if (!flown_) return none;
        return {(pair % 2U) == 0U ? Axis::Pitch : Axis::Yaw,
                into < PAIR_MS / 2U ? in.size_deg : -in.size_deg};
    }

private:
    uint32_t pair_    = PAIRS;   // no pair yet
    uint32_t last_ms_ = 0;
    bool     flown_   = false;
};

}  // namespace TabPulse
