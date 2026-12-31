#pragma once

#include <math.h>
#include <stdint.h>

// The last position a rocket reported with a usable fix (#2157, C4).
//
// The tracker keeps a rocket's last packet, and a rocket under a tree or on its
// side goes on sending packets without a fix. The phone that heard the good
// position still has it. One that connects afterwards (a second phone, or the
// first after its app restarted) was told nothing, with the position known
// here. RAM only: a base station that restarts has to hear one again.
//
// Pure so the rule is host-testable.

namespace bs_last_fix {

// As in both apps (LastValidRocketFix): below four satellites a position can
// be off by hundreds of metres.
inline constexpr int kMinSats = 4;

struct LastFix {
    bool     valid   = false;
    double   lat_deg = 0.0;
    double   lon_deg = 0.0;
    uint32_t at_ms   = 0;
};

inline bool usable(double lat_deg, double lon_deg, int num_sats)
{
    if (num_sats < kMinSats) return false;
    if (!isfinite(lat_deg) || !isfinite(lon_deg)) return false;
    return !(lat_deg == 0.0 && lon_deg == 0.0);
}

// Every telemetry packet of this rocket.
inline void onPacket(LastFix& f, double lat_deg, double lon_deg, int num_sats, uint32_t now_ms)
{
    if (!usable(lat_deg, lon_deg, num_sats)) return;
    f.valid   = true;
    f.lat_deg = lat_deg;
    f.lon_deg = lon_deg;
    f.at_ms   = now_ms;
}

// Send it with this frame? Only when the packet shown has no usable position
// of its own: otherwise the kept one IS that position.
inline bool sendWith(const LastFix& f, double lat_deg, double lon_deg, int num_sats)
{
    return f.valid && !usable(lat_deg, lon_deg, num_sats);
}

inline uint32_t ageSeconds(const LastFix& f, uint32_t now_ms)
{
    return (now_ms - f.at_ms) / 1000U;
}

}  // namespace bs_last_fix
