#pragma once

// The "imu_orient" config message the OC sends the app: the FC's active
// board-to-rocket mounting -- its code, mode and name, the user's setting --
// and the rotation itself, "q": the FC status query's b2r_q, scalar first,
// board to rocket (v_rocket = R(q) v_board, TR_Orientation's convention),
// sent as four decimals.
//
// Why the rotation (2026-12-18): on AUTO, a board more than 20 deg from every
// board axis flies the exact rotation that turns pad "up" into rocket +X
// (orient_auto_policy.h), and the code names only the nearest axis. The
// telemetry's lx/ly/lz are in the rocket frame, so they then read the nose
// straight up whatever the board's attitude, and the six-face calibration's
// live line could not show its 45-degree poses. With "q" the app turns them
// back into the board's frame. An app that does not know "q" ignores it.
//
// Re-sent when the code, the mode or the rotation changes: on AUTO-exact the
// FC re-derives the rotation from each still window more than 5 deg off its
// nose, mostly under the same code. The rotation is held between those
// windows, so it does not change from one status query to the next.
//
// Pure so tests_cpp/test_imu_orient_message.cpp can run it.

#include <cstddef>
#include <cstdint>
#include <cstdio>

namespace ImuOrientMessage {

// Room for the longest message: code 23, mode 3, "-Z r270", set 255, and four
// "-1.0000" components come to 107 bytes with the terminator.
inline constexpr size_t kBufLen = 128;

// The quaternion's wire scale (TR_Orientation's ORIENT_QUAT_WIRE_SCALE).
inline constexpr int kQuatScale = 10000;

// What the app was last sent; code 0xFF: nothing yet.
struct Published {
    uint8_t code = 0xFF;
    uint8_t mode = 0xFF;
    int16_t q[4] = {0, 0, 0, 0};
};

inline bool changed(const Published& pub, uint8_t code, uint8_t mode, const int16_t q[4])
{
    if (pub.code != code || pub.mode != mode) return true;
    for (int i = 0; i < 4; i++)
        if (pub.q[i] != q[i]) return true;
    return false;
}

inline Published published(uint8_t code, uint8_t mode, const int16_t q[4])
{
    Published p;
    p.code = code;
    p.mode = mode;
    for (int i = 0; i < 4; i++) p.q[i] = q[i];
    return p;
}

// One wire component as a decimal, exactly: -7071 -> "-0.7071". Integer
// arithmetic, so it needs no float printf.
inline int formatComponent(char* buf, size_t n, int16_t v)
{
    const long a = v < 0 ? -(long)v : (long)v;
    return snprintf(buf, n, "%s%ld.%04ld", v < 0 ? "-" : "", a / kQuatScale, a % kQuatScale);
}

// The message into buf (kBufLen); returns snprintf's length.
inline int format(char* buf, size_t n, uint8_t code, uint8_t mode, const char* name, uint8_t set,
                  const int16_t q[4])
{
    char c[4][12];
    for (int i = 0; i < 4; i++) formatComponent(c[i], sizeof(c[i]), q[i]);
    return snprintf(buf, n,
                    "{\"type\":\"imu_orient\",\"code\":%u,\"mode\":%u,\"name\":\"%s\",\"set\":%u,"
                    "\"q\":[%s,%s,%s,%s]}",
                    (unsigned)code, (unsigned)mode, name, (unsigned)set, c[0], c[1], c[2], c[3]);
}

}  // namespace ImuOrientMessage
