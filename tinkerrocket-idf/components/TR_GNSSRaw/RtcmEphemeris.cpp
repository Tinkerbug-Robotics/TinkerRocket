// RtcmEphemeris.cpp — see RtcmEphemeris.h
#include "RtcmEphemeris.h"

#include <cmath>
#include <cstring>

#include "gnss/types.h"

namespace gnss_raw
{

namespace
{

// MSB-first bit fields, as RTCM packs them.
uint32_t getbitu(const uint8_t* b, size_t pos, int len)
{
    uint32_t v = 0;
    for (int i = 0; i < len; ++i, ++pos)
        v = (v << 1) | ((b[pos >> 3] >> (7 - (pos & 7))) & 1u);
    return v;
}

int32_t getbits(const uint8_t* b, size_t pos, int len)
{
    uint32_t v = getbitu(b, pos, len);
    if (len < 32 && (v & (1u << (len - 1))))
        v |= ~0u << len;                       // sign-extend
    return static_cast<int32_t>(v);
}

// Reads fields in order from a payload, so each decoder below lists its
// message's layout top to bottom, as the standard tabulates it.
struct Reader
{
    const uint8_t* b;
    size_t         pos;
    uint32_t u(int len) { uint32_t v = getbitu(b, pos, len); pos += len; return v; }
    int32_t  s(int len) { int32_t v = getbits(b, pos, len); pos += len; return v; }
    void     skip(int len) { pos += len; }
};

inline double P2(int n) { return std::ldexp(1.0, n); }    // 2^n; BeiDou's af2 needs 2^-66
constexpr double SC = GPS_PI_ICD;              // semicircles -> rad, the ICDs' own pi

// 1019: GPS LNAV ephemeris, 488 bits.
bool decode1019(const uint8_t* p, int near_week, gps_eph_t& e)
{
    Reader r{p, 12};
    e.sys = GNSS_SYS_GPS;
    e.prn = static_cast<int>(r.u(6));                      // DF009
    e.week = fullGpsWeek(static_cast<int>(r.u(10)), near_week);  // DF076
    e.ura = static_cast<int>(r.u(4));                      // DF077
    r.skip(2);                                             // DF078 L2 codes
    e.idot = r.s(14) * P2(-43) * SC;                       // DF079
    e.iode = static_cast<int>(r.u(8));                     // DF071
    e.toc = r.u(16) * 16.0;                                // DF081
    e.af2 = r.s(8) * P2(-55);                              // DF082
    e.af1 = r.s(16) * P2(-43);                             // DF083
    e.af0 = r.s(22) * P2(-31);                             // DF084
    e.iodc = static_cast<int>(r.u(10));                    // DF085
    e.crs = r.s(16) * P2(-5);                              // DF086
    e.delta_n = r.s(16) * P2(-43) * SC;                    // DF087
    e.m0 = r.s(32) * P2(-31) * SC;                         // DF088
    e.cuc = r.s(16) * P2(-29);                             // DF089
    e.e = r.u(32) * P2(-33);                               // DF090
    e.cus = r.s(16) * P2(-29);                             // DF091
    e.sqrt_a = r.u(32) * P2(-19);                          // DF092
    e.toe = r.u(16) * 16.0;                                // DF093
    e.cic = r.s(16) * P2(-29);                             // DF094
    e.omega0 = r.s(32) * P2(-31) * SC;                     // DF095
    e.cis = r.s(16) * P2(-29);                             // DF096
    e.i0 = r.s(32) * P2(-31) * SC;                         // DF097
    e.crc = r.s(16) * P2(-5);                              // DF098
    e.omega = r.s(32) * P2(-31) * SC;                      // DF099
    e.omega_dot = r.s(24) * P2(-43) * SC;                  // DF100
    const int32_t tgd = r.s(8);                            // DF101; -128 = not available
    e.tgd = tgd == -128 ? 0.0 : tgd * P2(-31);
    e.health = static_cast<int>(r.u(6));                   // DF102
    return true;
}

// 1046: Galileo I/NAV ephemeris, 504 bits.
bool decode1046(const uint8_t* p, gps_eph_t& e)
{
    Reader r{p, 12};
    e.sys = GNSS_SYS_GAL;
    e.prn = static_cast<int>(r.u(6));                      // DF252
    e.week = static_cast<int>(r.u(12)) + 1024;             // DF289 GST week; GST week 0 = GPS week 1024
    e.iode = static_cast<int>(r.u(10));                    // DF290 IODnav
    e.iodc = e.iode;
    e.ura = static_cast<int>(r.u(8));                      // DF286 SISA
    e.idot = r.s(14) * P2(-43) * SC;                       // DF292
    e.toc = r.u(14) * 60.0;                                // DF293
    e.af2 = r.s(6) * P2(-59);                              // DF294
    e.af1 = r.s(21) * P2(-46);                             // DF295
    e.af0 = r.s(31) * P2(-34);                             // DF296
    e.crs = r.s(16) * P2(-5);                              // DF297
    e.delta_n = r.s(16) * P2(-43) * SC;                    // DF298
    e.m0 = r.s(32) * P2(-31) * SC;                         // DF299
    e.cuc = r.s(16) * P2(-29);                             // DF300
    e.e = r.u(32) * P2(-33);                               // DF301
    e.cus = r.s(16) * P2(-29);                             // DF302
    e.sqrt_a = r.u(32) * P2(-19);                          // DF303
    e.toe = r.u(14) * 60.0;                                // DF304
    e.cic = r.s(16) * P2(-29);                             // DF305
    e.omega0 = r.s(32) * P2(-31) * SC;                     // DF306
    e.cis = r.s(16) * P2(-29);                             // DF307
    e.i0 = r.s(32) * P2(-31) * SC;                         // DF308
    e.crc = r.s(16) * P2(-5);                              // DF309
    e.omega = r.s(32) * P2(-31) * SC;                      // DF310
    e.omega_dot = r.s(24) * P2(-43) * SC;                  // DF311
    const int32_t bgd5 = r.s(10);                          // DF312 BGD(E1,E5a); 0 = none (the board's rule)
    e.tgd5 = bgd5 * P2(-32);
    e.has_tgd5 = bgd5 != 0;
    e.tgd = r.s(10) * P2(-32);                             // DF313 BGD(E1,E5b), the I/NAV clock's
    r.skip(2 + 1);                                         // DF316 E5b health, DF317 E5b validity
    const uint32_t hs = r.u(2);                            // DF287 E1-B signal health
    const uint32_t dvs = r.u(1);                           // DF288 E1-B data validity
    e.health = static_cast<int>((hs << 1) | dvs);
    return true;
}

// 1042: BeiDou D1 ephemeris, 511 bits.
bool decode1042(const uint8_t* p, gps_eph_t& e)
{
    Reader r{p, 12};
    e.sys = GNSS_SYS_BDS;
    e.prn = static_cast<int>(r.u(6));                      // DF488
    if (e.prn <= 5 || e.prn >= 59)
        return false;                                      // GEO: D2 orbit, not placed by gnss/eph.h
    e.week = static_cast<int>(r.u(13)) + 1356;             // DF489 BDT week; BDT week 0 = GPS week 1356
    e.ura = static_cast<int>(r.u(4));                      // DF490 URAI
    e.idot = r.s(14) * P2(-43) * SC;                       // DF491
    e.iode = static_cast<int>(r.u(5));                     // DF492 AODE
    e.toc = r.u(17) * 8.0;                                 // DF493, BDT
    e.af2 = r.s(11) * P2(-66);                             // DF494
    e.af1 = r.s(22) * P2(-50);                             // DF495
    e.af0 = r.s(24) * P2(-33);                             // DF496
    e.iodc = static_cast<int>(r.u(5));                     // DF497 AODC
    e.crs = r.s(18) * P2(-6);                              // DF498
    e.delta_n = r.s(16) * P2(-43) * SC;                    // DF499
    e.m0 = r.s(32) * P2(-31) * SC;                         // DF500
    e.cuc = r.s(18) * P2(-31);                             // DF501
    e.e = r.u(32) * P2(-33);                               // DF502
    e.cus = r.s(18) * P2(-31);                             // DF503
    e.sqrt_a = r.u(32) * P2(-19);                          // DF504
    e.toe = r.u(17) * 8.0;                                 // DF505, BDT
    e.cic = r.s(18) * P2(-31);                             // DF506
    e.omega0 = r.s(32) * P2(-31) * SC;                     // DF507
    e.cis = r.s(18) * P2(-31);                             // DF508
    e.i0 = r.s(32) * P2(-31) * SC;                         // DF509
    e.crc = r.s(18) * P2(-6);                              // DF510
    e.omega = r.s(32) * P2(-31) * SC;                      // DF511
    e.omega_dot = r.s(24) * P2(-43) * SC;                  // DF512
    e.tgd = r.s(10) * 1e-10;                               // DF513 TGD1, B1I
    const int32_t tgd2 = r.s(10);                          // DF514 TGD2: the gnss-sdr-dev board's T_GDB2ap,
    e.tgd5 = tgd2 * 1e-10;                                 //   0 = none (RtcmEphemeris.h)
    e.has_tgd5 = tgd2 != 0;
    e.health = static_cast<int>(r.u(1));                   // DF515 SatH1
    return true;
}

// ── The other way: a decoded ephemeris back into its message ──

// Writes fields in order, as Reader reads them. A value that is not a whole
// number of its field's units, or does not fit the field, marks the message
// bad: nothing is rounded or clipped into place.
struct Writer
{
    uint8_t* b;
    size_t   pos;
    bool     ok;

    void bits(int len, uint32_t v)
    {
        for (int i = len - 1; i >= 0; --i, ++pos)
            if ((v >> i) & 1u)
                b[pos >> 3] = static_cast<uint8_t>(b[pos >> 3] | (0x80u >> (pos & 7)));
    }
    void u(int len, long long v)
    {
        if (v < 0 || v > static_cast<long long>((1ULL << len) - 1))
            ok = false;
        bits(len, static_cast<uint32_t>(v));
    }
    void s(int len, long long v)
    {
        const long long lim = 1LL << (len - 1);
        if (v < -lim || v > lim - 1)
            ok = false;
        bits(len, static_cast<uint32_t>(v));
    }
    void zero(int len) { pos += len; }                    // a field gps_eph_t does not hold
    // value / unit as the field's integer: the one a decode multiplied by unit
    long long count(double value, double unit)
    {
        const double x = value / unit;
        if (!std::isfinite(x) || std::fabs(x) > 9.0e15)   // past any field, and a double's whole numbers
        {
            ok = false;
            return 0;
        }
        const double n = std::round(x);
        // A decode's product comes back within 1e-6 of its integer (the pi
        // of the angles' unit is the one rounding); anything further off was
        // never this field's.
        if (std::fabs(x - n) > 1.0e-3)
            ok = false;
        return static_cast<long long>(n);
    }
    void uq(int len, double value, double unit) { u(len, count(value, unit)); }
    void sq(int len, double value, double unit) { s(len, count(value, unit)); }
};

// The L5 band pilot's group delay, 10 bits in either message that has it. A
// decode reads 0 as none, so a set whose flag says otherwise of its value
// would not come back as it is.
void delay5(const gps_eph_t& e, Writer& w, double unit)
{
    const long long n = w.count(e.tgd5, unit);
    w.s(10, n);
    if ((n != 0) != (e.has_tgd5 != 0))
        w.ok = false;
}

// 1019: GPS LNAV ephemeris, 488 bits (decode1019's layout).
bool encode1019(const gps_eph_t& e, Writer& w)
{
    w.u(12, 1019);                                         // DF002
    w.u(6, e.prn);                                         // DF009
    w.u(10, e.week % 1024);                                // DF076: the toe's own week
    w.u(4, e.ura);                                         // DF077
    w.zero(2);                                             // DF078 L2 codes
    w.sq(14, e.idot, P2(-43) * SC);                        // DF079
    w.u(8, e.iode);                                        // DF071
    w.uq(16, e.toc, 16.0);                                 // DF081
    w.sq(8, e.af2, P2(-55));                               // DF082
    w.sq(16, e.af1, P2(-43));                              // DF083
    w.sq(22, e.af0, P2(-31));                              // DF084
    w.u(10, e.iodc);                                       // DF085
    w.sq(16, e.crs, P2(-5));                               // DF086
    w.sq(16, e.delta_n, P2(-43) * SC);                     // DF087
    w.sq(32, e.m0, P2(-31) * SC);                          // DF088
    w.sq(16, e.cuc, P2(-29));                              // DF089
    w.uq(32, e.e, P2(-33));                                // DF090
    w.sq(16, e.cus, P2(-29));                              // DF091
    w.uq(32, e.sqrt_a, P2(-19));                           // DF092
    w.uq(16, e.toe, 16.0);                                 // DF093
    w.sq(16, e.cic, P2(-29));                              // DF094
    w.sq(32, e.omega0, P2(-31) * SC);                      // DF095
    w.sq(16, e.cis, P2(-29));                              // DF096
    w.sq(32, e.i0, P2(-31) * SC);                          // DF097
    w.sq(16, e.crc, P2(-5));                               // DF098
    w.sq(32, e.omega, P2(-31) * SC);                       // DF099
    w.sq(24, e.omega_dot, P2(-43) * SC);                   // DF100
    // DF101: -128 is "not available", which a decode gives as 0; a 0 here
    // decodes to the same
    const long long tgd = w.count(e.tgd, P2(-31));
    w.s(8, tgd);
    if (tgd == -128)
        w.ok = false;
    w.u(6, e.health);                                      // DF102
    w.zero(1 + 1);                                         // DF103 L2 P data flag, DF137 fit interval
    return w.ok && w.pos == 488;
}

// 1046: Galileo I/NAV ephemeris, 504 bits (decode1046's layout).
bool encode1046(const gps_eph_t& e, Writer& w)
{
    if (e.iodc != e.iode || e.health < 0 || e.health > 7)
        return false;                                      // one IODnav; E1-B HS (2 bits) and DVS
    w.u(12, 1046);                                         // DF002
    w.u(6, e.prn);                                         // DF252
    w.u(12, static_cast<long long>(e.week) - 1024);        // DF289: the toe's own week, GST
    w.u(10, e.iode);                                       // DF290 IODnav
    w.u(8, e.ura);                                         // DF286 SISA
    w.sq(14, e.idot, P2(-43) * SC);                        // DF292
    w.uq(14, e.toc, 60.0);                                 // DF293
    w.sq(6, e.af2, P2(-59));                               // DF294
    w.sq(21, e.af1, P2(-46));                              // DF295
    w.sq(31, e.af0, P2(-34));                              // DF296
    w.sq(16, e.crs, P2(-5));                               // DF297
    w.sq(16, e.delta_n, P2(-43) * SC);                     // DF298
    w.sq(32, e.m0, P2(-31) * SC);                          // DF299
    w.sq(16, e.cuc, P2(-29));                              // DF300
    w.uq(32, e.e, P2(-33));                                // DF301
    w.sq(16, e.cus, P2(-29));                              // DF302
    w.uq(32, e.sqrt_a, P2(-19));                           // DF303
    w.uq(14, e.toe, 60.0);                                 // DF304
    w.sq(16, e.cic, P2(-29));                              // DF305
    w.sq(32, e.omega0, P2(-31) * SC);                      // DF306
    w.sq(16, e.cis, P2(-29));                              // DF307
    w.sq(32, e.i0, P2(-31) * SC);                          // DF308
    w.sq(16, e.crc, P2(-5));                               // DF309
    w.sq(32, e.omega, P2(-31) * SC);                       // DF310
    w.sq(24, e.omega_dot, P2(-43) * SC);                   // DF311
    delay5(e, w, P2(-32));                                 // DF312 BGD(E1,E5a)
    w.sq(10, e.tgd, P2(-32));                              // DF313 BGD(E1,E5b)
    w.zero(2 + 1);                                         // DF316 E5b health, DF317 E5b validity
    w.u(2, e.health >> 1);                                 // DF287 E1-B signal health
    w.u(1, e.health & 1);                                  // DF288 E1-B data validity
    w.zero(2);                                             // DF001 reserved
    return w.ok && w.pos == 504;
}

// 1042: BeiDou D1 ephemeris, 511 bits (decode1042's layout).
bool encode1042(const gps_eph_t& e, Writer& w)
{
    if (e.prn <= 5 || e.prn >= 59)
        return false;                                      // GEO: decode1042 refuses it
    if (e.rates != 0)
        return false;                                      // B-CNAV1's rates: no field here (decodeBdsRates)
    w.u(12, 1042);                                         // DF002
    w.u(6, e.prn);                                         // DF488
    w.u(13, static_cast<long long>(e.week) - 1356);        // DF489: the toe's own week, BDT
    w.u(4, e.ura);                                         // DF490 URAI
    w.sq(14, e.idot, P2(-43) * SC);                        // DF491
    w.u(5, e.iode);                                        // DF492 AODE
    w.uq(17, e.toc, 8.0);                                  // DF493
    w.sq(11, e.af2, P2(-66));                              // DF494
    w.sq(22, e.af1, P2(-50));                              // DF495
    w.sq(24, e.af0, P2(-33));                              // DF496
    w.u(5, e.iodc);                                        // DF497 AODC
    w.sq(18, e.crs, P2(-6));                               // DF498
    w.sq(16, e.delta_n, P2(-43) * SC);                     // DF499
    w.sq(32, e.m0, P2(-31) * SC);                          // DF500
    w.sq(18, e.cuc, P2(-31));                              // DF501
    w.uq(32, e.e, P2(-33));                                // DF502
    w.sq(18, e.cus, P2(-31));                              // DF503
    w.uq(32, e.sqrt_a, P2(-19));                           // DF504
    w.uq(17, e.toe, 8.0);                                  // DF505
    w.sq(18, e.cic, P2(-31));                              // DF506
    w.sq(32, e.omega0, P2(-31) * SC);                      // DF507
    w.sq(18, e.cis, P2(-31));                              // DF508
    w.sq(32, e.i0, P2(-31) * SC);                          // DF509
    w.sq(18, e.crc, P2(-6));                               // DF510
    w.sq(32, e.omega, P2(-31) * SC);                       // DF511
    w.sq(24, e.omega_dot, P2(-43) * SC);                   // DF512
    w.sq(10, e.tgd, 1e-10);                                // DF513 TGD1, B1I
    delay5(e, w, 1e-10);                                   // DF514 TGD2
    w.u(1, e.health);                                      // DF515 SatH1
    return w.ok && w.pos == 511;
}

}  // namespace

uint16_t rtcmMessageType(const uint8_t* payload, size_t len)
{
    if (payload == nullptr || len < 2)
        return 0;
    return static_cast<uint16_t>(getbitu(payload, 0, 12));
}

int fullGpsWeek(int week_mod_1024, int near_gps_week)
{
    int w = week_mod_1024 + (near_gps_week - week_mod_1024 + 512) / 1024 * 1024;
    return w < 0 ? week_mod_1024 : w;
}

bool decodeEphemeris(const uint8_t* payload, size_t len, int near_gps_week, gps_eph_t& out)
{
    const uint16_t type = rtcmMessageType(payload, len);
    gps_eph_t e;
    std::memset(&e, 0, sizeof(e));
    bool ok = false;
    switch (type)
    {
        case 1019: ok = len * 8 >= 488 && decode1019(payload, near_gps_week, e); break;
        case 1046: ok = len * 8 >= 504 && decode1046(payload, e); break;
        case 1042: ok = len * 8 >= 511 && decode1042(payload, e); break;
        default: break;
    }
    if (!ok)
        return false;
    e.valid = 1;
    out = e;
    return true;
}

bool decodeBdsRates(const uint8_t* payload, size_t len, BdsRates& out)
{
    if (rtcmMessageType(payload, len) != kTrMessageNumber || len * 8 < 112 || getbitu(payload, 12, 4) != kTrBdsRates)
        return false;
    Reader r{payload, 16};
    BdsRates b;
    b.prn = static_cast<int>(r.u(6));
    if (b.prn <= 5 || b.prn >= 59)
        return false;                                      // GEO: as decode1042
    b.week = static_cast<int>(r.u(13)) + 1356;
    b.toe = r.u(17) * 8.0;
    b.iode = static_cast<int>(r.u(8));
    b.adot = r.s(25) * P2(-21);
    b.delta_n_dot = r.s(23) * P2(-57) * SC;
    if (len * 8 >= 128 && r.u(1) != 0)                     // the frame's second half (2026-12-21)
    {
        r.skip(3);
        b.has_tgd5 = true;
        b.tgd5 = r.s(12) * P2(-34);
    }
    out = b;
    return true;
}

size_t encodeEphemeris(const gps_eph_t& e, uint8_t* out, size_t cap)
{
    if (out == nullptr || !e.valid || e.prn < 1 || e.week <= 0)
        return 0;
    uint8_t buf[kEphemerisPayloadMax] = {};
    Writer w{buf, 0, true};
    bool ok = false;
    switch (e.sys)
    {
        case GNSS_SYS_GPS: ok = encode1019(e, w); break;
        case GNSS_SYS_GAL: ok = encode1046(e, w); break;
        case GNSS_SYS_BDS: ok = encode1042(e, w); break;
        default: break;                                    // GLONASS's 1020 has no decode here either
    }
    const size_t len = (w.pos + 7) / 8;
    if (!ok || len > cap)
        return 0;
    std::memcpy(out, buf, len);
    return len;
}

}  // namespace gnss_raw
