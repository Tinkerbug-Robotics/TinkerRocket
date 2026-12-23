// px_synth_log.cpp -- a synthetic PX1105R session, as a flight computer's OC log holds its sensors: the input of
// the end-to-end test of the PX1105R's ephemerides in the pad context
// (tests/unit/test_px1105r_pad_eph_replay.py).
//
//   px_synth_log --out session.bin [--truth truth.txt]
//
// It writes the sensor records of a whole session, power-on to 8 s after ignition, in the OC log's framing
// ([AA 55 AA 55] type length payload CRC-16):
//   ISM6HG256_MSG   1 kHz   the IMU of a rocket standing nose-up, then flying straight up
//   NON_SENSOR_MSG  500 Hz  the flight loop's state (PRELAUNCH, INFLIGHT from 54 ms after ignition) and its EKF
//                           tick count
//   BMP585_MSG      500 Hz  the barometer, the standard atmosphere's pressure at the rocket's height
//   SNAPSHOT_MSG    10 Hz   in flight, the flight loop's snapshot: only the ground pressure it froze matters here
//   GNSS_RTCM_MSG           the receiver's SkyTraq frames as the flight loop logs them: an 0xE5 and an 0xDF each
//                           50 ms, and in the session's first seconds the navigation subframes of the satellites
//                           in view
// It writes none of the raw-GNSS filter's records (RAW_GNSS_EKF_MSG ... PAD_CONTEXT_MSG): those are what
// raw_replay --records-out gives when it runs the firmware's filter over this session, as the flight computer
// would have.
//
// Nothing in it is a recording, and no place in it is a real one. The navigation subframes are the fixture's
// (tests_cpp/fixtures/skytraq_nav_frames.h: broadcast messages of 2026-09-26, the same for every receiver that
// day). Everything else is computed here for a made-up pad at 30 N, 40 W, 50 m (the mid-Atlantic point
// tests_cpp/fixtures/skytraq_frames.h gives its fixes) at the fixture's time:
//   - each satellite is placed by its ephemeris as SkyTraqNav decodes it from those subframes (the driver's own
//     decoder), and its pseudorange is the range the filter's own geometry gives (the Earth's turn over the travel
//     time, RawGnssEKFGeometry.h) plus the receiver's clock, less the satellite's (gps_sat_pos: with relativity
//     and the group delay), plus the delays the firmware takes off again (gnss/atmo.h: Klobuchar with no broadcast
//     parameters, which is why the fixture's ionosphere page is left out, and Saastamoinen);
//   - its Doppler is the carrier's change over the 50 ms before the epoch, unrounded, as the standard receiver
//     image sends it (Px1105rRawEpoch.h; the receiver profile's rr_lag_s);
//   - the receiver's clock runs free, 45 km ahead of GPS time and drifting -90 m/s, and each epoch is sampled on a
//     whole 50 ms of it; the 0xDF that follows states GPS time, the true position and velocity and that clock;
//   - each 0xE5's first byte arrives at its epoch's instant on the MCU's clock (the profile's epoch_latency_s is
//     0, and so is this receiver's delay), the frames back to back at 921600 baud, each stamped at its last byte;
//   - the IMU reads normal gravity (WGS84, the filter's) along the nose on the pad, 40 m/s^2 more for a 2 s burn,
//     then nothing: a coast with no drag. Its sensor axes sit -45 deg about the board's z, as the Mantis's;
//   - the barometer reads the pressure whose height above the pad's, by the flight loop's own formula, is the
//     rocket's.
// So the filter that reads this log sees a consistent flight, and its residuals are the quantization of the
// records, not a model error.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include <RocketComputerTypes.h>

#include "SkyTraqBinary.h"
#include "SkyTraqNav.h"
#include "fixtures/skytraq_nav_frames.h"
#include "gnss/atmo.h"
#include "gnss/eph.h"
#include "gnss/types.h"

namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kD2R = kPi / 180.0;
constexpr double kOmegaE = 7.2921151467e-5;     // rad/s: the filter's Sagnac turn (RawGnssEKFGeometry.h)
constexpr double kFreqB1iHz = 1561.098e6;       // BeiDou B1I (Px1105rRawEpoch.h)

// ---- the made-up pad
constexpr double kLatDeg = 30.0, kLonDeg = -40.0, kHgtM = 50.0;

// ---- the session
constexpr int     kWeek = skytraq_nav_fixture::kWeek;   // the fixture's GPS week (2437)
constexpr double  kTow0 = 569400.0;       // GPS time of week at the session's start, s: inside the fixture's capture
constexpr double  kIgnitionS = 30.0;      // ignition, s into the session
constexpr double  kEndS = 38.0;           // the log's end: before apogee
constexpr double  kBurnS = 2.0;
constexpr double  kBurnAcc = 40.0;        // m/s^2 up, net of gravity
constexpr double  kDetectS = 0.054;       // the flight loop's launch detection after ignition (54 ms on the
                                          //   2026-12-13 Journey 75 flight's log)
constexpr int64_t kMcu0Us = 5000000;      // the MCU's clock at the session's start
constexpr double  kImuHz = 1000.0, kStateHz = 500.0, kBaroHz = 500.0, kSnapshotHz = 10.0;
constexpr double  kGroundPa = 100725.0;   // the pad's pressure: the standard atmosphere's near 50 m

// ---- the receiver
constexpr double kClkBias0M = 45000.0;    // its clock ahead of GPS time at the start, m
constexpr double kClkDriftMps = -90.0;    // and its rate
constexpr int    kEpochMs = 50;
constexpr double kElMinDeg = 5.0;         // its own elevation mask
constexpr uint8_t kCn0 = 45;              // dB-Hz, every signal
constexpr uint8_t kLockInd = 10;          // locked at least 51.2 s (skytraq::lockTimeMinMs)
constexpr double kByteUs = 1.0e7 / 921600.0;   // 8N1 at the driver's baud
constexpr int    kNavPerEpoch = 2;        // navigation frames behind each epoch's 0xDF until all are sent

// ---- the IMU's scales (the flight computer's ranges: +/-16 g, +/-256 g; plot_flight_data_mini.ism6_scales)
constexpr double kG = 9.80665;
constexpr double kAccLoLsb = 16.0 * 1000.0 / 32768.0 * 1.0e-3 * kG;     // m/s^2 a count
constexpr double kAccHiLsb = 256.0 * 1000.0 / 32768.0 * 1.0e-3 * kG;
constexpr double kImuRotZDeg = -45.0;     // the sensor's axes about the board's z (ISM6_ROT_Z_DEG)

// WGS84 normal gravity at the pad (TR_RawGnssEKF.cpp gravityNed): Somigliana and the height term
double normalGravity(double lat, double h)
{
    const double kRe = 6378137.0, kE2 = 0.0066943799901, kGammaE = 9.7803253359, kSomK = 0.00193185265241,
                 kFlat = 1.0 / 298.257223563, kGravM = 0.00344978650684;
    const double s2 = std::sin(lat) * std::sin(lat);
    const double g0 = kGammaE * (1.0 + kSomK * s2) / std::sqrt(1.0 - kE2 * s2);
    const double c1 = 2.0 / kRe * (1.0 + kFlat + kGravM - 2.0 * kFlat * s2);
    return g0 * (1.0 - c1 * h + 3.0 / (kRe * kRe) * h * h);
}

// ---- the flight: straight up the pad's vertical. s: seconds into the session (the MCU's clock and GPS time run
// at the same rate here)
struct Truth
{
    double h = 0.0, v = 0.0;   // above the pad, m; up, m/s
    double f = 0.0;            // the specific force along the nose, m/s^2
};

Truth truthAt(double s, double g)
{
    Truth t;
    t.f = g;
    if (s < kIgnitionS)
        return t;
    double dt = s - kIgnitionS;
    if (dt < kBurnS)
    {
        t.h = 0.5 * kBurnAcc * dt * dt;
        t.v = kBurnAcc * dt;
        t.f = g + kBurnAcc;
        return t;
    }
    const double vb = kBurnAcc * kBurnS, hb = 0.5 * kBurnAcc * kBurnS * kBurnS;
    dt -= kBurnS;
    t.h = hb + vb * dt - 0.5 * g * dt * dt;
    t.v = vb - g * dt;
    t.f = 0.0;   // free fall: no thrust, no drag
    return t;
}

struct Pad
{
    double lat = kLatDeg * kD2R, lon = kLonDeg * kD2R, hgt = kHgtM;
    double up[3] = {};
    double g = 0.0;
    Pad()
    {
        up[0] = std::cos(lat) * std::cos(lon);
        up[1] = std::cos(lat) * std::sin(lon);
        up[2] = std::sin(lat);
        g = normalGravity(lat, hgt);
    }
    void ecef(double s, double r[3], double v[3]) const
    {
        const Truth t = truthAt(s, g);
        geo_to_ecef(lat, lon, hgt + t.h, r);
        if (v != nullptr)
            for (int k = 0; k < 3; ++k)
                v[k] = up[k] * t.v;
    }
};

// the receiver's clock ahead of GPS time, m
double clockBiasM(double s) { return kClkBias0M + kClkDriftMps * s; }

// ---- the satellites: the fixture's, as the driver's own decoder reads their subframes
struct Sat
{
    gps_eph_t e{};
    uint8_t   gnss = 0;      // the 0xE5's GNSS type
    double    freq = GNSS_FREQ_L1_HZ;
};

std::vector<uint8_t> unhex(const char* s)
{
    std::vector<uint8_t> out;
    for (size_t i = 0; s[i] != 0 && s[i + 1] != 0; i += 2)
    {
        const char b[3] = {s[i], s[i + 1], 0};
        out.push_back(static_cast<uint8_t>(std::strtoul(b, nullptr, 16)));
    }
    return out;
}

// What a receiver at the session's instant s measures to a satellite: its pseudorange and its carrier's range, m
// (the same but for the ionosphere's sign), and the satellite's elevation there.
struct Obs
{
    double pr = 0.0, phase = 0.0, el = 0.0;
};

Obs observe(const Pad& pad, const Sat& sat, double s)
{
    double r[3];
    pad.ecef(s, r, nullptr);
    const double to_sys = sat.e.sys == GNSS_SYS_BDS ? BDT_MINUS_GPST : 0.0;   // each ephemeris in its system's time
    const double t_rx = kTow0 + s;                                             // GPS time of week at reception
    double tau = 0.075, rs[3] = {}, dts = 0.0, rho = 0.0;
    for (int it = 0; it < 8; ++it)
    {
        gps_sat_pos(&sat.e, t_rx - tau + to_sys, rs, nullptr, &dts);
        // the Earth's turn over the travel time (the filter's lineOfSight)
        const double th = kOmegaE * tau;
        const double rr[3] = {std::cos(th) * rs[0] + std::sin(th) * rs[1], -std::sin(th) * rs[0] + std::cos(th) * rs[1],
                              rs[2]};
        rho = std::sqrt((rr[0] - r[0]) * (rr[0] - r[0]) + (rr[1] - r[1]) * (rr[1] - r[1]) +
                        (rr[2] - r[2]) * (rr[2] - r[2]));
        tau = rho / GNSS_C;
    }
    // the atmosphere as the measurement builder takes it off (RawMeasBuilder::next): from the satellite at its
    // transmit time, the receiver's place, and no broadcast ionosphere
    double lat = 0.0, lon = 0.0, hgt = 0.0, az = 0.0;
    ecef_to_geo(r, &lat, &lon, &hgt);
    const double d[3] = {rs[0] - r[0], rs[1] - r[1], rs[2] - r[2]};
    Obs o;
    gnss_az_el(lat, lon, d, &az, &o.el);
    if (o.el <= 0.0)
        return o;
    const gps_iono_t none{};
    const double fr = GNSS_FREQ_L1_HZ / sat.freq;
    const double iono = iono_klobuchar(&none, lat, lon, az, o.el, t_rx + clockBiasM(s) / GNSS_C) * fr * fr;
    const double trop = tropo_saastamoinen(lat, hgt, o.el);
    const double common = rho + clockBiasM(s) - GNSS_C * dts + trop;
    o.pr = common + iono;
    o.phase = common - iono;
    return o;
}

// ---- big-endian writers (the SkyTraq messages) and the OC log's framing
void putBe16(uint8_t* p, uint16_t v) { p[0] = static_cast<uint8_t>(v >> 8); p[1] = static_cast<uint8_t>(v); }
void putBe32(uint8_t* p, uint32_t v) { putBe16(p, static_cast<uint16_t>(v >> 16)); putBe16(p + 2, static_cast<uint16_t>(v)); }
void putBeF32(uint8_t* p, float f)
{
    uint32_t u;
    std::memcpy(&u, &f, 4);
    putBe32(p, u);
}
void putBeF64(uint8_t* p, double f)
{
    uint64_t u;
    std::memcpy(&u, &f, 8);
    putBe32(p, static_cast<uint32_t>(u >> 32));
    putBe32(p + 4, static_cast<uint32_t>(u));
}

// CRC-16, polynomial 0x8001, start 0, unreflected, over the type, the length and the payload (the OC log's)
uint16_t crc16(const uint8_t* p, size_t n)
{
    uint16_t c = 0;
    for (size_t i = 0; i < n; ++i)
    {
        c ^= static_cast<uint16_t>(p[i] << 8);
        for (int b = 0; b < 8; ++b)
            c = static_cast<uint16_t>((c & 0x8000) ? (c << 1) ^ 0x8001 : c << 1);
    }
    return c;
}

// CRC-32 (zlib's), the snapshot's own over its first 220 bytes
uint32_t crc32(const uint8_t* p, size_t n)
{
    uint32_t c = 0xFFFFFFFFu;
    for (size_t i = 0; i < n; ++i)
    {
        c ^= p[i];
        for (int b = 0; b < 8; ++b)
            c = (c & 1u) ? (c >> 1) ^ 0xEDB88320u : c >> 1;
    }
    return ~c;
}

// The pressure at h above the pad: the inverse of the flight loop's height from pressure,
// 44330 (1 - (p / p_ground)^(1 / 5.255))
double pressureAt(double h) { return kGroundPa * std::pow(1.0 - h / 44330.0, 5.255); }

struct Rec
{
    int64_t t_us = 0;
    int     order = 0;      // among records of one instant: the IMU, the state, then the receiver's frames
    std::vector<uint8_t> bytes;   // the whole framed record
};

Rec frameRec(int64_t t_us, int order, uint8_t type, const uint8_t* payload, size_t len)
{
    Rec r;
    r.t_us = t_us;
    r.order = order;
    r.bytes = {0xAA, 0x55, 0xAA, 0x55, type, static_cast<uint8_t>(len)};
    r.bytes.insert(r.bytes.end(), payload, payload + len);
    const uint16_t c = crc16(r.bytes.data() + 4, 2 + len);
    r.bytes.push_back(static_cast<uint8_t>(c >> 8));
    r.bytes.push_back(static_cast<uint8_t>(c));
    return r;
}

// One SkyTraq frame as the flight loop logs it (main.cpp: GNSS_RTCM_MSG, in parts of GNSS_RTCM_MAX_CHUNK), stamped
// when its last byte was parsed
void logFrame(std::vector<Rec>& out, int64_t end_us, const std::vector<uint8_t>& frame)
{
    const uint8_t parts = gnssRtcmParts(frame.size());
    for (uint8_t k = 0; k < parts; ++k)
    {
        const size_t off = static_cast<size_t>(k) * GNSS_RTCM_MAX_CHUNK;
        const size_t n = std::min(frame.size() - off, static_cast<size_t>(GNSS_RTCM_MAX_CHUNK));
        uint8_t rec[MAX_PAYLOAD];
        const GnssRtcmHeader hdr = {static_cast<uint32_t>(end_us), static_cast<uint8_t>((k << 4) | parts)};
        std::memcpy(rec, &hdr, sizeof(hdr));
        std::memcpy(rec + sizeof(hdr), frame.data() + off, n);
        out.push_back(frameRec(end_us, 2 + k, GNSS_RTCM_MSG, rec, sizeof(hdr) + n));
    }
}

std::vector<uint8_t> skytraqFrame(const std::vector<uint8_t>& body)
{
    std::vector<uint8_t> f(body.size() + 7);
    const size_t n = skytraq::buildFrame(body.data(), body.size(), f.data(), f.size());
    f.resize(n);
    return f;
}

int16_t counts(double v, double lsb)
{
    const double c = std::round(v / lsb);
    return static_cast<int16_t>(std::max(-32768.0, std::min(32767.0, c)));
}

}  // namespace

int main(int argc, char** argv)
{
    std::string out_path, truth_path;
    for (int i = 1; i < argc; ++i)
    {
        const std::string k = argv[i];
        if (k == "--out" && i + 1 < argc)
            out_path = argv[++i];
        else if (k == "--truth" && i + 1 < argc)
            truth_path = argv[++i];
        else
        {
            std::fprintf(stderr, "usage: px_synth_log --out session.bin [--truth truth.txt]\n");
            return 2;
        }
    }
    if (out_path.empty())
    {
        std::fprintf(stderr, "usage: px_synth_log --out session.bin [--truth truth.txt]\n");
        return 2;
    }
    const Pad pad;

    // ---- the fixture's satellites through the driver's decoder; those above the receiver's mask at the pad for
    // the whole session are the ones it tracks, and their frames the ones it sends
    std::vector<Sat> seen;
    std::vector<std::vector<uint8_t>> nav_frames;
    std::string seen_txt;
    size_t n_decoded = 0;
    {
        skytraq::NavAssembler nav;
        for (const skytraq_nav_fixture::Golden& g : skytraq_nav_fixture::kGoldens)
        {
            std::vector<std::vector<uint8_t>> frames;
            Sat s;
            bool done = false;
            for (int k = 0; k < g.n_frames; ++k)
            {
                const std::vector<uint8_t> body = unhex(g.frames[k]);
                frames.push_back(skytraqFrame(body));
                int8_t io[8];
                if (nav.add(body.data(), body.size(), kWeek, s.e, io) == skytraq::NavStatus::EPHEMERIS)
                    done = true;
            }
            if (!done)
            {
                std::fprintf(stderr, "px_synth_log: the fixture's %s did not decode\n", g.label);
                return 1;
            }
            n_decoded++;
            s.gnss = s.e.sys == GNSS_SYS_GPS ? skytraq::kGnssGps
                                             : (s.e.sys == GNSS_SYS_GAL ? skytraq::kGnssGal : skytraq::kGnssBds);
            s.freq = s.e.sys == GNSS_SYS_BDS ? kFreqB1iHz : GNSS_FREQ_L1_HZ;
            const double el0 = observe(pad, s, 0.0).el, el1 = observe(pad, s, kEndS).el;
            if (std::min(el0, el1) < kElMinDeg * kD2R)
                continue;
            seen.push_back(s);
            nav_frames.insert(nav_frames.end(), frames.begin(), frames.end());
            char b[48];
            std::snprintf(b, sizeof b, " %c%02d:%.0f", "GECJR"[s.e.sys < 5 ? s.e.sys : 0], s.e.prn, el0 / kD2R);
            seen_txt += b;
        }
    }

    std::vector<Rec> recs;

    // ---- the IMU, 1 kHz: the specific force along the nose (the board's +x), the sensor's axes turned about z
    {
        const double rot = kImuRotZDeg * kD2R;
        const double cx = std::cos(rot), sx = -std::sin(rot);   // board (f, 0, 0) on the sensor's x and y
        const int n = static_cast<int>(std::lround(kEndS * kImuHz));
        for (int i = 0; i < n; ++i)
        {
            const double s = i / kImuHz;
            const Truth t = truthAt(s, pad.g);
            ISM6HG256Data d{};
            d.time_us = static_cast<uint32_t>(kMcu0Us + std::llround(s * 1.0e6));
            d.acc_low_raw.x = counts(t.f * cx, kAccLoLsb);
            d.acc_low_raw.y = counts(t.f * sx, kAccLoLsb);
            d.acc_high_raw.x = counts(t.f * cx, kAccHiLsb);
            d.acc_high_raw.y = counts(t.f * sx, kAccHiLsb);
            recs.push_back(frameRec(d.time_us, 0, ISM6HG256_MSG, reinterpret_cast<const uint8_t*>(&d), sizeof d));
        }
    }

    // ---- the flight loop's state, 500 Hz: an EKF tick a record, in flight from its launch detection
    const int64_t t_inflight_us = kMcu0Us + std::llround((kIgnitionS + kDetectS) * 1.0e6);
    {
        const int n = static_cast<int>(std::lround(kEndS * kStateHz));
        for (int i = 0; i < n; ++i)
        {
            NonSensorData d{};
            d.time_us = static_cast<uint32_t>(kMcu0Us + 300 + std::llround(i * 1.0e6 / kStateHz));
            d.q0 = 10000;
            d.rocket_state = static_cast<int64_t>(d.time_us) >= t_inflight_us ? INFLIGHT : PRELAUNCH;
            d.ekf_ticks = static_cast<uint16_t>(i);
            recs.push_back(frameRec(d.time_us, 1, NON_SENSOR_MSG, reinterpret_cast<const uint8_t*>(&d), sizeof d));
        }
    }

    // ---- the barometer, 500 Hz
    {
        const int n = static_cast<int>(std::lround(kEndS * kBaroHz));
        for (int i = 0; i < n; ++i)
        {
            const double s = i / kBaroHz + 700.0e-6;
            BMP585Data d{};
            d.time_us = static_cast<uint32_t>(kMcu0Us + std::llround(s * 1.0e6));
            d.temp_q16 = 15 * 65536;
            d.press_q6 = static_cast<uint32_t>(std::lround(pressureAt(truthAt(s, pad.g).h) * 64.0));
            recs.push_back(frameRec(d.time_us, 1, BMP585_MSG, reinterpret_cast<const uint8_t*>(&d), sizeof d));
        }
    }

    // ---- the flight loop's snapshot, 10 Hz in flight: the ground pressure it froze at launch, the board's frame
    // (the rocket's own), and the pad. Its filter's state is left empty: nothing here restores from it.
    {
        const int n = static_cast<int>(std::floor((kEndS - kIgnitionS - kDetectS) * kSnapshotHz));
        for (int i = 1; i <= n; ++i)
        {
            FlightSnapshotData d{};
            d.magic = FlightSnapshotData::MAGIC;
            d.version = FlightSnapshotData::VERSION;
            d.rocket_state = INFLIGHT;
            d.flight_elapsed_ms = static_cast<uint32_t>(std::lround(i * 1000.0 / kSnapshotHz));
            d.ground_pressure_pa = static_cast<float>(kGroundPa);
            d.ref_lat_rad = pad.lat;
            d.ref_lon_rad = pad.lon;
            d.ref_alt_m = pad.hgt;
            d.ekf_quat[0] = 1.0f;
            d.ekf_t_prev_us = static_cast<uint32_t>(t_inflight_us + static_cast<int64_t>(d.flight_elapsed_ms) * 1000);
            d.b2r_q[0] = 10000;
            d.crc32 = crc32(reinterpret_cast<const uint8_t*>(&d), sizeof(d) - sizeof(d.crc32));
            recs.push_back(frameRec(d.ekf_t_prev_us, 1, SNAPSHOT_MSG, reinterpret_cast<const uint8_t*>(&d), sizeof d));
        }
    }

    // ---- the receiver: an 0xE5 and its 0xDF each 50 ms of its own clock, the navigation frames behind the first
    // ones
    int n_epochs = 0;
    size_t nav_next = 0;
    {
        const double lam_scale = GNSS_C;
        const int n = static_cast<int>(std::floor(kEndS * 1000.0 / kEpochMs));
        for (int k = 1; k < n; ++k)
        {
            // the receiver's clock reads a whole 50 ms: the session's instant then (its clock is ahead by the bias)
            const double rx_s = k * kEpochMs * 1.0e-3;
            const double s = (rx_s - kClkBias0M / GNSS_C) / (1.0 + kClkDriftMps / GNSS_C);
            const double s_prev = (rx_s - kEpochMs * 1.0e-3 - kClkBias0M / GNSS_C) / (1.0 + kClkDriftMps / GNSS_C);
            if (s_prev < 0.0 || s >= kEndS)
                continue;
            const uint32_t tow_ms = static_cast<uint32_t>(std::llround(kTow0 * 1000.0)) + static_cast<uint32_t>(k * kEpochMs);

            std::vector<uint8_t> e5(14 + 31 * seen.size(), 0);
            e5[0] = skytraq::MSG_EXT_RAW;
            e5[1] = 1;
            e5[2] = static_cast<uint8_t>(k);
            putBe16(&e5[3], static_cast<uint16_t>(kWeek));
            putBe32(&e5[5], tow_ms);
            putBe16(&e5[9], static_cast<uint16_t>(kEpochMs));
            e5[13] = static_cast<uint8_t>(seen.size());
            for (size_t j = 0; j < seen.size(); ++j)
            {
                const Sat& sat = seen[j];
                const Obs now = observe(pad, sat, s), before = observe(pad, sat, s_prev);
                const double lambda = lam_scale / sat.freq;
                uint8_t* c = &e5[14 + 31 * j];
                c[0] = sat.gnss;   // signal type 0: the L1 band's
                c[1] = static_cast<uint8_t>(sat.e.prn);
                c[2] = static_cast<uint8_t>(kLockInd << 4);
                c[3] = kCn0;
                putBeF64(&c[4], now.pr);
                putBeF64(&c[12], now.phase / lambda);
                // the carrier's change over the epoch before, as a Doppler: a growing range reads negative
                putBeF32(&c[20], static_cast<float>(-(now.phase - before.phase) / (kEpochMs * 1.0e-3) / lambda));
                putBe16(&c[27], skytraq::kIndPr | skytraq::kIndDoppler | skytraq::kIndCarrier);
            }

            double r[3], v[3];
            pad.ecef(s, r, v);
            std::vector<uint8_t> df(81, 0);
            df[0] = skytraq::MSG_RCV_STATE;
            df[1] = static_cast<uint8_t>(k);
            df[2] = skytraq::kNavFix3d;
            putBe16(&df[3], static_cast<uint16_t>(kWeek));
            putBeF64(&df[5], kTow0 + s);   // GPS time: the receiver's less its bias
            for (int i = 0; i < 3; ++i)
            {
                putBeF64(&df[13 + 8 * i], r[i]);
                putBeF32(&df[37 + 4 * i], static_cast<float>(v[i]));
            }
            putBeF64(&df[49], clockBiasM(s));
            putBeF32(&df[57], static_cast<float>(kClkDriftMps));
            for (int i = 0; i < 5; ++i)
                putBeF32(&df[61 + 4 * i], 1.0f);

            // on the wire: the 0xE5's first byte at the epoch's instant, the rest back to back
            double end_us = static_cast<double>(kMcu0Us) + s * 1.0e6;
            std::vector<std::vector<uint8_t>> burst = {skytraqFrame(e5), skytraqFrame(df)};
            for (int j = 0; j < kNavPerEpoch && nav_next < nav_frames.size(); ++j)
                burst.push_back(nav_frames[nav_next++]);
            for (const std::vector<uint8_t>& f : burst)
            {
                end_us += static_cast<double>(f.size()) * kByteUs;
                logFrame(recs, static_cast<int64_t>(std::llround(end_us)), f);
            }
            n_epochs++;
        }
    }

    std::stable_sort(recs.begin(), recs.end(), [](const Rec& a, const Rec& b) {
        return a.t_us != b.t_us ? a.t_us < b.t_us : a.order < b.order;
    });
    FILE* f = std::fopen(out_path.c_str(), "wb");
    if (!f)
    {
        std::fprintf(stderr, "cannot write %s\n", out_path.c_str());
        return 1;
    }
    size_t bytes = 0;
    for (const Rec& r : recs)
        bytes += std::fwrite(r.bytes.data(), 1, r.bytes.size(), f);
    std::fclose(f);

    // ---- what the test checks the replays against
    const Truth end = truthAt(kEndS, pad.g);
    if (!truth_path.empty())
    {
        FILE* t = std::fopen(truth_path.c_str(), "w");
        if (!t)
        {
            std::fprintf(stderr, "cannot write %s\n", truth_path.c_str());
            return 1;
        }
        std::fprintf(t, "pad_lat_deg %.9f\npad_lon_deg %.9f\npad_height_m %.3f\n", kLatDeg, kLonDeg, kHgtM);
        std::fprintf(t, "gps_week %d\ntow0_s %.3f\nmcu0_us %lld\n", kWeek, kTow0, static_cast<long long>(kMcu0Us));
        std::fprintf(t, "ignition_us %lld\ninflight_us %lld\nend_us %lld\n",
                     static_cast<long long>(kMcu0Us + std::llround(kIgnitionS * 1.0e6)),
                     static_cast<long long>(t_inflight_us),
                     static_cast<long long>(kMcu0Us + std::llround(kEndS * 1.0e6)));
        std::fprintf(t, "burn_s %.3f\nburn_acc_mps2 %.3f\ngravity_mps2 %.6f\nend_height_m %.3f\nend_climb_mps %.3f\n",
                     kBurnS, kBurnAcc, pad.g, end.h, end.v);
        std::fprintf(t, "satellites_decoded %zu\nsatellites_in_view %zu\nnav_frames %zu\nepochs %d\n", n_decoded,
                     seen.size(), nav_frames.size(), n_epochs);
        std::fprintf(t, "ground_pressure_pa %.1f\n", kGroundPa);
        std::fprintf(t, "in_view%s\n", seen_txt.c_str());
        std::fclose(t);
    }
    std::fprintf(stderr, "px_synth_log: %zu records, %zu bytes: %d epochs of %zu satellites in view of %zu decoded "
                         "(elevation, deg:%s), %zu navigation frames; ignition at %.3f s, in flight from %.3f s, "
                         "%.1f m up and climbing %.1f m/s at the end\n",
                 recs.size(), bytes, n_epochs, seen.size(), n_decoded, seen_txt.c_str(), nav_frames.size(),
                 (kMcu0Us + kIgnitionS * 1.0e6) * 1.0e-6, t_inflight_us * 1.0e-6, end.h, end.v);
    if (nav_next < nav_frames.size())
    {
        std::fprintf(stderr, "px_synth_log: %zu navigation frames never sent\n", nav_frames.size() - nav_next);
        return 1;
    }
    return 0;
}
