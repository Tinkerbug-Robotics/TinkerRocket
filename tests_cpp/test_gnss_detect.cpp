// Host tests for finding which GNSS receiver is on the J1 of a V9 or V10
// (TR_Sensor_Collector/gnss_detect.cpp): the u-blox SAM-M10Q carrier, a
// Septentrio mosaic-G5 or TinkerRocket's gnss-sdr-dev board, each in the
// states a boot finds it in, against a serial line simulated bit by bit. A
// receiver heard at the wrong baud then gives the host what a real UART
// gives it: the receiver's bytes cut up by start bits found at the wrong
// times.
//
// The mosaic's stream is recorded (fixtures/gnss_detect_sbf.h, from the
// 2026-10-15 spin-rig capture), and so is the gnss-sdr-dev board's
// (fixtures/sdr_rtcm_stream.h, its own recording of 2026-11-02). There is no
// recording of the u-blox on this bench, so its streams are built here to its
// protocol: NMEA once a second from the factory, NAV-PVT and NAV-SAT at 18 Hz
// once a flight computer has set it up, and a MON-VER reply to the probe's
// poll.
#include <gtest/gtest.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

#include "BoardIdentity.h"
#include "RocketComputerTypes.h"
#include "SkyTraqBinary.h"
#include "gnss_detect.h"
#include "fixtures/gnss_detect_sbf.h"
#include "fixtures/sdr_rtcm_stream.h"
#include "Rtcm3Msm.h"   // rtcm3::crc24q, for #1725's frames

using namespace gnss_detect;

namespace {

// ── The line ────────────────────────────────────────────────────────────

// One direction of J1's serial line. 8N1 frames, idle high: a start bit (0),
// eight data bits LSB first, a stop bit (1).
class Line
{
public:
    // Bytes onto the wire at `baud`, back to back, from t_s or the end of
    // whatever is still going out.
    void send(const uint8_t* d, size_t n, uint32_t baud, double t_s)
    {
        const double bit = 1.0 / static_cast<double>(baud);
        double t = std::max(t_s, busy_until_);
        for (size_t i = 0; i < n; i++)
        {
            frames_.push_back({t, bit, static_cast<uint16_t>((d[i] << 1) | 0x200)});
            t += 10.0 * bit;
        }
        busy_until_ = t;
    }
    void send(const std::vector<uint8_t>& v, uint32_t baud, double t_s) { send(v.data(), v.size(), baud, t_s); }
    void send(const std::string& s, uint32_t baud, double t_s)
    {
        send(reinterpret_cast<const uint8_t*>(s.data()), s.size(), baud, t_s);
    }

    int level(double t) const
    {
        const size_t i = firstEndingAfter(t);
        if (i >= frames_.size() || frames_[i].t0 > t) return 1;
        const Frame& f = frames_[i];
        const int k = static_cast<int>((t - f.t0) / f.bit);
        return (k >= 0 && k < 10) ? ((f.bits >> k) & 1) : 1;
    }

    // The first falling edge at or after t; infinity when none.
    double nextFall(double t) const
    {
        for (size_t i = firstEndingAfter(t); i < frames_.size(); i++)
        {
            const Frame& f = frames_[i];
            if (f.t0 >= t) return f.t0;   // a start bit, after a stop bit or idle
            for (int k = 1; k < 10; k++)
            {
                const double edge = f.t0 + k * f.bit;
                if (edge < t) continue;
                if (((f.bits >> (k - 1)) & 1) == 1 && ((f.bits >> k) & 1) == 0) return edge;
            }
        }
        return std::numeric_limits<double>::infinity();
    }

private:
    struct Frame
    {
        double   t0;
        double   bit;
        uint16_t bits;
    };
    std::vector<Frame> frames_;
    double busy_until_ = 0.0;

    size_t firstEndingAfter(double t) const
    {
        size_t lo = 0, hi = frames_.size();
        while (lo < hi)
        {
            const size_t mid = (lo + hi) / 2;
            if (frames_[mid].t0 + 10.0 * frames_[mid].bit <= t)
                lo = mid + 1;
            else
                hi = mid;
        }
        return lo;
    }
};

// A UART listening to a Line at its own baud: a falling edge starts a byte if
// the line is still low half a bit later, each bit is sampled mid-bit, and a
// byte whose stop bit reads low is delivered all the same (a framing error),
// as the ESP32's UART delivers it.
class UartRx
{
public:
    void listen(uint32_t baud, double from_s)
    {
        baud_ = baud;
        search_ = from_s;
    }

    void pump(const Line& line, double now_s, std::vector<uint8_t>& out)
    {
        if (baud_ == 0) return;
        const double bit = 1.0 / static_cast<double>(baud_);
        for (;;)
        {
            const double ts = line.nextFall(search_);
            if (!(ts + 9.5 * bit <= now_s)) return;
            if (line.level(ts + 0.5 * bit) != 0)
            {
                search_ = ts + 0.5 * bit;   // a glitch, not a start bit
                continue;
            }
            uint8_t b = 0;
            for (int i = 0; i < 8; i++) b = static_cast<uint8_t>(b | (line.level(ts + (1.5 + i) * bit) << i));
            out.push_back(b);
            search_ = ts + 9.5 * bit;
        }
    }

private:
    uint32_t baud_ = 0;
    double   search_ = 0.0;
};

// ── The u-blox's messages ───────────────────────────────────────────────

std::vector<uint8_t> ubx(uint8_t cls, uint8_t id, const std::vector<uint8_t>& payload)
{
    std::vector<uint8_t> f = {0xB5, 0x62, cls, id, static_cast<uint8_t>(payload.size() & 0xFF),
                              static_cast<uint8_t>(payload.size() >> 8)};
    f.insert(f.end(), payload.begin(), payload.end());
    uint8_t a = 0, b = 0;
    for (size_t i = 2; i < f.size(); i++)
    {
        a = static_cast<uint8_t>(a + f[i]);
        b = static_cast<uint8_t>(b + a);
    }
    f.push_back(a);
    f.push_back(b);
    return f;
}

std::string nmea(const std::string& body)
{
    uint8_t sum = 0;
    for (char c : body) sum = static_cast<uint8_t>(sum ^ static_cast<uint8_t>(c));
    char tail[8];
    std::snprintf(tail, sizeof(tail), "*%02X\r\n", sum);
    return "$" + body + tail;
}

std::vector<uint8_t> field(const char* s, size_t width)
{
    std::vector<uint8_t> v(width, 0);
    std::memcpy(v.data(), s, std::min(width, std::strlen(s)));
    return v;
}

// MON-VER as a SAM-M10Q answers it: software and hardware versions, then
// the 30-byte extension strings.
std::vector<uint8_t> monVerReply()
{
    std::vector<uint8_t> p;
    for (const auto& part : {field("ROM SPG 5.10 (7b202e)", 30), field("000A0000", 10),
                             field("FWVER=SPG 5.10", 30), field("PROTVER=34.10", 30),
                             field("MOD=SAM-M10Q", 30), field("GPS;GLO;GAL;BDS", 30),
                             field("SBAS;QZSS", 30)})
    {
        p.insert(p.end(), part.begin(), part.end());
    }
    return ubx(0x0A, 0x04, p);
}

std::vector<uint8_t> navPvt(uint32_t itow_ms)
{
    std::vector<uint8_t> p(92, 0);
    std::memcpy(p.data(), &itow_ms, 4);
    p[20] = 3;      // fixType 3D
    p[23] = 14;     // numSV
    return ubx(0x01, 0x07, p);
}

std::vector<uint8_t> navSat(uint32_t itow_ms, uint8_t n)
{
    std::vector<uint8_t> p(8 + 12 * n, 0);
    std::memcpy(p.data(), &itow_ms, 4);
    p[4] = 1;
    p[5] = n;
    for (uint8_t i = 0; i < n; i++)
    {
        p[8 + 12 * i + 1] = static_cast<uint8_t>(i + 1);   // svId
        p[8 + 12 * i + 2] = 38;                             // C/N0
    }
    return ubx(0x01, 0x35, p);
}

// A factory SAM-M10Q's once-a-second NMEA, no fix yet.
std::string ubloxNmeaSecond()
{
    return nmea("GNRMC,,V,,,,,,,,,,N,V") + nmea("GNVTG,,,,,,,,,N") +
           nmea("GNGGA,,,,,,0,00,99.99,,,,,,") + nmea("GNGSA,A,1,,,,,,,,,,,,,99.99,99.99,99.99,1") +
           nmea("GNGSA,A,1,,,,,,,,,,,,,99.99,99.99,99.99,3") + nmea("GPGSV,1,1,03,05,,,31,13,,,28,15,,,24,1") +
           nmea("GLGSV,1,1,00,1") + nmea("GAGSV,1,1,00,7") + nmea("GBGSV,1,1,00,1") +
           nmea("GNGLL,,,,,,V,N");
}

// ── The receivers ───────────────────────────────────────────────────────

double secs(uint32_t ms) { return static_cast<double>(ms) / 1000.0; }

struct Receiver
{
    virtual ~Receiver() = default;
    // Let 1 ms pass: hear what the host sent, answer, stream.
    virtual void tick(uint32_t now_ms, const Line& from_host, Line& to_host) = 0;
};

struct FakeUblox : Receiver
{
    uint32_t baud = 38400;
    uint32_t boots_at_ms = 0;
    bool     set_up = false;   // UBX at 18 Hz, as a flight computer leaves it; else factory NMEA at 1 Hz
    int      polls = 0;        // MON-VER polls it answered
    int      other_ubx = 0;    // UBX frames it would act on
    int      nmea_in = 0;      // NMEA sentences it would act on ($PUBX,41 sets its baud)

    void tick(uint32_t now_ms, const Line& from_host, Line& to_host) override
    {
        if (now_ms < boots_at_ms) return;
        const double t = secs(now_ms);
        if (!up_)
        {
            up_ = true;
            rx_.listen(baud, t);
            next_ms_ = now_ms + 300;   // the first output a little after it boots
        }
        std::vector<uint8_t> heard;
        rx_.pump(from_host, t, heard);
        for (uint8_t b : heard)
        {
            if (scan_.step(b))
            {
                if (scan_.lastClass() == 0x0A && scan_.lastId() == 0x04 && scan_.lastLength() == 0)
                {
                    polls++;
                    to_host.send(monVerReply(), baud, t + 0.005);
                }
                else
                {
                    other_ubx++;
                }
            }
            if (b == '\r' || b == '\n')
            {
                if (isNmeaSentence(line_.c_str())) nmea_in++;
                line_.clear();
            }
            else if (b >= 0x20 && b <= 0x7E && line_.size() < 120)
            {
                line_ += static_cast<char>(b);
            }
        }
        if (now_ms >= next_ms_)
        {
            if (set_up)
            {
                to_host.send(navPvt(now_ms), baud, t);
                to_host.send(navSat(now_ms, 24), baud, t);
                next_ms_ += 56;   // 18 Hz
            }
            else
            {
                to_host.send(ubloxNmeaSecond(), baud, t);
                next_ms_ += 1000;
            }
        }
    }

private:
    bool        up_ = false;
    UartRx      rx_;
    UbxScanner  scan_;
    std::string line_;
    uint32_t    next_ms_ = 0;
};

struct FakeMosaic : Receiver
{
    uint32_t baud = kMosaicTargetBaud;
    uint32_t boots_at_ms = 0;
    bool     set_up = true;   // streams the set of blocks saved into it; else silent until spoken to
    int      prompts = 0;     // empty commands it answered with its prompt
    std::vector<std::string> commands;   // anything else it took for a command

    void tick(uint32_t now_ms, const Line& from_host, Line& to_host) override
    {
        if (now_ms < boots_at_ms) return;
        const double t = secs(now_ms);
        if (!up_)
        {
            up_ = true;
            rx_.listen(baud, t);
            next_epoch_ms_ = now_ms;
            next_second_ms_ = now_ms;
        }
        std::vector<uint8_t> heard;
        rx_.pump(from_host, t, heard);
        for (uint8_t b : heard)
        {
            if (b == '\r')
            {
                if (cmd_.empty())
                {
                    prompts++;
                    to_host.send(std::string("\r\nCOM1>"), baud, t + 0.002);
                }
                else
                {
                    commands.push_back(cmd_);
                    to_host.send("$R? " + cmd_ + ": Invalid command!\r\n\r\nCOM1>", baud, t + 0.002);
                }
                cmd_.clear();
            }
            else if (b >= 0x20 && b <= 0x7E && cmd_.size() < 200)
            {
                cmd_ += static_cast<char>(b);
            }
        }
        if (!set_up) return;
        if (now_ms >= next_epoch_ms_)
        {
            to_host.send(kMosaicEpoch, sizeof(kMosaicEpoch), baud, t);
            next_epoch_ms_ += 50;
        }
        if (now_ms >= next_second_ms_)
        {
            to_host.send(kMosaicSecond, sizeof(kMosaicSecond), baud, t);
            next_second_ms_ += 1000;
        }
    }

private:
    bool        up_ = false;
    UartRx      rx_;
    std::string cmd_;
    uint32_t    next_epoch_ms_ = 0;
    uint32_t    next_second_ms_ = 0;
};

// The gnss-sdr-dev board: silent until its first fix, then its recorded
// stream at 100 Hz (each epoch's four frames every 10 ms, a fix and its
// ephemerides every 100 ms). It takes no commands; what it hears is counted.
struct FakeSdr : Receiver
{
    uint32_t streams_from_ms = 0;   // its first fix
    uint32_t every_ms = 10;         // its epochs' spacing (1000: a status a second, before its first fix)
    size_t   heard = 0;             // bytes the host sent it, read at its 2 Mbaud

    void tick(uint32_t now_ms, const Line& from_host, Line& to_host) override
    {
        const double t = secs(now_ms);
        if (!up_)
        {
            up_ = true;
            rx_.listen(sdr_rtcm::kBaud, t);
        }
        std::vector<uint8_t> got;
        rx_.pump(from_host, t, got);
        heard += got.size();
        if (now_ms < streams_from_ms || now_ms < next_ms_) return;
        const size_t epoch_bytes = (sizeof(kSdrStream) - kSdrStreamEpochsOffset) / kSdrStreamEpochs;
        if (k_ == 0) to_host.send(kSdrStream, kSdrStreamEpochsOffset, sdr_rtcm::kBaud, t);
        to_host.send(kSdrStream + kSdrStreamEpochsOffset + k_ * epoch_bytes, epoch_bytes, sdr_rtcm::kBaud, t);
        k_ = (k_ + 1) % kSdrStreamEpochs;
        next_ms_ = now_ms + every_ms;
    }

private:
    bool     up_ = false;
    UartRx   rx_;
    size_t   k_ = 0;
    uint32_t next_ms_ = 0;
};

// ── Running a detection ─────────────────────────────────────────────────

struct Result
{
    uint8_t  found = GNSS_TYPE_NONE;
    Proof    proof = Proof::NONE;
    uint32_t baud = 0;
    uint32_t ms = 0;        // start to verdict, by the detector's clock
    uint32_t probes = 0;
    bool     done = false;
    size_t   heard = 0;     // bytes the host's UART delivered, all probes
};

// The receiver runs from t = 0; the detector starts at start_ms (a boot
// reaches its GNSS bring-up some seconds after power-up).
Result detect(Receiver* rx, const Plan& plan, uint32_t start_ms = 4000, uint32_t limit_ms = 60000)
{
    Detector d;
    Line to_rx, to_host;
    UartRx host;
    uint32_t host_baud = 0;
    bool started = false;
    size_t heard = 0;
    for (uint32_t now = 0; now < start_ms + limit_ms; now++)
    {
        const double t = secs(now);
        if (rx != nullptr) rx->tick(now, to_rx, to_host);
        if (now < start_ms) continue;
        if (!started)
        {
            d.start(plan, now);
            started = true;
        }
        std::vector<uint8_t> got;
        host.pump(to_host, t, got);
        heard += got.size();
        if (!got.empty()) d.feed(got.data(), got.size(), now);
        for (;;)
        {
            const Action a = d.poll(now);
            if (a.kind == Action::NONE) break;
            if (a.kind == Action::SET_BAUD)
            {
                host_baud = a.baud;
                host.listen(a.baud, t);   // what the UART held is dropped with the old baud
            }
            else
            {
                to_rx.send(a.data, a.len, host_baud, t);
            }
        }
        if (d.done()) break;
    }
    return {d.found(), d.proof(), d.foundBaud(), d.elapsedMs(), d.probesRun(), d.done(), heard};
}

}  // namespace

// ── The simulated line itself ───────────────────────────────────────────

std::vector<uint8_t> overTheLine(const std::vector<uint8_t>& sent, uint32_t tx_baud, uint32_t rx_baud)
{
    Line line;
    line.send(sent, tx_baud, 0.001);
    UartRx rx;
    rx.listen(rx_baud, 0.0);
    std::vector<uint8_t> got;
    rx.pump(line, 10.0, got);
    return got;
}

TEST(GnssDetectLine, TheSameBaudGivesTheBytesBack)
{
    const std::vector<uint8_t> epoch(kMosaicEpoch, kMosaicEpoch + sizeof(kMosaicEpoch));
    for (uint32_t b : {9600u, 38400u, 115200u, 460800u, 2000000u}) EXPECT_EQ(overTheLine(epoch, b, b), epoch) << b;
    const std::vector<uint8_t> pvt = navPvt(123456);
    EXPECT_EQ(overTheLine(pvt, 460800, 460800), pvt);
}

TEST(GnssDetectLine, AnotherBaudGivesNoise)
{
    const std::vector<uint8_t> epoch(kMosaicEpoch, kMosaicEpoch + sizeof(kMosaicEpoch));
    for (uint32_t b : {9600u, 38400u, 115200u, 460800u})
    {
        const std::vector<uint8_t> got = overTheLine(epoch, 2000000, b);
        EXPECT_FALSE(got.empty()) << b;
        EXPECT_NE(got, epoch) << b;
    }
    // A slow stream heard fast: long runs of one level, framing errors.
    const std::string s = ubloxNmeaSecond();
    const std::vector<uint8_t> nm(s.begin(), s.end());
    const std::vector<uint8_t> got = overTheLine(nm, 9600, 2000000);
    EXPECT_FALSE(got.empty());
    EXPECT_NE(got, nm);
    // A fast stream heard slow delivers fewer bytes than were sent, never more
    // than the slow baud can carry.
    const std::vector<uint8_t> slow = overTheLine(epoch, 2000000, 9600);
    EXPECT_LE(slow.size(), static_cast<size_t>(sizeof(kMosaicEpoch) * 10 / 2000000.0 * 9600 / 10 + 2));
}

// ── The receivers as a boot finds them ──────────────────────────────────

TEST(GnssDetect, FactoryUbloxAt38400)
{
    FakeUblox u;
    u.baud = 38400;
    const Result r = detect(&u, planFor(GNSS_TYPE_NONE, 0, false));
    EXPECT_EQ(r.found, GNSS_TYPE_UBLOX);
    EXPECT_EQ(r.proof, Proof::UBX_FRAME);
    EXPECT_EQ(r.baud, 38400u);
    EXPECT_LT(r.ms, 400u);   // the first probe: no hint, so 38400 leads
    EXPECT_EQ(u.polls, 1);
}

TEST(GnssDetect, FactoryUbloxAt9600WithItsHint)
{
    FakeUblox u;
    u.baud = 9600;
    const Result r = detect(&u, planFor(GNSS_TYPE_UBLOX, 9600, false));
    EXPECT_EQ(r.found, GNSS_TYPE_UBLOX);
    EXPECT_EQ(r.baud, 9600u);
    EXPECT_EQ(r.probes, 1u);   // where its driver found it last time
    EXPECT_LT(r.ms, ubloxListenMs(9600));
}

TEST(GnssDetect, SetUpUbloxAt460800AfterASoftwareReset)
{
    FakeUblox u;
    u.baud = 460800;
    u.set_up = true;
    const Result r = detect(&u, planFor(GNSS_TYPE_UBLOX, 9600, true));
    EXPECT_EQ(r.found, GNSS_TYPE_UBLOX);
    EXPECT_EQ(r.baud, 460800u);
    EXPECT_EQ(r.probes, 1u);
    EXPECT_LT(r.ms, 100u);
}

TEST(GnssDetect, SetUpUbloxOnABoardThatHadAMosaic)
{
    // The mosaic's probes come first and hear the u-blox's 460800 stream as
    // noise at 2 Mbaud and 115200: no mosaic proof in it.
    FakeUblox u;
    u.baud = 460800;
    u.set_up = true;
    const Result r = detect(&u, planFor(GNSS_TYPE_MOSAIC, 0, true));
    EXPECT_EQ(r.found, GNSS_TYPE_UBLOX);
    EXPECT_EQ(r.baud, 460800u);
    EXPECT_EQ(r.probes, 3u);
    EXPECT_EQ(u.other_ubx, 0);
    EXPECT_EQ(u.nmea_in, 0);
}

TEST(GnssDetect, FactoryUbloxOnABoardThatHadAMosaic)
{
    FakeUblox u;
    u.baud = 9600;
    const Result r = detect(&u, planFor(GNSS_TYPE_MOSAIC, 0, false));
    EXPECT_EQ(r.found, GNSS_TYPE_UBLOX);
    EXPECT_EQ(r.baud, 9600u);
}

TEST(GnssDetect, SetUpMosaicAt2MbaudWithItsHint)
{
    FakeMosaic m;
    const Result r = detect(&m, planFor(GNSS_TYPE_MOSAIC, 0, true));
    EXPECT_EQ(r.found, GNSS_TYPE_MOSAIC);
    EXPECT_EQ(r.baud, kMosaicTargetBaud);
    EXPECT_EQ(r.probes, 1u);
    EXPECT_LT(r.ms, 20u);   // the prompt, or the next block
}

TEST(GnssDetect, SetUpMosaicAt2MbaudWithNothingKnown)
{
    // The u-blox probes go first and hear 2 Mbaud SBF as noise at 460800,
    // 38400 and 9600: it never frames as UBX or NMEA.
    FakeMosaic m;
    const Result r = detect(&m, planFor(GNSS_TYPE_NONE, 0, true));
    EXPECT_EQ(r.found, GNSS_TYPE_MOSAIC);
    EXPECT_EQ(r.baud, kMosaicTargetBaud);
    EXPECT_EQ(r.probes, 4u);
    EXPECT_LT(r.ms, 1000u);
}

TEST(GnssDetect, SetUpMosaicIsFoundByItsBlocksAlone)
{
    // A port set to take no commands still streams: its blocks prove it.
    struct DeafMosaic : FakeMosaic
    {
        void tick(uint32_t now_ms, const Line& from_host, Line& to_host) override
        {
            Line nothing;
            FakeMosaic::tick(now_ms, nothing, to_host);
            (void)from_host;
        }
    } m;
    const Result r = detect(&m, planFor(GNSS_TYPE_MOSAIC, 0, true));
    EXPECT_EQ(r.found, GNSS_TYPE_MOSAIC);
    EXPECT_EQ(r.proof, Proof::SBF_BLOCK);
}

TEST(GnssDetect, FactoryMosaicAt115200)
{
    FakeMosaic m;
    m.baud = kMosaicFactoryBaud;
    m.set_up = false;
    const Result r = detect(&m, planFor(GNSS_TYPE_NONE, 0, false));
    EXPECT_EQ(r.found, GNSS_TYPE_MOSAIC);
    EXPECT_EQ(r.proof, Proof::PROMPT);
    EXPECT_EQ(r.baud, kMosaicFactoryBaud);
    EXPECT_GE(m.prompts, 1);
}

TEST(GnssDetect, MosaicStillBootingIsFoundOnceUp)
{
    FakeMosaic m;
    m.boots_at_ms = 7000;   // 3 s after the detection starts
    const Result r = detect(&m, planFor(GNSS_TYPE_NONE, 0, false));
    EXPECT_EQ(r.found, GNSS_TYPE_MOSAIC);
    EXPECT_GE(r.ms, 3000u);
    EXPECT_LT(r.ms, kBudgetNoneMs);
}

TEST(GnssDetect, MosaicBootingPastTheBudgetIsLeftToTheSecondLook)
{
    FakeMosaic m;
    m.boots_at_ms = 4000 + kBudgetNoneMs + 2000;
    const Result r = detect(&m, planFor(GNSS_TYPE_NONE, 0, false));
    EXPECT_TRUE(r.done);
    EXPECT_EQ(r.found, GNSS_TYPE_NONE);
    // ...and a minute later it answers the second look at once.
    FakeMosaic later;
    const Result r2 = detect(&later, secondLookPlan(), 10000);
    EXPECT_EQ(r2.found, GNSS_TYPE_MOSAIC);
    EXPECT_EQ(r2.proof, Proof::SBF_BLOCK);   // its blocks, heard by the board's probe at 2 Mbaud
    EXPECT_EQ(r2.probes, 1u);
}

TEST(GnssDetect, SilenceRunsOutTheBudget)
{
    const Result none = detect(nullptr, planFor(GNSS_TYPE_NONE, 0, false));
    EXPECT_TRUE(none.done);
    EXPECT_EQ(none.found, GNSS_TYPE_NONE);
    EXPECT_GE(none.ms, kBudgetNoneMs);
    EXPECT_LT(none.ms, kBudgetNoneMs + 1500);

    const Result ublox = detect(nullptr, planFor(GNSS_TYPE_UBLOX, 38400, false));
    EXPECT_TRUE(ublox.done);
    EXPECT_EQ(ublox.found, GNSS_TYPE_NONE);
    EXPECT_EQ(ublox.probes, 6u);   // once round: 38400, 9600, 460800, the board's 2M, the mosaic's 2M, 115200
    EXPECT_LT(ublox.ms, 1700u);

    const Result sdr = detect(nullptr, planFor(GNSS_TYPE_SDR, 0, false));
    EXPECT_TRUE(sdr.done);
    EXPECT_EQ(sdr.found, GNSS_TYPE_NONE);
    EXPECT_GE(sdr.ms, kBudgetSdrMs);
    EXPECT_LT(sdr.ms, kBudgetSdrMs + 1700);

    const Result mosaic = detect(nullptr, planFor(GNSS_TYPE_MOSAIC, 0, false), 4000, 40000);
    EXPECT_TRUE(mosaic.done);
    EXPECT_EQ(mosaic.found, GNSS_TYPE_NONE);
    EXPECT_GE(mosaic.ms, kBudgetMosaicMs);
    EXPECT_LT(mosaic.ms, kBudgetMosaicMs + 1500);
}

TEST(GnssDetect, NeitherProbeGivesTheOtherReceiverACommand)
{
    // Every probe, round and round for 30 s, at a set-up mosaic (whose own
    // probes it answers) and at a u-blox that answers only at 460800.
    FakeMosaic m;
    Plan p = planFor(GNSS_TYPE_UBLOX, 0, true);
    for (size_t i = 0; i < p.n; i++)
        if (p.probes[i].asks != GNSS_TYPE_UBLOX) p.probes[i].baud = 921600;   // never its baud
    p.budget_ms = 30000;
    const Result r = detect(&m, p, 4000, 40000);
    EXPECT_EQ(r.found, GNSS_TYPE_NONE);
    // Noise it took for commands is answered "$R?", but nothing it heard
    // starts like a command it knows, nor is the escape that reopens a port.
    const char* const kWords[] = {"set", "get", "exe", "lst", "sso", "sdio", "scs", "eccf",
                                  "spps", "srd", "sfn", "esoc", "lif", "SSSSSSSSSS"};
    for (const std::string& c : m.commands)
    {
        std::string lower;
        for (char ch : c) lower += static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
        for (const char* w : kWords)
        {
            std::string lw;
            for (const char* q = w; *q; q++) lw += static_cast<char>(std::tolower(static_cast<unsigned char>(*q)));
            EXPECT_NE(lower.compare(0, lw.size(), lw), 0) << "the mosaic heard \"" << c << "\"";
        }
    }

    FakeUblox u;
    u.baud = 460800;
    u.set_up = true;
    Plan q = planFor(GNSS_TYPE_MOSAIC, 0, true);
    q.n = 2;   // the mosaic's probes alone, at 2 Mbaud and 115200
    const Result r2 = detect(&u, q, 4000, 35000);
    EXPECT_EQ(r2.found, GNSS_TYPE_NONE);
    EXPECT_EQ(u.other_ubx, 0);
    EXPECT_EQ(u.nmea_in, 0);
}

TEST(GnssDetect, ASetUpMosaicHeardAtEveryUbloxBaudIsNeverAUblox)
{
    for (uint32_t baud : {9600u, 38400u, 57600u, 115200u, 230400u, 460800u})
    {
        FakeMosaic m;
        Plan p;
        p.probes[p.n++] = Probe{baud, GNSS_TYPE_UBLOX, 400};
        p.budget_ms = 10000;
        const Result r = detect(&m, p, 2000, 12000);
        EXPECT_NE(r.found, GNSS_TYPE_UBLOX) << "at " << baud;
        EXPECT_GT(r.heard, 100u) << "at " << baud;   // noise, not silence
    }
}

TEST(GnssDetect, AUbloxHeardAtTheMosaicsBaudsIsNeverAMosaic)
{
    for (uint32_t ublox_baud : {9600u, 38400u, 460800u})
    {
        for (bool set_up : {false, true})
        {
            FakeUblox u;
            u.baud = ublox_baud;
            u.set_up = set_up;
            Plan p = planFor(GNSS_TYPE_MOSAIC, 0, true);
            p.n = 2;   // 2 Mbaud and 115200 only
            p.budget_ms = 10000;
            const Result r = detect(&u, p, 2000, 12000);
            EXPECT_EQ(r.found, GNSS_TYPE_NONE) << ublox_baud << (set_up ? " set up" : " factory");
            EXPECT_GT(r.heard, 20u) << ublox_baud << (set_up ? " set up" : " factory");
        }
    }
}

// ── Pieces ──────────────────────────────────────────────────────────────

TEST(GnssDetectUbx, ChecksumAndSlicing)
{
    const std::vector<uint8_t> f = monVerReply();
    UbxScanner s;
    int frames = 0;
    for (uint8_t b : f) frames += s.step(b) ? 1 : 0;
    EXPECT_EQ(frames, 1);
    EXPECT_EQ(s.lastClass(), 0x0A);
    EXPECT_EQ(s.lastId(), 0x04);

    std::vector<uint8_t> bad = f;
    bad[20] ^= 0x01;
    UbxScanner s2;
    frames = 0;
    for (uint8_t b : bad) frames += s2.step(b) ? 1 : 0;
    EXPECT_EQ(frames, 0);

    // A frame right after a false sync is still found.
    std::vector<uint8_t> v = {0xB5, 0xB5, 0x62};
    v.insert(v.end(), f.begin() + 2, f.end());
    UbxScanner s3;
    frames = 0;
    for (uint8_t b : v) frames += s3.step(b) ? 1 : 0;
    EXPECT_EQ(frames, 1);

    // The probe's own poll is a valid frame.
    UbxScanner s4;
    frames = 0;
    for (uint8_t b : kUbxMonVerPoll) frames += s4.step(b) ? 1 : 0;
    EXPECT_EQ(frames, 1);
    EXPECT_EQ(s4.lastLength(), 0);
}

TEST(GnssDetectUbx, ImpossibleLengthIsAFalseSync)
{
    UbxScanner s;
    const uint8_t huge[] = {0xB5, 0x62, 0x01, 0x07, 0xFF, 0xFF};
    for (uint8_t b : huge) EXPECT_FALSE(s.step(b));
    int frames = 0;
    for (uint8_t b : navPvt(1000)) frames += s.step(b) ? 1 : 0;
    EXPECT_EQ(frames, 1);
}

TEST(GnssDetectNmea, Sentences)
{
    auto line = [](const std::string& s) { return s.substr(0, s.find('\r')); };
    EXPECT_TRUE(isNmeaSentence(line(nmea("GNRMC,,V,,,,,,,,,,N,V")).c_str()));
    EXPECT_TRUE(isNmeaSentence(line(nmea("PUBX,00,000000.00,0000.00000,N")).c_str()));
    EXPECT_TRUE(isNmeaSentence(line(nmea("GNTXT,01,01,02,u-blox AG - www.u-blox.com")).c_str()));
    std::string wrong = line(nmea("GNRMC,,V,,,,,,,,,,N,V"));
    wrong[wrong.size() - 1] = (wrong.back() == '0') ? '1' : '0';
    EXPECT_FALSE(isNmeaSentence(wrong.c_str()));
    EXPECT_FALSE(isNmeaSentence("$R: sdio, COM1, CMD, SBF"));
    EXPECT_FALSE(isNmeaSentence("COM1>"));
    EXPECT_FALSE(isNmeaSentence("$GP*00"));
    EXPECT_FALSE(isNmeaSentence(nullptr));
}

TEST(GnssDetectPlan, TheHintLeads)
{
    const Plan m = planFor(GNSS_TYPE_MOSAIC, 9600, false);
    ASSERT_GE(m.n, 2u);
    EXPECT_EQ(m.probes[0].asks, GNSS_TYPE_MOSAIC);
    EXPECT_EQ(m.probes[0].baud, kMosaicTargetBaud);
    EXPECT_EQ(m.probes[1].baud, kMosaicFactoryBaud);
    EXPECT_EQ(m.fallback, GNSS_TYPE_NONE);
    EXPECT_EQ(m.budget_ms, kBudgetMosaicMs);

    const Plan u = planFor(GNSS_TYPE_UBLOX, 9600, false);
    EXPECT_EQ(u.probes[0].asks, GNSS_TYPE_UBLOX);
    EXPECT_EQ(u.probes[0].baud, 9600u);   // where its driver found it last
    EXPECT_EQ(u.fallback, GNSS_TYPE_UBLOX);
    EXPECT_EQ(u.budget_ms, kBudgetUbloxMs);

    const Plan warm = planFor(GNSS_TYPE_UBLOX, 9600, true);
    EXPECT_EQ(warm.probes[0].baud, kUbloxRunBaud);   // a receiver that kept its power is still set up
    EXPECT_EQ(warm.probes[1].baud, 9600u);

    // Every receiver is asked at every baud its driver can find it at, once.
    for (const Plan& p : {m, u, warm, planFor(GNSS_TYPE_NONE, 0, false)})
    {
        for (uint32_t b : {kMosaicTargetBaud, kMosaicFactoryBaud})
        {
            int n = 0;
            for (size_t i = 0; i < p.n; i++) n += (p.probes[i].asks == GNSS_TYPE_MOSAIC && p.probes[i].baud == b);
            EXPECT_EQ(n, 1);
        }
        for (uint32_t b : {kUbloxRunBaud, 38400u, 9600u})
        {
            int n = 0;
            for (size_t i = 0; i < p.n; i++) n += (p.probes[i].asks == GNSS_TYPE_UBLOX && p.probes[i].baud == b);
            EXPECT_EQ(n, 1);
        }
    }

    // A remembered baud the u-blox driver would never use is ignored.
    const Plan odd = planFor(GNSS_TYPE_UBLOX, 12345, false);
    EXPECT_EQ(odd.probes[0].baud, 38400u);
}

// ── The boot's order of things ──────────────────────────────────────────

using Step = BringUp::Step;

TEST(GnssBringUp, TheProvenReceiverGetsItsDriver)
{
    BringUp b;
    b.start(GNSS_TYPE_MOSAIC, 0, true);
    EXPECT_EQ(b.step(), Step::DETECT);
    b.detected(GNSS_TYPE_MOSAIC);
    EXPECT_EQ(b.step(), Step::BEGIN_MOSAIC);
    EXPECT_EQ(b.mosaicTimeoutMs(), BringUp::kMosaicTimeoutMs);
    b.driverResult(true);
    EXPECT_EQ(b.step(), Step::DONE);
    EXPECT_EQ(b.active(), GNSS_TYPE_MOSAIC);
    EXPECT_FALSE(b.hintChanged());

    BringUp c;
    c.start(GNSS_TYPE_NONE, 0, false);
    c.detected(GNSS_TYPE_UBLOX);
    EXPECT_EQ(c.step(), Step::BEGIN_UBLOX);
    c.driverResult(true);
    EXPECT_EQ(c.active(), GNSS_TYPE_UBLOX);
    EXPECT_TRUE(c.hintChanged());
    EXPECT_EQ(c.hint(), GNSS_TYPE_UBLOX);
}

TEST(GnssBringUp, NothingProvenRunsTheUbloxDriverAsBefore)
{
    BringUp b;
    b.start(GNSS_TYPE_UBLOX, 9600, false);
    b.detected(GNSS_TYPE_NONE);
    EXPECT_EQ(b.step(), Step::BEGIN_UBLOX);
    b.driverResult(true);   // its own search found it (another baud, swapped wires)
    EXPECT_EQ(b.active(), GNSS_TYPE_UBLOX);
    EXPECT_FALSE(b.hintChanged());
    EXPECT_FALSE(b.secondLookRan());
}

TEST(GnssBringUp, AMosaicMissedWhileBootingIsFoundAfterTheUbloxDriver)
{
    BringUp b;
    b.start(GNSS_TYPE_UBLOX, 9600, false);
    b.detected(GNSS_TYPE_NONE);
    b.driverResult(false);   // the u-blox driver's 60 s
    EXPECT_EQ(b.step(), Step::SECOND_LOOK);
    EXPECT_EQ(b.plan().fallback, GNSS_TYPE_NONE);
    for (size_t i = 0; i < b.plan().n; i++) EXPECT_NE(b.plan().probes[i].asks, GNSS_TYPE_UBLOX);
    b.detected(GNSS_TYPE_MOSAIC);
    EXPECT_EQ(b.step(), Step::BEGIN_MOSAIC);
    EXPECT_EQ(b.mosaicTimeoutMs(), BringUp::kMosaicLateTimeoutMs);
    b.driverResult(true);
    EXPECT_EQ(b.active(), GNSS_TYPE_MOSAIC);
    EXPECT_TRUE(b.hintChanged());
    EXPECT_EQ(b.hint(), GNSS_TYPE_MOSAIC);
}

TEST(GnssBringUp, AProvenUbloxThatFailsIsNotFollowedByASecondLook)
{
    BringUp b;
    b.start(GNSS_TYPE_UBLOX, 0, false);
    b.detected(GNSS_TYPE_UBLOX);
    b.driverResult(false);
    EXPECT_EQ(b.step(), Step::DONE);
    EXPECT_EQ(b.active(), GNSS_TYPE_NONE);
    EXPECT_FALSE(b.secondLookRan());
}

TEST(GnssBringUp, AMosaicBoardThatAnswersNothingIsForgotten)
{
    BringUp b;
    b.start(GNSS_TYPE_MOSAIC, 0, false);
    b.detected(GNSS_TYPE_NONE);
    EXPECT_EQ(b.step(), Step::DONE);
    EXPECT_EQ(b.active(), GNSS_TYPE_NONE);
    EXPECT_TRUE(b.hintChanged());
    EXPECT_EQ(b.hint(), GNSS_TYPE_NONE);
}

TEST(GnssBringUp, DeadReceiverLeavesTheHintAlone)
{
    BringUp b;
    b.start(GNSS_TYPE_UBLOX, 9600, false);
    b.detected(GNSS_TYPE_NONE);
    b.driverResult(false);
    b.detected(GNSS_TYPE_NONE);
    EXPECT_EQ(b.step(), Step::DONE);
    EXPECT_EQ(b.active(), GNSS_TYPE_NONE);
    EXPECT_FALSE(b.hintChanged());
}

TEST(GnssBringUp, SwappedWiresGoStraightToTheUbloxDriver)
{
    // Its driver found it with RX and TX the other way round: the probes
    // would drive TX against the receiver's output and hear nothing.
    BringUp b;
    b.start(GNSS_TYPE_UBLOX, 9600, false, true);
    EXPECT_EQ(b.plan().n, 0u);
    Detector d;
    d.start(b.plan(), 0);
    EXPECT_TRUE(d.done());
    EXPECT_EQ(d.poll(0).kind, Action::NONE);   // nothing sent at all
    b.detected(d.found());
    EXPECT_EQ(b.step(), Step::BEGIN_UBLOX);
    b.driverResult(false);
    EXPECT_EQ(b.step(), Step::SECOND_LOOK);    // a mosaic moved onto it is still found

    // A first boot of the image on such a board: the same.
    BringUp c;
    c.start(GNSS_TYPE_NONE, 9600, false, true);
    EXPECT_EQ(c.plan().n, 0u);

    // A mosaic found since: the record is old, the mosaic's plan runs.
    BringUp m;
    m.start(GNSS_TYPE_MOSAIC, 9600, false, true);
    EXPECT_GT(m.plan().n, 0u);
    EXPECT_EQ(m.plan().probes[0].asks, GNSS_TYPE_MOSAIC);
}

TEST(GnssBringUp, ARecordThatIsNoReceiverReadsAsNothingKnown)
{
    BringUp b;
    b.start(0xFF, 0, false);
    EXPECT_EQ(b.plan().budget_ms, kBudgetNoneMs);
    EXPECT_EQ(b.hint(), GNSS_TYPE_NONE);
    b.start(GNSS_TYPE_LC86G, 0, false);   // not a J1 receiver
    EXPECT_EQ(b.plan().budget_ms, kBudgetNoneMs);
}

TEST(GnssBringUp, EveryPathFinishesWellInsideTheSetupWatchdog)
{
    // The GNSS part of a boot, from each path's waits: a round of probes, the
    // u-blox driver's 60 s search for nothing, the mosaic driver's own search.
    // fc_rescue_policy.h's setup watchdog is 120 s for all of setup_fc(),
    // which takes ~25 s besides; the u-blox image's dead-receiver boot spent
    // 60 s here.
    const uint32_t kUbloxDriverFailMs = 60000 + 3000;   // its deadline, plus a baud probe past it
    auto worst = [&](uint8_t hint) {
        uint32_t ms = 0;
        BringUp b;
        b.start(hint, 0, false);
        const Plan first = b.plan();
        uint32_t round = 0;
        for (size_t i = 0; i < first.n; i++) round += first.probes[i].listen_ms;
        ms += first.budget_ms + round;   // the budget, then the round it ends inside
        b.detected(GNSS_TYPE_NONE);
        if (b.step() == Step::BEGIN_UBLOX)
        {
            ms += kUbloxDriverFailMs;
            b.driverResult(false);
            if (b.step() == Step::SECOND_LOOK)
            {
                const Plan second = b.plan();
                uint32_t r2 = 0;
                for (size_t i = 0; i < second.n; i++) r2 += second.probes[i].listen_ms;
                ms += second.budget_ms + r2;
                b.detected(GNSS_TYPE_MOSAIC);   // and then its own search fails too
                ms += b.mosaicTimeoutMs();
                b.driverResult(false);
            }
        }
        if (b.step() == Step::BEGIN_SDR) b.driverResult(true);   // it opens the UART and returns
        EXPECT_EQ(b.step(), Step::DONE);
        return ms;
    };
    EXPECT_LT(worst(GNSS_TYPE_MOSAIC), 35000u);
    EXPECT_LT(worst(GNSS_TYPE_UBLOX), 90000u);
    EXPECT_LT(worst(GNSS_TYPE_NONE), 95000u);
    EXPECT_LT(worst(GNSS_TYPE_SDR), 5000u);   // then its driver, which only listens
}

// ── A restored flight (#1765) ───────────────────────────────────────────
// An FC reset in flight with the OC holding the flight: setup_fc() and so the
// flight logic wait on this bring-up. The raw receivers' hints never come
// here (TR_GNSSAuto::beginHintedRaw starts their drivers without waiting).
// The reset drops GPS_ACT, so the u-blox boots with the FC at its factory
// 38400.

TEST(GnssBringUpRestored, OnlyTheUbloxIsLookedForForThreeSeconds)
{
    for (const bool kept : {true, false})
    {
        const Plan p = restoredFlightPlan(460800, kept);
        ASSERT_GT(p.n, 0u);
        EXPECT_EQ(p.budget_ms, kBudgetRestoredMs);
        EXPECT_EQ(p.fallback, GNSS_TYPE_NONE);
        uint32_t round = 0;
        for (size_t i = 0; i < p.n; i++)
        {
            EXPECT_EQ(p.probes[i].asks, GNSS_TYPE_UBLOX) << i;
            round += p.probes[i].listen_ms;
        }
        EXPECT_LT(round, 1000u) << kept;
        // the bauds planFor tries for it, in its order
        const Plan full = planFor(GNSS_TYPE_UBLOX, 460800, kept, true);
        for (size_t i = 0; i < p.n; i++) EXPECT_EQ(p.probes[i].baud, full.probes[i].baud) << i;
    }
}

TEST(GnssBringUpRestored, ASilentJ1FliesGnssAbsentAndKeepsTheHint)
{
    for (const uint8_t hint : {GNSS_TYPE_UBLOX, GNSS_TYPE_NONE})
    {
        BringUp b;
        b.start(hint, 460800, true, false, true, /*restored_flight*/ true);
        EXPECT_TRUE(b.restoredFlight());
        b.detected(GNSS_TYPE_NONE);
        EXPECT_EQ(b.step(), Step::DONE) << int(hint);   // no u-blox search, no second look
        EXPECT_EQ(b.active(), GNSS_TYPE_NONE);
        EXPECT_FALSE(b.hintChanged()) << "the next pad boot looks as this flight's did";
        EXPECT_FALSE(b.secondLookRan());
    }
}

TEST(GnssBringUpRestored, AProvenUbloxGetsItsDriverAndNoSecondLook)
{
    BringUp b;
    b.start(GNSS_TYPE_UBLOX, 460800, false, false, true, true);
    b.detected(GNSS_TYPE_UBLOX);
    EXPECT_EQ(b.step(), Step::BEGIN_UBLOX);
    b.driverResult(true);
    EXPECT_EQ(b.step(), Step::DONE);
    EXPECT_EQ(b.active(), GNSS_TYPE_UBLOX);

    BringUp c;   // nothing known last boot, a u-blox on J1 now
    c.start(GNSS_TYPE_NONE, 0, false, false, true, true);
    c.detected(GNSS_TYPE_UBLOX);
    EXPECT_EQ(c.step(), Step::BEGIN_UBLOX);
    c.driverResult(false);
    EXPECT_EQ(c.step(), Step::DONE);
    EXPECT_EQ(c.active(), GNSS_TYPE_NONE);
    EXPECT_FALSE(c.secondLookRan());
}

TEST(GnssBringUpRestored, SwappedWiresFlyGnssAbsent)
{
    // The probes cannot hear a u-blox on swapped wires (the V9's older
    // wiring; the V10's J1 has none), and its driver's search is what a
    // restored flight must not wait on.
    BringUp b;
    b.start(GNSS_TYPE_UBLOX, 9600, false, true, false, true);
    EXPECT_EQ(b.plan().n, 0u);
    b.detected(GNSS_TYPE_NONE);
    EXPECT_EQ(b.step(), Step::DONE);
    EXPECT_EQ(b.active(), GNSS_TYPE_NONE);
    // a pad boot still goes straight to its driver
    BringUp pad;
    pad.start(GNSS_TYPE_UBLOX, 9600, false, true, false);
    pad.detected(GNSS_TYPE_NONE);
    EXPECT_EQ(pad.step(), Step::BEGIN_UBLOX);
}

// A real receiver on the simulated line: a u-blox restarting with the FC
// (factory 38400 NMEA, up some time after the probes start), and nothing.
TEST(GnssBringUpRestored, AUbloxBootingWithTheFcIsFound)
{
    // at its factory 38400 (the M10's) or 9600 (the bench SAM-M10Q's), and
    // with the FC's kept_power true too: a crash reset keeps the FC's view of
    // the rail, but GPS_ACT drops with it, so the receiver restarted anyway
    for (const uint32_t baud : {38400u, 9600u})
        for (const bool kept : {false, true})
            for (const uint32_t late_ms : {0u, 500u, 1500u, 2500u})
            {
                FakeUblox cycled;
                cycled.baud = baud;
                cycled.boots_at_ms = 4000 + late_ms;   // the probes start at 4000
                const Result r = detect(&cycled, restoredFlightPlan(38400, kept, true));
                EXPECT_EQ(r.found, GNSS_TYPE_UBLOX) << baud << " " << kept << " " << late_ms;
                EXPECT_LT(r.ms, late_ms + 1200u) << baud << " " << kept << " " << late_ms;
            }
    FakeUblox kept;   // set up at 460800, its rail held
    kept.baud = 460800;
    kept.set_up = true;
    const Result rk = detect(&kept, restoredFlightPlan(460800, true));
    EXPECT_EQ(rk.found, GNSS_TYPE_UBLOX);
    EXPECT_LT(rk.ms, 500u);
}

TEST(GnssBringUpRestored, ThePx1105rsNmeaIsNoUbloxProof)
{
    // the one image looks for the PX1105R: its NMEA at its factory baud is not
    // the u-blox's, on a restored flight as on a pad boot
    BringUp b;
    b.start(GNSS_TYPE_NONE, 115200, false, false, /*px1105r*/ true, /*restored_flight*/ true);
    EXPECT_TRUE(b.plan().px1105r);
    EXPECT_FALSE(restoredFlightPlan(115200, false).px1105r);
}

TEST(GnssBringUpRestored, ASilentJ1CostsTheBudgetAndARound)
{
    // against the pad boot's ~70 s for the same hints (probes, the u-blox
    // driver's 60 s search, the second look)
    const Result r = detect(nullptr, restoredFlightPlan(38400, false));
    EXPECT_EQ(r.found, GNSS_TYPE_NONE);
    EXPECT_TRUE(r.done);
    EXPECT_GE(r.ms, kBudgetRestoredMs);
    EXPECT_LT(r.ms, kBudgetRestoredMs + 1000u);
}

// The early ask had no answer (the OC still starting after a brownout of
// both); a later one, before the u-blox search or the second look, finds the
// flight.
TEST(GnssBringUpRestored, AFlightFoundLateStopsTheSearchAndTheSecondLook)
{
    BringUp b;   // a pad plan: nothing proven, the u-blox search next
    b.start(GNSS_TYPE_UBLOX, 460800, false, false, true);
    b.detected(GNSS_TYPE_NONE);
    ASSERT_EQ(b.step(), Step::BEGIN_UBLOX);
    b.flightFoundLate();
    EXPECT_TRUE(b.restoredFlight());
    EXPECT_EQ(b.step(), Step::DONE);
    EXPECT_EQ(b.active(), GNSS_TYPE_NONE);
    EXPECT_FALSE(b.hintChanged());

    BringUp c;   // the search ran and failed: the second look next
    c.start(GNSS_TYPE_NONE, 0, false, false, true);
    c.detected(GNSS_TYPE_NONE);
    c.driverResult(false);
    ASSERT_EQ(c.step(), Step::SECOND_LOOK);
    c.flightFoundLate();
    EXPECT_EQ(c.step(), Step::DONE);
    EXPECT_EQ(c.active(), GNSS_TYPE_NONE);

    BringUp e;   // asked while still probing (no caller does): nothing proven ends there
    e.start(GNSS_TYPE_UBLOX, 460800, false, false, true);
    e.flightFoundLate();
    EXPECT_EQ(e.step(), Step::DETECT);
    e.detected(GNSS_TYPE_NONE);
    EXPECT_EQ(e.step(), Step::DONE);
    EXPECT_EQ(e.active(), GNSS_TYPE_NONE);
    EXPECT_FALSE(e.hintChanged());

    BringUp d;   // a u-blox the probes proved keeps its driver
    d.start(GNSS_TYPE_UBLOX, 460800, false, false, true);
    d.detected(GNSS_TYPE_UBLOX);
    d.flightFoundLate();
    EXPECT_EQ(d.step(), Step::BEGIN_UBLOX);
    d.driverResult(false);
    EXPECT_EQ(d.step(), Step::DONE);   // and no second look after it
}

// ── The gnss-sdr-dev board ──────────────────────────────────────────────

TEST(GnssDetectSdr, StreamingBoardIsFoundByListeningAlone)
{
    // Remembered from last boot: its probe first, and it is sent nothing.
    FakeSdr b;
    const Result r = detect(&b, planFor(GNSS_TYPE_SDR, 0, false));
    EXPECT_EQ(r.found, GNSS_TYPE_SDR);
    EXPECT_EQ(r.proof, Proof::RTCM_TR);
    EXPECT_EQ(r.baud, kSdrBaud);
    EXPECT_EQ(r.probes, 1u);
    EXPECT_LT(r.ms, 30u);   // a 4001 every 10 ms
    EXPECT_EQ(b.heard, 0u);
}

TEST(GnssDetectSdr, StreamingBoardIsFoundWithNothingKnown)
{
    // The u-blox's probes first (their polls reach the board as noise at
    // 2 Mbaud, which it ignores), then the board's, before the mosaic's CR.
    FakeSdr b;
    const Result r = detect(&b, planFor(GNSS_TYPE_NONE, 0, false));
    EXPECT_EQ(r.found, GNSS_TYPE_SDR);
    EXPECT_EQ(r.proof, Proof::RTCM_TR);
    EXPECT_EQ(r.probes, 4u);   // 38400, 9600, 460800, the board's
    // On a board that had a u-blox, the same.
    FakeSdr c;
    const Result r2 = detect(&c, planFor(GNSS_TYPE_UBLOX, 460800, true));
    EXPECT_EQ(r2.found, GNSS_TYPE_SDR);
}

TEST(GnssDetectSdr, TheMosaicsProbeAtItsBaudHearsTheBoardToo)
{
    // A board that had a mosaic: the mosaic's 2 Mbaud probe comes first, and
    // the board's 4001 proves the board there.
    FakeSdr b;
    const Result r = detect(&b, planFor(GNSS_TYPE_MOSAIC, 0, false));
    EXPECT_EQ(r.found, GNSS_TYPE_SDR);
    EXPECT_EQ(r.proof, Proof::RTCM_TR);
    EXPECT_EQ(r.probes, 1u);
}

TEST(GnssDetectSdr, ABoardBeforeItsFirstFixIsSilent)
{
    // A cold power-up: the board looks for its first fix for a minute or so
    // and sends nothing meanwhile. The probes hear nothing...
    FakeSdr b;
    b.streams_from_ms = 70000;
    const Result r = detect(&b, planFor(GNSS_TYPE_SDR, 0, false));
    EXPECT_TRUE(r.done);
    EXPECT_EQ(r.found, GNSS_TYPE_NONE);
    EXPECT_EQ(r.heard, 0u);
    EXPECT_LT(r.ms, kBudgetSdrMs + 1700);
    // ...and with no hint the u-blox driver searches; the second look, a
    // minute on, finds the board once it streams.
    FakeSdr later;
    const Result r2 = detect(&later, secondLookPlan(), 10000);
    EXPECT_EQ(r2.found, GNSS_TYPE_SDR);
    EXPECT_EQ(r2.probes, 1u);
}

TEST(GnssDetectSdr, TheBoardHeardAtOtherBaudsIsNoOtherReceiver)
{
    // Its RTCM read at every u-blox baud and at the mosaic's factory baud is
    // noise: no UBX frame, no NMEA, no prompt or reply, and no 4001 either.
    for (uint32_t baud : {9600u, 38400u, 57600u, 115200u, 230400u, 460800u})
    {
        for (uint8_t asks : {GNSS_TYPE_UBLOX, GNSS_TYPE_MOSAIC})
        {
            FakeSdr b;
            Plan p;
            p.probes[p.n++] = Probe{baud, asks, 400};
            p.budget_ms = 10000;
            const Result r = detect(&b, p, 2000, 12000);
            EXPECT_EQ(r.found, GNSS_TYPE_NONE) << baud << " asking " << int(asks);
            EXPECT_GT(r.heard, 100u) << baud;   // noise, not silence
        }
    }
}

TEST(GnssDetectSdr, OtherReceiversAtTheBoardsBaudAreNeverTheBoard)
{
    // A set-up mosaic streams SBF at the same 2 Mbaud: the board's probe
    // finds the mosaic by its blocks, never the board.
    FakeMosaic m;
    Plan p;
    p.probes[p.n++] = Probe{kSdrBaud, GNSS_TYPE_SDR, kSdrListenMs};
    p.budget_ms = 10000;
    const Result rm = detect(&m, p, 2000, 12000);
    EXPECT_EQ(rm.found, GNSS_TYPE_MOSAIC);
    EXPECT_EQ(rm.proof, Proof::SBF_BLOCK);
    EXPECT_EQ(m.prompts, 0);   // and asked nothing
    EXPECT_TRUE(m.commands.empty());
    // A u-blox at any of its bauds, set up or not, heard at 2 Mbaud.
    for (uint32_t ublox_baud : {9600u, 38400u, 460800u})
    {
        for (bool set_up : {false, true})
        {
            FakeUblox u;
            u.baud = ublox_baud;
            u.set_up = set_up;
            const Result ru = detect(&u, p, 2000, 12000);
            EXPECT_EQ(ru.found, GNSS_TYPE_NONE) << ublox_baud;
            EXPECT_EQ(u.polls + u.other_ubx + u.nmea_in, 0);
        }
    }
}

TEST(GnssDetectSdr, ItsProbeSendsNothing)
{
    // The probe's actions: the baud, and no bytes, for as long as it listens.
    Plan p;
    p.probes[p.n++] = Probe{kSdrBaud, GNSS_TYPE_SDR, kSdrListenMs};
    p.budget_ms = 5000;
    Detector d;
    d.start(p, 0);
    const Action first = d.poll(0);
    EXPECT_EQ(first.kind, Action::SET_BAUD);
    EXPECT_EQ(first.baud, kSdrBaud);
    for (uint32_t t = 0; t < 6000 && !d.done(); t++)
    {
        for (Action a = d.poll(t); a.kind != Action::NONE; a = d.poll(t)) EXPECT_NE(a.kind, Action::SEND) << t;
    }
    EXPECT_TRUE(d.done());
    EXPECT_EQ(d.found(), GNSS_TYPE_NONE);
}

TEST(GnssDetectSdr, StandardRtcmIsNotTheBoard)
{
    // MSM7 and ephemerides another receiver could send (an LC86G's): only
    // TinkerRocket's 4001 proves the board.
    Plan p;
    p.probes[p.n++] = Probe{kSdrBaud, GNSS_TYPE_SDR, kSdrListenMs};
    Detector d;
    d.start(p, 0);
    (void)d.poll(0);
    d.feed(kSdrStream + 53, kSdrStreamEpochsOffset - 53, 1);   // the ephemerides
    d.feed(kSdrStream + kSdrStreamEpochsOffset, 101 + 115 + 130, 2);   // one epoch's MSM7, no 4001
    EXPECT_FALSE(d.done());
    d.feed(kSdrStream, 53, 3);   // the fix: a 4001
    EXPECT_TRUE(d.done());
    EXPECT_EQ(d.found(), GNSS_TYPE_SDR);
}

// ── #1725: a mosaic's text inside the board's binary is no mosaic ─────

namespace {

// An RTCM3 frame whose CRC-24Q checks, numbered as an MSM7, whose payload
// holds a mosaic's prompt and a command reply: what the board's binary forms
// now and then.
std::vector<uint8_t> textyFrame()
{
    std::vector<uint8_t> payload = {static_cast<uint8_t>(1077 >> 4), static_cast<uint8_t>((1077 & 0xF) << 4)};
    const std::string text = "\rCOM1>\r\n$R: setDataInOut\r\n";
    payload.insert(payload.end(), text.begin(), text.end());
    while (payload.size() < 60) payload.push_back(0x5A);
    std::vector<uint8_t> f = {0xD3, static_cast<uint8_t>(payload.size() >> 8),
                              static_cast<uint8_t>(payload.size() & 0xFF)};
    f.insert(f.end(), payload.begin(), payload.end());
    const uint32_t crc = rtcm3::crc24q(f.data(), f.size());
    f.push_back(static_cast<uint8_t>(crc >> 16));
    f.push_back(static_cast<uint8_t>(crc >> 8));
    f.push_back(static_cast<uint8_t>(crc));
    return f;
}

// The board streaming those frames every 10 ms at its 2 Mbaud, and no 4001
// (before its first fix its status comes a second apart). It takes no
// commands.
struct FakeTextyBoard : Receiver
{
    size_t frames = 0;
    void tick(uint32_t now_ms, const Line&, Line& to_host) override
    {
        if (now_ms < next_ms_) return;
        to_host.send(textyFrame(), sdr_rtcm::kBaud, secs(now_ms));
        frames++;
        next_ms_ = now_ms + 10;
    }

private:
    uint32_t next_ms_ = 0;
};

}  // namespace

TEST(GnssDetectSdr, TheBoardsFramesWithAMosaicsTextInThemAreNoMosaic)
{
    // Every hint's plan, the one image's (px1105r) and the others: the board's
    // own listening probe asked no mosaic, and the mosaic's 2 Mbaud probe
    // hears CRC-checked RTCM3 beside the text. Before #1725 the first prompt
    // finished the plan as a mosaic.
    for (bool px1105r : {false, true})
    {
        for (uint8_t hint : {GNSS_TYPE_NONE, GNSS_TYPE_UBLOX, GNSS_TYPE_MOSAIC, GNSS_TYPE_SDR})
        {
            FakeTextyBoard b;
            const Result r = detect(&b, planFor(hint, 460800, false, px1105r), 4000, 20000);
            EXPECT_NE(r.found, GNSS_TYPE_MOSAIC) << "hint " << int(hint) << (px1105r ? " px1105r" : "");
            EXPECT_GT(b.frames, 100u);
        }
    }
}

TEST(GnssDetect, AMosaicThatOnlyAnswersItsCrIsFoundAtItsProbesEnd)
{
    // Not set up: silent until the CR, then its prompt. At its 2 Mbaud the
    // prompt counts once the probe's window has passed with no RTCM3 beside it.
    FakeMosaic m;
    m.set_up = false;
    const Result r = detect(&m, planFor(GNSS_TYPE_MOSAIC, 0, false));
    EXPECT_EQ(r.found, GNSS_TYPE_MOSAIC);
    EXPECT_EQ(r.proof, Proof::PROMPT);
    EXPECT_EQ(r.baud, kMosaicTargetBaud);
    EXPECT_EQ(r.probes, 1u);
    EXPECT_GE(r.ms, static_cast<uint32_t>(kMosaicTargetListenMs));
    EXPECT_LT(r.ms, static_cast<uint32_t>(kMosaicTargetListenMs) + 20);
    EXPECT_EQ(m.prompts, 1);
}

TEST(GnssBringUp, AMosaicProvenButNotBroughtUpLeavesTheHintItFound)
{
    // #1725: the boot started with the board remembered; a proof that was
    // not the mosaic's sends the mosaic driver, which fails. The hint is not
    // to become the mosaic's.
    BringUp b;
    b.start(GNSS_TYPE_SDR, 0, false);
    b.detected(GNSS_TYPE_MOSAIC);
    ASSERT_EQ(b.step(), Step::BEGIN_MOSAIC);
    b.driverResult(false);
    EXPECT_EQ(b.step(), Step::DONE);
    EXPECT_EQ(b.active(), GNSS_TYPE_NONE);
    EXPECT_EQ(b.hint(), GNSS_TYPE_SDR);
    EXPECT_FALSE(b.hintChanged());
    // A remembered mosaic that fails stays remembered (one that never answers
    // the probes is forgotten, as before).
    BringUp m;
    m.start(GNSS_TYPE_MOSAIC, 0, false);
    m.detected(GNSS_TYPE_MOSAIC);
    m.driverResult(false);
    EXPECT_EQ(m.hint(), GNSS_TYPE_MOSAIC);
    // And one that comes up is remembered.
    BringUp u;
    u.start(GNSS_TYPE_NONE, 0, false);
    u.detected(GNSS_TYPE_MOSAIC);
    u.driverResult(true);
    EXPECT_EQ(u.active(), GNSS_TYPE_MOSAIC);
    EXPECT_EQ(u.hint(), GNSS_TYPE_MOSAIC);
}

TEST(GnssDetectPlan, TheBoardIsInEveryPlanOnce)
{
    const Plan sdr = planFor(GNSS_TYPE_SDR, 9600, true);
    EXPECT_EQ(sdr.probes[0].asks, GNSS_TYPE_SDR);
    EXPECT_EQ(sdr.probes[0].baud, kSdrBaud);
    EXPECT_EQ(sdr.probes[0].listen_ms, kSdrListenMs);
    EXPECT_EQ(sdr.fallback, GNSS_TYPE_SDR);
    EXPECT_EQ(sdr.budget_ms, kBudgetSdrMs);
    for (const Plan& p : {sdr, planFor(GNSS_TYPE_NONE, 0, false), planFor(GNSS_TYPE_UBLOX, 115200, true),
                          planFor(GNSS_TYPE_MOSAIC, 0, false), secondLookPlan()})
    {
        ASSERT_LE(p.n, Plan::kMaxProbes);
        int n = 0;
        size_t at = 0;
        for (size_t i = 0; i < p.n; i++)
        {
            if (p.probes[i].asks == GNSS_TYPE_SDR)
            {
                n++;
                at = i;
            }
        }
        EXPECT_EQ(n, 1);
        // Before the mosaic's CR at the same baud, unless the mosaic leads.
        if (p.probes[0].asks != GNSS_TYPE_MOSAIC)
        {
            for (size_t i = 0; i < p.n; i++)
                if (p.probes[i].asks == GNSS_TYPE_MOSAIC && p.probes[i].baud == kMosaicTargetBaud) EXPECT_LT(at, i);
        }
    }
    // The other receivers are still asked at every baud with the board's hint.
    for (uint32_t b : {kMosaicTargetBaud, kMosaicFactoryBaud, kUbloxRunBaud, 38400u, 9600u})
    {
        int n = 0;
        for (size_t i = 0; i < sdr.n; i++) n += sdr.probes[i].asks != GNSS_TYPE_SDR && sdr.probes[i].baud == b;
        EXPECT_EQ(n, 1) << b;
    }
}

TEST(GnssBringUp, AProvenBoardGetsItsDriverAndIsRemembered)
{
    BringUp b;
    b.start(GNSS_TYPE_UBLOX, 460800, true);
    b.detected(GNSS_TYPE_SDR);
    EXPECT_EQ(b.step(), Step::BEGIN_SDR);
    b.driverResult(true);
    EXPECT_EQ(b.step(), Step::DONE);
    EXPECT_EQ(b.active(), GNSS_TYPE_SDR);
    EXPECT_TRUE(b.hintChanged());
    EXPECT_EQ(b.hint(), GNSS_TYPE_SDR);
    EXPECT_FALSE(gnssTypeGivesFix(b.active()));   // the FC flies GNSS-absent beside it
}

TEST(GnssBringUp, ARememberedBoardThatIsSilentIsListenedFor)
{
    // Every cold power-up: the board has no fix yet. Its driver listens, and
    // the board stays remembered.
    BringUp b;
    b.start(GNSS_TYPE_SDR, 0, false);
    b.detected(GNSS_TYPE_NONE);
    EXPECT_EQ(b.step(), Step::BEGIN_SDR);
    b.driverResult(true);
    EXPECT_EQ(b.active(), GNSS_TYPE_SDR);
    EXPECT_FALSE(b.hintChanged());
    EXPECT_FALSE(b.secondLookRan());
    // A UART that will not come up: nothing.
    BringUp c;
    c.start(GNSS_TYPE_SDR, 0, false);
    c.detected(GNSS_TYPE_NONE);
    c.driverResult(false);
    EXPECT_EQ(c.step(), Step::DONE);
    EXPECT_EQ(c.active(), GNSS_TYPE_NONE);
}

TEST(GnssBringUp, AnotherReceiverProvenReplacesTheBoard)
{
    for (uint8_t other : {GNSS_TYPE_UBLOX, GNSS_TYPE_MOSAIC})
    {
        BringUp b;
        b.start(GNSS_TYPE_SDR, 0, false);
        b.detected(other);
        EXPECT_EQ(b.step(), other == GNSS_TYPE_UBLOX ? Step::BEGIN_UBLOX : Step::BEGIN_MOSAIC);
        b.driverResult(true);
        EXPECT_EQ(b.active(), other);
        EXPECT_EQ(b.hint(), other);
    }
}

TEST(GnssBringUp, ABoardFoundByTheSecondLook)
{
    BringUp b;
    b.start(GNSS_TYPE_NONE, 0, false);
    b.detected(GNSS_TYPE_NONE);
    b.driverResult(false);   // the u-blox driver's 60 s
    ASSERT_EQ(b.step(), Step::SECOND_LOOK);
    b.detected(GNSS_TYPE_SDR);
    EXPECT_EQ(b.step(), Step::BEGIN_SDR);
    b.driverResult(true);
    EXPECT_EQ(b.active(), GNSS_TYPE_SDR);
    EXPECT_EQ(b.hint(), GNSS_TYPE_SDR);
}

TEST(GnssBringUp, TheBoardsHintOutranksASwappedUbloxRecord)
{
    // The u-blox driver's swapped-wires search drives J1 pin 2, the board's
    // output: a board remembered since runs its plan, as a mosaic board does.
    BringUp b;
    b.start(GNSS_TYPE_SDR, 9600, false, true);
    EXPECT_GT(b.plan().n, 0u);
    EXPECT_EQ(b.plan().probes[0].asks, GNSS_TYPE_SDR);
    b.detected(GNSS_TYPE_NONE);
    EXPECT_EQ(b.step(), Step::BEGIN_SDR);
}

TEST(GnssType, TheBoardCapsTheImuAt3840WhateverTheLog)
{
    EXPECT_EQ(imuRateMaxForGnss(7680, GNSS_TYPE_SDR), 3840);
    EXPECT_EQ(imuRateMaxForGnss(7680, GNSS_TYPE_SDR, GNSS_LOG_DETAILED), 3840);
    EXPECT_EQ(imuRateMaxForGnss(7680, GNSS_TYPE_SDR, GNSS_LOG_REDUCED), 3840);
    EXPECT_EQ(imuRateMaxForGnss(3840, GNSS_TYPE_SDR), 3840);
    EXPECT_EQ(imuRateMaxForGnss(1920, GNSS_TYPE_SDR), 1920);
    EXPECT_TRUE(imuRateValid(IMU_RATE_MAX_HZ_SDR));
}

TEST(GnssType, OnlyTheBoardGivesNoFix)
{
    EXPECT_TRUE(gnssTypeGivesFix(GNSS_TYPE_UBLOX));
    EXPECT_TRUE(gnssTypeGivesFix(GNSS_TYPE_MOSAIC));
    EXPECT_TRUE(gnssTypeGivesFix(GNSS_TYPE_LC86G));
    EXPECT_FALSE(gnssTypeGivesFix(GNSS_TYPE_SDR));
    EXPECT_FALSE(gnssTypeGivesFix(GNSS_TYPE_NONE));
}

// ── Naming the receiver, and what it does to the IMU rate ───────────────

TEST(GnssType, NamesRoundTrip)
{
    // #1797: every build names every receiver, the PX1105R too
    for (uint8_t t : {GNSS_TYPE_UBLOX, GNSS_TYPE_MOSAIC, GNSS_TYPE_LC86G, GNSS_TYPE_SDR, GNSS_TYPE_PX1105R})
    {
        EXPECT_STRNE(gnssTypeName(t), "");
        EXPECT_EQ(gnssTypeFromName(gnssTypeName(t)), t);
    }
    EXPECT_STREQ(gnssTypeName(GNSS_TYPE_SDR), "gnss-sdr-dev");
    EXPECT_STREQ(gnssTypeName(GNSS_TYPE_PX1105R), "PX1105R");
    EXPECT_STREQ(gnssTypeName(GNSS_TYPE_PX1105R + 1), "");   // past the last type
    EXPECT_STREQ(gnssTypeName(GNSS_TYPE_NONE), "");
    EXPECT_EQ(gnssTypeFromName(""), GNSS_TYPE_NONE);
    EXPECT_EQ(gnssTypeFromName(nullptr), GNSS_TYPE_NONE);
    EXPECT_EQ(gnssTypeFromName("mosaic-G5 P3"), GNSS_TYPE_NONE);   // only exact names
    EXPECT_EQ(gnssTypeFromName("u-blo"), GNSS_TYPE_NONE);
    EXPECT_EQ(gnssTypeFromName("F9P"), GNSS_TYPE_NONE);
}

TEST(GnssType, TheMosaicCapsTheImuAt3840)
{
    EXPECT_EQ(imuRateMaxForGnss(7680, GNSS_TYPE_MOSAIC), 3840);
    EXPECT_EQ(imuRateMaxForGnss(7680, GNSS_TYPE_UBLOX), 7680);
    EXPECT_EQ(imuRateMaxForGnss(7680, GNSS_TYPE_NONE), 7680);
    EXPECT_EQ(imuRateMaxForGnss(7680, GNSS_TYPE_LC86G), 7680);
    EXPECT_EQ(imuRateMaxForGnss(3840, GNSS_TYPE_MOSAIC), 3840);
    EXPECT_TRUE(imuRateValid(IMU_RATE_MAX_HZ_MOSAIC));
}

TEST(GnssType, ASettingIsBroughtWithinTheCap)
{
    EXPECT_EQ(imuRateSettingClamp(IMU_RATE_DYNAMIC_8K, 3840), IMU_RATE_DYNAMIC);
    EXPECT_EQ(imuRateSettingClamp(7680, 3840), 3840);
    EXPECT_EQ(imuRateSettingClamp(IMU_RATE_DYNAMIC, 3840), IMU_RATE_DYNAMIC);
    EXPECT_EQ(imuRateSettingClamp(3840, 3840), 3840);
    EXPECT_EQ(imuRateSettingClamp(1920, 3840), 1920);
    EXPECT_EQ(imuRateSettingClamp(960, 3840), 960);
    // Within the board's own limit nothing changes.
    EXPECT_EQ(imuRateSettingClamp(IMU_RATE_DYNAMIC_8K, 7680), IMU_RATE_DYNAMIC_8K);
    EXPECT_EQ(imuRateSettingClamp(7680, 7680), 7680);
    // What is no setting at all comes back for the caller's own check.
    EXPECT_EQ(imuRateSettingClamp(5000, 3840), 5000);
    for (uint16_t s : {IMU_RATE_DYNAMIC, IMU_RATE_DYNAMIC_8K, (uint16_t)960, (uint16_t)1920, (uint16_t)3840, (uint16_t)7680})
    {
        EXPECT_TRUE(imuRateSettingValid(imuRateSettingClamp(s, 3840), 3840)) << s;
    }
}

TEST(GnssIdentity, TheReceiverRidesTheIdentityPush)
{
    char buf[64];
    const size_t n = board_identity::encodePayload("393fed6c-v9+20261017-0017", "V9", buf, sizeof(buf),
                                                   gnssTypeName(GNSS_TYPE_MOSAIC));
    char ver[40], rev[8], gnss[16];
    board_identity::decodePayload(buf, n, ver, sizeof(ver), rev, sizeof(rev));
    EXPECT_STREQ(ver, "393fed6c-v9+20261017-0017");
    EXPECT_STREQ(rev, "V9");   // what every OC reads, this field or not
    board_identity::decodeGnss(buf, n, gnss, sizeof(gnss));
    EXPECT_STREQ(gnss, "mosaic-G5");
    EXPECT_EQ(gnssTypeFromName(gnss), GNSS_TYPE_MOSAIC);
}

TEST(GnssIdentity, AnUnprovisionedBoardKeepsAnEmptyRevision)
{
    char buf[64];
    const size_t n = board_identity::encodePayload("abc-v9", "", buf, sizeof(buf), "u-blox");
    char ver[40], rev[8], gnss[16];
    board_identity::decodePayload(buf, n, ver, sizeof(ver), rev, sizeof(rev));
    EXPECT_STREQ(rev, "");   // not "UBLOX": the NUL that ends the empty revision is always sent
    board_identity::decodeGnss(buf, n, gnss, sizeof(gnss));
    EXPECT_STREQ(gnss, "u-blox");
}

TEST(GnssIdentity, NoReceiverOrAnOldFcSendsTwoFields)
{
    char a[64], b[64];
    const size_t na = board_identity::encodePayload("abc-v9", "V9", a, sizeof(a));
    const size_t nb = board_identity::encodePayload("abc-v9", "V9", b, sizeof(b), "");
    ASSERT_EQ(na, nb);
    EXPECT_EQ(std::memcmp(a, b, na), 0);
    char gnss[16] = "x";
    board_identity::decodeGnss(a, na, gnss, sizeof(gnss));
    EXPECT_STREQ(gnss, "");
    // An FC that predates the revision too: the version alone.
    board_identity::decodeGnss("abc-v9", 6, gnss, sizeof(gnss));
    EXPECT_STREQ(gnss, "");
}

TEST(GnssIdentity, AFieldThatIsNotANameIsEmpty)
{
    const char weird[] = "v\0V9\0mosaic\"G5";
    char gnss[16] = "x";
    board_identity::decodeGnss(weird, sizeof(weird) - 1, gnss, sizeof(gnss));
    EXPECT_STREQ(gnss, "");
    const char longname[] = "v\0V9\0a-receiver-name-too-long";
    board_identity::decodeGnss(longname, sizeof(longname) - 1, gnss, sizeof(gnss));
    EXPECT_STREQ(gnss, "");   // never cut into another name
    // A payload with no room for the whole name leaves the field out.
    char tiny[12];
    const size_t n = board_identity::encodePayload("abcdef", "V9", tiny, sizeof(tiny), "mosaic-G5");
    board_identity::decodeGnss(tiny, n, gnss, sizeof(gnss));
    EXPECT_STREQ(gnss, "");
}

// ── The PX1105R (TR_GNSS_AUTO_RAW) ──────────────────────────────────────

namespace {

std::vector<uint8_t> skytraqFrame(const std::vector<uint8_t>& body)
{
    std::vector<uint8_t> f(body.size() + 7);
    f.resize(skytraq::buildFrame(body.data(), body.size(), f.data(), f.size()));
    return f;
}

// The PX1105R: from power-up NMEA at 115200 once a second (a talker's
// sentences, as a u-blox's); set up by its driver (SRAM only, so until it
// loses power) the binary set at 921600, twenty frames a second. It answers
// SkyTraq's version query with an ACK and its version, at whichever baud it
// is at, and counts any other command it would act on.
struct FakePx1105r : Receiver, skytraq::FrameSink
{
    uint32_t baud = kPx1105rFactoryBaud;
    uint32_t boots_at_ms = 0;
    int      queries = 0;   // version queries answered
    int      other = 0;     // other SkyTraq commands

    void onFrame(const uint8_t* body, size_t len, size_t index) override
    {
        (void)index;
        if (len == 2 && body[0] == 0x02) { queries++; answer_ = true; }
        else other++;
    }

    void tick(uint32_t now_ms, const Line& from_host, Line& to_host) override
    {
        if (now_ms < boots_at_ms) return;
        const double t = secs(now_ms);
        if (!up_)
        {
            up_ = true;
            rx_.listen(baud, t);
            next_ms_ = now_ms + 200;
        }
        std::vector<uint8_t> heard;
        rx_.pump(from_host, t, heard);
        if (!heard.empty()) parser_.feed(heard.data(), heard.size(), *this);
        if (answer_)
        {
            answer_ = false;
            to_host.send(skytraqFrame({0x83, 0x02}), baud, t + 0.02);
            to_host.send(skytraqFrame({0x80, 0x01, 0, 1, 2, 3, 0, 1, 4, 9, 0, 0x14, 0x0A, 0x15}), baud, t + 0.03);
        }
        if (now_ms >= next_ms_)
        {
            if (baud == kPx1105rRunBaud)
            {
                std::vector<uint8_t> state(81, 0);
                state[0] = 0xDF;
                to_host.send(skytraqFrame(state), baud, t);
                next_ms_ += 50;
            }
            else
            {
                to_host.send(ubloxNmeaSecond(), baud, t);
                next_ms_ += 1000;
            }
        }
    }

private:
    bool                 up_ = false;
    bool                 answer_ = false;
    UartRx               rx_;
    skytraq::FrameParser parser_;
    uint32_t             next_ms_ = 0;
};

const uint8_t kHints[] = {GNSS_TYPE_NONE, GNSS_TYPE_UBLOX, GNSS_TYPE_MOSAIC, GNSS_TYPE_SDR, GNSS_TYPE_PX1105R};

}  // namespace

TEST(GnssDetectPx1105r, FactoryReceiverAt115200WithNothingKnown)
{
    FakePx1105r px;
    const Result r = detect(&px, planFor(GNSS_TYPE_NONE, 0, false, true));
    ASSERT_TRUE(r.done);
    EXPECT_EQ(r.found, GNSS_TYPE_PX1105R);
    EXPECT_EQ(r.proof, Proof::SKYTRAQ_FRAME);
    EXPECT_EQ(r.baud, kPx1105rFactoryBaud);
    EXPECT_GE(px.queries, 1);
    EXPECT_EQ(px.other, 0);
}

TEST(GnssDetectPx1105r, SetUpReceiverAt921600AfterAnFcReset)
{
    FakePx1105r px;
    px.baud = kPx1105rRunBaud;
    const Result r = detect(&px, planFor(GNSS_TYPE_PX1105R, 0, true, true));
    EXPECT_EQ(r.found, GNSS_TYPE_PX1105R);
    EXPECT_EQ(r.baud, kPx1105rRunBaud);
    EXPECT_EQ(r.probes, 1u);   // its hint puts its run baud first
    EXPECT_LT(r.ms, 300u);
}

TEST(GnssDetectPx1105r, ItsHintPutsItsProbesFirstAndTheBoardsDriverLast)
{
    const Plan p = planFor(GNSS_TYPE_PX1105R, 0, false, true);
    ASSERT_GE(p.n, 2u);
    EXPECT_EQ(p.probes[0].asks, GNSS_TYPE_PX1105R);
    EXPECT_EQ(p.probes[0].baud, kPx1105rRunBaud);
    EXPECT_EQ(p.probes[1].asks, GNSS_TYPE_PX1105R);
    EXPECT_EQ(p.probes[1].baud, kPx1105rFactoryBaud);
    // silent through the budget: not a PX1105R, which answers within
    // seconds -- the board, the one receiver that can be silent this long
    EXPECT_EQ(p.fallback, GNSS_TYPE_SDR);
    EXPECT_EQ(p.budget_ms, kBudgetPx1105rMs);
    EXPECT_TRUE(p.px1105r);
    bool board = false;
    for (size_t i = 0; i < p.n; i++) board = board || p.probes[i].asks == GNSS_TYPE_SDR;
    EXPECT_TRUE(board);

    FakePx1105r px;   // a factory one, booting with the flight computer
    px.boots_at_ms = 4500;
    const Result r = detect(&px, p);
    EXPECT_EQ(r.found, GNSS_TYPE_PX1105R);
}

TEST(GnssDetectPx1105r, ItsHintStillFindsAPx1105rSlowToBoot)
{
    // detect() starts at 4000 ms: one booting 4 s after that (three times
    // what board 1's took, 2026-11-13) is inside the budget's third round
    const Plan p = planFor(GNSS_TYPE_PX1105R, 0, false, true);
    FakePx1105r px;
    px.boots_at_ms = 8000;
    EXPECT_EQ(detect(&px, p).found, GNSS_TYPE_PX1105R);
}

TEST(GnssDetectPx1105r, AStaleHintOfItFindsABoardStreamingMidPlan)
{
    // the board put on J1 since: streaming from 2.5 s into the plan
    const Plan p = planFor(GNSS_TYPE_PX1105R, 0, false, true);
    FakeSdr board;
    board.streams_from_ms = 6500;
    const Result r = detect(&board, p);
    EXPECT_EQ(r.found, GNSS_TYPE_SDR);
    EXPECT_EQ(r.proof, Proof::RTCM_TR);
}

TEST(GnssDetectPx1105r, ItsNmeaIsNeverAUblox)
{
    // Its factory NMEA at 115200, a u-blox baud, under every hint, and with
    // the u-blox driver's record at 115200 too, which puts a u-blox probe
    // there ahead of it: only a UBX frame proves the u-blox at 115200.
    for (uint8_t hint : kHints)
    {
        for (uint32_t last : {0u, 115200u})
        {
            for (bool warm : {false, true})
            {
                FakePx1105r px;
                const Result r = detect(&px, planFor(hint, last, warm, true));
                EXPECT_EQ(r.found, GNSS_TYPE_PX1105R) << "hint " << int(hint) << " last " << last << " warm " << warm;
            }
        }
    }
}

TEST(GnssDetectPx1105r, EveryPlanLooksAtBothItsBaudsBeforeAnyOther115200Probe)
{
    for (uint8_t hint : kHints)
    {
        for (uint32_t last : {0u, 9600u, 115200u})
        {
            for (bool warm : {false, true})
            {
                for (const Plan& p : {planFor(hint, last, warm, true), secondLookPlan(true)})
                {
                    EXPECT_TRUE(p.px1105r);
                    EXPECT_LE(p.n, Plan::kMaxProbes);
                    int run = 0, factory = 0;
                    size_t first_px_factory = p.n, first_other_115200 = p.n;
                    for (size_t i = 0; i < p.n; i++)
                    {
                        const Probe& q = p.probes[i];
                        if (q.asks == GNSS_TYPE_PX1105R)
                        {
                            run += q.baud == kPx1105rRunBaud;
                            factory += q.baud == kPx1105rFactoryBaud;
                            if (q.baud == kPx1105rFactoryBaud && first_px_factory == p.n) first_px_factory = i;
                        }
                        else if (q.baud == 115200u && first_other_115200 == p.n)
                        {
                            first_other_115200 = i;
                        }
                    }
                    EXPECT_EQ(run, 1);
                    EXPECT_EQ(factory, 1);
                    if (first_other_115200 < p.n && hint != GNSS_TYPE_UBLOX)
                        EXPECT_LT(first_px_factory, first_other_115200) << int(hint);
                }
            }
        }
    }
}

TEST(GnssDetectPx1105r, WithoutItEveryPlanIsTheAutoImagesOwn)
{
    for (uint8_t hint : kHints)
    {
        for (bool warm : {false, true})
        {
            for (const Plan& p : {planFor(hint, 9600, warm), secondLookPlan()})
            {
                EXPECT_FALSE(p.px1105r);
                EXPECT_LE(p.n, 8u);   // the auto image's own most
                for (size_t i = 0; i < p.n; i++) EXPECT_NE(p.probes[i].asks, GNSS_TYPE_PX1105R);
            }
        }
    }
    // and its hint is no receiver there: the plan for nothing known
    const Plan none = planFor(GNSS_TYPE_NONE, 9600, false);
    const Plan px = planFor(GNSS_TYPE_PX1105R, 9600, false);
    ASSERT_EQ(px.n, none.n);
    for (size_t i = 0; i < px.n; i++)
    {
        EXPECT_EQ(px.probes[i].baud, none.probes[i].baud);
        EXPECT_EQ(px.probes[i].asks, none.probes[i].asks);
    }
}

TEST(GnssDetectPx1105r, TheOtherReceiversAreStillFoundWithItInThePlan)
{
    for (uint8_t hint : {GNSS_TYPE_NONE, GNSS_TYPE_PX1105R})
    {
        FakeUblox factory_ublox;   // 38400, NMEA
        EXPECT_EQ(detect(&factory_ublox, planFor(hint, 0, false, true)).found, GNSS_TYPE_UBLOX) << int(hint);
        EXPECT_EQ(factory_ublox.other_ubx, 0);
        EXPECT_EQ(factory_ublox.nmea_in, 0);

        FakeMosaic set_up;
        EXPECT_EQ(detect(&set_up, planFor(hint, 0, false, true)).found, GNSS_TYPE_MOSAIC) << int(hint);

        FakeMosaic factory_mosaic;   // silent at 115200 until spoken to: the PX1105R's query reaches it first
        factory_mosaic.baud = kMosaicFactoryBaud;
        factory_mosaic.set_up = false;
        EXPECT_EQ(detect(&factory_mosaic, planFor(hint, 0, false, true)).found, GNSS_TYPE_MOSAIC) << int(hint);

        FakeSdr board;
        EXPECT_EQ(detect(&board, planFor(hint, 0, false, true)).found, GNSS_TYPE_SDR) << int(hint);
    }
    // With its hint the board's listening probe still comes first: it hears
    // nothing at all, the PX1105R's probes included.
    FakeSdr board;
    EXPECT_EQ(detect(&board, planFor(GNSS_TYPE_SDR, 0, false, true)).found, GNSS_TYPE_SDR);
    EXPECT_EQ(board.heard, 0u);
}

TEST(GnssDetectPx1105r, AUbloxAt115200IsProvenByItsReplyAlone)
{
    // Its driver's record at 115200: there NMEA proves nothing in this plan,
    // but its MON-VER reply does; and the PX1105R's query is nothing it acts on.
    FakeUblox ublox;
    ublox.baud = 115200;
    const Result r = detect(&ublox, planFor(GNSS_TYPE_UBLOX, 115200, false, true));
    EXPECT_EQ(r.found, GNSS_TYPE_UBLOX);
    EXPECT_EQ(r.proof, Proof::UBX_FRAME);
    EXPECT_EQ(ublox.other_ubx, 0);
    EXPECT_EQ(ublox.nmea_in, 0);
}

TEST(GnssDetectPx1105r, NoOtherReceiverHeardAtItsBaudsIsAPx1105r)
{
    // A set-up mosaic, a u-blox at each of its bauds and the board, heard
    // through both PX1105R probes alone: never its frame.
    Plan p;
    p.probes[p.n++] = Probe{kPx1105rRunBaud, GNSS_TYPE_PX1105R, 1000};
    p.probes[p.n++] = Probe{kPx1105rFactoryBaud, GNSS_TYPE_PX1105R, 1000};
    p.fallback = GNSS_TYPE_NONE;
    p.px1105r = true;
    FakeMosaic mosaic;
    EXPECT_NE(detect(&mosaic, p).found, GNSS_TYPE_PX1105R);
    for (uint32_t b : {9600u, 38400u, 460800u})
    {
        for (bool set_up : {false, true})
        {
            FakeUblox ublox;
            ublox.baud = b;
            ublox.set_up = set_up;
            EXPECT_NE(detect(&ublox, p).found, GNSS_TYPE_PX1105R) << b;
        }
    }
    FakeSdr board;
    EXPECT_NE(detect(&board, p).found, GNSS_TYPE_PX1105R);
}

TEST(GnssBringUpPx1105r, AProvenPx1105rGetsItsDriverAndIsRemembered)
{
    BringUp b;
    b.start(GNSS_TYPE_UBLOX, 0, false, false, true);
    b.detected(GNSS_TYPE_PX1105R);
    EXPECT_EQ(b.step(), Step::BEGIN_PX1105R);
    b.driverResult(true);
    EXPECT_EQ(b.step(), Step::DONE);
    EXPECT_EQ(b.active(), GNSS_TYPE_PX1105R);
    EXPECT_TRUE(b.hintChanged());
    EXPECT_EQ(b.hint(), GNSS_TYPE_PX1105R);
}

TEST(GnssBringUpPx1105r, ARememberedPx1105rThatIsSilentGetsTheBoardsDriver)
{
    // a stale hint with the board on J1 since, not streaming yet: its driver
    // listens for it (the PX1105R's would never hear it); the hint stays
    // until a receiver is proven, so a PX1105R back on J1 is looked for first
    BringUp b;
    b.start(GNSS_TYPE_PX1105R, 0, false, false, true);
    b.detected(GNSS_TYPE_NONE);
    EXPECT_EQ(b.step(), Step::BEGIN_SDR);
    b.driverResult(true);
    EXPECT_EQ(b.step(), Step::DONE);
    EXPECT_EQ(b.active(), GNSS_TYPE_SDR);
    EXPECT_FALSE(b.hintChanged());
}

TEST(GnssBringUpPx1105r, APx1105rFoundByTheSecondLook)
{
    BringUp b;
    b.start(GNSS_TYPE_UBLOX, 9600, false, false, true);
    b.detected(GNSS_TYPE_NONE);
    b.driverResult(false);   // the u-blox driver's 60 s
    ASSERT_EQ(b.step(), Step::SECOND_LOOK);
    EXPECT_TRUE(b.plan().px1105r);
    b.detected(GNSS_TYPE_PX1105R);
    EXPECT_EQ(b.step(), Step::BEGIN_PX1105R);
    b.driverResult(true);
    EXPECT_EQ(b.hint(), GNSS_TYPE_PX1105R);
}

TEST(GnssBringUpPx1105r, WithoutTheFlagItsHintReadsAsNothingKnown)
{
    BringUp b;
    b.start(GNSS_TYPE_PX1105R, 0, false);
    EXPECT_EQ(b.hint(), GNSS_TYPE_NONE);
    EXPECT_EQ(b.plan().budget_ms, kBudgetNoneMs);
    EXPECT_FALSE(b.plan().px1105r);
}

TEST(GnssBringUpPx1105r, ItsPathsFinishWellInsideTheSetupWatchdog)
{
    // Its hint and silence: the budget, the round it ends inside, then the
    // board's driver, which only listens (its begin() returns at once).
    BringUp b;
    b.start(GNSS_TYPE_PX1105R, 0, false, false, true);
    uint32_t round = 0;
    for (size_t i = 0; i < b.plan().n; i++) round += b.plan().probes[i].listen_ms;
    EXPECT_LT(b.plan().budget_ms + round, 10000u);
    // nothing known: the u-blox path as before, the round two probes longer
    BringUp n;
    n.start(GNSS_TYPE_NONE, 0, false, false, true);
    uint32_t r2 = 0;
    for (size_t i = 0; i < n.plan().n; i++) r2 += n.plan().probes[i].listen_ms;
    EXPECT_LT(n.plan().budget_ms + r2 + 63000u + 2000u + BringUp::kMosaicLateTimeoutMs, 95000u);
}

// The one image (the rig owner's #1705 review, 2026-11-15): with a u-blox
// hint or nothing known, a board still before its first fix (a status a
// second) must be heard by the plan, or the u-blox driver's 60 s search runs
// with it on J1; and the second look, after that search, hears it the same.
TEST(GnssDetectOneImage, ItsBoardWindowCatchesAStatusASecond)
{
    for (uint8_t hint : {GNSS_TYPE_UBLOX, GNSS_TYPE_NONE, GNSS_TYPE_MOSAIC, GNSS_TYPE_SDR, GNSS_TYPE_PX1105R})
    {
        const Plan p = planFor(hint, 0, false, true);
        bool board = false;
        for (size_t i = 0; i < p.n; i++)
        {
            if (p.probes[i].asks != GNSS_TYPE_SDR) continue;
            board = true;
            EXPECT_GE(p.probes[i].listen_ms, 1000u) << int(hint);
        }
        EXPECT_TRUE(board) << int(hint);
    }
    const Plan second = secondLookPlan(true);
    EXPECT_EQ(second.probes[0].asks, GNSS_TYPE_SDR);
    EXPECT_GE(second.probes[0].listen_ms, 1000u);
    // the auto image's own plans keep their 250 ms
    EXPECT_EQ(planFor(GNSS_TYPE_UBLOX, 0, false, false).probes[planFor(GNSS_TYPE_UBLOX, 0, false, false).n - 3].listen_ms,
              kSdrListenMs);
}

TEST(GnssDetectOneImage, AUbloxHintGoesRoundLongEnoughForABoardStartingUp)
{
    const Plan p = planFor(GNSS_TYPE_UBLOX, 9600, false, true);
    EXPECT_EQ(p.fallback, GNSS_TYPE_UBLOX);
    EXPECT_GE(p.budget_ms, kBudgetBoardMs);
    EXPECT_EQ(planFor(GNSS_TYPE_UBLOX, 9600, false, false).budget_ms, kBudgetUbloxMs);   // the auto image's
}

TEST(GnssDetectOneImage, AUbloxOrBlankHintFindsABoardBeforeItsFirstFix)
{
    // detect() starts at 4000 ms; the board's receiver starts 2.5 s into the
    // plan and sends a status a second from then
    for (uint8_t hint : {GNSS_TYPE_UBLOX, GNSS_TYPE_NONE})
    {
        for (uint32_t phase : {0u, 300u, 600u, 900u})
        {
            const Plan p = planFor(hint, 0, false, true);
            FakeSdr board;
            board.streams_from_ms = 6500 + phase;
            board.every_ms = 1000;
            const Result r = detect(&board, p);
            EXPECT_EQ(r.found, GNSS_TYPE_SDR) << int(hint) << " phase " << phase;
        }
    }
}

TEST(GnssDetectOneImage, TheSecondLookFindsABoardBeforeItsFirstFix)
{
    for (uint32_t phase : {0u, 250u, 500u, 750u})
    {
        FakeSdr board;
        board.streams_from_ms = 4000 + phase;
        board.every_ms = 1000;
        EXPECT_EQ(detect(&board, secondLookPlan(true)).found, GNSS_TYPE_SDR) << phase;
    }
}
