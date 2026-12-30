// #1137 item 13 — the FC->OC I2S link budget, computed rather than commented.
//
// The budget lived only in a comment in config.h, and it went stale twice
// without anyone noticing: it still budgeted NonSensorData at 24 B after #529
// and #1190 had grown it to 52, and it predated FlightStabilizationTelemData entirely.
// By the time the roundup looked, a guided coast at the shipped IMU boost rate
// was running at 98.6% of a fixed 176,400 B/s link while the comment claimed
// 88%.  Frames past the limit are dropped silently by enqueueI2STx, so the
// symptom would have been a guided coast whose telemetry thins out with
// nothing logged anywhere to say why.
//
// A comment cannot fail. This can: it derives the same number from the actual
// sizeof()s and the actual configured rates, so growing a struct on the link
// breaks the build's tests rather than the flight's data.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

#include "RocketComputerTypes.h"
#include "config.h"          // flight_computer/main/config.h
#include "gnss_log_drain_policy.h"   // #1801: the GNSS log frames a pass takes

namespace {

// Framing overhead per message: MAX_FRAME = 4 (sync) + 1 (type) + 1 (len)
//                                          + payload + 2 (crc)
constexpr size_t kFrameOverhead = 8;

constexpr double framed(size_t payload, double rate_hz)
{
    return (double)(payload + kFrameOverhead) * rate_hz;
}

// #1485: the IMU goes as ISM6_BATCH_MSG, up to ISM6_BATCH_MAX records a frame.
// The FC flushes a partial batch at the end of every loop pass, so a batch is
// not always full; the budget allows for them being half full on average.
double imuBatched(double rate_hz)
{
    const double frames = rate_hz / ((double)ISM6_BATCH_MAX / 2.0);
    return rate_hz * (double)sizeof(ISM6HG256Data)       // the records
         + frames * (double)(1 + kFrameOverhead);          // count byte + framing, per frame
}

// GNSS_RTCM_MSG: the receiver's raw frames (the retired Beetle V1's LC86G
// sent its MSM7 here, 441 B/s on an open sky). Zero on u-blox boards, which
// emit none.
// The record on the V9 with a mosaic-G5 carries its SBF blocks (TR_GNSS_DRIVER_MOSAIC):
// MeasEpoch, MeasExtra and PVTGeodetic at 20 Hz, status at 1 Hz. The
// 2026-10-15 spin-rig capture (33 satellites, ~99 signals) measured MeasEpoch
// 1,495 B, MeasExtra 1,631 B and PVTGeodetic 96 B; budgeted here at 45
// satellites and 130 signals: MeasEpoch 20 B + 20 a satellite + 12 a further
// signal, MeasExtra 20 B + 16 a signal, each block split into 219-byte parts
// with the record header and I2S framing on each. The status blocks measured
// 1.4 kB/s; budgeted at 2.2. The navigation data is a few blocks a minute
// (and one ~7 kB burst after launch, under a second of the headroom). With
// the REDUCED GNSS log the FC sends MeasEpoch and MeasExtra once a second
// (gnss_log_policy.h) and the rest as above.
// On a V9 or V10 with the gnss-sdr-dev board (TR_GNSS_DRIVER_AUTO) the record
// carries the board's RTCM3: each epoch at 100 Hz, its MSM7 1077, 1097 and
// 1127 and a 4001 sub-type 1; a fix (4001 sub-type 2, 53 B) at 10 Hz; each
// satellite's ephemeris (67-70 B) every 30 s. Its recording of 2026-11-02
// (18 observables an epoch): 32 + 101 + 115 + 130 B, 378 B an epoch, 404
// frames a second. Budgeted at 32 observables (15 B each in its MSM7), each
// message 22 B of header and 6 of framing, the 4001 at its longest (78 B,
// with the satellites it marked since 2026-11-02), so ~650 B an epoch, and
// each frame with the record header and I2S framing. The GNSS log setting
// cuts nothing of it.
double gnssSdrInflow()
{
    const double obs = 32.0, epoch_hz = 100.0, fix_hz = 10.0;
    const double record = (double)(sizeof(GnssRtcmHeader) + kFrameOverhead);
    const double epoch = 3.0 * (22.0 + 6.0) + 15.0 * obs + 78.0 + 4.0 * record;
    const double fix = 53.0 + record;
    const double eph = obs / 30.0 * (70.0 + record);
    return epoch_hz * epoch + fix_hz * fix + eph;
}

// With the gnss-sdr-dev board the flight computer also sends it TinkerRocket's
// message 4002 (TR_GNSSReceiverSdr_Serial/SdrAid.h: the bench script in P1,
// the flight's own state from P3) and logs every frame it sent in the same
// record: the attitude at 10 Hz (36 B), the navigation state at 5 Hz (52 B),
// the phase at 1 Hz and three times 100 ms apart after a change (22 B,
// budgeted at 4 a second: one and a change's three repeats), the geometry at
// the start and every 10 s (34 B, 0.1 a second), each with the record header
// and I2S framing; and the board's clock line (GNSS_CLOCK_MSG) once a second.
// Today's flight image sends the phase alone (main.cpp sdrPhaseStep) and logs
// the line, both inside this; the bench image all four. Counted beside the
// board's own stream, not in it: its bracket below stays the board's.
double gnssSdrAidInflow()
{
    const double record = (double)(sizeof(GnssRtcmHeader) + kFrameOverhead);
    return 10.0 * (36.0 + record) + 5.0 * (52.0 + record) + 4.0 * (22.0 + record) + 0.1 * (34.0 + record)
         + framed(sizeof(GnssClockData), 1.0);
}

double gnssSbfBlock(double bytes)
{
    const double parts = std::ceil(bytes / (double)GNSS_RTCM_MAX_CHUNK);
    return bytes + parts * (double)(sizeof(GnssRtcmHeader) + kFrameOverhead);
}

// What one flight of this image streams, by the receiver that flies it and,
// with the mosaic-G5, the GNSS log setting (cmd 79): most images have one
// receiver; the V9 image (TR_GNSS_DRIVER_AUTO) flies whichever is on J1, the
// u-blox at the board's IMU limit or the mosaic-G5 at the limit its log sets
// (imuRateMaxForGnss), so the budget has to hold for each.
struct Flight
{
    const char* receiver;
    uint8_t     gnss;        // GNSS_TYPE_*
    double      imu_hz;      // the fastest IMU rate it flies
    double      gnss_hz;     // GNSSData's rate
    uint8_t     gnss_log;    // GNSS_LOG_*: what the log keeps of the mosaic's SBF
};

// The mosaic-G5 under each GNSS log setting, at the IMU limit that setting gives.
std::vector<Flight> mosaicFlights(double gnss_hz)
{
    return {{"mosaic-G5, detailed GNSS log", GNSS_TYPE_MOSAIC,
             (double)imuRateMaxForGnss(config::IMU_RATE_MAX_HZ, GNSS_TYPE_MOSAIC, GNSS_LOG_DETAILED),
             gnss_hz, GNSS_LOG_DETAILED},
            {"mosaic-G5, reduced GNSS log", GNSS_TYPE_MOSAIC,
             (double)imuRateMaxForGnss(config::IMU_RATE_MAX_HZ, GNSS_TYPE_MOSAIC, GNSS_LOG_REDUCED),
             gnss_hz, GNSS_LOG_REDUCED}};
}

// The gnss-sdr-dev board under each GNSS log setting (neither cuts its
// stream), at the IMU limit it sets. No GNSSData: it gives the FC no fix.
std::vector<Flight> sdrFlights()
{
    std::vector<Flight> v;
    for (uint8_t log : {GNSS_LOG_DETAILED, GNSS_LOG_REDUCED})
        v.push_back({log == GNSS_LOG_DETAILED ? "gnss-sdr-dev, detailed GNSS log" : "gnss-sdr-dev, reduced GNSS log",
                     GNSS_TYPE_SDR, (double)imuRateMaxForGnss(config::IMU_RATE_MAX_HZ, GNSS_TYPE_SDR, log), 0.0, log});
    return v;
}

// The PX1105R / PX100 under each GNSS log setting, at the IMU limit it gives:
// 3840 Hz detailed, the board's own (7680 on the Beetle V2 and the V10) reduced
// (user 2026-11-30).
std::vector<Flight> px1105rFlights()
{
    std::vector<Flight> v;
    for (uint8_t log : {GNSS_LOG_DETAILED, GNSS_LOG_REDUCED})
        v.push_back({log == GNSS_LOG_DETAILED ? "PX1105R / PX100, detailed GNSS log" : "PX1105R / PX100, reduced GNSS log",
                     GNSS_TYPE_PX1105R, (double)imuRateMaxForGnss(config::IMU_RATE_MAX_HZ, GNSS_TYPE_PX1105R, log),
                     (double)config::GNSS_UPDATE_RATE, log});
    return v;
}

std::vector<Flight> flights()
{
    const double board = (double)config::IMU_RATE_MAX_HZ;
#if defined(TR_GNSS_DRIVER_MOSAIC) && TR_GNSS_DRIVER_MOSAIC
    return mosaicFlights((double)config::GNSS_UPDATE_RATE);
#elif defined(TR_GNSS_DRIVER_SDR) && TR_GNSS_DRIVER_SDR
    // The V10's gnss-sdr-dev image: the board alone, its fixes as GNSSData at
    // its 10 Hz beside its stream, and the raw-GNSS filter's records
    std::vector<Flight> v = sdrFlights();
    for (Flight& f : v) f.gnss_hz = 10.0;
    return v;
#elif defined(TR_GNSS_DRIVER_PX1105R) && TR_GNSS_DRIVER_PX1105R
    // The PX1105R image (the Tinker-Beetle V2's PX100)
    return px1105rFlights();
#elif defined(TR_GNSS_DRIVER_AUTO) && TR_GNSS_DRIVER_AUTO
    std::vector<Flight> v = {{"u-blox", GNSS_TYPE_UBLOX, board, (double)config::GNSS_UPDATE_RATE, GNSS_LOG_DETAILED}};
    if (board > (double)config::FLIGHT_STABILIZATION_ID_IMU_MAX_HZ)
        v.push_back({"u-blox, 4k dynamic", GNSS_TYPE_UBLOX,
                     (double)config::FLIGHT_STABILIZATION_ID_IMU_MAX_HZ,
                     (double)config::GNSS_UPDATE_RATE, GNSS_LOG_DETAILED});
    for (const Flight& f : mosaicFlights((double)config::GNSS_MOSAIC_UPDATE_RATE)) v.push_back(f);
    for (const Flight& f : sdrFlights()) v.push_back(f);
#if defined(TR_GNSS_AUTO_RAW) && TR_GNSS_AUTO_RAW
    // the one image also finds a PX1105R carrier on J1 (gnss_detect.h)
    for (const Flight& f : px1105rFlights()) v.push_back(f);
#endif
    return v;
#else
    return {{"u-blox", GNSS_TYPE_UBLOX, board, (double)config::GNSS_UPDATE_RATE, GNSS_LOG_DETAILED}};
#endif
}

double gnssRtcmInflow(const Flight& f)
{
    if (f.gnss == GNSS_TYPE_MOSAIC)
    {
        const double sats = 45.0, signals = 130.0;
        const double meas_epoch = 20.0 + 20.0 * sats + 12.0 * (signals - sats);
        const double meas_extra = 20.0 + 16.0 * signals;
        const double meas = gnssSbfBlock(meas_epoch) + gnssSbfBlock(meas_extra);
        const double meas_hz = (f.gnss_log == GNSS_LOG_REDUCED) ? 1.0 : f.gnss_hz;
        return meas_hz * meas + f.gnss_hz * gnssSbfBlock(96.0) + 2200.0;
    }
    if (f.gnss == GNSS_TYPE_SDR) return gnssSdrInflow();
    if (f.gnss == GNSS_TYPE_PX1105R)
    {
        // The PX1105R image (the Tinker-Beetle V2's PX100): every SkyTraq
        // message whole, each with 7 B of its own framing. 0xE5 at 20 Hz,
        // 14 B + 31 a signal: 36-45 signals measured on the open sky
        // (2026-09-26, ~1.4 kB), budgeted at 60 (the PX100 tracks L1 and L5;
        // the receiver has 55 places, and the standard image can list every
        // one: SkyTraqBinary.h kIndReleased);
        // the 0xDF (81 B) after each; subframes and channel status at a
        // budgeted 1.5 kB/s. The REDUCED log keeps an 0xE5 a second
        // (gnss_log_policy.h).
        const double e5 = 14.0 + 31.0 * 60.0 + 7.0, df = 81.0 + 7.0;
        const double e5_hz = (f.gnss_log == GNSS_LOG_REDUCED) ? 1.0 : 20.0;
        return e5_hz * gnssSbfBlock(e5) + 20.0 * gnssSbfBlock(df) + 1500.0;
    }
    return 0.0;
}

// RAW_GNSS_EKF_MSG: the raw-GNSS filter's state (#1600), 10 a second where
// it runs (config.h TR_RAW_GNSS_SHADOW: the mosaic-only image, where it is
// the one navigation filter, and the other raw images), and the attitude
// 1-sigma and IMU biases beside each state record (RAW_GNSS_ATT_MSG). The
// mosaic-G5's driver hands over no fixes to check (GNSS_CHECK_MSG, #1508), so
// none here. The clock line (GNSS_CLOCK_MSG) once a second, and the heading
// from thrust (HEADING_FIT_MSG) once a second in flight: the mosaic-G5's
// fused 10 Hz taken a second apart (heading_fit_period_s). (The retired
// Beetle V1's LC86G also checked each of its 10 Hz fixes.)
double rawGnssShadowInflow()
{
#if TR_RAW_GNSS_SHADOW
    return framed(sizeof(RawGnssEkfData), 10.0) + framed(sizeof(RawGnssAttData), 10.0)
         + framed(sizeof(GnssCheckData), 0.0)    // no fixes to check
         + framed(sizeof(GnssClockData), 1.0)    // the 1PPS line, once a second
         + framed(sizeof(HeadingFitData), 1.0);  // the heading from thrust, an epoch a second in flight
#else
    return 0.0;
#endif
}

// PAD_CONTEXT_MSG: written once, from 6 s after launch -- inside a guided
// coast -- one record each config::PAD_CONTEXT_PERIOD_MS, at worst all the
// largest kind's. Not steady: about 1.5 s of it. Zero where there is no
// raw-GNSS filter (the flight loop's one PCX_CAL record is noise). The
// gnss-sdr-dev and PX1105R / PX100 images' carries their ephemerides too
// (PadEphRelay.h encodes the PX1105R's); the mosaic-only image's does not
// (the receiver's own navigation blocks are in the log's SBF). Counted for
// every image all the same: the covariance's record is the larger.
double padContextBurst()
{
#if TR_RAW_GNSS_SHADOW
    const size_t largest = sizeof(PadContextHeader)
                         + std::max({sizeof(PadContextNav), padContextCovWireSize(PCX_COV_PER_PART),
                                     padContextSurveyWireSize(PCX_SURVEY_PER_PART), PCX_EPH_MAX_FRAME});
    return framed(largest, 1000.0 / (double)config::PAD_CONTEXT_PERIOD_MS);
#else
    return 0.0;
#endif
}

// The link: I2S_SAMPLE_RATE samples/s x 4 B (16-bit stereo).
constexpr double kLinkBytesPerSec = (double)config::I2S_SAMPLE_RATE * 4.0;

// Steady-state inflow during a GUIDED coast at the fastest IMU rate the flight
// flies (IMU_RATE_MAX_HZ, or the receiver's lower limit: a fixed rate or a
// dynamic mode's boost) — the worst case, and the phase flight stabilization telemetry
// exists for. Built once per board, for each receiver its image flies.
// High-rate ID record: 500 Hz only when the IMU log rate is the normal
// 4k-dynamic (<=3840 Hz) setting; the 8k-dynamic/raw case skips it to keep the
// flash guard. KEEP IN STEP with FLIGHT_STABILIZATION_ID_RATE_HZ/FLIGHT_STABILIZATION_ID_IMU_MAX_HZ.
double flightStabilizationIdInflow(const Flight& f)
{
    if (f.imu_hz > (double)config::FLIGHT_STABILIZATION_ID_IMU_MAX_HZ)
        return 0.0;
    return framed(sizeof(FlightStabilizationIdData), (double)config::FLIGHT_STABILIZATION_ID_RATE_HZ);
}

// The board's magnetometer. An MMC5983MA at its 200 Hz setting makes 210 to 224
// samples a second, part to part (Beetle V3 and V7 boards); 225 is the data
// sheet's maximum at that bandwidth. The I2C parts are read at 100 Hz.
constexpr double kMagHz = board_pins::USE_MMC5983MA ? 225.0 : 100.0;
constexpr size_t kMagBytes = board_pins::USE_MMC5983MA ? sizeof(MMC5983MAData) : sizeof(IIS2MDCData);

double guidedCoastInflow(const Flight& f)
{
    return imuBatched(f.imu_hz)
         + framed(sizeof(NonSensorData),   (double)config::NON_SENSOR_UPDATE_RATE)
         + framed(sizeof(BMP585Data),      (double)config::BMP585_UPDATE_RATE)
         + framed(sizeof(FlightStabilizationTelemData), (double)config::FLIGHT_STABILIZATION_TELEM_RATE_HZ)
         // Final actuator command/pulse record, 5 Hz in flight.  The 250 Hz
         // flight stabilization frame cannot grow (that would exceed the 95%
         // guard); this is the explicit final-actuator record, 22 B payload.
         + framed(sizeof(FinStatusData), (double)config::FIN_STATUS_RATE_HZ)
         + flightStabilizationIdInflow(f)
         + framed(sizeof(FlightSnapshotData), 10.0)
         + framed(kMagBytes,               kMagHz)
         + framed(sizeof(GNSSData),        f.gnss_hz)
         // #1154 item 4: the FC's camera truth. Counted here because that is
         // the whole reason it is a 5 Hz message and not a byte in the 500 Hz
         // NonSensorData — the byte version measured 95.06% and tripped the
         // line below. A stream the budget does not know about is how this
         // block went stale twice before.
         + framed(sizeof(FcStatusData),    (double)config::FC_STATUS_RATE_HZ)
         + framed(sizeof(Ism6TempData),    1.0)   // the IMU's die temperature
         + gnssRtcmInflow(f)
         + (f.gnss == GNSS_TYPE_SDR ? gnssSdrAidInflow() : 0.0)
         + rawGnssShadowInflow()
         // Staging / air start: the tilt forecast's flight record, 10 a
         // second from launch to apogee on every flight (its phase-change
         // records are a handful a flight).
         + framed(sizeof(PyroAscentTraceData), 1000.0 / (double)PYRO_ASCENT_TRACE_MS)
         + 220.0;   // POWERData, ~15 Hz
}

// The OC's flash. The OC logs what the link brings as it arrives, framed as
// it came, except the IMU: it unpacks each ISM6_BATCH_MSG into one framed
// ISM6HG256_MSG a sample. So the log is the link's streams with the IMU at a
// whole frame a sample. The OC drains its RAM ring to NAND at ~310 kB/s
// (TR_LogToFlash.h, a 2026-07-09 bench on an earlier board; the V9's own has
// not been measured); a log that outruns that fills the ring and loses data.
// The model against the Goblin's log of 2026-10-16 (the V9 at 3840 Hz with
// the full SBF): 221 kB/s, IMU 115, SBF 60, NonSensor 30.
constexpr double kOcFlashDrainBytesPerSec = 310000.0;

double imuLogged(double rate_hz)
{
    return framed(sizeof(ISM6HG256Data), rate_hz);
}

double logInflow(const Flight& f)
{
    return guidedCoastInflow(f) - imuBatched(f.imu_hz) + imuLogged(f.imu_hz);
}

// ---------------------------------------------------------------- the queue (#1801)
// Every record takes one entry of the FC's I2S queue (config::I2S_TX_QUEUE_LEN)
// whatever its size, and enqueueI2STx drops one that finds it full (#1800
// counts them). The rows above compare byte rates only, so a burst could fill
// the queue with every average well inside. The burst the flight loop makes is
// a GNSS driver's log ring drained at once: before #1801 it took 8 frames a
// pass, each frame its records, at a few thousand passes a second, so a full
// ring (at the boot, or behind a stall) was on the queue in a few ms. Now it
// takes a frame only while fewer than GnssLogDrain::kMaxQueued records wait
// (gnss_log_drain_policy.h), and the backlog waits in the ring.
//
// The model, FIFO: whatever is on the queue goes out at the link's rate, and
// the steady streams' records queue behind it meanwhile. A burst of B records,
// B_bytes on the link, peaks at max(B, m B_bytes / L), m the steady records a
// second and L the link's rate. The steady IMU goes as a partial batch every
// loop pass (a V9 bench drain held about one sample a pass, at ~3760 passes a
// second: main.cpp), so its batches a second are the fewer of its rate and the
// passes; the byte rows above keep the half-full batches, which add ~7 % of
// the link at 3840 Hz when they are not.
constexpr double kLoopPassesPerSec = 3760.0;   // the V9's flight loop (main.cpp); the S3's is slower
constexpr double kSdrRingBytes = 32768.0;      // TR_GNSSReceiverSdr_Serial.h kRingBytes
constexpr double kPx1105rRingBytes = 24576.0;  // TR_GNSSReceiverPX1105R_Serial.h kRingBytes
constexpr double kMosaicRingBytes = 24576.0;   // TR_GNSSReceiverMosaic_Serial.h kRingBytes
// (tests/unit/test_gnss_log_drain_wiring.py holds these to the drivers')

struct FrameKind
{
    double hz;      // frames a second
    double bytes;   // each
};

// The receiver's frames the log keeps, as the inflow above budgets them; the
// sizes of the mosaic-G5's status blocks (100 B) and the PX1105R's subframes
// and channel status (40 B) are this model's, the budget giving their bytes a
// second only. With the REDUCED log the driver's ring still holds every frame
// (the cut comes after the take), so a full ring's records here are too many
// for it: the "without the throttle" figure only, which is not asserted.
std::vector<FrameKind> gnssFrameMix(const Flight& f)
{
    if (f.gnss == GNSS_TYPE_MOSAIC)
    {
        const double sats = 45.0, signals = 130.0;
        const double meas_hz = (f.gnss_log == GNSS_LOG_REDUCED) ? 1.0 : f.gnss_hz;
        // the status blocks' 2.2 kB/s as 100 B blocks
        return {{meas_hz, 20.0 + 20.0 * sats + 12.0 * (signals - sats)}, {meas_hz, 20.0 + 16.0 * signals},
                {f.gnss_hz, 96.0}, {22.0, 100.0}};
    }
    if (f.gnss == GNSS_TYPE_SDR)
    {
        // each epoch's three MSM7 (the observables shared) and its 4001; the
        // fix; the ephemerides
        const double obs = 32.0;
        return {{300.0, 22.0 + 6.0 + 15.0 * obs / 3.0}, {100.0, 78.0}, {10.0, 53.0}, {obs / 30.0, 70.0}};
    }
    if (f.gnss == GNSS_TYPE_PX1105R)
    {
        const double e5_hz = (f.gnss_log == GNSS_LOG_REDUCED) ? 1.0 : 20.0;
        // the subframes' and channel status's 1.5 kB/s as 40 B frames
        return {{e5_hz, 14.0 + 31.0 * 60.0 + 7.0}, {20.0, 81.0 + 7.0}, {1500.0 / 40.0, 40.0}};
    }
    return {};
}

double ringBytes(const Flight& f)
{
    return f.gnss == GNSS_TYPE_MOSAIC  ? kMosaicRingBytes
         : f.gnss == GNSS_TYPE_SDR     ? kSdrRingBytes
         : f.gnss == GNSS_TYPE_PX1105R ? kPx1105rRingBytes
                                       : 0.0;
}

// An ESP-IDF no-split ring item: 8 B of header, then the 4 B time and the
// frame, rounded up to 4 B
double ringItemBytes(double frame) { return 8.0 + 4.0 * std::ceil((4.0 + frame) / 4.0); }
double recordsOf(double frame) { return std::ceil(frame / (double)GNSS_RTCM_MAX_CHUNK); }

struct Burst
{
    double records = 0.0;      // queue entries
    double link_bytes = 0.0;   // what they take on the link, framed
};

// A full ring of the receiver's frames, handed to the queue at once (the
// flight loop before #1801)
Burst fullRing(const Flight& f)
{
    double ring_rate = 0.0, recs_rate = 0.0, link_rate = 0.0;
    for (const FrameKind& k : gnssFrameMix(f))
    {
        ring_rate += k.hz * ringItemBytes(k.bytes);
        recs_rate += k.hz * recordsOf(k.bytes);
        link_rate += k.hz * gnssSbfBlock(k.bytes);
    }
    Burst b;
    if (ring_rate <= 0.0)
        return b;
    const double held_s = ringBytes(f) / ring_rate;   // the seconds of frames a full ring holds
    b.records = held_s * recs_rate;
    b.link_bytes = held_s * link_rate;
    return b;
}

// What the throttle lets on the queue at most: a frame taken with one record
// short of kMaxQueued waiting, and its records, every one a full record
Burst throttledBurst(const Flight& f)
{
    Burst b;
    if (ringBytes(f) <= 0.0)
        return b;
    b.records = (double)(GnssLogDrain::kMaxQueued - 1) + recordsOf((double)GNSS_SBF_MAX_FRAME);
    b.link_bytes = b.records * (double)(MAX_PAYLOAD + kFrameOverhead);
    return b;
}

// The steady records a second of guidedCoastInflow's streams. KEEP IN STEP
// with it: each framed() there is one record a time here.
double guidedCoastRecords(const Flight& f)
{
    double recs = std::min(f.imu_hz, kLoopPassesPerSec)   // a partial IMU batch every pass
                + (double)config::NON_SENSOR_UPDATE_RATE + (double)config::BMP585_UPDATE_RATE
                + (double)config::FLIGHT_STABILIZATION_TELEM_RATE_HZ + 10.0 + kMagHz + f.gnss_hz
                + (f.imu_hz <= (double)config::FLIGHT_STABILIZATION_ID_IMU_MAX_HZ
                       ? (double)config::FLIGHT_STABILIZATION_ID_RATE_HZ : 0.0)
                + (double)config::FC_STATUS_RATE_HZ + 1.0
                + 1000.0 / (double)PYRO_ASCENT_TRACE_MS   // the tilt forecast's record
                + 15.0;   // POWERData
    for (const FrameKind& k : gnssFrameMix(f))
        recs += k.hz * recordsOf(k.bytes);
    if (f.gnss == GNSS_TYPE_SDR)
        recs += 10.0 + 5.0 + 4.0 + 0.1 + 1.0;   // the 4002 frames sent to the board, its clock line
#if TR_RAW_GNSS_SHADOW
    recs += 10.0 + 10.0 + 1.0 + 1.0;   // the raw filter's state, attitude, clock line and heading fit
#endif
    return recs;
}

// The most entries the queue holds after a burst (FIFO, above)
double queuePeak(const Flight& f, const Burst& b)
{
    return std::max(b.records, guidedCoastRecords(f) * b.link_bytes / kLinkBytesPerSec);
}

}  // namespace

TEST(I2SLinkBudget, GuidedCoastLeavesRealHeadroom) {
    for (const Flight& f : flights())
    {
        const double inflow = guidedCoastInflow(f);
        const double used   = inflow / kLinkBytesPerSec;

        // 95% is the line. Below it there is room for jitter and for the burst
        // traffic this steady-state sum ignores (config readback, OTA chunks, the
        // snapshot cadence changing); above it, enqueueI2STx starts dropping and
        // says nothing.  At FLIGHT_STABILIZATION_TELEM_RATE_HZ 500 this was 0.986.
        EXPECT_LT(used, 0.95)
            << "with the " << f.receiver << " at " << f.imu_hz << " Hz IMU, "
            << "guided-coast inflow " << inflow << " B/s is " << (used * 100.0)
            << "% of the " << kLinkBytesPerSec << " B/s link. A struct on the link "
            << "grew, or a rate went up — re-derive the budget block in config.h "
            << "and bring this back under the line.";
    }
}

TEST(I2SLinkBudget, ThePadContextFitsInAGuidedCoast) {
    // Its burst on top of the steady state: it must not push the coast it
    // lands in over the line either.
    for (const Flight& f : flights())
    {
        const double inflow = guidedCoastInflow(f) + padContextBurst();
        const double used   = inflow / kLinkBytesPerSec;
        EXPECT_LT(used, 0.95)
            << "with the " << f.receiver << ", a guided coast with the pad context's burst is "
            << (used * 100.0) << "% of the link: lengthen config::PAD_CONTEXT_PERIOD_MS.";
    }
}

TEST(I2SLinkBudget, TheDominantStreamIsTheIMU) {
    // Sanity on the shape of the budget: if anything ever outgrows the IMU
    // stream, the tuning advice in config.h (and the bench gauges it names)
    // is pointing at the wrong thing. With the mosaic-G5 its SBF is the other
    // big stream, about the IMU's size at 3840 Hz, and config.h names both;
    // the gnss-sdr-dev board's RTCM3 and the PX1105R's / PX100's SkyTraq are
    // the same kind of stream.
    for (const Flight& f : flights())
    {
        const double imu = imuBatched(f.imu_hz);
        const bool raw_stream = f.gnss == GNSS_TYPE_MOSAIC || f.gnss == GNSS_TYPE_SDR
                             || f.gnss == GNSS_TYPE_PX1105R;
        const double big = imu + (raw_stream ? gnssRtcmInflow(f) : 0.0);
        EXPECT_GT(big, guidedCoastInflow(f) * 0.5) << f.receiver;
    }
}

TEST(I2SLinkBudget, NonGuidedFlightHasMoreRoomStill) {
    // FlightStabilizationTelem is only emitted while flight stabilization is active, so an unguided
    // flight is strictly cheaper.  Stated so the guided case is understood as
    // the binding one rather than the only one.
    for (const Flight& f : flights())
    {
        const double guided   = guidedCoastInflow(f);
        const double unguided = guided - framed(sizeof(FlightStabilizationTelemData),
                                                (double)config::FLIGHT_STABILIZATION_TELEM_RATE_HZ);
        EXPECT_LT(unguided, guided);
        EXPECT_LT(unguided / kLinkBytesPerSec, 0.95) << f.receiver;
    }
}

TEST(I2SLinkBudget, TheMosaicFliesUnderTheImuLimitItsLogSets) {
    // Where an image can fly the mosaic-G5: with the detailed GNSS log the
    // IMU limit it sets (3840 Hz) is what keeps its SBF from crowding the
    // link; with the reduced log the IMU flies the board's own limit and the
    // SBF left is a few kB/s. Either way the coast stays well under the line.
    for (const Flight& f : flights())
    {
        if (f.gnss != GNSS_TYPE_MOSAIC) continue;
        if (f.gnss_log == GNSS_LOG_DETAILED)
            EXPECT_LE(f.imu_hz, (double)IMU_RATE_MAX_HZ_MOSAIC);
        else
            EXPECT_EQ(f.imu_hz, (double)config::IMU_RATE_MAX_HZ);
        const double used = guidedCoastInflow(f) / kLinkBytesPerSec;
        EXPECT_LT(used, 0.75) << f.receiver << " at " << f.imu_hz << " Hz IMU: " << (used * 100.0) << "%";
    }
}

TEST(I2SLinkBudget, TheReducedGnssLogIsAFewKilobytesASecond) {
    // PVTGeodetic at 20 Hz, the status, and the raw measurements once a
    // second, against all of it every epoch: what the reduced log buys.
    for (const Flight& f : flights())
    {
        if (f.gnss != GNSS_TYPE_MOSAIC) continue;
        Flight detailed = f, reduced = f;
        detailed.gnss_log = GNSS_LOG_DETAILED;
        reduced.gnss_log  = GNSS_LOG_REDUCED;
        EXPECT_LT(gnssRtcmInflow(reduced), 10000.0) << f.receiver;
        EXPECT_GT(gnssRtcmInflow(detailed), 80000.0) << f.receiver;
    }
}

TEST(OcFlashBudget, EveryPx1105rFlightFitsTheDrain) {
    // The Tinker-Beetle V2's PX100 (user 2026-11-30): the detailed log at
    // 3840 Hz and the reduced one at the board's 7680, each under 95 % of the
    // OC's drain (itself an estimate from an earlier board). The detailed log
    // at 7680 is not flown (imuRateMaxForGnss); printed for the record.
    for (const Flight& f : flights())
    {
        if (f.gnss != GNSS_TYPE_PX1105R) continue;
        const double used = logInflow(f) / kOcFlashDrainBytesPerSec;
        std::printf("[ flash budget ] %s at %.0f Hz IMU: %.0f B/s, %.1f %% of the OC's drain\n",
                    f.receiver, f.imu_hz, logInflow(f), used * 100.0);
        EXPECT_LT(used, 0.95) << f.receiver << " at " << f.imu_hz << " Hz IMU logs " << logInflow(f)
                              << " B/s, " << (used * 100.0) << "% of the OC's flash drain";
        if (f.gnss_log != GNSS_LOG_DETAILED || config::IMU_RATE_MAX_HZ <= f.imu_hz) continue;
        Flight top = f;
        top.imu_hz = (double)config::IMU_RATE_MAX_HZ;
        std::printf("[ flash budget ] (not flown) %s at %.0f Hz IMU: %.0f B/s, %.1f %% of the OC's drain\n",
                    top.receiver, top.imu_hz, logInflow(top), logInflow(top) / kOcFlashDrainBytesPerSec * 100.0);
    }
}

TEST(OcFlashBudget, EveryMosaicFlightFitsTheDrain) {
    // The flash, not the link, is what the detailed log runs out of at 8k:
    // each setting at the IMU limit it gives keeps the log under 95 % of the
    // OC's drain. On the V9, in a guided coast at 7680 Hz, the reduced log is
    // ~94 % (its SBF budgeted at 130 signals) where a u-blox flight is ~91 %,
    // so the margin is thin, and the drain is an estimate.
    for (const Flight& f : flights())
    {
        if (f.gnss != GNSS_TYPE_MOSAIC) continue;
        const double used = logInflow(f) / kOcFlashDrainBytesPerSec;
        EXPECT_LT(used, 0.95) << f.receiver << " at " << f.imu_hz << " Hz IMU logs " << logInflow(f)
                              << " B/s, " << (used * 100.0) << "% of the OC's flash drain";
    }
}

TEST(OcFlashBudget, TheDetailedLogAtTheBoardsTopRateWouldOutrunIt) {
    // Why the detailed log holds the IMU at 3840 Hz: every SBF block beside
    // the board's own top rate is more than the OC's flash takes.
    for (const Flight& f : flights())
    {
        if (f.gnss != GNSS_TYPE_MOSAIC || f.gnss_log != GNSS_LOG_DETAILED) continue;
        if (config::IMU_RATE_MAX_HZ <= IMU_RATE_MAX_HZ_MOSAIC) continue;
        Flight top = f;
        top.imu_hz = (double)config::IMU_RATE_MAX_HZ;
        EXPECT_GT(logInflow(top), kOcFlashDrainBytesPerSec) << logInflow(top);
    }
}

TEST(I2SLinkBudget, TheSdrBoardFliesUnderItsImuLimit) {
    // The gnss-sdr-dev board's 100 Hz RTCM3 (~71 kB/s with the framing,
    // budgeted at 32 observables) and the flight computer's 4002 frames to it
    // (~1.0 kB/s) beside the IMU at 3840 Hz, whatever the GNSS log setting:
    // the link well under the line, the OC's flash under 95 % of its drain.
    // Measured on the V10 with 18 observables: 42.5 kB/s of frames
    // (2026-11-02).
    for (const Flight& f : flights())
    {
        if (f.gnss != GNSS_TYPE_SDR) continue;
        EXPECT_LE(f.imu_hz, (double)IMU_RATE_MAX_HZ_SDR);
        EXPECT_GT(gnssRtcmInflow(f), 55000.0);
        EXPECT_LT(gnssRtcmInflow(f), 80000.0);
        const double link = guidedCoastInflow(f) / kLinkBytesPerSec;
        EXPECT_LT(link, 0.75) << f.receiver << " at " << f.imu_hz << " Hz IMU: " << (link * 100.0) << "% of the link";
        const double flash = logInflow(f) / kOcFlashDrainBytesPerSec;
        EXPECT_LT(flash, 0.95) << f.receiver << " at " << f.imu_hz << " Hz IMU logs " << logInflow(f)
                               << " B/s, " << (flash * 100.0) << "% of the OC's flash drain";
        std::printf("[ link budget ] %s at %.0f Hz with the 4002 frames to the board: link %.1f %%, "
                    "OC flash %.1f %% (%.0f B/s)\n",
                    f.receiver, f.imu_hz, link * 100.0, flash * 100.0, logInflow(f));
    }
}

TEST(I2SLinkBudget, TheFramesToTheSdrBoardAreCountedForItAlone) {
    // The 4002 frames and the board's clock line: ~1.0 kB/s on the link,
    // counted only where the board flies. The frames alone are under the
    // plan's 10 kB/s for the board's UART.
    EXPECT_NEAR(gnssSdrAidInflow(), 1035.7, 1.0);
    EXPECT_LT(10.0 * 36.0 + 5.0 * 52.0 + 4.0 * 22.0 + 0.1 * 34.0, 10000.0);
    for (const Flight& f : flights())
    {
        Flight none = f;
        none.gnss = GNSS_TYPE_NONE;
        const double with = guidedCoastInflow(f) - gnssRtcmInflow(f);
        const double without = guidedCoastInflow(none) - gnssRtcmInflow(none);
        EXPECT_NEAR(with - without, f.gnss == GNSS_TYPE_SDR ? gnssSdrAidInflow() : 0.0, 1e-6) << f.receiver;
    }
}

TEST(OcFlashBudget, TheSdrBoardAtTheBoardsTopRateWouldOutrunIt) {
    // Why the board holds the IMU at 3840 Hz: its stream beside the 8k rates
    // is more than the OC's flash takes.
    for (const Flight& f : flights())
    {
        if (f.gnss != GNSS_TYPE_SDR || config::IMU_RATE_MAX_HZ <= IMU_RATE_MAX_HZ_SDR) continue;
        Flight top = f;
        top.imu_hz = (double)config::IMU_RATE_MAX_HZ;
        EXPECT_GT(logInflow(top), kOcFlashDrainBytesPerSec) << logInflow(top);
    }
}

#if defined(TR_BOARD_V9) && TR_BOARD_V9
TEST(OcFlashBudget, TheModelGivesTheGoblinsLog) {
    // The log model against the Goblin's measured 221 kB/s (3840 Hz, the
    // SBF it carried, 60 kB/s, unguided): within 2 %.
    Flight f = {"mosaic-G5", GNSS_TYPE_MOSAIC, 3840.0, (double)config::GNSS_MOSAIC_UPDATE_RATE, GNSS_LOG_DETAILED};
    const double model = logInflow(f) - gnssRtcmInflow(f) + 60000.0
                       - framed(sizeof(FlightStabilizationTelemData), (double)config::FLIGHT_STABILIZATION_TELEM_RATE_HZ)
                       - framed(sizeof(FinStatusData), (double)config::FIN_STATUS_RATE_HZ)
                       - flightStabilizationIdInflow(f);
    EXPECT_NEAR(model, 221000.0, 221000.0 * 0.02) << model;
}
#endif

TEST(I2SLinkBudget, TheRawFilterIsCountedWhereItRuns) {
    // Its state, attitude, clock and heading records (and its pad context) on
    // every image that runs it: the mosaic-only image, where it is the one
    // navigation filter, and the other raw images. Nowhere else.
#if TR_RAW_GNSS_SHADOW
    EXPECT_GT(rawGnssShadowInflow(), 0.0);
    EXPECT_GT(padContextBurst(), 0.0);
#else
    EXPECT_EQ(rawGnssShadowInflow(), 0.0);
    EXPECT_EQ(padContextBurst(), 0.0);
#endif
}

#if TR_RAW_GNSS_SHADOW && defined(TR_GNSS_DRIVER_MOSAIC) && TR_GNSS_DRIVER_MOSAIC
TEST(I2SLinkBudget, TheMosaicRawFilterFitsBothLogSettings) {
    // The mosaic-only image with its raw-GNSS filter: the detailed GNSS log at
    // its 3840 Hz and the reduced one at the board's top rate (the V9's 7680;
    // the V8's own top is 3840, so a V8 flies 3840 either way),
    // each with the filter's records and its pad context, on the link and on
    // the OC's flash. On the V9 the reduced log at 7680 is the thin one (the
    // drain model's ~94 %, as a u-blox flight's). The detailed log at a top
    // rate above 3840 is not a flight the image can fly (imuRateMaxForGnss
    // holds it there); its figures are printed for the record, not asserted.
    for (const Flight& f : flights())
    {
        const double link = (guidedCoastInflow(f) + padContextBurst()) / kLinkBytesPerSec;
        const double flash = logInflow(f) / kOcFlashDrainBytesPerSec;
        std::printf("[ link budget ] %s at %.0f Hz with the raw-GNSS filter: link %.1f %% (with the pad context), "
                    "OC flash %.1f %% (%.0f B/s)\n",
                    f.receiver, f.imu_hz, link * 100.0, flash * 100.0, logInflow(f));
        EXPECT_LT(link, 0.95) << f.receiver;
        EXPECT_LT(flash, 0.95) << f.receiver;
    }
    for (const Flight& f : flights())
    {
        if (f.gnss_log != GNSS_LOG_DETAILED || config::IMU_RATE_MAX_HZ <= f.imu_hz) continue;
        Flight top = f;
        top.imu_hz = (double)config::IMU_RATE_MAX_HZ;
        std::printf("[ link budget ] (not flown) %s at %.0f Hz with the raw-GNSS filter: link %.1f %%, "
                    "OC flash %.1f %% (%.0f B/s)\n",
                    top.receiver, top.imu_hz, (guidedCoastInflow(top) + padContextBurst()) / kLinkBytesPerSec * 100.0,
                    logInflow(top) / kOcFlashDrainBytesPerSec * 100.0, logInflow(top));
    }
}
#endif

#if TR_RAW_GNSS_SHADOW && defined(TR_GNSS_DRIVER_SDR) && TR_GNSS_DRIVER_SDR
TEST(I2SLinkBudget, TheSdrRawFilterFitsBothLogSettings) {
    // The V10's gnss-sdr-dev image: the board's 100 Hz stream (neither log
    // setting cuts it), its 4002 frames, its fixes as GNSSData at 10 Hz and
    // the raw-GNSS filter's records and pad context, at the IMU limit the
    // board sets (imuRateMaxForGnss), on the link and on the OC's flash.
    for (const Flight& f : flights())
    {
        const double link = (guidedCoastInflow(f) + padContextBurst()) / kLinkBytesPerSec;
        const double flash = logInflow(f) / kOcFlashDrainBytesPerSec;
        std::printf("[ link budget ] %s at %.0f Hz with the raw-GNSS filter: link %.1f %% (with the pad context), "
                    "OC flash %.1f %% (%.0f B/s)\n",
                    f.receiver, f.imu_hz, link * 100.0, flash * 100.0, logInflow(f));
        EXPECT_LT(link, 0.95) << f.receiver;
        EXPECT_LT(flash, 0.95) << f.receiver;
    }
}
#endif

TEST(I2SLinkBudget, FlightStabilizationRateDividesTheNonSensorRate) {
    // The emit is a modulo counter inside the NonSensor TX block, so a rate
    // that does not divide it silently emits at the wrong cadence rather than
    // failing.  config.h static_asserts this too; pinned here as well because
    // the consequence is a wrong number in the log, not a build error.
    EXPECT_EQ(config::NON_SENSOR_UPDATE_RATE % config::FLIGHT_STABILIZATION_TELEM_RATE_HZ, 0u);
    EXPECT_LE(config::FLIGHT_STABILIZATION_TELEM_RATE_HZ, config::NON_SENSOR_UPDATE_RATE);
}

TEST(I2SLinkBudget, TheFcRunsTheSharedLinkRate) {
    // The OC takes its slave rate from I2S_LINK_SAMPLE_RATE_HZ directly; the
    // FC spells the number out (its config.h is included without the shared
    // header). main.cpp static_asserts the pair; pinned here too, per board.
    EXPECT_EQ(config::I2S_SAMPLE_RATE, I2S_LINK_SAMPLE_RATE_HZ);
}

// #1801: the queue's depth, not only the link's rate. With the drain taking a
// GNSS frame only while the queue is shallow, a burst from a full driver ring
// stays inside the queue with a tenth to spare, the steady streams queued
// behind it. Without it (the 8 frames a pass alone) the GNSS board's ring came
// to about 520 entries on the V10 board, past the queue's 512.
TEST(I2SQueueDepth, AFullDriverRingFitsTheQueue) {
    const double cap = 0.9 * (double)config::I2S_TX_QUEUE_LEN;
    for (const Flight& f : flights())
    {
        const double before = queuePeak(f, fullRing(f));
        const double now = queuePeak(f, throttledBurst(f));
        std::printf("[queue] %-40s ring %5.0f B: peak %4.0f of %u with the drain throttled (%3.0f %%), %4.0f without "
                    "(%3.0f %%); %.0f records/s steady\n",
                    f.receiver, ringBytes(f), now, (unsigned)config::I2S_TX_QUEUE_LEN,
                    100.0 * now / config::I2S_TX_QUEUE_LEN, before, 100.0 * before / config::I2S_TX_QUEUE_LEN,
                    guidedCoastRecords(f));
        EXPECT_LT(now, cap) << f.receiver;
    }
}

// The throttle's bound is the queue's, whatever the receiver: a frame is taken
// only with room for its records and the steady ones behind them
TEST(I2SQueueDepth, TheThrottleLeavesTheQueueRoom) {
    EXPECT_GT(GnssLogDrain::kMaxQueued, recordsOf((double)GNSS_SBF_MAX_FRAME));   // a whole frame can go
    EXPECT_LT((double)GnssLogDrain::kMaxQueued + recordsOf((double)GNSS_SBF_MAX_FRAME),
              0.25 * (double)config::I2S_TX_QUEUE_LEN);
    EXPECT_TRUE(GnssLogDrain::mayTake(0));
    EXPECT_TRUE(GnssLogDrain::mayTake(GnssLogDrain::kMaxQueued - 1));
    EXPECT_FALSE(GnssLogDrain::mayTake(GnssLogDrain::kMaxQueued));
    EXPECT_EQ(GnssLogDrain::kFramesPerPass, 8);
}

// The model's own arithmetic, on a ring that holds exactly two frames
TEST(I2SQueueDepth, ARingItemIsItsHeaderTimeAndFrameRoundedUp) {
    EXPECT_EQ(ringItemBytes(88.0), 8.0 + 92.0);
    EXPECT_EQ(ringItemBytes(89.0), 8.0 + 96.0);
    EXPECT_EQ(recordsOf((double)GNSS_RTCM_MAX_CHUNK), 1.0);
    EXPECT_EQ(recordsOf((double)GNSS_RTCM_MAX_CHUNK + 1.0), 2.0);
}

// #1801: where this image flies the PX1105R, the IMU limit its log sets:
// 3840 Hz with the detailed log on a board that flies faster, the board's own
// with the reduced log (imuRateMaxForGnss)
TEST(I2SLinkBudget, ThePx1105rFliesUnderTheImuLimitItsLogSets) {
    int seen = 0;
    for (const Flight& f : flights())
    {
        if (f.gnss != GNSS_TYPE_PX1105R)
            continue;
        seen++;
        const double board = (double)config::IMU_RATE_MAX_HZ;
        if (f.gnss_log == GNSS_LOG_DETAILED)
            EXPECT_EQ(f.imu_hz, std::min(board, 3840.0)) << f.receiver;
        else
            EXPECT_EQ(f.imu_hz, board) << f.receiver;
    }
#if (defined(TR_GNSS_DRIVER_PX1105R) && TR_GNSS_DRIVER_PX1105R) || (defined(TR_GNSS_AUTO_RAW) && TR_GNSS_AUTO_RAW)
    EXPECT_EQ(seen, 2);   // both log settings budgeted where the image flies it
#else
    EXPECT_EQ(seen, 0);
#endif
}
