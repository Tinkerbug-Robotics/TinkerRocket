#ifndef SENSORCOLLECTOR_H
#define SENSORCOLLECTOR_H

#include <cstdint>
#include <driver/i2c_master.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <TR_ISM6HG256.h>
#include <TR_BMP585.h>
#include <TR_MMC5983MA.h>
// Magnetometer driver is a compile-time seam as well (#1312).  rocket-computer
// V8+ carries an ST IIS2MDC; the V10's U3 is a QST QMC5883P, as the Beetle
// V1's was (#797).  TR_QMC5883P mirrors TR_IIS2MDC's call surface — begin / configure
// / readRawXYZ / setHardIronOffset — and hands out the same int16 counts into
// the same IIS2MDCData, so the selection is the type alone and the slot keeps
// its IIS2MDC name everywhere downstream (isIIS2MDCActive, IIS2MDC_MSG, the
// mag_cal NVS record, ...).  What the counts MEAN differs — 100/3750 µT/LSB
// against 0.15 — and that is published once, as SensorCollector::magType() /
// magLsbToUt() below, for the converter, the calibrator, the sim and the
// OUT_STATUS_QUERY stamp to read instead of each carrying its own #ifdef.
// Projects opt in with add_compile_definitions(TR_MAG_DRIVER_QMC5883P=1);
// default is the IIS2MDC, unchanged.
//
// #1590: TR_MAG_DRIVER_AUTO=1 puts TR_MagAuto in the slot instead — the
// V9/V10 image, whose two boards fit different chips on the same pins.  It
// probes for either at begin(), so which chip it is, and so its count scale,
// are known only after begin(): read them through magType() / magLsbToUt(),
// which every build provides, never from a compile-time constant.
#if defined(TR_MAG_DRIVER_AUTO) && TR_MAG_DRIVER_AUTO
#include "mag_auto_driver.h"
#elif defined(TR_MAG_DRIVER_QMC5883P) && TR_MAG_DRIVER_QMC5883P
#include <TR_QMC5883P.h>
#else
#include <TR_IIS2MDC.h>
#endif
#include "iis2mdc_poll_gate.h"
#include "baro_restart_policy.h"
#include "ism6_fifo_decoder.h"
#include "imu_sample_clock.h"
// GNSS driver is a compile-time seam: the rocket-computer boards carry a
// u-blox receiver, a V9 can fly a Septentrio mosaic-G5 on J1 instead of its
// u-blox carrier, and the Tinker-Beetle V2 carries a SkyTraq PX100 (the
// PX1105R driver). Every driver exposes the identical
// begin/pollNewPVT/getGNSSData surface and produces the same GNSSData, so the
// selection is the type alone. Projects opt in with
// add_compile_definitions(TR_GNSS_DRIVER_MOSAIC=1) or
// TR_GNSS_DRIVER_PX1105R=1 at project level (same pattern as
// TR_FLIGHT_STABILIZATION_AVAILABLE); default is u-blox, unchanged. (The Beetle V1's
// Quectel LC86G driver was retired with that board.)
//
// TR_GNSS_DRIVER_AUTO=1 puts TR_GNSSAuto in the slot instead: the V9 and V10
// images, whose J1 takes the u-blox carrier, the mosaic-G5 harness or the
// gnss-sdr-dev board (which this logs and does not navigate on). It finds
// the receiver at begin() (gnss_auto_driver.h), so which one it is, and what
// follows from it, are known only after begin(): read them through
// gnssType(), never from a compile-time constant.
//
// TR_GNSS_DRIVER_SDR=1 puts TinkerRocket's gnss-sdr-dev board's driver in the
// slot alone: the V10's SDR raw-nav image, whose one navigation filter is the
// raw-GNSS filter on that board's measurements (no probing: the board is the
// build's choice, as the mosaic is the mosaic image's).
#if defined(TR_GNSS_DRIVER_MOSAIC) && TR_GNSS_DRIVER_MOSAIC
#include <TR_GNSSReceiverMosaic_Serial.h>
#elif defined(TR_GNSS_DRIVER_SDR) && TR_GNSS_DRIVER_SDR
#include <TR_GNSSReceiverSdr_Serial.h>
#elif defined(TR_GNSS_DRIVER_PX1105R) && TR_GNSS_DRIVER_PX1105R
#include <TR_GNSSReceiverPX1105R_Serial.h>
#elif defined(TR_GNSS_DRIVER_AUTO) && TR_GNSS_DRIVER_AUTO
#include "gnss_auto_driver.h"
#else
#include <TR_GNSSReceiverUBlox_Serial.h>
#endif
#include <RocketComputerTypes.h>
#include <RawMeas.h>              // gnss_raw::TimedRawEpoch (TR_GNSSRaw, #1600)
#include "sensor_cal_math.h"
#include "sensor_cal_session.h"

typedef struct
{
    uint32_t isr_hits;
    uint32_t notify_wakes;
    uint32_t notify_timeouts;
    uint32_t drdy_lg_hits;
    uint32_t drdy_hg_hits;
    uint32_t drdy_g_hits;
    uint32_t drdy_triplet_hits;
    uint32_t drdy_histogram[8];
} ISM6HG256DebugSnapshot;

// Polling-task timing diagnostics for identifying data-gap root causes.
typedef struct
{
    uint32_t poll_iter_max_us;      // worst-case full poll-loop iteration
    uint32_t gnss_max_us;           // worst-case GNSS serial parse time
    uint32_t bmp_max_us;            // worst-case BMP585 read time
    uint32_t mmc_max_us;            // worst-case MMC5983MA read time
    uint32_t ism6_read_max_us;      // worst-case ISM6 triplet read time
    uint32_t gap_count;             // ISM6 timestamp gaps > GAP_THRESHOLD_US
    uint32_t gap_worst_us;          // largest ISM6 timestamp gap observed
    uint32_t gnss_calls;            // total GNSS parse calls
    uint32_t gnss_over_1ms;         // GNSS parses > 1 ms
    uint32_t gnss_over_5ms;         // GNSS parses > 5 ms
    uint32_t gnss_over_10ms;        // GNSS parses > 10 ms
    uint32_t ism6_queue_drops;      // IMU samples evicted from a full handoff queue
} PollTimingSnapshot;

typedef struct
{
    uint32_t isr_hits;
    uint32_t loop_checks;
    uint32_t irq_path_hits;
    uint32_t status_done_hits;
    uint32_t status_not_ready_hits;
    uint32_t status_read_failures;
    uint32_t process_hits;
    uint32_t clear_ok;
    uint32_t clear_fail;
    uint32_t read_ok;
    uint32_t read_fail;
    uint32_t rearm_ok;
    uint32_t rearm_fail;
    uint32_t cmm_lost_hits;
    uint32_t recovery_attempts;
    uint32_t recovery_success;
    uint8_t last_status;
    uint8_t last_ctrl0;
    uint8_t last_ctrl1;
    uint8_t last_ctrl2;
} MMC5983MADebugSnapshot;

// #1111: IIS2MDC poll health.  read_ok/read_fail count attempts (a stall
// probe counts as an attempt); stall_events/recoveries count transitions;
// read_max_us is the longest single attempt since boot — the number that
// says how much of the IMU poll loop one failing mag transaction costs.
typedef struct
{
    uint32_t read_ok;
    uint32_t read_fail;
    uint32_t stall_events;
    uint32_t recoveries;
    uint32_t read_max_us;
    bool stalled;
} IIS2MDCDebugSnapshot;

class SensorCollector
{
public:
    // --- The magnetometer seam (see the include block above) ---
    // magType(): which chip is behind the IIS2MDC-named slot (a MAG_TYPE_*),
    // for the converter, the calibrator, the SIL and the OUT_STATUS_QUERY
    // stamp.  magLsbToUt(): its count scale.  Fixed by the build on a
    // single-chip board; found by begin() on the V9/V10 image, and the
    // IIS2MDC until then (or if neither chip answered).
#if defined(TR_MAG_DRIVER_AUTO) && TR_MAG_DRIVER_AUTO
    typedef TR_MagAuto       MagDriver;
    typedef MagAuto_RawData  MagRawData;
    static constexpr int MAG_DRIVER_OK = TR_MAG_AUTO_OK;
    uint8_t     magType() const       { return iis2mdc.type(); }
    float       magLsbToUt() const    { return iis2mdc.lsbToUt(); }
    const char* magName() const       { return iis2mdc.name(); }
    const char* magConfigNote() const { return iis2mdc.configNote(); }
#elif defined(TR_MAG_DRIVER_QMC5883P) && TR_MAG_DRIVER_QMC5883P
    typedef TR_QMC5883P      MagDriver;
    typedef QMC5883P_RawData MagRawData;
    static constexpr int MAG_DRIVER_OK = TR_QMC5883P_OK;
    uint8_t     magType() const       { return MAG_TYPE_QMC5883P; }
    float       magLsbToUt() const    { return QMC5883P_LSB_TO_uT; }
    const char* magName() const       { return "QMC5883P"; }
    const char* magConfigNote() const { return "100 Hz normal mode, +/-8 G, set/reset on, no BDU: tear-checked reads"; }
    static_assert(QMC5883P_LSB_TO_uT - magTypeUtPerLsb(MAG_TYPE_QMC5883P) < 1e-6 &&
                  magTypeUtPerLsb(MAG_TYPE_QMC5883P) - QMC5883P_LSB_TO_uT < 1e-6,
                  "QMC5883P_LSB_TO_uT disagrees with magTypeUtPerLsb(MAG_TYPE_QMC5883P)");
#else
    typedef TR_IIS2MDC       MagDriver;
    typedef IIS2MDC_RawData  MagRawData;
    static constexpr int MAG_DRIVER_OK = TR_IIS2MDC_OK;
    uint8_t     magType() const       { return MAG_TYPE_IIS2MDC; }
    float       magLsbToUt() const    { return IIS2MDC_LSB_TO_uT; }
    const char* magName() const       { return "IIS2MDC"; }
    const char* magConfigNote() const { return "100 Hz continuous, BDU on"; }
    // The scale the seam publishes has to be the one the MAG_TYPE promises
    // log readers; RocketComputerTypes.h carries the wire-side copy (a
    // double — the driver's is a float, hence the tolerance rather than ==).
    static_assert(IIS2MDC_LSB_TO_uT - magTypeUtPerLsb(MAG_TYPE_IIS2MDC) < 1e-6 &&
                  magTypeUtPerLsb(MAG_TYPE_IIS2MDC) - IIS2MDC_LSB_TO_uT < 1e-6,
                  "IIS2MDC_LSB_TO_uT disagrees with magTypeUtPerLsb(MAG_TYPE_IIS2MDC)");
#endif

    /** GNSS high-perf-clock OTP state at boot; a gnss_otp::* constant.
     *  Board-agnostic: a non-u-blox driver reports NOT_M10 (#837 item 6). */
    uint8_t gnssOtpState() const { return gnss_receiver.otpState(); }
    SensorCollector(uint8_t ISM6HG256_CS,
                    uint8_t ISM6HG256_INT,
                    uint16_t ISM6HG256_UPDATE_RATE,
                    uint8_t BMP585_CS,
                    uint8_t BMP585_INT,
                    uint16_t BMP585_UPDATE_RATE,
                    uint8_t MMC5983MA_CS,
                    uint8_t MMC5983MA_INT,
                    uint16_t MMC5983MA_UPDATE_RATE,
                    uint8_t IIS2MDC_SDA,
                    uint8_t IIS2MDC_SCL,
                    uint8_t IIS2MDC_INT,
                    uint32_t IIS2MDC_I2C_FREQ_HZ,
                    uint8_t IIS2MDC_I2C_ADDR,
                    uint16_t GNSS_UPDATE_RATE,
                    uint8_t GNSS_RX,
                    uint8_t GNSS_TX,
                    int8_t GNSS_RESET_N,
                    int8_t GNSS_SAFEBOOT_N,
                    bool use_bmp585,
                    bool use_mmc5983ma,
                    bool use_iis2mdc,
                    bool use_gnss,
                    bool use_ism6hg256,
                    uint32_t spi_speed,
                    // #386: ISM6 full-scale settings. Were hardcoded 16/256/4000
                    // literals in begin() while the converter scale + snapshots
                    // read config::ISM6_*_FS — editing config.h silently
                    // desynced chip FS from conversion scale (2x-8x data
                    // error). Defaults preserve the flown values; the FC
                    // passes its config constants so there is one source of
                    // truth.
                    uint8_t  ism6_low_g_fs_g   = 16,
                    uint16_t ism6_high_g_fs_g  = 256,
                    uint16_t ism6_gyro_fs_dps  = 4000,
                    // Shared-bus seam: an app whose magnetometer shares one
                    // physical I2C bus with another device creates the bus
                    // and hands the same handle here (the retired single-MCU
                    // mini's, with its INA230). nullptr (the default and
                    // every caller today) keeps the collector creating and
                    // owning its own bus on I2C_NUM_1.
                    i2c_master_bus_handle_t external_i2c_bus = nullptr);

    void begin(uint8_t imu_execution_core);

    // #386: chip full-scale settings (see ctor comment).
    const uint8_t  ism6_low_g_fs_g_;
    const uint16_t ism6_high_g_fs_g_;
    const uint16_t ism6_gyro_fs_dps_;

    volatile bool mmc5983ma_data_ready;
    volatile bool iis2mdc_data_ready;
    volatile bool gnss_data_ready;
    volatile bool gnss_sat_data_ready;

    bool getISM6HG256Data(ISM6HG256Data &data_out);
    bool getBMP585Data(BMP585Data &data_out);
    bool getMMC5983MAData(MMC5983MAData &data_out);
    bool getIIS2MDCData(IIS2MDCData &data_out);
    bool getGNSSData(GNSSData &data_out);
    // Per-satellite report for the latest GNSS epoch (GNSSSatData): every
    // epoch from the u-blox, at the receiver's own rate from the others.  Same
    // pop-once contract as getGNSSData(): true at most once per epoch.
    bool getGNSSSatData(GNSSSatData &data_out);
    // Raw frames from the GNSS receiver (GNSS_RTCM_MSG), oldest first: ~60
    // SBF blocks a second from the mosaic-G5, ~400 RTCM3 frames a second from
    // the gnss-sdr-dev board, whole SkyTraq frames from the PX1105R, never
    // anything from the u-blox.  Drains a ring the GNSS poll task fills, so
    // call it until it returns false.  `cap` must be GNSS_SBF_MAX_FRAME
    // (mosaic-G5; the V9 and V10 images) where the mosaic may be found.
    bool getGNSSRtcmFrame(uint8_t* out, size_t cap, size_t& len, uint32_t& time_us);
    // #1800: the frames getGNSSRtcmFrame's driver lost before the flight loop
    // took them (its ring full, a frame too long or cut short), since boot; 0
    // where no receiver logs frames (a u-blox, none). FC_STATUS_MSG carries it.
    uint32_t getGNSSFramesDropped() const;
    // What the receiver tracks, fix or no fix, where its driver counts it
    // (gnssTrackWord; the PX1105R and PX100, from their channel list once a
    // second); GNSS_TRACK_UNKNOWN from the others. FC_STATUS_MSG v5 carries it.
    uint16_t getGNSSTracking() const;
    // mosaic-G5 only (no-ops elsewhere): the pin its 1PPS reaches and its
    // navigation rate, set before begin() (on the V9 image the pin is touched
    // only once the mosaic is found); and a request to send every navigation
    // block it holds once more, from any task (the flight log starts at
    // launch, long after the receiver first sent them).
    void setGNSSPpsPin(int8_t pin);
    // A part on the BACK of the board (the Tinker-Beetle V2's IMU and
    // magnetometer, board_m2.h): each sign, +1 or -1 per chip axis, is applied
    // to every reading as it is read, before anything else sees it -- the
    // calibration sums, the gyro offset, the queue, the log -- so everything
    // downstream sees a part on the front, turned only about Z as on every
    // other board (the converter's ROT_Z). {1, 1, 1}, the default and every
    // other board's, leaves the readings as the chip gave them. An ISM6 sign
    // saturates (-32768 reads +32767), and an MMC5983MA sign negates its
    // 18-bit count about the chip's zero, 2^17. Call before begin().
    void configureAxisSigns(const int8_t ism6_sign[3], const int8_t mmc_sign[3]);
    void setGNSSMosaicRate(uint8_t rate_hz);
    void requestGNSSNavResend();
    // Leave the GNSS receiver out of this boot: begin() does not look for it,
    // and isGnssOnline() is false, so the FC flies GNSS-absent (#557). Call
    // before begin(). The mosaic-G5 build calls it on a boot that follows a
    // crash restart, so a receiver-triggered fault cannot keep the FC from
    // finishing its boot and taking an update over the air; the V9 image
    // does the same when its last boot found the mosaic (gnssLastBootType()).
    void skipGNSSThisBoot() { use_gnss = false; }
    // Whether begin() looks for the receiver this boot: built in, and not
    // left out by skipGNSSThisBoot().
    bool gnssWantedThisBoot() const { return use_gnss; }
#if defined(TR_GNSS_AUTO_RAW) && TR_GNSS_AUTO_RAW
    // The image that flies the raw-GNSS filter on every receiver giving
    // measurements, the same: no probes, the raw receiver it flew with
    // (TR_GNSSAuto::setBeginWait).
    void deferGNSSBringUpThisBoot() { gnss_defer_ = true; }
    // Asked by the bring-up, when the boot's own ask had no answer, before the
    // u-blox driver's search or the second look: a flight in progress after
    // all (#1765, TR_GNSSAuto::setFlightCheck)? Before begin().
    void setGnssFlightCheck(bool (*check)()) { gnss_flight_check_ = check; }
#elif defined(TR_GNSS_DRIVER_MOSAIC) && TR_GNSS_DRIVER_MOSAIC
    // The mosaic-only image, on a reboot in flight: begin() starts looking for
    // the receiver but does not wait for it (up to 30 s with no flight logic);
    // the GNSS poll task finds and sets it up whenever it answers, as it does
    // after a receiver reset in flight (TR_GNSSReceiverMosaicSerial::
    // setBeginWait). isGnssOnline() is true from begin(), with no fix until
    // the receiver sends one. Call before begin(); skipGNSSThisBoot() still
    // leaves the receiver out.
    void deferGNSSBringUpThisBoot() { gnss_defer_ = true; }
#elif defined(TR_GNSS_DRIVER_PX1105R) && TR_GNSS_DRIVER_PX1105R
    // The PX1105R image's, the same (TR_GNSSReceiverPX1105RSerial::setBeginWait).
    void deferGNSSBringUpThisBoot() { gnss_defer_ = true; }
#endif
    // Which receiver the FC talks to (GNSS_TYPE_*): the build's own, or on the
    // V9 image the one begin() found; GNSS_TYPE_NONE when none came up, so
    // the FC is GNSS-absent. What the FC names in its identity push and what
    // sets its IMU limit (imuRateMaxForGnss).
    uint8_t gnssType() const;
    // The receiver's own firmware version string, copied into out (always
    // NUL-terminated when cap > 0): the model's companion for the flight log's
    // receiver-identity record (PCX_GNSS). Empty where none came up, the link
    // is offline, or the receiver reports none (only the PX1105R/PX100 does).
    void gnssVersion(char* out, size_t cap) const;
    // The receiver this board had last boot, readable before begin(): the
    // build's own, or the V9 image's NVS record (GNSS_TYPE_NONE when it has
    // none yet).
    uint8_t gnssLastBootType();
#if defined(TR_GNSS_AUTO_RAW) && TR_GNSS_AUTO_RAW
    // The one image makes the raw outputs with the driver of the receiver
    // found (enableGNSSRawOutputs() only asks for them): after begin(),
    // whether they could not be made.
    bool gnssRawOutputsFailed() const { return gnss_receiver.rawOutputsFailed(); }
#endif
    // Raw GNSS measurements for the raw-GNSS shadow filter (#1600), from the
    // mosaic-G5's MeasEpoch and SBF navigation blocks on the mosaic-only
    // image, the gnss-sdr-dev board's MSM7 and RTCM3 ephemerides, or the
    // PX1105R's 0xE5; never from the u-blox, nor on the auto image without
    // TR_GNSS_AUTO_RAW. Off until enableGNSSRawOutputs() (call it before
    // begin()). Safe from any task: the driver hands them over through
    // queues. getGNSSEphemeris gives an RTCM3 payload (1019/1046/1042) on the
    // gnss-sdr-dev board and a whole GPSNav/GALNav/BDSNav block on the
    // mosaic-G5 (SbfNav.h decodes it). See TR_GNSSReceiverMosaicSerial's
    // takeRawEpoch / takeEphemeris.
    bool enableGNSSRawOutputs();
    bool getGNSSRawEpoch(gnss_raw::TimedRawEpoch& out);
    bool getGNSSEphemeris(uint8_t* out, size_t cap, size_t& len);
    // The receiver's own fixes with their GPS instant on the MCU clock, for
    // the shadow's check of each fix against the IMU (#1508). The PX1105R's
    // (and the one image's, TR_GNSS_AUTO_RAW) only.
    bool getGNSSFix(gnss_raw::TimedFix& out);
#if defined(TR_GNSS_AUTO_RAW) && TR_GNSS_AUTO_RAW
    // The image that flies the raw-GNSS filter on every receiver giving
    // measurements: each of the three images' calls below, handed to the
    // receiver in use (TR_GNSSAuto), false or a no-op with another.
    bool getGNSSBroadcastIono(int8_t raw[8], uint16_t& gps_day) const;
    void setGNSSRawEpochPeriodMs(uint32_t period_ms);
    void setGNSSL5Carrier(bool on);   // the PX1105R's (the turn counter's L5-band carriers); a no-op with another
    void setGNSSL5SlipHold(bool on);  // the PX1105R's (the receiver profile's l5_slip_hold); a no-op with another
    bool getGNSSRawStats(TR_GNSSReceiverMosaicSerial::RawStats& out) const;
    bool getGNSSRawStats(TR_GNSSReceiverSdrSerial::RawStats& out) const;
    bool getGNSSRawStats(TR_GNSSReceiverPX1105RSerial::RawStats& out) const;
    bool setGNSSRawDopplerPairing(const mosaic::MosaicDopplerPairConfig& c);
    bool getGNSSRawPairStats(TR_GNSSReceiverMosaicSerial::RawPairStats& out) const;
    bool getGNSSRawPairStats(TR_GNSSReceiverPX1105RSerial::RawPairStats& out) const;
    uint32_t gnssPollStackFree() const;
    bool setGNSSRawMultiband(const mosaic::MosaicMultibandConfig& c, float windup_k);
    void noteGNSSRollRate(float p_rps);
    bool getGNSSRawMbStats(TR_GNSSReceiverMosaicSerial::RawMbStats& out) const;
    bool getGNSSEphemerisDecoded(gps_eph_t& out);
    void setGNSSRawEpochConfig(uint32_t period_ms, const sdr_rtcm::SdrDopplerMeanConfig& mean,
                               bool l5_rates = false);
    bool gnssBoardHeard() const;
    // Whether the receiver found gives raw measurements (the mosaic-G5, the
    // PX1105R or the gnss-sdr-dev board): the raw-GNSS filter's receiver.
    bool gnssRawReceiver() const;
#elif defined(TR_GNSS_DRIVER_MOSAIC) && TR_GNSS_DRIVER_MOSAIC
    // The mosaic-only image's raw outputs beside those (its driver's
    // broadcastIono, setRawEpochPeriodMs and rawStats): the last GPS
    // ionosphere the receiver decoded (the 8 broadcast bytes and their GPS
    // day; false before one, not consumed); the fused grid its epochs are
    // handed over on (GPS-time ms, the receiver profile's); and its counts.
    bool getGNSSBroadcastIono(int8_t raw[8], uint16_t& gps_day) const;
    void setGNSSRawEpochPeriodMs(uint32_t period_ms);
    bool getGNSSRawStats(TR_GNSSReceiverMosaicSerial::RawStats& out) const;
    // The Dopplers in pairs (the driver's setRawDopplerPairing: the receiver
    // profile's rr_pair_avg, off unless set), their counts (rawPairStats:
    // false with them off), and the GNSS poll task's stack left at its lowest
    // (bytes; 0 before the task exists), for the bench's console with them on.
    bool setGNSSRawDopplerPairing(const mosaic::MosaicDopplerPairConfig& c);
    bool getGNSSRawPairStats(TR_GNSSReceiverMosaicSerial::RawPairStats& out) const;
    uint32_t gnssPollStackFree() const;
    // Each satellite's other bands with its L1 band's Doppler (the driver's
    // setRawMultiband, config.h TR_RAW_MULTIBAND), the IMU path's roll rate
    // for its wind-up check (rad/s, every flight-filter tick), and its counts
    // (false with it off).
    bool setGNSSRawMultiband(const mosaic::MosaicMultibandConfig& c, float windup_k);
    void noteGNSSRollRate(float p_rps);
    bool getGNSSRawMbStats(TR_GNSSReceiverMosaicSerial::RawMbStats& out) const;
#elif defined(TR_GNSS_DRIVER_PX1105R) && TR_GNSS_DRIVER_PX1105R
    // The PX1105R image's, the same as the mosaic's (its driver's
    // broadcastIono, setRawEpochPeriodMs, rawStats, setRawDopplerPairing --
    // the mosaic's pair rule -- and rawPairStats), and its ephemerides, which
    // the driver decodes from the subframes itself (with the receiver's week):
    // for RawGnssMeasStage::addEphemeris. getGNSSEphemeris gives nothing here.
    bool getGNSSBroadcastIono(int8_t raw[8], uint16_t& gps_day) const;
    void setGNSSRawEpochPeriodMs(uint32_t period_ms);
    void setGNSSL5Carrier(bool on);   // the turn counter's L5-band carriers (TR_GNSSReceiverPX1105RSerial::setL5Carrier)
    void setGNSSL5SlipHold(bool on);  // the receiver profile's l5_slip_hold (TR_GNSSReceiverPX1105RSerial::setL5SlipHold)
    bool getGNSSRawStats(TR_GNSSReceiverPX1105RSerial::RawStats& out) const;
    bool setGNSSRawDopplerPairing(const mosaic::MosaicDopplerPairConfig& c);
    bool getGNSSRawPairStats(TR_GNSSReceiverPX1105RSerial::RawPairStats& out) const;
    uint32_t gnssPollStackFree() const;
    bool getGNSSEphemerisDecoded(gps_eph_t& out);
#endif
#if defined(TR_GNSS_DRIVER_SDR) && TR_GNSS_DRIVER_SDR
    // The SDR raw-nav image's raw outputs beside those (its driver's
    // setRawEpochConfig and rawStats): the fused grid its epochs are handed
    // over on (GPS-time ms, the receiver profile's) with the Dopplers' means
    // between them and, where asked, its L5-band cells' Dopplers (l5_rates),
    // and its counts.
    void setGNSSRawEpochConfig(uint32_t period_ms, const sdr_rtcm::SdrDopplerMeanConfig& mean,
                               bool l5_rates = false);
    bool getGNSSRawStats(TR_GNSSReceiverSdrSerial::RawStats& out) const;
    uint32_t gnssPollStackFree() const;
    // The last GPS ionosphere the board sent (its 4001 sub-type 4: the 8
    // broadcast bytes and the GPS day it took them; false before one, not
    // consumed), as the mosaic's getGNSSBroadcastIono.
    bool getGNSSBroadcastIono(int8_t raw[8], uint16_t& gps_day) const;
    // Whether any frame of the board's 4001 (its status, an epoch or a fix)
    // has come this boot: its driver listens whether or not a board is there.
    bool gnssBoardHeard() const;
#endif
    // The GPS-to-MCU clock line each time it moves (GNSS_CLOCK_MSG): the
    // PX1105R's from its 0xE5 arrival, the mosaic-G5's from its 1PPS, the
    // gnss-sdr-dev board's from its epochs (the auto images; its 4002 frames
    // are stamped by it); false on the u-blox.
    bool getGNSSClockLine(GnssClockData& out);
    // One TinkerRocket 4002 frame (TR_GNSSReceiverSdr_Serial/SdrAid.h) to the
    // gnss-sdr-dev board, from the flight task, its UART's one writer; never
    // blocks. The flight image's phase (main.cpp sdrPhaseStep) and a bench
    // image's script go this way. False with no such board on J1 (the auto
    // image found another receiver, or none) and on every image without
    // TR_GNSS_DRIVER_AUTO.
    bool sendGNSSAidFrame(const uint8_t* frame, size_t len);
    // The geoid's height above the WGS84 ellipsoid at the last fix, m
    // (GNSSData's alt is above the geoid). The mosaic-G5 (and the auto
    // image's driver); false elsewhere or before a fix.
    bool getGNSSGeoidSeparation(float& sep_m) const;
    void getISM6HG256DebugSnapshot(ISM6HG256DebugSnapshot &snapshot_out) const;
    void getMMC5983MADebugSnapshot(MMC5983MADebugSnapshot &snapshot_out) const;
    void getPollTimingSnapshot(PollTimingSnapshot &snapshot_out) const;
    void resetPollTimingSnapshot();

    // Pad calibration: gyro zero-rate + high-g accel cross-cal against low-g,
    // measured by pollIMUdata — the sole owner of the SPI bus — over a
    // CAL_WINDOW_US (~10 s) window (#1110) while the caller keeps running
    // (#1114): the flight loop never waits on it.
    //   startCalibration()      post the request.  False (nothing started)
    //                           when there is no ISM6, the poll task is not
    //                           running, or a window is already outstanding.
    //   pollCalibration()       once per loop pass.  Running until the window
    //                           closes, then exactly one Committed (new
    //                           offsets live) or Rejected (previous offsets
    //                           kept: no samples in the window, or the low-g
    //                           gravity magnitude failed the plausibility
    //                           band in sensor_cal_math.h).
    //   cancelCalibration()     drop the outstanding window — its answer is
    //                           discarded when it lands.  Nothing changes.
    //   calibrationInProgress() a window is outstanding.
    // hg_alignment: the high-g's six-face alignment to the low-g in use (9
    // floats, row-major; HG_CAL_*), copied here, or nullptr for none.  With
    // one, the high-g bias is measured after it (sensor_cal_math.h).
    bool          startCalibration(float rotation_z_deg = 0.0f, const float* hg_alignment = nullptr);
    SensorCalPoll pollCalibration();
    void          cancelCalibration();
    bool          calibrationInProgress() const { return cal_session_.waiting(); }
    // The window's length, ms (the pad calibration's progress, #1600 phase 5).
    static constexpr uint32_t calibrationWindowMs() { return CAL_WINDOW_US / 1000; }
    int16_t gyro_cal_x;
    int16_t gyro_cal_y;
    int16_t gyro_cal_z;

    // True iff IIS2MDC was detected at boot and is the active mag path.
    // (Issue #96 — needed by the cal flow to choose IIS2MDC OFFSET regs
    // vs. MMC software offset.)
    bool isIIS2MDCActive() const { return iis2mdc_active; }

    // #557: true iff GNSS is enabled in the build AND the module came up at
    // boot.  False after a dead/deaf-UART bring-up failure — the flight
    // computer reads this to enter GNSS-absent mode (baro+IMU EKF init,
    // flight stabilization forced off).  Always false when use_gnss is compiled out.
    bool isGnssOnline() const { return use_gnss && gnss_online_; }
    // False when the barometer never completed bring-up or configuration, so
    // begin() continued in a baro-absent degraded mode rather than hanging.
    // The altitude filter, apogee detection and the barometric deployment
    // paths all have no input in that case — the caller should say so loudly.
    bool isBaroOnline() const { return use_bmp585 && bmp585_online_; }
    // #1773: the MMC5983MA was wanted (the board's magnetometer) but did not
    // answer, or would not configure, within its bounded bring-up: the boot
    // went on with no magnetometer.
    bool mmc5983maMissing() const { return mmc_missing_; }
    // #1773: a flight in progress (the boot's ask of the OC): the
    // magnetometer gets one try, with no retry -- the flight resumes at once,
    // and no filter fuses the magnetometer in flight. Call before begin().
    void magOneTryThisBoot() { mag_one_try_ = true; }
    // #1713: the ISM6HG256 (every board's IMU) did not read its ID, read a
    // wrong one, or would not configure within its bounded bring-up: the boot
    // went on with no IMU.
    bool ism6hg256Missing() const { return ism6_missing_; }
    // #1713: a flight in progress: the IMU's bring-up is tried for 100 ms,
    // not about 2 s -- the flight resumes at once. Call before begin().
    void imuQuickTryThisBoot() { imu_quick_try_ = true; }

    // Program IIS2MDC OFFSET_X/Y/Z hard-iron registers — or, behind the
    // QMC5883P seam, the driver's software offset: same raw-LSB units, same
    // effect on the count stream (#1312).  Returns false if the mag isn't
    // active or the I2C write failed.  Issue #96.
    bool setIIS2MDCHardIronOffset(int16_t cx, int16_t cy, int16_t cz);
    // The offset last asked of setIIS2MDCHardIronOffset() (the count stream
    // is after it): false, and zeros, if none was this boot.
    bool iis2mdcHardIronOffset(int16_t &cx, int16_t &cy, int16_t &cz) const
    {
        cx = iis2mdc_offset_cx;
        cy = iis2mdc_offset_cy;
        cz = iis2mdc_offset_cz;
        return iis2mdc_offset_set;
    }

    // #1111: IIS2MDC poll health.  Stalled = the chip failed STALL_FAILS
    // consecutive reads and the poll is down to the backed-off probe.
    bool isIIS2MDCStalled() const { return iis2mdc_active && iis2mdc_gate.stalled; }
    void getIIS2MDCDebugSnapshot(IIS2MDCDebugSnapshot &snapshot_out) const;

    // Calibration results (populated by pollCalibration() on Committed)
    float hg_bias_x = 0.0f, hg_bias_y = 0.0f, hg_bias_z = 0.0f;  // m/s², body frame
    float cal_gravity_mag = 0.0f;  // the last window's gravity magnitude from low-g (m/s²), committed
                                   // or rejected as implausible; 0 for a window with no samples

private:
    static SensorCollector *ism6hg256_instance;
    static SensorCollector *bmp585_instance;
    static SensorCollector *mmc5983ma_instance;

    uint32_t start_time;

    uint32_t spi_speed;

    uint8_t ISM6HG256_CS;
    uint8_t ISM6HG256_INT;
    uint16_t ISM6HG256_UPDATE_RATE;
    bool ism6_rate_applied_ = false;  // Begin() programmed the chip ODR
    // Live rate change staged by setIsm6Rate(); pollIMUdata applies it
    // between transactions. The ISM6 uses spi_device_polling_transmit, so
    // only the poll task may touch the chip once it is running (#475).
    volatile uint16_t ism6_rate_pending_ = 0;
    // #1110/#1114: the pad calibration is serviced by pollIMUdata as well.
    // startCalibration() (flight task, core 1) posts a request seq and
    // returns; the poll task opens a CAL_WINDOW_US window, sums every ISM6
    // sample into cal_sums_ — still enqueueing it, the flight loop keeps
    // consuming — and at the deadline stamps cal_done_seq_ and gives
    // cal_done_sem_, even if DRDY has gone quiet, so the flight task always
    // gets an answer.  pollCalibration() takes the semaphore with no wait
    // and accepts the answer only if its seq is the one outstanding, so a
    // window cancelled by a launch can never commit.  It used to
    // vTaskSuspend() the poll task from the other core and drive the bus
    // itself: a suspend landing inside a BMP585/MMC5983MA transaction froze
    // the SPI bus lock (calibration blocked forever, task-WDT reboot on the
    // pad) or left that chip select asserted for the whole calibration (two
    // slaves on MISO, garbage offsets saved to NVS).  Then (#1110) it
    // blocked the flight task for the whole window: a motor lit inside it
    // was a launch nobody detected.
    static constexpr uint32_t CAL_WINDOW_US = 10'000'000;  // the ~10 s the old 1000 x 10 ms loop took; the app's spinner is a 12 s timer
    volatile uint32_t cal_request_seq_ = 0;   // flight task -> poll task: the latest request.  One 32-bit store IS the request; nothing else to order
    volatile uint32_t cal_done_seq_    = 0;   // poll task -> flight task: the window just closed.  Written before the give, read after the take
    SensorCalWindow   cal_window_;            // poll-task private
    SensorCalSession  cal_session_;           // flight-task private
    float             cal_rotation_z_deg_ = 0.0f;  // flight-task private, captured by startCalibration()
    float             cal_hg_m_[9] = {};           //   and the high-g alignment with it,
    bool              cal_hg_m_on_ = false;        //   when there is one
    uint32_t          cal_started_ms_ = 0;         // flight-task private: bound on a poll task that never answers
    SensorCalSums     cal_sums_;              // written by the poll task while its window is open; read by the flight task only for the seq it accepted
    SemaphoreHandle_t cal_done_sem_ = nullptr;   // created in begin(); given once per window
    uint8_t BMP585_CS;
    uint8_t BMP585_INT;
    uint16_t BMP585_UPDATE_RATE;
    uint8_t MMC5983MA_CS;
    uint8_t MMC5983MA_INT;
    uint16_t MMC5983MA_UPDATE_RATE;
    uint8_t IIS2MDC_SDA;
    uint8_t IIS2MDC_SCL;
    uint8_t IIS2MDC_INT;
    uint32_t IIS2MDC_I2C_FREQ_HZ;
    uint8_t IIS2MDC_I2C_ADDR;
    uint16_t GNSS_UPDATE_RATE;
    uint8_t GNSS_RX;
    uint8_t GNSS_TX;
    int8_t GNSS_RESET_N;
    int8_t GNSS_SAFEBOOT_N;
    bool use_bmp585;
    bool use_mmc5983ma;
    bool use_iis2mdc;
    bool use_gnss;
    bool use_ism6hg256;

    // #557: runtime GNSS liveness.  Starts true; cleared in begin() if the
    // module fails bring-up (dead/deaf UART).  Gates the GNSS poll task and is
    // exposed via isGnssOnline() so the FC can enter GNSS-absent mode.
    bool gnss_online_ = true;
    // begin() has run the GNSS bring-up: until then (and in rescue mode,
    // which never starts the sensors) gnssType() names no receiver.
    bool gnss_begun_ = false;
#if (defined(TR_GNSS_DRIVER_MOSAIC) && TR_GNSS_DRIVER_MOSAIC) || (defined(TR_GNSS_AUTO_RAW) && TR_GNSS_AUTO_RAW)
    // deferGNSSBringUpThisBoot(): the poll task brings the receiver up
    bool gnss_defer_ = false;
#if defined(TR_GNSS_AUTO_RAW) && TR_GNSS_AUTO_RAW
    bool (*gnss_flight_check_)() = nullptr;   // setGnssFlightCheck
#endif
#elif defined(TR_GNSS_DRIVER_PX1105R) && TR_GNSS_DRIVER_PX1105R
    bool gnss_defer_ = false;
#endif
    // Set by begin() once the barometer has both answered and been configured.
    bool bmp585_online_ = false;

    // Set true after IIS2MDC is detected and configured at boot. When true,
    // the legacy MMC5983MA SPI path is skipped.
    bool iis2mdc_active = false;
    bool mmc_missing_ = false;      // #1773: wanted, not brought up (mmc5983maMissing)
    bool mag_one_try_ = false;      // #1773: magOneTryThisBoot
    bool configureI2cMag();         // #1773: the I2C slot's part, false (and logged) if it will not configure
    bool ism6_missing_ = false;     // #1713: wanted, not brought up (ism6hg256Missing)
    bool imu_quick_try_ = false;    // #1713: imuQuickTryThisBoot
    bool bringUpIsm6(uint8_t& whoami);   // #1713: one try at the IMU's ID and configuration, false (and logged)
    i2c_master_bus_handle_t iis2mdc_bus = nullptr;
    // True when iis2mdc_bus was supplied by the app (shared with other
    // devices) — the collector then must not create or delete it.
    bool iis2mdc_bus_external = false;

    TR_ISM6HG256 ism6hg256;
    TR_BMP585 bmp585;
    TR_MMC5983MA mmc5983ma;
    MagDriver iis2mdc;   // the IIS2MDC-named slot; the type is the seam's choice
#if defined(TR_GNSS_DRIVER_MOSAIC) && TR_GNSS_DRIVER_MOSAIC
    TR_GNSSReceiverMosaicSerial gnss_receiver;
#elif defined(TR_GNSS_DRIVER_SDR) && TR_GNSS_DRIVER_SDR
    TR_GNSSReceiverSdrSerial gnss_receiver;
#elif defined(TR_GNSS_DRIVER_PX1105R) && TR_GNSS_DRIVER_PX1105R
    TR_GNSSReceiverPX1105RSerial gnss_receiver;
#elif defined(TR_GNSS_DRIVER_AUTO) && TR_GNSS_DRIVER_AUTO
    TR_GNSSAuto gnss_receiver;
#else
    TR_GNSSReceiverUBloxSerial gnss_receiver;
#endif
    ISM6HG256Data ism6hg256_data;   // scratch for the poll task (queue is the handoff)
    MMC5983MAData mmc5983ma_data;
    IIS2MDCData iis2mdc_data;
    GNSSData gnss_data;
    GNSSSatData gnss_sat_data;   // shares gnssDataSemaphore with gnss_data

    // IMU handoff queue (poll task -> consumer).  The previous single-slot
    // latest-sample handoff silently dropped any sample the consumer didn't
    // collect before the next DRDY — capping the LOGGED rate at the flight
    // loop rate (~980/s) no matter the chip ODR.  A short queue lets the loop
    // drain every sample (it logs each one; control uses the freshest), so
    // the logged rate follows ISM6HG256_UPDATE_RATE.  Depth 32 ≈ 17 ms at
    // 1920 Hz: loop jitter is ~1.4 ms, but blocking loop work (NVS commits on
    // config saves) measured ~1-3 dropped samples per commit at depth 8 on
    // the 2026-07-09 bench — 32 gives margin over the worst observed stall so
    // in-session drops genuinely mean something is wrong.  Overflow drops the
    // OLDEST sample and counts it (imu_q_drops in [GAP DIAG], zeroed by the
    // consumer when it starts draining — the ~4 s of pre-loop boot produce
    // thousands of meaningless pre-consumer drops otherwise).
    QueueHandle_t ism6Queue = nullptr;
    // 512 samples = ~67 ms of buffer at 7680 Hz (~133 ms at 3840) — sized to
    // absorb the usual ground-state consumer stall.  loop_fc() services the I2C
    // command poll inline, and its masterRead carries a 50 ms timeout (#399:
    // aborting mid-read desyncs the OC slave TX ring, so it can't be shortened)
    // plus ~15 ms of config-read retry waits — a ~65 ms stall.  It does NOT
    // cover the worst case (#1730): those retries are two direct reads with
    // 100 ms timeouts each, and the handler then commits NVS, so a config
    // command whose reads time out holds the loop ~0.3 s and overflows this
    // queue at either rate.  loop_fc() starts no poll while a launch detector
    // is counting (oc_poll_hold.h), so such a pass cannot begin in the run-up
    // to the launch latch; one already running at ignition still can.  The
    // earlier depth-64 (33 ms @1920) let the usual stall silently drop IMU
    // samples at the logging handoff (#474: a 34.6 ms all-stream hole at
    // activateLogging with zero recorded counters); the 47.7 ms I2C-recovery
    // stall overflowed even 64.  The depth covers the usual
    // stall at every user-selectable rate, so the SPI-fed queue buffers
    // straight through it and loop_fc drains the burst on the next pass (the
    // 512-deep I2S TX queue absorbs it, ten samples a batch frame).  512 since
    // #1485 added 7680 Hz, where the same 65 ms is ~500 samples; 256 was sized
    // for 3840.  Costs ~11 KB of internal RAM.  Witnesses: the [GAP DIAG]
    // imu_q_drops serial gauge plus the logged NSF2_FC_IMU_DROP flag if any
    // drop still occurs.
    static constexpr UBaseType_t ISM6_QUEUE_DEPTH = 512;
    volatile uint32_t ism6_queue_drops = 0;

    // Barometer handoff queue (poll task -> consumer), for the IMU queue's
    // reason. The part makes a sample every ~2.03 ms. The one slot this
    // replaces lost a sample whenever a flight-loop pass ran longer than that:
    // on a Beetle, whose loop makes ~500 passes a second with the navigation
    // filter running, the log held 445-450 of the ~490 a second. The consumer
    // logs every one; the estimators still take the freshest once a pass.
    // 64 samples = ~130 ms, twice the usual ~65 ms stall (above). Overflow
    // drops the OLDEST and counts it (bmp_q_drops in [GAP DIAG], zeroed with
    // the IMU's). 768 bytes of internal RAM.
    QueueHandle_t bmp585Queue = nullptr;
    static constexpr UBaseType_t BMP585_QUEUE_DEPTH = 64;
    volatile uint32_t bmp585_queue_drops = 0;

    // #1140 item 2: BMP585 interrupts that arrived while this task was not
    // draining, and were therefore coalesced into one read.
    //
    // NOT a data-loss gauge — the part has no FIFO, so the extra interrupts
    // carried no extra conversions and nothing was lost by collapsing them.
    // It is a STALL gauge: a nonzero value means the poll task was away long
    // enough to bank interrupts, and its size is roughly how long in units of
    // ~2 ms. The drain used to replay one full SPI read per count, so this is
    // also the count of transactions no longer being spent.
    volatile uint32_t bmp585_stale_irq_drops = 0;

    // The barometer's restart (baro_restart_policy.h): its clock, and what it
    // has done since boot. Written by the sensor task only.
    baro_restart::State bmp_restart_{};
    volatile uint32_t bmp585_restarts_    = 0;  // soft resets sent
    volatile uint32_t bmp585_restarts_ok_ = 0;  // restarts the chip answered and took its configuration
    volatile uint8_t  bmp585_restart_id_  = 0;  // the chip ID the last restart read back (0: none yet)

    // The barometer's configuration after its init: begin()'s, and a
    // restart's, so the two cannot drift apart.
    bool configureBmp585_();

public:
    // What the barometer's restarts have done since boot (FC_STATUS_MSG v6).
    struct BaroRestartStats
    {
        uint32_t restarts;     // soft resets sent: each a 50 ms silence, then one every 0.5 s while it lasts
        uint32_t restarts_ok;  // of them, the chip answered its init and took its configuration
        uint8_t  chip_id;      // what the last one read back (0x50/0x51 a BMP585; 0 none yet)
    };
    BaroRestartStats getBaroRestartStats() const
    {
        return {bmp585_restarts_, bmp585_restarts_ok_, bmp585_restart_id_};
    }

    // Zero the drop counter (and nothing else).  Called once by the consumer
    // when it begins draining, so the gauge counts only consumer-era drops.
    void resetIsm6QueueDrops() { ism6_queue_drops = 0; }

    // The barometer queue's, zeroed at the same moment for the same reason.
    void resetBmp585QueueDrops() { bmp585_queue_drops = 0; }
    uint32_t getBmp585QueueDrops() const { return bmp585_queue_drops; }

    // Consumer-era IMU-queue drop count since the last resetIsm6QueueDrops().
    // Nonzero means loop_fc() stalled long enough to overflow the handoff queue
    // and lose IMU samples — the FC-side witness for the #474 silent hole. Read
    // by the NonSensor builder to set the logged NSF2_FC_IMU_DROP flag.
    uint32_t getIsm6QueueDrops() const { return ism6_queue_drops; }

    // #1140 item 2: coalesced BMP585 interrupts since the last reset. See the
    // member's comment — a stall gauge, not a data-loss one.
    uint32_t getBmp585StaleIrqDrops() const { return bmp585_stale_irq_drops; }
    void resetBmp585StaleIrqDrops() { bmp585_stale_irq_drops = 0; }

    // Runtime IMU logging-rate change (user setting, BLE cmd 67): reprograms
    // the ISM6HG256 ODR on all three channels and the derived period. Safe
    // while the DRDY-driven poll task runs — the task services whatever
    // cadence the chip produces; one inter-sample gap changes length at the
    // switch and downstream consumers use per-sample timestamps. Call before
    // Begin() to only stage the rate for init.
    bool setIsm6Rate(uint16_t rate_hz);
    uint16_t ism6Rate() const { return ISM6HG256_UPDATE_RATE; }

    // #1485: read the ISM6 from its FIFO instead of one sample per DRDY edge.
    // DRDY is latched, so a sample the poll task is late for is overwritten
    // without a trace; the FIFO keeps every sample until it is read. Call
    // before Begin(). A board opts in once it has been proven on the bench.
    void setIsm6FifoCapture(bool on) { ism6_fifo_ = on; }
    bool ism6FifoCapture() const { return ism6_fifo_; }

    struct Ism6FifoStats
    {
        uint32_t bursts;            // FIFO drains that read words
        uint32_t overruns;          // drains that found the FIFO had overrun
        uint32_t incomplete_slots;  // slots that ended without all three words
        uint32_t counter_gaps;      // slot-counter jumps (slots lost)
        uint32_t resyncs;           // sample-clock re-anchors
        uint32_t max_words;         // largest single drain, in words
        float period_us;            // the sample clock's current period
    };
    void getIsm6FifoStats(Ism6FifoStats &out) const;

    // The IMU's die temperature (IMU_TEMP_MSG), read by the poll task once a
    // second between drains: the latest reading not yet taken.
    bool getIsm6Temperature(Ism6TempData &data_out);

private:

    SemaphoreHandle_t mmc5983maDataSemaphore;
    SemaphoreHandle_t iis2mdcDataSemaphore;
    SemaphoreHandle_t gnssDataSemaphore;

    // The IMU's die temperature: the poll task reads it once a second (the
    // only task on SPI2, #475) and leaves it here; getIsm6Temperature takes it.
    SemaphoreHandle_t ism6TempSemaphore = nullptr;
    Ism6TempData  ism6_temp_data = {};
    volatile bool ism6_temp_ready = false;
    uint32_t      ism6_temp_next_us = 0;     // the next read, poll task only (wrap-safe compare)

    // Time-gated polling state for IIS2MDC (no DRDY pin in the poll path).
    // #1111: attempt gate + stall back-off; see iis2mdc_poll_gate.h.
    Iis2mdcPollGate iis2mdc_gate;
    uint32_t iis2mdc_read_max_us = 0;   // worst single attempt (read or probe) since boot
    // Last hard-iron offset programmed via setIIS2MDCHardIronOffset(), re-applied
    // when the chip comes back from a stall (a brown-out resets OFFSET_X/Y/Z).
    // Written by the app task, read by the poll task on recovery; a torn
    // triple is harmless (the next cal apply rewrites all three).
    bool    iis2mdc_offset_set = false;
    int16_t iis2mdc_offset_cx = 0, iis2mdc_offset_cy = 0, iis2mdc_offset_cz = 0;
    // Stall probe: WHO_AM_I, then the boot configuration (and the offset).
    bool reviveIIS2MDC();
    TaskHandle_t pollIMUTaskHandle;
    TaskHandle_t pollGNSSTaskHandle = nullptr;
    TaskHandle_t pollMagTaskHandle = nullptr;   // #1485

    uint32_t ism6hg256_update_period;
    uint32_t mmc_last_sample_time_us;
    // configureAxisSigns(): the per-axis signs, and whether any is -1
    int8_t ism6_sign_[3] = {1, 1, 1};
    int8_t mmc_sign_[3]  = {1, 1, 1};
    bool   ism6_signed_ = false;
    bool   mmc_signed_  = false;
    // An MMC5983MA whose INT pad reaches no GPIO (the Tinker-Beetle V2): the
    // poll task asks the part's status register instead, twice a sample period
    // (begin() sets these)
    bool     mmc_int_wired_      = true;
    uint32_t mmc_poll_period_us_ = 0;
    uint32_t mmc_next_poll_us_   = 0;
    volatile uint32_t mmc5983ma_status_polls_ = 0;
    uint32_t mmc_last_recover_time_us;
    uint32_t mmc_stall_threshold_us;
    uint32_t mmc_recover_cooldown_us;

    volatile bool ism6_isr_fired;        // Set by ISR, cleared by poll loop

    // #1485: FIFO capture (setIsm6FifoCapture).
    bool ism6_fifo_ = false;
    Ism6FifoDecoder ism6_fifo_dec_;
    ImuSampleClock ism6_clock_;
    // One drain reads at most this many words; the FIFO holds 511.
    static constexpr uint16_t ISM6_FIFO_MAX_WORDS = 256;
    uint8_t *ism6_fifo_buf_ = nullptr;   // ISM6_FIFO_MAX_WORDS whole words, DMA-capable
    Ism6FifoSample ism6_fifo_samples_[ISM6_FIFO_MAX_WORDS / 3 + 1];
    volatile uint32_t ism6_fifo_bursts_ = 0;
    volatile uint32_t ism6_fifo_overruns_ = 0;
    volatile uint32_t ism6_fifo_max_words_ = 0;
    int8_t ism6_odr_trim_ = 0;           // INTERNAL_FREQ: effective ODR = nominal * (1 + 0.0013 * trim)
    float ism6EffectiveRate(uint16_t rate_hz) const { return (float)rate_hz * (1.0f + 0.0013f * (float)ism6_odr_trim_); }
    static uint8_t ism6FifoWatermarkWords(uint16_t rate_hz);
    TR_ISM6HG256Status configureIsm6Fifo(uint16_t rate_hz);
    bool drainIsm6Fifo();  // true: the read was capped and words remain
    void publishIsm6Sample(const TR_ISM6HG256_AxesRaw_t &g_raw,
                           const TR_ISM6HG256_AxesRaw_t &lg_raw,
                           const TR_ISM6HG256_AxesRaw_t &hg_raw,
                           uint32_t t_us, bool read_ok);
    volatile uint32_t ism6_isr_hits;
    volatile uint32_t ism6_notify_wakes;
    volatile uint32_t ism6_notify_timeouts;
    volatile uint32_t ism6_drdy_lg_hits;
    volatile uint32_t ism6_drdy_hg_hits;
    volatile uint32_t ism6_drdy_g_hits;
    volatile uint32_t ism6_drdy_triplet_hits;
    volatile uint32_t ism6_drdy_histogram[8];
    volatile uint32_t bmp585_isr_hits;
    volatile uint32_t bmp585_irq_pending_count;
    volatile uint32_t mmc5983ma_isr_hits;
    volatile uint32_t mmc5983ma_irq_pending_count;
    volatile uint32_t mmc5983ma_loop_checks;
    volatile uint32_t mmc5983ma_irq_path_hits;
    volatile uint32_t mmc5983ma_status_done_hits;
    volatile uint32_t mmc5983ma_status_not_ready_hits;
    volatile uint32_t mmc5983ma_status_read_failures;
    volatile uint32_t mmc5983ma_process_hits;
    volatile uint32_t mmc5983ma_clear_ok;
    volatile uint32_t mmc5983ma_clear_fail;
    volatile uint32_t mmc5983ma_read_ok;
    volatile uint32_t mmc5983ma_read_fail;
    volatile uint32_t mmc5983ma_rearm_ok;
    volatile uint32_t mmc5983ma_rearm_fail;
    volatile uint32_t mmc5983ma_cmm_lost_hits;
    volatile uint32_t mmc5983ma_recovery_attempts;
    volatile uint32_t mmc5983ma_recovery_success;
    volatile uint8_t mmc5983ma_last_status;
    volatile uint8_t mmc5983ma_last_ctrl0;
    volatile uint8_t mmc5983ma_last_ctrl1;
    volatile uint8_t mmc5983ma_last_ctrl2;

    // Polling-task gap diagnostics
    static constexpr uint32_t GAP_THRESHOLD_US = 10000;  // 10 ms
    volatile uint32_t pt_iter_max_us    = 0;
    volatile uint32_t pt_gnss_max_us    = 0;
    volatile uint32_t pt_bmp_max_us     = 0;
    volatile uint32_t pt_mmc_max_us     = 0;
    volatile uint32_t pt_ism6_read_max_us = 0;
    volatile uint32_t pt_gap_count      = 0;
    volatile uint32_t pt_gap_worst_us   = 0;
    volatile uint32_t pt_last_ism6_time_us = 0;
    volatile uint32_t pt_gnss_calls     = 0;
    volatile uint32_t pt_gnss_over_1ms  = 0;
    volatile uint32_t pt_gnss_over_5ms  = 0;
    volatile uint32_t pt_gnss_over_10ms = 0;

    void startPollingTask(uint8_t imu_execution_core);
    static void pollIMUdata(void *parameter);
    static void pollGNSSdata(void *parameter);
    static void pollMagData(void *parameter);   // #1485
    // IDF gpio_isr_handler signature is void(*)(void*).  The arg is
    // unused — each trampoline dispatches via its sensor-specific
    // static *_instance pointer set in begin().
    static void onISM6HG256Int1Trampoline(void* arg);
    void onISM6HG256Int1();
    static void onBMP585IntTrampoline(void* arg);
    void onBMP585Int();
    static void onMMC5983MAIntTrampoline(void* arg);
    void onMMC5983MAInt();
};

#endif
