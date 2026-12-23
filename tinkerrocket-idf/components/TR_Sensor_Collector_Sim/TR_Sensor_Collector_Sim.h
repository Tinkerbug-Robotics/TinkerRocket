#ifndef SENSOR_COLLECTOR_SIM_H
#define SENSOR_COLLECTOR_SIM_H

//
//  TR_Sensor_Collector_Sim.h
//  TinkerRocket FlightComputer
//
//  Drop-in wrapper around SensorCollector that can replace real sensor
//  data with simulated flight data.  When sim is inactive, all getters
//  pass through to the real collector unchanged.  When sim is active,
//  real sensors are still read (to maintain hardware timing/rates) but
//  the output values are replaced with 1D physics simulation data.
//
//  Everything downstream of SensorCollector — state machine, kinematics,
//  IMU integration, servo control, I2C telemetry, logging — sees the
//  simulated data as if it were real sensor data.
//

#include <TR_Sensor_Collector.h>
#include <RocketComputerTypes.h>
#include "SimReplay.h"
#include "SimSensorModel.h"
#include "sim_landed_hold.h"
#include <freertos/FreeRTOS.h>
// The builds whose rig replay takes its clock from the receiver's timed raw
// epochs: the mosaic-only image's, the gnss-sdr-dev image's, and the rig
// replay of the one image (TR_GNSS_AUTO_RAW with TR_RAW_NAV_RIG_REPLAY: the
// gnss-sdr-dev board on J1, as the gnss-sdr-dev image's). The one image's
// flight build has none of it, as before.
#if (defined(TR_GNSS_DRIVER_MOSAIC) && TR_GNSS_DRIVER_MOSAIC) || (defined(TR_GNSS_DRIVER_SDR) && TR_GNSS_DRIVER_SDR) \
    || ((defined(TR_GNSS_AUTO_RAW) && TR_GNSS_AUTO_RAW) && (defined(TR_RAW_NAV_RIG_REPLAY) && TR_RAW_NAV_RIG_REPLAY))
#define TR_SIM_RAW_REPLAY_CLOCK 1
#else
#define TR_SIM_RAW_REPLAY_CLOCK 0
#endif
#if TR_SIM_RAW_REPLAY_CLOCK
#include <atomic>
#endif

class SensorCollectorSim
{
public:
    SensorCollectorSim(SensorCollector& real);

    // Delegates to real collector
    void begin(uint8_t imu_execution_core);

    // Same interface as SensorCollector.
    // When sim inactive: passthrough.
    // When sim active:   consume real data (for timing), return simulated values.
    bool getISM6HG256Data(ISM6HG256Data& data_out);
    bool getBMP585Data(BMP585Data& data_out);
    bool getMMC5983MAData(MMC5983MAData& data_out);
    bool getIIS2MDCData(IIS2MDCData& data_out);
    bool getGNSSData(GNSSData& data_out);
    // Per-satellite report (GNSS_SAT_MSG).  Passthrough while idle; while a
    // sim runs the real receiver's table is consumed and DROPPED — the fix
    // the log carries is synthetic, and a real sky beside a fake trajectory
    // would read as a genuine per-satellite record of a flight that never
    // happened.  Nothing synthetic replaces it: the sim has no satellites.
    bool getGNSSSatData(GNSSSatData& data_out);

    // Raw RTCM3 frames (GNSS_RTCM_MSG).  Same rule as getGNSSSatData: real
    // frames pass through while idle and are consumed and dropped while a sim
    // runs, so a log never pairs a real sky with a synthetic trajectory.
    bool getGNSSRtcmFrame(uint8_t* out, size_t cap, size_t& len, uint32_t& time_us);

    // Raw GNSS for the raw-GNSS shadow filter (#1600).  Same rule again: a
    // real sky must not meet a simulated IMU, so while a sim runs the real
    // epochs and ephemerides are consumed and dropped.  Except the mosaic-G5's
    // ephemerides (its navigation blocks), passed on in a sim too: they say
    // where the satellites are, not what the IMU did, and the filter's stage
    // only files them; and that receiver sends each one once (when it
    // changes, or on a resend at link setup and launch), where the Beetle V1's
    // LC86G repeated them every second, so one dropped in a sim on the pad would be
    // missing until its next upload, hours on. (The PX1105R image's decoded
    // ephemerides likewise: getGNSSEphemerisDecoded below.)
    bool enableGNSSRawOutputs() { return real_.enableGNSSRawOutputs(); }
    bool getGNSSRawEpoch(gnss_raw::TimedRawEpoch& out);
    bool getGNSSEphemeris(uint8_t* out, size_t cap, size_t& len);
    bool getGNSSGeoidSeparation(float& sep_m) const { return real_.getGNSSGeoidSeparation(sep_m); }
    // The receiver's fixes for the shadow's checks: dropped while a sim runs,
    // as the raw epochs are.
    //
    // The rig replay is the exception to all four rules above (startReplay):
    // its sky is the flight's, so the receiver's output passes through, and
    // each fix's GPS time sets the replay's clock -- on the mosaic-G5, which
    // hands no timed fix, each timed raw epoch's (getGNSSRawEpoch).
    bool getGNSSFix(gnss_raw::TimedFix& out);
#if defined(TR_GNSS_AUTO_RAW) && TR_GNSS_AUTO_RAW
    // The image that flies the raw-GNSS filter on every receiver giving
    // measurements: the three images' calls, by the mosaic's and the
    // PX1105R's rules -- the receiver's GPS ionosphere a real sky's while
    // idle, none while a sim runs (the last one decoded, not consumed); the
    // grid, the pairs, the bands and the board's Doppler means straight to the
    // receiver; the PX1105R's decoded ephemerides passed on in a sim too, as
    // the mosaic's blocks and the board's RTCM3 are. Its rig replay build
    // (the gnss-sdr-dev board on J1) takes the sky's day and ionosphere as
    // the gnss-sdr-dev image's does.
    bool getGNSSBroadcastIono(int8_t raw[8], uint16_t& gps_day) const;
#if TR_SIM_RAW_REPLAY_CLOCK
    uint16_t replaySkyGpsDay() const { return replay_sky_day_.load(std::memory_order_acquire); }
#else
    uint16_t replaySkyGpsDay() const { return 0; }
#endif
    void setGNSSRawEpochPeriodMs(uint32_t period_ms) { real_.setGNSSRawEpochPeriodMs(period_ms); }
    void setGNSSL5Carrier(bool on) { real_.setGNSSL5Carrier(on); }
    void setGNSSL5SlipHold(bool on) { real_.setGNSSL5SlipHold(on); }
    bool setGNSSRawDopplerPairing(const mosaic::MosaicDopplerPairConfig& c)
    {
        return real_.setGNSSRawDopplerPairing(c);
    }
    bool setGNSSRawMultiband(const mosaic::MosaicMultibandConfig& c, float windup_k)
    {
        return real_.setGNSSRawMultiband(c, windup_k);
    }
    void noteGNSSRollRate(float p_rps) { real_.noteGNSSRollRate(p_rps); }
    bool getGNSSEphemerisDecoded(gps_eph_t& out) { return real_.getGNSSEphemerisDecoded(out); }
    void setGNSSRawEpochConfig(uint32_t period_ms, const sdr_rtcm::SdrDopplerMeanConfig& mean,
                               bool l5_rates = false)
    {
        real_.setGNSSRawEpochConfig(period_ms, mean, l5_rates);
    }
#elif defined(TR_GNSS_DRIVER_MOSAIC) && TR_GNSS_DRIVER_MOSAIC
    // The mosaic-only image's GPS ionosphere, by the same rule: a real sky's
    // while idle or in the rig replay, none while a sim runs. It is the last
    // one decoded, not consumed, so the GNSS task finds it again after the
    // sim. The fused grid goes straight to the receiver.
    //
    // A replay build that carries the rig sky's own set
    // (-DTR_SIM_REPLAY_GPS_IONO, the Klobuchar bytes of its SignalSim
    // scenario's broadcast file) hands that set over instead, dated the sky's
    // day, as the receiver's: the rig's files are too short to broadcast
    // GPSIon (subframe 4 page 18 comes once every 12.5 min; the three flights'
    // files hold pages 21-25 and 1-4 only), so without it the filter builds
    // the sky with whatever set NVS kept, or none.
    bool getGNSSBroadcastIono(int8_t raw[8], uint16_t& gps_day) const;
    // The rig replay's sky: its GPS day (days since 1980-01-06, the carried
    // flight's ignition); 0 until the replay starts (startReplay, at the end
    // of setup -- after the GNSS task has read the NVS set) or when none runs.
    // main.cpp's ionosphere rule takes no set before it is known, and none
    // dated more than a day from it (raw_iono_rule.h offerRigReplay): neither
    // a pad calibration's from today nor a set the receiver decoded from the
    // real sky before its cold start. Read from the GNSS task.
    uint16_t replaySkyGpsDay() const { return replay_sky_day_.load(std::memory_order_acquire); }
    void setGNSSRawEpochPeriodMs(uint32_t period_ms) { real_.setGNSSRawEpochPeriodMs(period_ms); }
    bool setGNSSRawDopplerPairing(const mosaic::MosaicDopplerPairConfig& c)
    {
        return real_.setGNSSRawDopplerPairing(c);
    }
    bool setGNSSRawMultiband(const mosaic::MosaicMultibandConfig& c, float windup_k)
    {
        return real_.setGNSSRawMultiband(c, windup_k);
    }
    // the replayed IMU's roll, as the real one's: the receiver is real in a sim
    void noteGNSSRollRate(float p_rps) { real_.noteGNSSRollRate(p_rps); }
#elif defined(TR_GNSS_DRIVER_PX1105R) && TR_GNSS_DRIVER_PX1105R
    // The PX1105R image's, by the mosaic's rules (no rig replay on this
    // image): its GPS ionosphere a real sky's while idle, none while a sim
    // runs (the last one decoded, not consumed); the fused grid and the
    // Dopplers in pairs straight to the receiver; and the ephemerides its
    // driver decoded from the subframes, passed on while a sim runs too, as
    // the mosaic's navigation blocks are: they say where the satellites are,
    // not what the IMU did, and the stage only files them.
    bool getGNSSBroadcastIono(int8_t raw[8], uint16_t& gps_day) const;
    void setGNSSRawEpochPeriodMs(uint32_t period_ms) { real_.setGNSSRawEpochPeriodMs(period_ms); }
    void setGNSSL5Carrier(bool on) { real_.setGNSSL5Carrier(on); }
    void setGNSSL5SlipHold(bool on) { real_.setGNSSL5SlipHold(on); }
    bool setGNSSRawDopplerPairing(const mosaic::MosaicDopplerPairConfig& c)
    {
        return real_.setGNSSRawDopplerPairing(c);
    }
    bool getGNSSEphemerisDecoded(gps_eph_t& out) { return real_.getGNSSEphemerisDecoded(out); }
#endif
#if defined(TR_GNSS_DRIVER_SDR) && TR_GNSS_DRIVER_SDR
    // The SDR raw-nav image's fused grid and Doppler means go straight to the
    // board's driver; its ionosphere (the board's 4001 sub-type 4) and its
    // sky's day as the mosaic's, by the same rule (getGNSSBroadcastIono).
    bool getGNSSBroadcastIono(int8_t raw[8], uint16_t& gps_day) const;
    uint16_t replaySkyGpsDay() const { return replay_sky_day_.load(std::memory_order_acquire); }
    void setGNSSRawEpochConfig(uint32_t period_ms, const sdr_rtcm::SdrDopplerMeanConfig& mean,
                               bool l5_rates = false)
    {
        real_.setGNSSRawEpochConfig(period_ms, mean, l5_rates);
    }
#endif

    // Debug passthrough
    void getISM6HG256DebugSnapshot(ISM6HG256DebugSnapshot& snapshot_out) const;
    void getMMC5983MADebugSnapshot(MMC5983MADebugSnapshot& snapshot_out) const;
    void getPollTimingSnapshot(PollTimingSnapshot& snapshot_out) const;
    void resetPollTimingSnapshot();

    // Pad calibration (#1110/#1114), forwarded to the real collector: a
    // request, a once-per-pass poll, a cancel.  Refused (nothing started)
    // while a sim is active — synthetic data has no bias to measure.  The
    // values below are copied from the real collector on Committed and are
    // unchanged otherwise.
    bool          startCalibration(float rotation_z_deg = 0.0f, const float* hg_alignment = nullptr);
    SensorCalPoll pollCalibration();
    void          cancelCalibration();
    bool          calibrationInProgress() const { return real_.calibrationInProgress(); }
    float hg_bias_x = 0.0f, hg_bias_y = 0.0f, hg_bias_z = 0.0f;
    float cal_gravity_mag = 0.0f;

    // Mag hard-iron offset passthrough (issue #96).  In sim, the IIS2MDC
    // path is offline so the setter is a no-op; isIIS2MDCActive() returns
    // the real-collector's state regardless of sim mode so the boot apply
    // path still works after reverting from sim to live.
    bool isIIS2MDCActive() const { return real_.isIIS2MDCActive(); }
    bool setIIS2MDCHardIronOffset(int16_t cx, int16_t cy, int16_t cz);
    // #1590: which chip the real collector found, and its count scale.
    uint8_t magType() const { return real_.magType(); }
    float   magLsbToUt() const { return real_.magLsbToUt(); }

    // #1111: IIS2MDC poll health passthrough.  Real-chip state regardless of
    // sim mode: a stalled bench mag stops the sim's synthetic mag too, since
    // getIIS2MDCData() above rides the real read's cadence.
    bool isIIS2MDCStalled() const { return real_.isIIS2MDCStalled(); }
    void getIIS2MDCDebugSnapshot(IIS2MDCDebugSnapshot& snapshot_out) const;

    // ---- Sim control ----
    void configureSim(const SimConfigData& cfg);
    void configureSimRotation(float ism6_rot_z_deg);
    // #463: sensor→board rotation of the IIS2MDC, so the synthetic mag comes
    // out geodetically correct after the converter re-applies the forward
    // rotation (mirrors configureSimRotation for the ISM6).
    void configureSimIis2mdcRotation(float rot_z_deg);
    // The MMC5983MA's, the same way (config::MMC5983MA_ROT_Z_DEG): only a board
    // with the part gets its samples replaced (the V7, the Tinker-Beetle V2).
    // Its axis signs (a part on the back) need nothing here: the collector
    // applies them as it reads, ahead of this wrapper, so the converter sees a
    // front part turned only about Z, and that is what the sim encodes.
    void configureSimMmcRotation(float rot_z_deg);
    // The MMC5983MA's hard-iron offset, centered counts, that the converter
    // takes off (SensorConverter::setMMCOffset; the FC sets both together).
    // The MMC has no offset register: a real board's counts carry its hard
    // iron and the converter subtracts it.  So the sim adds the offset to the
    // counts it packs, and the subtraction lands on the sim's field, as it
    // does on the bench.  (The IIS2MDC needs nothing: the chip subtracts, and
    // the sim packs what comes out of it.)
    void setSimMmcOffset(int32_t cx, int32_t cy, int32_t cz);
    // Board→rocket mounting rotation (row-major, v_rocket = R * v_board).
    // The sim's physics are rocket-frame; encoders apply the INVERSE so the
    // forward conversion (chip rotZ, then board→rocket) reproduces the
    // simulated values regardless of the configured mounting.
    void configureSimBoardToRocket(const float R[9]);

    // Pad-frame alignment (#508). The sim's physics assume the rocket stands on
    // the rail (pitch = LAUNCH_ANGLE_RAD), but on a bench the board is usually
    // lying flat — so at the instant sim data replaces real data the rocket-frame
    // gravity vector jumps by ~90°. The EKF has accel/mag updates live on the pad
    // and can only explain a large attitude correction with no measured rate by
    // blaming the gyro bias, which then slams to a physically impossible value and
    // is frozen in at launch (accel/mag are gated off in flight) — wrecking
    // attitude for the whole run.
    //
    // Fix the discontinuity at the source: pass the board's ACTUAL resting
    // attitude (rocket-frame "up" from the orientation estimator, plus the
    // rocket-frame mag) and we solve for the fixed rotation that carries the
    // sim's pad attitude onto it. Every synthetic body-frame vector (accel, gyro,
    // mag) is then rotated by it, so the handover is continuous by construction.
    //
    // Rotating the body-frame vectors AND the implied attitude by the same R
    // leaves world-frame acceleration unchanged, so GNSS/baro need no adjustment
    // — the simulated trajectory is identical, only the body frame is re-expressed.
    //
    // `up_rocket` is the unit specific-force ("up") direction in rocket frame.
    // `mag_rocket` is the rocket-frame field in µT; pass nullptr (or a
    // non-physical magnitude) to align on gravity alone.
    void configureSimPadAlignment(const float up_rocket[3], const float mag_rocket[3]);

    // True once a pad alignment has been solved (diagnostics / tests).
    bool  hasPadAlignment() const { return !pad_align_identity_; }
    // Angle of the pad-alignment rotation, degrees (0 when identity).
    float padAlignmentAngleDeg() const;

    void startSim(float ground_pressure_pa);
    void stopSim();
    bool isSimActive() const;
    bool isSimConfigured() const { return configured_; }

    // #971: the FC's current RocketState, pushed in every loop.  The
    // SIM_LANDED hold ends when the flight computer ACTUALLY reaches LANDED
    // rather than after a fixed guess at how long its detector takes.  The
    // guess was 9000 ms against a real requirement of >9000 ms, so the
    // transition missed by a margin of zero on every sim flight.
    void noteRocketState(uint8_t state) { fc_rocket_state_ = state; }

    // The rig replay (SimReplay.h, #1600). A TR_SIM_REPLAY build carries a
    // flight's IMU, barometer and attitude (tools/sim_replay_blob.py); this
    // starts playing them in place of the real sensors' values: the pad until
    // the receiver's fixes give the clock, then each sample at its own GPS
    // time while the COCOM rig plays the same flight's GNSS signals. The
    // receiver's output passes through, so the raw-GNSS shadow, its checks and
    // the flight filter all see one flight. The sim is active from here (the
    // dry-fire gate holds, the log says sim) and stays on the ground after
    // the flight; a Stop ends it, and the physics sim cannot start over it.
    // False in a build without a flight, or if the carried one does not load.
    bool startReplay();
    bool isReplay() const { return replay_on_; }
    // A GPS instant on the MCU clock (esp_timer, us) from a receiver whose
    // driver hands no timed fix: the gnss-sdr-dev board's GPS-to-MCU line,
    // which the flight loop drains (GnssClockData). It sets the replay's
    // clock as a timed fix does. Nothing outside a replay.
    void replayNoteTime(double gps_s, int64_t mcu_us);

    // For the console.
    struct ReplayStatus
    {
        uint8_t  clock_state = 0;     // sim_replay::ReplayClock::State
        float    t_s = 0.0f;          // the latest IMU sample's replay time, s from ignition
        bool     have_t = false;      // false: before the clock (the pad, looped)
        uint8_t  phase = 0;           // its phase (0 pad .. 6 landed)
        uint32_t fixes = 0, outside = 0, restarts = 0;
        float    last_fix_t_s = 0.0f; // the latest of the rig's fixes, s from ignition
    };
    void replayStatus(ReplayStatus& out) const;
#if TR_SIM_RAW_REPLAY_CLOCK
    // The replay's time (s from ignition) at a recent 32-bit MCU stamp
    // (micros(): a sample's, a navigation state's); false before the clock.
    bool replayTAt(uint32_t time_us, double& t_s) const;
    // The high-g bias the converter takes off (m/s^2, board frame:
    // SensorConverter::setHighGBias), which the replayed high-g counts then
    // carry (packISM6): where the low-g rail hands over to the high-g channel
    // the flight's own specific force comes out, and the log's conversion and
    // the offline harness, which take the logged bias off, agree with the
    // flight computer. main.cpp hands the converter's over each IMU window.
    void setReplayHighGBias(float bx, float by, float bz)
    {
        replay_hg_bias_[0] = bx;
        replay_hg_bias_[1] = by;
        replay_hg_bias_[2] = bz;
    }
#endif

private:
    // ========================================================================
    // Sim phases
    // ========================================================================
    enum SimPhase : uint8_t
    {
        SIM_IDLE = 0,
        SIM_PRELAUNCH,
        SIM_POWERED,
        SIM_COASTING,
        SIM_DESCENT,
        SIM_LANDED
    };

    // ========================================================================
    // Members
    // ========================================================================
    SensorCollector& real_;

    SimConfigData cfg_         = {};
    bool          configured_  = false;
    SimPhase      phase_       = SIM_IDLE;
    uint8_t       fc_rocket_state_ = 0;   // #971: last state the FC reported
    uint32_t      phase_start_ms_ = 0;
    uint32_t      last_step_us_   = 0;

    // Physics state (SI)
    float altitude_m_       = 0.0f;
    float velocity_mps_     = 0.0f;   // positive = up
    float accel_mps2_       = 0.0f;   // net acceleration (vertical, excludes gravity)
    float sim_time_s_       = 0.0f;
    float ground_pressure_pa_ = 101325.0f;

    // Attitude state (pitch-plane only, 0 = horizontal, π/2 = vertical nose-up)
    float pitch_rad_        = 0.0f;
    float pitch_rate_rps_   = 0.0f;

    // Inverse rotation (body frame → sensor frame) for ISM6 encoding
    float ism6_inv_c_ = 1.0f;   // cos(config_angle)
    float ism6_inv_s_ = 0.0f;   // sin(config_angle)

    // Inverse rotation (board frame → sensor frame) for IIS2MDC encoding (#463)
    float iis_inv_c_ = 1.0f;
    float iis_inv_s_ = 0.0f;
    float mmc_inv_c_ = 1.0f;    // configureSimMmcRotation
    float mmc_inv_s_ = 0.0f;
    int32_t mmc_off_[3] = {0, 0, 0};   // setSimMmcOffset

    // Inverse board→rocket rotation (rocket frame → board frame), i.e. the
    // transpose of the configured mounting matrix.  Identity by default.
    float b2r_inv_[9] = {1.0f, 0.0f, 0.0f,
                         0.0f, 1.0f, 0.0f,
                         0.0f, 0.0f, 1.0f};
    bool  b2r_identity_ = true;

    inline void rocketToBoard(float &x, float &y, float &z) const
    {
        if (b2r_identity_) return;
        const float bx = b2r_inv_[0] * x + b2r_inv_[1] * y + b2r_inv_[2] * z;
        const float by = b2r_inv_[3] * x + b2r_inv_[4] * y + b2r_inv_[5] * z;
        const float bz = b2r_inv_[6] * x + b2r_inv_[7] * y + b2r_inv_[8] * z;
        x = bx; y = by; z = bz;
    }

    // Pad-frame alignment (#508), applied to every synthetic ROCKET-frame vector
    // before rocketToBoard(). Identity until configureSimPadAlignment() runs, so
    // an un-aligned sim behaves exactly as before.
    float pad_align_[9] = {1.0f, 0.0f, 0.0f,
                           0.0f, 1.0f, 0.0f,
                           0.0f, 0.0f, 1.0f};
    bool  pad_align_identity_ = true;

    inline void applyPadAlign(float &x, float &y, float &z) const
    {
        if (pad_align_identity_) return;
        const float rx = pad_align_[0] * x + pad_align_[1] * y + pad_align_[2] * z;
        const float ry = pad_align_[3] * x + pad_align_[4] * y + pad_align_[5] * z;
        const float rz = pad_align_[6] * x + pad_align_[7] * y + pad_align_[8] * z;
        x = rx; y = ry; z = rz;
    }

    // The sim's own pad-attitude reference vectors in rocket frame, at
    // pitch = LAUNCH_ANGLE_RAD. These are what configureSimPadAlignment maps
    // ONTO the measured pad vectors.
    void simPadReference(float up_out[3], float mag_out[3]) const;

    // GNSS fallback timer (for indoor testing without GPS fix)
    uint32_t last_gnss_real_us_ = 0;
    uint32_t gnss_timer_us_     = 0;
    static constexpr uint32_t GNSS_FALLBACK_INTERVAL_US = 40000;  // 25 Hz
    static constexpr uint32_t GNSS_FALLBACK_TIMEOUT_US  = 100000; // 100 ms

    // ========================================================================
    // Physics constants
    // ========================================================================
    static constexpr float GRAVITY        = 9.80665f;
    static constexpr float CD             = 0.5f;
    static constexpr float REFERENCE_AREA = 0.0019635f; // pi * 0.025^2 (50mm dia)
    static constexpr float PRELAUNCH_DURATION_MS = 5000.0f;

    // Synthetic Earth field at ~38N (NED, µT). Shared by both mag encoders and
    // by simPadReference() so the alignment reference cannot drift from what the
    // encoders actually emit.
    static constexpr float B_NORTH = 22.0f;
    static constexpr float B_EAST  =  5.0f;
    static constexpr float B_DOWN  = 42.0f;

    // Attitude dynamics defaults (typical model rocket)
    static constexpr float LAUNCH_ANGLE_RAD = 85.0f * 3.14159265f / 180.0f;  // 5° from vertical
    static constexpr float CP_CG_DIST_M    = 0.075f;   // 1.5 cal stability margin (50mm body)
    static constexpr float I_TRANSVERSE     = 0.02f;    // kg⋅m² (500g, 0.6m rocket)

    static constexpr float C_DAMP           = 20.0f;    // pitch damping coefficient

    // ISM6 sensitivity constants (for ±16g low-G, ±256g high-G, ±4000dps gyro)
    static constexpr float ACC_LOW_MS2_PER_LSB  = (16.0f * 1000.0f / 32768.0f) * 1.0e-3f * GRAVITY;
    static constexpr float ACC_HIGH_MS2_PER_LSB = (256.0f * 1000.0f / 32768.0f) * 1.0e-3f * GRAVITY;
    static constexpr float GYRO_DPS_PER_LSB     = sim_sensor_model::kIsm6GyroDpsPerLsb;  // #369, not FS/32768

    // ========================================================================
    // Physics methods
    // ========================================================================
    void stepPhysics(float dt);
    void stepPrelaunch(uint32_t elapsed_ms);
    void stepPowered(float dt);
    void stepCoasting(float dt);
    void stepDescent(float dt);

    float airDensity(float alt_m) const;
    float pressureAtAltitude(float alt_m) const;
    float dragAccel(float velocity, float alt) const;

    // ========================================================================
    // Sensor encoding (inverse of SensorConverter formulas)
    // ========================================================================
    void encodeISM6(uint32_t time_us, ISM6HG256Data& out);
    void encodeBMP585(uint32_t time_us, BMP585Data& out);
    void encodeMMC5983MA(uint32_t time_us, MMC5983MAData& out);
    void encodeIIS2MDC(uint32_t time_us, IIS2MDCData& out);
    void encodeGNSS(uint32_t time_us, GNSSData& out);

    // Rocket-frame values to each chip's raw counts (rocket -> board ->
    // sensor): the step the physics sim and the replay share.
    void packISM6(uint32_t time_us, float ax, float ay, float az,
                  float gx_dps, float gy_dps, float gz_dps, ISM6HG256Data& out) const;
    void packMMC5983MA(uint32_t time_us, float bx, float by, float bz, MMC5983MAData& out) const;
    void packIIS2MDC(uint32_t time_us, float bx, float by, float bz, IIS2MDCData& out) const;

    // ========================================================================
    // The rig replay
    // ========================================================================
    sim_replay::SimReplay   replay_;
    sim_replay::ReplayClock replay_clock_;   // under replay_mux_: fixes on the shadow's core, samples on the loop's
    mutable portMUX_TYPE    replay_mux_ = portMUX_INITIALIZER_UNLOCKED;
    bool  replay_on_ = false;
    float replay_b_ned_[3] = {};             // the pad's field, uT: TR_GeoMag, as the flight computer models it
    float replay_last_t_ = 0.0f;             // the latest IMU sample's (replayStatus)
    bool  replay_last_have_t_ = false;
    uint8_t replay_last_phase_ = 0;
#if TR_SIM_RAW_REPLAY_CLOCK
    float replay_hg_bias_[3] = {};           // setReplayHighGBias
    std::atomic<uint16_t> replay_sky_day_{0};   // replaySkyGpsDay
    uint32_t replay_pps_seen_ = 0;           // the driver's 1PPS checks handed to the clock (replayNoteEpoch)
#endif

    // The flight at a sensor sample's instant (its 32-bit stamp, micros()).
    void replaySampleAt(uint32_t time_us, sim_replay::Sample& s, bool is_imu);
    // The field the magnetometer reads in that attitude, rocket frame, uT.
    void replayField(const sim_replay::Sample& s, float b[3]) const;
    void replayNoteFix(const gnss_raw::TimedFix& f);
#if TR_SIM_RAW_REPLAY_CLOCK
    void replayNoteEpoch(const gnss_raw::TimedRawEpoch& e);
#endif
};

#endif // SENSOR_COLLECTOR_SIM_H
