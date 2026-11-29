// ==========================================================================
// SECTION: Includes, board selection, and compile-time configuration
// ==========================================================================
#include <TR_NVS.h>

// Configuration Parameters
#include "config.h"
#include "baro_gate_policy.h"

// Libraries
#include <TR_Sensor_Collector.h>
#include <imu_drain_window.h>     // #1191: mean + worst-sample stats over each IMU drain pass
#include <hg_cal_math.h>          // the high-g's six-face alignment to the low-g (HG_CAL_*)
#include <TR_Sensor_Collector_Sim.h>
#include <TR_I2C_Interface.h>
#include <TR_I2S_Stream.h>
#include <i2s_tx_fill_policy.h>
#include <TR_Sensor_Data_Converter.h>
#include <TR_Orientation.h>
#include <TR_GpsInsEKF.h>
#if TR_RAW_GNSS_PRIMARY
#include "raw_nav_adapter.h"
#endif
#include "raw_nav_auto.h"     // which filter the one image flies this boot (TR_RAW_NAV_AUTO); RAW_NAV_WHEN
#include <EkfGnssFeed.h>      // #1107: the GNSS input the EKF is handed each tick
#include <TR_GeoMag.h>
#include <TR_KinematicChecks.h>
#include <MainDeployGate.h>    // #834 item 4: main-deploy source-of-truth gate
#include <GnssAscentGate.h>    // GNSS held out of the EKF + apogee vote until it qualifies after burnout
#include <InertialVertical.h>  // the IMU's own vertical velocity and pitch: the apogee vote by sensor
#include <landing_transition_policy.h> // #1137 items 7-8: the LANDED dwell and bounded gyro veto
#include <sensor_staleness_policy.h> // #1137 items 10/12: debounced scorecard staleness
#include <GroundRefFreeze.h>   // #1108: hold the ground datum while the vehicle is moving
#include <RecoveryArmGate.h>   // #1176: arming gate for a restored flight
#include <RestoredBurnout.h>   // #1776: burnout on a restore that has none
#include <BurnoutDetector.h>      // shared burnout detector (#197/#256)
#include <DeploymentDetector.h>   // shared recovery-deployment detector
#include <TR_MagCalibrator.h>
#include <mag_cal_mmc.h>
#include <TR_ServoControl_ledc_mult.h>
#include <TR_GuidancePN.h>
#include <TR_ControlMixer.h>
#include <RocketComputerTypes.h>
#include <GuidancePointGate.h>    // #435: pure cmd-28 acceptance gate (host-tested)
#include <RollProfileGate.h>      // #1115: total wrap180f + roll-profile acceptance gate (host-tested)
#include <PyroConfigGate.h>       // #1775: pyro trigger acceptance check (host-tested)
#include <gnss_log_policy.h>      // the REDUCED GNSS log's SBF cut (host-tested)
#include <TR_OTA_Receiver.h>      // FC-side OTA relay receiver (#8 Phase 4)
#include <TR_OTA_Backend_esp.h>
#include <esp_system.h>           // esp_restart after a verified relayed OTA
#include <driver/spi_master.h>
#include <esp_timer.h>
#include <esp_ota_ops.h>          // Layer 4: esp_ota_mark_app_valid_cancel_rollback (#8/#13)
#include <esp_app_desc.h>         // esp_app_get_description() for FC_IDENTITY version push (#8)
#include <BoardIdentity.h>       // #773 step 2: provisioned board revision
#include <flight_snapshot_answer.h>   // how the OC's answer to GET_FLIGHT_SNAPSHOT reads (host-tested)
#include <driver/gpio.h>
#include <esp_attr.h>            // RTC_NOINIT_ATTR for the #848 power-hold latch flag
#include "pwr_hold_policy.h"     // #848: boot reconciliation decision table
#include "boot_cue_policy.h"     // #1188: boot LED cue decision table
#include "runcam_probe_policy.h" // CENJARS 11-01: the RunCam readiness probe never waits on the loop
#include "pwr_hold_release_policy.h" // #1137 item 9: the LANDED hold-release test
#include "sim_flight_policy.h"   // #1104: sim edge rule + latched dry-fire predicate (TR_Sensor_Collector_Sim)
#include "oc_cmd_session_gate.h" // #1105: no replay of one-shot commands across an FC boot
#include "fc_ota_session_policy.h" // #1116: the FC's own exit from an OTA image session nobody ends
#include "fc_rescue_policy.h"     // rescue mode: an FC that cannot finish booting still takes an update
#include "roll_control_mode_policy.h" // #1137 item 6: which roll law runs this tick
#include "guidance_gate_policy.h"   // GTV 2026-11-01: guidance origin, heading trust, why it is not steering
#include "test_mode_gate_policy.h"   // #1137 item 5: the #363 failsafe and the test-command gates
#include "flight_timeout_policy.h"  // #1753: the INFLIGHT timeout holds for an owed or just-fired channel
#include "thrust_axis_policy.h"     // #1755: the boost thrust axis against an AUTO frame
#include "pyro_restore_policy.h"    // #1760: a fire that had started is not repeated after a reset
#include "restore_control_policy.h" // #1769: roll control after a restore waits for a trusted velocity
#include "restore_clock_policy.h"   // #1777: the restored flight clock counts this boot from its start
#include "landed_sends_policy.h"    // #1779: the LANDED clear, retried and repeated, and END_FLIGHT
#include "mount_health_policy.h"    // #1755: the apps' "Mounting" dot: an AUTO frame confirmed on the pad lately
#include "oc_cmd_dedup.h"        // #1112: dispatch only on the poll pass; bounded config retry
#include "servo_pin_policy.h"    // servoPinsValid(): a Beetle int -1 pin is unmapped, not GPIO 0xFFFFFFFF
#include "loop_profile.h"        // bench only: -DTR_LOOP_PROFILE=1 section profiler (TR_LP_LAP)
#include "scap_sense_policy.h"   // #1409: the V10's V_SCAP reading as FcStatusData.scap_mv
#include <atomic>
#include <esp_adc/adc_oneshot.h>  // #1409: the V10's hold-up cap sense (V_SCAP_ADC)
#include <esp_adc/adc_cali.h>
#include <esp_adc/adc_cali_scheme.h>
#include <driver/uart.h>
#include <esp_private/esp_gpio_reserve.h>
#include <esp_private/gpio.h>      // gpio_func_sel
#include <rom/gpio.h>              // esp_rom_gpio_connect_out_signal
#include <soc/gpio_sig_map.h>      // SIG_GPIO_OUT_IDX
#include <soc/gpio_sig_map.h>      // SIG_GPIO_OUT_IDX
#include <soc/io_mux_reg.h>        // PIN_FUNC_GPIO
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <nvs_flash.h>
#include <esp_heap_caps.h>
#include <new>                    // placement new: the raw-GNSS shadow filter (#1600)
#include <RawGnssShadow.h>        // TR_RawGnssShadow (#1600)
#include <ReceiverProfileApply.h> // the receiver's profile into its configs (TR_GNSSRaw/ReceiverProfile.h)
#if TR_HEADING_FIT_BENCH
#include <HeadingFitBench.h>      // the heading fit's bench (TR_HEADING_FIT_BENCH)
#endif
#ifdef TR_BENCH_MB_BLOCKS
#include <MosaicMultibandBench.h> // the bands' combination's bench (TR_BENCH_MB_BLOCKS)
#include TR_BENCH_MB_BLOCKS       // its recorded MeasEpochs: a scratch file the bench build names, never the repo's
#endif
#if (defined(TR_GNSS_DRIVER_AUTO) && TR_GNSS_DRIVER_AUTO) || (defined(TR_GNSS_DRIVER_SDR) && TR_GNSS_DRIVER_SDR)
#include <SdrAid.h>               // the 4002 frames to the gnss-sdr-dev board: the flight's phase, a bench's P1 script
#include <GnssClockRecord.h>      // gnssClockGpsAt: GPS time off the board's clock line
#include "sdr_phase_policy.h"     // the flight phase the board's tracking loops follow (host-tested)
#include "sdr_aid_policy.h"       // the attitude and the rests the board is sent beside it (host-tested)
#include "sdr_align_policy.h"     // the board IMU's mounting: its report to the apps, their commands to it (host-tested)
#include "sdr_imu_status_policy.h" // whether the board's IMU aids its loops: the apps' health dot (host-tested)
#endif
#if TR_RAW_NAV_MOSAIC
#include <SbfNav.h>               // the mosaic-G5's navigation blocks as gps_eph_t (TR_GNSSReceiverMosaic_Serial)
#include "raw_iono_rule.h"        // which broadcast ionosphere it builds with (host-tested)
#include "raw_nav_drain.h"        // when it files the receiver's navigation blocks (host-tested)
#endif
#if TR_RAW_NAV_SDR || TR_RAW_NAV_PX1105R
#include "raw_iono_rule.h"        // the mosaic's rule, for the receiver's ionosphere and the app's
#endif
#include "nav_start_policy.h"     // #1762: the start without GNSS on every receiver, and a late fix's take-over (host-tested)
#include "gnss_fix_policy.h"      // #1763: only a record with a usable fix is new GPS for the apogee and landing votes (host-tested)
#include "fin_eject_policy.h"     // #1768: once the eject occurs the fins' pulses and rail are cut for the flight (host-tested)
#include "servo_pad_policy.h"     // #1770: when the servos relax, with servo control on or off (host-tested)
#include "pad_average.h"          // the pad survey's pad average; #1783: a sim's reset opens it again (host-tested)
#if TR_RAW_NAV_SDR
#include "sdr_nav_start_policy.h" // the board's boot check, and its names for the start rule (host-tested)
#endif
#if TR_RAW_NAV_P4
#include <esp_memory_utils.h>     // esp_ptr_external_ram: where the filter's blocks went
#include "raw_nav_policy.h"       // crash loop, transonic lockout, nav resends, restarts, restore wait (host-tested)
#include "raw_vote_guard.h"       // the filter's apogee votes against the barometer's climb (host-tested)
#endif
#include <gnss/types.h>           // GNSS_SYS_* (the console's satellite names)
#include <esp_log.h>
#include <esp_task_wdt.h>
#include <esp_system.h>
#include <esp_rom_sys.h>           // esp_rom_delay_us
#include <CRC32.h>
// The Tinker-Beetle V2's ESP32-S3FH4R2 boots from the 4 MB in its package: an
// image that declares the base 8 MB is refused by its bootloader before any
// firmware runs, with no log of ours (the project CMakeLists appends
// sdkconfig.defaults.flash4mb last for M2). A build dir configured before that
// overlay existed keeps 8 MB, because IDF never re-applies defaults to an
// sdkconfig that is already there.
#if TR_BOARD_M2 && !defined(CONFIG_ESPTOOLPY_FLASHSIZE_4MB)
#error "Stale sdkconfig: a Tinker-Beetle V2 (TR_BOARD_M2) flight computer image must declare 4 MB of flash (CONFIG_ESPTOOLPY_FLASHSIZE_4MB, from sdkconfig.defaults.flash4mb) — its ESP32-S3FH4R2 has no more, and the bootloader of an 8 MB image refuses it. rm build_m2/sdkconfig && idf.py -B build_m2 -DTR_BOARD_M2=1 build"
#endif
static const char* TAG = "FC";

// IDF-native timing helpers — replace the Arduino-shim time_ms()/time_us()
// that used to come in via compat.h.  Returned as uint32_t to keep
// arithmetic width unchanged at the (many) call sites that compare
// against a stashed timestamp.  Named with the `time_*()` prefix so
// they don't collide with existing parameters and locals called `now_ms`
// / `now_us` throughout this file.
static inline uint32_t time_ms() { return (uint32_t)(esp_timer_get_time() / 1000); }
static inline uint32_t time_us() { return (uint32_t)esp_timer_get_time(); }
// `delay_ms(N)` (Arduino) → `delay_ms(N)` here, wraps vTaskDelay.  Keeps
// existing single-line call-site form; pdMS_TO_TICKS handles the
// configTICK_RATE_HZ conversion.
static inline void     delay_ms(uint32_t ms) { vTaskDelay(pdMS_TO_TICKS(ms)); }

// Firmware revision recorded in the flight settings snapshot (#165).
// Injected by CMake (git rev-parse / git diff); fall back when building
// outside the IDF build (e.g. host tests) so main.cpp stays compilable.
#ifndef FW_GIT_SHA
#define FW_GIT_SHA "unknown"
#endif
#ifndef FW_GIT_DIRTY
#define FW_GIT_DIRTY 0
#endif

// EKF timeUpdate()/measUpdate() allocate ~7.5 KB of temporary 15x15 matrices
// on the stack.  The FreeRTOS task in app_main() is created with 16 KB.

// ==========================================================================
// SECTION: Sensor collector and hardware objects
// ==========================================================================
// IMU sensor data collection library (real hardware)
SensorCollector sensor_collector_hw(config::ISM6HG256_CS,
                                    config::ISM6HG256_INT,
                                    config::ISM6HG256_UPDATE_RATE,
                                    config::BMP585_CS,
                                    config::BMP585_INT,
                                    config::BMP585_UPDATE_RATE,
                                    config::MMC5983MA_CS,
                                    config::MMC5983MA_INT,
                                    config::MMC5983MA_UPDATE_RATE,
                                    config::IIS2MDC_SDA,
                                    config::IIS2MDC_SCL,
                                    config::IIS2MDC_INT,
                                    config::IIS2MDC_I2C_FREQ_HZ,
                                    config::IIS2MDC_I2C_ADDR,
                                    config::GNSS_UPDATE_RATE,
                                    config::GNSS_RX,
                                    config::GNSS_TX,
                                    config::GNSS_RESET_N,
                                    config::GNSS_SAFEBOOT_N,
                                    config::USE_BMP585,
                                    config::USE_MMC5983MA,
                                    config::USE_IIS2MDC,
                                    config::USE_GNSS,
                                    config::USE_ISM6HG256,
                                    config::SPI_SPEED,
                                    config::ISM6_LOW_G_FS_G,
                                    config::ISM6_HIGH_G_FS_G,
                                    config::ISM6_GYRO_FS_DPS);

// Sim wrapper: passthrough when sim inactive, replaces data when sim active
SensorCollectorSim sensor_collector(sensor_collector_hw);

// I2C interface for command/config channel to OutComputer
TR_I2C_Interface i2c_interface(config::ESP_I2C_ADR);

// I2S stream for high-frequency telemetry to OutComputer
static TR_I2S_Stream i2s_stream;
SensorConverter sensor_converter;

// Hard-iron mag calibration (issue #96).  Runs only while rocket_state ==
// MAG_CALIBRATION; pad cal flow only, gated against any in-air state.
static MagCalibrator mag_calibrator;
static int64_t mag_cal_last_status_us = 0;
static bool    mag_cal_status_dirty   = false;  // true → publish on next tick regardless of cadence

// IIS2MDC OFFSET regs are zeroed by softReset() inside sensor_collector.begin(),
// so a calibrated boot has to defer the chip-side write until after begin()
// completes.  Loaded from NVS in setup(); applied after sensor_collector.begin().
static int16_t pending_mag_cx = 0, pending_mag_cy = 0, pending_mag_cz = 0;
// #773 step 2: what this BOARD says it is, read from NVS at boot. Empty when
// the board has never been provisioned, which is a distinct, reportable state
// and must never read as agreement with anything.
static char    provisioned_board_rev[board_identity::kMaxRev + 1] = {0};

static bool    pending_mag_apply = false;

// The magnetometer the hard-iron calibration belongs to.  One runs on any
// board: the I2C slot's chip when begin() found one (IIS2MDC, or the QMC5883P
// behind it), else the MMC5983MA on the boards that carry one (the
// Tinker-Beetle V2; a V7 whose slot probe found nothing).  The IIS2MDC takes
// the offset in its OFFSET registers; the MMC has none, so the converter
// subtracts it (setMMCOffset), in MMC counts.  The calibrator, the NVS
// cx/cy/cz and the apps speak 0.15 µT counts either way (mag_cal_mmc.h).
static bool magCalOnMmc()
{
    return config::USE_MMC5983MA && !sensor_collector.isIIS2MDCActive();
}

static const char* magCalChipName()
{
    return magCalOnMmc() ? "MMC5983MA" : sensor_collector_hw.magName();
}

// Program a hard-iron offset (calibrator counts) into the running
// magnetometer.  False when there is none yet (an I2C chip not up).
static bool programMagOffset(int16_t cx, int16_t cy, int16_t cz)
{
    if (sensor_collector.isIIS2MDCActive())
        return sensor_collector.setIIS2MDCHardIronOffset(cx, cy, cz);
    if (magCalOnMmc())
    {
        const int32_t ox = mag_cal_mmc::toMmcCounts(cx);
        const int32_t oy = mag_cal_mmc::toMmcCounts(cy);
        const int32_t oz = mag_cal_mmc::toMmcCounts(cz);
        sensor_converter.setMMCOffset(ox, oy, oz);
        sensor_collector.setSimMmcOffset(ox, oy, oz);   // a sim's counts carry it too
        return true;
    }
    return false;
}

// #1303: program the stored hard iron, clearing the pending flag ONLY on a
// real success.  Called at boot and retried from the flight loop until it
// takes, so a magnetometer that comes up late still flies calibrated.
static bool applyPendingMagOffset(const char* why)
{
    if (!pending_mag_apply) return true;
    const bool ok = programMagOffset(pending_mag_cx, pending_mag_cy, pending_mag_cz);
    if (ok) pending_mag_apply = false;
    ESP_LOGI(TAG, "%s hard-iron offset applied (%s): (%d,%d,%d) %s%s",
             magCalChipName(), why,
             (int)pending_mag_cx, (int)pending_mag_cy, (int)pending_mag_cz,
             ok ? "OK" : "FAILED",
             // #1773: the offset is held for the MMC5983MA's counts, but it did not come up
             magCalOnMmc() && sensor_collector_hw.mmc5983maMissing() ? " (no MMC5983MA this boot)" : "");
    return ok;
}

// Mag-cal session state.
//
// mag_cal_session_active: true between MAG_CAL_START and either a
// successful verify-pass (= APPLIED, NVS written) or any abort path
// (verify-fail-then-abort, plain abort, retry-back-to-sampling, etc).
// Drives the prior-OFFSET cache lifetime: we snapshot the currently-
// persisted offsets at session start so any abort restores them, and
// zero the chip during the session so SAMPLING sees raw mag values
// (otherwise a recalibration would fit the *residual* hard-iron, then
// overwrite the prior full cal with that partial value and immediately
// fail verification — observed by user 2026-05-26).
//
// mag_cal_verify_active: true between MAG_CAL_ACCEPT and the next
// evaluateVerify() — drives the timer-based polling block.
static int64_t mag_cal_verify_start_us = 0;
// #382: explicit "evaluate on the next tick" request from MAG_CAL_VERIFY_DONE.
// The old signal was mag_cal_verify_start_us = 0, relying on (now - 0) >= 60 s
// — which is FALSE for the first 60 s of uptime, so a Done tap during a
// right-after-boot bench cal silently did nothing until the safety timeout.
static bool    mag_cal_verify_eval_now = false;
static int16_t mag_cal_prior_cx = 0, mag_cal_prior_cy = 0, mag_cal_prior_cz = 0;
static bool    mag_cal_session_active = false;

// #1118: MAG_CALIBRATION suppresses launch detection (kinematicChecks() is
// skipped for the whole state so a hand tumble cannot latch launch_flag), and
// the state had no timeout, no auto-exit and no #363-style failsafe. A session
// left open — a mis-tap on the pad, or any of the four documented app-side
// strand paths — meant that if the motor was lit, launch_flag could never
// latch, enterInflight() was never called, servicePyroChannels() never ran and
// the OC never opened a flight log: no drogue, no main, no data.
//
// Two independent ways out that do not depend on the app:
//   * a session timeout, and
//   * a launch failsafe that is deliberately tumble-proof. It cannot key on
//     launch_flag (the detector is off), so it watches barometric altitude
//     instead: pressure_altitude_m is still computed every pass during cal,
//     and a hand tumble on the pad cannot produce tens of metres of sustained
//     climb.
static uint32_t mag_cal_start_ms      = 0;
static float    mag_cal_entry_alt_m   = 0.0f;
static bool     mag_cal_entry_alt_ok  = false;
static uint32_t mag_cal_climb_since_ms = 0;

// Generous — a careful cal is minutes of deliberate rotation — but bounded.
static constexpr uint32_t MAGCAL_SESSION_TIMEOUT_MS = 15u * 60u * 1000u;
// Tens of metres, as #1118 specifies: far above tumble/handling noise and far
// below the altitude at which a deployment decision matters.
static constexpr float    MAGCAL_LAUNCH_ALT_M       = 30.0f;
static constexpr uint32_t MAGCAL_LAUNCH_HOLD_MS     = 1000u;
static bool    mag_cal_verify_active  = false;
// Safety timeout for the verify window — was originally a 5 s auto-
// dispatch but #148 turned verify into a user-driven step (the iOS
// "Done verifying" button sends MAG_CAL_VERIFY_DONE).  60 s is a
// safety only: if the user walks away without tapping anything, the
// FC eventually evaluates so the chip isn't left with unverified
// offsets indefinitely.
static constexpr int64_t MAG_CAL_VERIFY_DURATION_US = 60'000'000;

#if TR_RAW_GNSS_PRIMARY
// #1590: a stored hard-iron calibration is what takes the magnetometer's hard
// iron out now -- the one NVS kept, applied at boot (applyPendingMagOffset),
// or one a calibration saved or the app pushed since.  The navigation filter
// takes no heading from the magnetometer without one.  The collector's flag
// alone says only that an offset was asked of it this boot: MAG_CAL_START, a
// failed verify and a retry write zeros, and ending the first calibration a
// board ever had "restores" zeros.  So zeros, a session still open (sampling
// at zero, or verifying a candidate not yet stored), and a stored offset not
// yet applied (a magnetometer that came up late) are none.  No real board's
// hard iron is under one count on every axis.
static bool magHardIronApplied()
{
    if (mag_cal_session_active || pending_mag_apply) return false;
    if (magCalOnMmc())
    {
        // The MMC5983MA's is the converter's software offset.
        int32_t ox = 0, oy = 0, oz = 0;
        sensor_converter.mmcOffset(ox, oy, oz);
        return ox != 0 || oy != 0 || oz != 0;
    }
    int16_t cx = 0, cy = 0, cz = 0;
    if (!sensor_collector_hw.iis2mdcHardIronOffset(cx, cy, cz)) return false;
    return cx != 0 || cy != 0 || cz != 0;
}
#endif

// Gyro zero-rate bias restored from NVS (#132).  Applied to sensor_collector
// after begin(), alongside the mag offsets, so a stored sensor cal survives
// reboots without the app connected.
static int16_t pending_gyro_cal_x = 0, pending_gyro_cal_y = 0, pending_gyro_cal_z = 0;
static bool    pending_gyro_cal_apply = false;

static ISM6HG256Data ism6hg256_data;
static BMP585Data bmp585_data;
static uint8_t bmp585_data_buffer[SIZE_OF_BMP585_DATA];
static MMC5983MAData mmc5983ma_data;
static uint8_t mmc5983ma_data_buffer[SIZE_OF_MMC5983MA_DATA];
static IIS2MDCData iis2mdc_data;
static uint8_t iis2mdc_data_buffer[SIZE_OF_IIS2MDC_DATA];
static IIS2MDCDataSI iis2mdc_latest_si = {};
static bool have_iis2mdc_si = false;
static GNSSData gnss_data;
static uint8_t gnss_data_buffer[SIZE_OF_GNSS_DATA];
static GNSSSatData gnss_sat_data;   // per-satellite report, logged beside gnss_data (GNSS_SAT_MSG)
static NonSensorData non_sensor_data;
static uint8_t non_sensor_data_buffer[SIZE_OF_NON_SENSOR_DATA];

typedef struct
{
    uint8_t type;
    uint8_t len;
    uint8_t payload[MAX_PAYLOAD];
} I2STxMessage;

static QueueHandle_t i2s_tx_queue = nullptr;
static TaskHandle_t  i2s_sender_task_handle = nullptr;
// #1760: SNAPSHOT_MSG frames the queue has taken (the loop task, enqueueI2STx)
// and the sender has written into the DMA ring (i2sSenderTask). FIFO, so the
// Nth one queued is the Nth one written: a pyro pulse waits for the snapshot
// that records its channel as started to be written, plus one ring.
static std::atomic<uint32_t> i2s_snap_queued{0};
static std::atomic<uint32_t> i2s_snap_written{0};

// ==========================================================================
// SECTION: I2C link to the Out Computer
// ==========================================================================
// Cache for config frame bytes read in the same I2S transaction as the
// OUT_STATUS_RESPONSE.  The ESP32 I2S slave hardware FIFO discards bytes
// remaining after a master STOP, so both frames must be read in one shot.
static constexpr size_t COMBINED_READ_SIZE = 96;  // 10 (response) + up to 86 (config)
static uint8_t  cfg_read_cache[COMBINED_READ_SIZE];
static size_t   cfg_read_cache_len = 0;

// Flight loop parameters
uint32_t last_flight_loop_update_time = 0;
uint32_t flight_loop_period = (uint32_t)(1000000/config::FLIGHT_LOOP_UPDATE_RATE);
uint32_t last_non_sensor_tx_time_us = 0;
uint32_t non_sensor_tx_period_us = (uint32_t)(1000000UL / config::NON_SENSOR_UPDATE_RATE);

uint32_t i2s_tx_ok = 0;
uint32_t i2s_tx_fail = 0;
int i2s_last_tx_err = ESP_OK;
uint32_t i2c_query_ok = 0;
uint32_t i2c_query_fail = 0;
uint32_t i2c_gor_max_us = 0;  // peak status-query (I2C master read) duration per diagnostic window
uint32_t i2s_tx_ism6_ok = 0;
uint32_t i2s_tx_ism6_fail = 0;
uint32_t i2s_tx_bmp_ok = 0;
uint32_t i2s_tx_bmp_fail = 0;
uint32_t i2s_tx_mmc_ok = 0;
uint32_t i2s_tx_mmc_fail = 0;
uint32_t i2s_tx_iis2mdc_ok = 0;
uint32_t i2s_tx_iis2mdc_fail = 0;
uint32_t i2s_tx_gnss_ok = 0;
uint32_t i2s_tx_gnss_fail = 0;
uint32_t i2s_tx_ns_ok = 0;
uint32_t i2s_tx_ns_fail = 0;
uint32_t i2s_tx_enqueue_ok = 0;
uint32_t i2s_tx_enqueue_drop = 0;

// --- Loop timing instrumentation ---
static uint32_t lt_ekf_total_us = 0;
static uint32_t lt_ekf_max_us = 0;
static uint32_t lt_ekf_count = 0;
static uint32_t lt_loop_count = 0;
static uint32_t lt_loop_max_us __attribute__((unused)) = 0;
// Free-running EKF update-tick counter (#529) — unlike the lt_* diagnostics
// above it is never reset.  Published as NonSensorData.ekf_ticks (uint16 wrap)
// so the flight log records the achieved EKF cadence for the replay tool.
static uint32_t ekf_tick_counter = 0;

// --- Converted SI values (latest sample of each sensor) ---
static ISM6HG256DataSI ism6_latest_si = {};
// #1191: low-g near-rail verdict for the estimator pass, taken from the drain
// window's WORST raw sample per sensor axis (imu_drain_window.h says why not
// the mean, and why sensor axes rather than body axes).  Set where the window
// is averaged, consumed by the low-g/high-g channel switch in the EKF-input
// block; retained across passes that drain nothing, exactly as ism6_latest_si
// is.  The bar is the same 15.5 g the body-frame test used, in raw LSB.
static bool ism6_low_g_near_rail = false;
// #1326: the IMU drain window lives here because its two halves run at
// DIFFERENT rates — the drain below fills it every loop_fc() pass (~3760/s on
// a V9), and the flight-logic gate closes it at the estimator rate (~978/s).
// Closing it per drain pass is what made #1214's mean average a single sample.
static ImuDrainWindow fc_ism6_win;
static constexpr int32_t kLowGNearRailLsb =
    imu_drain::nearRailLsb((float)config::ISM6_LOW_G_FS_G, 0.5f);
// #1190: the EKF shock gate's verdicts for the NEXT EKF tick — a gyro or
// high-g accelerometer SENSOR axis at its rail in any raw sample of the drain
// window (imu_drain_window.h: why per sensor axis and why the window's worst
// sample, not the mean the EKF is handed).  Sticky across the drain passes
// between two EKF ticks (EKF_DECIMATION), so a rail seen on an EKF-off pass
// still reaches the filter; cleared once an EKF tick has been offered them.
static bool ism6_gyro_rail_pending  = false;
static bool ism6_accel_rail_pending = false;
static constexpr int32_t kGyroRailLsb =
    imu_drain::gyroFsFractionLsb(config::EKF_SHOCK_GYRO_RAIL_FRAC);
static constexpr int32_t kAccelRailLsb =
    imu_drain::accelFsFractionLsb(config::EKF_SHOCK_ACCEL_RAIL_FRAC);
static BMP585DataSI bmp_latest_si = {};
// #260: source-validity bounds for BMP585 pressure (Pa).  Wide enough to pass any
// real flight pressure; because they're finite bounds, the same comparison also
// rejects NaN and +/-Inf (which fail every finite compare).  Downstream trust
// gates (kinematics/scorecard) use a tighter 25-125 kPa window.
// #1149 item 2: BMP_PRESSURE_MIN_PA / MAX_PA now live in
// RocketComputerTypes.h so the flight computer and the out computer
// cannot drift apart on what a trustworthy sample is.
static MMC5983MADataSI mmc_latest_si = {};
static GNSSDataSI gnss_latest_si = {};
static bool have_ism6_si = false;
static bool have_bmp_si = false;
static bool have_mmc_si = false;
static bool have_gnss_si = false;
static bool bmp_new_for_kf = false; // Set when new BMP sample arrives, cleared at loop end.
                                    // Consumed by kinematicChecks (runs every iteration).
                                    // The EKF baro gate deliberately does NOT use it: it
                                    // would miss samples read on EKF-off decimation ticks
                                    // (#450) — see BaroGatePolicy.

// --- Flight logic state ---
static RocketState rocket_state = INITIALIZATION;
// #317: latched true once a flight reaches LANDED. Makes LANDED terminal until a
// hardware reboot — no re-arm, no second flight cycle, no re-armed pyros, and the
// OC won't open a new log. Matches the real-world use case (you don't re-fly
// immediately) and prevents ever re-arming anything dangerous unexpectedly.
// Cleared only at boot (static init) and on sim-completion re-arm.
static bool post_flight_lockout = false;

// ==========================================================================
// SECTION: Command lockout and flight-state flags
// ==========================================================================
// Issue #216 — predicate used to gate ground-test / pyro-fire / servo-test
// BLE commands.  We reject these from INFLIGHT (a launched rocket should
// not be reachable from app-side test commands) AND from MAG_CALIBRATION
// (the user is physically tumbling the rocket; an accidental Fire/Test
// button tap during cal must not arm pyros or kick the servos).  Keeping
// the rule in one place ensures every test-command site agrees.
static inline bool isCommandLockoutState(RocketState s)
{
    return s == INFLIGHT || s == MAG_CALIBRATION;
}
static uint32_t launch_time_millis = 0;
static uint32_t prelaunch_time_millis = 0;
static uint32_t valid_gnss_start_millis = 0;
// #1137 item 8: the INFLIGHT -> LANDED dwell, gyro veto and reset arm all
// live in landing_transition_policy.h now (host-tested).  It carries the
// #297 explicit-active flag internally, so 0 no longer collides with
// now_ms == 0.
static landing_transition::State landed_debounce;
static bool gnss_started = false;

// #557 GNSS-absent degraded flight.  A dead/deaf-UART module makes the GNSS
// bring-up fail; the FC then flies without GNSS instead of hanging.
//   gnss_absent_mode   — latched once at boot from the collector: the module
//                        failed bring-up.  Makes the baro+IMU-only EKF init
//                        ELIGIBLE (no fix will ever arrive).
//   gnss_absent_flight — set true when the EKF was actually initialized on the
//                        degraded path this session.  Drives the SH_GNSS_ABSENT
//                        telemetry flag and the launch-time guidance force-off.
//                        Reset per sim run so a sim re-evaluates on the normal path.
//   gnss_absent_dwell_ms — earliest millis() a degraded init may fire.  A short
//                        settle after boot / sim-reset so an injected sim GNSS
//                        fix (arrives ~100 ms) reaches the normal init path
//                        before the degraded fallback can commit.  A real dead
//                        module never gets a fix, so it degrades right after.
static constexpr uint32_t GNSS_ABSENT_INIT_DWELL_MS = 5000U;
static bool     gnss_absent_mode    = false;
static bool     gnss_absent_flight  = false;
// #1756, #1762 (nav_start_policy.h receiverWait): millis() of the receiver's
// last fix the normal start would take (0: none), whether the filter is flying
// on fixes, and millis() of that filter's last re-init (0: none) -- so a
// re-init on the pad waits for the next fix instead of starting degraded
// between two of them
static uint32_t nav_last_usable_fix_ms = 0;
static bool     nav_filter_on_fixes    = false;
static uint32_t nav_reinit_ms          = 0;
static uint32_t gnss_absent_dwell_ms = 0;
static bool ground_pressure_found = false;
static GroundRefFreeze::State ground_ref_freeze;   // #1108
static bool out_ready = false;
// #1137 item 9: WHEN the OC last answered a status poll.  out_ready itself is a
// set-once latch (cleared only by resetFlightStateForSim), and the poll that
// sets it is skipped for the whole INFLIGHT phase, so at landing the latch says
// whether the OC was alive BEFORE launch.  Anything that needs "is the OC alive
// NOW" has to consult this stamp, not the latch.
static uint32_t out_ready_last_ms = 0;
static uint32_t out_ready_request_time_ms = 0;
static uint8_t out_pending_command = 0U;
// #1137 item 4: the OC's serving-window epoch for the command mirrored above
// (status payload byte 2; 0 when idle, or when the OC predates the byte).
// Mirrored on exactly the same reads as the command so the two cannot skew.
static uint8_t out_pending_epoch = 0U;
// #1112: the dedup key (last_processed_cmd: ignore the OC's repeat deliveries)
// and the per-command config-retry budget.  The dispatch runs only on the
// pass that polled, and a config handler's "retry on next poll" re-arms it
// for the next POLL, never the next loop pass (see oc_cmd_dedup.h).
static OcCmdDedup oc_cmd_dedup;
// #1105: a one-shot actuating command is executed only on a 0 -> cmd edge
// observed THIS boot; one already being served when the FC came up belongs
// to the previous session and is refused (see oc_cmd_session_gate.h).
static OcCmdSessionGate oc_cmd_gate;
// #1779: the LANDED snapshot clear, retried until queued and then repeated, and
// END_FLIGHT behind it (landed_sends_policy.h).
static LandedSends::State landed_sends;
static OutStatusQueryData out_status_query_data = {};

// Active board→rocket mounting orientation.  Phase 1: static from
// config::BOARD_TO_ROCKET_ORIENT at boot; pad-gravity auto-detect (phase 2)
// and the app setting (phase 3) will call applyBoardToRocketOrientation()
// again at runtime.  Cached here so the OC status query and the flight
// settings snapshot both report what the converter is actually applying.
static uint8_t b2r_active_code = ORIENT_CODE_IDENTITY;
static uint8_t b2r_active_mode = ORIENT_MODE_DEFAULT;
static float   b2r_active_quat[4] = {1.0f, 0.0f, 0.0f, 0.0f};
static float   b2r_active_R[9] = {1.0f, 0.0f, 0.0f,
                                  0.0f, 1.0f, 0.0f,
                                  0.0f, 0.0f, 1.0f};
static int16_t b2r_active_residual_cdeg = 0;

// The user's orientation SETTING (BLE cmd 64), as distinct from what the
// converter is actively applying above: IMU_ORIENT_AUTO lets pad-gravity
// detect drive the mapping, 0..23 pins a manual code.  NVS-persisted in
// namespace "orient" key "set" — the same namespace/key the OC uses — so a
// manual mounting survives an FC power cycle on its own.
//
// #915: it used to be the ONE config group the FC did not store.  Every other
// handler writes NVS; ORIENT_CONFIG_PENDING did not, so the FC always came up
// in ORIENT_MODE_DEFAULT and the only thing that restored a manual clocking
// was the OC noticing the mismatch on a status query and re-pushing.  That
// left the setting the issue calls out as authoritative and uncorrectable-
// downstream depending on a second board to remember it.
static uint8_t b2r_setting = IMU_ORIENT_AUTO;
// True once b2r_setting reflects a real NVS record rather than the
// compile-time board fallback.  Reported to the OC so it can tell a
// deliberate AUTO from a board that has never been told (see
// ConfigReportData::F_ORIENT_FROM_NVS).
static bool b2r_setting_from_nvs = false;

// #915 full config report.  Set by any handler that changes a field the
// report carries; drained in loop_fc so the 209-byte enqueue never happens
// inside the I2C command path the OC is waiting on.  Declared up here rather
// than beside buildConfigReport() because persistOrientSetting() — which sits
// with the orientation code above it — is one of the setters.
static volatile bool config_report_dirty = true;   // true: send one at boot
static uint32_t      config_report_last_ms = 0;
// Log the NEXT send only.  Set alongside config_report_dirty so boot and every
// real change are visible, while the 5 s keep-alive repeat stays quiet.
static volatile bool log_next_report_send = true;

// Pad-gravity auto-detect (runs READY/PRELAUNCH, latched at launch) and
// the boost-phase thrust-axis cross-check on the latched orientation.
static OrientationEstimator orient_estimator;
static ThrustAxisCheck      orient_thrust_check;
static bool                 orient_thrust_mismatch = false;
// #1755 (thrust_axis_policy.h): the boost thrust axis disproved an AUTO frame.
// Burnout then reads that axis; the pitch voter and roll control stand down.
static bool                 orient_frame_disproved = false;
static float                orient_burnout_axis[3] = {1.0f, 0.0f, 0.0f};
static float ground_pressure_pa = 101325.0f;
// #257 barometer plausibility window.  BMP585/581 are specified 30-125 kPa;
// the 25 kPa floor is margin below spec (~10.4 km ISA).  One definition for
// the health test, the operator scorecard and the EKF's baro fusion.  NaN/Inf
// compare false, so they are out of range too.
static inline bool baroPressureInRange(float pa)
{
    return pa > 25000.0f && pa < 125000.0f;
}
// Under that floor and above 0: a barometer lost to altitude, not a dead one
// (#1707: GNSS then votes on apogee with no barometer cross-check).
static inline bool baroAboveRange(float pa)
{
    return pa > 0.0f && pa <= 25000.0f;
}
// The apogee vote by sensor (config::APOGEE_VOTE_BY_SENSOR): the
// accelerometer's own vertical velocity and the gyro's own pitch, levelled on
// the pad's still moments and flown from launch, with no GNSS, barometer or
// filter in them.  Fed every new IMU sample in the estimator block; launched
// in enterInflight; forgotten on a sim's edge.
static InertialVertical inertial_vert;
static uint32_t inertial_vert_last_us = 0;
static float pressure_alt_m = 0.0f;
static float pressure_alt_rate_mps = 0.0f;
// #834 item 4: pressure_alt_m/_rate come from a KF that FREE-RUNS at a
// frozen rate when the barometer stops answering, so they cannot authorise
// a main deploy on their own. Stepped once per flight-loop pass next to the
// baro health test (which is a block-scoped local there), read per channel
// in servicePyroChannels — same task, same iteration, write before read,
// exactly like pressure_alt_m itself.
static MainDeployGate::State  main_deploy_state;
static MainDeployGate::Inputs main_deploy_in;
static MainDeployGate::Source main_deploy_last_src = MainDeployGate::Source::None;
// GnssAscentGate (owner's rule 2026-09-26): the receiver's own filter lags or
// collapses in the vertical under boost while still flagging its fixes valid,
// so from launch its altitude and vertical velocity are held out of the EKF,
// and GNSS out of the apogee vote, until after burnout its altitude has agreed
// with the barometer for a second (full rationale and the flight numbers in
// GnssAscentGate.h).  Stepped in the kinematics block, where baro_healthy is
// in scope; the EKF block reads it on the next pass, which can only delay an
// admission by one tick, never advance it.
static GnssAscentGate::State gnss_admit_state;
#if TR_RAW_NAV_P4
// The raw vote guard (raw_vote_guard.h): on the mosaic-only image (and the
// V10's gnss-sdr-dev image, and the PX1105R image) the raw
// filter is the one navigation filter, so after burnout its vertical velocity
// is held against the barometer's climb rate, and a filter reading 10 m/s
// below it for a second casts no velocity or pitch apogee vote for the rest
// of the flight. Stepped in the kinematics block after GnssAscentGate; reset
// at launch and on the sim edge.
static RawVoteGuard::State raw_guard;
#endif
static float max_alt_m = 0.0f;
static float max_speed_mps = 0.0f;
#if TR_RAW_NAV_AUTO
// The one image: GpsInsEKF and the raw-GNSS filter's face, the one this boot
// flies (raw_nav_auto.h NavFilterAuto, chosen in setup_fc)
static NavFilterAuto ekf;
#elif TR_RAW_GNSS_PRIMARY
// #1600: the Beetle's navigation filter is the raw-GNSS filter (core 0);
// `ekf` is GpsInsEKF's face on its state (raw_nav_adapter.h)
static RawNavAdapter ekf;
#else
static GpsInsEKF ekf;
#endif
static TR_KinematicChecks kinematics;
static bool ekf_initialized = false;
// Launch-site reference position for converting EKF LLA to local ENU.
// Running average of GNSS fixes on the pad, frozen at launch or after 2 min.
static double ref_lat_rad = 0.0, ref_lon_rad = 0.0, ref_alt_m = 0.0;
static bool have_ref_pos = false;
static double ref_lat_sum = 0.0, ref_lon_sum = 0.0, ref_alt_sum = 0.0;
static uint32_t ref_pos_count = 0;
static bool ref_pos_frozen = false;
static constexpr uint32_t REF_POS_MAX_AGE_MS = 120000; // 2 minutes
static uint32_t ref_pos_first_time_ms = 0;
// #1600: where the raw-GNSS filter navigates, the average is of its own
// position once its raw epochs lead (started over then), not the receiver's
static bool ref_from_nav = false;
// The GNSS input the EKF is handed on every tick: the last accepted fix, held
// unchanged until a newer one arrives.  The loop keeps no "consumed" markers of
// its own — the filter fuses each fix time_us once — see EkfGnssFeed.h (#1107).
static EkfGnssFeed ekf_gnss_feed;
static bool landed_actions_done = false;
// FC intent: a camera sequence is running.  NOT a confirmation that the camera
// is recording — neither camera type has a feedback channel back to the FC.
static bool camera_recording = false;
// Truth of the CAM_ACT gate (RUNCAM_PWR_PIN).  Both camera types share that
// pin, so it has exactly one writer (cameraGateSet) and this flag is what the
// GoPro shutter interlock tests before it may pull the shutter line down.
static bool camera_gate_on = false;

// ==========================================================================
// SECTION: Camera phase state machines
// ==========================================================================
// Deferred camera-stop sequence (see cameraStop / serviceCameraStop).
//   Idle → DelayBeforeStop (30 s post-LANDED)
//     → RunCam: RunCamStopSent (STOP_RECORDING + resends, finalize, power off) → Idle
//     → GoPro:  GoProStopPress (shutter held) → GoProFinalize (file close,
//               then gate off + park) → Idle
enum class CameraStopPhase : uint8_t {
    Idle,
    DelayBeforeStop,
    RunCamStopSent,   // #1153: STOP_RECORDING sent, resending then finalizing
    GoProStopPress,   // stop press asserted, waiting out GOPRO_STOP_PULSE_MS
    GoProFinalize,    // press released, letting the camera close the file
};
static CameraStopPhase camera_stop_phase = CameraStopPhase::Idle;
static uint32_t camera_stop_due_ms = 0;
// Deferred camera-start sequence (RunCam only; see cameraStart /
// serviceCameraStart).  The RunCam cold-boots on each power-on and only
// answers UART once ready.  Waiting inline used to block the flight task
// long enough to trip the task watchdog (#146), so the boot wait is
// serviced from the main loop.  A fixed wait + single probe raced the boot
// time and, on a miss, fell back to a record-less power toggle; we now POLL
// GET_DEVICE_INFO and command START_RECORDING the moment the camera answers
// (or blind at the deadline), then resend it for UART reliability.
// The UART pins are parked high-Z whenever the camera is unpowered (battery
// cold-start phantom-feed fix, see config.h) and attached at power-on.  A
// probe window that ends with the camera never having answered gets a
// park+power-cycle retry (RUNCAM_POWER_RETRIES / RUNCAM_RETRY_OFF_MS)
// before the final blind fallback.
//   Idle → WaitingForBoot → Probing → ResendRecord → Idle,
//   with Probing → RetryOff → WaitingForBoot on a silent window whose camera
//   rail is dark or unmonitored (a running one records blind instead).
//
// The GoPro start is a much simpler machine on the same timer — there is no
// protocol to probe, so it is just: gate on → let the camera's ground bond to
// board ground → let it boot → one short shutter press.
//   Idle → GoProSettle → GoProBoot → GoProPressStart → Idle.
enum class CameraStartPhase : uint8_t {
    Idle,
    RetryOff,        // gate off, pins parked, waiting to reapply power
    WaitingForBoot,  // min boot grace before the first probe
    Probing,         // polling GET_DEVICE_INFO until the camera answers
    ResendRecord,    // re-sending START_RECORDING for reliability
    GoProSettle,     // gate up; wait before claiming the shutter pad
    GoProBoot,       // shutter claimed (released); waiting for the camera to boot
    GoProPressStart, // start press asserted, waiting out GOPRO_PULSE_MS
};
static CameraStartPhase camera_start_phase = CameraStartPhase::Idle;
// The camera type a sequence was ARMED with.  Every phase dispatches on this,
// never on the live runtime_camera_type: both phase machines used to be
// type-blind, so a camera-type push landing mid-sequence left the RunCam probe
// and power-cycle retries driving the gate while the FC believed it was in
// GoPro mode.  Latching the type at arm time makes that race structurally
// impossible; cameraWindDown() handles the type edge itself.
static uint8_t camera_seq_type = CAM_TYPE_NONE;
// Did the GoPro start press actually go out?  A shutter press is a TOGGLE, so
// a stop that presses without a start having pressed would START a recording
// rather than end one.  Set when the start press is asserted, cleared when a
// sequence is armed or abandoned.
static bool gopro_start_pressed = false;
// When the start press was released — the stop press waits until
// GOPRO_MIN_RECORD_MS after it (config.h).
static uint32_t gopro_start_released_ms = 0;
static uint32_t camera_start_due_ms = 0;
static uint32_t camera_start_power_ms = 0;       // when RUNCAM_PWR_PIN went high
static uint32_t camera_probe_deadline_ms = 0;    // stop polling, record blind
static uint8_t  camera_record_resends_left = 0;  // remaining START_RECORDING resends
static uint8_t  camera_stop_resends_left   = 0;  // #1153: remaining STOP_RECORDING resends
static bool     camera_stop_finalizing     = false;  // #1153: in the finalize wait
static uint8_t  camera_power_retries_left = 0;   // remaining power-cycle attempts
static uint8_t runtime_camera_type = config::CAMERA_TYPE;  // can be overridden via BLE
// True once runtime_camera_type is a stored record — loaded from NVS at boot,
// or a camera frame applied (and written to NVS) this boot — rather than the
// config::CAMERA_TYPE default.  Reported to the OC as F_CAMERA_FROM_NVS
// (#1472), the camera twin of pyro_config_from_nvs.
static bool camera_type_from_nvs = false;
static bool servo_enabled = false;
static bool gain_sched_enabled = config::GAIN_SCHEDULE_ENABLED;
static bool use_angle_control = config::USE_ANGLE_CONTROL;
static uint16_t roll_delay_ms = config::ROLL_CONTROL_DELAY_MS;
// Control-authority speed gate: fins stay neutral until the EKF speed first
// reaches this (m/s).  0 = gate off.  ANDed with roll_delay_ms.
static float roll_min_speed_mps = config::ROLL_CONTROL_MIN_SPEED_MPS;
// Per-flight latch: set the first tick the speed gate is satisfied, and never
// cleared until the next launch/sim.  Without the latch the gate would re-close
// as the vehicle slows toward apogee, stowing the fins and resetting the PID
// mid-flight.  The latch does not end control on the descent: #1768's
// fin_eject below does, at the eject.
static bool roll_speed_gate_open = false;
// #1768: the fins once the eject has occurred -- the pulse train cut and the
// servo rail off for the rest of the flight, no roll law, no guidance
// (fin_eject_policy.h).  Reset at launch, at a sim's reset and at a restore.
static FinEjectPolicy::State fin_eject;
// #1768: the snapshot said the eject had cut the fins before a reboot (the
// SNAP_SERVO_FINS_CUT bit): an eject for this boot's first INFLIGHT pass, so a
// detector-only eject (no FC charge) is not lost to a reboot under the chute.
static bool fin_cut_restored = false;
// The servo rail (SERVO_ACT, the #345 servo-power MOSFET): up from boot, off
// from the eject to the end of the flight (#1768), back up at the next launch
// or sim reset.  -1 = not FC-switched (the Beetle V2).  Cut only where SERVO_ACT
// switches the servo supply (the V9 and V10 boards' U28): a low-side switch on
// the servo return (the V7) would float the servos' ground above signal lines
// held low.  Raising is always safe.
static void servoRailSet(bool on)
{
    if (config::SERVO_ACT_PIN >= 0 && (on || config::SERVO_ACT_SWITCHES_SUPPLY))
        gpio_set_level((gpio_num_t)config::SERVO_ACT_PIN, on ? 1 : 0);
}
// One-shot diagnostic: whether the "gate still shut" warning has been logged
// for this flight.  Cleared with the latch.
static bool roll_speed_gate_warned = false;
static float kp_angle_rate_cap_dps = config::KP_ANGLE_RATE_CAP_DPS;

// ==========================================================================
// SECTION: Roll control: gains, PID, and roll profile
// ==========================================================================
static float kp_angle_outer = config::KP_ANGLE;  // outer angle-loop P-gain (runtime/app-overridable)
static float integral_sep_threshold_dps = config::INTEGRAL_SEP_THRESHOLD_DPS;  // PID anti-windup threshold
// --- Guidance (PN) state ---
static TR_GuidancePN guidance;
static TR_ControlMixer control_mixer;
static TR_PID roll_rate_pid_standalone(config::KP, config::KI, config::KD,
                                       config::MAX_CMD, config::MIN_CMD);
static bool guidance_enabled = config::GUIDANCE_ENABLED;
// Runtime-tunable guidance params (seeded from config::, overridden by NVS /
// the app's GuidanceConfigData push).  pn_target_e/n are the station-keep aim
// point; MODE_PN ignores them by library contract.
static float    pn_nav_gain       = config::PN_NAV_GAIN;
static float    pn_max_accel      = config::PN_MAX_ACCEL_MPS2;
static float    pn_accel_to_fin   = config::PN_ACCEL_TO_FIN_DEG;
static float    pn_max_fin_deg    = config::PN_MAX_FIN_DEG;
static float    pn_min_speed      = config::PN_MIN_SPEED_MPS;
static uint16_t pn_coast_delay_ms = config::PN_COAST_DELAY_MS;
static uint8_t  pn_target_mode    = config::PN_TARGET_MODE;
static float    pn_target_e       = config::PN_TARGET_E_M;
static float    pn_target_n       = config::PN_TARGET_N_M;
static float    pn_target_alt     = config::PN_TARGET_ALT_M;
static float    pn_kp_pos         = config::PN_KP_POS_PER_S2;
static float    pn_kd_vel         = config::PN_KD_VEL_PER_S;
static uint8_t  pn_guidance_law   = config::GUIDANCE_LAW_DEFAULT;  // GUIDE_LAW_*
// Tilt-limit latch angles (deg), seeded from config:: and overridden by NVS
// "gtlb"/"gtlc" and cmd 65's tail (GuidanceTiltLimitData).
static float    pn_tilt_limit_boost = config::GUIDANCE_TILT_LIMIT_BOOST_DEG;
static float    pn_tilt_limit_coast = config::GUIDANCE_TILT_LIMIT_COAST_DEG;
static inline bool guidanceTiltLimitValid(float deg)
{
    return deg > 0.0f && deg <= config::GUIDANCE_TILT_LIMIT_MAX_DEG;  // false for NaN
}
// Drift-Cast geodetic aim point (#435, BLE cmd 28).  RAM ONLY — deliberately
// never persisted to NVS: a stale wind-compensated target self-applying on a
// later boot is the hazard; Drift-Cast targets are per-flight ephemeral (the
// NVS gte/gtn/gta keys stay owned exclusively by cmd 65).  The echo state
// lives directly in out_status_query_data.tgt_* (single writer: loop_fc), so
// every OUT_STATUS_QUERY poll carries it for free.
static bool   guid_point_valid   = false;
static double guid_point_lat_deg = 0.0;
static double guid_point_lon_deg = 0.0;
static float  guid_point_alt_m   = 0.0f;
// Shadow of the cmd-65/NVS-OWNED aim point.  pn_target_e/n temporarily
// diverge from these while a Drift-Cast (cmd-28) point is active; every
// path that drops the cmd-28 point outside a flight (cmd-65 reject-keep-
// previous, sim start/stop reset) reverts pn_target_e/n to these — NEVER
// leaving the wind-compensated conversion behind where the unconditional
// cmd-65 NVS persist (or a sim run) could adopt it as a profile point.
static float  pn_profile_target_e = config::PN_TARGET_E_M;
static float  pn_profile_target_n = config::PN_TARGET_N_M;
// Last commanded pre-mix fin deflections from guidance, carried from the
// guidance compute block to the ~10 Hz GuidanceTelemData emit. Only meaningful
// while guidance_active (the only condition under which they are logged).
static float    pn_last_pitch_fin_deg = 0.0f;
static float    pn_last_yaw_fin_deg   = 0.0f;
static bool burnout_detected = false;
static uint32_t burnout_time_ms = 0;
// Consecutive-sample hysteresis for burnout detection (#197). Prevents
// single-sample noise / vibration / wind dips from latching the flag
// prematurely; require N consecutive negative body_ax samples first.
static uint16_t burnout_neg_count = 0;

// --- Recovery deployment detection + dynamic logging rate ---
// The user's logging-rate SETTING (BLE cmd 67, persisted in NVS "imu"/"rate").
// IMU_RATE_DYNAMIC / IMU_RATE_DYNAMIC_8K mean "let the flight drive it";
// anything else is a fixed ODR.  Kept separate from the collector's live rate
// on purpose: in dynamic mode the live rate changes mid-flight, and the
// setting must not.
static uint16_t imu_rate_setting = IMU_RATE_DYNAMIC;
// The setting as the user chose it (NVS "imu"/"rate"). imu_rate_setting is
// this brought within imu_rate_max_hz, and the two differ only while the
// limit is lower than the setting: kept so the setting comes back when the
// limit rises again (a u-blox next boot, or the REDUCED GNSS log now).
static uint16_t imu_rate_user_setting = IMU_RATE_DYNAMIC;
// The fastest IMU rate this boot flies: the board's, lowered to 3840 Hz once
// the GNSS bring-up has found a mosaic-G5 and the GNSS log setting below is
// DETAILED, since all of its SBF then shares the link and the OC's flash
// (RocketComputerTypes.h imuRateMaxForGnss). A setting above it is kept (NVS,
// and the OC's copy) and flown as the fastest that fits; the OC reports what
// flies, and limits the app's menu, once the FC's identity push names the
// receiver. Until the receiver is known it is the board's.
static uint16_t imu_rate_max_hz = config::IMU_RATE_MAX_HZ;
// The GNSS log setting (BLE cmd 79, NVS "gnsslog"/"set"): every SBF block a
// mosaic-G5 sends into the log (DETAILED, the default), or PVTGeodetic at
// 20 Hz with the raw measurements once a second (REDUCED), which leaves the
// IMU the board's own limit. Nothing else logs SBF, so with any other
// receiver it changes nothing.
static uint8_t gnss_log_setting = GNSS_LOG_DETAILED;
static gnss_log::SbfCut sbf_log_cut;   // the REDUCED log's place in the SBF stream
#if TR_FC_ANTENNA_OFFSET
// The GNSS antenna's offset from the IMU (BLE cmd 81, NVS "antenna"/"ofs"):
// where the owner measured it, in the board's own frame, or unknown (the
// default). Kept on every board but the Beetle's, so a setting survives a
// change of image; only the mosaic-only image's raw-GNSS filter uses it,
// turned into its frame by the mounting the IMU is turned by
// (rawAntennaPublish, again whenever the mounting changes).
static AntennaOffsetConfigData antenna_cfg = {};
// True once antenna_cfg is a stored record -- loaded from NVS at boot, or a
// frame applied (and written to NVS) this boot -- rather than the unknown a
// board that has never been told starts on. Reported to the OC as
// F_ANTENNA_FROM_NVS, which re-sends its copy to an FC without one.
static bool antenna_cfg_from_nvs = false;
// A setting the OC relayed INFLIGHT (a sim flight, or the recovery poll after
// a reboot in flight): checked and held here, and applied -- NVS, the filter,
// the config report -- once the FC is not INFLIGHT (serviceAntennaHeld). A
// later frame replaces it.
static AntennaOffsetConfigData antenna_held = {};
static bool antenna_held_set = false;
#elif TR_RAW_NAV_P4
// A board that keeps no offset (TR_FC_ANTENNA_OFFSET 0) flying the P4 images'
// raw-GNSS filter -- the Tinker-Beetle V2's PX100: the unknown every board
// starts on, for good, so the filter predicts at the IMU as it does on any
// board never told.
static const AntennaOffsetConfigData antenna_cfg = {};
#endif
#if TR_RAW_NAV_P4
static void rawAntennaPublish();
static bool rawAntennaFlown(const gnss_raw::AntennaOffset& ant, gnss_raw::AntennaOffset& on);
#endif

// #1485: the board's limit must be a rate the chip can be set to, and the
// default setting must fit under it, or a fresh board would refuse its own
// default. The link rate is spelled out in config.h (it is included without
// RocketComputerTypes.h); it must be the one the OC reads.
static_assert(imuRateValid(config::IMU_RATE_MAX_HZ), "IMU_RATE_MAX_HZ must be an ODR step");
static_assert(imuRateSettingValid(IMU_RATE_DYNAMIC, config::IMU_RATE_MAX_HZ),
              "the default IMU logging rate must fit every board");
static_assert(config::I2S_SAMPLE_RATE == I2S_LINK_SAMPLE_RATE_HZ,
              "FC I2S link rate must be the shared I2S_LINK_SAMPLE_RATE_HZ");
#if CONFIG_IDF_TARGET_ESP32P4
// A P4 below rev 3 clocks I2S from its 40 MHz XTAL and needs MCLK under
// XTAL/1.99. Past that, I2S init fails at boot and the FC stops in setup —
// what the first 88200 image did on the V9 (#1485, 256x MCLK).
static_assert((uint64_t)config::I2S_SAMPLE_RATE * TR_I2S_Stream::MASTER_MCLK_MULTIPLE * 199u
                  < (uint64_t)TR_I2S_Stream::P4_XTAL_HZ * 100u,
              "the I2S link rate is out of reach of the P4's XTAL-clocked I2S");
#endif
static tr::DeploymentState deployment_state;
// Sticky per-flight latch mirroring deployment_state.detected, for the
// telemetry bit and the rate step-down.  Cleared wherever burnout is cleared.
static bool     deployment_detected = false;
static uint32_t deployment_time_ms  = 0;

// Put the collector on the ODR the current setting resolves to. Called on the
// deployment edge, at every new-flight reset, and when the setting changes.
// Cheap and idempotent: setIsm6Rate stages for the poll task, and re-staging
// the rate already running is a no-op the task applies and forgets.
static void applyImuRateForFlightPhase()
{
    const uint16_t hz = imuRateResolve(imu_rate_setting, deployment_detected);
    if (hz != sensor_collector_hw.ism6Rate()) sensor_collector_hw.setIsm6Rate(hz);
}

// The IMU limit from the receiver found and the GNSS log setting, and the
// user's setting flown within it (NVS untouched). Once the GNSS bring-up has
// found the receiver, and whenever the GNSS log setting changes.
static void refreshImuRateLimit()
{
    imu_rate_max_hz = imuRateMaxForGnss(config::IMU_RATE_MAX_HZ, sensor_collector_hw.gnssType(),
                                        gnss_log_setting);
    const uint16_t flown = imuRateSettingClamp(imu_rate_user_setting, imu_rate_max_hz);
    if (flown != imu_rate_setting)
    {
        imu_rate_setting = flown;
        applyImuRateForFlightPhase();
    }
}

static bool mach_locked_out = false;    // promoted from baro block for apogee voting
static bool gps_new_for_kc = false;     // the latest GNSS record is a new usable fix for kinematic checks (#1763)
static bool guidance_active = false;
// Tilt-limit safety latch: set true once the off-vertical tilt exceeds the
// phase limit (pn_tilt_limit_boost/coast); guidance then stays roll-only
// for the rest of the flight. Reset at re-arm alongside guidance.reset().
static bool guidance_tilt_inhibited = false;
// Guidance's own origin: the launch point, in the datum's local ENU (m), set
// in enterInflight().  imu_pos is relative to the datum -- the first two
// minutes of fixes after power-up, wherever that was -- so guidance flies
// (imu_pos - origin).  Not in the reboot snapshot (FlightSnapshotData is at
// the frame ceiling), so a reboot in flight leaves it invalid and guidance
// does not steer again that flight.  guidance_gate_policy.h has why.
static GuidanceGatePolicy::Origin guidance_origin = { 0.0f, 0.0f, false };
// Heading trust for guidance, decided once at launch from the magnetometer's
// health; false after a reboot in flight, like the origin.
static bool guidance_heading_trusted = false;
// This tick's guid_flags reasons (GF_*), for the status frames.
static uint8_t guidance_inhibit_flags = 0;
static bool ground_test_active = false;
// Last roll fin command (deg) produced by the ground-test / guidance paths
// that bypass servo_control's internal PID. Used to populate
// NonSensorData.roll_cmd when those paths are active so telemetry reflects
// what was actually sent to the servos.
static float last_external_roll_cmd_deg = 0.0f;
static bool servo_test_active = false;
static float servo_test_angles[4] = {0, 0, 0, 0};
static bool servo_replay_active = false;
// #345 follow-up: while now_ms < this, READY/PRELAUNCH skip the per-tick
// servo idle() so a just-applied trim stays driven and visible on the pad.
static uint32_t servo_pad_wake_until_ms = 0;
// One-shot: run the boot "servos alive" sweep on the first READY tick.
// Set in setup_fc when servo control is enabled; consumed by the READY case.
// Deliberately NOT consumed anywhere else — INFLIGHT (including a restored
// flight) and every other state leave it set and untouched, so a vehicle that
// boots straight into a recovered flight never sweeps a fin.
static bool servo_boot_selftest_pending = false;
static bool prev_sim_active = false;
// What the OC reads as launch (NSF_LAUNCH): it opens the flight's log on the
// rising edge (#1780 keys on it too).
static inline bool nsfLaunchReported()
{
    return kinematics.launch_flag || (rocket_state == INFLIGHT);
}
// #1780: a sim given up after launch owes the OC an END_FLIGHT to end the
// sim's log, as the OC ends it itself on a user Stop and LANDED does with its
// own END_FLIGHT: sent, retried until queued (sim_flight::serviceOcLogEnd),
// and dropped at the next launch.
static bool sim_oc_log_end_owed = false;
// #1104: true from the sim START edge until the next resetFlightStateForSim().
// The pyro dry-fire gate and the snapshot's sim stamp key on this (OR'd with
// isSimActive(), see sim_flight::simulated) rather than on isSimActive()
// alone: the sim can drop to SIM_IDLE while the FC is still INFLIGHT — #971's
// 30 s give-up when landing detection never fires — and in the loop pass
// where that happens servicePyroChannels() runs BEFORE the falling edge is
// handled, so a sampled isSimActive() reads "live flight" for one tick.  A
// latch cannot.
static bool sim_flight_latched = false;
// Roll profile: (time, angle) waypoints for cascaded angle controller
static RollProfileData roll_profile = {};  // zeroed → num_waypoints = 0 (rate-only)
static Preferences prefs;
static uint32_t last_heartbeat_ms = 0;
static bool blue_led_flash_active = false;
static uint32_t blue_led_flash_end_ms = 0;

// --- Pyro channel state ---
// New PCB: single PYRO_ARM_PIN drives all four channels' upstream FET. (V5
// has an arm per channel; its other three ride PYRO_ARM_GANG_PINS and move
// with PYRO_ARM_PIN, so to everything below it is the same single arm.)
// Per-channel fire is a [ArmSettle → Firing → Done] state machine —
// ARM goes HIGH only while at least one channel sits in ArmSettle or
// Firing (or a CONT-TEST is running), then drops LOW once everyone is
// back to Idle/Done. Spinlock protects all pyro state and GPIO ops.
static portMUX_TYPE pyro_spinlock = portMUX_INITIALIZER_UNLOCKED;
static PyroConfigData pyro_config = {};  // zeroed = all four disabled
// True once pyro_config is a stored record — loaded from NVS at boot, or a
// config frame applied (and written to NVS) this boot — rather than the
// zeroed default above.  Reported to the OC as F_PYRO_FROM_NVS (#1231) so
// the app can tell "all four deliberately disabled" from "never been told":
// on the wire the two are the same 24 bytes.
static bool pyro_config_from_nvs = false;

// ==========================================================================
// SECTION: Pyro channel state
// ==========================================================================
enum class PyroChState : uint8_t {
    Idle,       // no fire requested
    ArmSettle,  // ARM raised by this channel; waiting PYRO_ARM_SETTLE_MS
    Firing,     // FIRE pin HIGH; waiting PYRO_FIRE_DURATION_MS
    Done,       // fired; latched, prevents re-fire this flight
};

// #1760: the channel as the flight snapshot records it.
static PyroRestorePolicy::Phase pyroPhase(PyroChState s)
{
    switch (s)
    {
    case PyroChState::ArmSettle: return PyroRestorePolicy::Phase::Settling;
    case PyroChState::Firing:    return PyroRestorePolicy::Phase::Firing;
    case PyroChState::Done:      return PyroRestorePolicy::Phase::Done;
    default:                     return PyroRestorePolicy::Phase::Idle;
    }
}

struct PyroChRuntime {
    PyroChState state          = PyroChState::Idle;
    uint32_t    phase_start_ms = 0;     // millis when current state began
    bool        cont_known     = false; // true after first cont read post-power-on
    bool        cont           = false; // last reading: true = closed (load present)
    // #1760, while in ArmSettle: the snapshot recording this channel as
    // started — its ordinal in i2s_snap_queued (0 = not queued yet), and when
    // the sender was first seen to have written it.
    uint32_t    edge_seq       = 0;
    bool        edge_on_wire   = false;
    uint32_t    edge_wire_ms   = 0;
};

static PyroChRuntime pyro_ch[4] = {};
static bool          pyro_arm_pin_state   = false;   // last value driven onto PYRO_ARM_PIN (and its gang)
static bool          pyro_apogee_detected = false;
static uint32_t      pyro_apogee_time_ms  = 0;
// #1753: when this flight's last pulse ended, for the flight timeout's
// after-fire hold (flight_timeout_policy.h). Flight task only.
static bool          pyro_fired_this_flight = false;
static uint32_t      pyro_last_fire_ms      = 0;
// #1768: a deployment charge has started its fire this flight (a dry fire in a
// sim included): an eject, for the fins' power cut (fin_eject).  Set on the
// pulse's first pass, not its end as pyro_fired_this_flight is; a restore sets
// it from the spent channels.  Flight task only.
static bool          pyro_charge_fired      = false;

// PRELAUNCH-edge continuity check: on the new PCB the CONT divider is fed
// from VPP (always on) and is independent of the shared ARM rail, so we
// just sample the four CONT pins directly — no ARM pulse, no settle delay,
// no state machine.
// --- Inflight reboot recovery ---
// Snapshot of critical flight state, sent to OC over I2S at 10 Hz during
// INFLIGHT, and on the pass a pyro channel starts (#1760), and stored in OC's
// MRAM.  On unexpected reboot (brownout,
// watchdog), FC queries OC over I2C and restores state to resume flight ops
// with correct pyro state, EKF navigation, and flight phase.
//
// Wire format is FlightSnapshotData in RocketComputerTypes.h — keeps the
// FC's flash and NVS off the hot path (#104).

// Forward decl — full definition is below the I2S sender setup.
static inline bool enqueueI2STx(uint8_t type, const uint8_t *payload, size_t len);

// #1176: the arming half of reboot recovery. A restored flight may not arm a
// deployment channel until THIS boot's own sensors show motion that ground
// handling cannot produce (RecoveryArmGate). Active only on a boot that
// actually restored a flight; a normal launch never constructs it, so nothing
// about an ordinary flight changes.
static RecoveryArmGate::State recovery_arm_state;
static bool     recovery_gate_active = false;
// #1777: this boot's time of the restore. An OC answer counts as evidence for
// the LANDED power-hold release only from here (pwr_hold::answerFromMs).
static uint32_t recovery_restore_ms = 0;
// Latched once the gate has been Open long enough to hand over the restored
// apogee. Separate from pyro_apogee_detected on purpose: that is restored
// normally so the snapshot keeps round-tripping (a second reboot must not read
// back a flight whose apogee has been erased), and this gates the two trigger
// conditions that consume it.
static bool     recovery_apogee_armed = false;
// #1776: on a restored flight whose snapshot has no burnout (the flight
// token's launch-edge frame), burnout latches from this boot's own
// past-thrust evidence (RestoredBurnout.h), so a section hanging nose-up under
// the drogue still reaches the apogee vote.
static RestoredBurnout::State restored_burnout_state;
// #1176 step 6: the operator has asked, over BLE, to end this restored flight.
// One-shot, consumed by the INFLIGHT case. Set only after the FC itself has
// checked that the vehicle is demonstrably still — the OC cannot make that
// judgement and deliberately does not try.
static bool     recovery_override_requested = false;
// #1769: true from a restore until the fins may move again: the 500 ms settle,
// then until the restored filter's velocity is trusted (restore_control_policy.h)
static bool     reboot_recovery = false;
static bool     restore_hold_noted = false;  // the hold past the settle, logged once
// #1769: the restore brought back a filter (the snapshot's ekf_initialized);
// read only on a restored flight (reboot_recovery_telem)
static bool     restore_had_filter = false;
static bool     reboot_recovery_telem = false; // true for rest of flight (telemetry flag)
// #1188 (#1176 decision 4): the OC reports on every status poll whether THIS
// session began with it raising our rail from a flight token rather than with
// an operator's power-on (OUT_STATUS_TOKEN_POWERED_BIT). Latched for the
// session — the fact cannot change until the next power cycle — and turned
// into an LED cue by serviceBootCue() whenever we are on the ground with no
// restored flight in progress. Decision table: boot_cue_policy.h.
static bool     oc_self_powered = false;
static BootCuePolicy::Cue boot_cue_active = BootCuePolicy::Cue::None;
// CENJARS 11-01: the OC's camera-rail verdict (OUT_STATUS_CAM_*_BIT) from the
// last status poll, and when it landed. serviceCameraStart() judges a RunCam
// that never answers by it: running -> record blind, dark -> power-cycle
// (runcam_probe_policy.h, silentAction).
static bool     oc_cam_monitored = false;
static bool     oc_cam_drawing   = false;
static bool     oc_cam_seen      = false;
static uint32_t oc_cam_ms        = 0;

static inline void noteOcCamBits(uint8_t status, uint32_t now_ms)
{
    oc_cam_monitored = (status & OUT_STATUS_CAM_MONITORED_BIT) != 0;
    oc_cam_drawing   = oc_cam_monitored && (status & OUT_STATUS_CAM_DRAWING_BIT) != 0;
    oc_cam_seen      = true;
    oc_cam_ms        = now_ms;
}
static uint32_t servo_settle_end_ms = 0;      // hold servos neutral until this time
static uint32_t last_snapshot_ms = 0;         // rate-limit NVS writes to 10 Hz
// Resend the flight settings snapshot (#165) on the first few INFLIGHT ticks
// so a single dropped I2S frame at launch doesn't lose the record, plus one
// late copy at launch+5 s, clear of the logging-activation edge (7/05 V2 F2
// lost all three early copies to the pre-#418 races).
static uint8_t  settings_emit_count = 0;

// ==========================================================================
// SECTION: Flight snapshot (crash recovery)
// ==========================================================================
static uint32_t computeSnapshotCRC(const FlightSnapshotData& snap)
{
    CRC32 crc;
    crc.add(reinterpret_cast<const uint8_t*>(&snap),
            offsetof(FlightSnapshotData, crc32));
    return crc.calc();
}

// Build a FlightSnapshotData from current FC state.  Used by both the
// periodic save (sends to OC over I2S) and clearFlightSnapshot (sends a
// state=LANDED snapshot to invalidate recovery on next boot).
static void buildFlightSnapshot(FlightSnapshotData& snap, uint32_t now_ms, uint8_t override_state = 0xFF)
{
    snap.magic        = FlightSnapshotData::MAGIC;
    snap.version      = FlightSnapshotData::VERSION;
    snap.rocket_state = (override_state != 0xFF) ? override_state : (uint8_t)rocket_state;
    // v4: latch sim mode into the snapshot — isSimActive() is false after a
    // reboot, so the restore path can only learn this from the snapshot
    // itself (and refuses to restore when set).  #1104: OR'd with the
    // flight-long latch, so the pass in which the sim gives up (isSimActive()
    // already false, FC still INFLIGHT) cannot stamp a real-flight snapshot.
    snap.sim_flight   = sim_flight::simulated(sim_flight_latched,
                                              sensor_collector.isSimActive()) ? 1 : 0;
    // Whether GNSS is feeding the EKF yet, and why: logged at 10 Hz, and a
    // mid-flight reboot keeps an admission rather than re-qualifying.
    snap.gnss_admission = GnssAscentGate::encode(gnss_admit_state);

    snap.flight_elapsed_ms  = now_ms - launch_time_millis;
    snap.apogee_elapsed_ms  = pyro_apogee_detected
                            ? (pyro_apogee_time_ms - launch_time_millis) : 0;
    snap.burnout_elapsed_ms = burnout_detected
                            ? (burnout_time_ms - launch_time_millis) : 0;

    portENTER_CRITICAL(&pyro_spinlock);
    snap.pyro_apogee_detected = pyro_apogee_detected ? 1 : 0;
    // #1760: fired, or started (settle or pulse) — both spent on a restore.
    snap.pyro1_fired = PyroRestorePolicy::snapshotValue(pyroPhase(pyro_ch[0].state));
    snap.pyro2_fired = PyroRestorePolicy::snapshotValue(pyroPhase(pyro_ch[1].state));
    snap.pyro3_fired = PyroRestorePolicy::snapshotValue(pyroPhase(pyro_ch[2].state));
    snap.pyro4_fired = PyroRestorePolicy::snapshotValue(pyroPhase(pyro_ch[3].state));
    portEXIT_CRITICAL(&pyro_spinlock);

    snap.ground_pressure_pa = ground_pressure_pa;
    snap.ref_lat_rad        = ref_lat_rad;
    snap.ref_lon_rad        = ref_lon_rad;
    snap.ref_alt_m          = ref_alt_m;
    // #834 item 4: record whether that datum came from a converged pad
    // average, so a post-reboot flight knows if the GNSS backstop may use it.
    snap.ref_datum_converged =
        (ref_pos_count >= config::MAIN_DEPLOY_REF_MIN_FIXES) ? 1 : 0;

    // #1762: and whether on a degraded start, which a reboot keeps
    snap.ekf_initialized = nav_start::snapshotFilterByte(ekf_initialized, gnss_absent_flight);
    snap.guidance_enabled = guidance_enabled ? 1 : 0;
    snap.burnout_detected = burnout_detected ? 1 : 0;
    // #1768: bit 1, the eject has cut the fins (SNAP_SERVO_FINS_CUT)
    snap.servo_enabled    = (uint8_t)((servo_enabled ? SNAP_SERVO_ENABLED : 0u) |
                                      (FinEjectPolicy::cut(fin_eject) ? SNAP_SERVO_FINS_CUT : 0u));

    // Board→rocket orientation latched at launch (v3) — the EKF state
    // below is only meaningful in this rocket frame.
    snap.b2r_code = b2r_active_code;
    // #1755: and, in the high bits, whether the boost thrust axis disproved
    // this AUTO frame, with that axis, so a reboot keeps flying the rocket's
    // real axis (thrust_axis_policy.h).
    snap.b2r_mode = ThrustAxisPolicy::packSnapshotMode(b2r_active_mode, orient_frame_disproved,
                                                       orient_burnout_axis);
    for (int i = 0; i < 4; ++i) {
        snap.b2r_q[i] = (int16_t)lroundf(b2r_active_quat[i] * ORIENT_QUAT_WIRE_SCALE);
    }

    if (ekf_initialized) {
        EkfStateSnapshot s;
        ekf.getState(s);
        memcpy(snap.ekf_pos_rrm,     s.pos_rrm,     sizeof(snap.ekf_pos_rrm));
        memcpy(snap.ekf_vel_ned_mps, s.vel_ned_mps, sizeof(snap.ekf_vel_ned_mps));
        memcpy(snap.ekf_quat,        s.quat,        sizeof(snap.ekf_quat));
        memcpy(snap.ekf_accel_bias,  s.accel_bias,  sizeof(snap.ekf_accel_bias));
        memcpy(snap.ekf_gyro_bias,   s.gyro_bias,   sizeof(snap.ekf_gyro_bias));
        // getCovDiag wants a 'float (&)[15]' reference; packed-struct
        // fields can't bind to it.  Stage through a local first.
        float diag_tmp[15];
        ekf.getCovDiag(diag_tmp);
        memcpy(snap.ekf_P_diag, diag_tmp, sizeof(diag_tmp));
        snap.ekf_t_prev_us = s.t_prev_us;
        // v5: s.euler is no longer carried — it is a cache of s.quat above,
        // and setState() derives it on restore. Its 12 bytes now hold the
        // flight maxima below.
    }

    // #1154 item 9: the running flight maxima. These live outside the
    // ekf_initialized guard on purpose — they are measured from baro and the
    // nav solution and keep climbing whether or not the filter ever started,
    // so a flight that reboots before EKF init still reports a real apogee.
    snap.max_alt_m     = max_alt_m;
    snap.max_speed_mps = max_speed_mps;
    snap.reserved_v5   = 0.0f;
#if TR_RAW_NAV_P4
    // The receiver's geoid separation the raw filter's heights are turned by:
    // a reboot in flight leaves the mosaic out (a crash) or cold, with none to
    // give, and the restore turns the snapshot's ellipsoidal height with this
    // one. 0 = not recorded (every other image, and before the first fix).
    RAW_NAV_WHEN(RAW_ON)
    snap.reserved_v5   = ekf.geoidSeparation();
#endif

    snap.crc32 = computeSnapshotCRC(snap);
}

// True when the I2S queue took the frame (#1760: the pyro edge snapshot
// retries until it does).
static bool saveFlightSnapshot(uint32_t now_ms)
{
    FlightSnapshotData snap = {};
    buildFlightSnapshot(snap, now_ms);

    // Hand off to the I2S sender — non-blocking, runs entirely from Core 1
    // RAM.  ~13 KB/s additional bandwidth on top of the existing ~78 KB/s
    // sensor stream.  No flash, no NVS, no cache disable.
    return enqueueI2STx(SNAPSHOT_MSG,
                        reinterpret_cast<const uint8_t*>(&snap),
                        sizeof(snap));
}

// Whether the clear went into the I2S queue: LANDED retries it until it has
// (#1779, landed_sends_policy.h).
static bool clearFlightSnapshot()
{
    // Send a snapshot with rocket_state=LANDED so the OC's stores hold an
    // "invalid for recovery" state.  The recovery path on next boot only
    // restores when state==INFLIGHT, so a LANDED snapshot effectively
    // clears the recovery slot via the same I2S path as normal saves.
    FlightSnapshotData snap = {};
    buildFlightSnapshot(snap, time_ms(), /* override_state = */ (uint8_t)LANDED);
    return enqueueI2STx(SNAPSHOT_MSG,
                        reinterpret_cast<const uint8_t*>(&snap),
                        sizeof(snap));
}

// ==========================================================================
// SECTION: Reset-reason reporting
// ==========================================================================
static const char* resetReasonStr(esp_reset_reason_t r)
{
    switch (r) {
        case ESP_RST_BROWNOUT:  return "BROWNOUT";
        case ESP_RST_PANIC:     return "PANIC";
        case ESP_RST_INT_WDT:   return "INT_WDT";
        case ESP_RST_TASK_WDT:  return "TASK_WDT";
        case ESP_RST_WDT:       return "WDT";
        case ESP_RST_POWERON:   return "POWERON";
        case ESP_RST_SW:        return "SW";
        default:                return "OTHER";
    }
}

// ==========================================================================
// SECTION: Servo control and config-frame reads
// ==========================================================================
// #1768: the rail waits out the pulse under way when the eject cuts them --
// at least two PWM periods at the slowest servo rate a config may set.
static_assert(config::SERVO_RAIL_CUT_DELAY_MS * (uint32_t)TR_ServoControl::kMinServoHz >= 2u * 1000u,
              "SERVO_RAIL_CUT_DELAY_MS must cover two PWM periods at the slowest servo rate");
static TR_ServoControl servo_control(config::SERVO_PIN_1,
                                     config::SERVO_PIN_2,
                                     config::SERVO_PIN_3,
                                     config::SERVO_PIN_4,
                                     config::SERVO_BIAS_1,
                                     config::SERVO_BIAS_2,
                                     config::SERVO_BIAS_3,
                                     config::SERVO_BIAS_4,
                                     config::SERVO_HZ,
                                     config::SERVO_MIN_US,
                                     config::SERVO_MAX_US,
                                     config::KP,
                                     config::KI,
                                     config::KD,
                                     config::MIN_CMD,
                                     config::MAX_CMD);

// #268: the FC runs TWO roll-rate PIDs that must stay in lockstep — servo_control's
// internal PID (INFLIGHT roll null) and roll_rate_pid_standalone (ground-test +
// coast-guidance roll null, whose output is mixed with the PN pitch/yaw fins).
// Route every gain / limit / anti-windup change through these helpers so the
// standalone can't silently run stale gains or with integral-separation disabled
// (the original bug: the threshold + runtime gains were wired to servo_control only).
static void applyRollPidGains(float kp, float ki, float kd, float min_cmd, float max_cmd)
{
    servo_control.setPIDGains(kp, ki, kd);
    servo_control.setPIDLimits(min_cmd, max_cmd);
    roll_rate_pid_standalone.setKp(kp);
    roll_rate_pid_standalone.setKi(ki);
    roll_rate_pid_standalone.setKd(kd);
    roll_rate_pid_standalone.setMinCmd(min_cmd);
    roll_rate_pid_standalone.setMaxCmd(max_cmd);
}

static void applyRollPidSepThreshold(float threshold)
{
    servo_control.setPIDIntegralSeparationThreshold(threshold);
    roll_rate_pid_standalone.setIntegralSeparationThreshold(threshold);
}

// Compared as int, not against 255U: the Beetle spells its absent servo pins
// int -1, and -1 != 255U is true, which once read the Beetle V1 as having four
// servos (servo_pin_policy.h).
static bool servoPinsValid()
{
    return ServoPinPolicy::allPinsMapped(config::SERVO_PIN_1,
                                         config::SERVO_PIN_2,
                                         config::SERVO_PIN_3,
                                         config::SERVO_PIN_4);
}

// Read a config data frame from OutComputer's I2C slave TX buffer.
// Called after the OC status query returns a config-pending command.
//
// The ESP32 I2C slave driver consumes 1 extra byte from the TX FIFO
// during compound (repeated-START) transactions.  This means the config
// frame's first SOF byte (0xAA) is often already consumed by the time
// we read here.  To handle this we scan the buffer for the
// [type][len] signature and validate with CRC (which covers type+len+payload
// but NOT the SOF bytes), making us alignment-independent.
//
// Reads extra bytes and retries up to 3 times.
static bool readConfigFrame(uint8_t expected_type,
                            size_t  expected_payload_len,
                            uint8_t* payload_out,
                            size_t  payload_capacity,
                            size_t& payload_len_out)
{
    // The "inner" part of the frame: [type:1][len:1][payload:N][CRC:2]
    const size_t inner_size = 1 + 1 + expected_payload_len + 2;
    const size_t frame_size = 4 + inner_size;  // with SOF
    // #399: retry reads MUST clock exactly COMBINED_READ_SIZE — the size the
    // OC's slave stages (and pushes per on_request) on the status/config path.
    // The old "frame_size + 20" (e.g. 44 B for a 16 B config) read FEWER bytes
    // than the 96 pushed, leaving residue in the V2 slave's TX ringbuffer; one
    // mismatched read permanently misaligned every subsequent 96-byte poll
    // read (bench 2026-07-03: 100% read failures for the rest of the flight).
    // Reading the full staged size keeps the ring drained; the SOF scan below
    // finds the config frame anywhere within it (every config frame fits —
    // the OC's fit-check guarantees status+config <= COMBINED_READ_SIZE).
    const size_t read_size  = COMBINED_READ_SIZE;

    for (int attempt = 0; attempt < 3; attempt++)
    {
        payload_len_out = 0;
        uint8_t rx_buf[MAX_FRAME] = {};
        size_t actual_read = (read_size <= sizeof(rx_buf)) ? read_size : sizeof(rx_buf);

        if (attempt == 0 && cfg_read_cache_len > 0)
        {
            // First attempt: use bytes cached from the combined read that
            // captured both the OUT_STATUS_RESPONSE and the config frame
            // in a single I2C transaction.
            const size_t copy_len = (cfg_read_cache_len < sizeof(rx_buf))
                                        ? cfg_read_cache_len : sizeof(rx_buf);
            memcpy(rx_buf, cfg_read_cache, copy_len);
            actual_read = copy_len;
            cfg_read_cache_len = 0;  // consumed
        }
        else
        {
            // Subsequent attempts: fall back to direct I2C read.
            esp_err_t err = i2c_interface.masterRead(rx_buf, actual_read, 100);
            if (err != ESP_OK)
            {
                ESP_LOGE(TAG, "[CFG READ] attempt %d: i2c err=0x%X (%s)",
                              attempt, (unsigned)err, esp_err_to_name(err));
                delay_ms(5 * (attempt + 1));
                continue;
            }
        }

        // Log raw header bytes for debugging
        ESP_LOGI(TAG, "[CFG READ] attempt %d: raw[0..9]=%02X %02X %02X %02X %02X %02X %02X %02X %02X %02X (read=%u)%s",
                      attempt,
                      rx_buf[0], rx_buf[1], rx_buf[2], rx_buf[3],
                      rx_buf[4], rx_buf[5], rx_buf[6], rx_buf[7],
                      rx_buf[8], rx_buf[9],
                      (unsigned)actual_read,
                      (attempt == 0) ? " [cached]" : "");

        // Strategy 1: Try full-SOF scan (AA 55 AA 55 + type) — ideal case
        for (size_t off = 0; off + frame_size <= actual_read; off++)
        {
            if (rx_buf[off]     == 0xAA &&
                rx_buf[off + 1] == 0x55 &&
                rx_buf[off + 2] == 0xAA &&
                rx_buf[off + 3] == 0x55 &&
                rx_buf[off + 4] == expected_type)
            {
                uint8_t type = 0;
                if (TR_I2C_Interface::unpackMessage(rx_buf + off, frame_size,
                                                      type, payload_out, payload_capacity,
                                                      payload_len_out, true))
                {
                    if (off > 0)
                    {
                        ESP_LOGI(TAG, "[CFG READ] found at SOF offset %u", (unsigned)off);
                    }
                    return true;
                }
            }
        }

        // Strategy 2: Scan for [type][len] signature and validate with CRC.
        // This handles the ESP32 compound-transaction 1-byte-eat bug where
        // the first SOF byte (0xAA) is consumed before we can read it.
        const uint8_t expected_len_byte = static_cast<uint8_t>(expected_payload_len);
        for (size_t off = 0; off + inner_size <= actual_read; off++)
        {
            if (rx_buf[off] == expected_type && rx_buf[off + 1] == expected_len_byte)
            {
                // Reconstruct a full frame with proper SOF for unpack validation
                uint8_t synth[MAX_FRAME];
                synth[0] = 0xAA;
                synth[1] = 0x55;
                synth[2] = 0xAA;
                synth[3] = 0x55;
                memcpy(synth + 4, rx_buf + off, inner_size);

                uint8_t type = 0;
                if (TR_I2C_Interface::unpackMessage(synth, frame_size,
                                                      type, payload_out, payload_capacity,
                                                      payload_len_out, true))
                {
                    ESP_LOGI(TAG, "[CFG READ] found via type+CRC scan at byte %u (SOF was lost)",
                                  (unsigned)off);
                    return true;
                }
            }
        }

        ESP_LOGW(TAG, "[CFG READ] attempt %d: config frame (type=0x%02X) not found in %u bytes",
                      attempt, (unsigned)expected_type, (unsigned)actual_read);
        delay_ms(5 * (attempt + 1));
    }

    payload_len_out = 0;
    return false;
}

// #1112: a config-pending handler found no config frame in this poll's read.
// Re-arm the dispatch for the NEXT poll — never the next loop pass — while
// the per-command retry budget lasts, and log which.  The OC re-stages the
// frame on each of its repeat deliveries, so the next poll's combined read is
// a genuine second chance; re-reading the same staged bytes ~1 ms later, as
// the old `last_processed_cmd = 0` at every call site did, was not (see
// oc_cmd_dedup.h for the storm that caused).
//
// A handler that reads a config frame must call this on a miss.  One that
// does not keeps the command in the dedup key, so the OC's remaining repeats
// — each still carrying the frame — are skipped as duplicates and the setting
// is lost for good.  Where the app's readback is the OC's cache (IMU rate,
// roll control) nothing even shows it.  #1117 fixed that for pyro and called
// it the last handler with the gap; on 2026-09-22 orientation, IMU rate and
// camera type were found with no else at all, and six more with an else that
// only logged.  The shape now fails CI in
// tinkerrocket-idf/tools/check_config_retry.py, which lists the few commands
// that deliberately do not retry, each with its reason, and any gap still
// being fixed.
static void cfgRetryOnNextPoll(const char* what)
{
    if (oc_cmd_dedup.armRetry())
    {
        ESP_LOGW(TAG, "[%s] Config not in this read, will retry on next poll (%u/%u)",
                 what, (unsigned)oc_cmd_dedup.retries,
                 (unsigned)OcCmdDedup::CFG_RETRY_LIMIT);
    }
    else
    {
        ESP_LOGW(TAG, "[%s] Config not in this read and the retry budget (%u) is "
                      "spent — giving up until the OC clears the command (#1112)",
                 what, (unsigned)OcCmdDedup::CFG_RETRY_LIMIT);
    }
}

// ── Pyro channel helpers ─────────────────────────────────────────────────────

// Per-channel pin lookups (indexed 0..3).
static const uint8_t PYRO_FIRE_PINS[4] = {
    config::PYRO1_FIRE_PIN, config::PYRO2_FIRE_PIN,
    config::PYRO3_FIRE_PIN, config::PYRO4_FIRE_PIN,
};
static const uint8_t PYRO_CONT_PINS[4] = {
    config::PYRO1_CONT_PIN, config::PYRO2_CONT_PIN,
    config::PYRO3_CONT_PIN, config::PYRO4_CONT_PIN,
};

// ==========================================================================
// SECTION: Pyro channels: init, safing, and servicing
// ==========================================================================
// Per-channel config accessors so the loop body stays uniform.
static inline bool pyroChEnabled(int ch_idx)
{
    switch (ch_idx) {
        case 0: return pyro_config.ch1_enabled;
        case 1: return pyro_config.ch2_enabled;
        case 2: return pyro_config.ch3_enabled;
        case 3: return pyro_config.ch4_enabled;
    }
    return false;
}
static inline uint8_t pyroChMode(int ch_idx)
{
    switch (ch_idx) {
        case 0: return pyro_config.ch1_trigger_mode;
        case 1: return pyro_config.ch2_trigger_mode;
        case 2: return pyro_config.ch3_trigger_mode;
        case 3: return pyro_config.ch4_trigger_mode;
    }
    return 0;
}
static inline float pyroChValue(int ch_idx)
{
    switch (ch_idx) {
        case 0: return pyro_config.ch1_trigger_value;
        case 1: return pyro_config.ch2_trigger_value;
        case 2: return pyro_config.ch3_trigger_value;
        case 3: return pyro_config.ch4_trigger_value;
    }
    return 0.0f;
}

// A charge still to come: an enabled channel not yet triggered, or any channel
// mid-pulse (ArmSettle or Firing). Both trigger modes wait for apogee, so after
// it this is a deployment still owed. #1753: Idle alone is not enough -- on the
// pass a late main triggers it is already in ArmSettle, and the timeout used to
// safe it on that same pass.
static FlightTimeoutPolicy::Channel pyroTimeoutChannel(PyroChState st)
{
    switch (st) {
        case PyroChState::Idle:      return FlightTimeoutPolicy::Channel::Idle;
        case PyroChState::ArmSettle:
        case PyroChState::Firing:    return FlightTimeoutPolicy::Channel::Pulsing;
        case PyroChState::Done:      return FlightTimeoutPolicy::Channel::Done;
    }
    return FlightTimeoutPolicy::Channel::Idle;
}
static bool pyroDeploymentWaiting()
{
    for (int i = 0; i < 4; ++i)
        if (FlightTimeoutPolicy::owed(pyroChEnabled(i), pyroTimeoutChannel(pyro_ch[i].state)))
            return true;
    return false;
}

// The flight timeout (the INFLIGHT case): 600 s, up to the ceiling while a
// channel is owed after apogee, and held kAfterFireMs past the last pulse
// (flight_timeout_policy.h). The restore's arm gate bounds the same flight.
static constexpr uint32_t MAX_FLIGHT_TIME_CEILING_MS = FlightTimeoutPolicy::kCeilingMs;
static_assert(RecoveryArmGate::Config{}.max_flight_ms == MAX_FLIGHT_TIME_CEILING_MS,
              "a restored flight can last as long as the timeout lets a live one");

// New PCB inverts continuity sense vs the old board: with the shared
// arming FET enabled, the channel's CONT line idles HIGH when the squib
// loop is OPEN and gets pulled LOW when a load (closed circuit) is
// present. Old PCB had the opposite polarity. Bench-verified on a populated
// board (#264): raw 0 == continuity present. The old PCB is V5, which this
// image builds for again: there CONT is the squib driver's STATUS output,
// HIGH with a load present (board_v5.h). The board header says which.
static inline bool pyroContFromRaw(int raw) { return raw == config::PYRO_CONT_CLOSED_LEVEL; }

// Drive every arm line to `level`: PYRO_ARM_PIN, plus the further lines a
// board with one arm per channel drives in lockstep (V5; none elsewhere).
static inline void pyroWriteArmPins(int level)
{
    gpio_set_level((gpio_num_t)config::PYRO_ARM_PIN, level);
    for (int8_t pin : config::PYRO_ARM_GANG_PINS) {
        if (pin >= 0) gpio_set_level((gpio_num_t)pin, level);
    }
}

// Reset a pyro OUTPUT pad to a known LOW-driven state WITHOUT going through
// gpio_reset_pin(), which briefly enables the internal pull-up (~50 kΩ) as
// part of its `GPIO_MODE_DISABLE` config. On the new pyro PCB the gate
// drivers are DTC123J-style pre-biased NPNs (internal 2.2 kΩ base resistor
// + 47 kΩ B-E pull-down): a 50 kΩ pull-up on the GPIO biases the base well
// above Vbe for the microseconds-long window between gpio_reset_pin's
// pull-up config and our subsequent pull-up-disable config — long enough to
// momentarily turn on the ARM / FIRE MOSFETs and twitch the squib rail at
// boot. This sequence pre-loads GPIO_OUT to 0, detaches any peripheral
// output signal, selects plain-GPIO function on the IO MUX, and only then
// enables output drive — so the pad goes from high-Z directly to driving 0
// with no pull-up window.
static void safePyroOutputInit(gpio_num_t pin)
{
    // 1. Pre-load output register to 0. No-op until output is enabled.
    gpio_set_level(pin, 0);
    // 2. Detach any peripheral output signal routed to this pad (e.g.,
    //    SPI2 default on pins 14-19 after spi_bus_initialize()).
    esp_rom_gpio_connect_out_signal(pin, SIG_GPIO_OUT_IDX, false, false);
    // 3. Force IO MUX function back to plain GPIO.
    gpio_func_sel(pin, PIN_FUNC_GPIO);
    // 4. Now enable output drive with no pulls. Pad transitions from high-Z
    //    straight to driving 0 (because step 1 staged a 0 in GPIO_OUT).
    gpio_config_t cfg = {};
    cfg.pin_bit_mask = 1ULL << pin;
    cfg.mode         = GPIO_MODE_OUTPUT;
    cfg.pull_up_en   = GPIO_PULLUP_DISABLE;
    cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
    cfg.intr_type    = GPIO_INTR_DISABLE;
    gpio_config(&cfg);
    // Belt + suspenders.
    gpio_set_level(pin, 0);
}

static void initPyroPins()
{
    // ========================================================================
    // SAFETY-CRITICAL: do NOT replace safePyroOutputInit() with
    // gpio_reset_pin() for any of the OUTPUT pins below. The IDF's
    // gpio_reset_pin() transiently enables the internal ~50 kΩ pull-up,
    // which biases the DTC123J gate-driver NPN base above Vbe long enough
    // to twitch the ARM and FIRE MOSFETs — confirmed on bench, the pyro
    // rail flashes on every FC boot.
    //
    // If you add new pyro output pins, they MUST go through
    // safePyroOutputInit(). The CONT input pads are fine on gpio_reset_pin()
    // because they have no gate driver downstream.
    // See project_pyro_safe_init_required.md in the agent memory and
    // commit 421dd63 for the bench observation.
    // ========================================================================
    const gpio_num_t output_pins[] = {
        (gpio_num_t)config::PYRO_ARM_PIN,
        (gpio_num_t)config::PYRO1_FIRE_PIN,
        (gpio_num_t)config::PYRO2_FIRE_PIN,
        (gpio_num_t)config::PYRO3_FIRE_PIN,
        (gpio_num_t)config::PYRO4_FIRE_PIN,
    };
    for (gpio_num_t pin : output_pins) {
        safePyroOutputInit(pin);
    }
    for (int8_t pin : config::PYRO_ARM_GANG_PINS) {
        if (pin >= 0) safePyroOutputInit((gpio_num_t)pin);
    }
    pyro_arm_pin_state = false;

    // CONTINUITY pins: input (external pull on PCB). gpio_reset_pin() is
    // safe here — the input pad has no gate driver downstream, just the
    // CONT divider, so a brief internal pull-up doesn't drive anything
    // dangerous. The subsequent gpio_config() clears it.
    for (uint8_t pin : PYRO_CONT_PINS) {
        gpio_reset_pin((gpio_num_t)pin);
        gpio_config_t cfg = {};
        cfg.pin_bit_mask = 1ULL << pin;
        cfg.mode         = GPIO_MODE_INPUT;
        cfg.pull_up_en   = GPIO_PULLUP_DISABLE;
        cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
        gpio_config(&cfg);
    }
    ESP_LOGI(TAG, "[PYRO] Pins initialized (safe, 4 channels, %s)",
             (config::PYRO_ARM_GANG_PINS[0] >= 0) ? "4 ARM lines driven as one"
                                                  : "single ARM");
}

// Caller MUST hold pyro_spinlock.
static void pyroSetArmLocked(bool want_high)
{
    // #317: once a flight has landed, never re-arm the pyro rail until a hardware
    // reboot — only disarm requests are honored.
    if (post_flight_lockout) want_high = false;
    if (pyro_arm_pin_state == want_high) return;
    pyroWriteArmPins(want_high ? 1 : 0);
    pyro_arm_pin_state = want_high;
}

// #386: high-g bias -> cm/s² wire encode with an explicit int16 clamp. The
// raw lroundf cast wrapped sign for |bias| > ~327 m/s², so the OC applied a
// grossly wrong bias to its displayed/logged high-g stream (the FC control
// path uses the float directly and was unaffected). Clamped, a huge bias
// saturates instead of flipping sign.
static inline int16_t encodeHgBiasCmss(float bias_mss)
{
    float v = bias_mss * 100.0f;
    if (v >  32767.0f) v =  32767.0f;
    if (v < -32768.0f) v = -32768.0f;
    return (int16_t)lroundf(v);
}

static void pyroSafeAll()
{
    portENTER_CRITICAL(&pyro_spinlock);
    for (int i = 0; i < 4; ++i) {
        gpio_set_level((gpio_num_t)PYRO_FIRE_PINS[i], 0);
        // #382: keep the Done latch — safing (incl. the LANDED transition)
        // must not erase the record of a channel having fired, or post-flight
        // pyro_status reads all-zeros and the app/logs misreport what
        // deployed. No safety change: pins still drop, ARM still drops, Done
        // never re-fires (auto-fire only starts from Idle), and the
        // PRELAUNCH->INFLIGHT edge already resets channels for a new flight.
        // Reboot recovery restores Done from the snapshot for the same reason.
        if (pyro_ch[i].state != PyroChState::Done) {
            pyro_ch[i].state = PyroChState::Idle;
        }
        pyro_ch[i].phase_start_ms = 0;
    }
    pyroSetArmLocked(false);
    portEXIT_CRITICAL(&pyro_spinlock);
    ESP_LOGI(TAG, "[PYRO] All channels safed");
}

// Sample the CONT pins of the channels in `mask` (bit i = channel i+1) into
// raw[]. On every board but V5 that is a bare read: VPP feeds the sense
// divider, so the arm is not part of the sense path.
//
// V5 (config::PYRO_CONT_NEEDS_ARM): CONT is each squib driver's STATUS
// output, which floats HIGH — "load present" — while the arm leaves the
// driver unpowered. So the arm goes up for PYRO_CONT_ARM_SETTLE_MS with no
// channel firing, the pins are read with the arm confirmed still up, and it
// comes down again. Synchronous, like PYRO_FIRE_TEST: ground paths only.
// Returns false, nothing read and the arm left down, where the arm may not be
// raised: after landing (#317 — pyroSetArmLocked refuses), during a sim (the
// dry gate keeps the squib circuit unpowered, #1104), or while a channel is
// mid-fire. A caller must then report continuity unknown, never a reading.
static bool pyroReadContRaw(uint8_t mask, int raw[4])
{
    if (!config::PYRO_CONT_NEEDS_ARM) {
        for (int i = 0; i < 4; ++i) {
            if (mask & (1u << i)) raw[i] = gpio_get_level((gpio_num_t)PYRO_CONT_PINS[i]);
        }
        return true;
    }
    if (sim_flight::simulated(sim_flight_latched, sensor_collector.isSimActive())) {
        return false;
    }
    auto anyChannelFiring = []() {
        for (int i = 0; i < 4; ++i) {
            if (pyro_ch[i].state == PyroChState::ArmSettle ||
                pyro_ch[i].state == PyroChState::Firing) return true;
        }
        return false;
    };
    bool up = false;
    portENTER_CRITICAL(&pyro_spinlock);
    if (!anyChannelFiring()) {
        for (int i = 0; i < 4; ++i) gpio_set_level((gpio_num_t)PYRO_FIRE_PINS[i], 0);
        pyroSetArmLocked(true);
        up = pyro_arm_pin_state;
    }
    portEXIT_CRITICAL(&pyro_spinlock);
    if (!up) return false;

    delay_ms(config::PYRO_CONT_ARM_SETTLE_MS);

    bool read = false;
    portENTER_CRITICAL(&pyro_spinlock);
    if (pyro_arm_pin_state) {
        for (int i = 0; i < 4; ++i) {
            if (mask & (1u << i)) raw[i] = gpio_get_level((gpio_num_t)PYRO_CONT_PINS[i]);
        }
        read = true;
    }
    if (!anyChannelFiring()) pyroSetArmLocked(false);
    portEXIT_CRITICAL(&pyro_spinlock);
    return read;
}

// PRELAUNCH continuity check. Sample all four CONT pins and cache the result.
// Synchronous, no state machine; a bare read except on V5 (pyroReadContRaw).
static void pyroPrelaunchContTest(uint32_t /*now_ms*/)
{
    int  raw[4];
    bool cont[4];
    if (!pyroReadContRaw(0x0F, raw)) {
        portENTER_CRITICAL(&pyro_spinlock);
        for (int i = 0; i < 4; ++i) pyro_ch[i].cont_known = false;
        portEXIT_CRITICAL(&pyro_spinlock);
        ESP_LOGW(TAG, "[PYRO] Prelaunch CONT: not read — this board senses continuity "
                      "only with the arm up, and the arm may not be raised now "
                      "(sim, post-flight lockout, or a channel mid-fire)");
        return;
    }
    for (int i = 0; i < 4; ++i) {
        cont[i] = pyroContFromRaw(raw[i]);
    }
    portENTER_CRITICAL(&pyro_spinlock);
    for (int i = 0; i < 4; ++i) {
        pyro_ch[i].cont       = cont[i];
        pyro_ch[i].cont_known = true;
    }
    portEXIT_CRITICAL(&pyro_spinlock);
    ESP_LOGI(TAG, "[PYRO] Prelaunch CONT: ch1 raw=%d cont=%d  ch2 raw=%d cont=%d  ch3 raw=%d cont=%d  ch4 raw=%d cont=%d",
             raw[0], cont[0], raw[1], cont[1], raw[2], cont[2], raw[3], cont[3]);
}

// Called each main-loop tick during INFLIGHT (and benign elsewhere — no
// channel will leave Idle until an enabled trigger fires). Drives the
// per-channel ArmSettle → Firing → Done state machine and computes the
// global ARM-pin level from the union of all channel demands.
// #1760: a snapshot is owed to the OC since a channel left Idle (loop task only).
static bool pyro_edge_snapshot_owed = false;

static void servicePyroChannels(uint32_t now_ms)
{
    // SIM DRY-FIRE gate, decided ONCE per pass and LATCHED for the flight
    // (#1104): the sim steps its physics inside our IMU read, so on the pass
    // in which it gives up (#971, FC still INFLIGHT) isSimActive() is already
    // false here — one tick before the edge handler in loop_fc() resets the
    // flight.  Sampled, that tick would drive real ARM/FIRE outputs.
    const bool dry = sim_flight::simulated(sim_flight_latched,
                                           sensor_collector.isSimActive());

    // Detect apogee (N-1 of N voting in TR_KinematicChecks)
    if (!pyro_apogee_detected && kinematics.apogee_flag) {
        pyro_apogee_detected = true;
        pyro_apogee_time_ms  = now_ms;
        // vel and pitch are the accelerometer's and the gyro's own with the
        // vote by sensor (config::APOGEE_VOTE_BY_SENSOR), the filter's without
        ESP_LOGI(TAG, "[PYRO] Apogee detected at t=%lu ms (vel=%d baro=%d gps=%d pitch=%d backstop=%d) "
                      "single=%d by_sensor=%d",
                 (unsigned long)now_ms,
                 kinematics.vel_u_apogee_flag,
                 kinematics.alt_apogee_flag,
                 kinematics.gps_apogee_flag,
                 kinematics.pitch_apogee_flag,
                 kinematics.apogee_backstop_flag,
                 kinematics.apogee_single_sensor_flag ? 1 : 0,
                 config::APOGEE_VOTE_BY_SENSOR ? 1 : 0);
    }

    bool just_fired[4]  = { false, false, false, false };
    bool pulse_done[4]  = { false, false, false, false };
    bool left_idle[4]   = { false, false, false, false };   // #1760

    portENTER_CRITICAL(&pyro_spinlock);

    for (int i = 0; i < 4; ++i) {
        PyroChRuntime& ch = pyro_ch[i];

        // Idle → ArmSettle when trigger satisfied.
        //
        // #1176: on a boot that RESTORED a flight, nothing may leave Idle until
        // RecoveryArmGate has seen live evidence from this boot's own sensors
        // that the vehicle is still flying. Every input to the trigger
        // conditions below came from the previous boot, so on a stale restore —
        // a flight that ended without reaching LANDED, a battery reseat, a
        // recovered airframe on the bench — a channel already past its
        // time-after-apogee delay would otherwise fire immediately, on the
        // ground. This conjunct is the whole barrier, and it is the ONLY place
        // a channel can leave Idle. recovery_gate_active is false on a normal
        // launch, so an ordinary flight is bit-identical to today.
        if (ch.state == PyroChState::Idle && pyroChEnabled(i) &&
            (!recovery_gate_active ||
             RecoveryArmGate::armingPermitted(recovery_arm_state))) {
            bool should_fire = false;
            const uint8_t mode = pyroChMode(i);
            const float   val  = pyroChValue(i);
            // The restored apogee is handed over separately and later — see
            // recovery_apogee_armed. Both trigger modes consume
            // pyro_apogee_detected, so withholding it is a second checkpoint on
            // the same evidence: a single noisy tick that opens the gate cannot
            // also fire a charge whose delay has already elapsed.
            const bool apogee_usable =
                pyro_apogee_detected &&
                (!recovery_gate_active || recovery_apogee_armed);
            if (apogee_usable && mode == PYRO_TRIGGER_TIME_AFTER_APOGEE) {
                if (RestoreClock::timeAfterApogeeDue(now_ms, pyro_apogee_time_ms, val)) should_fire = true;
            } else if (apogee_usable && mode == PYRO_TRIGGER_ALTITUDE_ON_DESCENT) {
                // #834 item 4: pressure_alt_m/_rate are a KF estimate that
                // free-runs at a frozen rate with a dead barometer, so the raw
                // comparison could fire the main hundreds of metres high (or
                // never, with a blocked static port). The gate decides which
                // source may authorise the deploy; when the barometer is
                // trusted its verdict is bit-identical to the old predicate.
                const MainDeployGate::Source src =
                    MainDeployGate::evaluate(main_deploy_state, main_deploy_in, val);
                if (src != MainDeployGate::Source::None) {
                    should_fire         = true;
                    main_deploy_last_src = src;
                }
            }
            if (should_fire) {
                ch.state          = PyroChState::ArmSettle;
                ch.phase_start_ms = now_ms;
                ch.edge_seq       = 0;
                ch.edge_on_wire   = false;
                left_idle[i]      = true;
            }
        }

        // ArmSettle → Firing once the settle elapses.
        // SIM DRY-FIRE: during a simulated flight the full state machine
        // runs — states, fired flags, telemetry, deployment logging — but
        // the FIRE pin is never driven HIGH, so charges connected on a
        // bench stay cold. The apps' "pyros will fire" warning used to be
        // the only protection. PYRO_FIRE_TEST (the explicit user ground
        // test) is deliberately NOT gated — that command means "energize
        // this channel now" regardless of sim state.
        // #1760: and not before the OC holds the snapshot that records this
        // channel as started — the sender has written it into the DMA ring
        // and a ring's time has passed — so a fire whose own short resets the
        // FC is never repeated. Capped (kMaxPulseWaitMs): a stalled link
        // never holds a deployment back longer.
        if (ch.state == PyroChState::ArmSettle && ch.edge_seq != 0 && !ch.edge_on_wire &&
            (int32_t)(i2s_snap_written.load() - ch.edge_seq) >= 0) {
            ch.edge_on_wire = true;
            ch.edge_wire_ms = now_ms;
        }
        if (ch.state == PyroChState::ArmSettle &&
            PyroRestorePolicy::pulseMayStart(now_ms - ch.phase_start_ms,
                                             config::PYRO_ARM_SETTLE_MS,
                                             ch.edge_on_wire, now_ms - ch.edge_wire_ms,
                                             i2s_stream.txRingUs() / 1000u + 1u)) {
            if (!dry) {
                gpio_set_level((gpio_num_t)PYRO_FIRE_PINS[i], 1);
            }
            ch.state          = PyroChState::Firing;
            ch.phase_start_ms = now_ms;
            just_fired[i]     = true;
        }

        // Firing → Done after pulse width
        if (ch.state == PyroChState::Firing &&
            (now_ms - ch.phase_start_ms) >= config::PYRO_FIRE_DURATION_MS) {
            gpio_set_level((gpio_num_t)PYRO_FIRE_PINS[i], 0);
            ch.state          = PyroChState::Done;
            ch.phase_start_ms = 0;
            pulse_done[i]     = true;
        }
    }

    // While ARM is HIGH (only during a channel's fire window in flight),
    // refresh its CONT bit. Outside a fire window the cached value from the
    // last pad test stands. (#382 comment fix: on the current PCB the CONT
    // divider is VPP-fed and always readable (#264) — ARM=LOW does NOT float
    // CONT; we just don't bother re-sampling outside fire windows.)
    if (pyro_arm_pin_state) {
        for (int i = 0; i < 4; ++i) {
            // #1154 item 5: ArmSettle ONLY.  A read taken during Firing is
            // meaningless — the high-side FET is sourcing V_CAP into the
            // squib, so the sense node reads "open" whether or not the charge
            // was ever there.  Including Firing meant the last value latched
            // for a fired channel was that mid-pulse read, overwriting the one
            // electrically valid in-flight sample: the ArmSettle tick, with
            // ARM high and FIRE still low.  Leave it latched through Firing
            // and Done; a post-fire verdict would need a fresh read a settled
            // interval AFTER the pulse, not during it.
            if (pyro_ch[i].state == PyroChState::ArmSettle) {
                pyro_ch[i].cont       = pyroContFromRaw(
                                          gpio_get_level((gpio_num_t)PYRO_CONT_PINS[i]));
                pyro_ch[i].cont_known = true;
            }
        }
    }

    // Compute ARM demand: any channel mid-fire keeps the pin HIGH.
    // Sim dry-fire: the ARM rail stays LOW too — the whole squib circuit
    // remains unpowered while the state machine sequences.
    bool any_demand = false;
    for (int i = 0; i < 4; ++i) {
        if (pyro_ch[i].state == PyroChState::ArmSettle ||
            pyro_ch[i].state == PyroChState::Firing) {
            any_demand = true;
            break;
        }
    }
    pyroSetArmLocked(any_demand && !dry);

    portEXIT_CRITICAL(&pyro_spinlock);

    // #1760: tell the OC NOW that a channel has started, off the 10 Hz
    // cadence, and hold its pulse (above) until that frame is there, so the
    // OC's snapshot says "started" before the channel's FET turns on, whatever
    // resets the FC after that — the fire's own short included — and the
    // restore treats the channel as spent instead of firing it again on every
    // boot. Non-blocking: an I2S enqueue, as every snapshot; a full queue
    // refuses it, so it is owed and tried again every pass until taken. Each
    // channel still settling with no frame yet is recorded against this one.
    if (PyroRestorePolicy::edgeSnapshotDue(left_idle)) pyro_edge_snapshot_owed = true;
    if (pyro_edge_snapshot_owed && saveFlightSnapshot(now_ms)) {
        pyro_edge_snapshot_owed = false;
        const uint32_t seq = i2s_snap_queued.load();
        portENTER_CRITICAL(&pyro_spinlock);
        for (int i = 0; i < 4; ++i) {
            if (pyro_ch[i].state == PyroChState::ArmSettle && pyro_ch[i].edge_seq == 0)
                pyro_ch[i].edge_seq = seq;
        }
        portEXIT_CRITICAL(&pyro_spinlock);
    }

    for (int i = 0; i < 4; ++i) {
        if (just_fired[i]) {
            pyro_charge_fired = true;   // #1768: the eject, for the fins' power cut
            // #834 item 4: record WHICH source authorised the deploy. On the
            // GNSS backstop pressure_alt_m is a free-running estimate and is
            // meaningless, so print the GNSS AGL that actually decided it.
            const bool by_gnss = (pyroChMode(i) == PYRO_TRIGGER_ALTITUDE_ON_DESCENT &&
                                  main_deploy_last_src == MainDeployGate::Source::Gnss);
            ESP_LOGW(TAG, "[PYRO] CH%d %s at alt=%.1f m (src=%s)",
                     i + 1, dry ? "DRY-FIRED (sim)" : "FIRED",
                     by_gnss ? (double)main_deploy_in.gnss_agl_m
                             : (double)pressure_alt_m,
                     by_gnss ? "GNSS-backstop" : "baro");
        }
        if (pulse_done[i]) {
            // #1753: the flight timeout holds kAfterFireMs past the last pulse
            pyro_fired_this_flight = true;
            pyro_last_fire_ms      = now_ms;
            ESP_LOGI(TAG, "[PYRO] CH%d fire pulse complete", i + 1);
        }
    }
}

// ==========================================================================
// SECTION: Roll-profile waypoint lookup
// ==========================================================================
// ── Roll profile lookup ─────────────────────────────────────────────────────
// Returns the desired (angle, mode) for the current flight time.
// FlightSettingsData v4 semantics: the profile is pure (time, angle) waypoints —
// per-waypoint mode bytes are IGNORED (legacy wire field, pre-v4).
//   * before WP1:        NULL_RATE (fins hold zero roll rate through boost)
//   * WPi..WPi+1:        ANGLE, target linearly interpolated WPi→WPi+1 along
//                        the shortest wrapped arc
//   * after WPn:         ANGLE, hold WPn's angle
// To hold an angle (or "null roll") mid-profile, give two consecutive
// waypoints the same angle. An earlier interpolation attempt was reverted
// because it lerped the RAW angles, sweeping the long way round and flipping
// the command at the ±180° error wrap; interpolating the WRAPPED delta keeps
// the target on the shortest arc, so the target never jumps.
// If no waypoints are loaded, defaults to NULL_RATE / 0 deg.
struct RollProfileQuery
{
    float   angle_deg;
    uint8_t mode;
};

static RollProfileQuery roll_profile_query(float t_flight_s)
{
    RollProfileQuery out{};
    out.angle_deg = config::ROLL_RATE_SET_POINT;
    out.mode      = ROLL_SEG_NULL_RATE;

    if (roll_profile.num_waypoints == 0)
    {
        return out;
    }
    const uint8_t n = roll_profile.num_waypoints;

    // Before first waypoint: null roll rate (safe boost behavior)
    if (t_flight_s < roll_profile.waypoints[0].time_s)
    {
        return out;
    }
    // After last waypoint: hold last angle.  #1115: wrapped like the
    // interpolated branch below, so EVERY exit of this query is a target in
    // [-180, 180] and the logged / commanded value cannot depend on which
    // branch produced it.
    if (t_flight_s >= roll_profile.waypoints[n - 1].time_s)
    {
        out.angle_deg = wrap180f(roll_profile.waypoints[n - 1].angle_deg);
        out.mode      = ROLL_SEG_ANGLE;
        return out;
    }
    // Inside profile -- find the active segment [i, i+1) and interpolate the
    // target along the shortest wrapped arc from WPi to WPi+1.
    for (uint8_t i = 0; i < n - 1; ++i)
    {
        const RollWaypoint &w0 = roll_profile.waypoints[i];
        const RollWaypoint &w1 = roll_profile.waypoints[i + 1];
        if (t_flight_s < w1.time_s)
        {
            const float span = w1.time_s - w0.time_s;
            const float frac = (span > 1e-3f)
                                   ? (t_flight_s - w0.time_s) / span
                                   : 1.0f;
            out.angle_deg = wrap180f(w0.angle_deg +
                                     wrap180f(w1.angle_deg - w0.angle_deg) * frac);
            out.mode      = ROLL_SEG_ANGLE;
            return out;
        }
    }
    out.angle_deg = wrap180f(roll_profile.waypoints[n - 1].angle_deg);
    out.mode      = ROLL_SEG_ANGLE;
    return out;
}

// ==========================================================================
// SECTION: I2S transmit to the Out Computer
// ==========================================================================
#if TR_I2S_TX_MONITOR
#include "i2s_tx_monitor.h"   // bench: what the TX DMA really sends
#endif
static inline esp_err_t i2sSendWithStats(uint8_t type, const uint8_t *payload, size_t len)
{
#if TR_I2S_TX_MONITOR
    i2smon::noteWrite(type, payload, len);
#endif
    const esp_err_t err = i2s_stream.writeFrame(type, payload, len);
    if (err == ESP_OK)
    {
        i2s_tx_ok++;
        switch (type)
        {
            case ISM6HG256_MSG: i2s_tx_ism6_ok++; break;
            case ISM6_BATCH_MSG: i2s_tx_ism6_ok++; break;   // #1485: counts frames, not samples
            case BMP585_MSG: i2s_tx_bmp_ok++; break;
            case MMC5983MA_MSG: i2s_tx_mmc_ok++; break;
            case IIS2MDC_MSG: i2s_tx_iis2mdc_ok++; break;
            case GNSS_MSG: i2s_tx_gnss_ok++; break;
            case NON_SENSOR_MSG: i2s_tx_ns_ok++; break;
            default: break;
        }
    }
    else
    {
        i2s_tx_fail++;
        i2s_last_tx_err = (int)err;
        switch (type)
        {
            case ISM6HG256_MSG: i2s_tx_ism6_fail++; break;
            case ISM6_BATCH_MSG: i2s_tx_ism6_fail++; break;
            case BMP585_MSG: i2s_tx_bmp_fail++; break;
            case MMC5983MA_MSG: i2s_tx_mmc_fail++; break;
            case IIS2MDC_MSG: i2s_tx_iis2mdc_fail++; break;
            case GNSS_MSG: i2s_tx_gnss_fail++; break;
            case NON_SENSOR_MSG: i2s_tx_ns_fail++; break;
            default: break;
        }
    }
    return err;
}

static inline bool enqueueI2STx(uint8_t type, const uint8_t *payload, size_t len)
{
    if (i2s_tx_queue == nullptr || len > MAX_PAYLOAD || len > 0xFF)
    {
        i2s_tx_enqueue_drop++;
        return false;
    }

    I2STxMessage msg = {};
    msg.type = type;
    msg.len = (uint8_t)len;
    if (len > 0 && payload != nullptr)
    {
        memcpy(msg.payload, payload, len);
    }

    if (xQueueSend(i2s_tx_queue, &msg, 0) == pdTRUE)
    {
        i2s_tx_enqueue_ok++;
        if (type == SNAPSHOT_MSG) i2s_snap_queued.fetch_add(1);   // #1760
        return true;
    }

    i2s_tx_enqueue_drop++;
    return false;
}

// ---- OTA relay receiver (#8 Phase 4) -------------------------------------
// The FC receives an OTA image relayed from the OC. Control (begin/finish/
// abort) arrives over I2C as pending commands; the image bytes arrive over
// I2S in Layer 3. Status is reported back to the OC over I2S (OTA_STATUS_MSG),
// which the OC relays up to the app as ota_status.
static TR_OTA_Backend_esp fc_ota_backend;
static TR_OTA_Receiver    fc_ota_receiver(fc_ota_backend);

// ==========================================================================
// SECTION: OTA relay receiver (image in over I2S)
// ==========================================================================
static void sendOtaRelayStatus(uint8_t state, uint8_t err, uint32_t bytes_written)
{
    OtaRelayStatusData st;
    st.state         = state;
    st.err           = err;
    st.bytes_written = bytes_written;
    (void)enqueueI2STx(OTA_STATUS_MSG, (const uint8_t*)&st, sizeof(st));
}

// Resend an OTA status several times, spread over ~1.4 s.  A long flash op on
// the FC (the ota_1 erase in begin(), or the verify/finalize in finish())
// runs with the cache disabled, which suspends i2sSenderTask — it executes
// from flash, not IRAM.  With nothing feeding the I2S DMA, the continuously-
// running clock replays whatever was in the DMA buffers, so the OC sees a
// burst of stale/duplicate frames for the whole op (the "dedup storm", per
// the i2sSenderTask idle-fill comment).  A single OTA_STATUS_MSG sent the
// instant the op finishes lands in that window: the OC's rx_ring is still
// draining the storm backlog (drop-oldest overflow) and the first real frame
// can be corrupted by the stale->fresh DMA transition (CRC drop).  Either way
// the one-shot status is lost and the app strands at "OTA_BEGIN not accepted".
// Spreading copies over ~1.4 s guarantees at least one lands after the OC has
// drained the backlog and the stream is back to clean idle-fill.  This mirrors
// the #165 flight-settings resend (one-shot frame re-emitted on the first few
// INFLIGHT ticks so a dropped launch frame doesn't lose the record).  Status
// frames are idempotent — the OC just re-relays the same ota_status and the
// app keys off the first matching state — so duplicates are harmless.
//
// #1142 item 3: this used to end "delay_ms() is vTaskDelay-based, so IDLE still
// pets the task watchdog between sends", which was wrong twice.  The WDT is
// configured with idle_core_mask = 0, so no IDLE task is subscribed and none
// can pet anything; and a subscribed task's timer is cleared only by its OWN
// esp_task_wdt_reset().  vTaskDelay yields the CPU, which is a different thing.
// The flight task is the only subscriber and pets once per loop_fc() RETURN, so
// every millisecond spent blocking in here counts against the 5 s panic
// timeout.  This loop now pets as it goes, and the OTA control handlers run
// inside an FcOtaWdtWindow (below) that also covers the blocking calls no loop
// of ours can pet from inside.
// #1142 item 3: a wider watchdog budget for the OTA control handlers.
//
// Petting inside our own wait loops covers the delay_ms() spins, but not the
// two calls that block without ever returning to us: esp_ota_begin()'s erase of
// the image region, and esp_ota_end() inside finish(), which re-reads and
// SHA-verifies the staged image. Neither has a callback to pet from, and both
// are seconds on a ~1 MB image.
//
// So widen the timeout for the window rather than disarming the watchdog. The
// alternative — esp_task_wdt_delete()/re-add around the handlers — leaves a
// genuine wedge inside an OTA hanging the vehicle forever with no recovery,
// which is exactly the failure #261 turned trigger_panic on to prevent. A
// larger-but-finite budget keeps that recovery and just stops it firing on work
// that is legitimately slow.
//
// 30 s is chosen to clear the erase + verify of a full image with margin while
// staying far below "operator gives up and power-cycles". OTA is ground-only
// (INFLIGHT is refused, #1106), so a 30 s worst-case hang before the panic
// reboot costs nothing a flight would notice.
//
// RAII rather than paired calls: the FINISH handler has several early exits and
// an esp_restart() in the success path, and a restored timeout that depends on
// reaching the bottom of a long else-if chain is a bug waiting to be written.
static constexpr uint32_t kFcWdtNormalMs = 5000;    // setup() applies this too
static constexpr uint32_t kFcWdtOtaMs    = 30000;

static void fcWdtSetTimeoutMs(uint32_t ms)
{
    esp_task_wdt_config_t cfg = {
        .timeout_ms = ms,
        .idle_core_mask = 0,      // unchanged: IDLE starvation here is normal
        .trigger_panic = true,    // unchanged: #261
    };
    (void)esp_task_wdt_reconfigure(&cfg);
}

struct FcOtaWdtWindow
{
    FcOtaWdtWindow()
    {
        fcWdtSetTimeoutMs(kFcWdtOtaMs);
        esp_task_wdt_reset();     // start the wide window from now, not from
                                  // whatever was already on the clock
    }
    ~FcOtaWdtWindow()
    {
        esp_task_wdt_reset();     // do not hand the narrow budget a used clock
        fcWdtSetTimeoutMs(kFcWdtNormalMs);
    }
};

static void sendOtaRelayStatusRobust(uint8_t state, uint8_t err, uint32_t bytes_written)
{
    static constexpr int      kOtaStatusResends = 7;    // + the immediate send = 8 total
    static constexpr uint32_t kOtaStatusGapMs   = 200;  // 7 * 200 ms ~= 1.4 s span
    sendOtaRelayStatus(state, err, bytes_written);
    for (int i = 0; i < kOtaStatusResends; ++i)
    {
        delay_ms(kOtaStatusGapMs);
        esp_task_wdt_reset();   // #1142 item 3: 7 x 200 ms of it
        sendOtaRelayStatus(state, err, bytes_written);
    }
}

// --- Phase 4 Layer 3: FC side of the I2S image pump --------------------------
// On OTA_BEGIN (after erasing ota_1 and sending READY over the normal-direction
// I2S) the FC flips its I2S master-TX link to slave-RX, receives the image as
// OTA_DATA_CHUNK frames (each prefixed with its absolute offset), and on
// FINISH/ABORT reverts to master-TX so its terminal status rides the normal I2S
// path back to the OC. i2s_stream is touched by i2sSenderTask (normal TX) and
// the flip (command-handler task), so fc_i2s_mutex serializes them; the sender
// idles while fc_ota_data_mode is set.
static SemaphoreHandle_t fc_i2s_mutex = nullptr;
static volatile bool fc_ota_data_mode = false;   // flipped to slave RX for the image
// #1122 item 1: whether the FC currently has NO working master-TX channel.
// Deliberately separate from fc_ota_data_mode ("we are in slave RX on purpose")
// — conflating the two is what left the OC with no way back before its own fix.
static volatile bool fc_i2s_tx_broken   = false;
static uint32_t      fc_i2s_tx_last_try_ms = 0;
static uint32_t fc_ota_total_size = 0;            // expected image size (from BEGIN)

// Image RX ring: filled by the I2S recv callback (ISR), drained by
// fcOtaParserTask. Sized to absorb a chunk burst while a flash write (which
// suspends the parser task with the cache off) completes.
static constexpr size_t FC_OTA_RING = 8192;
static uint8_t  fc_ota_ring[FC_OTA_RING];
static volatile size_t   fc_ota_head = 0;
static volatile size_t   fc_ota_tail = 0;
static volatile uint32_t fc_ota_ring_ovf = 0;
static TaskHandle_t fc_ota_parser_task = nullptr;
// OTA RX diagnostics (#8 Phase 4, bench) — counted in fcOtaParseRing, summarized
// at FINISH. Distinguish a frame-loss stall (gaps climb, write_fail=0) from a
// flash-write stall (write_fail>0) from an I2S signal-integrity problem
// (crc_fail climbs).
static uint32_t fc_ota_crc_fail   = 0;   // frames that failed CRC (resync drops)
static uint32_t fc_ota_gap        = 0;   // valid frames ahead of bytesWritten (skipped)
static uint32_t fc_ota_write_fail = 0;   // writeChunk() errors
// #1267: the FIRST fatal writeChunk() error, latched for loop_fc to act on.
// 0 == none (Error::Ok is 0 and is never latched).
//
// writeChunk() only fails for conditions that cannot heal: the image is for
// another board, it overflows the slot, or the flash write failed. There is no
// retry — the sender moves on, so every later chunk lands as a gap and the
// session is already dead. Before this, the FC kept accepting the rest of the
// image anyway (~60 s of it) and the real reason was then overwritten by
// whatever FINISH reported, which is SessionNotActive by that point. The
// operator was told "session not active" for an image built for the wrong
// board.
//
// Latched rather than acted on here: this runs in the OTA parser task, and the
// teardown has to wait for the OC to stop driving BCLK (see fcOtaWaitForOcQuiet)
// before seizing the bus, which is blocking work that belongs in loop_fc — the
// same place the #1116 watchdog and #1121's launch abort already do it.
static volatile uint8_t fc_ota_fatal_err = 0;
static uint32_t fc_ota_written_frames = 0;  // frames accepted in order
static volatile uint32_t fc_ota_rx_cb_count = 0;  // I2S RX cb ticks; teardown silence detect
// #1116: session watchdog inputs (fc_ota_session_policy.h). Stamped at the flip,
// advanced by fcOtaServiceSessionWatchdog() from loop_fc on every pass in data mode.
static uint32_t fc_ota_last_progress_ms = 0;   // bytesWritten last advanced
static uint32_t fc_ota_last_rx_ms       = 0;   // fc_ota_rx_cb_count last advanced
static uint32_t fc_ota_progress_ref     = 0;   // bytesWritten behind fc_ota_last_progress_ms
static uint32_t fc_ota_rx_ref           = 0;   // fc_ota_rx_cb_count behind fc_ota_last_rx_ms
static uint32_t fc_ota_stall_log_ms     = 0;   // throttles the "stalled, OC still clocking" line

static inline IRAM_ATTR void fcOtaRingPush(uint8_t b)
{
    // #568: drop the NEWEST byte on overflow — the ISR must NEVER write
    // fc_ota_tail. The old drop-oldest advanced tail from ISR context while
    // fcOtaRingPop's non-atomic RMW ran in the parser task; the ISR preempting
    // mid-pop (parser reads tail, ISR advances it, parser writes back stale+1)
    // tore the index and corrupted fcOtaRingLen/framing. Same ISR-touches-tail
    // hazard the OC eliminated in #383 (see OC rxPush) — with the ISR owning
    // only head and the parser owning only tail this is a true SPSC ring.
    // #1154 item 13: drop-newest vs drop-oldest does NOT matter here, and not
    // for the reason this comment used to give ("a lost byte costs one chunk
    // resend"). There is no chunk resend. The OC pump is forward-only — each
    // BLE chunk goes over I2S exactly once (five copies of offset 0, one of
    // everything else) — so any byte lost from this ring tears or CRC-fails
    // its frame, bytesWritten() stops advancing at that offset, every later
    // frame is counted as a gap, and the session ends at FINISH. That is why
    // the ring is sized to make overflow unreachable, and why an overflow is
    // reported as its own terminal error rather than as the SizeMismatch it
    // would otherwise present as.
    const size_t next = (fc_ota_head + 1) % FC_OTA_RING;
    if (next == fc_ota_tail)
    {
        fc_ota_ring_ovf = fc_ota_ring_ovf + 1;           // (-Wvolatile: avoid ++)
        return;                                          // ring full: drop newest
    }
    fc_ota_ring[fc_ota_head] = b;
    // Byte before index, as in the OC's rxPush: volatile does not order this
    // plain store against the fc_ota_head write, and at -O2 GCC moves it below.
    // fcFlipToRx() runs from loop_fc, so this ISR shares core 1 with
    // fcOtaParserTask and the reorder cannot be seen; the fence keeps the ring
    // correct if they ever split.
    __sync_synchronize();
    fc_ota_head = next;
}
static inline size_t  fcOtaRingLen()         { return (fc_ota_head + FC_OTA_RING - fc_ota_tail) % FC_OTA_RING; }
static inline uint8_t fcOtaRingPeek(size_t i){ return fc_ota_ring[(fc_ota_tail + i) % FC_OTA_RING]; }
static inline void    fcOtaRingPop()         { fc_ota_tail = (fc_ota_tail + 1) % FC_OTA_RING; }

// I2S recv callback (ISR): push image bytes into the ring + wake the parser.
static IRAM_ATTR bool fcOtaRecvCallback(const uint8_t* buf, size_t len, void* /*ctx*/)
{
    if (!fc_ota_data_mode) return false;
    fc_ota_rx_cb_count = fc_ota_rx_cb_count + 1;   // (-Wvolatile: avoid ++) teardown silence
    for (size_t i = 0; i < len; i++) fcOtaRingPush(buf[i]);
    BaseType_t woken = pdFALSE;
    if (fc_ota_parser_task) vTaskNotifyGiveFromISR(fc_ota_parser_task, &woken);
    return woken == pdTRUE;
}

// Extract OTA_DATA_CHUNK frames from the ring and write each by offset. Stale
// repeats (offset < bytesWritten, from an I2S underrun replaying a DMA buffer)
// are skipped; an offset ahead of bytesWritten is a gap (logged).
static void fcOtaParseRing()
{
    uint8_t payload[MAX_PAYLOAD];
    while (fcOtaRingLen() >= (4 + 1 + 1 + 2))
    {
        if (!(fcOtaRingPeek(0) == 0xAA && fcOtaRingPeek(1) == 0x55 &&
              fcOtaRingPeek(2) == 0xAA && fcOtaRingPeek(3) == 0x55))
        {
            fcOtaRingPop();          // resync on SOF
            continue;
        }
        const size_t payload_len = fcOtaRingPeek(5);
        if (payload_len > MAX_PAYLOAD) { fcOtaRingPop(); continue; }
        const size_t frame_len = 4 + 1 + 1 + payload_len + 2;
        if (fcOtaRingLen() < frame_len) return;   // rest hasn't arrived yet

        uint8_t frame[MAX_FRAME];
        for (size_t i = 0; i < frame_len; i++) frame[i] = fcOtaRingPeek(i);

        uint8_t type = 0; size_t out_len = 0;
        if (!TR_I2C_Interface::unpackMessage(frame, frame_len, type,
                                             payload, sizeof(payload), out_len, true))
        {
            fc_ota_crc_fail++;
            fcOtaRingPop();          // bad CRC — resync one byte
            continue;
        }
        for (size_t i = 0; i < frame_len; i++) fcOtaRingPop();

        if (type == OTA_DATA_CHUNK && out_len >= 4)
        {
            uint32_t off = 0; memcpy(&off, payload, 4);
            const uint8_t* img     = payload + 4;
            const size_t   img_len = out_len - 4;
            const uint32_t have    = (uint32_t)fc_ota_receiver.bytesWritten();
            if (off == have)
            {
                const TR_OTA_Receiver::Error e = fc_ota_receiver.writeChunk(off, img, img_len);
                if (e != TR_OTA_Receiver::Error::Ok)
                {
                    fc_ota_write_fail++;
                    ESP_LOGE(TAG, "[OTA] writeChunk @%u (%uB) failed: %d",
                             (unsigned)off, (unsigned)img_len, (int)e);
                    // #1267: keep the FIRST error — anything after it is a
                    // consequence, and the first one is the real cause.
                    if (fc_ota_fatal_err == 0) { fc_ota_fatal_err = (uint8_t)e; }
                }
                else
                {
                    fc_ota_written_frames++;
                }
            }
            else if (off > have)
            {
                fc_ota_gap++;
                ESP_LOGW(TAG, "[OTA] gap: chunk @%u but have %u", (unsigned)off, (unsigned)have);
            }
            // off < have: stale-repeat from an I2S underrun — skip silently.
        }
    }
}

static void fcOtaParserTask(void*)
{
    for (;;)
    {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (fc_ota_data_mode) fcOtaParseRing();
    }
}

// Flip master-TX -> slave-RX to receive the image. Called from the OTA_BEGIN
// handler after the READY resends have drained over the still-TX link.
// #1122: fcFlipToRx() hands the link straight back and ends the session when
// beginSlaveRx fails, so it needs the revert ahead of its own definition.
static void fcRevertToTx();

static void fcFlipToRx()
{
    // Let the queued OTA_RELAY_READY resends fully clock out before flipping.
    for (int i = 0; i < 60 && uxQueueMessagesWaiting(i2s_tx_queue) > 0; i++)
        delay_ms(10);
    delay_ms(50);                       // settle: last frame leaves the DMA (a full ring, ~23 ms)
    fc_ota_head = 0;                    // clear any stale ring contents
    fc_ota_tail = 0;
    fc_ota_ring_ovf = 0;                // reset RX diagnostics for this session
    fc_ota_crc_fail = 0;
    fc_ota_gap = 0;
    fc_ota_fatal_err = 0;   // #1267
    fc_ota_write_fail = 0;
    fc_ota_written_frames = 0;
    fc_ota_data_mode = true;            // i2sSenderTask idles from here on
    if (fc_i2s_mutex) xSemaphoreTake(fc_i2s_mutex, portMAX_DELAY);
    i2s_stream.end();
    const esp_err_t e = i2s_stream.beginSlaveRx(config::I2S_BCLK_PIN,
                                                config::I2S_WS_PIN,
                                                config::I2S_DOUT_PIN,   // former DOUT now reads DIN
                                                -1,                     // no frame-sync for OTA
                                                OTA_I2S_SAMPLE_RATE_HZ,
                                                4, 64);
    if (e == ESP_OK)
        i2s_stream.registerRecvCallback(fcOtaRecvCallback, nullptr);
    if (fc_i2s_mutex) xSemaphoreGive(fc_i2s_mutex);
    ESP_LOGW(TAG, "[OTA] I2S -> slave RX for image (%s)", esp_err_to_name(e));
    if (e != ESP_OK)
    {
        // #1122: the other half of the same finding as fcRevertToTx(). On
        // failure beginSlaveRx has already deleted the channel, so there is no
        // I2S at all — and fc_ota_data_mode was set true above, which idles
        // i2sSenderTask. The #1116 watchdog does eventually rescue this (no RX
        // callback means fc_ota_rx_cb_count never advances, so it reaches
        // AbandonLinkQuiet), but only after kNoProgressTimeoutMs — 30 s of a
        // vehicle emitting nothing, for a failure that is known right here.
        //
        // Give the link straight back — and end the session on BOTH ends,
        // because the revert alone leaves two things open:
        //   * the receiver: begin() has already opened it, and
        //     fcRevertToTx() clears fc_ota_data_mode, which is what gates
        //     both the #1116 watchdog and the "BEGIN supersedes an open
        //     session" branch. Left like that, every later BEGIN is refused
        //     with AlreadyActive until the app itself cancels or drops the
        //     link (the OC forwards either as an abort; its own stall
        //     watchdog is not armed until it has released "ready", which
        //     it never will).
        //   * the OC: our READY armed its wait-for-quiet, which has no
        //     timeout of its own. Only a terminal status (or the app
        //     disconnecting) clears it and tells the app the session died.
        // The revert is direct rather than fcOtaTearDownSession(): its
        // quiet-wait is for an OC that holds the clock, and this OC is waiting
        // for us. Our own silence stays at a few ms — well inside the OC's
        // OTA_FLIP_SILENCE_MS — so it cannot read this as the flip and seize
        // BCLK against the master TX being re-created.
        ESP_LOGE(TAG, "[OTA] slave RX begin FAILED (%s) — no I2S channel; "
                      "reverting to master TX and ending the session now, "
                      "rather than waiting out the %u s session watchdog (#1122)",
                 esp_err_to_name(e),
                 (unsigned)(FcOtaSessionPolicy::kNoProgressTimeoutMs / 1000U));
        fcRevertToTx();
        (void)fc_ota_receiver.abort();
        sendOtaRelayStatusRobust(OTA_RELAY_ABORTED, 0, 0);
        return;
    }
    // #1116: arm the session watchdog from the flip. The first accepted byte
    // is still ~1 s away (the OC waits for our silence, flips, warms up, then
    // releases "ready" to the app), which the 30 s window absorbs.
    const uint32_t flip_ms  = time_ms();
    fc_ota_progress_ref     = (uint32_t)fc_ota_receiver.bytesWritten();
    fc_ota_rx_ref           = fc_ota_rx_cb_count;
    fc_ota_last_progress_ms = flip_ms;
    fc_ota_last_rx_ms       = flip_ms;
    fc_ota_stall_log_ms     = flip_ms;
}

// Revert slave-RX -> master-TX (normal telemetry + status). Called before
// finalizing/aborting so the terminal status rides the normal I2S path.
// Caller holds fc_i2s_mutex.  Mirrors ocBeginSlaveRxLocked() on the OC — same
// failure, other direction of the same link.
static esp_err_t fcBeginMasterTxLocked(const char* why)
{
    const esp_err_t e = i2s_stream.beginMasterTx(config::I2S_BCLK_PIN,
                                                 config::I2S_WS_PIN,
                                                 config::I2S_DOUT_PIN,
                                                 config::I2S_FSYNC_PIN,
                                                 config::I2S_SAMPLE_RATE);
    if (e == ESP_OK)
    {
        if (fc_i2s_tx_broken)
            ESP_LOGW(TAG, "[OTA] I2S master TX restored (%s)", why);
        fc_i2s_tx_broken = false;
#if TR_I2S_TX_MONITOR
        i2smon::onTxChannel(i2s_stream.getHandle());
#endif
    }
    else
    {
        // #1122 item 1: the channel is GONE, not merely unhappy.  end() nulled
        // chan_handle_ and beginMasterTx's error exits delete it again, so
        // every writeFrame()/writeIdleFill() now returns ESP_ERR_INVALID_STATE
        // — silently, because i2sSenderTask does not check.  Leave the pins
        // un-driven rather than half-configured by the aborted master setup,
        // and latch the state so loop_fc can keep trying; nothing else on the
        // FC ever calls beginMasterTx again.
        i2s_stream.end();
        fc_i2s_tx_broken = true;
        ESP_LOGE(TAG, "[OTA] I2S master TX begin FAILED (%s): %s — no telemetry "
                      "or status to the OC until this succeeds; retrying",
                 why, esp_err_to_name(e));
    }
    fc_i2s_tx_last_try_ms = time_ms();
    return e;
}

static void fcRevertToTx()
{
    if (fc_i2s_mutex) xSemaphoreTake(fc_i2s_mutex, portMAX_DELAY);
    i2s_stream.end();
    const esp_err_t e = fcBeginMasterTxLocked("revert");
    fc_ota_data_mode = false;           // i2sSenderTask resumes
    if (fc_i2s_mutex) xSemaphoreGive(fc_i2s_mutex);
    ESP_LOGW(TAG, "[OTA] I2S -> master TX (%s)", esp_err_to_name(e));
}

// #1122 item 1: the route back.  Runs every pass, OUTSIDE the fc_ota_data_mode
// block, because the broken state outlives the flag that caused it.
static void fcServiceI2sTxRecovery()
{
    if (!FcOtaSessionPolicy::shouldRetryTx(fc_i2s_tx_broken, time_ms(),
                                           fc_i2s_tx_last_try_ms))
        return;
    if (fc_i2s_mutex) xSemaphoreTake(fc_i2s_mutex, portMAX_DELAY);
    i2s_stream.end();
    (void)fcBeginMasterTxLocked("retry");
    if (fc_i2s_mutex) xSemaphoreGive(fc_i2s_mutex);
}

// Wait for the OC to stop driving BCLK before we seize it as master TX: both
// ends are push-pull on one wire, and a terminal status sent into that
// contention is garbled and lost. "Stopped" == the slave-RX DMA callback has
// been silent for 20 consecutive 5 ms samples (~100 ms); `max_iters` caps the
// wait (FINISH allows ~2 s for the OC's post-FINISH drain; ABORT and the #1116
// watchdog ~600 ms — the unhappy paths must not stall the flight loop).
// Returns true if the silence was actually seen.
static bool fcOtaWaitForOcQuiet(int max_iters)
{
    uint32_t last_cb = fc_ota_rx_cb_count;
    int quiet = 0;
    for (int i = 0; i < max_iters && quiet < 20; i++)
    {
        delay_ms(5);
        esp_task_wdt_reset();   // #1142 item 3: up to 2 s at max_iters=400
        const uint32_t cb = fc_ota_rx_cb_count;
        if (cb == last_cb) { quiet++; }
        else { quiet = 0; last_cb = cb; }
    }
    return quiet >= 20;
}

// RX diagnostics summary (bench): which failure mode stalled a session?
//   write_fail>0       -> flash-write error (not a transport issue)
//   gap>0, crc_fail~0  -> frames lost/reordered (forward-only pump)
//   crc_fail high      -> I2S signal integrity (back off BCLK)
static void fcOtaLogRxDiag()
{
    ESP_LOGW(TAG, "[OTA RX] frames_ok=%u gap=%u crc_fail=%u write_fail=%u ring_ovf=%u",
             (unsigned)fc_ota_written_frames, (unsigned)fc_ota_gap,
             (unsigned)fc_ota_crc_fail, (unsigned)fc_ota_write_fail,
             (unsigned)fc_ota_ring_ovf);
}

// End an image session without finalizing it: give the link back to master
// TX (after the bounded quiet wait) and discard the staged image. No status
// is sent here because the callers differ on that: the ABORT handler and the
// #1116 watchdog report ABORTED, while a BEGIN that supersedes a stale
// session must stay silent — a terminal status would end the relay session
// the OC has just opened for that BEGIN.
static void fcOtaTearDownSession()
{
    if (fc_ota_data_mode)
    {
        fcOtaWaitForOcQuiet(120);   // ~100 ms quiet, <=600 ms cap
        fcRevertToTx();
    }
    (void)fc_ota_receiver.abort();
}

// #1116: the session watchdog. loop_fc calls this on every pass while in data
// mode. Progress is an accepted in-order image byte; RX activity is the
// slave-RX DMA callback, which the OC keeps ticking (idle fill) for as long
// as it is master. fc_ota_session_policy.h says why both are needed.
static void fcOtaServiceSessionWatchdog(uint32_t now_ms)
{
    if (!fc_ota_data_mode) return;

    // #1267: a fatal chunk error ends the session NOW, with the real reason.
    // Waiting for FINISH means transferring an image that can never be written
    // (~60 s) and then reporting SessionNotActive instead of the actual cause.
    // Same teardown the #1116 watchdog uses, so the bus is handed back only
    // after the OC stops driving BCLK — a terminal status sent into that
    // contention is garbled and lost.
    if (fc_ota_fatal_err != 0)
    {
        const uint8_t err = fc_ota_fatal_err;
        ESP_LOGE(TAG, "[OTA] fatal chunk error %u — ending the session now and "
                      "reporting it, rather than streaming an image that cannot "
                      "be written (bytes_written=%u/%u) (#1267)",
                 (unsigned)err, (unsigned)fc_ota_receiver.bytesWritten(),
                 (unsigned)fc_ota_total_size);
        fcOtaLogRxDiag();
        const uint32_t written_at_fail = (uint32_t)fc_ota_receiver.bytesWritten();

        // Report over I2C, NOT I2S — this is the whole point of #1267.
        //
        // The image link is reversed right now: the OC is master TX pumping
        // chunks and does not revert to slave RX until its own FINISH/ABORT, so
        // it physically cannot hear an I2S status sent here. That is why the
        // real cause used to be lost and the operator was shown whatever FINISH
        // reported ~60 s later — SessionNotActive, which says nothing about an
        // image built for the wrong board.
        //
        // The I2C command channel keeps working throughout a transfer (measured
        // 931 successful status queries and zero failures across a failed one),
        // and the OC's OTA_STATUS_MSG handler is transport-agnostic: a terminal
        // state ends the relay session and relays fcOtaErrToken(err) to the app.
        // This is also what OTA_STATUS_MSG's own definition already specifies —
        // "once the link flips for the image pump it rides I2C instead".
        //
        // Sent BEFORE the teardown, while the OC is still pumping and listening
        // on I2C; the teardown then frees our side.
        OtaRelayStatusData st;
        st.state         = OTA_RELAY_VERIFY_FAILED;
        st.err           = err;
        st.bytes_written = written_at_fail;
        (void)i2c_interface.sendMessage(OTA_STATUS_MSG,
                                        (const uint8_t*)&st, sizeof(st));

        fcOtaTearDownSession();
        // fcFlipToRx() clears the latch when the NEXT session starts, but do not
        // leave a stale one sitting here in the meantime.
        fc_ota_fatal_err = 0;
        return;
    }

    const uint32_t written = (uint32_t)fc_ota_receiver.bytesWritten();
    if (written != fc_ota_progress_ref)
    {
        fc_ota_progress_ref     = written;
        fc_ota_last_progress_ms = now_ms;
    }
    const uint32_t cb = fc_ota_rx_cb_count;
    if (cb != fc_ota_rx_ref)
    {
        fc_ota_rx_ref     = cb;
        fc_ota_last_rx_ms = now_ms;
    }

    using FcOtaSessionPolicy::Verdict;
    const Verdict v = FcOtaSessionPolicy::evaluate(true, now_ms,
                                                   fc_ota_last_progress_ms,
                                                   fc_ota_last_rx_ms);
    const uint32_t stalled_ms = (uint32_t)(now_ms - fc_ota_last_progress_ms);
    if (v == Verdict::Continue)
    {
        // Stalled, but the OC still holds the clock: it is pumping and nothing
        // is landing. Its own FINISH/ABORT or stall watchdog ends this; say so
        // every 10 s so the wait is visible on the bench.
        if (stalled_ms >= FcOtaSessionPolicy::kNoProgressTimeoutMs &&
            (uint32_t)(now_ms - fc_ota_stall_log_ms) >= 10000U)
        {
            fc_ota_stall_log_ms = now_ms;
            ESP_LOGW(TAG, "[OTA] no image byte accepted for %u s but the OC is still clocking "
                          "the link — holding (bytes_written=%u/%u; seized regardless at %u s)",
                     (unsigned)(stalled_ms / 1000U), (unsigned)written,
                     (unsigned)fc_ota_total_size,
                     (unsigned)(FcOtaSessionPolicy::kNoProgressHardCapMs / 1000U));
        }
        return;
    }
    ESP_LOGE(TAG, "[OTA] session abandoned: no image byte accepted for %u s and the link "
                  "is %s (bytes_written=%u/%u) — reverting to master TX (#1116)",
             (unsigned)(stalled_ms / 1000U),
             v == Verdict::AbandonLinkQuiet ? "quiet" : "still clocked",
             (unsigned)written, (unsigned)fc_ota_total_size);
    fcOtaLogRxDiag();
    fcOtaTearDownSession();
    sendOtaRelayStatusRobust(OTA_RELAY_ABORTED, 0, 0);
}

// ==========================================================================
// SECTION: Board-to-rocket orientation
// ==========================================================================
// Apply a discrete board→rocket mounting orientation everywhere it matters:
// the converter (rotates all vector sensors into rocket frame), the sim
// collector (inverse, so synthesized sensor counts survive the forward
// path), the cached b2r_active_* globals (flight settings snapshot), and
// the OC status query payload (keeps the OC's converter consistent — the
// query repeats every poll, so a runtime change propagates within one
// cycle).  Phase 1 calls this once at boot from config; auto-detect
// (phase 2) and the app setting (phase 3) re-call it at runtime.
static void applyBoardToRocketRotation(const float R[9], uint8_t code,
                                       uint8_t mode, int16_t residual_cdeg)
{
    sensor_converter.configureBoardToRocket(R);
    sensor_collector.configureSimBoardToRocket(R);

    memcpy(b2r_active_R, R, sizeof(b2r_active_R));
    b2r_active_code = code;
    b2r_active_mode = mode;
    // #1755: a thrust-axis verdict belongs to the frame it judged.  A new
    // frame (a mounting set after a disproved flight, in LANDED; a pad
    // re-snap) starts without one; the in-flight restore re-applies the
    // snapshot's verdict right after it restores the frame.
    orient_frame_disproved = false;
    orient_thrust_mismatch = false;
    b2r_active_residual_cdeg = residual_cdeg;
    orientMatrixToQuat(R, b2r_active_quat);

    out_status_query_data.b2r_code = code;
    out_status_query_data.b2r_mode = mode;
    for (int i = 0; i < 4; ++i) {
        out_status_query_data.b2r_q[i] =
            (int16_t)lroundf(b2r_active_quat[i] * ORIENT_QUAT_WIRE_SCALE);
    }
#if TR_RAW_NAV_P4
    // the antenna's offset is the board's: the filter's frame turned with it
    RAW_NAV_WHEN(RAW_ON)
    rawAntennaPublish();
#endif

    ESP_LOGI(TAG, "Board→rocket orientation: %s (code %u, mode %u, residual %.2f°)",
             orientCodeName(code), (unsigned)code, (unsigned)mode,
             (double)residual_cdeg / 100.0);
}

static void applyBoardToRocketOrientation(uint8_t code, uint8_t mode)
{
    float R[9];
    orientCodeToMatrix(code, R);
    applyBoardToRocketRotation(R, code, mode, 0);
}

// Store the user's orientation SETTING so it survives a power cycle (#915).
// Deliberately separate from applyBoardToRocketOrientation(): the pad-gravity
// auto-detect calls that on its own every time it re-snaps, and an
// auto-detected frame is an OBSERVATION, not a setting — writing it to NVS
// would silently convert a rocket the user left on AUTO into a manually
// pinned one, and manual disables the very auto-detect that chose it.
static void persistOrientSetting(uint8_t setting)
{
    // NVS wear: only write on a real change.  The provenance flag is part of
    // "changed" — a board with no record that is told its existing fallback
    // value must still end up with a record, or the OC goes on believing the
    // FC has never been told and re-pushes forever.
    if (b2r_setting == setting && b2r_setting_from_nvs) return;
    b2r_setting = setting;
    b2r_setting_from_nvs = true;
    config_report_dirty = true; log_next_report_send = true;   // #915: the report carries the SETTING
    prefs.begin("orient", false);
    prefs.putUChar("set", setting);
    prefs.end();
    ESP_LOGI(TAG, "[CFG] IMU orientation setting saved to NVS: %s",
             setting == IMU_ORIENT_AUTO ? "AUTO" : orientCodeName(setting));
}

// Snap tolerance: a measured nose vector within this angle of a board axis
// is treated as that axis (covers rail tilt + sensor noise for orthogonal
// mounts).  Beyond it the board is genuinely mounted off-axis and the
// exact shortest-arc rotation is used instead.
static constexpr float ORIENT_SNAP_TOL_DEG   = 15.0f;
// Leave the active orientation alone while the measured nose stays within
// this angle of rocket +X — normal rail tilt never causes churn.
static constexpr float ORIENT_ACCEPT_TOL_DEG = 5.0f;

// One completed pad-gravity window: decide whether the active board→rocket
// rotation still matches how the rocket is actually sitting on the rail.
// Latest filtered pad "up" (specific-force) direction in ROCKET frame, from the
// orientation estimator. Cached so the sim can align its pad frame to how the
// board is ACTUALLY resting when a sim run starts (#508).
static float pad_up_rocket[3]   = {0.0f, 0.0f, 0.0f};
static bool  pad_up_rocket_valid = false;
// When the last still pad window completed (0: none this boot, or none since
// a switch back to AUTO reset the frame), for the launch log (#1755): on
// AUTO, how long before launch the frame flown was last confirmed against
// gravity; and for the apps' "Mounting" dot (mount_health_policy.h).
static uint32_t orient_last_window_ms = 0;

static void handleOrientationEstimate(const float up_rocket[3])
{
    orient_last_window_ms = time_ms();
    if (orient_last_window_ms == 0) orient_last_window_ms = 1;
    pad_up_rocket[0] = up_rocket[0];
    pad_up_rocket[1] = up_rocket[1];
    pad_up_rocket[2] = up_rocket[2];
    pad_up_rocket_valid = true;

    float cx = up_rocket[0];
    if (cx > 1.0f) cx = 1.0f;
    if (cx < -1.0f) cx = -1.0f;
    const float off_deg = acosf(cx) * (180.0f / (float)M_PI);

    // A manual orientation is authoritative (it also encodes the roll
    // clocking for the control surfaces, which gravity cannot observe).
    // Auto-detect only warns when gravity disagrees badly.
    if (b2r_active_mode == ORIENT_MODE_MANUAL)
    {
        static uint32_t last_warn_ms = 0;
        const uint32_t now_ms = time_ms();
        if (off_deg > ORIENT_SNAP_TOL_DEG && (now_ms - last_warn_ms) > 10000U)
        {
            last_warn_ms = now_ms;
            ESP_LOGW(TAG, "[ORIENT] pad gravity %.1f° off nose with MANUAL "
                          "orientation %s — check the setting",
                     (double)off_deg, orientCodeName(b2r_active_code));
        }
        return;
    }

    if (off_deg <= ORIENT_ACCEPT_TOL_DEG) return;  // mapping already right

    // Un-rotate the measurement into BOARD frame (transpose = inverse) and
    // re-derive the mapping from scratch.
    float n_board[3];
    n_board[0] = b2r_active_R[0] * up_rocket[0] + b2r_active_R[3] * up_rocket[1] + b2r_active_R[6] * up_rocket[2];
    n_board[1] = b2r_active_R[1] * up_rocket[0] + b2r_active_R[4] * up_rocket[1] + b2r_active_R[7] * up_rocket[2];
    n_board[2] = b2r_active_R[2] * up_rocket[0] + b2r_active_R[5] * up_rocket[1] + b2r_active_R[8] * up_rocket[2];

    float residual_deg = 0.0f;
    const uint8_t code = orientNearestNoseCode(n_board, &residual_deg);
    const int16_t residual_cdeg = (int16_t)lroundf(residual_deg * 100.0f);

    float R[9];
    uint8_t mode;
    if (residual_deg <= ORIENT_SNAP_TOL_DEG)
    {
        if (code == b2r_active_code && b2r_active_mode != ORIENT_MODE_AUTO_EXACT)
        {
            return;  // same discrete mounting — off_deg was just rail tilt
        }
        orientCodeToMatrix(code, R);
        mode = ORIENT_MODE_AUTO_SNAP;
    }
    else
    {
        // Off-orthogonal mounting (or an extreme rail angle — the two are
        // indistinguishable from gravity alone; the thrust-axis check at
        // launch is the cross-check).  Use the exact rotation.
        if (!orientMatrixFromNoseVector(n_board, R)) return;
        mode = ORIENT_MODE_AUTO_EXACT;
        ESP_LOGW(TAG, "[ORIENT] nose %.1f° from nearest board axis — using "
                      "exact rotation (off-orthogonal mount or steep rail?)",
                 (double)residual_deg);
    }

    applyBoardToRocketRotation(R, code, mode, residual_cdeg);

    // EKF attitude/velocity/biases were estimated in the OLD rocket frame.
    // Re-init from scratch (pad-only path: GNSS gates re-pass within ~1 s
    // and the gravity init re-aligns attitude in the new frame).
    if (ekf_initialized)
    {
        ekf_initialized = false;
        ESP_LOGI(TAG, "[ORIENT] EKF re-init scheduled after orientation change");
    }
}

// ==========================================================================
// SECTION: Guidance configuration and flight settings
// ==========================================================================
// Push the guidance law, its gains and the horizontal aim point into the
// guidance object.  ORDER IS LOAD-BEARING: configure()/configureStationKeep()
// set mode_, and TR_GuidancePN consumes the aim point in MODE_STATION_KEEP
// ONLY — setting the aim point before the law would leave it inert on a
// PN->station-keep switch.  Law first, aim point second, always.
static void applyGuidanceConfig()
{
    static_assert((uint8_t)TR_GuidancePN::MODE_PN           == GUIDE_LAW_PN,
                  "GUIDE_LAW_PN must mirror TR_GuidancePN::MODE_PN");
    static_assert((uint8_t)TR_GuidancePN::MODE_STATION_KEEP == GUIDE_LAW_STATION_KEEP,
                  "GUIDE_LAW_STATION_KEEP must mirror TR_GuidancePN::MODE_STATION_KEEP");

    if (pn_guidance_law == GUIDE_LAW_STATION_KEEP) {
        guidance.configureStationKeep(pn_kp_pos, pn_kd_vel, pn_max_accel);
    } else {
        // OVERHEAD PN: target = (0,0,pn_target_alt); the 3-arg form pins
        // horizontal at (0,0) and ignores the aim point set below.
        guidance.configure(pn_nav_gain, pn_max_accel, pn_target_alt);
    }

    // Belt-and-braces magnitude gate.  The wire handler already rejects an
    // over-radius aim point, so the only way to arrive here out of range is a
    // corrupt / stale NVS record; fail SAFE to the pad rather than fly it.
    const float r = sqrtf(pn_target_e * pn_target_e + pn_target_n * pn_target_n);
    if (!std::isfinite(r) || r > config::GUIDANCE_MAX_AIM_RADIUS_M) {
        ESP_LOGW(TAG, "[GUID CFG] stored aim point (%.1f,%.1f) r=%.1f m exceeds %.0f m "
                      "limit — forcing (0,0) overhead",
                      (double)pn_target_e, (double)pn_target_n, (double)r,
                      (double)config::GUIDANCE_MAX_AIM_RADIUS_M);
        pn_target_e = 0.0f;
        pn_target_n = 0.0f;
    }
    guidance.setHorizontalTarget(pn_target_e, pn_target_n);   // inert in MODE_PN
}

// #435: convert a WGS84 geodetic point to pad-relative ENU.  The math is the
// pure host-tested guidanceLlaToEnu() in GuidancePointGate.h (pinned against
// known geodesy values — it must agree with the EKF position path in
// loop_fc's imu_pos block or the flown miss distance silently differs from
// the commanded one); this wrapper only binds the launch-site reference
// statics.  Inputs in degrees; ref_* are radians.  Returns false (and leaves
// e/n untouched) when no launch-site reference exists yet.
static bool guidanceLlaToEnu(double lat_deg, double lon_deg, float& e, float& n)
{
    if (!have_ref_pos)
    {
        return false;
    }
    guidanceLlaToEnu(lat_deg, lon_deg, ref_lat_rad, ref_lon_rad, ref_alt_m, e, n);
    return true;
}

// Build a snapshot of the active roll-control / IMU settings (#165).  Reads
// the live PID gains from servo_control (these can be NVS- or BLE-overridden),
// the runtime override globals, the config:: defaults for the compile-time-only
// knobs, and the active roll profile.  Logged once at flight-start so the
// per-flight .json records exactly what flew.
static void buildFlightSettings(FlightSettingsData& s)
{
    memset(&s, 0, sizeof(s));
    s.time_us = time_us();
    s.version = FlightSettingsData::VERSION;

    uint8_t flags = 0;
    if (use_angle_control)  flags |= (uint8_t)(1u << FlightSettingsData::F_USE_ANGLE_CONTROL);
    if (gain_sched_enabled) flags |= (uint8_t)(1u << FlightSettingsData::F_GAIN_SCHEDULE);
    if (guidance_enabled)   flags |= (uint8_t)(1u << FlightSettingsData::F_GUIDANCE);
    if (servo_enabled)      flags |= (uint8_t)(1u << FlightSettingsData::F_SERVO_ENABLED);
    if (FW_GIT_DIRTY)       flags |= (uint8_t)(1u << FlightSettingsData::F_FW_DIRTY);
    if (pn_guidance_law == GUIDE_LAW_STATION_KEEP)
                            flags |= (uint8_t)(1u << FlightSettingsData::F_GUIDANCE_STATION_KEEP);
    s.flags = flags;
    s.roll_delay_ms = roll_delay_ms;
    // v8: the speed gate that flew, in 0.1 m/s units.  Clamped rather than
    // wrapped so an absurd value reads as "very high gate", not as a low one.
    {
        float dm = roll_min_speed_mps * 10.0f;
        if (!(dm > 0.0f))      dm = 0.0f;        // also catches NaN
        if (dm > 65535.0f)     dm = 65535.0f;
        s.roll_min_speed_dmps = (uint16_t)(dm + 0.5f);
    }

    // Inner rate PID — live base gains (NVS/BLE-overridable, so read from
    // servo_control rather than config:: which is only the boot default).
    s.kp          = servo_control.getKp();
    s.ki          = servo_control.getKi();
    s.kd          = servo_control.getKd();
    s.d_lpf_hz    = config::D_FILTER_CUTOFF_HZ;
    s.min_cmd_deg = servo_control.getMinCmd();
    s.max_cmd_deg = servo_control.getMaxCmd();

    // Outer (cascaded angle) loop.  kp_angle is now runtime/app-overridable.
    s.kp_angle              = kp_angle_outer;
    s.kp_angle_rate_cap_dps = kp_angle_rate_cap_dps;

    // Gain schedule.  v_ref/v_min are compile-time only; the cap is owned by
    // TR_ServoControl.
    s.gs_v_ref     = config::GAIN_SCHEDULE_V_REF;
    s.gs_v_min     = config::GAIN_SCHEDULE_V_MIN;
    s.gs_scale_cap = TR_ServoControl::GAIN_SCHEDULE_SCALE_CAP;

    s.roll_rate_set_point = config::ROLL_RATE_SET_POINT;

    s.ism6_low_g_fs_g  = config::ISM6_LOW_G_FS_G;
    s.ism6_high_g_fs_g = config::ISM6_HIGH_G_FS_G;
    s.ism6_gyro_fs_dps = config::ISM6_GYRO_FS_DPS;
    s.ism6_update_rate_hz = sensor_collector_hw.ism6Rate();  // live (v5+)
    // Dynamic mode: the rate above is the live one at the snapshot (taken at
    // launch, so the boost rate). The log steps down to
    // IMU_RATE_DYNAMIC_POST_HZ at the first frame carrying NSF2_DEPLOYED —
    // this flag tells a reader to expect that step instead of one fixed rate.
    if (imuRateIsDynamic(imu_rate_setting))
    {
        s.flags |= (uint8_t)(1u << FlightSettingsData::F_IMU_RATE_DYNAMIC);
    }

    // Servo trim + timing (live values from servo_control).
    for (int i = 0; i < 4; ++i) {
        s.servo_bias_us[i] = (int16_t)servo_control.getServoBiasUs(i);
    }
    s.servo_hz     = (int16_t)servo_control.getServoHz();
    s.servo_min_us = (int16_t)servo_control.getServoMinUs();
    s.servo_max_us = (int16_t)servo_control.getServoMaxUs();
    s.fin_min_deg  = servo_control.getFinMinDeg();
    s.fin_max_deg  = servo_control.getFinMaxDeg();

    s.camera_type = runtime_camera_type;
    s.pyro        = pyro_config;

    // fw_git_sha buffer was zeroed by memset above, so strncpy of at most
    // size-1 chars leaves it NUL-terminated.
    strncpy(s.fw_git_sha, FW_GIT_SHA, sizeof(s.fw_git_sha) - 1);

    // #413: which board produced this log.  Prefer the PROVISIONED revision —
    // it lives in NVS, survives every OTA, and is the only one that is not
    // circular.  Fall back to what this image was built for, flagged as
    // asserted, so a reader can tell "the board says V9" from "the image
    // thinks it is on a V9".  Unprovisioned boards still get a usable answer
    // rather than a blank, and a wrong flash is visible instead of silent.
    s.board_rev_code =
        (provisioned_board_rev[0] != '\0')
            ? board_identity::encodeRevCode(provisioned_board_rev, false)
            : board_identity::encodeRevCode(TR_BOARD_REV_STR, true);

    s.roll_profile = roll_profile;

    // Board→rocket mounting orientation that actually flew (v2).
    s.b2r_code = b2r_active_code;
    s.b2r_mode = b2r_active_mode;
    s.b2r_residual_cdeg = b2r_active_residual_cdeg;
    for (int i = 0; i < 4; ++i) {
        s.b2r_q[i] = (int16_t)lroundf(b2r_active_quat[i] * ORIENT_QUAT_WIRE_SCALE);
    }

    // Flown guidance target (v6+, #435).  Emitted at launch+0/100/200 ms —
    // AFTER enterInflight()'s re-conversion — so a cmd-28 point lands here
    // with the flown E/N values.  src records where the point came from.
    s.guid_tgt_e_m = pn_target_e;
    s.guid_tgt_n_m = pn_target_n;
    s.guid_tgt_src = guidanceFlownTargetSrc(guid_point_valid, pn_target_mode);
    // v7 (#837 item 6): whether the GNSS receiver was running the
    // high-performance clock on THIS flight.  The driver has always
    // determined this at boot and logged it only to serial, which is why
    // "what does the OTP clock buy" could not be answered from any flight
    // record — every flight measured 18.18 Hz and none of them said which
    // modules were programmed.
    s.gnss_otp_state = sensor_collector_hw.gnssOtpState();
}

static void sendFlightSettings()
{
    FlightSettingsData s;
    buildFlightSettings(s);
    (void)enqueueI2STx(FLIGHT_SETTINGS_MSG,
                       reinterpret_cast<const uint8_t*>(&s),
                       sizeof(s));
}

// The pad context's calibrations (PAD_CONTEXT_MSG, PCX_CAL): what this flight
// flew with that the logged counts do not carry, for a replay.  Once, beside
// the launch+5 s settings copy; the raw-GNSS task writes the rest from +6 s.
static void sendPadContextCal()
{
    struct __attribute__((packed))
    {
        PadContextHeader h;
        PadContextCal    c;
    } r = {};
    r.h.time_us = (uint32_t)esp_timer_get_time();
    r.h.kind    = PCX_CAL;
    r.h.part    = 0;
    r.h.parts   = 1;
    r.c.gyro_offset_lsb[0] = sensor_collector_hw.gyro_cal_x;
    r.c.gyro_offset_lsb[1] = sensor_collector_hw.gyro_cal_y;
    r.c.gyro_offset_lsb[2] = sensor_collector_hw.gyro_cal_z;
    r.c.hg_bias_mps2[0] = sensor_converter.highGBiasX();
    r.c.hg_bias_mps2[1] = sensor_converter.highGBiasY();
    r.c.hg_bias_mps2[2] = sensor_converter.highGBiasZ();
    int16_t mx = 0, my = 0, mz = 0;
    r.c.mag_offset_set = sensor_collector_hw.iis2mdcHardIronOffset(mx, my, mz) ? 1U : 0U;
    r.c.mag_offset_lsb[0] = mx;
    r.c.mag_offset_lsb[1] = my;
    r.c.mag_offset_lsb[2] = mz;
    r.c.cal_gravity_mps2 = sensor_collector_hw.cal_gravity_mag;
    int32_t ox = 0, oy = 0, oz = 0;
    sensor_converter.mmcOffset(ox, oy, oz);
    r.c.mmc_offset_counts[0] = ox;
    r.c.mmc_offset_counts[1] = oy;
    r.c.mmc_offset_counts[2] = oz;
    static_assert(sizeof(r) == sizeof(PadContextHeader) + sizeof(PadContextCal), "PCX_CAL record is packed");
    (void)enqueueI2STx(PAD_CONTEXT_MSG, reinterpret_cast<const uint8_t*>(&r), sizeof(r));
    // PCX_ACC: the low-g accelerometer's hand-calibrated offset (#1629), which
    // the converter takes off after the log
    struct __attribute__((packed))
    {
        PadContextHeader h;
        PadContextAcc    a;
    } ra = {};
    ra.h.time_us = r.h.time_us;
    ra.h.kind    = PCX_ACC;
    ra.h.part    = 0;
    ra.h.parts   = 1;
    ra.a.applied = sensor_converter.lowGOffsetApplied() ? 1U : 0U;
    ra.a.offset_mps2[0] = sensor_converter.lowGOffsetX();
    ra.a.offset_mps2[1] = sensor_converter.lowGOffsetY();
    ra.a.offset_mps2[2] = sensor_converter.lowGOffsetZ();
    static_assert(sizeof(ra) == sizeof(PadContextHeader) + sizeof(PadContextAcc), "PCX_ACC record is packed");
    (void)enqueueI2STx(PAD_CONTEXT_MSG, reinterpret_cast<const uint8_t*>(&ra), sizeof(ra));
    // PCX_HG: the high-g's six-face alignment to the low-g, which the
    // converter applies after the log, before the bias above comes off
    struct __attribute__((packed))
    {
        PadContextHeader h;
        PadContextHg     g;
    } rg = {};
    rg.h.time_us = r.h.time_us;
    rg.h.kind    = PCX_HG;
    rg.h.part    = 0;
    rg.h.parts   = 1;
    rg.g.applied = sensor_converter.highGAlignmentApplied() ? 1U : 0U;
    float rg_m[9];   // packed members are not float-aligned: through a copy
    sensor_converter.highGAlignment(rg_m);
    memcpy(rg.g.matrix, rg_m, sizeof(rg_m));
    static_assert(sizeof(rg) == sizeof(PadContextHeader) + sizeof(PadContextHg), "PCX_HG record is packed");
    (void)enqueueI2STx(PAD_CONTEXT_MSG, reinterpret_cast<const uint8_t*>(&rg), sizeof(rg));
#if TR_FC_ANTENNA_OFFSET
    // PCX_ANT: the GNSS antenna's offset (BLE cmd 81), the same in the
    // filter's frame, and the one the filter flew with; none changes in
    // flight (one sent INFLIGHT is held for the ground), and `used` says
    // whether the filter flew with the setting
    struct __attribute__((packed))
    {
        PadContextHeader h;
        PadContextAnt    a;
    } rn = {};
    rn.h.time_us = r.h.time_us;
    rn.h.kind    = PCX_ANT;
    rn.h.part    = 0;
    rn.h.parts   = 1;
    const gnss_raw::AntennaOffset ant = gnss_raw::antennaOffsetInBody(antenna_cfg, b2r_active_R);
    rn.a.known = antenna_cfg.known;
    const int16_t board_mm[3] = {antenna_cfg.x_mm, antenna_cfg.y_mm, antenna_cfg.z_mm};
    const float body_m[3] = {(float)ant.b_m[0], (float)ant.b_m[1], (float)ant.b_m[2]};
    memcpy(rn.a.board_mm, board_mm, sizeof(board_mm));   // packed: through a copy
    memcpy(rn.a.body_m, body_m, sizeof(body_m));
#if TR_RAW_NAV_P4
    // the images whose filter takes it: the offset that filter has on, and
    // used only if that is this one (a setting sent just before launch may
    // still wait for the ground in it, the filter on an earlier one)
    gnss_raw::AntennaOffset on;
    rn.a.used = rawAntennaFlown(ant, on) ? 1U : 0U;
    if (on.known)
    {
        const float on_m[3] = {(float)on.b_m[0], (float)on.b_m[1], (float)on.b_m[2]};
        rn.a.applied_known = 1U;
        memcpy(rn.a.applied_body_m, on_m, sizeof(on_m));
    }
#endif
    static_assert(sizeof(rn) == sizeof(PadContextHeader) + sizeof(PadContextAnt), "PCX_ANT record is packed");
    (void)enqueueI2STx(PAD_CONTEXT_MSG, reinterpret_cast<const uint8_t*>(&rn), sizeof(rn));
#endif
}

// ==========================================================================
// SECTION: Full config report (#915)
// ==========================================================================
// Everything the app's config readback cannot otherwise see, so the phone can
// SHOW and VERIFY the whole editable surface instead of displaying profile
// values it has no way to check against the vehicle.  The OC turns this into
// readback JSON; nothing here is logged.
//
// Pushed rather than requested: emitted at boot, on every accepted change to
// a reported field, and slowly while not INFLIGHT.  The slow repeat is what
// makes it survive an OC that rebooted on its own — with request/response the
// OC would have to know to ask again, and it has no way to know it missed one.

// Repeat cadence while not INFLIGHT.  209 bytes every 5 s against a 22 kHz
// I2S stream is noise; the point is bounded staleness after an OC reboot, not
// throughput.
static constexpr uint32_t CONFIG_REPORT_PERIOD_MS = 5000;

static void buildConfigReport(ConfigReportData &r)
{
    memset(&r, 0, sizeof(r));
    r.time_us = (uint32_t)esp_timer_get_time();
    r.version = ConfigReportData::VERSION;
    r.imu_orient_setting = b2r_setting;
    if (b2r_setting_from_nvs) r.flags |= (1U << ConfigReportData::F_ORIENT_FROM_NVS);
    if (pyro_config_from_nvs)  r.flags |= (1U << ConfigReportData::F_PYRO_FROM_NVS);   // #1231
    if (camera_type_from_nvs)  r.flags |= (1U << ConfigReportData::F_CAMERA_FROM_NVS); // #1472

    for (int i = 0; i < 4; ++i) {
        r.servo.bias_us[i] = (int16_t)servo_control.getServoBiasUs(i);
    }
    r.servo.hz          = (int16_t)servo_control.getServoHz();
    r.servo.min_us      = (int16_t)servo_control.getServoMinUs();
    r.servo.max_us      = (int16_t)servo_control.getServoMaxUs();
    r.servo.fin_min_deg = servo_control.getFinMinDeg();
    r.servo.fin_max_deg = servo_control.getFinMaxDeg();

    // From the mixer, not from the boot locals: it is what the mix actually
    // uses, so a layout that failed to apply cannot be reported as applied.
    for (int i = 0; i < 4; ++i) {
        r.fin.azimuth_deg[i] = control_mixer.getFinAzimuthDeg(i);
    }
    r.fin.reverse_mask      = control_mixer.getFinReverseMask();
    r.fin.roll_reverse_mask = control_mixer.getFinRollReverseMask();

    r.guidance.nav_gain         = pn_nav_gain;
    r.guidance.max_accel_mps2   = pn_max_accel;
    r.guidance.accel_to_fin_deg = pn_accel_to_fin;
    r.guidance.max_fin_deg      = pn_max_fin_deg;
    r.guidance.min_speed_mps    = pn_min_speed;
    // The PROFILE-owned aim point, not the live one: a Drift-Cast cmd-28
    // point is RAM-only and deliberately never persisted, so reporting it
    // here would invite the app to save a wind-compensated target into a
    // profile and re-push it on a different day.
    r.guidance.target_e_m       = pn_profile_target_e;
    r.guidance.target_n_m       = pn_profile_target_n;
    r.guidance.target_alt_m     = pn_target_alt;
    r.guidance.coast_delay_ms   = pn_coast_delay_ms;
    r.guidance.enable           = guidance_enabled ? 1U : 0U;
    r.guidance.target_mode      = pn_target_mode;
    r.guidance.kp_pos_per_s2    = pn_kp_pos;
    r.guidance.kd_vel_per_s     = pn_kd_vel;
    r.guidance.guidance_law     = pn_guidance_law;
    r.guidance_tilt.tilt_limit_boost_deg = pn_tilt_limit_boost;
    r.guidance_tilt.tilt_limit_coast_deg = pn_tilt_limit_coast;

    r.roll = roll_profile;

    // #1231: the live struct servicePyroChannels() reads, not a copy of the
    // last frame — the whole point is that the two can differ.
    r.pyro = pyro_config;

    // #1472: the type cameraStart() dispatches on, for the same reason.
    r.camera_type = runtime_camera_type;

#if TR_FC_ANTENNA_OFFSET
    // The GNSS antenna offset the FC holds and gives its filter, not one held
    // INFLIGHT for the ground (that one is reported once it is applied).
    // The Beetle keeps none: zero, flag clear.
    r.antenna = antenna_cfg;
    if (antenna_cfg_from_nvs) r.flags |= (1U << ConfigReportData::F_ANTENNA_FROM_NVS);
#endif
}

static void sendConfigReport()
{
    ConfigReportData r;
    buildConfigReport(r);
    (void)enqueueI2STx(CONFIG_REPORT_MSG,
                       reinterpret_cast<const uint8_t*>(&r),
                       sizeof(r));
    config_report_last_ms = millis();
    config_report_dirty = false;
    // Rate-limited to changes only: the 5 s repeat would otherwise scroll the
    // console forever, but a SILENT sender is indistinguishable from a lost
    // link when the OC says it has no report.
    if (log_next_report_send)
    {
        log_next_report_send = false;
        ESP_LOGI(TAG, "[CFG] Config report sent: orient=%s(%s) "
                      "bias=[%d,%d,%d,%d] fin=[%.0f,%.0f,%.0f,%.0f] rev=0x%X/0x%X "
                      "guid=%s wp=%u "
                      "pyro(%s)=[%u/%u/%.1f %u/%u/%.1f %u/%u/%.1f %u/%u/%.1f] "
                      "cam(%s)=%s",
                 b2r_setting == IMU_ORIENT_AUTO ? "AUTO" : orientCodeName(b2r_setting),
                 b2r_setting_from_nvs ? "nvs" : "dflt",
                 (int)r.servo.bias_us[0], (int)r.servo.bias_us[1],
                 (int)r.servo.bias_us[2], (int)r.servo.bias_us[3],
                 (double)r.fin.azimuth_deg[0], (double)r.fin.azimuth_deg[1],
                 (double)r.fin.azimuth_deg[2], (double)r.fin.azimuth_deg[3],
                 (unsigned)r.fin.reverse_mask, (unsigned)r.fin.roll_reverse_mask,
                 r.guidance.enable ? "on" : "off",
                 (unsigned)r.roll.num_waypoints,
                 pyro_config_from_nvs ? "nvs" : "dflt",
                 r.pyro.ch1_enabled, r.pyro.ch1_trigger_mode, (double)r.pyro.ch1_trigger_value,
                 r.pyro.ch2_enabled, r.pyro.ch2_trigger_mode, (double)r.pyro.ch2_trigger_value,
                 r.pyro.ch3_enabled, r.pyro.ch3_trigger_mode, (double)r.pyro.ch3_trigger_value,
                 r.pyro.ch4_enabled, r.pyro.ch4_trigger_mode, (double)r.pyro.ch4_trigger_value,
                 camera_type_from_nvs ? "nvs" : "dflt",
                 r.camera_type == CAM_TYPE_GOPRO ? "GoPro" :
                 r.camera_type == CAM_TYPE_RUNCAM ? "RunCam" : "None");
#if TR_FC_ANTENNA_OFFSET
        // its own line: the Beetle keeps no antenna offset
        if (r.antenna.known)
            ESP_LOGI(TAG, "[CFG] Config report antenna(%s): board X %d, Y %d, Z %d mm",
                     antenna_cfg_from_nvs ? "nvs" : "dflt", (int)r.antenna.x_mm, (int)r.antenna.y_mm,
                     (int)r.antenna.z_mm);
        else
            ESP_LOGI(TAG, "[CFG] Config report antenna(%s): unknown", antenna_cfg_from_nvs ? "nvs" : "dflt");
#endif
    }
}

// Called from loop_fc.  Never during flight: the I2S budget belongs to
// telemetry then, and config cannot change in INFLIGHT anyway (every handler
// that writes a reported field refuses mid-flight).
static void serviceConfigReport()
{
    if (rocket_state == INFLIGHT) return;
    const uint32_t now = millis();
    if (config_report_dirty ||
        (uint32_t)(now - config_report_last_ms) >= CONFIG_REPORT_PERIOD_MS) {
        sendConfigReport();
    }
}

#if TR_FC_ANTENNA_OFFSET
// A checked GNSS antenna offset (BLE cmd 81) made the FC's: kept in NVS,
// given to the mosaic-only image's filter (which takes it on the ground) and
// reported to the OC, whose readback serves the report. Never INFLIGHT: one
// that arrives then waits in antenna_held for serviceAntennaHeld.
static void applyAntennaConfig(const AntennaOffsetConfigData& a)
{
    antenna_cfg = a;
    prefs.begin("antenna", false);
    prefs.putBytes("ofs", &a, sizeof(a));
    prefs.end();
    antenna_cfg_from_nvs = true;
    if (a.known)
        ESP_LOGI(TAG, "[CFG] GNSS antenna offset: board X %d, Y %d, Z %d mm (persisted)", (int)a.x_mm, (int)a.y_mm,
                 (int)a.z_mm);
    else
        ESP_LOGI(TAG, "[CFG] GNSS antenna offset: unknown (persisted)");
#if TR_RAW_NAV_P4
    RAW_NAV_WHEN(RAW_ON)
    rawAntennaPublish();
#endif
    config_report_dirty = true; log_next_report_send = true;   // #915: the app hears what the FC now holds
}

// Called from loop_fc, before the config report: the setting held INFLIGHT,
// applied at the first pass the FC is not.
static void serviceAntennaHeld()
{
    if (!antenna_held_set || rocket_state == INFLIGHT) return;
    antenna_held_set = false;
    ESP_LOGI(TAG, "[CFG] GNSS antenna offset held INFLIGHT: applied now (state %u)", (unsigned)rocket_state);
    applyAntennaConfig(antenna_held);
}
#endif

static SemaphoreHandle_t i2c_bus_mutex = nullptr;

#if defined(CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS) && defined(CONFIG_FREERTOS_USE_TRACE_FACILITY)
// Bench builds with FreeRTOS run-time stats on (CONFIG_FREERTOS_USE_TRACE_FACILITY,
// CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS): every task's share of its core
// since the last report, every 5 s from the periodic diagnostics.  A task's
// own wall-clock timing cannot say this: it counts the time higher-priority
// tasks preempted it.
static void cpuLoadReport()
{
    static constexpr int kMax = 32;
    static TaskStatus_t prev[kMax];
    static int nprev = 0;
    static configRUN_TIME_COUNTER_TYPE prev_total = 0;
    static TaskStatus_t cur[kMax];
    configRUN_TIME_COUNTER_TYPE total = 0;
    const int n = (int)uxTaskGetSystemState(cur, kMax, &total);
    const double span = (double)(total - prev_total);
    if (nprev > 0 && span > 0.0)
    {
        char line[400];
        int len = 0;
        for (int i = 0; i < n && len < (int)sizeof(line) - 40; i++)
        {
            configRUN_TIME_COUNTER_TYPE before = 0;
            for (int j = 0; j < nprev; j++)
                if (prev[j].xHandle == cur[i].xHandle) before = prev[j].ulRunTimeCounter;
            const double pct = 100.0 * (double)(cur[i].ulRunTimeCounter - before) / span;
            if (pct < 0.5) continue;
            const BaseType_t c = xTaskGetCoreID(cur[i].xHandle);
            const int core = c == tskNO_AFFINITY ? -1 : (int)c;
            len += snprintf(line + len, sizeof(line) - len, " %s@%d %.1f%%", cur[i].pcTaskName, core, pct);
        }
        ESP_LOGI(TAG, "[CPU] %s", line);
    }
    for (int i = 0; i < n; i++) prev[i] = cur[i];
    nprev = n;
    prev_total = total;
}
#endif

// ==========================================================================
// SECTION: I2S sender task
// ==========================================================================
// I2S sender task — dequeues telemetry and writes to I2S DMA.
//
// The I2S clock runs continuously at config::I2S_SAMPLE_RATE * 4 bytes/s and
// the DMA cycles its ring whether or not anything new was written; the OC's
// parser skips the zeros between frames. The sender keeps that ring full
// (i2s_tx_fill_policy.h): zeros whenever no frame is queued, written ahead
// and blocking while the ring is full, so each frame lands in the buffer the
// DMA has just released, a whole ring ahead of its read point. Writing only
// when a frame came, plus 64 B of zeros a tick, let the ring run nearly dry,
// and a frame copied in at the DMA's read point went out as zeros: the
// Beetle's ~0.9 lost IMU batches a second at 7680 Hz (2026-10-12).
static void i2sSenderTask(void *)
{
    I2STxMessage msg = {};
    I2sTxFillPolicy fill(i2s_stream.txRingUs());
    // A blocking write waits for the DMA to release one buffer; waiting out a
    // whole ring means the DMA has stopped.
    const uint32_t idle_timeout_ms = fill.ringUs() / 1000u + 2u;
    for (;;)
    {
        // Phase 4 Layer 3: while an OTA image is streaming the link is flipped
        // to slave RX — stop driving TX entirely.  fc_i2s_mutex serializes the
        // actual channel access vs the flip/revert (double-checked under lock).
        if (fc_ota_data_mode)
        {
            fill.reset();   // the revert brings up a new channel and ring
            delay_ms(5);
            continue;
        }
        const I2sTxFillPolicy::Step step =
            fill.next(uxQueueMessagesWaiting(i2s_tx_queue) > 0, time_us());
        if (step == I2sTxFillPolicy::Step::Backoff)
        {
            // #1122: no channel until fcServiceI2sTxRecovery() restores it.
            // One attempt a tick, as the old 1 ms queue wait paced it.
            delay_ms(1);
            fill.retry();
            continue;
        }
        if (fc_i2s_mutex) xSemaphoreTake(fc_i2s_mutex, portMAX_DELAY);
        if (fc_ota_data_mode)
        {
            if (fc_i2s_mutex) xSemaphoreGive(fc_i2s_mutex);
            continue;
        }
        esp_err_t err = ESP_OK;
        switch (step)
        {
            case I2sTxFillPolicy::Step::Refill:
                err = i2s_stream.topUpTxRing();
                break;
            case I2sTxFillPolicy::Step::SendFrame:
                if (xQueueReceive(i2s_tx_queue, &msg, 0) == pdTRUE)
                {
                    err = i2sSendWithStats(msg.type, msg.payload, msg.len);
                    if (msg.type == SNAPSHOT_MSG) i2s_snap_written.fetch_add(1);   // #1760
                }
                break;
            case I2sTxFillPolicy::Step::IdleFill:
            default:
                err = i2s_stream.writeIdleFill(I2sTxFillPolicy::IDLE_FILL_BYTES, idle_timeout_ms);
                break;
        }
        fill.wrote(err != ESP_ERR_INVALID_STATE, time_us());   // INVALID_STATE: no channel
        if (fc_i2s_mutex) xSemaphoreGive(fc_i2s_mutex);
    }
}

// The pad average (see "Pad calibration"): the receiver's fixes on the pad, the
// raw-GNSS filter's pad survey's reference.  Ellipsoidal; false before a fix.
static bool padAverageLla(double lla[3], float* scatter_m, uint32_t* span_ms);

// ==========================================================================
// SECTION: Raw-GNSS shadow filter (#1600)
// ==========================================================================
// The tightly coupled GNSS/INS filter (TR_RawGnssEKF), run as a SHADOW beside
// the flight filter: it gets the flight filter's own IMU input, tick by tick,
// and the receiver's raw epochs and broadcast ephemerides, and its state
// goes to the log at 10 Hz (RAW_GNSS_EKF_MSG).  Nothing it computes reaches
// the flight filter, the state machine or a deployment.
//
// It runs on core 0, in a task below the sensors and the I2S sender.  The
// flight loop on core 1 is the bottleneck already (instruction-fetch bound at
// ~340 passes a second on the Beetle, against a 1 kHz design), and core 0 is
// mostly idle.  The flight loop only copies each EKF tick's IMU input into a
// lock-free ring and, once a second, the flight filter's state into a seqlock
// (ShadowLink.h); neither can make it wait.  The GNSS poll task hands over the
// raw epochs, each already placed on the MCU clock by the driver's
// GnssTimeSync, and the ephemerides, through queues.
//
// The filter object (~40 kB: covariance, ephemeris store, satellite cache,
// measurement buffers) goes in PSRAM where there is some.  The filter steps at
// 25 Hz on the mean of the flight filter's ticks (RawGnssShadow min_step_s).
// Every 5 s the task prints what it costs and how far it sits from the
// flight filter.
//
// What it costs (Beetle FC, -O2, QIO flash and a 32 KB instruction cache,
// IMU at 7,680 Hz, indoors with 9 satellites, 2026-10-13): 7.5 % of core 0,
// and the flight loop 806 -> 775 passes/s (EKF tick 785 -> 848 us) for the
// code the two cores now share the cache and flash bus for.  At IDF's DIO and
// 16 KB defaults the same filter could not keep up on core 0 (19 % idle) and
// took 12 % off a 313/s loop.
#if TR_RAW_GNSS_SHADOW
static gnss_raw::ShadowLink raw_shadow_link;
static gnss_raw::RawGnssShadow* raw_shadow = nullptr;
static uint32_t raw_shadow_seed_ms = 0;
// #1626: its epochs are built in a GNSS task of their own, below the filter's
// (rawGnssMeasTask). Its stage and the built epochs (~6 kB each) are in PSRAM
// beside the filter; the handoff's indices here, in internal RAM.
static gnss_raw::RawGnssMeasStage* raw_meas = nullptr;
static gnss_raw::TimedRawEpoch* raw_meas_epoch = nullptr;   // the GNSS task's copy of each epoch (~2 kB), PSRAM
static gnss_raw::SpscSlots<gnss_raw::BuiltEpoch, 2> raw_built;
static TaskHandle_t raw_meas_task = nullptr;
#if TR_RAW_NAV_P4
// The mosaic-only image (and the V10's gnss-sdr-dev image, and the PX1105R
// image): the raw-GNSS filter is its one navigation filter, so
// whether it started is the boot's to say aloud (setup_fc), not only its log.
static bool raw_nav_started = false;
#if TR_RAW_NAV_MOSAIC || TR_RAW_NAV_PX1105R
// The Dopplers in pairs set on the driver (startRawShadow, rawPairsStart):
// the console asks for their counts only then
static bool raw_pairs_on = false;
#if TR_RAW_MULTIBAND
// The bands combined on the driver (startRawShadow, rawMbStart): likewise
static bool raw_mb_on = false;
#endif
// The ionosphere the GNSS task builds with, chosen by one rule from both of
// its sources (raw_iono_rule.h): the set a pad calibration brought (NVS, core
// 1's raw_shadow_link.iono) and the receiver's own GPSIon. The filter's task
// takes the chosen set from raw_iono_chosen, so the pad context names the one
// in use. (The PX1105R image's the same: the app's set and its receiver's
// own, decoded from the GPS subframes.)
static RawIonoRule::State raw_iono;
static gnss_raw::SeqLock<gnss_raw::ShadowIono> raw_iono_chosen;
#endif
#if TR_RAW_NAV_SDR && !TR_RAW_NAV_AUTO
// The gnss-sdr-dev image's, by the same rule: the app's set (NVS) and the
// board's own (its 4001 sub-type 4: decoded from GPS LNAV, or the header of
// the navigation file loaded into it), as the mosaic's GPSIon. (The one
// image has them from the block above.)
static RawIonoRule::State raw_iono;
static gnss_raw::SeqLock<gnss_raw::ShadowIono> raw_iono_chosen;
#endif
// The antenna's offset in the filter's frame (antenna_cfg turned by the
// mounting): written on the flight loop's core when the setting or the
// mounting changes, taken by the filter's task (RawGnssShadow::setAntenna,
// which waits for the ground).
static gnss_raw::SeqLock<gnss_raw::AntennaOffset> raw_antenna;
static void rawAntennaPublish()
{
    raw_antenna.write(gnss_raw::antennaOffsetInBody(antenna_cfg, b2r_active_R));
}
// The offset the filter has on (its config's lever_on and lever_b_m): written
// by the filter's task whenever that changes -- setAntenna takes one on the
// ground at once, in flight at the first ground tick -- for the pad
// context's PCX_ANT, which logs the offset the filter flew with and whether
// that was the setting.
static gnss_raw::SeqLock<gnss_raw::AntennaOffset> raw_antenna_applied;
static void rawAntennaAppliedPublish(const gnss_raw::RawGnssShadow& sh, gnss_raw::AntennaOffset& last, bool& sent)
{
    const gnss_raw::RawGnssEKFParams& e = sh.config().ekf;
    gnss_raw::AntennaOffset now;
    now.known = e.lever_on;
    for (int i = 0; i < 3; ++i)
        now.b_m[i] = e.lever_on ? e.lever_b_m[i] : 0.0;
    if (sent && now.known == last.known && now.b_m[0] == last.b_m[0] && now.b_m[1] == last.b_m[1] &&
        now.b_m[2] == last.b_m[2])
        return;
    raw_antenna_applied.write(now);
    last = now;
    sent = true;
}
// The offset the filter has on, into `on` (unknown if it never started), and
// whether that is `ant` (within a micrometer): known offsets only, read on
// the flight loop's core
static bool rawAntennaFlown(const gnss_raw::AntennaOffset& ant, gnss_raw::AntennaOffset& on)
{
    uint32_t seq = 0;
    if (!raw_nav_started || !raw_antenna_applied.read(on, seq))
        on = gnss_raw::AntennaOffset{};
    if (!ant.known || !on.known)
        return false;
    for (int i = 0; i < 3; ++i)
        if (std::fabs(on.b_m[i] - ant.b_m[i]) > 1e-6)
            return false;
    return true;
}
#if TR_RAW_NAV_MOSAIC
// The GNSS task's navigation blocks (raw_nav_drain.h): held until an epoch
// names the receiver's week, and how many SbfNav would not decode.
static RawNavDrain::State raw_nav_drain;
// READY or PRELAUNCH, set by the loop each pass: where the GNSS task may ask
// the receiver for its navigation blocks again (raw_nav_policy.h)
static volatile bool raw_nav_on_pad = false;
#endif
// A degraded start (nav_start_policy.h, #1762 on every raw receiver), set by
// the loop each pass: while it stands the GNSS task hands the filter none of
// the receiver's epochs (the filter's 0 N 0 E is no place to build them at),
// and counts them
static volatile bool raw_gnss_held = false;
static uint32_t raw_gnss_held_n = 0;
#if TR_RAW_NAV_SDR
// when the sensors started (setup_fc), for the boot's verdict on the board
static uint32_t sdr_sensors_started_ms = 0;
#endif
// In flight: the restarts of a filter that stopped (at most
// RawNavPolicy::kMaxRestarts a flight), and a reboot's restore waiting for
// the barometer to give its start height
static uint8_t raw_nav_restarts = 0;
static RawNavPolicy::RestoreHold raw_restore_hold;
// The transonic lockout's own inputs (RawNavPolicy::machLockout): a restore
// whose snapshot was over its speed, and when; the last pass the filter read
// healthy (or had not yet run)
static bool raw_restore_at_speed = false;
static uint32_t raw_restore_ms = 0;
static uint32_t raw_nav_healthy_ms = 0;
// The flight task (app_main), for its stack headroom on the 5-s console line
static TaskHandle_t volatile raw_flight_task = nullptr;
#endif

static int64_t rawShadowClock() { return esp_timer_get_time(); }

// Core 1, every flight-filter tick: exactly the input GpsInsEKF::update got,
// and the flight's phase (in flight, landed, the apogee call).
static inline void rawShadowPushImu(const EkfIMUData& imu, bool level, bool in_flight, bool sim,
                                    bool landed, bool apogee)
{
    static constexpr float kDeg2Rad = (float)(M_PI / 180.0);   // the flight filter's gyro input is deg/s
    gnss_raw::ShadowImu s;
    s.time_us = imu.time_us;
    s.acc[0] = (float)imu.acc_x;
    s.acc[1] = (float)imu.acc_y;
    s.acc[2] = (float)imu.acc_z;
    s.gyro[0] = (float)imu.gyro_x * kDeg2Rad;
    s.gyro[1] = (float)imu.gyro_y * kDeg2Rad;
    s.gyro[2] = (float)imu.gyro_z * kDeg2Rad;
    s.flags = (uint8_t)((level ? gnss_raw::kShadowLevel : 0) | (in_flight ? gnss_raw::kShadowInFlight : 0)
                        | (sim ? gnss_raw::kShadowSim : 0) | (landed ? gnss_raw::kShadowLanded : 0)
                        | (apogee ? gnss_raw::kShadowApogee : 0));
#if TR_RAW_NAV_P4 && !(defined(TR_BENCH_RAW_CAP_PAD) && TR_BENCH_RAW_CAP_PAD)
    // the satellite cap's governor holds the floor from PRELAUNCH (CapGovernor.h):
    // the epochs built for the launch's first jobs are the floor's
    if (rocket_state == PRELAUNCH) s.flags |= gnss_raw::kShadowPrelaunch;
#endif
    raw_shadow_link.imu.push(s);   // a full ring drops the tick and counts it
#if TR_RAW_NAV_MOSAIC && TR_RAW_MULTIBAND
    // the roll rate about the nose, for the bands' combination's check on its
    // own wind-up (the driver's noteRollRate; ignored until it is set up)
    sensor_collector.noteGNSSRollRate(s.gyro[0]);
#endif
#if TR_RAW_GNSS_PRIMARY
    // and the navigation state the loop reads, brought forward through it
    // from the raw filter's last (#1626 K2, raw_nav_adapter.h)
    ekf.noteImu(s);
#endif
}

// Core 1, once a second: the flight filter's state, to start from and, on the
// pad, to take the attitude from.
static inline void rawShadowPublishSeed(uint32_t time_us, bool on_pad)
{
    const uint32_t now_ms = millis();
    if (raw_shadow_seed_ms != 0 && now_ms - raw_shadow_seed_ms < 1000) return;
    raw_shadow_seed_ms = (now_ms == 0) ? 1 : now_ms;
    gnss_raw::ShadowSeed s = {};
#if TR_RAW_GNSS_PRIMARY
    // The navigation filter: where and how it starts (or the flight it
    // restores), its north and the field's size (raw_nav_adapter.h)
    ekf.startSeed(s);
#else
    double pos[3];
    float vel[3], q[4], wb[3];
    ekf.getPosEst(pos);
    ekf.getVelEst(vel);
    ekf.getQuaternion(q);
    ekf.getRotRateBias(wb);
    for (int i = 0; i < 3; i++)
    {
        s.lla[i] = pos[i];
        s.vel_ned[i] = vel[i];
        s.gyro_bias[i] = wb[i];
    }
    for (int i = 0; i < 4; i++) s.quat[i] = q[i];
    // The flight filter's altitude is the receiver's, above the geoid; this
    // filter's is above the ellipsoid (#1600 phase 5)
    float sep = 0.0f;
    if (sensor_collector.getGNSSGeoidSeparation(sep)) s.lla[2] += sep;
#endif
    s.time_us = time_us;
    s.on_pad = on_pad ? 1 : 0;
    // the pad survey's reference, once the pad average has 10 s of fixes
    uint32_t span_ms = 0;
    s.pad_valid = (padAverageLla(s.pad_lla, &s.pad_sigma_m, &span_ms) && span_ms >= 10000) ? 1 : 0;
    raw_shadow_link.seed.write(s);
}

// The broadcast ionosphere a pad calibration brought, or NVS kept (#1600 phase 5).
static void rawShadowSetIono(const PadCalConfigData& cfg)
{
    gnss_raw::ShadowIono io;
    memcpy(io.raw, cfg.iono, sizeof(io.raw));
    io.gps_day = cfg.iono_gps_day;
    raw_shadow_link.iono.write(io);
}


static const char* ionoName(uint8_t src)
{
    switch (src)
    {
        case PAD_IONO_BROADCAST: return "broadcast";
        case PAD_IONO_PAD: return "pad survey";
        default: return "none";
    }
}

#if TR_RAW_NAV_MOSAIC || TR_RAW_NAV_SDR || TR_RAW_NAV_PX1105R
// The GNSS task's ionosphere on the mosaic-only, gnss-sdr-dev and PX1105R
// images: one rule for both sources (raw_iono_rule.h), applied only when it
// changes.
static void rawIonoOffer(const gnss_raw::ShadowIono& io, bool from_rx, gnss_raw::RawGnssMeasStage& st)
{
#if TR_RAW_NAV_RIG_REPLAY
    // The rig replay: the rig's sky is a recorded day's, so its broadcast
    // ionosphere wins over the app's whatever their days, and no set from
    // another day is taken. Before the replay starts (the end of setup) the
    // sky's day is not known: the NVS set this task reads first, and a
    // GPSIon the receiver kept from the real sky, are dropped, not taken
    const uint16_t sky_day = sensor_collector.replaySkyGpsDay();
    if (sky_day == 0 || !RawIonoRule::offerRigReplay(raw_iono, io.raw, io.gps_day, from_rx, sky_day))
        return;
#else
    if (!RawIonoRule::offer(raw_iono, io.raw, io.gps_day, from_rx)) return;
#endif
    st.setIono(io);
    raw_iono_chosen.write(io);
}
#endif

// Core 0, priority 0 -- below the filter's task, so it runs only while that
// one sleeps (#1626): each raw epoch the receiver sends, built into the
// measurements the filter fuses (RawGnssMeasStage) at the filter's published
// position. The build is two-thirds of an epoch's cost (~2 ms a satellite on
// the Beetle); here it never holds up a filter step, and the filter fuses the
// built epoch a slice a step. The ephemerides it decodes go on to the
// filter's task for the pad context; the satellites that task finds jumped
// come back here, for the epochs after.
static void rawGnssMeasTask(void*)
{
    gnss_raw::RawGnssMeasStage& st = *raw_meas;
    st.setClock(&rawShadowClock);
    // ~2 kB (48 satellites' code, Doppler and carrier phase): off the stack,
    // and in PSRAM beside the stage (startRawShadow), not internal RAM
    gnss_raw::TimedRawEpoch& epoch = *raw_meas_epoch;
    uint32_t iono_seq = 0;
#if TR_RAW_NAV_MOSAIC
    RawNavPolicy::PadResend pad_resend;
#endif
    for (;;)
    {
        gnss_raw::ShadowIono io;
        uint32_t seq = 0;
#if TR_RAW_NAV_MOSAIC || TR_RAW_NAV_SDR || TR_RAW_NAV_PX1105R
        if (raw_shadow_link.iono.read(io, seq) && seq != iono_seq)
        {
            iono_seq = seq;
            rawIonoOffer(io, false, st);   // the app's, from a pad calibration or NVS
        }
        {
            // the receiver's: the mosaic's GPSIon, the gnss-sdr-dev board's
            // 4001 sub-type 4 (RTCM has no message for it)
            gnss_raw::ShadowIono rx;
            if (sensor_collector.getGNSSBroadcastIono(rx.raw, rx.gps_day)) rawIonoOffer(rx, true, st);
        }
#else
        if (raw_shadow_link.iono.read(io, seq) && seq != iono_seq)
        {
            iono_seq = seq;
            st.setIono(io);
        }
#endif
        gnss_raw::ShadowRelock rl;
        while (raw_shadow_link.relock.pop(rl)) st.markRelock(rl.sys, rl.prn, rl.tow_s);
        bool seen = false;
        // Each receiver's ephemerides its own way (the one image: the
        // receiver this boot flies on's, RAW_NAV_WHEN)
#if TR_RAW_NAV_MOSAIC
        // The mosaic-G5's navigation blocks (GPSNav, GALNav I/NAV, BDSNav MEO
        // and IGSO), decoded here into the stage's store -- none until an
        // epoch has named the receiver's week, so the stage can tell a stored
        // copy weeks old from today's (raw_nav_drain.h). None goes on to the
        // filter's task: the pad context carries no ephemeris on this image,
        // and the flight log's 0x95 holds the blocks themselves.
        RAW_NAV_WHEN(RAW_IS_MOSAIC)
        {
            if (RawNavDrain::drain(
                    raw_nav_drain,
                    [](uint8_t* b, size_t cap, size_t& n) { return sensor_collector.getGNSSEphemeris(b, cap, n); },
                    [&st](const gps_eph_t& e) { (void)st.addEphemeris(e); }))
                seen = true;
        }
#endif
#if TR_RAW_NAV_PX1105R
        // The PX1105R's ephemerides, decoded by its driver from the GPS,
        // Galileo and BeiDou subframes with their own week (SkyTraqNav.h):
        // into the stage's store as they come. Nothing to hold for a week, and
        // nothing to ask for again (the subframes repeat every 30 s). None
        // goes on to the filter's task, as on the mosaic-only image: the
        // flight log's 0x95 holds the subframes themselves.
        RAW_NAV_WHEN(RAW_IS_PX)
        {
            gps_eph_t e;
            while (sensor_collector.getGNSSEphemerisDecoded(e))
            {
                (void)st.addEphemeris(e);
                seen = true;
            }
        }
#endif
#if !(TR_RAW_NAV_MOSAIC || TR_RAW_NAV_PX1105R) || TR_RAW_NAV_AUTO
        // The gnss-sdr-dev board's, RTCM3
        RAW_NAV_WHEN(RAW_IS_SDR)
        {
            gnss_raw::ShadowEphFrame ef;
            size_t len = 0;
            while (sensor_collector.getGNSSEphemeris(ef.data, sizeof(ef.data), len))
            {
                ef.len = (uint16_t)len;
                st.onEphemeris(ef.data, len);
                raw_shadow_link.eph.push(ef);     // a full ring drops it (and counts it): the pad context misses one
                seen = true;
            }
        }
#endif
        while (sensor_collector.getGNSSRawEpoch(epoch))
        {
            seen = true;
            if (raw_gnss_held)
            {
                raw_gnss_held_n++;   // a degraded start stands (#1762): none to the filter
                continue;
            }
#if TR_RAW_NAV_MOSAIC
            if (RAW_NAV_AND(RAW_IS_MOSAIC) RawNavDrain::noteWeek(raw_nav_drain, epoch.gps_week))
            {
                // The blocks waited for this week; any the full queue dropped
                // meanwhile are asked for again, now that they can be checked
                TR_GNSSReceiverMosaicSerial::RawStats rs;
                (void)sensor_collector_hw.getGNSSRawStats(rs);
                const uint32_t dropped = rs.nav_dropped[0] + rs.nav_dropped[1] + rs.nav_dropped[2];
                ESP_LOGI(TAG, "[RAWGNSS] the receiver's week %u: its navigation blocks are filed from here%s",
                         (unsigned)epoch.gps_week, dropped > 0 ? "; those the queue dropped asked for again" : "");
                if (dropped > 0) sensor_collector_hw.requestGNSSNavResend();
            }
#endif
            gnss_raw::BuiltEpoch* slot = raw_built.claim();
            if (slot == nullptr)
            {
                st.skip(epoch);               // the filter's task has not taken the two before
                continue;
            }
            gnss_raw::ShadowNav nav = {};
            uint32_t nseq = 0;
            if (!raw_shadow_link.nav.read(nav, nseq)) nav.running = 0;
            if (st.offer(epoch, nav, *slot)) raw_built.publish();
        }
        if (seen) raw_shadow_link.meas.write(st.stats());
#if TR_RAW_NAV_MOSAIC
        // On the pad, a satellite tracked with no ephemeris asks the receiver
        // for its navigation blocks again, at most every 30 s: one the queue
        // dropped, or refused before the week was known, comes back before
        // launch (raw_nav_policy.h). In flight only the launch's ask.
        if (RAW_NAV_AND(RAW_IS_MOSAIC)
            RawNavPolicy::padResendDue(pad_resend, millis(), raw_nav_on_pad, st.stats().tracked_no_eph))
        {
            sensor_collector_hw.requestGNSSNavResend();
            ESP_LOGI(TAG, "[RAWGNSS] on the pad, %d tracked without an ephemeris: the receiver's navigation "
                          "blocks asked for again (%lu so far)",
                     (int)st.stats().tracked_no_eph, (unsigned long)pad_resend.sent);
        }
#endif
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

#if TR_RAW_NAV_P4 && (defined(TR_BENCH_PANIC_FILTER_AT_S) || defined(TR_BENCH_RAW_STOP_AT_S))
// Bench (P3, G8; refused on any image but the mosaic-only one, never flown):
// N s after the filter is first seen running in flight -- a launch, a sim's,
// or a restored flight's -- the filter's task aborts, on every boot
// (TR_BENCH_PANIC_FILTER_AT_S: over a restored sim flight, the crash loop the
// third boot ends), or stops the filter, once a flight
// (TR_BENCH_RAW_STOP_AT_S: the loop holds its last good state and restarts it
// from there). Back on the ground both count again.
static void rawBenchFilterHooks(gnss_raw::RawGnssShadow& sh)
{
#ifdef TR_BENCH_PANIC_FILTER_AT_S
    static_assert(TR_BENCH_PANIC_FILTER_AT_S >= 0 && TR_BENCH_PANIC_FILTER_AT_S <= 3600,
                  "TR_BENCH_PANIC_FILTER_AT_S is 0-3600 s");
#endif
#ifdef TR_BENCH_RAW_STOP_AT_S
    static_assert(TR_BENCH_RAW_STOP_AT_S >= 0 && TR_BENCH_RAW_STOP_AT_S <= 3600, "TR_BENCH_RAW_STOP_AT_S is 0-3600 s");
#endif
    static int64_t flight_t0 = 0;   // when it was first seen running in flight (0: not yet)
    [[maybe_unused]] static bool stopped = false;   // TR_BENCH_RAW_STOP_AT_S's
    gnss_raw::ShadowNav nv;
    sh.navState(nv);
    if (nv.running && !nv.in_flight)
    {
        flight_t0 = 0;
        stopped   = false;
        return;
    }
    const int64_t now = esp_timer_get_time();
    if (nv.running && flight_t0 == 0) flight_t0 = now;
    if (flight_t0 == 0) return;
    const int64_t in_flight_us = now - flight_t0;
#ifdef TR_BENCH_PANIC_FILTER_AT_S
    if (in_flight_us >= (int64_t)(TR_BENCH_PANIC_FILTER_AT_S) * 1000000)
    {
        ESP_LOGE(TAG, "[RAWGNSS] BENCH: the filter's task aborts ON PURPOSE, %d s into the flight "
                      "(TR_BENCH_PANIC_FILTER_AT_S)",
                 (int)(TR_BENCH_PANIC_FILTER_AT_S));
        abort();
    }
#endif
#ifdef TR_BENCH_RAW_STOP_AT_S
    if (!stopped && nv.running && in_flight_us >= (int64_t)(TR_BENCH_RAW_STOP_AT_S) * 1000000)
    {
        stopped = true;
        ESP_LOGW(TAG, "[RAWGNSS] BENCH: the filter stopped ON PURPOSE, %d s into the flight "
                      "(TR_BENCH_RAW_STOP_AT_S): the loop holds its last state and restarts it",
                 (int)(TR_BENCH_RAW_STOP_AT_S));
        sh.reset();
    }
#endif
}
#endif

#if TR_RAW_NAV_MOSAIC || TR_RAW_NAV_PX1105R
// The Dopplers in pairs (the profile's rr_pair_avg, set): the driver set to
// average them (MosaicRawEpoch.h). False where it cannot -- the profile's
// grid not two of the receiver's epochs, or the driver without its raw
// outputs or the memory -- and the pairs stay off. A frame of its own, while
// startRawShadow calls it with them on.
static __attribute__((noinline)) bool rawPairsStart(const gnss_raw::GnssReceiverProfile& rx)
{
    if (!gnss_raw::dopplerPairsFit(rx))
    {
        ESP_LOGW(TAG, "[RAWGNSS] Dopplers in pairs need a fused grid of two receiver epochs (%.0f ms, %.0f ms "
                      "epochs): off", rx.fuse_epoch_period_s * 1000.0, rx.raw_epoch_period_s * 1000.0);
        return false;
    }
    mosaic::MosaicDopplerPairConfig pc;
    pc.dt_ms = (uint32_t)llround(rx.raw_epoch_period_s * 1000.0);
    for (int k = 0; k < GNSS_SYS_COUNT; ++k)
    {
        pc.cn0_min[k] = rx.sig[k].cn0_min_rr;
        pc.cn0_min_l5[k] = rx.sig_l5[k].cn0_min_rr;
    }
    pc.max_diff_mps = rx.rr_pair_max_diff_mps;
    if (!sensor_collector.setGNSSRawDopplerPairing(pc))
    {
        ESP_LOGW(TAG, "[RAWGNSS] Dopplers in pairs: the driver could not (no raw outputs or memory): off");
        return false;
    }
    return true;
}

// The Dopplers in pairs (the profile's rr_pair_avg; never called with them
// off) on the [RAWGNSS] console: the epochs in pairs and as they came, each
// Doppler averaged, left at its epoch's instant or dropped, and what the GNSS
// poll task spent on them (counts and times since they were turned on). A
// frame of its own, while the console calls it, not the filter task's every
// pass.
#if TR_RAW_MULTIBAND
// Each satellite's other bands with its L1 band's Doppler (config.h
// TR_RAW_MULTIBAND; MosaicMultiband.h mosaicMbFlight, which tools/raw_replay's
// --receiver mosaic replays): the driver set to combine them, each anchor's
// floor the profile's Doppler floor and the antenna's wind-up the flight
// safeguards' (cfg.windup_k). False where the driver cannot (no raw outputs or
// memory), and every row stays the L1 band's. Its config static, off the
// task's stack.
static __attribute__((noinline)) bool rawMbStart(const gnss_raw::GnssReceiverProfile& rx, double windup_k)
{
    static mosaic::MosaicMultibandConfig mb;
    float floors[GNSS_SYS_COUNT];
    for (int k = 0; k < GNSS_SYS_COUNT; ++k)
        floors[k] = rx.sig[k].cn0_min_rr;
    mosaic::mosaicMbFlight(mb, floors, rx.rr_white_a, rx.rr_white_b);
    if (!sensor_collector.setGNSSRawMultiband(mb, (float)(windup_k > 0.0 ? windup_k : 0.99)))
    {
        ESP_LOGW(TAG, "[RAWGNSS] bands combined: the driver could not (no raw outputs or memory): the L1 band's "
                      "Dopplers alone");
        return false;
    }
    return true;
}

// The bands combined (TR_RAW_MULTIBAND) on the [RAWGNSS] console: combinations
// run and what each became, the anchors voted out and the drift guard's drops,
// the gyro's wind-up given, and what the GNSS poll task spent. A frame of its
// own, as rawPairsConsole.
static __attribute__((noinline)) void rawMbConsole()
{
    TR_GNSSReceiverMosaicSerial::RawMbStats ms;
    if (!sensor_collector_hw.getGNSSRawMbStats(ms)) return;
    const mosaic::MosaicMultibandStats& m = ms.mb;
    ESP_LOGI(TAG, "[RAWGNSS] bands combined: %lu epochs (anchor-only: %lu few wind-up values, %lu the screen's "
                  "majority, %lu the gyro's check, %lu a common offset) | anchors %lu combined of %lu | voted "
                  "out %lu, the drift guard's drops %lu (%lu trips) | gyro's wind-up %lu given, %lu stale | poll task "
                  "%.0f us mean, %lu max (%lu)",
             (unsigned long)m.epochs, (unsigned long)m.epochs_few_w, (unsigned long)m.epochs_screen,
             (unsigned long)m.epochs_xcheck, (unsigned long)m.epochs_common, (unsigned long)m.sats_combined,
             (unsigned long)m.sats, (unsigned long)m.voted, (unsigned long)m.guard_rows,
             (unsigned long)m.guard_trips, (unsigned long)ms.gyro_given, (unsigned long)ms.gyro_stale,
             ms.runs ? (double)ms.us_sum / (double)ms.runs : 0.0, (unsigned long)ms.us_max, (unsigned long)ms.runs);
}
#endif

static __attribute__((noinline)) void rawPairsConsole()
{
#if TR_RAW_NAV_MOSAIC
    TR_GNSSReceiverMosaicSerial::RawPairStats ps;
#else
    TR_GNSSReceiverPX1105RSerial::RawPairStats ps;   // the PX1105R's driver pairs them by the mosaic's rule
#endif
    if (!sensor_collector_hw.getGNSSRawPairStats(ps)) return;
    const mosaic::MosaicDopplerPairStats& pp = ps.pair;
    const uint32_t as_came = pp.epochs_no_prev + pp.epochs_jump + pp.epochs_few;
    ESP_LOGI(TAG, "[RAWGNSS] Doppler pairs: %lu of %lu averaged (largest difference %.2f m/s) | epochs: %lu in pairs, "
                  "%lu as they came (%lu with none before, %lu at a clock jump, %lu with few pairs; %lu Dopplers at "
                  "their own instant) | dropped from epochs in pairs: %lu no mate, %lu C/N0, %lu relock, %lu too far "
                  "apart | poll task: off-grid read %.0f us mean, %lu max (%lu); grid adapt %.0f us mean, %lu max; "
                  "averaging %lu us max; stack free %lu B",
             (unsigned long)pp.pairs, (unsigned long)pp.dopplers, (double)pp.diff_max_mps,
             (unsigned long)(pp.epochs - as_came), (unsigned long)as_came, (unsigned long)pp.epochs_no_prev,
             (unsigned long)pp.epochs_jump, (unsigned long)pp.epochs_few, (unsigned long)pp.alone_epoch,
             (unsigned long)pp.alone_mate, (unsigned long)pp.alone_cn0, (unsigned long)pp.alone_lock,
             (unsigned long)pp.alone_diff, ps.reads ? (double)ps.read_us_sum / (double)ps.reads : 0.0,
             (unsigned long)ps.read_us_max, (unsigned long)ps.reads,
             ps.adapts ? (double)ps.adapt_us_sum / (double)ps.adapts : 0.0, (unsigned long)ps.adapt_us_max,
             (unsigned long)ps.avg_us_max, (unsigned long)sensor_collector_hw.gnssPollStackFree());
}
#endif

// Core 0: the shadow filter's task.
static void rawShadowTask(void*)
{
#if TR_HEADING_FIT_BENCH
    // Bench (-DTR_HEADING_FIT_BENCH=1): what the heading fit costs this core,
    // timed once before the filter runs -- the fit's step, an epoch's Doppler
    // velocity by satellites, the fit by epochs (HeadingFitBench.h). A few
    // seconds of it; it yields after each line (the full-grid reference holds
    // the core up to a second a line) so this core's idle task keeps its
    // watchdog fed. Its 19 kB of working storage is lent from PSRAM, where
    // the shadow's own fit lives, and given back: kept in internal RAM it
    // left the flight task no room to start (rig r17).
    {
        void* fit_mem = heap_caps_malloc(sizeof(gnss_raw::HeadingFit), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        void* meas_mem = heap_caps_malloc(sizeof(gnss_raw::RawMeas) * gnss_raw::RawEpoch::kMaxObs,
                                          MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (fit_mem != nullptr && meas_mem != nullptr)
        {
            gnss_raw::HeadingFit* fit = new (fit_mem) gnss_raw::HeadingFit();
            gnss_raw::bench::run(*fit, static_cast<gnss_raw::RawMeas*>(meas_mem),
                                 []() -> int64_t { return esp_timer_get_time(); },
                                 [](const char* line) {
                                     ESP_LOGI(TAG, "[RAWGNSS] %s", line);
                                     vTaskDelay(1);
                                 },
                                 20, 1.0);
            fit->~HeadingFit();
        }
        else
        {
            ESP_LOGE(TAG, "[RAWGNSS] heading fit bench: no PSRAM for its storage -- not run");
        }
        heap_caps_free(fit_mem);
        heap_caps_free(meas_mem);
    }
#endif
    gnss_raw::RawGnssShadow& sh = *raw_shadow;
    sh.setClock(&rawShadowClock);
    uint32_t seed_seq = 0, iono_seq = 0, meas_seq = 0;
    gnss_raw::ShadowSeed seed = {};
    bool have_seed = false;
    int64_t win_t0 = esp_timer_get_time();
    int64_t pad_t0 = win_t0;
    int64_t pcx_t0 = win_t0;   // the last pad-context record written
    int64_t busy_us = 0;
    uint32_t imu0 = 0, steps0 = 0, recs = 0, rec_drops = 0;
    int flag_prints = 0;
    uint64_t step_sum0 = 0;
    uint32_t nav_step_n = 0;
    uint32_t unset_launches = 0;   // #1590: launches with no magnetometer heading, said so
    uint32_t gate_apogee = 0;      // act's full gates opened at the apogee call, said so
    uint32_t boost_dropped = 0;    // boost epochs the boost screen dropped, said so
    uint32_t vert_dropped = 0;     // epochs the vertical check dropped, said so
    uint32_t vert_latched = 0;     //   and after a drop, not yet back within vert_release_mps, said so
    uint32_t act_launches = 0;     // act's launch priors, said so
#if TR_RAW_NAV_P4
    uint32_t ant_seq = 0;          // the antenna offset last taken (raw_antenna)
    gnss_raw::AntennaOffset ant_on;   // the offset the filter has on, last written (raw_antenna_applied)
    bool ant_on_sent = false;
#endif
    for (;;)
    {
        const int64_t a0 = esp_timer_get_time();
        gnss_raw::ShadowSeed s;
        uint32_t seq = 0;
        if (raw_shadow_link.seed.read(s, seq) && seq != seed_seq)
        {
            seed_seq = seq;
            seed = s;
            have_seed = true;
            sh.onSeed(s);
        }
        gnss_raw::ShadowIono io;
#if TR_RAW_NAV_MOSAIC || TR_RAW_NAV_SDR || TR_RAW_NAV_PX1105R
        // the set the GNSS task chose from both sources (rawIonoOffer)
        if (raw_iono_chosen.read(io, seq) && seq != iono_seq)
#else
        if (raw_shadow_link.iono.read(io, seq) && seq != iono_seq)
#endif
        {
            iono_seq = seq;
            sh.setIono(io);
        }
#if TR_RAW_NAV_P4
        // the owner's antenna offset, or the mounting it is turned by, changed:
        // taken now on the ground, else at the first ground tick
        {
            gnss_raw::AntennaOffset ant;
            if (raw_antenna.read(ant, seq) && seq != ant_seq)
            {
                ant_seq = seq;
                sh.setAntenna(ant.known, ant.b_m);
                if (ant.known)
                    ESP_LOGI(TAG, "[RAWGNSS] antenna offset %.3f, %.3f, %.3f m (body FRD)%s", ant.b_m[0], ant.b_m[1],
                             ant.b_m[2], sh.stats().antenna_pending ? " -- taken back on the ground" : "");
                else
                    ESP_LOGI(TAG, "[RAWGNSS] antenna offset unknown%s",
                             sh.stats().antenna_pending ? " -- taken back on the ground" : "");
            }
            rawAntennaAppliedPublish(sh, ant_on, ant_on_sent);   // the start's, or one just taken
        }
#endif
        // the GNSS task's side (#1626): each ephemeris it decoded, for the pad
        // context; its counts; and the epochs it built, held for their time
        gnss_raw::ShadowEphFrame ef;
        while (raw_shadow_link.eph.pop(ef)) sh.onEphemeris(ef.data, ef.len);
        gnss_raw::ShadowMeasStats ms;
        if (raw_shadow_link.meas.read(ms, seq) && seq != meas_seq)
        {
            meas_seq = seq;
            sh.onMeasStats(ms);
        }
        while (const gnss_raw::BuiltEpoch* b = raw_built.peek())
        {
            sh.onBuilt(*b);
            raw_built.release();
        }
        gnss_raw::TimedFix fix;
        while (sensor_collector.getGNSSFix(fix)) sh.onFix(fix);   // #1508: each fix against the IMU
        gnss_raw::ShadowBaro baro;
        while (raw_shadow_link.baro.pop(baro)) sh.onBaro(baro);   // applied at its next step
        gnss_raw::ShadowMag mag;
        while (raw_shadow_link.mag.pop(mag)) sh.onMag(mag);       // the navigation filter's, on the ground
        // A bounded batch: a filter that falls behind must still read its
        // seeds and epochs and say so, not spin here on a ring that refills.
        gnss_raw::ShadowImu imu;
        for (int k = 0; k < 32 && raw_shadow_link.imu.pop(imu); k++)
        {
            sh.onImu(imu, gnss_raw::RawGnssShadow::unwrap32(imu.time_us, esp_timer_get_time()));
#if TR_RAW_GNSS_PRIMARY
            // the navigation state for the flight loop (RawNavAdapter::refresh)
            // after every step, not once a batch: a batch can hold several
            // steps and the slices of an epoch between them
            if (sh.stats().step_n != nav_step_n)
            {
                nav_step_n = sh.stats().step_n;
                gnss_raw::ShadowNav nav;
                sh.navState(nav);
                raw_shadow_link.nav.write(nav);
            }
#endif
            RawGnssEkfData rec;
            if (sh.takeLog(rec))
            {
                if (enqueueI2STx(RAW_GNSS_EKF_MSG, (const uint8_t*)&rec, sizeof(rec))) recs++;
                else rec_drops++;
            }
            RawGnssAttData att;   // its attitude 1-sigma and IMU biases, same tick
            if (sh.takeAttLog(att))
            {
                if (enqueueI2STx(RAW_GNSS_ATT_MSG, (const uint8_t*)&att, sizeof(att))) recs++;
                else rec_drops++;
            }
        }
#if TR_RAW_NAV_P4
        rawAntennaAppliedPublish(sh, ant_on, ant_on_sent);   // one waiting for the ground, taken by a step
#endif
#if TR_RAW_NAV_P4 && (defined(TR_BENCH_PANIC_FILTER_AT_S) || defined(TR_BENCH_RAW_STOP_AT_S))
        rawBenchFilterHooks(sh);
#endif
        {
            // and once a pass, so the loop hears that it is waiting, or stopped
            // (and the GNSS task, building at the filter's position, either way)
            gnss_raw::ShadowNav nav;
            sh.navState(nav);
            raw_shadow_link.nav.write(nav);
        }
        // #1590: a launch whose pad fused no magnetometer heading -- none
        // calibrated, or none at all -- said at once. The heading is the
        // start's guess; act lets it go to its unset prior (any heading) and
        // arms the heading fit's hand-off until the apogee call.
        if (sh.stats().heading_unset_launches != unset_launches)
        {
            unset_launches = sh.stats().heading_unset_launches;
            if (sh.config().heading_mode == gnss_raw::RawGnssShadow::kHeadingAct)
                ESP_LOGE(TAG, "[RAWGNSS] *** LAUNCH WITH NO MAGNETOMETER HEADING: the heading is the start's guess "
                              "(its own 1-sigma %.0f deg); act lets it go to %.0f deg and %s ***",
                         (double)sh.stats().heading_launch_sigma_deg, sh.config().heading_pad_sigma_unset_deg,
                         sh.config().heading_handoff_unset_deg < 0.0
                             ? "hands no heading over"
                             : "hands the heading fit's over until the apogee call");
            else
                ESP_LOGW(TAG, "[RAWGNSS] launch with no magnetometer heading: the heading is the start's guess, "
                              "1-sigma %.0f deg", (double)sh.stats().heading_launch_sigma_deg);
        }
        // act's launch prior: the magnetometer's heading's, or the fallback, once a flight
        if (sh.stats().heading_act_launches != act_launches)
        {
            act_launches = sh.stats().heading_act_launches;
            const gnss_raw::RawGnssShadow::Stats& hs = sh.stats();
            if (hs.heading_launch_mag)
                ESP_LOGI(TAG, "[RAWGNSS] act: launch heading 1-sigma %.0f deg, the magnetometer's (its last heading "
                              "%.2f s before the launch edge)",
                         (double)hs.heading_launch_prior_deg, (double)hs.heading_launch_mag_age_s);
            else if (hs.heading_launch_mag_age_s >= 0.0f)
                ESP_LOGW(TAG, "[RAWGNSS] act: launch heading 1-sigma %.0f deg, the fallback: the magnetometer's last "
                              "heading was %.1f s before the launch edge (more than %.0f s)",
                         (double)hs.heading_launch_prior_deg, (double)hs.heading_launch_mag_age_s,
                         sh.config().heading_mag_recent_s);
            else
                ESP_LOGW(TAG, "[RAWGNSS] act: launch heading 1-sigma %.0f deg, the fallback: no magnetometer heading",
                         (double)hs.heading_launch_prior_deg);
        }
        // act, the full gate from the apogee call (kGateFullApogee): once a flight
        if (sh.stats().heading_gate_apogee != gate_apogee)
        {
            gate_apogee = sh.stats().heading_gate_apogee;
            if (sh.stats().heading_gate_apogee_s >= 0.0f)
                ESP_LOGI(TAG, "[RAWGNSS] act: the attitude gate opens in full at the apogee call, T+%.2f s: GNSS "
                              "corrects the tilt too", (double)sh.stats().heading_gate_apogee_s);
            else
                ESP_LOGI(TAG, "[RAWGNSS] act: the attitude gate opens in full at the apogee call (a restored "
                              "flight's): GNSS corrects the tilt too");
        }
        // the boost screen: an epoch dropped whole, said at once (a receiver
        // losing lock in the boost hands over Dopplers tens of m/s off)
        if (sh.stats().boost_dropped != boost_dropped)
        {
            boost_dropped = sh.stats().boost_dropped;
            const gnss_raw::RawGnssShadow::Stats& bs = sh.stats();
            if (bs.boost_last_dry_used < 0)
                ESP_LOGW(TAG, "[RAWGNSS] boost screen: epoch dropped, none of it fused -- the gate refused %d of its %d "
                              "Dopplers at the prior (IMU peak %.1f g since the epoch before)",
                         bs.boost_last_refused, bs.boost_last_rr, (double)bs.boost_last_g);
            else
                ESP_LOGW(TAG, "[RAWGNSS] boost screen: epoch dropped, none of it fused -- worked through on a copy, the "
                              "gate refused %d of its Dopplers and passed %d (%d of %d at the prior; IMU peak %.1f g)",
                         bs.boost_last_dry_refused, bs.boost_last_dry_used, bs.boost_last_refused, bs.boost_last_rr,
                         (double)bs.boost_last_g);
        }
        // the vertical check: an epoch dropped whole, said at once (a receiver
        // that lost its loops hands over the Dopplers of one standing still)
        if (sh.stats().vert_dropped != vert_dropped)
        {
            vert_dropped = sh.stats().vert_dropped;
            ESP_LOGW(TAG, "[RAWGNSS] vertical check: epoch dropped, none of it fused -- its Dopplers put the vertical "
                          "velocity %+.1f m/s off the filter's (more than %.0f)",
                     (double)sh.stats().vert_last_dv_down, sh.config().vert_check_mps);
        }
        if (sh.stats().vert_latched != vert_latched)
        {
            vert_latched = sh.stats().vert_latched;
            const gnss_raw::RawGnssStats& ls = sh.stats().last;
            if (ls.screen_fit_n >= 4)
                ESP_LOGW(TAG, "[RAWGNSS] vertical check: epoch held out after a drop -- its Dopplers put the vertical "
                              "velocity %+.1f m/s off (back within %.0f lets the next in)",
                         (double)ls.screen_dv_down_mps, sh.config().vert_release_mps);
            else
                ESP_LOGW(TAG, "[RAWGNSS] vertical check: epoch held out after a drop -- too few Dopplers to fit");
        }
        // back to the GNSS task: the satellites its checks found jumped
        gnss_raw::ShadowRelock rl;
        while (sh.takeRelock(rl)) raw_shadow_link.relock.push(rl);
        // The pad context (PAD_CONTEXT_MSG), once a flight from 6 s after
        // launch: one record each PAD_CONTEXT_PERIOD_MS (~1.5 s in all).
        if (a0 - pcx_t0 >= (int64_t)config::PAD_CONTEXT_PERIOD_MS * 1000)
        {
            static uint8_t pcx[MAX_PAYLOAD];
            size_t pcx_len = 0;
            if (sh.takePadContext(pcx, sizeof(pcx), pcx_len, (uint32_t)a0))
            {
                pcx_t0 = a0;
                if (enqueueI2STx(PAD_CONTEXT_MSG, pcx, pcx_len)) recs++;
                else rec_drops++;
            }
        }
        HeadingFitData hfit;   // the heading from thrust, each fit (~1 Hz in flight)
        while (sh.takeHeadingLog(hfit))
        {
            if (enqueueI2STx(HEADING_FIT_MSG, (const uint8_t*)&hfit, sizeof(hfit))) recs++;
            else rec_drops++;
            if (hfit.flags & HFT_HANDED_NOW)
                ESP_LOGW(TAG, "[RAWGNSS] heading handed over: turned %+.1f deg (fit 1-sigma %.1f deg, %u epochs)",
                         hfit.turn_cdeg * 0.01, hfit.sigma_cdeg * 0.01, (unsigned)hfit.n);
        }
        GnssCheckData chk;
        while (sh.takeCheckLog(chk))
        {
            if (enqueueI2STx(GNSS_CHECK_MSG, (const uint8_t*)&chk, sizeof(chk))) recs++;
            else rec_drops++;
            // a flagged fix, on the console too (a few per report window)
            if (chk.verdict == GCK_FLAGGED && flag_prints < 5)
            {
                flag_prints++;
                ESP_LOGW(TAG, "[RAWGNSS] fix FLAGGED: %.1f m off (allowed %.1f), %.2f m/s off (allowed %.2f), "
                              "%u ms from the last good fix",
                         (double)chk.pos_err_m, (double)chk.pos_tol_m, (double)chk.vel_err_mps,
                         (double)chk.vel_tol_mps, (unsigned)chk.span_ms);
            }
        }
        const int64_t a1 = esp_timer_get_time();
        busy_us += a1 - a0;
        if (a1 - pad_t0 >= 1000000)
        {
            // the pad calibration's status (core 1 sends it)
            gnss_raw::ShadowPadStatus ps;
            sh.padStatus(ps);
            raw_shadow_link.pad.write(ps);
            pad_t0 = a1;
        }

        if (a1 - win_t0 >= 5000000)
        {
            const gnss_raw::RawGnssShadow::Stats& st = sh.stats();
            const double win_s = (double)(a1 - win_t0) * 1e-6;
            const uint32_t steps = st.step_n - steps0;
            const double step_avg = steps ? (double)(st.step_us_sum - step_sum0) / steps : 0.0;
            int iono_age = -1;
            (void)sh.ionoAgeDays(iono_age);
            double dn = 0.0, de = 0.0, dd = 0.0;
            if (have_seed && sh.running())
            {
                const double* lla = sh.filter().lla();
                dn = (lla[0] - seed.lla[0]) * 6.371e6;
                de = (lla[1] - seed.lla[1]) * 6.371e6 * cos(seed.lla[0]);
                dd = seed.lla[2] - lla[2];
            }
            ESP_LOGI(TAG, "[RAWGNSS] %s (starts %lu, stops %lu, last %u) | imu %.0f/s, step %.0f us "
                          "(max %lu) | epochs %lu: applied %lu, no time %lu, idle %lu, stale %lu | last: "
                          "%d meas, pr %d+%d rej, rr %d+%d rej, age %.0f ms, build %lu us, update %lu us "
                          "(max %lu/%lu) | eph %d sats, %d tracked without | from flight filter N %.1f E %.1f "
                          "D %.1f m | iono %s (%d days) | pad survey %u settling, %u corrected (rms %.2f m), "
                          "%d used, raw puts the pad %.1f m off%s | busy %.1f%% of core 0 (wall: with preemption) "
                          "| log %lu, dropped %lu, ring drops %lu | internal heap %u B free, min %u B",
                     sh.running() ? "running" : "waiting", (unsigned long)st.starts,
                     (unsigned long)st.stops, (unsigned)st.last_stop,
                     (double)(st.imu - imu0) / win_s, step_avg, (unsigned long)st.step_us_max,
                     (unsigned long)st.epochs, (unsigned long)st.epochs_applied,
                     (unsigned long)st.epochs_untimed, (unsigned long)st.epochs_idle,
                     (unsigned long)st.epochs_stale, st.last_meas, st.last.used_pr,
                     st.last.rejected_pr, st.last.used_rr, st.last.rejected_rr,
                     st.last_age_s * 1000.0, (unsigned long)st.build_us,
                     (unsigned long)st.update_us, (unsigned long)st.build_us_max,
                     (unsigned long)st.update_us_max, sh.ephemerisSatellites(), st.tracked_no_eph,
                     dn, de, dd, ionoName(sh.ionoSource()), iono_age,
                     (unsigned)sh.survey().summary().settling, (unsigned)sh.survey().summary().corrected,
                     (double)sh.survey().summary().rms_m, st.last_pad_corrected,
                     (double)sh.survey().summary().pad_offset_m,
                     sh.survey().summary().pad_ok ? "" : " (not vouched for)",
                     100.0 * (double)busy_us * 1e-6 / win_s, (unsigned long)recs,
                     (unsigned long)rec_drops, (unsigned long)raw_shadow_link.imu.dropped(),
                     (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                     (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL));
            if (sh.config().ekf.cr_mode != gnss_raw::kCarrierOff)
            {
                // the carrier range rates (the receiver profile's mode): what
                // the screen took, and the last screened epoch's innovations,
                // the velocity they point to and the common rate -- in m/s and
                // in cycles a second, the carrier wind-up beside the roll rate
                const double lam = 299792458.0 / sh.config().ekf.cr_carrier_hz[GNSS_SYS_GPS];
                ESP_LOGI(TAG, "[RAWGNSS] carrier (%s, a half cycle %s): epochs %lu (%lu under 4) | rates %lu: in %lu "
                              "(%lu repaired), half-cycle %lu, other %lu, unmatched %lu, fused %lu | last: innovations "
                              "%.1f mm/s rms, %.1f about the fit, velocity %.3f m/s off, common %+.3f m/s (%+.2f cyc/s) "
                              "at roll %.2f rev/s",
                         gnss_raw::carrierModeName(sh.config().ekf.cr_mode),
                         sh.config().ekf.cr_half_cycle == gnss_raw::kHalfCycleRepair ? "repaired" : "rejected",
                         (unsigned long)st.cr_epochs, (unsigned long)st.cr_too_few, (unsigned long)st.cr_built,
                         (unsigned long)st.cr_in, (unsigned long)st.cr_repaired, (unsigned long)st.cr_half,
                         (unsigned long)st.cr_other, (unsigned long)st.cr_unmatched, (unsigned long)st.cr_used,
                         (double)st.cr_last_rms_mps * 1000.0, (double)st.cr_last_fit_rms_mps * 1000.0,
                         (double)st.cr_last_dv_mps, st.cr_last_common_mps, st.cr_last_common_mps / lam,
                         (double)st.cr_last_roll_rev_s);
            }
#if TR_HEADING_FIT
            {
                const gnss_raw::HeadingFit::Result& hr = st.heading_last;
                ESP_LOGI(TAG, "[RAWGNSS] heading fit (%s): seeds %lu, flights %lu, epochs %lu (no velocity %lu) | "
                              "launches with no magnetometer heading %lu (the last launch's own 1-sigma %.1f deg) | "
                              "act's launch prior: the magnetometer's at %lu of %lu launches (last %.0f deg) | "
                              "last: turn %+.1f deg, 1-sigma %.1f deg, %d epochs (%d cut), rivals %lu | handed %lu "
                              "(%+.1f deg at T+%.1f s) | act's gate %s, opened in full at the apogee call %lu | "
                              "cost: velocity %lu us (max %lu), fit %lu us (max %lu), step max %lu us | task stack "
                              "%u B unused",
                         TR_HEADING_FIT == 2 ? "act" : "observe", (unsigned long)st.heading_seeds,
                         (unsigned long)st.heading_flights, (unsigned long)st.heading_epochs,
                         (unsigned long)st.heading_vel_fails, (unsigned long)st.heading_unset_launches,
                         (double)st.heading_launch_sigma_deg, (unsigned long)st.heading_mag_launches,
                         (unsigned long)st.heading_act_launches, (double)st.heading_launch_prior_deg,
                         hr.psi * 57.29578, hr.sigma > 0.0 ? hr.sigma * 57.29578 : -1.0,
                         hr.n, hr.n_cut, (unsigned long)st.heading_rivals, (unsigned long)st.heading_handoffs,
                         (double)st.heading_turn_deg,
                         (double)st.heading_handoff_s,
                         gnss_raw::RawGnssShadow::headingGateName(sh.config().heading_gate),
                         (unsigned long)st.heading_gate_apogee, (unsigned long)st.heading_vel_us,
                         (unsigned long)st.heading_vel_us_max, (unsigned long)st.heading_solve_us,
                         (unsigned long)st.heading_solve_us_max, (unsigned long)st.heading_step_us_max,
                         (unsigned)uxTaskGetStackHighWaterMark(nullptr));
            }
#endif
#if TR_RAW_GNSS_PRIMARY
            // what the flight loop got (RawNavAdapter): the oldest state it
            // read in the window -- brought forward to its latest IMU tick
            // (#1626 K2) from the raw filter's, which was at most so far
            // behind -- and how the last epoch was spread
            ESP_LOGI(TAG, "[RAWGNSS] nav: the loop read a state at most %.1f ms old, brought forward up to "
                          "%.1f ms from the filter's (%lu read as published) | last epoch in %lu slices "
                          "over %.0f ms (longest slice %.1f ms)",
                     (double)ekf.takeMaxAgeUs() * 1e-3, (double)ekf.takeMaxForwardUs() * 1e-3,
                     (unsigned long)ekf.forwardShort(), (unsigned long)st.epoch_slices,
                     (double)st.epoch_wall_us * 1e-3, (double)st.slice_us_max * 1e-3);
#endif
            {
                // the GNSS task (#1626): its build, wall time with everything
                // above it preempting; and both tasks' stack headroom
                const gnss_raw::ShadowMeasStats& mst = sh.measStats();
                ESP_LOGI(TAG, "[RAWGNSS] gnss task: built %lu, not taken %lu | last build %.1f ms (max %.1f, "
                              "wall) | stack free: filter %u B, gnss %u B | eph dropped %lu",
                         (unsigned long)mst.built, (unsigned long)mst.dropped, (double)mst.build_us * 1e-3,
                         (double)mst.build_us_max * 1e-3, (unsigned)uxTaskGetStackHighWaterMark(nullptr),
                         (unsigned)(raw_meas_task ? uxTaskGetStackHighWaterMark(raw_meas_task) : 0),
                         (unsigned long)raw_shadow_link.eph.dropped());
            }
#if TR_RAW_NAV_P4
#if TR_RAW_NAV_MOSAIC || TR_RAW_NAV_PX1105R
            RAW_NAV_WHEN(!RAW_IS_SDR)
            {
#if TR_RAW_NAV_MOSAIC
                RAW_NAV_WHEN(RAW_IS_MOSAIC)
                {
                // The mosaic-G5 (P1, G6, G7): what the one filter is fed and how
                // its sky is cut down -- the fused grid and the satellite cap,
                // the epochs and ephemerides that did not reach it, the time
                // tag's check against the 1PPS, the IMU's handoff, and where
                // the pad's datum comes from; and the flight safeguards' work
                // (the Doppler change check's counts, the last epoch's heading
                // share, the largest turning-body allowance). Counts since
                // boot. The loop's reads of ref_* and the receiver's counters
                // are a console line's: a value may be one pass old.
                const gnss_raw::ShadowMeasStats& mst = sh.measStats();
                TR_GNSSReceiverMosaicSerial::RawStats rs;
                (void)sensor_collector_hw.getGNSSRawStats(rs);
                const uint32_t nav_dropped = rs.nav_dropped[0] + rs.nav_dropped[1] + rs.nav_dropped[2];
                gnss_raw::ShadowNav nv = {};
                sh.navState(nv);
                ESP_LOGI(TAG, "[RAWGNSS] mosaic-G5: gnss_aided %u, baro_aided %u | fused %.1f Hz (%lu ms grid), cap %d "
                              "sats | epochs %lu seen: %lu untimed, %lu off the grid, %lu queue drops, %lu sats "
                              "capped out | tracked %d, "
                              "%d without an ephemeris | eph %d sats, %u of %u store entries, %lu blocks refused, "
                              "%lu nav queue drops | imu ring drops %lu, gaps bridged %lu | PPS tag max %ld us, "
                              "%lu over %ld of %lu judged (%lu settling, %lu edges late) | iono %s (%u sets) | pad datum %s, %lu fixes | "
                              "GNSS log %s | in flight: restarts %u of %u, raw votes %s, transonic lockout %s | "
                              "dv check: %lu epochs checked%s, %lu failed, latches %lu let go %lu, %lu Dopplers held | "
                              "heading share %.2f | rotation allowance max %.2f m/s | flight task stack free %u B",
                         (unsigned)(sh.running() ? nv.gnss_aided : 0), (unsigned)(sh.running() ? nv.baro_aided : 0),
                         rs.period_ms ? 1000.0 / (double)rs.period_ms : 0.0, (unsigned long)rs.period_ms,
                         sh.config().sat_cap, (unsigned long)mst.epochs, (unsigned long)mst.untimed,
                         (unsigned long)rs.decimated, (unsigned long)rs.dropped, (unsigned long)mst.capped_out,
                         mst.tracked, mst.tracked_no_eph, mst.eph_sats,
                         (unsigned)(raw_meas ? raw_meas->ephemerides().size() : 0),
                         (unsigned)gnss_raw::EphemerisStore::kCapacity, (unsigned long)raw_nav_drain.refused,
                         (unsigned long)nav_dropped, (unsigned long)raw_shadow_link.imu.dropped(),
                         (unsigned long)st.gaps_bridged, (long)rs.tag.pps.max_us, (unsigned long)rs.tag.pps.over,
                         (long)TR_GNSSReceiverMosaicSerial::kPpsTagBarUs, (unsigned long)rs.tag.pps.checks,
                         (unsigned long)rs.tag.pps.settling, (unsigned long)rs.tag.pps.late,
                         !raw_iono.have ? "none" : (raw_iono.from_rx ? "the receiver's GPSIon" : "the app's"),
                         (unsigned)raw_iono.sets, ref_from_nav ? "the raw filter's" : "the receiver's",
                         (unsigned long)ref_pos_count,
                         gnss_log_setting == GNSS_LOG_REDUCED ? "REDUCED" : "DETAILED",
                         (unsigned)raw_nav_restarts, (unsigned)RawNavPolicy::kMaxRestarts,
                         raw_guard.latched ? (config::RAW_VOTE_GUARD_ACTS ? "WITHHELD" : "cast (guard latched, log only)") : "cast",
                         mach_locked_out ? "ON" : "off", (unsigned long)st.dv_checks,
                         st.dv_hdg_unset ? " (no magnetometer heading: any heading)" : "",
                         (unsigned long)st.dv_epoch_fails, (unsigned long)st.dv_latches,
                         (unsigned long)st.dv_latch_releases, (unsigned long)st.dv_held_rr,
                         sh.running() ? (double)sh.filter().hdgObsScale() : 1.0, (double)st.rot_max_sigma_mps,
                         (unsigned)(raw_flight_task ? uxTaskGetStackHighWaterMark(raw_flight_task) : 0));
                }
#endif
#if TR_RAW_NAV_PX1105R
                RAW_NAV_WHEN(RAW_IS_PX)
                {
                // The PX1105R: the mosaic-G5's line, everything but the
                // receiver's own part the same. Its part: the 0xE5s decoded
                // and handed over (untimed until the arrival line and a fix),
                // the ephemerides its driver decoded from the subframes by
                // system (GPS, Galileo, BeiDou) and what it refused, its
                // ionospheres, the receiver's clock (0xDF) and the arrival line
                // the epochs are timed by (no 1PPS on this carrier), and its
                // fixes. Counts since boot; a value may be one pass old.
                const gnss_raw::ShadowMeasStats& mst = sh.measStats();
                TR_GNSSReceiverPX1105RSerial::RawStats rs;
                (void)sensor_collector_hw.getGNSSRawStats(rs);
                gnss_raw::ShadowNav nv = {};
                sh.navState(nv);
                ESP_LOGI(TAG, "[RAWGNSS] PX1105R: gnss_aided %u, baro_aided %u | fused %.1f Hz (%lu ms grid), cap %d "
                              "sats | epochs %lu seen: %lu untimed, %lu off the grid, %lu queue drops, %lu sats "
                              "capped out | receiver: %lu 0xE5 decoded, %lu handed over (%lu untimed), %lu empty, "
                              "%lu cells slipped | tracked %d, "
                              "%d without an ephemeris | eph %d sats, %u of %u store entries | decoded GPS %lu, "
                              "GAL %lu, BDS %lu (queue drops %lu, %lu, %lu), %lu subframes refused, %lu ionospheres | "
                              "clock bias %.3f ms, drift %.3f ppm, %lu jumps, %lu restarts | arrival line %s (rms "
                              "%.2f ms, late90 %.2f ms, %lu restarts) | fixes %lu (%lu queue drops) | "
                              "imu ring drops %lu, gaps bridged %lu | iono %s (%u sets) | pad datum %s, %lu fixes | "
                              "GNSS log %s | in flight: restarts %u of %u, raw votes %s, transonic lockout %s | "
                              "dv check: %lu epochs checked%s, %lu failed, latches %lu let go %lu, %lu Dopplers held | "
                              "heading share %.2f | rotation allowance max %.2f m/s | flight task stack free %u B",
                         (unsigned)(sh.running() ? nv.gnss_aided : 0), (unsigned)(sh.running() ? nv.baro_aided : 0),
                         rs.period_ms ? 1000.0 / (double)rs.period_ms : 0.0, (unsigned long)rs.period_ms,
                         sh.config().sat_cap, (unsigned long)mst.epochs, (unsigned long)mst.untimed,
                         (unsigned long)rs.decimated, (unsigned long)rs.dropped, (unsigned long)mst.capped_out,
                         (unsigned long)rs.epochs, (unsigned long)rs.published, (unsigned long)rs.untimed,
                         (unsigned long)rs.empty, (unsigned long)rs.slips,
                         mst.tracked, mst.tracked_no_eph, mst.eph_sats,
                         (unsigned)(raw_meas ? raw_meas->ephemerides().size() : 0),
                         (unsigned)gnss_raw::EphemerisStore::kCapacity, (unsigned long)rs.eph_queued[0],
                         (unsigned long)rs.eph_queued[1], (unsigned long)rs.eph_queued[2],
                         (unsigned long)rs.eph_dropped[0], (unsigned long)rs.eph_dropped[1],
                         (unsigned long)rs.eph_dropped[2], (unsigned long)rs.nav_refused, (unsigned long)rs.ions,
                         (double)rs.bias_ms, (double)rs.drift_ppm, (unsigned long)rs.clock_jumps,
                         (unsigned long)rs.clock_restarts, rs.line_valid ? "valid" : "NOT VALID",
                         (double)rs.line_rms_ms, (double)rs.late90_ms, (unsigned long)rs.line_restarts,
                         (unsigned long)rs.fixes, (unsigned long)rs.fixes_dropped,
                         (unsigned long)raw_shadow_link.imu.dropped(), (unsigned long)st.gaps_bridged,
                         !raw_iono.have ? "none" : (raw_iono.from_rx ? "the receiver's" : "the app's"),
                         (unsigned)raw_iono.sets, ref_from_nav ? "the raw filter's" : "the receiver's",
                         (unsigned long)ref_pos_count,
                         gnss_log_setting == GNSS_LOG_REDUCED ? "REDUCED" : "DETAILED",
                         (unsigned)raw_nav_restarts, (unsigned)RawNavPolicy::kMaxRestarts,
                         raw_guard.latched ? (config::RAW_VOTE_GUARD_ACTS ? "WITHHELD" : "cast (guard latched, log only)") : "cast",
                         mach_locked_out ? "ON" : "off", (unsigned long)st.dv_checks,
                         st.dv_hdg_unset ? " (no magnetometer heading: any heading)" : "",
                         (unsigned long)st.dv_epoch_fails, (unsigned long)st.dv_latches,
                         (unsigned long)st.dv_latch_releases, (unsigned long)st.dv_held_rr,
                         sh.running() ? (double)sh.filter().hdgObsScale() : 1.0, (double)st.rot_max_sigma_mps,
                         (unsigned)(raw_flight_task ? uxTaskGetStackHighWaterMark(raw_flight_task) : 0));
                }
#endif
                if (raw_pairs_on) rawPairsConsole();
#if TR_RAW_MULTIBAND
                if (raw_mb_on) rawMbConsole();
#endif
                if (sh.capGovernor().on())
                {
                    // The satellite cap's governor (CapGovernor.h; a bench's,
                    // TR_BENCH_RAW_CAP_MAX): the cap now, its range and the
                    // oldest epoch over the window, and what moved it since boot
                    const gnss_raw::CapGovernor& g = sh.capGovernor();
                    int cap_min = 0, cap_max = 0;
                    double age_max_s = 0.0;
                    sh.takeCapWindow(cap_min, cap_max, age_max_s);
                    ESP_LOGI(TAG, "[RAWGNSS] satellite cap: %d now, %d-%d this window (floor %d, ceiling %d), the "
                                  "last epoch built with %d | raised %lu, cut %lu, to the floor %lu (epochs late %lu, "
                                  "lost %lu), floor holds (PRELAUNCH, the boost) %lu%s, epochs cut to the floor in "
                                  "them %lu (%lu measurements) | epoch age at close: last %.0f ms, oldest this "
                                  "window %.0f (raised at %.0f or under, cut at %.0f, floor at %.0f) | backoff %.0f s",
                             g.cap(), cap_min, cap_max, g.config().floor, g.config().ceiling, (int)sh.measStats().sat_cap,
                             (unsigned long)g.stats().raises, (unsigned long)g.stats().cuts,
                             (unsigned long)g.stats().floors, (unsigned long)g.stats().late,
                             (unsigned long)g.stats().lost, (unsigned long)g.stats().boosts,
                             g.boostHeld(sh.filter().time()) ? " (holding now)" : "",
                             (unsigned long)g.stats().trims, (unsigned long)g.stats().trimmed,
                             g.stats().last_age_s * 1000.0,
                             age_max_s * 1000.0, g.raiseAgeS() * 1000.0, g.cutAgeS() * 1000.0,
                             g.config().hard_age_s * 1000.0, g.backoff());
                }
            }
#endif
#if !(TR_RAW_NAV_MOSAIC || TR_RAW_NAV_PX1105R) || TR_RAW_NAV_AUTO
            RAW_NAV_WHEN(RAW_IS_SDR)
            {
                // The gnss-sdr-dev board (the V10's SDR raw-nav image): what the
                // one filter is fed -- the fused grid and the satellite cap,
                // the board's epochs made whole and handed over, untimed or
                // dropped, the Dopplers' means, the ephemerides -- where the
                // pad's datum comes from, and the flight safeguards' work, as
                // the mosaic's line. Counts since boot; a value may be one pass
                // old.
                const gnss_raw::ShadowMeasStats& mst = sh.measStats();
                TR_GNSSReceiverSdrSerial::RawStats rs;
                (void)sensor_collector_hw.getGNSSRawStats(rs);
                gnss_raw::ShadowNav nv = {};
                sh.navState(nv);
                ESP_LOGI(TAG, "[RAWGNSS] gnss-sdr-dev: gnss_aided %u, baro_aided %u | fused %.1f Hz (%lu ms grid), cap %d "
                              "sats, Doppler means of %lu epochs (%lu of %lu Dopplers, %lu epochs as they came) | "
                              "epochs %lu seen: %lu untimed, %lu handed over by the board's driver (%lu queue drops), "
                              "%lu sats capped out | tracked %d, %d without an ephemeris | eph %d sats, %u of %u store "
                              "entries, %lu queued, %lu queue drops | imu ring drops %lu, gaps bridged %lu | iono %s (%u sets) "
                              "| pad datum %s, %lu fixes (%lu from the board) | GNSS log %s | "
                              "in flight: restarts %u of %u, raw votes %s, transonic lockout %s | dv check: %lu epochs "
                              "checked%s, %lu failed, latches %lu let go %lu, %lu Dopplers held | heading share %.2f | "
                              "rotation allowance max %.2f m/s | flight task stack free %u B, GNSS poll task %u B | held out "
                              "of a degraded start %lu epochs%s",
                         (unsigned)(sh.running() ? nv.gnss_aided : 0), (unsigned)(sh.running() ? nv.baro_aided : 0),
                         rs.period_ms ? 1000.0 / (double)rs.period_ms : 0.0, (unsigned long)rs.period_ms,
                         sh.config().sat_cap, (unsigned long)rs.mean_n, (unsigned long)rs.mean.means,
                         (unsigned long)rs.mean.dopplers, (unsigned long)(rs.mean.epochs_short + rs.mean.epochs_few),
                         (unsigned long)mst.epochs, (unsigned long)mst.untimed, (unsigned long)rs.published,
                         (unsigned long)rs.dropped, (unsigned long)mst.capped_out, mst.tracked, mst.tracked_no_eph,
                         mst.eph_sats, (unsigned)(raw_meas ? raw_meas->ephemerides().size() : 0),
                         (unsigned)gnss_raw::EphemerisStore::kCapacity, (unsigned long)rs.eph_queued,
                         (unsigned long)rs.eph_dropped, (unsigned long)raw_shadow_link.imu.dropped(),
                         (unsigned long)st.gaps_bridged,
                         !raw_iono.have ? "none" : (raw_iono.from_rx ? "the board's" : "the app's"),
                         (unsigned)raw_iono.sets, ref_from_nav ? "the raw filter's" : "the board's",
                         (unsigned long)ref_pos_count, (unsigned long)rs.fixes,
                         gnss_log_setting == GNSS_LOG_REDUCED ? "REDUCED" : "DETAILED",
                         (unsigned)raw_nav_restarts, (unsigned)RawNavPolicy::kMaxRestarts,
                         raw_guard.latched ? (config::RAW_VOTE_GUARD_ACTS ? "WITHHELD" : "cast (guard latched, log only)") : "cast",
                         mach_locked_out ? "ON" : "off", (unsigned long)st.dv_checks,
                         st.dv_hdg_unset ? " (no magnetometer heading: any heading)" : "",
                         (unsigned long)st.dv_epoch_fails, (unsigned long)st.dv_latches,
                         (unsigned long)st.dv_latch_releases, (unsigned long)st.dv_held_rr,
                         sh.running() ? (double)sh.filter().hdgObsScale() : 1.0, (double)st.rot_max_sigma_mps,
                         (unsigned)(raw_flight_task ? uxTaskGetStackHighWaterMark(raw_flight_task) : 0),
                         (unsigned)sensor_collector_hw.gnssPollStackFree(), (unsigned long)raw_gnss_held_n,
                         raw_gnss_held ? " (NOW: the filter started without the board)" : "");
            }
#endif
#ifdef TR_BENCH_DV_CHECK
            // the Doppler change check (bench, exp/v9-dvcheck): counts since boot
            ESP_LOGI(TAG, "[RAWGNSS] dv check: %lu epochs checked | satellites failed %lu (%lu on the window) | "
                          "epochs failed %lu (%lu on the window) | latches %lu, let go %lu, %lu epochs latched | "
                          "Dopplers held %lu in %lu epochs | chi2 last %.1f, window %.1f, largest %.1f | largest "
                          "satellite %.1f sigmas | level chi2 %.1f",
                     (unsigned long)st.dv_checks, (unsigned long)st.dv_sat_fails, (unsigned long)st.dv_sat_win_fails,
                     (unsigned long)st.dv_epoch_fails, (unsigned long)st.dv_epoch_win_fails,
                     (unsigned long)st.dv_latches, (unsigned long)st.dv_latch_releases,
                     (unsigned long)st.dv_latch_epochs, (unsigned long)st.dv_held_rr,
                     (unsigned long)st.dv_held_epochs, (double)st.dv_last_chi2, (double)st.dv_last_chi2_win,
                     (double)st.dv_max_chi2, (double)st.dv_max_e, (double)st.dv_last_level_chi2);
#endif
#endif
            // each satellite's pad correction, at its elevation from the pad:
            // a common pattern in sin(el) is the pad's height, one system's
            // is that system's measurements
            if (sh.survey().summary().corrected > 0)
            {
                char line[640];
                int at = 0;
                int nm = 0;
                const gnss_raw::RawMeas* m = sh.lastMeasurements(nm);
                double r[3], v[3];
                sh.filter().receiverEcef(r, v);
                const double rn = sqrt(r[0] * r[0] + r[1] * r[1] + r[2] * r[2]);
                const double rh = sqrt(r[0] * r[0] + r[1] * r[1]);
                // geocentric up, east, north at the receiver
                const double up[3] = {r[0] / rn, r[1] / rn, r[2] / rn};
                const double ea[3] = {-r[1] / rh, r[0] / rh, 0.0};
                const double no[3] = {up[1] * ea[2] - up[2] * ea[1], up[2] * ea[0] - up[0] * ea[2],
                                      up[0] * ea[1] - up[1] * ea[0]};
                for (int i = 0; i < nm && at < (int)sizeof(line) - 32; i++)
                {
                    double corr = 0.0;
                    if (!sh.survey().correction(m[i].sys, m[i].prn, corr)) continue;
                    double d[3], dn = 0.0, de = 0.0, du = 0.0, dd = 0.0;
                    for (int a = 0; a < 3; a++)
                    {
                        d[a] = m[i].sat_pos[a] - r[a];
                        dd += d[a] * d[a];
                        de += d[a] * ea[a];
                        dn += d[a] * no[a];
                        du += d[a] * up[a];
                    }
                    const double el = (dd > 0.0) ? asin(du / sqrt(dd)) * 180.0 / M_PI : 0.0;
                    double az = atan2(de, dn) * 180.0 / M_PI;
                    if (az < 0.0) az += 360.0;
                    // C/N0 back out of the white sigma the builder gave it
                    // (the receiver profile's pr_white_a/b)
                    const double sw = (double)m[i].sigma_pr;
                    const double wa = sh.config().meas.pr_white_a, wb = sh.config().meas.pr_white_b;
                    const double x = (sw * sw - wa * wa) / (wb * wb);
                    const double cn0 = (x > 0.0) ? 35.0 - 10.0 * log10(x) : 0.0;
                    at += snprintf(line + at, sizeof(line) - at, " %c%02u e%.0f a%.0f c%.0f %+.1f",
                                   m[i].sys == GNSS_SYS_GPS ? 'G' : (m[i].sys == GNSS_SYS_GAL ? 'E' : 'C'),
                                   (unsigned)m[i].prn, el, az, cn0, corr);
                }
                ESP_LOGI(TAG, "[RAWGNSS] pad corrections (sat, elevation, azimuth, C/N0, m):%s", line);
            }
            {
                // #1508: the receiver's fixes and each satellite against the IMU
                const gnss_raw::FixCheck::Stats& fs = sh.fixCheck().stats();
                const gnss_raw::FixCheck::Result& fl = sh.fixCheck().last();
                ESP_LOGI(TAG, "[RAWGNSS] checks: fixes %lu: %lu passed, %lu flagged, %lu unjudged, %lu lapsed "
                              "(no time %lu, dropped %lu) | last %s: %.1f m of %.1f, %.2f m/s of %.2f over %.2f s "
                              "| satellites jumped %lu (last epoch %d of %d judged, worst %.1f m) "
                              "| levelled %lu steps, %lu held off in flight | baro fused %lu of %lu, "
                              "%lu held at speed (offset %+.1f m%s) | zero-velocity %lu landed, %lu on the pad "
                              "| mag fused %lu of %lu (refused: %lu uncalibrated, %lu off the model's size, "
                              "%lu off its dip; the last dip %+.1f deg off) "
                              "| boost screen %s: %lu epochs, %lu dropped (%lu worked through) (last: %d of %d Dopplers "
                              "refused at the prior, %d refused and %d fused worked through, %.1f g) "
                              "| vertical check %s: %lu epochs, %lu dropped (last %+.1f m/s, largest kept %+.1f), "
                              "%lu held after a drop "
                              "| restores %lu",
                         (unsigned long)fs.fixes, (unsigned long)fs.passed, (unsigned long)fs.flagged,
                         (unsigned long)fs.unjudged, (unsigned long)fs.lapsed,
                         (unsigned long)st.fixes_untimed, (unsigned long)st.fixes_dropped,
                         fl.verdict == gnss_raw::FixCheck::kPass
                             ? "passed" : (fl.verdict == gnss_raw::FixCheck::kFlagged ? "FLAGGED" : "unjudged"),
                         (double)fl.pos_err_m, (double)fl.pos_tol_m, (double)fl.vel_err_mps,
                         (double)fl.vel_tol_mps, (double)fl.span_s, (unsigned long)st.sats_jumped,
                         st.last_sats_jumped, sh.satCheck().summary().judged,
                         sh.satCheck().summary().worst_m, (unsigned long)st.levels,
                         (unsigned long)st.levels_held, (unsigned long)st.baro_fused,
                         (unsigned long)st.baro, (unsigned long)st.baro_held, st.baro_offset_m,
                         st.baro_offset_frozen ? ", frozen" : "", (unsigned long)st.zupts,
                         (unsigned long)st.pad_zupts,
                         (unsigned long)st.mag_fused, (unsigned long)st.mags,
                         (unsigned long)st.mag_uncal, (unsigned long)st.mag_suspect,
                         (unsigned long)st.mag_dip, (double)st.mag_dip_err_deg,
                         sh.config().boost_screen == gnss_raw::RawGnssShadow::kScreenOff ? "off"
                             : (sh.config().boost_screen == gnss_raw::RawGnssShadow::kScreenOn ? "on"
                                : (sh.config().heading_mode == gnss_raw::RawGnssShadow::kHeadingAct ? "on (act)"
                                                                                                   : "off (not act)")),
                         (unsigned long)st.boost_screened, (unsigned long)st.boost_dropped,
                         (unsigned long)st.boost_dropped_dry, st.boost_last_refused, st.boost_last_rr,
                         st.boost_last_dry_refused, st.boost_last_dry_used, (double)st.boost_last_g,
                         sh.config().vert_check_mps > 0.0 ? "on" : "off", (unsigned long)st.vert_checked,
                         (unsigned long)st.vert_dropped, (double)st.vert_last_dv_down,
                         (double)st.vert_worst_dv_down, (unsigned long)st.vert_latched,
                         (unsigned long)st.restores);
            }
            win_t0 = a1;
            busy_us = 0;
            flag_prints = 0;
            imu0 = st.imu;
            steps0 = st.step_n;
            step_sum0 = st.step_us_sum;
        }
        vTaskDelay(pdMS_TO_TICKS(4));
    }
}

#if TR_RAW_NAV_P4
// The mosaic-only image's start, when it gives up part way: whatever it was
// given back (nothing is left half made, nothing leaks), so the boot can say
// there is no navigation filter with the memory it had.
static void rawNavGiveBack(void* mem, void* stage_mem, void* built_mem, void* epoch_mem)
{
    heap_caps_free(epoch_mem);
    heap_caps_free(built_mem);
    heap_caps_free(stage_mem);
    heap_caps_free(mem);
}
#endif

// setup_fc, after the sensors: the filter object and its task.
static void startRawShadow()
{
#if TR_RAW_NAV_P4
#if defined(TR_BENCH_RAW_START_FAIL) && TR_BENCH_RAW_START_FAIL
    // Bench (P3, G8; never flown): the start fails before it allocates
    // anything, as a failure would, so the boot's NO NAVIGATION FILTER line
    // and FCB_DEG_SENSORS can be seen with the loop running.
    ESP_LOGE(TAG, "[RAWGNSS] BENCH: the filter's start fails ON PURPOSE (TR_BENCH_RAW_START_FAIL): not started");
    return;
#endif
    // Every component lays the ephemeris pool out by its own TR_EPH_CAPACITY
    // (the project's 128, flight_computer/CMakeLists.txt), and nothing at link
    // time catches two sizes: they would corrupt the pool. No filter, then.
#if TR_RAW_NAV_PX1105R
    static_assert(gnss_raw::EphemerisStore::kCapacity == 128,
                  "the PX1105R image's ephemeris store holds 128 (TR_EPH_CAPACITY, flight_computer/CMakeLists.txt)");
#else
    static_assert(gnss_raw::EphemerisStore::kCapacity == 128,
                  "the mosaic-only image's ephemeris store holds 128 (TR_EPH_CAPACITY, flight_computer/CMakeLists.txt)");
#endif
    if (!gnss_raw::RawGnssMeasStage::ephCapacityAgrees(gnss_raw::EphemerisStore::kCapacity))
    {
        ESP_LOGE(TAG, "[RAWGNSS] the components disagree on the ephemeris store's size (TR_EPH_CAPACITY): "
                      "not started");
        return;
    }
#endif
    // PSRAM first: with QIO and the 32 KB instruction cache (#1607) it cost
    // the flight loop no more than internal RAM did (775 against 777 passes/s,
    // 2026-10-13), and internal RAM is the scarcer (94 KB left, not 53).
    const size_t n = sizeof(gnss_raw::RawGnssShadow);
    const char* where = "PSRAM";
    void* mem = heap_caps_aligned_alloc(alignof(gnss_raw::RawGnssShadow), n,
                                        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (mem == nullptr)
    {
        where = "internal RAM";
        mem = heap_caps_aligned_alloc(alignof(gnss_raw::RawGnssShadow), n,
                                      MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    }
    if (mem == nullptr)
    {
        ESP_LOGE(TAG, "[RAWGNSS] no memory for the shadow filter (%u B): not started", (unsigned)n);
        return;
    }
    gnss_raw::RawGnssShadow::Config cfg;
    // The receiver's profile (TR_GNSSRaw/ReceiverProfile.h): every gate,
    // noise model and feature mode the filter takes from the receiver the
    // board carries, before any bench override below
#if defined(TR_GNSS_DRIVER_MOSAIC) && TR_GNSS_DRIVER_MOSAIC
    gnss_raw::GnssReceiverProfile rx = gnss_raw::mosaicG5Profile();  // the mosaic-G5 on J1 (v0: unmeasured in flight)
#elif defined(TR_GNSS_DRIVER_SDR) && TR_GNSS_DRIVER_SDR
    gnss_raw::GnssReceiverProfile rx = gnss_raw::sdrDevProfile();    // the gnss-sdr-dev board on J1 (v0: the bench's)
#elif defined(TR_GNSS_DRIVER_PX1105R) && TR_GNSS_DRIVER_PX1105R
    gnss_raw::GnssReceiverProfile rx = gnss_raw::px1105rProfile();   // the PX1105R carrier on J1
#elif TR_RAW_NAV_AUTO
    // the one image: the receiver this boot flies on (setup_fc's choice)
    gnss_raw::GnssReceiverProfile rx = RAW_IS_MOSAIC ? gnss_raw::mosaicG5Profile()
                                     : RAW_IS_SDR    ? gnss_raw::sdrDevProfile()
                                                     : gnss_raw::px1105rProfile();
#else
    gnss_raw::GnssReceiverProfile rx = gnss_raw::genericProfile();   // UNMEASURED placeholders
#endif
#if TR_RAW_NAV_P4
#if TR_RAW_NAV_MOSAIC
    // The image's flight profile (ReceiverProfileApply.h, the owner's 10/24
    // set): the cheaper epoch build, the epoch's geometry shared with the
    // Doppler's prediction in float, the Dopplers in pairs, at most 16
    // satellites with the cap fixed. Before the bench overrides below, so
    // TR_BENCH_RAW_BUILD_LITE=0, TR_BENCH_RAW_SHARE_LOS=0 and
    // TR_BENCH_RAW_DOP_AVG=0 build the high-roll-only twin
    RAW_NAV_WHEN(RAW_IS_MOSAIC)
    gnss_raw::applyMosaicFlightProfile(rx);
#endif
#if TR_RAW_NAV_PX1105R
    // The PX1105R image's flight profile (ReceiverProfileApply.h): the
    // mosaic image's set on this receiver's profile, before the same bench
    // overrides below
    RAW_NAV_WHEN(RAW_IS_PX)
    gnss_raw::applyPx1105rFlightProfile(rx);
#endif
#if !(TR_RAW_NAV_MOSAIC || TR_RAW_NAV_PX1105R) || TR_RAW_NAV_AUTO
    RAW_NAV_WHEN(RAW_IS_SDR)
    {
    // The gnss-sdr-dev image's (ReceiverProfileApply.h): the mosaic's set,
    // with each fused epoch's Dopplers the means of the board's epochs since
    // the last in place of the mosaic's pairs. TR_BENCH_RAW_DOP_AVG=0 turns
    // the means off (each fused epoch's own Dopplers), the other bench
    // overrides below as on the mosaic's
    gnss_raw::applySdrFlightProfile(rx);
#if TR_RAW_NAV_RIG_REPLAY
    // The rig replay: its clock is set from the board's epochs as the line
    // placed them (TR_Sensor_Collector_Sim replayNoteEpoch), so the replayed
    // IMU is late by the transport as well, and only the Dopplers' lag is
    // left to take off (ReceiverProfileApply.h)
    rx.epoch_latency_s -= gnss_raw::kSdrTransportS;
    ESP_LOGI(TAG, "[RAWGNSS] gnss-sdr-dev: epochs placed %.1f ms earlier than the line (the board's output delay, less "
                  "the transport the rig replay's clock carries)",
             rx.epoch_latency_s * 1000.0);
#else
    ESP_LOGI(TAG, "[RAWGNSS] gnss-sdr-dev: epochs placed %.1f ms earlier than the line (the board's output delay)",
             rx.epoch_latency_s * 1000.0);
#endif
    }
#endif
#ifdef TR_BENCH_RAW_FUSE_MS
    // bench (the CPU ladder, P1): the fused grid, ms of GPS time. The
    // profile's pseudorange period (1 s) must stay a whole number of them,
    // and the receiver's 20 Hz epochs must fall on it
    static_assert(TR_BENCH_RAW_FUSE_MS >= 50 && TR_BENCH_RAW_FUSE_MS % 50 == 0 && 1000 % TR_BENCH_RAW_FUSE_MS == 0,
                  "TR_BENCH_RAW_FUSE_MS is 50, 100, 200, 250, 500 or 1000");
    rx.fuse_epoch_period_s = (TR_BENCH_RAW_FUSE_MS) * 1.0e-3;
    ESP_LOGW(TAG, "[RAWGNSS] BENCH: epochs fused every %d ms (TR_BENCH_RAW_FUSE_MS)", (int)(TR_BENCH_RAW_FUSE_MS));
#endif
#ifdef TR_BENCH_RAW_SAT_CAP
    // bench (the CPU ladder, P1): satellites built an epoch at most (0: all)
    static_assert(TR_BENCH_RAW_SAT_CAP >= 0 && TR_BENCH_RAW_SAT_CAP <= 48, "TR_BENCH_RAW_SAT_CAP is 0-48");
    rx.sat_cap = TR_BENCH_RAW_SAT_CAP;
    ESP_LOGW(TAG, "[RAWGNSS] BENCH: at most %d satellites an epoch (TR_BENCH_RAW_SAT_CAP)", rx.sat_cap);
#endif
#ifdef TR_BENCH_RAW_BUILD_LITE
    // bench: the cheaper epoch build (RawMeasBuilder.h, lite) on (1, the
    // flight profile's) or off (0)
    static_assert(TR_BENCH_RAW_BUILD_LITE == 0 || TR_BENCH_RAW_BUILD_LITE == 1, "TR_BENCH_RAW_BUILD_LITE is 0 or 1");
    rx.build_lite = (TR_BENCH_RAW_BUILD_LITE) != 0;
    ESP_LOGW(TAG, "[RAWGNSS] BENCH: the cheaper epoch build %s (TR_BENCH_RAW_BUILD_LITE)", rx.build_lite ? "ON" : "off");
#endif
#ifdef TR_BENCH_RAW_SHARE_LOS
    // bench: an epoch's geometry taken once and shared by its units (1), and
    // with it the Doppler's prediction in float (2, the flight profile's), or
    // neither (0) (TR_RawGnssEKF.h share_los, rr_float)
    static_assert(TR_BENCH_RAW_SHARE_LOS >= 0 && TR_BENCH_RAW_SHARE_LOS <= 2, "TR_BENCH_RAW_SHARE_LOS is 0, 1 or 2");
    rx.share_los = (TR_BENCH_RAW_SHARE_LOS) >= 1;
    rx.rr_float = (TR_BENCH_RAW_SHARE_LOS) >= 2;
    ESP_LOGW(TAG, "[RAWGNSS] BENCH: the epoch's geometry %s, the Doppler's prediction in %s (TR_BENCH_RAW_SHARE_LOS)",
             rx.share_los ? "SHARED by its units" : "per unit", rx.rr_float ? "FLOAT" : "double");
#endif
#ifdef TR_BENCH_RAW_DOP_AVG
    // bench: each grid epoch's Doppler averaged with the receiver's epoch
    // 50 ms before it (the driver's pairs, MosaicRawEpoch.h), the filter
    // taking the mean 25 ms before the epoch: on (1, the flight profile's) or
    // off (0)
    static_assert(TR_BENCH_RAW_DOP_AVG == 0 || TR_BENCH_RAW_DOP_AVG == 1, "TR_BENCH_RAW_DOP_AVG is 0 or 1");
    rx.rr_pair_avg = (TR_BENCH_RAW_DOP_AVG) != 0;
    ESP_LOGW(TAG, "[RAWGNSS] BENCH: Dopplers in pairs %s (TR_BENCH_RAW_DOP_AVG)", rx.rr_pair_avg ? "ON" : "off");
#endif
#ifdef TR_BENCH_RAW_TROPO_RATE
    // bench: the troposphere's rate off each Doppler as the receiver climbs
    // (RawMeasBuilder.h tropo_rate): on (1, the gnss-sdr-dev flight
    // profile's) or off (0, the image before it)
    static_assert(TR_BENCH_RAW_TROPO_RATE == 0 || TR_BENCH_RAW_TROPO_RATE == 1, "TR_BENCH_RAW_TROPO_RATE is 0 or 1");
    rx.rr_tropo_rate = (TR_BENCH_RAW_TROPO_RATE) != 0;
    ESP_LOGW(TAG, "[RAWGNSS] BENCH: the troposphere's rate off the Doppler %s (TR_BENCH_RAW_TROPO_RATE)",
             rx.rr_tropo_rate ? "ON" : "off");
#endif
#ifdef TR_BENCH_RAW_CAP_MAX
    // bench (exp/v9-cap-adapt): the satellite cap follows the filter's slack,
    // from the cap above (the floor) up to this (CapGovernor.h)
    static_assert(TR_BENCH_RAW_CAP_MAX >= 1 && TR_BENCH_RAW_CAP_MAX <= 48, "TR_BENCH_RAW_CAP_MAX is 1-48");
    rx.sat_cap_max = TR_BENCH_RAW_CAP_MAX;
#if defined(TR_BENCH_RAW_CAP_PAD) && TR_BENCH_RAW_CAP_PAD
    [[maybe_unused]] const char* cap_pad = "climbing in PRELAUNCH too (TR_BENCH_RAW_CAP_PAD)";
#else
    [[maybe_unused]] const char* cap_pad = "at the floor from PRELAUNCH";
#endif
    if (rx.sat_cap > 0 && rx.sat_cap_max > rx.sat_cap)
        ESP_LOGW(TAG, "[RAWGNSS] BENCH: the satellite cap follows the filter's slack, %d to %d an epoch "
                      "(TR_BENCH_RAW_CAP_MAX), %s",
                 rx.sat_cap, rx.sat_cap_max, cap_pad);
    else
        ESP_LOGE(TAG, "[RAWGNSS] BENCH: TR_BENCH_RAW_CAP_MAX %d is not above the cap %d: the cap stays fixed",
                 rx.sat_cap_max, rx.sat_cap);
#endif
#ifdef TR_BENCH_RAW_SLICE_US
    // bench (exp/v9-cap-adapt): the navigation filter's slice of an epoch's
    // work a 10 ms step, us (the profile's 2500)
    static_assert(TR_BENCH_RAW_SLICE_US >= 500 && TR_BENCH_RAW_SLICE_US <= 9000, "TR_BENCH_RAW_SLICE_US is 500-9000");
    rx.epoch_slice_us = (double)(TR_BENCH_RAW_SLICE_US);
    ESP_LOGW(TAG, "[RAWGNSS] BENCH: an epoch worked %.0f us a step at most (TR_BENCH_RAW_SLICE_US)",
             rx.epoch_slice_us);
#endif
#if TR_RAW_NAV_AUTO
    // the one image: the pairs' or the board's means' ask, either receiver's
    const bool raw_pairs_asked = rx.rr_pair_avg;
#endif
#if TR_RAW_NAV_MOSAIC || TR_RAW_NAV_PX1105R
    // The Dopplers in pairs (the profile's rr_pair_avg, the flight profile's
    // on): the driver is set to average them from this same profile before
    // the filter is told where their means fall (rr_pair_lag_s,
    // applyReceiverProfile, below), so a filter told so never runs on a
    // driver that could not
#if !TR_RAW_NAV_AUTO
    const bool raw_pairs_asked = rx.rr_pair_avg;
#endif
    RAW_NAV_WHEN(!RAW_IS_SDR)
    {
    if (rx.rr_pair_avg) rx.rr_pair_avg = rawPairsStart(rx);
    raw_pairs_on = rx.rr_pair_avg;
    }
#endif
#if !(TR_RAW_NAV_MOSAIC || TR_RAW_NAV_PX1105R) || TR_RAW_NAV_AUTO
    // The board's epochs on the fused grid (the profile's 100 ms of GPS time,
    // or the bench's) and each one's Dopplers the means of the board's epochs
    // since the last (the profile's rr_pair_avg, the flight profile's on;
    // SdrRawEpoch.h), set on the driver from this same profile before the
    // filter is told where the means fall (applySdrDopplerMeans, below); the
    // poll task takes both at its next frame
#if !TR_RAW_NAV_AUTO
    const bool raw_pairs_asked = rx.rr_pair_avg;
#endif
    RAW_NAV_WHEN(RAW_IS_SDR)
    {
    sdr_rtcm::SdrDopplerMeanConfig raw_means;
    raw_means.n = (uint32_t)gnss_raw::sdrDopplerMeanEpochs(rx);
    raw_means.period_ms = (uint32_t)llround(rx.raw_epoch_period_s * 1000.0);
    raw_means.max_step_mps = rx.rr_pair_max_diff_mps;
    for (int k = 0; k < GNSS_SYS_COUNT; ++k)
        raw_means.cn0_min[k] = rx.sig[k].cn0_min_rr;
    sensor_collector.setGNSSRawEpochConfig((uint32_t)llround(rx.fuse_epoch_period_s * 1000.0), raw_means);
    ESP_LOGI(TAG, "[RAWGNSS] gnss-sdr-dev: epochs fused every %.0f ms of its %.0f ms ones; Dopplers %s",
             rx.fuse_epoch_period_s * 1000.0, rx.raw_epoch_period_s * 1000.0,
             raw_means.n >= 2 ? "the means of the board's epochs since the last fused one (SdrRawEpoch.h)"
                              : "each fused epoch's own (the means off)");
    }
#endif
#endif
#ifdef TR_BENCH_CARRIER_MODE
    // bench: the carrier range rates off (0), observed (1) or fused (2)
    static_assert(TR_BENCH_CARRIER_MODE >= 0 && TR_BENCH_CARRIER_MODE <= 2,
                  "TR_BENCH_CARRIER_MODE is 0 (off), 1 (observe) or 2 (fuse)");
    rx.cr_mode = (uint8_t)(TR_BENCH_CARRIER_MODE);
    ESP_LOGW(TAG, "[RAWGNSS] BENCH: carrier range rates %s (TR_BENCH_CARRIER_MODE)",
             rx.cr_mode == gnss_raw::kCarrierFuse ? "FUSED" : gnss_raw::carrierModeName(rx.cr_mode));
#endif
#ifdef TR_BENCH_HALF_CYCLE_REPAIR
    // bench: a carrier rate a half-cycle step explains repaired (1), not dropped (0)
    static_assert(TR_BENCH_HALF_CYCLE_REPAIR == 0 || TR_BENCH_HALF_CYCLE_REPAIR == 1,
                  "TR_BENCH_HALF_CYCLE_REPAIR is 0 (reject) or 1 (repair)");
    rx.cr_half_cycle = (TR_BENCH_HALF_CYCLE_REPAIR) ? gnss_raw::kHalfCycleRepair : gnss_raw::kHalfCycleReject;
    ESP_LOGW(TAG, "[RAWGNSS] BENCH: a carrier rate's half-cycle step %s (TR_BENCH_HALF_CYCLE_REPAIR)",
             rx.cr_half_cycle == gnss_raw::kHalfCycleRepair ? "REPAIRED" : "rejected");
#endif
    gnss_raw::applyReceiverProfile(rx, cfg);
#if TR_RAW_NAV_SDR
    // where the board's Doppler means fall: the window's middle, before the
    // fused epoch's tag (rr_pair_lag_s on the epochs handed over with them)
    RAW_NAV_WHEN(RAW_IS_SDR)
    gnss_raw::applySdrDopplerMeans(rx, cfg);
#endif
    ESP_LOGI(TAG, "[RAWGNSS] receiver profile %s%s: carrier range rates %s, a half-cycle step %s",
             rx.name, rx.measured ? "" : " (UNMEASURED: placeholders)", gnss_raw::carrierModeName(rx.cr_mode),
             rx.cr_half_cycle == gnss_raw::kHalfCycleRepair ? "repaired" : "rejected");
#if TR_RAW_GNSS_PRIMARY
    // The navigation filter: its own attitude on the pad, and 100 steps a
    // second for the flight loop (#1600; the step's cost in the [RAWGNSS] line)
    cfg.primary = true;
    cfg.min_step_s = 0.01;
    // and an epoch worked a slice a step, so the state the flight loop reads
    // keeps up while a sky is built and fused (RawGnssShadow::workJob): in one
    // pass 14 satellites held it 40 ms on the rig (r9), a sky of 30 ~90 ms
#if TR_RAW_NAV_P4
    cfg.epoch_slice_us = rx.epoch_slice_us;   // the receiver profile's (2500 us), or the bench's
#else
    cfg.epoch_slice_us = 2500.0;
#endif
    // and from the apogee call, position and velocity from GNSS and the
    // barometer alone (RawGnssShadow.h descent_imu_free; config.h: on unless
    // a build says TR_RAW_DESCENT_IMU_FREE=0)
    cfg.descent_imu_free = TR_RAW_DESCENT_IMU_FREE != 0;
    ESP_LOGI(TAG, "[RAWGNSS] descent: %s (TR_RAW_DESCENT_IMU_FREE)",
             cfg.descent_imu_free ? "GNSS and the barometer alone from the apogee call" : "IMU-coupled, as before");
#endif
#if TR_RAW_NAV_P4
    // The mosaic-only image's one filter (config.h): a restored flight's
    // start unsure for a reboot as long as the receiver's bring-up, with the
    // snapshot's accelerometer bias; the levelling's steady test only on
    // epochs that fused something (the receiver sends epochs with no
    // satellite under the chute); and act's attitude gate
    cfg.restore_pos_sigma_m = config::RAW_RESTORE_POS_SIGMA_M;
    cfg.restore_vel_sigma_mps = config::RAW_RESTORE_VEL_SIGMA_MPS;
    // #1769: the restore hold waits for the velocity's variance to fall under
    // the EKF row's EKF_VEL_VAR_OK; a restore that started under it would
    // release the fins at once, on the snapshot's speed
    static_assert(config::RAW_RESTORE_VEL_SIGMA_MPS * config::RAW_RESTORE_VEL_SIGMA_MPS >
                      4.0 * config::EKF_VEL_VAR_OK,
                  "a restored raw filter must start far outside the trusted velocity (#1769)");
    cfg.restore_att_sigma_deg = config::RAW_RESTORE_ATT_SIGMA_DEG;
    cfg.restore_seed_bias = true;
    cfg.level_on_fused_epochs = true;
    cfg.heading_gate = config::RAW_HEADING_GATE;
    // The flight safeguards (ReceiverProfileApply.h, one place for the image
    // and tools/raw_replay's --receiver mosaic): the Doppler change check,
    // GNSS's heading gain by how well the moment observes it, the turning
    // body's Doppler allowance, and the spinning body's (the exact attitude
    // transition, the change check's lever on the nose's own turn, the
    // carrier wind-up taken off each Doppler). None needs the antenna's
    // offset. The bench overrides below come after. The line ends with the
    // flight profile's epoch settings as the filter took them above, and says
    // when a bench define set any of them (its BENCH line says how).
#if TR_RAW_NAV_SDR
    // The gnss-sdr-dev image's (ReceiverProfileApply.h, as tools/raw_replay's
    // --receiver sdr): the same, with no carrier wind-up taken off (the
    // Goblin helix's k is not the board's antenna's) and the Doppler change
    // check standing down in the IMU-free descent (it has no IMU change to
    // hold the Dopplers against there: the RF rig's hil1, 2026-11-12)
    RAW_NAV_WHEN(RAW_IS_SDR)
    gnss_raw::applySdrFlightSafeguards(cfg);
#endif
#if TR_RAW_NAV_PX1105R && (!TR_RAW_NAV_SDR || TR_RAW_NAV_AUTO)
    RAW_NAV_WHEN(RAW_IS_PX)
    gnss_raw::applyPx1105rFlightSafeguards(cfg);   // the mosaic's set, with the PX1105R's antenna choices
#endif
#if !(TR_RAW_NAV_SDR || TR_RAW_NAV_PX1105R) || TR_RAW_NAV_AUTO
    RAW_NAV_WHEN(RAW_IS_MOSAIC)
    gnss_raw::applyMosaicFlightSafeguards(cfg);
#endif
#if defined(TR_BENCH_RAW_BUILD_LITE) || defined(TR_BENCH_RAW_SHARE_LOS) || defined(TR_BENCH_RAW_DOP_AVG) || \
    defined(TR_BENCH_RAW_SAT_CAP) || defined(TR_BENCH_RAW_CAP_MAX)
    const char* epochs_by = "BENCH defines, see the BENCH lines";
#else
    const char* epochs_by = "the flight profile";
#endif
    // The cap as the GNSS task's stage will build to: none (0: every
    // satellite), fixed, or governed between it and sat_cap_max -- governed
    // only where CapGovernor::on() says so (a cap, and a ceiling above it;
    // the stage builds every epoch here, external_build below)
    gnss_raw::CapGovernor::Config cap_gov;
    cap_gov.floor = cfg.sat_cap;
    cap_gov.ceiling = cfg.sat_cap_max;
    char cap_txt[96];
    if (cfg.sat_cap <= 0)
        snprintf(cap_txt, sizeof(cap_txt), "every satellite (no cap)");
    else if (gnss_raw::CapGovernor(cap_gov).on())
        snprintf(cap_txt, sizeof(cap_txt),
                 "at most %d satellites, up to %d while the filter keeps up (the cap governed)", cfg.sat_cap,
                 (int)cfg.sat_cap_max);
    else
        snprintf(cap_txt, sizeof(cap_txt), "at most %d satellites (the cap fixed)", cfg.sat_cap);
    ESP_LOGI(TAG, "[RAWGNSS] flight safeguards: Doppler change check %s (window %.1f s, attitude allowance %.0f deg, "
                  "%.0f deg about the vertical after a launch with no magnetometer heading, epoch %.0f and latch "
                  "%.0f sigmas, %s, the window %s) | heading share %s (full at %.1f m/s^2 over %.1f s, open past %.1f g within "
                  "%.1f s, %s) | turning body: Dopplers allow %.2f m along the nose and %.2f m across from %.1f "
                  "rad/s%s | spinning body: attitude transition %s, the change check's lever on %s (radial %.3f m), "
                  "wind-up %.2f cycles a turn taken off | epochs (%s): the cheaper build %s, the geometry %s with the "
                  "Doppler's prediction in %s, Dopplers in pairs %s (pair lag %.0f ms), %s",
             cfg.dv_check == gnss_raw::RawGnssShadow::kDvAct
                 ? "ACTING"
                 : (cfg.dv_check == gnss_raw::RawGnssShadow::kDvObserve ? "observing" : "off"),
             cfg.dv_window_s, cfg.dv_att_allow_deg, cfg.dv_hdg_unset_deg, cfg.dv_epoch_k, cfg.dv_latch_k,
             cfg.dv_ground ? "on the pad too" : "in flight only",
             cfg.dv_window_restart ? "starting over as a step's latch lets go" : "kept through a step's latch",
             cfg.ekf.hdg_obs_mode == gnss_raw::kHdgObsForce ? "by the horizontal specific force"
                                                             : (cfg.ekf.hdg_obs_mode == gnss_raw::kHdgObsOff ? "off"
                                                                                                             : "other"),
             cfg.ekf.hdg_obs_fh_mps2, cfg.ekf.hdg_obs_tau_s, cfg.ekf.hdg_obs_open_g, cfg.ekf.hdg_obs_open_hold_s,
             cfg.heading_obs_scope == gnss_raw::RawGnssShadow::kObsEverywhere ? "everywhere" : "in flight",
             cfg.rot_lever_axial_m, cfg.rot_lever_radial_m, cfg.rot_lever_min_rps,
             cfg.rot_lever_axial_m > 0.0 || cfg.rot_lever_radial_m > 0.0 ? "" : " (off)",
             cfg.ekf.att_exact ? "EXACT" : "first order",
             cfg.dv_lever_mode == 1 ? "the nose's own turn" : "the whole rate", cfg.dv_lever_radial_m, cfg.windup_k,
             epochs_by, cfg.meas.lite ? "ON" : "off", cfg.ekf.share_los ? "SHARED" : "per unit",
             cfg.ekf.rr_float ? "FLOAT" : "double",
             cfg.ekf.rr_pair_lag_s > 0.0 ? "ON" : (raw_pairs_asked ? "OFF (could not start: see above)" : "off"),
             cfg.ekf.rr_pair_lag_s * 1000.0, cap_txt);
    // The GNSS antenna's offset where the owner measured it (BLE cmd 81), in
    // the filter's frame by the mounting as it stands (rawAntennaPublish
    // brings a later change): every Doppler and pseudorange predicted at the
    // antenna, and what it could be off by in place of the bounds above.
    // Unknown leaves the filter as above.
    {
        const gnss_raw::AntennaOffset ant = gnss_raw::antennaOffsetInBody(antenna_cfg, b2r_active_R);
        gnss_raw::applyAntennaOffset(ant, cfg);
        if (ant.known)
            ESP_LOGI(TAG, "[RAWGNSS] antenna offset: %.3f, %.3f, %.3f m from the IMU (body FRD; board X %d, Y %d, "
                          "Z %d mm) | its Dopplers allow %.2f m along the nose and %.2f m across from %.1f rad/s, "
                          "the change check %.2f m | the offset's roll terms %s",
                     ant.b_m[0], ant.b_m[1], ant.b_m[2], (int)antenna_cfg.x_mm, (int)antenna_cfg.y_mm,
                     (int)antenna_cfg.z_mm, cfg.antenna_sigma_axial_m, cfg.antenna_sigma_radial_m,
                     cfg.antenna_min_rps, std::fmax(cfg.antenna_sigma_axial_m, cfg.antenna_sigma_radial_m),
                     cfg.ekf.lever_att_mode == gnss_raw::kLeverAttFuse      ? "FUSED"
                     : cfg.ekf.lever_att_mode == gnss_raw::kLeverAttObserve ? "observed"
                                                                            : "off");
        else
            ESP_LOGI(TAG, "[RAWGNSS] antenna offset: unknown (the turning body's bounds above)");
    }
#if TR_RAW_NAV_SDR
    // one band a system on the board (L1, E1-C, B1C): nothing to combine
#endif
#if TR_RAW_MULTIBAND && (!TR_RAW_NAV_SDR || TR_RAW_NAV_AUTO)
    // Each satellite's other bands with its L1 band's Doppler (config.h
    // TR_RAW_MULTIBAND): on the 2026-10-24 Goblin flight five satellites' L1
    // C/A or B1I Dopplers were 3-19 m/s off their other bands through the
    // boost, and the boost's de-weighting let them in; checked against the
    // other bands, the replayed boost attitude 2.0 -> 0.8 deg
    RAW_NAV_WHEN(RAW_IS_MOSAIC)
    {
    raw_mb_on = rawMbStart(rx, cfg.windup_k);
    ESP_LOGI(TAG, "[RAWGNSS] bands combined: %s (TR_RAW_MULTIBAND)",
             raw_mb_on ? "each satellite's other bands with its L1 band's Doppler" : "OFF (could not start: see above)");
    }
#endif
#if (!TR_RAW_MULTIBAND && !TR_RAW_NAV_SDR) || TR_RAW_NAV_AUTO
    RAW_NAV_WHEN(RAW_IS_PX)
    ESP_LOGI(TAG, "[RAWGNSS] bands combined: off, the L1 band's Dopplers alone (TR_RAW_MULTIBAND=0)");
#endif
#ifdef TR_BENCH_BOOST_SCREEN_G
    // bench (the CPU ladder, P1): the boost screen's threshold, g -- 0 screens
    // every epoch before the apogee call, its worst cost
    cfg.boost_screen_g = (double)(TR_BENCH_BOOST_SCREEN_G);
    ESP_LOGW(TAG, "[RAWGNSS] BENCH: the boost screen past %.1f g%s (TR_BENCH_BOOST_SCREEN_G)", cfg.boost_screen_g,
             cfg.boost_screen_g <= 0.0 ? " -- every epoch" : "");
#endif
#ifdef TR_BENCH_DV_CHECK
    // bench: the Doppler change check, 1 observing (counted, nothing held) or
    // 2 acting, at the flight safeguards' settings above, and on the pad too,
    // so its counts and its cost show on a still bench (the flight image acts
    // in flight only): what it costs the filter task a sky
    static_assert(TR_BENCH_DV_CHECK == 1 || TR_BENCH_DV_CHECK == 2,
                  "TR_BENCH_DV_CHECK is 1 (observe) or 2 (act)");
    cfg.dv_check = (uint8_t)(TR_BENCH_DV_CHECK);
    cfg.dv_ground = true;
    ESP_LOGW(TAG, "[RAWGNSS] BENCH: the Doppler change check %s, on the pad too: window %.1f s, attitude allowance "
                  "%.0f deg, epoch %.0f and latch %.0f sigmas (TR_BENCH_DV_CHECK)",
             cfg.dv_check == gnss_raw::RawGnssShadow::kDvAct ? "ACTING" : "observing", cfg.dv_window_s,
             cfg.dv_att_allow_deg, cfg.dv_epoch_k, cfg.dv_latch_k);
#endif
    // the robustness bench's hooks (P3), said at every boot of such an image
#if defined(TR_BENCH_RESTORE_SIM) && TR_BENCH_RESTORE_SIM
    ESP_LOGW(TAG, "[RAWGNSS] BENCH: a sim flight's snapshot is restored like a real flight's, every pyro dry "
                  "(TR_BENCH_RESTORE_SIM)");
#endif
#ifdef TR_BENCH_PANIC_FILTER_AT_S
    ESP_LOGW(TAG, "[RAWGNSS] BENCH: the filter's task aborts %d s after the filter runs in flight, every boot "
                  "(TR_BENCH_PANIC_FILTER_AT_S)",
             (int)(TR_BENCH_PANIC_FILTER_AT_S));
#endif
#ifdef TR_BENCH_RAW_STOP_AT_S
    ESP_LOGW(TAG, "[RAWGNSS] BENCH: the filter stops %d s into each flight, to be held and restarted "
                  "(TR_BENCH_RAW_STOP_AT_S)",
             (int)(TR_BENCH_RAW_STOP_AT_S));
#endif
#endif
    // #1626: the epochs are built in the GNSS task (rawGnssMeasTask), with a
    // stage of its own and two built epochs waiting at most, in PSRAM too
    cfg.external_build = true;
    auto alloc = [](size_t align, size_t bytes) {
        void* m = heap_caps_aligned_alloc(align, bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        return m != nullptr ? m : heap_caps_aligned_alloc(align, bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    };
    void* stage_mem = alloc(alignof(gnss_raw::RawGnssMeasStage), sizeof(gnss_raw::RawGnssMeasStage));
    void* built_mem = alloc(alignof(gnss_raw::BuiltEpoch), 2 * sizeof(gnss_raw::BuiltEpoch));
    void* epoch_mem = alloc(alignof(gnss_raw::TimedRawEpoch), sizeof(gnss_raw::TimedRawEpoch));
    if (stage_mem == nullptr || built_mem == nullptr || epoch_mem == nullptr)
    {
        ESP_LOGE(TAG, "[RAWGNSS] no memory for the GNSS task's stage (%u B) and epochs (%u B + %u B): not started",
                 (unsigned)sizeof(gnss_raw::RawGnssMeasStage), (unsigned)(2 * sizeof(gnss_raw::BuiltEpoch)),
                 (unsigned)sizeof(gnss_raw::TimedRawEpoch));
#if TR_RAW_NAV_P4
        rawNavGiveBack(mem, stage_mem, built_mem, epoch_mem);
#endif
        return;
    }
#if TR_RAW_NAV_P4
    {
        // The internal RAM left after the filter's blocks (PSRAM where it was
        // found; internal where not): its two tasks' stacks and the flight
        // task's come out of it next. Too little, and the filter does not
        // start rather than take the flight loop's room.
        const size_t largest = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        auto in = [](const void* p) { return esp_ptr_external_ram(p) ? "PSRAM" : "internal"; };
        ESP_LOGI(TAG, "[RAWGNSS] memory: filter %u B in %s, stage %u B in %s, built epochs %u B in %s, epoch "
                      "%u B in %s | internal %u B free, largest block %u B (floor %u B)",
                 (unsigned)n, in(mem), (unsigned)sizeof(gnss_raw::RawGnssMeasStage), in(stage_mem),
                 (unsigned)(2 * sizeof(gnss_raw::BuiltEpoch)), in(built_mem),
                 (unsigned)sizeof(gnss_raw::TimedRawEpoch), in(epoch_mem),
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL), (unsigned)largest,
                 (unsigned)config::RAW_INTERNAL_FLOOR_B);
        if (config::RAW_INTERNAL_PROBE)
        {
            // #1772 (the Beetle V2's S3: config.h): blocks the size of the
            // filter's two stacks taken, as its tasks are about to take them,
            // then given back -- the flight task's stack must still find one
            // block, with the margin free beside it
            void* s1 = heap_caps_malloc(config::RAW_FILTER_STACK_B, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
            void* s2 = heap_caps_malloc(config::RAW_MEAS_STACK_B, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
            const size_t largest_after = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
            const size_t free_after = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
            heap_caps_free(s2);
            heap_caps_free(s1);
            const bool room = RawNavPolicy::roomForFlightTask(s1 != nullptr && s2 != nullptr, largest_after,
                                                              free_after, config::FLIGHT_TASK_STACK_B,
                                                              config::RAW_INTERNAL_SLACK_B,
                                                              config::RAW_INTERNAL_MARGIN_B);
            ESP_LOGI(TAG, "[RAWGNSS] memory, with the filter's stacks out (%u B + %u B%s): internal %u B free, "
                          "largest block %u B; the flight task needs %u B in one block and %u B free",
                     (unsigned)config::RAW_FILTER_STACK_B, (unsigned)config::RAW_MEAS_STACK_B,
                     s1 != nullptr && s2 != nullptr ? "" : ", NOT BOTH HAD", (unsigned)free_after,
                     (unsigned)largest_after,
                     (unsigned)(config::FLIGHT_TASK_STACK_B + config::RAW_INTERNAL_SLACK_B),
                     (unsigned)(config::FLIGHT_TASK_STACK_B + config::RAW_INTERNAL_SLACK_B +
                                config::RAW_INTERNAL_MARGIN_B));
            if (!room)
            {
                ESP_LOGE(TAG, "[RAWGNSS] no room for the flight task's stack beside the filter's: not started");
                rawNavGiveBack(mem, stage_mem, built_mem, epoch_mem);
                return;
            }
        }
        else if (largest < config::RAW_INTERNAL_FLOOR_B)
        {
            ESP_LOGE(TAG, "[RAWGNSS] internal RAM's largest block %u B is under the %u B floor: not started",
                     (unsigned)largest, (unsigned)config::RAW_INTERNAL_FLOOR_B);
            rawNavGiveBack(mem, stage_mem, built_mem, epoch_mem);
            return;
        }
    }
#endif
    cfg.heading_mode = TR_HEADING_FIT;   // the heading from thrust (config.h)
#ifdef TR_BENCH_HEADING_PAD_SIGMA_DEG
    // bench: act's heading 1-sigma from launch where the pad's heading is the
    // magnetometer's (fused through its gates just before launch)
    cfg.heading_pad_sigma_deg = TR_BENCH_HEADING_PAD_SIGMA_DEG;
    ESP_LOGW(TAG, "[RAWGNSS] BENCH: act's heading 1-sigma from launch %.1f deg with the magnetometer's heading "
                  "(TR_BENCH_HEADING_PAD_SIGMA_DEG)",
             cfg.heading_pad_sigma_deg);
#endif
#ifdef TR_BENCH_HEADING_PAD_SIGMA_FALLBACK_DEG
    // bench: and without it (none, none calibrated, or none lately)
    cfg.heading_pad_sigma_fallback_deg = TR_BENCH_HEADING_PAD_SIGMA_FALLBACK_DEG;
    ESP_LOGW(TAG, "[RAWGNSS] BENCH: act's heading 1-sigma from launch %.1f deg without the magnetometer's heading "
                  "(TR_BENCH_HEADING_PAD_SIGMA_FALLBACK_DEG)",
             cfg.heading_pad_sigma_fallback_deg);
#endif
#ifdef TR_BENCH_HEADING_PAD_SIGMA_UNSET_DEG
    // bench: and where the pad fused no magnetometer heading at all
    cfg.heading_pad_sigma_unset_deg = TR_BENCH_HEADING_PAD_SIGMA_UNSET_DEG;
    ESP_LOGW(TAG, "[RAWGNSS] BENCH: act's heading 1-sigma from launch %.1f deg with no magnetometer heading at all "
                  "(TR_BENCH_HEADING_PAD_SIGMA_UNSET_DEG)",
             cfg.heading_pad_sigma_unset_deg);
#endif
#ifdef TR_BENCH_HEADING_HANDOFF_DEG
    cfg.heading_handoff_deg = TR_BENCH_HEADING_HANDOFF_DEG;       // bench: below 0, never handed over
    ESP_LOGW(TAG, "[RAWGNSS] BENCH: act hands the fit's heading over at a 1-sigma of %.1f deg%s "
                  "(TR_BENCH_HEADING_HANDOFF_DEG)",
             cfg.heading_handoff_deg, cfg.heading_handoff_deg < 0.0 ? " -- never" : "");
#endif
#ifdef TR_BENCH_HEADING_HANDOFF_UNSET_DEG
    cfg.heading_handoff_unset_deg = TR_BENCH_HEADING_HANDOFF_UNSET_DEG;   // bench: and with no magnetometer heading
    ESP_LOGW(TAG, "[RAWGNSS] BENCH: with no magnetometer heading act hands the fit's heading over at a 1-sigma of "
                  "%.1f deg%s (TR_BENCH_HEADING_HANDOFF_UNSET_DEG)",
             cfg.heading_handoff_unset_deg, cfg.heading_handoff_unset_deg < 0.0 ? " -- never" : "");
#endif
#ifdef TR_BENCH_HEADING_GATE_FULL
    // bench: act's attitude gate in flight -- 0 the heading's (C), 1 the whole
    // attitude from launch (A), 2 the heading's until the apogee call and the
    // whole attitude from it (H)
    static_assert(TR_BENCH_HEADING_GATE_FULL >= 0 && TR_BENCH_HEADING_GATE_FULL <= 2,
                  "TR_BENCH_HEADING_GATE_FULL is 0 (the heading's), 1 (full from launch) or 2 (full from the "
                  "apogee call)");
    cfg.heading_gate = (uint8_t)(TR_BENCH_HEADING_GATE_FULL);
    ESP_LOGW(TAG, "[RAWGNSS] BENCH: act's attitude gate: %s (TR_BENCH_HEADING_GATE_FULL=%d)",
             gnss_raw::RawGnssShadow::headingGateName(cfg.heading_gate), (int)(TR_BENCH_HEADING_GATE_FULL));
#endif
#ifdef TR_BENCH_LAUNCH_TILT_SIGMA_DEG
    cfg.heading_launch_tilt_sigma_deg = TR_BENCH_LAUNCH_TILT_SIGMA_DEG;   // bench: act's tilt floor at launch
    ESP_LOGW(TAG, "[RAWGNSS] BENCH: act lets the tilt's 1-sigma go to at least %.2f deg at launch "
                  "(TR_BENCH_LAUNCH_TILT_SIGMA_DEG)",
             cfg.heading_launch_tilt_sigma_deg);
#endif
    // what the filter flies, bench or not: a flight's console says it
    char vcheck_txt[112], screen_txt[80];
    if (cfg.vert_check_mps > 0.0 && cfg.vert_release_mps > 0.0)
        snprintf(vcheck_txt, sizeof(vcheck_txt),
                 "%.0f m/s on every epoch it can fit, and after a drop every epoch until one fits within %.0f",
                 cfg.vert_check_mps, cfg.vert_release_mps);
    else if (cfg.vert_check_mps > 0.0)
        snprintf(vcheck_txt, sizeof(vcheck_txt), "%.0f m/s on every epoch it can fit", cfg.vert_check_mps);
    else
        snprintf(vcheck_txt, sizeof(vcheck_txt), "off");
    if (cfg.boost_screen_g <= 0.0)
        snprintf(screen_txt, sizeof(screen_txt), "on every epoch before the apogee call");
    else
        snprintf(screen_txt, sizeof(screen_txt), "on boost epochs (past %.1f g within %.1f s) before the call",
                 cfg.boost_screen_g, cfg.boost_screen_window_s);
    ESP_LOGI(TAG, "[RAWGNSS] heading %s: %s; launch prior %.0f deg with the magnetometer's heading, %.0f with a stale "
                  "one, %.0f with none; tilt floor %.2f deg; the fit's hand-off %s, %s with no magnetometer heading "
                  "(until the apogee call); the vertical check %s; the boost screen %s",
             cfg.heading_mode == gnss_raw::RawGnssShadow::kHeadingAct       ? "ACT"
             : cfg.heading_mode == gnss_raw::RawGnssShadow::kHeadingObserve ? "observe"
                                                                            : "off",
             gnss_raw::RawGnssShadow::headingGateName(cfg.heading_gate), cfg.heading_pad_sigma_deg,
             cfg.heading_pad_sigma_fallback_deg, cfg.heading_pad_sigma_unset_deg, cfg.heading_launch_tilt_sigma_deg,
             cfg.heading_handoff_deg < 0.0 ? "never" : "at the fit's 1-sigma",
             cfg.heading_handoff_unset_deg < 0.0 ? "never" : "at the fit's 1-sigma", vcheck_txt, screen_txt);
    raw_shadow = new (mem) gnss_raw::RawGnssShadow(cfg);
    raw_meas = new (stage_mem) gnss_raw::RawGnssMeasStage(gnss_raw::RawGnssShadow::stageConfig(cfg));
    raw_meas_epoch = new (epoch_mem) gnss_raw::TimedRawEpoch();
    gnss_raw::BuiltEpoch* built = static_cast<gnss_raw::BuiltEpoch*>(built_mem);
    new (&built[0]) gnss_raw::BuiltEpoch();
    new (&built[1]) gnss_raw::BuiltEpoch();
    raw_built.attach(built);
#if TR_RAW_NAV_MOSAIC || TR_RAW_NAV_PX1105R
    // the receiver hands over only the epochs on the fused grid (the profile's
    // 100 ms of GPS time, or the bench's), from the GNSS task's first
    RAW_NAV_WHEN(!RAW_IS_SDR)
    sensor_collector.setGNSSRawEpochPeriodMs((uint32_t)llround(rx.fuse_epoch_period_s * 1000.0));
#endif
    if (xTaskCreatePinnedToCore(rawShadowTask, "Raw GNSS", config::RAW_FILTER_STACK_B, nullptr, 1, nullptr,
                                config::SENSOR_CORE) != pdPASS)
    {
        ESP_LOGE(TAG, "[RAWGNSS] task not created: shadow filter off");
#if TR_RAW_NAV_P4
        raw_built.attach(nullptr);
        raw_meas_epoch->~TimedRawEpoch();
        raw_meas->~RawGnssMeasStage();
        raw_shadow->~RawGnssShadow();
        raw_meas_epoch = nullptr;
        raw_meas = nullptr;
        raw_shadow = nullptr;
        rawNavGiveBack(mem, stage_mem, built_mem, epoch_mem);
#endif
        return;
    }
#if TR_RAW_NAV_P4
    // 6 KB: SBF decoding and a 128-entry store's eviction (512 B of it) on
    // top of the Beetle's 2 KB peak (the gnss-sdr-dev image's RTCM3
    // ephemerides into the same store: the same)
    if (xTaskCreatePinnedToCore(rawGnssMeasTask, "GNSS meas", config::RAW_MEAS_STACK_B, nullptr, 0, &raw_meas_task,
                                config::SENSOR_CORE) != pdPASS)
#else
    // 4 KB: it peaked under 2 KB of 6 on the rig (r14)
    if (xTaskCreatePinnedToCore(rawGnssMeasTask, "GNSS meas", 4096, nullptr, 0, &raw_meas_task,
                                config::SENSOR_CORE) != pdPASS)
#endif
    {
        ESP_LOGE(TAG, "[RAWGNSS] GNSS task not created: no raw epochs");
    }
    ESP_LOGI(TAG, "[RAWGNSS] %s on core %u, priority 1, %.0f steps/s (%u B in %s; %u B internal left, largest "
                  "block %u B); its epochs built in the GNSS task, priority 0 (%u B stage, %u B epochs)",
             cfg.primary ? "NAVIGATION filter" : "shadow filter", (unsigned)config::SENSOR_CORE,
             1.0 / cfg.min_step_s, (unsigned)n, where,
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
             (unsigned)sizeof(gnss_raw::RawGnssMeasStage), (unsigned)(2 * sizeof(gnss_raw::BuiltEpoch)));
#if TR_RAW_GNSS_PRIMARY
    ekf.attach(&raw_shadow_link);
#endif
#if TR_RAW_NAV_P4
    // A stop in flight keeps the last good state (a free INS, not healthy)
    // for the loop to restart from, not the pad's (raw_nav_adapter.h)
    ekf.setHoldLastGood(true);
    raw_nav_started = true;
#endif
}
#endif  // TR_RAW_GNSS_SHADOW

// ==========================================================================
// SECTION: Status LED
// ==========================================================================
// Two owners of the blue LED with a strict priority: while a boot cue (next
// section) is active it owns the pin outright and the heartbeat blip is
// suppressed rather than blended — a 40 ms blip inside a cue pattern would be
// a third pattern nobody defined.
static inline void triggerBlueLedFlash(uint32_t now_ms)
{
    if (boot_cue_active != BootCuePolicy::Cue::None) return;   // #1188: the cue owns blue
    gpio_set_level((gpio_num_t)(config::BLUE_LED_PIN), 1);
    blue_led_flash_active = true;
    blue_led_flash_end_ms = now_ms + (uint32_t)config::BLUE_LED_FLASH_MS;
}

static inline void serviceBlueLedFlash(uint32_t now_ms)
{
    if (!blue_led_flash_active)
    {
        return;
    }
    if ((int32_t)(now_ms - blue_led_flash_end_ms) >= 0)
    {
        // A flash armed just before a cue took the pin (the end-of-setup
        // flash, typically) must not switch the cue's blue off.
        if (boot_cue_active == BootCuePolicy::Cue::None)
        {
            gpio_set_level((gpio_num_t)(config::BLUE_LED_PIN), 0);
        }
        blue_led_flash_active = false;
    }
}

// ==========================================================================
// SECTION: Boot cue (#1188, #1176 decision 4)
// ==========================================================================
// Decision table and the reasoning behind it: boot_cue_policy.h. This is only
// the driver — recompute the cue from the board's CURRENT belief every tick,
// log each transition once, and own both LED pins while a cue is active.
static inline void noteOcSelfPowered()
{
    if (oc_self_powered) return;
    oc_self_powered = true;
    ESP_LOGW(TAG, "[BOOT CUE] the OC reports this session was self-powered from a "
                  "flight token — the previous session never ended cleanly");
}

static void serviceBootCue(uint32_t now_ms)
{
    using BootCuePolicy::Cue;
    const bool restored_in_progress = recovery_gate_active && rocket_state == INFLIGHT;
    const bool on_ground = (rocket_state == READY || rocket_state == PRELAUNCH ||
                            rocket_state == LANDED);
    const Cue cue = BootCuePolicy::cueFor(restored_in_progress, oc_self_powered, on_ground);

    if (cue != boot_cue_active)
    {
        switch (cue)
        {
            case Cue::RestoredFlight:
                ESP_LOGW(TAG, "[BOOT CUE] restored flight in progress — both LEDs solid");
                break;
            case Cue::SelfPoweredIdle:
                ESP_LOGW(TAG, "[BOOT CUE] self-powered session with no flight in progress "
                              "(state %u) — blue LED blinking until a launch or a "
                              "power-off; power-cycle from the app to clear",
                         (unsigned)rocket_state);
                break;
            case Cue::None:
                ESP_LOGI(TAG, "[BOOT CUE] cleared — the heartbeat owns the blue LED again");
                // Hand the pin back in the heartbeat's idle state. A flash it
                // tried to arm while the cue held the pin was never shown.
                gpio_set_level((gpio_num_t)(config::BLUE_LED_PIN), 0);
                blue_led_flash_active = false;
                break;
        }
        boot_cue_active = cue;
    }

    switch (cue)
    {
        case Cue::RestoredFlight:
            gpio_set_level((gpio_num_t)(config::RED_LED_PIN), 1);
            gpio_set_level((gpio_num_t)(config::BLUE_LED_PIN), 1);
            break;
        case Cue::SelfPoweredIdle:
            gpio_set_level((gpio_num_t)(config::RED_LED_PIN), 1);
            gpio_set_level((gpio_num_t)(config::BLUE_LED_PIN),
                           ((now_ms / config::BOOT_CUE_BLINK_HALF_MS) & 1U) ? 1 : 0);
            break;
        case Cue::None:
            break;
    }
}

// ==========================================================================
// SECTION: Calibration status publishing
// ==========================================================================
// Store a hard-iron calibration (calibrator counts) in the "mag_cal" NVS
// namespace: a verify pass, a forced save and an app push all write the same
// record.  cx/cy/cz are the calibration, the one the boot applies and the app
// keeps; mmc_cx/cy/cz are what the converter subtracts on an MMC5983MA board
// (zero on the others), for whoever reads the namespace.
static void magCalSaveNvs(int16_t cx, int16_t cy, int16_t cz, float R_uT, float res_uT)
{
    const bool mmc = magCalOnMmc();
    prefs.begin("mag_cal", false);
    prefs.putUChar("ver",    MAG_CAL_NVS_SCHEMA_VERSION);
    prefs.putBool ("done",   true);
    prefs.putShort("cx",     cx);
    prefs.putShort("cy",     cy);
    prefs.putShort("cz",     cz);
    prefs.putFloat("R_uT",   R_uT);
    prefs.putFloat("res_uT", res_uT);
    prefs.putInt  ("mmc_cx", mmc ? mag_cal_mmc::toMmcCounts(cx) : 0);
    prefs.putInt  ("mmc_cy", mmc ? mag_cal_mmc::toMmcCounts(cy) : 0);
    prefs.putInt  ("mmc_cz", mmc ? mag_cal_mmc::toMmcCounts(cz) : 0);
    prefs.end();
}

// Issue #132 — publish a one-shot status frame built from whatever the
// "mag_cal" NVS namespace currently holds.  Used by MAG_CAL_APPLY (after
// persisting a pushed cal) and MAG_CAL_READ (pure query) so the app sees
// the FC's stored cal without waiting for the 5 Hz cadence — and without
// needing the MagCalibrator object, which is in IDLE outside an active
// cal flow.
static void publishMagCalStatusFromNVS()
{
    MagCalStatusData s{};
    s.time_us = (uint32_t)esp_timer_get_time();

    Preferences p;
    p.begin("mag_cal", true);  // read-only
    const bool has_cal = p.isKey("ver") &&
                        p.getUChar("ver", 0) == MAG_CAL_NVS_SCHEMA_VERSION &&
                        p.getBool("done", false);
    if (has_cal)
    {
        s.sub_type        = MAG_CAL_SUB_APPLIED;
        s.offset_x        = (int16_t)p.getShort("cx", 0);
        s.offset_y        = (int16_t)p.getShort("cy", 0);
        s.offset_z        = (int16_t)p.getShort("cz", 0);
        const float R     = p.getFloat("R_uT",   0.0f);
        const float res   = p.getFloat("res_uT", 0.0f);
        s.field_R_uT_x10  = (uint16_t)lroundf(R   * 10.0f);
        s.residual_uT_x10 = (uint16_t)lroundf(res * 10.0f);
        s.reject_code     = MAG_CAL_OK;
    }
    else
    {
        s.sub_type = MAG_CAL_SUB_IDLE;
    }
    p.end();

    uint8_t buf[sizeof(MagCalStatusData)];
    memcpy(buf, &s, sizeof(buf));
    (void)enqueueI2STx(MAG_CAL_STATUS_MSG, buf, sizeof(buf));
}

// Issue #132 — publish the gyro + high-g sensor cal currently stored in NVS
// (namespace "cal") so the app can snapshot it after a pad cal and diff it on
// connect.  valid=0 when nothing is stored.
static void publishSensorCalFromNVS()
{
    SensorCalStatusData s{};

    Preferences p;
    p.begin("cal", true);  // read-only
    const bool has_hg = p.isKey("hgbx");
    const bool has_gyro = p.isKey("gx");
    if (has_hg || has_gyro)
    {
        s.valid  = 1;
        s.gyro_x = (int16_t)p.getShort("gx", 0);
        s.gyro_y = (int16_t)p.getShort("gy", 0);
        s.gyro_z = (int16_t)p.getShort("gz", 0);
        s.hg_x   = p.getFloat("hgbx", 0.0f);
        s.hg_y   = p.getFloat("hgby", 0.0f);
        s.hg_z   = p.getFloat("hgbz", 0.0f);
    }
    p.end();

    uint8_t buf[sizeof(SensorCalStatusData)];
    memcpy(buf, &s, sizeof(buf));
    (void)enqueueI2STx(SENSOR_CAL_STATUS_MSG, buf, sizeof(buf));
}

// #1629 — the low-g accelerometer's hand calibration (RocketComputerTypes.h,
// ACC_CAL_*).  tools/accel_cal_six_face.py turns the board through six faces,
// asks for a face window on each (BLE 78), solves the offset from them and
// writes it (BLE 76); BLE 77 reads it back.  A face window averages every
// low-g sample the drain hands over for ACC_FACE_WINDOW_US, in the board frame
// with no offset (SensorConverter::lowGBoardRaw), and the high-g reading of
// the same samples (highGBoardRaw), from which the apps fit the high-g's
// alignment to the low-g (HG_CAL_*, BLE 80).
struct AccFaceWindow
{
    bool     active = false;
    int64_t  t0_us = 0;
    double   sum[3] = {};
    double   sumsq[3] = {};
    double   hsum[3] = {};
    double   hsumsq[3] = {};
    uint32_t n = 0;
    uint8_t  state = ACC_FACE_IDLE;
    float    mean[3] = {};
    float    sd[3] = {};
    float    hmean[3] = {};
    float    hsd[3] = {};
};
static AccFaceWindow acc_face;

// The high-g's six-face alignment is stored ("hg_cal", HG_CAL_NVS_SCHEMA_VERSION).
static bool hgCalStored(Preferences& p, float m[9])
{
    if (!(p.isKey("ver") && p.getUChar("ver", 0) == HG_CAL_NVS_SCHEMA_VERSION && p.getBool("done", false)))
        return false;
    return p.getBytes("m", m, 9 * sizeof(float)) == 9 * sizeof(float);
}

static bool accCalStored(Preferences& p)
{
    return p.isKey("ver") && p.getUChar("ver", 0) == ACC_CAL_NVS_SCHEMA_VERSION && p.getBool("done", false);
}

// The low-g's status (AccelCalStatusData) and, after it, the high-g's
// (AccelCalHighGStatus): an out computer that knows only the first relays
// those 40 bytes, and the apps then know this link carries no high-g.
static void publishAccelCalStatus()
{
    AccelCalStatusFrame f{};
    AccelCalStatusData& s = f.lg;
    Preferences p;
    p.begin("acc_cal", true);  // read-only (boot creates the namespace)
    const bool stored = accCalStored(p);
    if (stored)
    {
        s.offset_mps2[0] = p.getFloat("ox", 0.0f);
        s.offset_mps2[1] = p.getFloat("oy", 0.0f);
        s.offset_mps2[2] = p.getFloat("oz", 0.0f);
    }
    p.end();
    s.flags = (uint8_t)((stored ? ACCF_STORED : 0u) | (sensor_converter.lowGOffsetApplied() ? ACCF_APPLIED : 0u));
    s.face_state = acc_face.state;
    for (int i = 0; i < 3; ++i)
    {
        s.face_mean_mps2[i] = acc_face.mean[i];
        s.face_sd_mps2[i] = acc_face.sd[i];
    }
    s.face_n = (uint16_t)(acc_face.n > 0xFFFFu ? 0xFFFFu : acc_face.n);

    AccelCalHighGStatus& h = f.hg;
    for (int i = 0; i < 3; ++i)
    {
        h.face_hg_mean_mps2[i] = acc_face.hmean[i];
        h.face_hg_sd_mps2[i] = acc_face.hsd[i];
    }
    float m[9];
    p.begin("hg_cal", true);
    const bool hg_stored = hgCalStored(p, m);
    p.end();
    float held[9];
    sensor_converter.highGAlignment(held);   // what the converter holds: identity when none
    memcpy(h.hg_matrix, held, sizeof(held));
    p.begin("cal", true);
    const bool has_bias = p.isKey("hgbx");
    h.hg_bias_src = has_bias ? p.getUChar("hgsrc", HG_BIAS_SRC_NONE) : HG_BIAS_SRC_NONE;
    p.end();
    h.hg_bias_mps2[0] = sensor_converter.highGBiasX();
    h.hg_bias_mps2[1] = sensor_converter.highGBiasY();
    h.hg_bias_mps2[2] = sensor_converter.highGBiasZ();
    h.hg_flags = (uint8_t)((hg_stored ? HGF_STORED : 0u) |
                           (sensor_converter.highGAlignmentApplied() ? HGF_APPLIED : 0u) |
                           (has_bias ? HGF_BIAS : 0u));
    uint8_t buf[sizeof(AccelCalStatusFrame)];
    memcpy(buf, &f, sizeof(buf));
    (void)enqueueI2STx(ACC_CAL_STATUS_MSG, buf, sizeof(buf));
}

static void accFaceAdd(const ISM6HG256Data& d)
{
    double v[3], h[3];
    sensor_converter.lowGBoardRaw(d, v);
    sensor_converter.highGBoardRaw(d, h);
    for (int i = 0; i < 3; ++i)
    {
        acc_face.sum[i] += v[i];
        acc_face.sumsq[i] += v[i] * v[i];
        acc_face.hsum[i] += h[i];
        acc_face.hsumsq[i] += h[i] * h[i];
    }
    acc_face.n++;
}

// The window's verdict: still (every axis's SD at most ACC_FACE_STILL_SD) and
// one g (|mean| within ACC_FACE_G_TOL of 9.80665), else failed -- its numbers
// are sent either way.
static void accFaceFinish()
{
    acc_face.active = false;
    double m2 = 0.0, sd_max = 0.0;
    for (int i = 0; i < 3; ++i)
    {
        const double n = acc_face.n > 0 ? (double)acc_face.n : 1.0;
        const double mean = acc_face.sum[i] / n;
        const double var = acc_face.sumsq[i] / n - mean * mean;
        const double sd = var > 0.0 ? sqrt(var) : 0.0;
        acc_face.mean[i] = (float)mean;
        acc_face.sd[i] = (float)sd;
        m2 += mean * mean;
        if (sd > sd_max) sd_max = sd;
        const double hmean = acc_face.hsum[i] / n;
        const double hvar = acc_face.hsumsq[i] / n - hmean * hmean;
        acc_face.hmean[i] = (float)hmean;
        acc_face.hsd[i] = (float)(hvar > 0.0 ? sqrt(hvar) : 0.0);
    }
    const double g = sqrt(m2);
    const bool ok = acc_face.n >= 100 && sd_max <= (double)ACC_FACE_STILL_SD &&
                    fabs(g - 9.80665) <= (double)ACC_FACE_G_TOL;
    acc_face.state = ok ? ACC_FACE_DONE : ACC_FACE_FAILED;
    ESP_LOGI(TAG, "[ACCCAL] face %s: mean (%.4f, %.4f, %.4f) m/s² |g| %.4f, SD max %.4f, %lu samples",
             ok ? "done" : "FAILED (moving, or not one g)", (double)acc_face.mean[0], (double)acc_face.mean[1],
             (double)acc_face.mean[2], g, sd_max, (unsigned long)acc_face.n);
    ESP_LOGI(TAG, "[ACCCAL] face high-g: mean (%.4f, %.4f, %.4f) m/s², SD (%.4f, %.4f, %.4f)",
             (double)acc_face.hmean[0], (double)acc_face.hmean[1], (double)acc_face.hmean[2],
             (double)acc_face.hsd[0], (double)acc_face.hsd[1], (double)acc_face.hsd[2]);
    publishAccelCalStatus();
}

// ==========================================================================
// SECTION: Pad calibration (#1600 phase 5)
// ==========================================================================
// The app's "Pad calibration" (BLE 75 -> PAD_CAL_PENDING + PadCalConfigData)
// does three things here:
//   - runs the gyro/accel window, as GYRO_CAL_CMD (the older app's command 21)
//     does: startSensorCal() is both;
//   - stores the GPS broadcast ionosphere the app read from the day's
//     navigation file (NVS "gnss": "iono", 8 B, and "ionoday"), for the
//     raw-GNSS filter, which judges its age by the receiver's date;
//   - restarts the pad average: the receiver's fixes from then until launch,
//     ellipsoidal, the reference of the raw-GNSS filter's pad survey (the
//     backup ionosphere, PadSurvey.h).  It is not the flight filter's
//     launch-site reference (ref_lat_rad...), which freezes two minutes
//     after the first fix wherever the rocket was then: restarting that
//     would move the flight filter's datum and the main-deploy backstop's
//     convergence, so the survey keeps its own.
// The app hears how it goes once a second on the ground (PAD_CAL_STATUS_MSG,
// relayed behind 0xD0) and at each change; the gyro/accel result itself
// still comes as SENSOR_CAL_STATUS_MSG when the window closes.
static uint8_t  pad_cal_state = PAD_CAL_IDLE;
static uint32_t pad_cal_start_ms = 0;
static uint16_t pad_cal_gravity_mg = 0;
static PadCalConfigData pad_cal_iono = {};   // the stored set (iono_gps_day 0: none)
static bool     pad_cal_status_due = false;  // send at the next pass, not in a second

// The pad average (pad_average.h): frozen at launch; a sim's reset opens a
// sim's freeze again and restarts any other (#1783).
static PadAvg::State pad_avg;

static void padAverageRestart()
{
    PadAvg::restart(pad_avg);
}

// Whether the add site takes this pass's fix: the receiver's own (a rig
// replay's too), never a sim's. The launch freeze reads the same flags.
static bool padAverageTakesFixes()
{
    return PadAvg::takesFixes(sensor_collector.isReplay(), sensor_collector.isSimActive(),
                              sim_flight_latched);
}

// One fix that passed the launch-site average's own gate (gnss_gate3_init),
// its height as the receiver gives it. #1790: the receiver's geoid separation
// (gnss_geoid_policy.h: the mosaic-G5's own, a known 0 for the PX1105R and the
// GNSS board) puts it on the ellipsoid; a fix without one is dropped (addFix).
static void padAverageAdd(double lat_rad, double lon_rad, double alt_m, uint32_t now_ms)
{
    if (pad_avg.frozen) return;
    float sep = 0.0f;
    const bool sep_known = sensor_collector.getGNSSGeoidSeparation(sep);
    PadAvg::addFix(pad_avg, lat_rad, lon_rad, alt_m, sep_known, sep, now_ms);
}

static bool padAverageLla(double lla[3], float* scatter_m, uint32_t* span_ms)
{
    return PadAvg::lla(pad_avg, lla, scatter_m, span_ms);
}

enum class SensorCalStart : uint8_t { Started, Busy, Refused };

// The gyro/accel window, for GYRO_CAL_CMD and the pad calibration alike.
static SensorCalStart startSensorCal()
{
    ESP_LOGI(TAG, "[CAL] Sensor calibration requested...");
    // #1110: the collector measures the window inside its IMU poll task.
    // #1114: the flight loop does not wait the ~10 s for it -- the request
    // is posted here and the answer is collected by the "Pad calibration
    // completion" block after the dispatch chain, so launch detection, the
    // EKF, the state machine and the deployment channels keep running
    // through the window.  A rocket that is flying, has flown, or has just
    // left the pad is refused: a tap that lands after ignition must never
    // open a window.
    const char* cal_refusal = sensor_cal::refusal(rocket_state, kinematics.launch_flag);
    if (cal_refusal != nullptr)
    {
        ESP_LOGW(TAG, "[CAL] Sensor calibration REFUSED: %s — previous calibration kept",
                 cal_refusal);
        publishSensorCalFromNVS();
        return SensorCalStart::Refused;
    }
    if (sensor_collector.calibrationInProgress())
    {
        // The open window answers for this tap too: its completion
        // publishes.  Publishing the stored cal now would resolve the app's
        // pending snapshot to the OLD values first.
        ESP_LOGW(TAG, "[CAL] Sensor calibration already running — request ignored");
        return SensorCalStart::Busy;
    }
    // With a six-face alignment in use the window measures the high-g's bias
    // after it (HG_CAL_*: high = M * h - b - o), and M stays.
    float hg_m[9];
    sensor_converter.highGAlignment(hg_m);
    if (!sensor_collector.startCalibration(config::ISM6HG256_ROT_Z_DEG,
                                           sensor_converter.highGAlignmentApplied() ? hg_m : nullptr))
    {
        // Not started: no IMU, poll task down, or a sim running — the
        // SENSORS/SIM line above says which.  Nothing changed; push the
        // stored result so the app's pending snapshot resolves to the values
        // the rocket is actually using.  The status frame carries no failure
        // field, so it reads as a re-send of the old calibration there.
        ESP_LOGE(TAG, "[CAL] Sensor calibration NOT STARTED — previous calibration kept "
                      "(the log line above says why)");
        publishSensorCalFromNVS();
        return SensorCalStart::Refused;
    }
    return SensorCalStart::Started;
}

// What the pad calibration's status says about a start.
static void padCalNoteStart(SensorCalStart r)
{
    if (r == SensorCalStart::Started)
    {
        pad_cal_state = PAD_CAL_RUNNING;
        pad_cal_start_ms = millis();
        pad_cal_gravity_mg = 0;
    }
    else if (r == SensorCalStart::Refused)
    {
        pad_cal_state = PAD_CAL_REFUSED;
    }
    // Busy: the open window's state stands
    pad_cal_status_due = true;
}

// And about the window's end (the completion section).
static void padCalNoteEnd(uint8_t state)
{
    if (pad_cal_state != PAD_CAL_RUNNING) return;
    pad_cal_state = state;
    const float g = sensor_collector.cal_gravity_mag;
    pad_cal_gravity_mg = (uint16_t)((g > 0.0f) ? fminf(65535.0f, g / 9.80665f * 1000.0f + 0.5f) : 0.0f);
    pad_cal_status_due = true;
}

static void padCalStoreIono(const PadCalConfigData& cfg)
{
    pad_cal_iono = cfg;
    prefs.begin("gnss", false);
    prefs.putBytes("iono", cfg.iono, sizeof(cfg.iono));
    prefs.putUShort("ionoday", cfg.iono_gps_day);
    prefs.end();
#if TR_RAW_GNSS_SHADOW
    RAW_NAV_WHEN(RAW_ON)
    rawShadowSetIono(cfg);
#endif
    ESP_LOGI(TAG, "[PADCAL] ionosphere of GPS day %u stored: alpha %d %d %d %d, beta %d %d %d %d",
             (unsigned)cfg.iono_gps_day, cfg.iono[0], cfg.iono[1], cfg.iono[2], cfg.iono[3],
             cfg.iono[4], cfg.iono[5], cfg.iono[6], cfg.iono[7]);
}

// setup_fc: the set the last pad calibration stored.
static void padCalLoadIono()
{
    Preferences p;
    p.begin("gnss", true);   // read-only
    PadCalConfigData cfg = {};
    const bool have = p.isKey("ionoday")
        && p.getBytes("iono", cfg.iono, sizeof(cfg.iono)) == sizeof(cfg.iono);
    cfg.iono_gps_day = have ? p.getUShort("ionoday", 0) : 0;
    p.end();
    if (!have || cfg.iono_gps_day == 0)
    {
        ESP_LOGI(TAG, "[PADCAL] no broadcast ionosphere stored");
        return;
    }
    pad_cal_iono = cfg;
#if TR_RAW_GNSS_SHADOW
    RAW_NAV_WHEN(RAW_ON)
    rawShadowSetIono(cfg);
#endif
    ESP_LOGI(TAG, "[PADCAL] broadcast ionosphere of GPS day %u from NVS", (unsigned)cfg.iono_gps_day);
}

// PAD_CAL_PENDING's payload has arrived.
static void padCalStart(const PadCalConfigData& cfg)
{
    ESP_LOGI(TAG, "[PADCAL] pad calibration requested (ionosphere: %s)",
             cfg.iono_gps_day != 0 ? "sent" : "none sent");
    if (cfg.iono_gps_day != 0) padCalStoreIono(cfg);
    const SensorCalStart r = startSensorCal();
    padCalNoteStart(r);
    if (r != SensorCalStart::Refused)
    {
        // the rocket is on its pad now: average from here
        padAverageRestart();
        ESP_LOGI(TAG, "[PADCAL] pad average restarted");
    }
}

// Once a second on the ground, and at each change.  Every pass calls it.
static void publishPadCalStatus(uint32_t now_ms)
{
    static uint32_t last_ms = 0;
    if (rocket_state == INFLIGHT) return;
    if (!pad_cal_status_due && last_ms != 0 && (now_ms - last_ms) < 1000U) return;
    pad_cal_status_due = false;
    last_ms = (now_ms == 0) ? 1 : now_ms;

    auto u16 = [](double v) -> uint16_t {
        return (uint16_t)((v > 0.0) ? fmin(65535.0, v + 0.5) : 0.0);
    };
    PadCalStatusData d = {};
    d.time_us = (uint32_t)micros();
    d.cal_state = pad_cal_state;
    if (pad_cal_state == PAD_CAL_RUNNING)
    {
        const uint32_t win = SensorCollector::calibrationWindowMs();
        const uint32_t el = now_ms - pad_cal_start_ms;
        d.cal_progress = (uint8_t)((el >= win) ? 99 : (el * 100U) / win);
    }
    else if (pad_cal_state == PAD_CAL_DONE || pad_cal_state == PAD_CAL_REJECTED)
    {
        d.cal_progress = 100;
    }
    d.cal_gravity_mg = pad_cal_gravity_mg;
    d.iono_gps_day = pad_cal_iono.iono_gps_day;
#if TR_RAW_GNSS_SHADOW
    RAW_NAV_WHEN(RAW_ON)
    d.flags |= PCS_RAW_GNSS;
    gnss_raw::ShadowPadStatus ps;
    uint32_t seq = 0;
    if (raw_shadow != nullptr && raw_shadow_link.pad.read(ps, seq))
    {
        if (ps.running) d.flags |= PCS_RUNNING;
        d.sats_tracked = ps.tracked;
        d.sats_no_eph = ps.no_eph;
        d.sats_settling = ps.settling;
        d.sats_corrected = ps.corrected;
        d.corr_rms_cm = u16((double)ps.corr_rms_m * 100.0);
        d.iono_source = ps.iono_source;
        if (ps.iono_age_known)
        {
            d.flags |= PCS_IONO_AGE;
            d.iono_age_days = ps.iono_age_days;
        }
        if (ps.running) d.pos_sigma_cm = u16((double)ps.pos_sigma_m * 100.0);
        if (ps.pad_mismatch) d.flags |= PCS_PAD_MISMATCH;
        if (ps.fix_suspect) d.flags |= PCS_FIX_SUSPECT;
    }
#endif
    double lla[3];
    float scatter = 0.0f;
    uint32_t span_ms = 0;
    if (padAverageLla(lla, &scatter, &span_ms))
    {
        static constexpr double kRad2Deg = 180.0 / M_PI;
        d.flags |= PCS_PAD;
        d.pad_fixes = (uint16_t)(pad_avg.n > 65535U ? 65535U : pad_avg.n);
        d.pad_secs = u16(span_ms / 1000.0);
        d.pad_scatter_cm = u16((double)scatter * 100.0);
        d.pad_lat_e7 = (int32_t)llround(lla[0] * kRad2Deg * 1e7);
        d.pad_lon_e7 = (int32_t)llround(lla[1] * kRad2Deg * 1e7);
        d.pad_alt_mm = (int32_t)llround(lla[2] * 1000.0);
    }
    if (pad_avg.frozen) d.flags |= PCS_PAD_FROZEN;
    (void)enqueueI2STx(PAD_CAL_STATUS_MSG, (const uint8_t*)&d, sizeof(d));
}

// ==========================================================================
// SECTION: Camera control (GoPro pulse, RunCam serial)
// ==========================================================================
// ── Camera power gate (CAM_ACT) — one writer, shared by both camera types ──
// The gate used to be poked from five scattered places, which is how a stop in
// GoPro/None mode could leave it latched high forever (camera powered, never
// recording — the reported symptom).  Route every change through here so
// camera_gate_on is always the truth, and so the GoPro shutter interlock has
// something honest to test.
//
// TR_BENCH_CAM_ON_WITH_FC (CMake -DTR_BENCH_CAM_ON_WITH_FC=1, a bench image
// whose version says "-bench"): the camera connector as a plain switched
// output that follows the flight computer. The gate goes up as this image
// boots and nothing turns it off, so whatever is on the connector is powered
// exactly while the FC is: the app's power-on and power-off switch it. Camera
// start/stop are ignored, so no shutter press or RunCam UART ever drives the
// signal pins into the load.
#if defined(TR_BENCH_CAM_ON_WITH_FC) && TR_BENCH_CAM_ON_WITH_FC
static constexpr bool kCamOnWithFc = true;
#else
static constexpr bool kCamOnWithFc = false;
#endif
static_assert(!kCamOnWithFc || config::RUNCAM_PWR_PIN >= 0,
              "TR_BENCH_CAM_ON_WITH_FC needs a board with a camera power gate");

static void cameraGateInit()
{
    if (config::RUNCAM_PWR_PIN < 0)
        return;
    gpio_set_direction((gpio_num_t)(config::RUNCAM_PWR_PIN), GPIO_MODE_OUTPUT);
    gpio_set_level((gpio_num_t)(config::RUNCAM_PWR_PIN), kCamOnWithFc ? 1 : 0);  // OFF at boot (on: see above)
    camera_gate_on = kCamOnWithFc;
    ESP_LOGI(TAG, "Camera gate pin %d configured (camera %s)",
             (int)config::RUNCAM_PWR_PIN,
             kCamOnWithFc ? "ON with the FC: TR_BENCH_CAM_ON_WITH_FC" : "OFF");
}

static void cameraGateSet(bool on)
{
    if (config::RUNCAM_PWR_PIN < 0)
        return;
    if (kCamOnWithFc && !on)
        return;  // held up for as long as the FC runs
    if (camera_gate_on == on)
        return;
    gpio_set_level((gpio_num_t)(config::RUNCAM_PWR_PIN), on ? 1 : 0);
    camera_gate_on = on;
    ESP_LOGI(TAG, "Camera gate %s", on ? "ON" : "OFF");
}

// ── GoPro control (short pull-to-ground on the shutter line) ──
// The pad is shared with RUNCAM_TX_PIN, so only one mode may own it; the claim
// below forces the pin back off the UART matrix to plain GPIO.  Open-drain is
// deliberate: level 1 on an OD pad is high-Z, which is the only release state
// that never sources current into a resistor-less V8 camera net (see config.h).
static void goproShutterPark()
{
    if (config::CAM_SHUTTER_PIN < 0)
        return;
    gpio_reset_pin((gpio_num_t)config::CAM_SHUTTER_PIN);
    gpio_set_direction((gpio_num_t)config::CAM_SHUTTER_PIN, GPIO_MODE_INPUT);
    // gpio_reset_pin leaves the pull-up enabled — remove it; even a weak pull
    // is a phantom-feed path on a line with no series resistor.
    gpio_set_pull_mode((gpio_num_t)config::CAM_SHUTTER_PIN, GPIO_FLOATING);
}

// Take the pad as an open-drain output, already released.  Only legal once the
// gate is up: until then the camera's ground floats and this pin is the wrong
// side of an open switch.
static void goproShutterClaim()
{
    if ((config::CAM_SHUTTER_PIN < 0) || !camera_gate_on)
        return;
    gpio_reset_pin((gpio_num_t)config::CAM_SHUTTER_PIN);
    // #1154 item 3: stage the RELEASED level BEFORE enabling the drive.
    // gpio_reset_pin() does not clear the pad's GPIO_OUT bit, and on the first
    // GoPro start after a cold boot nothing has written a level here yet — so
    // GPIO_OUT still holds its reset value 0.  Enabling OUTPUT_OD first
    // therefore drove the shutter line to ground for the microseconds until
    // the level write, briefly PRESSING the button this function exists to
    // release.  A level write on a non-output pad only stages GPIO_OUT, so
    // doing it first takes the pad from high-Z straight to OD-released.
    // Same pre-stage-then-enable order as safePyroOutputInit().
    gpio_set_level((gpio_num_t)config::CAM_SHUTTER_PIN, 1);  // OD high = released
    gpio_set_direction((gpio_num_t)config::CAM_SHUTTER_PIN, GPIO_MODE_OUTPUT_OD);
    gpio_set_pull_mode((gpio_num_t)config::CAM_SHUTTER_PIN, GPIO_FLOATING);
}

// THE interlock.  Asserting with the gate open does not press a button — on V8
// it bridges the open low-side switch and dumps the always-on camera rail
// through the P4 pad (config.h).  Refuse, loudly.
static void goproShutterAssert()
{
    if (config::CAM_SHUTTER_PIN < 0)
        return;
    if (!camera_gate_on)
    {
        ESP_LOGE(TAG, "GoPro shutter assert REFUSED — camera gate is off "
                      "(would bridge the open low-side switch)");
        return;
    }
    gpio_set_level((gpio_num_t)config::CAM_SHUTTER_PIN, 0);
}

static void goproShutterRelease()
{
    if (config::CAM_SHUTTER_PIN < 0)
        return;
    gpio_set_level((gpio_num_t)config::CAM_SHUTTER_PIN, 1);  // OD high = high-Z
}

// ── RunCam control (UART command to toggle recording) ──
// RunCam Split 4 power-button message toggles recording on/off.
static const uint8_t RUNCAM_PWR_CMD[] = {0xCC, 0x01, 0x01, 0xE7};
static constexpr uart_port_t RUNCAM_UART_PORT = UART_NUM_2;
static bool runcam_uart_ready = false;

// RCDEVICE feature bitfield from GET_DEVICE_INFO (0 until a probe succeeds).
// Bit 0x40 = explicit START_RECORDING support, which we prefer over the
// power-button toggle: on the bench unit the toggle only blips the LED without
// holding record, whereas START_RECORDING holds it (#234).
static constexpr uint16_t RUNCAM_FEAT_START_RECORDING = 0x0040;
// #1153 item 1: the matching stop capability, so the log can say whether the
// unit advertises it rather than leaving a silent stop unexplained.
static constexpr uint16_t RUNCAM_FEAT_STOP_RECORDING  = 0x0080;
static uint16_t runcam_features = 0;

static void runcamUartPark();    // defined below with runcamUartAttach
static void runcamUartAttach();

static void initRunCam()
{
    if (!config::USE_RUNCAM)
        return;

    // The camera power gate belongs to cameraGateInit() — both camera types
    // share it, so it is initialised once, before this, for either mode.

    // Init UART to RunCam via ESP-IDF driver (ready for when camera powers on)
    uart_config_t uart_cfg = {};
    uart_cfg.baud_rate  = (int)config::RUNCAM_BAUD;
    uart_cfg.data_bits  = UART_DATA_8_BITS;
    uart_cfg.parity     = UART_PARITY_DISABLE;
    uart_cfg.stop_bits  = UART_STOP_BITS_1;
    uart_cfg.flow_ctrl  = UART_HW_FLOWCTRL_DISABLE;
    uart_cfg.source_clk = UART_SCLK_DEFAULT;

    ESP_ERROR_CHECK(uart_param_config(RUNCAM_UART_PORT, &uart_cfg));
    ESP_ERROR_CHECK(uart_set_pin(RUNCAM_UART_PORT,
                                 (int)config::RUNCAM_TX_PIN,
                                 (int)config::RUNCAM_RX_PIN,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_ERROR_CHECK(uart_driver_install(RUNCAM_UART_PORT, 256, 256, 0, NULL, 0));

    runcam_uart_ready = true;
    // Camera is off at boot: park the pins immediately so the idle-high TX
    // can't phantom-feed it (battery cold-start fix, see config.h).
    runcamUartPark();
    ESP_LOGI(TAG, "RunCam UART ready on RX=%d TX=%d @ %lu baud (pins parked, camera OFF)",
             (int)config::RUNCAM_RX_PIN, (int)config::RUNCAM_TX_PIN,
             (unsigned long)config::RUNCAM_BAUD);
}

// #1153 item 1: RETIRED as a control path.  This is the power-button toggle;
// the start path abandoned it for START_RECORDING (#234, "only blips the LED
// without holding record") and the stop path now uses STOP_RECORDING, so
// nothing should reach for a command whose effect depends on what state the
// camera was already in.  Kept compiled (and referenced by the CRC note below)
// rather than deleted, because RUNCAM_PWR_CMD is the worked example that
// documents RunCamProbePolicy::crc8's expected output.
[[maybe_unused]] static void sendRunCamToggle()
{
    if (!config::USE_RUNCAM || !runcam_uart_ready)
        return;
    uart_write_bytes(RUNCAM_UART_PORT, RUNCAM_PWR_CMD, sizeof(RUNCAM_PWR_CMD));
    ESP_LOGI(TAG, "RunCam toggle sent");
}

// ── RunCam Device Protocol RX (issue #146) ──
// The camera-control command (RUNCAM_PWR_CMD, 0xCC 0x01 ...) is
// fire-and-forget: the camera sends no reply.  That's almost certainly
// why listening on the RX pin after a record/toggle command never
// showed anything.  GET_DEVICE_INFO (command 0x00) is the one request
// the camera always answers — a 5-byte reply with the protocol version
// and a feature bitfield.  Querying it both proves the RX wire works and
// tells us whether this camera supports explicit start/stop recording or
// only the power-button toggle (informs the #146 fix).

// GET_DEVICE_INFO request frame: header, command 0x00, CRC8.
static const uint8_t RUNCAM_DEVICE_INFO_CMD[] = {0xCC, 0x00, 0x60};

// The GET_DEVICE_INFO probe, split so the loop never waits on the camera
// (runcam_probe_policy.h): runCamProbeSend() writes the request,
// runCamProbePoll() reads what has arrived with a zero timeout.  The request in
// flight, when it went out, and its reply so far:
static bool     runcam_probe_out     = false;
static uint32_t runcam_probe_sent_ms = 0;
static RunCamProbePolicy::ReplyParser runcam_probe_reply;

// Drops stale boot chatter, then sends one GET_DEVICE_INFO.  Never blocks: the
// flush reads with a zero timeout, and 3 bytes always fit the 256-byte TX
// buffer.  With no UART nothing is sent and the window simply runs out empty.
// Also the RX-wire bench-test path for #146.
static void runCamProbeSend(uint32_t now_ms)
{
    runcam_probe_reply.reset();
    runcam_probe_out = true;
    runcam_probe_sent_ms = now_ms;
    if (!config::USE_RUNCAM || !runcam_uart_ready)
        return;

    uint8_t scratch[32];
    while (uart_read_bytes(RUNCAM_UART_PORT, scratch, sizeof(scratch), 0) > 0) {}

    uart_write_bytes(RUNCAM_UART_PORT, RUNCAM_DEVICE_INFO_CMD,
                     sizeof(RUNCAM_DEVICE_INFO_CMD));
}

// Feeds whatever reply bytes have arrived to the parser, with a zero timeout,
// and returns its state.  On the pass that makes it Valid, caches the feature
// bitfield in runcam_features.  Quiet otherwise (the start poll calls this on
// every pass of every window); the caller logs the final timeout.
static RunCamProbePolicy::ReplyParser::State runCamProbePoll()
{
    using State = RunCamProbePolicy::ReplyParser::State;
    if (!config::USE_RUNCAM || !runcam_uart_ready)
        return runcam_probe_reply.state();

    uint8_t chunk[16];
    while (runcam_probe_reply.state() == State::Pending)
    {
        const int n = uart_read_bytes(RUNCAM_UART_PORT, chunk, sizeof(chunk), 0);
        if (n <= 0) break;
        if (runcam_probe_reply.feed(chunk, (size_t)n) == State::Valid)
        {
            runcam_features = runcam_probe_reply.features();
            ESP_LOGI(TAG, "RunCam ALIVE — protocol v%u, features 0x%04X",
                     runcam_probe_reply.protocolVersion(), runcam_features);
            ESP_LOG_BUFFER_HEX(TAG, runcam_probe_reply.bytes(),
                               RunCamProbePolicy::kReplyLen);
        }
    }
    return runcam_probe_reply.state();
}

// START_RECORDING (CAMERA_CONTROL 0x03).  The unit advertises this (feature
// 0x40) and holds record on it, unlike the power-button toggle which only
// blips the LED (#234) — so the start path always uses this, even when the
// readiness probe never answered.
static void sendRunCamStartRecording()
{
    if (!config::USE_RUNCAM || !runcam_uart_ready)
        return;
    uint8_t rec[4] = {0xCC, 0x01, 0x03, 0x00};
    rec[3] = RunCamProbePolicy::crc8(rec, 3);
    uart_write_bytes(RUNCAM_UART_PORT, rec, sizeof(rec));
}

// STOP_RECORDING (CAMERA_CONTROL 0x04) — #1153 item 1.
//
// The stop path used to send RUNCAM_PWR_CMD, the power-button toggle, which is
// the very command the START path documents itself as avoiding: "on the bench
// unit the toggle only blips the LED without holding record" (#234).  A
// command that does not reliably HOLD record is not one that reliably ENDS it
// either, and the rail was cut 500 ms later regardless — so a unit that
// ignored the toggle had its power pulled mid-write, and one that honoured it
// got 500 ms to close a file the GoPro is given ten seconds for.
//
// 0x04 is also idempotent, which the toggle is not: re-sending a toggle that
// DID land turns the camera back on.  That is why this can be resent and the
// old command could not.
static void sendRunCamStopRecording()
{
    if (!config::USE_RUNCAM || !runcam_uart_ready)
        return;
    uint8_t rec[4] = {0xCC, 0x01, 0x04, 0x00};
    rec[3] = RunCamProbePolicy::crc8(rec, 3);
    uart_write_bytes(RUNCAM_UART_PORT, rec, sizeof(rec));
}

// ── UART park/attach around camera power (battery cold-start fix) ──
// V8 wires the UART pins straight to the connector (no series R — R30/R32
// are V9) and switches the camera's RETURN, so an idle-high TX phantom-feeds
// the "off" camera through its ESD diodes and its power-on-reset never sees
// a clean rise (see config.h).  Park both pins high-impedance (input, no
// pulls) whenever the camera is unpowered; attach the UART matrix only while
// the gate is up.  Nothing ever drives an unpowered camera.
static void runcamUartPark()
{
    if (!config::USE_RUNCAM || !runcam_uart_ready)
        return;
    gpio_reset_pin((gpio_num_t)config::RUNCAM_TX_PIN);
    gpio_reset_pin((gpio_num_t)config::RUNCAM_RX_PIN);
    gpio_set_direction((gpio_num_t)config::RUNCAM_TX_PIN, GPIO_MODE_INPUT);
    gpio_set_direction((gpio_num_t)config::RUNCAM_RX_PIN, GPIO_MODE_INPUT);
    // gpio_reset_pin leaves the pull-up enabled — remove it; even a weak
    // pull is a phantom-feed path on a resistor-less line.
    gpio_set_pull_mode((gpio_num_t)config::RUNCAM_TX_PIN, GPIO_FLOATING);
    gpio_set_pull_mode((gpio_num_t)config::RUNCAM_RX_PIN, GPIO_FLOATING);
}

// Reattach the UART matrix (same routing as init; safe to call when already
// attached — the stop path calls it unconditionally so an aborted start can
// never leave the pins parked when a toggle needs to transmit).
static void runcamUartAttach()
{
    if (!config::USE_RUNCAM || !runcam_uart_ready)
        return;
    uart_set_pin(RUNCAM_UART_PORT,
                 (int)config::RUNCAM_TX_PIN,
                 (int)config::RUNCAM_RX_PIN,
                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
}

// ── Generic camera start/stop (dispatches based on runtime_camera_type) ──
static void cameraStart(uint32_t now_ms)
{
    if (kCamOnWithFc)
    {
        ESP_LOGI(TAG, "Camera START ignored: the connector follows the FC (TR_BENCH_CAM_ON_WITH_FC)");
        return;
    }
    if (camera_recording) return;  // already recording
    if (runtime_camera_type == CAM_TYPE_GOPRO)
    {
        // Nothing may drive a camera whose ground is still floating, so both
        // signal pins are parked BEFORE the gate rises; the shutter pad is
        // claimed only after GOPRO_GATE_SETTLE_MS has bonded the camera's
        // return to board ground (serviceCameraStart, GoProSettle).
        runcamUartPark();
        goproShutterPark();
        camera_seq_type = CAM_TYPE_GOPRO;
        gopro_start_pressed = false;
        cameraGateSet(true);
        camera_recording = true;
        camera_start_power_ms = now_ms;
        camera_start_phase = CameraStartPhase::GoProSettle;
        camera_start_due_ms = now_ms + config::GOPRO_GATE_SETTLE_MS;
        ESP_LOGI(TAG, "Camera START (GoPro) — gate ON, shutter press in %lu ms",
                 (unsigned long)config::GOPRO_BOOT_MS);
    }
    else if (runtime_camera_type == CAM_TYPE_RUNCAM)
    {
        // No RunCam UART on this board (negative pins; setup_fc never installed
        // the driver). Refuse here, before anything is armed. Arming would walk
        // the whole probe / power-cycle ladder, about 30 s, against a UART that
        // never came up, report the camera engaged to the OC throughout, and
        // end on a blind START_RECORDING that goes nowhere.
        if ((config::RUNCAM_TX_PIN < 0) || (config::RUNCAM_RX_PIN < 0))
        {
            ESP_LOGW(TAG, "Camera START (RunCam) refused — this board has no RunCam UART");
            return;
        }
        // Attach the parked UART, power on, then poll for readiness from
        // serviceCameraStart so the flight task keeps feeding the watchdog
        // (#146).  The camera boots to IDLE and does NOT auto-record over
        // UART (#234); serviceCameraStart commands START_RECORDING as soon
        // as it answers GET_DEVICE_INFO.
        runcamUartAttach();
        camera_seq_type = CAM_TYPE_RUNCAM;
        cameraGateSet(true);
        camera_recording = true;
        runcam_features = 0;  // re-probe each power cycle; don't trust a stale cache
        camera_start_power_ms = now_ms;
        camera_power_retries_left = config::RUNCAM_POWER_RETRIES;
        camera_start_phase = CameraStartPhase::WaitingForBoot;
        camera_start_due_ms = now_ms + config::RUNCAM_BOOT_MIN_MS;
        camera_probe_deadline_ms = now_ms + config::RUNCAM_BOOT_MAX_MS;
        ESP_LOGI(TAG, "Camera START (RunCam) — UART attached, power ON, polling for boot...");
    }
}

static inline void serviceCameraStop(uint32_t now_ms);

// Queue a camera stop.  delay_ms = 0 (default) drives the first phase
// inline so the GPIO/UART action happens in this call (e.g. user manual
// stop).  delay_ms > 0 schedules — LANDED uses CAMERA_STOP_DELAY_MS to
// capture post-impact footage and to avoid stalling the i2s_tx_queue
// long enough to drop END_FLIGHT (#141).  Either way, the RunCam's 500 ms
// toggle-to-power-off step runs non-blockingly via serviceCameraStop().
static void cameraStop(uint32_t now_ms, uint32_t delay_ms = 0)
{
    if (kCamOnWithFc) return;  // the connector follows the FC, not the camera commands
    if (!camera_recording) return;                            // not recording
    // An immediate stop overtakes a scheduled one (the 30 s post-LANDED stop).
    // It used to be dropped as "already stopping", so an operator stop — or
    // the stop an OC power-off sends and then waits on — did nothing until
    // the schedule came due, and the OC's bounded wait could run out and cut
    // the rail just as the scheduled press went out.
    if (camera_stop_phase == CameraStopPhase::DelayBeforeStop && delay_ms == 0)
    {
        ESP_LOGI(TAG, "Camera stop brought forward — a scheduled stop was pending");
        camera_stop_due_ms = now_ms;
        serviceCameraStop(now_ms);
        return;
    }
    if (camera_stop_phase != CameraStopPhase::Idle) return;  // already stopping
    // A stop during the RunCam boot wait abandons the pending probe;
    // serviceCameraStop powers the camera off regardless.
    // For GoPro, a stop landing mid-press must release the shutter here and
    // now: leaving it held turns a short press into a long one (a different
    // gesture on the camera), and a LANDED stop would hold it for 30 s.
    if (camera_seq_type == CAM_TYPE_GOPRO &&
        camera_start_phase == CameraStartPhase::GoProPressStart)
    {
        goproShutterRelease();
        gopro_start_pressed = true;
        gopro_start_released_ms = now_ms;
    }
    camera_start_phase = CameraStartPhase::Idle;
    camera_stop_phase = CameraStopPhase::DelayBeforeStop;
    camera_stop_due_ms = now_ms + delay_ms;
    if (delay_ms > 0)
    {
        ESP_LOGI(TAG, "Camera STOP scheduled in %lu ms",
                 (unsigned long)delay_ms);
        return;
    }
    // Execute first phase immediately so the user-visible stop is sync.
    serviceCameraStop(now_ms);
}

static inline void serviceCameraStop(uint32_t now_ms)
{
    if (camera_stop_phase == CameraStopPhase::Idle) return;
    if ((int32_t)(now_ms - camera_stop_due_ms) < 0) return;

    // Every arm dispatches on camera_seq_type — the type this sequence was
    // ARMED with — so a camera-type push landing mid-stop cannot cross the
    // wires (the stop simply finishes under the type it was armed with; see
    // cameraWindDown and the 0xCB handler).
    if (camera_stop_phase == CameraStopPhase::DelayBeforeStop)
    {
        if (camera_seq_type == CAM_TYPE_GOPRO)
        {
            // Nothing to press if the gate never came up, or if the start
            // press never went out — pressing now would START a recording
            // instead of ending one.  Fall through to the tidy-up so nothing
            // is left latched on either way.
            if (!camera_gate_on || !gopro_start_pressed)
            {
                camera_stop_phase = CameraStopPhase::GoProFinalize;
                camera_stop_due_ms = now_ms;
                return;
            }
            // Too soon after the start press and the camera may swallow this
            // one — hold it back (config.h, GOPRO_MIN_RECORD_MS).
            const uint32_t since_start = now_ms - gopro_start_released_ms;
            if (since_start < config::GOPRO_MIN_RECORD_MS)
            {
                camera_stop_due_ms = gopro_start_released_ms + config::GOPRO_MIN_RECORD_MS;
                ESP_LOGI(TAG, "GoPro stop press held %lu ms — too soon after the start press",
                         (unsigned long)(config::GOPRO_MIN_RECORD_MS - since_start));
                return;
            }
            goproShutterAssert();
            ESP_LOGI(TAG, "GoPro stop press asserted (%u ms)",
                     (unsigned)config::GOPRO_STOP_PULSE_MS);
            camera_stop_phase = CameraStopPhase::GoProStopPress;
            camera_stop_due_ms = now_ms + config::GOPRO_STOP_PULSE_MS;
        }
        else if (camera_seq_type == CAM_TYPE_RUNCAM)
        {
            // A stop can land mid-retry (pins parked); reattach the UART
            // unconditionally so the toggle actually transmits.
            runcamUartAttach();
            // #1153 item 1: STOP_RECORDING, not the power-button toggle the
            // start path abandoned as blip-only (#234).  Resent like the start
            // is — 0x04 is idempotent, so a repeat is harmless, whereas a
            // repeated toggle would switch the camera back ON.
            sendRunCamStopRecording();
            camera_stop_resends_left = config::RUNCAM_STOP_RESENDS;
            ESP_LOGI(TAG, "RunCam STOP_RECORDING sent%s — %u resend(s), then "
                          "power-off in %lu ms (file finalize)",
                     (runcam_features & RUNCAM_FEAT_STOP_RECORDING)
                         ? "" : " (unit did not advertise 0x0080)",
                     (unsigned)config::RUNCAM_STOP_RESENDS,
                     (unsigned long)config::RUNCAM_FINALIZE_MS);
            camera_stop_phase = CameraStopPhase::RunCamStopSent;
            camera_stop_due_ms = now_ms + config::RUNCAM_RECORD_RESEND_MS;
        }
        else
        {
            // Type None — but the gate may still be up from an earlier
            // sequence.  This arm used to clear the flag and walk away, which
            // is how a camera ended up powered forever with the FC convinced
            // nothing was running.
            goproShutterPark();
            runcamUartPark();
            cameraGateSet(false);
            camera_recording = false;
            camera_stop_resends_left = 0;   // #1153
            camera_stop_finalizing   = false;  // #1153
            camera_stop_phase = CameraStopPhase::Idle;
        }
    }
    else if (camera_stop_phase == CameraStopPhase::GoProStopPress)
    {
        goproShutterRelease();
        ESP_LOGI(TAG, "GoPro stop press released — power-off in %lu ms (file finalize)",
                 (unsigned long)config::GOPRO_FINALIZE_MS);
        camera_stop_phase = CameraStopPhase::GoProFinalize;
        camera_stop_due_ms = now_ms + config::GOPRO_FINALIZE_MS;
    }
    else if (camera_stop_phase == CameraStopPhase::GoProFinalize)
    {
        // Park BEFORE the gate drops — the instant Q3 opens, the camera side
        // of this line floats toward VBATT and the pad must already be a
        // pull-less input (config.h).
        goproShutterPark();
        cameraGateSet(false);
        ESP_LOGI(TAG, "Camera STOP (GoPro) — powered off, shutter parked");
        camera_recording = false;
        camera_stop_resends_left = 0;   // #1153
        camera_stop_finalizing   = false;  // #1153
        camera_stop_phase = CameraStopPhase::Idle;
    }
    else  // RunCamStopSent
    {
        // #1153 item 1: drain the resends first, then wait out the finalize
        // window before the rail goes.  The old path cut power 500 ms after a
        // single toggle; the GoPro arm above has always been given
        // GOPRO_FINALIZE_MS to close its file, and cameraStop() is called with
        // CAMERA_STOP_DELAY_MS (30 s) at LANDED, so these seconds are inside a
        // wait the operator already serves.
        if (camera_stop_resends_left > 0)
        {
            camera_stop_resends_left--;
            sendRunCamStopRecording();
            camera_stop_due_ms = now_ms + config::RUNCAM_RECORD_RESEND_MS;
            return;
        }
        if (!camera_stop_finalizing)
        {
            camera_stop_finalizing = true;
            camera_stop_due_ms = now_ms + config::RUNCAM_FINALIZE_MS;
            return;
        }
        camera_stop_finalizing = false;
        runcamUartPark();  // park first: unpowered camera, nothing may feed it
        cameraGateSet(false);
        ESP_LOGI(TAG, "Camera STOP (RunCam) — powered off, pins parked");
        camera_recording = false;
        camera_stop_resends_left = 0;   // #1153
        camera_stop_finalizing   = false;  // #1153
        camera_stop_phase = CameraStopPhase::Idle;
    }
}

// Abandon whatever camera sequence is in flight and leave the hardware in the
// one safe state: gate off, both signal pins parked high-Z.  Called on a
// camera-type change (the old code let a RunCam sequence keep running — and
// keep driving the gate — after the type had been switched to GoPro) and on
// sim reset (which reset ~30 pieces of flight state but no camera state, so a
// simulated flight left a real camera powered and the start machine armed).
static void cameraAbortAndPowerOff(const char* why)
{
    const bool was_active = (camera_start_phase != CameraStartPhase::Idle) ||
                            (camera_stop_phase != CameraStopPhase::Idle) ||
                            camera_recording || camera_gate_on;
    camera_start_phase = CameraStartPhase::Idle;
    camera_stop_phase  = CameraStopPhase::Idle;
    // #1153: an abort supersedes a stop in progress — leaving these set would
    // let the next stop skip its resends or its finalize wait.
    camera_stop_resends_left = 0;
    camera_stop_finalizing   = false;
    goproShutterPark();
    runcamUartPark();
    cameraGateSet(false);
    camera_recording = false;
    camera_seq_type = CAM_TYPE_NONE;
    gopro_start_pressed = false;
    if (was_active)
        ESP_LOGW(TAG, "Camera sequence aborted, gate off, pins parked (%s)", why);
}

// End any camera sequence the way an operator stop does — stop press or
// STOP_RECORDING, then the finalize wait, THEN power off — for the paths that
// used to call cameraAbortAndPowerOff() on a live recording (sim reset,
// camera-type change, FC OTA).  Cutting the gate under a recording camera
// leaves a large file that was never closed, which is exactly what a bench
// run produced.  The stop machine dispatches on camera_seq_type, so it
// finishes under the type the sequence was armed with even after a type push.
// Only a sequence with nothing recording is aborted outright.
static void cameraWindDown(uint32_t now_ms, const char* why)
{
    if (camera_recording)
    {
        // cameraStop() brings a scheduled stop forward and leaves one that is
        // already pressing / closing the file to finish.
        if (camera_stop_phase == CameraStopPhase::Idle ||
            camera_stop_phase == CameraStopPhase::DelayBeforeStop)
            ESP_LOGI(TAG, "Camera stopping, file finalize before power-off (%s)", why);
        cameraStop(now_ms);
        return;
    }
    cameraAbortAndPowerOff(why);  // nothing recording; drop a stray gate
}

// True while a camera stop is still pressing / closing its file.
static inline bool cameraStopInProgress()
{
    return camera_stop_phase != CameraStopPhase::Idle;
}

// Drives the deferred RunCam start queued by cameraStart, serviced from the
// main loop so it can't stall the flight task into a watchdog reset (#146).
// The camera cold-boots and only answers UART once ready, so from BOOT_MIN_MS
// we poll GET_DEVICE_INFO every PROBE_INTERVAL_MS and command START_RECORDING
// the instant it answers (typically sooner than the old fixed 5 s wait).  If
// it never answers by BOOT_MAX_MS we record blind — the camera supports
// START_RECORDING, so that beats the record-less power toggle the old code
// fell back to.  START_RECORDING is fire-and-forget (no ACK), so we resend it
// a few times.  A probe never waits: its reply is read pass by pass, with a
// zero timeout, for up to RUNCAM_PROBE_READ_MS (runcam_probe_policy.h).
static inline void serviceCameraStart(uint32_t now_ms)
{
    if (camera_start_phase == CameraStartPhase::Idle) return;
    if ((int32_t)(now_ms - camera_start_due_ms) < 0) return;

    // ── GoPro arm ──  The gate is already up; all that remains is to let the
    // camera's return bond and boot, then press the shutter once.  Shares no
    // code with the RunCam probe / blind-record / power-cycle ladder below —
    // that machinery exists for a protocol a GoPro does not speak, and running
    // it against one only power-cycles the camera mid-boot.
    if (camera_seq_type == CAM_TYPE_GOPRO)
    {
        if (camera_start_phase == CameraStartPhase::GoProSettle)
        {
            goproShutterClaim();
            camera_start_phase = CameraStartPhase::GoProBoot;
            camera_start_due_ms = now_ms +
                ((config::GOPRO_BOOT_MS > config::GOPRO_GATE_SETTLE_MS)
                     ? (config::GOPRO_BOOT_MS - config::GOPRO_GATE_SETTLE_MS)
                     : 0U);
            return;
        }
        if (camera_start_phase == CameraStartPhase::GoProBoot)
        {
            goproShutterAssert();
            gopro_start_pressed = true;
            ESP_LOGI(TAG, "GoPro start press asserted %lu ms after gate ON (%u ms wide)",
                     (unsigned long)(now_ms - camera_start_power_ms),
                     (unsigned)config::GOPRO_PULSE_MS);
            camera_start_phase = CameraStartPhase::GoProPressStart;
            camera_start_due_ms = now_ms + config::GOPRO_PULSE_MS;
            return;
        }
        // GoProPressStart → release, and that is the whole sequence.
        // Deliberately NO resend: a shutter press is a TOGGLE, so a second
        // press would stop the recording.  Contrast the RunCam ResendRecord
        // arm below, where START_RECORDING is idempotent and resending is the
        // reliability fix.  Do not "helpfully" unify the two.
        goproShutterRelease();
        gopro_start_released_ms = now_ms;
        ESP_LOGI(TAG, "GoPro start press released — recording assumed ON "
                      "(no feedback channel; confirm on the camera)");
        camera_start_phase = CameraStartPhase::Idle;
        return;
    }
    if (camera_seq_type != CAM_TYPE_RUNCAM)
    {
        cameraAbortAndPowerOff("start serviced with no camera type");
        return;
    }

    if (camera_start_phase == CameraStartPhase::RetryOff)
    {
        // Off-time elapsed: reattach the UART and reapply power.  If launch
        // happened during the off-time, same rule as the probe path — no
        // blocking UART reads in boost, start blind immediately.
        runcamUartAttach();
        cameraGateSet(true);
        camera_start_power_ms = now_ms;
        if (rocket_state == INFLIGHT)
        {
            ESP_LOGW(TAG, "RunCam: launch during power-cycle retry — starting blind NOW");
            sendRunCamStartRecording();
            camera_record_resends_left = config::RUNCAM_RECORD_RESENDS;
            camera_start_phase = CameraStartPhase::ResendRecord;
            camera_start_due_ms = now_ms + config::RUNCAM_RECORD_RESEND_MS;
            return;
        }
        camera_start_phase = CameraStartPhase::WaitingForBoot;
        camera_start_due_ms = now_ms + config::RUNCAM_BOOT_MIN_MS;
        camera_probe_deadline_ms = now_ms + config::RUNCAM_BOOT_MAX_MS;
        ESP_LOGI(TAG, "RunCam: power reapplied — polling for boot again");
        return;
    }

    if (camera_start_phase == CameraStartPhase::WaitingForBoot)
    {
        ESP_LOGI(TAG, "RunCam boot grace elapsed — polling for UART readiness");
        camera_start_phase = CameraStartPhase::Probing;
        runcam_probe_out = false;  // a stop or abort can leave one behind
        // fall through and probe immediately (due is already <= now)
    }

    if (camera_start_phase == CameraStartPhase::Probing)
    {
        // #568: on launch detect, stop probing and start recording blind
        // immediately (fire-and-forget START_RECORDING — blind beats a camera
        // that never records).  A probe still out is dropped; its reply would
        // change nothing but the log line.
        const bool in_flight = (rocket_state == INFLIGHT);
        bool alive = false;
        if (in_flight)
        {
            runcam_probe_out = false;
        }
        else
        {
            // The probe used to block up to RUNCAM_PROBE_READ_MS (60 ms) per
            // try: a silent camera stopped the loop 60 ms in every 250 on the
            // pad (CENJARS 11-01, GTV Blue), and a probe already waiting when
            // the motor lit held launch detection with it.  Now the request
            // goes out on one pass and each later pass reads what has arrived
            // (runcam_probe_policy.h).
            using RunCamProbePolicy::Step;
            const auto reply = runcam_probe_out
                ? runCamProbePoll()
                : RunCamProbePolicy::ReplyParser::State::Pending;
            const Step step = RunCamProbePolicy::step(
                runcam_probe_out, reply, runcam_probe_sent_ms, now_ms,
                camera_probe_deadline_ms, config::RUNCAM_PROBE_READ_MS);
            if (step == Step::Send)
            {
                runCamProbeSend(now_ms);
                camera_start_due_ms = now_ms;  // read from the next pass on
                return;
            }
            if (step == Step::Wait)
            {
                camera_start_due_ms = now_ms;
                return;
            }
            runcam_probe_out = false;
            if (step == Step::NextProbe)
            {
                camera_start_due_ms = runcam_probe_sent_ms + config::RUNCAM_PROBE_INTERVAL_MS;
                return;  // keep polling
            }
            alive = (step == Step::Alive);  // else Silent
        }
        // Whole window silent on the pad: a DARK camera is parked +
        // power-cycled and retried before the blind fallback (battery
        // cold-start phantom feed — see config.h).  Gate off AND pins parked,
        // so nothing feeds the camera and its own load drains it during the
        // off-time.  A camera whose rail the OC sees drawing running current
        // booted and is only not answering: it keeps its power and records
        // blind, since a cut would end the recording it may already be making
        // (CENJARS 11-01, runcam_probe_policy.h silentAction).
        const bool cam_fresh = RunCamProbePolicy::camVerdictFresh(oc_cam_seen, oc_cam_ms, now_ms);
        const bool cam_running = cam_fresh && oc_cam_monitored && oc_cam_drawing;
        if (!alive && !in_flight &&
            RunCamProbePolicy::silentAction(camera_power_retries_left, cam_fresh,
                                            oc_cam_monitored, oc_cam_drawing)
                == RunCamProbePolicy::SilentAction::PowerCycle)
        {
            camera_power_retries_left--;
            runcamUartPark();
            cameraGateSet(false);
            camera_start_phase = CameraStartPhase::RetryOff;
            camera_start_due_ms = now_ms + config::RUNCAM_RETRY_OFF_MS;
            ESP_LOGW(TAG, "RunCam: no UART reply %lu ms after power-on, rail %s — "
                          "parked+power-cycling (%u retr%s left)",
                     (unsigned long)(now_ms - camera_start_power_ms),
                     (cam_fresh && oc_cam_monitored) ? "dark (OC monitor)"
                                                     : "not monitored",
                     (unsigned)camera_power_retries_left,
                     camera_power_retries_left == 1 ? "y" : "ies");
            return;
        }
        if (alive)
            ESP_LOGI(TAG, "RunCam ready %lu ms after power-on (feat 0x%04X%s)",
                     (unsigned long)(now_ms - camera_start_power_ms), runcam_features,
                     (runcam_features & RUNCAM_FEAT_START_RECORDING)
                         ? "" : " — START_RECORDING not advertised!");
        else if (in_flight)
            ESP_LOGW(TAG, "RunCam: launch during boot probe — starting blind NOW "
                          "(no blocking UART reads in boost)");
        else if (cam_running)
            ESP_LOGW(TAG, "RunCam: no GET_DEVICE_INFO reply in %lu ms, but its rail "
                          "draws running current (OC monitor) — recording blind, "
                          "camera stays powered (check RX wire to FC pin %d and the "
                          "camera's UART-control menu)",
                     (unsigned long)(now_ms - camera_start_power_ms),
                     (int)config::RUNCAM_RX_PIN);
        else
            ESP_LOGW(TAG, "RunCam: no GET_DEVICE_INFO reply in %lu ms — recording "
                          "blind (check RX wire to FC pin %d and the camera's "
                          "UART-control menu)",
                     (unsigned long)(now_ms - camera_start_power_ms),
                     (int)config::RUNCAM_RX_PIN);
        // Command record start deterministically — never the blip-only toggle.
        sendRunCamStartRecording();
        ESP_LOGI(TAG, "RunCam START_RECORDING sent (%s)", alive ? "probe OK" : "blind");
        camera_record_resends_left = config::RUNCAM_RECORD_RESENDS;
        camera_start_phase = CameraStartPhase::ResendRecord;
        camera_start_due_ms = now_ms + config::RUNCAM_RECORD_RESEND_MS;
        return;
    }

    // ResendRecord: re-issue START_RECORDING a few times (fire-and-forget).
    sendRunCamStartRecording();
    ESP_LOGI(TAG, "RunCam START_RECORDING resent (%u remaining)",
             (unsigned)(camera_record_resends_left - 1));
    if (--camera_record_resends_left == 0)
        camera_start_phase = CameraStartPhase::Idle;
    else
        camera_start_due_ms = now_ms + config::RUNCAM_RECORD_RESEND_MS;
}

// ==========================================================================
// SECTION: Heartbeat LED
// ==========================================================================
static inline void serviceHeartbeat(uint32_t now_ms)
{
    if ((now_ms - last_heartbeat_ms) < config::HEARTBEAT_INTERVAL_MS)
    {
        return;
    }
    last_heartbeat_ms = now_ms;

    // Ungated by flight state since #1137 item 1.  A state gate used to sit
    // ABOVE this line, so suppressing the in-flight beep also suppressed the
    // blue LED, and it did so for LANDED as well as INFLIGHT.  The other two
    // indicators carry nothing: RED_LED_PIN is driven HIGH once at boot and
    // never touched again, and serviceBlueLedFlash only renders what this
    // triggers.  So after touchdown the airframe went completely dark, and
    // LANDED is terminal (post_flight_lockout re-asserts it every pass), so it
    // stayed dark until a reboot — precisely when someone is out in a field
    // looking for it.
    triggerBlueLedFlash(now_ms);
}

// ── OTA rollback gate (#8 Phase 4 / Layer 4, #13) ─────────────────────────
// A freshly OTA-installed FC image boots in ESP_OTA_IMG_PENDING_VERIFY (rollback
// is enabled in sdkconfig). Unless we call esp_ota_mark_app_valid_cancel_rollback()
// the bootloader auto-reverts to the previous partition on the next reset — the
// safety net against a bad image. setup_fc() detects pending-verify at boot;
// fcMaybeMarkOtaValid() (called every flight-loop tick) confirms the image only
// after it has run the real flight loop stably for ~10 s. A broken image that
// boot-loops, hangs (WDT reset), or crashes never reaches the mark, so it rolls
// back. Mirrors the OC's maybeMarkOtaValid().
static bool fc_ota_pending_verify = false;

// ==========================================================================
// SECTION: Power hold latch (#848)
// ==========================================================================
// V9/V10 only (PWR_HOLD_PIN = -1 elsewhere): GPIO5 is the second anode of the
// D9 diode-OR into U30's enable, so driving it HIGH holds the FC's own power
// rail up regardless of the OC — the fix for #825, where any OC fault reset
// dropped the rail (R84/C105 give ~0.8 s) and the FC + all four pyro channels
// powered off mid-flight, ballistic. LOW and high-Z are electrically
// identical through the diode (an anode cannot pull the rail down), so this
// pin can only ever ADD power — every glitch is harmless, and "release" just
// hands control back to the OC's PWR_PIN.
//
// Assert = drive HIGH + gpio_hold_en. GPIO5 is an LP pad, and the LP_IOMUX
// pad hold survives every digital reset (panic/WDT/SW; IDF releases it only
// after deep-sleep wake) — so the FC's OWN crash mid-flight keeps the rail
// solid with zero gap, no boot-time race against the R84/C105 decay. The
// RTC_NOINIT flag mirrors the latch so boot can reconcile an inherited hold
// (pwr_hold_policy.h): keep it when the flight resumes or the OC is dead
// (downed-rocket GNSS tracker mode — battery pull to power off), release it
// when the OC is alive to take the rail back.
//
// Asserted at every INFLIGHT entry (enterInflight + the reboot-recovery
// restore), sims included — a sim exercises this mechanism harmlessly since
// release follows at sim landing/stop. Released at LANDED, at sim reset, and
// by boot reconciliation. NEVER asserted on the ground: with pyro armed on
// the pad an OC reset dropping the rail is SAFE (FC off = nothing fires),
// and an un-power-off-able ground state is an operator trap.
static constexpr uint32_t kPwrHoldMagic = 0x484F4C44;  // "HOLD"
RTC_NOINIT_ATTR static uint32_t pwr_hold_flag_rtc;
static bool pwr_hold_latched_at_boot = false;  // set in setup_fc before the pad is touched
// #848: boot (or landing) chose KeepHold because the OC was not answering —
// re-reconciled at runtime the moment out_ready latches, so a transient miss
// of the single boot probe (or the OC's own reboot racing ours) cannot leave
// the board un-power-off-able against a live OC. The tracker-mode keep only
// persists while the OC genuinely never answers.
static bool pwr_hold_orphan_keep = false;

static void pwrHoldAssert(const char* why)
{
    if (config::PWR_HOLD_PIN < 0) return;
    const gpio_num_t pin = (gpio_num_t)config::PWR_HOLD_PIN;
    // Configure first (no effect while a latched hold owns the pad), then
    // cycle the hold: after hold_dis the pad is already driven HIGH, so a
    // reboot-inherited latch hands over with no gap. gpio_set_direction also
    // re-muxes the pad off its MTDO reset default.
    gpio_set_direction(pin, GPIO_MODE_OUTPUT);
    gpio_set_level(pin, 1);
    gpio_hold_dis(pin);
    gpio_hold_en(pin);
    pwr_hold_flag_rtc = kPwrHoldMagic;
    ESP_LOGW(TAG, "[PWR] Power hold ASSERTED (%s) — FC rail latched through "
                  "OC resets and our own", why);
}

static void pwrHoldRelease(const char* why)
{
    if (config::PWR_HOLD_PIN < 0) return;
    const gpio_num_t pin = (gpio_num_t)config::PWR_HOLD_PIN;
    const bool was_latched = (pwr_hold_flag_rtc == kPwrHoldMagic);
    gpio_set_direction(pin, GPIO_MODE_OUTPUT);
    gpio_set_level(pin, 0);   // driven LOW == high-Z through D9: rail follows the OC
    gpio_hold_dis(pin);
    pwr_hold_flag_rtc = 0;
    if (was_latched)
    {
        ESP_LOGW(TAG, "[PWR] Power hold released (%s) — rail control back to the OC", why);
    }
}

// ==========================================================================
// SECTION: OTA boot validation
// ==========================================================================
static inline void fcMaybeMarkOtaValid()
{
    if (!fc_ota_pending_verify) return;
    static int64_t first_us = 0;                 // first tick after setup_fc() completed
    const int64_t now = esp_timer_get_time();
    if (first_us == 0) { first_us = now; return; }

    // #1123: elapsed time alone is not proof this image works. The FC has no
    // update path of its own — every image arrives through the OC — so an image
    // whose I2S TX config, I2C master poll or frame CRC is broken would tick
    // the loop happily for 10 s, cancel its own rollback, and permanently
    // remove BOTH the telemetry link and the only way to replace itself.
    // Requires the round trip the plan document specifies: out_ready (the OC
    // answered an I2C poll) and at least one I2S frame the OC accepted.
    // Re-evaluated every tick, so a slow OC bring-up only delays validation;
    // an image that never satisfies it stays PENDING_VERIFY and rolls back at
    // the next reset, which is the point.
    const uint32_t uptime_ms = (uint32_t)((now - first_us) / 1000LL);
    if (!FcOtaSessionPolicy::mayCancelRollback(uptime_ms, out_ready, i2s_tx_ok))
    {
        static bool waiting_logged = false;
        if (uptime_ms >= FcOtaSessionPolicy::kStableRunMs && !waiting_logged)
        {
            waiting_logged = true;
            ESP_LOGW(TAG, "[OTA] image ran %u ms but the OC link is not proven "
                          "(out_ready=%d i2s_tx_ok=%lu) — rollback stays armed "
                          "until both hold (#1123)",
                     (unsigned)uptime_ms, out_ready ? 1 : 0,
                     (unsigned long)i2s_tx_ok);
        }
        return;
    }
    const esp_err_t err = esp_ota_mark_app_valid_cancel_rollback();
    if (err == ESP_OK)
        ESP_LOGW(TAG, "[OTA] new image validated: %u ms stable AND the OC link is proven (out_ready, i2s_tx_ok=%lu); rollback cancelled (#1123)",
                 (unsigned)uptime_ms, (unsigned long)i2s_tx_ok);
    else
        ESP_LOGE(TAG, "[OTA] mark_app_valid_cancel_rollback failed: %s", esp_err_to_name(err));
    fc_ota_pending_verify = false;
}

// ==========================================================================
// SECTION: Hold-up supercap sense (#1409, V10/V11)
// ==========================================================================
// V_SCAP_ADC: R125/R126 (100 k / 100 k) halve V_SCAP onto SCAP_ADC_PIN (P4
// GPIO17 = ADC1_CH1), C143 100 nF at the pad. On the Beetle the same divider is
// the out computer's and it judges the cap itself (#1166); on the V10 and V11
// it lands here, so this reads it once a second and every FC_STATUS_MSG
// carries the latest reading (FcStatusData.scap_mv) to the out computer,
// which runs the same verdict and sends "scap" and "hu" to the app.
//
// The reads run in their own low-priority task on the sensor core, never in
// the flight task: adc_oneshot_read() holds a critical section for each
// conversion. The flight task only loads the latest field from an atomic when
// it builds the frame. setup_fc brings the ADC up and takes the first reading;
// app_main starts the task AFTER the flight task, like every task it makes,
// so its stack can never take the internal-RAM block the flight task needs
// (tinkerrocket-idf/tools/check_flight_task_first.py).
//
// ADC_ATTEN_DB_12 covers the pad to the 3.3 V rail, so no reading can clip
// (the cap terminates at 2.5 V = 1.25 V here, and the P4's narrower ranges
// are not characterised for this design); the curve-fitting calibration is
// per attenuation and, on the P4, per channel. Without eFuse calibration it
// reports no reading rather than an uncalibrated guess, as the Beetle's out
// computer does. Boards without the line (SCAP_ADC_PIN < 0) never start any
// of it and send FcStatusData without FCS_SCAP_SENSE.
static std::atomic<uint32_t>     scap_field{FCS_SCAP_NO_READING};  // FcStatusData.scap_mv
static bool                      scap_sense_ready = false;   // the ADC is up: app_main starts the task
static adc_oneshot_unit_handle_t scap_adc_unit = nullptr;
static adc_cali_handle_t         scap_adc_cali = nullptr;
static adc_channel_t             scap_adc_chan = ADC_CHANNEL_0;
static constexpr adc_atten_t     kScapAtten    = ADC_ATTEN_DB_12;

static bool initScapAdc()
{
    adc_unit_t unit = ADC_UNIT_1;
    if (adc_oneshot_io_to_channel(config::SCAP_ADC_PIN, &unit, &scap_adc_chan) != ESP_OK ||
        unit != ADC_UNIT_1)
    {
        ESP_LOGE(TAG, "[HOLDUP] GPIO%d is not an ADC1 pad — no V_SCAP (#1409)", config::SCAP_ADC_PIN);
        return false;
    }
    adc_oneshot_unit_init_cfg_t unit_cfg = {};
    unit_cfg.unit_id  = ADC_UNIT_1;
    unit_cfg.ulp_mode = ADC_ULP_MODE_DISABLE;
    if (adc_oneshot_new_unit(&unit_cfg, &scap_adc_unit) != ESP_OK)
    {
        ESP_LOGE(TAG, "[HOLDUP] ADC1 unit init failed — no V_SCAP (#1409)");
        return false;
    }
    adc_oneshot_chan_cfg_t chan_cfg = {};
    chan_cfg.atten    = kScapAtten;
    chan_cfg.bitwidth = ADC_BITWIDTH_DEFAULT;
    if (adc_oneshot_config_channel(scap_adc_unit, scap_adc_chan, &chan_cfg) != ESP_OK)
    {
        ESP_LOGE(TAG, "[HOLDUP] V_SCAP channel config failed (#1409)");
        return false;
    }
    adc_cali_curve_fitting_config_t cali_cfg = {};
    cali_cfg.unit_id  = ADC_UNIT_1;
    cali_cfg.chan     = scap_adc_chan;
    cali_cfg.atten    = kScapAtten;
    cali_cfg.bitwidth = ADC_BITWIDTH_DEFAULT;
    if (adc_cali_create_scheme_curve_fitting(&cali_cfg, &scap_adc_cali) != ESP_OK)
    {
        ESP_LOGE(TAG, "[HOLDUP] ADC calibration unavailable (no eFuse cal data?) — sending "
                      "no V_SCAP rather than an uncalibrated guess (#1409)");
        return false;
    }
    return true;
}

// One read: eight calibrated samples of the pad, averaged, as the field. The
// 50 k source is buffered by C143, so the averaging is only for the ADC's own
// noise.
static uint16_t readScapField()
{
    constexpr int kSamples = 8;
    int32_t mv_sum = 0;
    int taken = 0;
    for (int i = 0; i < kSamples; ++i)
    {
        int raw = 0, mv = 0;
        if (adc_oneshot_read(scap_adc_unit, scap_adc_chan, &raw) != ESP_OK) continue;
        if (adc_cali_raw_to_voltage(scap_adc_cali, raw, &mv) != ESP_OK) continue;
        mv_sum += mv;
        ++taken;
    }
    return scap_sense::fieldFromPinSamples(mv_sum, taken, config::SCAP_DIVIDER_RATIO);
}

static void scapSenseTask(void*)
{
    for (;;)
    {
        vTaskDelay(pdMS_TO_TICKS(config::SCAP_SAMPLE_PERIOD_MS));
        scap_field.store(readScapField(), std::memory_order_relaxed);
    }
}

// From setup_fc. The first read is made here, so the first FC_STATUS_MSG
// already carries a voltage; a failed bring-up leaves the field at
// FCS_SCAP_NO_READING with FCS_SCAP_SENSE still set, which the out computer
// reports as NO READING — a dead sense must not read as "no sense here".
static void startScapSense()
{
    if (config::SCAP_ADC_PIN < 0) return;
    if (!initScapAdc()) return;
    scap_sense_ready = true;
    const uint16_t first = readScapField();
    scap_field.store(first, std::memory_order_relaxed);
    if (first == FCS_SCAP_NO_READING)
        ESP_LOGW(TAG, "[HOLDUP] V_SCAP sense on GPIO%d (ADC1_CH%d): first read failed (#1409)",
                 config::SCAP_ADC_PIN, (int)scap_adc_chan);
    else
        ESP_LOGI(TAG, "[HOLDUP] V_SCAP sense on GPIO%d (ADC1_CH%d, x%.1f divider): %.2f V at boot, "
                      "read every %lu ms for the out computer (#1409)",
                 config::SCAP_ADC_PIN, (int)scap_adc_chan, (double)config::SCAP_DIVIDER_RATIO,
                 (double)first * 0.001, (unsigned long)config::SCAP_SAMPLE_PERIOD_MS);
}

// ==========================================================================
// SECTION: Boot setup
// ==========================================================================

// Boot progress, FC->OC over I2C during setup_fc only (FcBootStatusData).
//
// setup_fc() takes ~10 s — sensor bring-up, GNSS, servos — and none of it is
// visible to the operator today: NonSensorData (and with it sensor_health and
// rocket_state) is not transmitted until loop_fc() runs, so the OC's zeroed
// latest_non_sensor makes the app render rocket_state 0 == INITIALIZATION for
// the whole window.  "Flight computer off", "flight computer booting" and
// "flight computer in INITIALIZATION" are indistinguishable.  This announces
// each step as it STARTS, so a stall is visible as a step that stops advancing.
//
// Rides I2S, NOT the I2C command link, and that choice is load-bearing.
//
// Bench 2026-08-19: sent over I2C, only steps 3/4/5 ever arrived.  The OC
// defers its I2C SLAVE until it has seen 50 I2S DMA callbacks proving the FC is
// alive (out_computer main.cpp, `dma_cb_count > 50`), so for the first ~20 s of
// FC boot there is no slave on the bus at all and a master write goes nowhere.
// The steps that were lost are exactly the ones worth reporting — LINKS, NVS
// and the ~20 s SENSORS step — leaving the app on "waiting for flight
// computer" for almost the whole boot and then flashing through GNSS/servos in
// a couple of seconds.  I2S is up from the sender task onward, which is before
// every step below, and it reaches the same processFrame() dispatch via
// parseRxStream() -> handleReceivedFrame().
//
// Fire-and-forget: a failed enqueue must never hold up or abort boot, so the
// result is discarded.  The OC treats absence as "no boot info", not an error.
// FC_BOOT_STATUS_MSG is deliberately NOT one of the timestamped sensor types in
// the OC's dedup switch, so its payload is never misread as a time_us the way
// SNAPSHOT_MSG's magic would be.
// REPEATED, not one-shot, and that is the whole reason this works.
//
// Bench 2026-08-19, twice: steps 0/1/2 never reached the OC over EITHER
// transport.  All three fire inside the first ~250 ms of FC boot, when the link
// is still coming up — the OC has not enabled its I2C slave yet (it waits for
// 50 I2S DMA callbacks) and its I2S receiver has not locked onto the SOF sync.
// A single frame per transition is therefore lost precisely for the steps worth
// reporting, and the app sat on "waiting for flight computer" for the whole
// ~20 s sensor phase before flashing through GNSS/servos.
//
// So a task re-emits the CURRENT step every 500 ms until boot completes.  Any
// one lost frame stops mattering, and it is robust to whichever end is slow —
// no assumption about when either transport becomes reliable.
//
// elapsed_ms is the step's START time, not "now", so repeats are byte-identical.
// The app keys its dwell on the (step, elapsed, degraded) triple changing; a
// ticking elapsed_ms would re-arm that every 500 ms and the stall line could
// never appear.
static uint8_t  fc_boot_degraded = 0;   // sticky FCB_DEG_* bits for this boot
static volatile uint8_t  fc_boot_step_now = FCB_LINKS;
static volatile uint16_t fc_boot_step_started_ms = 0;
static volatile bool     fc_boot_reporting = false;

static void fcBootEmitOnce()
{
    // Rescue mode keeps reporting while it takes an update. The link is
    // reversed for the image then and the sender idles, so a report queued now
    // would only sit in front of the update's terminal status when it reverts.
    if (fc_ota_data_mode) return;
    FcBootStatusData s{};
    s.step       = fc_boot_step_now;
    s.degraded   = fc_boot_degraded;
    s.elapsed_ms = fc_boot_step_started_ms;
    (void)enqueueI2STx(FC_BOOT_STATUS_MSG, (uint8_t*)&s, sizeof(s));
}

static void fcBootStatus(uint8_t step, uint8_t degraded_bit = 0)
{
    fc_boot_degraded |= degraded_bit;
    fc_boot_step_now = step;
    // Saturate rather than wrap so a slow boot reads as "a long time".
    const uint32_t ms = time_ms();
    fc_boot_step_started_ms = (ms > 65535u) ? 65535u : (uint16_t)ms;
    fcBootEmitOnce();                       // immediate, for a warm link
    fc_boot_reporting = (step != FCB_COMPLETE);
}

// Re-emitter.  Exits once setup_fc reports FCB_COMPLETE — from then on
// NonSensorData carries the real state and the OC stops publishing boot keys.
static void fcBootReporterTask(void*)
{
    while (fc_boot_reporting)
    {
        vTaskDelay(pdMS_TO_TICKS(500));
        if (fc_boot_reporting) fcBootEmitOnce();
    }
    // One last COMPLETE so a listener that missed the transition still sees it.
    fcBootEmitOnce();
    vTaskDelete(nullptr);
}

// The OC's answer to GET_FLIGHT_SNAPSHOT: the one way a booting FC learns that
// it is in the middle of a flight (#104, #846, #1176). Asked by the normal
// boot after the servos, and by a rescue-mode candidate right after the links
// come up, which must not enter rescue mode while the OC could hand back a
// flight to resume (fc_rescue_policy.h).
struct OcSnapshotAnswer
{
    FlightSnapshotData snap;
    bool valid;                // a live, non-sim, in-flight snapshot to restore
    bool answered_no_flight;   // a definitive "no flight": a sim frame, a LANDED clear,
                               // or the OC saying it holds none
    bool refused_inflight;     // of those, an in-flight frame this FC won't restore
                               // (a sim flight, another snapshot VERSION): the OC's
                               // store still holds it, so the boot clears it
};

// attempts: 5 (~1.75 s while the OC does not answer) unless a caller asks fewer
static OcSnapshotAnswer fcAskOcForFlightSnapshot(int attempts = 5);

#if TR_RAW_NAV_AUTO
// #1765: the GNSS bring-up's late ask (TR_GNSSAuto::setFlightCheck), made only
// when the boot's early ask had no definitive answer, before the u-blox
// driver's search and before the second look. One attempt each, so an OC that
// never answers costs a boot little more than before. A definitive answer
// stops the asking, and the restore takes it as it takes the early one.
static bool s_boot_ask_definitive = false;
static OcSnapshotAnswer s_late_ask = {};
static bool fcFlightFoundLate()
{
    if (s_boot_ask_definitive) return false;
    const OcSnapshotAnswer a = fcAskOcForFlightSnapshot(1);
    if (a.valid || a.answered_no_flight)
    {
        s_boot_ask_definitive = true;
        s_late_ask = a;
    }
    return a.valid;
}
#endif

static OcSnapshotAnswer fcAskOcForFlightSnapshot(int attempts)
{
    OcSnapshotAnswer answer = {};
    FlightSnapshotData& snap = answer.snap;
    bool& valid = answer.valid;
    bool& answered_no_flight = answer.answered_no_flight;
    {
        // #364/#846: bounded retries instead of the old single-shot. The
        // both-reset case (pack brownout) is exactly when the one boot
        // probe misses — the OC is still bringing its I2C slave up — and
        // a silently-skipped recovery mid-descent is a ballistic. Five
        // attempts ~350 ms apart bound the extra boot time at ~1.75 s,
        // spent only while the OC is not answering. A failed or frameless
        // read gets an I2C_TX_RESYNC first (#402; the bus is idle here by
        // construction — nothing else polls during setup). A definitive
        // answer (flight_snapshot_answer.h: a restore, a sim refusal, the
        // OC's "no flight in progress", or a snapshot that is no flight to
        // restore) stops the retries; only transport failures and garbage
        // continue. An OC from before that answer stays silent when it
        // holds no flight, so on one every boot still spends the five
        // tries.
        const int kRecoveryAttempts = attempts > 0 ? attempts : 5;
        (void)out_ready;   // no longer a precondition — see below
        bool definitive = false;
        for (int attempt = 0; attempt < kRecoveryAttempts && !definitive;
             ++attempt) {
            if (attempt > 0) delay_ms(350);

            // Deliberately NOT gated on out_ready. That gate IS #364: a
            // single unretried boot probe, taken seconds earlier (the
            // servo wiggle alone can be 4.2 s), decided recovery was
            // impossible and the FC cold-started mid-descent. The ask
            // below is its own liveness test — if the OC is not up, the
            // read fails and we retry; if it is, we get the answer. No
            // second status query: re-probing would also pop the OC's
            // queued-command slot (CMD_REPEAT_LIMIT) for a reply this
            // path discards.

            // Send GET_FLIGHT_SNAPSHOT, then read the SNAPSHOT_MSG
            // response. The OC serves its RAM cache (#846) — seeded live
            // over I2S, or at boot from the NAND log stream — with the
            // V7/V8 MRAM slot as fallback.
            if (i2c_interface.sendMessage(GET_FLIGHT_SNAPSHOT, nullptr, 0) != ESP_OK) {
                ESP_LOGW(TAG, "[RECOVERY] Failed to send GET_FLIGHT_SNAPSHOT (attempt %d/%d)",
                         attempt + 1, kRecoveryAttempts);
                continue;
            }
            delay_ms(20);  // let OC service the request and queue the response

            constexpr size_t kRespFrameLen = 4 + 1 + 1 + sizeof(FlightSnapshotData) + 2;
            static_assert(kRespFrameLen == flight_snapshot_answer::kFrameLen,
                          "the FC reads exactly the frame the OC stages (#399)");
            // Read EXACTLY the staged frame size. The OC stages
            // kRespFrameLen bytes; under the V2 slave driver, clocking out
            // more than was staged underflows the TX path (the +16 "SOF
            // byte loss" slack was a V1-only defense and V2 keeps the SOF
            // at offset 0). Over-reading here is the inverse of the #88
            // status-path residue bug. Buffer keeps slack for the scan.
            uint8_t buf[kRespFrameLen + 16] = {};
            esp_err_t rerr = i2c_interface.masterRead(buf, kRespFrameLen, 100);
            if (rerr != ESP_OK) {
                ESP_LOGW(TAG, "[RECOVERY] I2C read for snapshot failed: %s (attempt %d/%d)",
                         esp_err_to_name(rerr), attempt + 1, kRecoveryAttempts);
                // The aborted read may have desynced the OC's slave TX
                // ring — ask it to reset before the next attempt (#402).
                (void)i2c_interface.sendMessage(I2C_TX_RESYNC, nullptr, 0);
                continue;
            }
            // #1139 item 1: this was a "defensive SOF scan" that could
            // never scan anything.  masterRead() fetches exactly
            // kRespFrameLen bytes into a buffer with 16 bytes of slack,
            // and the loop was bounded by sizeof(buf) — so off ran 1..16,
            // every one of them straddling the untouched zero tail where
            // the CRC cannot validate.  It was dead code for all off > 0,
            // i.e. for exactly the misalignment it was written to recover
            // from, while reading as though misalignment were handled.
            //
            // Since the read length equals the frame length, offset 0 is
            // the only offset that can hold a frame, so the scan is now
            // stated as the single check it always was.  (The [CFG READ]
            // path at the top of this file bounds by actual_read, and the
            // retired single-MCU mini bounded by `avail`; both read MORE than
            // one frame, which is what makes a scan meaningful there.  Reading extra bytes
            // here would change what the OC's slave TX ring is asked to
            // clock out mid-recovery, which is not a change to make on
            // this path.)
            bool frame_seen = false;
            {
                constexpr size_t off = 0;
                if (buf[off] == 0xAA && buf[off+1] == 0x55 &&
                    buf[off+2] == 0xAA && buf[off+3] == 0x55 &&
                    buf[off+4] == SNAPSHOT_MSG) {
                    uint8_t type = 0;
                    uint8_t payload[sizeof(FlightSnapshotData)] = {};
                    size_t  payload_len = 0;
                    if (TR_I2C_Interface::unpackMessage(
                            buf + off, kRespFrameLen,
                            type, payload, sizeof(payload),
                            payload_len, true) &&
                        type == SNAPSHOT_MSG &&
                        payload_len == sizeof(FlightSnapshotData)) {
                        memcpy(&snap, payload, sizeof(FlightSnapshotData));
                        const bool crc_ok = (snap.crc32 == computeSnapshotCRC(snap));
                        const flight_snapshot_answer::Verdict verdict =
                            flight_snapshot_answer::classify(snap, crc_ok);
                        answer.refused_inflight =
                            flight_snapshot_answer::refusedInflight(verdict, snap);
                        switch (verdict) {
                        case flight_snapshot_answer::Verdict::Restore:
                            valid = true;
                            definitive = true;
                            break;
                        case flight_snapshot_answer::Verdict::SimFlight:
#if TR_RAW_NAV_P4 && defined(TR_BENCH_RESTORE_SIM) && TR_BENCH_RESTORE_SIM
                            // Bench (P3, G8; refused on any image but the
                            // mosaic-only one, never flown): a sim flight
                            // stands in for a real one through a power cut
                            // or a crash. Restored like one, with the
                            // dry-fire latch set for it (setup_fc): no pyro
                            // output.
                            ESP_LOGW(TAG, "[RECOVERY] BENCH: a SIMULATED flight's snapshot, restored with every "
                                          "pyro dry (TR_BENCH_RESTORE_SIM)");
                            valid = true;
                            answer.refused_inflight = false;
                            definitive = true;
                            break;
#endif
                            // The dry-fire gate lives in isSimActive(),
                            // which a reboot resets — restoring here
                            // would fire real pyro outputs on bench
                            // igniters mid-sim.
                            ESP_LOGW(TAG, "[RECOVERY] Snapshot is from a SIMULATED flight — refusing restore");
                            answered_no_flight = true;
                            definitive = true;
                            break;
                        case flight_snapshot_answer::Verdict::NoFlight:
                            // The OC saying it holds no flight, or a
                            // snapshot that is no flight to restore: the
                            // FC's LANDED clear, or another VERSION's frame.
                            // The VERSION mismatch is the one worth a
                            // warning.
                            if (flight_snapshot_answer::isNoFlightAnswer(snap, crc_ok)) {
                                ESP_LOGI(TAG, "[RECOVERY] The out computer holds no flight in progress");
                            } else if (snap.version != FlightSnapshotData::VERSION &&
                                       snap.rocket_state == (uint8_t)INFLIGHT) {
                                ESP_LOGW(TAG, "[RECOVERY] Snapshot is version %u, this image reads %u — not restoring",
                                         snap.version, FlightSnapshotData::VERSION);
                            } else {
                                ESP_LOGI(TAG, "[RECOVERY] Snapshot is a cleared flight (state %u) — nothing to restore",
                                         snap.rocket_state);
                            }
                            answered_no_flight = true;
                            definitive = true;
                            break;
                        case flight_snapshot_answer::Verdict::Garbage:
                            // Keeps retrying: could be a torn TX ring.
                            ESP_LOGW(TAG, "[RECOVERY] Snapshot invalid (magic=0x%08lX state=%u crc=%s)",
                                     (unsigned long)snap.magic, snap.rocket_state,
                                     crc_ok ? "OK" : "FAIL");
                            break;
                        }
                        // The OC demonstrably answered — latch it for the
                        // #848/#859 hold reconciliation just below, which
                        // would otherwise inherit a stale false.
                        out_ready = true;
                        out_ready_last_ms = millis();   // #1137 item 9
                        frame_seen = true;
                    }
                }
            }
            if (!frame_seen) {
                // #1139 item 1: a read that COMPLETED but carried no
                // frame used to fall through in total silence — no log,
                // no RESYNC — so a desynced OC slave TX ring produced
                // kRecoveryAttempts identical quiet failures and the
                // flight was abandoned with nothing said. The failed-read
                // branch above already treats this as a desync signature;
                // a dry read is the same evidence.
                ESP_LOGW(TAG, "[RECOVERY] read OK but no SNAPSHOT frame "
                              "(first bytes %02X %02X %02X %02X %02X) — "
                              "asking the OC to reset its slave TX ring",
                         buf[0], buf[1], buf[2], buf[3], buf[4]);
                (void)i2c_interface.sendMessage(I2C_TX_RESYNC, nullptr, 0);
            }
        }
    }
    return answer;
}

// #773 step 2: what this BOARD says it is, as opposed to what this IMAGE
// was built for. Written once when the board is provisioned (BLE cmd 74)
// and untouched by an OTA, so it stays true across a reflash — which the
// version string and TR_BOARD_REV_STR cannot, both being properties of the
// image. Absent means unprovisioned, and that is reported as its own state
// rather than guessed at.
static void fcLoadProvisionedBoardRev()
{
    prefs.begin("board", true);   // read-only
    char raw[32] = {0};
    // getBytes, not a string API: TR_NVS has no getString, and the value
    // is stored as raw bytes by the provisioning command below. Bounded to
    // sizeof(raw) - 1 so the result is always NUL-terminated even if a
    // corrupt entry has no terminator of its own.
    if (prefs.isKey("rev"))
    {
        const size_t n = prefs.getBytes("rev", raw, sizeof(raw) - 1);
        raw[(n < sizeof(raw) - 1) ? n : sizeof(raw) - 1] = '\0';
    }
    prefs.end();
    board_identity::normalizeRev(raw, provisioned_board_rev,
                                 sizeof(provisioned_board_rev));
    if (provisioned_board_rev[0] != '\0')
    {
        const bool agrees = board_identity::revsMatch(provisioned_board_rev,
                                                      TR_BOARD_REV_STR);
        ESP_LOGI(TAG, "#773: board provisioned as %s; this image is built "
                      "for %s — %s",
                 provisioned_board_rev, TR_BOARD_REV_STR,
                 agrees ? "agree" : "*** MISMATCH ***");
        if (!agrees)
        {
            ESP_LOGE(TAG, "#773: this image was built for a different board "
                          "than the one it is running on. The board is the "
                          "authority here — the image's own version string "
                          "cannot tell you this, which is why the board is "
                          "provisioned separately.");
        }
    }
    else
    {
        ESP_LOGW(TAG, "#773: board not provisioned — no stored revision. "
                      "The app can only fall back to what this image "
                      "asserts (%s), which a wrong flash gets wrong.",
                 TR_BOARD_REV_STR);
    }
}

// #848: reconcile an inherited power hold once the flight state is known
// (pwr_hold_policy.h carries the decision table + rationale). Called at the
// end of setup_fc(), and by rescue mode, which knows the OC is alive and has
// no flight to hand back.
static void fcReconcilePowerHoldAtBoot()
{
    if (config::PWR_HOLD_PIN >= 0)
    {
        switch (PwrHoldPolicy::bootAction(pwr_hold_latched_at_boot,
                                          rocket_state == INFLIGHT,
                                          out_ready))
        {
            case PwrHoldPolicy::BootAction::Assert:
                pwrHoldAssert("reboot recovery");
                break;
            case PwrHoldPolicy::BootAction::Release:
                pwrHoldRelease("boot: flight over, OC alive");
                break;
            case PwrHoldPolicy::BootAction::KeepHold:
                // A latched hold with no recovered flight and no OC: this is a
                // downed rocket and we are its GNSS tracker. Deliberately NOT
                // released — battery pull is the power-off. If the OC answers
                // later (the boot probe is a single unretried query and the OC
                // may simply still be booting), the out_ready latch in the
                // status-poll path releases this.
                pwr_hold_orphan_keep = true;
                ESP_LOGE(TAG, "[PWR] Power hold KEPT: previous flight did not "
                              "resolve and the OC is not answering. Holding our "
                              "own rail for recovery tracking; disconnect the "
                              "battery to power off (auto-releases if the OC "
                              "comes back).");
                break;
            case PwrHoldPolicy::BootAction::None:
                // Defensive: the RTC flag and the LP-pad hold register are
                // separate LP-domain state — a brownout can scramble the flag
                // while the hold register keeps the pad latched. Releasing
                // costs nothing here (LOW == high-Z through D9) and self-heals
                // a phantom latch; pwrHoldRelease only logs when the flag was
                // actually set, so cold boots stay quiet.
                pwrHoldRelease("boot: no hold expected");
                break;
        }
    }
}

// ==========================================================================
// SECTION: Rescue mode (fc_rescue_policy.h)
// ==========================================================================
// An FC whose setup_fc() stalls or crash-loops cannot take an update, because
// the OTA relay is served only from loop_fc(). The policy header has the
// reasoning; this is the driver: the record, the setup watchdog, the OC check,
// and (with the OTA handlers, further down) the loop that serves the relay.
//
// The record lives in RTC memory like the #848 hold flag: it survives the
// panic, watchdog and software resets a crash loop or the setup watchdog
// produces. A power-on leaves it random, which atBoot() never trusts.
RTC_NOINIT_ATTR static FcRescuePolicy::Record fc_rescue_rtc;
#if TR_RAW_NAV_P4
// The mosaic-only image's crash-loop count for its one filter
// (raw_nav_policy.h CrashRecord): crash resets in a row, kept the same way.
RTC_NOINIT_ATTR static RawNavPolicy::CrashRecord raw_crash_rtc;
#endif
static FcRescuePolicy::BootDecision fc_rescue_boot = {};  // this boot's decision
static bool fc_rescue_mode = false;     // setup_fc() stopped after the links; app_main runs fcRescueTask
static esp_timer_handle_t fc_setup_watchdog = nullptr;

static FcRescuePolicy::ResetClass fcRescueResetClass(esp_reset_reason_t r)
{
    switch (r)
    {
        // A person or the supply restarted the board. A power cycle is how an
        // operator leaves rescue mode, so these always start the counts over.
        case ESP_RST_POWERON:
        case ESP_RST_BROWNOUT:
        case ESP_RST_EXT:
        case ESP_RST_USB:
        case ESP_RST_JTAG:
        case ESP_RST_PWR_GLITCH:
        case ESP_RST_DEEPSLEEP:
        case ESP_RST_SDIO:
            return FcRescuePolicy::ResetClass::FreshStart;
        // The previous boot ended itself: a panic, a watchdog, or esp_restart().
        // The FC calls esp_restart() in two places only, the setup watchdog and
        // an installed update, and the update clears the counts first.
        default:
            return FcRescuePolicy::ResetClass::Abnormal;
    }
}

// The counts belong to one image. Its partition names it: an update always
// lands in the other slot, and a rollback runs from the other slot too.
static uint32_t fcRescueImageId()
{
    const esp_partition_t* running = esp_ota_get_running_partition();
    return running ? (uint32_t)running->address : 0u;
}

// setup_fc() has run FcRescuePolicy::kSetupStallMs without finishing. Runs in
// the esp_timer task, so it fires however the main task is stuck (a driver
// spinning, a blocked semaphore) for as long as the scheduler runs; a hang with
// interrupts off is the interrupt watchdog's. Never fires in a working boot:
// the longest legitimate setup is under half the window, and it is disarmed
// the moment setup finishes or rescue mode takes over.
static void fcSetupWatchdogFired(void*)
{
    ESP_LOGE(TAG, "[RESCUE] setup still running after %u s, on boot step %u "
                  "(started %u ms after reset): stalled, not slow. Restarting; "
                  "the next boot comes up in rescue mode so the out computer "
                  "can deliver a firmware update.",
             (unsigned)(FcRescuePolicy::kSetupStallMs / 1000U),
             (unsigned)fc_boot_step_now, (unsigned)fc_boot_step_started_ms);
    fc_rescue_rtc = FcRescuePolicy::onSetupStall(fc_rescue_rtc);
    esp_restart();
}

static void fcSetupWatchdogStop()
{
    if (fc_setup_watchdog == nullptr) return;
    (void)esp_timer_stop(fc_setup_watchdog);
    (void)esp_timer_delete(fc_setup_watchdog);
    fc_setup_watchdog = nullptr;
}

// First thing in setup_fc(), after the pyro pins are safe: decide, count this
// boot before it has the chance to fail, and arm the setup watchdog.
static void fcRescueAtBoot()
{
    using namespace FcRescuePolicy;
    const esp_reset_reason_t rst = esp_reset_reason();
    fc_rescue_boot = atBoot(fc_rescue_rtc, fcRescueResetClass(rst), fcRescueImageId());
    fc_rescue_rtc = fc_rescue_boot.record;
    if (fc_rescue_boot.mode == BootMode::RescueCandidate)
    {
        ESP_LOGW(TAG, "[RESCUE] rescue-mode candidate: %s",
                 fc_rescue_boot.reason == Reason::SetupStalled
                     ? "the previous boot stalled in setup"
                     : "the last boots never ran the flight loop for a minute");
    }
    else if (fc_rescue_rtc.unproven_boots > 1)
    {
        ESP_LOGW(TAG, "[RESCUE] boot %u in a row that has not yet run the flight "
                      "loop for %u s (rescue mode after %u)",
                 (unsigned)fc_rescue_rtc.unproven_boots,
                 (unsigned)(kProvenRunMs / 1000U), (unsigned)kMaxUnprovenBoots);
    }

    esp_timer_create_args_t args = {};
    args.callback = fcSetupWatchdogFired;
    args.name = "setup_wd";
    if (esp_timer_create(&args, &fc_setup_watchdog) != ESP_OK ||
        esp_timer_start_once(fc_setup_watchdog, (uint64_t)kSetupStallMs * 1000ULL) != ESP_OK)
    {
        ESP_LOGE(TAG, "[RESCUE] setup watchdog not armed: a stalled setup will "
                      "not restart into rescue mode on its own this boot");
        fcSetupWatchdogStop();
    }
}

// loop_fc() has run FcRescuePolicy::kProvenRunMs: this image boots. Clears the
// counts, so a crash later in the field starts again from one.
static inline void fcMaybeMarkBootProven()
{
    static bool done = false;
    if (done) return;
    static int64_t first_us = 0;
    const int64_t now = esp_timer_get_time();
    if (first_us == 0) { first_us = now; return; }
    if (!FcRescuePolicy::provenAfter((uint32_t)((now - first_us) / 1000LL))) return;
    done = true;
    fc_rescue_rtc = FcRescuePolicy::onProven(fc_rescue_rtc);
#if TR_RAW_NAV_P4
    raw_crash_rtc = RawNavPolicy::crashOnProven(raw_crash_rtc);   // and the filter's crash-loop count
#endif
    ESP_LOGI(TAG, "[RESCUE] flight loop ran %u s: boot proven, rescue counts cleared",
             (unsigned)(FcRescuePolicy::kProvenRunMs / 1000U));
}

// The OUT_STATUS_QUERY payload while the sensors are not running: only the
// compile-time half (full scales and chip rotations), at format 1, so the OC
// applies none of the fields this boot has no values for. A normal boot sends
// the full payload on its first query and overwrites all of it.
static OutStatusQueryData fcRescueStatusQuery()
{
    OutStatusQueryData q = {};
    q.ism6_low_g_fs_g  = config::ISM6_LOW_G_FS_G;
    q.ism6_high_g_fs_g = config::ISM6_HIGH_G_FS_G;
    q.ism6_gyro_fs_dps = config::ISM6_GYRO_FS_DPS;
    q.ism6_rot_z_cdeg  = (int16_t)lroundf(config::ISM6HG256_ROT_Z_DEG * 100.0f);
    q.mmc_rot_z_cdeg   = (int16_t)lroundf(config::MMC5983MA_ROT_Z_DEG * 100.0f);
    q.format_version   = 1;
    return q;
}

// Is the OC there? One self-contained status exchange, as setup_fc()'s boot
// probe does it (query, then the read of its own answer), retried with the
// #402 slave resync in between because an FC reset mid-read can leave the OC's
// slave TX ring out of step. The OC answers every query it receives. Nothing is
// dispatched from here: a command the OC happens to be serving only reaches the
// #1105 session gate, exactly as at the normal boot probe.
static bool fcRescueOcAnswers()
{
    constexpr int kAttempts = 10;   // ~3.5 s: the OC is normally long up (only the FC reset)
    const OutStatusQueryData q = fcRescueStatusQuery();
    for (int attempt = 0; attempt < kAttempts; ++attempt)
    {
        if (attempt > 0) delay_ms(350);
        if (i2c_interface.sendMessage(OUT_STATUS_QUERY,
                                      reinterpret_cast<const uint8_t*>(&q),
                                      sizeof(q)) != ESP_OK)
            continue;
        delay_ms(10);   // let the OC stage its 96-byte response
        uint8_t buf[COMBINED_READ_SIZE] = {};
        if (i2c_interface.masterRead(buf, COMBINED_READ_SIZE, 50) == ESP_OK)
        {
            uint8_t type = 0;
            uint8_t payload[OUT_STATUS_PAYLOAD_BYTES] = {};
            size_t  len = 0;
            if (TR_I2C_Interface::unpackMessage(buf, OUT_STATUS_FRAME_BYTES, type,
                                                payload, sizeof(payload), len, true) &&
                type == OUT_STATUS_RESPONSE && len >= 1)
            {
                if (payload[0] != 0) { out_ready = true; out_ready_last_ms = millis(); }
                if (len >= 2) oc_cmd_gate.observe(payload[1]);   // #1105
                i2c_query_ok++;
                return true;
            }
        }
        i2c_query_fail++;
        (void)i2c_interface.sendMessage(I2C_TX_RESYNC, nullptr, 0);   // #402
    }
    return false;
}

// Right after the links and the OTA receiver are up, which is all rescue mode
// needs. Returns true when this boot is rescue mode, and setup_fc() then
// returns at once.
static bool fcRescueTryEnter()
{
    using namespace FcRescuePolicy;
    if (fc_rescue_boot.mode != BootMode::RescueCandidate) return false;

    // Never at the cost of a flight: the OC must be alive and have no flight to
    // hand back. That is the same ask the normal boot makes before it resumes
    // a flight, and a refusal here falls through to that normal boot.
    OcCheck oc = {};
    oc.answered = fcRescueOcAnswers();
    if (oc.answered)
    {
        ESP_LOGI(TAG, "[RESCUE] asking the out computer for a flight in progress "
                      "(the [RECOVERY] lines that follow are that ask)");
        oc.flight_to_resume = fcAskOcForFlightSnapshot().valid;
    }
    if (!mayEnterRescue(fc_rescue_boot, oc))
    {
        fc_rescue_rtc = onRescueRefused(fc_rescue_rtc);
        ESP_LOGW(TAG, "[RESCUE] rescue mode refused: %s. Booting normally.",
                 !oc.answered ? "the out computer is not answering, so it could not "
                                "relay an update and may be holding a flight"
                              : "the out computer holds a flight in progress, which "
                                "the normal boot resumes");
        return false;
    }

    fcSetupWatchdogStop();
    fc_rescue_mode = true;
    fcBootStatus(FCB_RESCUE);   // repeated every 500 ms by fcBootReporterTask from here on
    ESP_LOGW(TAG, "========================================");
    ESP_LOGW(TAG, "[RESCUE] RESCUE MODE: %s. The flight software is not started:",
             fc_rescue_boot.reason == Reason::SetupStalled
                 ? "the previous boot stalled in setup"
                 : "the last boots never ran the flight loop for a minute");
    ESP_LOGW(TAG, "[RESCUE] no sensors, GNSS, servos, camera, state machine or pyro.");
    ESP_LOGW(TAG, "[RESCUE] Serving firmware updates through the out computer only.");
    ESP_LOGW(TAG, "[RESCUE] An update or a power cycle ends it.");
    ESP_LOGW(TAG, "========================================");

    // The camera's safe state, as a normal boot leaves it: gate off, shutter
    // high-Z. Nothing else is configured.
    cameraGateInit();
    goproShutterPark();
    // FC_IDENTITY carries the provisioned revision; the app checks a picked
    // image against it before a byte is sent.
    fcLoadProvisionedBoardRev();
    // The OC answered and holds no flight, so a hold latched by a previous
    // flight is handed back to it (pwr_hold_policy.h: OC alive -> Release).
    fcReconcilePowerHoldAtBoot();
    return true;
}

static void setup_fc()
{
    // Ensure NVS is initialised (ESP-IDF on ESP32-P4 may not auto-init)
    esp_err_t nvs_err = nvs_flash_init();
    if (nvs_err == ESP_ERR_NVS_NO_FREE_PAGES || nvs_err == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        nvs_flash_erase();
        nvs_err = nvs_flash_init();
    }

    ESP_LOGI(TAG, "NVS init: %s", esp_err_to_name(nvs_err));

    // OTA boot-state check (#8 Layer 4). A just-OTA'd image boots PENDING_VERIFY;
    // arm the rollback gate so fcMaybeMarkOtaValid() confirms it only after a
    // stable run. A normal USB-flashed image is UNDEFINED here, so this is a no-op.
    {
        const esp_partition_t* running = esp_ota_get_running_partition();
        esp_ota_img_states_t st = ESP_OTA_IMG_UNDEFINED;
        if (running && esp_ota_get_state_partition(running, &st) == ESP_OK &&
            st == ESP_OTA_IMG_PENDING_VERIFY)
        {
            fc_ota_pending_verify = true;
            ESP_LOGW(TAG, "[OTA] running PENDING_VERIFY image (partition '%s' @ 0x%08x); "
                          "rollback armed until ~10 s stable run",
                     running->label, (unsigned)running->address);
        }
    }

    // The flight task runs continuously and starves IDLE tasks on CPU 1, so we
    // stop the WDT monitoring IDLE cores (idle_core_mask = 0) — IDLE starvation
    // here is normal, not a fault. The flight task itself IS subscribed
    // (esp_task_wdt_add) and resets the WDT each ~1 ms iteration.
    // #261: trigger_panic = true so that if loop_fc() ever stalls past the 5 s
    // timeout (deadlock, wedged peripheral), the WDT panics → reboot → snapshot
    // / reboot-recovery, instead of only logging and leaving the highest-priority
    // core-1 task hung and the vehicle dead.
    // #1142 item 3: one definition of the normal budget, shared with the OTA
    // window that temporarily widens it — so the two cannot drift and a
    // restored timeout is always the one setup() actually chose.
    fcWdtSetTimeoutMs(kFcWdtNormalMs);

    // Quiet the IDF gpio driver — each gpio_config() (CS pins, INT pins,
    // pyro pins) prints a multi-field INFO line that drowns the rest of
    // boot.  Drop to WARN so genuine GPIO problems still surface.
    esp_log_level_set("gpio", ESP_LOG_WARN);

    // Pyro channels: safe pins FIRST, before any other peripheral init
    initPyroPins();

    // Rescue mode (fc_rescue_policy.h): count this boot before it can fail and
    // arm the watchdog that turns a stalled setup into a counted restart. Here,
    // right after the pins are safe, so the watchdog covers everything after.
    fcRescueAtBoot();
#if TR_RAW_NAV_P4
    // and the one filter's crash-loop count (raw_nav_policy.h): this boot's
    // reset, counted before anything can fail
    raw_crash_rtc = RawNavPolicy::crashAtBoot(
        raw_crash_rtc, fcRescueResetClass(esp_reset_reason()) == FcRescuePolicy::ResetClass::Abnormal,
        fcRescueImageId());
    if (raw_crash_rtc.crashes > 0)
        ESP_LOGW(TAG, "[RAWGNSS] crash reset %u in a row (the filter is not started after %u)",
                 (unsigned)raw_crash_rtc.crashes, (unsigned)RawNavPolicy::kCrashLoopResets);
#endif

    // Power gates (#411): on V8 the FC switches the GNSS + servo rails.
    // Raised before any dependent init (the GNSS boot probe and the servo
    // boot wiggle both need their rails up); -1 = rail not FC-switched.
    // SERVO_ACT is the #345 servo-power MOSFET — held on, except from a
    // flight's eject to its end (#1768, servoRailSet); integrating it with
    // SERVO_RELAX_ON_PAD is a follow-up.
    // #700: this is the safe order and must stay that way — rail UP before the
    // GNSS UART is configured, so the host never drives an unpowered module.
    // GPS_ACT is raised once here and never lowered, which is why the GNSS
    // branch has no phantom-feed exposure today. IF ANYTHING EVER GATES IT OFF
    // (a power-cycle recovery, a sleep mode), the UART pins must be parked
    // high-Z FIRST — see UartModemBackend::parkModemUart() for the pattern and
    // why: there is no series resistance on these lines on V8 or V9, so a
    // still-driven TX feeds the module through its RX ESD diode whether the
    // gate is low-side (V8, floating ground) or high-side (V9, dead rail).
    if (config::GPS_ACT_PIN >= 0)
    {
        gpio_set_direction((gpio_num_t)config::GPS_ACT_PIN, GPIO_MODE_OUTPUT);
        gpio_set_level((gpio_num_t)config::GPS_ACT_PIN, 1);
    }
    if (config::SERVO_ACT_PIN >= 0)
    {
        gpio_set_direction((gpio_num_t)config::SERVO_ACT_PIN, GPIO_MODE_OUTPUT);
        gpio_set_level((gpio_num_t)config::SERVO_ACT_PIN, 1);
    }
    // TR_BENCH_CAM_ON_WITH_FC: the camera connector up with the rails, a
    // fraction of a second into boot rather than after the sensors (about 6 s
    // with a GNSS bring-up). cameraGateInit() below keeps it up.
    if (kCamOnWithFc)
    {
        gpio_set_direction((gpio_num_t)config::RUNCAM_PWR_PIN, GPIO_MODE_OUTPUT);
        gpio_set_level((gpio_num_t)config::RUNCAM_PWR_PIN, 1);
    }

    // #848: the power-hold latch may have survived the reset (LP pad hold +
    // RTC flag both persist through panic/WDT/SW reboots). Do NOT touch the
    // pad here — pulling the hold before the recovery path has decided
    // whether the flight is still on would drop the one thing keeping the
    // rail up if the OC is also down. Reconciliation runs after recovery.
    if (config::PWR_HOLD_PIN >= 0)
    {
        // Gate on reset reason like the OC's rail_rtc: on a true power-on the
        // pad hold cannot have survived (the LP domain lost power), but RTC
        // SRAM remanence across a short battery reseat can preserve the magic
        // — exactly the tracker-mode exit procedure. Without this, that
        // reseat would boot believing a hold is latched.
        pwr_hold_latched_at_boot = (esp_reset_reason() != ESP_RST_POWERON) &&
                                   (pwr_hold_flag_rtc == kPwrHoldMagic);
        if (pwr_hold_latched_at_boot)
        {
            ESP_LOGW(TAG, "[PWR] Power hold latched from a previous boot — "
                          "keeping it until the flight state is resolved");
        }
        else
        {
            pwr_hold_flag_rtc = 0;   // normalize RTC garbage on cold boots
        }
    }

    ESP_LOGI(TAG, "Starting ....");
    // Board revision + the pyro pins it implies. The pyro map is the one part
    // of the pin map whose mismatch has no runtime symptom (V8 and V9 swap
    // FIRE 2/3 and move ARM, but keep all four CONT pins), so print the
    // numbers rather than just the revision — they can be checked against the
    // connector with a meter before anything is armed.
    ESP_LOGW(TAG, "[BOARD] pin map: %s  (select with -DTR_BOARD_V5/V7/V8/V9/V10/M2=1; no default)",
             TR_BOARD_REV_STR);
    ESP_LOGW(TAG, "[BOARD] pyro: ARM=%d FIRE=%d/%d/%d/%d CONT=%d/%d/%d/%d",
             (int)config::PYRO_ARM_PIN,
             (int)config::PYRO1_FIRE_PIN, (int)config::PYRO2_FIRE_PIN,
             (int)config::PYRO3_FIRE_PIN, (int)config::PYRO4_FIRE_PIN,
             (int)config::PYRO1_CONT_PIN, (int)config::PYRO2_CONT_PIN,
             (int)config::PYRO3_CONT_PIN, (int)config::PYRO4_CONT_PIN);
    if (config::PYRO_ARM_GANG_PINS[0] >= 0) {
        ESP_LOGW(TAG, "[BOARD] pyro: further ARM lines %d/%d/%d, driven with ARM; "
                      "CONT reads with the arm up, HIGH = load",
                 (int)config::PYRO_ARM_GANG_PINS[0], (int)config::PYRO_ARM_GANG_PINS[1],
                 (int)config::PYRO_ARM_GANG_PINS[2]);
    }
    gpio_set_direction((gpio_num_t)(config::RED_LED_PIN), GPIO_MODE_OUTPUT);
    gpio_set_level((gpio_num_t)(config::RED_LED_PIN), 1);
    gpio_set_direction((gpio_num_t)(config::BLUE_LED_PIN), GPIO_MODE_OUTPUT);
    gpio_set_level((gpio_num_t)(config::BLUE_LED_PIN), 0);

    // Disable all SPI chip-selects before bus init to avoid MISO contention.
    if (config::MMC5983MA_CS >= 0)  // part absent on V8 (#411)
    {
        gpio_set_direction((gpio_num_t)(config::MMC5983MA_CS), GPIO_MODE_OUTPUT); gpio_set_level((gpio_num_t)(config::MMC5983MA_CS), 1);
    }
    gpio_set_direction((gpio_num_t)(config::BMP585_CS), GPIO_MODE_OUTPUT);    gpio_set_level((gpio_num_t)(config::BMP585_CS), 1);
    gpio_set_direction((gpio_num_t)(config::ISM6HG256_CS), GPIO_MODE_OUTPUT); gpio_set_level((gpio_num_t)(config::ISM6HG256_CS), 1);
    delay_ms(10);

    // SPI bus init — native IDF.  Matches what compat's SPIClass.begin()
    // was doing under the hood (SPI2_HOST, DMA auto, 4 KB transfer cap)
    // but lifted out of the shim so this file no longer depends on
    // compat.h's SPIClass.
    ESP_LOGI(TAG, "SPI init...");
    {
        // Pin naming follows the sensor's perspective in config.h:
        // SDO = "Sensor Data Out" → MISO on the controller; SDI = "Sensor
        // Data In" → MOSI on the controller.  The compat SPIClass.begin
        // used the same mapping (its signature was sck, miso, mosi, ss).
        spi_bus_config_t buscfg = {};
        buscfg.miso_io_num     = config::SPI_SDO;
        buscfg.mosi_io_num     = config::SPI_SDI;
        buscfg.sclk_io_num     = config::SPI_SCK;
        buscfg.quadwp_io_num   = -1;
        buscfg.quadhd_io_num   = -1;
        buscfg.max_transfer_sz = 4096;
        esp_err_t err = spi_bus_initialize(SPI2_HOST, &buscfg, SPI_DMA_CH_AUTO);
        if (err != ESP_OK)
        {
            ESP_LOGE(TAG, "spi_bus_initialize failed: %s", esp_err_to_name(err));
        }
    }
    delay_ms(10);

    // Re-init pyro pins AFTER spi_bus_initialize() — on ESP32-P4, SPI2
    // default pins (14-16) overlap with pyro pins, and the bus init may
    // reclaim them even when custom pins are specified.
    initPyroPins();

    // Initialize I2C interface to Out ESP32
    // Board has external pull-ups — suppress the new driver's pull-up warning
    esp_log_level_set("i2c.master", ESP_LOG_ERROR);
    ESP_LOGI(TAG, "I2C init...");
    if (i2c_interface.beginMaster(config::ESP_SDA_PIN,
                                  config::ESP_SCL_PIN,
                                  config::ESP_I2C_FREQ_HZ,
                                  false) != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to initialize ESP I2C interface");
        while (1) { delay_ms(1000); }
    }
    ESP_LOGI(TAG, "I2C master addr=0x%02X SDA=%d SCL=%d clk=%lu",
                  (unsigned)config::ESP_I2C_ADR,
                  (int)config::ESP_SDA_PIN,
                  (int)config::ESP_SCL_PIN,
                  (unsigned long)config::ESP_I2C_FREQ_HZ);

    // I2S telemetry stream to OutComputer (DMA-based, unidirectional)
    if (i2s_stream.beginMasterTx(config::I2S_BCLK_PIN,
                                  config::I2S_WS_PIN,
                                  config::I2S_DOUT_PIN,
                                  config::I2S_FSYNC_PIN,
                                  config::I2S_SAMPLE_RATE) != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to initialize I2S TX stream");
        while (1) { delay_ms(1000); }
    }
    i2s_tx_queue = xQueueCreate(config::I2S_TX_QUEUE_LEN, sizeof(I2STxMessage));
    if (i2s_tx_queue == nullptr)
    {
        ESP_LOGE(TAG, "Failed to create I2S TX queue");
        while (1) { delay_ms(1000); }
    }
#if TR_I2S_TX_MONITOR
    i2smon::begin(i2s_stream.getHandle(), config::I2S_BCLK_PIN, config::I2S_WS_PIN,
                  config::I2S_DOUT_PIN, config::I2S_SAMPLE_RATE, config::SENSOR_CORE);
#endif
    i2c_bus_mutex = xSemaphoreCreateMutex();
    if (i2c_bus_mutex == nullptr)
    {
        ESP_LOGE(TAG, "Failed to create I2C bus mutex");
        while (1) { delay_ms(1000); }
    }
    // Phase 4 Layer 3: mutex serializing i2s_stream across i2sSenderTask and the
    // OTA flip/revert; created before the sender task starts so it's always set.
    fc_i2s_mutex = xSemaphoreCreateMutex();
    if (fc_i2s_mutex == nullptr)
    {
        ESP_LOGE(TAG, "Failed to create I2S mutex");
        while (1) { delay_ms(1000); }
    }
    // I2S sender runs on the SAME core as sensor collection (Core 0).
    // Priority 2: below pollIMUdata (4) so sensor SPI reads are never
    // delayed, but above pollGNSSdata (1).  This frees Core 1 entirely
    // for flight task (flight logic + EKF) — eliminating the CPU contention
    // that caused rate regressions when the sender preempted flight task at
    // priority 3, or queue overflow at priority 1 (round-robin starvation).
    // Core 0 budget: ~20% sensor SPI + ~53% I2S send + ~3% GNSS ≈ 76%.
    const uint8_t i2s_sender_core = config::SENSOR_CORE;  // Core 0
    xTaskCreatePinnedToCore(i2sSenderTask,
                            "I2S Sender",
                            4096,
                            nullptr,
                            2,
                            &i2s_sender_task_handle,
                            i2s_sender_core);

    // First reportable boot step.  This sits AFTER the I2S queue and sender
    // task exist, not up at the I2C init, because boot status rides I2S — see
    // fcBootStatus().  "Links up" is honest here in a way it would not have
    // been earlier: both transports are now live, which is exactly what the
    // operator needs to know before the ~20 s sensor step.
    fcBootStatus(FCB_LINKS);
    // Low priority, off the sensor core: it must not compete with bring-up, and
    // a 500 ms tick has no deadline worth defending.
    xTaskCreatePinnedToCore(fcBootReporterTask, "FC Boot Rpt", 2560, nullptr, 1,
                            nullptr, i2s_sender_core == 0 ? 1 : 0);

    // Phase 4 Layer 3: OTA image parser. Idle (blocked on notify) until the
    // I2S link is flipped to slave RX and the recv callback starts waking it.
    // Pinned to Core 1 (off the sensor core) at low priority — it only runs
    // during an OTA, when flight is not in progress.
    xTaskCreatePinnedToCore(fcOtaParserTask, "FC OTA RX", 4096, nullptr, 3,
                            &fc_ota_parser_task, 1);

    // Rescue mode stops here: the OC links and the OTA receiver are all it
    // needs, and nothing below them runs (no NVS settings, sensors, GNSS,
    // servos, camera or flight recovery). app_main starts fcRescueTask instead
    // of the flight task.
    if (fcRescueTryEnter()) return;
#if TR_RAW_NAV_MOSAIC || TR_RAW_NAV_PX1105R
    // Ask the OC for a flight in progress now, before the mosaic-G5's (or the
    // PX1105R's, whose driver looks for 30 s as well)
    // bring-up, which can hold this boot up to 30 s (kBeginTimeoutMs) while
    // the receiver boots or does not answer -- mid-flight, with no flight
    // logic at all. A flight in progress then brings the receiver up from the
    // GNSS poll task instead (deferGNSSBringUpThisBoot): the boot does not
    // wait on it, the flight resumes at once on the IMU and the barometer, and
    // the receiver comes back whenever it answers -- for the GPS vote, the
    // main-deploy backstop, the filter's GNSS and the landed position. A
    // crash boot still leaves it out (below). A definitive answer is used
    // again by the restore below; anything else (the OC still booting after a
    // brownout of both) is asked again there, as before. On a pad boot this is
    // the one I2C exchange the later ask would have made when the OC answers;
    // an OC still starting costs its retries (up to ~1.75 s) here, one try at
    // each of the GNSS bring-up's late asks on the one image, and the
    // restore's ask.
#if TR_RAW_NAV_AUTO
    // The one image asks whatever the receiver last boot was (#1765). With one
    // that gave measurements (the mosaic's and the PX1105R's search, the
    // board's 2 s round) a flight in progress skips the probes and starts that
    // receiver's driver at once (TR_GNSSAuto::setBeginWait). With the u-blox
    // or nothing known it used to ask only after the full bring-up: on a silent
    // J1, probes, the u-blox driver's 60 s search and a second look, about
    // 70 s with no flight logic. A flight in progress now gets the u-blox's
    // probes for 3 s and, if one answers, its driver; silent, the flight
    // resumes GNSS-absent (gnss_detect.h kBudgetRestoredMs).
    const uint8_t raw_boot_hint = sensor_collector_hw.gnssLastBootType();
#endif
    const OcSnapshotAnswer raw_boot_ask = fcAskOcForFlightSnapshot();
    const bool raw_boot_ask_definitive = raw_boot_ask.valid || raw_boot_ask.answered_no_flight;
#if TR_RAW_NAV_AUTO
    // No answer (the OC still starting after a brownout of both): the
    // bring-up asks again before the u-blox driver's 60 s search or its
    // second look, and stops there on a flight in progress (#1765).
    s_boot_ask_definitive = raw_boot_ask_definitive;
    sensor_collector_hw.setGnssFlightCheck(fcFlightFoundLate);
#endif
    if (raw_boot_ask.valid)
    {
        sensor_collector_hw.deferGNSSBringUpThisBoot();
        // #1773: and the magnetometer one try, not ~2 s of retries: the
        // flight resumes at once, and no filter fuses it in flight
        sensor_collector_hw.magOneTryThisBoot();
#if TR_RAW_NAV_AUTO
        if (gnssTypeGivesRaw(raw_boot_hint))
            ESP_LOGW(TAG, "[RECOVERY] a flight is in progress: the boot does not wait on the %s -- its GNSS poll "
                          "task brings it up when it answers, and the flight resumes at once (a crash boot leaves "
                          "it out)",
                     gnssTypeName(raw_boot_hint));
        else
            ESP_LOGW(TAG, "[RECOVERY] a flight is in progress, the %s last boot: the u-blox's probes for 3 s, "
                          "its driver only if one answers, no 60 s search -- silent, the flight resumes "
                          "GNSS-absent (#1765)",
                     raw_boot_hint == GNSS_TYPE_UBLOX ? "u-blox" : "receiver unknown");
#elif TR_RAW_NAV_MOSAIC
        ESP_LOGW(TAG, "[RECOVERY] a flight is in progress: the boot does not wait on the mosaic-G5 -- its GNSS "
                      "poll task brings it up when it answers, and the flight resumes at once (a crash boot "
                      "leaves it out)");
#else
        ESP_LOGW(TAG, "[RECOVERY] a flight is in progress: the boot does not wait on the PX1105R -- its GNSS "
                      "poll task brings it up when it answers, and the flight resumes at once (a crash boot "
                      "leaves it out)");
#endif
    }
#endif

    // #1409: the V10's hold-up cap sense, read from here on for FC_STATUS_MSG
    // (no-op on boards without it). Under a millisecond; its task does the rest.
    startScapSense();

    // Load persistent rocket settings from NVS (factory default from config.h)
    fcBootStatus(FCB_NVS);
    ESP_LOGI(TAG, "NVS prefs loading...");
    prefs.begin("rocket", false);  // read-write (creates namespace on first boot)
    servo_enabled = prefs.getBool("servo_en", config::USE_SERVO_CONTROL);
    // Camera type must survive an FC-only reset.  It used to be RAM-only,
    // seeded from config::CAMERA_TYPE, and the app pushes it exactly once per
    // BLE attach — so any FC brownout, watchdog or OTA reboot silently put the
    // FC back on the compiled default while the app still showed the user's
    // choice.  It is also BLE-only (no LoRa uplink command carries it), so a
    // base-station-linked session could never set it at all.  Persisting it
    // here closes both.
    runtime_camera_type = prefs.getUChar("camt", config::CAMERA_TYPE);
    camera_type_from_nvs = prefs.isKey("camt");   // #1472
    if (runtime_camera_type > CAM_TYPE_RUNCAM)
    {
        runtime_camera_type = config::CAMERA_TYPE;  // ignore a corrupt value
        camera_type_from_nvs = false;               // ...and do not call it a record
    }
    prefs.end();
    ESP_LOGI(TAG, "NVS: servo_enabled=%s camera_type=%u",
                  servo_enabled ? "true" : "false",
                  runtime_camera_type);

    // Board→rocket orientation SETTING (#915).  Absent record = never set from
    // the app, so fall back to the compile-time board default (which is what
    // this code did unconditionally before).  Whitelisted on read, like the
    // guidance law and target mode, so a corrupt or forward-version record
    // cannot put the vehicle in an unplanned frame.
    prefs.begin("orient", false);
    if (prefs.isKey("set"))
    {
        const uint8_t nvs_set = prefs.getUChar("set", IMU_ORIENT_AUTO);
        if (nvs_set == IMU_ORIENT_AUTO || nvs_set < ORIENT_CODE_COUNT)
        {
            b2r_setting = nvs_set;
            b2r_setting_from_nvs = true;
        }
        else
        {
            ESP_LOGW(TAG, "NVS orientation setting %u invalid — using the "
                          "board default", (unsigned)nvs_set);
            b2r_setting = config::BOARD_TO_ROCKET_ORIENT;
        }
    }
    else
    {
        b2r_setting = config::BOARD_TO_ROCKET_ORIENT;
    }
    prefs.end();
    // Say WHERE it came from, not just what it is: "+X from a stored record"
    // and "+X because nobody ever told this board" behave completely
    // differently (the OC leaves the first alone and re-pushes over the
    // second), and on the bench the two used to print the same line.
    ESP_LOGI(TAG, "IMU orientation setting: %s (%s)",
             b2r_setting == IMU_ORIENT_AUTO ? "AUTO" : orientCodeName(b2r_setting),
             b2r_setting_from_nvs ? "from NVS" : "board default, no NVS record");

    // Load servo/PID NVS settings (namespace "servo")
    int16_t nvs_servo_hz  = config::SERVO_HZ;
    int16_t nvs_servo_min = config::SERVO_MIN_US;
    int16_t nvs_servo_max = config::SERVO_MAX_US;
    float   nvs_fin_min_deg = config::FIN_MIN_DEG;
    float   nvs_fin_max_deg = config::FIN_MAX_DEG;
    bool nvs_servo_timing_changed = false;

    prefs.begin("servo", false);  // read-write (creates namespace on first boot)
    if (prefs.isKey("b1"))
    {
        servo_control.setBias(0, prefs.getShort("b1", config::SERVO_BIAS_1));
        servo_control.setBias(1, prefs.getShort("b2", config::SERVO_BIAS_2));
        servo_control.setBias(2, prefs.getShort("b3", config::SERVO_BIAS_3));
        servo_control.setBias(3, prefs.getShort("b4", config::SERVO_BIAS_4));
        nvs_servo_hz  = prefs.getShort("hz",  config::SERVO_HZ);
        nvs_servo_min = prefs.getShort("min", config::SERVO_MIN_US);
        nvs_servo_max = prefs.getShort("max", config::SERVO_MAX_US);
        nvs_fin_min_deg = prefs.getFloat("fmin", config::FIN_MIN_DEG);
        nvs_fin_max_deg = prefs.getFloat("fmax", config::FIN_MAX_DEG);
        nvs_servo_timing_changed = (nvs_servo_hz  != config::SERVO_HZ ||
                                     nvs_servo_min != config::SERVO_MIN_US ||
                                     nvs_servo_max != config::SERVO_MAX_US);
        ESP_LOGI(TAG, "NVS servo: bias=[%d,%d,%d,%d] hz=%d min=%d max=%d",
                      prefs.getShort("b1", 0), prefs.getShort("b2", 0),
                      prefs.getShort("b3", 0), prefs.getShort("b4", 0),
                      nvs_servo_hz, nvs_servo_min, nvs_servo_max);
    }
    if (prefs.isKey("kp"))
    {
        float kp = prefs.getFloat("kp", config::KP);
        float ki = prefs.getFloat("ki", config::KI);
        float kd = prefs.getFloat("kd", config::KD);
        float mincmd = prefs.getFloat("mincmd", config::MIN_CMD);
        float maxcmd = prefs.getFloat("maxcmd", config::MAX_CMD);
        applyRollPidGains(kp, ki, kd, mincmd, maxcmd);  // #268: both roll PIDs
        ESP_LOGI(TAG, "NVS PID: kp=%.4f ki=%.4f kd=%.4f min=%.1f max=%.1f",
                      (double)kp, (double)ki, (double)kd,
                      (double)mincmd, (double)maxcmd);
    }
    gain_sched_enabled      = prefs.getBool("gs", config::GAIN_SCHEDULE_ENABLED);
    use_angle_control       = prefs.getBool("ac", config::USE_ANGLE_CONTROL);
    roll_delay_ms           = prefs.getUShort("rdly", config::ROLL_CONTROL_DELAY_MS);
    roll_min_speed_mps      = prefs.getFloat("rmspd", config::ROLL_CONTROL_MIN_SPEED_MPS);
    // A corrupt/absurd stored value must not create a gate that never opens.
    if (!(roll_min_speed_mps >= 0.0f) ||
        roll_min_speed_mps > config::ROLL_CONTROL_MIN_SPEED_MAX_MPS)
    {
        ESP_LOGW(TAG, "[ROLL CFG] NVS speed gate %.1f m/s out of range - gate OFF",
                      (double)roll_min_speed_mps);
        roll_min_speed_mps = 0.0f;
    }
    kp_angle_rate_cap_dps   = prefs.getFloat("rcap", config::KP_ANGLE_RATE_CAP_DPS);
    kp_angle_outer          = prefs.getFloat("kpang", config::KP_ANGLE);
    integral_sep_threshold_dps = prefs.getFloat("iwind", config::INTEGRAL_SEP_THRESHOLD_DPS);
    applyRollPidSepThreshold(integral_sep_threshold_dps);  // #268: both roll PIDs
    guidance_enabled        = prefs.getBool("guid_en", config::GUIDANCE_ENABLED);
    pn_nav_gain       = prefs.getFloat("gng", config::PN_NAV_GAIN);
    pn_max_accel      = prefs.getFloat("gma", config::PN_MAX_ACCEL_MPS2);
    pn_accel_to_fin   = prefs.getFloat("gaf", config::PN_ACCEL_TO_FIN_DEG);
    pn_max_fin_deg    = prefs.getFloat("gmf", config::PN_MAX_FIN_DEG);
    pn_min_speed      = prefs.getFloat("gms", config::PN_MIN_SPEED_MPS);
    pn_coast_delay_ms = prefs.getUShort("gcd", config::PN_COAST_DELAY_MS);
    pn_target_mode    = prefs.getUChar("gtm", config::PN_TARGET_MODE);
    // #568: whitelist the NVS-loaded mode exactly like the command path does
    // (and like pn_guidance_law below) — a corrupt / forward-version record
    // must not flow into guidance unchecked.
    if (pn_target_mode != GUIDE_TARGET_OVERHEAD &&
        pn_target_mode != GUIDE_TARGET_POINT) {
        ESP_LOGW(TAG, "[GUID CFG] stored target mode %u unknown — falling back "
                      "to OVERHEAD", (unsigned)pn_target_mode);
        pn_target_mode = GUIDE_TARGET_OVERHEAD;
    }
    pn_target_e       = prefs.getFloat("gte", config::PN_TARGET_E_M);
    pn_target_n       = prefs.getFloat("gtn", config::PN_TARGET_N_M);
    pn_target_alt     = prefs.getFloat("gta", config::PN_TARGET_ALT_M);
    // The NVS record IS the profile-owned aim point — seed the shadows the
    // cmd-65 reject path / sim reset revert to (see pn_profile_target_*).
    pn_profile_target_e = pn_target_e;
    pn_profile_target_n = pn_target_n;
    pn_kp_pos       = prefs.getFloat("gkp", config::PN_KP_POS_PER_S2);
    pn_kd_vel       = prefs.getFloat("gkd", config::PN_KD_VEL_PER_S);
    pn_guidance_law = prefs.getUChar("glw", config::GUIDANCE_LAW_DEFAULT);
    if (pn_guidance_law > GUIDE_LAW_MAX) {          // corrupt/forward NVS record
        ESP_LOGW(TAG, "[GUID CFG] stored law %u unknown — falling back to PN",
                      (unsigned)pn_guidance_law);
        pn_guidance_law = GUIDE_LAW_PN;
    }
    pn_tilt_limit_boost = prefs.getFloat("gtlb", config::GUIDANCE_TILT_LIMIT_BOOST_DEG);
    pn_tilt_limit_coast = prefs.getFloat("gtlc", config::GUIDANCE_TILT_LIMIT_COAST_DEG);
    if (!guidanceTiltLimitValid(pn_tilt_limit_boost)) {     // corrupt NVS record
        ESP_LOGW(TAG, "[GUID CFG] stored boost tilt limit %.1f out of range — using %.1f",
                      (double)pn_tilt_limit_boost, (double)config::GUIDANCE_TILT_LIMIT_BOOST_DEG);
        pn_tilt_limit_boost = config::GUIDANCE_TILT_LIMIT_BOOST_DEG;
    }
    if (!guidanceTiltLimitValid(pn_tilt_limit_coast)) {
        ESP_LOGW(TAG, "[GUID CFG] stored coast tilt limit %.1f out of range — using %.1f",
                      (double)pn_tilt_limit_coast, (double)config::GUIDANCE_TILT_LIMIT_COAST_DEG);
        pn_tilt_limit_coast = config::GUIDANCE_TILT_LIMIT_COAST_DEG;
    }
    // Fin→servo layout (servo azimuth + reverse), shared by every mix site.
    float fin_az[4] = {
        prefs.getFloat("fa0", config::FIN_AZIMUTH_0_DEG),
        prefs.getFloat("fa1", config::FIN_AZIMUTH_1_DEG),
        prefs.getFloat("fa2", config::FIN_AZIMUTH_2_DEG),
        prefs.getFloat("fa3", config::FIN_AZIMUTH_3_DEG),
    };
    uint8_t fin_rev  = prefs.getUChar("frv",  config::FIN_REVERSE_MASK);
    uint8_t fin_rrev = prefs.getUChar("frrv", config::FIN_ROLL_REVERSE_MASK);
    prefs.end();
    ESP_LOGI(TAG, "Roll: kp_angle=%.2f rate_cap=%.0f iwindup=%.0f dps",
                  (double)kp_angle_outer, (double)kp_angle_rate_cap_dps,
                  (double)integral_sep_threshold_dps);
    ESP_LOGI(TAG, "Gain scheduling: %s", gain_sched_enabled ? "ON" : "OFF");
    ESP_LOGI(TAG, "Angle control: %s  Roll delay: %u ms  Rate cap: %.1f dps",
                  use_angle_control ? "ON" : "OFF", (unsigned)roll_delay_ms,
                  (double)kp_angle_rate_cap_dps);
    if (roll_min_speed_mps > 0.0f) {
        ESP_LOGI(TAG, "Roll speed gate: %.1f m/s (control waits for delay AND speed)",
                      (double)roll_min_speed_mps);
    } else {
        ESP_LOGI(TAG, "Roll speed gate: OFF (time delay only)");
    }
#if TR_GUIDANCE_AVAILABLE
    ESP_LOGI(TAG, "Guidance: %s  law=%s (compiled in)",
                  guidance_enabled ? "ON" : "OFF",
                  pn_guidance_law == GUIDE_LAW_STATION_KEEP ? "STATION_KEEP" : "PN");
    if (pn_guidance_law == GUIDE_LAW_STATION_KEEP) {
        ESP_LOGI(TAG, "  station-keep: kp=%.2f /s^2 kd=%.2f /s maxA=%.0f m/s^2 aim=(%.1f,%.1f) m",
                      (double)pn_kp_pos, (double)pn_kd_vel, (double)pn_max_accel,
                      (double)pn_target_e, (double)pn_target_n);
    } else {
        ESP_LOGI(TAG, "  PN: N=%.1f maxA=%.0f m/s^2 alt=%.0f m (aim point ignored by this law)",
                      (double)pn_nav_gain, (double)pn_max_accel, (double)pn_target_alt);
    }
    ESP_LOGI(TAG, "  tilt latch: boost %.1f deg, coast %.1f deg",
                  (double)pn_tilt_limit_boost, (double)pn_tilt_limit_coast);
#else
    ESP_LOGW(TAG, "Guidance: NOT COMPILED IN (TR_GuidancePN submodule not initialized — stub active)");
#endif

    // Configure guidance and control mixer (law + gains + aim point).
    applyGuidanceConfig();
    control_mixer.configure(config::PN_PITCH_KP, config::PN_PITCH_KI, config::PN_PITCH_KD,
                            config::PN_YAW_KP,   config::PN_YAW_KI,   config::PN_YAW_KD,
                            config::PN_MAX_FIN_DEG,
                            config::GAIN_SCHEDULE_V_REF,
                            config::GAIN_SCHEDULE_V_MIN);
    if (gain_sched_enabled) {
        control_mixer.enableGainSchedule(config::GAIN_SCHEDULE_V_REF,
                                         config::GAIN_SCHEDULE_V_MIN);
    }
    control_mixer.setFinLayout(fin_az, fin_rev, fin_rrev);
    // The roll-reverse mask has to reach BOTH mixers: control_mixer serves the
    // guided / ground-test path, servo_control the roll-only path (powered
    // flight and guidance-off flight).  Pushing it to only one is what made
    // "Reverse roll" look inert — it flipped the ground test but not the flight.
    servo_control.setRollReverseMask(fin_rrev);
    ESP_LOGI(TAG, "[FIN CFG] az=[%.0f %.0f %.0f %.0f] rev=0x%X rollrev=0x%X",
                  (double)fin_az[0], (double)fin_az[1], (double)fin_az[2], (double)fin_az[3],
                  (unsigned)fin_rev, (unsigned)fin_rrev);

    // Restore the user-selected IMU logging rate setting (BLE cmd 67,
    // namespace "imu").  Staged into the collector BEFORE
    // sensor_collector.begin() below, which programs the chip ODR from it.
    // Whitelist on read so a corrupted NVS value can't run the IMU at an
    // unplanned rate.
    //
    // A boot always starts pre-deployment, so DYNAMIC resolves to the boost
    // rate here.  That includes a mid-flight reboot recovery: re-entering a
    // descent under canopy at the boost rate costs some flash and self-corrects
    // only if the detector fires again, which it may not have signal for — an
    // acceptable trade against the alternative of guessing the airframe is
    // already deployed and logging a boost at 960 Hz.
    prefs.begin("imu", false);
    if (prefs.isKey("rate"))
    {
        const uint16_t nvs_rate = prefs.getUShort("rate", config::ISM6HG256_UPDATE_RATE);
        if (imuRateSettingValid(nvs_rate, config::IMU_RATE_MAX_HZ))
        {
            imu_rate_setting = nvs_rate;
        }
        else
        {
            ESP_LOGW(TAG, "NVS IMU logging rate %u invalid on this board (max %u Hz) "
                          "— using default",
                     (unsigned)nvs_rate, (unsigned)config::IMU_RATE_MAX_HZ);
        }
    }
    imu_rate_user_setting = imu_rate_setting;
    {
        const uint16_t boot_hz = imuRateResolve(imu_rate_setting, /*deployed=*/false);
        sensor_collector_hw.setIsm6Rate(boot_hz);
        // #1485: FIFO capture where the board has been proven on it.
        sensor_collector_hw.setIsm6FifoCapture(config::ISM6_FIFO_CAPTURE);
        if (imuRateIsDynamic(imu_rate_setting))
        {
            ESP_LOGI(TAG, "IMU logging rate: DYNAMIC (%u Hz to deployment, then %u Hz)",
                     (unsigned)imuRatePeakHz(imu_rate_setting),
                     (unsigned)IMU_RATE_DYNAMIC_POST_HZ);
        }
        else
        {
            ESP_LOGI(TAG, "IMU logging rate: %u Hz (fixed)", (unsigned)boot_hz);
        }
    }
    prefs.end();

    // The GNSS log setting (BLE cmd 79): what the log keeps of a mosaic-G5's
    // SBF, and with it the IMU limit, which follows once the receiver is
    // known (refreshImuRateLimit, after the GNSS bring-up). Whitelisted on
    // read like the rate: an unknown value logs every block, as before.
    prefs.begin("gnsslog", false);
    if (prefs.isKey("set"))
    {
        const uint8_t nvs_log = prefs.getUChar("set", GNSS_LOG_DETAILED);
        if (gnssLogSettingValid(nvs_log))
        {
            gnss_log_setting = nvs_log;
        }
        else
        {
            ESP_LOGW(TAG, "NVS GNSS log setting %u invalid — using detailed", (unsigned)nvs_log);
        }
    }
    prefs.end();
    ESP_LOGI(TAG, "GNSS log: %s", gnss_log_setting == GNSS_LOG_REDUCED
                                      ? "reduced (a mosaic-G5's raw measurements once a second)"
                                      : "detailed (every SBF block)");
#if TR_FC_ANTENNA_OFFSET
    // The GNSS antenna's offset (BLE cmd 81): a record that is no setting
    // reads as unknown, the antenna nobody measured, and is not reported as
    // a record (F_ANTENNA_FROM_NVS), so the OC sends its own copy again.
    prefs.begin("antenna", false);
    if (prefs.isKey("ofs"))
    {
        AntennaOffsetConfigData a = {};
        if (prefs.getBytes("ofs", &a, sizeof(a)) == sizeof(a) && antennaOffsetValid(a))
        {
            antenna_cfg = a;
            antenna_cfg_from_nvs = true;
        }
        else
        {
            ESP_LOGW(TAG, "NVS GNSS antenna offset invalid — unknown");
        }
    }
    prefs.end();
    if (antenna_cfg.known)
        ESP_LOGI(TAG, "GNSS antenna offset: board X %d, Y %d, Z %d mm from the IMU", (int)antenna_cfg.x_mm,
                 (int)antenna_cfg.y_mm, (int)antenna_cfg.z_mm);
    else
        ESP_LOGI(TAG, "GNSS antenna offset: unknown%s", antenna_cfg_from_nvs ? "" : " (no record)");
#if TR_RAW_NAV_P4
    rawAntennaPublish();   // the filter's task takes the stored one, not one the mounting sent before this read
#endif
#endif

    // Restore high-g accelerometer bias from NVS (namespace "cal")
    prefs.begin("cal", false);  // read-write (creates namespace on first boot)
    if (prefs.isKey("hgbx"))
    {
        float bx = prefs.getFloat("hgbx", 0.0f);
        float by = prefs.getFloat("hgby", 0.0f);
        float bz = prefs.getFloat("hgbz", 0.0f);
        sensor_converter.setHighGBias(bx, by, bz);
        out_status_query_data.hg_bias_x_cmss = encodeHgBiasCmss(bx);
        out_status_query_data.hg_bias_y_cmss = encodeHgBiasCmss(by);
        out_status_query_data.hg_bias_z_cmss = encodeHgBiasCmss(bz);
        ESP_LOGI(TAG, "NVS HG bias: %.3f, %.3f, %.3f m/s²",
                      (double)bx, (double)by, (double)bz);
    }
    // Gyro zero-rate bias (#132) — applied after begin() (see below).
    if (prefs.isKey("gx"))
    {
        pending_gyro_cal_x = (int16_t)prefs.getShort("gx", 0);
        pending_gyro_cal_y = (int16_t)prefs.getShort("gy", 0);
        pending_gyro_cal_z = (int16_t)prefs.getShort("gz", 0);
        pending_gyro_cal_apply = true;
        ESP_LOGI(TAG, "NVS gyro cal: %d, %d, %d (apply after begin)",
                      (int)pending_gyro_cal_x, (int)pending_gyro_cal_y, (int)pending_gyro_cal_z);
    }
    prefs.end();

    // The low-g accelerometer's hand-calibrated offset (#1629), board frame
    prefs.begin("acc_cal", false);  // read-write (creates the namespace on first boot)
    if (accCalStored(prefs))
    {
        const float ox = prefs.getFloat("ox", 0.0f);
        const float oy = prefs.getFloat("oy", 0.0f);
        const float oz = prefs.getFloat("oz", 0.0f);
        sensor_converter.setLowGOffset(ox, oy, oz);
        ESP_LOGI(TAG, "NVS low-g offset: %.4f, %.4f, %.4f m/s² (%.1f, %.1f, %.1f mg)", (double)ox, (double)oy,
                 (double)oz, (double)ox / 9.80665e-3, (double)oy / 9.80665e-3, (double)oz / 9.80665e-3);
    }
    else if (prefs.isKey("ver") && prefs.getUChar("ver", 0) != ACC_CAL_NVS_SCHEMA_VERSION)
    {
        ESP_LOGW(TAG, "NVS low-g offset: schema %u, not %u -- ignored (calibrate again)",
                 (unsigned)prefs.getUChar("ver", 0), (unsigned)ACC_CAL_NVS_SCHEMA_VERSION);
    }
    else
    {
        ESP_LOGW(TAG, "NVS low-g offset: none -- the accelerometer is not hand-calibrated (#1629)");
    }
    prefs.end();

    // The high-g's six-face alignment to the low-g (HG_CAL_*), board frame.
    // Without one the high-g flies M = identity: the bias above alone, as
    // before the alignment existed.
    prefs.begin("hg_cal", false);  // read-write (creates the namespace on first boot)
    {
        float m[9];
        if (hgCalStored(prefs, m))
        {
            HighGCalApplyData chk{};
            chk.op = HG_CAL_OP_STORE;
            memcpy(chk.matrix, m, sizeof(chk.matrix));
            const char* why = hg_cal::refusal(chk);   // the bias is checked where it is stored
            if (why == nullptr)
            {
                sensor_converter.setHighGAlignment(m);
                ESP_LOGI(TAG, "NVS high-g alignment: diag %.5f, %.5f, %.5f; off-diag max %.5f", (double)m[0],
                         (double)m[4], (double)m[8],
                         (double)fmaxf(fmaxf(fmaxf(fabsf(m[1]), fabsf(m[2])), fmaxf(fabsf(m[3]), fabsf(m[5]))),
                                       fmaxf(fabsf(m[6]), fabsf(m[7]))));
            }
            else
            {
                ESP_LOGW(TAG, "NVS high-g alignment ignored: %s (calibrate again)", why);
            }
        }
        else if (prefs.isKey("ver") && prefs.getUChar("ver", 0) != HG_CAL_NVS_SCHEMA_VERSION)
        {
            ESP_LOGW(TAG, "NVS high-g alignment: schema %u, not %u -- ignored (calibrate again)",
                     (unsigned)prefs.getUChar("ver", 0), (unsigned)HG_CAL_NVS_SCHEMA_VERSION);
        }
        else
        {
            ESP_LOGI(TAG, "NVS high-g alignment: none -- the high-g flies its bias alone");
        }
    }
    prefs.end();

    // The broadcast ionosphere the last pad calibration stored (#1600 phase 5)
    padCalLoadIono();

    fcLoadProvisionedBoardRev();   // #773 step 2

    // Restore magnetometer hard-iron offset from NVS (namespace "mag_cal", issue #96).
    // Applied after sensor_collector.begin() (applyPendingMagOffset), which
    // is when the board's magnetometer is known: the IIS2MDC's OFFSET_X/Y/Z
    // (softReset() inside begin() zeroes them, so not before), or the
    // MMC5983MA's software offset in the converter, from the same cx/cy/cz.
    prefs.begin("mag_cal", false);
    if (prefs.isKey("ver"))
    {
        const uint8_t schema = prefs.getUChar("ver", 0);
        if (schema == MAG_CAL_NVS_SCHEMA_VERSION && prefs.getBool("done", false))
        {
            const int16_t cx = (int16_t)prefs.getShort("cx", 0);
            const int16_t cy = (int16_t)prefs.getShort("cy", 0);
            const int16_t cz = (int16_t)prefs.getShort("cz", 0);
            const float   R  = prefs.getFloat("R_uT", 0.0f);
            ESP_LOGI(TAG, "NVS mag_cal: offset=(%d,%d,%d) counts, R=%.2f µT (apply after sensor_collector.begin)",
                          (int)cx, (int)cy, (int)cz, (double)R);
            // Stash on the side; we'll apply to the magnetometer after begin()
            // returns (softReset inside begin() zeroes OFFSET_X/Y/Z).
            pending_mag_cx = cx;
            pending_mag_cy = cy;
            pending_mag_cz = cz;
            pending_mag_apply = true;
        }
        else if (schema != MAG_CAL_NVS_SCHEMA_VERSION)
        {
            ESP_LOGW(TAG, "NVS mag_cal: schema %u != %u, ignoring", schema, (unsigned)MAG_CAL_NVS_SCHEMA_VERSION);
        }
    }
    else
    {
        ESP_LOGI(TAG, "NVS mag_cal: none (uncalibrated)");
    }
    prefs.end();

    // Load roll profile from NVS (namespace "rollp")
    prefs.begin("rollp", false);  // read-write (creates namespace on first boot)
    if (prefs.isKey("prof"))
    {
        size_t prof_len = prefs.getBytesLength("prof");
        if (prof_len == sizeof(RollProfileData))
        {
            prefs.getBytes("prof", &roll_profile, sizeof(RollProfileData));
            // #1115: belt-and-braces gate.  The wire handler already refuses an
            // out-of-range profile, so the only way to arrive here out of range
            // is a corrupt / stale NVS record (or one written by firmware from
            // before that handler existed); fail SAFE to rate-only rather than
            // fly it.  Same rationale as the guidance aim point in
            // applyGuidanceConfig().  num_waypoints = 0 is the documented empty
            // profile: the fins null roll rate for the whole flight, which is
            // the behaviour of an unconfigured vehicle.  The record is left in
            // NVS rather than erased so the operator can still read back what
            // was stored, and so a firmware rollback does not silently lose it.
            const RollProfileRc prof_rc = rollProfileRc(roll_profile);
            if (prof_rc != ROLL_PROF_OK)
            {
                ESP_LOGW(TAG, "NVS roll profile REJECTED (%s) — forcing rate-only",
                              rollProfileRcName(prof_rc));
                for (uint8_t i = 0; i < MAX_ROLL_WAYPOINTS &&
                                    i < roll_profile.num_waypoints; ++i)
                {
                    ESP_LOGW(TAG, "  stored WP%d: t=%.1fs angle=%.1f°", i,
                                  (double)roll_profile.waypoints[i].time_s,
                                  (double)roll_profile.waypoints[i].angle_deg);
                }
                roll_profile = RollProfileData{};   // num_waypoints = 0
            }
            ESP_LOGI(TAG, "NVS roll profile: %d waypoints", roll_profile.num_waypoints);
            for (uint8_t i = 0; i < roll_profile.num_waypoints; ++i)
            {
                ESP_LOGI(TAG, "  WP%d: t=%.1fs angle=%.1f°", i,
                              (double)roll_profile.waypoints[i].time_s,
                              (double)roll_profile.waypoints[i].angle_deg);
            }
        }
        else
        {
            ESP_LOGW(TAG, "NVS roll profile size mismatch (%u vs %u), ignoring",
                          (unsigned)prof_len, (unsigned)sizeof(RollProfileData));
        }
    }
    else
    {
        ESP_LOGI(TAG, "NVS roll profile: none (rate-only mode)");
    }
    prefs.end();

    // Load pyro config from NVS
    prefs.begin("pyro", true);
    size_t pyro_cfg_sz = prefs.getBytesLength("cfg");
    if (pyro_cfg_sz == sizeof(PyroConfigData)) {
        prefs.getBytes("cfg", &pyro_config, sizeof(pyro_config));
        pyro_config_from_nvs = true;   // #1231
        ESP_LOGI(TAG, "NVS pyro: ch1=%u/%u/%.1f  ch2=%u/%u/%.1f  ch3=%u/%u/%.1f  ch4=%u/%u/%.1f",
                 pyro_config.ch1_enabled, pyro_config.ch1_trigger_mode, (double)pyro_config.ch1_trigger_value,
                 pyro_config.ch2_enabled, pyro_config.ch2_trigger_mode, (double)pyro_config.ch2_trigger_value,
                 pyro_config.ch3_enabled, pyro_config.ch3_trigger_mode, (double)pyro_config.ch3_trigger_value,
                 pyro_config.ch4_enabled, pyro_config.ch4_trigger_mode, (double)pyro_config.ch4_trigger_value);
        // #1775: a record saved before the check (or a corrupted one) is held
        // as stored, not dropped: dropping it would disable all four channels,
        // whose health bits then read NA and leave the pad card green. Held,
        // the failing channel's health bit reads BAD until a config that
        // passes is sent.
        const PyroConfigVerdict pyro_nvs_verdict = pyroConfigCheck(pyro_config);
        if (pyro_nvs_verdict.rc != PYRO_CFG_OK)
        {
            ESP_LOGE(TAG, "NVS pyro: channel %u fails the trigger check (%s), held as stored: "
                          "its pad health reads BAD until a config that passes is sent",
                     (unsigned)pyro_nvs_verdict.channel, pyroConfigRcName(pyro_nvs_verdict.rc));
        }
    } else {
        ESP_LOGI(TAG, "NVS pyro: none (all four disabled) — stored=%u bytes, expected=%u",
                 (unsigned)pyro_cfg_sz, (unsigned)sizeof(PyroConfigData));
    }
    prefs.end();

    // Initialize sensor collector (including sensors) and start polling tasks
    ESP_LOGI(TAG, "Sensor collector init...");
    // FCB_SENSORS covers GNSS bring-up too: begin() BLOCKS until the ~35 s GNSS
    // deadline when the module is dead, so the two cannot be announced
    // separately from out here.  That is also the stall this reporting exists to
    // make visible — a boot parked on "Sensors" for 35 s is a dead GNSS, and the
    // FCB_GNSS report immediately after begin() returns confirms it.
    fcBootStatus(FCB_SENSORS);
#if defined(TR_TEST_SETUP_FAIL) && TR_TEST_SETUP_FAIL
    // Bench only (CMakeLists.txt): stand in for a sensor driver that never
    // returns (1) or panics (2), so the setup watchdog and rescue mode can be
    // exercised on a board. Never set in a flight image.
    ESP_LOGE(TAG, "[RESCUE] TR_TEST_SETUP_FAIL=%d build: setup fails here ON PURPOSE",
             (int)TR_TEST_SETUP_FAIL);
    if (TR_TEST_SETUP_FAIL == 2) abort();
    for (;;) delay_ms(1000);
#endif
#if (defined(TR_GNSS_DRIVER_MOSAIC) && TR_GNSS_DRIVER_MOSAIC) || (defined(TR_GNSS_DRIVER_AUTO) && TR_GNSS_DRIVER_AUTO) || \
    (defined(TR_GNSS_DRIVER_SDR) && TR_GNSS_DRIVER_SDR)
    // The mosaic-G5 driver is new, and on a mounted rocket the only way to
    // replace firmware is over the air, which needs a finished boot. So a boot
    // that follows a crash restart (a panic or a watchdog) leaves the receiver
    // out: whatever crashed, this boot gets the FC to its loop, GNSS-absent,
    // where it can take an update. A power-on or a software restart (an OTA)
    // brings the receiver back. In flight that means a crash costs GNSS for
    // the rest of the flight, never the flight computer. The V9 and V10
    // images do it where their last boot found the mosaic or the gnss-sdr-dev
    // board (whose driver is as new), and only there: a u-blox board keeps
    // its receiver through a crash, as it always has. Decided before the raw
    // outputs below, so a crash boot asks nothing more of the driver.
    {
        const esp_reset_reason_t rr = esp_reset_reason();
        const uint8_t last = sensor_collector_hw.gnssLastBootType();
        if ((rr == ESP_RST_PANIC || rr == ESP_RST_INT_WDT || rr == ESP_RST_TASK_WDT || rr == ESP_RST_WDT) &&
            (last == GNSS_TYPE_MOSAIC || last == GNSS_TYPE_SDR || (kRawNavAuto && last == GNSS_TYPE_PX1105R)))
        {
            ESP_LOGE(TAG, "[GNSS] the last reset was a crash (%s): the %s stays out of this boot",
                     resetReasonStr(rr), gnssTypeName(last));
            sensor_collector_hw.skipGNSSThisBoot();
        }
    }
#elif defined(TR_GNSS_DRIVER_PX1105R) && TR_GNSS_DRIVER_PX1105R
    // The PX1105R image the same way, for the same reason: its driver is new,
    // so a boot after a crash restart (a panic or a watchdog) whose last boot
    // found the PX1105R leaves it out, and the FC reaches its loop
    // GNSS-absent, where it can take an update. Decided before the raw
    // outputs below.
    {
        const esp_reset_reason_t rr = esp_reset_reason();
        if ((rr == ESP_RST_PANIC || rr == ESP_RST_INT_WDT || rr == ESP_RST_TASK_WDT || rr == ESP_RST_WDT) &&
            sensor_collector_hw.gnssLastBootType() == GNSS_TYPE_PX1105R)
        {
            ESP_LOGE(TAG, "[GNSS] the last reset was a crash (%s): the PX1105R stays out of this boot",
                     resetReasonStr(rr));
            sensor_collector_hw.skipGNSSThisBoot();
        }
    }
#endif
#if TR_RAW_GNSS_SHADOW
    // #1600: the GNSS driver's raw outputs exist before its poll task does
#if TR_RAW_NAV_P4
    // -- for a receiver this boot looks for: a crash boot left the mosaic out
    // above, and its navigation filter flies GNSS-absent. Outputs that could
    // not be made leave it GNSS-absent as surely, which the boot says below.
    bool raw_outputs_failed = false;
    if (!sensor_collector_hw.gnssWantedThisBoot())
    {
        ESP_LOGW(TAG, "[RAWGNSS] no raw GNSS outputs this boot: the receiver is left out");
    }
    else if (!sensor_collector.enableGNSSRawOutputs())
    {
        ESP_LOGE(TAG, "[RAWGNSS] no memory for the raw GNSS queues");
        raw_outputs_failed = true;
    }
#else
    if (!sensor_collector.enableGNSSRawOutputs())
        ESP_LOGE(TAG, "[RAWGNSS] no memory for the raw GNSS queues");
#endif
#endif
    // The mosaic-G5's 1PPS (J1 pin 5); -1 and a no-op on every other build.
    // The V9 image's mosaic rate as well; its GNSS_UPDATE_RATE is the u-blox's.
    sensor_collector_hw.setGNSSPpsPin(config::GNSS_PPS_PIN);
    // The board's parts on the back (board_m2.h; +1 everywhere on every other
    // board): turned over as they are read, so everything after the read sees
    // a front part turned only about Z (config::ISM6HG256_ROT_Z_DEG / _MMC5983MA_)
    sensor_collector_hw.configureAxisSigns(config::ISM6HG256_AXIS_SIGN, config::MMC5983MA_AXIS_SIGN);
    sensor_collector_hw.setGNSSMosaicRate(config::GNSS_MOSAIC_UPDATE_RATE);
    sensor_collector.begin(config::SENSOR_CORE);
#if TR_RAW_NAV_SDR
    sdr_sensors_started_ms = millis();
#endif
#if TR_RAW_NAV_AUTO
    // The one image's navigation filter for this boot (raw_nav_auto.h): the
    // raw-GNSS filter on the receiver the bring-up found when it gives
    // measurements, or on the one remembered when none was found (a board
    // before its first fix, a crash boot that left the receiver out);
    // GpsInsEKF on the u-blox or on nothing, as the auto image. Here, after
    // the bring-up and before either filter starts; it holds for the boot.
    raw_nav_auto::rx = rawNavChoice(sensor_collector_hw.gnssType(), sensor_collector_hw.gnssLastBootType());
    ekf.useRaw(RAW_ON);
#if TR_RAW_GNSS_SHADOW
    // The broadcast ionosphere the last pad calibration stored: setup read it
    // before this choice (padCalLoadIono), when RAW_ON was still false, so it
    // goes to the filter's link now, as each raw receiver's own image hands
    // it over at the same read -- before the filter starts either way
    if (RAW_ON && pad_cal_iono.iono_gps_day != 0) rawShadowSetIono(pad_cal_iono);
    // The raw outputs are made with the receiver's driver, in the bring-up
    // above (enableGNSSRawOutputs only asked for them): no memory for them
    // leaves the filter GNSS-absent, as the boot says below
    if (RAW_ON && sensor_collector_hw.gnssRawOutputsFailed())
    {
        ESP_LOGE(TAG, "[RAWGNSS] no memory for the raw GNSS queues");
        raw_outputs_failed = true;
    }
#endif
    if (RAW_ON)
        ESP_LOGI(TAG, "[RAWGNSS] navigation filter: the raw-GNSS filter on the %s%s", gnssTypeName(raw_nav_auto::rx),
                 sensor_collector_hw.gnssType() == raw_nav_auto::rx ? "" : " (remembered: not found this boot)");
    else
        ESP_LOGI(TAG, "[GNSS] navigation filter: GpsInsEKF on the %s",
                 sensor_collector_hw.gnssType() != GNSS_TYPE_NONE ? gnssTypeName(sensor_collector_hw.gnssType())
                                                                   : "barometer and IMU (no receiver)");
#endif
#if TR_RAW_GNSS_SHADOW
#if TR_RAW_NAV_P4
    // The crash-loop rule (raw_nav_policy.h): the boot after two crash
    // resets in a row, with no minute of loop since, does not start the
    // filter, whatever crashed -- the filter is the newest code on this image,
    // and a loop that runs can take an update. raw_crash_rtc counted this
    // boot's reset at boot. A power cycle starts the count over.
    const bool raw_crash_loop = RawNavPolicy::crashLoop(raw_crash_rtc);
    if (RAW_NAV_AND(RAW_ON) !raw_crash_loop) startRawShadow();
#else
    startRawShadow();
#endif
#endif
#if TR_RAW_NAV_P4
    // The raw-GNSS filter is this image's only navigation filter: GpsInsEKF is
    // not built in. If it did not start, nothing navigates -- the voters have
    // the barometer and the receiver's PVT, the main-deploy backstop the
    // barometer -- and the boot must say so where the operator looks.
    RAW_NAV_WHEN(RAW_ON)
    if (raw_crash_loop)
    {
        ESP_LOGE(TAG, "[RAWGNSS] *** NO NAVIGATION FILTER (crash loop) *** -- %u crash resets in a row with no "
                      "%u s of loop since: the raw-GNSS filter is not started this boot (a power cycle starts it "
                      "again)",
                 (unsigned)raw_crash_rtc.crashes, (unsigned)(FcRescuePolicy::kProvenRunMs / 1000U));
        fcBootStatus(FCB_SENSORS, FCB_DEG_SENSORS);
    }
    else if (!raw_nav_started)
    {
        ESP_LOGE(TAG, "[RAWGNSS] *** NO NAVIGATION FILTER *** (the raw-GNSS filter did not start: see above)");
        fcBootStatus(FCB_SENSORS, FCB_DEG_SENSORS);
    }
    else if (raw_meas_task == nullptr)
    {
        ESP_LOGE(TAG, "[RAWGNSS] *** NAVIGATION FILTER WITHOUT GNSS *** (its GNSS task was not created)");
        fcBootStatus(FCB_SENSORS, FCB_DEG_SENSORS);
    }
    else if (raw_outputs_failed)
    {
        // the driver has no queues to hand its epochs over: the GNSS task
        // never gets one, and the filter flies IMU and barometer alone
        ESP_LOGE(TAG, "[RAWGNSS] *** NAVIGATION FILTER WITHOUT GNSS *** (no raw GNSS queues)");
        fcBootStatus(FCB_SENSORS, FCB_DEG_SENSORS);
    }
#endif
    // The barometer bring-up is now bounded (it used to retry forever, which
    // meant a dead part stopped the FC booting at all, on every reset reason).
    // A boot that continued without it must SAY so — a silent baro-absent
    // flight loses the altitude filter, apogee detection and the barometric
    // deployment paths, and the operator has to learn that on the pad rather
    // than from a missing deployment.
    if (config::USE_BMP585 && !sensor_collector_hw.isBaroOnline())
    {
        ESP_LOGE(TAG, "[BARO] Barometer did NOT come up — flying baro-absent. "
                      "Altitude/apogee/barometric deployment are unavailable.");
        fcBootStatus(FCB_SENSORS, FCB_DEG_SENSORS);
    }
    // #1773: the MMC5983MA's bring-up is bounded too (it used to retry
    // forever, inside setup, before the flight task and an in-flight reboot's
    // recovery). The Beetle V2's only magnetometer: a boot that went on
    // without it says so. No deployment needs it; the filter loses the pad's
    // magnetic heading.
    if (config::USE_MMC5983MA && sensor_collector_hw.mmc5983maMissing())
    {
        ESP_LOGE(TAG, "[MAG] The MMC5983MA did NOT come up -- flying with no magnetometer "
                      "(no magnetic heading on the pad).");
        fcBootStatus(FCB_SENSORS, FCB_DEG_SENSORS);
    }

    // #557: latch GNSS-absent mode.  isGnssOnline() is false when GNSS is built
    // in but the module failed bring-up (dead/deaf UART).  The FC then flies a
    // baro+IMU-only degraded path instead of hanging on the pad.  begin() blocks
    // until the ~35 s bring-up deadline in that case, so millis() is already
    // well past zero here.  A receiver whose stream is only logged (the
    // gnss-sdr-dev board on a V9 or V10, gnssTypeGivesFix) is online and
    // gives no fix, so the FC flies the same path beside it.
#if TR_RAW_NAV_P4
    // A P4 raw-nav image (mosaic, the gnss-sdr-dev board or the PX1105R)
    // navigates ON the board: its measurements through the raw-GNSS filter and
    // its fixes as GNSSData (the start's position, the GPS voter's). The
    // sdr-dev board and the PX1105R are not in gnssTypeGivesFix(), so without
    // this their raw-nav images would wrongly latch the log-only path meant for
    // a receiver merely logged beside another. (Was TR_RAW_NAV_SDR, which the
    // auto image sets but a PX1105R- or mosaic-specific build does not.)
    const bool gnss_log_only = false;
#else
    const bool gnss_log_only = sensor_collector_hw.isGnssOnline() &&
                               !gnssTypeGivesFix(sensor_collector_hw.gnssType());
#endif
    gnss_absent_mode     = config::USE_GNSS && (!sensor_collector_hw.isGnssOnline() || gnss_log_only);
    gnss_absent_dwell_ms = millis() + GNSS_ABSENT_INIT_DWELL_MS;
    if (gnss_log_only)
    {
        ESP_LOGW(TAG, "[GNSS] the %s's stream is logged, not navigated on — GNSS-absent "
                      "degraded mode: baro+IMU EKF init, guidance forced off",
                 gnssTypeName(sensor_collector_hw.gnssType()));
    }
    else if (gnss_absent_mode)
    {
        ESP_LOGW(TAG, "[GNSS] Module absent (bring-up failed) — GNSS-absent "
                      "degraded mode: baro+IMU EKF init, guidance forced off");
    }
    // Boot CONTINUES either way — the degraded bit is how the operator learns
    // the receiver never came up, rather than only finding out from a missing
    // fix later.
    fcBootStatus(FCB_GNSS, gnss_absent_mode ? FCB_DEG_GNSS : 0);
    // The receiver now known, the IMU limit that goes with it: a mosaic-G5
    // with the DETAILED GNSS log, or the gnss-sdr-dev board, leaves the IMU at
    // most 3840 Hz. A setting
    // above it flies as the fastest that fits (8k Dynamic as 4k Dynamic,
    // 7680 Hz as 3840 Hz) without touching NVS, so the board gets the user's
    // setting back with a u-blox, or with the REDUCED GNSS log.
    {
        const uint8_t gnss_type = sensor_collector_hw.gnssType();
        refreshImuRateLimit();
        ESP_LOGI(TAG, "[GNSS] Receiver: %s; IMU rates up to %u Hz",
                 gnss_type != GNSS_TYPE_NONE ? gnssTypeName(gnss_type) : "none",
                 (unsigned)imu_rate_max_hz);
        if (imu_rate_setting != imu_rate_user_setting)
        {
            ESP_LOGW(TAG, "[GNSS] the %s caps the IMU at %u Hz: the logging rate setting %u flies as %u "
                          "(the setting is kept)",
                     gnssTypeName(gnss_type), (unsigned)imu_rate_max_hz, (unsigned)imu_rate_user_setting,
                     (unsigned)imu_rate_setting);
        }
    }
    sensor_converter.configureISM6HG256FullScale(
        static_cast<ISM6LowGFullScale>(config::ISM6_LOW_G_FS_G),
        static_cast<ISM6HighGFullScale>(config::ISM6_HIGH_G_FS_G),
        static_cast<ISM6GyroFullScale>(config::ISM6_GYRO_FS_DPS));
    sensor_converter.configureISM6HG256RotationZ(config::ISM6HG256_ROT_Z_DEG);
    // #1190: the EKF's shock gate settle window.  The saturation verdicts
    // themselves come from the drain window (kGyroRailLsb / kAccelRailLsb).
    ekf.setShockGateSettle(config::EKF_SHOCK_SETTLE_MS * 1000u);
    sensor_converter.configureMMC5983MARotationZ(config::MMC5983MA_ROT_Z_DEG);
    // #1312: the count scale of the IIS2MDC-named stream is the chip's, and
    // the chip is the collector's seam — IIS2MDC on V8, QMC5883P on the V10,
    // and on the V9 image whichever begin() found above (#1590).
    // The converter (EKF input, WMM gate) and the calibrator (R band, verify
    // band, status frame) take it from there; so do its board rotation, the
    // SIL's inverse and the status-query stamps below.
    const uint8_t mag_type = sensor_collector.magType();
    const float mag_rot_z_deg = config::magRotZDeg(mag_type == MAG_TYPE_QMC5883P);
    sensor_converter.configureIIS2MDCRotationZ(mag_rot_z_deg);
    sensor_converter.configureMagType(mag_type);
    // An MMC5983MA board calibrates at the IIS2MDC's 0.15 µT counts
    // (mag_cal_mmc.h), the scale its MAG_TYPE_IIS2MDC stamp tells the apps.
    mag_calibrator.setCountScale(magCalOnMmc() ? (float)MAG_UT_PER_LSB_IIS2MDC
                                               : sensor_collector.magLsbToUt());
    sensor_collector.configureSimRotation(config::ISM6HG256_ROT_Z_DEG);
    sensor_collector.configureSimIis2mdcRotation(mag_rot_z_deg);
    sensor_collector.configureSimMmcRotation(config::MMC5983MA_ROT_Z_DEG);

    // Board→rocket mounting orientation (converter + sim + OC query payload).
    // #915: driven by the stored SETTING, so a manual clocking survives a
    // power cycle here rather than waiting on the OC's re-push.  AUTO boots
    // at identity in ORIENT_MODE_DEFAULT, which is what lets the pad-gravity
    // detect take over.  A mid-flight reboot overrides this further down —
    // the snapshot recovery restores the frame the EKF state was estimated
    // in, and it must win over anything chosen here.
    applyBoardToRocketOrientation(
        (b2r_setting == IMU_ORIENT_AUTO) ? ORIENT_CODE_IDENTITY : b2r_setting,
        (b2r_setting == IMU_ORIENT_AUTO) ? ORIENT_MODE_DEFAULT : ORIENT_MODE_MANUAL);

    // Apply mag hard-iron offset to the IIS2MDC chip now that begin() has
    // finished its softReset (which zeroes OFFSET_X/Y/Z).  Issue #96.
    // #1303: this used to be the ONE attempt.  If the chip was not up at this
    // instant — the stall #1111 exists for — the stored hard iron was never
    // programmed, never retried, and never mentioned: the log line lives
    // inside the `if`, so the flight simply flew uncalibrated with no trace.
    // reviveIIS2MDC() could not save it either, because it re-applies
    // iis2mdc_offset_*, which only setIIS2MDCHardIronOffset() ever writes.
    // Now the flag stays raised until a write actually succeeds, and the loop
    // retries it (see applyPendingMagOffset below).
    if (pending_mag_apply)
    {
        if (!applyPendingMagOffset("boot")) {
            ESP_LOGW(TAG, "Mag hard-iron offset (%d,%d,%d) NOT applied at boot "
                          "(no magnetometer up) — will retry",
                     (int)pending_mag_cx, (int)pending_mag_cy, (int)pending_mag_cz);
        }
    }

    // Apply restored gyro zero-rate bias now that begin() is done (#132).
    if (pending_gyro_cal_apply)
    {
        sensor_collector_hw.gyro_cal_x = pending_gyro_cal_x;
        sensor_collector_hw.gyro_cal_y = pending_gyro_cal_y;
        sensor_collector_hw.gyro_cal_z = pending_gyro_cal_z;
        ESP_LOGI(TAG, "Gyro cal applied: (%d,%d,%d)",
                 (int)pending_gyro_cal_x, (int)pending_gyro_cal_y, (int)pending_gyro_cal_z);
    }

    out_status_query_data.ism6_low_g_fs_g = config::ISM6_LOW_G_FS_G;
    out_status_query_data.ism6_high_g_fs_g = config::ISM6_HIGH_G_FS_G;
    out_status_query_data.ism6_gyro_fs_dps = config::ISM6_GYRO_FS_DPS;
    out_status_query_data.ism6_rot_z_cdeg = (int16_t)lroundf(config::ISM6HG256_ROT_Z_DEG * 100.0f);
    out_status_query_data.mmc_rot_z_cdeg = (int16_t)lroundf(config::MMC5983MA_ROT_Z_DEG * 100.0f);
    out_status_query_data.iis2mdc_rot_z_cdeg = (int16_t)lroundf(mag_rot_z_deg * 100.0f);
    // v3: adds board→rocket orientation (b2r_* fields, filled by
    // applyBoardToRocketOrientation above and on any runtime change).
    // v4: adds per-chip iis2mdc_rot_z_cdeg (#204).
    // v5: adds the guidance-target echo (#435).
    // v6: adds mag_type — which chip is behind the 0xD1 mag stream, so log
    // analysis picks the right count scale per board.
    out_status_query_data.format_version = 6;
    // #1312: stamped from the collector's seam, not from a local #ifdef, so
    // the log can never say one chip while the driver talks to another.
    out_status_query_data.mag_type = mag_type;
    // Guidance-target echo boot state (#435): no cmd 28 processed yet; the
    // current target is whatever cmd 65 left in NVS (restored above).
    out_status_query_data.tgt_seq     = 0;
    out_status_query_data.tgt_last_rc = GUID_RC_NONE;
    out_status_query_data.tgt_status  = guidanceFlownTargetSrc(false, pn_target_mode);
    out_status_query_data.tgt_lat_deg = 0.0f;
    out_status_query_data.tgt_lon_deg = 0.0f;
    out_status_query_data.tgt_alt_m   = 0;

    // NOTE: Do NOT drain the slave TX buffer here.  With the new
    // i2c_slave driver, reading when the slave has no TX data queued
    // causes an underflow crash.  The OC no longer pre-queues responses,
    // so the TX ringbuffer is empty until the first query triggers one.

    ESP_LOGI(TAG, "I2C initial OC query...");
    // Send the first query and read the 96-byte combined response,
    // matching the same protocol used in the main loop.
    (void)i2c_interface.sendMessage(OUT_STATUS_QUERY,
                                    reinterpret_cast<const uint8_t*>(&out_status_query_data),
                                    sizeof(out_status_query_data));
    delay_ms(10); // let OutComputer process query and queue 96-byte response
    {
        uint8_t init_buf[COMBINED_READ_SIZE] = {};
        // 50 ms timeout (was 10): an ABORTED read leaves residue in the OC's
        // V2 slave TX ring and permanently desyncs the channel (#399's
        // residual hazard — seen on the bench at the LANDED transition, where
        // the OC's finalize churn delayed the serve past 10 ms: one
        // "i2c.master: I2C software timeout" then 100% read failures until
        // reboot).  Waiting longer and completing the transfer is strictly
        // safer than aborting; normal serves finish in ~2.5 ms.
        esp_err_t read_err = i2c_interface.masterRead(
            init_buf, COMBINED_READ_SIZE, 50);
        if (read_err == ESP_OK)
        {
            uint8_t resp_type = 0;
            uint8_t resp_payload[OUT_STATUS_PAYLOAD_BYTES] = {};
            size_t  resp_payload_len = 0;
            if (TR_I2C_Interface::unpackMessage(
                    init_buf, OUT_STATUS_FRAME_BYTES,
                    resp_type, resp_payload, sizeof(resp_payload),
                    resp_payload_len, true)
                && resp_type == OUT_STATUS_RESPONSE
                && resp_payload_len >= 1)
            {
                if (resp_payload[0] != 0) { out_ready = true; out_ready_last_ms = millis(); }
                // #1188: the OC's second status bit — this session began with
                // the OC raising our rail from a flight token.
                if (resp_payload[0] & OUT_STATUS_TOKEN_POWERED_BIT) noteOcSelfPowered();
                noteOcCamBits(resp_payload[0], millis());
                if (resp_payload_len >= 2)
                {
                    out_pending_epoch =
                        (resp_payload_len >= 3) ? resp_payload[2] : 0U;  // #1137
                    // #1105: this boot's first look at the serving slot goes
                    // to the session gate. A non-zero command is still adopted
                    // here; whether it may EXECUTE is decided at dispatch,
                    // where a one-shot that was already being served when this
                    // boot started is refused rather than replayed.
                    oc_cmd_gate.observe(resp_payload[1]);
                    if (resp_payload[1] != 0)
                    {
                        out_pending_command = resp_payload[1];
                    }
                }
                i2c_query_ok++;
            }
            else
            {
                i2c_query_fail++;
            }
        }
        else
        {
            i2c_query_fail++;
        }
    }
    if (out_ready)
    {
        ESP_LOGI(TAG, "OUT ESP32 ready");
    }
    else
    {
        ESP_LOGW(TAG, "OUT ESP32 not ready yet (will latch on first success)");
    }

    // Camera setup.  The gate and both signal pins belong to EVERY camera
    // type, so they are initialised unconditionally — gate off, pins parked
    // high-Z.  (This used to be two compile-time arms: a GoPro build never
    // configured the gate at all, and drove both signal pins hard high into an
    // unpowered camera — the exact phantom feed the park logic exists to
    // prevent.  Camera type is a runtime property now.)
    cameraGateInit();
    goproShutterPark();
    // A negative RunCam pin is a board with no RunCam UART (the Beetle, which
    // has no camera at all). No driver: runcam_uart_ready stays false, so
    // runcamUartPark() never hands the GPIO driver a -1 (an error log per call,
    // six per park) and every attach, probe and send returns early.
    // cameraStart() refuses a RunCam start on the same pins.
    if (config::USE_RUNCAM &&
        (config::RUNCAM_TX_PIN >= 0) && (config::RUNCAM_RX_PIN >= 0))
    {
        initRunCam();
    }
    // The FC used to print its camera type nowhere at boot, so "which mode is
    // it actually in?" was unanswerable from the log until a config push or a
    // start arrived — which is precisely how a silent revert to the compiled
    // default went unnoticed for so long.
    ESP_LOGI(TAG, "Camera type at boot: %u (%s)", runtime_camera_type,
             runtime_camera_type == CAM_TYPE_GOPRO ? "GoPro" :
             runtime_camera_type == CAM_TYPE_RUNCAM ? "RunCam" : "None");

    ESP_LOGI(TAG, "Servo init...");
    // Derivative-term LPF for every flight-computer PID. Prevents sample-
    // to-sample gyro noise from being amplified by the D term (raw
    // backward-difference derivative) into visible servo flutter.
    //   - roll_rate_pid_standalone: roll null (ground test & boost)
    //   - servo_control's internal pid: INFLIGHT roll null
    //   - control_mixer's pitch/yaw rate PIDs: guidance
    roll_rate_pid_standalone.setDerivativeFilterCutoffHz(config::D_FILTER_CUTOFF_HZ);
    servo_control.setPIDDerivativeFilterCutoffHz(config::D_FILTER_CUTOFF_HZ);
    control_mixer.setDerivativeFilterCutoffHz(config::D_FILTER_CUTOFF_HZ);
    // Servo setup — always init hardware if pins valid, gate enabled on NVS.
    // No pins configured is a build choice, not a fault, so it does not set the
    // degraded bit — the app just sees the step pass.
    fcBootStatus(FCB_SERVOS);
    if (servoPinsValid())
    {
        servo_control.begin();
        // #267: apply the physical fin-angle <-> pulse calibration so commanded
        // fin degrees map to real deflection (not the command-clamp span).
        // From NVS if the app has set it, else the config default.
        //
        // #1137 item 2: this used to be the unguarded path.  A degenerate pair
        // written by an earlier SERVO_CONFIG (the wire handler skipped the
        // apply but persisted the values anyway) was applied here without a
        // check, freezing all four fins at the pulse midpoint for the flight.
        // setFinCalibration() now validates and keeps its previous value, so
        // the airframe falls back to the built-in default instead.
        if (!servo_control.setFinCalibration(nvs_fin_min_deg, nvs_fin_max_deg))
        {
            ESP_LOGE(TAG, "[SERVO] NVS fin calibration is unusable "
                          "(min=%.2f max=%.2f) — flying the built-in default "
                          "%.2f/%.2f. Re-send Fin Travel from the app.",
                     (double)nvs_fin_min_deg, (double)nvs_fin_max_deg,
                     (double)servo_control.getFinMinDeg(),
                     (double)servo_control.getFinMaxDeg());
        }
        if (nvs_servo_timing_changed)
        {
            // #1141 item 3: an NVS value written before this guard existed is
            // applied here unguarded, so check it on the way in.  The setter
            // keeps the built-in config::SERVO_* timing on refusal.
            if (servo_control.setServoTiming(nvs_servo_hz, nvs_servo_min, nvs_servo_max))
            {
                ESP_LOGI(TAG, "Applied NVS servo timing: hz=%d min=%d max=%d",
                              nvs_servo_hz, nvs_servo_min, nvs_servo_max);
            }
            else
            {
                ESP_LOGE(TAG, "[SERVO] NVS servo timing is unusable (hz=%d "
                              "min=%d max=%d) — flying the built-in default. "
                              "Re-send servo timing from the app.",
                         nvs_servo_hz, nvs_servo_min, nvs_servo_max);
            }
        }
        servo_control.setSetpoint(config::ROLL_RATE_SET_POINT);
        if (gain_sched_enabled)
        {
            servo_control.enableGainSchedule(config::GAIN_SCHEDULE_V_REF, config::GAIN_SCHEDULE_V_MIN);
        }
        // NO SERVO MOTION IN setup_fc — see servo_boot_selftest_pending.
        //
        // This block used to run a 4.2 s stop-to-stop sweep of all four fins
        // and then command a neutral settle, ~40 lines ABOVE the code that
        // first asks whether this boot is a mid-flight reboot. On a reboot
        // during flight that is uncommanded full-authority fin deflection at
        // flight dynamic pressure with no control law running, and it delayed
        // the recovery restore by the same 4.2 s. servo_control.begin() itself
        // used to snap all four fins to the raw pulse mid-point, and it is not
        // even gated on servo_enabled.
        //
        // The fix is structural rather than a new predicate: setup commands no
        // motion at all, and the self-test is deferred to the first READY tick.
        // Reaching READY is POSITIVE proof the vehicle is not resuming a
        // flight — a restored flight enters INFLIGHT directly from setup and
        // never passes through READY — so there is no reset-reason test to get
        // wrong, and no path on which a boot can move a fin in the air.
        servo_boot_selftest_pending = servo_enabled;
        ESP_LOGI(TAG, "Servo control %s, gain schedule %s (hardware configured, "
                      "no motion until READY)",
                      servo_enabled ? "enabled" : "disabled",
                      gain_sched_enabled ? "ON" : "OFF");
    }
    else
    {
        servo_enabled = false;
        ESP_LOGI(TAG, "Servo control disabled: no servo pins on this board "
                      "(SERVO_PIN_* in its board header)");
    }

    // ── Inflight reboot recovery ────────────────────────────────────────────
    // Ask the OC for the latest snapshot it holds and, if it has a live one,
    // restore state and resume INFLIGHT. The snapshot lives in the OC's RAM
    // cache, backed by the NAND log stream on no-MRAM boards, the MRAM slot on
    // V7/V8, and the flight token's carried frame (#104, #846, #1176) — no FC
    // flash writes on any path.
    //
    // #1176: THE ASK IS NO LONGER GATED ON THE RESET REASON. It used to run
    // only for a five-value fault whitelist, which excluded a power-on — and a
    // power interruption is precisely the event this recovery exists for. Worse,
    // the reset-cause register cannot support the distinction anyway: an
    // ESP32-S3 aliases a chip-level brownout to a power-on (both 0x01), so the
    // question "was this a fault?" has no reliable answer in silicon.
    //
    // The OC's ANSWER is the authority instead, and that is sound because the OC
    // now retires its stores on any boot that is not a recovery context: the
    // V7/V8 MRAM slot is zeroed at initPeripherals and the #846 NAND re-seed is
    // gated on the flight token rather than on ESP_RST_POWERON. So "the OC has a
    // servable INFLIGHT frame" now means "a flight really is in progress".
    //
    // The cost on a normal boot is one I2C exchange, because the retry loop
    // stops at the first definitive answer and the OC says "no flight" when it
    // holds none (snapshot_answer_policy.h). The retries only accumulate when
    // the OC does not answer at all, which is the one case where cold
    // starting mid-descent would be unrecoverable. An OC from before that
    // answer stays silent when it holds no flight, so on one a normal boot
    // spends all five tries (~1.5 s, five "[RECOVERY] read OK but no SNAPSHOT
    // frame" lines with the OC's last status reply, AA 55 AA 55 A9).
    {
        esp_reset_reason_t rst = esp_reset_reason();
        ESP_LOGI(TAG, "Reset reason: %s (%d)", resetReasonStr(rst), (int)rst);

        FlightSnapshotData snap = {};
        bool valid = false;
        // True once the OC has given a real answer, of any kind. Distinguishes
        // "the OC says there is no flight" from "the OC never answered" — the
        // difference between safely clearing the record and destroying the one
        // the next brownout would have needed (#834 item 3).
        bool answered_no_flight = false;
        bool refused_inflight = false;

        {
#if TR_RAW_NAV_AUTO
            // the boot's early answer, when it was one (after fcRescueTryEnter),
            // else the GNSS bring-up's late one (#1765), else ask now
            const OcSnapshotAnswer ask = raw_boot_ask_definitive ? raw_boot_ask
                                       : s_boot_ask_definitive  ? s_late_ask
                                                                : fcAskOcForFlightSnapshot();
#elif TR_RAW_NAV_MOSAIC || TR_RAW_NAV_PX1105R
            // the boot's early answer, when it was one (after fcRescueTryEnter)
            const OcSnapshotAnswer ask = raw_boot_ask_definitive ? raw_boot_ask : fcAskOcForFlightSnapshot();
#else
            const OcSnapshotAnswer ask = fcAskOcForFlightSnapshot();
#endif
            snap = ask.snap;
            valid = ask.valid;
            answered_no_flight = ask.answered_no_flight;
            refused_inflight = ask.refused_inflight;
        }

        if (valid) {
            ESP_LOGW(TAG, "========================================");
            ESP_LOGW(TAG, "[RECOVERY] INFLIGHT REBOOT RECOVERY from %s", resetReasonStr(rst));
            ESP_LOGW(TAG, "[RECOVERY] Flight elapsed: %lu ms", (unsigned long)snap.flight_elapsed_ms);
            ESP_LOGW(TAG, "========================================");

            const uint32_t now_ms = time_ms();

            // Restore flight state
            rocket_state = INFLIGHT;
#if TR_RAW_NAV_P4 && defined(TR_BENCH_RESTORE_SIM) && TR_BENCH_RESTORE_SIM
            if (snap.sim_flight)
            {
                // Bench: the restored sim flight stays a sim's -- the dry-fire
                // gate latched before any pyro channel is serviced, and its
                // snapshots stamped sim (cleared by the next sim reset)
                sim_flight_latched = true;
                ESP_LOGW(TAG, "[RECOVERY] BENCH: restored a SIM flight -- dry-fire latched, no pyro output");
            }
#endif
            // #1783: the pad average stays out of the flight, as from its
            // launch, and a sim's reset after the landing restarts it
            // (pad_average.h). After the bench latch: a restored sim's is a sim's
            PadAvg::freezeAtLaunch(pad_avg, PadAvg::launchKind(sensor_collector.isReplay(),
                                                               sensor_collector.isSimActive(),
                                                               sim_flight_latched));

            // #1777: rebase the flight's times on this boot's start, not on
            // this moment, so the setup, the receiver's bring-up and the asks
            // before the restore stay in the flight's clock. It misses only
            // the snapshot's age, the reset and the start before the timer:
            // late by those, never early (restore_clock_policy.h).
            launch_time_millis = RestoreClock::launchMs(snap.flight_elapsed_ms);
            ESP_LOGW(TAG, "[RECOVERY] flight clock from this boot's start: the %lu ms before the "
                          "restore count as flight time (#1777)",
                     (unsigned long)now_ms);
            // The control-authority speed gate is NOT in the snapshot, so it
            // starts shut and has to re-satisfy after a mid-flight reboot.
            // That is deliberate rather than an omission: reboot_recovery
            // already stows the fins through the settle and until the
            // restored velocity is trusted (#1769), and a boost/coast reboot
            // re-opens the gate on the first tick after that (the vehicle is
            // fast; with the default gate of 0, on the first tick).  What ends
            // control on the descent is #1768's fin_eject: a reboot after the
            // eject cuts the fins' pulses and rail on its first INFLIGHT pass
            // (fin_cut_restored, from the snapshot's servo byte; and
            // pyro_charge_fired, from the spent channels below, for a reset
            // inside the 100 ms before the cut reached a snapshot).  Keeping
            // the gate out of FlightSnapshotData avoids a snapshot version
            // bump that would make every v4 snapshot on the boards unreadable.
            FinEjectPolicy::reset(fin_eject);
            if (snap.pyro_apogee_detected) {
                pyro_apogee_detected = true;
                pyro_apogee_time_ms = RestoreClock::eventMs(launch_time_millis, snap.apogee_elapsed_ms);
            }
            if (snap.burnout_detected) {
                burnout_detected = true;
                burnout_time_ms = RestoreClock::eventMs(launch_time_millis, snap.burnout_elapsed_ms);
            }

            // Restore pyro state (safety-critical: no double-fire). With
            // per-fire arming, ARM is never persistent — any channel whose
            // trigger condition is still met will re-arm and fire via
            // servicePyroChannels(). A channel the snapshot records as fired,
            // OR as started (in its settle or pulse when the FC reset), stays
            // off: #1760, a fire that had started is never repeated, so one
            // whose own short reset the FC cannot fire again on every boot.
            portENTER_CRITICAL(&pyro_spinlock);
            const uint8_t fired_snap[4] = { snap.pyro1_fired, snap.pyro2_fired,
                                            snap.pyro3_fired, snap.pyro4_fired };
            bool spent[4] = { false, false, false, false };
            for (int i = 0; i < 4; ++i) {
                spent[i]                  = PyroRestorePolicy::restoredSpent(fired_snap[i]);
                pyro_ch[i].state          = spent[i] ? PyroChState::Done : PyroChState::Idle;
                pyro_ch[i].phase_start_ms = 0;
            }
            portEXIT_CRITICAL(&pyro_spinlock);
            for (int i = 0; i < 4; ++i) {
                if (PyroRestorePolicy::restoredMidFire(fired_snap[i])) {
                    ESP_LOGW(TAG, "[RECOVERY] Pyro CH%d was mid-fire at the reset: treated "
                                  "as fired, not repeated (#1760)", i + 1);
                }
            }
            // #1753: the snapshot does not say when a fired channel fired, so
            // the timeout's after-fire hold runs from this boot: a restore
            // under a late main is not declared LANDED in the air.
            pyro_fired_this_flight = spent[0] || spent[1] || spent[2] || spent[3];
            pyro_last_fire_ms      = now_ms;
            // #1768: and the eject, so the first INFLIGHT pass cuts the fins'
            // pulses and rail again (the boot raised the rail).  A channel
            // restored as spent had started: fired, or in its arm settle.
            pyro_charge_fired      = pyro_fired_this_flight;

            // #834 item 4: the sensor stack has just come up cold while the
            // snapshot restored a mid-flight apogee, so the main-deploy gate
            // must charge its dwells rather than credit a pad phase this boot
            // never had. Without this the first post-reboot tick can fire.
            MainDeployGate::reset(main_deploy_state, now_ms, /*after_reboot=*/true);

            // GNSS keeps an admission it had earned before the reboot; anything
            // else (held out, or a snapshot that predates the byte) qualifies
            // again after burnout, which was restored just above.
            GnssAscentGate::restore(gnss_admit_state, snap.gnss_admission, now_ms);
            ESP_LOGW(TAG, "[RECOVERY] GNSS %s",
                     GnssAscentGate::gnssVerticalToEkf(gnss_admit_state)
                         ? "vertical was admitted before the reboot: stays in the EKF"
                         : "vertical held out of the EKF and the apogee vote until it qualifies");
            if (!GnssAscentGate::baroVotes(gnss_admit_state))
                ESP_LOGW(TAG, "[RECOVERY] Barometer judged stuck before the reboot: "
                              "no apogee vote for the rest of the flight (#1764)");

            ESP_LOGW(TAG, "[RECOVERY] Pyro: apogee=%d fired=[%d,%d,%d,%d]",
                     pyro_apogee_detected,
                     snap.pyro1_fired, snap.pyro2_fired,
                     snap.pyro3_fired, snap.pyro4_fired);

            // Restore flight references
            ground_pressure_pa = snap.ground_pressure_pa;
            ref_lat_rad = snap.ref_lat_rad;
            ref_lon_rad = snap.ref_lon_rad;
            ref_alt_m   = snap.ref_alt_m;
            have_ref_pos = true;
            ref_pos_frozen = true;
            // #834 item 4: the accumulator is frozen from here on, so ref_pos_count
            // can never climb again this flight. Re-seed it from the snapshot's
            // convergence evidence, otherwise it stays 0 and the GNSS main-deploy
            // backstop is structurally dead for the whole recovered descent.
            ref_pos_count = snap.ref_datum_converged
                                ? config::MAIN_DEPLOY_REF_MIN_FIXES : 0;
            ground_pressure_found = true;

            // Restore the board→rocket orientation BEFORE the EKF state —
            // the snapshot's quaternion/velocities/biases were estimated in
            // this rocket frame, and every conversion from here on must
            // match it (the boot default from config may differ when the
            // pad auto-detect re-oriented before launch).
            {
                float q[4];
                for (int i = 0; i < 4; ++i) {
                    q[i] = (float)snap.b2r_q[i] / ORIENT_QUAT_WIRE_SCALE;
                }
                float R[9];
                orientQuatToMatrix(q, R);
                const uint8_t b2r_mode = ThrustAxisPolicy::snapshotMode(snap.b2r_mode);
                applyBoardToRocketRotation(R, snap.b2r_code, b2r_mode, 0);
                ESP_LOGW(TAG, "[RECOVERY] Board→rocket orientation restored: %s (mode %u)",
                         orientCodeName(snap.b2r_code), (unsigned)b2r_mode);
                // #1755: a frame the boost thrust axis disproved before the
                // reboot stays disproved: burnout, the roll rate, the pitch
                // voter and roll control read as they did.  The check itself
                // never runs again in a restored flight.
                float axis[3];
                if (ThrustAxisPolicy::restoredVerdict(snap.b2r_mode, axis))
                {
                    orient_frame_disproved = true;
                    orient_thrust_mismatch = true;
                    for (int i = 0; i < 3; ++i) orient_burnout_axis[i] = axis[i];
                    ESP_LOGW(TAG, "[RECOVERY] the boost thrust axis had disproved this AUTO frame: "
                                  "burnout and the roll rate read rocket (%+.0f, %+.0f, %+.0f); the "
                                  "pitch apogee voter and roll control stay down",
                             (double)axis[0], (double)axis[1], (double)axis[2]);
                }
            }

            // #1154 item 9: restore the flight maxima. Without this a flight
            // that rebooted after apogee reported the highest point of its
            // DESCENT as the apogee — the recovered flight's own telemetry
            // disagreed with its log.
            //
            // Seed KINEMATICS, not just the file-scope mirrors: the flight
            // loop reassigns max_alt_m/max_speed_mps from kinematics every
            // tick, so restoring only the mirrors would be silently undone on
            // the very next pass. kinematics owns these; the mirrors follow.
            //
            // #1754: the reported maximum keeps the snapshot's, but the running
            // maximum the barometer's apogee tests measure against takes it
            // only past apogee. Before apogee the snapshot's altitude is behind
            // the climb; seeded, the 50 m spike window refused every reading
            // above it and apogee came late in the descent, back near the
            // snapshot's altitude (80-120 m/s down after a boost or coast
            // reboot). Unseeded, the first reading of this boot sets it.
            kinematics.restoreFlightMaxima(snap.max_alt_m, snap.max_speed_mps,
                                           snap.pyro_apogee_detected != 0);
            max_alt_m     = kinematics.maxAltitudeReported();
            max_speed_mps = kinematics.max_speed;
            ESP_LOGW(TAG, "[RECOVERY] flight maxima restored: alt %.1f m (apogee tests from %s), speed %.1f m/s",
                     (double)max_alt_m,
                     snap.pyro_apogee_detected ? "it" : "this boot's readings",
                     (double)max_speed_mps);

            // Restore control state
            ekf_initialized  = snap.ekf_initialized != 0;
            // #1762: a degraded start stands through a reboot in flight. The
            // restored filter's position is the degraded start's (0 N 0 E
            // without a pad datum), no place for the receiver's fixes or raw
            // epochs; before, a receiver that answered after the reboot was
            // fused into it.
            gnss_absent_flight = nav_start::restoredWithoutGnss(snap.ekf_initialized);
#if TR_RAW_GNSS_SHADOW
            raw_gnss_held = gnss_absent_flight;
#endif
            if (gnss_absent_flight)
                ESP_LOGW(TAG, "[RECOVERY] the navigation filter's degraded start stands: GNSS stays out of it "
                              "for the flight");
            guidance_enabled = snap.guidance_enabled;
            // The launch origin and heading trust are not in the snapshot
            // (it is at the frame ceiling), so guidance_origin and
            // guidance_heading_trusted keep their boot values -- invalid,
            // untrusted -- and a guided flight that reboots finishes
            // roll-only, its status frames saying GF_NO_ORIGIN.
            servo_enabled    = (snap.servo_enabled & SNAP_SERVO_ENABLED) != 0;
            // #1768: an eject before the reboot cuts the fins again on the
            // first INFLIGHT pass, whatever detected it.
            fin_cut_restored = (snap.servo_enabled & SNAP_SERVO_FINS_CUT) != 0;
            if (fin_cut_restored)
                ESP_LOGW(TAG, "[RECOVERY] past the eject: the fins' pulses and rail stay cut (#1768)");
            landed_actions_done = false;
            landed_sends = LandedSends::State{};

            // Restore EKF state.  The wire snapshot stores only the
            // diagonal of P (cross-correlations get rebuilt over the
            // next ~0.5-1 s of measurement updates) — see
            // FlightSnapshotData comment in RocketComputerTypes.h.
            if (snap.ekf_initialized) {
                EkfStateSnapshot ekf_state = {};
                memcpy(ekf_state.pos_rrm,     snap.ekf_pos_rrm,     sizeof(ekf_state.pos_rrm));
                memcpy(ekf_state.vel_ned_mps, snap.ekf_vel_ned_mps, sizeof(ekf_state.vel_ned_mps));
                memcpy(ekf_state.quat,        snap.ekf_quat,        sizeof(ekf_state.quat));
                memcpy(ekf_state.accel_bias,  snap.ekf_accel_bias,  sizeof(ekf_state.accel_bias));
                memcpy(ekf_state.gyro_bias,   snap.ekf_gyro_bias,   sizeof(ekf_state.gyro_bias));
                // Zero P here; setCovFromDiag fills the diagonal below.
                memset(ekf_state.P, 0, sizeof(ekf_state.P));
                // #1139 item 2: stamp the restored filter with the CURRENT
                // epoch, not the stored one.
                //
                // ekf_t_prev_us is a boot-relative esp_timer stamp — an
                // uptime, not a clock. Copying the previous boot's value into
                // a filter whose clock restarted at zero makes the first
                // post-recovery tick compute dt across two epochs: the uint32
                // subtraction wraps to ~4200 s and TR_GpsInsEKF clamps it to
                // the 0.1 s ceiling, so the restored state is propagated, and
                // process noise Q injected, for 100 ms instead of ~2 ms — a
                // 50x oversized first step on a filter that has just been
                // handed a flight mid-descent.
                //
                // The degenerate case is quieter and no better: if the stored
                // value happens to equal the first post-recovery IMU stamp,
                // the #440 frozen-timestamp guard drops the tick instead.
                //
                // The flight's own times are rebased above, from the
                // snapshot's elapsed-since-launch form onto this boot's start
                // (#1777). This one is the filter's step stamp, not a flight
                // time: it takes this moment, so the first step is ~2 ms.
                ekf_state.t_prev_us = (uint32_t)time_us();
                // v5: euler is not on the wire any more. setState() derives it
                // from the restored quaternion, so leaving it zero here is
                // correct rather than lossy.
#if TR_RAW_NAV_P4
                // The raw filter's: the geoid separation its heights were
                // turned by before the reboot (a crash boot leaves the
                // receiver out, a cold one has none for a while), and its
                // start waits up to 3 s for the barometer to give the height
                // it starts at (rawRestoreSeedReady, raw_nav_policy.h). A
                // snapshot over the transonic lockout's speed starts the
                // lockout at once (the restored filter's own speed releases
                // it), and the start takes the snapshot's height without
                // waiting on a barometer it could not use. With no filter
                // this boot (the crash-loop rule, a failed start) none of it:
                // the separation is kept for the snapshots this boot sends.
                // (The one image: when it flies the raw filter this boot.)
                RAW_NAV_WHEN(RAW_ON)
                {
                if (std::isfinite(snap.reserved_v5) && snap.reserved_v5 != 0.0f)
                    ekf.setGeoidSeparation(snap.reserved_v5);
                if (raw_nav_started)
                {
                    const float snap_spd = sqrtf(snap.ekf_vel_ned_mps[0] * snap.ekf_vel_ned_mps[0] +
                                                 snap.ekf_vel_ned_mps[1] * snap.ekf_vel_ned_mps[1] +
                                                 snap.ekf_vel_ned_mps[2] * snap.ekf_vel_ned_mps[2]);
                    RawNavPolicy::MachConfig mach_cfg;
                    mach_cfg.on_mps = config::BARO_MACH_LOCKOUT_ON;
                    raw_restore_at_speed = config::BARO_MACH_LOCKOUT_ON > 0.0f &&
                                           RawNavPolicy::restoreLocks(raw_nav_started, snap_spd, mach_cfg);
                    raw_restore_ms = now_ms;
                    if (raw_restore_at_speed)
                    {
                        mach_locked_out = true;
                        ESP_LOGW(TAG, "[RECOVERY] the snapshot's speed %.0f m/s is over %.0f: the barometer is "
                                      "locked out (transonic) until the restored filter reads under %.0f m/s",
                                 (double)snap_spd, (double)config::BARO_MACH_LOCKOUT_ON,
                                 (double)config::BARO_MACH_LOCKOUT_OFF);
                    }
                    RawNavPolicy::armRestoreHold(raw_restore_hold, now_ms);
                    ESP_LOGW(TAG, "[RECOVERY] raw filter: geoid separation %s; its start %s",
                             snap.reserved_v5 != 0.0f ? "the snapshot's" : "not in the snapshot (0)",
                             raw_restore_at_speed ? "takes the snapshot's height (the barometer is locked out)"
                                                  : "waits for the barometer (3 s at most)");
                }
                else
                {
                    ESP_LOGE(TAG, "[RECOVERY] *** the restored flight has NO NAVIGATION FILTER *** (not started "
                                  "this boot): the barometer and the receiver's PVT vote alone");
                }
                }
#endif
                ekf.setState(ekf_state);
                // Copy diag to a local before passing to the float(&)[15]
                // reference — packed-struct fields can't bind directly.
                float P_diag_local[15];
                memcpy(P_diag_local, snap.ekf_P_diag, sizeof(P_diag_local));
                ekf.setCovFromDiag(P_diag_local);

                // Inflate covariance for reboot uncertainty.
                for (int i = 0; i < 3; i++) ekf.inflateCovDiag(i, 25.0f);     // pos: 5m sigma
                for (int i = 3; i < 6; i++) ekf.inflateCovDiag(i, 25.0f);     // vel: 5 m/s
                // #1769: and so outside the restore hold's trusted velocity
                static_assert(25.0f > 4.0f * config::EKF_VEL_VAR_OK,
                              "a restored GpsInsEKF must start far outside the trusted velocity (#1769)");
                for (int i = 6; i < 9; i++) ekf.inflateCovDiag(i, 0.03f);     // attitude: ~10°
                ESP_LOGW(TAG, "[RECOVERY] EKF state restored (P diag from snap, off-diag rebuilding)");
            }

            // #1176: arm the interlock. From here until the gate sees live
            // evidence of flight, no deployment channel may leave Idle and the
            // restored apogee is withheld from both trigger conditions. This is
            // the difference between resuming a flight and resurrecting one.
            RecoveryArmGate::reset(recovery_arm_state, now_ms);
            recovery_gate_active  = true;
            recovery_apogee_armed = false;
            recovery_restore_ms   = now_ms;
            // #1776: and the restored-burnout evidence, from this boot
            RestoredBurnout::reset(restored_burnout_state);
            if (!burnout_detected)
                ESP_LOGW(TAG, "[RECOVERY] the snapshot has no burnout: it latches on the live "
                              "detector, or on this boot's evidence of being past thrust once the "
                              "gate opens (#1776)");

            // Owner's decision 4: a boot that came up believing a flight is in
            // progress must be UNMISTAKABLE at the prep table, because with a
            // live token the board now powers itself up the moment the pack is
            // connected rather than waiting for the app's power button. Both
            // LEDs held on is a state no other boot path produces — a normal
            // boot leaves red on and blue off — so it reads at a glance from
            // across a table without needing the app or the log.
            gpio_set_level((gpio_num_t)(config::RED_LED_PIN), 1);
            gpio_set_level((gpio_num_t)(config::BLUE_LED_PIN), 1);
            ESP_LOGW(TAG, "[RECOVERY] Deployment channels INHIBITED until live "
                          "flight evidence — restored apogee withheld");

            // Hold servos neutral for 500ms while EKF settles, and past that
            // until the restored filter's velocity is trusted again (#1769,
            // restore_control_policy.h): the snapshot's speed is the gap's
            // flight short, and the gain schedule runs on it.
            reboot_recovery = true;
            reboot_recovery_telem = true;
            restore_hold_noted = false;
            restore_had_filter = ekf_initialized;
            servo_settle_end_ms = now_ms + 500;

            // Mark launch flag so kinematic checks don't re-trigger launch detection
            kinematics.launch_flag = true;
            // #1153 item 2: and the apogee latch, from the same field
            // pyro_apogee_detected was restored from above.  The kinematics
            // flag is the master vote pyro_apogee_detected is DERIVED from
            // (one tick later, in servicePyroChannels), so a flight that
            // rebooted past apogee came back with the two disagreeing — pyro
            // true, kinematics false — and everything that reads the
            // kinematics one behaved as if the vehicle were still climbing:
            // the AHRS accel correction stayed off (post_apogee, in the EKF
            // tick), the GNSS heading aids kept assuming nose-first flight
            // (#1135), NSF2_MASTER_APOGEE read clear, and every landing
            // detector — impact, the vote, quiescence, baro-only — was gated
            // shut until a vote re-derived apogee from this boot's data.
            // Above 15 m with a healthy barometer that takes about a second
            // (the post-burnout settle); below it, or after a touchdown
            // reboot, there is nothing left to vote on, and LANDED then came
            // only from the #1176 refutation (30 s of stillness) or the
            // flight timeout.
            //
            // The sub-flags stay false, exactly as enterInflight() leaves
            // them: they are live votes and re-derive on this boot's data.
            // The deployment triggers are NOT touched by this — they consume
            // pyro_apogee_detected through the #1176 interlock, and the
            // restored apogee stays withheld from them until the gate has
            // seen live evidence of flight.
            if (snap.pyro_apogee_detected) {
                kinematics.apogee_flag = true;
                ESP_LOGW(TAG, "[RECOVERY] apogee latch restored — landing "
                              "detection and post-apogee estimation active");
            }
        }

        // Clear the stale snapshot only on a POSITIVE "there is no flight"
        // answer from the OC.
        //
        // #834 item 3 established the rule this implements: after a failed
        // recovery the record must SURVIVE, because a follow-up brownout gets
        // another chance at it and clear-on-failure used to destroy the
        // snapshot on exactly the path that could not read it. That rule was
        // previously expressed as "clear on a normal reset reason", which
        // #1176 removes as unsound — a power-loss boot took the clear branch
        // and overwrote the record of the flight it was in the middle of.
        //
        // Expressed on the answer instead, it is strictly tighter: no answer
        // means no clear, on every reset reason. A genuinely ended flight is
        // cleared by the LANDED one-shot and by the OC's own retirement of its
        // stores.
        //
        // What this clear retires is an in-flight frame the OC handed back
        // and this FC refused (a sim flight, another snapshot VERSION), which
        // would otherwise be offered again on every boot until it ages out.
        // The OC's own "no flight in progress" needs none: its stores hold
        // nothing to retire. And a clear sent then would do harm: it carries
        // the FC's uptime as its flight_elapsed_ms, and the OC's #846 replay
        // filter would drop the next flight's INFLIGHT frames as replays until
        // their elapsed time passed it, leaving the first seconds of that
        // flight unrecoverable.
        if (!reboot_recovery && answered_no_flight && refused_inflight) {
            clearFlightSnapshot();
        }
    }

    // #848: reconcile an inherited power hold now that the flight state is
    // known (pwr_hold_policy.h carries the decision table + rationale).
    fcReconcilePowerHoldAtBoot();

    // #1600 the rig replay (TR_SIM_REPLAY builds, SimReplay.h): the flight the
    // build carries is the sensors' from here -- the pad until the receiver's
    // fixes give the clock, then the flight at the receiver's GPS time while
    // the COCOM rig plays the same flight's GNSS. It runs as a sim (the
    // dry-fire gate holds; the log says sim) with the receiver's output passing
    // through. Never over a restored flight; false in every other build.
    if (rocket_state != INFLIGHT && sensor_collector.startReplay())
        ESP_LOGW(TAG, "[SIM] RIG REPLAY build: the sensors are the carried flight's; "
                      "the GNSS is the rig's");

    ESP_LOGI(TAG, "Setup complete");
    ESP_LOGI(TAG, "Setup complete…");
    // #1176: do NOT flash on a recovery boot. The restore block drives both
    // LEDs on deliberately (owner's decision 4) as the operator's only
    // at-a-glance cue that this board came up believing a flight is in
    // progress, and starting the normal boot flash here would drive blue back
    // low and erase it.
    if (!recovery_gate_active) triggerBlueLedFlash(time_ms());

    // Last boot report: from here the state machine runs and NonSensorData
    // carries rocket_state, so the app switches to showing real states.  Any
    // degraded bits accumulated above ride this final frame so a boot that
    // finished imperfectly still says so.
    fcSetupWatchdogStop();   // setup finished: not a stall
#if TR_RAW_NAV_SDR
    // The gnss-sdr-dev image's verdict on the board (sdr_nav_start_policy.h):
    // its driver listens whether or not one is there, so the boot waits a
    // moment for a frame of the board's 4001 (its status, once a second from
    // its receiver's start) -- never on a restored flight -- and says
    // FCB_DEG_GNSS when there is none
    RAW_NAV_WHEN(RAW_IS_SDR)
    {
        while (rocket_state != INFLIGHT && !sensor_collector_hw.gnssBoardHeard() &&
               millis() - sdr_sensors_started_ms < sdr_nav_start::kHeardMs)
            delay_ms(50);
        const bool silent = sdr_nav_start::boardSilent(sensor_collector_hw.gnssBoardHeard(),
                                                       millis() - sdr_sensors_started_ms);
        if (silent)
            ESP_LOGE(TAG, "[GNSS] *** NOTHING HEARD FROM THE GNSS-SDR-DEV BOARD on J1 (%lu ms): the navigation "
                          "filter starts without it unless it comes (2 min on the pad, at once when armed) ***",
                     (unsigned long)(millis() - sdr_sensors_started_ms));
        fcBootStatus(FCB_COMPLETE, silent ? FCB_DEG_GNSS : 0);
    }
#if TR_RAW_NAV_AUTO
    else
        fcBootStatus(FCB_COMPLETE);
#endif
#else
    fcBootStatus(FCB_COMPLETE);
#endif
}

// Defined with the INFLIGHT-entry section below; resetFlightStateForSim()
// needs it first (#1153 item 3).
static void magCalEndSession(const char* why);

// ==========================================================================
// SECTION: Simulator re-arm
// ==========================================================================
// #393: reset the flight state machine for a sim run.  Used on the sim START
// edge (fresh run — the sim's equivalent of a reboot), on an explicit sim
// STOP (SIM_STOP_CMD → abort back to READY), and (#1104) on a sim that ended
// with the FC NOT in LANDED — the #971 give-up — which is treated exactly like
// a Stop.  Deliberately NOT called on the sim's natural completion (SIM_LANDED
// → SIM_IDLE with the FC in LANDED), so a flown-out sim still holds LANDED to
// validate the post-flight lockout.  `edge` labels the log.
static void resetFlightStateForSim(const char* edge)
{
    // Also resets GNSS state: the sim injects synthetic GNSS (fix=3, sats=12);
    // a stale copy would otherwise immediately re-trip READY -> PRELAUNCH.
    pyroSafeAll();
    pyro_edge_snapshot_owed = false;   // #1760
    // #1104: whichever edge brought us here, the flight the sim was driving is
    // over.  Drop the dry-fire latch (the START edge re-sets it right after
    // this returns) and re-sync the edge detector, so the handler in loop_fc()
    // does not ALSO see a user Stop's stopSim() as a falling edge and reset a
    // second time.
    sim_flight_latched = false;
    prev_sim_active    = sensor_collector.isSimActive();
    // The apogee vote by sensor: the sim's IMU is another vehicle; level on
    // its own pad before its launch.
    inertial_vert.reset();
    // #1755: and its boost thrust axis judged its own frame, not the board's
    // on the pad now (the flag used to stay in READY telemetry after a sim).
    orient_thrust_mismatch = false;
    orient_frame_disproved = false;
    pwrHoldRelease("sim reset");  // #848: a sim abort exits INFLIGHT without LANDED
    // A sim start/stop used to leave a REAL camera powered and the start phase
    // machine armed — and with the sim driving rocket_state to INFLIGHT, that
    // armed machine takes the in-flight blind-record shortcuts.  The start
    // machine is disarmed immediately; a live recording gets a proper stop and
    // file finalize rather than a power cut (it used to be cut mid-file).
    cameraWindDown(time_ms(), "sim reset");
    // #1153 item 3: a sim reset is the sim's equivalent of a reboot, and a
    // reboot ends a mag-cal session — the RAM side is gone and the chip comes
    // back up on the persisted offsets.  Do the same.  A Start cannot reach
    // this from MAG_CALIBRATION any more (SIM_START is refused there), but a
    // Stop or the #971 give-up can, for a session opened from READY while a
    // sim sat on its synthetic pad.  Before this the reset wrote
    // rocket_state = READY and touched none of the session: the OFFSET
    // registers MAG_CAL_START zeroed stayed at zero, the sampling feed (gated
    // on the state) stopped so the session could never complete, and nothing
    // restored the priors — every later flight in this boot flew an
    // uncalibrated magnetometer that the EKF's magnitude gate rejected
    // outright, so heading aiding was silently dead.
    if (mag_cal_session_active || rocket_state == MAG_CALIBRATION) {
        magCalEndSession("sim reset");
        mag_cal_start_ms = 0;
    }
    rocket_state = READY;
    post_flight_lockout = false;  // #317: a deliberate sim start/stop re-arms
    ground_pressure_found = false;
    GroundRefFreeze::reset(ground_ref_freeze);   // #1108
    out_ready = false;
    landed_sends = LandedSends::State{};
    landed_actions_done = false;
    landed_debounce = landing_transition::State{};   // #297, #1137
    kinematics.reset();
    ekf_initialized = false;
    have_ref_pos = false;
    ref_pos_frozen = false;
    ref_lat_sum = ref_lon_sum = ref_alt_sum = 0.0;
    ref_pos_count = 0;
    ref_pos_first_time_ms = 0;
    ref_from_nav = false;
    // #1783: the pad survey's pad average. A sim's launch froze it on the
    // fixes from before the sim, which are this pad's: open it again, so it
    // takes the rail's fixes as it would have with no sim. A real flight's,
    // or a rig replay's, is a pad the board has left: start it over, as a
    // reboot would (pad_average.h)
    switch (PadAvg::simReset(pad_avg))
    {
        case PadAvg::AtSimReset::Reopened:
            ESP_LOGI(TAG, "[PADCAL] sim %s: the pad average a sim's launch froze is open again "
                          "(%lu fixes from before the sim kept) (#1783)",
                     edge, (unsigned long)pad_avg.n);
            break;
        case PadAvg::AtSimReset::Restarted:
            ESP_LOGI(TAG, "[PADCAL] sim %s: the pad average a real flight's or a rig replay's "
                          "launch froze restarted (#1783)", edge);
            break;
        case PadAvg::AtSimReset::Unchanged:
        default:
            break;
    }
    ekf_gnss_feed.reset();
    GnssAscentGate::reset(gnss_admit_state);   // back on the pad: GNSS flows, pad offset relearned
#if TR_RAW_NAV_P4
    RawVoteGuard::reset(raw_guard);            // the raw filter votes again in the next flight
    raw_nav_restarts = 0;
    raw_restore_at_speed = false;              // a restore's lockout was that flight's
#endif
    gnss_started = false;
    have_gnss_si = false;
    // #557: a sim injects synthetic GNSS, so re-evaluate the degraded path from
    // scratch — clear the degraded-flight latch and restart the settle so the
    // sim's ~100 ms first fix reaches the normal init path before any fallback.
    gnss_absent_flight   = false;
    gnss_absent_dwell_ms = millis() + GNSS_ABSENT_INIT_DWELL_MS;
    // #1756, #1762: the sim's fixes are another vehicle's; its start waits on
    // the settle above, not on the receiver's
    nav_last_usable_fix_ms = 0;
    nav_filter_on_fixes    = false;
    nav_reinit_ms          = 0;
    guidance.reset();
    control_mixer.reset();
    roll_rate_pid_standalone.reset();
    servo_control.resetPID();   // the sim flew it: see enterInflight
    burnout_detected = false;
    burnout_time_ms = 0;
    burnout_neg_count = 0;
    // Deployment is a per-flight latch like burnout. Clearing it also puts a
    // dynamic logging rate back to the boost rate for the new flight — without
    // this, a second flight in one boot would log its whole boost at the
    // post-deployment rate.
    tr::deploymentReset(deployment_state);
    deployment_detected = false;
    deployment_time_ms  = 0;
    applyImuRateForFlightPhase();
    guidance_active = false;
    guidance_origin = { 0.0f, 0.0f, false };   // the next launch sets its own
    guidance_heading_trusted = false;
    guidance_inhibit_flags = 0;
    roll_speed_gate_open = false;      // re-arm the control-authority speed gate
    roll_speed_gate_warned = false;
    FinEjectPolicy::reset(fin_eject);  // #1768: a sim's eject cut the rail; up again,
    servoRailSet(true);                //   then the outputs free to drive it
    servo_control.lockOutputs(false);
    reboot_recovery = false;
    reboot_recovery_telem = false;
    // #1176: a sim start/stop is the sim's equivalent of a reboot, so the
    // arming interlock must not carry a verdict across it.
    recovery_gate_active  = false;
    recovery_apogee_armed = false;
    recovery_override_requested = false;
    RecoveryArmGate::reset(recovery_arm_state, millis());
    clearFlightSnapshot();
    // #435: a sim start/stop is the sim's equivalent of a reboot, and a real
    // reboot drops the (RAM-only) Drift-Cast point.  The ref just discarded
    // above is also the frame the point's receipt-time conversion used — the
    // sim's synthetic GNSS rebuilds a DIFFERENT reference, so keeping the
    // point would either fly a bogus E/N or hit the enterInflight fail-safe
    // while the echo kept asserting GEO_ACTIVE.  Drop it, revert the target
    // to the profile-owned point, and refresh the echo so the app SEES the
    // drop (supersede bumps tgt_seq -> the OC's change-detect republishes).
    if (guid_point_valid) {
        guid_point_valid = false;
        pn_target_e = pn_profile_target_e;
        pn_target_n = pn_profile_target_n;
        applyGuidanceConfig();   // re-runs the radius gate + setHorizontalTarget
        ESP_LOGW(TAG, "[GUID PT] sim %s dropped the Drift-Cast point — "
                      "target reverted to profile (%.1f,%.1f)",
                 edge, (double)pn_target_e, (double)pn_target_n);
    }
    (void)guidanceTargetEchoSupersede(
        out_status_query_data, guidanceFlownTargetSrc(false, pn_target_mode));
    ESP_LOGI(TAG, "[STATE] Sim %s -> READY", edge);
}

// ==========================================================================
// SECTION: INFLIGHT entry
// ==========================================================================
// Loop is responsible for reading sensor data
// INFLIGHT entry — everything that must happen exactly once at launch
// (state flip, per-flight resets, EKF/guidance degraded-mode handling).
// Factored out of the PRELAUNCH case so the #382 READY-launch fallback
// promotes through the IDENTICAL path and the two can never drift.
// #1118: end a mag-cal session and roll the chip back to the prior offsets.
// Factored out of the MAG_CAL_ABORT handler so the timeout and the launch
// failsafe cannot drift from it — leaving the OFFSET regs zeroed is what makes
// a stranded session corrupt the magnetometer as well as inhibit launch.
static void magCalEndSession(const char* why)
{
    if (mag_cal_session_active)
    {
        const bool ok = programMagOffset(
            mag_cal_prior_cx, mag_cal_prior_cy, mag_cal_prior_cz);
        ESP_LOGI(TAG, "[MAGCAL] %s — restored prior %s offset (%d,%d,%d) %s",
                 why, magCalChipName(), (int)mag_cal_prior_cx, (int)mag_cal_prior_cy,
                 (int)mag_cal_prior_cz, ok ? "OK" : "FAIL");
    }
    mag_cal_session_active  = false;
    mag_cal_verify_active   = false;
    mag_cal_entry_alt_ok    = false;
    mag_cal_climb_since_ms  = 0;
    mag_calibrator.abort();
    mag_cal_status_dirty    = true;
}

// Every way out of MAG_CALIBRATION back to READY (verify pass, force-apply,
// abort, session timeout). The loop neither inits nor updates the navigation
// filter during the session, so the raw filter saw none of the turning: it
// would bridge the gap with one step on a still gyro, or restart from the
// attitude of its pre-session init (V10 pre-flight review, 2026-11-18: a 90 deg
// roll during the session, then raised vertical, left 49 deg of tilt error at
// launch). Re-init from gravity, as an orientation change does.
static void magCalBackToReady()
{
    rocket_state = READY;
    // #1756, #1762: a session's exit is a re-init on the pad: the receiver's
    // grace runs from here when the filter flew on its fixes before (or was
    // waiting to after an earlier re-init: a re-snap just before the session
    // started). The rocket was being turned, so its fixes may have failed the
    // init gate for the whole session.
    if (nav_filter_on_fixes || nav_reinit_ms != 0)
    {
        const uint32_t m = millis();
        nav_reinit_ms = m ? m : 1u;
    }
    if (ekf_initialized)
    {
        ekf_initialized = false;
        ESP_LOGI(TAG, "[MAGCAL] EKF re-init scheduled: the vehicle was turned during the session");
    }
}

static void enterInflight(uint32_t now_ms, const char* from_state)
{
    rocket_state = INFLIGHT;
    launch_time_millis = now_ms;
    // A launch can land mid boot self-test (READY -> PRELAUNCH is automatic and
    // the sweep runs for seconds). The flight control path drives all four
    // outputs from this tick on, so abandon the sweep rather than let it keep
    // claiming them; also retire the one-shot so a later sim reset back to
    // READY does not start sweeping a vehicle that has already flown.
    servo_control.cancelWiggle();
    servo_boot_selftest_pending = false;
    // #1176: a launch detected in THIS session is its own live evidence, so
    // the recovery interlock has nothing to decide. Clearing it here also
    // stops a restored-then-refuted flight leaving stale arming state behind
    // for a later launch in the same power cycle.
    recovery_gate_active  = false;
    recovery_apogee_armed = false;
    recovery_override_requested = false;
    RecoveryArmGate::reset(recovery_arm_state, now_ms);
    // #848: latch our own power rail for the duration of the flight (sims
    // included — the release at LANDED/sim-reset makes it harmless and it
    // exercises the mechanism on the bench).
    pwrHoldAssert(from_state);
    // #834 item 4: fresh main-deploy gate for this flight. A normal launch
    // credits the pad phase (the barometer has been alive throughout), so the
    // re-acquire dwell opens no window the legacy predicate did not have.
    MainDeployGate::reset(main_deploy_state, now_ms, /*after_reboot=*/false);
    main_deploy_last_src = MainDeployGate::Source::None;
    // GnssAscentGate: from here the receiver's altitude and vertical velocity
    // are held out of the EKF, and GNSS out of the apogee vote, until it
    // qualifies after burnout.  The GNSS-minus-baro pad offset it will be
    // judged against is frozen now.
    GnssAscentGate::onLaunch(gnss_admit_state, now_ms);
    // The apogee vote by sensor: fly the IMU's own estimate from here.  It
    // must have levelled on a still pad moment in the last 5 s.  On EVERY
    // image (#1752): APOGEE_VOTE_BY_SENSOR drops the navigation filter's
    // velocity and pitch votes on every board, so an image that never launched
    // this lost its accelerometer and gyro voters with nothing in their place.
    // tests/unit/test_inertial_vertical_launch.py keeps it out of any #if.
    inertial_vert.launch(time_us());
    if (inertial_vert.healthy())
        ESP_LOGI(TAG, "[APOGEE] the IMU's own velocity and pitch fly from launch (pitch %.1f deg, g %.3f)",
                 (double)(inertial_vert.pitchRad() * 57.29578f), (double)inertial_vert.gravity());
    else
        ESP_LOGW(TAG, "[APOGEE] the IMU's own velocity and pitch cannot fly: %s -- "
                      "the accelerometer and gyro cast no apogee vote this flight",
                 inertial_vert.failReason());
#if TR_RAW_NAV_P4
    // A new flight: the raw filter votes until this flight's barometer says
    // otherwise, and may restart in it kMaxRestarts times
    RawVoteGuard::reset(raw_guard);
    raw_nav_restarts = 0;
    raw_restore_at_speed = false;
#endif
    // The mosaic-G5 sent every ephemeris when it first decoded it, long before
    // this flight's log began: ask for them all again so the log holds what a
    // replay of its raw measurements needs. A flag for the GNSS poll task;
    // no-op on other receivers.
    sensor_collector_hw.requestGNSSNavResend();
    ESP_LOGI(TAG, "[GNSS] Vertical held out of the EKF and the apogee vote until it "
                  "agrees with the barometer after burnout (pad offset %+.1f m%s)",
             (double)gnss_admit_state.pad_offset_m,
             gnss_admit_state.pad_offset_valid ? "" : ", not learned");
    // Orientation is now latched (estimator only runs in
    // READY/PRELAUNCH).  Start the boost-phase thrust-axis
    // cross-check on what was latched.
    orient_thrust_mismatch = false;
    orient_frame_disproved = false;
    orient_thrust_check.start(time_us());
    // #1755: on AUTO, say how long ago a still pad window last confirmed the
    // frame being flown; the thrust-axis check above tests it in the boost.
    if (b2r_active_mode != ORIENT_MODE_MANUAL)
    {
        if (orient_last_window_ms == 0)
            ESP_LOGW(TAG, "[ORIENT] AUTO frame at launch: %s (mode %u), never confirmed by a still "
                          "pad window (none this boot, or since AUTO was set) -- the thrust-axis "
                          "check is the only test of it",
                     orientCodeName(b2r_active_code), (unsigned)b2r_active_mode);
        else
            ESP_LOGI(TAG, "[ORIENT] AUTO frame at launch: %s (mode %u), last confirmed by a still "
                          "pad window %.1f s before launch",
                     orientCodeName(b2r_active_code), (unsigned)b2r_active_mode,
                     (double)(now_ms - orient_last_window_ms) / 1000.0);
    }
    // Safety: warn and disable guidance if EKF never initialized
    if (!ekf_initialized) {
        ESP_LOGW(TAG, "[EKF] WARNING: Launching without EKF initialization!");
        if (guidance_enabled) {
            ESP_LOGW(TAG, "[GUIDANCE] Auto-disabled — EKF not initialized");
            guidance_enabled = false;
        }
    }
    // #557: in a GNSS-absent degraded flight the EKF *is* initialized (baro+IMU),
    // so the gate above does not fire — but there is no absolute position frame,
    // so PN/station-keep guidance must not steer.  Force it off here (roll
    // control is untouched; coast_guidance_active also self-gates on have_ref_pos).
    if (gnss_absent_flight && guidance_enabled) {
        ESP_LOGW(TAG, "[GUIDANCE] Auto-disabled — GNSS-absent degraded flight");
        guidance_enabled = false;
    }
    // The pad average and the raw-GNSS filter's survey against it stop here.
    // #1783: the freeze records whose launch it is, for the next sim reset
    PadAvg::freezeAtLaunch(pad_avg, PadAvg::launchKind(sensor_collector.isReplay(),
                                                       sensor_collector.isSimActive(),
                                                       sim_flight_latched));
    // Freeze the ENU reference position at launch
    if (!ref_pos_frozen && have_ref_pos) {
        ref_pos_frozen = true;
        ESP_LOGI(TAG, "[EKF] Ref pos frozen (launch): n=%lu",
                      (unsigned long)ref_pos_count);
    }
    // Guidance's origin is where the rocket left from, not the datum: the
    // datum is wherever the board spent its first two minutes of fixes (both
    // GTVs on 2026-11-01: the prep table, 43 m north of the rail).  The
    // filter's position now is the rail to within the launch-detect lag.
    double launch_lla[3] = { ref_lat_rad, ref_lon_rad, ref_alt_m };
    if (ekf_initialized) ekf.getPosEst(launch_lla);
    guidance_origin = GuidanceGatePolicy::launchOrigin(
        launch_lla[0], launch_lla[1], ref_lat_rad, ref_lon_rad, ref_alt_m,
        have_ref_pos, ekf_initialized);
    // Heading trust is decided here, once, from the pad's last verdict on the
    // magnetometer -- what the pre-launch card showed.  GTV Blue launched
    // with it amber (86 uT against the model's 52) and flew its coast ~90 deg
    // off in heading.
    guidance_heading_trusted = GuidanceGatePolicy::launchHeadingTrusted(
        shGet(non_sensor_data.sensor_health, SH_MAG_SHIFT), SH_OK);
    if (guidance_enabled) {
        ESP_LOGI(TAG, "[GUID] origin = launch point E=%.1f N=%.1f m from the datum%s; "
                      "heading %s",
                 (double)guidance_origin.e_m, (double)guidance_origin.n_m,
                 guidance_origin.valid ? "" : " (NONE: guidance will not steer)",
                 guidance_heading_trusted ? "trusted"
                                          : "NOT trusted (magnetometer not OK): guidance will not steer");
    }
    // #435: re-convert the Drift-Cast geodetic aim point against the launch
    // point — the receipt-time conversion used the then-current running pad
    // average, which is wherever the board was powered up.  Measured from
    // the launch point, the aim point and its REJECT radius mean what the
    // operator meant: from the rail.  Runs BEFORE the first sendFlightSettings
    // emit below (launch+0/100/200 ms) so the logged FlightSettings carries the
    // FLOWN E/N.  If have_ref_pos is false here (READY degraded launch), the
    // receipt-time conversion could never have happened (NOREF gate) and
    // resetFlightStateForSim() clears the point whenever it discards the
    // reference — so guid_point_valid is false and the guard is consistent.
    if (guid_point_valid && have_ref_pos) {
        // Keep-vs-wipe policy is the pure host-tested guidanceLaunchReconvert()
        // (GuidancePointGate.h) — same conversion + REJECT-never-clamp radius
        // rule as the receipt gate.  With no launch origin it falls back to
        // the datum, and guidance will not steer anyway (GF_NO_ORIGIN).
        const double base_lat = guidance_origin.valid ? launch_lla[0] : ref_lat_rad;
        const double base_lon = guidance_origin.valid ? launch_lla[1] : ref_lon_rad;
        const GuidanceLaunchTarget lt = guidanceLaunchReconvert(
            guid_point_lat_deg, guid_point_lon_deg,
            base_lat, base_lon, ref_alt_m,
            config::GUIDANCE_MAX_AIM_RADIUS_M);
        if (lt.point_kept) {
            ESP_LOGI(TAG, "[GUID PT] launch re-convert: E=%.2f N=%.2f (was %.2f,%.2f)",
                     (double)lt.e_m, (double)lt.n_m,
                     (double)pn_target_e, (double)pn_target_n);
            pn_target_e = lt.e_m;
            pn_target_n = lt.n_m;
        } else {
            // Reachable when the board was powered away from the rail: the
            // point was accepted against the datum, and the launch point can
            // sit tens of metres from it.  Fail SAFE to overhead rather than fly an out-of-policy
            // point; drop guid_point_valid so the settings snapshot records
            // what actually flies, and refresh the echo so the app's Unit
            // target row stops asserting a point that no longer flies (the
            // OC only sees it after landing — the FC skips polls INFLIGHT —
            // but the post-flight state must not lie).
            ESP_LOGW(TAG, "[GUID PT] launch re-convert exceeds %.0f m — "
                          "forcing (0,0) overhead",
                     (double)config::GUIDANCE_MAX_AIM_RADIUS_M);
            pn_target_e = 0.0f;
            pn_target_n = 0.0f;
            guid_point_valid = false;
            (void)guidanceTargetEchoSupersede(out_status_query_data,
                                              GUID_TGT_NONE);
        }
        guidance.setHorizontalTarget(pn_target_e, pn_target_n);
    }
    // #297: do NOT re-capture ground pressure here.  launch_flag
    // lags real liftoff, so bmp_latest_si is already a few m up and
    // would bias AGL (and the ALTITUDE_ON_DESCENT main-deploy height)
    // low for the whole flight.  Keep the reference frozen from
    // READY/PRELAUNCH — the baro path stops updating ground_pressure_pa
    // once state leaves INIT/READY/MAG_CAL, so it's already the last
    // on-pad value here.
    max_alt_m = 0.0f;
    max_speed_mps = 0.0f;
    landed_actions_done = false;
    landed_sends = LandedSends::State{};             // #1779: with the latch above
    sim_oc_log_end_owed = false;                     // #1780: not this flight's log to end
    landed_debounce = landing_transition::State{};   // #297, #1137
    // Clear apogee/landing flags so they start clean at launch.
    // launch_flag is intentionally preserved (it got us here).
    // Per #142/#143: the original reset cleared only baro and
    // velocity flags, leaving stale gps_apogee, pitch_apogee,
    // and master apogee_flag values that could survive a
    // reboot-recovery into the next ascent.
    kinematics.alt_apogee_flag = false;
    kinematics.vel_u_apogee_flag = false;
    kinematics.gps_apogee_flag = false;
    kinematics.pitch_apogee_flag = false;
    kinematics.apogee_flag = false;
    kinematics.apogee_single_sensor_flag = false;
    kinematics.alt_landed_flag = false;
    kinematics.max_speed = 0.0f;
    // Reset guidance state for new flight
    guidance.reset();
    control_mixer.reset();
    roll_rate_pid_standalone.reset();
    // And the roll-only flight PID (V10 pre-flight review, 2026-11-18). TR_PID
    // takes dt from the clock since its last call, so a sim earlier in this
    // power cycle left it a dt of the whole pad wait and an integrator ready to
    // hold up to the fin limit on the first control tick of the real flight.
    servo_control.resetPID();
    burnout_detected = false;
    burnout_time_ms = 0;
    burnout_neg_count = 0;
    // Deployment is a per-flight latch like burnout. Clearing it also puts a
    // dynamic logging rate back to the boost rate for the new flight — without
    // this, a second flight in one boot would log its whole boost at the
    // post-deployment rate.
    tr::deploymentReset(deployment_state);
    deployment_detected = false;
    deployment_time_ms  = 0;
    applyImuRateForFlightPhase();
    guidance_active = false;
    guidance_tilt_inhibited = false;   // clear tilt-limit latch
    guidance_inhibit_flags = 0;
    roll_speed_gate_open = false;      // re-arm the control-authority speed gate
    roll_speed_gate_warned = false;
    FinEjectPolicy::reset(fin_eject);  // #1768: no eject yet; the rail up for the flight,
    servoRailSet(true);                //   then the outputs free to drive it
    servo_control.lockOutputs(false);
    // Reset pyro channels on launch. ARM stays LOW until a
    // channel's trigger fires (per-fire arming on new PCB).
    pyro_apogee_detected = false;
    pyro_apogee_time_ms  = 0;
    pyro_fired_this_flight = false;   // #1753: the timeout's after-fire hold is per flight
    pyro_charge_fired = false;        // #1768: no eject yet
    fin_cut_restored = false;
    pyro_edge_snapshot_owed = false;  // #1760: a frame owed to a previous flight is not this one's
    pyro_last_fire_ms      = 0;
    // #382: re-arm the per-flight settings snapshot (#165) —
    // without this only the first flight/sim per boot emitted
    // FlightSettingsData, so sim runs #2+ in one boot had no
    // settings block in their reports.
    settings_emit_count = 0;
    portENTER_CRITICAL(&pyro_spinlock);
    for (int i = 0; i < 4; ++i) {
        pyro_ch[i].state          = PyroChState::Idle;
        pyro_ch[i].phase_start_ms = 0;
    }
    portEXIT_CRITICAL(&pyro_spinlock);
    ESP_LOGI(TAG, "[STATE] %s -> INFLIGHT (ground_p=%.0f)",
                  from_state, (double)ground_pressure_pa);
    // #1102: which detector latched, and what the barometer claimed on that
    // tick.  An accel-only latch with a HEALTHY barometer means it was fresh
    // and in range but never saw the climb -- the blocked-static-port
    // signature.  Apogee then rests on the EKF/GNSS/pitch voters and the main
    // on the GNSS backstop (#834), so say so where the operator can read it.
    switch (kinematics.launch_path)
    {
        case TR_KinematicChecks::LaunchPath::BaroClimb:
            ESP_LOGI(TAG, "[LAUNCH] latched by accel + baro-confirmed climb");
            break;
        case TR_KinematicChecks::LaunchPath::AccelOnly:
            if (kinematics.launch_baro_healthy)
                ESP_LOGW(TAG, "[LAUNCH] latched by the accel-only fallback with a "
                              "HEALTHY barometer that showed no climb -- suspect a "
                              "blocked/taped static port (#1102); recovery will run "
                              "on the baro-independent paths only");
            else
                ESP_LOGW(TAG, "[LAUNCH] latched by the accel-only fallback, "
                              "barometer UNHEALTHY (dead or stale, #258)");
            break;
        case TR_KinematicChecks::LaunchPath::BaroOnly:
            ESP_LOGW(TAG, "[LAUNCH] latched by the baro-only fallback with the IMU "
                          "stale or absent (#1108); no burnout detect and no apogee "
                          "vote -- apogee rests on the baro backstop, the main on "
                          "the baro gate");
            break;
        default:
            ESP_LOGI(TAG, "[LAUNCH] launch_flag set outside the detector");
            break;
    }
}

// ==========================================================================
// SECTION: OTA relay command handlers
// ==========================================================================
// The three OC commands of an FC-relay update session, served from the OC
// command dispatch in loop_fc() and, in rescue mode, from fcRescueTask(). One
// body for both, so a board in rescue mode takes an update exactly the way a
// running one does.
static void fcOtaHandleBegin()
{
    FcOtaWdtWindow _ota_wdt;   // #1142 item 3
    // #8 Phase 4: OTA relay from the OC. Refuse unless READY so an
    // OTA can't start mid-flight (mirrors the cal handlers). Read
    // the image header (size + sha256) and begin the session
    // (erases ota_1). Image bytes arrive over I2S in Layer 3;
    // Layer 2 exercises just this control handshake.
    if (isCommandLockoutState(rocket_state))
    {
        // Block OTA only in the genuinely-unsafe states (INFLIGHT,
        // MAG_CALIBRATION) — same lockout as the test commands (#218).
        // READY/PRELAUNCH/LANDED are all fine: a GPS lock on the
        // bench puts us in PRELAUNCH, and the OTA reboot lands in a
        // safe state anyway.
        ESP_LOGW(TAG, "[OTA] BEGIN refused: state=%u (no OTA while INFLIGHT or in MAG_CALIBRATION)",
                 (unsigned)rocket_state);
        sendOtaRelayStatus(OTA_RELAY_VERIFY_FAILED, 0, 0);
    }
    else
    {
        if (fc_ota_data_mode)
        {
            // #1116: a BEGIN while an image session is still open is
            // the operator's retry after a session nobody ended (the
            // OC's FINISH/ABORT was dropped, or the OC rebooted mid-
            // transfer). begin() used to refuse it with AlreadyActive,
            // and that refusal rode the idle I2S sender — so the retry
            // could never work either. Supersede the old session
            // instead, silently: no ABORTED status, because a terminal
            // status would end the relay session the OC has just
            // opened for THIS begin.
            ESP_LOGW(TAG, "[OTA] BEGIN while a session is still open "
                          "(bytes_written=%u/%u) — superseding it (#1116)",
                     (unsigned)fc_ota_receiver.bytesWritten(),
                     (unsigned)fc_ota_total_size);
            fcOtaLogRxDiag();
            fcOtaTearDownSession();
        }
        delay_ms(1);
        uint8_t hdr[36];
        size_t  hlen = 0;
        if (readConfigFrame(OTA_BEGIN_MSG, 36, hdr, sizeof(hdr), hlen)
            && hlen >= 36)
        {
            uint32_t total_size = 0;
            memcpy(&total_size, hdr, 4);
            ESP_LOGW(TAG, "[OTA] BEGIN size=%u — erasing ota_1", (unsigned)total_size);
            // The OTA ends in esp_restart(), which drops the
            // camera gate.  Start the stop now so the file is
            // closed long before the image has finished arriving;
            // the restart below waits out any remainder.
            cameraWindDown(time_ms(), "FC OTA");
            // #1125: refuse an image built for another project or
            // another board before a byte reaches ota_1. This
            // matters most here: PYRO_ARM is GPIO5 on V8 and GPIO16
            // on V9, and on V9 GPIO5 is the rail latch — so a -v8
            // image on a V9 board arms the power-hold pin, never
            // asserts the real ARM line, still shows normal
            // continuity on the pad, and cannot fire a channel at
            // apogee. The board suffix comes from
            // TR_BOARD_OTA_SUFFIX (CMake, same source as
            // PROJECT_VER) rather than from the running image's own
            // version string, which is configure-time and goes
            // stale on an incremental build.
#ifdef TR_BOARD_OTA_SUFFIX
            {
                const esp_app_desc_t* self = esp_app_get_description();
                fc_ota_receiver.setExpectedIdentity(
                    self ? self->project_name : nullptr,
                    TR_BOARD_OTA_SUFFIX);
            }
#endif
            const TR_OTA_Receiver::Error e = fc_ota_receiver.begin(total_size, hdr + 4);
            if (e == TR_OTA_Receiver::Error::Ok)
            {
                ESP_LOGI(TAG, "[OTA] ready for image");
                fc_ota_total_size = total_size;
                sendOtaRelayStatusRobust(OTA_RELAY_READY, 0, 0);
                // Layer 3: flip to slave RX and receive the image
                // over the (now reversed) I2S link. Blocks until the
                // READY resends have drained off the still-TX link.
                fcFlipToRx();
            }
            else
            {
                ESP_LOGE(TAG, "[OTA] begin failed: %d", (int)e);
                sendOtaRelayStatusRobust(OTA_RELAY_VERIFY_FAILED, (uint8_t)e, 0);
            }
        }
        else
        {
            ESP_LOGE(TAG, "[OTA] BEGIN header read failed");
            sendOtaRelayStatus(OTA_RELAY_VERIFY_FAILED, 0, 0);
        }
    }
}

static void fcOtaHandleFinish()
{
    FcOtaWdtWindow _ota_wdt;   // #1142 item 3
    // Layer 3: the OC pumped the tail of the image just before sending
    // FINISH; give the parser a moment to drain the last in-flight frames,
    // then revert the I2S link to master-TX so the terminal status rides
    // the normal-direction path back. Only finalize when an OTA session is
    // actually active (fc_ota_data_mode); a FINISH with no session is a
    // stale/duplicate (handled in the else). On success the FC reboots.
    if (fc_ota_data_mode)
    {
        // Wait for the image tail to land. The OC drains its TX queue and
        // keeps the link clocked briefly after FINISH, so bytesWritten
        // should reach the total (it stalled 1 frame short before this).
        for (int i = 0; i < 200 &&
                (uint32_t)fc_ota_receiver.bytesWritten() < fc_ota_total_size; i++)
        {
            delay_ms(5);            // up to ~1 s for the tail to land
            esp_task_wdt_reset();   // #1142 item 3
        }
        // Do NOT seize the bus as master TX until the OC has stopped
        // driving BCLK (reverted to slave RX). Otherwise both ends drive
        // BCLK = contention and the terminal status is garbled — and the
        // final frame is lost. Silence == the I2S RX callback stops firing.
        fcOtaWaitForOcQuiet(400);   // ~100 ms quiet, <=2 s cap
        fcRevertToTx();

        ESP_LOGW(TAG, "[OTA] FINISH (bytes_written=%u/%u)",
                 (unsigned)fc_ota_receiver.bytesWritten(),
                 (unsigned)fc_ota_total_size);
        fcOtaLogRxDiag();   // which failure mode stalled it, if any
        // finish() blocks in esp_ota_end() re-reading the staged
        // image, and this MCU has no status callback wired (every
        // relay status here is sent explicitly), so say it before
        // going quiet. The relay adds its own latency on top of
        // the verify, which makes the silent gap longer on this
        // path than on the OC's — the app must not read it as a
        // dead FC. Plain send, not the robust resend: a dropped
        // heartbeat costs the app nothing but a longer wait, and
        // the ~1.4 s resend would be spent before the verify even
        // starts.
        sendOtaRelayStatus(OTA_RELAY_VERIFYING, 0,
                           (uint32_t)fc_ota_receiver.bytesWritten());
        TR_OTA_Receiver::Error e = fc_ota_receiver.finish();
        // #1154 item 13: a ring overflow is the CAUSE, and it would
        // otherwise surface as SizeMismatch — the symptom, which
        // sends whoever is debugging a stalled relay looking for a
        // dropped BLE chunk on the phone side instead of an ingest
        // stall on this side. Name it.
        if (e != TR_OTA_Receiver::Error::Ok && fc_ota_ring_ovf > 0)
        {
            ESP_LOGE(TAG, "[OTA] finish failed with %u byte(s) dropped by "
                          "the I2S ingest ring — the relay stalled here, "
                          "not on the phone; reporting RelayRingOverflow "
                          "instead of %d",
                     (unsigned)fc_ota_ring_ovf, (int)e);
            e = TR_OTA_Receiver::Error::RelayRingOverflow;
        }
        if (e == TR_OTA_Receiver::Error::Ok)
        {
            // Robust resend spans ~1.4 s, which also gives the app
            // time to catch ready_to_boot before the I2S link drops at
            // reboot (replaces the old fixed 500 ms pre-restart delay).
            sendOtaRelayStatusRobust(OTA_RELAY_READY_TO_BOOT, 0,
                                     (uint32_t)fc_ota_receiver.bytesWritten());
            // Normally long finished — the stop started at BEGIN.
            // Bounded: finalize plus the start-press hold-back and
            // a margin, never forever.
            const uint32_t cam_wait_start = time_ms();
            while (cameraStopInProgress() &&
                   time_ms() - cam_wait_start <
                       config::GOPRO_FINALIZE_MS + config::GOPRO_MIN_RECORD_MS + 2000U)
            {
                serviceCameraStop(time_ms());
                esp_task_wdt_reset();
                delay_ms(20);
            }
            // The new image starts fresh (fc_rescue_policy.h): the rescue
            // counts this image built up, rescue mode included, must not
            // follow it, nor greet this image if a rollback brings it back.
            fc_rescue_rtc = FcRescuePolicy::onUpdateInstalled(fc_rescue_rtc);
            esp_restart();
        }
        else
        {
            ESP_LOGE(TAG, "[OTA] finish failed: %d", (int)e);
            sendOtaRelayStatusRobust(OTA_RELAY_VERIFY_FAILED, (uint8_t)e,
                                     (uint32_t)fc_ota_receiver.bytesWritten());
        }
    }
    else
    {
        // Stale/duplicate FINISH with no active OTA session — e.g. the OC's
        // pre-loaded I2C status response, read by the freshly-rebooted FC
        // right after a *successful* OTA (bench: "finish failed: 2" at boot).
        // finish() here only returns SessionNotActive and logs a scary error,
        // so a completed OTA appears to end in failure. Ignore it instead —
        // the FC is idempotent to a duplicate FINISH regardless of why the
        // OC re-sent it.
        ESP_LOGI(TAG, "[OTA] FINISH ignored — no active OTA session (stale/duplicate)");
    }
}

static void fcOtaHandleAbort()
{
    FcOtaWdtWindow _ota_wdt;   // #1142 item 3
    // #834 items 6/7 (review): wait for the OC to stop driving BCLK
    // before seizing it, exactly as the FINISH path above does and
    // for the same reason — otherwise both ends drive BCLK/WS. This
    // used to be unreachable in practice because nothing staged
    // OTA_ABORT_CMD while the OC was (or was about to be) master;
    // the OC's disconnect/stall/flip-fail recovery now does, so the
    // abort path needs the same handshake. Shorter cap than FINISH:
    // an abort is already the unhappy path and must not stall the
    // flight loop. (#1116: the wait, the revert and the discard live
    // in fcOtaTearDownSession, shared with the session watchdog.)
    ESP_LOGW(TAG, "[OTA] ABORT");
    fcOtaTearDownSession();
    sendOtaRelayStatusRobust(OTA_RELAY_ABORTED, 0, 0);
}

#if TR_RAW_NAV_P4
// A reboot's restore (raw_nav_policy.h RestoreHold): the raw filter's seed
// waits, at most 3 s from the restore, for a barometer that vouches for
// itself (fresh and in range, as the kinematics block's baro_healthy, and not
// judged stuck), then
// starts at the height it gives now -- the pad's datum and the barometer's
// height above the pad -- not the snapshot's, which is as old as the boot.
// Without one in time it starts at the snapshot's height and says so; with
// the barometer locked out at the snapshot's speed (transonic), at once. False
// while it waits: no seed this pass. Heights only, never a position.
static bool rawRestoreSeedReady(uint32_t now_ms, float pressure_altitude_m)
{
    constexpr uint32_t kBaroStaleUs = 500000u;
    const bool baro_ok = GnssAscentGate::baroFusable(
        gnss_admit_state, have_bmp_si && baroPressureInRange(bmp_latest_si.pressure) &&
                              (uint32_t)(time_us() - bmp_latest_si.time_us) < kBaroStaleUs);
    const uint32_t held_ms = now_ms - raw_restore_hold.t0_ms;
    switch (RawNavPolicy::restoreSeedStep(raw_restore_hold, ekf.restorePending(), baro_ok, now_ms,
                                          mach_locked_out))
    {
        case RawNavPolicy::RestoreSeed::Wait:
            return false;
        case RawNavPolicy::RestoreSeed::Locked:
            ESP_LOGW(TAG, "[RAWGNSS] restore: the barometer is locked out at the snapshot's speed -- the filter "
                          "starts at the snapshot's height");
            return true;
        case RawNavPolicy::RestoreSeed::Rebase:
        {
            double before[3];
            ekf.getPosEst(before);
            const double h_msl = ref_alt_m + (double)pressure_altitude_m;
            ekf.rebaseRestoreHeight(h_msl);
            ESP_LOGW(TAG, "[RAWGNSS] restore: the filter starts at the barometer's height, %.1f m above the pad "
                          "(%+.1f m from the snapshot's), %u ms after the restore",
                     (double)pressure_altitude_m, h_msl - before[2], (unsigned)held_ms);
            return true;
        }
        case RawNavPolicy::RestoreSeed::SnapshotHeight:
            ESP_LOGE(TAG, "[RAWGNSS] restore: no barometer to vouch for a height in %u s -- the filter starts at "
                          "the snapshot's height",
                     (unsigned)(RawNavPolicy::kRestoreBaroWaitMs / 1000U));
            return true;
        case RawNavPolicy::RestoreSeed::Publish:
        default:
            return true;
    }
}
#endif

#if TR_RAW_NAV_P4 && defined(TR_BENCH_PANIC_AT_S)
// Bench (P3, G8; refused on any image but the mosaic-only one, never flown):
// one panic, TR_BENCH_PANIC_AT_S s after the loop starts, once a power-on.
// The crash boot after it leaves the mosaic out and flies the filter
// GNSS-absent, and must still take an OTA. The flag is in RTC memory, which a
// panic keeps; a power-on (FcRescuePolicy's fresh start) clears it here.
RTC_NOINIT_ATTR static uint32_t bench_panic_rtc;
static void rawBenchPanicOnce(uint32_t now_ms)
{
    static_assert(TR_BENCH_PANIC_AT_S >= 1 && TR_BENCH_PANIC_AT_S <= 3600, "TR_BENCH_PANIC_AT_S is 1-3600 s");
    static constexpr uint32_t kSpent = 0x50414E43u;   // "PANC": this power-on's panic is spent
    static bool     first = true;
    static uint32_t loop_t0_ms = 0;
    if (first)
    {
        first = false;
        loop_t0_ms = now_ms;
        if (fcRescueResetClass(esp_reset_reason()) == FcRescuePolicy::ResetClass::FreshStart)
            bench_panic_rtc = 0;
        if (bench_panic_rtc == kSpent)
            ESP_LOGW(TAG, "[RAWGNSS] BENCH: this power-on's panic is spent: none this boot (TR_BENCH_PANIC_AT_S)");
        else
            ESP_LOGW(TAG, "[RAWGNSS] BENCH: a panic ON PURPOSE %d s from now (TR_BENCH_PANIC_AT_S)",
                     (int)(TR_BENCH_PANIC_AT_S));
    }
    if (bench_panic_rtc == kSpent || now_ms - loop_t0_ms < (uint32_t)(TR_BENCH_PANIC_AT_S) * 1000u)
        return;
    bench_panic_rtc = kSpent;
    ESP_LOGE(TAG, "[RAWGNSS] BENCH: panic ON PURPOSE, %d s after the loop started (TR_BENCH_PANIC_AT_S)",
             (int)(TR_BENCH_PANIC_AT_S));
    abort();
}
#endif

#if defined(TR_BENCH_SDR_AID) && TR_BENCH_SDR_AID
#if !(defined(TR_GNSS_DRIVER_AUTO) && TR_GNSS_DRIVER_AUTO)
#error "TR_BENCH_SDR_AID talks to the gnss-sdr-dev board, which only the auto images drive (TR_GNSS_DRIVER_AUTO: the V9's and V10's, and a V8's built with -DTR_GNSS_AUTO=1)"
#endif
#endif

#if (defined(TR_GNSS_DRIVER_AUTO) && TR_GNSS_DRIVER_AUTO) || (defined(TR_GNSS_DRIVER_SDR) && TR_GNSS_DRIVER_SDR)
// The log's copy of a 4002 frame sent to the gnss-sdr-dev board, a whole
// frame in one GNSS_RTCM_MSG record beside the board's own frames, time_us
// when it went out. Called after this pass's drain of the board's frames:
// never between two parts of one of theirs. 4002 is the flight computer's
// message and 4001 the board's, so the number gives the direction. The
// flight image's phase frames and a bench image's script frames alike.
static void sdrAidLogSent(const uint8_t* frame, size_t len, int64_t now_us)
{
    if (len > sdr_aid::kMaxFrame)
        return;
    uint8_t rec[sizeof(GnssRtcmHeader) + sdr_aid::kMaxFrame];
    const GnssRtcmHeader hdr = {(uint32_t)now_us, 0x01};
    memcpy(rec, &hdr, sizeof(hdr));
    memcpy(rec + sizeof(hdr), frame, len);
    (void)enqueueI2STx(GNSS_RTCM_MSG, rec, sizeof(hdr) + len);
}
#endif

#if defined(TR_BENCH_SDR_AID) && TR_BENCH_SDR_AID
// Bench (P1 of docs/plans/sdr-v10-aided-receiver-plan.md; CMake
// -DTR_BENCH_SDR_AID=1, an image whose version says "-bench", never flown):
// the P1 script's TinkerRocket 4002 frames to the gnss-sdr-dev board on J1,
// one a pass at most, paced by sdr_aid::AidSchedule (the attitude at 10 Hz,
// the state at 5 Hz, the phase on each change, three times 100 ms apart after
// it and then at 1 Hz, the geometry at the start and every 10 s). Each is
// stamped in GPS time off the board's own clock line and logged beside the
// board's frames (GNSS_RTCM_MSG). Nothing goes out unless the receiver on J1
// is the board and its line is valid and fresh: from about 10 s after the
// board's first fix until 2.5 s after its epochs stop. The stamp, which gives
// the script's phase key, is worked out only when a frame is due or 10 ms
// after the last look (about one pass in ten), so a phase change goes within
// about 10 ms of its instant (AidSchedule::anyDue); a frame's values only
// when it goes. Never blocks: the driver checks the UART's TX ring for room
// first, and a frame that found none goes on the next pass (the driver counts
// it).
static void sdrAidBenchStep(const GnssClockData& line)
{
    static sdr_aid::AidSchedule sched;
    static uint8_t seq[sdr_aid::kGeometry + 1] = {};
    static int64_t look_us = 0;   // the next look at the script's key with no frame due
    if (sensor_collector_hw.gnssType() != GNSS_TYPE_SDR || (line.flags & GCL_VALID) == 0)
        return;
    const int64_t now_us = esp_timer_get_time();
    if ((uint32_t)now_us - line.time_us >= 2500000u)
        return;   // the board's epochs stopped moving the line
    if (!sched.anyDue(now_us) && now_us < look_us)
        return;   // no frame due, and the key looked at under 10 ms ago
    look_us = now_us + sdr_aid::AidSchedule::kKeyLookUs;

    double gps_s = 0.0;
    if (!lc86::gnssClockGpsAt(line, now_us, gps_s))
        return;
    sdr_aid::Header h = sdr_aid::scriptStamp(gps_s);   // src script, test, tq 5, the script's whole ms
    const uint32_t key = sdr_aid::scriptPhaseKey(h.tow_ms);
    const uint8_t sub = sched.due(now_us, key);        // a changed key first; 0: a look that found none
    h.seq = seq[sub];

    uint8_t frame[sdr_aid::kMaxFrame];
    size_t len = 0;
    switch (sub)
    {
        case sdr_aid::kAttitude: len = sdr_aid::encode(sdr_aid::scriptAttitude(h), frame, sizeof(frame)); break;
        case sdr_aid::kNavState: len = sdr_aid::encode(sdr_aid::scriptNav(h), frame, sizeof(frame)); break;
        case sdr_aid::kPhase:    len = sdr_aid::encode(sdr_aid::scriptPhase(h), frame, sizeof(frame)); break;
        case sdr_aid::kGeometry: len = sdr_aid::encode(sdr_aid::scriptGeometry(h), frame, sizeof(frame)); break;
        default:                 break;
    }
    // Through the hardware collector, as the clock line comes: a sensor sim
    // does not stop it.
    if (len == 0)
        return;
    if (!sensor_collector_hw.sendGNSSAidFrame(frame, len))
    {
        look_us = now_us;   // the next pass looks again: a change found on a look goes then too
        return;
    }
    seq[sub]++;
    sched.sent(sub, now_us, key);
    sdrAidLogSent(frame, len, now_us);
}
#elif (defined(TR_GNSS_DRIVER_AUTO) && TR_GNSS_DRIVER_AUTO) || (defined(TR_GNSS_DRIVER_SDR) && TR_GNSS_DRIVER_SDR)
// The flight image's 4002 to the gnss-sdr-dev board on J1 (the auto image's,
// and the V10's gnss-sdr-dev image's: the same senders, its filter the raw
// one's state through RawNavAdapter). First the real
// flight phase (sub-type 3), which picks the board's tracking loops. The board
// boots with `rx aid fc` and `rx fc phase on`: only this request gives it its
// boost loops (the owner's choice, after the board's own GPS channels took
// boosts on a static pad), and without one it runs its quiet loops, which
// lost Galileo and BeiDou in a boost on the rig. So it hears pad on the
// ground, boost from the ignition (the IMU's own cue, before the launch flag
// latches: sdr_ignition_cue) to the burnout latch, coast (the quiet loops) to
// apogee, then descent and landed (sdr_phase_policy.h has the map and why
// each field is what it is).
//
// Beside it (sdrAidStep, sdr_aid_policy.h has the why of each field): the
// filter's attitude (sub-type 1) ten times a second, this IMU to ECEF at the
// board's own last valid fix (with the board on J1 the filter flies
// GNSS-absent from a pad-relative 0 N 0 E, no place to turn an attitude into
// ECEF at), and the rests (sub-type 5): the mean specific force over a still
// second by this side's own test, at the start and every 5 s while it stays
// still, which the board pairs with its own IMU to find how it is mounted on
// this flight computer. Both in this IMU's axes (frame 1), not the body's. Not the navigation state (sub-type 2), nor the geometry
// (sub-type 4): no configuration of the board's mounting in the vehicle or
// of its antenna's lever arm exists yet, which the geometry would carry. The
// filter's inputs and state go to both right after each of its updates
// (sdrAidNoteUpdate), the board's fixes as the flight loop drains its stream
// (sdrAidNoteBoardFrame). One 4002 frame on the line at a time: none within
// sdr_aid::AidSchedule::kSpacingUs of the last of either sender, so the
// board's 128-byte FIFO never holds two.
//
// Each change goes on the pass that sees it, then three times 100 ms apart,
// then once a second, each holding 2.5 s on the board. Stamped in GPS time
// off the board's clock line at the pass the flags were read, src "its own
// sensors", a test frame only while a sim or a rig replay flies (the pyro
// dry-fire's latch), so the board takes the real ones with its boot
// defaults. Logged beside the board's frames (GNSS_RTCM_MSG). Nothing goes
// out unless the receiver on J1 is the board (a u-blox or a mosaic-G5 there
// never gets a byte: the driver refuses too), and nothing but the rests
// (unstamped: sdr_aid_policy.h) until its line has been valid,
// from about 10 s after the board's first fix; the last valid line serves for
// up to 600 s after it last moved (sdr_phase::kLineHoldUs: the board's epochs
// can stop in a boost). Never blocks and never allocates: the driver checks
// the UART's TX ring for room first, and a frame that found none goes on the
// next pass, stamped again. Through the hardware collector, as the clock
// line comes: a sensor sim does not stop it (it flies test frames).
//
// A reboot mid-flight: after a crash restart (a panic or a watchdog) this
// boot leaves the board out altogether (the crash-boot GNSS rule in setup),
// so the phase stops, the board's last request lapses 2.5 s after the last
// frame, and it runs its quiet loops for the rest of that flight. After a
// power-on, a brownout or a software restart the phase comes back once the
// board's line is valid again (about 10 s of its epochs).
//
// The senders, the cue and the rest detector live at file scope: the
// clock-line drain hands the phase sender each record (sdr_phase_sender.
// noteLine, which keeps only a valid line, the one every frame is stamped
// off), the flight-logic tick steps the cue beside the launch detector
// (sdr_ignition_cue.step), and these read them once a pass. Constant-
// initialized (all literal types), so nothing runs before the loop.
static sdr_phase::Sender      sdr_phase_sender;
static sdr_phase::IgnitionCue sdr_ignition_cue;
static sdr_aid_fc::Sender     sdr_aid_sender;
static sdr_aid_fc::RestDetector sdr_rest;
static sdr_align::Relay       sdr_align_relay;                  // the board IMU's mounting (sdrAlignStep)
static sdr_imu_status::Tracker sdr_imu_tracker;                 // the board IMU's aiding, for FC_STATUS_MSG
static int64_t                sdr_tx_last_us = INT64_MIN / 2;   // the last 4002 frame of any sender

static void sdrPhaseStep()
{
    if (sensor_collector_hw.gnssType() != GNSS_TYPE_SDR)
        return;
    const int64_t now_us = esp_timer_get_time();
    if (now_us - sdr_tx_last_us < sdr_aid::AidSchedule::kSpacingUs)
        return;   // the attitude's or a rest's frame went under 1 ms ago
    sdr_phase::Flight f;
    f.state = rocket_state;
    f.burnout = burnout_detected;
    f.apogee = pyro_apogee_detected;
    f.canopy = deployment_detected || ekf.underCanopy();
    f.sim = sim_flight::simulated(sim_flight_latched, sensor_collector.isSimActive());
    f.now_ms = (uint32_t)(now_us / 1000);   // time_ms()'s clock, as the latches' times
    f.ignition = sdr_ignition_cue.on(f.now_ms);
    f.launch_ms = launch_time_millis;
    f.burnout_ms = burnout_time_ms;
    f.apogee_ms = pyro_apogee_time_ms;
    uint8_t frame[sdr_aid::kPhaseFrame];
    const size_t len = sdr_phase_sender.frame(now_us, f, frame, sizeof(frame));
    if (len == 0 || !sensor_collector_hw.sendGNSSAidFrame(frame, len))
        return;   // nothing due, or no room: the next pass gives it again
    sdr_phase_sender.sent(now_us);
    sdr_tx_last_us = now_us;
    sdrAidLogSent(frame, len, now_us);
}

// Right after each filter update (loop_fc, after ekf.update): its IMU input
// to the rest detector (a still window's rest to the sender), and its state
// to the attitude's sender. imu is the update's input: specific force (m/s^2)
// and raw gyro (deg/s) in body FRD axes, its time_us the IMU sample's. The
// rests go in this IMU's own axes (sdr_aid_policy.h has why): each sample is
// turned back through the mounting in use now (b2r_active_R, v_body = b2r
// v_imu), so a mounting re-read mid-window cannot mix two frames' samples,
// and the attitude's sender gets the mounting with the filter's state.
static void sdrAidNoteUpdate(const EkfIMUData& imu)
{
    if (sensor_collector_hw.gnssType() != GNSS_TYPE_SDR)
        return;
#if TR_RAW_NAV_SDR
    // The gnss-sdr-dev image: no attitude and no rests while the raw filter
    // is not running (not started yet, a failed start, the crash-loop rule,
    // a stop held over in flight). RawNavAdapter would hand the start's pad
    // attitude on, frozen, which would point the board's IMU aiding the wrong
    // way; the sender sends "no attitude" 100 ms after its last state
    // (sdr_aid_policy.h)
    if (!ekf.running())
        return;
#endif
    const int64_t t_us = sdr_aid_fc::widenUs(imu.time_us, esp_timer_get_time());
    const double f[3] = {imu.acc_x, imu.acc_y, imu.acc_z};
    const double g[3] = {imu.gyro_x, imu.gyro_y, imu.gyro_z};
    double b2r[9];
    for (int k = 0; k < 9; k++)
        b2r[k] = (double)b2r_active_R[k];
    double f_imu[3], g_imu[3];
    sdr_aid_fc::imuOf(b2r, f, f_imu);
    sdr_aid_fc::imuOf(b2r, g, g_imu);
    if (sdr_rest.feed(t_us, f_imu, g_imu))
        sdr_aid_sender.noteRest(sdr_rest.window());
    float q[4];
    float bias_rps[3];
    double lla[3];
    ekf.getQuaternion(q);          // body to NED, scalar first
    ekf.getRotRateBias(bias_rps);  // rad/s, both filters
    ekf.getPosEst(lla);            // lat, lon rad
    sdr_aid_fc::FilterState s;
    s.t_us = t_us;
    for (int k = 0; k < 4; k++)
        s.q_nb[k] = (double)q[k];
    sdr_aid_fc::rateOf(g, bias_rps, s.w);
    s.fix_place = !gnss_absent_flight;   // a degraded start's position is pad-relative (the pad datum, or 0 N 0 E)
    s.lat = lla[0];
    s.lon = lla[1];
    for (int k = 0; k < 9; k++)
        s.b2r[k] = b2r[k];
    sdr_aid_sender.noteFilter(s);
}

// A frame of the board's as the flight loop drains its stream: a valid fix
// (4001 sub-type 2) is the attitude's place. Followed on the ground, held
// through a flight (a few km of it turn the attitude under 0.05 deg, and the
// board's fixes in a boost can be off) unless there is none yet. Its IMU's
// mounting (sub-type 5) goes to the relay (sdrAlignStep), and with each
// epoch's aiding block (sub-type 1) to the IMU's health dot (sdr_imu_tracker).
static void sdrAidNoteBoardFrame(const uint8_t* frame, size_t len)
{
    if (sensor_collector_hw.gnssType() != GNSS_TYPE_SDR)
        return;
    if (sdr_rtcm::trSubType(frame, len) == sdr_rtcm::kTrEpoch)
    {
        sdr_aid::EpochAid aid;
        if (sdr_aid::decodeEpochAid(frame, len, aid))
            sdr_imu_tracker.noteAid(aid, esp_timer_get_time());
        return;
    }
    sdr_rtcm::TrAlign align;
    if (sdr_rtcm::decodeTrAlign(frame, len, align))
    {
        sdr_align_relay.noteReport(align, esp_timer_get_time());
        sdr_imu_tracker.noteAlign(align, esp_timer_get_time());
        return;
    }
    sdr_rtcm::TrFix fix;
    if (!sdr_rtcm::decodeTrFix(frame, len, fix) || !fix.valid)
        return;
    const bool first = !sdr_aid_sender.haveBoardPlace();
    if (rocket_state == INFLIGHT && !first)
        return;
    double lat = 0.0, lon = 0.0;
    if (sdr_aid_sender.noteBoardFix(fix.pos) && first && sdr_aid_sender.boardPlace(lat, lon))
        ESP_LOGI(TAG, "[SDR] the attitude sent to the gnss-sdr-dev board is placed at its own fix: "
                      "%.5f, %.5f deg (%u satellites)",
                 lat / sdr_aid_fc::kDegToRad, lon / sdr_aid_fc::kDegToRad, (unsigned)fix.nsat);
}

// The attitude when due (every 100 ms) or a rest waiting to go, one frame a
// pass at most, after the phase's (sdrPhaseStep has the rules they share).
// Through the hardware collector, as the phase: a sensor sim's or a rig
// replay's go as test frames.
static void sdrAidStep()
{
    if (sensor_collector_hw.gnssType() != GNSS_TYPE_SDR)
        return;
    const int64_t now_us = esp_timer_get_time();
    if (now_us - sdr_tx_last_us < sdr_aid::AidSchedule::kSpacingUs)
        return;   // the phase's frame went under 1 ms ago (this pass, mostly)
    const bool sim = sim_flight::simulated(sim_flight_latched, sensor_collector.isSimActive());
    uint8_t frame[sdr_aid::kMaxFrame];
    const size_t len = sdr_aid_sender.frame(now_us, sdr_phase_sender, sim, frame, sizeof(frame));
    if (len == 0 || !sensor_collector_hw.sendGNSSAidFrame(frame, len))
        return;   // nothing due, or no room: the next pass gives it again
    sdr_aid_sender.sent(now_us);
    sdr_tx_last_us = now_us;
    if (sdr_aid::fcSubType(frame, len) == sdr_aid::kRest)
        sdr_align_relay.noteRestSent(now_us);
    sdrAidLogSent(frame, len, now_us);
}

// The board IMU's mounting (sdr_align_policy.h): the apps' command to the
// board while it goes (one 4002 frame on the line at a time, after the
// others' on a pass), and the relay's status to the out computer, once a
// second on the ground and at once on a change. Not in flight: the board's
// report is logged among its frames all the same.
static void sdrAlignPublish(int64_t now_us)
{
    const bool board = sensor_collector_hw.gnssType() == GNSS_TYPE_SDR;
    const SdrAlignStatusData st = sdr_align_relay.status(now_us, b2r_active_R, board,
                                                         sdr_phase_sender.lineUsable(now_us), sdr_rest.run() > 0);
    if (enqueueI2STx(SDR_ALIGN_STATUS_MSG, reinterpret_cast<const uint8_t*>(&st), sizeof(st)))
        sdr_align_relay.published(now_us);
}

static void sdrAlignStep()
{
    if (sensor_collector_hw.gnssType() != GNSS_TYPE_SDR)
        return;
    const int64_t now_us = esp_timer_get_time();
    if (now_us - sdr_tx_last_us >= sdr_aid::AidSchedule::kSpacingUs)
    {
        uint8_t frame[sdr_aid::kCommandFrame];
        const size_t len = sdr_align_relay.frame(now_us, sdr_phase_sender, frame, sizeof(frame));
        if (len != 0 && sensor_collector_hw.sendGNSSAidFrame(frame, len))
        {
            sdr_align_relay.sent(now_us);
            sdr_tx_last_us = now_us;
            sdrAidLogSent(frame, len, now_us);
        }
    }
    if (rocket_state != INFLIGHT && sdr_align_relay.publishDue(now_us))
        sdrAlignPublish(now_us);
}
#endif

// ==========================================================================
// SECTION: Main loop
// ==========================================================================
#if defined(TR_BENCH_IRAM) && TR_BENCH_IRAM >= 2
static IRAM_ATTR void loop_fc()   // bench: TR_BENCH_IRAM=2 runs the loop from internal RAM
#else
static void loop_fc()
#endif
{
    TR_LP_LAP(YIELD);
    // Zero the IMU-queue drop gauge on the first pass: the poll task starts
    // ~4 s before this loop does (servo init holds setup), producing ~8k
    // meaningless pre-consumer drops into an unconsumed queue.  From here on
    // a nonzero [GAP DIAG] imu_q_drops means the consumer actually stalled.
    {
        static bool imu_drop_gauge_zeroed = false;
        if (!imu_drop_gauge_zeroed)
        {
            imu_drop_gauge_zeroed = true;
            sensor_collector_hw.resetIsm6QueueDrops();
        }
    }

    fcMaybeMarkOtaValid();   // Layer 4: confirm a freshly OTA'd image after a stable run
    fcMaybeMarkBootProven(); // rescue mode: a minute of this loop clears the boot counts
#if TR_RAW_NAV_P4 && defined(TR_BENCH_PANIC_AT_S)
    rawBenchPanicOnce(time_ms());   // bench: the once-only crash
#endif

    // ── OTA image pump: yield the core to the OTA RX parser ──
    // During an FC OTA the board is grounded and its I2S is flipped to slave RX.
    // This flight task runs at the top priority (configMAX_PRIORITIES-1) on the
    // SAME core as fcOtaParserTask (prio 3), so without backing off it starves
    // the parser — the 8 KB RX ring then overflows the moment flash writes + the
    // EKF land, and the forward-only image stalls (bench 2026-06-01 stuck at 714,
    // sawtooth gaps = drop-oldest eviction). Nothing on the FC needs to run during
    // the transfer except the I2C control poll (to catch OTA_FINISH/ABORT); the
    // GUI is fed by the OC, not us. So sleep most of each iteration: the parser
    // (now the top READY task on this core) drains the ring, and we still fall
    // through to service I2C. fcRevertToTx() clears the flag and full-rate flight
    // resumes. The EKF is additionally skipped below for the brief awake windows.
    if (fc_ota_data_mode)
    {
        vTaskDelay(pdMS_TO_TICKS(5));
        // #1116: the session's own way out if the FINISH/ABORT that should end
        // it never arrives. Deliberately outside every state gate: the I2C
        // poll that delivers those commands is skipped INFLIGHT (#1121).
        fcOtaServiceSessionWatchdog(time_ms());
    }

    // #1122 item 1: OUTSIDE the block above on purpose — fc_ota_data_mode is
    // cleared by fcRevertToTx() whether or not the master-TX channel came
    // back, so the broken state outlives the flag that produced it.  Gating
    // the retry on fc_ota_data_mode would mean the one path that can recover
    // the link is only reachable while we are still in the mode we just left.
    fcServiceI2sTxRecovery();
    TR_LP_LAP(PRE);

    // ==========================================================================
    // SECTION: Sensor drain and conversion
    // ==========================================================================
    // ### Read and Send Sensor Data ###
    // Poll as fast as possible so high-rate sensor frames are not dropped by
    // loop-period gating.
    static uint32_t dbg_ism6_reads = 0, dbg_bmp_reads = 0, dbg_bmp_bad_reads = 0, dbg_mmc_reads = 0, dbg_iis2mdc_reads = 0, dbg_gnss_reads = 0;
    // #1191: drain passes that handed the estimators a sample, and the largest
    // window seen.  The [SENSOR] line prints reads/passes — the mean N behind
    // the anti-alias figure — and the worst backlog.
    static uint32_t dbg_ism6_passes = 0, dbg_ism6_win_max = 0;

    // Drain ALL pending IMU samples each iteration.  The chip runs at the
    // configured ODR (3840 Hz to deployment under IMU_RATE_DYNAMIC, 960 Hz
    // after) — several samples per ~2 ms loop pass — and every one is logged
    // to I2S so the recorded IMU rate follows the chip ODR, not the loop rate
    // (single-slot handoff used to cap it at ~980/s).
    // The control/EKF path gets the MEAN of the drained samples (#1191).  It
    // used to take the freshest one: a 1-in-N decimation with no anti-alias
    // step, which handed the 2026-08-29 boost's ~800 Hz motor tone to the EKF
    // and the roll P-term folded to ~192 Hz at full amplitude.  The mean is an
    // N-tap boxcar at the ODR — about -15 dB at 800 Hz, under 1 % at 30 Hz,
    // under a millisecond of delay (imu_drain_window.h).  Guidance, kinematics
    // and the EKF keep running at loop rate exactly as before, and the logged
    // stream is untouched.
    {
        // #1326: the window is PERSISTENT across loop_fc() passes and is closed
        // on the CONSUMER's boundary, in the flight-logic gate below — not here.
        //
        // Closing it here is what made #1214's mean inert.  This drain runs
        // every loop_fc() pass, ungated, at ~3760/s on a V9; ekf.update() and
        // kinematicChecks() run inside the flight-logic gate at ~978/s.  So a
        // per-pass window held about ONE sample (bench 2026-09-10 measured
        // `win n=1.0` in READY and 1.2 across a whole sim flight, against the
        // 7.x the fix was specified for), the "mean" was that single sample,
        // and roughly 2.8 of every 3.8 means were overwritten before the EKF
        // ever read one.  The estimator still took 1 sample in ~3.84 with no
        // anti-alias step — the original #1191 defect at a smaller ratio.
        //
        // Spanning the consumer's period instead makes the boxcar exactly the
        // samples that arrived since the EKF last ran, which is what the -15 dB
        // figure in imu_drain_window.h describes.
        bool ism6_drained_this_pass = false;
        // #1485: up to ISM6_BATCH_MAX samples per I2S frame, which the OC
        // unpacks into per-sample records. One frame per sample cost 8 bytes of
        // framing and a queue item, a CRC and a DMA write each. A partial batch
        // goes out at the end of the pass, so no sample waits past one pass.
        uint8_t ism6_batch[ism6BatchWireSize(ISM6_BATCH_MAX)];
        uint8_t ism6_batch_n = 0;
        while (sensor_collector.getISM6HG256Data(ism6hg256_data))
        {
            dbg_ism6_reads++;
            TR_LP_SAMPLE();
            fc_ism6_win.add(ism6hg256_data);
            ism6_drained_this_pass = true;
            if (acc_face.active)
                accFaceAdd(ism6hg256_data);   // #1629: a six-face calibration's window

            memcpy(&ism6_batch[ism6BatchWireSize(ism6_batch_n)],
                   &ism6hg256_data,
                   SIZE_OF_ISM6HG256_DATA);
            if (++ism6_batch_n == ISM6_BATCH_MAX)
            {
                ism6_batch[0] = ism6_batch_n;
                (void)enqueueI2STx(ISM6_BATCH_MSG, ism6_batch, ism6BatchWireSize(ism6_batch_n));
                ism6_batch_n = 0;
            }
        }
        if (ism6_batch_n > 0)
        {
            ism6_batch[0] = ism6_batch_n;
            (void)enqueueI2STx(ISM6_BATCH_MSG, ism6_batch, ism6BatchWireSize(ism6_batch_n));
        }
        if (acc_face.active && esp_timer_get_time() - acc_face.t0_us >= (int64_t)ACC_FACE_WINDOW_US)
            accFaceFinish();

        if (ism6_drained_this_pass)
        {
            // Deliberately still per-DRAIN, not per-window: the mag runs at
            // 100 Hz and wants the freshest orientation it can get, and this
            // never depended on the mean.  Keeping it here leaves its cadence
            // exactly as it was (issue #96 follow-up).  Raw int16 LSB units
            // share the sign convention of the mag direction-wedge encoding.
            mag_calibrator.setLiveAccel(ism6hg256_data.acc_low_raw.x,
                                        ism6hg256_data.acc_low_raw.y,
                                        ism6hg256_data.acc_low_raw.z);
        }

    }
    TR_LP_LAP(IMU_DRAIN);

    if (sensor_collector.getBMP585Data(bmp585_data))
    {
        dbg_bmp_reads++;
        // #260: validate pressure at the source before it drives the altitude /
        // apogee math.  Convert into a candidate and commit only if it's in band
        // — the bounded check also rejects NaN/+-Inf — so a sensor glitch or
        // SPI-corrupted sample can't poison ground_pressure_pa / pressure_altitude_m
        // and the kinematics KF (a single NaN/Inf altitude stays NaN forever, since
        // NaN fails every gate).  On reject we keep the last good sample
        // (have_bmp_si stays latched; the 0.5 s downstream staleness gate catches a
        // persistent outage and marks baro unhealthy).
        BMP585DataSI bmp_candidate = {};
        sensor_converter.convertBMP585Data(bmp585_data, bmp_candidate);
        if (bmp_candidate.pressure >= BMP_PRESSURE_MIN_PA &&
            bmp_candidate.pressure <= BMP_PRESSURE_MAX_PA)
        {
            bmp_latest_si = bmp_candidate;
            have_bmp_si = true;
            bmp_new_for_kf = true;
        }
        else
        {
            dbg_bmp_bad_reads++;
        }

        memcpy(bmp585_data_buffer,
               &bmp585_data,
               SIZE_OF_BMP585_DATA);

        (void)enqueueI2STx(BMP585_MSG,
                           bmp585_data_buffer,
                           SIZE_OF_BMP585_DATA);
    }

    // The IMU's die temperature, once a second (IMU_TEMP_MSG): from the
    // hardware collector, as the chip is real whatever a sensor sim feeds the
    // filter. Log-only.
    {
        Ism6TempData imu_temp;
        if (sensor_collector_hw.getIsm6Temperature(imu_temp))
        {
            (void)enqueueI2STx(IMU_TEMP_MSG, reinterpret_cast<const uint8_t*>(&imu_temp),
                               sizeof(imu_temp));
        }
    }

    if (sensor_collector.getMMC5983MAData(mmc5983ma_data))
    {
        dbg_mmc_reads++;
        sensor_converter.convertMMC5983MAData(mmc5983ma_data, mmc_latest_si);
        have_mmc_si = true;

        memcpy(mmc5983ma_data_buffer,
               &mmc5983ma_data,
               SIZE_OF_MMC5983MA_DATA);

        (void)enqueueI2STx(MMC5983MA_MSG,
                           mmc5983ma_data_buffer,
                           SIZE_OF_MMC5983MA_DATA);

        // Issue #96, the MMC5983MA's turn (the IIS2MDC block below has the
        // I2C chip's): on a board whose magnetometer this is, its samples
        // feed the calibrator, restated at 0.15 µT and less the offset the
        // converter takes off now (zero while sampling, the candidate while
        // verifying) -- what the IIS2MDC's OFFSET registers would hand on.
        if (rocket_state == MAG_CALIBRATION && magCalOnMmc())
        {
            int32_t ox = 0, oy = 0, oz = 0;
            sensor_converter.mmcOffset(ox, oy, oz);
            if (mag_calibrator.addSample(mag_cal_mmc::toCalCounts(mmc5983ma_data.mag_x, ox),
                                         mag_cal_mmc::toCalCounts(mmc5983ma_data.mag_y, oy),
                                         mag_cal_mmc::toCalCounts(mmc5983ma_data.mag_z, oz)))
            {
                mag_cal_status_dirty = true;
            }
        }
    }

    if (sensor_collector.getIIS2MDCData(iis2mdc_data))
    {
        dbg_iis2mdc_reads++;
        sensor_converter.convertIIS2MDCData(iis2mdc_data, iis2mdc_latest_si);
        have_iis2mdc_si = true;

        memcpy(iis2mdc_data_buffer,
               &iis2mdc_data,
               SIZE_OF_IIS2MDC_DATA);

        (void)enqueueI2STx(IIS2MDC_MSG,
                           iis2mdc_data_buffer,
                           SIZE_OF_IIS2MDC_DATA);

        // Issue #96 — feed every fresh raw sample into the calibrator while
        // we're in MAG_CALIBRATION.  Outside that state the calibrator is
        // IDLE and addSample() short-circuits.  When the buffer fills it
        // returns true so we publish the REVIEW frame promptly without
        // waiting for the 5 Hz cadence.
        if (rocket_state == MAG_CALIBRATION)
        {
            if (mag_calibrator.addSample(iis2mdc_data.mag_x,
                                         iis2mdc_data.mag_y,
                                         iis2mdc_data.mag_z))
            {
                mag_cal_status_dirty = true;
            }
        }
    }

    if (sensor_collector.getGNSSData(gnss_data))
    {
        dbg_gnss_reads++;
        sensor_converter.convertGNSSData(gnss_data, gnss_latest_si);
        have_gnss_si = true;
        // #1763: new GPS for the apogee and landing votes only with a usable
        // fix (gnss_fix_policy.h), the bar GnssAscentGate admits GNSS on.  Three
        // of the four drivers publish every epoch, fix or not; counted, a
        // no-fix record kept the GPS voter fresh with a velocity that never
        // reads a descent, and above the barometer's range that blocked both
        // the quorum and the accelerometer's lone call.  Set from the latest
        // record, whose velocity the checks read, so a no-fix record clears
        // a fix the checks have not read yet.
        gps_new_for_kc = gnss_fix::usable(gnss_latest_si.fix_mode, gnss_latest_si.num_sats,
                                          config::GNSS_MIN_SATS);

        memcpy(gnss_data_buffer,
               &gnss_data,
               SIZE_OF_GNSS_DATA);

        (void)enqueueI2STx(GNSS_MSG,
                           gnss_data_buffer,
                           SIZE_OF_GNSS_DATA);
    }

    // Per-satellite report for the same epoch (GNSS_SAT_MSG).  Log-only: the
    // FC reads nothing from it.  Sent at its wire length, not sizeof, so an
    // epoch with 12 satellites costs 82 bytes rather than 202.  At 18 Hz and
    // ~27 tracked satellites this is ~3 kB/s on top of the ~30 kB/s the
    // sensors already put on the I2S link.
    if (sensor_collector.getGNSSSatData(gnss_sat_data))
    {
        (void)enqueueI2STx(GNSS_SAT_MSG,
                           reinterpret_cast<const uint8_t*>(&gnss_sat_data),
                           gnssSatWireSize(gnss_sat_data.num_blocks));
    }

    // The receiver's raw RTCM3 frames (GNSS_RTCM_MSG), verbatim, so a flight
    // can be reconstructed later: on the Beetle V1 the LC86G's MSM7 was ~5
    // frames once a second, and one ephemeris message a second; ~600 B/s with
    // the framing.  On a V9 with a mosaic-G5 the same record carries its SBF
    // blocks: ~60 a second, ~70 kB/s with the framing, or ~9 kB/s with the
    // REDUCED GNSS log, which keeps the raw measurements once a second
    // (gnss_log_policy.h).  Log-only.  A frame longer than one payload goes
    // as consecutive parts (gnssRtcmParts).
    // Bounded per pass so a backlog from boot drains over a few passes rather
    // than in one burst into the I2S queue.  Static buffers: ~1.3 kB (~3.5 kB
    // on the mosaic build and the V9 image) off this task's stack.
    {
#if (defined(TR_GNSS_DRIVER_MOSAIC) && TR_GNSS_DRIVER_MOSAIC) || (defined(TR_GNSS_DRIVER_AUTO) && TR_GNSS_DRIVER_AUTO) || \
    (defined(TR_GNSS_DRIVER_PX1105R) && TR_GNSS_DRIVER_PX1105R)
        // (the PX1105R's: a whole SkyTraq frame, A0 A1 through 0D 0A, as long)
        static uint8_t rtcm_frame[GNSS_SBF_MAX_FRAME];   // an SBF block, up to 15 parts
#else
        static uint8_t rtcm_frame[GNSS_RTCM_MAX_FRAME];
#endif
        static uint8_t rtcm_record[MAX_PAYLOAD];
        size_t   frame_len = 0;
        uint32_t frame_us  = 0;
        for (int i = 0; i < 8 && sensor_collector.getGNSSRtcmFrame(rtcm_frame, sizeof(rtcm_frame),
                                                                   frame_len, frame_us); i++)
        {
#if ((defined(TR_GNSS_DRIVER_AUTO) && TR_GNSS_DRIVER_AUTO) || (defined(TR_GNSS_DRIVER_SDR) && TR_GNSS_DRIVER_SDR)) && !(defined(TR_BENCH_SDR_AID) && TR_BENCH_SDR_AID)
            sdrAidNoteBoardFrame(rtcm_frame, frame_len);   // the gnss-sdr-dev board's fix: the attitude's place
#endif
            if (!gnss_log::keep(sbf_log_cut, rtcm_frame, frame_len, gnss_log_setting == GNSS_LOG_REDUCED))
            {
                continue;
            }
            const uint8_t parts = gnssRtcmParts(frame_len);
            for (uint8_t k = 0; k < parts; k++)
            {
                const size_t off = (size_t)k * GNSS_RTCM_MAX_CHUNK;
                const size_t n   = (frame_len - off < GNSS_RTCM_MAX_CHUNK)
                                       ? frame_len - off : GNSS_RTCM_MAX_CHUNK;
                const GnssRtcmHeader hdr = {frame_us, (uint8_t)((k << 4) | parts)};
                memcpy(rtcm_record, &hdr, sizeof(hdr));
                memcpy(rtcm_record + sizeof(hdr), rtcm_frame + off, n);
                (void)enqueueI2STx(GNSS_RTCM_MSG, rtcm_record, sizeof(hdr) + n);
            }
        }
    }

    // The GPS-to-MCU clock line (GNSS_CLOCK_MSG), each time it moves: about
    // once a second with a fix, so a replay places every raw epoch and fix on
    // the IMU's clock as this flight did. From the hardware collector: it is
    // the real receiver's clock whatever a sensor sim feeds the filter.
    // Log-only; no-op on u-blox boards. With the gnss-sdr-dev board the line
    // also stamps the 4002 frames sent to it: the flight image's phase
    // (sdrPhaseStep) or a bench image's script (TR_BENCH_SDR_AID), exactly
    // one of the two. The flight image's sender keeps the last VALID line,
    // and when it came (sdr_phase::Sender::noteLine, host-tested), so a
    // restart of the line (five epochs off it) does not stop the phase for
    // the 10 s it takes to be valid again, mid-flight; the bench takes each
    // record, as its P1 runs did.
    {
        GnssClockData clk;
#if defined(TR_BENCH_SDR_AID) && TR_BENCH_SDR_AID
        static GnssClockData sdr_line = {};
#endif
        while (sensor_collector_hw.getGNSSClockLine(clk))
        {
            (void)enqueueI2STx(GNSS_CLOCK_MSG, reinterpret_cast<const uint8_t*>(&clk), sizeof(clk));
#if (defined(TR_GNSS_DRIVER_AUTO) && TR_GNSS_DRIVER_AUTO) && !(defined(TR_RAW_NAV_RIG_REPLAY) && TR_RAW_NAV_RIG_REPLAY)
            // #1600 the rig replay with the gnss-sdr-dev board, whose driver
            // hands no timed fix: its line puts this instant in GPS time,
            // which sets the replay's clock (only in a replay build). Not the
            // one image's: it flies the raw-GNSS filter on the board, whose
            // timed epochs set the clock (TR_Sensor_Collector_Sim
            // replayNoteEpoch), as on the gnss-sdr-dev image.
            if (sensor_collector.isReplay() && sensor_collector_hw.gnssType() == GNSS_TYPE_SDR)
            {
                const int64_t now_us = esp_timer_get_time();
                double gps_s = 0.0;
                if (lc86::gnssClockGpsAt(clk, now_us, gps_s))
                    sensor_collector.replayNoteTime(gps_s, now_us);
            }
#endif
#if defined(TR_BENCH_SDR_AID) && TR_BENCH_SDR_AID
            if (sensor_collector_hw.gnssType() == GNSS_TYPE_SDR)
                sdr_line = clk;
#elif (defined(TR_GNSS_DRIVER_AUTO) && TR_GNSS_DRIVER_AUTO) || (defined(TR_GNSS_DRIVER_SDR) && TR_GNSS_DRIVER_SDR)
            if (sensor_collector_hw.gnssType() == GNSS_TYPE_SDR)
                sdr_phase_sender.noteLine(clk, esp_timer_get_time());
#endif
        }
#if defined(TR_BENCH_SDR_AID) && TR_BENCH_SDR_AID
        sdrAidBenchStep(sdr_line);
#elif (defined(TR_GNSS_DRIVER_AUTO) && TR_GNSS_DRIVER_AUTO) || (defined(TR_GNSS_DRIVER_SDR) && TR_GNSS_DRIVER_SDR)
        sdrPhaseStep();
        sdrAidStep();
        sdrAlignStep();
#endif
    }
    TR_LP_LAP(SENSORS);

    // ==========================================================================
    // SECTION: Full config report (#915)
    // ==========================================================================
    // Drained here rather than sent from the I2C command handlers: those run
    // inside the OC's poll window, and a 209-byte enqueue there would sit in
    // the same path the OC is waiting on.
#if TR_FC_ANTENNA_OFFSET
    serviceAntennaHeld();   // a GNSS antenna offset held INFLIGHT: applied, and in this pass's report
#endif
    serviceConfigReport();

    // ==========================================================================
    // SECTION: Magnetometer calibration status
    // ==========================================================================
    // Issue #96 — periodic mag-cal status frame.  5 Hz cadence in
    // SAMPLING; immediate publish on REVIEW/APPLIED/ABORTED transitions
    // (mag_cal_status_dirty).  Outside MAG_CALIBRATION the calibrator is
    // IDLE; we still publish ABORTED/APPLIED transitions but otherwise
    // stay quiet so the BLE channel isn't carrying useless idle frames.
    {
        constexpr int64_t MAG_CAL_STATUS_PERIOD_US = 200000;  // 5 Hz
        const int64_t now = esp_timer_get_time();
        const bool in_state = (rocket_state == MAG_CALIBRATION);
        const bool elapsed  = (now - mag_cal_last_status_us) >= MAG_CAL_STATUS_PERIOD_US;
        if (mag_cal_status_dirty || (in_state && elapsed))
        {
            MagCalStatusData s{};
            mag_calibrator.buildStatusFrame((uint32_t)now, s);
            uint8_t buf[sizeof(MagCalStatusData)];
            memcpy(buf, &s, sizeof(buf));
            (void)enqueueI2STx(MAG_CAL_STATUS_MSG, buf, sizeof(buf));
            mag_cal_last_status_us = now;
            mag_cal_status_dirty = false;
        }
    }

    // #206 — post-accept verify window.  Polls the calibrator's
    // verify accumulators once the user-tap-Accept dwell has elapsed
    // (MAG_CAL_VERIFY_DURATION_US).  On pass we persist NVS as the
    // old single-step accept used to; on fail we restore the prior
    // OFFSET regs and let the calibrator's own state machine flip
    // back to REVIEW with reject_code = MAG_CAL_REJECT_VERIFY_FAILED
    // so iOS surfaces the right error.
    // #1138 item 2: and only while we are still IN the calibration.  This
    // ran at loop top level with no state term, so a MAG_CAL_ACCEPT that
    // armed the 60 s verify window followed by anything that moved the state
    // (a sim start, which resets to READY without clearing the window) left a
    // timer armed that would later force-write rocket_state = READY — from
    // INFLIGHT, if the window was still open. The two BLE handlers for this
    // same window are already guarded exactly this way.
    if (mag_cal_verify_active && rocket_state == MAG_CALIBRATION)
    {
        const int64_t now = esp_timer_get_time();
        if (mag_cal_verify_eval_now ||
            (now - mag_cal_verify_start_us) >= MAG_CAL_VERIFY_DURATION_US)
        {
            mag_cal_verify_eval_now = false;
            float worst_uT = 0.0f;
            const bool pass = mag_calibrator.evaluateVerify(worst_uT);
            mag_cal_verify_active = false;

            if (pass)
            {
                // Calibrator is now APPLIED; pull final fit + persist.
                int16_t cx, cy, cz;
                float R_uT, res_uT;
                uint8_t reject;
                mag_calibrator.getResult(cx, cy, cz, R_uT, res_uT, reject);

                magCalSaveNvs(cx, cy, cz, R_uT, res_uT);

                ESP_LOGI(TAG, "[MAGCAL] verify PASS — saved cx=%d cy=%d cz=%d R=%.2fµT res=%.2fµT",
                         (int)cx, (int)cy, (int)cz, (double)R_uT, (double)res_uT);

                mag_cal_session_active = false;
                mag_cal_status_dirty = true;
                magCalBackToReady();
                // Don't clear() here — leave the calibrator in APPLIED so
                // the next status frame published reports sub_type=APPLIED
                // and iOS shows the success banner.  Otherwise clear()
                // would flip state to IDLE before the publish loop runs,
                // and iOS would land on the intro screen with no "Saved"
                // feedback.  calibrator.start() on the next session
                // resets all state cleanly.
            }
            else
            {
                // Calibrator already transitioned back to REVIEW with
                // MAG_CAL_REJECT_VERIFY_FAILED set.  Zero the chip (NOT
                // restore prior) so the user can immediately Retry into
                // SAMPLING and see raw mag values.  If they Abort
                // instead, the abort handler does the prior restore.
                {
                    const bool ok = programMagOffset(0, 0, 0);
                    ESP_LOGW(TAG, "[MAGCAL] verify FAIL (worst=%.1fµT) — zeroed %s offset %s; "
                                  "user can Retry (raw sampling) or Abort (restore prior)",
                             (double)worst_uT, magCalChipName(), ok ? "OK" : "FAIL");
                }
                // Stamp the worst observed |B| into the calibrator's
                // inst_field slot via buildStatusFrame — already true
                // because the calibrator captured last_x/y/z from the
                // verify samples.  iOS displays inst_field_uT_x10
                // alongside reject_code = VERIFY_FAILED.
                mag_cal_status_dirty = true;
                // Stay in MAG_CALIBRATION so iOS keeps the cal screen
                // up; the user can tap Retry or Abort from REVIEW.
            }
        }
    }

    TR_LP_LAP(PAD_MISC);

    // ==========================================================================
    // SECTION: Flight logic: pressure altitude and orientation
    // ==========================================================================
    // --- Flight logic update ---
    const uint32_t logic_now_us = time_us();
    if ((logic_now_us - last_flight_loop_update_time) >= flight_loop_period)
    {
        lt_loop_count++;
        last_flight_loop_update_time = logic_now_us;
        TR_LP_LAP(GATE);

        // #1326: close the IMU drain window HERE — this is the consumer's
        // boundary, so the boxcar spans exactly the samples that arrived since
        // the estimators last ran.  See the drain above for why closing it
        // per-pass made the mean a no-op.
        {
            ISM6HG256Data ism6_mean_raw = {};
            if (fc_ism6_win.mean(ism6_mean_raw))
            {
                dbg_ism6_passes++;
                if (fc_ism6_win.n > dbg_ism6_win_max) dbg_ism6_win_max = fc_ism6_win.n;

                // #1629: the hand-calibrated offset is the real IMU's -- not the sim's truth counts
                sensor_converter.setLowGOffsetEnabled(!sensor_collector.isSimActive());
#if TR_RAW_NAV_RIG_REPLAY
                // the rig replay's high-g counts carry the bias the converter
                // takes off (TR_Sensor_Collector_Sim's packISM6)
                sensor_collector.setReplayHighGBias(sensor_converter.highGBiasX(), sensor_converter.highGBiasY(),
                                                    sensor_converter.highGBiasZ());
#endif
                sensor_converter.convertISM6HG256Data(ism6_mean_raw, ism6_latest_si);
                have_ism6_si = true;
                // The low-g near-rail verdict comes from the window's WORST raw
                // sample per sensor axis, not from the mean the converter was
                // just handed: an average of clipped samples is still biased.
                ism6_low_g_near_rail = fc_ism6_win.lowGNearRail(kLowGNearRailLsb);
                // #1190: and the shock gate's two verdicts, from the same worst
                // samples.  OR-ed, not assigned: they wait for the next EKF tick.
                if (fc_ism6_win.gyroAbove(kGyroRailLsb))   ism6_gyro_rail_pending  = true;
                if (fc_ism6_win.highGAbove(kAccelRailLsb)) ism6_accel_rail_pending = true;
            }
            // Start the next window whether or not anything was in it, so a
            // period that drained nothing cannot leave stale samples to be
            // averaged into the following one.
            fc_ism6_win.reset();
        }
        TR_LP_LAP(IMU_MEAN);

        // ### Pressure altitude calculation (for kinematic checks) ###
        const uint32_t now_ms = time_ms();
        float pressure_altitude_m = 0.0f;
        if (have_bmp_si)
        {
            // Track ground pressure continuously through pre-flight phases so the
            // reference is the last steady-state reading before launch, not just
            // the first noisy sample taken right after sensor init.
            // Freeze the reference once we enter PRELAUNCH: if we kept updating,
            // the ratio bmp/ground would always be ~1.0, pressure_altitude_m would
            // stay ~0, the Kalman-filtered altitude rate would never exceed the
            // 1.0 m/s launch threshold, and launch detection would deadlock.
            // The pad pressure is well-established by the time PRELAUNCH is entered
            // (updated through INITIALIZATION + READY, typically 10+ seconds).
            // No isSimActive() guard here: the state check is sufficient, and
            // letting sim data flow through the same path ensures the freeze
            // logic is tested in simulation.
            if (bmp_latest_si.pressure > 0.0f &&
                (rocket_state == INITIALIZATION ||
                 rocket_state == READY ||
                 rocket_state == MAG_CALIBRATION))
            {
                // #1108: hold the datum while the pressure is moving faster
                // than weather or handling can move it.  A launch from READY
                // (or INITIALIZATION) would otherwise carry the reference up
                // with it, and the baro-only launch fallback -- the only path
                // to INFLIGHT with a stale IMU -- could never see the climb.
                // On the freeze edge the reference rolls back to the
                // pre-motion pressure so the detection latency is not paid as
                // an AGL error for the rest of the flight.
                switch (GroundRefFreeze::step(ground_ref_freeze,
                                              bmp_latest_si.time_us,
                                              bmp_latest_si.pressure))
                {
                    case GroundRefFreeze::Verdict::Track:
                        ground_pressure_pa = bmp_latest_si.pressure;
                        ground_pressure_found = true;
                        break;
                    case GroundRefFreeze::Verdict::FreezeEdge:
                    {
                        ground_pressure_pa = ground_ref_freeze.rollback_pa;
                        ground_pressure_found = true;
                        // A gusty pad can trip this now and then; say so at
                        // most every 10 s rather than once per hold.
                        static uint32_t last_hold_log_ms = 0;
                        if (last_hold_log_ms == 0 || now_ms - last_hold_log_ms >= 10000U)
                        {
                            last_hold_log_ms = now_ms;
                            ESP_LOGW(TAG, "[BARO] ground reference held: pressure moving "
                                          "%.0f Pa/s before PRELAUNCH (#1108)",
                                     (double)ground_ref_freeze.rate_pa_s);
                        }
                        break;
                    }
                    case GroundRefFreeze::Verdict::Frozen:
                        break;
                }
            }
            if (bmp_latest_si.pressure > 0.0f && ground_pressure_pa > 0.0f)
            {
                pressure_altitude_m = 44330.0f *
                                      (1.0f - powf(bmp_latest_si.pressure / ground_pressure_pa, 1.0f / 5.255f));
            }
        }

        TR_LP_LAP(BARO_ALT);

        // ### State estimation from GPS/INS EKF ###
        float imu_pos[3] = {0.0f, 0.0f, 0.0f};   // local ENU [E,N,U] meters
        float imu_vel[3] = {0.0f, 0.0f, 0.0f};   // local ENU [E,N,U] m/s
        float imu_rpy[3] = {0.0f, 0.0f, 0.0f};   // Euler [roll,pitch,yaw] rad
        float roll_rate_dps = 0.0f;
        float accel_norm = 0.0f;

        if (have_ism6_si)
        {
            const float ax = (float)ism6_latest_si.low_g_acc_x;
            const float ay = (float)ism6_latest_si.low_g_acc_y;
            const float az = (float)ism6_latest_si.low_g_acc_z;
            // #1755: about the measured thrust axis on a disproved AUTO frame,
            // where gyro_x is a pitch or yaw rate.  Roll control stands down
            // there, but the landing checks and the recovery arm gate read
            // this rate too.
            {
                const float w_dps[3] = {(float)ism6_latest_si.gyro_x,
                                        (float)ism6_latest_si.gyro_y,
                                        (float)ism6_latest_si.gyro_z};
                roll_rate_dps = ThrustAxisPolicy::rollRateDps(w_dps, orient_frame_disproved,
                                                              orient_burnout_axis);
            }

            // Switch to the high-g channel when the low-g part is near its
            // rail.  #1191: the verdict is the drain window's worst raw sample
            // per SENSOR axis (set where the window is averaged), not a test
            // on the body-frame means above.  An average of clipped samples
            // is still biased, and with the -45 deg mount a single-axis rail
            // reads 11.3 g on two body axes, under the 15.5 g bar the
            // body-frame test applied.
            const bool low_g_near_sat = ism6_low_g_near_rail;
            const float hx = (float)ism6_latest_si.high_g_acc_x;
            const float hy = (float)ism6_latest_si.high_g_acc_y;
            const float hz = (float)ism6_latest_si.high_g_acc_z;
            const float acc_x = low_g_near_sat ? hx : ax;
            const float acc_y = low_g_near_sat ? hy : ay;
            const float acc_z = low_g_near_sat ? hz : az;
            accel_norm = sqrtf(acc_x * acc_x + acc_y * acc_y + acc_z * acc_z);

            // The apogee vote by sensor: every new sample, body FLU as the
            // filter's input (the high-g channel near the low-g rail), the
            // gyro held through a railed window.
            if (ism6_latest_si.time_us != inertial_vert_last_us)
            {
                inertial_vert_last_us = ism6_latest_si.time_us;
                const InertialVertical::State was = inertial_vert.state();
                const float f_b[3] = {acc_x, acc_y, acc_z};
                const float w_b[3] = {(float)ism6_latest_si.gyro_x,
                                      (float)ism6_latest_si.gyro_y,
                                      (float)ism6_latest_si.gyro_z};
                inertial_vert.update(ism6_latest_si.time_us, f_b, w_b, ism6_gyro_rail_pending);
                if (was == InertialVertical::State::Flying &&
                    inertial_vert.state() == InertialVertical::State::Failed)
                    ESP_LOGE(TAG, "[APOGEE] the IMU's own velocity and pitch are out for this flight: %s -- "
                                  "the accelerometer and gyro cast no apogee vote",
                             inertial_vert.failReason());
            }

            // ── Board→rocket orientation: pad auto-detect + thrust check ──
            // On the pad, the averaged specific-force direction reveals the
            // mounting (continuously re-estimated, so late re-racking after
            // horizontal prep self-corrects; latched by leaving READY/
            // PRELAUNCH at launch).  #1755: a window is 2 s of 250 ms blocks
            // whose rate MEAN and SPREAD stay small, so a racked rocket
            // swaying in wind, or a biased gyro, still confirms its frame;
            // before, one sample over 3 dps threw the window away.  During
            // boost, the thrust direction cross-checks whatever was latched;
            // if it disproves an AUTO frame, burnout reads that measured axis
            // (thrust_axis_policy.h).
            // Tilting the board during a bench ground test must NOT re-trigger the
            // pad orientation auto-detect — it would keep re-racking the board→rocket
            // frame mid-test (the fins then chase a moving reference).  Freeze the
            // estimator while ground_test_active; it resumes when the test stops.
            if ((rocket_state == READY || rocket_state == PRELAUNCH) && !ground_test_active)
            {
                if (orient_estimator.update(ism6_latest_si.time_us,
                                            acc_x, acc_y, acc_z,
                                            (float)ism6_latest_si.gyro_x,
                                            (float)ism6_latest_si.gyro_y,
                                            (float)ism6_latest_si.gyro_z))
                {
                    float up_rocket[3];
                    if (orient_estimator.takeEstimate(up_rocket))
                    {
                        handleOrientationEstimate(up_rocket);
                    }
                }
            }
            else if (rocket_state == INFLIGHT && !orient_thrust_check.done())
            {
                if (orient_thrust_check.update(ism6_latest_si.time_us,
                                               acc_x, acc_y, acc_z))
                {
                    float u[3] = {1.0f, 0.0f, 0.0f};
                    const bool have_axis = orient_thrust_check.axis(u);
                    const ThrustAxisPolicy::Verdict v = ThrustAxisPolicy::judge(
                        have_axis, orient_thrust_check.angleFromNoseDeg(),
                        inertial_vert.healthy(), inertial_vert.upOf(u),
                        b2r_active_mode == ORIENT_MODE_MANUAL);
                    orient_thrust_mismatch = v.mismatch;
                    if (v.disproved)
                    {
                        // #1755: the AUTO frame flown is not the rocket's.
                        // Burnout reads the measured thrust axis; what needs a
                        // true rocket +X stands down for the flight: the
                        // IMU's pitch voter and roll control (fins neutral,
                        // guidance held).
                        orient_frame_disproved = true;
                        orient_burnout_axis[0] = u[0];
                        orient_burnout_axis[1] = u[1];
                        orient_burnout_axis[2] = u[2];
                        ESP_LOGE(TAG, "[ORIENT] thrust axis %.1f° off nose — AUTO orientation %s "
                                      "(mode %u) is wrong: burnout reads the thrust axis; the pitch "
                                      "apogee voter and roll control stand down for this flight",
                                 (double)orient_thrust_check.angleFromNoseDeg(),
                                 orientCodeName(b2r_active_code),
                                 (unsigned)b2r_active_mode);
                    }
                    else if (v.mismatch)
                    {
                        ESP_LOGE(TAG, "[ORIENT] thrust axis %.1f° off nose — MANUAL orientation %s "
                                      "suspect (flown as set; check the mounting code)",
                                 (double)orient_thrust_check.angleFromNoseDeg(),
                                 orientCodeName(b2r_active_code));
                    }
                    else if (v.thrust)
                    {
                        ESP_LOGI(TAG, "[ORIENT] thrust-axis check OK (%.1f° off nose)",
                                 (double)orient_thrust_check.angleFromNoseDeg());
                    }
                    else if (have_axis)
                    {
                        // Coast drag (a flight entered at or after burnout)
                        // or no levelled attitude to tell: no verdict.
                        ESP_LOGW(TAG, "[ORIENT] thrust-axis check: what it measured (%.1f° off nose) "
                                      "is not upward thrust (up %.2f, IMU attitude %s) -- no verdict",
                                 (double)orient_thrust_check.angleFromNoseDeg(),
                                 (double)inertial_vert.upOf(u),
                                 inertial_vert.healthy() ? "flying" : "not levelled");
                    }
                }
            }

            TR_LP_LAP(ORIENT);

            // ==========================================================================
            // SECTION: EKF input, initialization, and update
            // ==========================================================================
            // ── Build EKF input: IMU in FRD body frame ──
            // SensorConverter outputs FLU (X=Fwd, Y=Left, Z=Up).
            // EKF expects FRD (X=Fwd, Y=Right, Z=Down): negate Y and Z.
            EkfIMUData ekf_imu = {};
            ekf_imu.time_us = ism6_latest_si.time_us;
            ekf_imu.acc_x  =  (double)acc_x;
            ekf_imu.acc_y  = -(double)acc_y;   // FLU Y=Left → FRD Y=Right
            ekf_imu.acc_z  = -(double)acc_z;   // FLU Z=Up   → FRD Z=Down
            ekf_imu.gyro_x =  (double)ism6_latest_si.gyro_x;
            ekf_imu.gyro_y = -(double)ism6_latest_si.gyro_y;
            ekf_imu.gyro_z = -(double)ism6_latest_si.gyro_z;
            // #1190: the drain window's verdicts on the raw samples behind this
            // mean — a saturated axis the mean cannot show.
            ekf_imu.gyro_railed  = ism6_gyro_rail_pending;
            ekf_imu.accel_railed = ism6_accel_rail_pending;

            // #297: collect a short recent window of EKF-frame gyro so the EKF
            // bias seed (wBias = mean gyro, valid because the pad is stationary)
            // averages a few samples instead of one noisy sample — shrinks the
            // pad gyro-bias startup transient.  Small window so it reflects the
            // stationary-at-init state, not earlier pad handling.
            static constexpr int kInitGyroWin = 16;
            static double initGyroRing[3][kInitGyroWin] = {};
            static int initGyroHead = 0;
            static int initGyroN = 0;
            // #1762: and while a degraded start stands on the pad, whose
            // restart on a usable fix (below) seeds from it too -- once the
            // rocket has been at rest for a second, so these samples are
            // ones at rest, not the window before the degraded start
            if (!ekf_initialized || (gnss_absent_flight && nav_start::onThePad(rocket_state)))
            {
                initGyroRing[0][initGyroHead] = ekf_imu.gyro_x;
                initGyroRing[1][initGyroHead] = ekf_imu.gyro_y;
                initGyroRing[2][initGyroHead] = ekf_imu.gyro_z;
                initGyroHead = (initGyroHead + 1) % kInitGyroWin;
                if (initGyroN < kInitGyroWin) initGyroN++;
            }
            // #1762 (nav_start_policy.h RestWatch): whether the rocket is at
            // rest, for the restart of a degraded start; every pass
            static nav_start::RestWatch nav_rest;
            nav_rest.feed(millis(), ekf_imu.acc_x, ekf_imu.acc_y, ekf_imu.acc_z,
                          ekf_imu.gyro_x, ekf_imu.gyro_y, ekf_imu.gyro_z);

            // ── Build EKF input: Magnetometer in FRD body frame ──
            // Prefer IIS2MDC (new PCB) when its samples are flowing, fall
            // back to MMC5983MA on legacy boards. Only one is populated on
            // any given board, so this picks "whichever mag is alive".
            //
            // Magnitude gate: the Mahony AHRS only checks (0,0,0) and then
            // normalises, so an uncalibrated hard-iron offset (e.g. the new
            // PCB shows ~1700 µT) would dominate the heading reference. Skip
            // the sample unless |m| sits in a sensible Earth-field band; the
            // AHRS treats a zeroed input as "no mag, use gyro+accel only".
            EkfMagData ekf_mag = {};
            double mag_x_frd = 0.0, mag_y_frd = 0.0, mag_z_frd = 0.0;
            uint32_t mag_time_us = 0;
            bool have_mag_si = false;
            if (have_iis2mdc_si) {
                mag_time_us = iis2mdc_latest_si.time_us;
                mag_x_frd =  iis2mdc_latest_si.mag_x_uT;
                mag_y_frd = -iis2mdc_latest_si.mag_y_uT;       // FLU→FRD
                mag_z_frd = -iis2mdc_latest_si.mag_z_uT;       // FLU→FRD
                have_mag_si = true;
            } else if (have_mmc_si) {
                mag_time_us = mmc_latest_si.time_us;
                mag_x_frd =  mmc_latest_si.mag_x_uT;
                mag_y_frd = -mmc_latest_si.mag_y_uT;           // FLU→FRD
                mag_z_frd = -mmc_latest_si.mag_z_uT;           // FLU→FRD
                have_mag_si = true;
            }
            if (have_mag_si) {
                // #1304: the 15–80 µT window that used to sit here was a
                // hard-iron detector wearing a validity gate's clothes, and it
                // dropped the sample before the filter ever saw it — so an
                // uncalibrated magnetometer was indistinguishable from an
                // absent one, on the pad and in the log alike.  Validity now
                // belongs to the EKF, which compares the magnitude against
                // WMM's total intensity for our actual position and reports
                // the discrepancy.  Pass everything finite through.
                if (std::isfinite(mag_x_frd) && std::isfinite(mag_y_frd) &&
                    std::isfinite(mag_z_frd)) {
                    ekf_mag.time_us = mag_time_us;
                    ekf_mag.mag_x = mag_x_frd;
                    ekf_mag.mag_y = mag_y_frd;
                    ekf_mag.mag_z = mag_z_frd;
                }
            }

            // ── Build EKF input: GNSS in LLA + NED ──
            // Layered quality gating:
            //   Ascent: GnssAscentGate holds the receiver's ALTITUDE and VERTICAL
            //           VELOCITY out from launch until it qualifies after burnout
            //           (ekf.setGnssVerticalHeldOut below); horizontal flows
            //   Gate 1: fix >= 3, sats >= MIN, h_acc < MAX, and a newly arrived fix
            //   Gate 3: init requires h_acc < INIT_MAX and vel < INIT_MAX_VEL
            // Gate 2 (chi-squared innovation test) lives inside EKF::measUpdate.
            //
            // EKF decimation: run predict+update every Nth flight-loop tick (and
            // not at all while an OTA image streams through the FC).
            static uint8_t ekf_decim_ctr = 0;
            const bool run_ekf_this_tick =
                (++ekf_decim_ctr >= config::EKF_DECIMATION) && !fc_ota_data_mode;
            if (run_ekf_this_tick) ekf_decim_ctr = 0;

            const bool hacc_ok =
                (config::GNSS_MAX_HACC_M <= 0.0f) ||  // 0 = disable h_acc gate
                (gnss_latest_si.horizontal_accuracy < config::GNSS_MAX_HACC_M);
            const bool gnss_quality_ok =
                have_gnss_si &&
                gnss_latest_si.fix_mode >= 3U &&
                gnss_latest_si.num_sats >= config::GNSS_MIN_SATS &&
                hacc_ok;
            // #1107: the feed holds the last accepted fix and the EKF is handed
            // THAT, unchanged, on every tick until a newer one arrives.  The
            // filter fuses each fix time_us once and skips a repeat, so which
            // fixes are consumed is tracked in exactly one place — the filter —
            // and a fix it did not get to (a #440 frozen-IMU-timestamp skip, an
            // EKF-off decimation tick) is simply offered again next tick.  This
            // loop used to keep its own consumed markers and, once they said
            // "seen", hand the EKF an all-zero LLA/velocity under the marker's
            // timestamp; whenever the two disagreed (#367, then #1107) the
            // filter fused lat=0/lon=0/alt=0/vel=0 as a real fix.  Never hand it
            // a placeholder: a real fix, or the previous one again.
            const bool gnss_gate1 =
                ekf_gnss_feed.offer(gnss_latest_si, gnss_quality_ok);  // true once per new accepted fix
            const EkfGNSSDataLLA& ekf_gnss = ekf_gnss_feed.current();
            // Gate 3 (init-specific): tighter accuracy + low velocity on pad
            const float gnss_vel_mag = sqrtf(
                (float)(gnss_latest_si.vel_e * gnss_latest_si.vel_e +
                        gnss_latest_si.vel_n * gnss_latest_si.vel_n +
                        gnss_latest_si.vel_u * gnss_latest_si.vel_u));
            const bool hacc_init_ok =
                (config::GNSS_MAX_HACC_INIT_M <= 0.0f) ||
                (gnss_latest_si.horizontal_accuracy < config::GNSS_MAX_HACC_INIT_M);
            const bool gnss_gate3_init =
                gnss_gate1 &&
                gnss_latest_si.num_sats >= config::GNSS_MIN_SATS_INIT &&
                hacc_init_ok &&
                gnss_vel_mag < config::GNSS_MAX_VEL_INIT_MPS;

            if (gnss_gate1)
            {
                // Once per newly accepted fix (whether or not the EKF runs this
                // tick — the fix itself waits in the feed for the next EKF tick).
                // Scale GNSS noise by h_acc — inflate R when receiver is uncertain.
                // Nominal R assumes h_acc ≈ 3 m, so scale = max(1, h_acc / 3).
                const float h_acc = gnss_latest_si.horizontal_accuracy;
                const float gnss_scale = (h_acc > 3.0f) ? (h_acc / 3.0f) : 1.0f;
                ekf.setGpsNoiseScale(gnss_scale);

                // Running average of GNSS fixes for launch-site reference.
                // Only accumulate fixes that pass the stricter init gate (Gate 3).
                // #1762 (nav_start_policy.h, every receiver): a degraded start
                // that flies keeps the position it started from, so the pad
                // datum and the pad average take none of the receiver's fixes
                // either. On the pad (READY or PRELAUNCH, which the FC enters
                // on its own) they are taken: the datum is what the fix that
                // restarts it below needs.
                const bool degraded_flying = nav_start::fixesHeldOut(gnss_absent_flight, rocket_state);
#if TR_RAW_GNSS_PRIMARY
                // #1600: the navigation filter's own pad, once its raw epochs
                // lead (the average started over then), and only its own from
                // there. Every height it gives is taken from this reference
                // (the ENU up, the AGL), and on the rig the receiver's average
                // sat 3.4 m from the raw solution, all of it in those heights
                // (r3). Until then the receiver's, so the reference (and the
                // start that waits on it) is not held up.
                const bool ref_nav_now = RAW_NAV_AND(RAW_ON) ekf.gnssAided();
                if (ref_nav_now && !ref_from_nav && !ref_pos_frozen && gnss_gate3_init) {
                    ref_from_nav = true;
                    ref_lat_sum = ref_lon_sum = ref_alt_sum = 0.0;
                    ref_pos_count = 0;
#if TR_RAW_NAV_P4
                    // once, for the pad checks (G7, G10): from here the datum
                    // is the raw filter's own, and its fix count starts over
                    ESP_LOGI(TAG, "[RAWGNSS] pad datum: the raw filter's own from here (gnss_aided); its average "
                                  "starts over (the backstop needs %u fixes)",
                             (unsigned)config::MAIN_DEPLOY_REF_MIN_FIXES);
#endif
                }
                const bool ref_take = (!ref_from_nav || ref_nav_now) && !degraded_flying;
#else
                const bool ref_take = !degraded_flying;
#endif
                if (!ref_pos_frozen && gnss_gate3_init && ref_take) {
                    double ref_add[3] = {ekf_gnss.lat_rad, ekf_gnss.lon_rad, ekf_gnss.alt_m};
#if TR_RAW_GNSS_PRIMARY
                    if (ref_from_nav) {
                        ekf.getPosEst(ref_add);
                    }
#endif
                    if (ref_pos_count == 0) {
                        ref_pos_first_time_ms = now_ms;
                    }
                    ref_lat_sum += ref_add[0];
                    ref_lon_sum += ref_add[1];
                    ref_alt_sum += ref_add[2];
                    ref_pos_count++;
                    ref_lat_rad = ref_lat_sum / ref_pos_count;
                    ref_lon_rad = ref_lon_sum / ref_pos_count;
                    ref_alt_m   = ref_alt_sum / ref_pos_count;
                    have_ref_pos = true;
                    // Freeze after 2 minutes of accumulation
                    if ((now_ms - ref_pos_first_time_ms) >= REF_POS_MAX_AGE_MS) {
                        ref_pos_frozen = true;
                        ESP_LOGI(TAG, "[EKF] Ref pos frozen (2 min): n=%lu",
                                      (unsigned long)ref_pos_count);
                    }
                }
                // #1600 phase 5: the pad average (see "Pad calibration"), the
                // same fixes until launch, never a sim's -- but the rig
                // replay's fixes are the receiver's own.
                if (gnss_gate3_init && !degraded_flying && padAverageTakesFixes()) {
                    padAverageAdd(ekf_gnss.lat_rad, ekf_gnss.lon_rad, ekf_gnss.alt_m, now_ms);
                }
            }

            TR_LP_LAP(EKF_PREP);

#if TR_RAW_GNSS_PRIMARY
            // #1600: the raw-GNSS filter's latest state, and the receiver's
            // geoid separation its heights are turned by (raw_nav_adapter.h)
            RAW_NAV_WHEN(RAW_ON)
            {
                float sep = 0.0f;
                if (sensor_collector.getGNSSGeoidSeparation(sep)) ekf.setGeoidSeparation(sep);
                ekf.refresh(time_us());
            }
#endif
#if TR_RAW_NAV_P4
            // The one filter stopped in flight: the adapter holds its last good
            // state, carried forward and not healthy (setHoldLastGood). Start
            // it again from there through the restore path, at most
            // RawNavPolicy::kMaxRestarts a flight; the seed goes out on this
            // pass's EKF tick, not up to a second later. A held state that is
            // not finite is no seed: the try is counted, nothing restarts.
            if (RAW_NAV_AND(RAW_ON)
                RawNavPolicy::restartDue(rocket_state == INFLIGHT, ekf.stoppedInFlight(), ekf.restorePending(),
                                         raw_nav_restarts))
            {
                raw_nav_restarts++;
                if (ekf.restartFromLastGood())
                {
                    raw_shadow_seed_ms = 0;
                    ESP_LOGW(TAG, "[RAWGNSS] the filter stopped in flight at T+%.2f s: restarted from its last "
                                  "good state, carried forward (%u of %u this flight)",
                             (double)((float)(now_ms - launch_time_millis) * 1e-3f), (unsigned)raw_nav_restarts,
                             (unsigned)RawNavPolicy::kMaxRestarts);
                }
                else
                {
                    ESP_LOGE(TAG, "[RAWGNSS] the filter stopped in flight at T+%.2f s: NOT restarted, its last "
                                  "state is not finite (%u of %u this flight)",
                             (double)((float)(now_ms - launch_time_millis) * 1e-3f), (unsigned)raw_nav_restarts,
                             (unsigned)RawNavPolicy::kMaxRestarts);
                }
            }
#endif

            // ── Initialize or update the EKF ──
            // Wait for valid GNSS fix before init — avoids initializing
            // at lat=0,lon=0 and then corrupting attitude when fix arrives.
            //
            // EKF decimation: run predict+update every Nth flight-loop tick.
            // Sensor consumption and I2C logging still happen every iteration,
            // so no IMU samples are lost — only the expensive EKF math is
            // skipped on the "off" ticks.  The EKF's internal dt tracking
            // (tPrev_us_) automatically accounts for the longer interval.
            // (run_ekf_this_tick is computed above, before the GNSS gate — #367.)
            // #1154 item 8: this used to read
            //   if (!ekf_initialized && rocket_state != MAG_CALIBRATION) {init}
            //   else if (run_ekf_this_tick) {update}
            // which folds two conditions into one gate, and the fold has a hole:
            // uninitialised AND in MAG_CALIBRATION fell through to the UPDATE
            // branch, running ekf.update() at 500 Hz on a filter init() had
            // never touched. tPrev_us_ was still the constructor's 0, so the
            // first tick integrated a multi-thousand-second dt (clamped to
            // 0.1 s); pEst_D_rrm_ was (0,0,0), so a GNSS fix passing gate 1 ran
            // a full measUpdate() with an innovation of thousands of km.
            // Reachable whenever mag cal starts before the EKF has initialised
            // — indoors with no fix, or right after an orientation change,
            // which clears ekf_initialized. The two conditions are now
            // separate: MAG_CALIBRATION inhibits the estimator ENTIRELY, as the
            // architecture doc says it does.
            // #1756, #1762: a fix the normal start would take arrives on one
            // pass in a hundred or more; remember when, for the degraded
            // start's wait (here, after the pad average above may have set
            // have_ref_pos on this very fix)
            if (have_ref_pos && gnss_gate3_init)
            {
                const uint32_t m = millis();
                nav_last_usable_fix_ms = m ? m : 1u;
            }
            // nav_start_policy.h (#1762, every receiver): a degraded start
            // gives way to the receiver's first usable fix while the rocket is
            // on the pad (READY or PRELAUNCH) and has been at rest for a
            // second (not carried, no motor's thrust showing) -- the normal
            // start below, a new start generation for the raw filter. Once it
            // flies it stands.
            if (ekf_initialized && gnss_absent_flight &&
                nav_start::restartOnFix(true, have_ref_pos && gnss_gate3_init, rocket_state, true) &&
                !nav_rest.atRest())
            {
                // a usable fix waits for the rocket to come to rest: said
                // once a minute while it does
                static uint32_t rest_wait_log_ms = 0;
                const uint32_t m = millis();
                if (rest_wait_log_ms == 0 || m - rest_wait_log_ms >= 60000u)
                {
                    rest_wait_log_ms = m ? m : 1u;
                    ESP_LOGW(TAG, "[EKF] a usable fix (%u satellites): the degraded start's restart waits for the "
                                  "rocket to be at rest for %u ms",
                             (unsigned)gnss_latest_si.num_sats, (unsigned)nav_start::kRestartStillMs);
                }
            }
            if (ekf_initialized && gnss_absent_flight &&
                nav_start::restartOnFix(true, have_ref_pos && gnss_gate3_init, rocket_state, nav_rest.atRest()))
            {
                ekf_initialized = false;
                gnss_absent_flight = false;
#if TR_RAW_GNSS_SHADOW
                // the raw filter's new start seed on the next EKF tick, not
                // up to a second later: in PRELAUNCH launch may come any time
                raw_shadow_seed_ms = 0;
#endif
                ESP_LOGW(TAG, "[EKF] the receiver's first usable fix (%u satellites): the navigation filter starts "
                              "over on it, out of its degraded start",
                         (unsigned)gnss_latest_si.num_sats);
            }
#if TR_RAW_GNSS_SHADOW
            raw_gnss_held = gnss_absent_flight;
#endif
            if (rocket_state == MAG_CALIBRATION)
            {
                // Neither init nor update. A tumble violates the "stationary at
                // init" assumption (#216), and an uninitialised filter has
                // nothing valid to update. Both resume when the cal session
                // ends and rocket_state returns to READY.
            }
            else if (!ekf_initialized)
            {
                // Gate 3: only init with high-quality GNSS (tight h_acc + low vel)
                // Issue #216's MAG_CALIBRATION gate now lives one level up.
                // #557: degraded init — when the GNSS module is absent (dead/
                // deaf UART) initialize the EKF from baro + IMU only, so attitude
                // + vertical velocity (hence the velocity/pitch apogee voters and
                // roll control) still work.  Gated on initGyroN >= 8 (well-averaged
                // stationary gyro-bias seed, same readiness the normal path needs),
                // on never having seen a fix (!gnss_started — defers to the normal
                // path if a real/sim fix ever arrives), and on a short settle so an
                // injected sim fix wins first.
                const bool normal_init = have_ref_pos && gnss_gate3_init;
                // #1756: the first pass after a filter flying on fixes was
                // cleared (a mag-cal exit, an orientation re-snap or setting
                // change): the start of the receiver's grace
                if (nav_filter_on_fixes)
                {
                    nav_filter_on_fixes = false;
                    const uint32_t m = millis();
                    nav_reinit_ms = m ? m : 1u;
                }
                // #1762 (nav_start_policy.h): a receiver that failed its
                // bring-up starts degraded at once, as GNSS-absent mode always
                // has; one that answers but gives no usable fix, once none has
                // come 2 min after boot on the pad or at once when armed. It
                // used to be GNSS-absent mode alone, so an answering receiver
                // that never fixed left the filter unstarted for the flight.
                // "No usable fix" is none for a while, not none on this pass
                // (#1756, receiverWait).
                const bool degraded_init = nav_start::degradedStartDue(
                    normal_init || nav_start::receiverWait(nav_last_usable_fix_ms, nav_reinit_ms, millis()),
                    initGyroN >= 8, (int32_t)(millis() - gnss_absent_dwell_ms) >= 0, millis(),
                    rocket_state, gnss_absent_mode);
                if (normal_init || degraded_init) {
                    EkfGNSSDataLLA init_gnss = ekf_gnss;
                    if (degraded_init) {
                        // Pad-relative seed: lat/lon 0 (equator — regular, no
                        // geodetic singularity), alt from baro (pressure_altitude_m
                        // is height above the pad), zero velocity, and a stale GNSS
                        // time so the EKF never runs a GNSS measurement update
                        // against this fake origin.  Baro then bounds the vertical
                        // channel and accel+mag bound attitude.  (While the start
                        // stands the update below hands the EKF a fix with
                        // time_us 0 — equal to this seed's — which the filter
                        // skips, #1107, #1762.)
                        // #1762: at the pad datum when there is one (a receiver
                        // whose usable fixes stopped): the barometer is fused as
                        // pressure_altitude_m + ref_alt_m (below), so the seed
                        // takes the same height, and the datum is where the
                        // rocket is.
                        init_gnss.time_us   = 0;
                        init_gnss.lat_rad   = have_ref_pos ? ref_lat_rad : 0.0;
                        init_gnss.lon_rad   = have_ref_pos ? ref_lon_rad : 0.0;
                        init_gnss.alt_m     = (double)pressure_altitude_m + ref_alt_m;
                        init_gnss.vel_n_mps = 0.0f;
                        init_gnss.vel_e_mps = 0.0f;
                        init_gnss.vel_d_mps = 0.0f;
                    }
                    // #297: seed wBias off the recent-window gyro average rather
                    // than the single live sample (see the ring above).
                    if (initGyroN >= 8)
                    {
                        double gsum[3] = {0.0, 0.0, 0.0};
                        for (int k = 0; k < initGyroN; k++)
                        {
                            gsum[0] += initGyroRing[0][k];
                            gsum[1] += initGyroRing[1][k];
                            gsum[2] += initGyroRing[2][k];
                        }
                        ekf_imu.gyro_x = gsum[0] / initGyroN;
                        ekf_imu.gyro_y = gsum[1] / initGyroN;
                        ekf_imu.gyro_z = gsum[2] / initGyroN;
                    }
                    ekf.init(ekf_imu, init_gnss, ekf_mag);

                    // Pad attitude initialization: quaternion from measured
                    // gravity (any attitude — see quatFromAccelHeading) plus
                    // the configured pad heading.  The IMU data is already in
                    // ROCKET frame here (the converter applies the board→rocket
                    // mounting rotation), so this is mounting-agnostic by
                    // construction.  #1578: the heading is a seed, not a
                    // measurement — nothing on the pad observes the rotation
                    // about the vertical except a calibrated magnetometer — so
                    // it is seeded as uncertain and the mag sets it on the pad.
                    // setQuaternion() alone had declared it known to 0.06°; the
                    // logged heading was then 149° and 89° off on Eagle Claw
                    // (2026-05-17) and Rolly Polly V (2026-08-29).
                    {
                        static constexpr double DEG2RAD_d = M_PI / 180.0;
                        const float heading_rad =
                            (float)(config::PAD_HEADING_DEG * DEG2RAD_d);
                        float q[4];
                        quatFromAccelHeading((float)ekf_imu.acc_x,
                                             (float)ekf_imu.acc_y,
                                             (float)ekf_imu.acc_z,
                                             heading_rad, q);
                        ekf.setQuaternion(q[0], q[1], q[2], q[3]);
                        ekf.setAttitudeCovariance(
                            (float)(config::PAD_TILT_SIGMA_DEG * DEG2RAD_d),
                            (float)(config::PAD_HEADING_SIGMA_DEG * DEG2RAD_d));
                        ESP_LOGI(TAG, "[EKF] Init: acc=(%.2f,%.2f,%.2f) heading=%.1f deg",
                                      ekf_imu.acc_x, ekf_imu.acc_y, ekf_imu.acc_z,
                                      (double)config::PAD_HEADING_DEG);
                    }

                    // Magnetic declination → true-north heading.  Computed once
                    // here (off the flight-loop hot path) from the averaged pad
                    // position + GPS date via WMM2025; falls back to the config
                    // constant if the GNSS date is implausible.  #1762: or
                    // with no pad datum (a degraded start before any usable
                    // fix), whose position is 0 N 0 E; a receiver that answers
                    // may still give the date.
                    {
                        float decl_deg = config::MAGNETIC_DECLINATION_DEG;
                        double decimal_year_for_wmm = (double)TR_GeoMag::WMM_EPOCH;
                        const uint16_t yr = gnss_latest_si.year;
                        if (have_ref_pos && yr >= 2020 && yr <= 2035) {
                            static const int mdays[12] =
                                {31,28,31,30,31,30,31,31,30,31,30,31};
                            int doy = gnss_latest_si.day;
                            for (int mo = 1; mo < gnss_latest_si.month && mo <= 12; mo++)
                                doy += mdays[mo - 1];
                            const bool leap = (yr % 4 == 0 && (yr % 100 != 0 || yr % 400 == 0));
                            if (leap && gnss_latest_si.month > 2) doy += 1;
                            const double decimal_year =
                                (double)yr + (double)(doy - 1) / (leap ? 366.0 : 365.0);
                            decimal_year_for_wmm = decimal_year;
                            const float decl_rad = TR_GeoMag::declinationRad(
                                ref_lat_rad, ref_lon_rad, ref_alt_m, decimal_year);
                            decl_deg = decl_rad * (180.0f / (float)M_PI);
                        }
#ifdef TR_BENCH_HEADING_ERROR_DEG
                        // Bench (-DTR_BENCH_HEADING_ERROR_DEG=N): north turned N deg,
                        // so the pad's heading is N deg off for the heading fit to
                        // find (TR_RawGnssShadow/HeadingFit.h). Never in flight.
                        decl_deg += (float)(TR_BENCH_HEADING_ERROR_DEG);
                        ESP_LOGW(TAG, "[EKF] BENCH: the declination turned %+.1f deg -- the pad heading is wrong on purpose",
                                 (double)(TR_BENCH_HEADING_ERROR_DEG));
#endif
                        ekf.setDeclination(decl_deg * ((float)M_PI / 180.0f));
                        ESP_LOGI(TAG, "[EKF] Declination %.2f deg (WMM2025, %u-%02u-%02u)",
                                      (double)decl_deg, gnss_latest_si.year,
                                      gnss_latest_si.month, gnss_latest_si.day);

                        // #1304: the same model evaluation also gives the field
                        // the magnetometer SHOULD be reading here.  That is the
                        // only attitude-free test of whether the hard iron has
                        // actually been removed, and it replaces the fixed
                        // 15–80 µT window — which on the 2026-08-29 flights
                        // rejected a magnetometer good to 0.4 µT once corrected,
                        // and accepted one whose field direction was 17° wrong.
                        // Until this lands the filter keeps the legacy window,
                        // so a session that never gets a fix is unchanged.
                        // (A degraded start without a pad datum still takes
                        // the field at 0 N 0 E here, as it always has: both
                        // filters then refuse most of the magnetometer's
                        // samples, the raw filter having no other window.)
                        {
                            const double dy = (yr >= 2020 && yr <= 2035)
                                ? decimal_year_for_wmm : (double)TR_GeoMag::WMM_EPOCH;
                            float ref_ned_uT[3];
                            TR_GeoMag::fieldNED_uT(ref_lat_rad, ref_lon_rad,
                                                   ref_alt_m, dy, ref_ned_uT);
                            ekf.setMagReference(ref_ned_uT);
                            ESP_LOGI(TAG, "[EKF] Mag reference %.1f µT "
                                          "(N %.1f E %.1f D %.1f) %s",
                                     (double)ekf.getMagReferenceTotal_uT(),
                                     (double)ref_ned_uT[0], (double)ref_ned_uT[1],
                                     (double)ref_ned_uT[2],
                                     ekf.getMagReferenceValid() ? "accepted"
                                                                : "REJECTED");
                        }
                    }
                    ekf_initialized = true;
                    // #1756: a filter flying on fixes; its re-init will wait
                    // for the receiver
                    nav_filter_on_fixes = !degraded_init;
                    // #557: mark the session degraded so the SH_GNSS_ABSENT
                    // telemetry flag and the launch-time guidance force-off
                    // (enterInflight) fire.  Roll control is unaffected
                    // (raw-gyro rate-null path).  #1762: set on every start,
                    // so a normal start clears it: a degraded start's filter
                    // cleared on the pad (a mag-cal exit, an orientation
                    // re-snap or setting change) that starts again on a fix
                    // flies on fixes. Left set, the update below handed that
                    // filter the time-0 fix, which a filter started on a fix
                    // (its time not 0) fuses: a fix at 0 N 0 E.
                    gnss_absent_flight = degraded_init;
#if TR_RAW_GNSS_SHADOW
                    raw_gnss_held = degraded_init;
#endif
                    if (degraded_init) {
                        ESP_LOGW(TAG, "[EKF] GNSS-absent degraded init: baro+IMU "
                                      "only, position pad-relative, guidance off "
                                      "(roll control unaffected)");
                        // #1762: the receiver answers but gave no usable fix
                        if (!gnss_absent_mode)
                            ESP_LOGW(TAG, "[EKF] no usable fix from the receiver (%lu s after boot%s): a usable fix "
                                          "before launch, the rocket still, starts it over",
                                     (unsigned long)(millis() / 1000u),
                                     gnss_started ? ", it had a 3-D fix" : "");
#if TR_RAW_NAV_SDR
                        RAW_NAV_WHEN(RAW_IS_SDR)
                        {
                        ESP_LOGW(TAG, "[RAWGNSS] no usable fix from the gnss-sdr-dev board (%s, %lu s after boot): the "
                                      "navigation filter starts on the IMU and the barometer; %s",
                                 sensor_collector_hw.gnssBoardHeard() ? "it streams" : "NOTHING HEARD from it",
                                 (unsigned long)(millis() / 1000u),
                                 nav_start::onThePad(rocket_state)
                                     ? "a usable fix before launch starts it over on the board"
                                     : "in flight: the board's GNSS stays out for the flight");
                        }
#endif
                    }
                }
                TR_LP_LAP(EKF_INIT);
            }
            else if (run_ekf_this_tick)
            {
                const uint32_t ekf_t0 = time_us();

                // AHRS accel correction (levelling): enabled on pad and after apogee
                // (descent).  Disabled during thrust and coast where accel is far
                // from 1g.  #1580: under the chute the specific force is mostly
                // swing, yet levelling stays on — it is what holds the attitude
                // through a real descent (5° median tilt error at touchdown on
                // eight real flights, 38° for the gyro alone, which loses ~0.2–1 %
                // of the descent's thousands of degrees of rotation).  The filter
                // holds it off between apogee and its own canopy detection, and in
                // canopy mode keeps it from moving position or velocity.
                const bool post_apogee = kinematics.apogee_flag;
                const bool use_ahrs_acc = (rocket_state != INFLIGHT) || post_apogee;
                // #1135: the GNSS heading aids assume nose-first flight, which
                // ends at apogee (canopy from here on). The filter cannot see
                // that; this can.
                ekf.setNoseFirstFlight(!post_apogee);
                // GnssAscentGate: from launch until the receiver qualifies after
                // burnout, its altitude and vertical velocity are not fused —
                // its own filter lags or collapses in the vertical under boost
                // while flagging its fixes valid (GnssAscentGate.h has the
                // flights).  Its horizontal solution keeps feeding the filter:
                // with the IMU alone that drifted a median 14 m/s by admission.
                ekf.setGnssVerticalHeldOut(
                    !GnssAscentGate::gnssVerticalToEkf(gnss_admit_state));
#if TR_RAW_GNSS_PRIMARY
                // #1590: whether the magnetometer's hard iron is out rides
                // each sample to the raw filter, which takes no heading from
                // one without: a stored calibration applied, or a sensor
                // sim's field -- the truth's.  The rig replay (TR_SIM_REPLAY
                // builds) is a sim from boot (startReplay), its field the
                // flight's attitude in the field the pad's model gives.
                RAW_NAV_WHEN(RAW_ON)
                ekf.setMagCalibration(magHardIronApplied(), sensor_collector.isSimActive());
#endif
                // #1762: a degraded start's filter takes no fix from a
                // receiver that answers (its 0 N 0 E is no place to fuse one
                // at): it is handed a fix with time 0, which it skips as it
                // skips the degraded seed's. A receiver that failed its
                // bring-up gives none anyway. (The raw filter takes epochs,
                // not fixes; raw_gnss_held holds those.)
                static const EkfGNSSDataLLA kNoGnssFix{};
                ekf.update(use_ahrs_acc, ekf_imu, gnss_absent_flight ? kNoGnssFix : ekf_gnss, ekf_mag);
#if ((defined(TR_GNSS_DRIVER_AUTO) && TR_GNSS_DRIVER_AUTO) || (defined(TR_GNSS_DRIVER_SDR) && TR_GNSS_DRIVER_SDR)) && !(defined(TR_BENCH_SDR_AID) && TR_BENCH_SDR_AID)
                // The gnss-sdr-dev board's attitude and rests: this update's
                // input and state (sdrAidStep sends them)
                sdrAidNoteUpdate(ekf_imu);
#endif
#if TR_RAW_GNSS_SHADOW
                // #1600: the raw-GNSS shadow filter gets this very input, and
                // once a second the flight filter's state (see its section).
                // Not after a GNSS-absent init: there is no position to seed.
                // A sim's IMU is not the sky's, so the shadow stops -- except
                // the rig replay's, which flies the rig's flight.
                //
                // The apogee call is pyro_apogee_detected: the flight
                // computer's one latched decision -- the time the drogue's
                // delay counts from, logged once ("[PYRO] Apogee detected"),
                // the main-deploy gate's and guidance's apogee, and what the
                // snapshot carries through a reboot (both it and the
                // kinematics vote are restored from it). It latches from
                // kinematics.apogee_flag in the same pass, after this, so
                // either reaches the raw filter on the same tick; only read
                // here, the pyro logic unchanged.
                RAW_NAV_WHEN(RAW_ON)
                {
                rawShadowPushImu(ekf_imu, use_ahrs_acc, rocket_state == INFLIGHT,
                                 (sensor_collector.isSimActive() || sim_flight_latched) &&
                                     !sensor_collector.isReplay(),
                                 kinematics.alt_landed_flag || rocket_state == LANDED,
                                 pyro_apogee_detected);
#if TR_RAW_NAV_P4
                // The navigation filter flies a GNSS-absent flight too, on
                // the IMU and the barometer; a reboot's restore once the
                // barometer gives its start height (rawRestoreSeedReady)
                if (rawRestoreSeedReady(now_ms, pressure_altitude_m))
                    rawShadowPublishSeed(ekf_imu.time_us, rocket_state == READY || rocket_state == PRELAUNCH);
#else
                // The navigation filter flies a GNSS-absent flight too, on
                // the IMU and the barometer
                if (!gnss_absent_flight || TR_RAW_GNSS_PRIMARY)
                    rawShadowPublishSeed(ekf_imu.time_us,
                                         rocket_state == READY || rocket_state == PRELAUNCH);
#endif
                }
#endif
                // #1418: once the landing detector has called it, the rocket
                // is a measurement of zero velocity.  Soft and rate-limited
                // inside the filter; on a no-fix landing it is the only
                // velocity evidence there is, and without it the logged
                // landing point walked 21 m in the two seconds after the flag.
                ekf.landedZeroVelocityUpdate(kinematics.alt_landed_flag || rocket_state == LANDED,
                                             ekf_imu.time_us);

                // #1580: say when the filter goes GNSS-led under a canopy (it
                // detects that itself, past apogee) and when a new nose-first
                // flight ends it.
                {
                    static bool canopy_logged = false;
                    const bool canopy = ekf.underCanopy();
                    if (canopy != canopy_logged)
                    {
                        canopy_logged = canopy;
                        ESP_LOGI(TAG, "[EKF] canopy mode %s at T+%.2f s (#1580)",
                                 canopy ? "on: velocity and position follow GNSS and baro"
                                        : "off: IMU-led again",
                                 (double)((float)(now_ms - launch_time_millis) * 1e-3f));
                    }
                }

                // #1190: say so when the shock gate trips — at most once a
                // second.  On the pad that is the rocket being knocked; in
                // flight it is the 2026-08-29 nose burst (gyro to 4492 dps),
                // which put 38° into the pitch for the rest of the flight
                // before the gate existed.
                {
                    static uint32_t shock_trips_logged = 0;
                    static uint32_t shock_log_ms       = 0;
                    const uint32_t trips = ekf.shockGateTrips();
                    if (trips != shock_trips_logged &&
                        (shock_log_ms == 0 || (now_ms - shock_log_ms) >= 1000U))
                    {
                        shock_trips_logged = trips;
                        shock_log_ms       = now_ms;
                        ESP_LOGW(TAG, "[EKF] shock gate: %lu trips, attitude held %lu ticks "
                                      "(window: gyro rail=%d accel rail=%d, |a|=%.1f g) (#1190)",
                                 (unsigned long)trips,
                                 (unsigned long)ekf.shockGateHoldTicks(),
                                 ekf_imu.gyro_railed ? 1 : 0,
                                 ekf_imu.accel_railed ? 1 : 0,
                                 (double)(accel_norm / 9.80665f));
                    }
                }

                TR_LP_LAP(EKF_ZUPT);

                // Barometer measurement update.  Freshness is tracked by
                // BaroGatePolicy against the sample's own timestamp, NOT the
                // loop-lifetime bmp_new_for_kf flag: that flag is cleared at
                // the end of every loop iteration, so a sample read on an
                // EKF-off iteration (EKF_DECIMATION) was wiped before any EKF
                // tick saw it — the 487 Hz BMP ODR beating against the
                // 479.5 Hz EKF rate starved the EKF of baro in ~66 ms bursts
                // for ~half of every flight (#450).
                if (have_bmp_si)
                {
                    // mach_locked_out is file-scope (used by apogee voting)

                    // --- Transonic lockout (hysteresis) ---
                    bool baro_locked = false;
                    if (config::BARO_MACH_LOCKOUT_ON > 0.0f)
                    {
                        float vel_ned_baro[3];
                        ekf.getVelEst(vel_ned_baro);
                        const float spd = sqrtf(vel_ned_baro[0] * vel_ned_baro[0] +
                                                vel_ned_baro[1] * vel_ned_baro[1] +
                                                vel_ned_baro[2] * vel_ned_baro[2]);
#if TR_RAW_NAV_P4
                        // The speed is the raw filter's, which fuses the GPS
                        // voter's receiver: a filter that has not run has none
                        // (a restore over the lockout's speed is locked from
                        // its snapshot until the filter runs), it is begun
                        // only under thrust, so a filter falsely fast near
                        // apogee cannot silence the barometer and the raw vote
                        // guard, and only a healthy filter's speed holds it
                        // past a second (raw_nav_policy.h)
                        RAW_NAV_WHEN(RAW_ON)
                        {
                        const bool raw_healthy = ekf.isHealthy();
                        if (raw_healthy || !ekf.hasRun()) raw_nav_healthy_ms = now_ms;
                        RawNavPolicy::MachInputs mach_in;
                        mach_in.filter_has_run    = ekf.hasRun();
                        mach_in.filter_healthy    = raw_healthy;
                        mach_in.unhealthy_ms      = (uint32_t)(now_ms - raw_nav_healthy_ms);
                        mach_in.speed_mps         = spd;
                        mach_in.in_flight         = (rocket_state == INFLIGHT);
                        mach_in.burnout           = burnout_detected;
                        mach_in.since_burnout_ms  = burnout_detected ? (uint32_t)(now_ms - burnout_time_ms) : 0u;
                        mach_in.restored_at_speed = raw_restore_at_speed;
                        mach_in.since_restore_ms  = (uint32_t)(now_ms - raw_restore_ms);
                        RawNavPolicy::MachConfig mach_cfg;
                        mach_cfg.on_mps  = config::BARO_MACH_LOCKOUT_ON;
                        mach_cfg.off_mps = config::BARO_MACH_LOCKOUT_OFF;
                        const bool mach_was = mach_locked_out;
                        mach_locked_out = RawNavPolicy::machLockout(mach_locked_out, mach_in, mach_cfg);
                        if (mach_locked_out != mach_was)
                            ESP_LOGW(TAG, "[BARO] transonic lockout %s at T+%.2f s (the raw filter's %.0f m/s%s)",
                                     mach_locked_out ? "ON" : "off",
                                     (double)((float)(now_ms - launch_time_millis) * 1e-3f), (double)spd,
                                     !ekf.hasRun() ? ", not run yet" : (raw_healthy ? "" : ", not healthy"));
                        }
#if TR_RAW_NAV_AUTO
                        else
#endif
#endif
#if !TR_RAW_NAV_P4 || TR_RAW_NAV_AUTO
                        {
                        if (!mach_locked_out && spd > config::BARO_MACH_LOCKOUT_ON)
                            mach_locked_out = true;
                        else if (mach_locked_out && spd < config::BARO_MACH_LOCKOUT_OFF)
                            mach_locked_out = false;
                        }
#endif
                        baro_locked = mach_locked_out;
                    }

                    // GnssAscentGate: nor does the EKF fuse a barometer that
                    // cannot vouch for itself — outside 25-125 kPa (#257), or
                    // judged stuck on the climb (fresh, in range and flat while
                    // GNSS climbs: a sealed port).  While GNSS is held out that
                    // leaves the filter's altitude on the IMU, which is the
                    // reference the gate then judges GNSS against.
                    const bool baro_unfusable = !GnssAscentGate::baroFusable(
                        gnss_admit_state, baroPressureInRange(bmp_latest_si.pressure));

                    static BaroGatePolicy baro_gate;
                    const BaroGatePolicy::Decision gate =
                        baro_gate.evaluate(bmp_latest_si.time_us,
                                           pressure_altitude_m,
                                           baro_locked || baro_unfusable,
                                           config::BARO_SPIKE_THRESH_M,
                                           config::BARO_SPIKE_RATE_MPS,
                                           config::BARO_FUSE_MIN_INTERVAL_US);

                    if (gate.accept)
                    {
                        EkfBaroData ekf_baro = {};
                        ekf_baro.time_us = bmp_latest_si.time_us;
                        // pressure_altitude_m is height above the launch pad
                        // (~0 at the pad), but the EKF altitude state is
                        // absolute MSL (init + fused from GNSS hMSL). Re-reference
                        // baro into the GNSS frame by adding the launch-site
                        // elevation, otherwise the baro innovation carries a
                        // constant bias ≈ -(launch elevation) that the 15-state
                        // filter leaks into altitude / accel_bias_z — the
                        // stationary altitude drift in #44. (ref_alt_m is the
                        // frozen running-average pad hMSL; ~0 until the first
                        // GNSS fix, by which point the EKF isn't yet running
                        // baro updates.)
                        ekf_baro.altitude_m = (double)pressure_altitude_m + ref_alt_m;
                        ekf.baroMeasUpdate(ekf_baro);
#if TR_RAW_GNSS_SHADOW
                        // #1600: the raw-GNSS shadow fuses the same sample
                        // (its own pad offset: RawGnssShadow.h)
                        RAW_NAV_WHEN(RAW_ON)
                        raw_shadow_link.baro.push(
                            gnss_raw::ShadowBaro{bmp_latest_si.time_us, (float)pressure_altitude_m});
#endif
                    }
                    else if (gate.spike)
                    {
                        ESP_LOGW(TAG, "[BARO] Spike rejected: delta=%.1f m rate=%.0f m/s "
                                 "(thresh=%.1f m @ >%.0f m/s)",
                                 (double)gate.delta_m, (double)gate.apparent_rate_mps,
                                 (double)config::BARO_SPIKE_THRESH_M,
                                 (double)config::BARO_SPIKE_RATE_MPS);
                    }
                }

                TR_LP_LAP(EKF_BARO);
                const uint32_t ekf_us = time_us() - ekf_t0;
                lt_ekf_total_us += ekf_us;
                lt_ekf_count++;
                ekf_tick_counter++;
                if (ekf_us > lt_ekf_max_us) lt_ekf_max_us = ekf_us;
            }

            // #1190: the pending shock-gate verdicts described the samples up
            // to this EKF tick and were offered to it; collect afresh for the
            // next one.  (Cleared whether or not the filter was initialised, so
            // a knock during setup cannot hold the first update after init.)
            if (run_ekf_this_tick)
            {
                ism6_gyro_rail_pending  = false;
                ism6_accel_rail_pending = false;
            }

            // ── Extract EKF outputs (only after init) ──
            if (ekf_initialized) {
                ekf.getOrientEst(imu_rpy);   // [roll, pitch, yaw] rad, NED convention

                // Convert EKF NED velocity to ENU for downstream consumers
                float vel_ned[3];
                ekf.getVelEst(vel_ned);
                imu_vel[0] = vel_ned[1];   // NED East  → ENU East
                imu_vel[1] = vel_ned[0];   // NED North → ENU North
                imu_vel[2] = -vel_ned[2];  // NED Down  → ENU Up

                // Convert EKF LLA position to local ENU relative to launch site
                double pos_lla[3];
                ekf.getPosEst(pos_lla);
                static constexpr double R_EARTH = 6378137.0;
                double dlat = pos_lla[0] - ref_lat_rad;
                double dlon = pos_lla[1] - ref_lon_rad;
                double dalt = pos_lla[2] - ref_alt_m;
                double cos_lat = cos(ref_lat_rad);
                imu_pos[0] = (float)(dlon * (R_EARTH + ref_alt_m) * cos_lat); // East
                imu_pos[1] = (float)(dlat * (R_EARTH + ref_alt_m));            // North
                imu_pos[2] = (float)dalt;                                       // Up
            }
            TR_LP_LAP(EKF_EXTRACT);
        }

        if (have_gnss_si && (gnss_latest_si.fix_mode >= 3U))
        {
            if (!gnss_started)
            {
                gnss_started = true;
                valid_gnss_start_millis = now_ms;
            }
        }

        // ==========================================================================
        // SECTION: I2C status poll to the Out Computer
        // ==========================================================================
        // Skip the status query during INFLIGHT — no app commands are
        // processed mid-flight.  I2C is now command-only (telemetry uses I2S)
        // Mutex protects the I2C bus from the sender task.
        //
        // #393 exception: keep polling during a SIM flight so SIM_STOP can be
        // delivered mid-flight (a sim is a test, never a real flight — the
        // isSimActive() guard means real INFLIGHT still skips the poll).
        // Without this the sim runs the whole trajectory before the stop is
        // even seen.
        //
        // Pipelined protocol: READ first (response from previous query),
        // then SEND the next query.  This gives the OutComputer a full
        // 250 ms poll interval to process each query and pre-load its
        // response into the slave TX FIFO, avoiding the race where the
        // OC hasn't called i2c_slave_transmit() yet.
        // #402: after sending I2C_TX_RESYNC we suspend ALL bus traffic for a
        // grace window so the OC can reset its slave device with zero risk of
        // racing an in-flight transaction (the #279 constraint).
        static uint32_t i2c_resync_grace_until_ms = 0;
        static bool     i2c_resync_active = false;
        // #1176 step 6: a restored flight must also poll, or the operator's
        // override can never reach it — this poll is the ONLY OC->FC command
        // channel (the FC is the I2C master, the OC the slave).
        //
        // The extra term is self-closing and cannot affect a normal flight:
        // recovery_gate_active is set only in the restore block and cleared in
        // enterInflight, and the term stops the moment the interlock leaves
        // Locked. Measured across the flight corpus, that window is 1.0-11.0 s
        // on a healthy restored flight (median 3.2 s) — and on a flight whose
        // barometer is dead it can last the whole descent, which is the case
        // to keep in mind when reading the 50 ms masterRead timeout below.
        const bool recovery_poll_window =
            recovery_gate_active &&
            recovery_arm_state.verdict == RecoveryArmGate::Verdict::Locked;
        // #1112: the command dispatch below runs only on a pass that polled —
        // it is the tail of this poll transaction, not a free-running block.
        bool oc_polled = false;
        // #1120 item 1: set when this pass sent an I2C_TX_RESYNC, so the rest
        // of the pass puts nothing else on a bus the OC is tearing down.
        bool resync_just_sent = false;
        if ((rocket_state != INFLIGHT || sensor_collector.isSimActive() ||
             recovery_poll_window)
            && (now_ms - out_ready_request_time_ms) > 250U
            && (int32_t)(now_ms - i2c_resync_grace_until_ms) >= 0)
        {
            out_ready_request_time_ms = now_ms;
            oc_polled = true;

            xSemaphoreTake(i2c_bus_mutex, portMAX_DELAY);

            // ── Step 1: READ the response queued by the *previous* query ──
            static bool query_pending = false;  // true after first query sent
            bool query_ok = false;
            cfg_read_cache_len = 0;

            if (query_pending)
            {
                const uint32_t gor_start = time_us();
                uint8_t combined_buf[COMBINED_READ_SIZE] = {};
                // 50 ms timeout (was 10) — an aborted read permanently desyncs
                // the OC's slave TX ring (#399 residual hazard; hit on the
                // bench at LANDED when the OC's finalize churn delayed the
                // serve past 10 ms).  Completing late beats aborting; normal
                // serves take ~2.5 ms, and real-flight INFLIGHT never polls,
                // so the worst case is a rare bounded stall in ground states.
                esp_err_t read_err = i2c_interface.masterRead(
                    combined_buf, COMBINED_READ_SIZE, 50);

                if (read_err == ESP_OK)
                {
                    uint8_t resp_type = 0;
                    uint8_t resp_payload[OUT_STATUS_PAYLOAD_BYTES] = {};
                    size_t  resp_payload_len = 0;
                    if (TR_I2C_Interface::unpackMessage(
                            combined_buf, OUT_STATUS_FRAME_BYTES,
                            resp_type, resp_payload, sizeof(resp_payload),
                            resp_payload_len, true)
                        && resp_type == OUT_STATUS_RESPONSE
                        && resp_payload_len >= 1)
                    {
                        query_ok = true;
                        if (resp_payload[0] != 0)
                        {
                            out_ready = true;
                            out_ready_last_ms = now_ms;   // #1137 item 9
                            // #848: the OC is provably alive — an orphaned
                            // power hold kept for a dead OC hands the rail
                            // back now (never during a flight).
                            if (pwr_hold_orphan_keep && rocket_state != INFLIGHT)
                            {
                                pwr_hold_orphan_keep = false;
                                pwrHoldRelease("OC answered after orphan keep");
                            }
                        }
                        // #1188: latched here too, so a boot whose initial
                        // query the OC missed still gets its cue.
                        if (resp_payload[0] & OUT_STATUS_TOKEN_POWERED_BIT) noteOcSelfPowered();
                        noteOcCamBits(resp_payload[0], now_ms);   // CENJARS 11-01
                        // Reflect the OC's reported pending command every poll,
                        // INCLUDING 0 (idle).  The OC repeats each command for
                        // CMD_REPEAT_LIMIT polls then reports 0; holding the value
                        // across the poll interval lets last_processed_cmd dedup the
                        // repeats to a single execution, and seeing 0 afterwards
                        // resets the dedup so the same command can be issued again.
                        if (resp_payload_len >= 2)
                        {
                            out_pending_command = resp_payload[1];
                            // #1137 item 4: absent on an older OC, which leaves
                            // this 0 and takes the legacy id-only dedup path.
                            out_pending_epoch =
                                (resp_payload_len >= 3) ? resp_payload[2] : 0U;
                            oc_cmd_gate.observe(resp_payload[1]);   // #1105
                        }
                        memcpy(cfg_read_cache,
                               combined_buf + OUT_STATUS_FRAME_BYTES,
                               COMBINED_READ_SIZE - OUT_STATUS_FRAME_BYTES);
                        cfg_read_cache_len =
                            COMBINED_READ_SIZE - OUT_STATUS_FRAME_BYTES;
                    }
                }

                const uint32_t gor_us = time_us() - gor_start;
                if (gor_us > i2c_gor_max_us) { i2c_gor_max_us = gor_us; }
                if (query_ok) { i2c_query_ok++; } else { i2c_query_fail++; }

                // #399: a run of consecutive unpack failures with the transfer
                // completing (bytes clocked, framing garbage) is the signature
                // of OC slave TX-ring desync — every read misaligned.
                // #402: recover in-band.  Master WRITES still work during a
                // desync, so send I2C_TX_RESYNC (the OC resets its slave
                // device) and suspend ALL polling for a grace window so the
                // reset can't race a transaction.  Re-attempt every 8 further
                // failures until the channel recovers.
                static uint32_t consec_read_fails = 0;
                if (query_ok) {
                    if (i2c_resync_active) {
                        i2c_resync_active = false;
                        ESP_LOGW(TAG, "[I2C] channel RECOVERED after RESYNC (#402)");
                    }
                    consec_read_fails = 0;
                } else {
                    consec_read_fails++;
                    ESP_LOGW(TAG, "[I2C] read FAIL cmd=0x%02X dur=%lu us",
                                  (unsigned)out_pending_command,
                                  (unsigned long)gor_us);
                    if (consec_read_fails == 8) {
                        ESP_LOGE(TAG, "[I2C] 8 consecutive read failures — OC slave "
                                      "TX-ring desync (aborted read left residue, "
                                      "#402). Sending RESYNC + suspending polls.");
                    }
                    if (consec_read_fails >= 8 && (consec_read_fails % 8) == 0) {
                        (void)i2c_interface.sendMessage(I2C_TX_RESYNC, nullptr, 0, 10);
                        i2c_resync_grace_until_ms = now_ms + config::I2C_RESYNC_GRACE_MS;
                        i2c_resync_active = true;
                        query_pending = false;  // pipeline state is stale after the quiet window
                        // #1120 item 1: and this iteration must send nothing
                        // more.  i2c_resync_grace_until_ms only gates the
                        // NEXT pass's entry condition, so the RESYNC used to
                        // be followed immediately by the 50-byte
                        // OUT_STATUS_QUERY (and, every ~8 polls, FC_IDENTITY)
                        // on the very bus the OC is about to tear down and
                        // re-create.  resetSlaveTx()'s own contract says the
                        // caller "guarantees bus idle ... a reset racing an
                        // in-flight read destroys that read" — so the grace
                        // window opened with the exact traffic it exists to
                        // prevent.
                        resync_just_sent = true;
                        ESP_LOGW(TAG, "[I2C] RESYNC sent — bus quiet for %u ms",
                                      (unsigned)config::I2C_RESYNC_GRACE_MS);
                    }
                }
            }

            // ── Step 2: SEND the next query ──
            // OC will process this and pre-load its response before the
            // next poll iteration reads it.
            //
            // #1120 item 1: skipped entirely on the pass that just sent a
            // RESYNC — the quiet window starts now, not on the next entry.
            if (!resync_just_sent)
            {
                esp_err_t send_err = i2c_interface.sendMessage(
                    OUT_STATUS_QUERY,
                    reinterpret_cast<const uint8_t*>(&out_status_query_data),
                    sizeof(out_status_query_data),
                    10);
                if (send_err == ESP_OK) { query_pending = true; }
            }

            // Push the FC firmware version to the OC every ~8 polls (~2 s) so it
            // can relay it to the app (config "fc_identity"); the app uses it to
            // tell a real FC-OTA update from a rollback. Static string, separate
            // message type so it bypasses the OC's timestamp dedup. Skipped while
            // an image is streaming in (the version can't change mid-OTA and the
            // OC already has it — keep the OTA control bus quiet). #8 Phase 4.
            //
            // Also skipped during a SIM: the #393 exception keeps this poll block
            // running through a sim's INFLIGHT (for SIM_STOP), so this extra I2C
            // transaction would fire every ~8 polls (2.008 s = 8 × the ~251 ms
            // polled interval). loop_fc() is single-threaded, so that transaction
            // stalls the loop long enough (>5 ms) to punch a gap into the
            // synthetic sensor stream — which, unlike the real path, is re-stamped
            // with micros() at drain time, so a loop stall shows up as a timestamp
            // gap across ISM6/BMP/NonSensor together. The version can't change on a
            // bench sim and the OC already cached it from the pre-sim READY/
            // PRELAUNCH pushes, so there is nothing to relay mid-sim.
            if (!fc_ota_data_mode && !sensor_collector.isSimActive() &&
                !resync_just_sent)   // #1120 item 1: silence means silence
            {
                static uint32_t fc_id_throttle = 1000;  // fire on first poll, then ~2 s
                if (++fc_id_throttle >= 8)
                {
                    fc_id_throttle = 0;
                    const esp_app_desc_t* d = esp_app_get_description();
                    const char* v = (d && d->version[0]) ? d->version : "unknown";
                    // #773 step 2: the version string says what this IMAGE was
                    // built for, which is circular — a wrongly flashed board
                    // reports the wrong board forever. Append the revision the
                    // BOARD itself was provisioned with, so the two can be
                    // compared. Rides this same variable-length message: an OC
                    // that predates it reads up to the NUL and never notices.
                    // Then the GNSS receiver the FC found, for the pad, and for
                    // the OC's IMU limit (imuRateMaxForGnss); an OC that
                    // predates that field reads up to the revision's NUL.
                    char id_payload[64];
                    const size_t id_len = board_identity::encodePayload(
                        v, provisioned_board_rev, id_payload, sizeof(id_payload),
                        gnssTypeName(sensor_collector_hw.gnssType()));
                    (void)i2c_interface.sendMessage(
                        FC_IDENTITY, reinterpret_cast<const uint8_t*>(id_payload),
                        id_len, 10);
                }
            }

            // NOTE: mutex is held through command processing below, so
            // readConfigFrame() I2C reads have an idle bus.  Released after
            // the command dispatch block.
        }
        TR_LP_LAP(I2C_POLL);

        // ==========================================================================
        // SECTION: Command dispatch from the Out Computer
        // ==========================================================================
        // Dedup: OutComputer repeats each command for several polls
        // (CMD_REPEAT_LIMIT) for I2C reliability.  Process only the first
        // delivery.  out_pending_command mirrors the OC's reported command (set
        // every poll above, including 0), so it stays non-zero for the whole
        // repeat window — we must NOT clear it at dispatch, or the reset would
        // fire between polls and every repeat would re-execute.  The dedup key
        // (oc_cmd_dedup.last_processed_cmd) resets only when the OC actually
        // reports 0 (repeat window done), freeing the same command to be issued
        // again later.
        //
        // #1112: the whole block runs only on a pass that polled (oc_polled).
        // The mirror is written only by the poll, so between polls nothing here
        // can change — and a config handler's "retry on next poll" (which
        // clears the key) used to re-fire on the very next ~1 ms pass against
        // the same stale bytes, ~38 ms of readConfigFrame() per pass, until the
        // OC cleared the command — or forever, once the poll had stopped (real
        // INFLIGHT, the #402 quiet window).  See oc_cmd_dedup.h.
        if (oc_cmd_dedup.take(oc_polled, out_pending_command,
                              out_pending_epoch) != 0U)
        {
            ESP_LOGI(TAG, "[I2C RX] pending_command=0x%02X", (unsigned)out_pending_command);
            if (!oc_cmd_gate.admits(out_pending_command))
            {
                // #1105: this one-shot was already being served when this boot
                // started — the OC's repeat window froze across an FC reset, or
                // it was tapped while the FC was still booting. Either way it
                // was issued to a session that no longer exists: consumed into
                // the dedup key above, never executed. The OC clears the slot
                // after its remaining repeats and serves an idle poll, after
                // which a FRESH command of the same id is admitted as normal.
                ESP_LOGW(TAG, "[I2C RX] one-shot cmd 0x%02X REFUSED: it was already being "
                              "served when this boot started (previous FC session) — "
                              "not replayed (#1105)",
                         (unsigned)out_pending_command);
            }
            else if (out_pending_command == CAMERA_START)
            {
                cameraStart(now_ms);
            }
            else if (out_pending_command == CAMERA_STOP)
            {
                cameraStop(now_ms);
            }
            else if (out_pending_command == SERVO_CONFIG_PENDING)
            {
                delay_ms(1);  // let slave TX FIFO settle
                uint8_t cfg_payload[sizeof(ServoConfigData)];
                size_t  cfg_len = 0;
                if (readConfigFrame(SERVO_CONFIG_MSG, sizeof(ServoConfigData),
                                    cfg_payload, sizeof(cfg_payload), cfg_len)
                    && cfg_len >= sizeof(ServoConfigData))
                {
                    ServoConfigData cfg;
                    memcpy(&cfg, cfg_payload, sizeof(cfg));
                    ESP_LOGI(TAG, "[SERVO CFG] bias=[%d,%d,%d,%d] hz=%d min=%d max=%d fin=[%.1f,%.1f]",
                                  cfg.bias_us[0], cfg.bias_us[1],
                                  cfg.bias_us[2], cfg.bias_us[3],
                                  cfg.hz, cfg.min_us, cfg.max_us,
                                  cfg.fin_min_deg, cfg.fin_max_deg);

                    for (int i = 0; i < 4; ++i)
                    {
                        servo_control.setBias(i, cfg.bias_us[i]);
                    }
                    // #1137 item 2: decided ONCE, and used for both the apply
                    // and the persist below.  Previously the apply was skipped
                    // for a degenerate pair but NVS was written regardless, so
                    // the value the FC had just refused was the one it restored
                    // at the next boot — and that restore had no guard at all.
                    const bool fin_cal_ok = TR_ServoControl::finCalibrationValid(
                        cfg.fin_min_deg, cfg.fin_max_deg);
                    if (!fin_cal_ok)
                    {
                        ESP_LOGE(TAG, "[SERVO CFG] fin travel REJECTED: min=%.2f "
                                      "max=%.2f (span must be finite and >= %.1f "
                                      "deg). Not applied, not saved — the "
                                      "previous calibration stands.",
                                 (double)cfg.fin_min_deg, (double)cfg.fin_max_deg,
                                 (double)TR_ServoControl::kMinFinSpanDeg);
                    }
                    // #1141 item 3: decided once, and shared with the persist
                    // below — the same shape as fin_cal_ok above.  hz == 0
                    // silently relaxes every fin (the duty product goes to 0,
                    // which is what idle() does) and a negative hz wraps it to
                    // an arbitrary value; both used to be applied and saved.
                    const bool servo_timing_ok = TR_ServoControl::servoTimingValid(
                        cfg.hz, cfg.min_us, cfg.max_us);
                    if (!servo_timing_ok)
                    {
                        ESP_LOGE(TAG, "[SERVO CFG] timing REJECTED: hz=%d min=%d "
                                      "max=%d. Not applied, not saved — the "
                                      "previous timing stands.",
                                 cfg.hz, cfg.min_us, cfg.max_us);
                    }
                    if (rocket_state != INFLIGHT)
                    {
                        if (servo_timing_ok)
                            servo_control.setServoTiming(cfg.hz, cfg.min_us, cfg.max_us);
                        // #267: apply fin-angle calibration (the setter itself
                        // refuses a degenerate span; fin_cal_ok is the same
                        // predicate, asked early so the persist can share it).
                        if (fin_cal_ok)
                            servo_control.setFinCalibration(cfg.fin_min_deg, cfg.fin_max_deg);
                    }
                    else
                    {
                        ESP_LOGW(TAG, "[SERVO CFG] Hz/min/max/fin deferred (INFLIGHT)");
                    }

                    // #345 follow-up: make trim live on the pad.  Drive the
                    // servos to the freshly-trimmed centre and arm the wake
                    // window so READY/PRELAUNCH stop relaxing them for a few
                    // seconds — otherwise setBias just updates offsets and the
                    // next idle() strips the pulse train, so the operator never
                    // sees the fin move.  Skipped while a test/replay owns the
                    // servos (they suppress idle already and drive their own
                    // angles) and while INFLIGHT (in flight only the eject
                    // relaxes them, and cuts their rail, #1768).
                    if (servo_enabled && rocket_state != INFLIGHT &&
                        !servo_test_active && !ground_test_active && !servo_replay_active)
                    {
                        // Drive to the commanded neutral (0deg incl. the new trim,
                        // via the fin calibration) — the same path the boot-settle
                        // and flight neutral use — so the preview shows the tab
                        // exactly where a 0-command holds it, not the raw pulse
                        // midpoint (which differs under an asymmetric fin cal).
                        // #407: approach it anti-backlash (overshoot then settle)
                        // so the preview is repeatable even on a slightly worn
                        // servo; serviceNeutralSettle() completes it over the next
                        // ticks, inside the wake window armed just below.
                        servo_control.beginNeutralSettle(now_ms);
                        servo_pad_wake_until_ms = now_ms + config::SERVO_PAD_TRIM_WAKE_MS;
                    }

                    prefs.begin("servo", false);
                    prefs.putShort("b1", cfg.bias_us[0]);
                    prefs.putShort("b2", cfg.bias_us[1]);
                    prefs.putShort("b3", cfg.bias_us[2]);
                    prefs.putShort("b4", cfg.bias_us[3]);
                    // #1141 item 3: never persist a timing the servo layer
                    // refused — otherwise the next boot restores it unguarded,
                    // exactly the shape #1137 item 2 closed for fin travel.
                    if (servo_timing_ok)
                    {
                        prefs.putShort("hz", cfg.hz);
                        prefs.putShort("min", cfg.min_us);
                        prefs.putShort("max", cfg.max_us);
                    }
                    // #1137 item 2: never persist a pair the FC just refused.
                    // The INFLIGHT-deferred case still writes, deliberately —
                    // deferring the live apply while letting a VALID config
                    // take effect at the next boot is the existing contract;
                    // what was wrong was persisting an INVALID one.
                    if (fin_cal_ok)
                    {
                        prefs.putFloat("fmin", cfg.fin_min_deg);
                        prefs.putFloat("fmax", cfg.fin_max_deg);
                    }
                    config_report_dirty = true; log_next_report_send = true;   // #915: biases 2-4 + fin travel
                    prefs.end();
                    ESP_LOGI(TAG, "[SERVO CFG] Saved to NVS");
                }
                else
                {
                    cfgRetryOnNextPoll("SERVO CFG");   // #1112
                }
            }
            else if (out_pending_command == PID_CONFIG_PENDING)
            {
                delay_ms(1);
                uint8_t cfg_payload[20];
                size_t  cfg_len = 0;
                if (readConfigFrame(PID_CONFIG_MSG, sizeof(PIDConfigData),
                                    cfg_payload, sizeof(cfg_payload), cfg_len)
                    && cfg_len >= sizeof(PIDConfigData))
                {
                    PIDConfigData cfg;
                    memcpy(&cfg, cfg_payload, sizeof(cfg));
                    ESP_LOGI(TAG, "[PID CFG] kp=%.4f ki=%.4f kd=%.4f min=%.1f max=%.1f",
                                  (double)cfg.kp, (double)cfg.ki, (double)cfg.kd,
                                  (double)cfg.min_cmd, (double)cfg.max_cmd);

                    applyRollPidGains(cfg.kp, cfg.ki, cfg.kd, cfg.min_cmd, cfg.max_cmd);  // #268

                    prefs.begin("servo", false);
                    prefs.putFloat("kp", cfg.kp);
                    prefs.putFloat("ki", cfg.ki);
                    prefs.putFloat("kd", cfg.kd);
                    prefs.putFloat("mincmd", cfg.min_cmd);
                    prefs.putFloat("maxcmd", cfg.max_cmd);
                    prefs.end();
                    ESP_LOGI(TAG, "[PID CFG] Saved to NVS");
                }
                else
                {
                    cfgRetryOnNextPoll("PID CFG");   // #1112
                }
            }
            else if (out_pending_command == SERVO_CTRL_ENABLE)
            {
                if (!servoPinsValid())
                {
                    // Same rule as setup_fc's else-branch: no servo pins, no
                    // servo control. begin() never ran on this board, so
                    // TR_ServoControl writes nothing, and a true servo_enabled
                    // would run a control law that moves nothing while the
                    // flight log records servo control as on. Not saved to NVS
                    // either — boot forces the flag off here whatever NVS says.
                    ESP_LOGW(TAG, "Servo control ENABLE ignored: no servo pins on this board");
                }
                else
                {
                    if (!servo_enabled)
                    {
                        servo_control.setSetpoint(config::ROLL_RATE_SET_POINT);
                    }
                    servo_enabled = true;
                    prefs.begin("rocket", false);
                    prefs.putBool("servo_en", true);
                    prefs.end();
                    ESP_LOGI(TAG, "Servo control ENABLED (saved to NVS)");
                }
            }
            else if (out_pending_command == SERVO_CTRL_DISABLE)
            {
                servo_enabled = false;
                // #1770: the boot sweep is serviced only with servo control on,
                // so a disable mid-sweep left it running forever -- and the
                // pad, which now relaxes servo-off fins, never relaxes while it
                // runs.  Then stow, driven through the wake window before that
                // relax, so the fins reach neutral first.
                servo_control.cancelWiggle();
                servo_control.stowControl();
                servo_pad_wake_until_ms = now_ms + config::SERVO_PAD_TRIM_WAKE_MS;
                prefs.begin("rocket", false);
                prefs.putBool("servo_en", false);
                prefs.end();
                ESP_LOGI(TAG, "Servo control DISABLED (saved to NVS)");
            }
            else if (out_pending_command == SIM_CONFIG_PENDING)
            {
                delay_ms(5);  // let slave TX FIFO settle
                uint8_t cfg_payload[16];
                size_t  cfg_len = 0;
                if (readConfigFrame(SIM_CONFIG_MSG, sizeof(SimConfigData),
                                    cfg_payload, sizeof(cfg_payload), cfg_len)
                    && cfg_len >= sizeof(SimConfigData))
                {
                    SimConfigData cfg;
                    memcpy(&cfg, cfg_payload, sizeof(cfg));
                    sensor_collector.configureSim(cfg);
                }
                else
                {
                    cfgRetryOnNextPoll("SIM CFG");   // #1112
                }
            }
            else if (out_pending_command == SIM_START_CMD &&
                     sim_flight::startRefused(isCommandLockoutState(rocket_state)))
            {
                // #1153 item 3: the one test-class command that had no state
                // gate.  INFLIGHT here can only be a sim's own flight (#393),
                // so this is a second Start under a running run — Stop first;
                // the Stop is the reset.  In MAG_CALIBRATION the Start edge
                // used to reset the flight state to READY without ending the
                // session, leaving the chip's OFFSET registers at the zero
                // MAG_CAL_START programmed for the rest of the boot (see
                // resetFlightStateForSim, which now also ends the session on
                // the paths that can still reach it).  sim_flight_policy.h
                // pins the rule.
                ESP_LOGW(TAG, "[SIM] Start refused: state=%u (no sim start while "
                              "INFLIGHT or in MAG_CALIBRATION — stop the running "
                              "sim or end the calibration first) (#1153)",
                         (unsigned)rocket_state);
            }
            else if (out_pending_command == SIM_START_CMD)
            {
                // #1154 item 12: there used to be a speculative
                // readConfigFrame(SIM_CONFIG_MSG) here, to recover a config the
                // start command "may have overwritten". That premise died with
                // #366: the OC's single pending slot became a queue, SIM_CONFIG
                // is enqueued WITH its payload, and every host stages SIM_START
                // bare — so the read could never succeed, and it cost three
                // doomed attempts, ~36 ms of delay_ms() inside the top-priority
                // flight task, and two unsolicited 96-byte master reads on every
                // sim start. A lost config is handled by the defaults below.
                if (!sensor_collector.isSimConfigured()) {
                    // Config cmd was lost (e.g. LoRa relay) — use sensible defaults
                    SimConfigData defaults = {};
                    defaults.mass_kg          = 0.5f;   // 500g
                    defaults.thrust_n         = 20.0f;
                    defaults.burn_time_s      = 2.0f;
                    defaults.descent_rate_mps = 5.0f;
                    sensor_collector.configureSim(defaults);
                    ESP_LOGW(TAG, "[SIM] No config received, using defaults");
                }
                // #508: carry the sim's pad frame onto the board's ACTUAL resting
                // attitude before the first synthetic sample. Without this, a
                // bench board lying flat makes rocket-frame gravity jump ~90° the
                // instant sim data replaces real data; the EKF (accel/mag updates
                // still live on the pad) can only explain that step by blaming the
                // gyro bias, which slams to ~-190 dps and is then frozen in at
                // launch — wrecking attitude for the whole flight.
                if (pad_up_rocket_valid)
                {
                    const float mag_rocket[3] = {
                        (float)iis2mdc_latest_si.mag_x_uT,
                        (float)iis2mdc_latest_si.mag_y_uT,
                        (float)iis2mdc_latest_si.mag_z_uT };
                    sensor_collector.configureSimPadAlignment(
                        pad_up_rocket, have_iis2mdc_si ? mag_rocket : nullptr);
                }
                else
                {
                    ESP_LOGW(TAG, "[SIM] no pad orientation estimate yet — starting "
                                  "UNALIGNED; expect a gyro-bias excursion if the "
                                  "board isn't nose-up (#508)");
                }

                sensor_collector.startSim(ground_pressure_pa);
                ESP_LOGI(TAG, "[SIM] Start cmd received, sim active=%s ground_p=%.0f",
                              sensor_collector.isSimActive() ? "YES" : "NO",
                              (double)ground_pressure_pa);
            }
            else if (out_pending_command == SIM_STOP_CMD)
            {
                // #393: an explicit Stop aborts the sim flight back to READY.
                // Reset here, the moment the command arrives, so a Stop never
                // waits on the edge handler — and so a naturally-completed sim
                // (falling edge with the FC in LANDED) is never mistaken for
                // one.  resetFlightStateForSim() re-syncs the edge detector, so
                // the stopSim() just above is not counted a second time there
                // (#1104).  Works whether the sim is still airborne (delivered
                // mid-flight via the #393 INFLIGHT-poll exception) or already
                // LANDED.
                //
                // #1113: but ONLY against a sim flight.  This reset clears the
                // #317 post-flight lockout — it is the one command that
                // deliberately re-arms — and this handler has no state gate
                // (LANDED still polls), so a Stop that reached a REAL flight's
                // terminal LANDED (a broadcast uplink meant for the bench
                // rocket, a cmd 7 queued mid-flight and delivered on the first
                // poll after touchdown, an app whose SIM MODE banner never
                // cleared) dropped the FC to READY with the deployment latches
                // cleared and a failed channel's e-match still live.  The
                // latch is what tells a flown-out sim (Stop must still work)
                // from a real landing (it must not): isSimActive() is false
                // for both.  sim_flight_policy.h pins the rule.
                if (sim_flight::stopApplies(sim_flight_latched,
                                            sensor_collector.isSimActive()))
                {
                    sensor_collector.stopSim();
                    resetFlightStateForSim("stop");
                    ESP_LOGI(TAG, "[SIM] Stop cmd received — flight state reset (#393)");
                }
                else
                {
                    ESP_LOGW(TAG, "[SIM] Stop ignored: no sim flight this run "
                                  "(state=%u post_flight_lockout=%d) (#1113)",
                             (unsigned)rocket_state, (int)post_flight_lockout);
                }
            }
            else if (out_pending_command == GROUND_TEST_START)
            {
                // #1137 item 5: post_flight_lockout added, mirroring
                // PYRO_FIRE_TEST. Both apps already gate this on on-pad state,
                // so this makes the firmware agree with the UI instead of
                // relying on the UI to be the gate.
                if (TestModeGatePolicy::testCommandRefused(
                        isCommandLockoutState(rocket_state), post_flight_lockout)) {
                    ESP_LOGW(TAG, "[GROUND TEST] Rejected — state=%u post_flight_lockout=%d "
                                  "(no test commands while INFLIGHT, in MAG_CALIBRATION, "
                                  "or after the flight has landed)",
                             (unsigned)rocket_state, post_flight_lockout ? 1 : 0);
                } else {
                    ground_test_active = true;
                    roll_rate_pid_standalone.reset();
                    // Loudly report the live mode so a mismatch with what the
                    // iOS app shows is obvious in the logs. Also report the
                    // roll-rate deadband so its effect on test behavior is
                    // obvious from the serial log.
                    ESP_LOGI(TAG, "[GROUND TEST] Started - mode=%s (guidance_enabled=%s) "
                                  "roll_rate_deadband=%.2f dps",
                                  guidance_enabled ? "ATTITUDE_HOLD+ROLL" : "ROLL_ONLY",
                                  guidance_enabled ? "true" : "false",
                                  (double)config::GROUND_TEST_ROLL_RATE_DEADBAND_DPS);
                }
            }
            else if (out_pending_command == GROUND_TEST_STOP)
            {
                ground_test_active = false;
                if (servo_enabled) servo_control.stowControl();
                roll_rate_pid_standalone.reset();
                last_external_roll_cmd_deg = 0.0f;
                ESP_LOGI(TAG, "[GROUND TEST] Stopped - servos stowed");
            }
            else if (out_pending_command == GYRO_CAL_CMD)
            {
                // The gyro/accel window alone (the older app's command 21);
                // see "Pad calibration" for startSensorCal and its gates.
                padCalNoteStart(startSensorCal());
            }
            else if (out_pending_command == PAD_CAL_PENDING)
            {
                // #1600 phase 5: the pad calibration -- the same window, the
                // ionosphere the app sent, and a fresh pad average.
                delay_ms(1);
                uint8_t cfg_payload[sizeof(PadCalConfigData)];
                size_t  cfg_len = 0;
                if (readConfigFrame(PAD_CAL_CONFIG_MSG, sizeof(PadCalConfigData),
                                    cfg_payload, sizeof(cfg_payload), cfg_len)
                    && cfg_len >= sizeof(PadCalConfigData))
                {
                    PadCalConfigData cfg;
                    memcpy(&cfg, cfg_payload, sizeof(cfg));
                    padCalStart(cfg);
                }
                else
                {
                    cfgRetryOnNextPoll("PAD CAL CFG");
                }
            }
            // Issue #96 — magnetometer hard-iron cal: start / abort / accept / retry.
            // Entry refused only from INFLIGHT (everything else is fair game).
            // The gate is wide because outdoor rockets enter PRELAUNCH quickly
            // from GPS lock; with #216 the MAG_CALIBRATION state now inhibits
            // launch detection, pyro arming, EKF init, servo PWM, and the BLE
            // test commands, so the cal session is safe on the pad even with
            // continuity-armed pyros.  See `case MAG_CALIBRATION:` below for
            // the full list of in-state inhibitions.  All transitions produce
            // one immediate status frame so the iOS UI updates without
            // waiting for the 5 Hz cadence.
            else if (out_pending_command == MAG_CAL_START)
            {
                // #1118: PRELAUNCH stays allowed on purpose — it is the
                // automatic outdoor ground state (4 sats + 3 s, no operator
                // action), so refusing it would refuse mag cal in the field
                // essentially always. Every exit path lands in READY, which is
                // the demotion #1118 asks for: the pad gates are re-run from
                // scratch afterwards. LANDED is refused because the
                // post-flight lockout re-asserts it on the next pass anyway,
                // leaving the state flipping back while mag_cal_session_active
                // stayed true.
                if (rocket_state == INFLIGHT || rocket_state == LANDED)
                {
                    ESP_LOGW(TAG, "[MAGCAL] start refused: state=%u (INFLIGHT and LANDED "
                                  "are not calibration states)", (unsigned)rocket_state);
                }
                else
                {
                    // Cache the currently-persisted offsets so a session-level
                    // abort (or verify-fail abort) can roll back to them.
                    // Default to zero if no prior cal is saved.
                    mag_cal_prior_cx = 0;
                    mag_cal_prior_cy = 0;
                    mag_cal_prior_cz = 0;
                    prefs.begin("mag_cal", true);  // read-only
                    if (prefs.isKey("ver")
                        && prefs.getUChar("ver", 0) == MAG_CAL_NVS_SCHEMA_VERSION
                        && prefs.getBool("done", false))
                    {
                        mag_cal_prior_cx = (int16_t)prefs.getShort("cx", 0);
                        mag_cal_prior_cy = (int16_t)prefs.getShort("cy", 0);
                        mag_cal_prior_cz = (int16_t)prefs.getShort("cz", 0);
                    }
                    prefs.end();

                    // Zero the chip's OFFSET regs so SAMPLING sees raw mag
                    // values.  Without this a recalibration fits the residual
                    // hard-iron (post-prior-offset), then overwrites the prior
                    // cal with that partial value and fails verification.
                    {
                        const bool ok = programMagOffset(0, 0, 0);
                        ESP_LOGI(TAG, "[MAGCAL] start: zeroed %s offset %s  "
                                      "prior=(%d,%d,%d)",
                                 magCalChipName(), ok ? "OK" : "FAIL",
                                 (int)mag_cal_prior_cx, (int)mag_cal_prior_cy,
                                 (int)mag_cal_prior_cz);
                    }

                    ESP_LOGI(TAG, "[MAGCAL] start: entering MAG_CALIBRATION (from state=%u)",
                             (unsigned)rocket_state);
                    // #1138 item 3: the test-mode chain runs AHEAD of the
                    // flight state machine, so a ground/servo test left active
                    // keeps calling setServoAngles() every pass and the
                    // MAG_CALIBRATION case never gets to hold the fins still.
                    // The gate is one-directional — GROUND_TEST_START refuses
                    // MAG_CALIBRATION via isCommandLockoutState, but
                    // MAG_CAL_START only refused INFLIGHT/LANDED — so the
                    // operator can enter cal from a live ground test and the
                    // stow below is overwritten on the very next tick, while
                    // the tumble is sampled against moving fins.  Force them
                    // off the same way the #363 failsafe does.  #1770: and stow
                    // by its rule, with servo control off too when a servo
                    // test or replay was driving the fins -- the session's exit
                    // to READY relaxes them, so they must reach neutral first.
                    const bool mag_cal_stow = ServoPadPolicy::stowOnCancel(
                        servo_enabled, servo_test_active, servo_replay_active);
                    ground_test_active  = false;
                    servo_test_active   = false;
                    servo_replay_active = false;
                    roll_rate_pid_standalone.reset();

                    rocket_state = MAG_CALIBRATION;
                    mag_calibrator.start();
                    // #1118: stamp the session so it has a way out that does
                    // not depend on the app ever sending MAG_CAL_ABORT.
                    mag_cal_start_ms       = now_ms;
                    mag_cal_entry_alt_m    = pressure_altitude_m;
                    mag_cal_entry_alt_ok   = (ground_pressure_pa > 0.0f);
                    mag_cal_climb_since_ms = 0;
                    mag_cal_session_active = true;
                    mag_cal_status_dirty = true;

                    // The boot self-test sweep now runs from the READY tick
                    // rather than from setup, so a mag-cal started while it is
                    // part-way through would otherwise leave one fin parked
                    // off-centre and holding current for the whole session (no
                    // state below READY/PRELAUNCH services the sweep). Abandon
                    // it; the stow just below puts the tabs where mag cal wants
                    // them anyway, and the one-shot is spent so it will not
                    // restart on the way back to READY.
                    servo_control.cancelWiggle();
                    servo_boot_selftest_pending = false;

                    // Issue #216 — entering MAG_CALIBRATION must NOT leave
                    // any flight-time effects active.  Specifically:
                    //   * Stow servos so a deflection commanded earlier
                    //     (e.g. ground test, or last INFLIGHT angle that
                    //     survived a reboot-recovery) doesn't continue to
                    //     drive the PWM while the user tumbles the rocket.
                    //   * Reset kinematics so the tumble can't latch
                    //     kinematics.launch_flag = true.  Without this,
                    //     accepting the cal and returning to READY would
                    //     leave a stale launch_flag that the next
                    //     PRELAUNCH tick would immediately re-promote to
                    //     INFLIGHT (with pyro arming).  See the
                    //     `case MAG_CALIBRATION:` block in the state
                    //     machine below, which also skips kinematicChecks
                    //     for the same reason.
                    if (mag_cal_stow) {
                        servo_control.stowControl();
                        servo_pad_wake_until_ms = now_ms + config::SERVO_PAD_TRIM_WAKE_MS;
                        ESP_LOGI(TAG, "[MAGCAL] start: servos stowed for cal session");
                    }
                    kinematics.reset();
                    burnout_detected = false;
                    burnout_neg_count = 0;
                    tr::deploymentReset(deployment_state);
                    deployment_detected = false;
                    deployment_time_ms  = 0;
                }
            }
            else if (out_pending_command == MAG_CAL_ABORT)
            {
                ESP_LOGI(TAG, "[MAGCAL] abort");
                // Full session ends — restore the prior NVS offsets to the
                // chip (regardless of which sub-state we're aborting from).
                // Same code path for "abort during sampling", "abort during
                // review", and "abort during verifying".
                magCalEndSession("abort");   // #1118: shared teardown
                if (rocket_state == MAG_CALIBRATION) magCalBackToReady();
                // Calibrator is now in ABORTED — leave it there.  iOS
                // treats .aborted and .idle the same (introSection).
                // calibrator.start() on the next session resets cleanly.
            }
            else if (out_pending_command == MAG_CAL_RETRY)
            {
                if (rocket_state != MAG_CALIBRATION)
                {
                    ESP_LOGW(TAG, "[MAGCAL] retry refused: not in MAG_CALIBRATION");
                }
                else
                {
                    ESP_LOGI(TAG, "[MAGCAL] retry");
                    // Retry restarts SAMPLING within the same session, so the
                    // chip must be at zero (not the prior NVS offsets) so the
                    // new sphere fit sees raw mag values.  Only matters when
                    // retrying out of VERIFYING — in REVIEW/SAMPLING the chip
                    // is already at zero from MAG_CAL_START.
                    if (mag_cal_verify_active)
                    {
                        const bool ok = programMagOffset(0, 0, 0);
                        ESP_LOGI(TAG, "[MAGCAL] retry during VERIFYING — zeroed %s offset %s",
                                 magCalChipName(), ok ? "OK" : "FAIL");
                    }
                    mag_cal_verify_active = false;
                    mag_calibrator.retry();
                    mag_cal_status_dirty = true;
                }
            }
            else if (out_pending_command == MAG_CAL_COMPUTE_FIT)
            {
                if (rocket_state != MAG_CALIBRATION)
                {
                    ESP_LOGW(TAG, "[MAGCAL] compute_fit refused: not in MAG_CALIBRATION");
                }
                else if (!mag_calibrator.computeFit())
                {
                    ESP_LOGW(TAG, "[MAGCAL] compute_fit refused: insufficient samples");
                    // Still publish a status frame so the iOS button
                    // doesn't appear stuck.
                    mag_cal_status_dirty = true;
                }
                else
                {
                    ESP_LOGI(TAG, "[MAGCAL] user-triggered fit complete, REVIEW state");
                    mag_cal_status_dirty = true;
                }
            }
            else if (out_pending_command == MAG_CAL_ACCEPT)
            {
                if (rocket_state != MAG_CALIBRATION)
                {
                    ESP_LOGW(TAG, "[MAGCAL] accept refused: not in MAG_CALIBRATION");
                }
                else if (!mag_calibrator.accept())
                {
                    ESP_LOGW(TAG, "[MAGCAL] accept refused: no fit available (still SAMPLING?)");
                }
                else
                {
                    int16_t cx, cy, cz;
                    float R_uT, res_uT;
                    uint8_t reject;
                    mag_calibrator.getResult(cx, cy, cz, R_uT, res_uT, reject);

                    // Prior offsets were already cached at MAG_CAL_START; we
                    // just program the proposed-new ones on the chip so the
                    // verify window measures the corrected stream.  On verify
                    // pass we'll persist; on fail we zero the chip and the
                    // session abort path takes care of full prior restore.
                    {
                        const bool ok = programMagOffset(cx, cy, cz);
                        ESP_LOGI(TAG, "[MAGCAL] %s offset applied (pre-verify): "
                                      "(%d,%d,%d) %s  prior=(%d,%d,%d)",
                                 magCalChipName(), (int)cx, (int)cy, (int)cz, ok ? "OK" : "FAIL",
                                 (int)mag_cal_prior_cx, (int)mag_cal_prior_cy, (int)mag_cal_prior_cz);
                    }

                    // Enter verification window — the per-tick block
                    // below polls esp_timer_get_time() and calls
                    // evaluateVerify() after MAG_CAL_VERIFY_DURATION_US.
                    mag_cal_verify_start_us = esp_timer_get_time();
                    mag_cal_verify_eval_now = false;  // fresh window — no stale Done (#382)
                    mag_cal_verify_active = true;
                    mag_cal_status_dirty = true;
                    ESP_LOGI(TAG, "[MAGCAL] accept: VERIFYING — user-driven (Done button) "
                                  "with %lld µs safety timeout",
                             (long long)MAG_CAL_VERIFY_DURATION_US);
                }
            }
            // #148 — user-driven verify completion.  iOS sends DONE when
            // the user is satisfied with the verify rotation; the FC then
            // evaluates the accumulators immediately (instead of waiting
            // for the 60 s safety timeout to fire).  Same dispatch logic
            // as the per-tick timer block — kept in sync by sharing the
            // same evaluateVerify + pass/fail handling below.
            else if (out_pending_command == MAG_CAL_VERIFY_DONE)
            {
                if (rocket_state != MAG_CALIBRATION || !mag_cal_verify_active)
                {
                    ESP_LOGW(TAG, "[MAGCAL] verify_done refused: not in VERIFYING");
                }
                else
                {
                    // #382: explicit flag — the old zero-the-timestamp trick
                    // ((now - 0) >= 60 s) was a no-op for the first 60 s of
                    // uptime, silently deferring an early Done tap to the
                    // safety timeout.
                    mag_cal_verify_eval_now = true;
                    ESP_LOGI(TAG, "[MAGCAL] verify_done: user requested evaluation");
                }
            }
            // #148 — user-override save.  iOS sends this from two paths:
            //   1. Review screen "Save and apply" — skip Verify entirely.
            //      Chip OFFSET still needs to be programmed.
            //   2. Verifying screen "Save anyway" — gates partially red;
            //      chip OFFSET was programmed by the prior MAG_CAL_ACCEPT.
            // We accept from either REVIEW or VERIFYING.  The OFFSET-reg
            // write is idempotent so we do it unconditionally — covers
            // the "from REVIEW" path without breaking the "from VERIFYING"
            // path (chip just rewrites the same values).
            else if (out_pending_command == MAG_CAL_FORCE_APPLY)
            {
                if (rocket_state != MAG_CALIBRATION || !mag_cal_session_active)
                {
                    ESP_LOGW(TAG, "[MAGCAL] force_apply refused: not in MAG_CALIBRATION session");
                }
                else
                {
                    int16_t cx, cy, cz;
                    float R_uT, res_uT;
                    uint8_t reject;
                    mag_calibrator.getResult(cx, cy, cz, R_uT, res_uT, reject);
                    // R_uT == 0 means no fit has run — refuse rather than
                    // persist garbage.
                    if (R_uT <= 0.0f)
                    {
                        ESP_LOGW(TAG, "[MAGCAL] force_apply refused: no fit available");
                    }
                    else
                    {
                        // Program chip OFFSET (idempotent — same regs if
                        // we already wrote them via MAG_CAL_ACCEPT).
                        {
                            const bool ok = programMagOffset(cx, cy, cz);
                            ESP_LOGI(TAG, "[MAGCAL] FORCE_APPLY %s offset (%d,%d,%d) %s",
                                     magCalChipName(), (int)cx, (int)cy, (int)cz, ok ? "OK" : "FAIL");
                        }

                        magCalSaveNvs(cx, cy, cz, R_uT, res_uT);

                        ESP_LOGI(TAG, "[MAGCAL] FORCE_APPLY — saved cx=%d cy=%d cz=%d R=%.2fµT res=%.2fµT "
                                      "(user override, gates not re-checked)",
                                 (int)cx, (int)cy, (int)cz, (double)R_uT, (double)res_uT);

                        mag_cal_session_active = false;
                        mag_cal_verify_active = false;
                        mag_cal_status_dirty = true;
                        magCalBackToReady();
                        // Leave the calibrator in APPLIED (not IDLE) so
                        // the next status frame shows iOS the "Saved"
                        // banner — same reason as the verify-PASS path.
                        mag_calibrator.markApplied();
                    }
                }
            }
            // #148 — user wants to redo the verify rotation without
            // going all the way back to SAMPLING.  Clears verify
            // min/max/coverage; the proposed-new cal stays on the chip
            // so the next rotation pass measures the same corrected
            // stream.
            else if (out_pending_command == MAG_CAL_VERIFY_RESET)
            {
                if (rocket_state != MAG_CALIBRATION || !mag_cal_verify_active)
                {
                    ESP_LOGW(TAG, "[MAGCAL] verify_reset refused: not in VERIFYING");
                }
                else
                {
                    mag_calibrator.resetVerify();
                    // Restart the safety timer so the user gets another
                    // full window after a reset.
                    mag_cal_verify_start_us = esp_timer_get_time();
                    mag_cal_verify_eval_now = false;  // fresh window — no stale Done (#382)
                    mag_cal_status_dirty = true;
                    ESP_LOGI(TAG, "[MAGCAL] verify_reset: accumulators cleared, timer restarted");
                }
            }
            // Issue #132 — app pushes a saved cal from the active rocket profile
            // back into FC NVS.  Bypasses the sampling / sphere-fit flow entirely
            // but writes the same NVS keys as MAG_CAL_ACCEPT so the boot-time
            // load path is identical.  #1138 item 4: refused only where the
            // stated hazard actually is — mid-flight or mid-cal, i.e.
            // isCommandLockoutState — plus post-flight.  It used to require
            // READY, which was NOT "same as MAG_CAL_START" (that admits READY,
            // PRELAUNCH and MAG_CALIBRATION) and refused the profile push in
            // PRELAUNCH, the state a field cal is actually done in.
            else if (out_pending_command == MAG_CAL_APPLY_PENDING)
            {
                // #1138 item 4: the stated hazard is "mid-flight or mid-cal",
                // which is exactly isCommandLockoutState.  Requiring READY
                // also refused PRELAUNCH — the automatic outdoor ground state
                // (4 sats + 3 s, no operator action), which MAG_CAL_START
                // itself admits on purpose because refusing it "would refuse
                // mag cal in the field essentially always".  So the push was
                // refused in the one state a field cal actually happens in.
                if (isCommandLockoutState(rocket_state) || post_flight_lockout)
                {
                    ESP_LOGW(TAG, "[MAGCAL] apply refused: state=%u (INFLIGHT/MAG_CALIBRATION, or post-flight)",
                             (unsigned)rocket_state);
                }
                else
                {
                    delay_ms(1);
                    uint8_t cfg_payload[sizeof(MagCalApplyData)];
                    size_t  cfg_len = 0;
                    if (readConfigFrame(MAG_CAL_APPLY_MSG, sizeof(MagCalApplyData),
                                        cfg_payload, sizeof(cfg_payload), cfg_len)
                        && cfg_len >= sizeof(MagCalApplyData))
                    {
                        MagCalApplyData ap;
                        memcpy(&ap, cfg_payload, sizeof(ap));

                        {
                            const bool ok = programMagOffset(ap.cx, ap.cy, ap.cz);
                            ESP_LOGI(TAG, "[MAGCAL] APPLY %s offset (%d,%d,%d) %s",
                                     magCalChipName(), (int)ap.cx, (int)ap.cy, (int)ap.cz, ok ? "OK" : "FAIL");
                        }

                        magCalSaveNvs(ap.cx, ap.cy, ap.cz, ap.R_uT, ap.res_uT);

                        ESP_LOGI(TAG, "[MAGCAL] APPLY+saved: cx=%d cy=%d cz=%d R=%.2fµT res=%.2fµT",
                                 (int)ap.cx, (int)ap.cy, (int)ap.cz,
                                 (double)ap.R_uT, (double)ap.res_uT);

                        publishMagCalStatusFromNVS();
                    }
                    else
                    {
                        cfgRetryOnNextPoll("MAGCAL APPLY");   // #1112
                    }
                }
            }
            // Issue #132 — pure NVS query.  No state side-effect; publishes one
            // status frame so the app can diff against the active profile and
            // decide push / pull / re-cal.
            else if (out_pending_command == MAG_CAL_READ)
            {
                ESP_LOGI(TAG, "[MAGCAL] READ -> publish status from NVS");
                publishMagCalStatusFromNVS();
            }
            // Issue #132 — app pushes a saved sensor cal (gyro + high-g) back
            // into NVS and applies it.  Gated to READY like the pad cal.
            else if (out_pending_command == SENSOR_CAL_APPLY_PENDING)
            {
                // #1138 item 4: the stated hazard is "mid-flight or mid-cal",
                // which is exactly isCommandLockoutState.  Requiring READY
                // also refused PRELAUNCH — the automatic outdoor ground state
                // (4 sats + 3 s, no operator action), which MAG_CAL_START
                // itself admits on purpose because refusing it "would refuse
                // mag cal in the field essentially always".  So the push was
                // refused in the one state a field cal actually happens in.
                if (isCommandLockoutState(rocket_state) || post_flight_lockout)
                {
                    ESP_LOGW(TAG, "[SENSORCAL] apply refused: state=%u (INFLIGHT/MAG_CALIBRATION, or post-flight)",
                             (unsigned)rocket_state);
                }
                else
                {
                    delay_ms(1);
                    uint8_t cfg_payload[sizeof(SensorCalApplyData)];
                    size_t  cfg_len = 0;
                    if (readConfigFrame(SENSOR_CAL_APPLY_MSG, sizeof(SensorCalApplyData),
                                        cfg_payload, sizeof(cfg_payload), cfg_len)
                        && cfg_len >= sizeof(SensorCalApplyData))
                    {
                        SensorCalApplyData ap;
                        memcpy(&ap, cfg_payload, sizeof(ap));

                        sensor_collector_hw.gyro_cal_x = ap.gyro_x;
                        sensor_collector_hw.gyro_cal_y = ap.gyro_y;
                        sensor_collector_hw.gyro_cal_z = ap.gyro_z;
                        sensor_converter.setHighGBias(ap.hg_x, ap.hg_y, ap.hg_z);
                        out_status_query_data.hg_bias_x_cmss = encodeHgBiasCmss(ap.hg_x);
                        out_status_query_data.hg_bias_y_cmss = encodeHgBiasCmss(ap.hg_y);
                        out_status_query_data.hg_bias_z_cmss = encodeHgBiasCmss(ap.hg_z);

                        prefs.begin("cal", false);
                        // The push of a profile's saved cal: a bias equal to the
                        // one stored (the app saved the six faces' into the
                        // profile) keeps what wrote it; any other is a pad
                        // calibration's.
                        const bool same_hg = prefs.isKey("hgbx") && prefs.getFloat("hgbx", 0.0f) == ap.hg_x &&
                                             prefs.getFloat("hgby", 0.0f) == ap.hg_y &&
                                             prefs.getFloat("hgbz", 0.0f) == ap.hg_z;
                        prefs.putFloat("hgbx", ap.hg_x);
                        prefs.putFloat("hgby", ap.hg_y);
                        prefs.putFloat("hgbz", ap.hg_z);
                        if (!same_hg) prefs.putUChar("hgsrc", HG_BIAS_SRC_PAD);
                        prefs.putShort("gx", ap.gyro_x);
                        prefs.putShort("gy", ap.gyro_y);
                        prefs.putShort("gz", ap.gyro_z);
                        prefs.end();

                        ESP_LOGI(TAG, "[SENSORCAL] APPLY+saved: gyro=(%d,%d,%d) hg=(%.3f,%.3f,%.3f)",
                                 (int)ap.gyro_x, (int)ap.gyro_y, (int)ap.gyro_z,
                                 (double)ap.hg_x, (double)ap.hg_y, (double)ap.hg_z);
                        publishSensorCalFromNVS();
                    }
                    else
                    {
                        cfgRetryOnNextPoll("SENSORCAL APPLY");   // #1112
                    }
                }
            }
            else if (out_pending_command == SENSOR_CAL_READ)
            {
                ESP_LOGI(TAG, "[SENSORCAL] READ -> publish status from NVS");
                publishSensorCalFromNVS();
            }
            // #1629 — the low-g accelerometer's hand calibration: store and apply
            // the offset the six faces solved (BLE 76; all zero clears it), read
            // it back (BLE 77), average one face (BLE 78).  Locked out like the
            // other cal pushes.
            else if (out_pending_command == ACC_CAL_APPLY_PENDING)
            {
                if (isCommandLockoutState(rocket_state) || post_flight_lockout)
                {
                    ESP_LOGW(TAG, "[ACCCAL] apply refused: state=%u (INFLIGHT/MAG_CALIBRATION, or post-flight)",
                             (unsigned)rocket_state);
                }
                else
                {
                    delay_ms(1);
                    uint8_t cfg_payload[sizeof(AccelCalApplyData)];
                    size_t  cfg_len = 0;
                    if (readConfigFrame(ACC_CAL_APPLY_MSG, sizeof(AccelCalApplyData),
                                        cfg_payload, sizeof(cfg_payload), cfg_len)
                        && cfg_len >= sizeof(AccelCalApplyData))
                    {
                        AccelCalApplyData ap;
                        memcpy(&ap, cfg_payload, sizeof(ap));
                        bool sane = true, zero = true;
                        for (int i = 0; i < 3; ++i)
                        {
                            const float o = ap.offset_mps2[i];
                            if (!(o == o) || fabsf(o) > ACC_CAL_OFFSET_MAX_MPS2)
                                sane = false;
                            if (o != 0.0f)
                                zero = false;
                        }
                        if (!sane)
                        {
                            ESP_LOGW(TAG, "[ACCCAL] apply refused: offset (%.4f, %.4f, %.4f) m/s² past %.1f -- "
                                          "a bad solve?", (double)ap.offset_mps2[0], (double)ap.offset_mps2[1],
                                     (double)ap.offset_mps2[2], (double)ACC_CAL_OFFSET_MAX_MPS2);
                        }
                        else
                        {
                            prefs.begin("acc_cal", false);
                            prefs.putUChar("ver",  ACC_CAL_NVS_SCHEMA_VERSION);
                            prefs.putBool ("done", !zero);
                            prefs.putFloat("ox",   ap.offset_mps2[0]);
                            prefs.putFloat("oy",   ap.offset_mps2[1]);
                            prefs.putFloat("oz",   ap.offset_mps2[2]);
                            prefs.end();
                            sensor_converter.setLowGOffset(ap.offset_mps2[0], ap.offset_mps2[1], ap.offset_mps2[2]);
                            ESP_LOGI(TAG, "[ACCCAL] APPLY+saved: (%.4f, %.4f, %.4f) m/s²%s",
                                     (double)ap.offset_mps2[0], (double)ap.offset_mps2[1],
                                     (double)ap.offset_mps2[2], zero ? " -- cleared" : "");
                        }
                        publishAccelCalStatus();
                    }
                    else
                    {
                        cfgRetryOnNextPoll("ACCCAL APPLY");   // #1112
                    }
                }
            }
            else if (out_pending_command == ACC_CAL_READ)
            {
                ESP_LOGI(TAG, "[ACCCAL] READ -> publish status");
                publishAccelCalStatus();
            }
            else if (out_pending_command == ACC_FACE_PENDING)
            {
                if (isCommandLockoutState(rocket_state) || post_flight_lockout || sensor_collector.isSimActive())
                {
                    ESP_LOGW(TAG, "[ACCCAL] face refused: state=%u%s", (unsigned)rocket_state,
                             sensor_collector.isSimActive() ? " (sim)" : "");
                    acc_face = AccFaceWindow{};
                    acc_face.state = ACC_FACE_FAILED;
                }
                else if (!acc_face.active)
                {
                    acc_face = AccFaceWindow{};
                    acc_face.active = true;
                    acc_face.t0_us = esp_timer_get_time();
                    acc_face.state = ACC_FACE_MEASURING;
                    ESP_LOGI(TAG, "[ACCCAL] face window open (%.1f s)", (double)ACC_FACE_WINDOW_US * 1e-6);
                }
                publishAccelCalStatus();
            }
            // The high-g's six-face alignment to the low-g (HG_CAL_*, BLE 80):
            // store and apply the matrix and bias the apps fitted, or clear the
            // matrix (the bias stays until a pad calibration measures it
            // again).  Answered with the status frame, which carries both.
            else if (out_pending_command == HG_CAL_APPLY_PENDING)
            {
                if (isCommandLockoutState(rocket_state) || post_flight_lockout)
                {
                    ESP_LOGW(TAG, "[HGCAL] apply refused: state=%u (INFLIGHT/MAG_CALIBRATION, or post-flight)",
                             (unsigned)rocket_state);
                }
                else
                {
                    delay_ms(1);
                    uint8_t cfg_payload[sizeof(HighGCalApplyData)];
                    size_t  cfg_len = 0;
                    if (readConfigFrame(HG_CAL_APPLY_MSG, sizeof(HighGCalApplyData),
                                        cfg_payload, sizeof(cfg_payload), cfg_len)
                        && cfg_len >= sizeof(HighGCalApplyData))
                    {
                        HighGCalApplyData ap;
                        memcpy(&ap, cfg_payload, sizeof(ap));
                        const char* why = hg_cal::refusal(ap);
                        if (why != nullptr)
                        {
                            ESP_LOGW(TAG, "[HGCAL] apply refused: %s -- a bad solve?", why);
                        }
                        else if (ap.op == HG_CAL_OP_CLEAR)
                        {
                            prefs.begin("hg_cal", false);
                            prefs.putUChar("ver", HG_CAL_NVS_SCHEMA_VERSION);
                            prefs.putBool ("done", false);
                            prefs.remove("m");
                            prefs.end();
                            sensor_converter.clearHighGAlignment();
                            ESP_LOGI(TAG, "[HGCAL] alignment cleared (identity); the high-g bias is kept");
                        }
                        else
                        {
                            float m[9];   // the packed payload's floats are not aligned: through a copy
                            memcpy(m, ap.matrix, sizeof(m));
                            prefs.begin("hg_cal", false);
                            prefs.putUChar("ver", HG_CAL_NVS_SCHEMA_VERSION);
                            prefs.putBytes("m", m, sizeof(m));
                            prefs.putBool ("done", !hg_cal::isIdentity(m));
                            prefs.end();
                            prefs.begin("cal", false);
                            prefs.putFloat("hgbx", ap.bias_mps2[0]);
                            prefs.putFloat("hgby", ap.bias_mps2[1]);
                            prefs.putFloat("hgbz", ap.bias_mps2[2]);
                            prefs.putUChar("hgsrc", HG_BIAS_SRC_SIX_FACE);
                            prefs.end();
                            sensor_converter.setHighGAlignment(m);
                            sensor_converter.setHighGBias(ap.bias_mps2[0], ap.bias_mps2[1], ap.bias_mps2[2]);
                            out_status_query_data.hg_bias_x_cmss = encodeHgBiasCmss(ap.bias_mps2[0]);
                            out_status_query_data.hg_bias_y_cmss = encodeHgBiasCmss(ap.bias_mps2[1]);
                            out_status_query_data.hg_bias_z_cmss = encodeHgBiasCmss(ap.bias_mps2[2]);
                            ESP_LOGI(TAG, "[HGCAL] APPLY+saved: diag (%.5f, %.5f, %.5f), bias (%.4f, %.4f, %.4f) m/s²",
                                     (double)ap.matrix[0], (double)ap.matrix[4], (double)ap.matrix[8],
                                     (double)ap.bias_mps2[0], (double)ap.bias_mps2[1], (double)ap.bias_mps2[2]);
                            publishSensorCalFromNVS();   // the bias is the profile's too (0xCB)
                        }
                        publishAccelCalStatus();
                    }
                    else
                    {
                        cfgRetryOnNextPoll("HGCAL APPLY");   // #1112
                    }
                }
            }
            // The gnss-sdr-dev board IMU's mounting (BLE 83): the apps' save,
            // clear, restart or report, to the board as 4002 sub-type 6 until
            // it echoes it (sdrAlignStep). Refused in flight, after a flight,
            // during a magnetometer calibration, and with no board on J1:
            // the status says so at once.
            else if (out_pending_command == SDR_ALIGN_CMD_PENDING)
            {
                delay_ms(1);
                uint8_t cfg_payload[sizeof(SdrAlignCmdData)];
                size_t  cfg_len = 0;
                if (readConfigFrame(SDR_ALIGN_CMD_MSG, sizeof(SdrAlignCmdData),
                                    cfg_payload, sizeof(cfg_payload), cfg_len)
                    && cfg_len >= sizeof(SdrAlignCmdData))
                {
                    SdrAlignCmdData cmd;
                    memcpy(&cmd, cfg_payload, sizeof(cmd));
#if ((defined(TR_GNSS_DRIVER_AUTO) && TR_GNSS_DRIVER_AUTO) || (defined(TR_GNSS_DRIVER_SDR) && TR_GNSS_DRIVER_SDR)) && \
    !(defined(TR_BENCH_SDR_AID) && TR_BENCH_SDR_AID)
                    // (the relay's images: the auto image's and the V10's
                    // gnss-sdr-dev image's, as sdrAlignStep)
                    const bool board = sensor_collector_hw.gnssType() == GNSS_TYPE_SDR;
                    const bool allowed = board && !(isCommandLockoutState(rocket_state) || post_flight_lockout);
                    const int64_t now_us = esp_timer_get_time();
                    sdr_align_relay.command(cmd.op, cmd.id, allowed, now_us);
                    ESP_LOGI(TAG, "[SDRALIGN] op %u (app id %u) %s", (unsigned)cmd.op, (unsigned)cmd.id,
                             sdr_align_relay.state() == SDRA_CMD_SENDING ? "to the board" :
                             (board ? "refused: in flight, after a flight or in a magnetometer calibration"
                                    : "refused: no gnss-sdr-dev board on J1"));
                    sdrAlignPublish(now_us);
#else
                    // No gnss-sdr-dev board in this image: refused, so the
                    // apps say so rather than waiting out their timeout.
                    SdrAlignStatusData st;
                    memset(&st, 0, sizeof(st));
                    st.ver = SDR_ALIGN_STATUS_VER;
                    st.q[0] = 1.0f;
                    st.scale[0] = st.scale[1] = st.scale[2] = 1.0f;
                    st.fc_cmd_state = SDRA_CMD_REFUSED;
                    st.fc_cmd_op = cmd.op;
                    st.fc_cmd_id = cmd.id;
                    st.rest_age_ds = st.board_age_ds = 65535;
                    (void)enqueueI2STx(SDR_ALIGN_STATUS_MSG, reinterpret_cast<const uint8_t*>(&st), sizeof(st));
#endif
                }
                else
                {
                    cfgRetryOnNextPoll("SDRALIGN CMD");   // #1112
                }
            }
            else if (out_pending_command == OTA_BEGIN_PENDING)
            {
                fcOtaHandleBegin();
            }
            else if (out_pending_command == OTA_FINISH_CMD)
            {
                fcOtaHandleFinish();
            }
            else if (out_pending_command == OTA_ABORT_CMD)
            {
                fcOtaHandleAbort();
            }
            else if (out_pending_command == GAIN_SCHED_ENABLE)
            {
                gain_sched_enabled = true;
                servo_control.enableGainSchedule(config::GAIN_SCHEDULE_V_REF, config::GAIN_SCHEDULE_V_MIN);
                prefs.begin("servo", false);
                prefs.putBool("gs", true);
                prefs.end();
                ESP_LOGI(TAG, "[CFG] Gain scheduling ENABLED");
            }
            else if (out_pending_command == GAIN_SCHED_DISABLE)
            {
                gain_sched_enabled = false;
                servo_control.disableGainSchedule();
                prefs.begin("servo", false);
                prefs.putBool("gs", false);
                prefs.end();
                ESP_LOGI(TAG, "[CFG] Gain scheduling DISABLED");
            }
            else if (out_pending_command == GUIDANCE_ENABLE)
            {
                guidance_enabled = true;
                prefs.begin("servo", false);
                prefs.putBool("guid_en", true);
                config_report_dirty = true; log_next_report_send = true;   // #915
                prefs.end();
                ESP_LOGI(TAG, "[CFG] PN Guidance ENABLED");
            }
            else if (out_pending_command == GUIDANCE_DISABLE)
            {
                guidance_enabled = false;
                guidance_active = false;
                guidance_tilt_inhibited = false;   // clear tilt-limit latch
                guidance.reset();
                control_mixer.reset();
                roll_rate_pid_standalone.reset();
                prefs.begin("servo", false);
                prefs.putBool("guid_en", false);
                config_report_dirty = true; log_next_report_send = true;   // #915
                prefs.end();
                ESP_LOGI(TAG, "[CFG] PN Guidance DISABLED");
            }
            else if (out_pending_command == CAMERA_CONFIG_PENDING)
            {
                delay_ms(1);
                uint8_t cfg_payload[1];
                size_t  cfg_len = 0;
                if (readConfigFrame(CAMERA_CONFIG_MSG, sizeof(CameraConfigData),
                                    cfg_payload, sizeof(cfg_payload), cfg_len)
                    && cfg_len >= sizeof(CameraConfigData))
                {
                    CameraConfigData cam_cfg;
                    memcpy(&cam_cfg, cfg_payload, sizeof(cam_cfg));
                    // Update runtime camera type — takes effect on next start/stop
                    // Note: the FC config.h CAMERA_TYPE is the compile-time default;
                    // this overrides it at runtime.
                    // Store in a runtime variable (not constexpr)
                    if (cam_cfg.camera_type != runtime_camera_type)
                    {
                        // A sequence armed under the old type must not keep
                        // running — it owns the shared gate and the shared
                        // signal pins, and would go on driving them while the
                        // FC believed it was in the other mode.  A live
                        // recording is stopped under its own (latched) type
                        // and given its finalize; only a start is abandoned.
                        cameraWindDown(now_ms, "camera type changed");
                    }
                    runtime_camera_type = cam_cfg.camera_type;
                    prefs.begin("rocket", false);  // read-write
                    prefs.putUChar("camt", runtime_camera_type);
                    prefs.end();
                    camera_type_from_nvs = true;
                    // #1472: the report carries the camera type, so the app
                    // hears what the FC applied — or, for a frame the FC never
                    // got, keeps hearing the type it is really still in.
                    config_report_dirty = true; log_next_report_send = true;
                    ESP_LOGI(TAG, "[CFG] Camera type: %u (%s) — saved to NVS",
                             runtime_camera_type,
                             runtime_camera_type == CAM_TYPE_GOPRO ? "GoPro" :
                             runtime_camera_type == CAM_TYPE_RUNCAM ? "RunCam" : "None");
                }
                else
                {
                    // #1472: this handler had the #1117 defect too.  With no
                    // else, the dedup consumed the command on its first
                    // delivery and the OC's two repeats — still carrying the
                    // frame — were skipped, so one missed read lost the type
                    // for good while the OC's NVS already held it — one of the
                    // three ways #1472 found for the two copies to come apart.
                    cfgRetryOnNextPoll("CAMERA CFG");   // #1112
                }
            }
            else if (out_pending_command == ORIENT_CONFIG_PENDING)
            {
                delay_ms(1);
                uint8_t cfg_payload[sizeof(ImuOrientConfigData)];
                size_t  cfg_len = 0;
                if (readConfigFrame(ORIENT_CONFIG_MSG, sizeof(ImuOrientConfigData),
                                    cfg_payload, sizeof(cfg_payload), cfg_len)
                    && cfg_len >= sizeof(ImuOrientConfigData))
                {
                    const uint8_t setting = cfg_payload[0];
                    if (rocket_state == INFLIGHT)
                    {
                        // Never re-frame mid-flight: EKF/control state is
                        // only meaningful in the latched frame.  Not persisted
                        // either — a setting we refused to apply must not come
                        // back as the boot frame on the next power-up.
                        ESP_LOGW(TAG, "[CFG] IMU orientation change ignored INFLIGHT");
                    }
                    else if (setting == IMU_ORIENT_AUTO)
                    {
                        // Back to auto.  Only act when leaving MANUAL —
                        // reset to identity and let the pad-gravity detect
                        // re-derive within a couple of seconds.
                        if (b2r_active_mode == ORIENT_MODE_MANUAL)
                        {
                            applyBoardToRocketOrientation(ORIENT_CODE_IDENTITY,
                                                          ORIENT_MODE_DEFAULT);
                            orient_estimator.reset();
                            // #1755: no window has confirmed the identity frame
                            // yet (the last one, under the manual code, changed
                            // nothing): the "Mounting" dot waits for the next.
                            orient_last_window_ms = 0;
                            if (ekf_initialized) ekf_initialized = false;
                            ESP_LOGI(TAG, "[CFG] IMU orientation: AUTO (pad-gravity detect)");
                        }
                        // Persisted even when the active frame did not change:
                        // the SETTING is what survives the reboot, and "already
                        // in DEFAULT mode" is not the same as "AUTO is stored".
                        persistOrientSetting(IMU_ORIENT_AUTO);
                    }
                    else if (setting < ORIENT_CODE_COUNT)
                    {
                        // Manual code is authoritative — it also fixes the
                        // roll clocking the control surfaces need, which
                        // auto-detect cannot observe.
                        const bool changed = (b2r_active_code != setting) ||
                                             (b2r_active_mode != ORIENT_MODE_MANUAL);
                        applyBoardToRocketOrientation(setting, ORIENT_MODE_MANUAL);
                        if (changed && ekf_initialized) ekf_initialized = false;
                        persistOrientSetting(setting);
                        ESP_LOGI(TAG, "[CFG] IMU orientation: MANUAL %s",
                                 orientCodeName(setting));
                    }
                }
                else
                {
                    cfgRetryOnNextPoll("ORIENT CFG");   // #1112
                }
            }
            else if (out_pending_command == IMU_RATE_CONFIG_PENDING)
            {
                delay_ms(1);
                uint8_t cfg_payload[sizeof(ImuRateConfigData)];
                size_t  cfg_len = 0;
                if (readConfigFrame(IMU_RATE_CONFIG_MSG, sizeof(ImuRateConfigData),
                                    cfg_payload, sizeof(cfg_payload), cfg_len)
                    && cfg_len >= sizeof(ImuRateConfigData))
                {
                    uint16_t rate_hz;
                    memcpy(&rate_hz, cfg_payload, sizeof(rate_hz));
                    if (rocket_state == INFLIGHT)
                    {
                        // Never mid-flight: the ODR switch produces one
                        // odd-length inter-sample gap and changes the log
                        // cadence — fine on the pad, not during boost.  This
                        // guard is for the USER setting only; the dynamic
                        // mode's own step-down at deployment is deliberate and
                        // runs from the flight loop, not through here.
                        ESP_LOGW(TAG, "[CFG] IMU rate change ignored INFLIGHT");
                    }
                    else if (imuRateSettingValid(rate_hz, config::IMU_RATE_MAX_HZ))
                    {
                        // Any setting the board flies is kept as sent, here
                        // and in the OC's copy, and flown as the fastest that
                        // fits the receiver's limit, as at boot: an 8k setting
                        // sent before the OC knew of a mosaic-G5 flies as 4k
                        // and comes back with a u-blox or the REDUCED GNSS
                        // log, and the two copies never disagree.
                        imu_rate_user_setting = rate_hz;
                        imu_rate_setting = imuRateSettingClamp(rate_hz, imu_rate_max_hz);
                        applyImuRateForFlightPhase();
                        prefs.begin("imu", false);
                        prefs.putUShort("rate", rate_hz);
                        prefs.end();
                        if (imu_rate_setting != rate_hz)
                        {
                            ESP_LOGW(TAG, "[CFG] IMU logging rate setting %u flies as %u: the %s caps the IMU "
                                          "at %u Hz",
                                     (unsigned)rate_hz, (unsigned)imu_rate_setting,
                                     gnssTypeName(sensor_collector_hw.gnssType()), (unsigned)imu_rate_max_hz);
                        }
                        if (imuRateIsDynamic(rate_hz))
                        {
                            ESP_LOGI(TAG, "[CFG] IMU logging rate: DYNAMIC "
                                          "(%u Hz to deployment, then %u Hz) (persisted)",
                                     (unsigned)imuRatePeakHz(rate_hz),
                                     (unsigned)IMU_RATE_DYNAMIC_POST_HZ);
                        }
                        else
                        {
                            ESP_LOGI(TAG, "[CFG] IMU logging rate: %u Hz (persisted)",
                                     (unsigned)rate_hz);
                        }
                    }
                    else
                    {
                        // A mode sentinel prints as its value (0/1), a rate
                        // as Hz; either way it is not one this board flies.
                        ESP_LOGW(TAG, "[CFG] IMU rate setting %u rejected "
                                      "(not dynamic or an ODR step up to %u Hz)",
                                 (unsigned)rate_hz, (unsigned)config::IMU_RATE_MAX_HZ);
                    }
                }
                else
                {
                    cfgRetryOnNextPoll("IMU RATE CFG");   // #1112
                }
            }
            else if (out_pending_command == GNSS_LOG_CONFIG_PENDING)
            {
                delay_ms(1);
                uint8_t cfg_payload[sizeof(GnssLogConfigData)];
                size_t  cfg_len = 0;
                if (readConfigFrame(GNSS_LOG_CONFIG_MSG, sizeof(GnssLogConfigData),
                                    cfg_payload, sizeof(cfg_payload), cfg_len)
                    && cfg_len >= sizeof(GnssLogConfigData))
                {
                    const uint8_t setting = cfg_payload[0];
                    if (rocket_state == INFLIGHT)
                    {
                        // It moves the IMU limit, and the IMU rate never
                        // changes mid-flight (IMU_RATE_CONFIG above).
                        ESP_LOGW(TAG, "[CFG] GNSS log change ignored INFLIGHT");
                    }
                    else if (gnssLogSettingValid(setting))
                    {
                        gnss_log_setting = setting;
                        prefs.begin("gnsslog", false);
                        prefs.putUChar("set", setting);
                        prefs.end();
                        const uint16_t max_was = imu_rate_max_hz;
                        refreshImuRateLimit();
                        ESP_LOGI(TAG, "[CFG] GNSS log: %s (persisted)", gnssLogName(setting));
                        if (imu_rate_max_hz != max_was)
                        {
                            ESP_LOGI(TAG, "[CFG] with the %s, IMU rates up to %u Hz now: the logging rate "
                                          "setting %u flies as %u",
                                     gnssTypeName(sensor_collector_hw.gnssType()), (unsigned)imu_rate_max_hz,
                                     (unsigned)imu_rate_user_setting, (unsigned)imu_rate_setting);
                        }
                    }
                    else
                    {
                        ESP_LOGW(TAG, "[CFG] GNSS log setting %u rejected (not detailed or reduced)",
                                 (unsigned)setting);
                    }
                }
                else
                {
                    cfgRetryOnNextPoll("GNSS LOG CFG");   // #1112
                }
            }
#if TR_FC_ANTENNA_OFFSET
            else if (out_pending_command == ANTENNA_CONFIG_PENDING)
            {
                delay_ms(1);
                uint8_t cfg_payload[sizeof(AntennaOffsetConfigData)];
                size_t  cfg_len = 0;
                if (readConfigFrame(ANTENNA_CONFIG_MSG, sizeof(AntennaOffsetConfigData),
                                    cfg_payload, sizeof(cfg_payload), cfg_len)
                    && cfg_len >= sizeof(AntennaOffsetConfigData))
                {
                    AntennaOffsetConfigData a;
                    memcpy(&a, cfg_payload, sizeof(a));
                    if (!antennaOffsetValid(a))
                    {
                        ESP_LOGW(TAG, "[CFG] GNSS antenna offset rejected (known %u, %d/%d/%d mm: over %d mm, "
                                      "or not 0 when unknown)",
                                 (unsigned)a.known, (int)a.x_mm, (int)a.y_mm, (int)a.z_mm,
                                 (int)ANTENNA_OFFSET_MAX_MM);
                    }
                    else if (rocket_state == INFLIGHT)
                    {
                        // A sim flight, or the recovery poll after a reboot
                        // in flight. The OC retires the command once it is
                        // read, so it is held, not dropped: no NVS write in
                        // flight, and the filter takes it on the ground only.
                        antenna_held = a;
                        antenna_held_set = true;
                        if (a.known)
                            ESP_LOGW(TAG, "[CFG] GNSS antenna offset board X %d, Y %d, Z %d mm received INFLIGHT: "
                                          "held until the FC is not",
                                     (int)a.x_mm, (int)a.y_mm, (int)a.z_mm);
                        else
                            ESP_LOGW(TAG, "[CFG] GNSS antenna offset unknown received INFLIGHT: held until the FC "
                                          "is not");
                    }
                    else
                    {
                        antenna_held_set = false;   // a later frame replaces a held one
                        applyAntennaConfig(a);
                    }
                }
                else
                {
                    cfgRetryOnNextPoll("ANTENNA CFG");   // #1112
                }
            }
#endif
            else if (out_pending_command == PYRO_CONFIG_PENDING)
            {
                delay_ms(1);
                uint8_t cfg_payload[sizeof(PyroConfigData)];
                size_t  cfg_len = 0;
                if (readConfigFrame(PYRO_CONFIG_MSG, sizeof(PyroConfigData),
                                    cfg_payload, sizeof(cfg_payload), cfg_len)
                    && cfg_len >= sizeof(PyroConfigData))
                {
                    // #1775: check BEFORE adopting or saving. REFUSE, never
                    // clamp (PyroConfigGate.h): a refused frame keeps the
                    // previous config, and the report is marked to be re-sent,
                    // as an accepted frame's is. The OC refuses the same frame
                    // before relaying it; this is for an OC that does not.
                    // (Such an OC has already cached the frame, and passes the
                    // FC's report on to the app only when it changes.)
                    PyroConfigData incoming;
                    memcpy(&incoming, cfg_payload, sizeof(PyroConfigData));
                    const PyroConfigVerdict pyro_verdict = pyroConfigCheck(incoming);
                    if (pyro_verdict.rc != PYRO_CFG_OK)
                    {
                        ESP_LOGW(TAG, "[PYRO CFG] REFUSED (channel %u: %s), keeping the config held: "
                                      "offered ch1=%u/%u/%.1f  ch2=%u/%u/%.1f  ch3=%u/%u/%.1f  ch4=%u/%u/%.1f",
                                 (unsigned)pyro_verdict.channel, pyroConfigRcName(pyro_verdict.rc),
                                 incoming.ch1_enabled, incoming.ch1_trigger_mode, (double)incoming.ch1_trigger_value,
                                 incoming.ch2_enabled, incoming.ch2_trigger_mode, (double)incoming.ch2_trigger_value,
                                 incoming.ch3_enabled, incoming.ch3_trigger_mode, (double)incoming.ch3_trigger_value,
                                 incoming.ch4_enabled, incoming.ch4_trigger_mode, (double)incoming.ch4_trigger_value);
                        config_report_dirty = true; log_next_report_send = true;
                    }
                    else
                    {
                        memcpy(&pyro_config, &incoming, sizeof(PyroConfigData));
                        prefs.begin("pyro", false);
                        prefs.putBytes("cfg", &pyro_config, sizeof(pyro_config));
                        prefs.end();
                        pyro_config_from_nvs = true;
                        // #1231: the report carries pyro_config, so the app's
                        // config_pyro tiles are re-drawn from what the FC now
                        // holds — the echo the #1078 optimistic mirror stood in
                        // for.  A frame that never lands sends no echo, and the
                        // tiles then keep showing the FC's previous values,
                        // which is the divergence made visible.
                        config_report_dirty = true; log_next_report_send = true;
                        ESP_LOGI(TAG, "[PYRO CFG] ch1=%u/%u/%.1f  ch2=%u/%u/%.1f  ch3=%u/%u/%.1f  ch4=%u/%u/%.1f",
                                 pyro_config.ch1_enabled, pyro_config.ch1_trigger_mode, (double)pyro_config.ch1_trigger_value,
                                 pyro_config.ch2_enabled, pyro_config.ch2_trigger_mode, (double)pyro_config.ch2_trigger_value,
                                 pyro_config.ch3_enabled, pyro_config.ch3_trigger_mode, (double)pyro_config.ch3_trigger_value,
                                 pyro_config.ch4_enabled, pyro_config.ch4_trigger_mode, (double)pyro_config.ch4_trigger_value);
                    }
                }
                else
                {
                    // #1117: this handler had no else. The dedup consumed the
                    // command on the first delivery, so the OC's two remaining
                    // repeats — still carrying the frame — were skipped, and
                    // the deployment configuration was dropped for good. The
                    // FC then flew on whatever its own NVS held at boot, which
                    // on a freshly flashed or NVS-erased board is all four
                    // channels DISABLED: servicePyroChannels() leaves every
                    // channel in Idle, neither drogue nor main fires, ballistic
                    // return. Nothing revealed it either — the app's
                    // config_pyro readback was the OC echoing its own cache
                    // (until #1231), and the pyro scorecard bits read SH_NA,
                    // which the app excludes from go/no-go. #1117 called this
                    // the only config-pending handler with no else; it was not
                    // (see cfgRetryOnNextPoll).
                    cfgRetryOnNextPoll("PYRO CFG");   // #1112
                }
            }
            else if (out_pending_command == PYRO_CONT_TEST)
            {
                // Direct CONT read. VPP (flight-computer power, always on)
                // feeds the sense divider, so no ARM pulse is needed — except
                // on V5, where pyroReadContRaw raises the arm for the read.
                // Rejected in flight to honor the app's "ground tests are
                // pad-only" UX guarantee.
                if (isCommandLockoutState(rocket_state)) {
                    ESP_LOGW(TAG, "[PYRO CONT TEST] Rejected — state=%u (no test commands while INFLIGHT or in MAG_CALIBRATION)",
                             (unsigned)rocket_state);
                } else {
                    delay_ms(1);
                    uint8_t cfg_payload[4];
                    size_t  cfg_len = 0;
                    uint8_t ch = 0;
                    if (readConfigFrame(PYRO_CONT_TEST, 1,
                                        cfg_payload, sizeof(cfg_payload), cfg_len)
                        && cfg_len >= 1) {
                        ch = cfg_payload[0];
                    }
                    if (ch < 1 || ch > 4) {
                        ESP_LOGW(TAG, "[PYRO CONT TEST] Invalid channel %u", ch);
                    } else {
                        const int idx = ch - 1;
                        const gpio_num_t cont_pin = (gpio_num_t)PYRO_CONT_PINS[idx];

                        // Defensive CONT-pad reclaim — peripheral defaults
                        // can re-grab the ESP32-P4 IO MUX between boot and
                        // the test.
                        esp_gpio_revoke(1ULL << cont_pin);
                        gpio_reset_pin(cont_pin);
                        gpio_config_t cont_cfg = {};
                        cont_cfg.pin_bit_mask = 1ULL << cont_pin;
                        cont_cfg.mode         = GPIO_MODE_INPUT;
                        cont_cfg.pull_up_en   = GPIO_PULLUP_DISABLE;
                        cont_cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
                        gpio_config(&cont_cfg);

                        int raw4[4] = {};
                        if (!pyroReadContRaw((uint8_t)(1u << idx), raw4)) {
                            portENTER_CRITICAL(&pyro_spinlock);
                            pyro_ch[idx].cont_known = false;
                            portEXIT_CRITICAL(&pyro_spinlock);
                            ESP_LOGW(TAG, "[PYRO CONT TEST] CH%u not read — this board senses "
                                          "continuity only with the arm up, and the arm may "
                                          "not be raised now (sim or post-flight lockout)", ch);
                        } else {
                            const int raw = raw4[idx];
                            portENTER_CRITICAL(&pyro_spinlock);
                            pyro_ch[idx].cont       = pyroContFromRaw(raw);
                            pyro_ch[idx].cont_known = true;
                            portEXIT_CRITICAL(&pyro_spinlock);
                            ESP_LOGI(TAG, "[PYRO CONT TEST] CH%u raw=%d cont=%d",
                                     ch, raw, pyroContFromRaw(raw) ? 1 : 0);
                        }
                    }
                }
            }
            else if (out_pending_command == PYRO_FIRE_TEST)
            {
                // Test-fire a pyro channel from the app (ground test only)
                //
                // post_flight_lockout is checked SEPARATELY from
                // isCommandLockoutState(), which covers only INFLIGHT and
                // MAG_CALIBRATION — LANDED is not in that set, so before this the
                // handler ran to completion after a flight.  pyroSetArmLocked()
                // silently downgrades want_high to false under #317's lockout, so
                // ARM never rose: with the arming FET off the squib return reaches
                // ground only through R73 (1 k), single-digit mA, nowhere near an
                // igniter's all-fire.  Nothing fired — but the handler still pulsed
                // the FIRE pin, latched PyroChState::Done, and logged "CH%u fired".
                // Done is what feeds the PSF_CHn_FIRED telemetry bit and the NVS
                // flight snapshot, so a recovery crew trying to expend a leftover
                // charge was told the channel had fired while the squib stayed live.
                //
                // Refusing is the correct outcome, not a limitation: #317 makes
                // LANDED terminal until a hardware reboot precisely so the squib
                // rail cannot be re-energised post-flight.  The bug was never that
                // it refused — it was that it refused SILENTLY and then reported
                // success.  A leftover charge is handled physically, or by rebooting
                // the FC, which clears the lockout.
                if (isCommandLockoutState(rocket_state) || post_flight_lockout) {
                    ESP_LOGW(TAG, "[PYRO FIRE TEST] Rejected — state=%u post_flight_lockout=%d "
                                  "(no test commands while INFLIGHT or in MAG_CALIBRATION, and "
                                  "none after landing — ARM cannot be raised, so a 'fire' here "
                                  "would report success without energising the squib)",
                             (unsigned)rocket_state, (int)post_flight_lockout);
                } else {
                    delay_ms(1);
                    uint8_t cfg_payload[4];
                    size_t  cfg_len = 0;
                    uint8_t ch = 0;
                    if (readConfigFrame(PYRO_FIRE_TEST, 1,
                                        cfg_payload, sizeof(cfg_payload), cfg_len)
                        && cfg_len >= 1) {
                        ch = cfg_payload[0];
                    }
                    if (ch < 1 || ch > 4) {
                        ESP_LOGW(TAG, "[PYRO FIRE TEST] Invalid channel %u", ch);
                    } else {
                        const int idx = ch - 1;
                        const gpio_num_t arm_pin  = (gpio_num_t)config::PYRO_ARM_PIN;
                        const gpio_num_t fire_pin = (gpio_num_t)PYRO_FIRE_PINS[idx];

                        esp_gpio_revoke(1ULL << arm_pin);
                        esp_gpio_revoke(1ULL << fire_pin);
                        for (int8_t gang : config::PYRO_ARM_GANG_PINS) {
                            if (gang >= 0) esp_gpio_revoke(1ULL << gang);
                        }
                        // #263: bring the ARM/FIRE pads up through the canonical
                        // safe-init — NOT gpio_reset_pin(), which transiently
                        // enables the internal pull-up and twitches the DTC123J
                        // gate driver (the exact boot-fire hazard initPyroPins
                        // guards against). esp_gpio_revoke() above frees the pads
                        // from any prior reservation first. OUTPUT (not
                        // INPUT_OUTPUT) is enough — the test only drives the pins.
                        safePyroOutputInit(arm_pin);
                        safePyroOutputInit(fire_pin);
                        for (int8_t gang : config::PYRO_ARM_GANG_PINS) {
                            if (gang >= 0) safePyroOutputInit((gpio_num_t)gang);
                        }

                        // ARM → settle → FIRE pulse → disarm (synchronous; ground only)
                        portENTER_CRITICAL(&pyro_spinlock);
                        pyroSetArmLocked(true);
                        portEXIT_CRITICAL(&pyro_spinlock);
                        delay_ms(config::PYRO_ARM_SETTLE_MS);
                        portENTER_CRITICAL(&pyro_spinlock);
                        gpio_set_level(fire_pin, 1);
                        portEXIT_CRITICAL(&pyro_spinlock);

                        delay_ms(config::PYRO_FIRE_DURATION_MS);

                        portENTER_CRITICAL(&pyro_spinlock);
                        gpio_set_level(fire_pin, 0);
                        pyroSetArmLocked(false);
                        // Mark the channel as Done so telemetry shows fired
                        pyro_ch[idx].state          = PyroChState::Done;
                        pyro_ch[idx].phase_start_ms = 0;
                        portEXIT_CRITICAL(&pyro_spinlock);

                        // #263: restore the canonical low-driven safe state (the
                        // old path left the pads in INPUT_OUTPUT after the pulse).
                        safePyroOutputInit(arm_pin);
                        safePyroOutputInit(fire_pin);
                        for (int8_t gang : config::PYRO_ARM_GANG_PINS) {
                            if (gang >= 0) safePyroOutputInit((gpio_num_t)gang);
                        }

                        ESP_LOGI(TAG, "[PYRO FIRE TEST] CH%u fired for %u ms",
                                 ch, (unsigned)config::PYRO_FIRE_DURATION_MS);
                    }
                }
            }
            else if (out_pending_command == SERVO_TEST_PENDING)
            {
                // #1137 item 5: post_flight_lockout added, mirroring
                // PYRO_FIRE_TEST. Both apps already gate this on on-pad state,
                // so this makes the firmware agree with the UI instead of
                // relying on the UI to be the gate.
                if (TestModeGatePolicy::testCommandRefused(
                        isCommandLockoutState(rocket_state), post_flight_lockout)) {
                    ESP_LOGW(TAG, "[SERVO TEST] Rejected — state=%u post_flight_lockout=%d "
                                  "(no test commands while INFLIGHT, in MAG_CALIBRATION, "
                                  "or after the flight has landed)",
                             (unsigned)rocket_state, post_flight_lockout ? 1 : 0);
                } else {
                    delay_ms(1);
                    uint8_t cfg_payload[8];
                    size_t  cfg_len = 0;
                    if (readConfigFrame(SERVO_TEST_MSG, sizeof(ServoTestAnglesData),
                                        cfg_payload, sizeof(cfg_payload), cfg_len)
                        && cfg_len >= sizeof(ServoTestAnglesData))
                    {
                        ServoTestAnglesData angles;
                        memcpy(&angles, cfg_payload, sizeof(angles));
                        for (int i = 0; i < 4; ++i)
                        {
                            servo_test_angles[i] = angles.angle_cdeg[i] / 100.0f;
                        }
                        servo_test_active = true;
                        servo_control.setServoAngles(servo_test_angles);
                        // Pulses = LEDC ground truth (angle -> fin cal -> +bias
                        // -> clamp): shows whether each command reached its pin.
                        ESP_LOGI(TAG, "[SERVO TEST] Angles: [%.1f, %.1f, %.1f, %.1f] deg -> pulses [%d, %d, %d, %d] us",
                                      (double)servo_test_angles[0], (double)servo_test_angles[1],
                                      (double)servo_test_angles[2], (double)servo_test_angles[3],
                                      servo_control.getServoPulseUs(0), servo_control.getServoPulseUs(1),
                                      servo_control.getServoPulseUs(2), servo_control.getServoPulseUs(3));
                    }
                    else
                    {
                        cfgRetryOnNextPoll("SERVO TEST");   // #1112
                    }
                }
            }
            else if (out_pending_command == SERVO_TEST_STOP)
            {
                // #407: stow via the anti-backlash approach (overshoot then
                // settle to the fin-cal neutral, same as boot/trim) and arm the
                // pad wake window so the stowed neutral stays driven ~6 s.
                // Without the wake window the next READY/PRELAUNCH tick idle()s
                // the servos and a loaded linkage droops within a tick, so the
                // operator never sees where the test actually stowed.
                // #1770: the settle's service now runs on every pass whatever
                // servo_en says (below), so a stopped test reaches neutral, and
                // the pad relaxes it once the window ends -- with servo control
                // off too, where this settle used to be left 6 deg past neutral,
                // powered, through the flight. A stop settles while a test runs
                // or on the pad, as before (which also brings back fins a reboot
                // mid-test left relaxed at the test's angles); off the pad with
                // no test running it drives nothing, since LANDED would never
                // relax the servos again (ServoPadPolicy::stopSettles).
                const bool on_pad = rocket_state == READY || rocket_state == PRELAUNCH;
                if (ServoPadPolicy::stopSettles(servo_test_active, on_pad))
                {
                    servo_control.beginNeutralSettle(now_ms);
                    servo_pad_wake_until_ms = now_ms + config::SERVO_PAD_TRIM_WAKE_MS;
                    ESP_LOGI(TAG, "[SERVO TEST] Stopped - servos stowed (anti-backlash), wake armed");
                }
                else
                {
                    ESP_LOGI(TAG, "[SERVO TEST] Stop off the pad with no test running - nothing to stow");
                }
                servo_test_active = false;
            }
            else if (out_pending_command == ROLL_PROFILE_PENDING)
            {
                delay_ms(1);
                uint8_t cfg_payload[sizeof(RollProfileData)];
                size_t  cfg_len = 0;
                if (readConfigFrame(ROLL_PROFILE_MSG, sizeof(RollProfileData),
                                    cfg_payload, sizeof(cfg_payload), cfg_len)
                    && cfg_len >= sizeof(RollProfileData))
                {
                    // #1115: validate BEFORE adopting or persisting.  REJECT,
                    // never clamp — a clamped profile flies a shape the
                    // operator never drew and never sees, whereas a rejection
                    // keeps the previous profile and names the failing rule in
                    // the log.
                    //
                    // The config report is re-sent below so it carries what the
                    // rocket actually holds rather than what was just offered.
                    // Both apps' syncers ADOPT that report (rocket wins) rather
                    // than re-pushing on a mismatch, so the refused waypoint is
                    // replaced by the real one in the editor — but note they
                    // adopt on ATTACH, not on every report, so an operator who
                    // stays connected sees the correction on the next attach.
                    // Adopt-not-repush is also why a rejection cannot turn into
                    // a push loop between app and rocket.
                    RollProfileData incoming;
                    memcpy(&incoming, cfg_payload, sizeof(RollProfileData));
                    const RollProfileRc prof_rc = rollProfileRc(incoming);
                    if (prof_rc != ROLL_PROF_OK)
                    {
                        ESP_LOGW(TAG, "[ROLL PROF] REJECTED (%s) — keeping %d waypoints",
                                      rollProfileRcName(prof_rc),
                                      roll_profile.num_waypoints);
                        for (uint8_t i = 0; i < MAX_ROLL_WAYPOINTS &&
                                            i < incoming.num_waypoints; ++i)
                        {
                            ESP_LOGW(TAG, "  offered WP%d: t=%.1fs angle=%.1f°", i,
                                          (double)incoming.waypoints[i].time_s,
                                          (double)incoming.waypoints[i].angle_deg);
                        }
                        // Re-send the report so the app sees the profile that
                        // is actually loaded, not the one it just offered.
                        config_report_dirty = true; log_next_report_send = true;   // #915
                    }
                    else
                    {
                        roll_profile = incoming;
                        // Persist to NVS
                        prefs.begin("rollp", false);
                        prefs.putBytes("prof", &roll_profile, sizeof(RollProfileData));
                        config_report_dirty = true; log_next_report_send = true;   // #915
                        prefs.end();
                        ESP_LOGI(TAG, "[ROLL PROF] Set %d waypoints (saved to NVS)",
                                      roll_profile.num_waypoints);
                        for (uint8_t i = 0; i < roll_profile.num_waypoints; ++i)
                        {
                            ESP_LOGI(TAG, "  WP%d: t=%.1fs angle=%.1f°", i,
                                          (double)roll_profile.waypoints[i].time_s,
                                          (double)roll_profile.waypoints[i].angle_deg);
                        }
                    }
                }
                else
                {
                    cfgRetryOnNextPoll("ROLL PROF");   // #1112
                }
            }
            else if (out_pending_command == ROLL_PROFILE_CLEAR)
            {
                roll_profile.num_waypoints = 0;
                prefs.begin("rollp", false);
                prefs.remove("prof");
                prefs.end();
                config_report_dirty = true; log_next_report_send = true;   // #915
                ESP_LOGI(TAG, "[ROLL PROF] Cleared (rate-only mode, saved to NVS)");
            }
            else if (out_pending_command == ROLL_CTRL_CONFIG_PENDING)
            {
                delay_ms(1);
                uint8_t cfg_payload[sizeof(RollControlConfigData)];
                size_t  cfg_len = 0;
                if (readConfigFrame(ROLL_CTRL_CONFIG_MSG, sizeof(RollControlConfigData),
                                    cfg_payload, sizeof(cfg_payload), cfg_len)
                    && cfg_len >= sizeof(RollControlConfigData))
                {
                    RollControlConfigData rc;
                    memcpy(&rc, cfg_payload, sizeof(rc));
                    use_angle_control = (rc.use_angle_control != 0);
                    roll_delay_ms     = rc.roll_delay_ms;
                    // Outer-loop rate cap: a positive, sane value overrides the
                    // firmware default; <=0 (or garbage) leaves it unchanged.
                    if (rc.kp_angle_rate_cap_dps > 0.0f && rc.kp_angle_rate_cap_dps <= 2000.0f)
                        kp_angle_rate_cap_dps = rc.kp_angle_rate_cap_dps;
                    // Outer angle-loop P-gain: a positive, sane value overrides.
                    if (rc.kp_angle > 0.0f && rc.kp_angle <= 100.0f)
                        kp_angle_outer = rc.kp_angle;
                    // Integral-separation anti-windup threshold: >=0 applies it
                    // to the live PID (0 disables); <0 (or garbage) leaves it.
                    if (rc.integral_sep_threshold_dps >= 0.0f && rc.integral_sep_threshold_dps <= 2000.0f)
                    {
                        integral_sep_threshold_dps = rc.integral_sep_threshold_dps;
                        applyRollPidSepThreshold(integral_sep_threshold_dps);  // #268: both roll PIDs
                    }
                    // Control-authority speed gate: 0 turns the gate off, so
                    // unlike the gains above the accepted range INCLUDES zero.
                    // A negative or non-finite value is garbage and leaves the
                    // gate as it was; too large a value is rejected rather than
                    // stored, because a gate that can never open silently
                    // disables roll control for every future flight.
                    if (rc.roll_min_speed_mps >= 0.0f &&
                        rc.roll_min_speed_mps <= config::ROLL_CONTROL_MIN_SPEED_MAX_MPS)
                    {
                        roll_min_speed_mps = rc.roll_min_speed_mps;
                    }
                    else
                    {
                        ESP_LOGW(TAG, "[ROLL CFG] speed gate %.1f m/s rejected (0-%.0f) - keeping %.1f",
                                      (double)rc.roll_min_speed_mps,
                                      (double)config::ROLL_CONTROL_MIN_SPEED_MAX_MPS,
                                      (double)roll_min_speed_mps);
                    }
                    ESP_LOGI(TAG, "[ROLL CFG] angle_ctrl=%s delay=%u ms min_speed=%.1f m/s rate_cap=%.0f kp_angle=%.2f iwindup=%.0f",
                                  use_angle_control ? "ON" : "OFF",
                                  (unsigned)roll_delay_ms, (double)roll_min_speed_mps,
                                  (double)kp_angle_rate_cap_dps,
                                  (double)kp_angle_outer, (double)integral_sep_threshold_dps);
                    prefs.begin("servo", false);
                    prefs.putBool("ac", use_angle_control);
                    prefs.putUShort("rdly", roll_delay_ms);
                    prefs.putFloat("rmspd", roll_min_speed_mps);
                    prefs.putFloat("rcap", kp_angle_rate_cap_dps);
                    prefs.putFloat("kpang", kp_angle_outer);
                    prefs.putFloat("iwind", integral_sep_threshold_dps);
                    prefs.end();
                    ESP_LOGI(TAG, "[ROLL CFG] Saved to NVS");
                }
                else
                {
                    cfgRetryOnNextPoll("ROLL CFG");   // #1112
                }
            }
            else if (out_pending_command == GUIDANCE_CONFIG_PENDING)
            {
                delay_ms(1);
                uint8_t cfg_payload[sizeof(GuidanceConfigFrame)];
                size_t  cfg_len = 0;
                if (readConfigFrame(GUIDANCE_CONFIG_MSG, sizeof(GuidanceConfigFrame),
                                    cfg_payload, sizeof(cfg_payload), cfg_len)
                    && cfg_len >= sizeof(GuidanceConfigFrame))
                {
                    GuidanceConfigData g;
                    memcpy(&g, cfg_payload + offsetof(GuidanceConfigFrame, config), sizeof(g));
                    GuidanceTiltLimitData tilt;
                    memcpy(&tilt, cfg_payload + offsetof(GuidanceConfigFrame, tilt), sizeof(tilt));
                    guidance_enabled = (g.enable != 0);
                    // Positive/sane values override; out-of-range leaves the default.
                    if (g.nav_gain         > 0.0f && g.nav_gain         <= 20.0f)  pn_nav_gain     = g.nav_gain;
                    if (g.max_accel_mps2   > 0.0f && g.max_accel_mps2   <= 200.0f) pn_max_accel    = g.max_accel_mps2;
                    if (g.accel_to_fin_deg > 0.0f && g.accel_to_fin_deg <= 100.0f) pn_accel_to_fin = g.accel_to_fin_deg;
                    if (g.max_fin_deg      > 0.0f && g.max_fin_deg      <= 60.0f)  pn_max_fin_deg  = g.max_fin_deg;
                    if (g.min_speed_mps   >= 0.0f && g.min_speed_mps   <= 200.0f)  pn_min_speed    = g.min_speed_mps;
                    if (g.target_alt_m     > 0.0f)                                 pn_target_alt   = g.target_alt_m;
                    pn_coast_delay_ms = g.coast_delay_ms;
                    // Station-keep PD gains (#534).  Same convention as above:
                    // positive/sane overrides, out-of-range keeps the prior value.
                    // Upper bounds are saturation bounds, not stability bounds —
                    // at kp = 10 /s^2 a 2 m offset already commands the whole
                    // 20 m/s^2 accel budget, and kd = 10 /s is zeta ~ 5.6 at the
                    // default kp (hopelessly overdamped).  Anything past these is
                    // a typo, not a tune.  kd == 0 is REJECTED on purpose: an
                    // undamped PD regulator oscillates.
                    if (g.kp_pos_per_s2 > 0.0f && g.kp_pos_per_s2 <= 10.0f) pn_kp_pos = g.kp_pos_per_s2;
                    else ESP_LOGW(TAG, "[GUID CFG] kp %.3f out of (0,10] — keeping %.3f",
                                       (double)g.kp_pos_per_s2, (double)pn_kp_pos);
                    if (g.kd_vel_per_s  > 0.0f && g.kd_vel_per_s  <= 10.0f) pn_kd_vel = g.kd_vel_per_s;
                    else ESP_LOGW(TAG, "[GUID CFG] kd %.3f out of (0,10] — keeping %.3f",
                                       (double)g.kd_vel_per_s, (double)pn_kd_vel);
                    // Law: an UNKNOWN value must never select an undefined law.
                    // Whitelist, keep the previous law on anything else.
                    if (g.guidance_law <= GUIDE_LAW_MAX) pn_guidance_law = g.guidance_law;
                    else ESP_LOGW(TAG, "[GUID CFG] law %u unknown — keeping %u",
                                       (unsigned)g.guidance_law, (unsigned)pn_guidance_law);
                    // Target mode is now branched on, so whitelist it too
                    // (previously stored raw).
                    if (g.target_mode == GUIDE_TARGET_OVERHEAD ||
                        g.target_mode == GUIDE_TARGET_POINT)   pn_target_mode = g.target_mode;
                    else ESP_LOGW(TAG, "[GUID CFG] target_mode %u unknown — keeping %u",
                                       (unsigned)g.target_mode, (unsigned)pn_target_mode);
                    // Tilt latch angles.  Both 0 is a 45-byte app frame the OC
                    // zero-filled (GuidanceConfigFrame): an app that predates
                    // the setting, so keep the limits quietly.  Any other
                    // out-of-range value keeps the prior limit, loudly.
                    if (tilt.tilt_limit_boost_deg == 0.0f && tilt.tilt_limit_coast_deg == 0.0f) {
                        ESP_LOGI(TAG, "[GUID CFG] no tilt limits in frame (older app) — keeping %.1f/%.1f",
                                      (double)pn_tilt_limit_boost, (double)pn_tilt_limit_coast);
                    } else {
                        if (guidanceTiltLimitValid(tilt.tilt_limit_boost_deg)) pn_tilt_limit_boost = tilt.tilt_limit_boost_deg;
                        else ESP_LOGW(TAG, "[GUID CFG] boost tilt limit %.1f out of (0,%.0f] — keeping %.1f",
                                           (double)tilt.tilt_limit_boost_deg,
                                           (double)config::GUIDANCE_TILT_LIMIT_MAX_DEG,
                                           (double)pn_tilt_limit_boost);
                        if (guidanceTiltLimitValid(tilt.tilt_limit_coast_deg)) pn_tilt_limit_coast = tilt.tilt_limit_coast_deg;
                        else ESP_LOGW(TAG, "[GUID CFG] coast tilt limit %.1f out of (0,%.0f] — keeping %.1f",
                                           (double)tilt.tilt_limit_coast_deg,
                                           (double)config::GUIDANCE_TILT_LIMIT_MAX_DEG,
                                           (double)pn_tilt_limit_coast);
                    }
                    // Aim point.  The FC — not the library — owns magnitude
                    // policy (TR_GuidancePN.h).  REJECT and keep the previous
                    // point; do NOT clamp, so the flown aim point always equals
                    // the uploaded and logged one.
                    if (pn_target_mode == GUIDE_TARGET_POINT) {
                        const float r = sqrtf(g.target_e_m * g.target_e_m +
                                              g.target_n_m * g.target_n_m);
                        if (std::isfinite(r) && r <= config::GUIDANCE_MAX_AIM_RADIUS_M) {
                            pn_target_e = g.target_e_m;
                            pn_target_n = g.target_n_m;
                        } else {
                            // "Keep the previous point" means the previous
                            // PROFILE point (the shadows) — NOT the live
                            // pn_target_e/n, which may hold a Drift-Cast
                            // (cmd-28) conversion that the unconditional NVS
                            // persist below would otherwise adopt as a
                            // profile point and self-apply on the next boot
                            // (the exact hazard the cmd-28 RAM-only rule
                            // exists to exclude).
                            pn_target_e = pn_profile_target_e;
                            pn_target_n = pn_profile_target_n;
                            ESP_LOGW(TAG, "[GUID CFG] aim point (%.1f,%.1f) r=%.1f m REJECTED "
                                          "(limit %.0f m) — keeping profile (%.1f,%.1f)",
                                          (double)g.target_e_m, (double)g.target_n_m, (double)r,
                                          (double)config::GUIDANCE_MAX_AIM_RADIUS_M,
                                          (double)pn_target_e, (double)pn_target_n);
                        }
                    } else {
                        // OVERHEAD forces horizontal (0,0) so a stale POINT push
                        // can't pollute it.
                        pn_target_e = 0.0f;
                        pn_target_n = 0.0f;
                    }
                    // pn_target_e/n are now profile-owned again in every
                    // branch — refresh the shadows in lockstep.
                    pn_profile_target_e = pn_target_e;
                    pn_profile_target_n = pn_target_n;
                    // Law first, aim point second — see applyGuidanceConfig().
                    applyGuidanceConfig();
                    // #435: every applied cmd-65 guidance config supersedes a
                    // Drift-Cast geodetic point (pn_target_e/n were just
                    // overwritten above).  Refresh the echo so the app SEES
                    // the wipe — e.g. the connect-time profile push asserting
                    // OVERHEAD over a previously-sent Drift-Cast point.  Bump
                    // tgt_seq ONLY when the echo content actually changed,
                    // so a no-op connect-time push (no cmd-28 point in play)
                    // doesn't churn the app's seq baseline.
                    guid_point_valid = false;
                    (void)guidanceTargetEchoSupersede(
                        out_status_query_data,
                        guidanceFlownTargetSrc(false, pn_target_mode));
                    ESP_LOGI(TAG, "[GUID CFG] en=%s law=%s N=%.1f maxA=%.0f a2f=%.1f maxFin=%.0f "
                                  "minV=%.0f mode=%u alt=%.0f kp=%.2f kd=%.2f aim=(%.1f,%.1f) "
                                  "tilt=%.1f/%.1f",
                                  guidance_enabled ? "ON" : "OFF",
                                  pn_guidance_law == GUIDE_LAW_STATION_KEEP ? "STATION_KEEP" : "PN",
                                  (double)pn_nav_gain, (double)pn_max_accel, (double)pn_accel_to_fin,
                                  (double)pn_max_fin_deg, (double)pn_min_speed,
                                  (unsigned)pn_target_mode, (double)pn_target_alt,
                                  (double)pn_kp_pos, (double)pn_kd_vel,
                                  (double)pn_target_e, (double)pn_target_n,
                                  (double)pn_tilt_limit_boost, (double)pn_tilt_limit_coast);
                    prefs.begin("servo", false);
                    prefs.putBool("guid_en", guidance_enabled);
                    prefs.putFloat("gng", pn_nav_gain);
                    prefs.putFloat("gma", pn_max_accel);
                    prefs.putFloat("gaf", pn_accel_to_fin);
                    prefs.putFloat("gmf", pn_max_fin_deg);
                    prefs.putFloat("gms", pn_min_speed);
                    prefs.putUShort("gcd", pn_coast_delay_ms);
                    prefs.putUChar("gtm", pn_target_mode);
                    prefs.putFloat("gte", pn_target_e);
                    prefs.putFloat("gtn", pn_target_n);
                    prefs.putFloat("gta", pn_target_alt);
                    prefs.putFloat("gkp", pn_kp_pos);
                    prefs.putFloat("gkd", pn_kd_vel);
                    prefs.putUChar("glw", pn_guidance_law);
                    prefs.putFloat("gtlb", pn_tilt_limit_boost);
                    prefs.putFloat("gtlc", pn_tilt_limit_coast);
                    config_report_dirty = true; log_next_report_send = true;   // #915
                    prefs.end();
                    ESP_LOGI(TAG, "[GUID CFG] Saved to NVS");
                }
                else
                {
                    // #534: this is now ALSO the "OC is older than the
                    // firmware" path — an OC that predates GuidanceConfigFrame
                    // relays only the 45-byte GuidanceConfigData, which fails
                    // the cfg_len >= sizeof(GuidanceConfigFrame) gate.  (An
                    // older APP no longer lands here: the OC zero-fills its
                    // 45-byte frame's tilt tail.)  Echo the lengths so a
                    // version skew is diagnosable from the log instead of
                    // looking like an I2C fault.  A skewed frame never
                    // matches, so its retries end with the OC's repeat
                    // window — bounded, like any other miss.
                    ESP_LOGW(TAG, "[GUID CFG] readConfigFrame FAILED — got %u bytes, need %u. "
                                  "If the FC is healthy this is an OUT-OF-DATE OC: guidance "
                                  "config was NOT applied and the previous config still flies.",
                                  (unsigned)cfg_len, (unsigned)sizeof(GuidanceConfigFrame));
                    cfgRetryOnNextPoll("GUID CFG");   // #1112
                }
            }
            else if (out_pending_command == GUIDANCE_POINT_PENDING)
            {
                // Drift-Cast guidance aim point (#435, BLE cmd 28): 20-byte
                // geodetic GuidancePointData.  Accept/reject policy is the
                // pure guidancePointRc() gate (host-tested, GuidancePointGate.h);
                // the result rides back to the app in the OUT_STATUS_QUERY
                // echo (tgt_* fields) every poll.  RAM only — never NVS.
                delay_ms(1);
                uint8_t cfg_payload[sizeof(GuidancePointData)];
                size_t  cfg_len = 0;
                if (readConfigFrame(GUIDANCE_POINT_MSG, sizeof(GuidancePointData),
                                    cfg_payload, sizeof(cfg_payload), cfg_len)
                    && cfg_len >= sizeof(GuidancePointData))
                {
                    GuidancePointData gp;
                    memcpy(&gp, cfg_payload, sizeof(gp));
                    // Convert at receipt (running pad average; re-converted at
                    // the launch freeze in enterInflight()).  With no reference
                    // the gate rejects NOREF before ever consulting r.
                    float e = 0.0f, n = 0.0f;
                    const bool converted = guidanceLlaToEnu(gp.lat_deg, gp.lon_deg, e, n);
                    const float r = converted ? sqrtf(e * e + n * n) : 0.0f;
                    const bool ready_or_prelaunch =
                        (rocket_state == READY || rocket_state == PRELAUNCH);
                    // State gate note: the FC skips I2C polls during INFLIGHT,
                    // so a cmd 28 queued just before launch is delivered after
                    // landing — LANDED (+ post_flight_lockout) refuses it here.
                    const uint8_t rc = guidancePointRc(
                        ready_or_prelaunch, post_flight_lockout, pn_guidance_law,
                        have_ref_pos, gp.lat_deg, gp.lon_deg, gp.alt_m, r,
                        config::GUIDANCE_MAX_AIM_RADIUS_M);
                    // Echo transition + "apply iff ACCEPTED" are the pure
                    // host-tested guidancePointEchoApply() (GuidancePointGate.h):
                    // seq bumps on EVERY processed cmd 28, a reject leaves the
                    // display fields (still-active previous target) unchanged,
                    // and the flight target updates ONLY on its true return.
                    if (guidancePointEchoApply(out_status_query_data, rc,
                                               gp.lat_deg, gp.lon_deg, gp.alt_m))
                    {
                        guid_point_valid   = true;
                        guid_point_lat_deg = gp.lat_deg;
                        guid_point_lon_deg = gp.lon_deg;
                        guid_point_alt_m   = gp.alt_m;
                        // RAM only — deliberately NO prefs.put of gte/gtn/gta
                        // (a stale wind-compensated target self-applying on the
                        // next boot is the hazard).  pn_target_mode/pn_target_alt
                        // untouched: alt is stored + echoed only.  The profile
                        // shadows (pn_profile_target_*) are NOT touched either —
                        // they keep the cmd-65/NVS-owned point for the revert
                        // paths.
                        pn_target_e = e;
                        pn_target_n = n;
                        // Law-first ordering + belt-and-braces radius gate both
                        // re-run inside; idempotent.
                        applyGuidanceConfig();
                    }
                    ESP_LOGI(TAG, "[GUID PT] RX lat=%.7f lon=%.7f alt=%.1f -> "
                                  "E=%.2f N=%.2f r=%.2f (ref n=%lu frozen=%d) "
                                  "rc=%u seq=%u",
                             gp.lat_deg, gp.lon_deg, (double)gp.alt_m,
                             (double)e, (double)n, (double)r,
                             (unsigned long)ref_pos_count, (int)ref_pos_frozen,
                             (unsigned)rc,
                             (unsigned)out_status_query_data.tgt_seq);
                }
                else
                {
                    // Mirror the #534 skew diagnostic: echo the lengths so a
                    // short frame is diagnosable from the log.
                    ESP_LOGW(TAG, "[GUID PT] readConfigFrame FAILED — got %u bytes, "
                                  "need %u. Guidance point NOT applied.",
                                  (unsigned)cfg_len, (unsigned)sizeof(GuidancePointData));
                    cfgRetryOnNextPoll("GUID PT");   // #1112
                }
            }
            else if (out_pending_command == FIN_CONFIG_PENDING)
            {
                delay_ms(1);
                uint8_t cfg_payload[sizeof(FinConfigData)];
                size_t  cfg_len = 0;
                if (readConfigFrame(FIN_CONFIG_MSG, sizeof(FinConfigData),
                                    cfg_payload, sizeof(cfg_payload), cfg_len)
                    && cfg_len >= sizeof(FinConfigData))
                {
                    FinConfigData f;
                    memcpy(&f, cfg_payload, sizeof(f));
                    // Reject garbage azimuths (range check also rejects NaN/Inf).
                    bool ok = true;
                    for (int i = 0; i < 4; ++i)
                        if (!(f.azimuth_deg[i] >= -360.0f && f.azimuth_deg[i] <= 360.0f)) ok = false;
                    if (ok) {
                        // Copy out of the packed FinConfigData into an aligned
                        // local before passing — &f.azimuth_deg[0] is a
                        // potentially-unaligned pointer (-Waddress-of-packed-member).
                        float az[4];
                        memcpy(az, f.azimuth_deg, sizeof(az));
                        control_mixer.setFinLayout(az, f.reverse_mask,
                                                   f.roll_reverse_mask);
                        // Roll-only control mixes in servo_control, not in
                        // control_mixer — keep both in step (see the boot
                        // restore for why).
                        servo_control.setRollReverseMask(f.roll_reverse_mask);
                        ESP_LOGI(TAG, "[FIN CFG] az=[%.0f %.0f %.0f %.0f] rev=0x%X rollrev=0x%X",
                                      (double)f.azimuth_deg[0], (double)f.azimuth_deg[1],
                                      (double)f.azimuth_deg[2], (double)f.azimuth_deg[3],
                                      (unsigned)f.reverse_mask, (unsigned)f.roll_reverse_mask);
                        prefs.begin("servo", false);
                        prefs.putFloat("fa0", f.azimuth_deg[0]);
                        prefs.putFloat("fa1", f.azimuth_deg[1]);
                        prefs.putFloat("fa2", f.azimuth_deg[2]);
                        prefs.putFloat("fa3", f.azimuth_deg[3]);
                        prefs.putUChar("frv",  f.reverse_mask);
                        prefs.putUChar("frrv", f.roll_reverse_mask);
                        config_report_dirty = true; log_next_report_send = true;   // #915
                        prefs.end();
                        ESP_LOGI(TAG, "[FIN CFG] Saved to NVS");
                    } else {
                        ESP_LOGW(TAG, "[FIN CFG] rejected out-of-range azimuth");
                    }
                }
                else
                {
                    cfgRetryOnNextPoll("FIN CFG");   // #1112
                }
            }
            else if (out_pending_command == SERVO_REPLAY_PENDING)
            {
                // #1137 item 5: post_flight_lockout added, mirroring
                // PYRO_FIRE_TEST. Both apps already gate this on on-pad state,
                // so this makes the firmware agree with the UI instead of
                // relying on the UI to be the gate.
                if (TestModeGatePolicy::testCommandRefused(
                        isCommandLockoutState(rocket_state), post_flight_lockout)) {
                    ESP_LOGW(TAG, "[SERVO REPLAY] Rejected — state=%u post_flight_lockout=%d "
                                  "(no test commands while INFLIGHT, in MAG_CALIBRATION, "
                                  "or after the flight has landed)",
                             (unsigned)rocket_state, post_flight_lockout ? 1 : 0);
                } else {
                    delay_ms(1);
                    uint8_t cfg_payload[sizeof(ServoReplayData)];
                    size_t  cfg_len = 0;
                    if (readConfigFrame(SERVO_REPLAY_MSG, sizeof(ServoReplayData),
                                        cfg_payload, sizeof(cfg_payload), cfg_len)
                        && cfg_len >= sizeof(ServoReplayData))
                    {
                        ServoReplayData replay;
                        memcpy(&replay, cfg_payload, sizeof(replay));
                        float roll_rate = replay.roll_rate_cdps / 100.0f;
                        float speed     = replay.speed_cmps / 100.0f;

                        if (!servo_replay_active) {
                            servo_replay_active = true;
                            servo_control.resetPID();
                            ESP_LOGI(TAG, "[SERVO REPLAY] Started");
                        }
                        servo_control.controlWithGainSchedule(-roll_rate, speed);
                        ESP_LOGI(TAG, "[SERVO REPLAY] rate=%.1f dps, speed=%.1f m/s, cmd=%.2f deg",
                                      (double)roll_rate, (double)speed,
                                      (double)servo_control.getRollCmdDeg());
                    }
                    else
                    {
                        cfgRetryOnNextPoll("SERVO REPLAY");   // #1112
                    }
                }
            }
            else if (out_pending_command == SERVO_REPLAY_STOP)
            {
                servo_replay_active = false;
                servo_control.stowControl();
                servo_control.resetPID();
                // #1770: keep the stow driven long enough to reach neutral
                // before the pad relaxes it, which it now does with servo
                // control off too.
                servo_pad_wake_until_ms = now_ms + config::SERVO_PAD_TRIM_WAKE_MS;
                ESP_LOGI(TAG, "[SERVO REPLAY] Stopped - servos stowed, wake armed");
            }
            else if (out_pending_command == RECOVERY_END_PENDING)
            {
                // #1176 step 6: the operator's manual end of a restored flight.
                //
                // The FC decides, not the OC, because only the FC can see the
                // interlock — and the condition is POSITIVE stillness, not the
                // absence of an Open verdict. "Not Open" is the pre-decision
                // state: a genuine restored flight sits in it for seconds after
                // every restore, and for an entire descent when the barometer
                // is dead. Accepting there would let a ground station end a
                // real flight while its deployments were still outstanding.
                //
                // The only effect is to set a one-shot. Everything else is left
                // to the existing LANDED transition, so a delivery that arrives
                // late simply finds rocket_state != INFLIGHT and does nothing.
                if (!recovery_gate_active || rocket_state != INFLIGHT)
                {
                    ESP_LOGW(TAG, "[RECOVERY] End-restored-flight refused: this "
                                  "is not a restored flight in progress "
                                  "(gate_active=%d state=%u)",
                             (int)recovery_gate_active, (unsigned)rocket_state);
                }
                else if (!RecoveryArmGate::overrideAllowed(recovery_arm_state,
                                                           time_ms()))
                {
                    ESP_LOGE(TAG, "[RECOVERY] End-restored-flight REFUSED — the "
                                  "vehicle is not demonstrably still (verdict=%u, "
                                  "still for %lu ms). If it really is on the "
                                  "ground, wait and retry.",
                             (unsigned)recovery_arm_state.verdict,
                             (unsigned long)RecoveryArmGate::stillMs(
                                 recovery_arm_state, time_ms()));
                }
                else
                {
                    recovery_override_requested = true;
                    ESP_LOGW(TAG, "[RECOVERY] Operator ended the restored flight "
                                  "— stillness confirmed; going to LANDED");
                }
            }
            else
            {
                ESP_LOGW(TAG, "[I2C RX] Unknown pending command: 0x%02X",
                         (unsigned)out_pending_command);
            }
            // NOTE: do NOT clear out_pending_command here — it mirrors the OC's
            // reported command and is cleared by the next poll when the OC
            // reports 0.  Clearing it here would defeat the dedup (see above).
        }

        // Release exclusive bus access now that the query exchange and any
        // follow-up config reads (readConfigFrame) are complete.  The take is
        // in the poll block and #1112 keeps the dispatch on that same pass, so
        // the give pairs with it by construction.
        if (oc_polled)
        {
            xSemaphoreGive(i2c_bus_mutex);
        }
        TR_LP_LAP(CMD);

        // ==========================================================================
        // SECTION: Pad calibration completion (#1114)
        // ==========================================================================
        // The IMU poll task is measuring the window GYRO_CAL_CMD posted above
        // while this loop keeps flying.  Collect the answer here, once per
        // pass — or drop the window the moment the rocket stops being on the
        // pad.  launch_flag is the detector's own verdict; rocket_state
        // covers a launch it did not call (a sim, a restored flight).  Either
        // way the calibrator is being fed motion, so its answer is discarded
        // unseen and the previous calibration stays live.  Until #1114 the
        // flight task sat inside the calibrator for the whole window: a motor
        // lit during an on-pad cal was a boost nobody sampled — no launch
        // detect, no INFLIGHT, no deployment.
        if (sensor_collector.calibrationInProgress())
        {
            const char* cal_cancel =
                sensor_cal::refusal(rocket_state, kinematics.launch_flag);
            if (cal_cancel != nullptr)
            {
                sensor_collector.cancelCalibration();
                ESP_LOGW(TAG, "[CAL] Sensor calibration CANCELLED: %s — previous calibration kept",
                         cal_cancel);
                publishSensorCalFromNVS();
                padCalNoteEnd(PAD_CAL_REFUSED);
            }
            else
            {
                switch (sensor_collector.pollCalibration())
                {
                    case SensorCalPoll::Committed:
                        sensor_converter.setHighGBias(sensor_collector.hg_bias_x,
                                                      sensor_collector.hg_bias_y,
                                                      sensor_collector.hg_bias_z);
                        // Propagate bias to OutComputer via status query payload
                        out_status_query_data.hg_bias_x_cmss = encodeHgBiasCmss(sensor_collector.hg_bias_x);
                        out_status_query_data.hg_bias_y_cmss = encodeHgBiasCmss(sensor_collector.hg_bias_y);
                        out_status_query_data.hg_bias_z_cmss = encodeHgBiasCmss(sensor_collector.hg_bias_z);
                        // Persist to NVS — high-g bias + gyro zero-rate bias (#132).
                        prefs.begin("cal", false);
                        prefs.putFloat("hgbx", sensor_collector.hg_bias_x);
                        prefs.putFloat("hgby", sensor_collector.hg_bias_y);
                        prefs.putFloat("hgbz", sensor_collector.hg_bias_z);
                        prefs.putUChar("hgsrc", HG_BIAS_SRC_PAD);
                        prefs.putShort("gx", sensor_collector_hw.gyro_cal_x);
                        prefs.putShort("gy", sensor_collector_hw.gyro_cal_y);
                        prefs.putShort("gz", sensor_collector_hw.gyro_cal_z);
                        prefs.end();
                        ESP_LOGI(TAG, "[CAL] Sensor calibration complete (saved to NVS)");
                        publishSensorCalFromNVS();
                        padCalNoteEnd(PAD_CAL_DONE);
                        break;
                    case SensorCalPoll::Rejected:
                        // The previous offsets are untouched, so the
                        // converter, the OC payload and NVS already hold what
                        // the rocket is using — nothing to re-apply, nothing
                        // to save.  Publish so the app's pending snapshot
                        // resolves; the frame carries no failure field, so it
                        // reads as a re-send of the old calibration there.
                        ESP_LOGE(TAG, "[CAL] Sensor calibration FAILED — previous calibration kept "
                                      "(the SENSORS log above says why)");
                        publishSensorCalFromNVS();
                        padCalNoteEnd(PAD_CAL_REJECTED);
                        break;
                    default:
                        break;   // Running: nothing to do this pass
                }
            }
        }

        // #1600 phase 5: the pad calibration's progress, to the app
        publishPadCalStatus(millis());

        TR_LP_LAP(PAD_CAL);

        // ==========================================================================
        // SECTION: Kinematic checks and sensor health
        // ==========================================================================
        // Kinematic checks.  Issue #216 — skip during MAG_CALIBRATION: the
        // user is physically tumbling the rocket on the bench, so a vigorous
        // shake would otherwise spike `accel_norm` past the launch threshold
        // and latch `kinematics.launch_flag = true`.  That flag survives the
        // exit transition back to READY and would re-trigger PRELAUNCH ->
        // INFLIGHT on the very next PRELAUNCH tick.  We also clear bmp_new
        // and gps_new here to keep them from accumulating during cal — same
        // semantics as if the evaluator had consumed them.
        if (rocket_state != MAG_CALIBRATION)
        {
            // #257: per-sensor health for the adaptive apogee quorum + Layer-2
            // backstop.  baro_healthy = last sample finite and in a plausible
            // range (the range test also rejects NaN/Inf, which compare false)
            // and not stale — have_bmp_si latches once (#259) so it is not a
            // freshness signal by itself.  ekf_healthy = filter initialized and
            // reporting no recent divergence (TR_GpsInsEKF::isHealthy()).
            constexpr uint32_t BARO_STALE_TIMEOUT_US = 500000u;  // 0.5 s -> dead
            const bool baro_healthy =
                have_bmp_si &&
                baroPressureInRange(bmp_latest_si.pressure) &&  // 25-125 kPa (#257)
                (uint32_t)(time_us() - bmp_latest_si.time_us) < BARO_STALE_TIMEOUT_US;
            // Fresh and positive whatever its range (NaN compares false): the
            // barometer still reads, above its 25 kPa floor too (V10
            // pre-flight review; the quiescence landing path and #1707).
            const bool baro_reading_fresh =
                have_bmp_si && bmp_latest_si.pressure > 0.0f &&
                (uint32_t)(time_us() - bmp_latest_si.time_us) < BARO_STALE_TIMEOUT_US;
            // The gnss-sdr-dev board's own fix (4001 sub-type 2) comes once a
            // second in the measurements mode it flies in, against the u-blox's
            // 18 Hz: GnssAscentGate's 500 ms fix gap and the GPS voter's 500 ms
            // freshness never let it qualify or count (V10 pre-flight review).
            const bool gnss_fix_once_a_second =
                sensor_collector_hw.gnssType() == GNSS_TYPE_SDR
#if TR_RAW_NAV_AUTO
                || RAW_IS_SDR   // remembered and flown on before it is heard
#endif
                ;
            kinematics.setGpsApogeeFreshMs(gnss_fix_once_a_second ? 1500u : 500u);
            // Two of the board's once-a-second fixes, not four: above the
            // barometer's range GNSS is one of the two sensors left, and four
            // would put the call 3-4 s after apogee (the owner's bar is 2 s).
            kinematics.setGpsApogeeCountHi(gnss_fix_once_a_second ? 2u : 4u);
            const bool ekf_healthy = ekf_initialized && ekf.isHealthy();

            // #259 applied to launch detection.  ism6_latest_si RETAINS its last
            // converted value when the drain yields no new sample (main.cpp
            // ISM6 block), and have_ism6_si latches on first read and never
            // clears — so a frozen IMU re-presents the same accel every tick.
            // For the #258 accel-only launch fallback that is the difference
            // between "250 ms of sustained >3 g" and "ONE sample above 3 g,
            // then a freeze": launch_count_hi would run to the threshold with no
            // further physical stimulus and latch launch_flag.  That path is now
            // load-bearing (it is the only live launch detector with a dead baro,
            // and it promotes straight out of INITIALIZATION), so gate it on the
            // same freshness test burnout detection already uses below.
            //
            // Gate the ARGUMENT, not accel_norm itself: accel_norm also feeds
            // deploymentDetectStep() and the telemetry/log field, which must keep
            // reporting the last known value rather than a synthetic zero.
            // 0.0f fails the >20 m/s2 test and takes the counter-zeroing branch,
            // i.e. exactly "no launch evidence from a stale IMU".
            constexpr uint32_t IMU_STALE_TIMEOUT_US = 100000u;  // 0.1 s (~1 kHz IMU)
            const bool ism6_fresh_kc = have_ism6_si &&
                (uint32_t)(time_us() - ism6_latest_si.time_us) < IMU_STALE_TIMEOUT_US;

            // GnssAscentGate: has GNSS qualified yet?  Decided here, before the
            // apogee vote below reads it.  Inputs: the receiver's latest record
            // (whatever the EKF does with it), the barometer this block just
            // judged, and the filter's own altitude above the same datum.
            {
                constexpr uint32_t GNSS_ADMIT_STALE_US = 2000000u;  // as the deploy backstop
                GnssAscentGate::Inputs ga;
                ga.now_ms         = now_ms;
                ga.in_flight      = (rocket_state == INFLIGHT);
                ga.burnout        = burnout_detected;
                ga.apogee         = kinematics.apogee_flag || pyro_apogee_detected;
                // #1763: the same test the apogee and landing votes count a
                // record on (gnss_fix_policy.h), so GNSS is admitted and votes
                // on the same bar.
                ga.gnss_fix_ok    = have_gnss_si &&
                                    gnss_fix::usable(gnss_latest_si.fix_mode, gnss_latest_si.num_sats,
                                                     config::GNSS_MIN_SATS) &&
                                    (uint32_t)(time_us() - gnss_latest_si.time_us) <
                                        GNSS_ADMIT_STALE_US;
                // The receiver's own fix time names a fix (the loop re-reads the
                // same one ~25 times, as EkfGnssFeed keys on); +1 keeps 0 = none.
                ga.gnss_fix_id    = ((uint32_t)gnss_latest_si.minute * 60u +
                                     gnss_latest_si.second) * 1000u +
                                    gnss_latest_si.milli_second + 1u;
                ga.gnss_agl_m     = (float)(gnss_latest_si.alt - ref_alt_m);
                ga.gnss_vel_u_mps = (float)gnss_latest_si.vel_u;
                ga.baro_healthy   = baro_healthy;
                ga.baro_above_range = baro_reading_fresh && baroAboveRange(bmp_latest_si.pressure);
                ga.baro_locked    = mach_locked_out;
                ga.baro_agl_m     = pressure_altitude_m;
                ga.baro_rate_mps  = kinematics.d_alt_est_;
#if TR_RAW_NAV_AUTO
                // the one image: the raw filter's rule below when it flies,
                // the auto image's with GpsInsEKF
                ga.ekf_valid      = !RAW_ON && ekf_healthy;
#elif TR_RAW_NAV_P4
                // The navigation filter fuses this same receiver's
                // measurements, so agreeing with it is no check on the
                // receiver: the GPS vote is admitted against the barometer only
                ga.ekf_valid      = false;
#else
                ga.ekf_valid      = ekf_healthy;
#endif
                ga.ekf_agl_m      = imu_pos[2];

                const GnssAscentGate::Phase was_phase = gnss_admit_state.phase;
                const bool was_stuck = gnss_admit_state.baro_stuck;
                GnssAscentGate::Config ga_cfg;
                if (gnss_fix_once_a_second) ga_cfg.max_fix_gap_ms = 1500;   // two fixes a second apart
                GnssAscentGate::step(gnss_admit_state, ga, ga_cfg);

                const float t_flight_s = (float)(now_ms - launch_time_millis) * 1e-3f;
                if (was_stuck != gnss_admit_state.baro_stuck)
                {
                    if (gnss_admit_state.baro_stuck)
                        ESP_LOGW(TAG, "[BARO] Judged stuck at T+%.2f s: flat while GNSS "
                                      "climbs at %.1f m/s — the EKF stops fusing it, "
                                      "and it casts no apogee vote for the rest of the flight",
                                 (double)t_flight_s, (double)ga.gnss_vel_u_mps);
                    else
                        ESP_LOGI(TAG, "[BARO] No longer judged stuck at T+%.2f s — "
                                      "fused again (still no apogee vote, #1764)", (double)t_flight_s);
                }
                if (was_phase != gnss_admit_state.phase &&
                    gnss_admit_state.phase == GnssAscentGate::Phase::Admitted)
                {
                    switch (gnss_admit_state.reason)
                    {
                        case GnssAscentGate::Reason::BaroStuck:
                            ESP_LOGW(TAG, "[GNSS] Vertical admitted to the EKF at T+%.2f s: "
                                          "the barometer is stuck, GNSS is the reference",
                                     (double)t_flight_s);
                            break;
                        case GnssAscentGate::Reason::AboveBaro:
                            ESP_LOGW(TAG, "[GNSS] Vertical admitted at T+%.2f s with no cross-check: "
                                          "the barometer is lost to altitude (under 25 kPa, #1707)",
                                     (double)t_flight_s);
                            break;
                        case GnssAscentGate::Reason::FilterAgreed:
                            ESP_LOGI(TAG, "[GNSS] Vertical admitted to the EKF at T+%.2f s: "
                                          "agreed with the filter's own altitude for 1 s "
                                          "(%+.1f m, band %.1f m; barometer could not vouch)",
                                     (double)t_flight_s,
                                     (double)gnss_admit_state.admitted_diff_m,
                                     (double)gnss_admit_state.admitted_band_m);
                            break;
                        default:
                            ESP_LOGI(TAG, "[GNSS] Vertical admitted to the EKF at T+%.2f s: "
                                          "agreed with the barometer for 1 s (%+.1f m, band %.1f m)",
                                     (double)t_flight_s,
                                     (double)gnss_admit_state.admitted_diff_m,
                                     (double)gnss_admit_state.admitted_band_m);
                            break;
                    }
                }
            }

            // The apogee vote by sensor: the accelerometer's and the gyro's
            // own estimates.  Pitch votes only solidly in the atmosphere:
            // below the barometer's range, by the barometer while it reads,
            // else by the IMU's height over the pad's pressure altitude.
            TR_KinematicChecks::InertialVote inertial_vote;
            inertial_vote.in_use    = config::APOGEE_VOTE_BY_SENSOR;
            inertial_vote.healthy   = inertial_vert.healthy();
            inertial_vote.vz_up_mps = inertial_vert.vzUp();
            inertial_vote.height_m  = inertial_vert.heightM();
            inertial_vote.pitch_rad = inertial_vert.pitchRad();
            {
                const float pad_msl_m = ground_pressure_pa > 0.0f
                    ? 44330.0f * (1.0f - powf(ground_pressure_pa / 101325.0f, 1.0f / 5.255f))
                    : 0.0f;
                // #1755: the pitch is rocket +X's elevation, so an AUTO frame
                // the thrust axis disproved (a reversed +X reads -90 deg from
                // the start) has no pitch to vote with.
                inertial_vote.pitch_may_vote =
                    !orient_frame_disproved &&
                    (baro_reading_fresh ? !baroAboveRange(bmp_latest_si.pressure)
                                        : (pad_msl_m + inertial_vert.heightM() < config::PITCH_VOTE_CEILING_MSL_M));
            }
            const bool single_was = kinematics.apogee_single_sensor_flag;

#if TR_RAW_NAV_P4
            // The raw vote guard (raw_vote_guard.h): after burnout and before
            // apogee, a filter whose vertical velocity reads 10 m/s below the
            // barometer's climb rate for a second -- with a barometer that can
            // vouch (GnssAscentGate's verdict on it too), not mach-locked --
            // casts no velocity or pitch vote for the rest of the flight.
            // Stepped after GnssAscentGate, on the rate it read: the previous
            // pass's, about 1 ms old. (The one image: when the raw filter
            // flies; with GpsInsEKF the guard never latches, as the auto
            // image has none.)
            RAW_NAV_WHEN(RAW_ON)
            {
                RawVoteGuard::Inputs gi;
                gi.now_ms           = now_ms;
                gi.after_burnout    = burnout_detected;
                gi.apogee           = kinematics.apogee_flag || pyro_apogee_detected;
                gi.baro_healthy     = GnssAscentGate::baroFusable(gnss_admit_state, baro_healthy);
                gi.mach_locked      = mach_locked_out;
                gi.filter_healthy   = ekf_healthy;
                gi.filter_vz_up_mps = imu_vel[2];
                gi.baro_rate_mps    = kinematics.d_alt_est_;
                const bool was_withheld = raw_guard.latched;
                RawVoteGuard::step(raw_guard, gi);
                if (!was_withheld && raw_guard.latched)
                    ESP_LOGE(TAG, "[RAWGNSS] raw vote guard latched at T+%.2f s: the filter's vertical velocity "
                                  "%+.1f m/s against the barometer's %+.1f m/s for 1 s -- %s",
                             (double)((float)(now_ms - launch_time_millis) * 1e-3f),
                             (double)gi.filter_vz_up_mps, (double)gi.baro_rate_mps,
                             config::RAW_VOTE_GUARD_ACTS
                                 ? "its velocity and pitch cast no apogee vote for the rest of the flight"
                                 : "log only: its votes are still cast (config::RAW_VOTE_GUARD_ACTS)");
            }
            // Only the votes: control, GnssAscentGate and telemetry keep ekf_healthy
            const bool ekf_may_vote = ekf_healthy && !(config::RAW_VOTE_GUARD_ACTS && raw_guard.latched);
            // KEEP IN STEP with the #else copy below (every other image's):
            // the two differ only in ekf_may_vote for ekf_healthy, and an
            // argument changed in one must change in the other.
            kinematics.kinematicChecks(pressure_altitude_m,
                                       ism6_fresh_kc ? accel_norm : 0.0f,
                                       imu_pos,
                                       imu_vel,
                                       roll_rate_dps,
                                       bmp_new_for_kf,
                                       (float)gnss_latest_si.alt,
                                       gps_new_for_kc,
                                       imu_rpy[1],
                                       burnout_detected,
                                       mach_locked_out,
                                       (float)gnss_latest_si.vel_u,
                                       ekf_may_vote,
                                       baro_healthy,
                                       ism6_fresh_kc,    // #1108 imu_healthy
                                       // GnssAscentGate: no apogee vote until admitted
                                       GnssAscentGate::gnssVotes(gnss_admit_state),
                                       baro_reading_fresh,
                                       &inertial_vote,
                                       // #1764: no apogee vote once judged stuck this flight
                                       GnssAscentGate::baroVotes(gnss_admit_state));
#if TR_RAW_NAV_RIG_REPLAY
            // The rig replay of the mosaic-only image: the navigation state
            // the voters just read, its attitude too, at the replayed flight's
            // own time -- 50 a second from launch to burnout, 10 a second
            // after, once a second on the ground -- so a run's console alone
            // scores the flight phase by phase against its truth
            // (tools/rig_replay/score_v9.py). The votes: velocity, barometer,
            // GPS, pitch; then the call and the backstop.
            if (sensor_collector.isReplay())
            {
                // Each change of a voter, the call, the backstop, burnout,
                // the GNSS admission, the guard, the transonic lockout or the
                // vote's own guard, at the replay's time: a vote can last
                // 6 ms (a leaky counter's 6 counts at the loop's rate), which
                // the sampled line below can miss, so G5's hard bar and each
                // voter's latency are judged from these. At most 50 a second;
                // the next printed says how many changes were not.
                {
                    const uint16_t flags = (kinematics.vel_u_apogee_flag ? 0x001u : 0u) |
                                           (kinematics.alt_apogee_flag ? 0x002u : 0u) |
                                           (kinematics.gps_apogee_flag ? 0x004u : 0u) |
                                           (kinematics.pitch_apogee_flag ? 0x008u : 0u) |
                                           (kinematics.apogee_flag ? 0x010u : 0u) |
                                           (kinematics.apogee_backstop_flag ? 0x020u : 0u) |
                                           (burnout_detected ? 0x040u : 0u) |
                                           (gnss_admit_state.phase == GnssAscentGate::Phase::Admitted ? 0x080u : 0u) |
                                           (raw_guard.latched ? 0x100u : 0u) | (mach_locked_out ? 0x200u : 0u) |
                                           (ekf_may_vote ? 0x400u : 0u) |
                                           (kinematics.apogee_single_sensor_flag ? 0x800u : 0u) |
                                           (inertial_vote.healthy ? 0x1000u : 0u) |
                                           (inertial_vote.pitch_may_vote ? 0x2000u : 0u);
                    static uint16_t replay_flags = 0;
                    static uint32_t vote_window_ms = 0, vote_lines = 0, vote_unprinted = 0;
                    if (flags != replay_flags)
                    {
                        replay_flags = flags;
                        if (now_ms - vote_window_ms >= 1000u)
                        {
                            vote_window_ms = now_ms;
                            vote_lines = 0;
                        }
                        if (vote_lines < 50u)
                        {
                            vote_lines++;
                            // the replay's time now: the change is this pass's
                            double vt = 0.0;
                            const bool have_vt = sensor_collector.replayTAt(time_us(), vt);
                            ESP_LOGI(TAG, "[REPLAY-VOTE] t=%+.4f%s st=%u votes=%d%d%d%d call=%d backstop=%d burnout=%d "
                                          "gps_admitted=%d guard=%d mach=%d vote=%d unprinted=%lu "
                                          "single=%d imu=%d pitch_votes=%d",
                                     vt, have_vt ? "" : "(pad, no clock)", (unsigned)rocket_state,
                                     (flags & 0x001u) ? 1 : 0, (flags & 0x002u) ? 1 : 0, (flags & 0x004u) ? 1 : 0,
                                     (flags & 0x008u) ? 1 : 0, (flags & 0x010u) ? 1 : 0, (flags & 0x020u) ? 1 : 0,
                                     (flags & 0x040u) ? 1 : 0, (flags & 0x080u) ? 1 : 0, (flags & 0x100u) ? 1 : 0,
                                     (flags & 0x200u) ? 1 : 0, (flags & 0x400u) ? 1 : 0,
                                     (unsigned long)vote_unprinted,
                                     (flags & 0x800u) ? 1 : 0, (flags & 0x1000u) ? 1 : 0, (flags & 0x2000u) ? 1 : 0);
                            vote_unprinted = 0;
                        }
                        else
                        {
                            vote_unprinted++;
                        }
                    }
                }
                static uint32_t replay_nav_ms = 0;
                const uint32_t nav_every_ms =
                    rocket_state != INFLIGHT ? 1000u
                    : (!burnout_detected && now_ms - launch_time_millis < 5000u) ? 20u : 100u;
                if (now_ms - replay_nav_ms >= nav_every_ms)
                {
                    replay_nav_ms = now_ms;
                    SensorCollectorSim::ReplayStatus rs;
                    sensor_collector.replayStatus(rs);
                    // at the state's own instant: the IMU tick it was carried
                    // to, the window's middle, a pass behind the loop's clock
                    // every other pass -- ~1 ms, 0.1-0.2 m/s in boost
                    uint32_t state_us = 0;
                    double nt = 0.0;
                    const bool have_nt = ekf.stateTimeUs(state_us) && sensor_collector.replayTAt(state_us, nt);
                    float q[4];
                    ekf.getQuaternion(q);
                    ESP_LOGI(TAG, "[REPLAY-NAV] t=%+.4f%s st=%u ekf=%d vote=%d q=(%.5f,%.5f,%.5f,%.5f) "
                                  "pos=(%.2f,%.2f,%.2f) vel=(%.3f,%.3f,%.3f) baro=(%.2f,%+.2f) gps_vu=%+.2f "
                                  "votes=%d%d%d%d call=%d backstop=%d burnout=%d gps_admitted=%d guard=%d mach=%d "
                                  "imu_vz=%+.2f imu_h=%.1f imu_pitch=%+.1f imu=%u pitch_votes=%d single=%d",
                             have_nt ? nt : (double)rs.t_s, (have_nt || rs.have_t) ? "" : "(pad, no clock)",
                             (unsigned)rocket_state, ekf_healthy ? 1 : 0, ekf_may_vote ? 1 : 0,
                             (double)q[0], (double)q[1], (double)q[2], (double)q[3],
                             (double)imu_pos[0], (double)imu_pos[1], (double)imu_pos[2],
                             (double)imu_vel[0], (double)imu_vel[1], (double)imu_vel[2],
                             (double)pressure_altitude_m, (double)kinematics.d_alt_est_,
                             (double)gnss_latest_si.vel_u,
                             kinematics.vel_u_apogee_flag ? 1 : 0, kinematics.alt_apogee_flag ? 1 : 0,
                             kinematics.gps_apogee_flag ? 1 : 0, kinematics.pitch_apogee_flag ? 1 : 0,
                             kinematics.apogee_flag ? 1 : 0, kinematics.apogee_backstop_flag ? 1 : 0,
                             burnout_detected ? 1 : 0,
                             gnss_admit_state.phase == GnssAscentGate::Phase::Admitted ? 1 : 0,
                             raw_guard.latched ? 1 : 0, mach_locked_out ? 1 : 0,
                             (double)inertial_vote.vz_up_mps, (double)inertial_vote.height_m,
                             (double)(inertial_vote.pitch_rad * 57.29578f), (unsigned)inertial_vert.state(),
                             inertial_vote.pitch_may_vote ? 1 : 0, kinematics.apogee_single_sensor_flag ? 1 : 0);
                    // A replay image on a real sky: every epoch outside the
                    // rig file's span for 10 min. It plays a canned pad for
                    // ever and never sees a real launch -- the flight image
                    // belongs on this board
                    static uint32_t real_sky_warn_ms = 0;
                    if (rs.clock_state == sim_replay::ReplayClock::kWaiting && rs.outside > 0 && now_ms > 600000u &&
                        now_ms - real_sky_warn_ms >= 60000u)
                    {
                        real_sky_warn_ms = now_ms;
                        ESP_LOGE(TAG, "[REPLAY] a RIG REPLAY image on a real sky: %lu epochs outside the rig file's "
                                      "span and none in it -- this image plays a canned pad and never sees a real "
                                      "launch; flash the flight image",
                                 (unsigned long)rs.outside);
                    }
                }
            }
#endif
#else
            // KEEP IN STEP with the TR_RAW_NAV_P4 copy above: it passes
            // ekf_may_vote (the raw vote guard) where this passes ekf_healthy,
            // and nothing else differs.
            kinematics.kinematicChecks(pressure_altitude_m,
                                       ism6_fresh_kc ? accel_norm : 0.0f,
                                       imu_pos,
                                       imu_vel,
                                       roll_rate_dps,
                                       bmp_new_for_kf,
                                       (float)gnss_latest_si.alt,
                                       gps_new_for_kc,
                                       imu_rpy[1],
                                       burnout_detected,
                                       mach_locked_out,
                                       (float)gnss_latest_si.vel_u,
                                       ekf_healthy,
                                       baro_healthy,
                                       ism6_fresh_kc,    // #1108 imu_healthy
                                       // GnssAscentGate: no apogee vote until admitted
                                       GnssAscentGate::gnssVotes(gnss_admit_state),
                                       baro_reading_fresh,
                                       &inertial_vote,
                                       // #1764: no apogee vote once judged stuck this flight
                                       GnssAscentGate::baroVotes(gnss_admit_state));
#endif
            if (!single_was && kinematics.apogee_single_sensor_flag)
                ESP_LOGW(TAG, "[APOGEE] called by one sensor alone, none other available: the accelerometer "
                              "%s (%+.1f m/s), GNSS %+.1f m/s, the barometer %s",
                         inertial_vote.healthy ? "in" : "out", (double)inertial_vote.vz_up_mps,
                         (double)gnss_latest_si.vel_u,
                         GnssAscentGate::baroVotes(gnss_admit_state) ? "unhealthy or above its range"
                                                                     : "judged stuck (#1764)");
#if ((defined(TR_GNSS_DRIVER_AUTO) && TR_GNSS_DRIVER_AUTO) || (defined(TR_GNSS_DRIVER_SDR) && TR_GNSS_DRIVER_SDR)) && !(defined(TR_BENCH_SDR_AID) && TR_BENCH_SDR_AID)
            // The gnss-sdr-dev board's ignition cue (sdr_phase_policy.h
            // IgnitionCue), on the launch detector's own argument: the
            // specific force's magnitude, 0 from a stale IMU. Read only by
            // sdrPhaseStep, which sends the board a boost from it before the
            // launch flag latches (its loops alone: nothing here reads it).
            sdr_ignition_cue.step(now_ms, ism6_fresh_kc ? accel_norm : 0.0f);
#endif
            TR_LP_LAP(KINEMATICS);

            // #834 item 4: step the main-deploy gate here, where baro_healthy
            // is in scope.  servicePyroChannels() runs LATER in this same pass
            // and only reads the published Inputs, so the gate's view of
            // pyro_apogee_detected is one tick (~1 ms at 1 kHz) stale — which
            // only ever delays the first eligible tick, never advances it.
            {
                MainDeployGate::Inputs& g = main_deploy_in;
                g.now_ms           = now_ms;
                g.apogee           = pyro_apogee_detected;
                g.impact_flag      = kinematics.impact_flag;
                g.quiescent_flag   = kinematics.quiescent_flag;
                g.baro_healthy     = baro_healthy;
                g.baro_alt_m       = kinematics.alt_est;
                g.baro_rate_mps    = kinematics.d_alt_est_;

                // GNSS backstop input.  ref_alt_m is the pad datum (a running
                // mean of Gate-3 fixes, frozen at launch), so this is AGL in
                // the same frame as the operator's threshold.  ref_pos_count
                // is load-bearing, not decorative: an under-converged pad
                // average has been measured 132 m off, which would sail
                // straight through the gate's margin and fire the main early.
                constexpr uint32_t GNSS_STALE_TIMEOUT_US = 2000000u;  // 2 s @ ~10 Hz
                const uint32_t gnss_age_us =
                    (uint32_t)(time_us() - gnss_latest_si.time_us);
                g.gnss_ok = have_gnss_si && have_ref_pos &&
                            ref_pos_count >= config::MAIN_DEPLOY_REF_MIN_FIXES &&
                            gnss_latest_si.fix_mode >= 3 &&
                            gnss_latest_si.num_sats >= config::GNSS_MIN_SATS &&
                            gnss_age_us < GNSS_STALE_TIMEOUT_US;
                g.gnss_vel_u_mps = (float)gnss_latest_si.vel_u;
                // Doppler-propagate the fix to now so receiver latency drops
                // out of the error budget instead of being paid for in margin.
                g.gnss_agl_m = (float)(gnss_latest_si.alt - ref_alt_m) +
                               g.gnss_vel_u_mps * ((float)gnss_age_us * 1e-6f);
                // #1761: which fix, and how old, so the gate can require a run
                // of consistent fixes before the backstop may fire. The
                // receive timestamp changes with every fix.
                g.gnss_fix_id     = gnss_latest_si.time_us;
                g.gnss_fix_age_ms = gnss_age_us / 1000u;

                MainDeployGate::step(main_deploy_state, g);

                // #1176: step the recovery arming interlock from the same
                // block, on the same already-computed health predicates.
                // Only meaningful on a boot that restored a flight.
                if (recovery_gate_active)
                {
                    RecoveryArmGate::Inputs r;
                    r.now_ms            = now_ms;
                    r.flight_elapsed_ms = now_ms - launch_time_millis;
                    r.baro_healthy      = baro_healthy;
                    r.baro_rate_mps     = kinematics.d_alt_est_;
                    // Gate on FRESHNESS, not merely on a sample existing:
                    // ism6_latest_si retains its last value when the drain
                    // yields nothing, so a frozen IMU would otherwise
                    // re-present one large sample forever and hold an arm
                    // open. Same reasoning as the #258 launch-detect gate.
                    r.imu_fresh         = ism6_fresh_kc;
                    r.accel_norm_ms2    = ism6_fresh_kc ? accel_norm : 0.0f;
                    // Roll axis only — that is what is computed in this scope,
                    // and it is the axis a vehicle under a drogue actually
                    // spins about. A pitch/yaw tumble is therefore invisible to
                    // the spin arm; the other arms cover those cases.
                    r.gyro_norm_dps     = ism6_fresh_kc ? fabsf(roll_rate_dps)
                                                        : 0.0f;
                    r.gnss_ok           = g.gnss_ok;
                    r.gnss_vel_u_mps    = g.gnss_vel_u_mps;
                    r.quiescent_flag    = kinematics.quiescent_flag;

                    const RecoveryArmGate::Verdict prev =
                        recovery_arm_state.verdict;
                    RecoveryArmGate::step(recovery_arm_state, r);

                    if (prev != recovery_arm_state.verdict)
                    {
                        if (RecoveryArmGate::armingPermitted(recovery_arm_state))
                        {
                            ESP_LOGW(TAG, "[RECOVERY] Flight CONFIRMED by live "
                                          "evidence (%s) — deployment channels "
                                          "released",
                                     RecoveryArmGate::armName(
                                         recovery_arm_state.opened_by));
                        }
                        else if (RecoveryArmGate::refuted(recovery_arm_state))
                        {
                            ESP_LOGE(TAG, "[RECOVERY] Restored flight REFUTED — "
                                          "the vehicle is not flying. Ending the "
                                          "flight; deployment channels never "
                                          "armed.");
                        }
                    }
                    // #1776: a restore whose snapshot has no burnout (the
                    // flight token's launch-edge frame, #1717) latches it once
                    // the gate is Open and this boot's own sensors show the
                    // vehicle past thrust: a held barometric descent or free
                    // fall, with the specific force held under 2 g.  Without
                    // it, a section hanging nose-up under the drogue reads
                    // +1 g on its axis, the live detector below never
                    // latches, and neither the apogee vote nor (with a healthy
                    // IMU) the barometer backstop ever runs.  Latched here, the
                    // vote reads it from the next pass, as it reads the live
                    // detector's.
                    const RestoredBurnout::Evidence rb =
                        RestoredBurnout::step(restored_burnout_state, !burnout_detected,
                                              recovery_arm_state, r);
                    if (rb != RestoredBurnout::Evidence::None)
                    {
                        burnout_detected = true;
                        burnout_time_ms  = now_ms;
                        ESP_LOGW(TAG, "[RECOVERY] Burnout latched on this boot's evidence (%s, "
                                      "under 2 g): the apogee vote runs (#1776)",
                                 RestoredBurnout::evidenceName(rb));
                    }
                    // Hand the restored apogee over only once Open has
                    // persisted. Latched: a later lull must not withdraw it
                    // mid-descent.
                    if (!recovery_apogee_armed &&
                        RecoveryArmGate::apogeeArmed(recovery_arm_state, now_ms))
                    {
                        recovery_apogee_armed = true;
                        ESP_LOGW(TAG, "[RECOVERY] Restored apogee handed to the "
                                      "deployment triggers");
                    }
                }
            }

            // --- Recovery deployment detection ---
            // Stepped from the same block, once per loop pass, on the same
            // inputs — but with the RAW pressure altitude rather than the
            // filtered estimate: the rate gate inside kinematicChecks exists
            // to swallow ejection spikes, which are exactly the signal here.
            // Runs only INFLIGHT: on the ground the descent-collapse path
            // would read a stationary airframe as a canopy, and post-landing
            // the latch would be meaningless.
            if (rocket_state == INFLIGHT && !kinematics.alt_landed_flag)
            {
                static constexpr tr::DeploymentConfig kDeployCfg = {
                    config::DEPLOY_SHOCK_MS2,
                    config::DEPLOY_SHOCK_COUNT,
                    config::DEPLOY_BARO_STEP_M,
                    config::DEPLOY_COINCIDENCE_MS,
                    config::DEPLOY_BALLISTIC_MPS,
                    config::DEPLOY_CANOPY_MPS,
                    config::DEPLOY_CANOPY_COUNT,
                    config::DEPLOY_LAUNCH_LOCKOUT_MS,
                };
                const uint32_t t_since_launch = now_ms - launch_time_millis;
                if (tr::deploymentDetectStep(deployment_state, kDeployCfg,
                                             t_since_launch, accel_norm,
                                             pressure_altitude_m, bmp_new_for_kf,
                                             kinematics.d_alt_est_,
                                             burnout_detected))
                {
                    deployment_detected = true;
                    deployment_time_ms  = now_ms;
                    ESP_LOGI(TAG, "[DEPLOY] detected T+%.2f s (reason %s%s), alt %.0f m",
                             t_since_launch / 1000.0f,
                             (deployment_state.reason & tr::kDeployReasonShockBaro)
                                 ? "shock+baro " : "",
                             (deployment_state.reason & tr::kDeployReasonDescentCollapse)
                                 ? "descent-collapse" : "",
                             (double)kinematics.alt_est);
                    // Dynamic logging rate: nothing fast is left to capture
                    // under canopy, so step the ODR down. A no-op for a fixed
                    // rate setting.
                    if (imuRateIsDynamic(imu_rate_setting))
                    {
                        applyImuRateForFlightPhase();
                        ESP_LOGI(TAG, "[DEPLOY] IMU logging rate -> %u Hz (dynamic)",
                                 (unsigned)IMU_RATE_DYNAMIC_POST_HZ);
                    }
                }
            }
        }
        bmp_new_for_kf = false;
        gps_new_for_kc = false;

        pressure_alt_m = kinematics.alt_est;
        pressure_alt_rate_mps = kinematics.d_alt_est_;
        max_alt_m = kinematics.maxAltitudeReported();   // #1754: a restored maximum too
        max_speed_mps = kinematics.max_speed;

        // #452: periodic pre-flight settings snapshot.  Command-started bench
        // recordings never enter INFLIGHT, where the per-flight emissions
        // (#165/#418) live, so their logs contained no FlightSettingsData and
        // the exported .json had no fw sha / settings provenance.  The FC has
        // no signal for when the OC starts a logging session, so emit a copy
        // every 5 s outside INFLIGHT instead: any session picks one up within
        // seconds, idle copies churn out of the pre-launch ring harmlessly
        // (208 B per 5 s against an 86 KB/s link), and the in-flight schedule
        // is untouched.  Runs at loop level (not in the state machine) so
        // recordings made during ground/servo test modes get provenance too.
        {
            static uint32_t last_preflight_settings_ms = 0;
            if (rocket_state != INFLIGHT &&
                now_ms - last_preflight_settings_ms >= 5000U)
            {
                last_preflight_settings_ms = now_ms;
                sendFlightSettings();
            }
        }

        TR_LP_LAP(GATES);

        // ==========================================================================
        // SECTION: Test modes (ground, servo, replay)
        // ==========================================================================
        // #363 SAFETY: the state machine (and servicePyroChannels) live in the
        // `else` of the test-mode chain below, so a ground/servo/replay test
        // left active at launch would suppress PRELAUNCH->INFLIGHT and pyro
        // servicing for the ENTIRE flight -> no drogue/main, ballistic return.
        // kinematicChecks() still latches launch_flag while a test runs, so if
        // launch is detected with any test mode active, force the test off (and
        // stow) here as a failsafe so the flight logic takes over. A bench false
        // positive merely exits the test into READY/PRELAUNCH, which is safe.
        // #1137 item 5: qualified by post_flight_lockout. launch_flag is
        // LATCHED and never cleared for the rest of the session, so after
        // touchdown this block was still firing — cancelling any test the
        // operator started, ~5 ms in, with a log line claiming a launch.
        if (TestModeGatePolicy::launchFailsafeShouldCancel(
                kinematics.launch_flag,
                ground_test_active || servo_test_active || servo_replay_active,
                post_flight_lockout))
        {
            ESP_LOGW(TAG, "[SAFETY] Launch detected with a test mode active -- "
                          "clearing test mode so flight logic runs (#363)");
            // #1770: stow with servo control off too when a servo test or
            // replay was driving the fins -- the flight would otherwise keep
            // their last angles (ServoPadPolicy::stowOnCancel).  The wake
            // window keeps this pass's PRELAUNCH relax (servo control off, or
            // the pad relax) from cutting the stow before the fins reach
            // neutral; INFLIGHT never relaxes them, so they hold neutral until
            // the eject (#1768).
            const bool stow = ServoPadPolicy::stowOnCancel(servo_enabled, servo_test_active,
                                                           servo_replay_active);
            ground_test_active  = false;
            servo_test_active   = false;
            servo_replay_active = false;
            if (stow)
            {
                servo_control.stowControl();
                servo_pad_wake_until_ms = now_ms + config::SERVO_PAD_TRIM_WAKE_MS;
            }
        }

        // #1121: the same failsafe, for the fourth mode that suppresses the
        // flight. OTA_BEGIN is deliberately admitted in PRELAUNCH, and while
        // fc_ota_data_mode is set the I2S link is reversed to slave RX, the
        // sender task idles, loop_fc sleeps 5 ms a pass and the EKF tick is
        // hard-forced off. The flag is cleared in exactly two places — the
        // OTA_FINISH and OTA_ABORT branches — both reached only through the
        // OC's I2C command poll, and the poll gate stops polling the moment the
        // state machine reaches INFLIGHT. So a launch during an update left the
        // link reversed for the WHOLE flight: no telemetry, no logging, no EKF,
        // and the OC's own stall watchdog stages an abort the FC can never
        // fetch, leaving both ends configured as I2S slaves with nobody driving
        // BCLK. #363 covered the three test modes and said nothing about this
        // one.
        // #1137 item 5: the same qualifier, and here it fixes a live
        // regression this failsafe introduced on 2026-09-07. OTA_BEGIN
        // documents LANDED as admissible and neither app gates the button, so
        // from #1121 every FC update pushed to a landed board — including a
        // bench sim flown out to LANDED, which is how one would test it — was
        // aborted within ~5 ms of BEGIN.
        if (TestModeGatePolicy::launchFailsafeShouldCancel(
                kinematics.launch_flag, fc_ota_data_mode, post_flight_lockout))
        {
            ESP_LOGW(TAG, "[SAFETY] Launch detected during an OTA image session -- "
                          "aborting the update and restoring the telemetry link "
                          "(#1121)");
            (void)fc_ota_receiver.abort();
            fcRevertToTx();
        }

        TR_LP_LAP(TESTMODE);
        if (ground_test_active)
        {
            // Ground test behavior depends on control mode:
            //   Roll Only:      roll rate nulling only (same as boost phase)
            //   Roll+Guidance:  full attitude-hold + roll null (tests guidance pipeline)
            if (servo_enabled && have_ism6_si && ekf_initialized)
            {
                float pitch_fin = 0.0f;
                float yaw_fin   = 0.0f;

                if (guidance_enabled)
                {
                    // Full attitude-hold: tilt correction + roll null
                    float quat[4];
                    ekf.getQuaternion(quat);
                    float q0g = quat[0], q1g = quat[1];
                    float q2g = quat[2], q3g = quat[3];

                    float nose_north = 1.0f - 2.0f*(q2g*q2g + q3g*q3g);
                    float nose_east  = 2.0f*(q1g*q2g + q0g*q3g);

                    float K_tilt = config::GROUND_TEST_TILT_GAIN;
                    float a_cmd_n = -K_tilt * nose_north;
                    float a_cmd_e = -K_tilt * nose_east;
                    float a_cmd_ned[3] = { a_cmd_n, a_cmd_e, 0.0f };

                    // First column (r00/r10/r20 — body-forward axis) is unused
                    // here: a_cmd_ned has no down component, so only the right
                    // and down body projections below are needed.
                    float r01 = 2.0f*(q1g*q2g - q0g*q3g);
                    float r11 = 1.0f - 2.0f*(q1g*q1g + q3g*q3g);
                    float r21 = 2.0f*(q2g*q3g + q0g*q1g);
                    float r02 = 2.0f*(q1g*q3g + q0g*q2g);
                    float r12 = 2.0f*(q2g*q3g - q0g*q1g);
                    float r22 = 1.0f - 2.0f*(q1g*q1g + q2g*q2g);

                    float a_body_right = r01*a_cmd_ned[0] + r11*a_cmd_ned[1] + r21*a_cmd_ned[2];
                    float a_body_down  = r02*a_cmd_ned[0] + r12*a_cmd_ned[1] + r22*a_cmd_ned[2];

                    float accel_to_fin = config::GROUND_TEST_ACCEL_TO_FIN;
                    pitch_fin = accel_to_fin * a_body_down;
                    yaw_fin   = accel_to_fin * a_body_right;
                }
                // else: Roll Only — pitch_fin and yaw_fin stay 0

                // Roll rate nulling (both modes).
                // Apply a deadband on the measurement before the PID: on the
                // bench the fins have zero aerodynamic authority, so the PID
                // reacting to gyro noise causes the servos to vibrate the
                // board, which amplifies the noise into a limit-cycle
                // oscillation. The deadband breaks that positive-feedback
                // loop. Real rolling motion is orders of magnitude larger
                // than the deadband, so legitimate response is unaffected.
                float gyro_x_db = roll_rate_dps;
                if (fabsf(gyro_x_db) < config::GROUND_TEST_ROLL_RATE_DEADBAND_DPS)
                    gyro_x_db = 0.0f;
                float roll_fin_cmd = roll_rate_pid_standalone.computePID(
                    config::ROLL_RATE_SET_POINT, -gyro_x_db);
                // Publish the standalone PID output for telemetry — the
                // servo_control path isn't used here so its cached roll_cmd
                // would stay zero otherwise.
                last_external_roll_cmd_deg = roll_fin_cmd;

                // 4-fin mix via the configured fin layout (servo→azimuth + reverse).
                // #382: use the runtime clamp (app-tunable), not a compile-time
                // constant, so a bench test matches an app-tuned flight clamp.
                //
                // #1154 item 7: WHICH runtime clamp depends on the mode, because
                // the two ground-test modes shadow two different flight paths.
                // Roll+Guidance mirrors the in-flight guidance path, which mixes
                // through pn_max_fin_deg (15 deg default). Roll Only mirrors the
                // in-flight roll-only path, which is servo_control.control() —
                // that never reaches mixToFins, so its only clamp is the roll
                // PID's own max_cmd (20 deg default). Using pn_max_fin_deg for
                // both made the Roll Only bench gate saturate at 15 deg where
                // the flying rocket saturates at 20, i.e. 25% early, which is
                // exactly the case the bench exists to rehearse. Both PIDs carry
                // identical limits (applyRollPidGains sets them together), so
                // reading servo_control's is reading the flight roll-only clamp.
                float max_fin = guidance_enabled ? pn_max_fin_deg
                                                 : servo_control.getMaxCmd();
                float deflections[4];
                control_mixer.mixToFins(roll_fin_cmd, pitch_fin, yaw_fin, max_fin, deflections);
                servo_control.setServoAngles(deflections);

                // Periodic debug output (1 Hz)
                static uint32_t gt_last_print_ms = 0;
                if (now_ms - gt_last_print_ms >= 1000U) {
                    gt_last_print_ms = now_ms;
                    // #1154 item 7: the clamp is printed because it is now
                    // mode-dependent — this line is how the bench confirms a
                    // Roll Only test is saturating where the flight path does.
                    ESP_LOGI(TAG, "[GT] mode=%s pitch_fin=%.1f yaw_fin=%.1f roll_fin=%.1f max_fin=%.1f",
                                  guidance_enabled ? "GUIDANCE" : "ROLL_ONLY",
                                  (double)pitch_fin, (double)yaw_fin, (double)roll_fin_cmd,
                                  (double)max_fin);
                }
            }
            else if (servo_enabled)
            {
                // EKF not yet initialized — hold neutral and log why.  #270:
                // centre the fins (no PID) and reset the integral, so nothing
                // leaks into the "neutral" output or into control once it starts.
                servo_control.stowControl();
                servo_control.resetPID();
                static uint32_t gt_wait_print_ms = 0;
                if (now_ms - gt_wait_print_ms >= 2000U)
                {
                    gt_wait_print_ms = now_ms;
                    ESP_LOGW(TAG, "[GT] Waiting for EKF: ekf=%d imu=%d servo=%d",
                                  (int)ekf_initialized, (int)have_ism6_si, (int)servo_enabled);
                }
            }
        }
        else if (servo_test_active)
        {
            // Servo test: angles set via I2C command, skip state machine
        }
        else if (servo_replay_active)
        {
            // Servo replay: driven by I2C command handler, skip state machine
        }
        else
        {

        // ==========================================================================
        // SECTION: Flight state machine
        // ==========================================================================
        // #317: once a flight has landed, the computer is terminal until a
        // hardware reboot. Force LANDED so any transition a command or a
        // ground-handling re-trigger of launch-detect tries to make is overridden
        // (no re-arm, no second flight).
        if (post_flight_lockout) rocket_state = LANDED;

        // #1141 item 2: service the neutral settle on EVERY pass, before the
        // state switch.  The two calls this replaces lived inside `case READY`
        // and `case PRELAUNCH`, but beginNeutralSettle() is also reached from
        // the SERVO_CONFIG trim preview and the SERVO_TEST_STOP path, neither
        // of which is confined to those two states — so a settle started
        // elsewhere had no path to completion, and the fins stayed 6 degrees
        // past neutral and ENERGISED for the rest of the session.  The
        // component has no deadline of its own (TR_ServoControl deliberately
        // leaves completion to this call), so this is the only way back.
        // #1770: whatever servo_en says.  The servo test drives the servos
        // with servo control off too, and this call was gated on it, so a
        // test's stop left all four fins 6 deg past neutral, powered, through
        // the flight.  On a board with no servo pins begin() never ran and
        // every pulse write returns early.
        servo_control.serviceNeutralSettle(now_ms);

        switch (rocket_state)
        {
            case INITIALIZATION:
            {
                if ((now_ms > 1000U) && have_ism6_si && have_bmp_si)
                {
                    rocket_state = READY;
                    ESP_LOGI(TAG, "[STATE] INITIALIZATION -> READY");
                }
                else if (kinematics.launch_flag)
                {
                    // Launch detected while INITIALIZATION never completed —
                    // in practice a baro that was already dead at power-up, since
                    // have_bmp_si latches on the first in-band sample and never
                    // clears.  The pad interlock is deliberate: the operator sees
                    // a red baro dot (sensor_health SH_BAD) and a state that never
                    // reaches READY, and the app gates its pad actions on
                    // READY/PRELAUNCH.  But refusing to advance is only a *deploy*
                    // inhibit, not a launch inhibit — nothing here can stop a
                    // motor.  If the vehicle is demonstrably flying, sitting in
                    // INITIALIZATION means no enterInflight(), no
                    // servicePyroChannels(), no drogue, no main: a guaranteed
                    // ballistic return.  Deploying on a degraded sensor set beats
                    // not deploying at all, so hand over to the flight logic —
                    // the same call #382 makes from READY and #363 makes from an
                    // active ground test, for the same reason.
                    //
                    // Safe against a false positive on the pad: with the baro dead
                    // the primary detector cannot fire (it requires baro-confirmed
                    // climb), so the only way here is the #258 accel-only fallback
                    // — ~250 ms of UNINTERRUPTED >3 g.  That is a strictly harder
                    // bar than the escape READY already has.  And entering INFLIGHT
                    // arms nothing by itself: enterInflight() leaves ARM low and
                    // every channel Idle until a trigger fires.
                    ESP_LOGW(TAG, "[STATE] LAUNCH FROM INITIALIZATION — init gates "
                                  "never met (ism6=%d bmp=%d); promoting to INFLIGHT "
                                  "in degraded mode",
                             (int)have_ism6_si, (int)have_bmp_si);
                    enterInflight(now_ms, "INITIALIZATION");
                }
                break;
            }
            case READY:
            {
                // Boot "servos alive" sweep, deferred out of setup_fc to here.
                // Reaching READY is the positive proof that this boot is not
                // resuming a flight: a restored flight goes straight to
                // INFLIGHT from setup and never enters this case. Starting the
                // sweep here — rather than gating a setup-time sweep on a
                // reset reason — means no boot can move a fin in the air even
                // if the recovery decision itself is wrong.
                if (servo_boot_selftest_pending && servo_enabled &&
                    config::SERVO_WIGGLE_ON_BOOT)
                {
                    servo_boot_selftest_pending = false;
                    servo_control.beginWiggle(now_ms);
                    // Keep the tabs driven through the sweep and the settle
                    // that follows it, then hold the trimmed neutral briefly so
                    // the operator can see the fins sit straight before the pad
                    // relax cuts the pulse train.
                    servo_pad_wake_until_ms =
                        now_ms + TR_ServoControl::kWiggleDurationMs +
                        config::SERVO_PAD_TRIM_WAKE_MS;
                    ESP_LOGI(TAG, "[SERVO] boot self-test sweep started (%u ms)",
                             (unsigned)TR_ServoControl::kWiggleDurationMs);
                }
                else if (servo_boot_selftest_pending && servo_enabled)
                {
                    // Sweep compiled off: still settle to the trimmed neutral
                    // once, which is what the old setup-time path did for the
                    // no-wiggle build.
                    servo_boot_selftest_pending = false;
                    servo_control.beginNeutralSettle(now_ms);
                    if (config::SERVO_RELAX_ON_PAD)
                        servo_pad_wake_until_ms = now_ms + config::SERVO_PAD_TRIM_WAKE_MS;
                }

                // Advance the boot sweep, then chain the anti-backlash neutral
                // settle (#407) onto its end so the tabs finish at the
                // *commanded* neutral (0 deg through the fin calibration,
                // including trim) rather than the raw pulse mid-point the sweep
                // returns to. Those two coincide only for a symmetric cal.
                if (servo_enabled && servo_control.isWiggling())
                {
                    servo_control.serviceWiggle(now_ms);
                    if (!servo_control.isWiggling())
                        servo_control.beginNeutralSettle(now_ms);
                }

                // Advance an in-progress anti-backlash neutral settle (#407)
                // started by the boot sweep above or a pad trim; a no-op
                // otherwise.  Runs before the relax gate so it completes within
                // the wake window.

                // Relax the servos on the pad: cut the pulse train so the
                // digital servos stop drawing ~150 mA of holding current while
                // we wait for GNSS/launch.  Re-asserted each tick (idempotent);
                // PWM resumes automatically when INFLIGHT first commands a pulse.
                // Held off during the pad-trim wake window (#345 follow-up) so a
                // just-applied trim stays driven long enough to see.  #1770:
                // with servo control off too, whatever the pad relax says.
                if (ServoPadPolicy::relaxOnPad(servo_enabled, config::SERVO_RELAX_ON_PAD,
                                               servo_control.isWiggling(),
                                               servo_control.isNeutralSettling(),
                                               now_ms, servo_pad_wake_until_ms))
                    servo_control.idle();

                // #1137 item 12: the "held a fix for 3 s" clause needs a fix
                // that is still arriving.  gnss_latest_si keeps its last value
                // forever and valid_gnss_start_millis is stamped only on the
                // FIRST 3D fix ever (guarded by `if (!gnss_started)`), so
                // without a freshness test this degenerated into "3 s since
                // the first fix of the session" -- a receiver that died at
                // T-10 minutes still promoted READY -> PRELAUNCH.  The dwell
                // is re-armed on the rising edge of freshness so a recovered
                // receiver has to hold the fix for a real 3 s.
                constexpr uint32_t GNSS_READY_STALE_US = 2000000u;  // 2 s @ ~10 Hz
                const bool gnss_fresh =
                    have_gnss_si &&
                    (uint32_t)(time_us() - gnss_latest_si.time_us) < GNSS_READY_STALE_US;
                static bool gnss_fresh_prev = false;
                if (gnss_fresh && !gnss_fresh_prev && gnss_started)
                {
                    valid_gnss_start_millis = now_ms;
                }
                gnss_fresh_prev = gnss_fresh;

                const bool gnss_ready = gnss_started &&
                                        gnss_fresh &&
                                        (now_ms > valid_gnss_start_millis + 3000U) &&
                                        (gnss_latest_si.num_sats >= 4U);
                if (out_ready && gnss_ready)
                {
                    rocket_state = PRELAUNCH;
                    prelaunch_time_millis = now_ms;
                    // Camera is manually controlled via app — no auto-start on prelaunch
                    // Verify pyro continuity on the pad. (#382 comment fix:
                    // this is a synchronous single read of the VPP-fed CONT
                    // dividers (#264) — no arm pulse, no multi-tick sequence.
                    // V5 alone pulses the arm for 10 ms: pyroReadContRaw.)
                    pyroPrelaunchContTest(now_ms);
                    ESP_LOGI(TAG, "[STATE] READY -> PRELAUNCH");
                }
                else if (kinematics.launch_flag)
                {
                    // #382: launch detected while the OC/GNSS gates were never
                    // met (dead OC, <4 sats, boost before lock). Pre-fallback
                    // the FC sat in READY for the whole flight: no deployment,
                    // no control, no LANDED, no snapshots — only OC logging
                    // survived (NSF_LAUNCH latches from any state). Promote
                    // straight to INFLIGHT through the same entry path;
                    // degraded modes are already handled there (guidance
                    // auto-off without EKF init, ref-pos freeze skipped
                    // without a fix, ground pressure frozen from the pad).
                    ESP_LOGW(TAG, "[STATE] LAUNCH FROM READY — gates unmet "
                                  "(out_ready=%d gnss_ready=%d); promoting to "
                                  "INFLIGHT in degraded mode",
                             (int)out_ready, (int)gnss_ready);
                    enterInflight(now_ms, "READY");
                }
                break;
            }
            case PRELAUNCH:
            {
                // READY -> PRELAUNCH is automatic (out_ready + 4 sats + 3 s), so
                // outdoors it can fire part-way through the boot self-test
                // sweep. Keep servicing it here or the fins would stop mid-throw
                // wherever the transition caught them.
                if (servo_enabled && servo_control.isWiggling())
                {
                    servo_control.serviceWiggle(now_ms);
                    if (!servo_control.isWiggling())
                        servo_control.beginNeutralSettle(now_ms);
                }

                // Advance an in-progress anti-backlash neutral settle (#407),
                // e.g. a trim applied while sitting in PRELAUNCH; no-op otherwise.

                // Stay relaxed through the pad wait; the INFLIGHT control path
                // re-drives (and so re-energises) the servos the instant
                // launch_flag flips below.  Held off during the pad-trim wake
                // window (#345 follow-up) so a just-applied trim stays visible.
                // #1770: with servo control off too, as in READY.
                if (ServoPadPolicy::relaxOnPad(servo_enabled, config::SERVO_RELAX_ON_PAD,
                                               servo_control.isWiggling(),
                                               servo_control.isNeutralSettling(),
                                               now_ms, servo_pad_wake_until_ms))
                    servo_control.idle();

                if (kinematics.launch_flag)
                {
                    enterInflight(now_ms, "PRELAUNCH");
                }
                break;
            }
            case INFLIGHT:
            {
                // Logging is now triggered by OutComputer detecting NSF_LAUNCH
                // in NonSensorData — no need to send START_LOGGING over I2C.

                // Service pyro channels (check triggers, manage fire pulses)
                servicePyroChannels(now_ms);

                // Save flight snapshot at 10 Hz for reboot recovery
                if (now_ms - last_snapshot_ms >= 100U) {
                    last_snapshot_ms = now_ms;
                    saveFlightSnapshot(now_ms);

                    // Emit the flight settings snapshot (#165) on the first
                    // few ticks after launch.  Resent for redundancy against a
                    // dropped frame; values are stable in flight so all copies
                    // are identical and the app reads the first one.
                    if (settings_emit_count < 3) {
                        sendFlightSettings();
                        settings_emit_count++;
                    }
                    // One more copy well clear of the logging-activation edge:
                    // the first three ride launch+0/100/200 ms, exactly the
                    // window where the OC's ring drain is busiest and where the
                    // pre-#418 races ate all three on the 7/05 V2 flight (its
                    // .json has no settings block).  By launch+5 s the ring is
                    // long drained, so this copy survives anything short of a
                    // dead link.
                    else if (settings_emit_count == 3 &&
                             now_ms - launch_time_millis >= 5000U) {
                        sendFlightSettings();
                        sendPadContextCal();   // the calibrations a replay needs, once
                        settings_emit_count++;
                    }
                }

                // Servo settling after reboot recovery: hold neutral for the
                // settle, and past it until the restored filter's velocity is
                // trusted (#1769): healthy, and every axis's variance under
                // the EKF row's own EKF_VEL_VAR_OK. The restore leaves it far
                // over that, and only a measurement brings it down, so the
                // gain schedule never runs on the snapshot's stale speed. A
                // restore that found no filter flies the pure gyro after the
                // settle, as before the reset, and for the rest of the flight
                // (filterUsableForControl below). The release is latched.
                if (reboot_recovery) {
                    float var_vel[3];
                    ekf.getCovVel(var_vel);
                    const bool vel_trusted = RestoreControlPolicy::velocityTrusted(
                        ekf.isHealthy(), var_vel, config::EKF_VEL_VAR_OK);
                    if (!RestoreControlPolicy::holdFins(now_ms, servo_settle_end_ms,
                                                        restore_had_filter, vel_trusted)) {
                        reboot_recovery = false;  // keep PSF_REBOOT_RECOVERY flag in telemetry
                        ESP_LOGI(TAG, "[RECOVERY] Servo settle complete, %s",
                                 FinEjectPolicy::cut(fin_eject)
                                     ? "past the eject: the fins' power stays cut (#1768)"
                                     : restore_had_filter
                                           ? "the restored velocity is trusted: control resumed (#1769)"
                                           : "no filter restored: pure gyro for the flight (#1769)");
                    } else if (!restore_hold_noted &&
                               (int32_t)(now_ms - servo_settle_end_ms) >= 0) {
                        restore_hold_noted = true;
                        ESP_LOGW(TAG, "[RECOVERY] Servo settle complete; fins held neutral until the "
                                      "restored velocity is trusted (filter %s, variance "
                                      "%.1f/%.1f/%.1f, need < %.1f) (#1769)",
                                 ekf.isHealthy() ? "healthy" : "not running yet",
                                 (double)var_vel[0], (double)var_vel[1], (double)var_vel[2],
                                 (double)config::EKF_VEL_VAR_OK);
                    }
                }

                // --- Burnout detection — runs independently of servo/roll
                // control (#256) ---
                // Apogee detection (TR_KinematicChecks) is gated on
                // burnout_detected, and drogue/main deployment is gated on
                // apogee, so this MUST NOT live inside `if (servo_enabled)` —
                // otherwise recovery silently never fires when roll control is
                // disabled.  Hoisted above the servo block (and ahead of the
                // roll-delay branch, so a non-zero ROLL_CONTROL_DELAY_MS can't
                // suppress it either).  Body-X accel (forward axis in FRD) goes
                // negative after motor burnout; the 200 ms lockout + N-sample
                // hysteresis (#197) reject boost vibration.  Logic is shared
                // with the host unit test via BurnoutDetector.h.
                const uint32_t t_since_launch_ms = now_ms - launch_time_millis;

                // #259: treat the IMU as unavailable when its last sample is
                // stale.  have_ism6_si latches on first read and never clears,
                // so without this a mid-flight IMU dropout would feed a frozen
                // accel into burnout detection (miss / false burnout) and frozen
                // gyro/velocity into roll control.  (Baro staleness is already
                // handled by baro_healthy / the bmp_new_for_kf KF gate.)
                constexpr uint32_t IMU_STALE_TIMEOUT_US = 100000u;  // 0.1 s (~1 kHz IMU)
                const bool ism6_fresh = have_ism6_si &&
                    (uint32_t)(time_us() - ism6_latest_si.time_us) < IMU_STALE_TIMEOUT_US;

                // #1755 (thrust_axis_policy.h): on AUTO, along the measured
                // thrust axis once it has disproved the frame (rocket +X is
                // then a lateral or reversed axis), rocket +X otherwise.  AUTO
                // burnout is held while the check measures (150 ms, inside the
                // 200 ms lockout), never past ThrustAxisPolicy::kWaitMs.
                const float f_lowg[3] = {(float)ism6_latest_si.low_g_acc_x,
                                         (float)ism6_latest_si.low_g_acc_y,
                                         (float)ism6_latest_si.low_g_acc_z};
                float burnout_axial = 0.0f;
                if (ism6_fresh &&
                    tr::burnoutAxialInput(f_lowg,
                                          ThrustAxisPolicy::holdBurnout(
                                              b2r_active_mode == ORIENT_MODE_MANUAL,
                                              orient_thrust_check.running(), t_since_launch_ms),
                                          orient_frame_disproved ? orient_burnout_axis : nullptr,
                                          burnout_axial) &&
                    tr::burnoutDetectStep(burnout_detected, burnout_neg_count,
                                          burnout_axial,
                                          t_since_launch_ms,
                                          config::BURNOUT_NEG_HYSTERESIS))
                {
                    burnout_time_ms = now_ms;
                    ESP_LOGI(TAG, "[GUID] Burnout detected at T+%lu ms",
                                  (unsigned long)t_since_launch_ms);
                }

                // #1768: once the eject has occurred the fins' pulse train is
                // cut and their outputs locked, then, SERVO_RAIL_CUT_DELAY_MS
                // later, the servo rail switched off, for the rest of the
                // flight; the servos disconnect at the drogue's eject on a
                // nominal flight.  Roll control and guidance run as before
                // until then.  The eject:
                //   - the deployment detected, once the FC has called apogee: a
                //     false detection in the boost or coast (a transonic
                //     barometer jump, a filtered-rate excursion) must not end
                //     control;
                //   - a deployment charge starting its fire (every trigger is
                //     after apogee);
                //   - a cut restored from the snapshot.
                // Outside `if (servo_enabled)`: the rail is cut with servo
                // control off too.
                const bool ejected = (deployment_detected && pyro_apogee_detected) ||
                                     pyro_charge_fired || fin_cut_restored;
                const FinEjectPolicy::Fins fins =
                    FinEjectPolicy::step(fin_eject, ejected, now_ms, config::SERVO_RAIL_CUT_DELAY_MS);
                FinEjectPolicy::drive(fins, servo_control, servoRailSet);
                if (fins == FinEjectPolicy::Fins::CutBegin)
                {
                    ESP_LOGI(TAG, "[CTRL] Eject (%s) at T+%lu ms - fins' pulses cut, roll "
                                  "control and guidance off for the flight",
                             pyro_charge_fired ? "a deployment charge"
                             : fin_cut_restored ? "restored from the snapshot"
                                                : "deployment detected",
                             (unsigned long)t_since_launch_ms);
                }
                else if (fins == FinEjectPolicy::Fins::RailOff)
                {
                    ESP_LOGI(TAG, "[CTRL] Servo rail %s",
                             config::SERVO_ACT_PIN < 0 ? "not FC-switched on this board"
                             : config::SERVO_ACT_SWITCHES_SUPPLY ? "off (SERVO_ACT)"
                                                                 : "kept up (this board switches the servo return)");
                }

                if (servo_enabled)
                {
                    // --- Control-authority speed gate (2026-08-29 54 mm) ---
                    // Fin authority scales with V^2, so on a low-thrust rail
                    // exit the loop can be commanding full deflection while the
                    // fins can barely answer.  That is what the 54 mm roll
                    // flight did with delay 0: engaged at 7 m/s, sat at the
                    // +/-20 deg command limit for a third of the first half
                    // second, and departed to 904 deg/s of roll at T+0.50 s as
                    // authority arrived.  The gate holds the fins neutral until
                    // the vehicle is actually fast enough to steer.
                    //
                    // Speed source is the EKF velocity — the same `speed` the
                    // gain schedule and guidance already use, so one number
                    // decides "is there authority" everywhere.  It is only
                    // meaningful once the filter has initialised; before that
                    // imu_vel is a stale zero and the gate stays shut, which is
                    // the safe direction.
                    //
                    // Latched: once open it stays open for the flight (see
                    // roll_speed_gate_open).  If it never opens the fins stay
                    // neutral for the whole flight — burnout, apogee and every
                    // pyro channel are detected above this block and are
                    // unaffected, so a vehicle that never reaches the gate
                    // still recovers normally.
                    if (!roll_speed_gate_open)
                    {
                        if (roll_min_speed_mps <= 0.0f)
                        {
                            roll_speed_gate_open = true;   // gate disabled
                        }
                        // #1769: not on a restored flight's speed before the
                        // restore hold has found it trusted, nor on a filter
                        // started in flight after a restore that found none
                        // (health is not asked here, as before)
                        else if (ism6_fresh && !reboot_recovery &&
                                 RestoreControlPolicy::filterUsableForControl(
                                     ekf_initialized, true, reboot_recovery_telem, restore_had_filter))
                        {
                            const float gate_speed = sqrtf(imu_vel[0]*imu_vel[0] +
                                                           imu_vel[1]*imu_vel[1] +
                                                           imu_vel[2]*imu_vel[2]);
                            if (gate_speed >= roll_min_speed_mps)
                            {
                                roll_speed_gate_open = true;
                                ESP_LOGI(TAG, "[CTRL] Speed gate OPEN at %.1f m/s "
                                              "(>= %.1f) T+%lu ms - roll control armed",
                                              (double)gate_speed, (double)roll_min_speed_mps,
                                              (unsigned long)t_since_launch_ms);
                            }
                        }
                        // (#1769: not while the restore hold, not the gate, is
                        // what keeps the fins neutral)
                        if (!roll_speed_gate_open && !roll_speed_gate_warned && !reboot_recovery &&
                            t_since_launch_ms >= config::ROLL_CONTROL_SPEED_GATE_WARN_MS)
                        {
                            roll_speed_gate_warned = true;
                            ESP_LOGW(TAG, "[CTRL] Speed gate still SHUT at T+%lu ms "
                                          "(need %.1f m/s, ekf_init=%d) - fins stay neutral",
                                          (unsigned long)t_since_launch_ms,
                                          (double)roll_min_speed_mps, ekf_initialized ? 1 : 0);
                        }
                    }

                    // Delay roll control activation after launch if configured.
                    // Time and speed gates are ANDed: control starts when the
                    // delay has elapsed AND the vehicle has enough authority.
                    // #1755: an AUTO frame the thrust axis disproved has no
                    // roll axis to control (gyro_x is a pitch or yaw rate):
                    // fins neutral and guidance held for the rest of it.
                    //
                    // #1768: past the eject the fins have no power: no roll law,
                    // guidance held (fin_eject's drive above keeps the pulses cut).
                    if (FinEjectPolicy::cut(fin_eject))
                    {
                        guidance_active = false;
                        guidance_inhibit_flags = GuidanceGatePolicy::GF_HELD;
                    }
                    else if (reboot_recovery || t_since_launch_ms < roll_delay_ms ||
                        !roll_speed_gate_open || orient_frame_disproved)
                    {
                        // Hold fins neutral until delay/settle elapses and the
                        // speed gate opens.  #270: centre the fins (no PID) and
                        // reset the integral — the pre-activation window must
                        // not accumulate an offset that would jerk the fins when
                        // roll control activates.  That reset is what keeps the
                        // speed gate from simply deferring the 54 mm departure:
                        // the loop starts from a clean integrator at the moment
                        // the fins can answer.
                        servo_control.stowControl();
                        servo_control.resetPID();
                        // #568: defensive — can't be true here on a normal flight
                        // (guidance only sets it after roll_delay elapses), but a
                        // stowed vehicle must never report guidance active.
                        guidance_active = false;
                        guidance_inhibit_flags = GuidanceGatePolicy::GF_HELD;
                    }
                    else if (ism6_fresh)   // #259: stale IMU -> neutral-hold branch below
                    {
                        float speed = sqrtf(imu_vel[0]*imu_vel[0] +
                                            imu_vel[1]*imu_vel[1] +
                                            imu_vel[2]*imu_vel[2]);

                        // #265: EKF health gates the attitude/velocity-based
                        // control modes below (coast guidance, angle mode, and
                        // the speed-scaled gain schedule).  When the filter is
                        // unhealthy — non-finite or freshly diverged per
                        // GpsInsEKF::isHealthy() — they are all skipped and
                        // control falls through to PURE GYRO rate-null (no EKF
                        // dependency), instead of a stabilizeP() attitude jump
                        // slamming the fins.  Logged on transition so a
                        // flight/bench run shows if the gate ever fired.
                        // #1137 item 6: `ekf_initialized` was missing here. It is
                        // present in the quorum predicate above and in angle mode
                        // below, but not in this gate — and isHealthy() answers
                        // "has it diverged recently", not "has it ever run". A
                        // launch with no GNSS fix therefore took the gain-schedule
                        // branch with speed pinned at 0, which is the schedule's
                        // MAXIMUM gain, instead of the pure-gyro fallback that
                        // exists for exactly this case.
                        // #1769: and on a restored flight, the filter the
                        // restore brought back: never one started in flight
                        // after a restore that found none (at zero velocity)
                        const bool ekf_ctrl_healthy = RestoreControlPolicy::filterUsableForControl(
                            ekf_initialized, ekf.isHealthy(), reboot_recovery_telem, restore_had_filter);
                        static bool ekf_ctrl_healthy_prev = true;
                        if (ekf_ctrl_healthy != ekf_ctrl_healthy_prev) {
                            ESP_LOGW(TAG, "[CTRL] EKF health %s — roll control %s",
                                     ekf_ctrl_healthy ? "RECOVERED" : "LOST",
                                     ekf_ctrl_healthy ? "resumed attitude/guidance"
                                                      : "fell back to gyro rate-null");
                            ekf_ctrl_healthy_prev = ekf_ctrl_healthy;
                        }

                        // --- Guided mode (PN guidance) ---
                        // Shares roll-control initiation timing: this whole branch is
                        // gated by t_since_launch_ms >= roll_delay_ms AND the
                        // control-authority speed gate above, so guidance engages WITH
                        // roll control, NOT after burnout.  Set roll_delay_ms to ~burn
                        // time to keep guidance post-boost.  Still needs a healthy EKF + airspeed
                        // (pn_min_speed) and stops at closest point of approach (CPA).
                        // (pn_coast_delay_ms / burnout are no longer gates here.)
                        // Tilt-limit safety gate: off-vertical angle of the nose
                        // (body-X) from EKF attitude. Tilt is well-observed even
                        // when heading is degraded (it's the gravity-aligned part
                        // of the attitude), so the FC can trust its own estimate.
                        // Latched: once tripped, guidance stays off for the flight.
                        {
                            float gq[4];
                            ekf.getQuaternion(gq);
                            // cos(tilt) = up-component of the nose in NED = -D row.
                            float nose_up = -2.0f * (gq[1]*gq[3] - gq[0]*gq[2]);
                            if (nose_up >  1.0f) nose_up =  1.0f;
                            if (nose_up < -1.0f) nose_up = -1.0f;
                            float tilt_deg = acosf(nose_up) * (180.0f / (float)M_PI);
                            float tilt_limit = burnout_detected
                                ? pn_tilt_limit_coast
                                : pn_tilt_limit_boost;
                            if (guidance_enabled && !guidance_tilt_inhibited &&
                                tilt_deg > tilt_limit) {
                                guidance_tilt_inhibited = true;
                                ESP_LOGW(TAG, "[GUID] tilt %.1f deg > %.1f limit (%s) "
                                         "— guidance LATCHED off, roll-only for flight",
                                         (double)tilt_deg, (double)tilt_limit,
                                         burnout_detected ? "coast" : "boost");
                            }
                        }

                        // Every reason not to steer, as guid_flags bits
                        // (guidance_gate_policy.h): #557 no GNSS-anchored
                        // frame or no launch origin, #265 a diverged EKF, the
                        // tilt latch, the speed floor, and a heading not
                        // trusted at launch.
                        GuidanceGatePolicy::Inputs gate_in;
                        gate_in.ekf_initialized = ekf_initialized;
                        gate_in.ekf_healthy     = ekf_ctrl_healthy;
                        gate_in.have_ref_pos    = have_ref_pos;
                        gate_in.origin_valid    = guidance_origin.valid;
                        gate_in.heading_trusted = guidance_heading_trusted;
                        gate_in.tilt_latched    = guidance_tilt_inhibited;
                        gate_in.speed_mps       = speed;
                        gate_in.min_speed_mps   = pn_min_speed;
                        guidance_inhibit_flags  = GuidanceGatePolicy::inhibitFlags(gate_in);

                        const bool coast_guidance_active =
                            guidance_enabled &&
                            guidance_inhibit_flags == 0 &&
                            !guidance.isCpaReached();

                        if (coast_guidance_active)
                        {
                            // Launch-point-relative position: the station-keep
                            // PD regulates this to the aim point.  Up stays
                            // datum-relative (the pad-ground altitude PN's
                            // target_alt is measured from).
                            const float guid_pos[3] = {
                                imu_pos[0] - guidance_origin.e_m,
                                imu_pos[1] - guidance_origin.n_m,
                                imu_pos[2] };

                            // Get NED velocity for guidance (convert ENU back to NED)
                            float vel_ned_guid[3];
                            vel_ned_guid[0] = imu_vel[1];   // ENU North → NED North
                            vel_ned_guid[1] = imu_vel[0];   // ENU East  → NED East
                            vel_ned_guid[2] = -imu_vel[2];  // ENU Up    → NED Down

                            // Quaternion for guidance
                            float quat[4];
                            ekf.getQuaternion(quat);

                            // Guidance dt
                            static uint32_t prev_guidance_us = 0;
                            uint32_t now_us_guid = (uint32_t)esp_timer_get_time();
                            float guid_dt = (prev_guidance_us > 0)
                                          ? (float)(now_us_guid - prev_guidance_us) / 1e6f
                                          : 0.002f;
                            prev_guidance_us = now_us_guid;

                            // Run PN guidance → ENU acceleration commands
                            guidance.update(guid_pos, vel_ned_guid, guid_dt);

                            // Get ENU accel commands
                            float a_cmd_e = guidance.getAccelEastCmd();
                            float a_cmd_n = guidance.getAccelNorthCmd();
                            float a_cmd_u = guidance.getAccelUpCmd();

                            // Convert ENU accel → NED
                            float a_cmd_ned[3] = { a_cmd_n, a_cmd_e, -a_cmd_u };

                            // Rotate NED accel to body frame (FRD) using
                            // EKF quaternion (body-FRD to NED).
                            // R_b2ned = quat_to_dcm(q), a_body = R_b2ned^T @ a_ned
                            float q0 = quat[0], q1 = quat[1];
                            float q2 = quat[2], q3 = quat[3];
                            // DCM transpose rows = DCM columns (NED→body)
                            float r00 = 1.0f - 2.0f*(q2*q2 + q3*q3);
                            float r10 = 2.0f*(q1*q2 + q0*q3);
                            float r20 = 2.0f*(q1*q3 - q0*q2);
                            float r01 = 2.0f*(q1*q2 - q0*q3);
                            float r11 = 1.0f - 2.0f*(q1*q1 + q3*q3);
                            float r21 = 2.0f*(q2*q3 + q0*q1);
                            float r02 = 2.0f*(q1*q3 + q0*q2);
                            float r12 = 2.0f*(q2*q3 - q0*q1);
                            float r22 = 1.0f - 2.0f*(q1*q1 + q2*q2);
                            // a_body = R^T @ a_ned
                            float a_body_fwd   = r00*a_cmd_ned[0] + r10*a_cmd_ned[1] + r20*a_cmd_ned[2]; (void)a_body_fwd;
                            float a_body_right = r01*a_cmd_ned[0] + r11*a_cmd_ned[1] + r21*a_cmd_ned[2];
                            float a_body_down  = r02*a_cmd_ned[0] + r12*a_cmd_ned[1] + r22*a_cmd_ned[2];

                            // Body-frame accel → fin deflection (proportional)
                            // Pitch accel = body-Z (down in FRD), negate for nose-up
                            // Yaw accel = body-Y (right in FRD)
                            float pitch_accel = a_body_down;   // sign verified in sim
                            float yaw_accel   = a_body_right;

                            float accel_to_fin_deg = pn_accel_to_fin;  // app/NVS-tunable (was inline 4.0)
                            float pitch_fin = accel_to_fin_deg * pitch_accel;
                            float yaw_fin   = accel_to_fin_deg * yaw_accel;

                            // Stash for the ~10 Hz GuidanceTelemData log frame.
                            pn_last_pitch_fin_deg = pitch_fin;
                            pn_last_yaw_fin_deg   = yaw_fin;

                            // Roll control: standalone PID
                            float roll_fin_cmd = roll_rate_pid_standalone.computePID(
                                config::ROLL_RATE_SET_POINT, -roll_rate_dps);

                            // 4-fin mix via the configured fin layout (servo→azimuth + reverse)
                            float max_fin = pn_max_fin_deg;
                            float deflections[4];
                            control_mixer.mixToFins(roll_fin_cmd, pitch_fin, yaw_fin, max_fin, deflections);
                            servo_control.setServoAngles(deflections);
                            guidance_active = true;
                        }
                        else
                        {
                            // --- Roll-only mode (powered flight or guidance disabled) ---
                            // #568: guidance→roll-only handback. While guiding,
                            // roll was nulled by roll_rate_pid_standalone +
                            // setServoAngles, so servo_control's INTERNAL PID
                            // never ran and its integrator froze at its
                            // pre-guidance value (#268 syncs gains, not state).
                            // Reset it once on the falling edge — guidance_active
                            // still holds last tick's value here — so the
                            // resuming controller doesn't apply the stale
                            // integral as a step on the fins.
                            if (guidance_active)
                            {
                                servo_control.resetPID();
                            }
                            guidance_active = false;

                            // Decide per-segment whether to track angle or null rate.
                            // Profile-mode lookup is only meaningful when angle
                            // control is enabled and the EKF is initialized.
                            const float t_flight = (float)(now_ms - launch_time_millis) / 1000.0f;
                            // #1137 item 6: ekf_initialized is now folded into
                            // ekf_ctrl_healthy, so the explicit term here is
                            // redundant rather than contradictory. Kept for
                            // readability; the policy header is the source of truth.
                            // #1769: never on a restored flight's roll, the
                            // snapshot's plus the gap's (restore_control_policy.h)
                            const bool angle_mode_active =
                                RestoreControlPolicy::angleModeAllowed(
                                    use_angle_control, ekf_ctrl_healthy, // #265
                                    reboot_recovery_telem);
                            RollProfileQuery seg = {0.0f, ROLL_SEG_NULL_RATE};
                            if (angle_mode_active)
                            {
                                seg = roll_profile_query(t_flight);
                            }

                            if (angle_mode_active && seg.mode == ROLL_SEG_ANGLE)
                            {
                                // Quaternion-based roll extraction (gimbal-lock-free).
                                float quat[4];
                                ekf.getQuaternion(quat);
                                float qw = quat[0], qx = quat[1], qy = quat[2], qz = quat[3];
                                float z_north = 2.0f * (qx*qz + qw*qy);
                                float z_east  = 2.0f * (qy*qz - qw*qx);
                                float actual_roll_deg = -atan2f(z_east, z_north) * (180.0f / (float)M_PI);

                                servo_control.controlAngle(seg.angle_deg,
                                                           actual_roll_deg,
                                                           -roll_rate_dps,
                                                           speed,
                                                           kp_angle_outer,
                                                           kp_angle_rate_cap_dps);
                            }
                            else if (gain_sched_enabled && ekf_ctrl_healthy)
                            {
                                // Rate-null path (used when angle control is off,
                                // OR when angle control is on but the current
                                // profile segment selects ROLL_SEG_NULL_RATE).
                                // Gated on EKF health (#265): the schedule scales
                                // on EKF speed, so an unhealthy filter drops to
                                // the pure-gyro rate-null below.
                                servo_control.controlWithGainSchedule(-roll_rate_dps, speed);
                            }
                            else
                            {
                                // Pure gyro rate-null — raw gyro only, no EKF
                                // dependency; the safe fallback when the EKF is
                                // unhealthy (#265) or the gain schedule is off.
                                servo_control.control(-roll_rate_dps);
                            }
                        }
                    }
                    else
                    {
                        // IMU data lost mid-flight — hold fins at neutral.  #270:
                        // centre the fins (no PID) and reset the integral, so a
                        // stale pre-loss integral can't deflect them and control
                        // resumes clean if the IMU recovers.
                        servo_control.stowControl();
                        servo_control.resetPID();
                        // #568: without this, guidance_active latched true across
                        // an IMU dropout during guided coast — NSF_GUIDANCE kept
                        // asserting and GuidanceTelemData kept streaming stale
                        // accel commands while the fins were actually stowed.
                        // Telemetry/log fidelity only; mirrors the roll-only path.
                        guidance_active = false;
                        guidance_inhibit_flags = GuidanceGatePolicy::GF_HELD;
                    }
                }
                // #1137 item 8.  ism6_fresh is the live-IMU test; roll_rate_dps
                // itself is frozen at its last value once the sensor stops
                // answering, so the veto must not be evaluated on it alone.
                if (landing_transition::step(landed_debounce,
                                             kinematics.alt_landed_flag,
                                             ism6_fresh,
                                             roll_rate_dps,
                                             now_ms) ==
                    landing_transition::Action::Land)
                {
                    rocket_state = LANDED;
                    ESP_LOGI(TAG, "[STATE] INFLIGHT -> LANDED");
                }

                // #1176: a restored flight that the arming interlock has
                // REFUTED is not flying — the token was stale, and this boot is
                // sitting on the ground. End the flight through LANDED rather
                // than dropping back to READY: LANDED is the state this
                // codebase already treats as terminal, so the post-flight
                // lockout, the power-hold release discipline (which must NOT
                // release when the OC is silent) and the snapshot clear all
                // apply unchanged. The cost is that the operator power-cycles
                // once more for a normal session; the alternative reopens
                // defects the review found in the READY path.
                if (recovery_gate_active && rocket_state == INFLIGHT &&
                    (RecoveryArmGate::refuted(recovery_arm_state) ||
                     recovery_override_requested))
                {
                    const bool by_operator = recovery_override_requested;
                    recovery_override_requested = false;
                    pyroSafeAll();
                    rocket_state = LANDED;
                    ESP_LOGE(TAG, "[STATE] INFLIGHT -> LANDED (%s). Power-cycle "
                                  "for a normal session.",
                             by_operator ? "ended by the operator"
                                         : "recovery refuted: no live evidence "
                                           "of flight");
                    break;
                }

                // Safety timeout: force LANDED if the flight outlasts its bound
                // (landing detection failure, stuck at altitude, KF divergence).
                // The bound is 600 s, but the ceiling while a deployment channel
                // is still owed after apogee (V10 pre-flight review, 2026-11-18):
                // a main due at its altitude under a slow drogue from 10 km or
                // more comes after T+600 s. A channel stays owed until its pulse
                // is done, and the bound holds FlightTimeoutPolicy::kAfterFireMs
                // past the last pulse (#1753: the main used to be safed on the
                // pass it triggered, and a late main that did fire was followed
                // by LANDED in the air). The ceiling is what the OC's silent-FC
                // hold and snapshot serve-TTL (inflight_refusal_policy.h
                // kMaxFlightTimeMs) match.
                const FlightTimeoutPolicy::In timeout_in{
                    pyro_apogee_detected,
                    pyroDeploymentWaiting(),
                    pyro_fired_this_flight,
                    pyro_last_fire_ms - launch_time_millis,
                };
                if (FlightTimeoutPolicy::expired(now_ms - launch_time_millis, timeout_in))
                {
                    pyroSafeAll();
                    rocket_state = LANDED;
                    ESP_LOGW(TAG, "[STATE] INFLIGHT -> LANDED (timeout)");
                }
                break;
            }
            case LANDED:
            {
                if (!landed_actions_done)
                {
                    landed_actions_done = true;
                    post_flight_lockout = true;  // #317: LANDED is terminal until reboot
                    pyroSafeAll();
                    // #848: hand the rail back to the OC — but only if the OC
                    // ever answered this session. Landing after a both-MCU
                    // brownout (or with a hard-dead OC) with out_ready false
                    // must NOT release: the hold is what keeps this downed
                    // rocket's GNSS downlink alive. The out_ready latch in the
                    // status-poll path releases it the moment the OC appears.
                    // #1137 item 9: out_ready alone is not evidence the OC is
                    // alive NOW.  It is a set-once latch, and the status poll
                    // that sets it is gated off for the entire INFLIGHT phase
                    // — so for any rocket whose OC answered on the pad it is
                    // unconditionally true here, including one whose OC died
                    // at burnout.  Releasing then drives GPIO5 low, the rail
                    // decays through R84/C105 in ~0.8 s, and the downed
                    // rocket's GNSS downlink dies: the exact case the comment
                    // above says the hold exists to protect.
                    //
                    // So require an answer stamped AFTER launch.  At the LANDED
                    // transition itself there has not been one — the poll only
                    // re-opens now that the state is no longer INFLIGHT — so a
                    // healthy rocket takes the keep branch for a moment and the
                    // orphan-keep reconciliation hands the rail back within a
                    // poll or two.  Erring towards keeping the hold is the safe
                    // direction: the cost is a battery pull, and the cost of
                    // the other error is a rocket that goes silent where it
                    // landed.
                    //
                    // #1777: on a flight this boot restored, an answer counts
                    // only from the restore. The setup polled and asked the OC
                    // before it, and the restored launch is before this boot's
                    // start, so those answers would all read as from after
                    // launch.
                    const uint32_t answer_from_ms =
                        pwr_hold::answerFromMs(launch_time_millis, recovery_gate_active,
                                               recovery_restore_ms);
                    const bool oc_alive_since_launch =
                        pwr_hold::ocAliveSinceLaunch(out_ready, out_ready_last_ms,
                                                     answer_from_ms);
                    if (oc_alive_since_launch)
                    {
                        pwrHoldRelease("landed");
                    }
                    else
                    {
                        pwr_hold_orphan_keep = true;
                        ESP_LOGE(TAG, "[PWR] LANDED with no OC answer since "
                                      "launch or the restore (out_ready=%d last_ms=%lu from_ms=%lu) "
                                      "— KEEPING the power hold for recovery "
                                      "tracking (battery pull to power off; "
                                      "auto-releases if the OC comes back).",
                                 out_ready ? 1 : 0,
                                 (unsigned long)out_ready_last_ms,
                                 (unsigned long)answer_from_ms);
                    }
                    // Relax post-flight to stop the idle holding current (the
                    // MOSFET-less interim of the pad relax); otherwise hold
                    // center as before.  #1768: never re-drive fins whose rail
                    // the eject cut (their outputs are locked, so a stow would
                    // write nothing anyway).  #1770: and relax with servo
                    // control off, whose fins the #363 failsafe may have stowed
                    // for the flight.
                    if (ServoPadPolicy::relaxAtLanding(servo_enabled, config::SERVO_RELAX_ON_PAD,
                                                       FinEjectPolicy::cut(fin_eject)))
                        servo_control.idle();
                    else
                        servo_control.stowControl();
                    // Reset guidance state
                    guidance.reset();
                    control_mixer.reset();
                    roll_rate_pid_standalone.reset();
                    guidance_active = false;
                    reboot_recovery = false;
                    reboot_recovery_telem = false;
                    cameraStop(now_ms, (uint32_t)config::CAMERA_STOP_DELAY_MS);
                }
                // The LANDED snapshot clear, which keeps the OC from serving
                // this flight to the next boot, then END_FLIGHT behind it. The
                // one-shot cleanup above is latched, but i2s_tx_queue can
                // transiently saturate around LANDED entry and a single failed
                // enqueue would otherwise lose either forever (#141, #1779).
                // The clear is retried every 20 ms until it is queued, and
                // then sent again every second for as long as LANDED lasts
                // (landed_sends_policy.h).
                LandedSends::service(
                    landed_sends, now_ms,
                    [] { return clearFlightSnapshot(); },
                    [] { return enqueueI2STx(END_FLIGHT, nullptr, 0); });
                break;
            }
            case MAG_CALIBRATION:
            {
                // No state-machine transitions out — driven entirely by
                // BLE commands (MAG_CAL_ABORT/ACCEPT/RETRY).  The user is
                // physically tumbling the rocket on the bench, so we
                // explicitly do NOT promote to PRELAUNCH on motion or any
                // other auto-detect.  Issue #96 / #216.
                //
                // #216 — additional inhibitions enforced elsewhere in the
                // loop while we're in this state:
                //   * `kinematicChecks(...)` is skipped above, so
                //     `kinematics.launch_flag` cannot latch from the
                //     tumble.  MAG_CAL_START also calls kinematics.reset().
                //   * `ekf.init(...)` is gated against MAG_CALIBRATION so
                //     a tumble can't violate the stationary-at-init
                //     assumption.
                //   * `servicePyroChannels()` only runs from `case
                //     INFLIGHT:` below, so automatic pyro firing is
                //     impossible while we're here.
                //   * BLE test commands (GROUND_TEST_START, PYRO_CONT_TEST,
                //     PYRO_FIRE_TEST, SERVO_TEST, SERVO_REPLAY_PENDING)
                //     all gate on isCommandLockoutState() which returns
                //     true for MAG_CALIBRATION.
                //   * The servo PWM is stowed at MAG_CAL_START entry and
                //     no servo-control loop runs from this case body.
                //
                // #1118 — the two ways out that do NOT depend on the app.
                // Everything above is a safety property while the operator is
                // present; together they were also the hazard, because a
                // session nobody ends inhibits launch detection and pyro
                // servicing for as long as it lasts.

                // (a) Launch failsafe. It cannot key on kinematics.launch_flag
                // — the detector is skipped for this whole state — so it
                // watches barometric altitude, which is still computed every
                // pass. A hand tumble on the pad cannot produce tens of metres
                // of sustained climb; a lit motor produces it in well under a
                // second. This is the #363 equivalent the state was missing.
                if (mag_cal_entry_alt_ok && ground_pressure_pa > 0.0f)
                {
                    const float climb_m = pressure_altitude_m - mag_cal_entry_alt_m;
                    if (climb_m >= MAGCAL_LAUNCH_ALT_M)
                    {
                        if (mag_cal_climb_since_ms == 0) mag_cal_climb_since_ms = now_ms;
                        if (now_ms - mag_cal_climb_since_ms >= MAGCAL_LAUNCH_HOLD_MS)
                        {
                            ESP_LOGE(TAG, "[MAGCAL] LAUNCH DETECTED during calibration "
                                          "(+%.1f m for %u ms) — abandoning the session "
                                          "and entering INFLIGHT (#1118)",
                                     (double)climb_m,
                                     (unsigned)(now_ms - mag_cal_climb_since_ms));
                            magCalEndSession("launch during calibration");
                            enterInflight(now_ms, "MAG_CALIBRATION");
                            break;
                        }
                    }
                    else
                    {
                        mag_cal_climb_since_ms = 0;   // must be sustained
                    }
                }

                // (b) Session timeout. The four documented app-side strand
                // paths (system back, top-bar tab, disconnect chevron,
                // rotation/split-screen) all leave the FC here with the
                // OFFSET regs zeroed and no cal screen on the phone.
                if (mag_cal_start_ms != 0 &&
                    (now_ms - mag_cal_start_ms) >= MAGCAL_SESSION_TIMEOUT_MS)
                {
                    ESP_LOGW(TAG, "[MAGCAL] session timed out after %u ms with no "
                                  "abort or accept — restoring prior offsets and "
                                  "returning to READY (#1118)",
                             (unsigned)(now_ms - mag_cal_start_ms));
                    magCalEndSession("session timeout");
                    mag_cal_start_ms = 0;
                    magCalBackToReady();
                }
                break;
            }
            default:
            {
                break;
            }
        }
        }

        TR_LP_LAP(STATE);

#if TR_RAW_NAV_MOSAIC
        // The receiver's navigation blocks again (raw_nav_policy.h): the GNSS
        // task asks on the pad while a tracked satellite has no ephemeris;
        // here, once on PRELAUNCH entry and once 5 s into LANDED, so the log
        // around the flight holds them all (the launch asks in enterInflight)
        RAW_NAV_WHEN(RAW_IS_MOSAIC)
        {
            static RawNavPolicy::ResendEdges resend_edges;
            raw_nav_on_pad = (rocket_state == READY || rocket_state == PRELAUNCH);
            if (RawNavPolicy::edgeResendDue(resend_edges, rocket_state == PRELAUNCH, rocket_state == LANDED,
                                            now_ms))
            {
                sensor_collector_hw.requestGNSSNavResend();
                ESP_LOGI(TAG, "[RAWGNSS] %s: the receiver's navigation blocks asked for again",
                         rocket_state == PRELAUNCH ? "PRELAUNCH" : "landed 5 s");
            }
        }
#endif

        // ==========================================================================
        // SECTION: Simulator re-arm and diagnostics
        // ==========================================================================
        // ---- Re-arm on a NEW sim run; hold LANDED on a flown-out one (#317) ----
        // A sim flight that reaches LANDED must STAY landed — terminal, exactly
        // like real hardware — so the sim faithfully reproduces and can validate
        // the post-flight lockout. Re-arm on the RISING edge of sim-active (the
        // deliberate start of a new run, the sim's equivalent of a reboot).  An
        // explicit Stop is handled in the SIM_STOP_CMD handler (#393).
        //
        // #1104: the falling edge is NOT always the natural completion.  The
        // SIM_LANDED hold gives up after sim_landed::HOLD_MAX_MS (#971) when
        // landing detection never fires, and drops to SIM_IDLE with the FC
        // still INFLIGHT.  Left there, this is a LIVE flight on the bench: the
        // dry-fire gate keyed off isSimActive() would drive real ARM/FIRE
        // outputs (a TIME_AFTER_APOGEE delay still counting from the simulated
        // apogee needs no motion at all), and the I2C poll — skipped in a
        // non-sim INFLIGHT — stops, so a Stop cannot reach us until the
        // 10-minute backstop.  So the rule keys on OUR state, not on the sim's
        // reason: a falling edge with the FC in LANDED is the flown-out sim
        // (hold); any other falling edge is treated exactly like a user Stop.
        // sim_flight_policy.h pins it.
        //
        // #971: tell the sim what state we are ACTUALLY in.  Its SIM_LANDED
        // hold used to run for a fixed 9000 ms, guessed from the landing
        // detector's timing — and that guess was exactly the requirement, so
        // `> 2000U` below never became true and no sim flight ever reached
        // LANDED.  Pushing the real state lets the hold end on the real
        // transition and cannot drift out of sync again.
        sensor_collector.noteRocketState((uint8_t)rocket_state);

        {
            const bool curr_sim_active = sensor_collector.isSimActive();
            const sim_flight::Edge sim_edge =
                sim_flight::classify(prev_sim_active, curr_sim_active, rocket_state == LANDED);
            switch (sim_edge)
            {
                case sim_flight::Edge::Start:
                    resetFlightStateForSim("start");
                    sim_flight_latched = true;   // cleared by the next reset
                    break;
                case sim_flight::Edge::EndedEarly:
                    ESP_LOGE(TAG, "[SIM] ended with the FC still in state %u — "
                                  "treating it as Stop: pyros safed, flight "
                                  "state reset (#1104)",
                             (unsigned)rocket_state);
                    // #1780: and end the OC's log of it, as a user Stop does
                    // on the OC and LANDED does with END_FLIGHT, before the
                    // reset drops the launch the OC opened it on
                    if (sim_flight::endsOcLog(sim_edge, nsfLaunchReported()))
                    {
                        sim_oc_log_end_owed = true;
                        ESP_LOGW(TAG, "[SIM] given up after launch: END_FLIGHT to the OC "
                                      "ends the sim's log (#1780)");
                    }
                    resetFlightStateForSim("ended early");
                    break;
                case sim_flight::Edge::EndedLanded:   // flown out: hold LANDED
                case sim_flight::Edge::None:
                    break;
            }
            prev_sim_active = curr_sim_active;
            // #1780: the given-up sim's END_FLIGHT, retried until it is queued
            sim_flight::serviceOcLogEnd(sim_oc_log_end_owed,
                                        [] { return enqueueI2STx(END_FLIGHT, nullptr, 0); });
        }

        // ---- Sim-mode diagnostic (once per second) ----
        if (sensor_collector.isSimActive())
        {
            static uint32_t sim_diag_ms = 0;
            if (now_ms - sim_diag_ms > 1000U)
            {
                sim_diag_ms = now_ms;
                ESP_LOGI(TAG, "[SIM DIAG] state=%d gnss_st=%d have_gnss=%d fix=%u sats=%u "
                              "acc=%.1f alt=%.1f d_alt=%.2f launch=%d out_rdy=%d",
                              (int)rocket_state,
                              gnss_started ? 1 : 0,
                              have_gnss_si ? 1 : 0,
                              (unsigned)gnss_latest_si.fix_mode,
                              (unsigned)gnss_latest_si.num_sats,
                              (double)accel_norm,
                              (double)pressure_alt_m,
                              (double)pressure_alt_rate_mps,
                              kinematics.launch_flag ? 1 : 0,
                              out_ready ? 1 : 0);
                if (sensor_collector.isReplay())
                {
                    // #1600 the rig replay: where the flight is, and the
                    // flight filter's answer (ENU from its pad), to set
                    // beside the flight's truth at t
                    SensorCollectorSim::ReplayStatus rs;
                    sensor_collector.replayStatus(rs);
                    ESP_LOGI(TAG, "[REPLAY] t=%+.2f%s phase=%u clock=%u fixes=%lu (last t=%+.2f, "
                                  "outside=%lu, restarts=%lu) ekf=%d pos=(%.1f,%.1f,%.1f) "
                                  "vel=(%.2f,%.2f,%.2f)",
                             (double)rs.t_s, rs.have_t ? "" : "(pad, no clock)",
                             (unsigned)rs.phase, (unsigned)rs.clock_state,
                             (unsigned long)rs.fixes, (double)rs.last_fix_t_s,
                             (unsigned long)rs.outside, (unsigned long)rs.restarts,
                             ekf_initialized ? 1 : 0,
                             (double)imu_pos[0], (double)imu_pos[1], (double)imu_pos[2],
                             (double)imu_vel[0], (double)imu_vel[1], (double)imu_vel[2]);
                }
            }
        }

        TR_LP_LAP(SIM);

        // ==========================================================================
        // SECTION: Telemetry packing (NonSensorData)
        // ==========================================================================
        // Publish non-sensor summary (SI -> packed) for downstream logging/telem.
        non_sensor_data.time_us = logic_now_us;
        // #529: achieved-EKF-cadence witness; stays 0 until the EKF initializes.
        non_sensor_data.ekf_ticks = (uint16_t)ekf_tick_counter;
        // #1190: shock-gate trips (update ticks whose attitude was held).
        non_sensor_data.shock_gate_trips = (uint16_t)ekf.shockGateTrips();
        if (ekf_initialized) {
            float imu_quat[4];
            ekf.getQuaternion(imu_quat);
            non_sensor_data.q0 = (int16_t)lroundf(imu_quat[0] * 10000.0f);
            non_sensor_data.q1 = (int16_t)lroundf(imu_quat[1] * 10000.0f);
            non_sensor_data.q2 = (int16_t)lroundf(imu_quat[2] * 10000.0f);
            non_sensor_data.q3 = (int16_t)lroundf(imu_quat[3] * 10000.0f);
            non_sensor_data.e_pos = (int32_t)lroundf(imu_pos[0] * 100.0f);
            non_sensor_data.n_pos = (int32_t)lroundf(imu_pos[1] * 100.0f);
            non_sensor_data.u_pos = (int32_t)lroundf(imu_pos[2] * 100.0f);
            non_sensor_data.e_vel = (int32_t)lroundf(imu_vel[0] * 100.0f);
            non_sensor_data.n_vel = (int32_t)lroundf(imu_vel[1] * 100.0f);
            non_sensor_data.u_vel = (int32_t)lroundf(imu_vel[2] * 100.0f);
        }
        // During ground test the servo_control internal PID is bypassed —
        // fins are driven via setServoAngles() — so publish the standalone
        // roll PID output instead. Otherwise fall back to servo_control's
        // cached command.
        {
            float rc_deg = 0.0f;
            if (servo_enabled)
            {
                rc_deg = ground_test_active
                       ? last_external_roll_cmd_deg
                       : servo_control.getRollCmdDeg();
            }
            non_sensor_data.roll_cmd = (int16_t)lroundf(rc_deg * 100.0f);
        }
        non_sensor_data.baro_alt_rate_dmps = (int16_t)lroundf(kinematics.d_alt_est_ * 10.0f);
        non_sensor_data.flags = 0;
        if (kinematics.alt_landed_flag || (rocket_state == LANDED)) non_sensor_data.flags |= NSF_ALT_LANDED;
        if (kinematics.alt_apogee_flag) non_sensor_data.flags |= NSF_ALT_APOGEE;
        if (kinematics.vel_u_apogee_flag) non_sensor_data.flags |= NSF_VEL_APOGEE;
        if (nsfLaunchReported()) non_sensor_data.flags |= NSF_LAUNCH;
        if (burnout_detected) non_sensor_data.flags |= NSF_BURNOUT;
        if (guidance_active)  non_sensor_data.flags |= NSF_GUIDANCE;
        // Apogee detector outputs + master vote (#142/#143) plus relocated
        // reboot-recovery and guidance-enabled bits (formerly in pyro_status,
        // moved when pyro_status was reclaimed for 4-channel state).
        non_sensor_data.apogee_flags = 0;
        if (kinematics.gps_apogee_flag)   non_sensor_data.apogee_flags |= NSF2_GPS_APOGEE;
        if (kinematics.pitch_apogee_flag) non_sensor_data.apogee_flags |= NSF2_PITCH_APOGEE;
        if (kinematics.apogee_flag)       non_sensor_data.apogee_flags |= NSF2_MASTER_APOGEE;
        if (reboot_recovery_telem)        non_sensor_data.apogee_flags |= NSF2_REBOOT_RECOVERY;
        if (guidance_enabled)             non_sensor_data.apogee_flags |= NSF2_GUIDANCE_ENABLED;
        if (orient_thrust_mismatch)       non_sensor_data.apogee_flags |= NSF2_ORIENT_THRUST_MISMATCH;
        if (deployment_detected)          non_sensor_data.apogee_flags |= NSF2_DEPLOYED;
        // #474: sticky witness for a stalled sensor loop.  Nonzero drops mean
        // loop_fc() blocked long enough (an I2C poll/config-read) to overflow the
        // ISM6 handoff queue and lose IMU samples — the previously-silent all-
        // stream logging hole.  Read the HW collector (owns the queue + counter,
        // reset once at loop start) so the deepened queue's residual, if any, is
        // recorded in the log rather than vanishing.
        if (sensor_collector_hw.getIsm6QueueDrops() > 0)
            non_sensor_data.apogee_flags |= NSF2_FC_IMU_DROP;
        // Snapshot pyro state under spinlock for telemetry. With per-fire
        // arming the global "armed" bit just mirrors the live PYRO_ARM pin.
        bool arm_now;
        bool cont_known[4], cont_state[4], fired[4];
        portENTER_CRITICAL(&pyro_spinlock);
        arm_now = pyro_arm_pin_state;
        for (int i = 0; i < 4; ++i) {
            cont_known[i] = pyro_ch[i].cont_known;
            cont_state[i] = pyro_ch[i].cont;
            fired[i]      = (pyro_ch[i].state == PyroChState::Done);
        }
        portEXIT_CRITICAL(&pyro_spinlock);
        if (arm_now) non_sensor_data.flags |= NSF_PYRO_ARMED;
        // #393: report sim-active so the app's Stop-sim control survives BLE
        // reconnects (its local latch dies with the recreated BLEDevice).
        // #1766: for the whole of a sim's flight state, not only while it
        // runs -- a flown-out sim ends at LANDED and the FC holds LANDED
        // (#317) until the operator's Stop, which only that banner offers.
        // With the flag down there, a reconnect or a switch to the relay
        // lost the banner, and nothing told a held sim LANDED from a pad.
        if (sim_flight::reportsSim(sim_flight_latched, sensor_collector.isSimActive()))
            non_sensor_data.flags |= NSF_SIM_ACTIVE;
        non_sensor_data.rocket_state = (uint8_t)rocket_state;
        // 4-channel pyro status byte: bit pairs (cont, fired) per channel.
        // CONT bits reflect the last known reading (set during a CONT test
        // or while ARM is asserted mid-fire). Channels never measured stay
        // 0 — iOS UI surfaces "unknown" until the prelaunch test runs.
        {
            uint8_t ps = 0;
            static constexpr uint8_t CONT_BITS[4]  = {
                PSF_CH1_CONT, PSF_CH2_CONT, PSF_CH3_CONT, PSF_CH4_CONT };
            static constexpr uint8_t FIRED_BITS[4] = {
                PSF_CH1_FIRED, PSF_CH2_FIRED, PSF_CH3_FIRED, PSF_CH4_FIRED };
            for (int i = 0; i < 4; ++i) {
                if (cont_known[i] && cont_state[i]) ps |= CONT_BITS[i];
                if (fired[i])                       ps |= FIRED_BITS[i];
            }
            non_sensor_data.pyro_status = ps;
        }

        // Sensor health scorecard (#303): pack 2-bit verdicts for the operator's
        // pre-launch go/no-go (surfaced on iOS).  FC fills all but battery, which
        // the OC ORs in from POWERData before the LoRa relay.
        {
            uint32_t sh = 0;
            const uint32_t now_us_h = time_us();

            // Baro — in BMP585 range + fresh (mirrors #257 baro_healthy).
            //
            // #1137 item 10: stale is BAD, not DEGRADED.  These two entries
            // always claimed to mirror the flight loop's binary predicates,
            // and the flight loop treats a sensor that has stopped answering
            // as dead -- a stale baro fails baro_healthy, and a stale IMU
            // feeds 0.0f to kinematicChecks, which disables the #258
            // accel-only launch fallback and burnout detection.  Reporting
            // that as amber let iOS's readiness rollup (hardFault is built
            // from `.bad` alone) show "caution" for a rocket the FC had
            // already given up on.  Now the mirror is real, which also makes
            // SH_DEGRADED unreachable for these two by design: the underlying
            // predicate has no middle value to report.
            //
            // Debounced (2 s to assert, 5 s to clear) so a single missed poll
            // cannot strobe the operator's go/no-go light.
            static sensor_staleness::State baro_stale_dbnc;
            static sensor_staleness::State imu_stale_dbnc;

            SensorHealthState baro_st = SH_BAD;
            if (have_bmp_si) {
                const bool fresh = (uint32_t)(now_us_h - bmp_latest_si.time_us) < 500000u;
                const bool stale = sensor_staleness::step(baro_stale_dbnc, fresh, now_ms);
                const bool inrange = baroPressureInRange(bmp_latest_si.pressure);
                baro_st = (inrange && !stale) ? SH_OK : SH_BAD;
            }
            sh = shSet(sh, SH_BARO_SHIFT, baro_st);

            // IMU — present + fresh (mirrors #259 ism6_fresh).
            SensorHealthState imu_st = SH_BAD;
            if (have_ism6_si) {
                const bool fresh = (uint32_t)(now_us_h - ism6_latest_si.time_us) < 100000u;
                imu_st = sensor_staleness::step(imu_stale_dbnc, fresh, now_ms)
                         ? SH_BAD : SH_OK;
            }
            sh = shSet(sh, SH_IMU_SHIFT, imu_st);

            // EKF — the FILTER's own health, not the board-orientation auto-detect
            // (#238): that residual is a mounting-config signal that reads large off
            // the vertical pad and says nothing about the Kalman state.  BAD until
            // initialized; DEGRADED if diverging (isHealthy()'s NaN-repair cooldown)
            // or the covariance hasn't converged — stabilizeP() pins the diagonals
            // at P_MAX_* on divergence, which a finite isHealthy() can't see, so we
            // check the worst attitude + velocity variance directly.  OK = converged.
            SensorHealthState ekf_st = SH_BAD;
            if (ekf_initialized) {
                float covO[3], covV[3];
                ekf.getCovOrient(covO);
                ekf.getCovVel(covV);
                const float att_var = fmaxf(covO[0], fmaxf(covO[1], covO[2]));
                const float vel_var = fmaxf(covV[0], fmaxf(covV[1], covV[2]));
                const bool converged = att_var < config::EKF_ATT_VAR_OK &&
                                       vel_var < config::EKF_VEL_VAR_OK;
                ekf_st = (ekf.isHealthy() && converged) ? SH_OK : SH_DEGRADED;

                // #508: the gyro bias is FROZEN IN at launch — accel/mag updates
                // are gated off for the whole flight, so whatever it holds when we
                // leave the pad integrates into attitude at that rate for the
                // entire ascent (5 dps → 5°/s → ~50° by apogee on a 10 s climb),
                // and guidance keys off attitude.  Two independent no-go signals:
                //
                //   1. the estimate itself is out of spec / the bound had to bite
                //      (gyroBiasHealthy: |bias| ≤ 3 dps, sigma sane, 0 clips), or
                //   2. the observability gate is TRIPPING on the pad — meaning the
                //      filter is being fed accel/mag data inconsistent with its own
                //      state (bad mounting, a steel rail deflecting the mag, a stale
                //      hard-iron cal).  The bias may have survived intact, but the
                //      setup is wrong and you want to know BEFORE it gets frozen.
                //
                // Amber rather than red: it degrades attitude/guidance, it does not
                // by itself endanger recovery.
                static uint32_t last_gbias_trips   = 0;
                static uint32_t gbias_trip_seen_ms = 0;
                const uint32_t trips_now = ekf.gyroBiasGateTrips();
                if (trips_now != last_gbias_trips) {
                    last_gbias_trips   = trips_now;
                    gbias_trip_seen_ms = now_ms;
                }
                const bool gbias_tripping_recently =
                    gbias_trip_seen_ms != 0 && (now_ms - gbias_trip_seen_ms) < 5000U;

                if ((!ekf.gyroBiasHealthy() || gbias_tripping_recently) && ekf_st == SH_OK) {
                    ekf_st = SH_DEGRADED;
                }

                // #1190: the shock gate is holding the attitude (a gyro or
                // accelerometer axis at its rail inside its settle window) or
                // has tripped in the last 5 s.  On the pad that is the rocket being
                // knocked about; in flight, the attitude just spent a window
                // not integrating.  Amber, like the gate above.
                static uint32_t last_shock_trips   = 0;
                static uint32_t shock_trip_seen_ms = 0;
                const uint32_t shock_now = ekf.shockGateTrips();
                if (shock_now != last_shock_trips) {
                    last_shock_trips   = shock_now;
                    shock_trip_seen_ms = now_ms;
                }
                const bool shock_recent =
                    shock_trip_seen_ms != 0 && (now_ms - shock_trip_seen_ms) < 5000U;
                if ((ekf.shockGateHeld() || shock_recent) && ekf_st == SH_OK) {
                    ekf_st = SH_DEGRADED;
                }
            }
            sh = shSet(sh, SH_EKF_SHIFT, ekf_st);

            // Mag — present + fresh (cal-residual refinement is a follow-up;
            // amber-only).  #1111: have_*_si latches on the first sample, so
            // presence alone stayed OK for the rest of the flight after the
            // chip stopped answering; a stalled or rail-less mag now reads
            // DEGRADED once its last sample is 500 ms old (the baro's window;
            // 50 missed samples at 100 Hz).
            SensorHealthState mag_st = SH_NA;
            if (have_iis2mdc_si) {
                const bool fresh = (uint32_t)(now_us_h - iis2mdc_latest_si.time_us) < 500000u;
                mag_st = fresh ? SH_OK : SH_DEGRADED;
            } else if (have_mmc_si) {
                const bool fresh = (uint32_t)(now_us_h - mmc_latest_si.time_us) < 500000u;
                mag_st = fresh ? SH_OK : SH_DEGRADED;
            }
            // #1304: the "cal-residual refinement" this comment used to defer.
            // A present, fresh magnetometer whose field magnitude does not match
            // the model is not healthy — it is uncalibrated, and it will not be
            // fused.  Amber, on the pad, where it can still be fixed.
            if (mag_st == SH_OK && ekf.getMagReferenceValid() && ekf.getMagCalSuspect()) {
                mag_st = SH_DEGRADED;
            }
            // #1773: the board's MMC5983MA wanted but not brought up is a
            // failed sensor, not one the board does not carry (N/A), as the
            // barometer's is
            if (mag_st == SH_NA && config::USE_MMC5983MA && sensor_collector_hw.mmc5983maMissing()) {
                mag_st = SH_BAD;
            }
            sh = shSet(sh, SH_MAG_SHIFT, mag_st);

            // #1303: keep trying to program a stored hard iron that could not be
            // written at boot (chip not up yet).  Cheap, one I2C write, and only
            // while something is actually pending.
            if (pending_mag_apply && !mag_cal_session_active) {
                applyPendingMagOffset("retry");
            }

            // GNSS — OK needs a 3D fix + enough sats (+ horizontal accuracy,
            // but only when that gate is enabled: config::GNSS_MAX_HACC_M == 0
            // is a "disabled" sentinel, so comparing against it would make OK
            // unreachable).  DEGRADED = 3D fix but marginal; BAD = no 3D fix.
            //
            // #1137 item 12: and fresh.  have_gnss_si latches on the first
            // sample and gnss_latest_si keeps its last value forever, so
            // without this a receiver that died right after acquiring one 3D
            // fix reported SH_OK for the rest of the session -- to the app and
            // over the LoRa relay.  DEGRADED rather than BAD: unlike the baro
            // and the IMU, a dead GNSS does not ground the rocket (the app's
            // hardFault rollup deliberately excludes it, and #557 covers the
            // fly-without-GNSS case separately), but it must not read green.
            static sensor_staleness::State gnss_stale_dbnc;
            const bool gnss_sh_fresh =
                have_gnss_si &&
                (uint32_t)(now_us_h - gnss_latest_si.time_us) < 2000000u;
            const bool gnss_sh_stale =
                sensor_staleness::step(gnss_stale_dbnc, gnss_sh_fresh, now_ms);

            SensorHealthState gnss_st = SH_BAD;
            if (have_gnss_si && gnss_latest_si.fix_mode >= 3U) {
                const bool hacc_ok = (config::GNSS_MAX_HACC_M <= 0.0f) ||
                                     (gnss_latest_si.horizontal_accuracy < config::GNSS_MAX_HACC_M);
                gnss_st = (!gnss_sh_stale &&
                           gnss_latest_si.num_sats >= config::GNSS_MIN_SATS && hacc_ok)
                          ? SH_OK : SH_DEGRADED;
            }
            sh = shSet(sh, SH_GNSS_SHIFT, gnss_st);

            // Per-channel pyro (#303): only configured channels matter.  Carried
            // in sensor_health because LoRaData has no pyro_status, so on a
            // base-station relay this is the only pyro signal.
            //
            // #1775 (pyroChannelHealth, PyroConfigGate.h): a channel whose
            // trigger fails the check reads BAD whatever its continuity, since
            // it cannot fire when it is needed. The apply path refuses such a
            // config, so only a record loaded from NVS at boot (saved before
            // the check, or corrupted) can hold one. The measured-continuity
            // bits below still say whether its e-match is there.
            for (int i = 0; i < 4; ++i) {
                const SensorHealthState pst =
                    pyroChannelHealth(pyroChEnabled(i), pyroChMode(i), pyroChValue(i),
                                      cont_known[i], cont_state[i]);
                sh = shSet(sh, SH_PYRO_SHIFT[i], pst);

                // Measured continuity, NOT config-gated — the ground-test
                // answer, which the gated bits above cannot give for a channel
                // that isn't armed for this flight. Mirrors the pyro_status
                // CONT bit (also ungated) onto the LoRa path, where
                // pyro_status does not exist.
                sh = shSet(sh, SH_PYRO_MEAS_SHIFT[i],
                           !cont_known[i] ? SH_NA
                                          : (cont_state[i] ? SH_OK : SH_BAD));
            }

            // #557: GNSS-absent degraded-flight verdict (distinct from the fix
            // health at SH_GNSS above).  SH_BAD = the FC initialized the EKF on
            // the baro+IMU-only path because the module failed bring-up; guidance
            // is off and there is no absolute position.  Rides sensor_health to
            // the app on BOTH the direct-BLE and LoRa/BS-relay paths so the
            // degraded banner shows regardless of transport.
            sh = shSet(sh, SH_GNSS_ABSENT_SHIFT,
                       gnss_absent_flight ? SH_BAD : SH_NA);

            // Battery bits (12-13) left N/A — the OC fills them from POWERData.
            non_sensor_data.sensor_health = sh;
        }

        if ((logic_now_us - last_non_sensor_tx_time_us) >= non_sensor_tx_period_us)
        {
            last_non_sensor_tx_time_us = logic_now_us;
            memcpy(non_sensor_data_buffer, &non_sensor_data, SIZE_OF_NON_SENSOR_DATA);
            (void)enqueueI2STx(NON_SENSOR_MSG,
                               non_sensor_data_buffer,
                               SIZE_OF_NON_SENSOR_DATA);

            // #1154 item 4: the FC's own camera truth, at 5 Hz.  Sub-rated off
            // this block rather than given its own timer, for the reason the
            // guidance-telemetry send below is: this is the FC's one periodic
            // I2S tick, so a signal that rides it cannot drift away from the
            // frame accounting the link budget is built on.  Sent in EVERY
            // state, not just INFLIGHT — the camera is started and stopped on
            // the pad, which is exactly where the stale-state bug bit.
            static uint32_t last_fc_status_tx_us = 0;
            if ((logic_now_us - last_fc_status_tx_us) >= config::FC_STATUS_PERIOD_US)
            {
                last_fc_status_tx_us = logic_now_us;
                // "Engaged", not "recording" — see FCS_CAMERA_ENGAGED. This is
                // the same composite cameraAbortAndPowerOff() uses, so the
                // report and the abort cannot disagree about what "active"
                // means.
                const bool camera_engaged =
                    camera_recording || camera_gate_on ||
                    (camera_start_phase != CameraStartPhase::Idle);
                FcStatusData fc_status{};
                fc_status.time_us = logic_now_us;
                fc_status.flags   =
                    (uint8_t)(camera_engaged ? FCS_CAMERA_ENGAGED : 0u);
#if TR_RAW_NAV_P4
                // the raw vote guard latched (it withholds the filter's apogee votes only
                // where config::RAW_VOTE_GUARD_ACTS; otherwise it is the would-have)
                if (raw_guard.latched) fc_status.flags |= FCS_RAW_VOTES_WITHHELD;
#endif
#if ((defined(TR_GNSS_DRIVER_AUTO) && TR_GNSS_DRIVER_AUTO) || (defined(TR_GNSS_DRIVER_SDR) && TR_GNSS_DRIVER_SDR)) && !(defined(TR_BENCH_SDR_AID) && TR_BENCH_SDR_AID)
                // the gnss-sdr-dev board's own IMU: aiding its loops or not (the apps' dot)
                fc_status.flags = fcStatusWithGnssImu(
                    fc_status.flags,
                    sdr_imu_tracker.state(sensor_collector_hw.gnssType() == GNSS_TYPE_SDR, esp_timer_get_time()));
#endif
                // #1755: on AUTO mounting, whether a still pad window confirmed
                // the frame lately (the apps' "Mounting" dot; NA on a manual
                // code and off the pad)
                fc_status.flags = fcStatusWithMount(
                    fc_status.flags,
                    MountHealthPolicy::state(b2r_active_mode == ORIENT_MODE_MANUAL,
                                             rocket_state == READY || rocket_state == PRELAUNCH,
                                             orient_last_window_ms, time_ms()));
                // #1409: the hold-up cap, where this board's sense line is
                // ours (V10/V11): the latest once-a-second reading.
                fc_status.scap_mv = FCS_SCAP_NO_READING;
                if (config::SCAP_ADC_PIN >= 0)
                {
                    fc_status.flags  |= FCS_SCAP_SENSE;
                    fc_status.scap_mv = (uint16_t)scap_field.load(std::memory_order_relaxed);
                }
                uint8_t fc_status_buf[sizeof(FcStatusData)];
                memcpy(fc_status_buf, &fc_status, sizeof(fc_status_buf));
                (void)enqueueI2STx(FC_STATUS_MSG,
                                   fc_status_buf,
                                   (uint8_t)sizeof(fc_status_buf));
            }

            // Send guidance telemetry during guided coast, at
            // config::GUIDANCE_TELEM_RATE_HZ (250 = every second NonSensor
            // frame since #1137 item 13 — see the I2S link budget in config.h).
            if (guidance_active)
            {
                static uint32_t guid_telem_counter = 0;
                if (++guid_telem_counter >=
                    (config::NON_SENSOR_UPDATE_RATE / config::GUIDANCE_TELEM_RATE_HZ))
                {
                    guid_telem_counter = 0;
                    GuidanceTelemData gtd = {};
                    gtd.time_us            = logic_now_us;
                    gtd.accel_cmd_n_cmps2  = (int16_t)lroundf(guidance.getAccelNorthCmd() * 100.0f);
                    gtd.accel_cmd_e_cmps2  = (int16_t)lroundf(guidance.getAccelEastCmd() * 100.0f);
                    gtd.lateral_offset_cm  = (int16_t)lroundf(guidance.getLateralOffset() * 100.0f);
                    gtd.los_angle_cdeg     = (int16_t)lroundf(guidance.getLosAngleDeg() * 100.0f);
                    gtd.closing_vel_cmps   = (int16_t)lroundf(guidance.getClosingVelocity() * 100.0f);
                    gtd.pitch_fin_cmd_cdeg = (int16_t)lroundf(pn_last_pitch_fin_deg * 100.0f);
                    gtd.yaw_fin_cmd_cdeg   = (int16_t)lroundf(pn_last_yaw_fin_deg * 100.0f);
                    gtd.guid_flags = (guidance_active ? 1u : 0u) | (burnout_detected ? 2u : 0u);
                    uint8_t gtd_buf[sizeof(GuidanceTelemData)];
                    memcpy(gtd_buf, &gtd, sizeof(GuidanceTelemData));
                    (void)enqueueI2STx(GUIDANCE_TELEM_MSG, gtd_buf, sizeof(GuidanceTelemData));
                }
            }
            // Enabled in flight but not steering: the same frame at
            // config::GUIDANCE_STATUS_RATE_HZ, its guid_flags saying why
            // (guidance_gate_policy.h).  No commands are computed, so those
            // fields are 0; the offset is from the launch origin, so a
            // tracking problem shows before guidance ever engages.
            else if (guidance_enabled && servo_enabled && rocket_state == INFLIGHT)
            {
                static uint32_t guid_status_counter = 0;
                if (++guid_status_counter >=
                    (config::NON_SENSOR_UPDATE_RATE / config::GUIDANCE_STATUS_RATE_HZ))
                {
                    guid_status_counter = 0;
                    GuidanceTelemData gtd = {};
                    gtd.time_us = logic_now_us;
                    if (guidance_origin.valid) {
                        // Clamped: this stream runs through the descent, where
                        // drift passes the int16's 327 m.
                        const float off_cm = 100.0f * hypotf(imu_pos[0] - guidance_origin.e_m,
                                                             imu_pos[1] - guidance_origin.n_m);
                        gtd.lateral_offset_cm = (int16_t)lroundf(fminf(off_cm, 32767.0f));
                    }
                    gtd.closing_vel_cmps = (int16_t)lroundf(imu_vel[2] * 100.0f);  // station-keep's v_cl: climb rate
                    gtd.guid_flags = (uint8_t)((burnout_detected ? GuidanceGatePolicy::GF_BURNOUT : 0u) |
                                               (guidance_inhibit_flags & GuidanceGatePolicy::GF_REASONS));
                    uint8_t gtd_buf[sizeof(GuidanceTelemData)];
                    memcpy(gtd_buf, &gtd, sizeof(GuidanceTelemData));
                    (void)enqueueI2STx(GUIDANCE_TELEM_MSG, gtd_buf, sizeof(GuidanceTelemData));
                }
            }
        }
        TR_LP_LAP(TELEM);
    }
    
    const uint32_t now_ms_svc = time_ms();
    serviceBootCue(now_ms_svc);        // #1188: before the heartbeat decides
    serviceHeartbeat(now_ms_svc);
    serviceBlueLedFlash(now_ms_svc);
    serviceCameraStart(now_ms_svc);
    serviceCameraStop(now_ms_svc);
    TR_LP_LAP(SERVICES);

    // ==========================================================================
    // SECTION: Periodic diagnostics
    // ==========================================================================
#if defined(CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS) && defined(CONFIG_FREERTOS_USE_TRACE_FACILITY)
    {
        static uint32_t last_cpu_report_ms = 0;
        if ((now_ms_svc - last_cpu_report_ms) >= 5000U)
        {
            last_cpu_report_ms = now_ms_svc;
            cpuLoadReport();
        }
    }
#endif
    // --- Periodic poll-task timing diagnostics (once per second) ---
    {
        static uint32_t last_poll_diag_ms = 0;
        if ((now_ms_svc - last_poll_diag_ms) >= 1000U)
        {
            last_poll_diag_ms = now_ms_svc;
            PollTimingSnapshot pt = {};
            sensor_collector.getPollTimingSnapshot(pt);
            ESP_LOGI(TAG, "[GAP DIAG] iter_max=%lu gnss_max=%lu bmp_max=%lu mmc_max=%lu ism6_max=%lu us",
                          (unsigned long)pt.poll_iter_max_us,
                          (unsigned long)pt.gnss_max_us,
                          (unsigned long)pt.bmp_max_us,
                          (unsigned long)pt.mmc_max_us,
                          (unsigned long)pt.ism6_read_max_us);
            // #1154 item 14: every counter on this line is per-second except
            // imu_q_drops, which resetPollTimingSnapshot() deliberately does
            // NOT clear — it is zeroed once at the top of loop_fc and is
            // cumulative from there, so that a stall stays visible after the
            // second it happened in.  Labelled rather than reset: making it
            // per-second would destroy exactly that property.
            // #1140 item 2: bmp_coalesced is the BMP585 stall gauge — interrupts
            // banked while the poll task was away and collapsed into one read.
            // Not data loss (the part has no FIFO), but it is the same stall
            // imu_q_drops witnesses from the other side, and it used to be
            // spent as one redundant SPI transaction each.
            ESP_LOGI(TAG, "[GAP DIAG] gaps>10ms=%lu worst=%lu us | gnss calls=%lu >1ms=%lu >5ms=%lu >10ms=%lu | imu_q_drops=%lu bmp_coalesced=%lu (cumulative)",
                          (unsigned long)pt.gap_count,
                          (unsigned long)pt.gap_worst_us,
                          (unsigned long)pt.gnss_calls,
                          (unsigned long)pt.gnss_over_1ms,
                          (unsigned long)pt.gnss_over_5ms,
                          (unsigned long)pt.gnss_over_10ms,
                          (unsigned long)pt.ism6_queue_drops,
                          (unsigned long)sensor_collector_hw.getBmp585StaleIrqDrops());
            ESP_LOGI(TAG, "[GAP DIAG] i2s enqueue ok/drop=%lu/%lu tx ok/fail=%lu/%lu last_err=%d q_free=%u",
                          (unsigned long)i2s_tx_enqueue_ok,
                          (unsigned long)i2s_tx_enqueue_drop,
                          (unsigned long)i2s_tx_ok,
                          (unsigned long)i2s_tx_fail,
                          i2s_last_tx_err,
                          (unsigned)(i2s_tx_queue ? uxQueueSpacesAvailable(i2s_tx_queue) : 0));
            ESP_LOGI(TAG, "[GAP DIAG] getOutReady_max=%lu us  query ok/fail=%lu/%lu",
                          (unsigned long)i2c_gor_max_us,
                          (unsigned long)i2c_query_ok,
                          (unsigned long)i2c_query_fail);
            i2c_gor_max_us = 0;
            sensor_collector.resetPollTimingSnapshot();

            // Loop timing instrumentation
            if (lt_ekf_count > 0) {
                ESP_LOGI(TAG, "[TIMING] ekf: avg=%lu max=%lu us cnt=%lu | loop: cnt=%lu/s",
                              (unsigned long)(lt_ekf_total_us / lt_ekf_count),
                              (unsigned long)lt_ekf_max_us,
                              (unsigned long)lt_ekf_count,
                              (unsigned long)lt_loop_count);
            } else {
                ESP_LOGI(TAG, "[TIMING] ekf: not running | loop: cnt=%lu/s",
                              (unsigned long)lt_loop_count);
            }
            lt_ekf_total_us = 0;
            lt_ekf_max_us = 0;
            lt_ekf_count = 0;
            lt_loop_count = 0;

            // Sensor data flow diagnostic
            ESP_LOGI(TAG, "[SENSOR] reads/s: ism6=%lu (win n=%.1f max=%lu) bmp=%lu bmp_bad=%lu mmc=%lu iis=%lu gnss=%lu | bmp_p=%.0f ism6_gz=%.1f drdy_pin=%d",
                          (unsigned long)dbg_ism6_reads,
                          dbg_ism6_passes ? (double)dbg_ism6_reads / (double)dbg_ism6_passes : 0.0,
                          (unsigned long)dbg_ism6_win_max,
                          (unsigned long)dbg_bmp_reads,
                          (unsigned long)dbg_bmp_bad_reads,
                          (unsigned long)dbg_mmc_reads,
                          (unsigned long)dbg_iis2mdc_reads,
                          (unsigned long)dbg_gnss_reads,
                          have_bmp_si ? (double)bmp_latest_si.pressure : 0.0,
                          have_ism6_si ? (double)ism6_latest_si.gyro_z : 0.0,
                          gpio_get_level((gpio_num_t)config::ISM6HG256_INT));
            // #1485: FIFO capture health (cumulative). Overruns or counter gaps
            // mean samples were lost; resyncs mean the sample clock re-anchored.
            if (sensor_collector_hw.ism6FifoCapture())
            {
                SensorCollector::Ism6FifoStats fs = {};
                sensor_collector_hw.getIsm6FifoStats(fs);
                ESP_LOGI(TAG, "[IMU FIFO] bursts=%lu ovr=%lu incomplete=%lu gaps=%lu resync=%lu max_words=%lu period=%.2fus (cumulative)",
                              (unsigned long)fs.bursts, (unsigned long)fs.overruns,
                              (unsigned long)fs.incomplete_slots, (unsigned long)fs.counter_gaps,
                              (unsigned long)fs.resyncs, (unsigned long)fs.max_words, (double)fs.period_us);
            }
            dbg_ism6_reads = 0;
            dbg_ism6_passes = 0;
            dbg_ism6_win_max = 0;
            dbg_bmp_reads = 0;
            dbg_bmp_bad_reads = 0;
            dbg_mmc_reads = 0;
            dbg_iis2mdc_reads = 0;
            dbg_gnss_reads = 0;

            // IIS2MDC poll health (#1111).  Quiet while healthy: printed only
            // when a read failed this second, the chip is stalled, or a stall
            // began/ended since the last print.  ok/fail are per-second
            // deltas; stalls/rec are lifetime; worst is the longest single
            // attempt (read or stall probe) since boot — how much of the IMU
            // poll loop one failing mag transaction costs.
            if (sensor_collector.isIIS2MDCActive())
            {
                static IIS2MDCDebugSnapshot prev_iis_snap = {};
                IIS2MDCDebugSnapshot now_iis_snap;
                sensor_collector.getIIS2MDCDebugSnapshot(now_iis_snap);
                const uint32_t iis_fail_delta = now_iis_snap.read_fail - prev_iis_snap.read_fail;
                if (iis_fail_delta != 0 || now_iis_snap.stalled ||
                    now_iis_snap.stall_events != prev_iis_snap.stall_events ||
                    now_iis_snap.recoveries   != prev_iis_snap.recoveries)
                {
                    ESP_LOGW(TAG, "[MAG DIAG] iis2mdc read ok/fail=%lu/%lu stalls=%lu rec=%lu "
                                  "worst=%lu us%s",
                                  (unsigned long)(now_iis_snap.read_ok - prev_iis_snap.read_ok),
                                  (unsigned long)iis_fail_delta,
                                  (unsigned long)now_iis_snap.stall_events,
                                  (unsigned long)now_iis_snap.recoveries,
                                  (unsigned long)now_iis_snap.read_max_us,
                                  now_iis_snap.stalled ? " STALLED" : "");
                }
                prev_iis_snap = now_iis_snap;
            }

            // MMC5983MA-specific diagnostic — we've been seeing mmc=0 reads/s
            // with no visible cause from the [SENSOR] line alone. This surfaces
            // the internal counters already maintained by TR_Sensor_Collector
            // so we can tell where MMC data is getting stuck:
            //   isr      = data-ready interrupts fired (ideally ~200/s)
            //   proc     = ISR handler woke the task (should match isr)
            //   read_ok  = SPI readFieldsXYZ returned true
            //   read_fail= SPI read error
            //   clr_ok/f = interrupt-clear SPI ops
            //   lost     = stall-recovery tripped (sensor went silent)
            //   rec ok/a = recovery-reinit attempts / successes
            //   int_pin  = live state of MMC5983MA INT line
            // Skipped when the IIS2MDC won the boot-time probe: the MMC path
            // was never started, so every counter is a meaningless zero (and
            // reads as a dead sensor to anyone reviewing the log).
            // #1773: nor when the MMC5983MA never came up (the same zeros).
            if (!sensor_collector.isIIS2MDCActive() && !sensor_collector_hw.mmc5983maMissing())
            {
                static MMC5983MADebugSnapshot prev_mmc_snap = {};
                MMC5983MADebugSnapshot now_mmc_snap;
                sensor_collector.getMMC5983MADebugSnapshot(now_mmc_snap);
                ESP_LOGI(TAG, "[MMC DIAG] isr=%lu proc=%lu read ok/fail=%lu/%lu clr ok/fail=%lu/%lu "
                              "lost=%lu rec %lu/%lu int_pin=%d",
                              (unsigned long)(now_mmc_snap.isr_hits         - prev_mmc_snap.isr_hits),
                              (unsigned long)(now_mmc_snap.process_hits     - prev_mmc_snap.process_hits),
                              (unsigned long)(now_mmc_snap.read_ok          - prev_mmc_snap.read_ok),
                              (unsigned long)(now_mmc_snap.read_fail        - prev_mmc_snap.read_fail),
                              (unsigned long)(now_mmc_snap.clear_ok         - prev_mmc_snap.clear_ok),
                              (unsigned long)(now_mmc_snap.clear_fail       - prev_mmc_snap.clear_fail),
                              (unsigned long)(now_mmc_snap.cmm_lost_hits    - prev_mmc_snap.cmm_lost_hits),
                              (unsigned long)(now_mmc_snap.recovery_success - prev_mmc_snap.recovery_success),
                              (unsigned long)(now_mmc_snap.recovery_attempts- prev_mmc_snap.recovery_attempts),
                              config::MMC5983MA_INT >= 0
                                  ? gpio_get_level((gpio_num_t)config::MMC5983MA_INT)
                                  : -1);
                prev_mmc_snap = now_mmc_snap;
            }
        }
    }

    // --- Periodic EKF diagnostics (once per second) ---
    {
        static uint32_t last_ekf_diag_ms = 0;
        if (ekf_initialized && (now_ms_svc - last_ekf_diag_ms) >= 1000U)
        {
            last_ekf_diag_ms = now_ms_svc;

            // Horizontal azimuth of the rocket's body-Z axis in NED. This is *not*
            // a roll in the Euler sense -- it's only a useful roll proxy when the
            // rocket is near vertical (body-Z ≈ world-Z, so its horizontal
            // projection rotates with vehicle roll about the vertical axis).
            // At low pitch this is dominated by yaw and will diverge from
            // euler_roll arbitrarily; that divergence is itself a useful informal
            // indicator of how close euler_roll is to gimbal lock.
            float quat[4];
            ekf.getQuaternion(quat);
            float qw = quat[0], qx = quat[1], qy = quat[2], qz = quat[3];
            float z_n = 2.0f * (qx * qz + qw * qy);
            float z_e = 2.0f * (qy * qz - qw * qx);
            float bodyZ_az_deg = -atan2f(z_e, z_n) * (180.0f / (float)M_PI);

            // Euler angles (erratic near pitch=90° due to gimbal lock)
            float rpy[3];
            ekf.getOrientEst(rpy);
            float euler_roll_deg = rpy[0] * (180.0f / (float)M_PI);
            float pitch_deg = rpy[1] * (180.0f / (float)M_PI);
            float yaw_deg = rpy[2] * (180.0f / (float)M_PI);

            // cos²(pitch) — magnetometer correction scale factor in Mahony AHRS
            float sp = sinf(rpy[1]);
            float cos2p = 1.0f - sp * sp;

            // Magnetometer field strength and validity (EKF gate: 15–80 µT)
            // Prefer IIS2MDC (new PCB), fall back to MMC5983MA (legacy).
            float mag_uT = 0.0f;
            const char* mag_status = "NONE";
            const char* mag_src = "-";
            if (have_iis2mdc_si) {
                float mx = (float)iis2mdc_latest_si.mag_x_uT;
                float my = (float)iis2mdc_latest_si.mag_y_uT;
                float mz = (float)iis2mdc_latest_si.mag_z_uT;
                mag_uT = sqrtf(mx * mx + my * my + mz * mz);
                mag_status = (mag_uT >= 15.0f && mag_uT <= 80.0f) ? "OK" : "REJ";
                mag_src = "IIS";
            } else if (have_mmc_si) {
                float mx = (float)mmc_latest_si.mag_x_uT;
                float my = (float)mmc_latest_si.mag_y_uT;
                float mz = (float)mmc_latest_si.mag_z_uT;
                mag_uT = sqrtf(mx * mx + my * my + mz * mz);
                mag_status = (mag_uT >= 15.0f && mag_uT <= 80.0f) ? "OK" : "REJ";
                mag_src = "MMC";
            }

            // Gyro bias estimate (rad/s → deg/s for readability)
            float gb[3];
            ekf.getRotRateBias(gb);

            ESP_LOGI(TAG, "[EKF DIAG] roll(euler)=%.1f roll(bodyZ_az)=%.1f pitch=%.1f yaw=%.1f cos2p=%.4f",
                          (double)euler_roll_deg,
                          (double)bodyZ_az_deg,
                          (double)pitch_deg,
                          (double)yaw_deg,
                          (double)cos2p);
            // #508: trips/clips make a laundered bias visible on the console — a
            // healthy pad shows 0/0. Non-zero trips mean accel/mag data
            // inconsistent with the filter's state is arriving; clips mean the
            // physical bound had to bite, which should never happen in the field.
            ESP_LOGI(TAG, "[EKF DIAG] mag[%s]=%.1fuT(%s) gyro_bias=[%.3f,%.3f,%.3f]dps "
                          "(sig=%.2f trips=%u clips=%u %s) shock=%u/%u",
                          mag_src,
                          (double)mag_uT,
                          mag_status,
                          (double)(gb[0] * 180.0f / (float)M_PI),
                          (double)(gb[1] * 180.0f / (float)M_PI),
                          (double)(gb[2] * 180.0f / (float)M_PI),
                          (double)ekf.gyroBiasSigmaMaxDps(),
                          (unsigned)ekf.gyroBiasGateTrips(),
                          (unsigned)ekf.gyroBiasClipCount(),
                          ekf.gyroBiasHealthy() ? "OK" : "NO-GO",
                          (unsigned)ekf.shockGateTrips(),        // #1190 trips / held ticks
                          (unsigned)ekf.shockGateHoldTicks());
        }
    }

    TR_LP_LAP(DIAG);
    tr_lp_maybe_report();

    // Give back remainder of time slice
    taskYIELD();
}

// ==========================================================================
// SECTION: Rescue mode loop
// ==========================================================================
// What a board in rescue mode runs instead of the flight task: the OC poll,
// pipelined exactly as loop_fc() does it (read the answer the last query
// staged, then send the next), and the three OTA commands through the same
// handlers. Every other command is dropped and logged. No sensor, servo,
// camera, state-machine or pyro code runs, so nothing here can arm or fire.
//
// Core 1 like the flight task, but at a modest priority and asleep most of
// each pass, so fcOtaParserTask (prio 3, same core) drains the image ring
// whenever a transfer is running.
static void fcRescueTask(void*)
{
    esp_task_wdt_add(nullptr);   // a wedge panics and comes back to rescue mode
    const OutStatusQueryData query = fcRescueStatusQuery();
    bool     query_pending   = false;
    uint32_t last_poll_ms    = 0;
    // #402: no polls while the OC resets its slave. Starts closed: the snapshot
    // ask that admitted this mode sends a RESYNC after every dry read, and the
    // first poll must not land on the reset it asked for.
    uint32_t quiet_until_ms  = time_ms() + config::I2C_RESYNC_GRACE_MS;
    uint32_t consec_fails    = 0;
    uint32_t id_throttle     = 1000;   // identity on the first poll, then every ~2 s
    uint32_t last_status_ms  = time_ms();
    uint32_t dropped         = 0;

    for (;;)
    {
        const uint32_t now_ms = time_ms();

        // #1116 / #1122: the session's own way out, and the master-TX retry,
        // exactly as loop_fc() runs them.
        if (fc_ota_data_mode) fcOtaServiceSessionWatchdog(now_ms);
        fcServiceI2sTxRecovery();

        if ((uint32_t)(now_ms - last_poll_ms) >= 250U &&
            (int32_t)(now_ms - quiet_until_ms) >= 0)
        {
            last_poll_ms = now_ms;
            xSemaphoreTake(i2c_bus_mutex, portMAX_DELAY);
            bool read_ok = false;
            bool resync_sent = false;
            cfg_read_cache_len = 0;

            if (query_pending)
            {
                uint8_t buf[COMBINED_READ_SIZE] = {};
                if (i2c_interface.masterRead(buf, COMBINED_READ_SIZE, 50) == ESP_OK)
                {
                    uint8_t type = 0;
                    uint8_t payload[OUT_STATUS_PAYLOAD_BYTES] = {};
                    size_t  len = 0;
                    if (TR_I2C_Interface::unpackMessage(buf, OUT_STATUS_FRAME_BYTES, type,
                                                        payload, sizeof(payload), len, true) &&
                        type == OUT_STATUS_RESPONSE && len >= 1)
                    {
                        read_ok = true;
                        if (payload[0] != 0) { out_ready = true; out_ready_last_ms = now_ms; }
                        if (len >= 2)
                        {
                            out_pending_command = payload[1];
                            out_pending_epoch   = (len >= 3) ? payload[2] : 0U;
                            oc_cmd_gate.observe(payload[1]);
                        }
                        memcpy(cfg_read_cache, buf + OUT_STATUS_FRAME_BYTES,
                               COMBINED_READ_SIZE - OUT_STATUS_FRAME_BYTES);
                        cfg_read_cache_len = COMBINED_READ_SIZE - OUT_STATUS_FRAME_BYTES;
                    }
                }
                if (read_ok) { i2c_query_ok++; consec_fails = 0; }
                else
                {
                    i2c_query_fail++;
                    // #402: a run of failed reads is the OC's slave TX ring out
                    // of step. Ask it to reset and keep the bus quiet meanwhile.
                    if (++consec_fails % 8 == 0)
                    {
                        (void)i2c_interface.sendMessage(I2C_TX_RESYNC, nullptr, 0, 10);
                        quiet_until_ms = now_ms + config::I2C_RESYNC_GRACE_MS;
                        query_pending = false;
                        resync_sent = true;
                        ESP_LOGW(TAG, "[RESCUE] %u failed OC reads: RESYNC sent, bus "
                                      "quiet for %u ms", (unsigned)consec_fails,
                                 (unsigned)config::I2C_RESYNC_GRACE_MS);
                    }
                }
            }

            if (!resync_sent)
            {
                query_pending = i2c_interface.sendMessage(
                    OUT_STATUS_QUERY, reinterpret_cast<const uint8_t*>(&query),
                    sizeof(query), 10) == ESP_OK;
                // The version (and the board the FC was provisioned as) for the
                // app, which checks a picked image against it and reads it back
                // to tell an update from a rollback. Not mid-transfer, as in
                // loop_fc().
                if (!fc_ota_data_mode && ++id_throttle >= 8)
                {
                    id_throttle = 0;
                    const esp_app_desc_t* d = esp_app_get_description();
                    const char* v = (d && d->version[0]) ? d->version : "unknown";
                    char id_payload[64];
                    const size_t id_len = board_identity::encodePayload(
                        v, provisioned_board_rev, id_payload, sizeof(id_payload),
                        gnssTypeName(sensor_collector_hw.gnssType()));   // none in rescue mode
                    (void)i2c_interface.sendMessage(
                        FC_IDENTITY, reinterpret_cast<const uint8_t*>(id_payload),
                        id_len, 10);
                }
            }

            // Dispatch only what this poll just read: an OTA handler has no
            // retry for a stale mirror to feed.
            const uint8_t cmd = read_ok
                ? oc_cmd_dedup.take(true, out_pending_command, out_pending_epoch) : 0U;
            if (cmd != 0U)
            {
                if (!FcRescuePolicy::servesInRescue(cmd))
                {
                    ++dropped;
                    ESP_LOGW(TAG, "[RESCUE] cmd 0x%02X dropped: rescue mode serves "
                                  "firmware updates only", (unsigned)cmd);
                }
                else if (cmd == OTA_BEGIN_PENDING) fcOtaHandleBegin();
                else if (cmd == OTA_FINISH_CMD)    fcOtaHandleFinish();
                else                               fcOtaHandleAbort();
            }
            xSemaphoreGive(i2c_bus_mutex);
        }

        if ((uint32_t)(now_ms - last_status_ms) >= 30000U)
        {
            last_status_ms = now_ms;
            ESP_LOGW(TAG, "[RESCUE] waiting for a firmware update through the out "
                          "computer (OC reads ok=%lu fail=%lu, commands dropped=%lu). "
                          "Power-cycle to try a normal boot.",
                     (unsigned long)i2c_query_ok, (unsigned long)i2c_query_fail,
                     (unsigned long)dropped);
        }

        esp_task_wdt_reset();
        vTaskDelay(pdMS_TO_TICKS(fc_ota_data_mode ? 5 : 10));
    }
}

/* ── ESP-IDF entry point ─────────────────────────────────── */

// ==========================================================================
// SECTION: FreeRTOS entry point
// ==========================================================================
#ifdef TR_BENCH_MB_BLOCKS
// Bench (-DTR_BENCH_MB_BLOCKS=FILE): what each satellite's bands combined
// (MosaicMultiband.h) cost this CPU against the L1 adapter, on recorded
// mosaic-G5 MeasEpochs fed as the mosaic driver feeds them, timed once 8 s
// after boot on core 0 at the GNSS poll task's priority. The state works in
// internal RAM where the driver's would (else PSRAM, said so); the times are
// kept in PSRAM. Any board: the combiner is pure, so a board with no mosaic
// times it all the same.
static void mbBenchTask(void*)
{
    vTaskDelay(pdMS_TO_TICKS(8000));
    const unsigned int_free = (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    const unsigned int_big = (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    bool internal = true;
    void* sm = heap_caps_malloc(sizeof(mosaic::mbbench::Storage), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (sm == nullptr)
    {
        internal = false;
        sm = heap_caps_malloc(sizeof(mosaic::mbbench::Storage), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    }
    void* am = heap_caps_malloc(sizeof(mosaic::mbbench::Arms), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (am == nullptr) am = heap_caps_malloc(sizeof(mosaic::mbbench::Arms), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (sm == nullptr || am == nullptr)
    {
        ESP_LOGE(TAG, "[MBBENCH] no memory for its state (%u + %u B): not run", (unsigned)sizeof(mosaic::mbbench::Storage),
                 (unsigned)sizeof(mosaic::mbbench::Arms));
        heap_caps_free(sm);
        heap_caps_free(am);
        vTaskDelete(nullptr);
        return;
    }
    ESP_LOGI(TAG, "[MBBENCH] %s at %d MHz, core %d: internal RAM %u B free (largest block %u) before; the state "
                  "%u B in %s, after it %u B free",
             CONFIG_IDF_TARGET, (int)CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ, (int)xPortGetCoreID(), int_free, int_big,
             (unsigned)sizeof(mosaic::mbbench::Storage), internal ? "internal RAM" : "PSRAM",
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    auto* st = new (sm) mosaic::mbbench::Storage();
    auto* arms = new (am) mosaic::mbbench::Arms();
    const auto clk = []() -> int64_t { return esp_timer_get_time(); };
    const auto pr = [](const char* line) { ESP_LOGI(TAG, "[MBBENCH] %s", line); vTaskDelay(1); };
    const auto yld = []() { vTaskDelay(1); };
    mosaic::mbbench::primitives(clk, pr);
    mosaic::mbbench::run("10/24 Goblin, T-1 to T+9", mbdata::goblin_blocks, mbdata::goblin_lens, mbdata::goblin_roll,
                         mbdata::goblin_n, 0.99, *st, *arms, clk, pr, yld);
    mosaic::mbbench::run("10/16 spin rig, cone off", mbdata::rig_blocks, mbdata::rig_lens, mbdata::rig_roll,
                         mbdata::rig_n, 0.99, *st, *arms, clk, pr, yld);
    ESP_LOGI(TAG, "[MBBENCH] done: this task's stack %u B of %u used at most", (unsigned)(12 * 1024 -
             uxTaskGetStackHighWaterMark(nullptr)), (unsigned)(12 * 1024));
    st->~Storage();
    heap_caps_free(sm);
    heap_caps_free(am);
    vTaskDelete(nullptr);
}
#endif

extern "C" void app_main(void)
{
    setup_fc();
    if (fc_rescue_mode)
    {
        // setup_fc() stopped after the links (fc_rescue_policy.h): no flight
        // task, no sensors behind it. 16 KB like the flight task, which ran
        // these same OTA handlers.
        xTaskCreatePinnedToCore(fcRescueTask, "rescue", 16 * 1024, nullptr, 5,
                                nullptr, 1);
        return;
    }
#if defined(TR_TEST_NO_FLIGHT_LOOP) && TR_TEST_NO_FLIGHT_LOOP
    // Bench (-DTR_TEST_NO_FLIGHT_LOOP=1): hold internal RAM ON PURPOSE until no
    // block can take the flight task's stack, the shape a bench image once had
    // by accident, so FCB_NO_FLIGHT_LOOP can be seen reaching the apps. Each
    // block keeps about 11 KB, so the tasks already running still have room.
    for (size_t big; (big = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL)) >= 12 * 1024;)
    {
        if (heap_caps_malloc(big - 11 * 1024, MALLOC_CAP_INTERNAL) == nullptr) break;
    }
    ESP_LOGW(TAG, "[BOOT] TR_TEST_NO_FLIGHT_LOOP build: internal RAM held ON PURPOSE, largest block now %u B",
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
#endif
    TaskHandle_t flight_task = nullptr;
    if (xTaskCreatePinnedToCore(
        [](void *) {
            // Subscribe this task to WDT so esp_task_wdt_reset() works
            esp_task_wdt_add(xTaskGetCurrentTaskHandle());
            tr_lp_boot();   // bench profiler (TR_LOOP_PROFILE); empty otherwise
            for (;;) { loop_fc(); esp_task_wdt_reset(); }
        },
        "flight", config::FLIGHT_TASK_STACK_B, nullptr, configMAX_PRIORITIES - 1, &flight_task, 1) != pdPASS)
    {
        // Its stack is 16 KB of internal RAM in one block: a rig image once
        // had too little left, and never flew, without a word.
        ESP_LOGE(TAG, "[BOOT] *** THE FLIGHT TASK (\"flight\", 16 KB stack) WAS NOT CREATED: NO FLIGHT LOOP RUNS *** "
                      "internal RAM %u B free, largest block %u B",
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                 (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
        // ...and the console was the only place that said it: setup_fc had
        // already reported FCB_COMPLETE, so the OC and the apps showed "Flight
        // computer ready" over a dashboard stuck on "Syncing…". Say it on the
        // link instead, and repeat it from this task, which needs no new
        // memory: the boot reporter exits after COMPLETE (if it is still on its
        // last tick it repeats the same bytes), and nothing else will run here.
        fcBootStatus(FCB_NO_FLIGHT_LOOP);
        for (;;)
        {
            vTaskDelay(pdMS_TO_TICKS(500));
            fcBootEmitOnce();
        }
    }
    // #1409: the V10's hold-up cap sense, once a second (setup_fc took the
    // first reading). After the flight task, like every task here. Low
    // priority on the sensor core, beside the GNSS poll: a few hundred us a
    // second, preempted by the IMU poll and the I2S sender. No logging in it,
    // so 2.5 KB is plenty.
    if (scap_sense_ready &&
        xTaskCreatePinnedToCore(scapSenseTask, "V_SCAP", 2560, nullptr, 1, nullptr,
                                config::SENSOR_CORE) != pdPASS)
    {
        // A frozen boot reading would pass for a live one: say no reading.
        scap_field.store(FCS_SCAP_NO_READING, std::memory_order_relaxed);
        ESP_LOGE(TAG, "[HOLDUP] V_SCAP task not created — sending no V_SCAP (#1409)");
    }
#ifdef TR_BENCH_MB_BLOCKS
    // After the flight task, never before it: its 12 KB stack once took the
    // block the flight task needed (Beetle bench image, 2026-10-26).
    xTaskCreatePinnedToCore(mbBenchTask, "mb_bench", 12 * 1024, nullptr, 3, nullptr, 0);
#endif
#if TR_RAW_NAV_P4
    // its stack headroom on the raw filter's 5-s console line (the restore,
    // the restart and the hold run in it)
    raw_flight_task = flight_task;
#endif
}
