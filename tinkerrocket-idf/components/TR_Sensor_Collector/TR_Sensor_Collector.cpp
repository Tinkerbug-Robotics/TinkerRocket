// Suppress C++20 volatile++ deprecation — these are single-writer ISR counters
#pragma GCC diagnostic ignored "-Wvolatile"

#include <TR_Sensor_Collector.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <esp_rom_sys.h>
#include <driver/gpio.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <esp_heap_caps.h>
#include <cstdio>                 // snprintf (gnssVersion)
#include "ism6_whoami.h"
#include "axis_sign.h"
#include "sensor_bringup_retry.h"   // #1773: a bounded bring-up
#include "sensor_core_prio.h"      // #1798: the sensor core's task priorities

static const char* SC_TAG = "SENSORS";

// Boot diagnostics only one magnetometer can answer, overloaded on the driver
// behind the seam so begin() needs no #ifdef: the IIS2MDC's hard iron lives
// in its OFFSET registers, the QMC5883P's in the driver (it has none).
// Which driver headers exist depends on the seam (see TR_Sensor_Collector.h).
#if defined(TR_MAG_DRIVER_AUTO) && TR_MAG_DRIVER_AUTO
#define TR_MAG_HAS_IIS2MDC  1
#define TR_MAG_HAS_QMC5883P 1
#elif defined(TR_MAG_DRIVER_QMC5883P) && TR_MAG_DRIVER_QMC5883P
#define TR_MAG_HAS_IIS2MDC  0
#define TR_MAG_HAS_QMC5883P 1
#else
#define TR_MAG_HAS_IIS2MDC  1
#define TR_MAG_HAS_QMC5883P 0
#endif

#if TR_MAG_HAS_IIS2MDC
static void logMagBootState(TR_IIS2MDC& mag)
{
    // Dump OFFSET_X/Y/Z hard-iron correction registers — should be all
    // zero after softReset(); non-zero values would be subtracted from
    // every reading and could explain a fixed offset.
    uint8_t off[6] = {0};
    for (int i = 0; i < 6; i++)
    {
        (void)mag.readRegister(IIS2MDC_Reg::OFFSET_X_REG_L + i, &off[i]);
    }
    ESP_LOGI(SC_TAG,
        "IIS2MDC OFFSET regs: X=%02X%02X Y=%02X%02X Z=%02X%02X",
        off[1], off[0], off[3], off[2], off[5], off[4]);
}
#endif

#if TR_MAG_HAS_QMC5883P
static void logMagBootState(TR_QMC5883P& mag)
{
    // No offset registers on this part: the hard iron lives in the driver,
    // and softReset() inside begin() just zeroed it — the same contract the
    // register dump checks on the IIS2MDC.
    int16_t ox = 0, oy = 0, oz = 0;
    mag.getHardIronOffset(&ox, &oy, &oz);
    ESP_LOGI(SC_TAG, "QMC5883P hard-iron offset (driver): (%d,%d,%d)",
             (int)ox, (int)oy, (int)oz);
    // #1590: read back what configure() wrote, again, after it checked.
    // Before softReset() released SOFT_RST this read CTRL1=0xC9 CTRL2=0x00
    // (RNG=0, +/-30 G) AXIS_SIGN=0x00 on the Beetle: the range never took,
    // and |B| read 3.75x low.  Now CTRL2 should read 0x08 (RNG=2, +/-8 G).
    uint8_t ctrl1 = 0, ctrl2 = 0, sign = 0;
    (void)mag.readRegister(qmc5883p::REG_CTRL1, &ctrl1);
    (void)mag.readRegister(qmc5883p::REG_CTRL2, &ctrl2);
    (void)mag.readRegister(qmc5883p::REG_AXIS_SIGN, &sign);
    const qmc5883p::Range rng = qmc5883p::rangeOfCtrl2(ctrl2);
    if (mag.configVerified())
    {
        ESP_LOGI(SC_TAG, "QMC5883P CTRL1=0x%02X CTRL2=0x%02X (RNG=%u, +/-%u G) "
                         "AXIS_SIGN=0x%02X: as written (pass %u)",
                 (unsigned)ctrl1, (unsigned)ctrl2, (unsigned)rng,
                 (unsigned)qmc5883p::fullScaleGauss(rng), (unsigned)sign,
                 (unsigned)mag.configAttempts());
    }
    else
    {
        // Still flies: readRawXYZ() converts the counts from the range the
        // part reports, so |B| keeps its scale.  The sign word is what
        // cannot be fixed up afterwards -- a wrong one turns the pad heading.
        ESP_LOGE(SC_TAG, "QMC5883P configuration did NOT take in %u passes: "
                         "CTRL1=0x%02X CTRL2=0x%02X (RNG=%u, +/-%u G) AXIS_SIGN=0x%02X "
                         "(wanted CTRL2 RNG=2 and AXIS_SIGN=0x%02X). Counts are converted "
                         "from +/-%u G to the 3750 LSB/G log scale; do not trust a "
                         "heading until the sign word reads 0x%02X",
                 (unsigned)mag.configAttempts(), (unsigned)ctrl1, (unsigned)ctrl2,
                 (unsigned)rng, (unsigned)qmc5883p::fullScaleGauss(rng), (unsigned)sign,
                 (unsigned)qmc5883p::AXIS_SIGN_VALUE,
                 (unsigned)qmc5883p::fullScaleGauss(mag.range()),
                 (unsigned)qmc5883p::AXIS_SIGN_VALUE);
    }
}
#endif

#if defined(TR_MAG_DRIVER_AUTO) && TR_MAG_DRIVER_AUTO
static void logMagBootState(TR_MagAuto& mag)
{
    if (mag.type() == MAG_TYPE_QMC5883P) logMagBootState(mag.qmc5883p());
    else                                 logMagBootState(mag.iis2mdc());
}
#endif

// #1140 item 1: the MMC5983MA's CM_FREQ and filter bandwidth are not
// independent, so begin() and the stall recovery both take the bandwidth from
// here, keyed off the frequency actually selected. They used to have two
// different rules, and a recovery could leave the part filtered differently
// from how begin() brought it up.
//
// 200 Hz takes BW 400. The datasheet disagrees with itself: its register table
// lists CM_FREQ 200 with BW 200, but its specification table gives BW 200 a
// maximum output rate of 100 Hz and BW 400 one of 225 Hz. Measured on a
// Beetle V3 on 2026-12-30 (projects/bench/mag_rate_test), with the automatic
// set/reset on, as here: BW 200 makes 105 samples a second, BW 400 makes 210.
// The mean field moved by 0.2 mG at most between the two, so a calibration
// taken at one holds at the other. The set/reset stays on: without it BW 200
// makes 210 too, but the signs flip and an offset of tens of mG appears.
static inline uint16_t mmcBandwidthForFreq(uint16_t cm_freq_hz)
{
    if (cm_freq_hz >= 1000U) return 800U;   // CM_FREQ 1000 pairs with BW 800
    if (cm_freq_hz >= 200U)  return 400U;   // BW 200 would halve the rate
    return 100U;                            // lower rates: the quietest filter
}

// The continuous-mode frequency for a configured update rate — the identical
// ternary ladder that used to be written out at both sites.
static inline uint16_t mmcFreqForRate(uint16_t rate_hz)
{
    if (rate_hz >= 1000U) return 1000U;
    if (rate_hz >= 200U)  return 200U;
    if (rate_hz >= 100U)  return 100U;
    if (rate_hz >= 50U)   return 50U;
    if (rate_hz >= 20U)   return 20U;
    if (rate_hz >= 10U)   return 10U;
    if (rate_hz >= 1U)    return 1U;
    return 0U;
}


// IDF-native timing helpers — replace the Arduino-shim millis()/micros()
// and delay() that came in via compat.h.  See main.cpp for the same
// pattern; the `time_*` names avoid colliding with local vars and
// function parameters called `now_ms` / `now_us` throughout this file.
static inline uint32_t time_ms() { return (uint32_t)(esp_timer_get_time() / 1000); }
static inline uint32_t time_us() { return (uint32_t)esp_timer_get_time(); }
// #1154 item 10: int16 difference that clamps instead of wrapping.  Both
// operands are int16 and the result is stored in an int16 field, so the
// promotion to int is not enough on its own — the narrowing conversion is
// where the sign flips.
static inline int16_t satSubI16(int16_t a, int16_t b)
{
    const int32_t d = (int32_t)a - (int32_t)b;
    if (d > INT16_MAX) return INT16_MAX;
    if (d < INT16_MIN) return INT16_MIN;
    return (int16_t)d;
}
// configureAxisSigns: a chip axis reversed, for a part on the back of the
// board (axis_sign.h, host-tested)
static inline int16_t signI16(int16_t v, int8_t s) { return axis_sign::i16(v, s); }
static inline uint32_t signMmc18(uint32_t raw18, int8_t s) { return axis_sign::mmc18(raw18, s); }

static inline void     delay_ms(uint32_t ms) { vTaskDelay(pdMS_TO_TICKS(ms)); }

SensorCollector* SensorCollector::ism6hg256_instance = nullptr;
SensorCollector* SensorCollector::bmp585_instance = nullptr;
SensorCollector* SensorCollector::mmc5983ma_instance = nullptr;

SensorCollector::SensorCollector(
                           uint8_t ISM6HG256_CS,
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
                           uint8_t  ism6_low_g_fs_g,
                           uint16_t ism6_high_g_fs_g,
                           uint16_t ism6_gyro_fs_dps,
                           i2c_master_bus_handle_t external_i2c_bus)
    : ism6_low_g_fs_g_(ism6_low_g_fs_g),
      ism6_high_g_fs_g_(ism6_high_g_fs_g),
      ism6_gyro_fs_dps_(ism6_gyro_fs_dps),
      ISM6HG256_CS(ISM6HG256_CS),
      ISM6HG256_INT(ISM6HG256_INT),
      ISM6HG256_UPDATE_RATE(ISM6HG256_UPDATE_RATE),
      BMP585_CS(BMP585_CS),
      BMP585_INT(BMP585_INT),
      BMP585_UPDATE_RATE(BMP585_UPDATE_RATE),
      MMC5983MA_CS(MMC5983MA_CS),
      MMC5983MA_INT(MMC5983MA_INT),
      MMC5983MA_UPDATE_RATE(MMC5983MA_UPDATE_RATE),
      IIS2MDC_SDA(IIS2MDC_SDA),
      IIS2MDC_SCL(IIS2MDC_SCL),
      IIS2MDC_INT(IIS2MDC_INT),
      IIS2MDC_I2C_FREQ_HZ(IIS2MDC_I2C_FREQ_HZ),
      IIS2MDC_I2C_ADDR(IIS2MDC_I2C_ADDR),
      GNSS_UPDATE_RATE(GNSS_UPDATE_RATE),
      GNSS_RX(GNSS_RX),
      GNSS_TX(GNSS_TX),
      GNSS_RESET_N(GNSS_RESET_N),
      GNSS_SAFEBOOT_N(GNSS_SAFEBOOT_N),
      use_bmp585(use_bmp585),
      use_mmc5983ma(use_mmc5983ma),
      use_iis2mdc(use_iis2mdc),
      use_gnss(use_gnss),
      use_ism6hg256(use_ism6hg256),
      spi_speed(spi_speed),
      bmp585(SPI2_HOST, BMP585_CS, spi_speed),
      mmc5983ma(SPI2_HOST, MMC5983MA_CS, 2000000),  // MMC5983MA supports Mode 0 and Mode 3; wrapper uses Mode 0
      iis2mdc(IIS2MDC_I2C_ADDR),
      ism6hg256(SPI2_HOST, ISM6HG256_CS, spi_speed),
      gyro_cal_x(0), gyro_cal_y(0), gyro_cal_z(0)
{
    if (external_i2c_bus != nullptr)
    {
        iis2mdc_bus = external_i2c_bus;
        iis2mdc_bus_external = true;
    }
}

// #1773: the I2C slot's magnetometer configured with the driver's defaults
// -- 100 Hz on either part, the cadence the poll gate assumes. IIS2MDC:
// continuous, high-resolution, offset cancel on, BDU on, DRDY pin off.
// QMC5883P (#1312): normal mode, +/-8 G, set/reset on. Tried for 100 ms (a
// NACK on a busy bus), once on a flight in progress (magOneTryThisBoot). A
// part that answers but will not configure is no magnetometer, as one that
// does not answer: it used to stop the boot here for good.
bool SensorCollector::configureI2cMag()
{
    constexpr uint32_t kI2cMagConfigTimeoutMs = 100U;
    uint32_t tries = 0;
    if (SensorBringup::retryUntil([this] { return iis2mdc.configure() == MAG_DRIVER_OK; },
                                  [] { delay_ms(20); }, [] { return (uint32_t)millis(); },
                                  mag_one_try_ ? 0U : kI2cMagConfigTimeoutMs, tries))
        return true;
    ESP_LOGE(SC_TAG, "%s answered but its configuration FAILED (%lu tries) -- not used", magName(),
             (unsigned long)tries);
    return false;
}

// #1713: one try at the ISM6HG256's bring-up: its ID, then the whole
// configuration. The driver's begin() turns the outputs and the FIFO off
// first, so a try after a partial configuration starts from the same place.
// Says why a try failed; begin() retries it for a bounded time.
bool SensorCollector::bringUpIsm6(uint8_t& whoami)
{
    whoami = 0;
    if (ism6hg256.ReadWhoAmI(&whoami) != TR_ISM6HG256_OK)
    {
        ESP_LOGW(SC_TAG, "ISM6HG256 WHOAMI read failed");
        return false;
    }
    if (!ism6_whoami::supported(whoami))
    {
        ESP_LOGW(SC_TAG, "ISM6HG256 WHOAMI mismatch, got 0x%02X expected 0x%02X or 0x%02X",
                 whoami, ism6_whoami::WHOAMI_ISM6HG256X, ism6_whoami::WHOAMI_ISM6HGK256X);
        return false;
    }
    ESP_LOGI(SC_TAG, "IMU is an %s (WHOAMI 0x%02X)", ism6_whoami::part_name(whoami), whoami);

    // Initialize and configure ISM6HG256 (low-g + high-g + gyro)
    TR_ISM6HG256Status status = TR_ISM6HG256_OK;
    status = (TR_ISM6HG256Status)(status | ism6hg256.begin());
    status = (TR_ISM6HG256Status)(status | ism6hg256.Enable_X());
    status = (TR_ISM6HG256Status)(status | ism6hg256.Enable_HG_X());
    status = (TR_ISM6HG256Status)(status | ism6hg256.Enable_G());
    // #1485: in FIFO mode INT1 carries the FIFO threshold instead (below).
    if (!ism6_fifo_)
    {
        status = (TR_ISM6HG256Status)(status | ism6hg256.Route_DRDY_To_INT1());
    }

    // Apply configured update rate.
    status = (TR_ISM6HG256Status)(status | ism6hg256.Set_X_OutputDataRate((float)ISM6HG256_UPDATE_RATE));
    status = (TR_ISM6HG256Status)(status | ism6hg256.Set_HG_X_OutputDataRate((float)ISM6HG256_UPDATE_RATE));
    status = (TR_ISM6HG256Status)(status | ism6hg256.Set_G_OutputDataRate((float)ISM6HG256_UPDATE_RATE));
    ism6_rate_applied_ = (status == TR_ISM6HG256_OK);

    // Full-scale settings — from the ctor (config::ISM6_*_FS on the FC),
    // the same constants the converter scale + snapshots read (#386).
    status = (TR_ISM6HG256Status)(status | ism6hg256.Set_X_FullScale(ism6_low_g_fs_g_));
    status = (TR_ISM6HG256Status)(status | ism6hg256.Set_HG_X_FullScale(ism6_high_g_fs_g_));
    status = (TR_ISM6HG256Status)(status | ism6hg256.Set_G_FullScale(ism6_gyro_fs_dps_));

    if (ism6_fifo_)
    {
        if (ism6_fifo_buf_ == nullptr)
        {
            ism6_fifo_buf_ = (uint8_t *)heap_caps_aligned_alloc(
                4, ((ISM6_FIFO_MAX_WORDS * Ism6FifoDecoder::WORD_BYTES) + 3u) & ~3u,
                MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
        }
        if (ism6_fifo_buf_ == nullptr) status = TR_ISM6HG256_ERROR;
        if (ism6hg256.ReadOdrTrim(&ism6_odr_trim_) != TR_ISM6HG256_OK) ism6_odr_trim_ = 0;
        status = (TR_ISM6HG256Status)(status | configureIsm6Fifo(ISM6HG256_UPDATE_RATE));
        status = (TR_ISM6HG256Status)(status | ism6hg256.Route_FifoThreshold_To_INT1());
    }

    if (status != TR_ISM6HG256_OK)
    {
        ESP_LOGW(SC_TAG, "ISM6HG256 initialization/configuration failed");
        return false;
    }
    return true;
}

void SensorCollector::begin(uint8_t imu_execution_core) 
{
    uint8_t i = 0;

    // Data ready flag init
    mmc5983ma_data_ready = false;
    iis2mdc_data_ready = false;
    gnss_data_ready = false;
    gnss_sat_data_ready = false;
    iis2mdc_gate.reset(time_us());   // seed from NOW, not 0 — see iis2mdc_poll_gate.h
    iis2mdc_read_max_us = 0;
    bmp585_irq_pending_count = 0;
    mmc5983ma_irq_pending_count = 0;
    ism6_isr_fired = false;
    ism6_isr_hits = 0;
    ism6_notify_wakes = 0;
    ism6_notify_timeouts = 0;
    ism6_drdy_lg_hits = 0;
    ism6_drdy_hg_hits = 0;
    ism6_drdy_g_hits = 0;
    ism6_drdy_triplet_hits = 0;
    bmp585_isr_hits = 0;
    mmc5983ma_isr_hits = 0;
    mmc5983ma_loop_checks = 0;
    mmc5983ma_irq_path_hits = 0;
    mmc5983ma_status_done_hits = 0;
    mmc5983ma_status_not_ready_hits = 0;
    mmc5983ma_status_read_failures = 0;
    mmc5983ma_process_hits = 0;
    mmc5983ma_clear_ok = 0;
    mmc5983ma_clear_fail = 0;
    mmc5983ma_read_ok = 0;
    mmc5983ma_read_fail = 0;
    mmc5983ma_rearm_ok = 0;
    mmc5983ma_rearm_fail = 0;
    mmc5983ma_cmm_lost_hits = 0;
    mmc5983ma_recovery_attempts = 0;
    mmc5983ma_recovery_success = 0;
    mmc5983ma_last_status = 0;
    mmc5983ma_last_ctrl0 = 0;
    mmc5983ma_last_ctrl1 = 0;
    mmc5983ma_last_ctrl2 = 0;
    for (i = 0; i < 8; i++)
    {
        ism6_drdy_histogram[i] = 0;
    }
    
    // Install the per-process gpio ISR service so the per-sensor
    // gpio_isr_handler_add() calls later in begin() can attach handlers.
    // Returns ESP_ERR_INVALID_STATE if already installed (e.g. by
    // TR_LoRa_Comms' EspHal); benign — ignore.
    (void)gpio_install_isr_service(0);

    // Initialize and turn off SPI for all sensors
    gpio_set_direction((gpio_num_t)(ISM6HG256_CS), GPIO_MODE_OUTPUT);
    gpio_set_level((gpio_num_t)(ISM6HG256_CS), 1);
    gpio_set_direction((gpio_num_t)(BMP585_CS), GPIO_MODE_OUTPUT);
    gpio_set_level((gpio_num_t)(BMP585_CS), 1);
    if (use_mmc5983ma)  // part absent on V8 boards (#411): pin is not a CS
    {
        gpio_set_direction((gpio_num_t)(MMC5983MA_CS), GPIO_MODE_OUTPUT);
        gpio_set_level((gpio_num_t)(MMC5983MA_CS), 1);
    }
    delay_ms(10);
    
    // Update periods calculated from frequencies
    ism6hg256_update_period = (uint32_t)(1000000/ISM6HG256_UPDATE_RATE);
    mmc_last_sample_time_us = time_us();
    mmc_last_recover_time_us = 0;
    // Stall = 5 nominal periods; cooldown = 15 nominal periods. Scales with configured rate.
    mmc_stall_threshold_us  = 5U  * (1000000UL / (uint32_t)MMC5983MA_UPDATE_RATE);
    mmc_recover_cooldown_us = 15U * (1000000UL / (uint32_t)MMC5983MA_UPDATE_RATE);

    // IMU handoff queue (see header): the poll task pushes every sample; the
    // flight loop drains all of them per iteration so the LOGGED rate follows
    // the chip ODR instead of being capped at the loop rate.
    ism6Queue = xQueueCreate(ISM6_QUEUE_DEPTH, sizeof(ISM6HG256Data));
    if (ism6Queue == NULL)
    {
        ESP_LOGE(SC_TAG, "Failed to create ISM6HG256 sample queue!");
        while (1) delay_ms(1000);
    }
    ism6_queue_drops = 0;

    // The IMU's die temperature handoff (non-fatal: without it, no
    // IMU_TEMP_MSG records)
    ism6TempSemaphore = xSemaphoreCreateBinary();
    if (ism6TempSemaphore != NULL)
    {
        xSemaphoreGive(ism6TempSemaphore);
    }
    else
    {
        ESP_LOGW(SC_TAG, "No IMU temperature handoff: IMU_TEMP_MSG off");
    }

    // Barometer handoff queue (see header)
    bmp585Queue = xQueueCreate(BMP585_QUEUE_DEPTH, sizeof(BMP585Data));
    if (bmp585Queue == NULL)
    {
        ESP_LOGE(SC_TAG, "Failed to create BMP585 sample queue!");
        while (1) delay_ms(1000);
    }
    bmp585_queue_drops = 0;

    mmc5983maDataSemaphore = xSemaphoreCreateBinary();
    if (mmc5983maDataSemaphore == NULL)
    {
        ESP_LOGE(SC_TAG, "Failed to create MMC5983MA data semaphore!");
        while (1) delay_ms(1000);
    }
    xSemaphoreGive(mmc5983maDataSemaphore);

    iis2mdcDataSemaphore = xSemaphoreCreateBinary();
    if (iis2mdcDataSemaphore == NULL)
    {
        ESP_LOGE(SC_TAG, "Failed to create IIS2MDC data semaphore!");
        while (1) delay_ms(1000);
    }
    xSemaphoreGive(iis2mdcDataSemaphore);

    gnssDataSemaphore = xSemaphoreCreateBinary();
    if (gnssDataSemaphore == NULL)
    {
        ESP_LOGE(SC_TAG, "Failed to create GNSS data semaphore!");
        while (1) delay_ms(1000);
    }
    xSemaphoreGive(gnssDataSemaphore);

    // #1110: completion signal for the pad calibration the poll task runs.
    // Deliberately NOT given here — pollIMUdata gives it once per window.
    cal_done_sem_ = xSemaphoreCreateBinary();
    if (cal_done_sem_ == NULL)
    {
        ESP_LOGE(SC_TAG, "Failed to create calibration semaphore!");
        while (1) delay_ms(1000);
    }

    // ### Initialize Sensors ###
    ESP_LOGI(SC_TAG, "Initializing BMP585...");
    if (use_bmp585)
    {
        // Bring-up deadline. This loop used to be unbounded: a dead or
        // mis-wired barometer retried at ~510 ms per pass forever, so the FC
        // never reached the end of begin(), never ran the in-flight reboot
        // recovery that lives after it, and never started the flight loop —
        // on EVERY reset reason, including a reboot in flight. delay_ms feeds
        // the watchdog, so nothing rescued it; the boot simply never finished.
        //
        // The GNSS path already had exactly this deadline for exactly this
        // reason (#557) and continues in a degraded mode on expiry. Do the
        // same here: the altitude filter tolerates a missing barometer far
        // better than the vehicle tolerates a computer that never boots.
        // Sized to cover a slow but healthy part with wide margin while
        // staying far below the time a flight actually takes.
        constexpr uint32_t kBmpBringupTimeoutMs = 5000U;
        const uint32_t bmp_deadline_ms = millis() + kBmpBringupTimeoutMs;
        uint32_t bmp_retry_count = 0;
        bool bmp_ok = true;
        while (!bmp585.begin())
        {
            // Checked before each RETRY, so one full attempt always completes.
            if ((int32_t)(millis() - bmp_deadline_ms) >= 0)
            {
                bmp_ok = false;
                ESP_LOGE(SC_TAG,
                         "BMP585 bring-up FAILED after %lu attempts / %lu ms — "
                         "continuing in a baro-absent degraded mode. Altitude, "
                         "apogee detection and the barometric deployment paths "
                         "are unavailable this flight.",
                         (unsigned long)bmp_retry_count,
                         (unsigned long)kBmpBringupTimeoutMs);
                break;
            }
            // NOTE the cached id is only assigned on a SUCCESSFUL begin(), so
            // on this path it is a stale value (0x00 on the first attempt) and
            // NOT something read from the sensor. Do not read it as evidence
            // about the part — it used to make an unrelated power_up_check()
            // failure look like a dead or mis-wired chip.
            ESP_LOGW(SC_TAG, "BMP585 begin() failed (attempt %lu) — retrying with a soft reset",
                     (unsigned long)(bmp_retry_count + 1U));
            bmp_retry_count++;

            // begin() already soft-resets before bmp5_init(), so reaching here
            // means something beyond the one-shot POR flag is wrong: the rail,
            // the wiring, or the part. Reset again anyway — it is the one
            // recovery we have and it is cheap.
            const bool reset_ok = bmp585.forceSoftResetRaw();
            ESP_LOGI(SC_TAG, "BMP585 soft-reset recovery %s", reset_ok ? "OK" : "pending");

            // Re-drive CS high between retries to avoid bus ambiguity.
            gpio_set_direction((gpio_num_t)(BMP585_CS), GPIO_MODE_OUTPUT);
            gpio_set_level((gpio_num_t)(BMP585_CS), 1);
            delay_ms(10);

            if ((bmp_retry_count % 5U) == 0U)
            {
                ESP_LOGW(SC_TAG, "BMP585 retry count: %lu", (unsigned long)bmp_retry_count);
            }
            delay_ms(500);
        }

        if (bmp_ok)
        {
            ESP_LOGI(SC_TAG, "BMP585 OK. chip_id = 0x%02X", bmp585.readChipId());

            bmp_ok = bmp_ok && configureBmp585_();

            if (!bmp_ok)
            {
                // This used to be `while (1) { delay_ms(1000); }` — an
                // unconditional, permanent hang inside begin(). A barometer
                // that answered its chip ID but refused one configuration
                // write took the whole flight computer down with it, on every
                // boot, with no telemetry and no flight. Degrade instead, the
                // same way the GNSS path does (#557).
                ESP_LOGE(SC_TAG, "BMP585 configuration FAILED — continuing in a "
                                 "baro-absent degraded mode.");
            }
            else
            {
                ESP_LOGI(SC_TAG, "BMP585 continuous mode active; throughput set "
                                 "by OSR/filter (ODR ignored in this mode).");
            }
        }
        bmp585_online_ = bmp_ok;

        // Only attach the data-ready interrupt for a part that is actually
        // producing conversions. A dead or unconfigured sensor drives no edges,
        // so the handler would never run — but leaving the pin as a live
        // interrupt source on a floating input can chatter.
        if (bmp_ok)
        {
            bmp585_instance = this;
            gpio_set_direction((gpio_num_t)(BMP585_INT), GPIO_MODE_INPUT);
            gpio_set_intr_type((gpio_num_t)(BMP585_INT), GPIO_INTR_POSEDGE);
            gpio_isr_handler_add((gpio_num_t)(BMP585_INT), &onBMP585IntTrampoline, nullptr);
            gpio_intr_enable((gpio_num_t)(BMP585_INT));
        }
    }

    // ### Magnetometer auto-detection ###
    // New PCB rev replaces the MMC5983MA (SPI) with an IIS2MDC (I2C).
    // Pin 13 is shared between MMC5983MA_CS and IIS2MDC_SDA, so we probe
    // I2C first; only if WHO_AM_I returns 0x40 do we keep the I2C bus
    // alive. On miss we tear the bus down (freeing pin 13 for SPI CS use)
    // and fall through to the legacy MMC5983MA path.
    // #411: gate on use_iis2mdc ALONE — on V8 boards there is no MMC5983MA
    // (use_mmc5983ma=false) and the IIS2MDC is the only magnetometer, so the
    // probe must run without the legacy part present. V7 (both flags true)
    // behaves exactly as before.
    if (use_iis2mdc)
    {
#if defined(TR_MAG_DRIVER_AUTO) && TR_MAG_DRIVER_AUTO
        ESP_LOGI(SC_TAG, "Probing for an IIS2MDC (0x%02X), then a QMC5883P (0x%02X), "
                         "on I2C SDA=%d SCL=%d...",
                 (unsigned)IIS2MDC_I2C_ADDR, (unsigned)QMC5883P_DEFAULT_ADDR,
                 (int)IIS2MDC_SDA, (int)IIS2MDC_SCL);
#else
        ESP_LOGI(SC_TAG, "Probing for %s on I2C SDA=%d SCL=%d addr=0x%02X...",
                 magName(), (int)IIS2MDC_SDA, (int)IIS2MDC_SCL, (unsigned)IIS2MDC_I2C_ADDR);
#endif

        // Mini seam: an app-supplied bus (shared with the INA230) arrives via
        // the ctor; only create our own when none was provided.
        esp_err_t bus_err = ESP_OK;
        if (!iis2mdc_bus_external)
        {
            i2c_master_bus_config_t bus_cfg = {};
            bus_cfg.i2c_port = I2C_NUM_1;  // FC->OC bus already owns I2C_NUM_0
            bus_cfg.sda_io_num = (gpio_num_t)IIS2MDC_SDA;
            bus_cfg.scl_io_num = (gpio_num_t)IIS2MDC_SCL;
            bus_cfg.clk_source = I2C_CLK_SRC_DEFAULT;
            bus_cfg.glitch_ignore_cnt = 7;
            bus_cfg.flags.enable_internal_pullup = true;

            bus_err = i2c_new_master_bus(&bus_cfg, &iis2mdc_bus);
        }
        if (bus_err != ESP_OK)
        {
            ESP_LOGW(SC_TAG, "IIS2MDC I2C bus init failed (%s) — falling back to MMC5983MA",
                     esp_err_to_name(bus_err));
            iis2mdc_bus = nullptr;
        }
        else if (iis2mdc.begin(iis2mdc_bus, IIS2MDC_I2C_FREQ_HZ) == MAG_DRIVER_OK && configureI2cMag())
        {
            iis2mdc_active = true;
            ESP_LOGI(SC_TAG, "%s found and initialized (%s)", magName(), magConfigNote());
            ESP_LOGI(SC_TAG, "MMC5983MA path skipped — %s is the magnetometer on this "
                             "board (shared pin %d owned by I2C SDA)",
                     magName(), (int)IIS2MDC_SDA);

            logMagBootState(iis2mdc);

            // Sanity print — read a few samples to confirm the part is alive.
            // Continuous mode at 100 Hz means a fresh sample is ready every 10 ms.
            delay_ms(20);  // allow the first conversion to complete
            for (int s = 0; s < 5; s++)
            {
                float x_uT = 0.0f, y_uT = 0.0f, z_uT = 0.0f;
                if (iis2mdc.readFieldsXYZ_uT(&x_uT, &y_uT, &z_uT) == MAG_DRIVER_OK)
                {
                    const float mag = sqrtf(x_uT * x_uT + y_uT * y_uT + z_uT * z_uT);
                    ESP_LOGI(SC_TAG, "%s sample %d: x=%.2f y=%.2f z=%.2f uT  |B|=%.2f uT",
                             magName(), s, (double)x_uT, (double)y_uT, (double)z_uT, (double)mag);
                }
                else
                {
                    ESP_LOGW(SC_TAG, "%s sample %d read failed", magName(), s);
                }
                delay_ms(15);
            }
        }
        else
        {
            if (use_mmc5983ma)
            {
                ESP_LOGI(SC_TAG, "%s not detected or not configured — falling back to MMC5983MA", magName());
            }
            else
            {
                ESP_LOGW(SC_TAG, "%s not detected or not configured and this board has no "
                                 "MMC5983MA fallback — NO MAGNETOMETER", magName());
            }
            // Tear down the bus so the pins are released (on V7 this frees
            // shared pin 13 for SPI CS use). Never tear down a shared,
            // app-owned bus — other devices live on it.
            if (!iis2mdc_bus_external)
            {
                (void)i2c_del_master_bus(iis2mdc_bus);
                iis2mdc_bus = nullptr;
            }
        }
    }

    if (use_mmc5983ma && !iis2mdc_active)
    {
        ESP_LOGI(SC_TAG, "Initializing MMC5983MA...");
        // Pin 13 was potentially driven by the I2C probe above; restore CS high.
        gpio_set_direction((gpio_num_t)(MMC5983MA_CS), GPIO_MODE_OUTPUT);
        gpio_set_level((gpio_num_t)(MMC5983MA_CS), 1);
        delay_ms(2);

        // #1773: bounded, as the barometer's is. It used to retry forever,
        // inside setup_fc, before the flight task and an in-flight reboot's
        // recovery: a part that did not answer kept the FC in setup for good,
        // and the setup watchdog's restart only ran into it again. Three
        // tries in about 2 s (a soft reset between), one on a flight in
        // progress (magOneTryThisBoot), then no magnetometer: no deployment
        // needs it.
        constexpr uint32_t kMmcBringupTimeoutMs = 2000U;
        const uint32_t mmc_budget_ms = mag_one_try_ ? 0U : kMmcBringupTimeoutMs;
        uint32_t mmc_attempts = 0;
        const bool mmc_answered = SensorBringup::retryUntil(
            [this] { return mmc5983ma.begin(); },
            [this] {
                ESP_LOGW(SC_TAG, "MMC5983MA did not respond. Retrying...");
                delay_ms(500);
                (void)mmc5983ma.softReset();
                delay_ms(500);
            },
            [] { return (uint32_t)millis(); }, mmc_budget_ms, mmc_attempts);

        bool mmc_ok = mmc_answered;
        // #1140 item 1: bandwidth derived FROM the selected frequency, by
        // the rule the stall recovery uses too (mmcBandwidthForFreq).
        const uint16_t mmc_freq = mmcFreqForRate(MMC5983MA_UPDATE_RATE);
        if (mmc_answered)
        {
            (void)mmc5983ma.softReset();
            (void)mmc5983ma.performSetOperation();
            delay_ms(10);
            (void)mmc5983ma.performResetOperation();
            delay_ms(10);
            (void)mmc5983ma.enableAutomaticSetReset();  // Eliminates hysteresis drift

            mmc_ok = mmc_ok && mmc5983ma.setFilterBandwidth(mmcBandwidthForFreq(mmc_freq));
            mmc_ok = mmc_ok && mmc5983ma.setContinuousModeFrequency(mmc_freq);
            mmc_ok = mmc_ok && mmc5983ma.enableContinuousMode();
            mmc_ok = mmc_ok && mmc5983ma.enableInterrupt();
        }

        if (!mmc_ok)
        {
            // #1773: this used to be `while (1)` too. No magnetometer instead:
            // the poll task and its stall recovery skip the part, and the boot
            // reports degraded sensors (main.cpp, mmc5983maMissing).
            if (mmc_answered)
                ESP_LOGE(SC_TAG, "MMC5983MA configuration FAILED -- continuing with NO MAGNETOMETER.");
            else
                ESP_LOGE(SC_TAG, "MMC5983MA did not answer after %lu attempts / %lu ms%s -- continuing with NO "
                                 "MAGNETOMETER.",
                         (unsigned long)mmc_attempts, (unsigned long)mmc_budget_ms,
                         mag_one_try_ ? " (a flight in progress: one try)" : "");
            mmc_missing_ = true;
            use_mmc5983ma = false;
        }
        else
        {
            ESP_LOGI(SC_TAG, "MMC5983MA found and initialized");
            if (MMC5983MA_UPDATE_RATE >= 1000U)
            {
                ESP_LOGI(SC_TAG, "MMC5983MA max-rate mode: BW=800Hz, CM_FREQ=1000Hz, CMM_EN=1.");
            }

            uint8_t ctrl0 = 0;
            uint8_t ctrl1 = 0;
            uint8_t ctrl2 = 0;
            if (mmc5983ma.readControl0(&ctrl0))
            {
                mmc5983ma_last_ctrl0 = ctrl0;
            }
            if (mmc5983ma.readControl1(&ctrl1))
            {
                mmc5983ma_last_ctrl1 = ctrl1;
            }
            if (mmc5983ma.readControl2(&ctrl2))
            {
                mmc5983ma_last_ctrl2 = ctrl2;
            }

            mmc5983ma_instance = this;
            // The INT pad reaches a GPIO on every board but the Tinker-Beetle V2,
            // whose -1 arrives here as 255: no interrupt to attach, so the poll
            // task asks the status register instead (twice a sample period).
            mmc_int_wired_ = (MMC5983MA_INT < GPIO_NUM_MAX);
            if (mmc_int_wired_)
            {
                gpio_set_direction((gpio_num_t)(MMC5983MA_INT), GPIO_MODE_INPUT);
                gpio_set_intr_type((gpio_num_t)(MMC5983MA_INT), GPIO_INTR_POSEDGE);
                gpio_isr_handler_add((gpio_num_t)(MMC5983MA_INT), &onMMC5983MAIntTrampoline, nullptr);
                gpio_intr_enable((gpio_num_t)(MMC5983MA_INT));
            }
            else
            {
                mmc_poll_period_us_ = 500000UL / (uint32_t)mmc_freq;
                mmc_next_poll_us_ = time_us();
                ESP_LOGI(SC_TAG, "MMC5983MA INT not wired: polling its status every %u us",
                         (unsigned)mmc_poll_period_us_);
            }
        }   // mmc_ok
    }

    ESP_LOGI(SC_TAG, "Initializing ISM6HG256...");
    if(use_ism6hg256)
    {
        // #1713: bounded, as the barometer's and the magnetometer's are. A part
        // that failed its WHO_AM_I read, read a wrong ID (0x00 or 0xFF from a
        // cracked joint or a dead part) or refused a configuration write used
        // to stop begin() here with `while (1)`: no flight loop and no
        // in-flight reboot recovery, until the setup watchdog's restart
        // (FcRescuePolicy::kSetupStallMs, 120 s) came up in rescue mode, which
        // flies nothing either. Tried for about 2 s, a try every 250 ms; on a
        // flight in progress (imuQuickTryThisBoot) for 100 ms, a try every
        // 20 ms, since the flight resumes at once. Then no IMU: the poll task
        // skips the part and its interrupt is never attached, and the boot
        // reports degraded sensors (main.cpp, ism6hg256Missing).
        constexpr uint32_t kImuBringupTimeoutMs       = 2000U;
        constexpr uint32_t kImuFlightBringupTimeoutMs = 100U;
        const uint32_t imu_budget_ms = imu_quick_try_ ? kImuFlightBringupTimeoutMs : kImuBringupTimeoutMs;
        const uint32_t imu_pause_ms  = imu_quick_try_ ? 20U : 250U;
        uint32_t imu_attempts = 0;
        uint8_t whoami = 0;
        const bool imu_ok = SensorBringup::retryUntil(
            [this, &whoami] { return bringUpIsm6(whoami); },
            [imu_pause_ms] { delay_ms(imu_pause_ms); },
            [] { return (uint32_t)millis(); }, imu_budget_ms, imu_attempts);

        if (!imu_ok)
        {
            ESP_LOGE(SC_TAG, "ISM6HG256 did not come up after %lu attempts / %lu ms%s (last WHOAMI 0x%02X) -- "
                             "continuing with NO IMU.",
                     (unsigned long)imu_attempts, (unsigned long)imu_budget_ms,
                     imu_quick_try_ ? " (a flight in progress)" : "", whoami);
            ism6_missing_      = true;
            use_ism6hg256      = false;
            // a live rate change then only stages its value (setIsm6Rate)
            ism6_rate_applied_ = false;
        }
        else
        {
            ESP_LOGI(SC_TAG, "ISM6HG256 found and initialized");

            // Route DRDY to MCU via INT1 and wake polling task from ISR.
            ism6hg256_instance = this;
            gpio_set_direction((gpio_num_t)(ISM6HG256_INT), GPIO_MODE_INPUT);

            // Flush any pending DRDY by reading the data registers.
            // Without this, DRDY may already be HIGH before attachInterrupt
            // is called, meaning the first rising edge is missed and the
            // pin stays HIGH permanently (no more edges → no interrupts).
            if (!ism6_fifo_)
            {
                TR_ISM6HG256_AxesRaw_t dummy_axes = {};
                ism6hg256.Get_X_AxesRaw(&dummy_axes);
                ism6hg256.Get_HG_X_AxesRaw(&dummy_axes);
                ism6hg256.Get_G_AxesRaw(&dummy_axes);
                ESP_LOGI(SC_TAG, "ISM6 DRDY flushed (pin=%d)", gpio_get_level((gpio_num_t)(ISM6HG256_INT)));
            }
            else
            {
                // configureIsm6Fifo() emptied the FIFO on its way into stream mode.
                ESP_LOGI(SC_TAG, "ISM6 FIFO capture: %u Hz nominal, %.0f Hz on this part (trim %d), watermark %u words (#1485)",
                         (unsigned)ISM6HG256_UPDATE_RATE, (double)ism6EffectiveRate(ISM6HG256_UPDATE_RATE),
                         (int)ism6_odr_trim_, (unsigned)ism6FifoWatermarkWords(ISM6HG256_UPDATE_RATE));
            }

            gpio_set_intr_type((gpio_num_t)(ISM6HG256_INT), GPIO_INTR_POSEDGE);
            gpio_isr_handler_add((gpio_num_t)(ISM6HG256_INT), &onISM6HG256Int1Trampoline, nullptr);
            gpio_intr_enable((gpio_num_t)(ISM6HG256_INT));
        }   // imu_ok
    }

    ESP_LOGI(SC_TAG, "Initializing GNSS (RX=%d TX=%d)...", GNSS_RX, GNSS_TX);
    if (use_gnss)
    {
#if (defined(TR_GNSS_DRIVER_MOSAIC) && TR_GNSS_DRIVER_MOSAIC) || (defined(TR_GNSS_AUTO_RAW) && TR_GNSS_AUTO_RAW)
        // a reboot in flight: look for it, but leave the rest to the poll task
        gnss_receiver.setBeginWait(!gnss_defer_);
#if defined(TR_GNSS_AUTO_RAW) && TR_GNSS_AUTO_RAW
        gnss_receiver.setFlightCheck(gnss_flight_check_);   // #1765
#endif
#elif defined(TR_GNSS_DRIVER_PX1105R) && TR_GNSS_DRIVER_PX1105R
        gnss_receiver.setBeginWait(!gnss_defer_);
#endif
        if (!gnss_receiver.begin((uint8_t)GNSS_UPDATE_RATE,
                                 GNSS_RX,
                                 GNSS_TX,
                                 GNSS_RESET_N,
                                 GNSS_SAFEBOOT_N))
        {
            // #557: a dead or deaf-UART module used to hang boot here forever
            // (while(1)), leaving the FC silent on the pad.  begin() now returns
            // false on a bring-up-deadline expiry; continue in a GNSS-absent
            // degraded mode instead.  gnss_online_ stays false so the poll task
            // idles and getGNSSData() reports no fix; the flight computer sees
            // isGnssOnline()==false and initializes the EKF from baro+IMU.  No
            // flight-critical function needs GNSS (baro-backstop apogee, baro
            // deploy, accel/baro launch, baro/gyro/accel landing).
            gnss_online_ = false;
            ESP_LOGE(SC_TAG, "GNSS init failed — continuing in GNSS-absent mode");
        }
        else
        {
#if defined(TR_GNSS_DRIVER_AUTO) && TR_GNSS_DRIVER_AUTO
            // The poll task runs at twice the navigation rate of the receiver
            // found: 18 Hz for the u-blox, 20 for the mosaic-G5.
            GNSS_UPDATE_RATE = gnss_receiver.updateRateHz();
#endif
#if defined(TR_GNSS_AUTO_RAW) && TR_GNSS_AUTO_RAW
            // a raw receiver's driver brings it up from the poll task; a
            // restored flight's u-blox came up in begin() (#1765)
            if (gnss_defer_ && gnss_receiver.rawReceiver())
                ESP_LOGW(SC_TAG, "GNSS bring-up left to the poll task: the receiver comes up when it answers");
            else
#elif defined(TR_GNSS_DRIVER_MOSAIC) && TR_GNSS_DRIVER_MOSAIC
            if (gnss_defer_)
                ESP_LOGW(SC_TAG, "GNSS bring-up left to the poll task: the receiver comes up when it answers");
            else
#elif defined(TR_GNSS_DRIVER_PX1105R) && TR_GNSS_DRIVER_PX1105R
            if (gnss_defer_)
                ESP_LOGW(SC_TAG, "GNSS bring-up left to the poll task: the receiver comes up when it answers");
            else
#endif
            ESP_LOGI(SC_TAG, "GNSS found and initialized");
            // Per-satellite reports (UBX-NAV-SAT) are enabled inside the
            // u-blox driver's begin() now — they feed the GNSS_SAT_MSG flight
            // record at every epoch, so the #491 console diagnostic below no
            // longer has an enable step of its own.
        }
    }

    gnss_begun_ = true;

    // TODO Calibrate low and high g accel
    
    startPollingTask(imu_execution_core);
}

void SensorCollector::startPollingTask(uint8_t imu_execution_core)
{
    xTaskCreatePinnedToCore(
        pollIMUdata,         // Task function
        "Poll IMU Data",     // Task name
        8096,                // Stack size
        this,                // Task parameter (pass 'this' pointer)
        SensorCorePrio::kImuPoll,   // above everything else on the core (sensor_core_prio.h)
        &pollIMUTaskHandle,  // Task handle
        imu_execution_core); // Core to run on

#if defined(TR_GNSS_DRIVER_PX1105R) && TR_GNSS_DRIVER_PX1105R
    // The PX1105R's: the frame parser, the 0xE5 adapted into a raw epoch and
    // its Doppler pairs, the clock line, console lines with floats -- the
    // mosaic's depth.
    constexpr uint32_t kGnssPollStack = 8192;
#elif (defined(TR_GNSS_DRIVER_MOSAIC) && TR_GNSS_DRIVER_MOSAIC) || (defined(TR_GNSS_DRIVER_AUTO) && TR_GNSS_DRIVER_AUTO) \
    || (defined(TR_GNSS_DRIVER_SDR) && TR_GNSS_DRIVER_SDR)
    // The mosaic-G5's path from here (the SBF parser, the PPS clock fit, a
    // console line with floats) runs deeper than the NMEA drivers'; 8 kB keeps
    // a wide margin, and the P4 has internal RAM to spare. The V9 image may
    // find a mosaic, so it takes the same, and so does the gnss-sdr-dev
    // board's raw-nav image (the MSM7 decode, the clock line, two console
    // lines with floats).
    constexpr uint32_t kGnssPollStack = 8192;
#else
    constexpr uint32_t kGnssPollStack = 4096;
#endif
    xTaskCreatePinnedToCore(
        pollGNSSdata,        // Task function
        "Poll GNSS Data",    // Task name
        kGnssPollStack,      // Stack size (GNSS serial parsing only)
        this,                // Task parameter
        SensorCorePrio::kGnssPoll,  // above the I2S sender, below the IMU (sensor_core_prio.h)
        &pollGNSSTaskHandle, // Task handle
        imu_execution_core); // Same core — keeps Serial1 single-threaded

    // #1485: the magnetometer off the IMU task's critical path (pollMagData).
    if (iis2mdc_active)
    {
        xTaskCreatePinnedToCore(
            pollMagData,         // Task function
            "Poll Mag Data",     // Task name
            4096,                // Stack size
            this,                // Task parameter
            SensorCorePrio::kMagPoll,   // below the IMU, which preempts a blocked I2C read
            &pollMagTaskHandle,  // Task handle
            imu_execution_core); // Same core as the other sensor tasks
    }
}

void SensorCollector::pollIMUdata(void* parameter) 
{
    SensorCollector* self = static_cast<SensorCollector*>(parameter);
    ESP_LOGI(SC_TAG, "Starting pollIMUdata");

    while (true)
    {
        // ### Read Sensor Data ###
        const uint32_t iter_start_us = time_us();

        // Block for sensor interrupt to avoid busy-spinning and WDT starvation.
        // #1485: in FIFO mode drain on a short timeout too, so a missed
        // threshold edge costs 5 ms, not 100 (the FIFO holds ~44 ms at 3,840 Hz).
        const uint32_t notify_count = ulTaskNotifyTake(pdTRUE, self->ism6_fifo_ ? pdMS_TO_TICKS(5) : pdMS_TO_TICKS(100));
        if (notify_count > 0)
        {
            self->ism6_notify_wakes += notify_count;
        }
        else
        {
            self->ism6_notify_timeouts++;
        }

        // Apply a staged live rate change here, between transactions — this
        // task is the sole owner of the ISM6 SPI device once running (#475).
        if (self->ism6_rate_pending_ != 0)
        {
            const uint16_t new_rate = self->ism6_rate_pending_;
            self->ism6_rate_pending_ = 0;
            // #1728: publish what the FIFO holds before reprogramming it.
            // configureIsm6Fifo() starts in bypass mode, which empties the
            // FIFO, so without this read every sample since the last drain
            // (up to ~2 ms at 3,840 Hz, at the deployment step) was lost.
            // These samples were taken at the old rate, and the clock still
            // times them at it. A sample produced during the ODR writes
            // below is still lost.
            if (self->use_ism6hg256 && self->ism6_fifo_)
            {
                for (int pass = 0; pass < 4 && self->drainIsm6Fifo(); ++pass) {}
            }
            TR_ISM6HG256Status st = TR_ISM6HG256_OK;
            st = (TR_ISM6HG256Status)(st | self->ism6hg256.Set_X_OutputDataRate((float)new_rate));
            st = (TR_ISM6HG256Status)(st | self->ism6hg256.Set_HG_X_OutputDataRate((float)new_rate));
            st = (TR_ISM6HG256Status)(st | self->ism6hg256.Set_G_OutputDataRate((float)new_rate));
            // #1485: the batch rate and the sample clock follow the ODR.
            if (self->ism6_fifo_) st = (TR_ISM6HG256Status)(st | self->configureIsm6Fifo(new_rate));
            if (st == TR_ISM6HG256_OK)
            {
                self->ISM6HG256_UPDATE_RATE = new_rate;
                self->ism6hg256_update_period = (uint32_t)(1000000 / new_rate);
                ESP_LOGI(SC_TAG, "ISM6HG256 logging rate -> %u Hz (live)", new_rate);
            }
            else
            {
                ESP_LOGE(SC_TAG, "ISM6HG256 live rate %u Hz FAILED (0x%x); keeping %u Hz",
                         new_rate, st, self->ISM6HG256_UPDATE_RATE);
            }
        }

        // #1110/#1114: the pad calibration is serviced here too, by the bus
        // owner, while the flight task keeps flying.  Open a requested window
        // (restarting one the flight task re-requested under it); close an
        // open one once its deadline has passed.  The close is checked on
        // every wake — 100 ms at worst, on the notify timeout — so a dead
        // DRDY line still ends the window and answers the flight task.
        {
            const uint32_t cal_now_us = time_us();
            if (self->cal_window_.open(self->cal_request_seq_, cal_now_us, CAL_WINDOW_US))
            {
                self->cal_sums_ = SensorCalSums{};
            }
            uint32_t cal_done_seq = 0;
            if (self->cal_window_.close(cal_now_us, cal_done_seq))
            {
                // Stamp the answer before the give: the flight task's take
                // orders its reads of cal_done_seq_ and cal_sums_ after this.
                self->cal_done_seq_ = cal_done_seq;
                xSemaphoreGive(self->cal_done_sem_);
            }
        }

        // === ISM6HG256 FIRST — highest rate sensor, latency-critical ===
        // Use the ISR flag instead of an SPI DRDY register read.  The ISR
        // fires when ANY routed DRDY goes high.  We read all three channels
        // unconditionally — at the same ODR they're virtually synchronous,
        // and BDU prevents partial-word tearing if one channel lags by a
        // sample.  This eliminates the previous drdy_bits==0x07 gate that
        // caused 50 % of samples to be skipped when hg lagged by 1 cycle.
        // Fallback: if the ISR didn't fire but the DRDY pin is HIGH,
        // treat it as if the ISR fired.  This handles the case where the
        // initial rising edge was missed before attachInterrupt was called.
        if (self->use_ism6hg256 && self->ism6_fifo_)
        {
            // #1485: drain whatever the FIFO holds; a late wake loses nothing.
            // A read capped at the buffer leaves the threshold line high, and
            // the edge-triggered wake never comes for a line already high, so
            // drain again now rather than on the notify timeout.
            const uint32_t ism6_t0 = time_us();
            for (int pass = 0; pass < 4 && self->drainIsm6Fifo(); ++pass) {}
            const uint32_t ism6_elapsed = time_us() - ism6_t0;
            if (ism6_elapsed > self->pt_ism6_read_max_us)
            {
                self->pt_ism6_read_max_us = ism6_elapsed;
            }
        }
        else
        {
            if (self->use_ism6hg256 && !self->ism6_isr_fired &&
                gpio_get_level((gpio_num_t)(self->ISM6HG256_INT)))
            {
                self->ism6_isr_fired = true;
            }

            if (self->use_ism6hg256 && self->ism6_isr_fired)
            {
                self->ism6_isr_fired = false;

                const uint32_t ism6_t0 = time_us();
                self->ism6_drdy_triplet_hits++;

                TR_ISM6HG256_AxesRaw_t lg_raw = {};
                TR_ISM6HG256_AxesRaw_t hg_raw = {};
                TR_ISM6HG256_AxesRaw_t g_raw = {};

                // Bulk read: gyro + lg accel + hg accel in one 24-byte SPI transaction
                const TR_ISM6HG256Status read_st =
                    self->ism6hg256.Get_AllAxesRaw(&g_raw, &lg_raw, &hg_raw);

                self->publishIsm6Sample(g_raw, lg_raw, hg_raw, time_us(),
                                        read_st == TR_ISM6HG256_OK);

                const uint32_t ism6_elapsed = time_us() - ism6_t0;
                if (ism6_elapsed > self->pt_ism6_read_max_us)
                {
                    self->pt_ism6_read_max_us = ism6_elapsed;
                }
            }
        }

        // === ISM6HG256 die temperature, once a second (IMU_TEMP_MSG) ===
        // One 2-byte read of OUT_TEMP between drains, on this task: the only
        // one that touches SPI2 once it runs (#475). An output register, so
        // the FIFO, its decoder and the sample clock are not disturbed; about
        // 20 us a second. A failed read is skipped until the next second.
        if (self->use_ism6hg256 && (int32_t)(time_us() - self->ism6_temp_next_us) >= 0)
        {
            const uint32_t t_temp = time_us();
            self->ism6_temp_next_us = t_temp + 1000000U;
            int16_t raw = 0;
            if (self->ism6hg256.ReadTemperatureRaw(&raw) == TR_ISM6HG256_OK &&
                self->ism6TempSemaphore != nullptr &&
                xSemaphoreTake(self->ism6TempSemaphore, 0) == pdTRUE)
            {
                self->ism6_temp_data.time_us = t_temp;
                self->ism6_temp_data.temp_raw = raw;
                self->ism6_temp_ready = true;
                xSemaphoreGive(self->ism6TempSemaphore);
            }
        }

        // === BMP585 — only process when interrupt pending ===
        if (self->use_bmp585)
        {
            uint32_t bmp_pending = 0;
            portDISABLE_INTERRUPTS();
            bmp_pending = self->bmp585_irq_pending_count;
            if (bmp_pending > 0) self->bmp585_irq_pending_count = 0;
            portENABLE_INTERRUPTS();

            if (bmp_pending > 0)
            {
                const uint32_t bmp_t0 = time_us();

                // #1140 item 2: ONE read per pass, whatever the backlog.
                //
                // The BMP585 has no FIFO. Every extra readCompFrame() returns
                // the same conversion with a fresh esp_timer stamp — so a
                // backlog of N cost N full SPI transactions to produce one
                // sample, N-1 of them redundant by construction.
                //
                // bmp585_irq_pending_count is an unbounded ISR counter ticking
                // at ~460-500 Hz. Anything that stops this task banks the whole
                // interval: calibrateGyro()'s 10 s vTaskSuspend alone leaves
                // ~4600 pending, and draining that blocked the loop for
                // ~90-140 ms at 10 MHz SPI. The ISM6 branch runs at most once
                // per iteration, so the IMU went unread for the entire drain —
                // a stall producing a fresh gap, on the sensor whose gaps
                // #474/#910 exist to close.
                //
                // The excess is counted rather than discarded silently, the
                // same way ism6_queue_drops witnesses a consumer stall.
                if (bmp_pending > 1)
                {
                    self->bmp585_stale_irq_drops += (bmp_pending - 1);
                }
                // A pulse banked across a restart's soft reset is not a
                // conversion: the reset chip is not converting.
                if (!baro_restart::resetting(self->bmp_restart_))
                {
                    TR_BMP585::BmpCompFrame f = {};
                    if (self->bmp585.readCompFrame(f))
                    {
                        baro_restart::heard(self->bmp_restart_, f.t_us);
                        BMP585Data sample = {};
                        sample.time_us = f.t_us;
                        sample.temp_q16 = f.temp_q16;
                        sample.press_q6 = f.press_q6;
                        // On a full queue the OLDEST goes, as with the IMU's,
                        // so the freshest pressure always lands.
                        if (xQueueSend(self->bmp585Queue, &sample, 0) != pdTRUE)
                        {
                            BMP585Data discard;
                            (void)xQueueReceive(self->bmp585Queue, &discard, 0);
                            self->bmp585_queue_drops++;
                            (void)xQueueSend(self->bmp585Queue, &sample, 0);
                        }
                    }
                    bmp_pending = 0;
                }

                const uint32_t bmp_elapsed = time_us() - bmp_t0;
                if (bmp_elapsed > self->pt_bmp_max_us)
                {
                    self->pt_bmp_max_us = bmp_elapsed;
                }
            }

            // A barometer gone silent is restarted (baro_restart_policy.h):
            // after this pass's read, so a pulse banked while this task was
            // away is read before the silence is judged. Only one that came
            // up at boot: a board without one has nothing to restart.
            if (self->bmp585_online_)
            {
                const uint32_t rs_t0 = time_us();
                const baro_restart::Action act = baro_restart::step(self->bmp_restart_, rs_t0);
                if (act == baro_restart::Action::Reset)
                {
                    self->bmp585_restarts_++;
                    (void)self->bmp585.restartBegin();
                }
                else if (act == baro_restart::Action::Reinit)
                {
                    const bool ok = self->bmp585.restartFinish() && self->configureBmp585_();
                    self->bmp585_restart_id_ = self->bmp585.readChipIdCached();
                    if (ok) self->bmp585_restarts_ok_++;
                }
                if (act != baro_restart::Action::None)
                {
                    const uint32_t rs_elapsed = time_us() - rs_t0;
                    if (rs_elapsed > self->pt_bmp_max_us) self->pt_bmp_max_us = rs_elapsed;
                }
            }
        }

        // === MMC5983MA — only do SPI work when interrupt pending or stall recovery needed ===
        // Skip entirely on boards where the IIS2MDC was detected at boot — the
        // MMC5983MA isn't populated, so polling and stall-recovery just burn
        // SPI cycles trying to talk to a chip that isn't there.
        if (self->use_mmc5983ma && !self->iis2mdc_active)
        {
            uint32_t mmc_pending = 0;
            portDISABLE_INTERRUPTS();
            mmc_pending = self->mmc5983ma_irq_pending_count;
            if (mmc_pending > 0) self->mmc5983ma_irq_pending_count = 0;
            portENABLE_INTERRUPTS();

            // No INT line (the Tinker-Beetle V2's U3): ask the part. Twice a
            // sample period, so a sample waits at most half a period, and only
            // a finished measurement is read -- the datasheet's order, status
            // then data then clear, as the interrupt path keeps it.
            if (mmc_pending == 0 && !self->mmc_int_wired_)
            {
                const uint32_t poll_now_us = time_us();
                if ((int32_t)(poll_now_us - self->mmc_next_poll_us_) >= 0)
                {
                    self->mmc_next_poll_us_ = poll_now_us + self->mmc_poll_period_us_;
                    self->mmc5983ma_status_polls_++;
                    if (self->mmc5983ma.isMeasurementDone()) mmc_pending = 1;
                }
            }

            self->mmc5983ma_loop_checks++;

            if (mmc_pending > 0)
            {
                const uint32_t mmc_t0 = time_us();
                self->mmc5983ma_irq_path_hits += mmc_pending;
                self->mmc5983ma_process_hits++;

                uint32_t mx = 0;
                uint32_t my = 0;
                uint32_t mz = 0;

                // Read data FIRST (datasheet: check status → read → clear interrupt)
                if (self->mmc5983ma.readFieldsXYZ(&mx, &my, &mz))
                {
                    self->mmc5983ma_read_ok++;
                    if (xSemaphoreTake(self->mmc5983maDataSemaphore, 0) == pdTRUE)
                    {
                        self->mmc5983ma_data.time_us = time_us();
                        // a part on the back (configureAxisSigns)
                        self->mmc5983ma_data.mag_x = signMmc18(mx, self->mmc_sign_[0]);
                        self->mmc5983ma_data.mag_y = signMmc18(my, self->mmc_sign_[1]);
                        self->mmc5983ma_data.mag_z = signMmc18(mz, self->mmc_sign_[2]);
                        self->mmc5983ma_data_ready = true;
                        xSemaphoreGive(self->mmc5983maDataSemaphore);
                    }
                    self->mmc_last_sample_time_us = time_us();
                }
                else
                {
                    self->mmc5983ma_read_fail++;
                }

                // Clear interrupt AFTER reading data (datasheet order)
                if (self->mmc5983ma.clearMeasDoneInterrupt(0x03))
                {
                    self->mmc5983ma_clear_ok++;
                }
                else
                {
                    self->mmc5983ma_clear_fail++;
                }

                const uint32_t mmc_elapsed = time_us() - mmc_t0;
                if (mmc_elapsed > self->pt_mmc_max_us)
                {
                    self->pt_mmc_max_us = mmc_elapsed;
                }
            }

            // Stall recovery — infrequent, only when no data for several periods
            const uint32_t now_us = time_us();
            const bool mmc_stalled = ((int32_t)(now_us - self->mmc_last_sample_time_us) > (int32_t)self->mmc_stall_threshold_us);
            const bool recover_due = ((int32_t)(now_us - self->mmc_last_recover_time_us) > (int32_t)self->mmc_recover_cooldown_us);
            if (mmc_stalled && recover_due)
            {
                self->mmc5983ma_cmm_lost_hits++;
                self->mmc5983ma_recovery_attempts++;
                self->mmc_last_recover_time_us = now_us;

                const bool want_max_rate = (self->MMC5983MA_UPDATE_RATE >= 1000U);
                // #1140 item 1: the SAME derivation begin() uses. This path
                // had its own frequency ladder AND its own bandwidth rule,
                // so a recovery at a configured 50/100 Hz left the part
                // filtered differently from how begin() brought it up.
                const uint16_t freq = want_max_rate
                                    ? 1000U
                                    : mmcFreqForRate(self->MMC5983MA_UPDATE_RATE);
                const uint16_t bw = mmcBandwidthForFreq(freq);
                bool recovered = true;
                recovered = recovered && self->mmc5983ma.setFilterBandwidth(bw);
                recovered = recovered && self->mmc5983ma.setContinuousModeFrequency(freq);
                recovered = recovered && self->mmc5983ma.enableContinuousMode();
                recovered = recovered && self->mmc5983ma.enableInterrupt();
                recovered = recovered && self->mmc5983ma.clearMeasDoneInterrupt(0x03);
                if (recovered)
                {
                    self->mmc5983ma_recovery_success++;
                }
            }
        }

        // === IIS2MDC — time-gated I2C poll at ODR (default 100 Hz) ===
        // No DRDY pin in the poll path; we throttle reads to the chip's ODR
        // so we don't spam the I2C bus from the DRDY-paced (~2-4 kHz) IMU
        // loop. BDU is on, so a partial read across an internal sample
        // boundary returns the prior complete sample instead of tearing.
        //
        // #1111: the gate advances on EVERY attempt, not only a successful
        // one.  It used to advance inside the success branch, so once the
        // chip stopped answering the blocking read was re-issued on every
        // DRDY wake — and this loop reads the ISM6 once per iteration, so
        // each retry's transfer time (up to the driver's timeout on a wedged
        // bus) came straight out of the IMU sample rate, with nothing marked
        // unhealthy.  After STALL_FAILS consecutive failures the gate drops
        // to a backed-off WHO_AM_I probe (reviveIIS2MDC), and the boot
        // configuration is re-applied on the way back so a chip that browned
        // out (CFG/OFFSET regs back at power-on defaults = idle mode) does
        // not return "answering" but parked.
        // #1485: the magnetometer is polled by pollMagData(), not here. Its I2C
        // read took this task ~1.6 ms on the Beetle V1 (QMC5883P: status, burst,
        // status, sometimes a re-read), long enough to lose IMU samples.

        // Track total iteration time (excluding the notification wait)
        const uint32_t iter_elapsed = time_us() - iter_start_us;
        if (iter_elapsed > self->pt_iter_max_us)
        {
            self->pt_iter_max_us = iter_elapsed;
        }

        taskYIELD();
    }
}

// #1485: the magnetometer's own poll task. Its I2C read is slow next to the
// IMU's sample period (~1.6 ms for the Beetle V1's QMC5883P when it was three
// transactions, against 260 us at 3,840 Hz), so it runs below the IMU task,
// which preempts it; the mag bus is private, so nothing else waits on it.
// It sleeps until the gate's next read is due; the gate paces to the ODR.
void SensorCollector::pollMagData(void* parameter)
{
    SensorCollector* self = static_cast<SensorCollector*>(parameter);
    ESP_LOGI(SC_TAG, "Starting pollMagData");
    while (true)
    {
        // #1485: sleep until the gate's next attempt is due — at least a tick,
        // at most 100 ms so a sensor that comes up later is still noticed —
        // rather than waking every millisecond to ask. Those 1,000 wakes a
        // second cost ~4 % of core 0 on the Beetle V1 (bench A/B), for reads that
        // only happen every 10 ms. Waking up to a tick early just loops once.
        uint32_t wait_us = self->iis2mdc_active ? self->iis2mdc_gate.usUntilDue(time_us())
                                                : 100000u;
        if (wait_us > 100000u) wait_us = 100000u;
        TickType_t ticks = pdMS_TO_TICKS((wait_us + 999u) / 1000u);
        if (ticks < 1) ticks = 1;
        vTaskDelay(ticks);
        if (self->iis2mdc_active)
        {
            const uint32_t iis2_now_us = time_us();
            if (self->iis2mdc_gate.due(iis2_now_us))
            {
                self->iis2mdc_gate.markAttempt(iis2_now_us);
                const uint32_t iis2_fails_before = self->iis2mdc_gate.consec_fails;

                bool iis2_ok = false;
                if (!self->iis2mdc_gate.stalled)
                {
                    MagRawData iis2_raw = {};
                    iis2_ok = (self->iis2mdc.readRawXYZ(&iis2_raw) == MAG_DRIVER_OK);
                    if (iis2_ok)
                    {
                        if (xSemaphoreTake(self->iis2mdcDataSemaphore, 0) == pdTRUE)
                        {
                            self->iis2mdc_data.time_us = iis2_now_us;
                            self->iis2mdc_data.mag_x = iis2_raw.x;
                            self->iis2mdc_data.mag_y = iis2_raw.y;
                            self->iis2mdc_data.mag_z = iis2_raw.z;
                            self->iis2mdc_data_ready = true;
                            xSemaphoreGive(self->iis2mdcDataSemaphore);
                        }
                    }
                }
                else
                {
                    iis2_ok = self->reviveIIS2MDC();
                }

                const uint32_t iis2_elapsed = time_us() - iis2_now_us;
                if (iis2_elapsed > self->iis2mdc_read_max_us)
                {
                    self->iis2mdc_read_max_us = iis2_elapsed;
                }

                switch (self->iis2mdc_gate.onResult(iis2_ok))
                {
                    case Iis2mdcPollGate::EV_STALLED:
                        ESP_LOGW(SC_TAG, "%s STALLED: %lu consecutive read failures "
                                         "(last attempt %lu us) — probing at %lu ms, backing "
                                         "off to %lu ms (#1111)",
                                 self->magName(),
                                 (unsigned long)self->iis2mdc_gate.consec_fails,
                                 (unsigned long)iis2_elapsed,
                                 (unsigned long)(Iis2mdcPollGate::STALL_RETRY_MIN_US / 1000u),
                                 (unsigned long)(Iis2mdcPollGate::STALL_RETRY_MAX_US / 1000u));
                        break;
                    case Iis2mdcPollGate::EV_RECOVERED:
                        ESP_LOGI(SC_TAG, "%s recovered (stall #%lu after %lu failed "
                                         "attempts) — reconfigured %s%s",
                                 self->magName(),
                                 (unsigned long)self->iis2mdc_gate.stall_events,
                                 (unsigned long)iis2_fails_before,
                                 self->magConfigNote(),
                                 self->iis2mdc_offset_set ? ", hard-iron offset re-applied" : "");
                        break;
                    default:
                        break;
                }
            }
        }
    }
}

void SensorCollector::pollGNSSdata(void* parameter)
{
    SensorCollector* self = static_cast<SensorCollector*>(parameter);
    ESP_LOGI(SC_TAG, "Starting pollGNSSdata (data-driven)");

    // Poll interval: check for new PVT at ~2× the navigation rate so we
    // never miss a fix.  E.g. 10 Hz nav → check every 50 ms.
    const TickType_t xPollInterval = pdMS_TO_TICKS(
        (1000U / self->GNSS_UPDATE_RATE) / 2U);

    while (true)
    {
        vTaskDelay(xPollInterval);

        // #557: skip polling when GNSS is disabled (build config) or the module
        // failed bring-up (dead/deaf UART) — no serial traffic to parse.
        if (!self->use_gnss || !self->gnss_online_) continue;

        const uint32_t gnss_t0 = time_us();

        // Non-blocking: parse serial bytes, return true only if a
        // brand-new NAV-PVT message was fully received.  #1787: except a
        // u-blox's relink after a silence, which holds this task for seconds
        // (and the counters below then record it).
        GNSSData gnss_sample = {};
        const bool have_new = self->gnss_receiver.pollNewPVT(gnss_sample);

        // Per-satellite report for the same epoch (GNSS_SAT_MSG): every epoch
        // from the u-blox, at their own rate from the others.  Inside
        // the timing accounting on purpose: this is flight data now, so its
        // parse cost belongs in the GNSS budget the >1 ms counters watch.
        // Static, not a local: this task has a 4 KB stack and the record is
        // 202 B; one poll task exists per boot, so a function-static is as
        // private as a local here.  Only the num_blocks the driver filled
        // are ever sent, so a stale tail from an earlier epoch is inert.
        static GNSSSatData sat_sample = {};
        const bool have_sat = self->gnss_receiver.pollNewSat(sat_sample);

        const uint32_t gnss_elapsed = time_us() - gnss_t0;
        self->pt_gnss_calls++;

#if defined(TR_GNSS_COCOM_DIAG) && TR_GNSS_COCOM_DIAG \
    && !(defined(TR_GNSS_DRIVER_MOSAIC) && TR_GNSS_DRIVER_MOSAIC) && !(defined(TR_GNSS_DRIVER_SDR) && TR_GNSS_DRIVER_SDR)
        // The fix on every new NAV-PVT, the satellites ~1 Hz, after the poll so
        // the caches are fresh. Deliberately outside the timing accounting
        // above: this is diagnostic load and should not be charged to the GNSS
        // parse budget it would distort.
        if (have_new)
            self->gnss_receiver.logPvtDiag();
        {
            static uint32_t cocom_diag_us = 0;
            const uint32_t now_us = time_us();
            if (now_us - cocom_diag_us > 1000000U)
            {
                cocom_diag_us = now_us;
                self->gnss_receiver.logSatDiag();
            }
        }
#endif

        if (gnss_elapsed > self->pt_gnss_max_us)
        {
            self->pt_gnss_max_us = gnss_elapsed;
        }
        if (gnss_elapsed > 1000)  self->pt_gnss_over_1ms++;
        if (gnss_elapsed > 5000)  self->pt_gnss_over_5ms++;
        if (gnss_elapsed > 10000) self->pt_gnss_over_10ms++;

        if (have_new)
        {
            if (xSemaphoreTake(self->gnssDataSemaphore, 0) == pdTRUE)
            {
                self->gnss_data = gnss_sample;
                self->gnss_data_ready = true;
                xSemaphoreGive(self->gnssDataSemaphore);
            }
        }

        if (have_sat)
        {
            if (xSemaphoreTake(self->gnssDataSemaphore, 0) == pdTRUE)
            {
                self->gnss_sat_data = sat_sample;
                self->gnss_sat_data_ready = true;
                xSemaphoreGive(self->gnssDataSemaphore);
            }
        }
    }
}

// Returns the latest sensor data if available, and marks the data as read so that new data can be collected
bool SensorCollector::getISM6HG256Data(ISM6HG256Data& ism6hg256_out)
{
    // Pops ONE sample; callers drain with a while() loop.  Returns false when
    // no sample is pending — same contract as before, but samples queue up
    // instead of overwriting, so a consumer slower than the ODR sees every
    // sample (up to ISM6_QUEUE_DEPTH of backlog) rather than only the latest.
    return ism6Queue != nullptr &&
           xQueueReceive(ism6Queue, &ism6hg256_out, 0) == pdTRUE;
}

bool SensorCollector::getIsm6Temperature(Ism6TempData& out)
{
    if (ism6_temp_ready && ism6TempSemaphore != nullptr &&
        xSemaphoreTake(ism6TempSemaphore, 0) == pdTRUE)
    {
        out = ism6_temp_data;
        ism6_temp_ready = false;
        xSemaphoreGive(ism6TempSemaphore);
        return true;
    }
    return false;
}

bool SensorCollector::getBMP585Data(BMP585Data& bmp585_out)
{
    // Pops ONE sample, oldest first; callers drain with a while() loop, as
    // with getISM6HG256Data.
    return bmp585Queue != nullptr &&
           xQueueReceive(bmp585Queue, &bmp585_out, 0) == pdTRUE;
}

bool SensorCollector::getMMC5983MAData(MMC5983MAData& mmc5983ma_out)
{
    if (mmc5983ma_data_ready && xSemaphoreTake(mmc5983maDataSemaphore, 0) == pdTRUE)
    {
        mmc5983ma_out = mmc5983ma_data;
        xSemaphoreGive(mmc5983maDataSemaphore);
        mmc5983ma_data_ready = false;
        return true;
    }
    return false;
}

bool SensorCollector::getIIS2MDCData(IIS2MDCData& iis2mdc_out)
{
    if (iis2mdc_data_ready && xSemaphoreTake(iis2mdcDataSemaphore, 0) == pdTRUE)
    {
        iis2mdc_out = iis2mdc_data;
        xSemaphoreGive(iis2mdcDataSemaphore);
        iis2mdc_data_ready = false;
        return true;
    }
    return false;
}

bool SensorCollector::setIIS2MDCHardIronOffset(int16_t cx, int16_t cy, int16_t cz)
{
    if (!iis2mdc_active) return false;
    // #1111: remember the offset before writing it — if the chip is stalled
    // the write fails now, and reviveIIS2MDC() re-applies this on the way back.
    iis2mdc_offset_cx = cx;
    iis2mdc_offset_cy = cy;
    iis2mdc_offset_cz = cz;
    iis2mdc_offset_set = true;
    return iis2mdc.setHardIronOffset(cx, cy, cz) == MAG_DRIVER_OK;
}

// #1111: stall probe, run from pollIMUdata at the gate's back-off cadence.
// WHO_AM_I first (one byte — the cheapest possible bus touch); then the boot
// configuration, because the likeliest reason a chip stopped answering is a
// brown-out, and a brown-out leaves it at power-on defaults: idle mode, no
// BDU, OFFSET regs zero — a chip that ACKs every read and never updates.
// begin()'s soft-reset is deliberately not repeated: a chip that reset itself
// is already clean, and one that merely lost bus arbitration keeps its state.
// Only a fully re-applied configuration counts as recovered.
bool SensorCollector::reviveIIS2MDC()
{
    if (!iis2mdc.isConnected()) return false;
    if (iis2mdc.configure() != MAG_DRIVER_OK) return false;
    if (iis2mdc_offset_set &&
        iis2mdc.setHardIronOffset(iis2mdc_offset_cx, iis2mdc_offset_cy, iis2mdc_offset_cz)
            != MAG_DRIVER_OK)
    {
        return false;
    }
    return true;
}

void SensorCollector::getIIS2MDCDebugSnapshot(IIS2MDCDebugSnapshot &snapshot_out) const
{
    snapshot_out.read_ok      = iis2mdc_gate.read_ok;
    snapshot_out.read_fail    = iis2mdc_gate.read_fail;
    snapshot_out.stall_events = iis2mdc_gate.stall_events;
    snapshot_out.recoveries   = iis2mdc_gate.recoveries;
    snapshot_out.read_max_us  = iis2mdc_read_max_us;
    snapshot_out.stalled      = iis2mdc_active && iis2mdc_gate.stalled;
}

bool SensorCollector::getGNSSData(GNSSData& gnss_out)
{
    if (gnss_data_ready && xSemaphoreTake(gnssDataSemaphore, 0) == pdTRUE)
    {
        gnss_out = gnss_data;
        xSemaphoreGive(gnssDataSemaphore);
        gnss_data_ready = false;
        return true;
    }
    return false;
}

bool SensorCollector::getGNSSSatData(GNSSSatData& sat_out)
{
    if (gnss_sat_data_ready && xSemaphoreTake(gnssDataSemaphore, 0) == pdTRUE)
    {
        sat_out = gnss_sat_data;
        xSemaphoreGive(gnssDataSemaphore);
        gnss_sat_data_ready = false;
        return true;
    }
    return false;
}

bool SensorCollector::getGNSSRtcmFrame(uint8_t* out, size_t cap, size_t& len,
                                       uint32_t& time_us)
{
#if (defined(TR_GNSS_DRIVER_MOSAIC) && TR_GNSS_DRIVER_MOSAIC) || (defined(TR_GNSS_DRIVER_AUTO) && TR_GNSS_DRIVER_AUTO) \
    || (defined(TR_GNSS_DRIVER_SDR) && TR_GNSS_DRIVER_SDR)
    // SBF blocks, through the driver's ring (none while the V9 image flies a
    // u-blox); the gnss-sdr-dev board's RTCM3.
    if (!use_gnss || !gnss_online_) return false;
    return gnss_receiver.pollRawFrame(out, cap, len, time_us);
#elif defined(TR_GNSS_DRIVER_PX1105R) && TR_GNSS_DRIVER_PX1105R
    // Whole SkyTraq frames (A0 A1 .. 0D 0A), the same way
    if (!use_gnss || !gnss_online_) return false;
    return gnss_receiver.pollRawFrame(out, cap, len, time_us);
#else
    (void)out; (void)cap; (void)len; (void)time_us;
    return false;
#endif
}

uint32_t SensorCollector::getGNSSFramesDropped() const
{
#if (defined(TR_GNSS_DRIVER_MOSAIC) && TR_GNSS_DRIVER_MOSAIC) || (defined(TR_GNSS_DRIVER_AUTO) && TR_GNSS_DRIVER_AUTO) \
    || (defined(TR_GNSS_DRIVER_SDR) && TR_GNSS_DRIVER_SDR) || (defined(TR_GNSS_DRIVER_PX1105R) && TR_GNSS_DRIVER_PX1105R)
    // the same driver getGNSSRtcmFrame takes its frames from. Its counters
    // are plain uint32_t, written by the GNSS poll task and read here from
    // the flight loop: an aligned 32-bit load is whole on the S3 and the P4,
    // and a count a pass behind is the next status frame's.
    return gnss_receiver.rawFramesDropped();
#else
    return 0;
#endif
}

uint16_t SensorCollector::getGNSSTracking() const
{
#if (defined(TR_GNSS_DRIVER_AUTO) && TR_GNSS_DRIVER_AUTO) || (defined(TR_GNSS_DRIVER_PX1105R) && TR_GNSS_DRIVER_PX1105R)
    // the PX1105R's own image, and the auto images once it is found; two
    // atomics the GNSS poll task writes
    return gnss_receiver.tracking();
#else
    return GNSS_TRACK_UNKNOWN;
#endif
}

void SensorCollector::setGNSSPpsPin(int8_t pin)
{
    // the mosaic's 1PPS (its own image, or the auto images once it is found),
    // and the Beetle V2's PX100 (#1771; config.h gives the PX1105R carrier
    // on the V9 and V10 no pin)
#if (defined(TR_GNSS_DRIVER_MOSAIC) && TR_GNSS_DRIVER_MOSAIC) || (defined(TR_GNSS_DRIVER_AUTO) && TR_GNSS_DRIVER_AUTO) || \
    (defined(TR_GNSS_DRIVER_PX1105R) && TR_GNSS_DRIVER_PX1105R)
    gnss_receiver.setPpsPin(pin);
#else
    (void)pin;
#endif
}

void SensorCollector::setGNSSMosaicRate(uint8_t rate_hz)
{
#if defined(TR_GNSS_DRIVER_AUTO) && TR_GNSS_DRIVER_AUTO
    // The mosaic build passes its rate as GNSS_UPDATE_RATE; the V9 image's
    // GNSS_UPDATE_RATE is the u-blox's.
    gnss_receiver.setMosaicRateHz(rate_hz);
#else
    (void)rate_hz;
#endif
}

void SensorCollector::requestGNSSNavResend()
{
#if (defined(TR_GNSS_DRIVER_MOSAIC) && TR_GNSS_DRIVER_MOSAIC) || (defined(TR_GNSS_DRIVER_AUTO) && TR_GNSS_DRIVER_AUTO)
    // An atomic flag: the GNSS poll task sends the command.
    if (use_gnss && gnss_online_) gnss_receiver.requestNavResend();
#endif
}

uint8_t SensorCollector::gnssType() const
{
    if (!gnss_begun_ || !isGnssOnline()) return GNSS_TYPE_NONE;
#if defined(TR_GNSS_DRIVER_MOSAIC) && TR_GNSS_DRIVER_MOSAIC
    return GNSS_TYPE_MOSAIC;
#elif defined(TR_GNSS_DRIVER_SDR) && TR_GNSS_DRIVER_SDR
    return GNSS_TYPE_SDR;
#elif defined(TR_GNSS_DRIVER_PX1105R) && TR_GNSS_DRIVER_PX1105R
    return GNSS_TYPE_PX1105R;
#elif defined(TR_GNSS_DRIVER_AUTO) && TR_GNSS_DRIVER_AUTO
    return gnss_receiver.type();
#else
    return GNSS_TYPE_UBLOX;
#endif
}

void SensorCollector::gnssVersion(char* out, size_t cap) const
{
    if (out == nullptr || cap == 0) return;
    out[0] = '\0';
    if (!gnss_begun_ || !isGnssOnline()) return;
#if defined(TR_GNSS_DRIVER_PX1105R) && TR_GNSS_DRIVER_PX1105R
    std::snprintf(out, cap, "%s", gnss_receiver.link().version());
#elif defined(TR_GNSS_DRIVER_AUTO) && TR_GNSS_DRIVER_AUTO
    gnss_receiver.receiverVersion(out, cap);
#endif
    // The mosaic-G5, the gnss-sdr-dev board and the u-blox report no version
    // string through this seam; the model is carried by gnssType() either way.
}

uint8_t SensorCollector::gnssLastBootType()
{
#if defined(TR_GNSS_DRIVER_MOSAIC) && TR_GNSS_DRIVER_MOSAIC
    return GNSS_TYPE_MOSAIC;
#elif defined(TR_GNSS_DRIVER_SDR) && TR_GNSS_DRIVER_SDR
    return GNSS_TYPE_SDR;
#elif defined(TR_GNSS_DRIVER_PX1105R) && TR_GNSS_DRIVER_PX1105R
    return GNSS_TYPE_PX1105R;
#elif defined(TR_GNSS_DRIVER_AUTO) && TR_GNSS_DRIVER_AUTO
    return gnss_receiver.rememberedType();
#else
    return GNSS_TYPE_UBLOX;
#endif
}

bool SensorCollector::enableGNSSRawOutputs()
{
#if defined(TR_GNSS_DRIVER_MOSAIC) && TR_GNSS_DRIVER_MOSAIC
    // The mosaic-only image's: its MeasEpoch, navigation blocks and GPSIon
    return gnss_receiver.enableRawOutputs();
#elif defined(TR_GNSS_DRIVER_SDR) && TR_GNSS_DRIVER_SDR
    // The SDR raw-nav image's: the board's epochs and ephemerides
    return gnss_receiver.enableRawOutputs();
#elif defined(TR_GNSS_DRIVER_PX1105R) && TR_GNSS_DRIVER_PX1105R
    // The PX1105R image's: its 0xE5, the ephemerides from its subframes, its fixes
    return gnss_receiver.enableRawOutputs();
#elif defined(TR_GNSS_AUTO_RAW) && TR_GNSS_AUTO_RAW
    // All three raw receivers' before begin(): whichever it finds hands its over
    return gnss_receiver.enableRawOutputs();
#else
    return false;
#endif
}

bool SensorCollector::getGNSSRawEpoch(gnss_raw::TimedRawEpoch& out)
{
#if (defined(TR_GNSS_DRIVER_MOSAIC) && TR_GNSS_DRIVER_MOSAIC) || (defined(TR_GNSS_DRIVER_SDR) && TR_GNSS_DRIVER_SDR)
    // The same: the driver's queue, the epochs on the fused grid
    if (!use_gnss || !gnss_online_) return false;
    return gnss_receiver.takeRawEpoch(out);
#elif (defined(TR_GNSS_DRIVER_PX1105R) && TR_GNSS_DRIVER_PX1105R) || (defined(TR_GNSS_AUTO_RAW) && TR_GNSS_AUTO_RAW)
    if (!use_gnss || !gnss_online_) return false;
    return gnss_receiver.takeRawEpoch(out);
#else
    (void)out;
    return false;
#endif
}

bool SensorCollector::getGNSSEphemeris(uint8_t* out, size_t cap, size_t& len)
{
#if defined(TR_GNSS_DRIVER_MOSAIC) && TR_GNSS_DRIVER_MOSAIC
    // A whole SBF navigation block; one longer than cap is dropped and
    // counted by the driver (cap is mosaic::kSbfNavMaxLen)
    if (!use_gnss || !gnss_online_) return false;
    return gnss_receiver.takeEphemeris(out, cap, len);
#elif (defined(TR_GNSS_DRIVER_SDR) && TR_GNSS_DRIVER_SDR) || (defined(TR_GNSS_AUTO_RAW) && TR_GNSS_AUTO_RAW)
    // The board's 1019/1046/1042 as RTCM3 payloads (the mosaic's blocks too
    // on TR_GNSS_AUTO_RAW)
    if (!use_gnss || !gnss_online_) return false;
    return gnss_receiver.takeEphemeris(out, cap, len);
#else
    (void)out; (void)cap; (void)len;
    return false;
#endif
}

#if defined(TR_GNSS_AUTO_RAW) && TR_GNSS_AUTO_RAW
bool SensorCollector::getGNSSBroadcastIono(int8_t raw[8], uint16_t& gps_day) const
{
    if (!use_gnss || !gnss_online_) return false;
    return gnss_receiver.broadcastIono(raw, gps_day);
}

void SensorCollector::setGNSSRawEpochPeriodMs(uint32_t period_ms)
{
    gnss_receiver.setRawEpochPeriodMs(period_ms);
}

void SensorCollector::setGNSSL5Carrier(bool on)
{
    gnss_receiver.setL5Carrier(on);
}

void SensorCollector::setGNSSL5SlipHold(bool on)
{
    gnss_receiver.setL5SlipHold(on);
}

bool SensorCollector::getGNSSRawStats(TR_GNSSReceiverMosaicSerial::RawStats& out) const
{
    gnss_receiver.rawStats(out);
    return out.enabled;
}

bool SensorCollector::getGNSSRawStats(TR_GNSSReceiverSdrSerial::RawStats& out) const
{
    gnss_receiver.rawStats(out);
    return out.enabled;
}

bool SensorCollector::getGNSSRawStats(TR_GNSSReceiverPX1105RSerial::RawStats& out) const
{
    gnss_receiver.rawStats(out);
    return out.enabled;
}

bool SensorCollector::setGNSSRawDopplerPairing(const mosaic::MosaicDopplerPairConfig& c)
{
    return gnss_receiver.setRawDopplerPairing(c);
}

bool SensorCollector::getGNSSRawPairStats(TR_GNSSReceiverMosaicSerial::RawPairStats& out) const
{
    return gnss_receiver.rawPairStats(out);
}

bool SensorCollector::getGNSSRawPairStats(TR_GNSSReceiverPX1105RSerial::RawPairStats& out) const
{
    return gnss_receiver.rawPairStats(out);
}

uint32_t SensorCollector::gnssPollStackFree() const
{
    return pollGNSSTaskHandle != nullptr ? static_cast<uint32_t>(uxTaskGetStackHighWaterMark(pollGNSSTaskHandle)) : 0U;
}

bool SensorCollector::setGNSSRawMultiband(const mosaic::MosaicMultibandConfig& c, float windup_k)
{
    return gnss_receiver.setRawMultiband(c, windup_k);
}

void SensorCollector::noteGNSSRollRate(float p_rps)
{
    gnss_receiver.noteRollRate(p_rps);
}

bool SensorCollector::getGNSSRawMbStats(TR_GNSSReceiverMosaicSerial::RawMbStats& out) const
{
    return gnss_receiver.rawMbStats(out);
}

bool SensorCollector::getGNSSEphemerisDecoded(gps_eph_t& out)
{
    if (!use_gnss || !gnss_online_) return false;
    return gnss_receiver.takeEphemeris(out);
}

void SensorCollector::setGNSSRawEpochConfig(uint32_t period_ms, const sdr_rtcm::SdrDopplerMeanConfig& mean,
                                            bool l5_rates)
{
    gnss_receiver.setRawEpochConfig(period_ms, mean, l5_rates);
}

bool SensorCollector::gnssBoardHeard() const
{
    return use_gnss && gnss_online_ && gnss_receiver.heardBoard();
}

bool SensorCollector::gnssRawReceiver() const
{
    return gnss_begun_ && use_gnss && gnss_online_ && gnss_receiver.rawReceiver();
}
#endif

#if defined(TR_GNSS_DRIVER_MOSAIC) && TR_GNSS_DRIVER_MOSAIC
bool SensorCollector::getGNSSBroadcastIono(int8_t raw[8], uint16_t& gps_day) const
{
    if (!use_gnss || !gnss_online_) return false;
    return gnss_receiver.broadcastIono(raw, gps_day);
}

void SensorCollector::setGNSSRawEpochPeriodMs(uint32_t period_ms)
{
    gnss_receiver.setRawEpochPeriodMs(period_ms);
}

bool SensorCollector::getGNSSRawStats(TR_GNSSReceiverMosaicSerial::RawStats& out) const
{
    gnss_receiver.rawStats(out);
    return out.enabled;
}

bool SensorCollector::setGNSSRawDopplerPairing(const mosaic::MosaicDopplerPairConfig& c)
{
    return gnss_receiver.setRawDopplerPairing(c);
}

bool SensorCollector::getGNSSRawPairStats(TR_GNSSReceiverMosaicSerial::RawPairStats& out) const
{
    return gnss_receiver.rawPairStats(out);
}

bool SensorCollector::setGNSSRawMultiband(const mosaic::MosaicMultibandConfig& c, float windup_k)
{
    return gnss_receiver.setRawMultiband(c, windup_k);
}

void SensorCollector::noteGNSSRollRate(float p_rps)
{
    gnss_receiver.noteRollRate(p_rps);
}

bool SensorCollector::getGNSSRawMbStats(TR_GNSSReceiverMosaicSerial::RawMbStats& out) const
{
    return gnss_receiver.rawMbStats(out);
}

uint32_t SensorCollector::gnssPollStackFree() const
{
    return pollGNSSTaskHandle != nullptr ? static_cast<uint32_t>(uxTaskGetStackHighWaterMark(pollGNSSTaskHandle)) : 0U;
}
#endif

#if defined(TR_GNSS_DRIVER_SDR) && TR_GNSS_DRIVER_SDR
void SensorCollector::setGNSSRawEpochConfig(uint32_t period_ms, const sdr_rtcm::SdrDopplerMeanConfig& mean,
                                            bool l5_rates)
{
    gnss_receiver.setRawEpochConfig(period_ms, mean, l5_rates);
}

bool SensorCollector::getGNSSRawStats(TR_GNSSReceiverSdrSerial::RawStats& out) const
{
    gnss_receiver.rawStats(out);
    return out.enabled;
}

bool SensorCollector::getGNSSBroadcastIono(int8_t raw[8], uint16_t& gps_day) const
{
    if (!use_gnss || !gnss_online_) return false;
    return gnss_receiver.broadcastIono(raw, gps_day);
}

bool SensorCollector::gnssBoardHeard() const
{
    return use_gnss && gnss_online_ && gnss_receiver.heardBoard();
}

uint32_t SensorCollector::gnssPollStackFree() const
{
    return pollGNSSTaskHandle != nullptr ? static_cast<uint32_t>(uxTaskGetStackHighWaterMark(pollGNSSTaskHandle)) : 0U;
}
#endif

#if defined(TR_GNSS_DRIVER_PX1105R) && TR_GNSS_DRIVER_PX1105R
bool SensorCollector::getGNSSBroadcastIono(int8_t raw[8], uint16_t& gps_day) const
{
    if (!use_gnss || !gnss_online_) return false;
    return gnss_receiver.broadcastIono(raw, gps_day);
}

void SensorCollector::setGNSSRawEpochPeriodMs(uint32_t period_ms)
{
    gnss_receiver.setRawEpochPeriodMs(period_ms);
}

void SensorCollector::setGNSSL5Carrier(bool on)
{
    gnss_receiver.setL5Carrier(on);
}

void SensorCollector::setGNSSL5SlipHold(bool on)
{
    gnss_receiver.setL5SlipHold(on);
}

bool SensorCollector::getGNSSRawStats(TR_GNSSReceiverPX1105RSerial::RawStats& out) const
{
    gnss_receiver.rawStats(out);
    return out.enabled;
}

bool SensorCollector::setGNSSRawDopplerPairing(const mosaic::MosaicDopplerPairConfig& c)
{
    return gnss_receiver.setRawDopplerPairing(c);
}

bool SensorCollector::getGNSSRawPairStats(TR_GNSSReceiverPX1105RSerial::RawPairStats& out) const
{
    return gnss_receiver.rawPairStats(out);
}

uint32_t SensorCollector::gnssPollStackFree() const
{
    return pollGNSSTaskHandle != nullptr ? static_cast<uint32_t>(uxTaskGetStackHighWaterMark(pollGNSSTaskHandle)) : 0U;
}

bool SensorCollector::getGNSSEphemerisDecoded(gps_eph_t& out)
{
    // the driver's queue: no semaphore
    if (!use_gnss || !gnss_online_) return false;
    return gnss_receiver.takeEphemeris(out);
}
#endif

bool SensorCollector::getGNSSFix(gnss_raw::TimedFix& out)
{
#if (defined(TR_GNSS_DRIVER_PX1105R) && TR_GNSS_DRIVER_PX1105R) || (defined(TR_GNSS_AUTO_RAW) && TR_GNSS_AUTO_RAW)
    // its 0xDF fixes, timed on the arrival line
    if (!use_gnss || !gnss_online_) return false;
    return gnss_receiver.takeFix(out);
#else
    (void)out;
    return false;
#endif
}

bool SensorCollector::getGNSSClockLine(GnssClockData& out)
{
#if (defined(TR_GNSS_DRIVER_MOSAIC) && TR_GNSS_DRIVER_MOSAIC) || (defined(TR_GNSS_DRIVER_AUTO) && TR_GNSS_DRIVER_AUTO) \
    || (defined(TR_GNSS_DRIVER_SDR) && TR_GNSS_DRIVER_SDR)
    if (!use_gnss || !gnss_online_) return false;
    return gnss_receiver.takeClockLine(out);   // the mosaic's PPS line (GCL_PPS), or the gnss-sdr-dev board's
#elif defined(TR_GNSS_DRIVER_PX1105R) && TR_GNSS_DRIVER_PX1105R
    if (!use_gnss || !gnss_online_) return false;
    return gnss_receiver.takeClockLine(out);   // its 0xE5 arrival line
#else
    (void)out;
    return false;
#endif
}

bool SensorCollector::sendGNSSAidFrame(const uint8_t* frame, size_t len)
{
#if (defined(TR_GNSS_DRIVER_AUTO) && TR_GNSS_DRIVER_AUTO) || (defined(TR_GNSS_DRIVER_SDR) && TR_GNSS_DRIVER_SDR)
    if (!use_gnss || !gnss_online_) return false;
    return gnss_receiver.sendAidFrame(frame, len);   // the gnss-sdr-dev board's driver, or false
#else
    (void)frame; (void)len;
    return false;
#endif
}

bool SensorCollector::getGNSSGeoidSeparation(float& sep_m) const
{
    // #1790: every driver that gives one (gnss_geoid_policy.h): the mosaic-G5's
    // own, a known 0 from the PX1105R and the GNSS board, the auto driver's
    // by receiver; none from the u-blox
#if (defined(TR_GNSS_DRIVER_MOSAIC) && TR_GNSS_DRIVER_MOSAIC) || (defined(TR_GNSS_DRIVER_AUTO) && TR_GNSS_DRIVER_AUTO) || \
    (defined(TR_GNSS_DRIVER_PX1105R) && TR_GNSS_DRIVER_PX1105R) || (defined(TR_GNSS_DRIVER_SDR) && TR_GNSS_DRIVER_SDR)
    if (!use_gnss || !gnss_online_) return false;
    return gnss_receiver.geoidSeparationM(sep_m);
#else
    (void)sep_m;
    return false;
#endif
}

void SensorCollector::getISM6HG256DebugSnapshot(ISM6HG256DebugSnapshot &snapshot_out) const
{
    uint8_t i = 0;
    snapshot_out.isr_hits = ism6_isr_hits;
    snapshot_out.notify_wakes = ism6_notify_wakes;
    snapshot_out.notify_timeouts = ism6_notify_timeouts;
    snapshot_out.drdy_lg_hits = ism6_drdy_lg_hits;
    snapshot_out.drdy_hg_hits = ism6_drdy_hg_hits;
    snapshot_out.drdy_g_hits = ism6_drdy_g_hits;
    snapshot_out.drdy_triplet_hits = ism6_drdy_triplet_hits;
    for (i = 0; i < 8; i++)
    {
        snapshot_out.drdy_histogram[i] = ism6_drdy_histogram[i];
    }
}

void SensorCollector::getMMC5983MADebugSnapshot(MMC5983MADebugSnapshot &snapshot_out) const
{
    snapshot_out.isr_hits = mmc5983ma_isr_hits;
    snapshot_out.loop_checks = mmc5983ma_loop_checks;
    snapshot_out.irq_path_hits = mmc5983ma_irq_path_hits;
    snapshot_out.status_done_hits = mmc5983ma_status_done_hits;
    snapshot_out.status_not_ready_hits = mmc5983ma_status_not_ready_hits;
    snapshot_out.status_read_failures = mmc5983ma_status_read_failures;
    snapshot_out.process_hits = mmc5983ma_process_hits;
    snapshot_out.clear_ok = mmc5983ma_clear_ok;
    snapshot_out.clear_fail = mmc5983ma_clear_fail;
    snapshot_out.read_ok = mmc5983ma_read_ok;
    snapshot_out.read_fail = mmc5983ma_read_fail;
    snapshot_out.rearm_ok = mmc5983ma_rearm_ok;
    snapshot_out.rearm_fail = mmc5983ma_rearm_fail;
    snapshot_out.cmm_lost_hits = mmc5983ma_cmm_lost_hits;
    snapshot_out.recovery_attempts = mmc5983ma_recovery_attempts;
    snapshot_out.recovery_success = mmc5983ma_recovery_success;
    snapshot_out.last_status = mmc5983ma_last_status;
    snapshot_out.last_ctrl0 = mmc5983ma_last_ctrl0;
    snapshot_out.last_ctrl1 = mmc5983ma_last_ctrl1;
    snapshot_out.last_ctrl2 = mmc5983ma_last_ctrl2;
}

void SensorCollector::getPollTimingSnapshot(PollTimingSnapshot &snapshot_out) const
{
    snapshot_out.poll_iter_max_us = pt_iter_max_us;
    snapshot_out.gnss_max_us     = pt_gnss_max_us;
    snapshot_out.bmp_max_us      = pt_bmp_max_us;
    snapshot_out.mmc_max_us      = pt_mmc_max_us;
    snapshot_out.ism6_read_max_us = pt_ism6_read_max_us;
    snapshot_out.gap_count       = pt_gap_count;
    snapshot_out.gap_worst_us    = pt_gap_worst_us;
    snapshot_out.gnss_calls      = pt_gnss_calls;
    snapshot_out.gnss_over_1ms   = pt_gnss_over_1ms;
    snapshot_out.gnss_over_5ms   = pt_gnss_over_5ms;
    snapshot_out.gnss_over_10ms  = pt_gnss_over_10ms;
    snapshot_out.ism6_queue_drops = ism6_queue_drops;
}

void SensorCollector::resetPollTimingSnapshot()
{
    pt_iter_max_us    = 0;
    pt_gnss_max_us    = 0;
    pt_bmp_max_us     = 0;
    pt_mmc_max_us     = 0;
    pt_ism6_read_max_us = 0;
    pt_gap_count      = 0;
    pt_gap_worst_us   = 0;
    pt_gnss_calls     = 0;
    pt_gnss_over_1ms  = 0;
    pt_gnss_over_5ms  = 0;
    pt_gnss_over_10ms = 0;
}

// --- Pad calibration (#1110: measured by the IMU poll task; #1114: without
// stopping the flight task) ---
// startCalibration() posts a request seq; pollIMUdata — the only task allowed
// to touch the SPI bus once it is running (#475) — sums every ISM6 sample it
// reads for CAL_WINDOW_US, stamps cal_done_seq_ and gives cal_done_sem_.
// pollCalibration(), called once per flight-loop pass, turns the sums into
// offsets via sensor_cal_math.h when the answer to ITS request lands:
//  • Gyro: zero-rate offset, subtracted from every sample by the poll task.
//  • Accel: high-g cross-calibrated against low-g → body-frame bias,
//    subtracted by SensorConverter during conversion (#572: scaled from the
//    CONFIGURED full scales, never literals).
//  • Gravity magnitude from low-g: a plausibility gate on the whole result.
// The rocket must be stationary for the whole window (e.g. on the launch
// pad); the caller cancels the moment it stops being so.
bool SensorCollector::startCalibration(float rotation_z_deg, const float* hg_alignment)
{
    if (!use_ism6hg256)
    {
        ESP_LOGW(SC_TAG, "No ISM6HG256 — skipping calibration");
        return false;
    }
    if (pollIMUTaskHandle == nullptr || cal_done_sem_ == nullptr)
    {
        ESP_LOGW(SC_TAG, "IMU poll task not running — skipping calibration");
        return false;
    }
    const uint32_t seq = cal_session_.start();
    if (seq == 0)
    {
        ESP_LOGW(SC_TAG, "Calibration already running — request ignored");
        return false;
    }

    // A window cancelled earlier may have left its completion behind.  Its
    // seq would be refused anyway; consuming the token here keeps it from
    // costing pollCalibration() an extra pass.
    (void)xSemaphoreTake(cal_done_sem_, 0);
    cal_rotation_z_deg_ = rotation_z_deg;
    cal_hg_m_on_        = (hg_alignment != nullptr);
    for (int i = 0; i < 9; i++) cal_hg_m_[i] = cal_hg_m_on_ ? hg_alignment[i] : 0.0f;
    cal_started_ms_     = time_ms();
    cal_request_seq_    = seq;   // the request, in one store

    ESP_LOGI(SC_TAG, "Calibrating sensors (%lu ms window, every ISM6 sample; "
                     "the flight loop keeps running)...",
             (unsigned long)(CAL_WINDOW_US / 1000));
    return true;
}

void SensorCollector::cancelCalibration()
{
    if (!cal_session_.waiting()) return;
    cal_session_.cancel();
    // The poll task finishes its window on its own; the answer carries a seq
    // nobody is waiting for and pollCalibration() drops it.
    ESP_LOGW(SC_TAG, "Calibration cancelled — previous calibration kept");
}

SensorCalPoll SensorCollector::pollCalibration()
{
    if (!cal_session_.waiting()) return SensorCalPoll::Idle;

    if (xSemaphoreTake(cal_done_sem_, 0) != pdTRUE)
    {
        // Only a poll task that is not running at all leaves this
        // unanswered: a live one closes the window at the deadline even with
        // a dead DRDY line.
        if ((uint32_t)(time_ms() - cal_started_ms_) > CAL_WINDOW_US / 1000 + 2000)
        {
            cal_session_.cancel();
            ESP_LOGE(SC_TAG, "Calibration timed out (poll task not servicing requests) "
                             "— previous calibration kept");
            return SensorCalPoll::Rejected;
        }
        return SensorCalPoll::Running;
    }
    if (!cal_session_.accept(cal_done_seq_))
    {
        // A late answer from a window cancelled before this request; ours is
        // still open.
        return SensorCalPoll::Running;
    }

    // The poll task wrote cal_sums_ before stamping the seq and giving the
    // semaphore, and will not touch it again until the next request.
    SensorCalResult r;
    cal_gravity_mag = 0.0f;   // this window's, once it has one
    if (!sensor_cal::compute(cal_sums_, cal_rotation_z_deg_,
                             ism6_low_g_fs_g_, ism6_high_g_fs_g_, r,
                             cal_hg_m_on_ ? cal_hg_m_ : nullptr))
    {
        ESP_LOGW(SC_TAG, "No IMU samples in the calibration window — previous calibration kept");
        return SensorCalPoll::Rejected;
    }
    if (!sensor_cal::gravityPlausible(r.gravity_mag))
    {
        cal_gravity_mag = r.gravity_mag;   // the pad calibration reports what failed
        ESP_LOGE(SC_TAG, "Calibration REJECTED: low-g gravity %.3f m/s² outside %.2f..%.2f "
                         "(%lu samples) — bus contention, full-scale mismatch, or the rocket "
                         "was moving; previous calibration kept",
                 (double)r.gravity_mag, (double)sensor_cal::kGravityMinMs2,
                 (double)sensor_cal::kGravityMaxMs2, (unsigned long)cal_sums_.count);
        return SensorCalPoll::Rejected;
    }

    // Commit.  Nothing above touched the live offsets, so a rejected run
    // leaves the rocket exactly as it was.
    gyro_cal_x = r.gyro_offset[0];
    gyro_cal_y = r.gyro_offset[1];
    gyro_cal_z = r.gyro_offset[2];
    hg_bias_x = r.hg_bias[0];
    hg_bias_y = r.hg_bias[1];
    hg_bias_z = r.hg_bias[2];
    cal_gravity_mag = r.gravity_mag;

    ESP_LOGI(SC_TAG, "Gyro offsets: %d, %d, %d  (%lu samples)",
             gyro_cal_x, gyro_cal_y, gyro_cal_z, (unsigned long)cal_sums_.count);
    ESP_LOGI(SC_TAG, "Low-g  avg (body): %.3f, %.3f, %.3f m/s²",
             (double)r.lg_body[0], (double)r.lg_body[1], (double)r.lg_body[2]);
    ESP_LOGI(SC_TAG, "High-g avg (body): %.3f, %.3f, %.3f m/s²",
             (double)r.hg_body[0], (double)r.hg_body[1], (double)r.hg_body[2]);
    if (cal_hg_m_on_)
    {
        ESP_LOGI(SC_TAG, "High-g aligned:    %.3f, %.3f, %.3f m/s² (the six-face alignment, kept)",
                 (double)r.hg_aligned[0], (double)r.hg_aligned[1], (double)r.hg_aligned[2]);
    }
    ESP_LOGI(SC_TAG, "HG bias:           %.3f, %.3f, %.3f m/s²",
             (double)hg_bias_x, (double)hg_bias_y, (double)hg_bias_z);
    ESP_LOGI(SC_TAG, "Gravity magnitude: %.3f m/s²", (double)cal_gravity_mag);
    return SensorCalPoll::Committed;
}

void IRAM_ATTR SensorCollector::onISM6HG256Int1Trampoline(void* /*arg*/)
{
    if (ism6hg256_instance)
    {
        ism6hg256_instance->onISM6HG256Int1();
    }
}

void IRAM_ATTR SensorCollector::onISM6HG256Int1()
{
    ism6_isr_fired = true;
    ism6_isr_hits++;

    BaseType_t higher_priority_task_woken = pdFALSE;
    if (pollIMUTaskHandle != nullptr)
    {
        vTaskNotifyGiveFromISR(pollIMUTaskHandle, &higher_priority_task_woken);
    }
    if (higher_priority_task_woken == pdTRUE)
    {
        portYIELD_FROM_ISR();
    }
}

bool SensorCollector::configureBmp585_()
{
    // Continuous mode ignores the ODR register (datasheet §4.3.6) —
    // throughput is determined solely by OSR settings.  OSR x1/x1
    // yields ~460 Hz.
    bool ok = bmp585.setTemperatureOversampling(TR_BMP585::Oversampling::x1);
    ok = ok && bmp585.setPressureOversampling(TR_BMP585::Oversampling::x1);
    ok = ok && bmp585.setIirFilter(TR_BMP585::IirCoeff::Bypass,
                                   TR_BMP585::IirCoeff::Bypass);
    ok = ok && bmp585.enableDataReadyInterrupt(true, false, true, false);
    ok = ok && bmp585.setPowerMode(TR_BMP585::PowerMode::Continuous);
    return ok;
}

void IRAM_ATTR SensorCollector::onBMP585IntTrampoline(void* /*arg*/)
{
    if (bmp585_instance)
    {
        bmp585_instance->onBMP585Int();
    }
}

void IRAM_ATTR SensorCollector::onBMP585Int()
{
    bmp585_isr_hits++;
    bmp585_irq_pending_count++;

    BaseType_t higher_priority_task_woken = pdFALSE;
    if (pollIMUTaskHandle != nullptr)
    {
        vTaskNotifyGiveFromISR(pollIMUTaskHandle, &higher_priority_task_woken);
    }
    if (higher_priority_task_woken == pdTRUE)
    {
        portYIELD_FROM_ISR();
    }
}

void IRAM_ATTR SensorCollector::onMMC5983MAIntTrampoline(void* /*arg*/)
{
    if (mmc5983ma_instance)
    {
        mmc5983ma_instance->onMMC5983MAInt();
    }
}

void IRAM_ATTR SensorCollector::onMMC5983MAInt()
{
    mmc5983ma_isr_hits++;
    mmc5983ma_irq_pending_count++;

    BaseType_t higher_priority_task_woken = pdFALSE;
    if (pollIMUTaskHandle != nullptr)
    {
        vTaskNotifyGiveFromISR(pollIMUTaskHandle, &higher_priority_task_woken);
    }
    if (higher_priority_task_woken == pdTRUE)
    {
        portYIELD_FROM_ISR();
    }
}


// One IMU sample into the handoff queue, whichever way it was read (DRDY or
// FIFO, #1485): gyro offset, gap tracking, the pad-calibration sums, and the
// drop-oldest enqueue. t_us is the sample's time; read_ok gates the
// calibration sums to reads the driver accepted.
void SensorCollector::configureAxisSigns(const int8_t ism6_sign[3], const int8_t mmc_sign[3])
{
    for (int i = 0; i < 3; i++)
    {
        ism6_sign_[i] = ism6_sign[i] < 0 ? -1 : 1;
        mmc_sign_[i]  = mmc_sign[i] < 0 ? -1 : 1;
    }
    ism6_signed_ = ism6_sign_[0] < 0 || ism6_sign_[1] < 0 || ism6_sign_[2] < 0;
    mmc_signed_  = mmc_sign_[0] < 0 || mmc_sign_[1] < 0 || mmc_sign_[2] < 0;
    if (ism6_signed_ || mmc_signed_)
    {
        ESP_LOGI(SC_TAG, "Axis signs (a part on the back): ISM6 %+d %+d %+d, MMC5983MA %+d %+d %+d",
                 ism6_sign_[0], ism6_sign_[1], ism6_sign_[2], mmc_sign_[0], mmc_sign_[1], mmc_sign_[2]);
    }
}

void SensorCollector::publishIsm6Sample(const TR_ISM6HG256_AxesRaw_t &g_chip,
                                        const TR_ISM6HG256_AxesRaw_t &lg_chip,
                                        const TR_ISM6HG256_AxesRaw_t &hg_chip,
                                        uint32_t t_us, bool read_ok)
    {
        // A part on the back (configureAxisSigns): from here on the sample
        // is the one a front-mounted part would read -- the calibration sums,
        // the gyro offset and the queue all take it so. A board with no sign
        // reads the chip's own sample, as it always has.
        TR_ISM6HG256_AxesRaw_t signed_s[3];
        const TR_ISM6HG256_AxesRaw_t *g_p = &g_chip, *lg_p = &lg_chip, *hg_p = &hg_chip;
        if (ism6_signed_)
        {
            const TR_ISM6HG256_AxesRaw_t *chip[3] = {&g_chip, &lg_chip, &hg_chip};
            for (int k = 0; k < 3; k++)
            {
                signed_s[k].x = signI16(chip[k]->x, ism6_sign_[0]);
                signed_s[k].y = signI16(chip[k]->y, ism6_sign_[1]);
                signed_s[k].z = signI16(chip[k]->z, ism6_sign_[2]);
            }
            g_p = &signed_s[0];
            lg_p = &signed_s[1];
            hg_p = &signed_s[2];
        }
        const TR_ISM6HG256_AxesRaw_t &g_raw = *g_p, &lg_raw = *lg_p, &hg_raw = *hg_p;
        start_time = t_us;
        ism6hg256_data.time_us = start_time;

        ism6hg256_data.acc_low_raw.x = lg_raw.x;
        ism6hg256_data.acc_low_raw.y = lg_raw.y;
        ism6hg256_data.acc_low_raw.z = lg_raw.z;

        ism6hg256_data.acc_high_raw.x = hg_raw.x;
        ism6hg256_data.acc_high_raw.y = hg_raw.y;
        ism6hg256_data.acc_high_raw.z = hg_raw.z;

        // #1154 item 10: saturate, do not wrap.  The operands are
        // int16 and the difference is stored back into an int16, so a
        // rail-pinned sample minus a positive offset used to wrap the
        // SIGN — a full-negative rate reading as full-positive.  That
        // is the worst possible failure for the one sample class the
        // EKF shock gate cares about (#1190 gates on saturation
        // precisely because a railed axis is uninformative), and a
        // roll controller reading a sign-flipped rate would drive the
        // wrong way.  Clamping keeps a railed sample railed.
        ism6hg256_data.gyro_raw.x = satSubI16(g_raw.x, gyro_cal_x);
        ism6hg256_data.gyro_raw.y = satSubI16(g_raw.y, gyro_cal_y);
        ism6hg256_data.gyro_raw.z = satSubI16(g_raw.z, gyro_cal_z);

        // Track ISM6 timestamp gaps
        const uint32_t this_time = start_time;
        const uint32_t prev_time = pt_last_ism6_time_us;
        if (prev_time != 0)
        {
            const uint32_t gap = this_time - prev_time;
            if (gap > GAP_THRESHOLD_US)
            {
                pt_gap_count++;
                if (gap > pt_gap_worst_us)
                {
                    pt_gap_worst_us = gap;
                }
            }
        }
        pt_last_ism6_time_us = this_time;

        if (cal_window_.active && read_ok)
        {
            // #1110/#1114: calibration window open — the calibrator
            // gets this sample TOO.  Sum the raw values (g_raw,
            // before the offset subtract above), and only a read the
            // driver accepted.  The queue still gets it below: the
            // flight loop keeps consuming through the window (#1114),
            // so the log, the EKF and launch detection see no hole.
            cal_sums_.g[0]  += g_raw.x;
            cal_sums_.g[1]  += g_raw.y;
            cal_sums_.g[2]  += g_raw.z;
            cal_sums_.lg[0] += lg_raw.x;
            cal_sums_.lg[1] += lg_raw.y;
            cal_sums_.lg[2] += lg_raw.z;
            cal_sums_.hg[0] += hg_raw.x;
            cal_sums_.hg[1] += hg_raw.y;
            cal_sums_.hg[2] += hg_raw.z;
            cal_sums_.count++;
        }
        // Enqueue the sample; on a full queue drop the OLDEST so the
        // freshest data always lands (control reads the tail).  A
        // nonzero drop counter means the consumer stalled for longer
        // than ISM6_QUEUE_DEPTH samples — visible in [SENSOR] diag.
        if (xQueueSend(ism6Queue, &ism6hg256_data, 0) != pdTRUE)
        {
            ISM6HG256Data discard;
            (void)xQueueReceive(ism6Queue, &discard, 0);
            ism6_queue_drops++;
            (void)xQueueSend(ism6Queue, &ism6hg256_data, 0);
        }
    }

uint8_t SensorCollector::ism6FifoWatermarkWords(uint16_t rate_hz)
{
    // About 2 ms of samples per drain at any rate: 8 slots at 3,840 Hz, 16 at
    // 7,680 Hz, never fewer than 2. Three words (gyro, low-g, high-g) a slot.
    uint16_t slots = rate_hz / 480u;
    if (slots < 2u) slots = 2u;
    return (uint8_t)(slots * 3u);
}

TR_ISM6HG256Status SensorCollector::configureIsm6Fifo(uint16_t rate_hz)
{
    const TR_ISM6HG256Status st = ism6hg256.ConfigureFifo((float)rate_hz, ism6FifoWatermarkWords(rate_hz));
    // The FIFO was emptied, so no half slot and no clock history survive.
    ism6_fifo_dec_.reset();
    // Seed the clock with the rate this part actually runs at (its trim is a
    // few percent on some parts); the clock then only tracks what is left.
    ism6_clock_.reset(1000000.0f / ism6EffectiveRate(rate_hz));
    return st;
}

bool SensorCollector::drainIsm6Fifo()
{
    // The clock anchors the burst to this instant: the newest sample in the
    // FIFO was produced within one period before the level was read.
    const uint32_t t_read = time_us();
    uint16_t level = 0;
    bool overrun = false;
    if (ism6hg256.ReadFifoStatus(&level, &overrun) != TR_ISM6HG256_OK) return false;
    if (overrun) ism6_fifo_overruns_++;
    if (level == 0) return false;
    const uint16_t words = (level > ISM6_FIFO_MAX_WORDS) ? ISM6_FIFO_MAX_WORDS : level;
    if (ism6hg256.ReadFifoWords(ism6_fifo_buf_, words) != TR_ISM6HG256_OK) return false;
    ism6_fifo_bursts_++;
    if (words > ism6_fifo_max_words_) ism6_fifo_max_words_ = words;

    // Decode first: the clock needs the burst's sample count before it can
    // time the first one.
    uint32_t n = 0;
    constexpr uint32_t cap = sizeof(ism6_fifo_samples_) / sizeof(ism6_fifo_samples_[0]);
    ism6_fifo_dec_.feed(ism6_fifo_buf_, words, [&](const Ism6FifoSample &s) {
        if (n < cap) ism6_fifo_samples_[n++] = s;
    });
    // The clock wants the time of the newest sample decoded here. That is the
    // newest the chip produced only if nothing came after it: a slot the chip
    // was still writing (finished by the next burst) is one more period, and
    // a drain capped below the level (a stall at 7,680 Hz fills more than the
    // buffer in ~11 ms) leaves whole slots unread, a period each.
    const uint32_t later_slots = (uint32_t)(level - words) / 3u
                               + (ism6_fifo_dec_.hasPartialSlot() ? 1u : 0u);
    ism6_clock_.beginBurst(t_read - (uint32_t)((float)later_slots * ism6_clock_.period()), n);

    for (uint32_t i = 0; i < n; ++i)
    {
        const Ism6FifoSample &s = ism6_fifo_samples_[i];
        const TR_ISM6HG256_AxesRaw_t g  = {s.g[0],  s.g[1],  s.g[2]};
        const TR_ISM6HG256_AxesRaw_t lg = {s.lg[0], s.lg[1], s.lg[2]};
        const TR_ISM6HG256_AxesRaw_t hg = {s.hg[0], s.hg[1], s.hg[2]};
        publishIsm6Sample(g, lg, hg, ism6_clock_.next(), true);
    }
    return words < level;
}

void SensorCollector::getIsm6FifoStats(Ism6FifoStats &out) const
{
    out.bursts = ism6_fifo_bursts_;
    out.overruns = ism6_fifo_overruns_;
    out.incomplete_slots = ism6_fifo_dec_.incomplete_slots;
    out.counter_gaps = ism6_fifo_dec_.counter_gaps;
    out.resyncs = ism6_clock_.resyncs;
    out.max_words = ism6_fifo_max_words_;
    out.period_us = ism6_clock_.period();
}

bool SensorCollector::setIsm6Rate(uint16_t rate_hz)
{
    if (rate_hz == 0)
    {
        return false;
    }
    if (!ism6_rate_applied_)
    {
        // Pre-Begin(): just stage the value; Begin() programs the chip.
        ISM6HG256_UPDATE_RATE = rate_hz;
        ism6hg256_update_period = (uint32_t)(1000000 / ISM6HG256_UPDATE_RATE);
        return true;
    }
    // Live: the ISM6 uses spi_device_polling_transmit, and concurrent polling
    // transactions from two tasks corrupt the register RMW (#475 — reprogram
    // from the relay handler while pollIMUdata reads killed the channel).
    // Stage the change; pollIMUdata applies it between transactions and
    // updates the rate members on success.
    ism6_rate_pending_ = rate_hz;
    ESP_LOGI(SC_TAG, "ISM6HG256 logging rate %u Hz staged for poll-task apply", rate_hz);
    return true;
}
