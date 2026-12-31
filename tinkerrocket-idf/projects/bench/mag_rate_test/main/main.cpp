// mag_rate_test -- how fast the Tinker-Beetle's MMC5983MA really measures.
//
// Bench only, NOT for flight. Runs from RAM (README.md), so it replaces nothing.
//
// The flight logs hold about 105 magnetometer samples a second at a setting of
// 200 Hz. Two causes would look alike in a log:
//   1. the chip makes only 105 a second at that filter bandwidth, or
//   2. the chip makes more, and the flight image's status polls miss some: with no
//      interrupt line on this board it asks for "measurement done" only every few
//      milliseconds, and the datasheet says that bit clears itself when the next
//      measurement starts.
//
// So each setting is measured three ways:
//   WATCH  the done bit polled without a pause and never cleared: how long it stays up
//   FAST   polled without a pause, read and cleared: every sample the chip makes
//   FLIGHT polled as the flight image polls: what that catches of them
//
// Output, one record a line, for run_mag_rate_test.py:
//   MAGTEST,<version>,<number of settings>
//   CFG,<i>,<bandwidth>,<rate setting>,<auto set/reset>
//   WATCH,<i>,<rises>,<up median us>,<down median us>,<longest gap between polls us>
//   FAST,<i>,<n>,<us from first to last>,<longest gap between polls us>
//   D,<i>,<us>,<x>,<y>,<z>          each FAST sample, raw 18-bit counts
//   FLIGHT,<i>,<n>,<us from first to last>,<shortest us>,<longest us>
//   ERR,<i>,<what>
//   ROUND,<k>

#include <algorithm>
#include <cinttypes>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include <driver/gpio.h>
#include <driver/spi_master.h>
#include <driver/usb_serial_jtag.h>
#include <esp_private/gpio.h>
#include <esp_rom_gpio.h>
#include <esp_rom_sys.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <soc/gpio_sig_map.h>
#include <soc/io_mux_reg.h>

#include <TR_MMC5983MA.h>
#include <board_m2.h>

static constexpr int kVersion = 1;

struct Setting
{
    uint16_t bw;    // filter bandwidth
    uint16_t cm;    // continuous-mode rate setting
    bool auto_sr;   // automatic set/reset, on in the flight image
};

static constexpr Setting kSettings[] = {
    {200, 200, true},     // the flight image today
    {400, 200, true},     // the flight image before #1397
    {200, 200, false},    // does the automatic set/reset cost the rate?
    {400, 200, false},
    {100, 100, true},
    {200, 100, true},
    {800, 200, true},
    {400, 1000, true},    // the bandwidth's own ceiling
    {800, 1000, true},
    {800, 1000, false},
};
static constexpr int kSettingCount = sizeof kSettings / sizeof kSettings[0];

static constexpr int64_t kWatchUs  = 1000000;
static constexpr int64_t kFastUs   = 4000000;
static constexpr int64_t kFlightUs = 4000000;
static constexpr int kMaxSamples   = 3000;
static constexpr int kMaxEdges     = 1500;

// The flight image: the poll task wakes on the IMU's and the barometer's
// interrupts, about every 2 ms, and polls the magnetometer when half a nominal
// period has passed since the last poll (SensorCollector::pollIMUdata).
static constexpr uint32_t kFlightWakeMs = 2;

struct Sample
{
    uint32_t t_us, x, y, z;
};
static Sample s_samples[kMaxSamples];
static uint32_t s_up_us[kMaxEdges], s_down_us[kMaxEdges];

static void out(const char* fmt, ...) __attribute__((format(printf, 1, 2)));
static void out(const char* fmt, ...)
{
    char line[128];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(line, sizeof line, fmt, ap);
    va_end(ap);
    n = std::clamp(n, 0, (int)sizeof line - 1);
    for (int sent = 0; sent < n;)
    {
        const int w = usb_serial_jtag_write_bytes(line + sent, n - sent, pdMS_TO_TICKS(500));
        if (w <= 0) return;   // nobody is reading: drop the line, keep measuring
        sent += w;
    }
}

// The flight image's safePyroOutputInit(), step for step. gpio_reset_pin() must
// not be used on these: it turns the pull-up on first.
static void parkLow(int pin_number)
{
    const gpio_num_t pin = (gpio_num_t)pin_number;
    gpio_set_level(pin, 0);
    esp_rom_gpio_connect_out_signal(pin, SIG_GPIO_OUT_IDX, false, false);
    gpio_func_sel(pin, PIN_FUNC_GPIO);
    gpio_config_t c = {};
    c.pin_bit_mask = 1ULL << pin_number;
    c.mode = GPIO_MODE_OUTPUT;
    c.pull_up_en = GPIO_PULLUP_DISABLE;
    c.pull_down_en = GPIO_PULLDOWN_DISABLE;
    c.intr_type = GPIO_INTR_DISABLE;
    gpio_config(&c);
    gpio_set_level(pin, 0);
}

static void makeSafe()
{
    for (int pin : {board_pins::PYRO_ARM_PIN, board_pins::PYRO1_FIRE_PIN, board_pins::PYRO2_FIRE_PIN,
                    board_pins::PYRO3_FIRE_PIN, board_pins::PYRO4_FIRE_PIN})
        parkLow(pin);
    // The flight image's pwrHoldRelease(): low is high-Z through D9, so the
    // supply follows the out computer.
    const gpio_num_t hold = (gpio_num_t)board_pins::PWR_HOLD_PIN;
    gpio_set_direction(hold, GPIO_MODE_OUTPUT);
    gpio_set_level(hold, 0);
    gpio_hold_dis(hold);
}

static void selectHigh(int pin)
{
    gpio_set_direction((gpio_num_t)pin, GPIO_MODE_OUTPUT);
    gpio_set_level((gpio_num_t)pin, 1);
}

// SensorCollector::begin()'s order: reset, SET, RESET, automatic set/reset,
// bandwidth, rate, continuous mode, interrupt.
static bool configure(TR_MMC5983MA& mag, const Setting& s)
{
    if (!mag.begin()) return false;
    bool ok = mag.softReset();
    ok = mag.performSetOperation() && ok;
    vTaskDelay(pdMS_TO_TICKS(10));
    ok = mag.performResetOperation() && ok;
    vTaskDelay(pdMS_TO_TICKS(10));
    if (s.auto_sr) ok = mag.enableAutomaticSetReset() && ok;
    ok = mag.setFilterBandwidth(s.bw) && ok;
    ok = mag.setContinuousModeFrequency(s.cm) && ok;
    ok = mag.enableContinuousMode() && ok;
    ok = mag.enableInterrupt() && ok;
    vTaskDelay(pdMS_TO_TICKS(100));
    return ok;
}

static uint32_t median(uint32_t* v, int n)
{
    if (n <= 0) return 0;
    std::nth_element(v, v + n / 2, v + n);
    return v[n / 2];
}

static void watch(TR_MMC5983MA& mag, int i)
{
    int ups = 0, downs = 0, rises = 0;
    uint32_t worst_gap = 0;
    bool last = mag.isMeasurementDone();
    bool whole = false;   // the first stretch began before we looked
    const int64_t t0 = esp_timer_get_time();
    int64_t edge = t0, prev = t0;
    for (;;)
    {
        const bool done = mag.isMeasurementDone();
        const int64_t now = esp_timer_get_time();
        worst_gap = std::max(worst_gap, (uint32_t)(now - prev));
        prev = now;
        if (done != last)
        {
            const uint32_t len = (uint32_t)(now - edge);
            if (whole && last && ups < kMaxEdges) s_up_us[ups++] = len;
            if (whole && !last && downs < kMaxEdges) s_down_us[downs++] = len;
            if (done) rises++;
            whole = true;
            edge = now;
            last = done;
        }
        if (now - t0 >= kWatchUs) break;
        esp_rom_delay_us(20);
    }
    out("WATCH,%d,%d,%" PRIu32 ",%" PRIu32 ",%" PRIu32 "\n", i, rises, median(s_up_us, ups), median(s_down_us, downs),
        worst_gap);
}

static void fast(TR_MMC5983MA& mag, int i)
{
    int n = 0, bad = 0;
    uint32_t worst_gap = 0;
    mag.clearMeasDoneInterrupt(0x03);
    const int64_t t0 = esp_timer_get_time();
    int64_t prev = t0;
    while (n < kMaxSamples)
    {
        const bool done = mag.isMeasurementDone();
        const int64_t now = esp_timer_get_time();
        worst_gap = std::max(worst_gap, (uint32_t)(now - prev));
        prev = now;
        if (now - t0 >= kFastUs) break;
        if (!done)
        {
            esp_rom_delay_us(20);
            continue;
        }
        Sample& s = s_samples[n];
        s.t_us = (uint32_t)(now - t0);
        if (mag.readFieldsXYZ(&s.x, &s.y, &s.z)) n++;
        else bad++;
        mag.clearMeasDoneInterrupt(0x03);
    }
    out("FAST,%d,%d,%" PRIu32 ",%" PRIu32 "\n", i, n, n > 1 ? s_samples[n - 1].t_us - s_samples[0].t_us : 0, worst_gap);
    if (bad) out("ERR,%d,%d failed reads\n", i, bad);
    for (int k = 0; k < n; k++)
        out("D,%d,%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 "\n", i, s_samples[k].t_us, s_samples[k].x, s_samples[k].y,
            s_samples[k].z);
}

static void flight(TR_MMC5983MA& mag, int i, uint16_t cm)
{
    const uint32_t period_us = 500000U / cm;
    int n = 0;
    uint32_t shortest = UINT32_MAX, longest = 0;
    int64_t first = 0, last = 0;
    mag.clearMeasDoneInterrupt(0x03);
    const int64_t t0 = esp_timer_get_time();
    int64_t next_poll = t0;
    TickType_t wake = xTaskGetTickCount();
    for (;;)
    {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(kFlightWakeMs));
        const int64_t now = esp_timer_get_time();
        if (now - t0 >= kFlightUs) break;
        if (now < next_poll) continue;
        next_poll = now + period_us;
        if (!mag.isMeasurementDone()) continue;
        uint32_t x, y, z;
        if (!mag.readFieldsXYZ(&x, &y, &z)) continue;
        mag.clearMeasDoneInterrupt(0x03);
        if (n > 0)
        {
            shortest = std::min(shortest, (uint32_t)(now - last));
            longest = std::max(longest, (uint32_t)(now - last));
        }
        else first = now;
        last = now;
        n++;
    }
    out("FLIGHT,%d,%d,%" PRIu32 ",%" PRIu32 ",%" PRIu32 "\n", i, n, (uint32_t)(last - first), n > 1 ? shortest : 0, longest);
}

static void testTask(void*)
{
    for (int round = 1;; round++)
    {
        out("\nMAGTEST,%d,%d\n", kVersion, kSettingCount);
        for (int i = 0; i < kSettingCount; i++)
        {
            const Setting& s = kSettings[i];
            out("CFG,%d,%u,%u,%d\n", i, s.bw, s.cm, s.auto_sr ? 1 : 0);
            // A new driver object each time: it keeps what it wrote to the
            // control registers, and the reset below clears them in the chip only.
            TR_MMC5983MA mag(SPI2_HOST, board_pins::MMC5983MA_CS, 2000000);
            if (!configure(mag, s))
            {
                out("ERR,%d,no answer or a refused setting\n", i);
                continue;
            }
            watch(mag, i);
            fast(mag, i);
            flight(mag, i, s.cm);
        }
        out("ROUND,%d\n", round);
    }
}

extern "C" void app_main(void)
{
    makeSafe();

    // The other two parts on the bus stay deselected throughout.
    selectHigh(board_pins::MMC5983MA_CS);
    selectHigh(board_pins::BMP585_CS);
    selectHigh(board_pins::ISM6HG256_CS);

    usb_serial_jtag_driver_config_t usb = {};
    usb.rx_buffer_size = 256;
    usb.tx_buffer_size = 8192;
    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&usb));

    spi_bus_config_t bus = {};
    bus.miso_io_num = board_pins::SPI_SDO;   // named from the sensor's side
    bus.mosi_io_num = board_pins::SPI_SDI;
    bus.sclk_io_num = board_pins::SPI_SCK;
    bus.quadwp_io_num = -1;
    bus.quadhd_io_num = -1;
    bus.max_transfer_sz = 64;
    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO));
    makeSafe();   // again after the bus takes its pins, as setup_fc() does

    // Alone on core 1, so nothing interrupts the polling.
    xTaskCreatePinnedToCore(testTask, "mag_test", 6144, nullptr, 10, nullptr, 1);
}
