#include "TR_LoRa_Comms.h"
#include "LoRaDio1Policy.h"   // #1155 item 7: who a DIO1 edge belongs to
#include "LoraLowDataRate.h"   // the settings that use the low data rate mode
#include <esp_log.h>
#include <esp_timer.h>
#include <esp_private/spi_common_internal.h>   // spi_bus_get_attr()
#include <cmath>

static const char* TAG = "LORA";

// spi_bus_get_attr() is NULL until spi_bus_initialize() succeeds on the host,
// and again after spi_bus_free(): the same test that refuses a second
// spi_bus_initialize(), asked without its error log.
bool EspHal::spiHostInitialized(spi_host_device_t host)
{
    return spi_bus_get_attr(host) != nullptr;
}

// SPI-bus / RadioLib stall instrumentation (#90 follow-up).  Bench logs
// showed every-15 s, ~745 ms blocking on Core 1 with all six rocket sensor
// streams freezing together — the resume sync points to a single Core-1
// blocker.  reconfigure() is the prime suspect (its TX-wait loop has a 2 s
// deadline; individual SPI calls can stack behind a slow NAND op via the
// shared bus mutex).  Anything inside this file that takes longer than
// LORA_STALL_THRESHOLD_US is logged with its step name so the next bench
// run names the offending op.
static constexpr int64_t LORA_STALL_THRESHOLD_US = 50'000;  // 50 ms

#define LORA_STALL_INSTR(name, expr) do {                                      \
    const int64_t _stall_t0_ = esp_timer_get_time();                           \
    expr;                                                                      \
    const int64_t _stall_dt_ = esp_timer_get_time() - _stall_t0_;              \
    if (_stall_dt_ > LORA_STALL_THRESHOLD_US) {                                \
        ESP_LOGW(TAG, "STALL: %s took %lld us", (name), (long long)_stall_dt_); \
    }                                                                          \
} while (0)

TR_LoRa_Comms* TR_LoRa_Comms::instance_ = nullptr;

TR_LoRa_Comms::TR_LoRa_Comms()
{
}

bool TR_LoRa_Comms::begin(const Config& cfg, bool debug)
{
    debug_ = debug;
    enabled_ = cfg.enabled;
    stats_ = {};
    stats_.enabled = enabled_;

    if (!enabled_)
    {
        return true;
    }

    // #1133: begin() is a documented RECOVERY path — the radio_board modem
    // retries a full begin() on every SET_CONFIG, and the host re-pushes every
    // 2 s for as long as the modem answers radio_enabled=0. That loop is
    // routine on a board whose LLCC68 is not coming up, and this function used
    // to `new` three objects on every pass and free none of them.
    //
    // Two costs, both fatal given time: roughly a few hundred bytes per pass
    // at ~30 passes/minute against ~250-300 KB of internal heap (no PSRAM on
    // the S3) — and IDF builds with exceptions off, so `operator new` aborts
    // rather than returning null, which panics and reboots the daughterboard
    // on a fixed period. Worse, a radio_->begin() that gets past findChip and
    // then fails never has term() called on it, so that attempt's
    // spi_bus_add_device() handle stays registered; the bus lock has
    // DEV_NUM_MAX = 6 slots, after which spi_bus_add_device returns
    // ESP_ERR_NOT_SUPPORTED, EspHal leaves spiDevice NULL and every SPI
    // transfer silently becomes a no-op — unrecoverable for the boot.
    //
    // So release the previous set first. Order matters: drop the ISR before
    // the object it points into goes away, then term() the Module (which is
    // what calls EspHal::term() -> spi_bus_remove_device) while hal_ is still
    // alive, then delete innermost-first.
    if (radio_ != nullptr)
    {
        radio_->clearDio1Action();
        delete radio_;
        radio_ = nullptr;
    }
    if (module_ != nullptr)
    {
        module_->term();
        delete module_;
        module_ = nullptr;
    }
    if (hal_ != nullptr)
    {
        delete hal_;
        hal_ = nullptr;
    }

    hal_ = new EspHal(cfg.spi_sck, cfg.spi_miso, cfg.spi_mosi, cfg.spi_host);
    module_ = new Module(hal_, cfg.cs_pin, cfg.dio1_pin, cfg.rst_pin, cfg.busy_pin);
    radio_ = new LLCC68(module_);
    if (hal_ == nullptr || module_ == nullptr || radio_ == nullptr)
    {
        enabled_ = false;
        stats_.enabled = false;
        return false;
    }

    dio1_pin_ = cfg.dio1_pin;
    hal_->pinMode(cfg.busy_pin, ESPHAL_INPUT);
    hal_->pinMode(cfg.dio1_pin, ESPHAL_INPUT);
    hal_->pinMode(cfg.rst_pin, ESPHAL_OUTPUT);
    hal_->digitalWrite(cfg.rst_pin, ESPHAL_LOW);
    hal_->delay(50);
    hal_->digitalWrite(cfg.rst_pin, ESPHAL_HIGH);
    hal_->delay(50);

    (void)radio_->setDio2AsRfSwitch(true);
    if (cfg.rxen_pin >= 0)
    {
        // MCU-driven RX-enable half of the RF switch (TX half is DIO2,
        // radio-driven). RadioLib toggles it on every mode transition.
        module_->setRfSwitchPins(static_cast<uint32_t>(cfg.rxen_pin),
                                 RADIOLIB_NC);
    }

    int16_t st = radio_->begin();
    stats_.last_error = st;
    if (st != RADIOLIB_ERR_NONE)
    {
        if (debug_)
        {
            ESP_LOGE(TAG, "LoRa begin failed: %d", st);
        }
        enabled_ = false;
        stats_.enabled = false;
        return false;
    }

    // A chip fresh out of reset: no band is known yet, so the first hop
    // calibrates (LoRaImageCalPolicy.h).
    image_cal_band_ = lora_image_cal::Band::None;
    st = setFrequencyRadioLib(cfg.freq_mhz);
    if (st != RADIOLIB_ERR_NONE)
    {
        stats_.last_error = st;
        if (debug_)
        {
            ESP_LOGE(TAG, "LoRa setFrequency failed: %d", st);
        }
        enabled_ = false;
        stats_.enabled = false;
        return false;
    }

    // #1146 item 1: these return codes used to be discarded, and the REQUESTED
    // values were then latched as last-known-good and begin() returned true —
    // so the driver, the modem STATUS frame and currentSpreadingFactor() could
    // all report a modulation that was never on the air. reconfigure() checks
    // exactly these calls and rolls back; begin() is the same sequence with
    // the checks removed. LLCC68 rejects any SF outside the current
    // bandwidth's window (5..9 at BW125, 5..10 at BW250, 5..11 at BW500) and
    // rejects EVERY SF if the bandwidth is not one of 125/250/500 — and the
    // header already names SF10/BW125 as an illegal pair, so this is a
    // combination the callers can and do request.
    //
    // Bandwidth and spreading factor are FATAL here, the same as setFrequency
    // above: a peer cannot demodulate at the wrong SF or BW at all, so a radio
    // that did not take them is not a degraded link, it is no link. The rest
    // are recorded and logged but not fatal — coding rate and CRC ride in the
    // explicit header, and preamble/power/gain degrade the margin rather than
    // preventing reception. Every cfg_* below is latched only from a call that
    // actually succeeded.
    //
    // LLCC68 validates SF against the current BW, so set BW first
    st = radio_->setBandwidth(cfg.bandwidth_khz);
    if (st != RADIOLIB_ERR_NONE)
    {
        stats_.last_error = st;
        ESP_LOGE(TAG, "LoRa begin setBandwidth(%.0f) failed: %d — no usable link",
                 (double)cfg.bandwidth_khz, st);
        enabled_ = false;
        stats_.enabled = false;
        return false;
    }
    cfg_bw_khz_ = cfg.bandwidth_khz;

    st = setSpreadingFactorRadioLib(cfg.spreading_factor, cfg.bandwidth_khz);
    if (st != RADIOLIB_ERR_NONE)
    {
        stats_.last_error = st;
        ESP_LOGE(TAG, "LoRa begin setSpreadingFactor(%u) failed at BW%.0f: %d — "
                      "no usable link",
                 (unsigned)cfg.spreading_factor, (double)cfg.bandwidth_khz, st);
        enabled_ = false;
        stats_.enabled = false;
        return false;
    }
    cfg_sf_ = cfg.spreading_factor;

    st = radio_->setCodingRate(cfg.coding_rate);
    if (st != RADIOLIB_ERR_NONE)
    {
        stats_.last_error = st;
        ESP_LOGE(TAG, "LoRa begin setCodingRate(%u) failed: %d — leaving the "
                      "previous coding rate reported",
                 (unsigned)cfg.coding_rate, st);
    }
    else
    {
        cfg_cr_ = cfg.coding_rate;
    }
    // #1155 item 8: symmetric with applyFrameParams(). The public case used to
    // fall through and keep the PRIVATE default SX126x::begin() installs, so
    // "syncword_private = false" in the config was silently ignored — on one
    // of the three layers the docs say keep two users at the same field apart.
    {
        const int16_t sw_st = radio_->setSyncWord(cfg.syncword_private
                                                      ? RADIOLIB_SX126X_SYNC_WORD_PRIVATE
                                                      : RADIOLIB_SX126X_SYNC_WORD_PUBLIC);
        if (sw_st != RADIOLIB_ERR_NONE)
        {
            stats_.last_error = sw_st;   // #1146 item 1: was logged, not recorded
            ESP_LOGE(TAG, "begin setSyncWord failed: %d", sw_st);
        }
    }
    if ((st = radio_->setPreambleLength(cfg.preamble_len)) != RADIOLIB_ERR_NONE)
    {
        stats_.last_error = st;
        ESP_LOGE(TAG, "LoRa begin setPreambleLength(%u) failed: %d",
                 (unsigned)cfg.preamble_len, st);
    }
    // RadioLib's begin() has just limited the transmitter to 60 mA, half of what
    // 22 dBm takes, and its setOutputPower() writes back whatever limit it finds,
    // over the 140 mA the chip picks when it is given a PA size.  So the limit
    // set here, before the first setOutputPower(), is the one in force from now
    // on.  This is the only place that runs RadioLib's begin(), so a restart of
    // the radio sets it again.  Host-tested in test_lora_tx_current_limit.cpp.
    if ((st = radio_->setCurrentLimit(PA_CURRENT_LIMIT_MA)) != RADIOLIB_ERR_NONE)
    {
        stats_.last_error = st;
        ESP_LOGE(TAG, "LoRa begin setCurrentLimit(%.0f mA) failed: %d — high "
                      "powers will fall short",
                 (double)PA_CURRENT_LIMIT_MA, st);
    }
    if ((st = radio_->setOutputPower(cfg.tx_power_dbm)) != RADIOLIB_ERR_NONE)
    {
        stats_.last_error = st;
        ESP_LOGE(TAG, "LoRa begin setOutputPower(%d dBm) failed: %d — leaving "
                      "the previous power reported",
                 (int)cfg.tx_power_dbm, st);
    }
    else
    {
        cfg_tx_power_ = cfg.tx_power_dbm;
    }
    if ((st = radio_->setRxBoostedGainMode(cfg.rx_boosted_gain)) != RADIOLIB_ERR_NONE)
    {
        stats_.last_error = st;
        ESP_LOGE(TAG, "LoRa begin setRxBoostedGainMode(%d) failed: %d",
                 (int)cfg.rx_boosted_gain, st);
    }
    if ((st = radio_->setCRC(cfg.crc_on)) != RADIOLIB_ERR_NONE)
    {
        stats_.last_error = st;
        ESP_LOGE(TAG, "LoRa begin setCRC(%d) failed: %d", (int)cfg.crc_on, st);
    }

    // Last-known-good for rollback on reconfigure failure. #1146 item 1: the
    // modulation fields above are latched next to the call that set them, so
    // only frequency is left — and it returned early on failure.
    cfg_freq_mhz_ = cfg.freq_mhz;

    instance_ = this;
    radio_->setDio1Action(TR_LoRa_Comms::onDio1ISR);

    if (debug_)
    {
        // The limit as read back from the chip: a register write that did not
        // take returns no error.
        ESP_LOGI(TAG, "LoRa radio initialized: %d dBm, transmit current limit %.1f mA",
                 (int)cfg_tx_power_, (double)radio_->getCurrentLimit());
    }
    return true;
}

void TR_LoRa_Comms::service()
{
    if (!enabled_ || radio_ == nullptr)
    {
        return;
    }
    // #1155 item 7: a scan owns the radio end to end. send() and startScan()
    // already refuse each other, so tx_done_ cannot legitimately fire here;
    // this keeps a stray edge from running finishTransmit() under a dwell.
    if (isScanActive())
    {
        return;
    }
    if (!tx_done_)
    {
        return;
    }

    tx_done_ = false;
    int16_t st;
    LORA_STALL_INSTR("service finishTransmit", st = radio_->finishTransmit());
    stats_.last_error = st;
    if (st == RADIOLIB_ERR_NONE)
    {
        stats_.tx_ok++;
    }
    else
    {
        stats_.tx_fail++;
        if (debug_)
        {
            ESP_LOGE(TAG, "LoRa finishTransmit failed: %d", st);
        }
    }
    tx_ongoing_ = false;
    tx_started_ms_ = 0;  // watchdog clear (#105)
    stats_.transmitting = false;

    // Return to RX mode so uplink commands can be received between sends
    startReceive();
}

bool TR_LoRa_Comms::send(const uint8_t* payload, size_t len)
{
    if (!enabled_ || radio_ == nullptr || payload == nullptr || len == 0)
    {
        return false;
    }
    if (tx_ongoing_)
    {
        return false;
    }
    // A scan owns the radio's tuning; transmitting now would go out on whatever
    // channel it is dwelling on and corrupt the pass. Refuse, mirroring
    // hopToFrequencyMHz's can't-retune-mid-scan guard (#379). Callers should
    // gate on their own scan tracking too (see serviceUplink) — this is the
    // driver-level backstop.
    if (isScanActive())
    {
        return false;
    }

    // Listen before talk (a region that requires it): the backstop for a
    // caller that did not ask canSend().  Not a radio fault: nothing went out.
    if (!lbtClear())
    {
        return false;
    }

    // Switch out of RX mode if active
    rx_mode_ = false;
    rx_done_ = false;

    int16_t st;
    LORA_STALL_INSTR("send startTransmit", st = radio_->startTransmit(payload, len));
    stats_.last_error = st;
    if (st != RADIOLIB_ERR_NONE)
    {
        stats_.tx_fail++;
        if (debug_)
        {
            ESP_LOGE(TAG, "LoRa startTransmit failed: %d", st);
        }
        return false;
    }

    tx_ongoing_ = true;
    tx_started_ms_ = millis();  // watchdog stamp (#105)
    stats_.transmitting = true;
    stats_.tx_started++;
    return true;
}

bool TR_LoRa_Comms::canSend() const
{
    return enabled_ && !tx_ongoing_ && !isScanActive()  // #379: not mid-scan
        && lbtClear();
}

void TR_LoRa_Comms::setListenBeforeTalk(int8_t threshold_dbm, uint8_t sense_ms)
{
    lbt_threshold_dbm_ = threshold_dbm;
    lbt_sense_ms_      = sense_ms;
}

// Listen before talk: clear when off; when on, only with the receiver up on
// this channel for sense_ms and the instantaneous RSSI below the threshold.
// The receiver restarts after every transmit and retune, so the sense time
// runs from then.  getRSSI(false) reads the SX126x's instantaneous RSSI
// (GetRssiInst), valid only in RX.
bool TR_LoRa_Comms::lbtClear() const
{
    if (lbt_threshold_dbm_ == 0) return true;
    if (!enabled_ || radio_ == nullptr || !rx_mode_) return false;
    if ((uint32_t)(millis() - rx_since_ms_) < (uint32_t)lbt_sense_ms_) return false;
    const float rssi = radio_->getRSSI(false);
    if (rssi < (float)lbt_threshold_dbm_) return true;
    lbt_busy_++;
    return false;
}

void TR_LoRa_Comms::getStats(Stats& out) const
{
    out = stats_;
    out.rx_mode = rx_mode_;
    out.isr_count = isr_count_;
}

// ============================================================================
// RX support
// ============================================================================

bool TR_LoRa_Comms::startReceive()
{
    if (!enabled_ || radio_ == nullptr)
    {
        return false;
    }

    rx_mode_ = true;
    rx_since_ms_ = millis();   // listen before talk counts its sense time from here
    rx_done_ = false;
    tx_ongoing_ = false;
    tx_started_ms_ = 0;  // watchdog clear (#105)

    int16_t st;
    LORA_STALL_INSTR("startReceive radio_->startReceive", st = radio_->startReceive());
    stats_.last_error = st;
    if (st != RADIOLIB_ERR_NONE)
    {
        if (debug_)
        {
            ESP_LOGE(TAG, "LoRa startReceive failed: %d", st);
        }
        rx_mode_ = false;
        return false;
    }

    return true;
}

bool TR_LoRa_Comms::readPacket(uint8_t* buf, size_t maxLen, size_t& len)
{
    len = 0;
    if (!enabled_ || radio_ == nullptr || !rx_done_)
    {
        return false;
    }

    // #520: rx_done_ is only a HINT. It has two racing writers — the DIO1 ISR
    // (edge-triggered, fires once per packet) and pollDio1() (the missed-interrupt
    // fallback, which latches on the DIO1 *level*). The radio holds DIO1 asserted
    // until readData() below clears the RxDone IRQ, several SPI transactions after
    // we clear rx_done_ — so there is a window where rx_done_ is false while DIO1
    // is still high, and a level-based latch landing in it re-arms the flag for a
    // packet we ALREADY consumed. The next call would then re-read the SX126x
    // buffer, which still holds that packet, and hand back a byte-identical
    // duplicate (bench: same seq, same RSSI/SNR to 0.1 dB, ~9 ms later).
    //
    // So ask the radio, not the flag. DIO1 is masked to RxDone only, so a set
    // RX_DONE bit means a genuinely new packet is waiting.
    if (!(radio_->getIrqFlags() & RADIOLIB_SX126X_IRQ_RX_DONE))
    {
        portDISABLE_INTERRUPTS();
        rx_done_ = false;
        portENABLE_INTERRUPTS();
        stats_.rx_spurious++;
        return false;
    }

    // Clear the flag atomically w.r.t. the DIO1 ISR so we never lose
    // an rx_done_ that fires between the check above and this assignment.
    // The RxDone stamp is taken in the same window, so it is this packet's.
    portDISABLE_INTERRUPTS();
    rx_done_ = false;
    const uint32_t rx_done_ms = rx_done_ms_;
    portENABLE_INTERRUPTS();

    // Get the length of the received packet
    const size_t pkt_len = radio_->getPacketLength();
    if (pkt_len == 0 || pkt_len > maxLen)
    {
        // #288: count the drop so a stuck/garbage length field is visible in
        // [STATS] instead of vanishing silently.  Implausible in practice
        // (maxLen 256 vs ~62 B real packets), so a nonzero count is a signal.
        stats_.rx_len_drop++;
        if (debug_)
        {
            ESP_LOGW(TAG, "LoRa RX bad length %u (max %u), dropped",
                     (unsigned)pkt_len, (unsigned)maxLen);
        }
        // Restart RX for next packet
        (void)radio_->startReceive();
        return false;
    }

    // Read the packet data
    int16_t st;
    LORA_STALL_INSTR("readPacket readData", st = radio_->readData(buf, pkt_len));
    stats_.last_error = st;

    if (st == RADIOLIB_ERR_NONE)
    {
        len = pkt_len;
        last_rx_done_ms_ = rx_done_ms;
        stats_.rx_count++;
        stats_.last_rssi = radio_->getRSSI();
        stats_.last_snr = radio_->getSNR();
    }
    else if (st == RADIOLIB_ERR_CRC_MISMATCH)
    {
        stats_.rx_crc_fail++;
        if (debug_)
        {
            ESP_LOGW(TAG, "LoRa RX CRC mismatch");
        }
    }
    else
    {
        if (debug_)
        {
            ESP_LOGE(TAG, "LoRa readData failed: %d", st);
        }
    }

    // Restart RX for the next packet
    (void)radio_->startReceive();

    return (st == RADIOLIB_ERR_NONE && len > 0);
}

bool TR_LoRa_Comms::rxWaiting() const
{
    if (!enabled_) return false;
    return rx_done_ || (dio1_pin_ >= 0 && gpio_get_level((gpio_num_t)dio1_pin_) == 1);
}

// ============================================================================
// DIO1 polling fallback (call from main loop if interrupt doesn't fire)
// ============================================================================

void TR_LoRa_Comms::pollDio1()
{
    if (!enabled_ || dio1_pin_ < 0)
    {
        return;
    }

    // Read and set flags with interrupts disabled so we don't race with
    // the DIO1 ISR (which sets the same flags).
    portDISABLE_INTERRUPTS();
    if (rx_done_ || tx_done_)
    {
        portENABLE_INTERRUPTS();
        return;
    }
    // Check DIO1 pin state directly
    if (gpio_get_level((gpio_num_t)dio1_pin_) == 1)
    {
        // #1155 item 7: classify from the transmit state, not rx_mode_ — a
        // packet decoded on a scan dwell (rx_mode_ false, nothing in flight)
        // used to be booked as a transmit completion. The pin stays high for
        // the rest of an unowned dwell, so only count an edge we assign.
        const lora_dio1::Owner owner = lora_dio1::classify(tx_ongoing_, rx_mode_);
        if (owner != lora_dio1::Owner::None)
        {
            isr_count_ = isr_count_ + 1;  // volatile: '++' deprecated in C++20 (-Wvolatile)
        }
        if (owner == lora_dio1::Owner::Tx)
        {
            tx_done_ = true;
        }
        else if (owner == lora_dio1::Owner::Rx)
        {
            // The ISR was missed (it returns early above when it was not):
            // the poll's time is the best stamp left — late, never early.
            rx_done_ms_ = millis();
            rx_done_ = true;
        }
    }
    portENABLE_INTERRUPTS();
}

// ============================================================================
// TX watchdog (#105 follow-up)
// ============================================================================
// Force-clears tx_ongoing_ when it has been stuck for longer than any
// plausible TX could take.  Without this, a missed DIO1 IRQ + a
// misclassified pollDio1 (rx_mode_ momentarily true at the polling
// instant during a hopToFrequencyMHz retune) leaves tx_ongoing_=true
// forever — wedging hopToFrequencyMHz, reconfigure, send, and ultimately
// the entire LoRa link until reboot.  Field-confirmed failure mode in
// the #105 hop testing.
//
// The watchdog is deliberately generous (TX_WATCHDOG_MS = 3 s) to
// accommodate worst-case ToA at SF12 BW125 (~2.5 s for a 60-byte frame).
// A real TX always completes well inside this window; if we hit it,
// something is genuinely wrong and the recovery is to put the radio
// back into a known RX state.
void TR_LoRa_Comms::serviceTxWatchdog()
{
    if (!enabled_ || radio_ == nullptr) return;
    if (!tx_ongoing_)                   return;
    if (tx_started_ms_ == 0)            return;  // not yet stamped
    const uint32_t elapsed = millis() - tx_started_ms_;
    if (elapsed < TX_WATCHDOG_MS)       return;

    ESP_LOGW(TAG, "TX watchdog: tx_ongoing_ stuck %u ms — force-clearing "
                  "(tx_done=%d rx_mode=%d isr_count=%lu last_err=%d)",
             (unsigned)elapsed,
             (int)tx_done_, (int)rx_mode_,
             (unsigned long)isr_count_,
             (int)stats_.last_error);
    stats_.tx_watchdog_fires++;

    // Clear the stuck flags so the rest of the system unwedges.
    portDISABLE_INTERRUPTS();
    tx_ongoing_   = false;
    tx_done_      = false;
    tx_started_ms_ = 0;
    portENABLE_INTERRUPTS();
    stats_.transmitting = false;

    // Best-effort radio recovery: standby, then re-enter RX so the radio
    // and the driver agree on state.  We don't propagate errors — if
    // these calls fail, the radio is even more wedged and the next
    // bigger hammer (reconfigure on a recovery cycle) will handle it.
    (void)radio_->standby();
    if (radio_->startReceive() == RADIOLIB_ERR_NONE)
    {
        rx_mode_ = true;
        rx_since_ms_ = millis();
        rx_done_ = false;
    }
    else
    {
        rx_mode_ = false;
    }
}

// ============================================================================
// Runtime reconfiguration
// ============================================================================

// The spreading factor, and the low data rate mode that goes with it at this
// bandwidth. RadioLib would switch the mode by the chip maker's rule alone, which
// never applies on an LLCC68; loraLowDataRate() is ours, and the airtime is
// counted by it too. Set the bandwidth first (lora_modulation_policy.h). A radio
// with the wrong mode hears frames and decodes none, so a refusal counts like a
// refused spreading factor.
int16_t TR_LoRa_Comms::setSpreadingFactorRadioLib(uint8_t sf, float bw_khz)
{
    const int16_t st = radio_->setSpreadingFactor(sf);
    if (st != RADIOLIB_ERR_NONE) return st;
    return radio_->forceLDRO(loraLowDataRate(sf, bw_khz));
}

// Every retune but the hop: RadioLib's setFrequency(), which recalibrates the
// image on a jump of 20 MHz or more.  The band hopToFrequencyMHz() knows the
// chip to be calibrated for survives it only while the radio stays inside
// that band (LoRaImageCalPolicy.h); a failed call may have calibrated and
// then not tuned, so it leaves nothing known.
int16_t TR_LoRa_Comms::setFrequencyRadioLib(float freq_mhz)
{
    const int16_t st = radio_->setFrequency(freq_mhz);
    image_cal_band_ = (st == RADIOLIB_ERR_NONE)
        ? lora_image_cal::afterRadioLibRetune(image_cal_band_, freq_mhz)
        : lora_image_cal::Band::None;
    return st;
}

// #1128: a rollback step that fails is the worst case in this whole function —
// the chip is then at neither the requested config nor the previous one, while
// cfg_* reports the previous one. It cannot be repaired from here (that is what
// the rollback WAS), so the least it can do is stop being invisible.
void TR_LoRa_Comms::rollbackStep(const char* what, int16_t st)
{
    if (st == RADIOLIB_ERR_NONE) return;
    stats_.last_error = st;
    ESP_LOGE(TAG, "LoRa reconfigure ROLLBACK %s failed: %d — the radio is now at "
                  "neither configuration and cfg_* no longer describes it; "
                  "re-begin() or reboot to resynchronise", what, st);
}

bool TR_LoRa_Comms::reconfigure(float freq_mhz, uint8_t sf, float bw_khz, uint8_t cr, int8_t tx_power,
                                bool wait_for_tx)
{
    if (!enabled_ || radio_ == nullptr)
    {
        return false;
    }

    // Whole-call timing — gives an easy upper-bound number for the bench
    // logs even before any per-step warning fires.
    const int64_t _reconf_t0 = esp_timer_get_time();

    // A retune mid-TX corrupts the in-flight packet, so an ongoing TX must
    // finish first.  Two modes (#398):
    //   wait_for_tx=true  — block up to 2 s.  For user-initiated config paths
    //                       that won't retry (without this, reconfigure
    //                       silently failed ~18% of the time mid-transmit and
    //                       NVS never got updated).
    //   wait_for_tx=false — return busy immediately.  For main-loop service
    //                       paths (rendezvous): a packet's airtime is
    //                       100-200 ms at SF8/BW250 and the spin-wait stalled
    //                       loop_oc for all of it; the caller retries next
    //                       iteration instead.
    if (tx_ongoing_ && !wait_for_tx)
    {
        return false;  // busy — caller retries
    }
    if (tx_ongoing_)
    {
        const int64_t _wait_t0 = esp_timer_get_time();
        const uint32_t deadline = millis() + 2000;
        while (tx_ongoing_ && millis() < deadline)
        {
            pollDio1();
            if (tx_done_) { service(); }
            vTaskDelay(1);
        }
        const int64_t _wait_dt = esp_timer_get_time() - _wait_t0;
        if (_wait_dt > LORA_STALL_THRESHOLD_US) {
            ESP_LOGW(TAG, "STALL: reconfigure wait-for-TX took %lld us "
                          "(hit_deadline=%d)",
                     (long long)_wait_dt, tx_ongoing_ ? 1 : 0);
        }
        if (tx_ongoing_) { return false; }  // TX stuck -- give up
    }

    // Exit RX mode. #1146 item 2: remember whether we were in it, because
    // every failure path below has to put the radio back — hopToFrequencyMHz
    // already does exactly this and says why. Without it a rejected parameter
    // left the chip in standby with rx_mode_ false, and the OC's own recovery
    // could not see it: serviceLoRaUplink syncs the flag one-directionally
    // (`if (isInRxMode()) lora_in_rx_mode = true;`), so a stale true is never
    // cleared and `if (!lora_in_rx_mode) startReceive();` never runs.
    const bool was_rx = rx_mode_;
    rx_mode_ = false;
    rx_done_ = false;

    // Save old config for rollback on partial failure. setOutputPower is the
    // final step, so there's no successful step after it to unwind — its
    // failure leaves the prior power setting untouched and nothing to restore
    // (hence no old_pwr saved here).
    const float   old_bw   = cfg_bw_khz_;
    const uint8_t old_sf   = cfg_sf_;
    const float   old_freq = cfg_freq_mhz_;
    const uint8_t old_cr   = cfg_cr_;
    int steps_done = 0;

    // LLCC68 validates SF against the current BW, so set BW first
    int16_t st;
    LORA_STALL_INSTR("reconfigure setBandwidth", st = radio_->setBandwidth(bw_khz));
    if (st != RADIOLIB_ERR_NONE)
    {
        stats_.last_error = st;
        if (debug_) ESP_LOGE(TAG, "LoRa reconfigure setBW failed: %d", st);
        if (was_rx) (void)startReceive();   // #1146 item 2
        return false;  // Nothing changed, no rollback needed
    }
    steps_done = 1;

    LORA_STALL_INSTR("reconfigure setSpreadingFactor", st = setSpreadingFactorRadioLib(sf, bw_khz));
    if (st != RADIOLIB_ERR_NONE)
    {
        stats_.last_error = st;
        if (debug_) ESP_LOGE(TAG, "LoRa reconfigure setSF failed: %d", st);
        goto rollback;
    }
    steps_done = 2;

    LORA_STALL_INSTR("reconfigure setFrequency", st = setFrequencyRadioLib(freq_mhz));
    if (st != RADIOLIB_ERR_NONE)
    {
        stats_.last_error = st;
        if (debug_) ESP_LOGE(TAG, "LoRa reconfigure setFreq failed: %d", st);
        goto rollback;
    }
    steps_done = 3;

    LORA_STALL_INSTR("reconfigure setCodingRate", st = radio_->setCodingRate(cr));
    if (st != RADIOLIB_ERR_NONE)
    {
        stats_.last_error = st;
        if (debug_) ESP_LOGE(TAG, "LoRa reconfigure setCR failed: %d", st);
        goto rollback;
    }
    steps_done = 4;

    LORA_STALL_INSTR("reconfigure setOutputPower", st = radio_->setOutputPower(tx_power));
    if (st != RADIOLIB_ERR_NONE)
    {
        stats_.last_error = st;
        if (debug_) ESP_LOGE(TAG, "LoRa reconfigure setPower failed: %d", st);
        goto rollback;
    }

    // Success -- update last-known-good config
    cfg_freq_mhz_ = freq_mhz;
    cfg_sf_        = sf;
    cfg_bw_khz_    = bw_khz;
    cfg_cr_        = cr;
    cfg_tx_power_  = tx_power;

    if (debug_)
    {
        ESP_LOGI(TAG, "LoRa reconfigured: %.1f MHz SF%u BW%.0f CR%u %d dBm",
                      (double)freq_mhz, (unsigned)sf, (double)bw_khz, (unsigned)cr, (int)tx_power);
    }

    {
        const int64_t _reconf_dt = esp_timer_get_time() - _reconf_t0;
        if (_reconf_dt > LORA_STALL_THRESHOLD_US) {
            ESP_LOGW(TAG, "STALL: reconfigure(total) took %lld us "
                          "(target %.2f MHz SF%u BW%.0f)",
                     (long long)_reconf_dt,
                     (double)freq_mhz, (unsigned)sf, (double)bw_khz);
        }
    }
    return true;

rollback:
    // Best-effort restore of the previous configuration.
    //
    // #1128: NOT in strict reverse order. The forward path sets BW before SF
    // precisely because LLCC68 validates SF against the CURRENT bandwidth, and
    // that constraint does not reverse — undoing SF first evaluates old_sf
    // against the NEW bandwidth. For a hop from BW250/SF10 to BW125, SF10 is
    // outside BW125's 5..9 window, so the restore was rejected, the (void)
    // cast swallowed it, and the chip was left at the NEW spreading factor
    // with the OLD bandwidth while cfg_sf_/cfg_bw_khz_ — and therefore
    // currentSpreadingFactor(), the OC's lora_sf and every LORA_UPLINK_MSG
    // record — still reported the old pair. The downlink is dead from that
    // moment and only a reboot restores it.
    //
    // Restoring BW first makes each step legal against the state it actually
    // runs in: (old_bw, new_sf) is an intermediate the chip accepts because
    // setBandwidth does not validate SF, and old_sf is by construction legal
    // against old_bw — it was the live pair on entry.
    //
    // The spreading factor goes back even when the step that failed was its own:
    // the chip may have taken it and refused the low data rate mode after it.
    if (debug_) ESP_LOGW(TAG, "LoRa reconfigure rolling back %d steps", steps_done);
    if (steps_done >= 4) rollbackStep("setCodingRate", radio_->setCodingRate(old_cr));
    if (steps_done >= 3) rollbackStep("setFrequency", setFrequencyRadioLib(old_freq));
    if (steps_done >= 1) rollbackStep("setBandwidth", radio_->setBandwidth(old_bw));
    if (steps_done >= 1) rollbackStep("setSpreadingFactor", setSpreadingFactorRadioLib(old_sf, old_bw));
    if (was_rx) (void)startReceive();   // #1146 item 2
    return false;
}

// ============================================================================
// Frame-format parameters (preamble/CRC/gain/syncword) — runtime application
// ============================================================================

bool TR_LoRa_Comms::applyFrameParams(uint16_t preamble_len, bool crc_on,
                                     bool rx_boosted_gain,
                                     bool syncword_private)
{
    if (!enabled_ || radio_ == nullptr)
    {
        return false;
    }
    if (tx_ongoing_ || isScanActive())
    {
        // Same no-retune-mid-TX rule as reconfigure(); the caller retries
        // when idle. No wait mode — the one caller (the UART modem's
        // SET_CONFIG path, #409) runs right after a completed reconfigure.
        return false;
    }

    // Exit RX mode, mirroring reconfigure(): SetPacketParams while the
    // receiver is armed is exactly the ambiguity we avoid there.
    rx_mode_ = false;
    rx_done_ = false;

    int16_t st = radio_->setPreambleLength(preamble_len);
    if (st != RADIOLIB_ERR_NONE)
    {
        stats_.last_error = st;
        if (debug_) ESP_LOGE(TAG, "applyFrameParams setPreamble failed: %d", st);
        return false;
    }
    st = radio_->setCRC(crc_on);
    if (st != RADIOLIB_ERR_NONE)
    {
        stats_.last_error = st;
        if (debug_) ESP_LOGE(TAG, "applyFrameParams setCRC failed: %d", st);
        return false;
    }
    st = radio_->setRxBoostedGainMode(rx_boosted_gain);
    if (st != RADIOLIB_ERR_NONE)
    {
        stats_.last_error = st;
        if (debug_) ESP_LOGE(TAG, "applyFrameParams setRxBoostedGain failed: %d", st);
        return false;
    }
    st = radio_->setSyncWord(syncword_private ? RADIOLIB_SX126X_SYNC_WORD_PRIVATE
                                              : RADIOLIB_SX126X_SYNC_WORD_PUBLIC);
    if (st != RADIOLIB_ERR_NONE)
    {
        stats_.last_error = st;
        if (debug_) ESP_LOGE(TAG, "applyFrameParams setSyncWord failed: %d", st);
        return false;
    }

    if (debug_)
    {
        ESP_LOGI(TAG, "frame params applied: preamble=%u crc=%d boost=%d "
                      "syncword=%s",
                 (unsigned)preamble_len, (int)crc_on, (int)rx_boosted_gain,
                 syncword_private ? "private" : "public");
    }
    return true;
}

// ============================================================================
// Lightweight frequency-only retune for per-packet hopping (#40 / #41)
// ============================================================================

bool TR_LoRa_Comms::hopToFrequencyMHz(float freq_mhz)
{
    if (!enabled_ || radio_ == nullptr)         return false;
    if (tx_ongoing_)                            return false;  // can't retune mid-TX
    if (scan_state_ != ScanState::Idle &&
        scan_state_ != ScanState::Done)         return false;  // can't retune mid-scan

    // No-op fast path: already on the requested frequency (within
    // floating-point slop).  Avoids unnecessary radio churn when the
    // hop state machine asks for the channel we're already on.
    if (fabsf(freq_mhz - cfg_freq_mhz_) < 0.0005f) return true;

    // Mirror the established pattern from reconfigure() / startScan():
    // mark RX as exited *before* issuing any SPI to the radio.  Two
    // reasons:
    //   1. A retune is more than one SPI transaction (the first hop
    //      into a band: standby → calibrateImage → setRfFreq).  Field
    //      testing crashed inside ESP-IDF's spi_bus_lock_bg_exit (NULL deref on
    //      lock->acquiring_dev — a TOCTOU race in the driver's
    //      ISR-completion path) when these bursts overlapped with
    //      DIO1-ISR-triggered rx_done_ handling.
    //   2. Without this, our own DIO1 ISR (gated on rx_mode_) would
    //      latch rx_done_ on any spurious DIO1 edge during the retune,
    //      causing the main loop to fire off a readPacket() SPI burst
    //      on top of the in-flight ones.
    const bool was_rx = rx_mode_;
    rx_mode_ = false;
    rx_done_ = false;

    // Image calibration is per band, so only the first hop into a band pays
    // for it (LoRaImageCalPolicy.h).  RadioLib's own setFrequency() would
    // redo it on every jump of 20 MHz or more: one hop in twenty across
    // 902-928 MHz, each time with the bytes the chip already has.
    const lora_image_cal::HopAction cal = lora_image_cal::hopAction(image_cal_band_, freq_mhz);
    int16_t st = RADIOLIB_ERR_NONE;
    if (cal == lora_image_cal::HopAction::RadioLibRule)
    {
        // Outside RadioLib's band table: its rule, as before.
        LORA_STALL_INSTR("hopToFrequency setFrequency", st = setFrequencyRadioLib(freq_mhz));
    }
    else
    {
        if (cal == lora_image_cal::HopAction::CalibrateFirst)
        {
            // From standby, the state begin() calibrates in: a hop can arrive
            // with the chip still receiving.  The startReceive() below brings
            // a receiver back, as after every retune.
            image_cal_band_ = lora_image_cal::Band::None;   // until it has succeeded
            LORA_STALL_INSTR("hopToFrequency standby", st = radio_->standby());
            if (st == RADIOLIB_ERR_NONE)
            {
                LORA_STALL_INSTR("hopToFrequency calibrateImage",
                                 st = radio_->calibrateImage(freq_mhz));
            }
            if (st == RADIOLIB_ERR_NONE) image_cal_band_ = lora_image_cal::bandOf(freq_mhz);
        }
        if (st == RADIOLIB_ERR_NONE)
        {
            LORA_STALL_INSTR("hopToFrequency setFrequency",
                             st = radio_->setFrequency(freq_mhz, /*skipCalibration=*/true));
        }
    }
    if (st != RADIOLIB_ERR_NONE)
    {
        stats_.last_error = st;
        if (debug_) ESP_LOGE(TAG, "LoRa hopToFrequency failed: %d", st);
        // Best-effort: if we were in RX, try to get back so a single
        // failed retune doesn't strand the radio in standby.
        if (was_rx) (void)startReceive();
        return false;
    }
    cfg_freq_mhz_ = freq_mhz;

    // Re-enter RX via the canonical wrapper so internal flag state
    // matches what the rest of the codebase expects after a fresh RX.
    if (was_rx) (void)startReceive();
    return true;
}

bool TR_LoRa_Comms::rxFrameInProgress()
{
    if (!enabled_ || radio_ == nullptr || !rx_mode_ || tx_ongoing_) return false;
    if (scan_state_ != ScanState::Idle && scan_state_ != ScanState::Done) return false;
    // HEADER_VALID is in RadioLib's receive IRQ flags (only RX_DONE drives
    // DIO1), and every startReceive clears it, so it means a header since the
    // radio last entered RX.
    const uint32_t f = radio_->getIrqFlags();
    return (f & RADIOLIB_SX126X_IRQ_HEADER_VALID) && !(f & RADIOLIB_SX126X_IRQ_RX_DONE);
}

// ============================================================================
// Spectrum scan
// ============================================================================

bool TR_LoRa_Comms::startScan(float start_mhz, float stop_mhz, uint16_t step_khz, uint16_t dwell_ms)
{
    if (!enabled_ || radio_ == nullptr) return false;
    if (scan_state_ != ScanState::Idle) return false;  // already scanning or result pending
    if (step_khz == 0 || stop_mhz <= start_mhz) return false;

    // Clamp dwell to a reasonable range.  Below ~5 ms the receiver front end
    // hasn't fully settled after setFrequency, so RSSI readings drift high.
    if (dwell_ms < 5)   dwell_ms = 5;
    if (dwell_ms > 500) dwell_ms = 500;

    const float span_khz = (stop_mhz - start_mhz) * 1000.0f;
    uint32_t n = (uint32_t)(span_khz / (float)step_khz) + 1;
    if (n > SCAN_MAX_SAMPLES) n = SCAN_MAX_SAMPLES;

    // Refuse to scan while TX is still in flight — setFrequency mid-transmit
    // corrupts the packet and can leave the radio in an undefined state.
    if (tx_ongoing_) return false;

    rx_mode_ = false;
    rx_done_ = false;

    scan_start_mhz_ = start_mhz;
    scan_step_khz_  = (float)step_khz;
    scan_n_steps_   = (uint16_t)n;
    scan_idx_       = 0;
    scan_dwell_ms_  = dwell_ms;
    scan_count_     = 0;
    // #567: wall-clock backstop. A healthy step costs one SetFreq service
    // pass plus dwell_ms of Dwell passes; 250 ms/step of margin covers even a
    // badly stalled main loop, so this only ever fires on a genuinely stuck
    // machine (unknown radio fault / future regression) — and then force-
    // finishes the scan instead of leaving isScanActive() pinned true, which
    // would kill TX and hopping until reboot.
    scan_deadline_ms_ = millis() + (uint32_t)n * (uint32_t)(dwell_ms + 250u) + 5000u;
    scan_state_     = ScanState::SetFreq;

    if (debug_)
    {
        ESP_LOGI(TAG, "Scan start: %.1f → %.1f MHz, %u kHz step, %u ms dwell, %u steps",
                 (double)start_mhz, (double)stop_mhz,
                 (unsigned)step_khz, (unsigned)dwell_ms, (unsigned)n);
    }
    return true;
}

// #567: the ONLY way out of an active scan. Restores the operating frequency,
// re-enters RX, and marks Done so isScanActive() releases the TX / hop gates.
// The restore calls are best-effort by design: on a wedged SPI bus they fail
// too, but the state transition must happen regardless — a scan that never
// reaches Done pins isScanActive() true and kills send()/canSend()/
// hopToFrequencyMHz() until reboot.
void TR_LoRa_Comms::finishScan(const char* why)
{
    // #1146 item 3: this used to discard both return codes and then set
    // rx_mode_ = true unconditionally, so a failed restore left the driver
    // claiming RX while the chip sat in standby on a scan channel — and
    // isInRxMode(), the OC's and BS's only cross-check, confirmed the lie.
    // Once rx_mode_ is falsely true, pollDio1 routes any DIO1 edge to rx_done_
    // and readPacket's getIrqFlags() cross-check discards it as spurious
    // forever; nothing recovers but a completed TX or a reboot.
    //
    // Go through the class's own startReceive() wrapper, which is the
    // documented way to keep the internal flags matching what the rest of the
    // codebase expects, and let rx_mode_ come from what the radio actually
    // did. The Done transition stays unconditional — that is the #567
    // invariant, and it is about the scan state machine, not the RX flag.
    const int16_t fs_st = setFrequencyRadioLib(cfg_freq_mhz_);
    if (fs_st != RADIOLIB_ERR_NONE)
    {
        stats_.last_error = fs_st;
        ESP_LOGE(TAG, "Scan %s: restoring %.1f MHz failed: %d", why,
                 (double)cfg_freq_mhz_, fs_st);
    }
    if (!startReceive())
    {
        ESP_LOGE(TAG, "Scan %s: could not re-enter RX — the radio is in standby "
                      "and isInRxMode() now says so (#1146)", why);
    }
    scan_state_ = ScanState::Done;
    if (debug_)
    {
        ESP_LOGI(TAG, "Scan %s: %u samples, restored %.1f MHz",
                 why, (unsigned)scan_count_, (double)cfg_freq_mhz_);
    }
}

void TR_LoRa_Comms::serviceScan()
{
    if (!enabled_ || radio_ == nullptr) return;
    if (scan_state_ == ScanState::Idle || scan_state_ == ScanState::Done) return;

    // #567: wall-clock backstop (armed in startScan). The state machine below
    // terminates by construction — both SetFreq outcomes advance it — so this
    // fires only on an unknown failure mode or a future regression. Wrap-safe
    // compare, same idiom as the TX watchdog.
    if ((int32_t)(millis() - scan_deadline_ms_) >= 0)
    {
        ESP_LOGW(TAG, "Scan deadline hit at step %u/%u — force-finishing so the "
                      "link is not held hostage",
                 (unsigned)scan_idx_, (unsigned)scan_n_steps_);
        finishScan("aborted (deadline)");
        return;
    }

    switch (scan_state_)
    {
        case ScanState::SetFreq:
        {
            const float f = scan_start_mhz_ + (scan_step_khz_ * (float)scan_idx_) / 1000.0f;
            int16_t st = setFrequencyRadioLib(f);
            if (st != RADIOLIB_ERR_NONE)
            {
                stats_.last_error = st;
                // Record a sentinel and skip to next channel.
                if (scan_count_ < SCAN_MAX_SAMPLES)
                {
                    scan_samples_[scan_count_++] = { f, -128 };
                }
                scan_idx_++;
                // #567: this branch used to skip the completion check, so a
                // setFrequency failure on the LAST channel — or a persistent
                // one (range outside the radio's band, wedged SPI) — pushed
                // scan_idx_ past scan_n_steps_ with Done unreachable: the
                // machine spun in SetFreq forever and isScanActive() stayed
                // true until reboot. Mirror the Dwell branch's completion.
                if (scan_idx_ >= scan_n_steps_)
                {
                    finishScan("done (last setFrequency failed)");
                }
            }
            else
            {
                // Enter RX so the front end is active and RSSI is meaningful.
                (void)radio_->startReceive();
                scan_dwell_start_ms_ = millis();
                scan_state_ = ScanState::Dwell;
            }
            break;
        }
        case ScanState::Dwell:
        {
            if ((millis() - scan_dwell_start_ms_) >= scan_dwell_ms_)
            {
                const float rssi = radio_->getRSSI(false);  // instantaneous, not packet
                int rssi_i = (int)rssi;
                if (rssi_i < -128) rssi_i = -128;
                if (rssi_i >  127) rssi_i =  127;
                const float f = scan_start_mhz_ + (scan_step_khz_ * (float)scan_idx_) / 1000.0f;
                if (scan_count_ < SCAN_MAX_SAMPLES)
                {
                    scan_samples_[scan_count_++] = { f, (int8_t)rssi_i };
                }
                scan_idx_++;
                if (scan_idx_ >= scan_n_steps_)
                {
                    // Restore the operating frequency and return to RX so
                    // normal comms with the OutComputer resume.
                    finishScan("done");
                }
                else
                {
                    scan_state_ = ScanState::SetFreq;
                }
            }
            break;
        }
        default:
            break;
    }
}

// ============================================================================
// ISR
// ============================================================================

void IRAM_ATTR TR_LoRa_Comms::onDio1ISR()
{
    if (instance_ != nullptr)
    {
        instance_->isr_count_ = instance_->isr_count_ + 1;  // volatile: '++' deprecated in C++20 (-Wvolatile)
        // #1155 item 7: see LoRaDio1Policy.h — a transmit in flight owns the
        // edge, else an armed receiver, else (scan dwell / retune) nobody.
        const lora_dio1::Owner owner =
            lora_dio1::classify(instance_->tx_ongoing_, instance_->rx_mode_);
        if (owner == lora_dio1::Owner::Tx)
        {
            instance_->tx_done_ = true;
        }
        else if (owner == lora_dio1::Owner::Rx)
        {
            // RxDone time for the base station's slot timing; esp_timer_get_time
            // is IRAM-safe, the same clock millis() reads. Stamped before the
            // flag so a reader that sees the flag sees this packet's time.
            instance_->rx_done_ms_ = (uint32_t)(esp_timer_get_time() / 1000ULL);
            instance_->rx_done_ = true;
        }
    }
}
