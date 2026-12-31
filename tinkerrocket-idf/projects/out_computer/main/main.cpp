// ==========================================================================
// SECTION: Includes, board selection, and compile-time configuration
// ==========================================================================
#include <compat.h>
#include <cstring>
#include <WallClock.h>    // #1155 item 3: phone-synced time with a calendar carry
#include <JsonEscape.h>   // #1155 item 4: unit name in the identity readback
#include <cmath>
#include <cstdio>
#include <string>
#include <algorithm>
#include <esp_sleep.h>
#include <esp_pm.h>
#include <TR_NVS.h>
#include <nvs_flash.h>
#include <esp_log.h>
#include <esp_mac.h>              // esp_efuse_mac_get_default for unit_id
#include <esp_efuse.h>            // #822: read PSRAM_CAP to verify the board flag
#include <esp_efuse_table.h>      // #822: ESP_EFUSE_PSRAM_CAP
#include <esp_app_desc.h>         // esp_app_get_description for firmware version readback (#8)
#include <esp_ota_ops.h>          // esp_ota_mark_app_valid_cancel_rollback (#8)
#include <esp_partition.h>        // esp_ota_get_running_partition for rollback gate (#8)
#include <TR_OTA_Receiver.h>      // TR_OTA_Receiver::Error — decode the FC's relayed OTA error
#include "soc/rtc_cntl_reg.h"  // Brownout detector control
#include "soc/rtc.h"            // #541: rtc_clk_* for the 32k-crystal second chance
#include "esp_private/esp_clk.h"  // #541: esp_clk_slowclk_cal_set after a late 32k start
#include "esp_private/cache_utils.h"  // #1659: spi_flash_cache_enabled() in the I2S RX ISR
#include <esp_timer.h>          // #541: boot USB-enumeration light-sleep grace timer
#include <hal/gpio_ll.h>        // #1553: the INA_ALERT ISR drops OC_ARM_EN from IRAM
#include <soc/gpio_struct.h>
#include "freertos/queue.h"
#include "freertos/semphr.h"    // oc_i2s_mutex for the Phase 4 Layer 3 I2S flip
#include "host/ble_gap.h"       // ble_gap_update_params

// Nimble's os.h (pulled in by host/ble_gap.h) defines `max` and `min` as
// function-style macros, which collide with std::max / std::min. Undo them
// here so subsequent <algorithm> calls compile cleanly.
#ifdef max
#undef max
#endif
#ifdef min
#undef min
#endif

// std::string is used as "String" in non-Arduino builds (same typedef as TR_BLE_To_APP.h)
using String = std::string;

// Helper: format float to std::string with N decimal places (replaces Arduino String(float, decimals))
static inline std::string fmtf(float v, int decimals)
{
    char buf[32];
    snprintf(buf, sizeof(buf), "%.*f", decimals, (double)v);
    return std::string(buf);
}

// Helper: format integer to std::string (replaces Arduino String(int))
static inline std::string itos(int v)
{
    return std::to_string(v);
}

#include "config.h"
#include "ota_relay_policy.h"            // #834 items 6/7: I2S relay recovery timing
#include "i2c_slave_recovery_policy.h"   // #1151: I2C slave device re-create retry timing
#include "rail_restore_policy.h"
#include "blind_window_policy.h"   // #1271: what a phone-IO blind window actually cost  // #825: boot rail re-assert decision
#include "phone_io_launch_watch.h" // #2157 E5: a launch while the phone is served ends the transfer
#include "flight_token_policy.h"  // #1176: tier-2 rail decision from a durable token
#include "token_page_policy.h"   // #1659: room for W2 on the token's active NVS page
#include "sim_token_retire_policy.h"   // #1781: a sim ended without LANDED clears the token
#include "token_launch_edge_policy.h"  // #1714: every launch writes the token INFLIGHT
#include "holdup_policy.h"        // #1166: the verdict on the hold-up supercap
#include "supply_status_policy.h" // #1593: the V10's PG_RAIL / VBUCK_OK edges; #1409: the latch and log record
#include "cam_draw_policy.h"      // CENJARS 11-01: is the camera running, from its rail current
#include <atomic>
#include <esp_attr.h>             // RTC_NOINIT_ATTR
#include <esp_rtc_time.h>         // #1717: esp_rtc_get_time_us, the RTC copy's age
#include <esp_system.h>           // esp_reset_reason
#include <esp_random.h>           // esp_random: transmit-slot phase on a release
#include <driver/usb_serial_jtag.h>  // whether a computer is on the USB port
#include <esp_adc/adc_oneshot.h>  // #850: camera/servo IMON reads
#include <esp_adc/adc_cali.h>
#include <esp_adc/adc_cali_scheme.h>
#include "dedup_reboot_policy.h"
#include "cmd_queue_dedupe_policy.h"  // #837 item 11: pyro tests key on channel
#include "cmd_queue_session_policy.h" // #1105: retire one-shots when the FC reports a boot, or when they come too late
#include "start_command_age_policy.h" // a servo test, ground test or simulation that waited too long is not started
#include "cmd_queue_admit_policy.h"   // #1116: two slots held back for OTA_FINISH/ABORT
#include "ota_veto_policy.h"
#include "inflight_refusal_policy.h"  // #1162: INFLIGHT gates hold through a silent FC
#include "restore_radio_defer_policy.h" // #1715: a restore boot hears the FC before the radio
#include "logger_retry_policy.h"      // #1228: retrying a flight logger that failed to come up
#include "storage_health_policy.h"    // #281/#278, #1235 items 3/4: the storage go/no-go verdict
#include "landed_lockout_policy.h"    // #317, #1235 item 5: no new log session after LANDED
#include "fc_reboot_display_policy.h" // an FC-only reboot on the ground reads as a fresh boot
#include "power_off_policy.h"         // the power-off order, and the pads it drives low
#include "pack_overvoltage_policy.h"  // a pack over 9 V on the Beetle: report it, refuse fire tests
#include "BatteryType.h"              // what the 2S pack is, and how each kind is judged (cmd 88)
#include "pack_sleep_policy.h"        // #2157: when this computer switches itself off to save a LiPo
#include "battery_return_policy.h"    // #2157: the battery taken off and put back, which opens the way to a new owner
#include "LoraUplinkMark.h"           // #2157: commands by radio carry the owner's mark
#include "LoraPyroReport.h"           // #2157: which charges fired, in the SLOW frame
#include "fired_first_policy.h"       // #2157: and that frame goes at once after a firing
#include "arm_consent_policy.h"       // #1168: when the OC gives its half of the Beetle's pyro arm
#include "pyro_fault_trip_policy.h"   // #1553: drop that consent on a shorted e-match mid-pulse
#include "snapshot_answer_policy.h"   // when the OC may answer the FC's snapshot ask with "no flight"
#include "snapshot_rtc_copy.h"        // #1717: the snapshot cache's copy in RTC memory
#include "snapshot_reseed_policy.h"   // #1717: the cut-off flight found before the deferred scan
#include "snapshot_replay_filter.h"   // #383/#846: which of the FC's snapshots the OC keeps
#include "snapshot_end_flight_policy.h"   // #1779: END_FLIGHT retires a snapshot the LANDED clear missed
#include "flight_log_end_policy.h"   // #1782: an end request ends the log only if the flight logged
#include "lora_slot_follow_policy.h"  // three rockets: the base station's transmit grid (uplink 82)
#if TR_OC_ANTENNA_OFFSET
#include "antenna_readback_policy.h"  // whose GNSS antenna offset the config readback serves
#endif
#include "roll_readback_policy.h"     // #1708: whose roll control / gain schedule the readback serves (every board)
#include "imu_orient_message.h"       // the imu_orient config message: mounting code, mode and rotation

#include <TR_I2C_Interface.h>
#include <TR_I2S_Stream.h>
#include <TR_LogToFlash.h>
#include <TR_LoRa_Comms.h>
#include <IRadioLink.h>
#include <LoRaDirectBackend.h>
#include <UartModemBackend.h>
#include <BoardIdentity.h>       // #773 step 2: provisioned board revision
#include <TR_Sensor_Data_Converter.h>
#include <TR_Orientation.h>
#include <TR_Coordinates.h>
#include <TR_BLE_To_APP.h>
#include <BleDownloadChunk.h>   // #1160 + nextSegment: what the download sends next, in what chunks
#include <RocketComputerTypes.h>
#include <LoraHopSchedule.h>   // several-rocket hopping: channel order + hop position
#include <LoraKeptChannel.h>  // IREC: the assigned channel, saved through power-off
#include <LoraRegionGrid.h>   // the region grid (68 kB flash): the rocket's own fix picks its LoRa band
#include <RollProfileGate.h>    // #1115: shared roll-profile acceptance gate (host-tested)
#include <PyroConfigGate.h>     // #1775: shared pyro trigger acceptance check (host-tested)
#include <ServoConfigGate.h>    // #1141 item 3: shared servo-config acceptance gate (host-tested)
#include <PidConfigGate.h>      // #1727: shared roll PID config acceptance gate (host-tested)
#include <UplinkAddressPolicy.h> // #1724: pyro tests must name one rocket (host-tested)
#include <PyroTestAgePolicy.h>   // a pyro test that waited too long is refused, not run late (host-tested)
#include <TR_INA230.h>
#include <TR_FlightLog.h>
#include <SnapshotTailScan.h>   // #846: boot re-seed of the snapshot cache
#include <ground_baseline_policy.h>   // #1150: the pad reference after an in-flight OC reset
#include <live_maxima_policy.h>       // the pad reference, max altitude and max speed the field sees
#include <flight_snapshot_answer.h>   // the snapshot answer as the FC reads it, and "no flight"
#include <TR_NandBackend_esp.h>
#include <NvsBitmapStore.h>
#include <NandBitmapStore.h>   // #398: bitmap on NAND (not NVS) — no cache-disable stall
#include <WireFormat.h>
// FlightSimulator.h removed — sim now runs on FlightComputer via TR_Sensor_Collector_Sim

// ==========================================================================
// SECTION: OTA boot validation and rollback guard
// ==========================================================================
// OTA rollback gate (#8). True only between boot and the first successful
// telemetry-while-connected event when we booted PENDING_VERIFY (i.e., a
// fresh OTA image). On first hit we call esp_ota_mark_app_valid_cancel_rollback
// once and clear the flag. If we never get there (panic, hang, BLE init
// failure) the bootloader auto-reverts to ota_0 on next boot.
static bool g_ota_pending_verify = false;
// What fc_identity's "oc_ok" says: false from a PENDING_VERIFY boot until the
// mark succeeds, so a failed mark keeps saying so. The apps wait for it after
// an update (docs/plans/rocket-firmware-bundle.md, Phase 3).
static bool g_ota_confirmed = true;

/// True when this call confirmed the image, so the caller re-publishes
/// fc_identity (declared further down) with "oc_ok":1.
static inline bool maybeMarkOtaValid()
{
    if (!g_ota_pending_verify) return false;
    esp_err_t err = esp_ota_mark_app_valid_cancel_rollback();
    g_ota_pending_verify = false;
    if (err == ESP_OK)
    {
        ESP_LOGW("OC", "OTA: new image validated, rollback cancelled");
        g_ota_confirmed = true;
        return true;
    }
    ESP_LOGE("OC", "OTA: mark_app_valid_cancel_rollback failed: %s",
             esp_err_to_name(err));
    return false;
}

// ==========================================================================
// SECTION: Peripheral objects and flight-log storage
// ==========================================================================
static TR_I2C_Interface i2c_interface(config::I2C_ADDRESS);
static bool i2c_slave_initialized = false;
// #1134 overflow count already reported. File scope (#1145 item 1) so a
// phone-IO pause — which overflows the 4-slot ring BY CONSTRUCTION, the FC
// polling at 4 Hz into a ring nobody drains for the length of a download —
// can rebaseline it instead of tripping the "FC is writing faster than
// loop_oc drains" warning on every transfer.
static uint32_t i2c_rx_drops_seen = 0;
static TR_I2S_Stream i2s_stream;
static TR_LogToFlash logger;

// TR_FlightLog (issue #50) owns the flight-log hot path — append-only NAND
// writes via writeFrame(), with dual-copy index metadata in blocks 1020-1023
// and a persistent 3-state bitmap in NVS. TR_LogToFlash keeps the ring/flush
// machinery and shelled-down 4 MB LFS partition for config; a write_sink
// fn-pointer routes each drained page-sized chunk into flightlog.writeFrame().
static tr_flightlog::TR_NandBackend_esp flightlog_backend;
static tr_flightlog::TR_FlightLog flightlog;
static tr_flightlog::NandBitmapStore flightlog_bitmap_store;  // #398: NAND-backed, bound in initPeripherals

// Phone time sync (BLE Command 9) — used for flight-filename timestamps
// so each flight gets a unique filename instead of the hardcoded
// GNSS sentinel date (2025-01-01 12:00). Defined here (earlier than the
// original site) because flightlogEndFlight below reads these fields.
static uint16_t phone_utc_year   = 0;
static uint8_t  phone_utc_month  = 0;
static uint8_t  phone_utc_day    = 0;
static uint8_t  phone_utc_hour   = 0;
static uint8_t  phone_utc_minute = 0;
static uint8_t  phone_utc_second = 0;
static uint32_t phone_sync_millis = 0;
static bool     phone_time_valid = false;

static bool flightlogWriteSink(void* ctx, const uint8_t* payload, size_t payload_len)
{
    auto* fl = static_cast<tr_flightlog::TR_FlightLog*>(ctx);
    return fl->writeFrame(payload, payload_len) == tr_flightlog::Status::Ok;
}

// #822: read the silicon rather than trusting the board flag.
//
// esp_chip_info() is no help on this part — esp_hw_support's S3 port hardcodes
// features to WIFI_BGN|BLE and never sets CHIP_FEATURE_EMB_PSRAM — but eFuse
// BLK1 carries PSRAM_CAP, and it reads the same whether or not CONFIG_SPIRAM
// was compiled in. So even a V7/V8 image, which links no PSRAM support at all,
// can still say what silicon it is sitting on.
//
// Returns in-package PSRAM size in MB, 0 for none, or -1 if unreadable.
static int s3PsramCapMb()
{
    uint8_t cap = 0;
    if (esp_efuse_read_field_blob(ESP_EFUSE_PSRAM_CAP, &cap,
                                  ESP_EFUSE_PSRAM_CAP[0]->bit_count) != ESP_OK)
    {
        return -1;
    }
    // esp_efuse_table.csv: {0: None, 1: 8M, 2: 2M, 3: 16M}. The CSV also lists
    // 4 = 4M, which a 2-bit field cannot encode; treat anything unexpected as
    // unknown rather than inventing a size.
    switch (cap)
    {
        case 0: return 0;
        case 1: return 8;
        case 2: return 2;   // the RH2
        case 3: return 16;
        default: return -1;
    }
}

// #281/#278: classify flight-log storage for the #303 scorecard.  A full or
// write-failing NAND silently dropped the 2026-06-25 guided flight (recovery
// surfaced the previous day's data); folding a verdict into sensor_health makes
// it visible on the pre-launch go/no-go and the live downlink instead.
static SensorHealthState ocStorageHealth()
{
    // The decision table — and the history behind each of its limits (#566,
    // #1127, #281, #826, #1235 items 3 and 4) — lives in storage_health_policy.h
    // so it is host-tested; this function only gathers the inputs.
    StorageHealthPolicy::Inputs in;
    in.flightlog_initialized = flightlog.isInitialized();
    in.recovery_failed       = flightlog.recoveryFailed();
    TR_LogToFlashStats s = {};
    logger.getStats(s);
    // #1235 item 3: the FLIGHT-REGION free count. bitmap().countInState(FREE)
    // also counts the always-free LFS pre-region and metadata blocks — 36 on
    // every shipping geometry — and against prealloc_blocks that read OK or
    // DEGRADED when the region had less room than the thresholds intend.
    //
    // #1758: both counts are what the next arm will leave, after the oldest
    // flights it will evict (planned, nothing deleted), or what the active
    // flight has. The raw count read BAD on a full card in READY although the
    // arm would make room, and said nothing of the room a flight gets unbroken.
    //
    // #2010: never wait for the flight-log lock here. This runs on the loop
    // that sends the LoRa frames, inside the frame's build, and the flush task
    // holds the lock through the arm's pre-create (an 80-block erase: 405 ms on
    // the V9, which sent the first start-of-hopping frame that late) and each
    // in-flight extension. A busy lock keeps the last reading; only the first,
    // at boot, waits.
    static tr_flightlog::TR_FlightLog::FlightRoom room = {};
    static bool have_room = false;
    if (!have_room)
    {
        room = flightlog.flightRoom();
        have_room = true;
    }
    else
    {
        tr_flightlog::TR_FlightLog::FlightRoom now_room;
        if (flightlog.tryFlightRoom(now_room)) room = now_room;
    }
    in.region_free_blocks    = room.region_free_blocks;
    in.flight_room_blocks    = room.room_blocks;
    in.room_target_blocks    = flightlog.config().auto_evict_target_room_blocks;
    in.prealloc_blocks       = flightlog.config().prealloc_blocks;
    in.nand_prog_fail        = s.nand_prog_fail;
    in.index_used            = flightlog.index().size() - room.evictions;   // #1758: as the arm leaves it
    in.index_capacity        = tr_flightlog::FlightIndex::MAX_ENTRIES;
    in.mram_probe_failed     = logger.mramProbeFailed();
    // #1235 item 4: V9/V10's PSRAM ring falling back to the 64 KB internal
    // ring. The same accessor initPeripherals() already logs from — but that
    // line is on a console light sleep silences; this reaches the scorecard.
    in.psram_ring_expected   = config::RING_IN_PSRAM;
    in.mram_enabled          = logger.isMramEnabled();
    in.ring_in_psram         = logger.isRingInPsram();
    return StorageHealthPolicy::verdict(in);
}

// Stage 3b (issue #50): BLE file-ops re-backed on TR_FlightLog.
// Fills up to `max_bytes` of the downloader's scratch buffer by issuing
// successive readFlightPage calls (each returns at most one page's payload
// bytes — the portion of a single NAND page past its PageHeader). Matches
// the logger.readFileChunk contract: sets eof=true when the last byte of
// the flight has been read; returns false only on underlying NAND I/O error.
static bool flightlogReadChunk(const char* filename, uint32_t offset,
                               uint8_t* buf, size_t max_bytes,
                               size_t& out_bytes, bool& eof)
{
    out_bytes = 0;
    eof = false;
    while (out_bytes < max_bytes)
    {
        size_t got = 0;
        auto st = flightlog.readFlightPage(
            filename, offset + out_bytes,
            buf + out_bytes, max_bytes - out_bytes, got);
        if (st == tr_flightlog::Status::NotFound) return false;
        if (st != tr_flightlog::Status::Ok) return false;
        if (got == 0)
        {
            eof = true;
            break;
        }
        out_bytes += got;
    }
    return true;
}

// Builds the cmd 2 / cmd 3 response JSON. Pulls all index entries, reverses
// to newest-first (flight_id is monotonic, so index order is oldest-first),
// paginates at FILES_PER_PAGE, and encodes via the byte-stable
// wire_format::encodeFileListJson helper (golden-fixture tested in Stage 1).
// Returns the JSON string; caller passes it to ble_app.sendFileList.
static std::string flightlogBuildFileListJson(uint8_t page, size_t per_page,
                                              size_t max_notify_bytes)
{
    // #1144: the page size is negotiated, not hardcoded. It used to be a flat
    // 5 here and on both apps, with no reference to the link MTU — and a
    // five-entry page is ~271 B worst case against the 182 B an ATT MTU of 185
    // allows. #1284 stopped that being sent (NimBLE trimmed it and returned
    // success, so the app parsed garbage), but skipping is not working: a
    // phone at 185 with four or more flights then received no list at all.
    //
    // `per_page` is what the app asked for, derived from the MTU it
    // negotiated, or 0 when the app sent no per_page byte — which every app
    // predating this does, so 0 has to keep meaning the historical 5.
    //
    // #2210: sized for entries with a flight ID ("fid"), which this list has.
    // An app sizes its request for entries without one, so this may serve a
    // shorter page than it asked for, which both apps take (#1144).
    const size_t FILES_PER_PAGE = tr_flightlog::wire_format::clampFileListPerPage(
        per_page, max_notify_bytes,
        tr_flightlog::wire_format::kFileListEntryWithIdMaxBytes);

    static tr_flightlog::FlightIndexEntry entries[
        tr_flightlog::FlightIndex::MAX_ENTRIES];
    const size_t total = flightlog.listFlights(
        entries, tr_flightlog::FlightIndex::MAX_ENTRIES,
        /*page=*/0, /*per_page=*/tr_flightlog::FlightIndex::MAX_ENTRIES);

    // Reverse for newest-first display order (matches legacy qsort behavior).
    for (size_t i = 0; i < total / 2; ++i)
    {
        tr_flightlog::FlightIndexEntry tmp = entries[i];
        entries[i] = entries[total - 1 - i];
        entries[total - 1 - i] = tmp;
    }

    const size_t start = (size_t)page * FILES_PER_PAGE;
    const size_t end_raw = start + FILES_PER_PAGE;
    const size_t s = (start < total) ? start : total;
    const size_t e = (end_raw < total) ? end_raw : total;
    const size_t n = e - s;

    // #1144: sized from the wire-format constants rather than a round number.
    // encodeFileListJson returns 0 when the buffer is too small, which would
    // turn "the app asked for a big page" into "you have no flights" — the
    // exact silent-empty failure this issue is about. 512 was already only
    // just enough for 5 entries and nowhere near enough for the new ceiling.
    static char json[tr_flightlog::wire_format::kFileListMaxPerPage *
                         (tr_flightlog::wire_format::kFileListEntryWithIdMaxBytes + 1) +
                     2];
    const size_t json_len = tr_flightlog::wire_format::encodeFileListJson(
        entries + s, n, json, sizeof(json));
    return std::string(json, json_len);
}

static void flightlogBeginFlight()
{
    if (!flightlog.isInitialized()) return;
    if (flightlog.isFlightActive())
    {
        ESP_LOGW("FLIGHTLOG", "prepareFlight: already active, skipping");
        return;
    }
    // Defer the 256-block erase loop (~770 ms) to the flush task on Core 0
    // (issue #77). Running it inline here used to block whatever Core 1
    // task was on the call stack — loop_oc, the BLE/LoRa cmd 23 handler,
    // or the I2S/I2C parse path — which starved the parser task and
    // produced multi-hundred-ms gaps in the recorded sensor stream. The
    // actual prepareFlight runs from flightlogFlushTaskHook below.
    flightlog.requestPrepareFlight();
}

// Pending-finalize state. Set by flightlogEndFlight (which runs in the
// I2S Parse task at END_FLIGHT message receipt) and serviced by
// flightlogFlushTaskHook on the flush task (Core 0). Deferral matches the
// pattern used for prepareFlight — keeps NAND-heavy work (FlightIndex::save
// allocates a 2 KB page buffer on the stack via readPage) off the I2S Parse
// task's 4 KB stack. final_bytes is read at service time (not request time)
// because the flush task may still be draining the ring when the request
// fires; reading it then would undercount by the still-buffered bytes.
static portMUX_TYPE g_finalize_mux        = portMUX_INITIALIZER_UNLOCKED;
static bool         g_finalize_pending    = false;
static char         g_finalize_name[28]   = {};

static void flightlogServicePendingFinalize()
{
    char name_local[sizeof(g_finalize_name)];
    bool do_it = false;
    portENTER_CRITICAL(&g_finalize_mux);
    // Only act once the drain is fully complete — logger.isLoggingActive()
    // covers both logging_active and the not-yet-cleared end_flight_requested.
    // While either is true the flush task hasn't yet popped the last byte to
    // the sink, so currentFileBytes() would undercount.
    if (g_finalize_pending && !logger.isLoggingActive())
    {
        std::memcpy(name_local, g_finalize_name, sizeof(name_local));
        g_finalize_pending = false;
        do_it = true;
    }
    portEXIT_CRITICAL(&g_finalize_mux);
    if (!do_it) return;

    if (!flightlog.isFlightActive())
    {
        ESP_LOGW("FLIGHTLOG", "finalizeFlight (deferred): no active flight, skipped");
        return;
    }

    // closeLogSession (which ran in the same flush-task iteration that drained
    // the ring) has already zeroed current_file_bytes by the time we get here.
    // lastClosedSessionBytes() is a sticky snapshot it took just before the
    // reset, so this is the exact byte count the sink ACCEPTED.
    //
    // "accepted", not "was handed": closeLogSession rewinds the count when the
    // final partial page fails to write (#837 item 8). Before that it reported
    // bytes the NAND never took, and finalizeFlight kept a page that was never
    // programmed — the download came back the advertised length with erased
    // 0xFF as its tail.
    const uint32_t bytes = logger.lastClosedSessionBytes();
    auto st = flightlog.finalizeFlight(name_local, bytes);
    if (st == tr_flightlog::Status::Ok)
    {
        ESP_LOGI("FLIGHTLOG",
                 "finalizeFlight OK (deferred): %s (%u bytes, %u extensions, "
                 "%u salvaged bad blocks, %u unrecoverable pages)",
                 name_local, (unsigned)bytes,
                 (unsigned)flightlog.overflowExtensionCount(),
                 (unsigned)flightlog.salvagedBlockCount(),
                 (unsigned)flightlog.unrecoverablePageCount());
    }
    else
    {
        ESP_LOGW("FLIGHTLOG", "finalizeFlight (deferred): %s",
                 tr_flightlog::to_string(st));
    }
}

// #1176: services the deferred INFLIGHT token write. Defined with the token
// store further down; declared here because this hook is wired into
// TR_LogToFlash above that definition.
static void tokenServiceInflightWrite();

// Drives the deferred Core-0 work for TR_FlightLog. Wired into
// TR_LogToFlash::flushTaskLoop via cfg.flush_task_hook so it executes on the
// flush task's core (Core 0). Logs the prepareFlight outcome here because
// TR_FlightLog itself stays free of ESP_LOG dependencies (host-testable).
static void flightlogFlushTaskHook(void* /*ctx*/)
{
    // #1176 W2b — the one in-flight flash write, on Core 0, FIRST.
    //
    // Deferred here from the loop_oc launch edge for the same reason
    // flightlogBeginFlight defers its own work: this task is where a NAND stall
    // is already tolerated, and neither the loop nor the I2S parser can afford
    // one. The write lands tens of milliseconds after launch detect, inside the
    // window before the first NAND page of the flight exists — which is exactly
    // why the token carries a snapshot frame at all.
    //
    // Defined below, with the rest of the token store; declared above this hook
    // because the hook is wired into TR_LogToFlash before that point in the file.
    tokenServiceInflightWrite();

    uint32_t id = 0;
    tr_flightlog::Status st = tr_flightlog::Status::Ok;
    const uint32_t evicted_before = flightlog.autoEvictedCount();
    if (flightlog.servicePendingPrepareFlight(id, st))
    {
        if (st == tr_flightlog::Status::Ok)
        {
            // #315: if this arm auto-evicted to make room, surface it (never
            // silent). The RSS_FLAG_AUTO_EVICTED storage-stats bit carries it to
            // the app; this log line records which flight(s) went.
            const uint32_t evicted_now = flightlog.autoEvictedCount() - evicted_before;
            if (evicted_now > 0)
            {
                ESP_LOGW("FLIGHTLOG",
                         "#315 auto-evict: reclaimed %u oldest flight(s) (last id=%u) "
                         "to arm; %u free blocks remain",
                         (unsigned)evicted_now,
                         (unsigned)flightlog.lastEvictedFlightId(),
                         (unsigned)flightlog.regionFreeBlocks());   // #1235 item 3: region, not die
            }
            // #1758: the most this flight's log can hold, unbroken.
            const tr_flightlog::TR_FlightLog::FlightRoom room = flightlog.flightRoom();
            const uint32_t room_mb_x10 = (uint32_t)((uint64_t)room.room_blocks *
                                                    flightlog.pagesPerBlock() *
                                                    flightlog.payloadPerPage() / 100000u);
            ESP_LOGI("FLIGHTLOG",
                     "prepareFlight OK (deferred): id=%u, range=[%u..%u), blocks=%u, "
                     "room %u blocks (%u.%u MB)",
                     (unsigned)id,
                     (unsigned)flightlog.activeStartBlock(),
                     (unsigned)(flightlog.activeStartBlock() + flightlog.activeBlockCount()),
                     (unsigned)flightlog.activeBlockCount(),
                     (unsigned)room.room_blocks,
                     (unsigned)(room_mb_x10 / 10u), (unsigned)(room_mb_x10 % 10u));
        }
        else
        {
            ESP_LOGW("FLIGHTLOG", "prepareFlight (deferred): %s",
                     tr_flightlog::to_string(st));
        }
    }

    flightlogServicePendingFinalize();
}

static void flightlogEndFlight()
{
    if (!flightlog.isInitialized()) return;
    if (!flightlog.isFlightActive())
    {
        // Can happen if prepareFlight failed, or if called twice. No-op.
        return;
    }

    // Match the legacy LFS filename scheme: when BLE cmd 9 has delivered a
    // phone-synced wall clock, compute "now" = sync_ts + (millis() - sync_millis)
    // and format flight_YYYYMMDD_HHMMSS.bin. Falls back to flight_N.bin when
    // the app has not yet sent a time sync.
    char name[28];  // matches FlightIndexEntry::filename[28]
    if (phone_time_valid)
    {
        // #1155 item 3: sync + elapsed with a real calendar carry (WallClock.h).
        // The old arithmetic added whole days onto the synced day-of-month
        // without carrying into the month, and wrapped at 256 days.
        const tr_wall_clock::Civil now = tr_wall_clock::advance(
            { phone_utc_year, phone_utc_month, phone_utc_day,
              phone_utc_hour, phone_utc_minute, phone_utc_second },
            (millis() - phone_sync_millis) / 1000);
        std::snprintf(name, sizeof(name),
                      "flight_%04u%02u%02u_%02u%02u%02u.bin",
                      (unsigned)now.year, (unsigned)now.month, (unsigned)now.day,
                      (unsigned)now.hour, (unsigned)now.minute, (unsigned)now.second);
    }
    else
    {
        std::snprintf(name, sizeof(name), "flight_%lu.bin",
                      (unsigned long)flightlog.activeFlightId());
    }
    // Defer the actual finalize to the flush task. flightlog.finalizeFlight
    // calls FlightIndex::save which reads NAND with a ~2 KB on-stack page
    // buffer (FlightIndex.cpp:120). The I2S Parse task (where this runs)
    // only has a 4 KB stack — enough for nominal frame parsing but not for
    // any path that pulls in NAND I/O. flightlogServicePendingFinalize on
    // the flush task does the actual work; final_bytes is read there too,
    // since the flush task may still be draining the ring when this runs.
    portENTER_CRITICAL(&g_finalize_mux);
    std::memcpy(g_finalize_name, name, sizeof(g_finalize_name));
    g_finalize_pending = true;
    portEXIT_CRITICAL(&g_finalize_mux);
    // 2c-3c: do NOT delete — the flight has real data now. Index entries
    // accumulate across reboots; deletion becomes an explicit BLE cmd 3
    // operation (re-backed on TR_FlightLog in Stage 3).
}

// #1782: end the flight's log for a request that can come before the flight
// logged anything: a sim Stop (BLE and LoRa cmd 7), END_FLIGHT, the storage
// quiesce of a power-off or an OTA reboot. Only if the flight logged: the
// logger is logging, or the flight has pages written. A flight prepared at
// PRELAUNCH with neither is not finalized: it stays open for the next launch,
// or, after a reboot, boot recovery releases it as a run with no valid pages
// (flight_log_end_policy.h). Runs on its caller's task, as the two calls it
// makes always have.
static void flightlogEndIfLogged(const char* why)
{
    const uint32_t pages = flightlog.isFlightActive() ? flightlog.activePagesWritten() : 0;
    if (FlightLogEnd::endsLog(logger.isLoggingActive(), pages))
    {
        logger.endLogging();
        flightlogEndFlight();
        return;
    }
    if (flightlog.isFlightActive())
        ESP_LOGI("FLIGHTLOG", "#1782: %s — the logger is not logging and the flight "
                              "prepared at PRELAUNCH has no pages, so it is not finalized",
                 why);
}

// ==========================================================================
// SECTION: LoRa radio backend and shared device state
// ==========================================================================
static TR_BLE_To_APP ble_app("TinkerRocket");
// Radio backend seam (#410): direct SPI LLCC68 (V7 boards) or the UART
// radio-daughterboard modem (V8), selected by the board header. The
// reference keeps the historical `lora_comms` name so every call site
// below is untouched; the unused backend is never begun.
static LoRaDirectBackend lora_direct_backend;
static UartModemBackend lora_modem_backend;

// #412: copy the daughterboard's identity and the OC's verdict on it into the
// BLE telemetry. Called from both places that fill ble_telem so the two cannot
// drift. On a direct-radio board this leaves modem_state 0 and the emitter
// omits both keys, so nothing changes for V7/V8/V9 or the mini.
//
// The wire does not guarantee a NUL inside fw_version[32], so the copy is
// bounded and terminated here rather than trusting the sender.
static void fillModemTelem(TR_BLE_To_APP::TelemetryData& t)
{
    if (!config::USE_UART_RADIO_MODEM) return;
    t.modem_state = lora_modem_backend.modemStatusCode();
    const char* fw = lora_modem_backend.modemFirmware();
    size_t n = 0;
    while (n < sizeof(t.modem_fw) - 1 && n < 32 && fw[n] != '\0') { t.modem_fw[n] = fw[n]; ++n; }
    t.modem_fw[n] = '\0';
}
static IRadioLink& lora_comms =
    config::USE_UART_RADIO_MODEM
        ? static_cast<IRadioLink&>(lora_modem_backend)
        : static_cast<IRadioLink&>(lora_direct_backend);
static SensorConverter sensor_converter;
static TR_Coordinates coord;

// --- INA230 power monitor (always-on I2C bus, not behind PWR_PIN) ---
static i2c_master_bus_handle_t ina230_bus = nullptr;
static TR_INA230 ina230(0x40);
static bool ina230_ok = false;
static bool ina_continuous = false;         // INA230 in the low-power 1024-sample averaging config
// #1553: consent is up, so the INA230 runs pyro_fault_trip_policy.h's fast
// config with the shunt over-limit alert armed. loop_oc is the only writer
// (serviceArmConsent); the config paths below read it so neither can put the
// slow config back underneath a fire.
static bool ina_guard = false;
// Shunt resistor and current LSB
static constexpr float INA230_R_SHUNT_OHM = 0.002f;     // 2 mOhm
static constexpr float INA230_CURRENT_LSB_A = 0.001f;    // 1 mA/bit
static volatile uint8_t pending_out_command = 0U;  // command currently being SERVED to the FC
// #1708: the command whose last delivery was just staged, until the poll after
// the idle gap. The FC reads each response one poll late, so a command whose
// serving slot has cleared is still on its way for a poll or two; the
// readback's settle (roll_readback_policy.h) counts it as still with the OC.
static volatile uint8_t retiring_out_command = 0U;

// ==========================================================================
// SECTION: FC command queue (OC -> FC over I2C)
// ==========================================================================
// ---- FC command queue (#366) -----------------------------------------------
// The old single pending slot meant every setPendingCommand() overwrote the
// previous one — the app's connect-time settings sync burst ~13 commands
// 60-90 ms apart while the FC drains one per 250 ms poll (or none at all with
// the rail off), so most of the burst was silently lost; even the sim's
// config+start pair raced (SIM_START stomped SIM_CONFIG → sims flew default
// motor params, reproduced on the bench 2026-07-03/04).  Commands (with a
// SNAPSHOT of their config payload) now queue FIFO and are served one at a
// time:
//   - snapshot-at-enqueue: a later staging can't clobber an in-flight payload
//   - dedupe by OPERATION: a re-push replaces the queued payload in place
//     (latest wins) instead of flooding the queue — self-applying settings
//     sliders stay bounded. For most commands the operation is just the
//     command id, because the payload IS the command. The two pyro tests
//     carry a channel byte instead, so their key is (id, channel) — see
//     cmd_queue_dedupe_policy.h and #837 item 11.
//   - PYRO_FIRE_TEST / PYRO_CONT_TEST jump to the FRONT: a manual pyro test
//     keeps its immediacy instead of waiting ~15 s behind a settings sync
//   - one idle (cmd=0) poll is served between commands so the FC's dedup
//     (#368: last_processed_cmd resets only when the OC reports 0) sees a
//     reset edge even between back-to-back identical command ids
// With the rail off the queue simply holds; powering on drains it in order.
// (The apps send a setting only while the FC runs: a pulled battery empties
// this queue.)
// EXCEPTION: pyro test commands are never enqueued while the rail is off —
// a held PYRO_FIRE_TEST (or PYRO_CONT_TEST's momentary ARM) would energize
// the channel at the NEXT power-on, possibly while someone is handling the
// rocket. Every entry point refuses instead: the BLE cmd 35/36 handlers
// (with a 0xCE file-ops refusal frame back to the app) and the LoRa cmd
// 35/36 branches in processUplinkCommand (log-only — the uplink has no
// feedback channel, #285 blind fire-and-retry).
// EXCEPTION 2 (#1105): the queue and the serving slot also outlive an FC
// RESET with the rail on, and the slot advances only on polls it receives,
// so a reset inside a repeat window freezes it on the command being served.
// One-shot actuating commands (cmdIsOneShotActuating) are retired from both
// when the FC reports a boot — see cmd_queue_session_policy.h.
// EXCEPTION 3: a pyro test must reach the FC while it still means "now". The
// queue moves only on FC polls, so one that waits for an FC that hangs, or for
// this loop to come back from a file download, is retired from both once it is
// older than PyroTestAgePolicy.h allows (retireLateCommands). The other one-shots,
// a servo test, a ground test or a simulation start, go once they stood still in
// there for too long (start_command_age_policy.h).
struct QueuedCommand
{
    uint8_t cmd;
    uint8_t cfg_type;
    uint8_t cfg_len;
    uint32_t arrived_ms;   // millis() when the command reached this board
    uint8_t cfg[sizeof(RollProfileData)];
};
// Sync burst is ~13-15 commands. #837 item 11 raised this from 16: the two
// pyro tests are now keyed by channel, so checking all four continuity
// channels can hold 4 slots where the id-only dedupe collapsed them into 1.
// 15 + 4 = 19 would have overflowed a 16-deep queue and dropped a pyro test
// on the floor (logged, but invisible to the operator) if a settings sync were
// still draining. Costs 4 x sizeof(QueuedCommand) = 336 B of static RAM.
static constexpr size_t CMD_QUEUE_DEPTH = 20;
static QueuedCommand cmd_queue[CMD_QUEUE_DEPTH];
static size_t cmd_queue_head  = 0;   // index of next entry to pop
static size_t cmd_queue_count = 0;
static portMUX_TYPE cmd_queue_mux = portMUX_INITIALIZER_UNLOCKED;
static uint32_t cmd_queue_drops = 0;            // overflow drops (surfaced in stats)
// Serving copy — queueOutStatusResponse reads ONLY these, never the staging
// globals, so a new enqueue can't tear the frame being repeated to the FC.
static uint8_t serving_cfg_type = 0;
static uint8_t serving_cfg_len  = 0;
static uint8_t serving_cfg[sizeof(RollProfileData)] = {};
static uint32_t serving_arrived_ms = 0;         // QueuedCommand::arrived_ms of the slot's command
// What the answer staged for the FC's next read says: its command (0: none, or
// it is a flight snapshot) and when that one reached this board. The answer
// stays staged until the next query, however long the FC takes to ask, so a
// one-shot that gets too late in there is taken back (takeBackLateCommand).
static uint8_t  staged_out_command = 0U;
static uint32_t staged_arrived_ms = 0;
// When an answer to a poll was last staged. The FC polls every 250 ms, so once
// this is old the queue stands still.
static uint32_t staged_at_ms = 0;
static bool    cmd_idle_gap_pending = false;    // serve one cmd=0 poll between commands
#if defined(TR_TEST_CFG_DROP)
// Bench-only hook (the "-cfgdrop" image; -DTR_TEST_CFG_DROP=1).  BLE cmd 200
// [count][type] arms the next `count` config frames OF THAT TYPE to be
// dropped at pack time, reproducing the #569 fit-drop on demand: a config
// the OC logs as served that never reaches the FC.  First built for the
// #1112 / #1117 retry bench and lost with that session; re-created for the
// #1231 bench, where it is how "a frame the FC never applied" is produced.
// Keyed on cmd_delivery_count — the OC's own notion of a delivery, which
// advances only when a stage is ACCEPTED — not on a per-pack decrement: a
// refused stage re-packs on the next query, and the first version of this
// hook burned three armed drops inside ONE FC poll (bench, 2026-09-11).  So
// `count` is "drop the first `count` deliveries of the next command of that
// type"; the OC serves a command CMD_REPEAT_LIMIT (3) times, and the hook
// disarms itself when that command is retired.
static volatile uint8_t test_cfg_drop_count = 0;
static volatile uint8_t test_cfg_drop_type  = 0;
#endif

// Enqueue a command for the FC with its config payload passed explicitly
// (#476: the old shared staging globals leaked stale payloads into
// command-only entries and were a cross-task hazard — the payload is now
// snapshotted from the caller's own buffer, so any task may call this).
// BLE callbacks run on core 0, the LoRa/main loop on core 1 — the critical
// section covers both enqueue and pop.
// age_ms: how long the command had already waited on this board when the caller
// got it. Only the pyro tests need it: their age limit counts from arrival.
static void setPendingCommandWithConfig(uint8_t cmd, uint8_t msg_type,
                                        const void* data, size_t len,
                                        uint32_t age_ms = 0)
{
    if (cmd == 0U)   // legacy "clear serving slot" (internal use only)
    {
        pending_out_command = 0U;
        return;
    }

    QueuedCommand entry;
    entry.cmd      = cmd;
    entry.cfg_type = msg_type;
    if (len > sizeof(entry.cfg)) len = sizeof(entry.cfg);
    entry.cfg_len = (uint8_t)len;
    entry.arrived_ms = millis() - age_ms;
    if (len > 0 && data != nullptr) memcpy(entry.cfg, data, len);

    const bool front = cmdIsFrontPriority(cmd);

    portENTER_CRITICAL(&cmd_queue_mux);
    // Dedupe: replace the payload of an already-queued entry describing the
    // SAME OPERATION (latest value wins, position preserved).
    //
    // #837 item 11: "same operation" is not "same command id". The two pyro
    // tests carry their channel in the payload, so matching on the id alone
    // merged a queued test for one channel into a request for another and
    // silently lost the first. cmdQueueSameOperation() folds the channel byte
    // into the key for exactly those commands; a repeat tap on the same
    // channel still collapses, which is what the flood protection is for.
    //
    // #1708: the two halves of an on/off setting (roll control, the gain
    // schedule, flight stabilization, the camera) are one operation too, and for those
    // the queued tap is taken out and the new one appended below, as the
    // newest command: the FC gets the last choice, after anything queued
    // before it (a flight stabilization config's enable byte included). Keyed on the id
    // alone, a DISABLE replaced an earlier DISABLE in its slot, ahead of the
    // ENABLE between them, and the FC applied the operator's earlier choice
    // last.
    const uint8_t entry_sel = (entry.cfg_len > 0) ? entry.cfg[0] : 0U;
    for (size_t i = 0; i < cmd_queue_count; i++)
    {
        QueuedCommand& q = cmd_queue[(cmd_queue_head + i) % CMD_QUEUE_DEPTH];
        const uint8_t q_sel = (q.cfg_len > 0) ? q.cfg[0] : 0U;
        if (cmdQueueSameOperation(q.cmd, q_sel, entry.cmd, entry_sel))
        {
            if (cmdQueueIsOnOffSetting(entry.cmd))
            {
                cmdQueueRemoveAt(cmd_queue, cmd_queue_head, cmd_queue_count, i);
                break;   // a setting holds one slot, so no other match; appended below
            }
            q.cfg_type = entry.cfg_type;
            q.cfg_len  = entry.cfg_len;
            q.arrived_ms = entry.arrived_ms;   // the newest tap is the one that counts
            if (entry.cfg_len > 0) memcpy(q.cfg, entry.cfg, entry.cfg_len);
            portEXIT_CRITICAL(&cmd_queue_mux);
            return;
        }
    }
    // #1116: the two commands that end an FC OTA image session have two slots
    // held back for them (cmd_queue_admit_policy.h). A full queue used to drop
    // the FINISH/ABORT that is the FC's only way out of slave-RX image mode.
    if (!cmdQueueAdmits(cmd, cmd_queue_count, CMD_QUEUE_DEPTH))
    {
        const size_t queued = cmd_queue_count;
        cmd_queue_drops++;
        portEXIT_CRITICAL(&cmd_queue_mux);
        ESP_LOGW("OC", "FC cmd queue FULL — dropped cmd 0x%02X (queued=%u, drops=%lu)",
                 (unsigned)cmd, (unsigned)queued, (unsigned long)cmd_queue_drops);
        return;
    }
    if (front)
    {
        // #1149 item 1: insert AFTER the priority entries already queued, not
        // before them. The old unconditional push-front made these a STACK: two
        // pyro tests enqueued before the first was served were delivered
        // newest-first, so the operator's channel order reversed and a FIRE
        // could overtake a CONT test they tapped earlier. Since #837 item 11
        // the dedupe key includes the channel byte, so per-channel tests each
        // take a slot instead of collapsing into one — which is what made the
        // reversal reachable. Each served command holds ~1 s of polls, so
        // anything tapped inside that window queues behind and was reordered.
        //
        // The front run is RECOMPUTED rather than tracked in a counter:
        // cmdQueueRetireOneShots() compacts this ring and can remove front
        // entries, so a counter would have to be maintained correctly by every
        // mutation. Scanning is O(queued) with queued <= CMD_QUEUE_DEPTH (20).
        size_t front_run = 0;
        while (front_run < cmd_queue_count &&
               cmdIsFrontPriority(cmd_queue[(cmd_queue_head + front_run) % CMD_QUEUE_DEPTH].cmd))
        {
            front_run++;
        }
        // Shift the normal-priority tail right by one, from the back, so an
        // entry is never overwritten before it has been moved.
        for (size_t i = cmd_queue_count; i > front_run; --i)
        {
            cmd_queue[(cmd_queue_head + i) % CMD_QUEUE_DEPTH] =
                cmd_queue[(cmd_queue_head + i - 1) % CMD_QUEUE_DEPTH];
        }
        cmd_queue[(cmd_queue_head + front_run) % CMD_QUEUE_DEPTH] = entry;
    }
    else
    {
        cmd_queue[(cmd_queue_head + cmd_queue_count) % CMD_QUEUE_DEPTH] = entry;
    }
    cmd_queue_count++;
    portEXIT_CRITICAL(&cmd_queue_mux);
}

// Command-only relay (no config payload). Safe from any task.
static void setPendingCommand(uint8_t cmd)
{
    setPendingCommandWithConfig(cmd, 0, nullptr, 0);
}
// Command repeat: each served command is repeated for CMD_REPEAT_LIMIT polls.
// Was 5 as insurance against the lossy pre-#399 channel; with the TX-ring
// desync fixed the link runs 100% clean on the bench (311/0 reads through a
// full flight), so 3 keeps plenty of margin while a queued 13-command settings
// sync drains in ~13 s instead of ~20 s ((3+1 idle) x 250 ms per command).
static const uint8_t CMD_REPEAT_LIMIT = 3;
static uint8_t cmd_delivery_count = 0;
// #1137 item 4: which SERVING WINDOW the byte above belongs to.  Bumped once
// per command popped into the serving slot — not per repeat delivery — and
// served as status payload byte 2 so the FC can dedup on (epoch, cmd) rather
// than on the command id alone.
//
// Why that mattered: command delivery is triple-redundant (CMD_REPEAT_LIMIT)
// but the idle poll that separates two commands was served EXACTLY ONCE, and
// the FC cleared its dedup key only on observing that one cmd=0.  A single
// failed or garbled read of that poll made the FC discard the next command as
// a duplicate whenever it happened to carry the same id — the two halves of
// the protocol had wildly asymmetric reliability, and only the fragile half
// could wedge the channel.  With an epoch the idle poll stops being load
// bearing: the next window is a different number whether or not the gap was
// seen.
//
// Repeating the idle gap CMD_REPEAT_LIMIT times would also have closed it, but
// at a cost the comment above deliberately tuned away: a queued 13-command
// settings sync would go from ~13 s back to ~19.5 s.  The epoch costs one byte
// and no time.
//
// 0 is reserved to mean "idle / no window", so the counter skips it on wrap.
static uint8_t cmd_serve_epoch = 0;

static inline void bumpCmdServeEpoch()
{
    cmd_serve_epoch++;
    if (cmd_serve_epoch == 0) cmd_serve_epoch = 1;   // never 0: that means idle
}
// #1105: latched by the FC_BOOT_STATUS_MSG handler (I2S parser task) and
// consumed at the top of queueOutStatusResponse() (loop task, the serving
// slot's only writer). Set means "the FC has reported a boot since the last
// serve": the next serve first retires any one-shot actuating command from
// the slot and the queue — issued to the FC session that just ended, they
// must not be delivered to the one starting. Boot frames repeat every 500 ms
// for the whole ~20 s setup, so a missed frame costs nothing; the FC refuses
// such a command on its own (oc_cmd_session_gate.h) in case every frame is
// missed. Policy in cmd_queue_session_policy.h.
static volatile bool fc_boot_retire_pending = false;

// Empty the serving slot before its repeats are done, and say what it held.
// The caller holds cmd_queue_mux. The next answer to the FC reports cmd=0 (#368
// reset edge).
static CmdQueueRetired emptyServingSlotLocked()
{
    CmdQueueRetired held = {0U, 0U};
    held.cmd = pending_out_command;
    held.sel = (serving_cfg_len > 0) ? serving_cfg[0] : 0U;
    pending_out_command = 0U;
    serving_cfg_len = 0;
    serving_cfg_type = 0;
    cmd_delivery_count = 0;
    cmd_idle_gap_pending = true;
    return held;
}

// #1105: runs inside queueOutStatusResponse() before it reads the serving
// slot, once per boot report. Clears the slot if it holds a one-shot actuating
// command and drops every such entry from the queue; the survivors keep their
// order, so a config sync queued across the boundary still drains. Scheduling
// an idle poll afterwards hands the FC's own session gate the cmd=0 it needs
// before it will admit a fresh one-shot.
static void retireOneShotCommandsForFcBoot()
{
    CmdQueueRetired dropped[CMD_QUEUE_DEPTH];
    size_t n_dropped = 0;
    bool serving_retired = false;
    CmdQueueRetired serving = {0U, 0U};

    portENTER_CRITICAL(&cmd_queue_mux);
    if (cmdQueueRetireServingOnFcBoot(pending_out_command))
    {
        serving = emptyServingSlotLocked();
        serving_retired = true;
    }
    n_dropped = cmdQueueRetireOneShots(cmd_queue, cmd_queue_head, cmd_queue_count,
                                       dropped, CMD_QUEUE_DEPTH);
    portEXIT_CRITICAL(&cmd_queue_mux);

    // Log outside the critical section.
    if (serving_retired)
    {
        ESP_LOGW("OC", "FC boot reported: retired one-shot cmd 0x%02X (sel=%u) from the "
                       "serving slot — issued to the previous FC session, not replayed (#1105)",
                 (unsigned)serving.cmd, (unsigned)serving.sel);
    }
    for (size_t i = 0; i < n_dropped && i < CMD_QUEUE_DEPTH; i++)
    {
        ESP_LOGW("OC", "FC boot reported: dropped queued one-shot cmd 0x%02X (sel=%u) — "
                       "issued to the previous FC session, not replayed (#1105)",
                 (unsigned)dropped[i].cmd, (unsigned)dropped[i].sel);
    }
}

// The servo test, the ground test or the simulation the app asked for in vain
// and has not been told of yet.
static StartCommandAgePolicy::Refusals start_refusals;

// loop_oc, on a pass that finds the Bluetooth ring empty.
static void tellRefusedStart()
{
    static uint32_t last_try_ms = 0;
    const uint8_t start = start_refusals.next();
    if (start == 0 || millis() - last_try_ms < 100) return;
    last_try_ms = millis();
    // It can fail right behind a file, while the Bluetooth stack still has the
    // file's last pieces to send. Then again on a later pass.
    if (ble_app.sendStartRefusal(start, PyroTestAgePolicy::kRefusalTooOld))
    {
        start_refusals.settled(start);
    }
}

// The FC never saw this one: log it, and tell the app that it did not run.
static void refuseLateCommand(const CmdQueueRetired& late)
{
    ESP_LOGW("OC", "Cmd 0x%02X (sel=%u) refused: the FC did not take it in time, and it is not "
                   "run late", (unsigned)late.cmd, (unsigned)late.sel);
    if (PyroTestAgePolicy::isFcPyroTest(late.cmd))
    {
        ble_app.sendPyroTestRefusal(PyroTestAgePolicy::bleCmdOf(late.cmd), late.sel,
                                    PyroTestAgePolicy::kRefusalTooOld);
    }
    else
    {
        start_refusals.refused(StartCommandAgePolicy::startOfFcCommand(late.cmd));
    }
}

// A one-shot the FC did not take in time (cmdTooLateForFc) goes from the
// serving slot and the queue. Runs before every serve, so an old one is never
// handed to the FC, and once per loop pass, so it is gone while the FC is still
// silent and not only at its next poll. loop_oc only: the serving slot has no
// other writer.
static void retireLateCommands()
{
    CmdQueueRetired dropped[CMD_QUEUE_DEPTH];
    CmdQueueRetired serving = {0U, 0U};
    uint8_t serving_staged = 0;

    portENTER_CRITICAL(&cmd_queue_mux);
    // Taken inside: an entry is stamped before it gets in, so none is newer
    // than this, and a new command can't look ancient.
    const uint32_t now_ms = millis();
    if (cmdTooLateForFc(pending_out_command, now_ms - serving_arrived_ms, now_ms - staged_at_ms))
    {
        serving_staged = cmd_delivery_count;
        serving = emptyServingSlotLocked();
    }
    const size_t n_dropped = cmdQueueRetireLate(cmd_queue, cmd_queue_head, cmd_queue_count,
                                                now_ms, staged_at_ms, dropped, CMD_QUEUE_DEPTH);
    portEXIT_CRITICAL(&cmd_queue_mux);

    if (serving.cmd != 0U && serving_staged > 0U)
    {
        // Staged for the FC at least once, so the FC may have run it: no
        // refusal to the app, which would say that it did not.
        ESP_LOGW("OC", "Cmd 0x%02X (sel=%u): staged %u of %u times for the FC, too late for the "
                       "rest", (unsigned)serving.cmd, (unsigned)serving.sel,
                 (unsigned)serving_staged, (unsigned)CMD_REPEAT_LIMIT);
    }
    else if (serving.cmd != 0U)
    {
        refuseLateCommand(serving);
    }
    for (size_t i = 0; i < n_dropped && i < CMD_QUEUE_DEPTH; i++)
    {
        refuseLateCommand(dropped[i]);
    }
}
static bool camera_recording_requested = false;
// #1708: a cmd-8 power-off or an OTA reboot is waiting for the FC to close the
// camera's file (defined with the two waits, below). A camera START is refused
// meanwhile: the queue now takes the camera's start and stop as one setting,
// so a start would replace the stop those waits queued, and the rail would
// drop on a camera still recording.
static bool cameraCloseHeld();
// #383: camera/logging uplinks refused because the rocket was INFLIGHT
// (FC skips I2C polls in flight — the command could never be delivered).
static uint32_t uplink_inflight_refusals = 0;
static volatile bool flash_op_active = false;   // set during blocking NAND ops (file list/delete/download)
// Set alongside flash_op_active. Gates the I2S DMA recv callback so FC
// sensor data stops being ingested while we're busy serving the phone.
// FC sensor data is uninteresting during a file download (the rocket
// isn't flying during a phone-side fetch), and draining + parsing it
// hogs CPU 1, competing with BLE and flash access. Cleaner than trying
// to make the parse loop yield aggressively: the parse task simply
// doesn't get work queued at all, the ring stays quiescent, and we
// discard any stale bytes before resuming.
//
// "The rocket isn't flying" is checked, not assumed (#2157 E5): the callback
// still picks the FC's state frames out of what it drops, and a launch ends the
// transfer. See phone_io_launch_watch.h.
static volatile bool i2s_ingest_paused = false;

// Forward declarations — defined after the rx ring buffer block below.
static inline void beginPhoneIO();
static inline void endPhoneIO();
static bool phoneIoLaunchHeard();

// NVS persistence for LoRa settings (config.h values are factory defaults)
static Preferences prefs;
static float   lora_freq_mhz  = config::LORA_FREQ_MHZ;
static uint8_t lora_sf         = config::LORA_SF;
static float   lora_bw_khz    = config::LORA_BW_KHZ;
static uint8_t lora_cr         = config::LORA_CR;
static int8_t  lora_tx_power   = config::LORA_TX_POWER_DBM;

static RocketState latest_rocket_state = INITIALIZATION;
// #317 / #1235 item 5: once the vehicle has reported LANDED, no automatic
// flight-log session open (the PRELAUNCH pre-create in processFrame, the
// NSF_LAUNCH auto-start in loop_oc) runs again until the OC reboots or the FC
// demonstrably re-arms for a simulation. Stepped in processFrame on every
// NonSensorData frame, right after latest_rocket_state is published, so the
// PRELAUNCH hook a few lines below it always sees the verdict for THIS frame;
// loop_oc reads `.locked` the way it reads latest_rocket_state (a single
// value written on the parse task, read here). Rule and history:
// landed_lockout_policy.h.
static LandedLockout::State oc_landed_lockout;
// #825: rail state retained across resets (RTC memory survives everything
// except a true power-on). Updated at every rail toggle; deliberate_off is
// set immediately before the #9 power-off esp_restart() so THAT reboot — the
// one that implements power-off — keeps the boot-time rail-LOW behaviour it
// depends on. Decision table in rail_restore_policy.h.
// INVARIANT for every writer: assign the WHOLE struct in one statement so
// rail_on and deliberate_off can never drift apart across a reset — the
// restore decision reads them as a unit (rail_restore_policy.h), and a
// partial update (e.g. setting deliberate_off while leaving rail_on=1) would
// re-assert a rail the operator just turned off on the NEXT fault reset.
// restore_attempts bounds the brownout retry loop: a sagging pack that
// browns the OC out under the restored load must not cycle the rail forever
// (pre-#825 it settled into rail-off idle; the bound restores that endpoint).
struct RailRtcState { uint32_t magic; uint8_t rail_on; uint8_t deliberate_off;
                      uint8_t restore_attempts; };
static constexpr uint32_t kRailRtcMagic = 0x5241494D;  // "RAIM" (v2: +attempts)
RTC_NOINIT_ATTR static RailRtcState rail_rtc;
static bool boot_rail_restored = false;  // this boot re-asserted the FC rail

// #1147 item 7: the operating LoRa channel this session is actually using,
// carried across an in-flight reboot in RTC memory.
//
// The #136 boot override forces every boot back to the factory rendezvous
// preset, which is right for a ground boot -- the BS finds us there and uses
// the cmd-10 transactional flow to move us.  It is wrong for a boot that
// resumes a LIVE FLIGHT: the rocket comes back transmitting on 915.0 MHz while
// the BS is still listening on the session channel, and because the frequency
// lock re-latches on the first INFLIGHT frame, the cmd-10 retune that would fix
// it is refused for the rest of the flight.
//
// Restored on either restore boot: the #825 tier-1 rail restore and the #1176
// flight-token restore.  #1718: this used to be token restores only, on the
// grounds that a bare rail restore can be a ground fault reset.  That left the
// designed recovery from an in-flight OC panic, watchdog or software reset on
// the rendezvous preset: that reset takes tier 1, and tier 2 runs only where
// tier 1 declined, so boot_token_restore is false on it.  The session channel
// is safe on a ground restore too.  A normal boot wipes this record
// (setup_oc), so a restore can only resume a channel the BS set since the last
// normal boot.  On the ground the frequency is not locked, so the BS can still
// move the rocket with cmd 10, and the slow rendezvous still visits the preset
// after 15 s without an uplink if the BS is not on the session channel.
struct LoraSessionRtc { uint32_t magic; float freq_mhz; float bw_khz;
                        uint8_t sf; uint8_t cr; int8_t tx_dbm;
                        uint8_t base_listens; };   // kLoraRtcBaseListens, or anything else for no
static constexpr uint32_t kLoraSessionRtcMagic = 0x4C534553;  // "LSES"
// Not a plain 1: a record from before this field holds whatever was in memory.
static constexpr uint8_t kLoraRtcBaseListens = 0xB5;
RTC_NOINIT_ATTR static LoraSessionRtc lora_session_rtc;

// Stamp the channel we are operating on, so a restore boot can come back to it.
static inline void loraSessionRtcStore(float freq_mhz, uint8_t sf, float bw_khz,
                                       uint8_t cr, int8_t tx_dbm, bool base_listens)
{
    lora_session_rtc.magic    = kLoraSessionRtcMagic;
    lora_session_rtc.base_listens = base_listens ? kLoraRtcBaseListens : 0;
    lora_session_rtc.freq_mhz = freq_mhz;
    lora_session_rtc.bw_khz   = bw_khz;
    lora_session_rtc.sf       = sf;
    lora_session_rtc.cr       = cr;
    lora_session_rtc.tx_dbm   = tx_dbm;
}

// Usable only if the magic survived (RTC_NOINIT is garbage on a cold boot) and
// the frequency is a real one -- a rendezvous-valued blob carries no
// information and must not suppress the rendezvous reset.
static inline bool loraSessionRtcUsable()
{
    return lora_session_rtc.magic == kLoraSessionRtcMagic &&
           lora_session_rtc.freq_mhz > 100.0f &&
           lora_session_rtc.freq_mhz < 1000.0f &&
           lora_session_rtc.freq_mhz != loraRendezvousMHz();
}
// #825: the restore's cmd-8-ON side effects (initPeripherals etc.) must run
// on the SAME core as the normal path — the I2S RX GDMA interrupt is
// allocated on the calling core, and setup_oc runs on core 0 (the BT core)
// while every other initPeripherals call runs from loop_oc on core 1. Set in
// setup, consumed by the first loop_oc iteration.
static bool boot_rail_restore_init_pending = false;
// #1715: a restore boot's LoRa radio bring-up, run from loop_oc once the FC
// has been heard (or RestoreRadioDefer::kMaxDeferMs has passed).
static bool     lora_radio_deferred          = false;
static uint32_t lora_radio_deferred_since_ms = 0;

static bool pwr_pin_on = false;
// #846: the latest FC FlightSnapshotData WIRE frame, cached in plain RAM.
// This is the primary snapshot store on every board now: the common recovery
// case is "the FC reset, the OC did not" (post-#859 an OC fault can't even
// drop the FC's rail mid-flight), and for that case RAM is all the
// non-volatility required. The V7/V8 MRAM slot remains as the fallback for
// an OC-also-reset, and V9/V10 cover that case by re-seeding this cache at
// boot from the NAND log stream (the snapshot frames already ride it — every
// received frame is enqueued byte-exact before dispatch). The FC's LANDED
// "clear" snapshot flows through the same path, so cache invalidation is
// inherited, and the FC re-validates magic/version/state/CRC32/sim on its
// side — a stale or garbage cache can never restore a flight.
static constexpr size_t kSnapFrameLen = 4 + 1 + 1 + sizeof(FlightSnapshotData) + 2;
static_assert(kSnapFrameLen == flight_snapshot_answer::kFrameLen,
              "the FC reads exactly the frame the OC stages (#399)");
static uint8_t  snapshot_cache[kSnapFrameLen];
static bool     snapshot_cache_valid = false;
// #1717: the cache's copy in RTC memory, which survives an OC panic, watchdog,
// restart or brownout-detector reset, but not a power-on, and a sag deep
// enough to reset the chip is one (snapshot_rtc_copy.h). Written by the I2S parser task with
// every cache write, read by setup only, so it needs no lock. A boot resuming
// a flight seeds the cache from it before the NAND log is looked at
// (seedSnapshotCacheFromRtcCopy); every other boot retires it.
RTC_NOINIT_ATTR static SnapshotRtcCopy::Copy<kSnapFrameLen> snapshot_rtc;
static bool     snapshot_rtc_seeded = false;   // this boot seeded the cache from it
// What the copy said on this boot. Over: intact on a boot resuming a flight,
// but not servable, so the flight is over and no older store may serve one.
static SnapshotRtcCopy::Verdict snapshot_rtc_verdict = SnapshotRtcCopy::Verdict::NotResuming;
// True once this boot's NAND re-seed has run, or the V7/V8 MRAM slot is
// readable: from then on, "nothing servable" means no flight even on a
// recovery boot (snapshot_answer_policy.h). Set in initLoggingSubsystem().
static bool     snapshot_stores_settled = false;

// The FC's snapshot CRC32 (flight_computer computeSnapshotCRC), for the
// explicit "no flight" answer, which is the only snapshot the OC writes itself.
static uint32_t snapshotCrc(const FlightSnapshotData& s)
{
    CRC32 crc;
    crc.add(reinterpret_cast<const uint8_t*>(&s), flight_snapshot_answer::kCrcBytes);
    return crc.calc();
}

// ==========================================================================
// SECTION: #1176 flight token — durable evidence that a flight was in progress
// ==========================================================================
// Survives a total power loss, which is the one thing RTC-retained state and
// the reset-cause register cannot do. Decision table and the reasoning behind
// every refusal live in flight_token_policy.h; this is only the store.
//
// It carries the last snapshot frame as well as the state, because on V9/V10
// there are NO NAND PAGES for roughly the first half second of a flight — the
// log session is still being prepared — so a reboot at the incident's own
// timing (T+0.451 s) would have nothing to tail-scan even with a perfect
// token. The carried frame is the last-resort source for exactly that window.
struct __attribute__((packed)) FlightToken {
    uint32_t magic;
    uint8_t  state;        // FlightTokenPolicy::kTok*
    uint8_t  attempts;     // auto-restore attempts consumed
    uint16_t rsv;          // read by nothing; #1659's pad-time page turn flips it
    uint8_t  have_frame;   // 1 = snap[] holds a launch-edge capture
    uint8_t  pad[3];
    uint8_t  snap[kSnapFrameLen];
    uint32_t crc32;        // over everything above
};

static constexpr const char* kTokNvsPart = "flighttok";
static constexpr const char* kTokNvsNs   = "flight";
static constexpr const char* kTokNvsKey  = "tok";

// Boot-time reads of the token, latched for the whole session.
static FlightToken boot_token = {};
static bool  boot_token_valid   = false;   // magic + CRC both good
static bool  boot_token_restore = false;   // tier 2 said yes and the rail came up
// #1188: the same fact, latched for the WHOLE session. boot_token_restore above
// is a one-shot that the split-brain guard clears when it retires the token
// (~10 s after a restore the FC declined), which is exactly the case the
// operator's cue exists for — so the cue cannot ride that flag. This one is
// never cleared; it rides to the FC in every OUT_STATUS_RESPONSE
// (OUT_STATUS_TOKEN_POWERED_BIT) and the FC decides what to show.
static bool  boot_token_powered = false;
static bool  token_nvs_ok       = false;   // the partition opened at all
static uint32_t boot_token_restore_ms = 0; // millis() at the restore, for the clear floor
// #1176 step 6: millis() at which an operator override was relayed, or 0.
// Only used to report the real outcome — the FC may refuse, and "queued" is
// not "executed" on a channel with no acknowledgement.
static uint32_t recovery_end_req_ms = 0;

// A token-driven restore must not be retired by the very first non-INFLIGHT
// frame it sees: the FC reports INITIALIZATION while it is still deciding, and
// clearing on that would destroy the record the FC is in the middle of asking
// for. Ten seconds is comfortably past the FC's whole recovery handshake.
static constexpr uint32_t kTokenClearFloorMs = 10000;

static uint32_t tokenCrc(const FlightToken& t)
{
    CRC32 crc;
    crc.add(reinterpret_cast<const uint8_t*>(&t), offsetof(FlightToken, crc32));
    return crc.calc();
}

// Read the token. Fails CLOSED: any error leaves `out` zeroed and returns
// false, which every caller treats as "no flight was in progress".
static bool tokenRead(FlightToken& out)
{
    out = FlightToken{};
    nvs_handle_t h;
    if (nvs_open_from_partition(kTokNvsPart, kTokNvsNs, NVS_READONLY, &h) != ESP_OK)
        return false;
    size_t len = sizeof(out);
    const esp_err_t err = nvs_get_blob(h, kTokNvsKey, &out, &len);
    nvs_close(h);
    if (err != ESP_OK || len != sizeof(out)) { out = FlightToken{}; return false; }
    if (out.magic != FlightTokenPolicy::kFlightTokenMagic ||
        out.crc32 != tokenCrc(out))
    {
        out = FlightToken{};
        return false;
    }
    return true;
}

// Write the token and READ IT BACK. The read-back is not belt and braces: the
// attempt counter is the only bound on repeated restores, so a write that
// silently failed would leave that bound non-existent. Callers that are
// incrementing the counter must refuse the restore when this returns false.
static bool tokenWrite(FlightToken& t)
{
    t.magic = FlightTokenPolicy::kFlightTokenMagic;
    t.crc32 = tokenCrc(t);
    nvs_handle_t h;
    if (nvs_open_from_partition(kTokNvsPart, kTokNvsNs, NVS_READWRITE, &h) != ESP_OK)
        return false;
    esp_err_t err = nvs_set_blob(h, kTokNvsKey, &t, sizeof(t));
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    if (err != ESP_OK) return false;

    FlightToken back = {};
    if (!tokenRead(back)) return false;
    return back.state == t.state && back.attempts == t.attempts &&
           back.have_frame == t.have_frame && back.crc32 == t.crc32;
}

// Set the token's state, preserving the carried frame unless asked to drop it.
static bool tokenSetState(uint8_t state, bool keep_frame, const uint8_t* frame)
{
    FlightToken t = {};
    (void)tokenRead(t);          // a corrupt/absent token simply starts from zero
    t.state = state;
    if (frame) { memcpy(t.snap, frame, kSnapFrameLen); t.have_frame = 1; }
    else if (!keep_frame)       { memset(t.snap, 0, kSnapFrameLen); t.have_frame = 0; }
    return tokenWrite(t);
}

// #1659: free entries on the token partition's ACTIVE NVS page, read from the
// flash (token_page_policy.h has the format and why nvs_get_stats will not
// do). False unless exactly one page is ACTIVE, which is how NVS leaves the
// partition between writes; the caller then leaves the page as it is.
static bool tokenActivePageFree(uint32_t& free_entries)
{
    using namespace TokenPagePolicy;
    const esp_partition_t* part = esp_partition_find_first(
        ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_NVS, kTokNvsPart);
    if (part == nullptr) return false;

    int active = -1;
    for (uint32_t pg = 0; pg < part->size / kPageSize; ++pg)
    {
        uint32_t state = 0;
        if (esp_partition_read(part, pg * kPageSize, &state, sizeof(state)) != ESP_OK)
            return false;
        if (state == kPageStateActive)
        {
            if (active >= 0) return false;
            active = (int)pg;
        }
    }
    if (active < 0) return false;

    const uint32_t base = (uint32_t)active * kPageSize;
    uint8_t table[kEntryTableBytes];
    if (esp_partition_read(part, base + kEntryTableOffset, table, sizeof(table)) != ESP_OK)
        return false;
    uint32_t next = firstEmptyEntry(table);
    // Page::load's own step: an entry the table calls EMPTY whose first word
    // is written was cut short by a power loss, and NVS skips past it.
    while (next < kEntryCount)
    {
        uint32_t word = 0;
        if (esp_partition_read(part, base + kEntryDataOffset + next * kEntrySize,
                               &word, sizeof(word)) != ESP_OK)
            return false;
        if (word != 0xFFFFFFFFu) { ++next; continue; }
        break;
    }
    free_entries = kEntryCount - next;
    return true;
}

// #1659: make room for W2 on the pad. Called after W1 on loop_oc, which also
// stages W2, so no other token write can interleave with it. When W2 and one
// spare write would not both fit on the active page, rewrite the token until
// NVS has moved to a fresh page: two rewrites at most, and an erase there
// costs nothing in the air.
static void tokenTurnPageForFlight()
{
    using namespace TokenPagePolicy;
    constexpr uint32_t kEntriesPerWrite = blobEntries(sizeof(FlightToken));
    static_assert(kEntriesPerWrite == 10, "the 248-byte token is 10 NVS entries");
    uint32_t free_before = 0;
    if (!tokenActivePageFree(free_before))
    {
        ESP_LOGW("PWR", "#1659: cannot read the flight-token NVS page — "
                        "the launch-edge token write may erase a sector");
        return;
    }
    uint32_t free_now = free_before;
    uint32_t rewrites = 0;
    const int64_t t0 = esp_timer_get_time();
    while (!writesFitOnActivePage(free_now, kEntriesPerWrite, kWritesToCover))
    {
        FlightToken t = {};
        if (rewrites == kMaxTurnWrites || !tokenRead(t))
        {
            ESP_LOGE("PWR", "#1659: flight-token page turn stopped after %u "
                            "rewrites (%u free entries) — the launch-edge write "
                            "may erase a sector",
                     (unsigned)rewrites, (unsigned)free_now);
            return;
        }
        // NVS skips a write whose bytes match what it holds, so flip the
        // reserved word. Nothing reads it: the token is unchanged.
        t.rsv = (uint16_t)(t.rsv ^ 1u);
        if (!tokenWrite(t) || !tokenActivePageFree(free_now))
        {
            ESP_LOGE("PWR", "#1659: flight-token page turn FAILED on rewrite %u",
                     (unsigned)(rewrites + 1));
            return;
        }
        ++rewrites;
    }
    if (rewrites > 0)
    {
        ESP_LOGW("PWR", "#1659: flight-token NVS page turned on the pad — %u "
                        "rewrite(s) in %lld us, %u -> %u free entries",
                 (unsigned)rewrites, (long long)(esp_timer_get_time() - t0),
                 (unsigned)free_before, (unsigned)free_now);
    }
    else
    {
        ESP_LOGI("PWR", "#1659: flight-token NVS page has %u free entries, "
                        "room for the launch-edge write", (unsigned)free_now);
    }
}

// RAM staging for the launch-edge write. The blob write itself runs on the
// Core-0 flush task (see flightlogFlushTaskHook) rather than in the loop or the
// I2S parser, so the one in-flight flash write never lands in a latency-
// critical path.
static volatile bool token_inflight_write_pending = false;
// #1781: set while the flush task writes it, so a token write on loop_oc can
// wait until the launch-edge write is neither staged nor running. The flush
// task changes both flags under token_pending_mux, and loop_oc reads them
// under it (tokenInflightWriteSettled). loop_oc stages the write outside the
// mux, which is safe because it is the only task that stages it and the one
// that reads the settle.
static volatile bool token_inflight_write_busy = false;
static uint8_t  token_pending_frame[kSnapFrameLen];
static bool     token_pending_have_frame = false;
// #1714: which edge staged it. An INITIALIZATION -> INFLIGHT edge is a launch
// or a restore, and is written only over a token that is not INFLIGHT already.
static TokenLaunchEdge::Stamp token_pending_stamp = TokenLaunchEdge::Stamp::Always;
static portMUX_TYPE token_pending_mux = portMUX_INITIALIZER_UNLOCKED;

// Runs on the Core-0 flush task; see the call site in flightlogFlushTaskHook.
static void tokenServiceInflightWrite()
{
    if (!token_inflight_write_pending) return;

    uint8_t frame[kSnapFrameLen];
    bool have;
    TokenLaunchEdge::Stamp stamp;
    portENTER_CRITICAL(&token_pending_mux);
    token_inflight_write_busy    = true;    // #1781: before the staged flag drops
    token_inflight_write_pending = false;
    have = token_pending_have_frame;
    if (have) memcpy(frame, token_pending_frame, kSnapFrameLen);
    stamp = token_pending_stamp;
    portEXIT_CRITICAL(&token_pending_mux);

    // #1714: the write sets the attempt count to zero. A restored flight must
    // not get that, so an edge that can be a restore reads the token first and
    // leaves one that is INFLIGHT already as it is. A launch edge needs no read
    // (token_launch_edge_policy.h).
    FlightToken cur = {};
    const bool cur_valid =
        stamp == TokenLaunchEdge::Stamp::UnlessInflight && tokenRead(cur);
    if (!TokenLaunchEdge::shouldWrite(stamp, cur_valid, cur.state))
    {
        ESP_LOGI("PWR", "#1714: flight token already INFLIGHT (attempts %u/%u) "
                        "-- a restored flight keeps its token as it is",
                 (unsigned)cur.attempts,
                 (unsigned)FlightTokenPolicy::kMaxPoweronRestores);
    }
    else
    {
        FlightToken t = {};
        t.state    = FlightTokenPolicy::kTokInflight;
        t.attempts = 0;                     // a new flight gets a full budget
        if (have) { memcpy(t.snap, frame, kSnapFrameLen); t.have_frame = 1; }
        const int64_t t0 = esp_timer_get_time();
        if (tokenWrite(t))
        {
            // #1659: the time says whether it was an append (~1-2 ms) or paid
            // for a sector erase (~60 ms), which the pad-time page turn exists
            // to stop. A launch that skipped PRELAUNCH had no page turn.
            ESP_LOGW("PWR", "#1176: flight token set INFLIGHT (carried frame %s, %lld us)",
                     have ? "yes" : "no", (long long)(esp_timer_get_time() - t0));
        }
        else
        {
            // Not fatal to the flight, but it means this flight cannot be
            // recovered from a power-loss reboot. Say so, rather than leaving
            // it to be discovered from a silent failure to come back.
            ESP_LOGE("PWR", "#1176: INFLIGHT token write FAILED — a power-loss "
                            "reboot will NOT recover this flight");
        }
    }
    portENTER_CRITICAL(&token_pending_mux);
    token_inflight_write_busy = false;
    portEXIT_CRITICAL(&token_pending_mux);
}

// #1781: the launch-edge write is neither staged nor running. Called on
// loop_oc, which is the only task that stages it, so once this says so no
// INFLIGHT write can start until loop_oc stages the next one.
static bool tokenInflightWriteSettled()
{
    portENTER_CRITICAL(&token_pending_mux);
    const bool settled = !token_inflight_write_pending && !token_inflight_write_busy;
    portEXIT_CRITICAL(&token_pending_mux);
    return settled;
}
// #846: set once the cache has actually been handed to the FC. The boot
// re-seed's once-marker is written on CONSUMPTION, not on seeding — a
// marker written at seed time would burn the flight's only chance if a
// second reset wiped the RAM cache before the FC ever asked.
static bool     snapshot_served = false;
// #846: a boot re-seed is marked consumed only once the FC has actually
// been served the frame (see snapshot_served). Until then these hold the
// identity to stamp into NVS.
static bool     snapshot_seed_pending_mark = false;
static uint32_t snapshot_seed_id = 0;
static uint32_t snapshot_seed_bytes = 0;
// #1717: the same for the cut-off flight found before the deferred scan
// (snapshot_reseed_policy.h): its identity, marked once the FC is served.
static bool     orphan_seed_pending_mark = false;
static SnapshotReseed::OrphanId orphan_seed_id;
// Serve-TTL: a snapshot older than the FC's MAX_FLIGHT_TIME is definitionally
// unrestorable — the flight would have timed out to LANDED — so serving it
// could only ever re-arm a grounded rocket (an FC WDT reset on the bench
// hours after a failed recovery must NOT get last flight's INFLIGHT back).
// Live 10 Hz frames refresh the stamp continuously, so an ACTIVE flight can
// never expire; only an abandoned cache does.
//
// TWO bounds, because cache age alone is not flight age: a frame re-seeded
// from NAND at boot has a fresh stamp but may describe an ancient flight, so
// the frame's OWN flight_elapsed_ms is bounded as well (past MAX_FLIGHT the
// FC's own timeout would already have forced LANDED). snapshotServable()
// applies both and gates the V7/V8 MRAM fallback too — that store has no
// clock of its own and, now that a failed recovery no longer clears it
// (#834-3), can hold an INFLIGHT frame indefinitely.
static constexpr uint32_t kSnapshotServeTtlMs = 1800000;  // = FC MAX_FLIGHT_TIME_CEILING_MS
static_assert(kSnapshotServeTtlMs == InflightRefusalPolicy::kMaxFlightTimeMs,
              "#1162: the snapshot serve-TTL and the silent-FC INFLIGHT hold "
              "bound the same flight");
static uint32_t snapshot_cache_ms = 0;                   // millis() at last write
// Guards the cache against a torn read: the I2S parser task (core 1, prio 6)
// writes it while loop_oc (prio 5) can be serving a GET from I2C ingress.
static portMUX_TYPE snapshot_cache_mux = portMUX_INITIALIZER_UNLOCKED;

// True when a 232-byte snapshot wire frame is fresh enough to hand back.
// `age_ms` is how long ago WE stored it (0 = unknown, e.g. the MRAM slot).
static bool snapshotServable(const uint8_t* frame, uint32_t age_ms)
{
    if (age_ms >= kSnapshotServeTtlMs) return false;
    FlightSnapshotData snap = {};
    memcpy(&snap, frame + 6, sizeof(snap));   // past SOF(4)+type+len
    if (snap.magic != FlightSnapshotData::MAGIC) return false;
    if (snap.rocket_state != (uint8_t)INFLIGHT) return false;   // a clear
    return snap.flight_elapsed_ms < kSnapshotServeTtlMs;
}

// #1717: on a boot that is resuming a flight (#825 rail restore, #1176 token),
// seed the RAM cache from its RTC copy (snapshot_rtc_copy.h): the newest frame
// the OC held before it reset, the pyro-start frame of #1760 included. Called
// once from setup, after the rail decision and before the parser task runs or
// the NAND log is looked at. Every other boot retires the copy, as the other
// stores are retired, so after setup it is either in the cache or gone; the
// parser task stores it afresh with each new frame.
static void seedSnapshotCacheFromRtcCopy()
{
    const bool recovery_context = boot_rail_restored || boot_token_restore;
    uint32_t   age_ms = 0;
    const bool aged = SnapshotRtcCopy::ageMs(snapshot_rtc, esp_rtc_get_time_us(), age_ms);
    const bool servable = aged && snapshotServable(snapshot_rtc.frame, age_ms);
    snapshot_rtc_verdict = SnapshotRtcCopy::verdict(recovery_context, aged, age_ms,
                                                    kSnapshotServeTtlMs, servable);
    if (snapshot_rtc_verdict == SnapshotRtcCopy::Verdict::Seed)
    {
        portENTER_CRITICAL(&snapshot_cache_mux);
        memcpy(snapshot_cache, snapshot_rtc.frame, kSnapFrameLen);
        snapshot_cache_valid = true;
        // the cache's serve TTL runs from when the frame was stored, not now
        snapshot_cache_ms = millis() - age_ms;
        portEXIT_CRITICAL(&snapshot_cache_mux);
        snapshot_rtc_seeded = true;
        ESP_LOGW("OC", "#1717: snapshot cache seeded from its RTC copy (%lu ms old) — "
                       "in-flight reboot recovery armed for the FC's ask",
                 (unsigned long)age_ms);
        return;
    }
    if (snapshot_rtc_verdict == SnapshotRtcCopy::Verdict::Over)
    {
        // The newest frame this OC held says the flight is over: the FC's
        // LANDED clear, or an in-flight frame past the serve TTL. The NAND
        // stores are older, so they decline too (snapshot_reseed_policy.h).
        ESP_LOGW("OC", "#1717: RTC snapshot copy (%lu ms old) is not a servable in-flight "
                       "frame — the flight is over; no older store will be served",
                 (unsigned long)age_ms);
    }
    else if (aged)
    {
        ESP_LOGI("OC", "#1717: RTC snapshot copy retired (this boot is not resuming a flight)");
    }
    SnapshotRtcCopy::retire(snapshot_rtc);
}

// The rocket state a snapshot wire frame carries.
static uint8_t snapshotFrameState(const uint8_t* frame)
{
    FlightSnapshotData snap = {};
    memcpy(&snap, frame + 6, sizeof(snap));   // past SOF(4)+type+len
    return snap.rocket_state;
}

// The V7/V8 MRAM slot read back as neither empty (the zeros a #1176
// retirement writes) nor a snapshot (its magic): bytes that may be a torn
// flight frame, which the OC never answers "no flight" over
// (snapshot_answer_policy.h).
static bool snapshotSlotGarbled(const uint8_t* frame)
{
    FlightSnapshotData snap = {};
    memcpy(&snap, frame + 6, sizeof(snap));   // past SOF(4)+type+len
    if (snap.magic == FlightSnapshotData::MAGIC) return false;
    for (size_t i = 0; i < kSnapFrameLen; ++i)
    {
        if (frame[i] != 0) return true;
    }
    return false;
}

// Stage the explicit "no flight in progress" answer to GET_FLIGHT_SNAPSHOT
// (snapshot_answer_policy.h). Kept out of processFrame() so its ~460 B of
// locals never sit on the I2S parser task's stack, which holds processFrame()'s
// frame twice over during a batch unpack (#1485); the ask only ever arrives
// over the I2C ingress.
static __attribute__((noinline)) void stageNoFlightAnswer()
{
    FlightSnapshotData none = flight_snapshot_answer::noFlightPayload();
    none.crc32 = snapshotCrc(none);
    uint8_t frame[kSnapFrameLen];
    size_t frame_len = 0;
    if (TR_I2C_Interface::packMessage(SNAPSHOT_MSG,
                                      reinterpret_cast<const uint8_t*>(&none),
                                      sizeof(none), frame, sizeof(frame),
                                      frame_len) &&
        frame_len == kSnapFrameLen)
    {
        if (i2c_interface.writeToSlave(frame, frame_len, 0) > 0) staged_out_command = 0U;
        ESP_LOGI("OC", "[RECOVERY] FC asked for a flight snapshot: no flight "
                       "in progress, answered so");
    }
    else
    {
        ESP_LOGE("OC", "[RECOVERY] could not pack the no-flight answer (%u B) — "
                       "sending no reply",
                 (unsigned)frame_len);
    }
}
// #825: false after a boot rail restore — our reset wiped the commanded
// camera state while the FC (kept alive by the restored rail) may still be
// recording, so the explicit-state dedup below must forward the first
// command instead of "already OFF, ignoring" it. True everywhere else.
static bool camera_state_known = true;              // Power rail state — starts OFF
// #1154 item 4: last FCS_CAMERA_ENGAGED seen from the FC, so the adoption in
// the FC_STATUS_MSG handler can key on the FALLING edge rather than the level.
// Level would be wrong: a camera command takes up to ~1 s to clear the FC
// dispatch queue, and for that whole window the FC honestly reports "not
// engaged" — a level test would clear the very request the operator just made.
static bool fc_camera_engaged_prev = false;
// When the last FC_STATUS_MSG arrived (millis), so a flag from an FC that has
// since gone silent is not trusted (fcCameraEngagedNow).
static uint32_t fc_status_last_ms = 0;
// #1409: the V10/V11's hold-up cap as the flight computer reads it, from the
// last FC_STATUS_MSG: FcScapReport << 16 | scap_mv, and when it arrived.
// Written by processFrame (the I2S parse task or loop_oc), read by
// serviceHoldup (loop_oc), hence atomics; a reading and a time from two
// different frames are 200 ms apart and harmless.
static std::atomic<uint32_t> fc_scap_report{0};
static std::atomic<uint32_t> fc_scap_rx_ms{0};
// The gnss-sdr-dev board's IMU aiding, from the last FC_STATUS_MSG's flags
// (FCS_GNSS_IMU_*, a SensorHealthState; 0 from an FC without the board or an
// image from before it), for the apps' dot ("gi"). Written by processFrame,
// read by the telemetry builders (fcGnssImuNow), hence atomic.
static std::atomic<uint8_t> fc_gnss_imu{0};
// And why that dot is not green, from the same frame (v4's gnss_imu_why, an
// FCS_GNSS_IMU_WHY_* code; 0 none, or an FC image from before v4), for the
// apps' line under the dots ("gw"). Read by fcGnssImuWhyNow.
static std::atomic<uint8_t> fc_gnss_imu_why{0};
// What the receiver tracks, fix or no fix, from the same frame (v5's
// gnss_tracked and gnss_cn0_max as one word, gnssTrackWord;
// GNSS_TRACK_UNKNOWN from a receiver whose driver gives no count, or an FC
// image from before v5), for the apps' line while there is no fix ("gt").
// Read by fcGnssTrackNow.
static std::atomic<uint16_t> fc_gnss_track{GNSS_TRACK_UNKNOWN};
// #1755: an AUTO mounting's pad confirmation, from the last FC_STATUS_MSG's
// flags (FCS_MOUNT_*, a SensorHealthState; 0 on a manual code, off the pad,
// or from an FC image from before it), for the apps' "Mounting" dot ("mo").
// Written by processFrame, read by the telemetry builders (fcMountNow).
static std::atomic<uint8_t> fc_mount{0};
// Why the FC's navigation filter started without GNSS, from the same frame
// (v7's no_gnss_why, an FCS_NO_GNSS_WHY_* code; 0 when it did not, or from an
// FC image from before v7), for the apps ("fs" bits 11-12) and the LoRa SLOW
// frame.  Written by processFrame, read by the telemetry builders
// (fcNoGnssWhyNow).
static std::atomic<uint8_t> fc_no_gnss_why{FCS_NO_GNSS_WHY_NONE};

// The gnss-sdr-dev board's IMU aiding as the FC last reported it, while that
// report is recent (as fcCameraEngagedNow, below); 0 (not sent to the apps) otherwise.
static uint8_t fcGnssImuNow()
{
    if ((millis() - fc_status_last_ms) >= 1500U) return 0;
    return fc_gnss_imu.load(std::memory_order_relaxed);
}

// Why the GNSS IMU dot is not green, as the FC last reported it, while that
// report is recent and the dot amber or red (fcGnssImuNow); 0 (not sent to the
// apps) otherwise. State and reason are two atomics, so a frame landing between
// a builder's loads pairs one FC_STATUS's state with the next one's reason: for
// one telemetry frame at most, the other colour's line, or the colour's own.
static uint8_t fcGnssImuWhyNow()
{
    const uint8_t gi = fcGnssImuNow();
    if (gi != SH_DEGRADED && gi != SH_BAD) return 0;
    return fc_gnss_imu_why.load(std::memory_order_relaxed);
}

// What the receiver tracks as the FC last reported it, for the apps ("gt"):
// its word while that report is recent and the receiver has no fix;
// GNSS_TRACK_UNKNOWN (not sent) otherwise (gnssTrackForApps: with a fix the
// count of satellites in it says the receiver hears, and that frame has no
// room). have_fix is the fix record's own word (gnssTrackHaveFix).
static uint16_t fcGnssTrackNow(bool have_fix)
{
    if ((millis() - fc_status_last_ms) >= 1500U) return GNSS_TRACK_UNKNOWN;
    return gnssTrackForApps(fc_gnss_track.load(std::memory_order_relaxed), have_fix);
}

// The mounting's pad confirmation as the FC last reported it, while that
// report is recent; 0 (not sent to the apps: N/A, never a stale OK) otherwise.
static uint8_t fcMountNow()
{
    if ((millis() - fc_status_last_ms) >= 1500U) return 0;
    return fc_mount.load(std::memory_order_relaxed);
}

// Why the navigation filter started without GNSS as the FC last reported it,
// while that report is recent; 0 (the apps then say no reason) otherwise.  It
// goes with the health word's SH_GNSS_ABSENT, which rides another frame, so for
// up to one FC_STATUS (200 ms) after a start one can be there without the other.
static uint8_t fcNoGnssWhyNow()
{
    if ((millis() - fc_status_last_ms) >= 1500U) return FCS_NO_GNSS_WHY_NONE;
    return fc_no_gnss_why.load(std::memory_order_relaxed);
}
static bool peripherals_initialized = false; // Deferred init for peripherals behind PWR_PIN
// #1228: the flight-logger half of initPeripherals() has a life of its own.
// peripherals_initialized says the radio and the FC link are up; oc_logger_ok
// says TR_LogToFlash::begin() succeeded. Since #1132 the first no longer
// implies the second, and since #1228 a second initPeripherals() call with the
// first true and the second false re-enters ONLY the logging half. The two
// stamps are loop_oc's bookkeeping for LoggerRetryPolicy: retries taken, and
// the millis() before which the next one is not due.
static bool     oc_logger_ok            = false;
static uint8_t  oc_logger_retries_spent = 0;
static uint32_t oc_logger_retry_due_ms  = 0;

// ==========================================================================
// SECTION: LoRa frequency lock and channel hopping
// ==========================================================================
// Frequency is locked once the rocket enters flight (issue #71).  Any
// Cmd 10 uplink received in flight is ignored, and the slow-rendezvous
// recovery cycle is suppressed — we cannot afford to leave the operating
// frequency mid-flight, and momentary silence during flight is usually
// an SNR dip, not real divergence.
//
// The transition logic itself is pure and lives in the shared header
// (computeFreqLockForFlight) so both the rocket and base station follow
// identical, unit-tested rules.
static bool freq_locked_for_flight = false;

static inline void updateFreqLockFromState(RocketState s)
{
    freq_locked_for_flight = computeFreqLockForFlight(freq_locked_for_flight, s);
}

// ----------------------------------------------------------------------------
// Per-packet channel-hop state (issues #40 / #41, phase 2a)
// ----------------------------------------------------------------------------
// hop_active_       = true once we've started hopping (PRELAUNCH/INFLIGHT).
// hop_idx_          = index into the channel table of the next scheduled
//                     frame's channel (where the radio sits between
//                     frames: the schedule's channel one period on).
//                     Meaningless while inactive.
// hop_stepper_      = this rocket's position in its network's hop order
//                     (LoraHopSchedule.h) and the start-of-hopping frames
//                     still to send.  The position advances once per
//                     500 ms transmit period, counted from the time between
//                     frame attempts, whether or not a frame went out, so
//                     the base station can tell where the rocket is from
//                     time alone (several-rocket hopping, decided
//                     2026-12-10).  Start-of-hopping frames: #150 bench
//                     finding — a SINGLE bootstrap frame carried the whole
//                     BS handoff, and three independent BS-deaf windows ate
//                     it on the bench (its cmd-17 mirror-retry train, a
//                     heartbeat TX, and a recovery reconfigure racing the
//                     transition) — so every (re)start sends
//                     LORA_HOP_BOOTSTRAP_FRAMES of them on lora_freq_mhz at
//                     the fixed-channel power.  Like every hopping frame,
//                     each names the schedule's channel one period on, so
//                     any one of them tells the BS where the rocket will be.
// lora_hop_tx_pick_ = the hopping power the user picked (uplink cmd 18), while
//                     lora_hop_tx_picked_; else the region's maximum
//                     (hopTxDbmNow).  RAM only: a power-on or a change of
//                     region starts again at the maximum.
// hop_needs_retune_ = a retune is owed (e.g. just transitioned, or just
//                     finished a TX and need to step to the next channel).
//                     Honoured at the top of serviceLoRa as soon as the
//                     radio is idle (canSend()).
//
// The channel order is a pseudo-random permutation of the table keyed by
// network_id (loraHopOrderBuild), so two base stations' networks at one
// field hop independently.  Rockets and base stations must be flashed
// together: both ends build the order.
static bool    hop_active_        = false;
static uint8_t hop_idx_           = 0;
static LoraHopStepper hop_stepper_;      // counts on every frame attempt, hopping or not
static int8_t  lora_hop_tx_pick_   = 0;
static bool    lora_hop_tx_picked_ = false;
static bool    hop_needs_retune_  = false;
// The network's hop order over the effective skip mask; defined below
// network_id, which it is keyed by.
static const LoraHopOrder* hopOrder();
static inline int8_t hopTargetTxDbm();
static inline int8_t loraOneChannelTxDbm();

// #1147 item 2: true while the slow-rendezvous state machine has the radio
// parked (on the rendezvous channel AND the rendezvous modulation).  Declared
// here because serviceLoRa() runs long before rendezvous_state is defined;
// see the definition next to that state machine.
static bool rendezvousOwnsRadio();
// True during a slow-rendezvous visit (the radio parked on the rendezvous
// preset for a window).  serviceLoRaUplink reads it before it runs an uplink
// (a cmd 10 retunes the radio) to decide whether the base station was heard
// on rendezvous; rendezvousAdoptMeetingPoint() then keeps the rocket there.
// Both are defined with the state machine.
static bool rendezvousVisiting();
static void rendezvousAdoptMeetingPoint();
// Link mode (#106 origin, user-facing since #150): when true, hopping is
// suppressed even in PRELAUNCH/INFLIGHT/LANDED and we stay on
// lora_freq_mhz.  Set by the BS via LORA_CMD_SET_HOP_DISABLED (cmd 17),
// driven by the app's Fixed/Hopping link-mode picker.  NVS-backed so the
// setting survives reboot.  Both sides must agree; the BS keeps its own
// copy, mirrors changes here, and re-pushes on evidence of a mismatch.
// The NVS default is hopping (0) since 2026-12-10 (LORA_HOP_DEFAULT_VERSION).
// Initialized true so the window between boot and the NVS load never hops.
static bool    lora_hop_disabled  = true;

// The one-time move to hopping (loraHopDefaultMigrate in
// RocketComputerTypes.h), with its log line.  Both NVS loads call it; the
// second call does nothing.
static void loraHopDefaultMigrateLogged(Preferences& p)
{
    if (loraHopDefaultMigrate(p))
    {
        ESP_LOGW("CFG", "Link mode: hopping is the default now -- moved this board "
                        "off Fixed Channel once (a Fixed choice made later sticks)");
    }
}

// LoRa transmit mute — the user-facing "LoRa off" mode.  When true the OC
// makes NO transmission of any kind: no 2 Hz telemetry, no name beacon, and
// no hop schedule (updateHopFromState folds this in, so hopping is forced
// off and the radio returns to lora_freq_mhz).  The RECEIVER stays up:
// serviceLoRaUplink keeps listening and the slow-rendezvous cycle keeps
// visiting the factory channel, both of which are RX-only, so a muted rocket
// is still reachable from the base station and can be un-muted over the air.
// That listening path is the entire reason this is a TX mute and not a radio
// power-down.
//
// NVS-backed ("lora" namespace, key "txdis") so the setting survives reboot.
// It is deliberately on the schema-versioned namespace that gets WIPED on a
// version bump: the wipe direction is TX back ON, which is the safe way to
// lose this setting.  Initialized false so the window between boot and the
// NVS load can never suppress telemetry.
static bool    lora_tx_disabled   = false;

// LoRa region (LoraRegion.h; profiles in tools/lora_regions/regions.json).
// The rocket leads. Its own GNSS fix sets the region once per power-on (three
// good fixes over a minute, outside border cells) and the region is then held
// until power-off: a border crossing never changes it, and nothing changes in
// flight. Until that fix the rocket uses the user's override (cmd 85), else
// the phone's region (BLE cmd 86), else the region it used last (NVS
// "lregion"). With none of those it makes NO transmission; the receiver stays
// up, on LORA_NO_REGION_RX_MHZ, but only the app over BLE reaches it (cmd 85
// or 86 gives it a region): a base station never transmits there. The region picks the rendezvous preset, the hop table, the
// default power (the region's limit) and the hourly airtime meter.
static LoraRegionLatch  lora_region_latch;
static LoraKeptChannel  lora_kept;                         // IREC's assigned channel (LoraKeptChannel.h)
static bool             lora_region_booted      = false;   // NVS read once per power-on
static Preferences      lora_region_prefs;                 // its own namespace: the "lora" one is wiped on a schema bump
static LoraAirtimeMeter lora_airtime;                      // airtime per hour, where the region limits it
static uint32_t         lora_airtime_last_tx_ms = 0;
static bool             lora_airtime_any_tx     = false;
static uint32_t         lora_region_held_log_ms = 0;       // rate-limits the "transmit held" log
static bool             lora_pad_full_rate      = false;   // the user's pad rate override (cmd 87); RAM only (#2032)

// May a transmission of toa_ms go now? No region: never. A region with an
// hourly airtime limit: the meter decides (loraTelemetryAirtimeAllow). In
// flight nothing is held for airtime; on the ground a flight's worth stays in
// reserve and sends are spaced so the pad's share lasts the hour, unless the
// user set Full rate on the pad (cmd 87). Landed, at least one frame every
// 10 s (LORA_LANDED_MAX_GAP_MS), even with the hour spent.
static bool lora_region_lbt_missing = false;   // the region needs listen before talk; this radio path has none

static bool loraRegionTxGate(uint32_t now_ms, uint32_t toa_ms, bool beacon = false)
{
    const LoraRegionProfile* rp = loraActiveRegion();
    if (rp == nullptr) return false;
    if (lora_region_lbt_missing) return false;
    if (!loraRegionSendTimeOk(rp, toa_ms)) return false;
    if (lora_airtime.budget_ms == 0) return true;
    const bool in_flight = (latest_rocket_state == INFLIGHT);
    // #2029: the landed floor (a frame every 10 s, even with the hour spent)
    // is for telemetry, which says where the rocket is. A name beacon that
    // took it pushed the next position 20 s or more out; it goes only under
    // the pad rule.
    const bool landed    = (latest_rocket_state == LANDED) && !beacon;
    // Average airtime per second of the telemetry pattern at this modulation:
    // five FAST frames to one SLOW, LORA_TX_RATE_HZ of them a second.
    const uint32_t fast = loraTimeOnAirMs(SIZE_OF_LORA_FAST, lora_sf, lora_bw_khz,
                                          lora_cr, config::LORA_PREAMBLE_LEN);
    const uint32_t slow = loraTimeOnAirMs(SIZE_OF_LORA_SLOW, lora_sf, lora_bw_khz,
                                          lora_cr, config::LORA_PREAMBLE_LEN);
    const uint32_t per_s   = (5u * fast + slow) * config::LORA_TX_RATE_HZ / 6u;
    const uint32_t reserve = loraAirtimeFlightReserveMs(lora_airtime.budget_ms, per_s);
    uint32_t min_gap = 0;
    if (!loraTelemetryAirtimeAllow(lora_airtime, now_ms, toa_ms, in_flight, landed, lora_pad_full_rate,
                                   reserve, &min_gap)) return false;
    if (!in_flight && lora_airtime_any_tx &&
        (uint32_t)(now_ms - lora_airtime_last_tx_ms) < min_gap) return false;
    return true;
}

// The user's region override (BLE or relayed uplink cmd 85); defined with the
// rest of the region code after the rendezvous section.
static bool applyLoraRegionOverride(uint8_t code, const char* src);
static void loraKeptOnUplink(bool heard_on_visit);
// The user's pad rate override (BLE or relayed uplink cmd 87).
static bool applyLoraPadFullRate(bool full, const char* src);

// Every transmission that went: the meter counts it.
static void loraRegionTxRecord(uint32_t now_ms, uint32_t toa_ms)
{
    if (lora_airtime.budget_ms != 0) loraAirtimeRecord(lora_airtime, now_ms, toa_ms);
    lora_airtime_last_tx_ms = now_ms;
    lora_airtime_any_tx     = true;
}

// Why a transmission did not go, at most every 30 s in the log.
static void loraRegionLogHeld(uint32_t now_ms)
{
    if (lora_region_held_log_ms != 0 && (uint32_t)(now_ms - lora_region_held_log_ms) < 30000) return;
    lora_region_held_log_ms = now_ms ? now_ms : 1;
    if (loraActiveRegion() == nullptr)
        ESP_LOGW("LORA", "[REGION] transmit held: no region (waiting for a GNSS fix, the "
                         "phone's region or a region picked in the app); still listening");
    else if (lora_region_lbt_missing)
        ESP_LOGW("LORA", "[REGION] transmit held: %s needs listen before talk, which this "
                         "radio path cannot do", loraRegionId(g_lora_active_region));
    else if (loraActiveRegion()->max_send_ms != 0)
        ESP_LOGI("LORA", "[REGION] transmit held: %s airtime limit or a send over %u ms",
                 loraRegionId(g_lora_active_region), (unsigned)loraActiveRegion()->max_send_ms);
    else
        ESP_LOGI("LORA", "[REGION] transmit held: %s airtime limit (%lu of %lu ms this hour)",
                 loraRegionId(g_lora_active_region),
                 (unsigned long)loraAirtimeUsedMs(lora_airtime, now_ms),
                 (unsigned long)lora_airtime.budget_ms);
}

// #150 bench finding (2026-07-15): when the BS mirrors a cmd-17 ENABLE it
// fires an 8 x 100 ms blind retry train and is deaf (half-duplex TX) for
// most of that window.  Activating the hop immediately on first-retry
// receipt made the bootstrap packet collide with retries 2-8: the BS
// missed it and the link sat dark for ~60 s until the fallback visit
// healed it.  Defer activation past the train so the bootstrap lands on
// a listening BS.  0 = no deferred enable pending.  (A disable cancels
// the defer; a state transition during the window may still activate
// early via updateHopFromState — rare and self-healing.)
static constexpr uint32_t HOP_ENABLE_DEFER_MS = 1500;
static uint32_t hop_enable_apply_at_ms = 0;

// Hop-silence rendezvous fallback state (#40 / #41 phase 2b).
// Definitions of HOP_FALLBACK_*_MS constants and the serviceHopFallback()
// function live further down with the other rendezvous machinery.
enum class HopFallbackState : uint8_t {
    NORMAL,
    VISITING_RENDEZVOUS,
    PAUSED_FOR_SCAN,        // BS-coordinated cmd 16 pause (#90)
};

static HopFallbackState hop_fallback_state          = HopFallbackState::NORMAL;
static uint32_t         hop_fallback_phase_start_ms = 0;
static uint32_t         hop_active_entered_ms       = 0;
static uint32_t         hop_session_uplink_count    = 0;  // resets each hop session
static uint32_t         hop_pause_until_ms          = 0;  // wall-clock deadline for PAUSED_FOR_SCAN

// Channel-set state pushed by the BS via LORA_CMD_CHANNEL_SET (#40 / #41
// phase 3).  Rendezvous freq is no longer scan-selected (it's compile-
// time fixed per region, loraRendezvousMHz(), on both sides — see
// #105 for why); only the skip-mask is pushed via cmd 15 now.  skip_mask_
// is consulted in the per-packet next_channel_idx advance so the hop
// sequence skips noisy channels.
static uint8_t skip_mask_[LORA_SKIP_MASK_MAX_BYTES] = {0};
static uint8_t skip_mask_n_        = 0;        // 0 = no mask (all active)
static float   channel_set_bw_khz_ = 0.0f;     // BW the mask was built for
// #2014: a list taken in flight is saved to NVS after the flight
// (serviceChannelSetSave), not on the loop that is sending its frames.
static bool    chset_save_owed_    = false;

// Tracks whether the radio is currently in RX mode.  Forward-declared
// here so updateHopFromState() (just below) can reset it cleanly when
// we exit a rendezvous visit.  Initialized at file scope further down
// alongside the other LoRa-stats vars.
static bool lora_in_rx_mode = false;

// #150: packets-per-channel dwell for the CURRENT modulation, derived from
// real airtime so the FCC occupancy bound holds at every preset.  0 means
// hopping is not permitted at this (sf, bw, cr) and every hop entry point
// below refuses to start.  Uses the link gate (not the raw config
// function): CR-only changes are unverifiable over the air, so hopping is
// only offered at the factory CR — see loraHopDwellForLink.
static inline uint8_t currentHopDwell()
{
    return loraHopDwellForLink(lora_sf, lora_bw_khz, SIZE_OF_LORA_BUDGET, lora_cr);
}

// The link mode in force: hopping picked (the default since 2026-12-10) at a
// region and modulation that may hop.  What "lhd" and the region-limit
// readbacks report, so a region without hop bands reads as Fixed Channel.
// The base station's hopFollowEnabled() is the same test.
static inline bool hopModeEffective()
{
    return !lora_hop_disabled && currentHopDwell() > 0;
}

// #150: effective skip mask for the hop schedule = the cmd-15 noise mask
// (when valid for the current BW) + the implicit home-channel skip
// (loraApplyHomeChannelSkip — keeps transition packets on lora_freq_mhz
// from stacking with a scheduled visit to the same frequency inside one
// FCC window).  `buf` must hold LORA_SKIP_MASK_MAX_BYTES.
static const uint8_t* effectiveHopMask(uint8_t* buf, uint8_t n_channels)
{
    const bool mask_valid = (skip_mask_n_ == n_channels &&
                              channel_set_bw_khz_ == lora_bw_khz);
    if (mask_valid) memcpy(buf, skip_mask_, LORA_SKIP_MASK_MAX_BYTES);
    else            memset(buf, 0, LORA_SKIP_MASK_MAX_BYTES);
    (void)loraApplyHomeChannelSkip(buf, lora_bw_khz, lora_freq_mhz);
    return buf;
}

static inline void updateHopFromState(RocketState s)
{
    // Fixed-frequency mode (#106/#150 link mode) stays on lora_freq_mhz
    // for every state.  #150 also refuses to hop when the current
    // modulation can't fit a dwell visit inside the FCC occupancy budget
    // (currentHopDwell() == 0, e.g. BW125 @ SF9+).
    // A muted radio must not hop: the BS follows the schedule by decoding our
    // packets, so hopping without transmitting just walks the receiver away
    // from the channel the BS is calling on — the one path left for lifting
    // the mute.  Folding it in here (rather than gating the hop service) also
    // gets the ON→OFF branch below for free, which retunes back to
    // lora_freq_mhz and unwinds a rendezvous visit in progress.
    const bool want_active = !lora_tx_disabled && !lora_hop_disabled &&
                             currentHopDwell() > 0 &&
                             shouldHopInState(s);
    if (want_active && !hop_active_)
    {
        // OFF → ON.  Start-of-hopping frames go out on lora_freq_mhz at the
        // one-channel power (loraOneChannelTxDbm), each announcing the
        // schedule-entry channel,
        // so the BS can catch ANY one of them and park where we'll arrive
        // (see hop_stepper_).
        hop_active_              = true;
        loraHopStepperStart(&hop_stepper_);
        hop_idx_                 = loraHopStepperNextChannel(&hop_stepper_, hopOrder());
        hop_needs_retune_        = true;  // lora_freq_mhz at the start-of-hopping power
        hop_active_entered_ms    = millis();
        hop_session_uplink_count = 0;
        hop_fallback_state       = HopFallbackState::NORMAL;
        ESP_LOGI("OC", "[HOP] Active: %u start frame(s) on %.2f MHz at %d dBm, then schedule "
                       "(%u of %u channels at BW=%.0f kHz, network %u order, step %lu)",
                 (unsigned)hop_stepper_.bootstrap_left,
                 (double)lora_freq_mhz, (int)hopTargetTxDbm(),
                 (unsigned)hopOrder()->n_active, (unsigned)loraChannelCount(lora_bw_khz),
                 (double)lora_bw_khz, (unsigned)hopOrder()->network_id,
                 (unsigned long)hop_stepper_.step);
    }
    else if (!want_active && hop_active_)
    {
        // ON → OFF (e.g. INFLIGHT → LANDED): leave the table and return
        // to the static configured channel so recovery / ground comms
        // resume on a known frequency.  If we were mid-rendezvous-visit,
        // come out of that first so the radio ends up with the saved
        // modulation, not the rendezvous one.
        if (hop_fallback_state == HopFallbackState::VISITING_RENDEZVOUS)
        {
            (void)lora_comms.reconfigure(lora_freq_mhz, lora_sf, lora_bw_khz,
                                          lora_cr, loraOneChannelTxDbm());
            (void)lora_comms.startReceive();
            lora_in_rx_mode = true;
            hop_fallback_state = HopFallbackState::NORMAL;
        }
        else if (hop_fallback_state == HopFallbackState::PAUSED_FOR_SCAN)
        {
            // We're already on lora_freq_mhz with the operating preset
            // (cmd 16 reconfigured us there).  No radio-side cleanup
            // needed — just clear the pause state.
            hop_fallback_state = HopFallbackState::NORMAL;
            hop_pause_until_ms = 0;
        }
        hop_active_         = false;
        hop_stepper_.bootstrap_left = 0;
        hop_needs_retune_   = true;   // lora_freq_mhz, at the one-channel power
        ESP_LOGI("OC", "[HOP] Inactive: returning to %.2f MHz", (double)lora_freq_mhz);
    }
}

// The radio belongs on a hop channel: hopping, past the start-of-hopping
// frames, and not paused or visiting.  Bootstrap packets, PAUSED_FOR_SCAN
// (#90), and inactive all stay on lora_freq_mhz; the active steady state uses
// the channel table for the current BW.
static inline bool hopOnHopChannel()
{
    return hop_active_ && !loraHopStepperInBootstrap(&hop_stepper_) &&
           hop_fallback_state == HopFallbackState::NORMAL &&
           loraChannelMHz(lora_bw_khz, hop_idx_) > 0.0f;   // empty table (BW invalid): static
}

// Frequency the radio should currently be tuned to, given the hop state.
static inline float hopTargetFreqMHz()
{
    return hopOnHopChannel() ? loraChannelMHz(lora_bw_khz, hop_idx_) : lora_freq_mhz;
}

// The hopping power in force: the user's pick (cmd 18) or the region's maximum.
static inline int8_t hopTxDbmNow()
{
    return loraHopTxDbm(loraActiveRegion(), lora_hop_tx_picked_, lora_hop_tx_pick_);
}

// The power for a frame on one channel (lora_freq_mhz) in the link mode in
// force: Fixed Channel, lora_tx_power; Hopping, the hopping power but never
// above the region's one-channel default (loraFrameTxDbm, decided 2026-12-11).
static inline int8_t loraOneChannelTxDbm()
{
    return loraFrameTxDbm(loraActiveRegion(), hopModeEffective(), /*on_hop_channel=*/false,
                          lora_tx_power, hopTxDbmNow());
}

// Transmit power for the hop state: the hopping power on a hop channel, the
// one-channel power on lora_freq_mhz (the start-of-hopping frames, READY, a
// scan pause, hopping off).
static inline int8_t hopTargetTxDbm()
{
    return loraFrameTxDbm(loraActiveRegion(), hopModeEffective(), hopOnHopChannel(),
                          lora_tx_power, hopTxDbmNow());
}

// ==========================================================================
// SECTION: Cached configuration (NVS <-> FC <-> app)
// ==========================================================================
// Servo/PID config cache (mirrored from FlightComputer for BLE readback)
static int16_t cfg_servo_bias1 = 0;
static int16_t cfg_servo_hz    = 50;
static int16_t cfg_servo_min   = 1000;
static int16_t cfg_servo_max   = 2000;
// #1727: the FC's compiled gains (flight_computer config.h KP..MAX_CMD), what
// it flies with nothing stored or a stored set refused; they were RP IV's
// 0.04 / 0.001 / 0.0003, which the FC dropped at #267, so a rocket never sent
// a PID config read back gains it was not flying.
// tests/unit/test_roll_command_wiring.py holds the two together.
static float   cfg_pid_kp  = 0.12f;
static float   cfg_pid_ki  = 0.01f;
static float   cfg_pid_kd  = 0.0f;
static float   cfg_pid_min = -20.0f;
static float   cfg_pid_max = 20.0f;
static bool    cfg_servo_enabled = true;
// #1149 item 2: BMP samples rejected by the shared pressure band. Mirrors the
// FC's dbg_bmp_bad_reads so a link or sensor fault is countable at both ends.
static uint32_t oc_bmp_bad_reads = 0;
// #1147 items 8/9: BLE commands refused because the rocket is INFLIGHT. The
// LoRa path has counted these since #383 (uplink_inflight_refusals); the BLE
// path had no refusals to count.
static uint32_t ble_inflight_refusals = 0;
static bool    cfg_gain_sched   = true;
static bool    cfg_use_angle_ctrl = false;
static uint16_t cfg_roll_delay_ms  = 0;
// Control-authority speed gate (m/s) cached for config readback.  0 = gate off
// (time delay only), which is also what a legacy 16-byte cmd-31 push means.
static float   cfg_roll_min_speed = 0.0f;
// #253: cached roll-control gains for config readback.  <=0 means "firmware
// default" (mirrors the FC's apply semantics for these fields) — the app shows
// its own default in that case.  Written by cacheRollControlConfig on every
// cmd-31 push (the full struct passes through since #387), persisted
// in the "roll" NVS namespace, surfaced via sendCurrentConfig.
static float   cfg_rate_cap_dps  = 0.0f;
static float   cfg_kp_angle      = 0.0f;
static float   cfg_iwind_dps     = -1.0f;  // <0 = firmware default (0 means "disabled")
static bool    cfg_flight_stabilization_en  = false;
static uint8_t cfg_camera_type  = CAM_TYPE_RUNCAM;  // default: RunCam
static inline const char* cameraTypeName(uint8_t t)
{
    return t == CAM_TYPE_GOPRO ? "GoPro" : t == CAM_TYPE_RUNCAM ? "RunCam" : "None";
}

// IMU mounting orientation setting (#phase3): IMU_ORIENT_AUTO lets the
// FC's pad-gravity detect drive the mapping; 0..23 pins a manual code.
// NVS-persisted so a manual roll clocking survives power cycles.
static uint8_t cfg_imu_orient = IMU_ORIENT_AUTO;

// Stage the orientation setting as a two-phase config command to the FC
// (same shape as camera/servo config).  Called from the BLE handler and
// from the status-query self-heal when an FC reboot dropped a MANUAL
// setting back to auto.
static void stageImuOrientConfig()
{
    ImuOrientConfigData cfg;
    cfg.setting = cfg_imu_orient;
        setPendingCommandWithConfig(ORIENT_CONFIG_PENDING, ORIENT_CONFIG_MSG, &cfg, sizeof(cfg));
}

// IMU logging rate setting (BLE cmd 67).  Cached here for app readback and
// re-push on connect; the FC persists it in its own NVS and re-applies at
// boot, so no status-query self-heal is needed (unlike orientation).
// IMU_RATE_DYNAMIC (the default) is a MODE, not a rate — the OC only relays
// it; the step-down at deployment is entirely the FC's business.
static uint16_t cfg_imu_rate = IMU_RATE_DYNAMIC;
// #1485: the board's limit, reported to the apps as "irmax" so they offer the
// 8k rates only where the FC can fly them. The FC derives the same number for
// the same board (test_imu_rate_board_parity).
static_assert(imuRateValid(config::IMU_RATE_MAX_HZ), "IMU_RATE_MAX_HZ must be an ODR step");
static_assert(imuRateSettingValid(IMU_RATE_DYNAMIC, config::IMU_RATE_MAX_HZ),
              "the default IMU logging rate must fit every board");

static void stageImuRateConfig()
{
    ImuRateConfigData cfg;
    cfg.rate_hz = cfg_imu_rate;
        setPendingCommandWithConfig(IMU_RATE_CONFIG_PENDING, IMU_RATE_CONFIG_MSG, &cfg, sizeof(cfg));
}

// GNSS log setting (BLE cmd 79): every SBF block of a mosaic-G5 in the log
// (DETAILED, the default) or the REDUCED set, which lets the IMU fly 8k.
// Kept like the IMU rate: cached here for the readback ("glog") and for the
// IMU limit the apps' menus follow (imuRateMaxNow), relayed to the FC, which
// keeps its own copy in NVS and applies it at boot.
static uint8_t cfg_gnss_log = GNSS_LOG_DETAILED;

static void stageGnssLogConfig()
{
    GnssLogConfigData cfg;
    cfg.setting = cfg_gnss_log;
    setPendingCommandWithConfig(GNSS_LOG_CONFIG_PENDING, GNSS_LOG_CONFIG_MSG, &cfg, sizeof(cfg));
}

// GNSS antenna offset (BLE cmd 81): where the antenna sits from the FC's IMU,
// in the board's own frame, or unknown (the default). Kept like the GNSS log:
// cached here, relayed to the FC, which keeps its own copy in NVS and applies
// it on the ground. The readback ("antk", "antx", "anty", "antz") serves the
// FC's own copy from its config report once the FC has taken what was sent
// and remembers a setting, and this cache until then (antennaReadback,
// antenna_readback_policy.h); an FC that reports none of its own is sent it
// again. loop_oc writes it (cmd 81) while the I2S parser task reads it (the
// config report's comparison and self-heal), so every access goes through the
// mux: a torn copy would pass antennaOffsetValid and could be sent to the FC.
static AntennaOffsetConfigData cfg_antenna = {};
static portMUX_TYPE cfg_antenna_mux = portMUX_INITIALIZER_UNLOCKED;
static AntennaOffsetConfigData antennaCache()
{
    portENTER_CRITICAL(&cfg_antenna_mux);
    const AntennaOffsetConfigData a = cfg_antenna;
    portEXIT_CRITICAL(&cfg_antenna_mux);
    return a;
}
static void setAntennaCache(const AntennaOffsetConfigData& a)
{
    portENTER_CRITICAL(&cfg_antenna_mux);
    cfg_antenna = a;
    portEXIT_CRITICAL(&cfg_antenna_mux);
}

#if TR_OC_ANTENNA_OFFSET
// An antenna command staged for the FC and not yet confirmed by its config
// report, and the value staged: while it stands the readback serves the cache
// (antenna_readback_policy.h has why). Set by stageAntennaConfig, on loop_oc
// (cmd 81) and on the I2S parser task (the report's self-heal); settled by
// the report's handler (the parser) when a report carries ant_staged, or when
// the command has left the queue for good (none queued, none being served:
// queueOutStatusResponse clears the serving slot after its deliveries) and a
// report still does not.
//
// Both tasks run on core 1, and the parser (prio 6) preempts loop_oc (prio 5)
// anywhere, never the other way round: the hazard is the parser running in
// the middle of a loop_oc sequence. Every access is one critical section on
// cmd_queue_mux, the queue's own lock, so the settle reads the flag, the value
// and the queue in one piece. The mark comes AFTER the enqueue: a report the
// parser handles between the two finds the command queued and settles nothing
// it should not, where marking first would let it find a staged value with
// nothing queued, settle it, and serve the FC's old value.
static bool                    ant_unconfirmed = false;
static AntennaOffsetConfigData ant_staged      = {};
#endif

static void stageAntennaConfig(const AntennaOffsetConfigData& cfg)
{
    setPendingCommandWithConfig(ANTENNA_CONFIG_PENDING, ANTENNA_CONFIG_MSG, &cfg, sizeof(cfg));
#if TR_OC_ANTENNA_OFFSET
    portENTER_CRITICAL(&cmd_queue_mux);   // after the enqueue: see ant_unconfirmed
    ant_staged      = cfg;
    ant_unconfirmed = true;
    portEXIT_CRITICAL(&cmd_queue_mux);
#endif
}

#if TR_OC_ANTENNA_OFFSET
static bool antennaUnconfirmed()
{
    portENTER_CRITICAL(&cmd_queue_mux);
    const bool u = ant_unconfirmed;
    portEXIT_CRITICAL(&cmd_queue_mux);
    return u;
}

// The report's handler, with a report that carries the antenna: settles an
// unconfirmed command (AntennaReadbackPolicy::reportSettles). True when it
// gave one up that the report does not hold, with that value in *staged_out
// for the log.
static bool settleStagedAntenna(const AntennaOffsetConfigData& reported, AntennaOffsetConfigData* staged_out)
{
    bool gave_up = false;
    portENTER_CRITICAL(&cmd_queue_mux);
    if (ant_unconfirmed)
    {
        bool queued = pending_out_command == ANTENNA_CONFIG_PENDING;
        for (size_t i = 0; i < cmd_queue_count && !queued; i++)
            queued = cmd_queue[(cmd_queue_head + i) % CMD_QUEUE_DEPTH].cmd == ANTENNA_CONFIG_PENDING;
        const bool holds = memcmp(&reported, &ant_staged, sizeof(reported)) == 0;
        if (AntennaReadbackPolicy::reportSettles(holds, !queued))
        {
            ant_unconfirmed = false;
            gave_up         = !holds;
            *staged_out     = ant_staged;
        }
    }
    portEXIT_CRITICAL(&cmd_queue_mux);
    return gave_up;
}
#endif
// Pyro config cache (4 channels on new PCB)
static bool    cfg_pyro_enabled[4]      = { false, false, false, false };
static uint8_t cfg_pyro_trigger_mode[4] = { 0, 0, 0, 0 };
static float   cfg_pyro_trigger_value[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
// The ascent channels' tilt when it fires (PyroConfigFrame's tail at 24),
// deg; 0 = not set.
static uint8_t cfg_pyro_max_tilt[4]      = { 0, 0, 0, 0 };
// And the rest of their limits (the tail at 28), as relayed; zero = not given.
static PyroAscentLimitsData cfg_pyro_limits = {};
// #1231: the cache as the wire struct, so it can be compared byte-for-byte
// against the FC's reported copy and fed to the same readback builder.
static PyroConfigData pyroCacheAsData()
{
    PyroConfigData c = {};
    c.ch1_enabled = cfg_pyro_enabled[0] ? 1U : 0U; c.ch1_trigger_mode = cfg_pyro_trigger_mode[0]; c.ch1_trigger_value = cfg_pyro_trigger_value[0];
    c.ch2_enabled = cfg_pyro_enabled[1] ? 1U : 0U; c.ch2_trigger_mode = cfg_pyro_trigger_mode[1]; c.ch2_trigger_value = cfg_pyro_trigger_value[1];
    c.ch3_enabled = cfg_pyro_enabled[2] ? 1U : 0U; c.ch3_trigger_mode = cfg_pyro_trigger_mode[2]; c.ch3_trigger_value = cfg_pyro_trigger_value[2];
    c.ch4_enabled = cfg_pyro_enabled[3] ? 1U : 0U; c.ch4_trigger_mode = cfg_pyro_trigger_mode[3]; c.ch4_trigger_value = cfg_pyro_trigger_value[3];
    return c;
}
static PyroAscentConfigData pyroAscentCacheAsData()
{
    PyroAscentConfigData a = {};
    for (int i = 0; i < 4; ++i) a.max_tilt_deg[i] = cfg_pyro_max_tilt[i];
    return a;
}
// "e/m/v e/m/v e/m/v e/m/v", the shape the FC's own [PYRO CFG] line uses.
static void formatPyroCfg(char* buf, size_t n, const PyroConfigData& c)
{
    snprintf(buf, n, "%u/%u/%.1f %u/%u/%.1f %u/%u/%.1f %u/%u/%.1f",
             c.ch1_enabled, c.ch1_trigger_mode, (double)c.ch1_trigger_value,
             c.ch2_enabled, c.ch2_trigger_mode, (double)c.ch2_trigger_value,
             c.ch3_enabled, c.ch3_trigger_mode, (double)c.ch3_trigger_value,
             c.ch4_enabled, c.ch4_trigger_mode, (double)c.ch4_trigger_value);
}

// Device identity (loaded from NVS "identity" namespace)
static char    unit_id_hex[9] = {0};           // last 4 bytes of MAC as "a1b2c3d4"
// The same four bytes as the name beacon sends them (loraBeaconBuild), so a
// base station can tell the apps which board it hears. Not set until the
// identity load: the beacon then goes without an ID, as it always did.
static uint8_t unit_id_raw[LORA_BEACON_UID_BYTES] = {0};
static bool    unit_id_raw_set = false;
static char    unit_name[24]  = "TinkerRocket"; // default until NVS loads
static uint8_t network_id     = config::DEFAULT_NETWORK_ID;
static uint8_t rocket_id      = config::DEFAULT_ROCKET_ID;

// Several-rocket hopping: this network's channel order over the effective
// skip mask (LoraHopSchedule.h).  Rebuilt when the network ID, the channel
// table (BW, region) or the mask changes; the base station builds the same.
static const LoraHopOrder* hopOrder()
{
    static LoraHopOrder order;
    static bool    built = false;
    static uint8_t built_nid = 0;
    static uint8_t built_n   = 0;
    static uint8_t built_mask[LORA_SKIP_MASK_MAX_BYTES] = {0};
    const uint8_t n = loraChannelCount(lora_bw_khz);
    uint8_t mask[LORA_SKIP_MASK_MAX_BYTES];
    (void)effectiveHopMask(mask, n);
    if (!built || n != built_n || network_id != built_nid ||
        memcmp(mask, built_mask, sizeof(mask)) != 0)
    {
        loraHopOrderBuild(&order, network_id, n, mask);
        built = true;
        built_n = n;
        built_nid = network_id;
        memcpy(built_mask, mask, sizeof(mask));
    }
    return &order;
}

// Point hop_idx_ at `ch`.  True when that moved the radio's target channel or
// power (so a retune is owed).
static bool hopRetarget(uint8_t ch)
{
    const float  f_before = hopTargetFreqMHz();
    const int8_t p_before = hopTargetTxDbm();
    hop_idx_ = ch;
    return hopTargetFreqMHz() != f_before || hopTargetTxDbm() != p_before;
}

static ISM6HG256Data latest_ism6_raw = {};
static BMP585Data latest_bmp_raw = {};
static GNSSData latest_gnss_raw = {};
static POWERData latest_power_raw = {};
static NonSensorData latest_non_sensor = {};

static MMC5983MAData latest_mmc_raw = {};
static MMC5983MADataSI latest_mmc_si = {};
static bool latest_mmc_valid = false;

static IIS2MDCData latest_iis2mdc_raw = {};
static IIS2MDCDataSI latest_iis2mdc_si = {};
static bool latest_iis2mdc_valid = false;

static bool latest_ism6_valid = false;
static bool latest_bmp_valid = false;
static GNSSDataSI latest_gnss_si = {};
// #1155 item 12: latest_ism6_raw / latest_non_sensor / latest_gnss_si are
// written by the I2S parser task (prio 6) and read by loop_oc (prio 5, same
// core) to build LoRa and BLE telemetry. The structs are packed, so a
// multi-byte field is a byte-wise access the parser can preempt half-way
// through — a torn sample went out on the air. #569 gave last_query_cfg a
// critical-section snapshot for exactly this hazard; these caches now have
// the same one. The writer holds the mux for a ~40 B copy at up to 1920 Hz;
// each builder takes ONE snapshot per frame and works on the copy. (The
// parser's own reads right after its memcpy need no lock — same task.)
static portMUX_TYPE latest_sample_mux = portMUX_INITIALIZER_UNLOCKED;
static inline ISM6HG256Data snapshotIsm6Raw()
{
    portENTER_CRITICAL(&latest_sample_mux);
    const ISM6HG256Data snap = latest_ism6_raw;
    portEXIT_CRITICAL(&latest_sample_mux);
    return snap;
}
static inline NonSensorData snapshotNonSensor()
{
    portENTER_CRITICAL(&latest_sample_mux);
    const NonSensorData snap = latest_non_sensor;
    portEXIT_CRITICAL(&latest_sample_mux);
    return snap;
}
static inline GNSSDataSI snapshotGnssSi()
{
    portENTER_CRITICAL(&latest_sample_mux);
    const GNSSDataSI snap = latest_gnss_si;
    portEXIT_CRITICAL(&latest_sample_mux);
    return snap;
}
static bool latest_gnss_valid = false;
static bool latest_power_valid = false;
static bool latest_non_sensor_valid = false;
// #831: when the last NonSensorData actually arrived.  latest_non_sensor_valid
// latches once at first receipt and is never cleared, so it cannot answer "is
// the FC still alive?" — and every rocket-derived field in the BLE frame, pyro
// continuity included, is republished from that snapshot at full rate whether
// the FC is alive or not.
static uint32_t latest_non_sensor_rx_ms = 0;
// #1162: millis() when the OC first saw INFLIGHT for the current flight (the
// non-INFLIGHT -> INFLIGHT edge in processFrame). The stamp above answers "is
// the FC talking?"; this one answers "could the rocket still be flying?", and
// bounds the cmd-8 / self-OTA refusals through a SILENT FC — see
// inflight_refusal_policy.h for why the first alone was a hole.
static uint32_t inflight_entry_ms = 0;
// Arm consent (arm_consent_policy.h): is the current INFLIGHT phase a
// simulation? Stepped in processFrame on every NonSensorData frame, BEFORE
// latest_rocket_state is published (the inflight_entry_ms ordering rule), and
// read by serviceArmConsent() on loop_oc. The latch struct is the parse task's
// alone; loop_oc reads only the bool.
static ArmConsentPolicy::SimFlightLatch arm_consent_sim_latch;
static volatile bool arm_consent_inflight_is_sim = false;
// Defined after inflightHold(); queueOutStatusResponse() calls it the moment
// it stages a PYRO_FIRE_TEST.
static void armConsentFireTestStaged(uint8_t ch);

// FC boot progress (FC_BOOT_STATUS_MSG), live only during the FC's setup_fc.
// Deliberately NOT cleared when boot completes: the last frame carries the
// final degraded bitmask, and the app stops consulting it once real
// rocket_state frames start arriving.
static FcBootStatusData fc_boot_status{};
static bool     fc_boot_status_valid = false;
static uint32_t fc_boot_status_rx_ms = 0;
// True once NonSensorData has arrived SINCE the last boot-status frame, i.e.
// "this boot has finished and real state is flowing".
//
// Deliberately NOT latest_non_sensor_valid, which is set once at first receipt
// and never cleared for the life of the OC process.  Gating on that worked
// exactly once — on the first FC boot after an OC reset — and then suppressed
// the boot line on every subsequent FC reboot, because the flag was still true
// from the previous FC session.  (That never-aged latch is the same one behind
// the stale-continuity finding.)  This flag is per boot sequence: cleared when
// a boot-status frame arrives, set when NonSensorData does.
static bool     fc_ns_since_boot = false;

static float ground_pressure_pa = 101325.0f;
static bool ground_pressure_set = false;
static float pressure_alt_m = 0.0f;
static float pressure_alt_rate_mps = 0.0f;
static float max_alt_m = 0.0f;
static float max_speed_mps = 0.0f;
// live_maxima_policy.h: what max_alt_m, max_speed_mps and the tracked pad
// reference come from (Monarch 2026-12-13: an ignition sample as the pad, a
// charge pulse as the apogee, the canopy's filter speed as the max). All three
// are fed from processFrame() on the I2S Parse task alone; max_alt_m and
// max_speed_mps stay the copies the LoRa and BLE builders read.
static live_maxima::PadReference pad_reference;
static live_maxima::ChargeCutMax alt_max_policy;
static live_maxima::SpeedMax     speed_max_policy;
// The previous NonSensor frame's deployment and pyro-fired bits, for their
// edges. Zero at boot, so an OC that joins a flight just after a charge treats
// the bits it finds set as charges now and keeps their ringing out too.
static uint8_t prev_ns_apogee_flags = 0;
static uint8_t prev_ns_pyro_status  = 0;

static uint32_t lora_tx_ok = 0;
static uint32_t lora_tx_fail = 0;
// LORA_MSG (0xF1) records accepted by the flight-log ring.  Tracked separately
// from lora_tx_ok because the two diverge for a real reason: enqueueFrame()
// drops the record whenever no logging session is open, so tx_ok climbing
// while logged stays flat is the normal pad state, not a fault.  Once a
// session IS open the two must climb together — a gap between them means the
// ring is overrunning and the seq record the post-flight loss analysis
// depends on is being dropped.
static uint32_t lora_tx_logged = 0;
// LORA_UPLINK_MSG (0xF9) records accepted by the ring — every decode the radio
// handed up, not just the ones that passed the filters, so this climbs faster
// than lora_uplink_rx_count whenever the link is noisy.  That difference is
// itself the signal: uplink_rx flat while logged climbs means packets are
// arriving but landing under the SNR floor.
static uint32_t lora_uplink_logged = 0;
// #150: uplinks dropped by the network-id filter.  Counted (and logged in
// the periodic LoRa stats line) because the #133-era nid-drift regression
// was invisible precisely because this drop path said nothing.
static uint32_t lora_uplink_nid_drops = 0;
static uint32_t lora_uplink_owner_drops = 0;   // #2157: our network, without our owner's mark
static uint32_t last_lora_tx_ms = 0;

// Transmit slots (three rockets on one base station).  The base station times
// this rocket's frames and sends uplink 82 with where its 2 Hz grid should be;
// lora_slot remembers when the last frames went (by seq) and, once locked,
// serviceLoRa transmits on that grid instead of free-running.  RAM only: a
// reboot, a release, a session config change or a mute returns to
// free-running.  Hop mode keeps it (several-rocket hopping).
// Reported as "tsl" in the config readback.  See lora_slot_follow_policy.h.
static lora_slot_follow::State lora_slot;

static uint32_t loraTxPeriodMs()
{
    return (config::LORA_TX_RATE_HZ > 0) ? (1000U / config::LORA_TX_RATE_HZ) : 40U;
}

// Free-running from a random point of the period (lastTxForRandomPhase): a
// rocket that was transmitting on top of another comes apart from it.
static void loraRandomizeTxPhase(const char* why)
{
    const uint32_t now_ms = millis();
    last_lora_tx_ms = lora_slot_follow::lastTxForRandomPhase(now_ms, loraTxPeriodMs(),
                                                             esp_random());
    ESP_LOGI("LORA", "[SLOT] %s -- next frame in %ld ms (random phase)", why,
             (long)(int32_t)(last_lora_tx_ms + loraTxPeriodMs() - now_ms));
}

// Back to free-running, with a log line when there was a lock to drop.
static void loraSlotUnlock(const char* why)
{
    if (lora_slot_follow::unlock(lora_slot))
    {
        ESP_LOGI("LORA", "[SLOT] unlocked (%s) -- free-running, a frame every %u ms",
                 why, (unsigned)loraTxPeriodMs());
    }
}

// Free-running per-TX sequence counter (#105).  Stamped into LoRaData.seq
// on every actual transmit so the BS can compute observed-loss rates and
// the slow-hop seq-anchored channel schedule.  Widened to 16 bits in
// proto v4 — see loraHopDwellForConfig() for why u8 was insufficient.
// Wraps mod 65536; resets to 0 on reboot.
static uint16_t lora_tx_seq = 0;
static FiredFirst::Order lora_tx_order;   // #2157: the frame types' order, with a firing out of turn
// Listening turns (LoraHopSchedule.h). base_listens: the base station that put
// this rocket on its radio setting knows them (cmd 10); without that it takes
// none. next: the next turn is one, the last frame named the channel after it
// (named_ch). listened: the last turn was one.
static bool     lora_base_listens = false;
static bool     lora_listen_next  = false;
static bool     lora_listened     = false;
static uint8_t  lora_named_ch     = 0;
static uint32_t lora_listen_turns = 0;   // taken since boot, for the stats line
// lora_in_rx_mode forward-declared up with the hop state.
static uint32_t lora_uplink_rx_count = 0;
// CRC-passing decodes whose SNR was below loraMinValidSnrDb(current_sf)
// — almost certainly noise-floor false positives.  Counted but otherwise
// dropped so they can't act on a fake uplink command (cmd 10 reconfigure
// on garbage payload would be especially bad).  #90 follow-up.
static uint32_t lora_low_snr_drops = 0;

// Slow-rendezvous trackers (issue #71).  last_uplink_rx_ms bumps on every
// successfully-parsed uplink packet; ready_entry_ms latches on each
// INITIALIZATION→READY transition so we don't fire rendezvous just
// because the rocket briefly sat silent before READY.
static uint32_t last_uplink_rx_ms = 0;
static uint32_t ready_entry_ms    = 0;

static OutStatusQueryData last_query_cfg = {};

// #569: last_query_cfg is overwritten WHOLESALE (memcpy) by the I2S parser
// task (core 1, prio 6) and read multi-field by loop_oc (core 1, prio 5).
// The parser strictly preempts loopTask, so an unsynchronized multi-field
// read could observe a torn mix of two status-query generations (e.g. an old
// b2r_code with a new b2r_mode, or a torn b2r_q quaternion) in the LoRa
// orientation packer / imu_orient echo / guid_target echo. The writer holds
// this spinlock for its memcpy; multi-field readers take a whole-struct
// snapshot and work on the local copy. (The parser's OWN field reads right
// after its memcpy need no lock — same task as the writer. The dirty-flag
// publish pattern is safe with this: data is committed under the lock BEFORE
// the flag is set, so a consumer that sees the flag snapshots data at least
// that new.)
static portMUX_TYPE last_query_cfg_mux = portMUX_INITIALIZER_UNLOCKED;
static inline OutStatusQueryData snapshotQueryCfg()
{
    portENTER_CRITICAL(&last_query_cfg_mux);
    const OutStatusQueryData snap = last_query_cfg;
    portEXIT_CRITICAL(&last_query_cfg_mux);
    return snap;
}

// FC firmware version, relayed from the FC via FC_IDENTITY (#8 Phase 4). Cached
// here so the OC can publish it to the app as a "fc_identity" config message,
// letting the app verify an FC OTA / detect a rollback against the FC's *own*
// version (the OC's "fw" never changes on an FC-only update). Re-published when
// it changes mid-connection (an FC OTA never drops the OC<->app BLE link).
// Emptied when the FC reports ready_to_boot for a relayed image, so the old
// image's version cannot stand in for the new one's.
static char          fc_fw_version[40]  = {0};
// #773 step 2: what each BOARD says it is, as distinct from what its image was
// built for. Empty means unprovisioned, which is reported as its own state and
// never as agreement. The FC's arrives on the FC_IDENTITY message; the OC's is
// its own NVS.
static char          fc_board_rev[board_identity::kMaxRev + 1] = {0};
static char          oc_board_rev[board_identity::kMaxRev + 1] = {0};
static volatile bool fc_identity_dirty  = false;
// The GNSS receiver the FC found (GNSS_TYPE_*), the third field of its
// FC_IDENTITY push: GNSS_TYPE_NONE until an FC that sends it has, and while
// the FC flies GNSS-absent. Relayed to the app as fc_identity's "fc_gnss",
// and it sets the IMU limit below.
static volatile uint8_t fc_gnss_type = GNSS_TYPE_NONE;
// Whether the FC's image has confirmed itself, the fourth field of its
// FC_IDENTITY push (board_identity::OtaState): Unknown from an FC that does
// not say, and set back to Pending when the FC reports ready_to_boot for a
// relayed image, so a "confirmed" from the image being replaced cannot reach
// the app after it. Relayed as fc_identity's "fc_ok"
// (docs/plans/rocket-firmware-bundle.md, Phase 3).
static volatile uint8_t fc_ota_state = (uint8_t)board_identity::OtaState::Unknown;
// The "config" frame carries "irmax" and "irate", and the receiver and the
// GNSS log setting move both (a mosaic-G5 with the detailed log caps the IMU
// at 3840 Hz): send the readback again when they do.
static volatile bool config_readback_dirty = false;

// The fastest IMU rate the FC flies now: this board's, lowered by the
// receiver the FC found with the GNSS log setting (imuRateMaxForGnss, the
// rule the FC applies itself). What the apps filter their menus on
// ("irmax"), and what the readback's "irate" is brought within, so it says
// what the FC flies.
static uint16_t imuRateMaxNow()
{
    return imuRateMaxForGnss(config::IMU_RATE_MAX_HZ, fc_gnss_type, cfg_gnss_log);
}

// FC's active board→rocket mounting orientation, mirrored from the v3
// status query.  Re-published to the app when it changes mid-connection
// (the pad auto-detect can re-orient any time before launch): its code, its
// mode or, on AUTO-exact, the rotation itself (imu_orient_message.h).
static volatile bool imu_orient_dirty = false;
static ImuOrientMessage::Published imu_orient_pub;   // last published (code 0xFF = never)

// FC's full config report (#915), mirrored from CONFIG_REPORT_MSG.  This is
// the ONLY source for the settings the app could not otherwise see — servo
// trim 2-4, fin travel, fin layout, the flight stabilization parameters, the roll
// waypoints and the orientation SETTING — and, since v2 (#1231), the
// only FC-sourced copy of the deployment configuration.  Held in RAM only, never
// NVS: a stale report served after an OC reboot would be a confident lie
// about a vehicle we have not heard from, and the FC re-pushes every few
// seconds anyway.  Until the first one lands the OC omits the frames it
// feeds, and the app keeps saying it cannot verify those groups.
static ConfigReportData fc_config_report = {};
static bool             fc_config_report_valid = false;
// #1231: false for a v1 (#915) report, whose pyro block is absent — a v1
// sender's zeroed `pyro` must never be served as "all four disabled".
static bool             fc_config_report_has_pyro = false;
// #1472: false for a v1/v2 report, which has no `camera_type` — its zero
// would otherwise read as CAM_TYPE_NONE, a real camera setting.
static bool             fc_config_report_has_camera = false;
// False for a v1-v3 report, which has no `antenna` — its zero would
// otherwise read as "unknown", a real antenna setting.
static bool             fc_config_report_has_antenna = false;
// False for a v1-v4 report, which has no `flight_stabilization_tilt` — its zeros are not
// limits the FC holds, so no config_tilt frame is sent for it.
static bool             fc_config_report_has_flight_stabilization_tilt = false;
// False for a v1-v5 report, which has no `pyro_ascent` — such an FC refuses
// the ascent modes, so it holds no tilt lockout to show.
static bool             fc_config_report_has_pyro_ascent = false;
// False for a report without `roll_ctrl` (v1-v5, or a 213-byte v6 from
// before #1708) — its zero would otherwise read as roll control and the gain
// schedule off.
static bool             fc_config_report_has_roll_ctrl = false;
// False for a report without `rate_tilt` (v1-v5, or a v6 of 213 or 214 bytes):
// such an FC has no additions to the guided fin command, so none are shown.
static bool             fc_config_report_has_rate_tilt = false;
// The ascent limits beyond the tilt when it fires, as the FC holds them
// (PYRO_ASCENT_REPORT_MSG, pushed with each report).  Under the same lock as
// the report.  False until one lands, and for an FC from before them, which
// never sends one: the readback then omits them where it serves the FC's
// copy, as it cannot say what that FC flies.
static PyroAscentLimitsData fc_pyro_limits = {};
static bool             fc_pyro_limits_valid = false;
// #1149 item 3: the same treatment last_query_cfg got, for the same reason.
// This 222-byte struct is overwritten WHOLESALE by the I2S parser task (core 1,
// prio 6) and was read field-by-field by loop_oc (core 1, prio 5) through a
// reference held across dozens of statements and three String builds. The
// parser strictly preempts loopTask, so a config readback could mix two report
// generations — servo trim from one, fin layout from the next.
static portMUX_TYPE fc_config_report_mux = portMUX_INITIALIZER_UNLOCKED;
static inline ConfigReportData snapshotConfigReport(bool* valid_out,
                                                    bool* has_pyro_out = nullptr,
                                                    bool* has_camera_out = nullptr,
                                                    bool* has_antenna_out = nullptr,
                                                    bool* has_flight_stabilization_tilt_out = nullptr,
                                                    bool* has_pyro_ascent_out = nullptr,
                                                    bool* has_roll_ctrl_out = nullptr,
                                                    bool* has_rate_tilt_out = nullptr)
{
    portENTER_CRITICAL(&fc_config_report_mux);
    const ConfigReportData snap = fc_config_report;
    const bool valid = fc_config_report_valid;
    const bool has_pyro = fc_config_report_has_pyro;
    const bool has_camera = fc_config_report_has_camera;
    const bool has_antenna = fc_config_report_has_antenna;
    const bool has_flight_stabilization_tilt = fc_config_report_has_flight_stabilization_tilt;
    const bool has_pyro_ascent = fc_config_report_has_pyro_ascent;
    const bool has_roll_ctrl = fc_config_report_has_roll_ctrl;
    const bool has_rate_tilt = fc_config_report_has_rate_tilt;
    portEXIT_CRITICAL(&fc_config_report_mux);
    if (valid_out) *valid_out = valid;
    if (has_pyro_out) *has_pyro_out = has_pyro;
    if (has_camera_out) *has_camera_out = has_camera;
    if (has_antenna_out) *has_antenna_out = has_antenna;
    if (has_flight_stabilization_tilt_out) *has_flight_stabilization_tilt_out = has_flight_stabilization_tilt;
    if (has_pyro_ascent_out) *has_pyro_ascent_out = has_pyro_ascent;
    if (has_roll_ctrl_out) *has_roll_ctrl_out = has_roll_ctrl;
    if (has_rate_tilt_out) *has_rate_tilt_out = has_rate_tilt;
    return snap;
}

// Log the FC's last config report once, when the flight log opens at launch.
// It is the only record of the fin layout and the full FlightStabilizationConfigData
// (nav_gain, max_accel, accel_to_fin, max_fin, kp_pos, kd_vel, tilt limits, the
// rate and tilt terms) in the .bin: FlightSettingsData does not carry those, and the ordinary
// CONFIG_REPORT_MSG path is deliberately kept out of the log because it is
// pre-flight readback that repeats every few seconds.  The report's time_us is
// left as the FC built it (FC clock); this is a configuration record, not a
// sensor stream.  Call from loop_oc after logger.startLogging(), where the
// logger has a session and the config report cache is current.
//
// Link-budget note: this is a NAND-log record only.  It uses the already-cached
// report (no new I2S message) and calls logger.enqueueFrame(), not any radio
// send, so it adds no LoRa airtime and no new BLE traffic at launch.  Cost is
// one 222-byte payload (230 bytes with the frame header) per flight, plus that
// many bytes in the post-flight log download.  Keep high-rate or per-servo
// additions off the air path, or size them explicitly against the LoRa airtime
// budget.
static void logFlightConfigSnapshot()
{
    bool valid = false;
    ConfigReportData report = snapshotConfigReport(&valid);
    if (!valid) {
        ESP_LOGW("CFG", "flight config snapshot skipped: no valid FC config report");
        return;
    }
    uint8_t frame[MAX_FRAME];
    size_t frame_len = 0;
    if (!TR_I2C_Interface::packMessage(CONFIG_REPORT_MSG,
                                       reinterpret_cast<const uint8_t *>(&report),
                                       sizeof(report),
                                       frame, sizeof(frame), frame_len)) {
        ESP_LOGE("CFG", "flight config snapshot did not pack");
        return;
    }
    if (!logger.enqueueFrame(frame, frame_len)) {
        ESP_LOGW("CFG", "flight config snapshot dropped: logger not accepting frames");
    }
}
static volatile bool    fc_config_report_dirty = false;
// The FC's ascent limits, read under the report's lock (the I2S parser task
// writes them, as it writes the report).
static inline PyroAscentLimitsData snapshotFcPyroLimits(bool* valid_out)
{
    portENTER_CRITICAL(&fc_config_report_mux);
    const PyroAscentLimitsData snap = fc_pyro_limits;
    const bool valid = fc_pyro_limits_valid;
    portEXIT_CRITICAL(&fc_config_report_mux);
    if (valid_out) *valid_out = valid;
    return snap;
}

#if TR_OC_ANTENNA_OFFSET
// The GNSS antenna offset the readback reports ("antk".."antz"), and where it
// came from ("antsrc") — the FC's own when the FC is up with a report that
// carries one (v4), has taken the antenna command the OC last staged, and
// remembers a setting (or the cache is Unknown too); the OC's cache (what the
// phone last pushed) otherwise. antenna_readback_policy.h has the rule: the
// apps adopt only the FC's, so it must never be a value the FC is about to be
// sent. The cache used to be the only answer, so a cmd 81 the FC never
// applied, or an FC whose NVS was erased, still read as the rocket's.
// Defined up here because the report's handler compares it before and after
// each report, to send the "config" frame again when what it says moves.
// Not on the Beetle, whose FC keeps no antenna offset: the readback leaves
// the keys out, and the apps lock the setting.
struct AntennaReadback
{
    AntennaOffsetConfigData cfg;
    bool                    from_fc;
};
static AntennaReadback antennaReadback()
{
    // The unconfirmed flag before the report: called from loop_oc, this can be
    // preempted by a report that settles the flag, and a stale flag with the
    // newer report only serves the cache once more. The other order could
    // pair the settled flag with the report from before, and serve the FC's
    // old value as its own.
    AntennaReadbackPolicy::Inputs in;
    in.staged_unconfirmed = antennaUnconfirmed();
    bool valid = false, has_antenna = false;
    const ConfigReportData r = snapshotConfigReport(&valid, nullptr, nullptr, &has_antenna);
    const AntennaOffsetConfigData cache = antennaCache();
    in.rail_on            = pwr_pin_on;
    in.report_valid       = valid;
    in.report_has_antenna = has_antenna;
    in.fc_remembers       = (r.flags & (1U << ConfigReportData::F_ANTENNA_FROM_NVS)) != 0U;
    in.cache_known        = cache.known == 1U;
    AntennaReadback a;
    a.from_fc = AntennaReadbackPolicy::serveFc(in);
    a.cfg     = a.from_fc ? r.antenna : cache;
    return a;
}

// The antenna self-heal (the report's handler): an FC whose report carries
// the antenna without F_ANTENNA_FROM_NVS has never been told (a fresh board,
// or its NVS erased), and is sent the cache once when that is measured; the
// readback serves the cache until the FC remembers a setting. Once per FC
// boot — cleared by its boot frames — so an FC that does not take it is not
// sent it on every 5 s report.
static volatile bool ant_heal_sent = false;
#endif

// #1708: roll control (cmd 14, "sen") and the gain schedule (cmd 22, "gs") in
// the readback: the FC's own from its config report (roll_ctrl) when it is current,
// the OC's cache (cfg_servo_enabled, cfg_gain_sched) otherwise
// (roll_readback_policy.h has the rule). A command the OC staged for a
// setting, and the value staged, stand unconfirmed until a report carries the
// value, or the command has left the OC (none queued, none being served) and
// a report still does not. The antenna's locking (ant_unconfirmed): set on
// loop_oc after the enqueue, settled by the report's handler on the I2S
// parser task, every access one critical section on cmd_queue_mux.
enum RollSettingId : uint8_t { ROLL_SET_SERVO = 0, ROLL_SET_GAIN_SCHED = 1, ROLL_SET_COUNT = 2 };
static RollReadbackPolicy::Stage roll_stage[ROLL_SET_COUNT] = {
    {SERVO_CTRL_ENABLE, SERVO_CTRL_DISABLE, ConfigReportData::RC_SERVO_ENABLED, "roll control", false, false},
    {GAIN_SCHED_ENABLE, GAIN_SCHED_DISABLE, ConfigReportData::RC_GAIN_SCHED,    "gain schedule", false, false},
};

// Relay cmd 14 / cmd 22 to the FC, and mark it unconfirmed after the enqueue
// (stageAntennaConfig has why that order).
static void stageRollSetting(RollSettingId id, bool on)
{
    RollReadbackPolicy::Stage& st = roll_stage[id];
    setPendingCommand(on ? st.on_cmd : st.off_cmd);
    portENTER_CRITICAL(&cmd_queue_mux);
    st.staged      = on;
    st.unconfirmed = true;
    portEXIT_CRITICAL(&cmd_queue_mux);
}

static bool rollUnconfirmed(RollSettingId id)
{
    portENTER_CRITICAL(&cmd_queue_mux);
    const bool u = roll_stage[id].unconfirmed;
    portEXIT_CRITICAL(&cmd_queue_mux);
    return u;
}

// The report's handler, with a report that carries roll_ctrl: settles each
// staged command once nothing for its setting is left with the OC
// (RollReadbackPolicy::settle). Returns the settings it gave up on, whose
// value the report does not hold, as a bit per RollSettingId, for the log.
static uint8_t settleStagedRoll(uint8_t reported)
{
    uint8_t gave_up = 0;
    portENTER_CRITICAL(&cmd_queue_mux);
    for (uint8_t id = 0; id < ROLL_SET_COUNT; id++)
    {
        if (RollReadbackPolicy::settle(roll_stage[id], reported, cmd_queue, cmd_queue_head,
                                       cmd_queue_count, pending_out_command, retiring_out_command)
            == RollReadbackPolicy::Settle::GAVE_UP)
        {
            gave_up |= (uint8_t)(1U << id);
        }
    }
    portEXIT_CRITICAL(&cmd_queue_mux);
    return gave_up;
}

// The value the readback serves for a setting, and whether it is the FC's.
// The unconfirmed flag is read before the report, for the reason
// antennaReadback() gives.
struct RollReadback
{
    bool on;
    bool from_fc;
};
static RollReadback rollReadback(RollSettingId id)
{
    RollReadbackPolicy::Inputs in;
    in.staged_unconfirmed = rollUnconfirmed(id);
    bool valid = false, has_roll = false;
    const ConfigReportData r = snapshotConfigReport(&valid, nullptr, nullptr, nullptr, nullptr, nullptr, &has_roll);
    in.rail_on         = pwr_pin_on;
    in.report_valid    = valid;
    in.report_has_roll = has_roll;
    RollReadback rb;
    rb.from_fc = RollReadbackPolicy::serveFc(in);
    const bool cache = (id == ROLL_SET_SERVO) ? cfg_servo_enabled : cfg_gain_sched;
    rb.on = rb.from_fc ? RollReadbackPolicy::reportedOn(r.roll_ctrl, roll_stage[id].bit) : cache;
    return rb;
}

// FC's flight-stabilization-target echo (#435), mirrored from the v5 status query and
// re-published as a compact "guid_target" JSON frame whenever it changes —
// the app's cmd-28 send confirmation is gated on seeing this echo advance.
// 0xFF sentinels = never published (tgt_seq starts at 0 on the FC, so the
// first real query always looks changed and pushes an initial frame).
static volatile bool guid_target_dirty   = false;
static uint8_t       guid_tgt_pub_seq    = 0xFF;
static uint8_t       guid_tgt_pub_status = 0xFF;
static uint8_t       guid_tgt_pub_rc     = 0xFF;

static inline bool nsFlagSet(uint8_t flags, uint8_t mask)
{
    return (flags & mask) != 0U;
}

// #1113: a sim Stop (cmd 7) is only meaningful against a simulated flight.
// Received during a REAL flight it would end the flight log here and now (the
// descent unlogged) and hand the flight side a SIM_STOP_CMD it could only act
// on after touchdown — where, until #1113, that Stop ended the terminal LANDED
// lockout.  The flight side now ignores a Stop with no sim flight behind it;
// refusing here keeps the log intact and is the second layer.  A sim flight
// must stay stoppable mid-air, so NSF_SIM_ACTIVE exempts it.  Both fields
// come from the same NON_SENSOR_MSG frame, so they cannot disagree.
static inline bool simStopIsStrayInflight()
{
    return latest_rocket_state == INFLIGHT &&
           !nsFlagSet(latest_non_sensor.flags, NSF_SIM_ACTIVE);
}

// ==========================================================================
// SECTION: Battery sampling and state of charge
// ==========================================================================
// Read INA230 and populate latest_power_raw so that the existing telemetry
// pipeline (BLE, LoRa, web) picks up the values automatically.
// With the rail on the part converts continuously (one 332 us shunt and bus
// conversion every ~0.66 ms) and each read takes the newest sample, CVRF-checked.
// Called inline from the main loop at ~100 Hz.
// Plausible bus-voltage window from the INA230 — accept any real powered-board
// reading and reject only a *failed* read.  The floor sits below USB (~5.2 V) so
// USB-bench power is still reported: the operator wants to see the actual reading
// (and knows it's USB) rather than have it suppressed to N/A, even though 5 V reads
// BAD on the 2S scorecard.  A dropped/failed read (0 V — the failure sentinel
// readINA230Power passes on I2C error / no fresh conversion) or NaN/+-Inf falls below the
// floor and is rejected.  Flight pack is 2S (6.6-8.4 V); shBatteryState classifies
// the reading's health (#272/#303).
static constexpr float   POWER_BUS_V_MIN      = 3.0f;   // below USB; still rejects 0 V failed reads
static constexpr float   POWER_BUS_V_MAX      = 9.0f;
// On a board that refuses fire tests on a high pack (the Beetle) a reading over
// 9 V is the pack, not a failed read: pack_overvoltage_policy.h decides, and
// only a value the INA230 cannot measure is a failed read.
static constexpr float   POWER_READ_V_MAX     =
    config::OVERVOLTAGE_REFUSES_FIRE_TEST ? PackOvervoltage::kFullScaleV : POWER_BUS_V_MAX;
static_assert(PackOvervoltage::kOverV == POWER_BUS_V_MAX,
              "the overvoltage line is where other boards stop believing the reading");
// Invalidate cached power (-> battery N/A on the scorecard) only after this many
// consecutive bad reads, so a one-off glitch holds last-good instead of flickering.
static constexpr uint8_t POWER_BAD_READ_LIMIT = 3;

// Validate one INA230 sample and, if plausible, commit it to latest_power_raw and
// mark latest_power_valid.  A failed/stale read must not masquerade as a healthy
// pack (#272): pass bus_v = 0 to register a hard read failure (I2C error / CVRF
// timeout) — 0 is out of range and counts as bad.  After POWER_BAD_READ_LIMIT
// consecutive rejects, latest_power_valid is cleared so the operator sees battery
// N/A rather than a stale or garbage value.  Returns true when the sample was
// accepted.
// ---------------------------------------------------------------------------
//  #850: camera / servo high-side-switch load currents (V9/V10 only)
// ---------------------------------------------------------------------------
// U26 (camera) and U28 (servo) are TPS22811 switches whose IMON pin sources
// GIMON x ILOAD into a ground-referenced gain resistor, so
//   ILOAD = V(pin) / (IMON_GAIN_A_PER_A * R).
// V7/V8 and the mini set the GPIOs to -1 (no such part) and read NaN, which
// packPowerData encodes as 0.
//
// Attenuation: both channels land at 0.286 V at their design currents (camera
// 1.5 A into R85 = 2k, servo 3 A into R88 = 1k). ADC_ATTEN_DB_0 gives ~950 mV
// full scale = 4.98 A / 9.97 A, about 3.3x design headroom, at the finest
// resolution the part offers (1.22 mA / 2.43 mA per count). Do NOT widen the
// attenuation for "headroom": the accuracy floor is the GIMON spread
// (+/-13%), not the range, and a wider atten only coarsens every reading.
//
// Sampled on the existing 100 Hz INA230 tick, so this adds NO new wakeup and
// does not disturb light sleep (#519) — only ~240 us of conversion inside a
// tick that already blocks ~700 us polling the INA230's CVRF.
static adc_oneshot_unit_handle_t rail_adc_unit = nullptr;
static adc_cali_handle_t         rail_adc_cali = nullptr;
static bool                      rail_adc_ready = false;

static constexpr adc_atten_t kRailAtten = ADC_ATTEN_DB_0;

// GPIO8 = ADC1_CH7, GPIO9 = ADC1_CH8 on the ESP32-S3. ADC1 is not the
// WiFi-shared unit, so there is no contention with the BLE controller.
static inline adc_channel_t railChannelForGpio(int gpio)
{
    return (gpio == 8) ? ADC_CHANNEL_7 : ADC_CHANNEL_8;
}

static void initRailCurrentAdc()
{
    if constexpr (config::CAM_IMON_GPIO < 0 && config::SERVO_IMON_GPIO < 0)
    {
        ESP_LOGI("OC", "[IMON] no high-side current monitors on this board — "
                       "camera/servo current will report 0");
        return;
    }

    adc_oneshot_unit_init_cfg_t unit_cfg = {};
    unit_cfg.unit_id  = ADC_UNIT_1;
    unit_cfg.ulp_mode = ADC_ULP_MODE_DISABLE;
    if (adc_oneshot_new_unit(&unit_cfg, &rail_adc_unit) != ESP_OK)
    {
        ESP_LOGE("OC", "[IMON] ADC unit init failed — rail currents unavailable");
        return;
    }

    adc_oneshot_chan_cfg_t chan_cfg = {};
    chan_cfg.atten    = kRailAtten;
    chan_cfg.bitwidth = ADC_BITWIDTH_DEFAULT;
    if constexpr (config::CAM_IMON_GPIO >= 0)
    {
        if (adc_oneshot_config_channel(rail_adc_unit,
                                       railChannelForGpio(config::CAM_IMON_GPIO),
                                       &chan_cfg) != ESP_OK)
        {
            ESP_LOGE("OC", "[IMON] camera channel config failed");
            return;
        }
    }
    if constexpr (config::SERVO_IMON_GPIO >= 0)
    {
        if (adc_oneshot_config_channel(rail_adc_unit,
                                       railChannelForGpio(config::SERVO_IMON_GPIO),
                                       &chan_cfg) != ESP_OK)
        {
            ESP_LOGE("OC", "[IMON] servo channel config failed");
            return;
        }
    }

    // Curve fitting is the S3's scheme and is created FOR THIS attenuation —
    // the curve is per-atten, and mixing them mis-scales silently. Same trap
    // the base station's battery ADC documents.
    adc_cali_curve_fitting_config_t cali_cfg = {};
    cali_cfg.unit_id  = ADC_UNIT_1;
    cali_cfg.atten    = kRailAtten;
    cali_cfg.bitwidth = ADC_BITWIDTH_DEFAULT;
    if (adc_cali_create_scheme_curve_fitting(&cali_cfg, &rail_adc_cali) != ESP_OK)
    {
        ESP_LOGE("OC", "[IMON] ADC calibration unavailable (no eFuse cal data?) — "
                       "reporting no rail current rather than an uncalibrated guess");
        return;
    }

    rail_adc_ready = true;
    ESP_LOGI("OC", "[IMON] ready: cam GPIO%d (%.0f ohm), servo GPIO%d (%.0f ohm), "
                   "GIMON %.1f uA/A",
             config::CAM_IMON_GPIO, (double)config::CAM_IMON_R_OHM,
             config::SERVO_IMON_GPIO, (double)config::SERVO_IMON_R_OHM,
             (double)(config::IMON_GAIN_A_PER_A * 1e6f));
}

// Amps on the given IMON channel, or NaN when unavailable. NaN rather than 0
// deliberately: a board with no monitor and a board whose ADC failed are both
// "unknown", and packPowerData collapses both to 0 on the wire — but the SI
// path keeps them distinguishable from a genuine measured zero.
// How often commitPowerSample re-reads the rail currents (#1485: 10 Hz).
static constexpr uint32_t RAIL_AMPS_PERIOD_MS = 100;

// CENJARS 11-01: the camera rail's running/dark verdict (cam_draw_policy.h),
// for the FC's RunCam start, and since 2026-12-04 a GoPro's recording draw, for
// the FC's GoPro start and stop. Written by the power sampler at each 10 Hz rail
// read and read by the status serve, so it crosses tasks as one atomic byte
// plus the read's time: a verdict older than CAM_DRAW_FRESH_MS (a stalled
// sampler, an INA fault) is reported as not monitored rather than as stale.
static CamDrawPolicy::RailVerdict cam_draw;
static std::atomic<uint8_t>  cam_draw_bits{0};   // OUT_STATUS_CAM_* bits
static std::atomic<uint32_t> cam_draw_ms{0};     // millis() of the read behind them
static constexpr uint32_t CAM_DRAW_FRESH_MS = 1000;

static uint8_t camDrawStatusBits(uint32_t now_ms)
{
    const uint8_t bits = cam_draw_bits.load(std::memory_order_acquire);
    if (bits == 0) return 0;
    if ((uint32_t)(now_ms - cam_draw_ms.load(std::memory_order_relaxed)) > CAM_DRAW_FRESH_MS)
        return 0;
    return bits;
}

static float readRailAmps(int gpio, float r_ohm)
{
    if (!rail_adc_ready || gpio < 0 || r_ohm <= 0.0f) return NAN;

    // Four samples. The source impedance here is the 1-2k gain resistor —
    // ~250x lower than the base station's 500k divider, so this does not need
    // that path's 8x averaging; four is enough to halve the ADC's own noise
    // without meaningfully extending the tick.
    constexpr int kSamples = 4;
    int mv_sum = 0, taken = 0;
    const adc_channel_t ch = railChannelForGpio(gpio);
    for (int i = 0; i < kSamples; ++i)
    {
        int raw = 0;
        if (adc_oneshot_read(rail_adc_unit, ch, &raw) != ESP_OK) continue;
        int mv = 0;
        if (adc_cali_raw_to_voltage(rail_adc_cali, raw, &mv) != ESP_OK) continue;
        mv_sum += mv;
        ++taken;
    }
    if (taken == 0) return NAN;

    const float volts = ((float)mv_sum / (float)taken) * 0.001f;
    return volts / (config::IMON_GAIN_A_PER_A * r_ohm);
}

// ---------------------------------------------------------------------------
//  #1166: hold-up supercap voltage (net V_SCAP_ADC, the Tinker-Beetle)
//
//  R125/R126 halve V_SCAP onto SCAP_ADC_PIN (ADC1_CH7 on the Beetle), C144 at the
//  pin.  The TPS61094 terminates the cap at 2.5 V, so the pad sees ~1.25 V
//  plus the converter's tolerance: ADC_ATTEN_DB_6 (~0-1.75 V) is the
//  narrowest range that cannot clip it, and it needs its own calibration
//  curve — the IMON channels above run at DB_0 and the curve is per-atten.
//  Read once a second inside the existing 100 Hz INA230 tick, so this adds
//  no wakeup and does not disturb light sleep (#519).  The verdict on the
//  reading (charging / charged / never charged) is holdup_policy.h; it goes
//  to the app as the "hu" telemetry key, to the console as the [HOLDUP]
//  trace the first-article cold-start log asks for, and nowhere else — no
//  arm block.  Boards without the sense line (SCAP_ADC_PIN < 0) skip all of
//  it and their telemetry never carries the keys.
//
//  #1409: the Tinker-Mantis V10/V11 (SCAP_FROM_FC) has the same divider on the
//  FLIGHT computer's GPIO17. The FC reads it and sends it in every
//  FC_STATUS_MSG; serviceHoldup takes that reading in place of an ADC read
//  here, and the verdict, the keys and the trace are the Beetle's. While the FC
//  is off or silent the verdict is withheld (key absent), not judged stale.
// ---------------------------------------------------------------------------
static adc_cali_handle_t      scap_adc_cali  = nullptr;
static bool                   scap_adc_ready = false;
static constexpr adc_atten_t  kScapAtten     = ADC_ATTEN_DB_6;
static float                  holdup_scap_v  = NAN;     // latest cap voltage; NaN until read
static holdup_policy::Tracker holdup_tracker =
    holdup_policy::Tracker::withFitCheck(config::HOLDUP_JUMP_V,
                                         config::HOLDUP_JUMPS_NOT_FITTED,
                                         config::HOLDUP_CALM_TO_CLEAR);
static_assert((uint8_t)holdup_policy::CHARGING     == (uint8_t)TR_BLE_To_APP::HOLDUP_CHARGING &&
              (uint8_t)holdup_policy::CHARGED      == (uint8_t)TR_BLE_To_APP::HOLDUP_CHARGED &&
              (uint8_t)holdup_policy::NOT_CHARGING == (uint8_t)TR_BLE_To_APP::HOLDUP_NOT_CHARGING &&
              (uint8_t)holdup_policy::NO_READING   == (uint8_t)TR_BLE_To_APP::HOLDUP_NO_READING &&
              (uint8_t)holdup_policy::NOT_FITTED   == (uint8_t)TR_BLE_To_APP::HOLDUP_NOT_FITTED,
              "holdup_policy::State must mirror TR_BLE_To_APP::HoldupState — it is the wire value");

// ESP32-S3: ADC1_CHn is GPIO(n+1) for GPIO1-10 (the IMON helper above is the
// two-pin special case of this).
static inline adc_channel_t adc1ChannelForGpio(int gpio)
{
    return (adc_channel_t)((int)ADC_CHANNEL_0 + (gpio - 1));
}

static void initHoldupAdc()
{
    if (config::SCAP_FROM_FC)
    {
        // #1409: the V10/V11's sense line is the flight computer's GPIO17; its
        // reading arrives in FC_STATUS_MSG and serviceHoldup judges it here.
        ESP_LOGI("OC", "[HOLDUP] V_SCAP from the flight computer (FC_STATUS_MSG): charged at %.2f V, "
                       "advisory after %lu s under it; no verdict while the FC is off (#1166, #1409)",
                 (double)config::HOLDUP_CHARGED_V,
                 (unsigned long)(config::HOLDUP_LOW_ADVISORY_MS / 1000u));
        return;
    }
    if (config::SCAP_ADC_PIN < 0) return;   // no sense line on this board

    if (rail_adc_unit == nullptr)
    {
        adc_oneshot_unit_init_cfg_t unit_cfg = {};
        unit_cfg.unit_id  = ADC_UNIT_1;
        unit_cfg.ulp_mode = ADC_ULP_MODE_DISABLE;
        if (adc_oneshot_new_unit(&unit_cfg, &rail_adc_unit) != ESP_OK)
        {
            ESP_LOGE("OC", "[HOLDUP] ADC unit init failed — V_SCAP unavailable");
            return;
        }
    }
    adc_oneshot_chan_cfg_t chan_cfg = {};
    chan_cfg.atten    = kScapAtten;
    chan_cfg.bitwidth = ADC_BITWIDTH_DEFAULT;
    if (adc_oneshot_config_channel(rail_adc_unit,
                                   adc1ChannelForGpio(config::SCAP_ADC_PIN),
                                   &chan_cfg) != ESP_OK)
    {
        ESP_LOGE("OC", "[HOLDUP] V_SCAP channel config failed");
        return;
    }
    adc_cali_curve_fitting_config_t cali_cfg = {};
    cali_cfg.unit_id  = ADC_UNIT_1;
    cali_cfg.atten    = kScapAtten;
    cali_cfg.bitwidth = ADC_BITWIDTH_DEFAULT;
    if (adc_cali_create_scheme_curve_fitting(&cali_cfg, &scap_adc_cali) != ESP_OK)
    {
        ESP_LOGE("OC", "[HOLDUP] ADC calibration unavailable (no eFuse cal data?) — "
                       "reporting no V_SCAP rather than an uncalibrated guess");
        return;
    }
    scap_adc_ready = true;
    ESP_LOGI("OC", "[HOLDUP] V_SCAP sense on GPIO%d (x%.1f divider): charged at %.2f V, "
                   "advisory after %lu s under it (#1166)",
             config::SCAP_ADC_PIN, (double)config::SCAP_DIVIDER_RATIO,
             (double)config::HOLDUP_CHARGED_V,
             (unsigned long)(config::HOLDUP_LOW_ADVISORY_MS / 1000u));
}

// Cap voltage in volts, or NaN when unavailable.  Eight samples: the 50 k
// source is buffered by C144, so this is only about the ADC's own noise.
static float readHoldupVolts()
{
    if (!scap_adc_ready) return NAN;
    constexpr int kSamples = 8;
    int mv_sum = 0, taken = 0;
    const adc_channel_t ch = adc1ChannelForGpio(config::SCAP_ADC_PIN);
    for (int i = 0; i < kSamples; ++i)
    {
        int raw = 0, mv = 0;
        if (adc_oneshot_read(rail_adc_unit, ch, &raw) != ESP_OK) continue;
        if (adc_cali_raw_to_voltage(scap_adc_cali, raw, &mv) != ESP_OK) continue;
        mv_sum += mv;
        ++taken;
    }
    if (taken == 0) return NAN;
    const float pin_mv = (float)mv_sum / (float)taken;

    // The 6 dB range is good to ~1.75 V at the pad and the cap terminates at
    // 2.5 V = 1.25 V here.  Above the ceiling the number is clipped and the
    // divider or VCHG is not as built — say so once rather than report a
    // confident value.
    static bool warned_ceiling = false;
    if (pin_mv > (float)config::HOLDUP_PIN_CEILING_MV && !warned_ceiling)
    {
        warned_ceiling = true;
        ESP_LOGW("OC", "[HOLDUP] pin at %.0f mV, above the %d mV the 6 dB range is good "
                       "for — V_SCAP readings from here are clipped; check R125/R126 and VCHG (#1166)",
                 (double)pin_mv, config::HOLDUP_PIN_CEILING_MV);
    }
    return pin_mv * 0.001f * config::SCAP_DIVIDER_RATIO;
}

// Once a second: read, judge, and keep the [HOLDUP] console trace — a line
// per 50 mV of movement (every ~2.5 s through the charge ramp, every second
// through a discharge), at least one a minute, and at once on any change of
// verdict.  NOT CHARGING and NO READING are warnings; everything else is info.
static void serviceHoldup(uint32_t now_ms)
{
    if (!scap_adc_ready && !config::SCAP_FROM_FC) return;
    static bool     ever_read      = false;
    static uint32_t last_read_ms   = 0;
    static bool     ever_traced    = false;
    static uint32_t last_trace_ms  = 0;
    static float    last_traced_v  = NAN;
    static uint8_t  last_state     = holdup_policy::NONE;
    if (ever_read && (uint32_t)(now_ms - last_read_ms) < 1000u) return;
    ever_read    = true;
    last_read_ms = now_ms;

    if (config::SCAP_FROM_FC)
    {
        // #1409: the flight computer's last report, if it is current. The
        // clock is read AFTER the arrival time: the frame lands on another
        // task, and an arrival stamped after this call's now_ms would wrap the
        // unsigned age and read as 49 days stale.
        const uint32_t rx_ms  = fc_scap_rx_ms.load(std::memory_order_acquire);
        const uint32_t rep    = fc_scap_report.load(std::memory_order_relaxed);
        const uint32_t age_at = millis();
        const holdup_policy::RemoteReading r =
            holdup_policy::remoteReading((uint8_t)(rep >> 16), (uint16_t)(rep & 0xFFFFu),
                                         age_at, rx_ms, config::FC_FRAME_STALE_MS);
        if (!r.live)
        {
            // FC off, rebooting, too old to send it: nothing to judge and
            // nothing wrong. Say so once when a verdict goes away.
            if (last_state != holdup_policy::NONE)
            {
                ESP_LOGI("OC", "[HOLDUP] +%lu s no V_SCAP from the flight computer (off or silent) "
                               "— verdict withheld until it reports (#1409)",
                         (unsigned long)(now_ms / 1000u));
            }
            holdup_scap_v = NAN;
            holdup_tracker.quiet();
            last_state = holdup_policy::NONE;
            return;
        }
        holdup_scap_v = r.volts;
    }
    else
    {
        holdup_scap_v = readHoldupVolts();
    }
    const uint8_t st = holdup_tracker.update(holdup_scap_v, now_ms,
                                             config::HOLDUP_CHARGED_V,
                                             config::HOLDUP_LOW_ADVISORY_MS);
    const bool changed = (st != last_state);
    const bool due = holdup_policy::traceDue(changed, ever_traced,
                                             holdup_scap_v, last_traced_v,
                                             now_ms, last_trace_ms,
                                             config::HOLDUP_TRACE_DELTA_V,
                                             config::HOLDUP_TRACE_PERIOD_MS);
    if (due)
    {
        ever_traced   = true;
        last_trace_ms = now_ms;
        last_traced_v = holdup_scap_v;
        if (st == holdup_policy::NO_READING)
        {
            ESP_LOGW("OC", "[HOLDUP] +%lu s no reading from the hold-up cap sense (#1166)",
                     (unsigned long)(now_ms / 1000u));
        }
        else if (st == holdup_policy::NOT_FITTED)
        {
            ESP_LOGW("OC", "[HOLDUP] +%lu s V_SCAP=%.2f V — hold-up cap NOT FITTED: the sense "
                           "line jumps more than %.2f V between readings, faster than a "
                           "capacitor can move (#1166, #1485)",
                     (unsigned long)(now_ms / 1000u), (double)holdup_scap_v,
                     (double)config::HOLDUP_JUMP_V);
        }
        else if (st == holdup_policy::NOT_CHARGING)
        {
            ESP_LOGW("OC", "[HOLDUP] +%lu s V_SCAP=%.2f V — hold-up cap NOT CHARGING: under the "
                           "%.2f V bar for %lu s, the brownout bridge is not there (#1166)",
                     (unsigned long)(now_ms / 1000u), (double)holdup_scap_v,
                     (double)config::HOLDUP_CHARGED_V,
                     (unsigned long)(config::HOLDUP_LOW_ADVISORY_MS / 1000u));
        }
        else
        {
            ESP_LOGI("OC", "[HOLDUP] +%lu s V_SCAP=%.2f V (%s)",
                     (unsigned long)(now_ms / 1000u), (double)holdup_scap_v,
                     holdup_policy::stateName(st));
        }
    }
    last_state = st;
}

// ---------------------------------------------------------------------------
//  #1593: supply status inputs (Tinker-Mantis V10: PG_RAIL, VBUCK_OK)
//  #1409: and the supply record in the flight log, on every board with a
//  supply line or a hold-up cap sense
//
//  Plain inputs with their own pull-up / divider (board_v10.h). The console
//  gets the level at boot, every change as it is polled, and the counts in the
//  stats lines. The flight log gets SUPPLY_STATUS_MSG once a second and at
//  once on a change. An interrupt counts each fall too, so a fall shorter than
//  the poll still counts, and the counts, the cap voltage and the uptime are
//  latched in RTC memory: the boot after a reset reports how the run before it
//  ended, and every record of that boot carries it. supply_status_policy.h has
//  the rules. Boards without the lines (-1) compile the pins out; the latch
//  and the record still run where there is a hold-up cap to report (the
//  Beetle).
// ---------------------------------------------------------------------------
static constexpr bool kSupplyStatusWired =
    config::PG_RAIL_PIN >= 0 || config::VBUCK_OK_PIN >= 0;
static constexpr bool kScapSensed =
    config::SCAP_FROM_FC || config::SCAP_ADC_PIN >= 0;
static constexpr bool kSupplyLogged = kSupplyStatusWired || kScapSensed;
static SupplyStatus::Line supply_pg_rail;
static SupplyStatus::Line supply_vbuck_ok;

// The latch, for the boot after a reset, and the run before this boot as its
// latch left it (taken in initSupplyStatus, before the interrupts are on).
// supply_mux guards the latch: the interrupts write its falls, the poll the
// rest, and each poll reads its pin inside the lock (SupplyStatus::level).
RTC_NOINIT_ATTR static SupplyStatus::Rtc supply_rtc;
static SupplyStatus::Previous supply_prev;
static uint8_t      supply_reset_reason = 0;   // esp_reset_reason() of this boot
static portMUX_TYPE supply_mux = portMUX_INITIALIZER_UNLOCKED;

// A fall on PG_RAIL or VBUCK_OK. IRAM, like everything on the IRAM-flagged
// GPIO interrupt service; the latch is in RTC memory and esp_timer_get_time
// runs from IRAM, so a flash write cannot hold it off.
static void IRAM_ATTR supplyFallIsr(void* arg)
{
    const uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000ULL);   // millis()
    portENTER_CRITICAL_ISR(&supply_mux);
    SupplyStatus::fall(*static_cast<SupplyStatus::Latch*>(arg), now_ms);
    portEXIT_CRITICAL_ISR(&supply_mux);
}

static void configSupplyInput(int pin)
{
    gpio_config_t cfg = {};
    cfg.pin_bit_mask = 1ULL << pin;
    cfg.mode         = GPIO_MODE_INPUT;
    cfg.pull_up_en   = GPIO_PULLUP_DISABLE;     // R59 on PG_RAIL
    cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;   // R137/R138 on VBUCK_OK
    cfg.intr_type    = GPIO_INTR_DISABLE;       // installSupplyFallIsr turns it on
    gpio_config(&cfg);
}

static void installSupplyFallIsr(int pin, SupplyStatus::Latch* latch, const char* name)
{
    // TR_LoRa_Comms and the INA_ALERT path install the service with the same
    // IRAM flag; whichever comes second gets INVALID_STATE, which is fine.
    const esp_err_t isr_err = gpio_install_isr_service(ESP_INTR_FLAG_IRAM);
    if ((isr_err == ESP_OK || isr_err == ESP_ERR_INVALID_STATE) &&
        gpio_set_intr_type((gpio_num_t)pin, GPIO_INTR_NEGEDGE) == ESP_OK &&
        gpio_isr_handler_add((gpio_num_t)pin, supplyFallIsr, latch) == ESP_OK &&
        gpio_intr_enable((gpio_num_t)pin) == ESP_OK)
    {
        return;
    }
    gpio_intr_disable((gpio_num_t)pin);
    ESP_LOGW("PWR", "[SUPPLY] %s (GPIO%d) interrupt not installed: falls count at the poll "
                    "only, and one shorter than it goes unseen (#1409)", name, pin);
}

// One line's poll: read it inside the latch's lock, then log a change at once,
// as a warning when the supply went away. Returns whether this poll saw a
// change or counted a fall (the interrupt's included), for the flight log.
static bool pollSupplyLine(SupplyStatus::Line& line, SupplyStatus::Latch& latch, int pin,
                           const char* name, const char* high_means, const char* low_means,
                           uint16_t& reported_falls, uint32_t now_ms)
{
    if (pin < 0) return false;
    portENTER_CRITICAL(&supply_mux);
    const bool high = gpio_get_level((gpio_num_t)pin) != 0;
    SupplyStatus::level(latch, high, now_ms);
    const uint16_t falls = latch.falls;
    portEXIT_CRITICAL(&supply_mux);

    const SupplyStatus::Change change = SupplyStatus::sample(line, high, now_ms);
    switch (change)
    {
        case SupplyStatus::Change::First:
            ESP_LOGI("PWR", "[SUPPLY] %s (GPIO%d) %s at boot — %s", name, pin,
                     high ? "HIGH" : "LOW", high ? high_means : low_means);
            break;
        case SupplyStatus::Change::Fell:
            ESP_LOGW("PWR", "[SUPPLY] +%lu ms %s fell — %s (fall %u)",
                     (unsigned long)now_ms, name, low_means, (unsigned)falls);
            break;
        case SupplyStatus::Change::Rose:
            ESP_LOGI("PWR", "[SUPPLY] +%lu ms %s rose — %s",
                     (unsigned long)now_ms, name, high_means);
            break;
        case SupplyStatus::Change::None:
            if (falls != reported_falls)
            {
                ESP_LOGW("PWR", "[SUPPLY] +%lu ms %s fell and came back between two polls — "
                                "%s for under a poll (fall %u)",
                         (unsigned long)now_ms, name, low_means, (unsigned)falls);
            }
            break;
    }
    const bool news = (change == SupplyStatus::Change::Fell ||
                       change == SupplyStatus::Change::Rose ||
                       falls != reported_falls);
    reported_falls = falls;
    return news;
}

// One SUPPLY_STATUS_MSG into the flight log; dropped when no session is open,
// like every OC-self record.
static void supplyLogRecord(uint8_t cause, uint32_t now_ms, const SupplyStatus::Rtc& latch)
{
    const SupplyStatusData rec = SupplyStatus::record(
        (uint32_t)esp_timer_get_time(), now_ms, cause, latch,
        (uint8_t)holdup_tracker.state, supply_reset_reason, supply_prev);
    uint8_t frame[MAX_FRAME];
    size_t  frame_len = 0;
    if (TR_I2C_Interface::packMessage(SUPPLY_STATUS_MSG, (const uint8_t*)&rec, sizeof(rec),
                                      frame, sizeof(frame), frame_len))
    {
        (void)logger.enqueueFrame(frame, frame_len);
    }
}

// Every readINA230Power tick (100 Hz with the FC rail on, 1 Hz with it off),
// after serviceHoldup, so the cap reading is this tick's.
static void serviceSupplyStatus(uint32_t now_ms)
{
    if constexpr (!kSupplyLogged) return;
    static uint16_t reported_pg_falls    = 0;
    static uint16_t reported_vbuck_falls = 0;
    static bool     ever_logged          = false;
    static uint32_t last_record_ms       = 0;

    uint8_t cause = 0;
    if (pollSupplyLine(supply_pg_rail, supply_rtc.pg_rail, config::PG_RAIL_PIN, "PG_RAIL",
                       "VBATT on", "VBATT OFF: the pack eFuse has cut the rail",
                       reported_pg_falls, now_ms))
        cause |= SUPPLY_CAUSE_PG_RAIL;
    if (pollSupplyLine(supply_vbuck_ok, supply_rtc.vbuck_ok, config::VBUCK_OK_PIN, "VBUCK_OK",
                       "buck supplying", "buck gone: running on the hold-up cap",
                       reported_vbuck_falls, now_ms))
        cause |= SUPPLY_CAUSE_VBUCK_OK;

    uint8_t lines = 0;
    if (config::PG_RAIL_PIN >= 0)
        lines |= SUP_PG_RAIL_WIRED | (supply_pg_rail.high ? SUP_PG_RAIL_HIGH : 0);
    if (config::VBUCK_OK_PIN >= 0)
        lines |= SUP_VBUCK_OK_WIRED | (supply_vbuck_ok.high ? SUP_VBUCK_OK_HIGH : 0);
    if (kScapSensed)          lines |= SUP_SCAP_SENSE;
    if (config::SCAP_FROM_FC) lines |= SUP_SCAP_FROM_FC;
    const uint16_t scap_mv = SupplyStatus::scapMv(holdup_scap_v);

    portENTER_CRITICAL(&supply_mux);
    supply_rtc.alive_ms = now_ms;
    supply_rtc.lines    = lines;
    supply_rtc.scap_mv  = scap_mv;
    const SupplyStatus::Rtc latch = supply_rtc;
    portEXIT_CRITICAL(&supply_mux);

    if (cause != 0 || !ever_logged || (uint32_t)(now_ms - last_record_ms) >= 1000u)
    {
        ever_logged    = true;
        last_record_ms = now_ms;
        supplyLogRecord(cause, now_ms, latch);
    }
}

static const char* resetReasonName(uint8_t r)
{
    switch ((esp_reset_reason_t)r)
    {
        case ESP_RST_POWERON:    return "power-on";
        case ESP_RST_EXT:        return "external pin";
        case ESP_RST_SW:         return "software restart";
        case ESP_RST_PANIC:      return "panic";
        case ESP_RST_INT_WDT:    return "interrupt watchdog";
        case ESP_RST_TASK_WDT:   return "task watchdog";
        case ESP_RST_WDT:        return "watchdog";
        case ESP_RST_DEEPSLEEP:  return "deep sleep";
        case ESP_RST_BROWNOUT:   return "brownout";
        case ESP_RST_USB:        return "USB";
        case ESP_RST_JTAG:       return "JTAG";
        case ESP_RST_PWR_GLITCH: return "power glitch";
        case ESP_RST_CPU_LOCKUP: return "CPU lock-up";
        default:                 return "unknown";
    }
}

// The boot's one console line on how the run before it ended.
static void reportPreviousRun()
{
    const SupplyStatus::Previous& p = supply_prev;
    if (!p.valid)
    {
        ESP_LOGI("PWR", "[SUPPLY] run before this boot: no record (%s reset: a power-on, or "
                        "the first boot of this firmware) (#1409)",
                 resetReasonName(supply_reset_reason));
        return;
    }
    const bool fell = p.pg_rail_falls != 0 || p.vbuck_ok_falls != 0;
    char scap[16] = "none";
    if (p.scap_mv != SUPPLY_SCAP_NONE)
        snprintf(scap, sizeof(scap), "%.2f V", (double)p.scap_mv * 0.001);
    char pg[48] = "no fall";
    if (p.pg_rail_falls != 0)
        snprintf(pg, sizeof(pg), "%u fall(s), the last %lu ms before its end",
                 (unsigned)p.pg_rail_falls, (unsigned long)p.pg_rail_lead_ms);
    char vb[48] = "no fall";
    if (p.vbuck_ok_falls != 0)
        snprintf(vb, sizeof(vb), "%u fall(s), the last %lu ms before its end",
                 (unsigned)p.vbuck_ok_falls, (unsigned long)p.vbuck_ok_lead_ms);
    // A warning when a supply line fell in that run: it may be why it ended.
#define SUPPLY_PREV_RUN_ARGS "[SUPPLY] run before this boot: %lu ms, ended by a %s reset; " \
                             "PG_RAIL %s; VBUCK_OK %s; V_SCAP last %s (#1409)",               \
        (unsigned long)p.run_ms, resetReasonName(supply_reset_reason),                       \
        (p.lines & SUP_PG_RAIL_WIRED) ? pg : "not wired",                                    \
        (p.lines & SUP_VBUCK_OK_WIRED) ? vb : "not wired", scap
    if (fell) ESP_LOGW("PWR", SUPPLY_PREV_RUN_ARGS);
    else      ESP_LOGI("PWR", SUPPLY_PREV_RUN_ARGS);
#undef SUPPLY_PREV_RUN_ARGS
}

static void initSupplyStatus()
{
    if constexpr (!kSupplyLogged) return;
    // #1409: the run before, before anything of this run touches the latch.
    supply_reset_reason = (uint8_t)esp_reset_reason();
    supply_prev = SupplyStatus::takePrevious(supply_rtc);
    reportPreviousRun();
    if constexpr (config::PG_RAIL_PIN >= 0)  configSupplyInput(config::PG_RAIL_PIN);
    if constexpr (config::VBUCK_OK_PIN >= 0) configSupplyInput(config::VBUCK_OK_PIN);
    serviceSupplyStatus(millis());   // the boot levels, which arm a line that reads high
    if constexpr (config::PG_RAIL_PIN >= 0)
        installSupplyFallIsr(config::PG_RAIL_PIN, &supply_rtc.pg_rail, "PG_RAIL");
    if constexpr (config::VBUCK_OK_PIN >= 0)
        installSupplyFallIsr(config::VBUCK_OK_PIN, &supply_rtc.vbuck_ok, "VBUCK_OK");
}

// The high-pack verdict (pack_overvoltage_policy.h; loop_oc only).
// latest_power_bus_v is the voltage behind latest_power_raw: that record's
// scale stops at 10 V.
static PackOvervoltage::State pack_overvoltage;
static float                  latest_power_bus_v = NAN;

static bool packRefusesFireTest()
{
    return config::OVERVOLTAGE_REFUSES_FIRE_TEST && pack_overvoltage.refuse;
}

// What the pack is (BLE cmd 88, BatteryType.h). This computer measures the pack,
// so the setting stops here: nothing goes to the FC. A board nobody set judges
// the pack as a LiPo and says in the readback that nobody set it ("bty":-1), so
// its default is not taken for the rocket's own choice.
static uint8_t cfg_battery_type     = battery::LIPO;
static bool    cfg_battery_type_set = false;

// pack_sleep_policy.h: the run before this one ended in enterPackSleep(). Kept
// in NVS (only a battery that comes off and on again wakes the board, and RTC
// memory does not outlive that) until a phone has been told.
static bool             pack_slept_last_run = false;
static bool             pack_slept_untold   = false;
static PackSleep::Watch pack_sleep_watch;

// The battery's health for both downlinks: battery::state(), or bad while the
// pack is too high.
static SensorHealthState ocBatteryState(float volts)
{
    if (config::OVERVOLTAGE_REFUSES_FIRE_TEST && PackOvervoltage::showBad(pack_overvoltage, volts))
        return SH_BAD;
    return battery::state(cfg_battery_type, volts, config::PACK_ON_V);
}

// The voltage to show on the direct link: the measured one where the record's
// 10 V scale would clip it, so a 3S pack reads as 12.3 V and not as 10.0 V.
static float ocBatteryVolts(float record_volts)
{
    return config::OVERVOLTAGE_REFUSES_FIRE_TEST && PackOvervoltage::isOver(latest_power_bus_v)
               ? latest_power_bus_v : record_volts;
}

// One good reading into the verdict. False = a single high reading, which is
// treated as a failed read.
static bool acceptPackVoltage(float bus_v)
{
    if (!config::OVERVOLTAGE_REFUSES_FIRE_TEST) return true;
    const bool was    = pack_overvoltage.refuse;
    const bool report = PackOvervoltage::onReading(pack_overvoltage, bus_v);
    if (pack_overvoltage.refuse && !was)
        ESP_LOGE("PWR", "pack OVERVOLTAGE: %.2f V, over %.1f V. This board takes a 2S pack only. "
                        "Fire tests are refused. A flight would still fire: do not fly on it",
                 (double)bus_v, (double)PackOvervoltage::kOverV);
    else if (!pack_overvoltage.refuse && was)
        ESP_LOGW("PWR", "pack %.2f V: overvoltage cleared, fire tests allowed again", (double)bus_v);
    return report;
}

static bool commitPowerSample(float bus_v, float current_a)
{
    static uint8_t consec_bad = 0;

    if (!(bus_v == bus_v) || bus_v < POWER_BUS_V_MIN || bus_v > POWER_READ_V_MAX ||
        !acceptPackVoltage(bus_v))
    {
        if (consec_bad < 255) consec_bad++;
        if (consec_bad >= POWER_BAD_READ_LIMIT) latest_power_valid = false;
        return false;
    }
    consec_bad = 0;

    POWERDataSI psi = {};
    // FC timebase if available (aligns power with the sensor logs); else OC micros().
    psi.time_us = (latest_non_sensor_valid && latest_non_sensor.time_us != 0)
                  ? latest_non_sensor.time_us
                  : (uint32_t)micros();
    psi.voltage = bus_v;
    // Negative = discharging; the INA shunt reads load current positive, so invert.
    psi.current = -current_a * 1000.0f;
    // The charge in percent, or for a LiFePO4 pack the value that says so.
    psi.soc     = battery::chargeField(cfg_battery_type, bus_v, config::PACK_ON_V);
    // #850: the two high-side-switch load currents ride the same sample so
    // they land in the same logged frame. NaN on boards without the monitors;
    // packPowerData encodes that as 0.
    //
    // #1485: sampled at 10 Hz and held in between, not read on every 100 Hz
    // sample: the eight ADC conversions per sample cost ~5 % of the loop core
    // on the V9 (bench A/B), and 10 Hz is plenty for a camera or servo rail.
    // The logged 100 Hz stream therefore repeats each value ~10 times.
    static bool     rail_amps_read = false;
    static uint32_t rail_amps_ms   = 0;
    static float    cam_a = NAN, servo_a = NAN;
    const uint32_t  rail_now_ms = millis();
    if (!rail_amps_read || (uint32_t)(rail_now_ms - rail_amps_ms) >= RAIL_AMPS_PERIOD_MS)
    {
        rail_amps_read = true;
        rail_amps_ms   = rail_now_ms;
        cam_a   = readRailAmps(config::CAM_IMON_GPIO, config::CAM_IMON_R_OHM);
        servo_a = readRailAmps(config::SERVO_IMON_GPIO, config::SERVO_IMON_R_OHM);
        cam_draw.update(cam_a);
        cam_draw_ms.store(rail_now_ms, std::memory_order_relaxed);
        cam_draw_bits.store(
            (uint8_t)((cam_draw.monitored()     ? OUT_STATUS_CAM_MONITORED_BIT : 0) |
                      (cam_draw.drawing()       ? OUT_STATUS_CAM_DRAWING_BIT   : 0) |
                      (cam_draw.recordingDraw() ? OUT_STATUS_CAM_REC_DRAW_BIT  : 0)),
            std::memory_order_release);
    }
    psi.cam_current   = cam_a;
    psi.servo_current = servo_a;
    sensor_converter.packPowerData(psi, latest_power_raw);
    latest_power_bus_v = bus_v;
    latest_power_valid = true;
    return true;
}

// Rail-on INA230 config: one 332 us shunt and one 332 us bus conversion,
// repeated continuously, so the registers always hold a sample under a
// millisecond old. #1485: this used to be power-down plus a triggered
// conversion per read, polled for ready with 100 us busy-waits — six or seven
// I2C transactions and ~1.7 ms of CPU a read, 17 % of the loop core at the
// 100 Hz read rate on the V9. Power-down saves the part's ~0.3 mA, which only
// matters with the rail off; low-power mode still switches to its own
// continuous 1024-sample averaging (ina_continuous).
//
// #1553: while consent is up (ina_guard) this writes the guard config
// instead — 140 us + 140 us — so a CVRF recovery cannot slow the trip down.
static void ina230ConfigureForRailOn()
{
    using namespace PyroFaultTrip;
    ina230.writeRegister(INA230_Reg::CONFIGURATION,
                         configWord(ina_guard ? InaConfig::Guard : InaConfig::RailOn));
    ina_continuous = false;
}

// The boot path's Mask/Enable write (pyro_fault_trip_policy.h, bootMaskEnable):
// CNVR OR'd into what the register holds, as TR_INA230::enableConversionReadyAlert
// did, on every board but one whose ALERT drives the hardware arm trip, which
// gets the whole word, nothing on the pin, whatever the register held. The
// INA230 is on the always-on rail and keeps the register across our resets.
static void ina230BootMaskEnable()
{
    using namespace PyroFaultTrip;
    constexpr bool kAlertWired = config::INA_ALERT_PIN >= 0;
    constexpr bool kAlertTrips = config::INA_ALERT_DRIVES_ARM_TRIP;
    uint16_t me = 0;
    const bool me_ok = ina230.readMaskEnable(&me) == TR_INA230_OK;
    if (!bootWritesMaskEnable(me_ok, kAlertTrips)) return;
    if (ina230.writeRegister(INA230_Reg::MASK_ENABLE,
                             bootMaskEnable(me_ok ? me : 0, kAlertWired, kAlertTrips)) != TR_INA230_OK &&
        kAlertTrips)
        ESP_LOGE("PWR", "INA230 Mask/Enable not cleared — whatever it holds is on the ALERT "
                        "that trips the arm");
}

static void readINA230Power()
{
    // #1166: the hold-up cap rides this tick (one read a second of it), on
    // both power states and whether or not the INA230 is answering. So do
    // the V10's supply status lines (#1593) and the supply record in the
    // flight log, which takes this tick's cap reading (#1409).
    serviceHoldup(millis());
    serviceSupplyStatus(millis());

    if (!ina230_ok) return;

    // The part converts continuously while the rail is up
    // (ina230ConfigureForRailOn), finishing a sample every ~0.66 ms. CVRF
    // (Conversion Ready Flag, bit 3 of Mask/Enable) is set by every finished
    // conversion and cleared by this read, so between two reads 10 ms apart it
    // is always set — unless the part has stopped converting, in which case
    // the voltage and current below would be stale. Treat that (and any I2C
    // read error) as a failed sample (#272) by passing 0 V, which
    // commitPowerSample rejects, and put the conversions back.
    uint16_t me = 0;
    const bool cvrf = ina230.readMaskEnable(&me) == TR_INA230_OK && (me & (1 << 3));
    if (!cvrf) ina230ConfigureForRailOn();
    float bus_v = 0.0f, current_a = 0.0f;
    const bool read_ok = cvrf
        && ina230.readBusVoltage_V(&bus_v) == TR_INA230_OK
        && ina230.readCurrent_A(&current_a) == TR_INA230_OK;
    commitPowerSample(read_ok ? bus_v : 0.0f, read_ok ? current_a : 0.0f);
}

// ---------------------------------------------------------------------------
//  #519 power-config guard — fail the BUILD, not the ammeter.
//
//  sdkconfig is generated and OVERRIDES sdkconfig.defaults, so a checkout whose
//  sdkconfig predates a defaults change silently builds current source against
//  the old config. Third bite of this trap (after #518, #519): on 2026-07-15 a
//  rebuild from a stale sdkconfig shipped MAIN_XTAL as the BT low-power clock —
//  the controller then holds a permanent no_light_sleep PM lock, light sleep
//  never engages, and OC idle sat at ~7 mA instead of ~1 mA with no warning
//  anywhere. Each symbol below is one the OC's idle-power contract rides on.
//
//  If this fires, do NOT edit sdkconfig — regenerate it from the authoritative
//  defaults:  rm sdkconfig && idf.py build
//  If you are intentionally changing the power config, change
//  sdkconfig.defaults and update this guard in the same commit.
// ---------------------------------------------------------------------------
#if defined(ESP_PLATFORM)
#if !defined(CONFIG_PM_ENABLE)
#error "Stale sdkconfig: CONFIG_PM_ENABLE missing — DFS + light sleep compile out entirely. rm sdkconfig && idf.py build (#519)"
#endif
#if !defined(CONFIG_FREERTOS_USE_TICKLESS_IDLE)
#error "Stale sdkconfig: CONFIG_FREERTOS_USE_TICKLESS_IDLE missing — esp_pm_configure(light_sleep_enable) will fail at runtime. rm sdkconfig && idf.py build (#519)"
#endif
#if !defined(CONFIG_RTC_CLK_SRC_EXT_CRYS)
#error "Stale sdkconfig: RTC slow clock is not the 32.768 kHz crystal (CONFIG_RTC_CLK_SRC_EXT_CRYS) — prerequisite for the BT 32k LP clock. rm sdkconfig && idf.py build (#519)"
#endif
#if !defined(CONFIG_BT_CTRL_LPCLK_SEL_EXT_32K_XTAL)
#error "Stale sdkconfig: BT low-power clock is not the 32 kHz crystal (CONFIG_BT_CTRL_LPCLK_SEL_EXT_32K_XTAL) — the controller holds no_light_sleep forever and idle is ~7 mA, not ~1 mA. rm sdkconfig && idf.py build (#519)"
#endif
#if !defined(CONFIG_USJ_NO_AUTO_LS_ON_CONNECTION)
#error "Stale sdkconfig: CONFIG_USJ_NO_AUTO_LS_ON_CONNECTION missing — light sleep will kill the USB console on the bench. rm sdkconfig && idf.py build (#519)"
#endif
#endif  // ESP_PLATFORM

// ---------------------------------------------------------------------------
//  Boot-flash guard for the Tinker-Beetle and the Tinker-Mantis V11 — fail
//  the BUILD, not the board.
//
//  Their out computers boot from the 4 MB of flash inside an ESP32-S3FH4R2,
//  so their images have to declare 4 MB. A larger declaration is the
//  one mistake nothing at runtime can report: the bootloader finds less flash
//  than the image header claims and stops there, before app_main and before
//  any log of ours (docs/board-versioning.md, "Boot NOR size per revision").
//
//  The declaration comes from sdkconfig.defaults.flash4mb, which the project
//  CMakeLists adds for -DTR_BOARD_M2=1 and for -DTR_BOARD_V10=1
//  -DTR_MANTIS_V11=1, and the stale-sdkconfig trap above applies to it: a
//  build dir configured before that overlay applied to it keeps the base 8 MB
//  and the 8 MB partition table, and builds without complaint. If this fires,
//  delete that build dir's sdkconfig and build again.
// ---------------------------------------------------------------------------
#if defined(ESP_PLATFORM) && TR_BOARD_M2 && !defined(CONFIG_ESPTOOLPY_FLASHSIZE_4MB)
#error "Stale sdkconfig: a Tinker-Beetle (TR_BOARD_M2) image must declare 4 MB of flash (CONFIG_ESPTOOLPY_FLASHSIZE_4MB, from sdkconfig.defaults.flash4mb) — its ESP32-S3FH4R2 has no more, and the bootloader of an 8 MB image refuses it. rm build_m2/sdkconfig && idf.py -B build_m2 -DTR_BOARD_M2=1 build"
#endif
#if defined(ESP_PLATFORM) && TR_MANTIS_V11 && !defined(CONFIG_ESPTOOLPY_FLASHSIZE_4MB)
#error "Stale sdkconfig: a Tinker-Mantis V11 (TR_MANTIS_V11) image must declare 4 MB of flash (CONFIG_ESPTOOLPY_FLASHSIZE_4MB, from sdkconfig.defaults.flash4mb) — its ESP32-S3FH4R2 has no more, and the bootloader of an 8 MB image refuses it. rm build_v11/sdkconfig && idf.py -B build_v11 -DTR_BOARD_V10=1 -DTR_MANTIS_V11=1 build"
#endif

// ==========================================================================
// SECTION: Clock sources, low-power mode, and boot USB-serial grace
// ==========================================================================
// ---------------------------------------------------------------------------
//  Low-power mode helpers
//  Called at boot and when power rail is turned OFF.
//  NOTE: Light sleep, BT modem sleep, and reduced TX power disabled —
//  they caused BLE discoverability issues on the Arduino build.
//  These optimisations are active in the ESP-IDF build (tinkerrocket-idf)
//  which has proper sdkconfig support.
// ---------------------------------------------------------------------------
// ---------------------------------------------------------------------------
// #541: light-sleep grace so USB enumeration can finish.
//
// Light sleep is held off by exactly two locks: the BT controller's (only when
// its LP clock fell back to main XTAL) and the USJ driver's
// USJ_NO_AUTO_LS_ON_CONNECTION lock — which is only taken once a USB
// connection is DETECTED. Right after a chip reset, host re-enumeration takes
// ~1 s; on a 32k-crystal boot (BT lock absent) nothing holds sleep off during
// that window, and losing the race wedges the USJ so the host never sees the
// port again until a physical re-plug (bench 2026-07-17: 2 transient + 3
// re-plug-required incidents in one day, all immediately after resets; the BS,
// which runs no light sleep, has never dropped once).
//
// Hold ESP_PM_NO_LIGHT_SLEEP for the first kBootUsjGraceMs after light sleep
// is enabled, then release. On battery (no host) this delays the first
// possible sleep by 10 s once per boot — irrelevant to flight power.
// ---------------------------------------------------------------------------
#if defined(CONFIG_PM_ENABLE)
static esp_pm_lock_handle_t s_boot_usj_grace_lock = nullptr;
static esp_timer_handle_t   s_boot_usj_grace_timer = nullptr;
static bool                 s_boot_usj_grace_held = false;
static constexpr uint32_t   kBootUsjGraceMs = 10000;

static void bootUsjGraceExpired(void*)
{
#if defined(TR_OC_BENCH_DEBUG)
    // Bench-debug image: never release. Light sleep powers down the USB
    // Serial/JTAG peripheral the console rides on (ESP_CONSOLE_UART_NUM=-1,
    // secondary none — USJ is the ONLY console), so once this lock drops the
    // OC goes permanently silent to a host, ~11 s after every boot.
    //
    // That used to be masked: before #519 the BT controller took its own
    // no_light_sleep lock on MAIN_XTAL, so an OC with BLE up never slept and
    // the console stayed alive. #519 moved the BT LP clock to the 32k crystal
    // — the power win — and with it went the accidental console lifeline.
    // Found on the bench 2026-07-28 while trying to get OC-side evidence for
    // #627: four capture attempts, all silent from exactly this line onward.
    //
    // Holding forever costs the whole #519 saving (~22 mA vs ~1 mA), which is
    // why this is opt-in and stamped into the version string — a bench image
    // must never be mistaken for a flight image.
    ESP_LOGW("PWR", "BENCH DEBUG: holding ESP_PM_NO_LIGHT_SLEEP for the whole "
                    "session so the USJ console stays alive — light sleep is "
                    "DISABLED and idle current is ~22 mA. Do NOT fly this image.");
    (void)s_boot_usj_grace_held;
    return;
#else
    if (s_boot_usj_grace_held)
    {
        s_boot_usj_grace_held = false;
        esp_pm_lock_release(s_boot_usj_grace_lock);
        ESP_LOGI("PWR", "USB-enumeration grace over — light sleep unblocked");
    }
#endif
}

static void holdBootUsjGrace()
{
    if (s_boot_usj_grace_lock == nullptr &&
        esp_pm_lock_create(ESP_PM_NO_LIGHT_SLEEP, 0, "usj_boot_grace",
                           &s_boot_usj_grace_lock) != ESP_OK)
    {
        return;  // lock unavailable — no grace, same behavior as before #541
    }
    if (s_boot_usj_grace_timer == nullptr)
    {
        const esp_timer_create_args_t args = {
            .callback = bootUsjGraceExpired,
            .arg = nullptr,
            .dispatch_method = ESP_TIMER_TASK,
            .name = "usj_grace",
            .skip_unhandled_events = true,
        };
        if (esp_timer_create(&args, &s_boot_usj_grace_timer) != ESP_OK)
        {
            return;
        }
    }
    if (!s_boot_usj_grace_held)
    {
        s_boot_usj_grace_held = true;
        esp_pm_lock_acquire(s_boot_usj_grace_lock);
    }
    esp_timer_stop(s_boot_usj_grace_timer);
    esp_timer_start_once(s_boot_usj_grace_timer,
                         (uint64_t)kBootUsjGraceMs * 1000ULL);
#if defined(TR_OC_BENCH_DEBUG)
    ESP_LOGW("PWR", "BENCH DEBUG build — the USB console will stay alive past "
                    "the %lu ms grace instead of going quiet (#627 bench).",
             (unsigned long)kBootUsjGraceMs);
#else
    ESP_LOGI("PWR", "Light sleep held %lu ms for USB enumeration (#541)",
             (unsigned long)kBootUsjGraceMs);
#endif
}
#endif  // CONFIG_PM_ENABLE

// ---------------------------------------------------------------------------
// #541: second chance for the 32.768 kHz crystal, BEFORE BT init.
//
// IDF's boot-time selection gives the crystal exactly RTC_XTAL_CAL_RETRY(=1)+1
// calibration attempts of ~92 ms each (RTC_CLK_CAL_CYCLES=3000) before
// silently falling back to the internal 150 kHz RC — and the BT controller
// then picks main XTAL as its LP clock, quietly reverting the whole #519
// power win ("light sleep will not be able to apply"). Bench data (#541):
// this board's crystal starts 7/7 COLD but intermittently fails WARM, and a
// warm tuning-fork crystal can need hundreds of ms — more than IDF's window.
//
// The knobs that don't work: ESP_SYSTEM_RTC_EXT_XTAL_BOOTSTRAP_CYCLES is a
// STUB on S3 (rtc_clk_32k_bootstrap() ignores its argument), and the retry
// count is a hardcoded #define in IDF's clk.c. So: if the slow clock fell
// back, re-enable the crystal here and give it up to 2 s of extra attempts.
// On success, adopt it (source switch + fresh calibration) so BT and light
// sleep still get the crystal; on failure, say so LOUDLY — before this, the
// only tell was one easily-missed BT_INIT info line.
// ---------------------------------------------------------------------------
static void retry32kCrystal()
{
#if defined(CONFIG_RTC_CLK_SRC_EXT_CRYS)
    if (rtc_clk_slow_src_get() == SOC_RTC_SLOW_CLK_SRC_XTAL32K)
    {
        return;  // crystal came up during boot — nothing to do
    }
    ESP_LOGW("PWR", "32k crystal failed at boot (RTC fell back to internal RC) "
                    "— retrying up to 2 s before BT init (#541)");
    rtc_clk_32k_enable(true);
    uint32_t cal = 0;
    int attempts = 0;
    const int64_t deadline_us = esp_timer_get_time() + 2000000;
    while (esp_timer_get_time() < deadline_us)
    {
        attempts++;
        // Times out (returns 0) in ~100 ms if the crystal isn't oscillating.
        cal = rtc_clk_cal(CLK_CAL_32K_XTAL, CONFIG_RTC_CLK_CAL_CYCLES);
        if (cal != 0) break;
    }
    if (cal != 0)
    {
        rtc_clk_slow_src_set(SOC_RTC_SLOW_CLK_SRC_XTAL32K);
        // Recalibrate against the now-selected source and publish the period
        // so RTC timekeeping stays consistent (same pair of calls IDF's own
        // select_rtc_slow_clk() makes).
        const uint32_t slow_cal =
            rtc_clk_cal(CLK_CAL_RTC_SLOW, CONFIG_RTC_CLK_CAL_CYCLES);
        if (slow_cal != 0)
        {
            esp_clk_slowclk_cal_set(slow_cal);
        }
        ESP_LOGI("PWR", "32k crystal recovered on attempt %d — RTC and BT LP "
                        "clock will use the crystal after all (#541)", attempts);
    }
    else
    {
        rtc_clk_32k_enable(false);
        ESP_LOGE("PWR", "32k CRYSTAL DID NOT START after +2 s of retries "
                        "(#541 warm-start failure?) — BT LP clock falls back "
                        "to main XTAL; #519 light sleep is INERT this boot. "
                        "Hardware check (drive/load caps) indicated.");
    }
#endif  // CONFIG_RTC_CLK_SRC_EXT_CRYS
}

static void enterLowPowerMode()
{
#if defined(CONFIG_PM_ENABLE)
    // Low-power idle: 80 MHz max (BLE needs 80 MHz APB), 40 MHz min via DFS.
    //
    // #519: light sleep is now ENABLED here. It used to be off "because btLS
    // blocks it; USB-Serial-JTAG incompatible" — both reasons are now handled:
    //
    //  - "btLS blocks it": the BT controller sets no_light_sleep when its
    //    low-power clock is the MAIN_XTAL (bt.c). Pointing that clock at the
    //    board's 32.768 kHz crystal instead (RTC_CLK_SRC_EXT_CRYS +
    //    BT_CTRL_LPCLK_SEL_EXT_32K_XTAL) means it never sets that flag. This was
    //    NOT a hardware limitation, it was a config we chose. Bench-confirmed:
    //    "BLE_INIT: Using external 32.768 kHz crystal/oscillator as clock source".
    //
    //  - "USB-Serial-JTAG incompatible": true, but ESP-IDF handles it for us.
    //    CONFIG_USJ_NO_AUTO_LS_ON_CONNECTION makes the USJ driver hold an
    //    ESP_PM_NO_LIGHT_SLEEP lock while the USB port is actually connected and
    //    release it when it is unplugged. So the console keeps working on the
    //    bench, and light sleep engages in flight when USB is gone — which is the
    //    only time idle current matters anyway.
    //
    // MEASUREMENT GOTCHA: with USB plugged in, that lock is held and the chip will
    // NOT light-sleep. Idle current has to be measured on battery, USB detached,
    // or you will see no change and wrongly conclude this did nothing.
    esp_pm_config_t pm_cfg = {};
    pm_cfg.max_freq_mhz = 80;
    pm_cfg.min_freq_mhz = 40;
    pm_cfg.light_sleep_enable = true;
    esp_err_t pm_err = esp_pm_configure(&pm_cfg);
    if (pm_err == ESP_OK)
        ESP_LOGI("PWR", "Low-power mode: 80/40 MHz DFS, light sleep ON "
                        "(held off while USB is connected)");
    else
        ESP_LOGE("PWR", "esp_pm_configure failed: %s", esp_err_to_name(pm_err));

    // #541: give USB enumeration a sleep-free window (see holdBootUsjGrace).
    // Re-armed on every low-power entry — a rail-off transition can coincide
    // with a fresh host attach on the bench, same race.
    holdBootUsjGrace();

    // BLE TX power reduction handled by NimBLE config in sdkconfig
#else
    // Arduino IDE build: no light sleep available
    ESP_LOGI("PWR", "Low-power mode (CPU stays at %d MHz)", getCpuFrequencyMhz());
#endif
}

static void exitLowPowerMode()
{
#if defined(CONFIG_PM_ENABLE)
    // Disable light sleep and run at full speed for active mode.
    // This prevents BLE notification drops during NAND logging.
    esp_pm_config_t pm_cfg = {};
    pm_cfg.max_freq_mhz = CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ;  // full speed
    pm_cfg.min_freq_mhz = CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ;  // no DFS
    pm_cfg.light_sleep_enable = false;
    esp_err_t pm_err = esp_pm_configure(&pm_cfg);
    if (pm_err == ESP_OK)
        ESP_LOGI("PWR", "Light sleep DISABLED, CPU locked at %d MHz",
                 CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ);
    else
        ESP_LOGW("PWR", "esp_pm_configure disable failed: %s",
                 esp_err_to_name(pm_err));
#endif
    ESP_LOGI("PWR", "Full performance mode (%d MHz)", CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ);
}

// ==========================================================================
// SECTION: BLE connection-parameter policy
// ==========================================================================
// #519: both of these took a conn_handle argument and BOTH call sites passed a
// literal 0 — while NimBLE had handed out handle 1. So every request failed with
// "GAP update_params: connection not found; conn_handle=0x0000" and neither the
// slow (low-power) nor the fast (file-transfer) parameters have EVER been applied.
// They now take no handle and read the live one from the BLE layer.
// #524: go through TR_BLE_To_APP rather than calling ble_gap_update_params() here.
// It records the requested set, so when iOS rejects with a transaction collision the
// retry re-asks for THE SAME set. Calling the HCI directly bypassed that: the retry
// path had its own hardcoded 15-30 ms, so a SLOW request that lost a collision race
// came back as a FAST one and silently cancelled low-power mode.
//
// The negotiated result is reported by TR_BLE_To_APP's CONN_UPDATE handler, which logs
// the interval actually in force — the peer is free to counter (#503).
static void applyBLEParams(const char* what, const struct ble_gap_upd_params& params)
{
    if (ble_app.connHandle() == 0xFFFF)
    {
        ESP_LOGW("BLE", "%s conn params skipped — not connected", what);
        return;
    }
    ble_app.requestConnParams(params.itvl_min, params.itvl_max,
                              params.latency, params.supervision_timeout, what);
}

// #542: how long after the connect-time config push to keep the FAST link
// before dropping to the low-power idle set. The app's connect burst (identity,
// config readbacks, MagCal read, settings sync) keeps issuing commands for a few
// seconds past the push; dropping to 200 ms/latency-4 mid-burst made every
// remaining exchange cost ~500 ms (measured: first command 57 ms, then
// 300-800 ms — 5-8 s of "connecting…" in the app). 8 s covers the burst with
// generous margin (the whole burst takes ~1-2 s on a fast link) and costs ~8 s
// of fast-interval idle current once per connection — negligible.
static constexpr uint32_t kSlowParamsDeferMs = 8000;

// Slow parameters for low-power idle: fewer BLE wakeups is the single biggest
// lever on idle current. Within Apple's envelope: min >= 15 ms; max >= min + 15 ms;
// latency <= 30; itvl_max * (latency + 1) = 1000 ms <= 2 s; supervision timeout
// (4 s) > itvl_max * (latency + 1) * 3 = 3 s, and <= 6 s.
static void requestSlowBLEParams()
{
    struct ble_gap_upd_params params = {};
    params.itvl_min = 0x50;              // 100ms  (units of 1.25ms)
    params.itvl_max = 0xA0;              // 200ms
    params.latency = 4;                  // Skip up to 4 connection events (~1 s effective)
    params.supervision_timeout = 400;    // 4 seconds (units of 10ms)
    params.min_ce_len = 0;
    params.max_ce_len = 0;
    applyBLEParams("Slow (low-power)", params);
}

// Fast parameters for file transfer.
// #503: this asked for itvl_min = 0x06 = 7.5 ms, which is BELOW iOS's 15 ms floor
// and could never be granted — the same bug fixed in TR_BLE_To_APP, living on in a
// second copy here. Now inside Apple's envelope (15-30 ms), like the shared path.
static void requestFastBLEParams()
{
    struct ble_gap_upd_params params = {};
    params.itvl_min = 0x0C;              // 15ms — iOS minimum; below this is refused
    params.itvl_max = 0x18;              // 30ms — must be >= min + 15 ms
    params.latency = 0;                  // No slave latency
    params.supervision_timeout = 200;    // 2 seconds (units of 10ms)
    params.min_ce_len = 0;
    params.max_ce_len = 0;
    applyBLEParams("Fast (transfer)", params);
}

// #524: never start a transfer on the idle link.
//
// Bench 2026-07-14: the Power-On fast-param request lost a collision race with iOS
// (status=554 x4), the retry budget ran out, and the link stayed at 200 ms / latency 4
// — a ONE SECOND effective event period, 33x slower than the fast link. The download
// that followed aborted after 5 kB of an 8.5 MB file.
//
// This is very likely also the original "~50% data loss" that the old fixed 30 ms
// per-chunk delay was invented to hide: a download on the idle link drains 33x slower,
// so of course the notify queue overflowed. The delay throttled the producer enough to
// survive it, and we spent years believing the phone could not keep up.
//
// So: ask again, at the point where it actually matters, and give the peer a moment to
// answer before streaming. Not fatal if it never lands — sendFileChunk's budget now
// scales with the link, so a slow transfer completes rather than aborting — but say so.
static constexpr uint32_t FAST_LINK_EVENT_MS_MAX = 60;    // 30 ms interval, latency 0, + slack
static constexpr uint32_t FAST_LINK_WAIT_MS      = 3000;

static void ensureFastLinkForTransfer()
{
    if (ble_app.effectiveEventMs() <= FAST_LINK_EVENT_MS_MAX) return;   // already fast

    ESP_LOGW("BLE", "Link too slow for a transfer (%lu ms effective) — asking for fast params",
             (unsigned long)ble_app.effectiveEventMs());
    requestFastBLEParams();

    // Waiting here is free: this is a ground operation, and oc_loop is already given
    // over to the transfer.
    const uint32_t deadline = millis() + FAST_LINK_WAIT_MS;
    while ((int32_t)(deadline - millis()) > 0)
    {
        delay(50);
        if (phoneIoLaunchHeard()) return;   // #2157 E5: the caller gives it up
        if (ble_app.effectiveEventMs() <= FAST_LINK_EVENT_MS_MAX)
        {
            ESP_LOGI("BLE", "Link now %lu ms effective — starting transfer",
                     (unsigned long)ble_app.effectiveEventMs());
            return;
        }
    }
    ESP_LOGW("BLE", "Fast params never took (still %lu ms effective) — transfer will be SLOW "
                    "but will complete",
             (unsigned long)ble_app.effectiveEventMs());
}

// ==========================================================================
// SECTION: Derived telemetry (altitude and speed)
// ==========================================================================
static void updateDerivedAltitudeFromBMP()
{
    if (!latest_bmp_valid)
    {
        return;
    }

    BMP585DataSI bmp_si = {};
    sensor_converter.convertBMP585Data(latest_bmp_raw, bmp_si);
    const float p = bmp_si.pressure;
    // #1149 item 2: the same band the FC applies before letting a sample touch
    // its own altitude math (#260). The FC range-checks, then transmits the RAW
    // frame regardless of its own verdict — so a sample it rejected still
    // arrived here, where the only gate was `p <= 0`.
    //
    // One corrupted frame was permanent: while not INFLIGHT it becomes
    // ground_pressure_pa with no bounds check, and max_alt_m is LATCHED with
    // std::max behind a -500..100000 m output gate that a garbage baseline
    // sails through. Both are what the LoRa builder and the BLE telemetry
    // report, so the flight's max altitude was wrong on the wire and never
    // recovered. Finite bounds also reject NaN and +/-Inf.
    if (!(p >= BMP_PRESSURE_MIN_PA && p <= BMP_PRESSURE_MAX_PA))
    {
        oc_bmp_bad_reads++;
        // #1149 item 2: this counter used to be incremented and read by NOTHING
        // — not logged, not in telemetry, not in the storage stats — while its
        // own comment promised a fault "countable at both ends" mirroring the
        // FC's dbg_bmp_bad_reads. The bench item asks the operator to confirm
        // it reads 0 on a healthy board, which was not possible at all.
        //
        // Reported HERE rather than on a periodic line, for two reasons. A
        // healthy board should say nothing, so "0" needs no line and a silent
        // log IS the pass. And the obvious periodic home — the OC stats block —
        // is gated on config::VERBOSE_DEBUG and so never prints in a shipping
        // build, which is exactly the trap that left this unreadable before.
        // Rate-limited because a stuck sensor would otherwise flood at sample
        // rate; the count carries the true total.
        {
            static uint32_t last_bad_log_ms = 0;
            const uint32_t now_bad_ms = millis();
            if (oc_bmp_bad_reads == 1 ||
                (uint32_t)(now_bad_ms - last_bad_log_ms) >= 10000u) {
                last_bad_log_ms = now_bad_ms;
                ESP_LOGW("OC", "bmp_bad_reads=%lu — pressure sample outside the "
                               "shared band (p=%.0f Pa); the FC counts its half "
                               "as bmp_bad on the [SENSOR] line (#1149)",
                         (unsigned long)oc_bmp_bad_reads, (double)p);
            }
        }
        return;
    }

    // Track baseline pressure while not in-flight so pressure altitude is near zero before launch.
    //
    // #1150: "not in-flight" has to be the FC's word, not the boot default.
    // latest_rocket_state reads INITIALIZATION until the first NonSensor frame
    // lands, and after an in-flight OC reset (#825/#1176) this parser re-joins
    // the FC's stream mid-flight with every dedup baseline at zero -- so the
    // first BMP frame to beat the first NonSensor frame (same 500 Hz, baro
    // earlier in each FC loop pass: more often than not) became the "pad"
    // reference at altitude, and pressure_alt/max_alt were wrong for the rest
    // of the flight. A flight this OC did not watch from the pad gets its
    // reference from the FC's own snapshot instead (SNAPSHOT_MSG branch);
    // until that lands, pressure_alt holds at 0 rather than lying.
    //
    // The reference is not the newest sample, though: the motor lighting pulls
    // the bay's pressure down before the FC detects launch (Monarch
    // 2026-12-13: from 90 ms early, 6.7 kPa at the deepest), and the last pad
    // sample became a reference 287 m above the pad. PadReference keeps the
    // newest 0.5 s out of it; for the first 0.75 s of pad samples after a boot
    // there is nothing that old yet, and the newest sample stands in as before.
    const uint32_t bmp_t_us = latest_bmp_raw.time_us;
    if (ground_baseline::trackFromBaro(latest_non_sensor_valid,
                                       latest_rocket_state == INFLIGHT))
    {
        pad_reference.add(bmp_t_us, p);
        float ref_pa = p;
        (void)pad_reference.reference(bmp_t_us, ref_pa);
        ground_pressure_pa = ref_pa;
        ground_pressure_set = true;
    }

    if (ground_pressure_set && ground_pressure_pa > 0.0f)
    {
        pressure_alt_m = 44330.0f * (1.0f - powf(p / ground_pressure_pa, 1.0f / 5.255f));
    }
    else
    {
        pressure_alt_m = 0.0f;
    }

    // Altitude rate now comes from FlightComputer KF via NonSensorData
    // (no local finite-difference needed).
    // The maximum: ChargeCutMax drops physically impossible altitudes (corrupt
    // I2S frames; the band is ground_baseline's, so the #1150 snapshot
    // adoption cannot latch what this won't), takes each 50 ms bin's median,
    // and leaves out every deployment charge's pressure pulse (charges arrive
    // on NonSensor frames). Without a reference there is no altitude to keep.
    if (ground_pressure_set)
    {
        alt_max_policy.addSample(bmp_t_us, pressure_alt_m);
        max_alt_m = alt_max_policy.max();
    }
}

static void updateDerivedSpeedFromNonSensor()
{
    if (!latest_non_sensor_valid)
    {
        return;
    }

    // Don't track speed until EKF is running (state > INITIALIZATION)
    // — velocity fields are uninitialized garbage before the EKF starts.
    if (latest_non_sensor.rocket_state <= INITIALIZATION)
    {
        return;
    }

    const float e = (float)latest_non_sensor.e_vel / 100.0f;
    const float n = (float)latest_non_sensor.n_vel / 100.0f;
    const float u = (float)latest_non_sensor.u_vel / 100.0f;
    const float speed = sqrtf(e * e + n * n + u * u);

    // SpeedMax rejects physically impossible speeds (corrupt I2S frames can
    // produce garbage), pauses while a per-detector apogee flag is up, and
    // stops for good at the FC's master apogee: the per-detector flags are
    // leaky counters that let go on the descent, and the filter's unaided
    // speed under canopy got in (Monarch 2026-12-13: 1,288 m/s).
    const bool alt_apogee = nsFlagSet(latest_non_sensor.flags, NSF_ALT_APOGEE);
    const bool vel_apogee = nsFlagSet(latest_non_sensor.flags, NSF_VEL_APOGEE);
    const bool master_apogee = nsFlagSet(latest_non_sensor.apogee_flags, NSF2_MASTER_APOGEE);
    speed_max_policy.add(speed, master_apogee, alt_apogee || vel_apogee);
    max_speed_mps = speed_max_policy.max();
}

// The charges the barometer must not count toward max_alt: the FC's
// deployment-detected edge, and each pyro channel's fired edge (set at the END
// of its pulse; ChargeCutMax::pyroFiredAt moves it back to the start). Then the
// clock moves on, so a barometer that went quiet still has its last bins counted.
static void updateChargeCutFromNonSensor()
{
    const uint32_t t_us = latest_non_sensor.time_us;
    const uint8_t  af   = latest_non_sensor.apogee_flags;
    const uint8_t  ps   = latest_non_sensor.pyro_status;
    if ((af & NSF2_DEPLOYED) && !(prev_ns_apogee_flags & NSF2_DEPLOYED))
        alt_max_policy.chargeAt(t_us);
    static constexpr uint8_t kFired[4] = { PSF_CH1_FIRED, PSF_CH2_FIRED,
                                           PSF_CH3_FIRED, PSF_CH4_FIRED };
    for (uint8_t bit : kFired)
    {
        if ((ps & bit) && !(prev_ns_pyro_status & bit))
            alt_max_policy.pyroFiredAt(t_us);
    }
    prev_ns_apogee_flags = af;
    prev_ns_pyro_status  = ps;
    alt_max_policy.tick(t_us);
    max_alt_m = alt_max_policy.max();
}

// ==========================================================================
// SECTION: IMU full-scale decode helpers
// ==========================================================================
static ISM6LowGFullScale decodeISM6LowGFS(uint8_t fs_g)
{
    switch (fs_g)
    {
        case 2:  return ISM6LowGFullScale::FS_2G;
        case 4:  return ISM6LowGFullScale::FS_4G;
        case 8:  return ISM6LowGFullScale::FS_8G;
        case 16: return ISM6LowGFullScale::FS_16G;
        default: return ISM6LowGFullScale::FS_16G;
    }
}

static ISM6HighGFullScale decodeISM6HighGFS(uint16_t fs_g)
{
    switch (fs_g)
    {
        case 32:  return ISM6HighGFullScale::FS_32G;
        case 64:  return ISM6HighGFullScale::FS_64G;
        case 128: return ISM6HighGFullScale::FS_128G;
        case 256: return ISM6HighGFullScale::FS_256G;
        default:  return ISM6HighGFullScale::FS_256G;
    }
}

static ISM6GyroFullScale decodeISM6GyroFS(uint16_t fs_dps)
{
    switch (fs_dps)
    {
        case 250:  return ISM6GyroFullScale::DPS_250;
        case 500:  return ISM6GyroFullScale::DPS_500;
        case 1000: return ISM6GyroFullScale::DPS_1000;
        case 2000: return ISM6GyroFullScale::DPS_2000;
        case 4000: return ISM6GyroFullScale::DPS_4000;
        default:   return ISM6GyroFullScale::DPS_4000;
    }
}

// ==========================================================================
// SECTION: Ingest ring buffers and frame counters
// ==========================================================================
// I2S telemetry ring (high-volume, parsed by I2S receiver task)
static constexpr size_t RX_STREAM_RING = 65536;
static uint8_t rx_ring[RX_STREAM_RING];

// I2C command ring (low-volume, parsed by loopTask)
static constexpr size_t CMD_RING_SIZE = 1024;
static uint8_t cmd_ring[CMD_RING_SIZE];
static size_t cmd_head = 0;
static size_t cmd_tail = 0;
static uint32_t cmd_ring_drop_count = 0;  // #297: bytes dropped-oldest on overflow (visibility; CRC still rejects the corrupted result)

static inline size_t cmdLen()
{
    if (cmd_head >= cmd_tail) return cmd_head - cmd_tail;
    return CMD_RING_SIZE - (cmd_tail - cmd_head);
}
static inline void cmdPush(uint8_t b)
{
    cmd_ring[cmd_head] = b;
    cmd_head = (cmd_head + 1U) % CMD_RING_SIZE;
    if (cmd_head == cmd_tail)
    {
        cmd_tail = (cmd_tail + 1U) % CMD_RING_SIZE;  // drop oldest on overflow
        cmd_ring_drop_count++;                       // #297
    }
}
static inline uint8_t cmdPeek(size_t i)
{
    return cmd_ring[(cmd_tail + i) % CMD_RING_SIZE];
}
static inline void cmdConsume(size_t n)
{
    cmd_tail = (cmd_tail + n) % CMD_RING_SIZE;
}
// #1155 item 6: shared between the I2S DMA ISR (writes rx_head) and the parser
// task (writes rx_tail) — volatile like fc_ota_head/fc_ota_tail on the FC, and
// every length computation snapshots each index ONCE. rxLen() used to read
// rx_head twice; a wrap landing between the reads made the unsigned
// subtraction underflow to ~4 GB and the parser proceeded on data that had
// not arrived.
static volatile size_t rx_head = 0;
static volatile size_t rx_tail = 0;
static volatile uint32_t rx_ring_overflow_drops = 0; // ring full in ISR callback

// High-water mark of rx_ring fill since the last LOG TIMING reset.  Updated
// in rxPush (ISR/parser context) — cheap to track and the only way to see
// if rx_ring filled silently without overflowing.  #104 follow-up: pairs
// with the parser_iter_max_us measurement so we can tell whether bytes
// were lost at the DMA→rx_ring stage or whether the parser fell behind.
static volatile uint32_t rx_ring_peak_fill = 0;

// #1659: flash stalls as the I2S RX ISR sees them. The ISR is IRAM-safe
// (CONFIG_I2S_ISR_IRAM_SAFE), so it keeps running while a flash operation has
// the cache off, and spi_flash_cache_enabled() then reads false. Erases are
// the long ones; programs and NVS reads turn it off for far less than a buffer.
// A stretch runs from the last callback that found the cache ON to the latest
// one that found it off, which is right to within one DMA buffer (~2.9 ms)
// either way; a flash op shorter than a buffer can go unseen. The max is reset
// by each LogBufferStats record, but a stretch still open keeps growing from
// its own start, so a stall that straddles two records reads in full in the
// second.
static bool     rx_cb_cache_off       = false;  // ISR only: the last callback found it off
static int64_t  rx_cb_prev_us         = 0;      // ISR only
static int64_t  rx_flash_off_since_us = 0;      // ISR only
static volatile uint32_t rx_flash_stall_max_us = 0;
// A previous callback older than this means the link was down (an OTA flip,
// a channel rebuild), not that a stall began then. Above one DMA buffer at
// either FC clock (2.9 ms at 88200, 5.8 at 44100).
static constexpr int64_t kRxCbStaleUs = 20000;
static uint64_t parser_resync_drops = 0;
static uint64_t parser_len_drops = 0;

static uint32_t frames_bad_crc = 0;
static volatile uint32_t dma_cb_count = 0;      // DMA callback invocations
// #1142 item 4: the same callbacks, counted BEFORE i2s_ingest_paused gates
// them. dma_cb_count answers "did frames reach the ring"; this one answers
// "is the FC still clocking the link", which is what the OTA flip needs.
static volatile uint32_t dma_cb_raw_count = 0;
static uint32_t dedup_drops_lt = 0;              // ts strictly less than prev (replay / reorder)
static uint32_t dedup_drops_eq = 0;              // ts exactly equal to prev (byte-duplicate)
static uint32_t dedup_replay_drops = 0;          // #468: >10 s backstep, unconfirmed (replayed TX descriptor)
static uint32_t stale_drops = 0;                 // stale timestamp rejects
static uint32_t i2s_dma_reads = 0;
static uint64_t i2s_dma_bytes = 0;
static uint32_t msg_count_query = 0;
static uint32_t msg_count_ism6 = 0;
static uint32_t ism6_batches = 0;      // #1485: ISM6_BATCH_MSG frames unpacked
static uint32_t ism6_batch_bad = 0;    // #1485: batches with a bad count or length (dropped)
static uint32_t msg_count_bmp = 0;
static uint32_t msg_count_mmc = 0;
static uint32_t msg_count_iis2mdc = 0;
static uint32_t msg_count_gnss = 0;
static uint32_t msg_count_non_sensor = 0;
static uint32_t msg_count_power = 0;
static uint32_t msg_count_start_logging = 0;
static uint32_t msg_count_end_flight = 0;
static uint32_t msg_count_unknown = 0;
// #569: types accepted by isKnownMessageType and written to the flight log by
// the enqueue path, but with no live handler branch (FLIGHT_STABILIZATION_TELEM_MSG,
// FIN_STATUS_MSG, FLIGHT_STABILIZATION_ID_MSG, FLIGHT_SETTINGS_MSG, LORA_MSG, GNSS_SAT_MSG, GNSS_RTCM_MSG,
// RAW_GNSS_EKF_MSG, GNSS_CHECK_MSG, RAW_GNSS_ATT_MSG, IMU_TEMP_MSG, GNSS_CLOCK_MSG,
// PAD_CONTEXT_MSG, HEADING_FIT_MSG, PYRO_ASCENT_TRACE_MSG, PYRO_ASCENT_SETTINGS_MSG). They used to
// fall through to msg_count_unknown++, so a guided flight showed a climbing
// "unknown" rate that read as I2S corruption and masked genuinely unknown
// frames.
static uint32_t msg_count_logonly = 0;

static uint32_t prev_msg_count_query = 0;
static uint32_t prev_msg_count_ism6 = 0;
static uint32_t prev_msg_count_bmp = 0;
static uint32_t prev_msg_count_mmc = 0;
static uint32_t prev_msg_count_iis2mdc = 0;
static uint32_t prev_msg_count_gnss = 0;
static uint32_t prev_msg_count_non_sensor = 0;
static uint32_t prev_msg_count_power = 0;
static uint32_t prev_msg_count_start_logging = 0;
static uint32_t prev_msg_count_end_flight = 0;
static uint32_t prev_msg_count_unknown = 0;
static uint32_t prev_msg_count_logonly = 0;   // #569
static uint32_t last_stats_ms = 0;
static uint64_t prev_bytes_rx = 0;
static uint64_t prev_bytes_nand = 0;
static uint64_t prev_i2s_dma_bytes = 0;
static uint32_t prev_ring_overruns = 0;
static uint32_t prev_ring_drop_oldest_bytes = 0;
static uint32_t prev_ring_bad_sof_clears = 0;

static inline size_t rxLen()
{
    const size_t h = rx_head;
    const size_t t = rx_tail;
    return (h >= t) ? (h - t) : (RX_STREAM_RING - (t - h));
}

static inline IRAM_ATTR void rxPush(uint8_t b)
{
    // #383: drop the NEWEST byte on overflow. The old drop-oldest advanced
    // rx_tail from the ISR while the parser task does its own non-atomic RMW
    // in rxPop() — an interleave could move the tail backwards and re-parse
    // stale bytes (caught by SOF/CRC, but wasted work exactly when the ring
    // is already drowning). With the ISR never touching rx_tail this is a
    // textbook single-producer/single-consumer ring; one slot is sacrificed
    // as the full marker. Either policy corrupts the in-flight frame during
    // an overflow — framing resynchronizes on the next SOF regardless.
    const size_t next = (rx_head + 1U) % RX_STREAM_RING;
    if (next == rx_tail)
    {
        rx_ring_overflow_drops = rx_ring_overflow_drops + 1;  // volatile: '++' deprecated in C++20 (-Wvolatile)
        return;
    }
    rx_ring[rx_head] = b;
    // The byte must land before the index that covers it. volatile orders
    // rx_head against the other volatile accesses only, not against this plain
    // store, and at -O2 GCC sinks the store below the rx_head write (it does in
    // the Beetle V1 image). Harmless while every channel is created from loop_oc: this
    // ISR then runs on core 1 with i2sParserTask and finishes before the parser
    // resumes. The fence keeps the ring correct if either ever moves to core 0,
    // and costs nothing on the S3, where it shares the memw the volatile store
    // already gets.
    __sync_synchronize();
    rx_head = next;
    // High-water tracking — non-atomic but only one ISR context produces.
    const size_t   t    = rx_tail;   // one read: the parser advances it under us
    const uint32_t fill = (next >= t) ? (next - t) : (RX_STREAM_RING - (t - next));
    if (fill > rx_ring_peak_fill) rx_ring_peak_fill = fill;
}

static inline uint8_t rxPeek(size_t i)
{
    return rx_ring[(rx_tail + i) % RX_STREAM_RING];
}

static inline uint8_t rxPop()
{
    const uint8_t b = rx_ring[rx_tail];
    rx_tail = (rx_tail + 1U) % RX_STREAM_RING;
    return b;
}

// ==========================================================================
// SECTION: Phone-I/O power management
// ==========================================================================
// #524: hold the CPU at full speed and out of light sleep while we are serving
// the phone.
//
// A download runs for MINUTES entirely inside enterLowPowerMode()'s regime:
// 80/40 MHz DFS with light sleep armed. Neither is free here. Throughput is set
// by how many packets we land in each 30 ms connection event, and a core that is
// asleep — or at 40 MHz — when the event opens cannot refill the controller's
// queue in time to fill it.
//
// The 34.7 kB/s bench result was measured over USB, where
// CONFIG_USJ_NO_AUTO_LS_ON_CONNECTION holds a NO_LIGHT_SLEEP lock on our behalf,
// so light sleep never actually engaged during that test. On battery it would,
// and we would quietly hand part of the win back. Hold the locks ourselves rather
// than depend on a USB cable being plugged in — the same "measure it on battery"
// trap as #519, in mirror image.
//
// Costs nothing real: idle current only matters when nobody is talking to us, and
// during a transfer the radio is busy regardless.
#if defined(CONFIG_PM_ENABLE)
static esp_pm_lock_handle_t s_phone_io_cpu_lock = nullptr;  // ESP_PM_CPU_FREQ_MAX
static esp_pm_lock_handle_t s_phone_io_ls_lock  = nullptr;  // ESP_PM_NO_LIGHT_SLEEP

// Did the locks actually engage? A silently-failed esp_pm_lock_create() would look
// exactly like "light sleep was never the problem", and we would draw the opposite
// conclusion from the same evidence. So report it rather than assume it.
static bool s_phone_io_pm_held = false;

static void phoneIoPmAcquire()
{
    if (s_phone_io_cpu_lock == nullptr && s_phone_io_ls_lock == nullptr)
    {
        const esp_err_t e1 = esp_pm_lock_create(ESP_PM_CPU_FREQ_MAX,   0,
                                                "phone_io_cpu", &s_phone_io_cpu_lock);
        const esp_err_t e2 = esp_pm_lock_create(ESP_PM_NO_LIGHT_SLEEP, 0,
                                                "phone_io_ls",  &s_phone_io_ls_lock);
        if (e1 != ESP_OK || e2 != ESP_OK)
        {
            ESP_LOGE("PWR", "phone-IO PM lock create FAILED (cpu=%d ls=%d) — transfers "
                            "will light-sleep on battery", (int)e1, (int)e2);
        }
    }
    const esp_err_t a1 = s_phone_io_cpu_lock ? esp_pm_lock_acquire(s_phone_io_cpu_lock)
                                             : ESP_FAIL;
    const esp_err_t a2 = s_phone_io_ls_lock  ? esp_pm_lock_acquire(s_phone_io_ls_lock)
                                             : ESP_FAIL;
    s_phone_io_pm_held = (a1 == ESP_OK && a2 == ESP_OK);
    if (!s_phone_io_pm_held)
    {
        ESP_LOGE("PWR", "phone-IO PM lock acquire FAILED (cpu=%d ls=%d)", (int)a1, (int)a2);
    }
}
static void phoneIoPmRelease()
{
    if (s_phone_io_ls_lock)  esp_pm_lock_release(s_phone_io_ls_lock);
    if (s_phone_io_cpu_lock) esp_pm_lock_release(s_phone_io_cpu_lock);
    s_phone_io_pm_held = false;
}
#else
static bool s_phone_io_pm_held = false;
static inline void phoneIoPmAcquire() {}
static inline void phoneIoPmRelease() {}
#endif

// #524: the XFER diagnostic is worthless if you cannot READ it — and on battery you
// cannot, because the console is USB-Serial-JTAG: unplugging the cable takes the
// console with it. That is exactly the run we most need to see (battery downloads
// measured ~2.7x slower than USB).
//
// So latch the last transfer's summary and keep re-emitting it for a few minutes.
// That is long enough to finish a battery download, plug USB back in, and attach a
// monitor WITHOUT resetting the board:
//
//     idf.py -p <PORT> monitor --no-reset
//
// (a plain `idf.py monitor` resets the chip and you lose it).
static char     s_xfer_summary[256]     = {0};
static uint32_t s_xfer_reprint_until_ms = 0;
static uint32_t s_xfer_next_reprint_ms  = 0;
static constexpr uint32_t XFER_REPRINT_WINDOW_MS = 240000;  // 4 min to get a cable in
static constexpr uint32_t XFER_REPRINT_EVERY_MS  = 15000;

// beginPhoneIO / endPhoneIO — bracket a phone-serving operation (file
// list / delete / download). Pauses both I2C servicing (flash_op_active)
// and I2S ingest (i2s_ingest_paused), then drains the rx ring on resume
// so stale sensor bytes from before the pause aren't processed as if
// they were current. Must be called from a single task (oc_loop).
//
// esp_pm locks are counting, and every begin has a matching end on every path
// (the download loop breaks out, it never returns), so the PM lock cannot leak
// and strand us at full power.
//
// #917: nothing the FC sends reaches processFrame during this pause, and a
// ~20 MB flight at the measured ~35 KB/s is about ten minutes of it. The
// INFLIGHT refusal of a transfer cannot cover that: it is a request-time check
// on a state which is frozen by the very operation it guards.
//
// On 2026-08-25 that was accepted as an unlikely loss of data. It is worse on a
// board with an arm consent line: loop_oc is in the transfer and the FC's
// INFLIGHT goes unheard, so OC_ARM_EN stays low and every charge spends its one
// pulse on an open switch (#2157 E5, 2026-12-27). So a launch now ENDS the
// transfer: phone_io_watch hears it in the buffers the pause drops, the
// transfer gives up, and finishPhoneIO() resumes ingest and raises consent.
//
// What is left of the window is recorded, and said out loud when it cost a
// flight: a launch the watch did not hear, or a transfer that did not stop.
static bool     phone_io_pre_launch_latched = false;
static uint8_t  phone_io_pre_state          = 0;
static uint32_t phone_io_pause_started_ms   = 0;
static bool     phone_io_blind_check_pending = false;
// #1271: how many launches this board has lost to a phone-IO blind window,
// and whether the operator has acknowledged them.
//
// This used to be a bare RAM counter described as "surfaced in diagnostics"
// that nothing ever read, and that died at the next power cycle — so a flight
// lost this way was indistinguishable from one that was never flown by the
// time the operator recovered the rocket and connected to download. It is now
// persisted and rides RSS_FLAG_BLIND_LAUNCH on the storage-stats notify.
//
// NVS DISCIPLINE. The default `nvs` partition is 20 KB and already carries
// eleven namespaces; nvs_flash_init() erases the WHOLE partition on
// ESP_ERR_NVS_NO_FREE_PAGES (see setup_oc), so a chatty writer here would
// eventually wipe its own record along with everything else. Two guards: the
// write happens only on a genuine latch (a real lost flight, gated by
// BlindWindowPolicy), and it stops entirely once the stored count reaches
// kBlindWindowMaxPersisted — past that the exact number stops mattering and
// only the flag does.
static constexpr const char* kBlindWindowNvsNs  = "blindwin";   // NOT "lora": that namespace is prefs.clear()ed on a schema bump
static constexpr const char* kBlindWindowNvsKey = "lost";
static constexpr uint32_t    kBlindWindowMaxPersisted = 255;
static uint32_t oc_blind_window_launches = 0;   // persisted; 0 = nothing outstanding

// Staged out of the frame-parse path. ocPhoneIoBlindWindowCheck() runs from
// processFrame(), which is reached from BOTH the "I2S Parse" task and
// loop_oc's serviceI2CIngress — neither is a place to open NVS. Same shape as
// the #1176 token staging above; serviced from loop_oc.
// What the app has actually been SHOWN. The acknowledgement clears only up to
// this, so a loss that latched after the frame the operator acted on is not
// erased unread. This lives here rather than on the wire because the flag is a
// single bit — the app cannot tell us a count it was never sent.
static uint32_t oc_blind_window_reported = 0;
static volatile bool blind_window_write_pending = false;
static uint32_t      blind_window_pending_value = 0;
static portMUX_TYPE  blind_window_mux = portMUX_INITIALIZER_UNLOCKED;

// #2157 E5: the launch watch. The tap is filled by the DMA ISR while ingest is
// paused and drained by the parser task, which owns the watch; loop_oc starts
// both here, on the parser's core and below its priority, so never in the
// middle of its work.
static PhoneIoLaunchWatch::FrameTap    phone_io_tap;
static PhoneIoLaunchWatch::Watch       phone_io_watch;
static PhoneIoLaunchWatch::AbortNotice phone_io_abort_notice;   // loop_oc only
static_assert(sizeof(NonSensorData) <= PhoneIoLaunchWatch::kMaxPayload,
              "NonSensorData outgrew the launch watch's tap: raise kMaxPayload");

// Has the rocket launched since beginPhoneIO()? The transfers poll it, and so
// does a file chunk that waits for the Bluetooth stack (setFileSendStop).
static bool phoneIoLaunchHeard() { return phone_io_watch.heard(); }

static inline void beginPhoneIO()
{
    // #917: snapshot what the FC was doing before we stop listening.
    phone_io_pre_launch_latched  = nsFlagSet(latest_non_sensor.flags, NSF_LAUNCH);
    phone_io_pre_state           = (uint8_t)latest_rocket_state;
    phone_io_pause_started_ms    = millis();
    phone_io_blind_check_pending = true;

    phone_io_tap.clear();   // before the pause: the ISR fills it only while paused
    phone_io_watch.begin(latest_non_sensor_valid, snapshotNonSensor().time_us);
    ble_app.setFileSendStop(phoneIoLaunchHeard);

    i2s_ingest_paused = true;
    flash_op_active   = true;
    phoneIoPmAcquire();
}
// The transfers end through finishPhoneIO(), which calls this.
static inline void endPhoneIO()
{
    // Drain while the ISR is still suppressed — race-free.
    rx_tail = rx_head;
    // #1145 item 1: the I2C slave RX ring was never drained here. The FC keeps
    // polling OUT_STATUS_QUERY at 4 Hz through the pause while
    // serviceI2CIngress() is suppressed, so on resume loop_oc served the
    // queued polls back-to-back in a few milliseconds — and each one advanced
    // the serving-slot lifecycle (3 stagings + the idle poll) into a single
    // latched TX buffer the FC had not read once. A command queued during a
    // download was consumed by stale polls and silently dropped. Discard the
    // stale polls (the FC re-polls in 250 ms; nothing durable rides a query)
    // and rebaseline the overflow counter the pause itself drove up.
    if (i2c_slave_initialized)
    {
        uint8_t scratch[256];   // = TR_I2C_Interface::SLAVE_RX_BUF_SIZE (private)
        unsigned discarded = 0;
        while (discarded < 8 && i2c_interface.readFromSlave(scratch, sizeof scratch, 0) > 0)
        {
            discarded++;
        }
        const uint32_t drops = i2c_interface.slaveRxDrops();
        if (discarded > 0 || drops != i2c_rx_drops_seen)
        {
            ESP_LOGI("OC", "phone-IO pause ended: %u stale FC poll(s) discarded, "
                           "%lu ring overflow(s) during the pause (expected)",
                     discarded, (unsigned long)(drops - i2c_rx_drops_seen));
        }
        i2c_rx_drops_seen = drops;
    }
    i2s_ingest_paused = false;
    flash_op_active   = false;
    ble_app.setFileSendStop(nullptr);
    phoneIoPmRelease();
    // The verdict cannot be reached here: the backlog was just discarded, so
    // what the FC did during the pause is only knowable from the first RESUMED
    // frame. ocPhoneIoBlindWindowCheck() runs there.
}

// #917/#1271: called on the first frame parsed after a phone-IO pause ends,
// to say what the pause cost. The verdict itself lives in
// blind_window_policy.h; this only carries it out.
//
// #1271 corrected the old message here, which claimed unconditionally that
// "the flight log for it does not exist". That is only true when the window
// was long enough to swallow the ascent: the OC's launch edge in loop_oc is
// DELAYED by the pause, not missed, so a short window leaves a log that
// exists and starts late. The distinction did not matter while this was one
// ESP_LOGE nobody reads; it matters now that a lost flight latches a warning
// the operator has to acknowledge.
static void ocPhoneIoBlindWindowCheck()
{
    if (!phone_io_blind_check_pending) return;
    phone_io_blind_check_pending = false;

    const bool now_launched = nsFlagSet(latest_non_sensor.flags, NSF_LAUNCH);
    const bool sim_active   = nsFlagSet(latest_non_sensor.flags, NSF_SIM_ACTIVE);
    // #2157 E5: with the launch heard, only what came after it was missed.
    const uint32_t blind_ms = PhoneIoLaunchWatch::missedMs(
        phone_io_watch.heard(), phone_io_watch.firstInflightMs(),
        phone_io_pause_started_ms, millis());

    using BlindWindowPolicy::Verdict;
    const Verdict v = BlindWindowPolicy::classify(
        now_launched, phone_io_pre_launch_latched, sim_active, blind_ms);

    switch (v)
    {
    case Verdict::LaunchLost:
        oc_blind_window_launches++;
        ESP_LOGE("OC", "#917: the rocket LAUNCHED during a phone-IO pause and %lu ms "
                       "of the flight went unheard (state %u -> %u). Any log opened "
                       "now starts mid-flight or not at all%s. Flagged to the app "
                       "(#1271) until acknowledged.",
                 (unsigned long)blind_ms, (unsigned)phone_io_pre_state,
                 (unsigned)latest_rocket_state,
                 config::ARM_CONSENT_PIN >= 0
                     ? ", and arm consent was low until now, so no charge could fire" : "");
        // Stage the write; loop_oc performs it. See blindWindowServiceWrite().
        if (oc_blind_window_launches <= kBlindWindowMaxPersisted)
        {
            portENTER_CRITICAL(&blind_window_mux);
            blind_window_pending_value = oc_blind_window_launches;
            portEXIT_CRITICAL(&blind_window_mux);
            blind_window_write_pending = true;
        }
        break;

    case Verdict::LaunchClipped:
        // Not latched: the log exists, it just begins late.
        ESP_LOGW("OC", "#917: the rocket launched during a phone-IO pause and %lu ms "
                       "of the flight went unheard (state %u -> %u). The launch edge "
                       "is delayed rather than lost, so the flight log exists with "
                       "roughly that much missing from the front. Not flagged.",
                 (unsigned long)blind_ms, (unsigned)phone_io_pre_state,
                 (unsigned)latest_rocket_state);
        break;

    case Verdict::LaunchSim:
        // A sim sets NSF_LAUNCH exactly as a real flight does. Say it, but
        // never latch: otherwise every bench run of this feature's own test
        // procedure leaves an acknowledgement-required warning behind.
        ESP_LOGW("OC", "#917: a SIMULATED launch ran during a phone-IO pause, %lu ms "
                       "of it unheard (state %u -> %u). Sim data is not flagged.",
                 (unsigned long)blind_ms, (unsigned)phone_io_pre_state,
                 (unsigned)latest_rocket_state);
        break;

    case Verdict::NoLaunchLong:
        ESP_LOGW("OC", "#917: %lu ms phone-IO pause ended; no launch observed "
                       "across it (state %u -> %u)",
                 (unsigned long)blind_ms, (unsigned)phone_io_pre_state,
                 (unsigned)latest_rocket_state);
        break;

    case Verdict::Quiet:
    default:
        break;
    }
}

// Performs the staged NVS write. Called from loop_oc — deliberately not from
// the flight-log flush task, which only exists when the logger came up.
static void blindWindowServiceWrite()
{
    if (!blind_window_write_pending) return;
    blind_window_write_pending = false;

    uint32_t value;
    portENTER_CRITICAL(&blind_window_mux);
    value = blind_window_pending_value;
    portEXIT_CRITICAL(&blind_window_mux);

    Preferences p;
    if (!p.begin(kBlindWindowNvsNs, false))
    {
        ESP_LOGE("OC", "#1271: could not open the blind-window namespace — this "
                       "lost flight will not be reported after a power cycle");
        return;
    }
    p.putUInt(kBlindWindowNvsKey, value);
    p.end();
    ESP_LOGW("OC", "#1271: blind-window loss count persisted (%lu)",
             (unsigned long)value);
}

// ==========================================================================
// SECTION: pre-restart storage quiesce (#834 item 2)
// ==========================================================================
// Every deliberate esp_restart() on this MCU must leave the storage stack in a
// state where the reset is indistinguishable from a clean power cycle.
//
// WHAT IS ACTUALLY AT RISK, AND WHAT IS NOT. U11 (the SPI NAND) sits on the
// ALWAYS-ON +3V3 rail — U18's EN is tied to its own AVIN — so esp_restart()
// removes no power from it. A PROGRAM EXECUTE or BLOCK ERASE the chip has
// already latched is self-timed and lands correctly across the reset, and
// FlightIndex::save() writes the OLDER-or-invalid metadata copy, so a reset
// between its erase and its program still leaves a valid snapshot. The reset
// therefore CANNOT half-program a page — which is what this was first assumed
// to be about.
//
// What it CAN do, and did, on EVERY power-off: throw away up to 512 KB of
// PSRAM log ring plus the staged partial page, the phone-synced filename and
// the exact byte count. That ring is volatile in-package PSRAM on V9/V10
// (there is no MRAM), so nothing else is holding that data. Draining it is
// the whole point of this function. The bus park at the end is the small
// remaining piece: it stops a command being cut mid-clock, which is benign
// here but is what makes the GPIO teardown that follows provably safe rather
// than probably safe.
//
// Why it lives in main.cpp: closing a flight is a three-party handshake — the
// logger drains the ring and closes the session, g_finalize_pending stages the
// index commit, TR_FlightLog writes it — and only main.cpp sees all three.
//
// The rail: on V9/V10 the NAND is powered regardless and PWR_PIN is already LOW
// when a power-off gets here. On the Beetle the NAND is on that rail, so the
// power-off runs this FIRST and drops the rail after (power_off_policy.h). The
// OTA reboot runs it with the rail up on every board.
//
// NEVER REFUSES. The reset IS the power-off, and cmd 8 sends no acknowledgement
// frame on OFF — so a refusal would be an invisible half-off state the operator
// cannot diagnose. A close that runs out its time goes on to the reset with an
// error logged; the unclosed tail is recoverable at the next boot.
static constexpr uint32_t kQuiesceCloseTimeoutMs = 10000;
static constexpr uint32_t kSpiParkTimeoutMs      = 250;
static bool s_restart_quiesced = false;

static void quiesceStorageForRestart(const char* why)
{
    // One-shot. Also load-bearing: phoneIoPmAcquire() inside beginPhoneIO() is
    // a COUNTING esp_pm lock with no matching release on this path, so
    // re-entering would leak lock counts.
    if (s_restart_quiesced) return;
    s_restart_quiesced = true;

    const uint32_t t0 = millis();

    // 1. Shut the producers. i2s_ingest_paused gates the DMA recv callback and
    //    flash_op_active gates serviceI2CIngress, so no new flight can be
    //    staged into the very iteration we are trying to end — a straggler
    //    prepareFlight would set flight_active_ again and start an 80-block
    //    erase, and the predicate below would never converge. Deliberately
    //    never un-paused: every path out of here resets.
    beginPhoneIO();

    // 2. Close the flight. endLogging() latches end_flight_requested, which
    //    makes enqueueFrame reject, so the ring cannot grow again and the
    //    drain converges even with frames still in the rx ring.
    flightlogEndIfLogged(why);
    // NOTE deliberately nothing for "flight active but logging never
    // activated" (a flight pre-created at PRELAUNCH that never received data),
    // here or in flightlogEndIfLogged's other callers (#1782).
    // Finalizing it here would stamp it with logger.lastClosedSessionBytes(),
    // which is sticky from the PREVIOUS flight — producing a phantom
    // multi-megabyte entry over erased pages whose blocks then read as
    // in-index, so brownout recovery can never reclaim them. With
    // auto_evict_oldest on, each phantom also consumes headroom and is always
    // the newest entry, so arming the next flight evicts a REAL one instead.
    // Boot recovery already releases an orphan ALLOCATED run that has no valid
    // pages, which is the correct and lossless handling.

    // 3. Wait for the flush task to drain the ring, close the session and
    //    service the deferred finalize. This needs at least TWO flush
    //    iterations by construction: the hook runs before the end-flight block
    //    within one iteration, so the finalize can only be serviced on the
    //    pass after the one that closed.
    const uint32_t deadline = millis() + kQuiesceCloseTimeoutMs;
    bool closed = false;
    for (;;)
    {
        bool finalize_pending;
        portENTER_CRITICAL(&g_finalize_mux);
        finalize_pending = g_finalize_pending;
        portEXIT_CRITICAL(&g_finalize_mux);

        // What this wait can actually influence: the ring drain and the
        // session close, plus the deferred index commit those stage.
        //
        // isFlightActive() is deliberately NOT a term. It stays true for a
        // flight pre-created at PRELAUNCH that never received data (nothing
        // closes it, and finalizing it here would fabricate a phantom entry —
        // see step 2), and it also stays true forever if a deferred
        // finalizeFlight() failed its metadata write. Either way it is a state
        // this function cannot clear, so including it would just spin out the
        // full timeout on every power-off. Boot recovery reclaims both.
        //
        // isPrepareFlightPending() IS a term: an arm staged but not yet
        // serviced would otherwise let the predicate pass, and the flush task
        // would then start an 80-block erase burst underneath the park.
        if (!logger.isLoggingActive() && !finalize_pending &&
            !flightlog.isPrepareFlightPending())
        {
            closed = true;
            break;
        }
        if ((int32_t)(deadline - millis()) <= 0)          // wrap-safe
        {
            ESP_LOGE("PWR", "%s: log close did not complete in %u ms "
                            "(logging=%d finalize=%d prepare_pending=%d) — "
                            "continuing anyway; an unclosed tail is recoverable",
                     why, (unsigned)kQuiesceCloseTimeoutMs,
                     (int)logger.isLoggingActive(), (int)finalize_pending,
                     (int)flightlog.isPrepareFlightPending());
            break;
        }
        delay(50);
    }

    // 4. Park the SPI bus and never give it back. MUST be the LAST logger or
    //    flightlog call on this path. Uncontended on the clean path (step 3
    //    has converged, so the flush task is idle at its vTaskDelay); the
    //    timeout only matters after a step-3 timeout, and there the bus is not
    //    coming back anyway.
    const bool parked = logger.parkSpiBusForReset(kSpiParkTimeoutMs);
    if (!parked)
    {
        ESP_LOGE("PWR", "%s: SPI bus still held after %u ms — resetting on top "
                        "of it (#834 item 2)", why, (unsigned)kSpiParkTimeoutMs);
    }

    ESP_LOGI("PWR", "%s: storage quiesced in %lu ms (closed=%d parked=%d)",
             why, (unsigned long)(millis() - t0), (int)closed, (int)parked);
}

// ==========================================================================
// SECTION: I2C status-query response to the FC
// ==========================================================================
// The FC reads exactly FC_COMBINED_READ_SIZE bytes per I2C poll.
// The new i2c_slave driver panics if the master clocks out more bytes
// than are in the TX ringbuffer.  Always write exactly this many bytes
// so the slave hardware never underflows.
static constexpr size_t FC_COMBINED_READ_SIZE = 96;
// TX-byte accounting differs by slave-driver version (#88):
//   V1: the hardware "eats" 1 extra byte per master read (prefetched into the
//       shift register, discarded at STOP), so we padded by 1 to keep the
//       ringbuffer drained and responses aligned.
//   V2 (IDF >= 5.4): does NOT consume that extra byte. Anything staged beyond
//       what the FC clocks out lingers in the TX ringbuffer and accumulates
//       across polls, so the SOF drifts forward a byte each read and only the
//       first (aligned) read parses (bench: query ok/fail stuck at 1/N).
//       Under V2, stage exactly what the FC reads (pad = 0). Staged == read
//       also avoids the V2 driver's "master clocked out more than staged"
//       underflow.
// V2 is in use when the 5.4/5.5 opt-in flag is set, OR unconditionally on
// 6.0+ (V1 removed). The flag macro is absent on 6.0, so test the version too.
#include <esp_idf_version.h>
#if (defined(CONFIG_I2C_ENABLE_SLAVE_DRIVER_VERSION_2) && CONFIG_I2C_ENABLE_SLAVE_DRIVER_VERSION_2) \
    || (ESP_IDF_VERSION_MAJOR >= 6)
static constexpr size_t I2C_TX_PAD = 0;   // V2 slave driver
#else
static constexpr size_t I2C_TX_PAD = 1;   // legacy V1
#endif
static constexpr size_t I2C_TX_SIZE = FC_COMBINED_READ_SIZE + I2C_TX_PAD;

// #569: the combined slave response is [status frame][optional config frame],
// read as EXACTLY FC_COMBINED_READ_SIZE bytes by the FC. A config frame that
// doesn't fit is DROPPED at pack time (now logged, but a drop is still a
// config that never reaches the FC), so guarantee at compile time that the
// largest config payload staged via setPendingCommandWithConfig() fits behind
// the status frame. RollProfileData is the documented largest; if a bigger
// config is ever added, extend this assert (the runtime ESP_LOGE below is the
// backstop for anything missed).
static constexpr size_t I2C_FRAME_OVERHEAD_B = 4 /*SOF*/ + 1 /*type*/ + 1 /*len*/ + 2 /*CRC*/;
static constexpr size_t I2C_STATUS_FRAME_B   = 2 /*payload*/ + I2C_FRAME_OVERHEAD_B;
static_assert(I2C_STATUS_FRAME_B + sizeof(RollProfileData) + I2C_FRAME_OVERHEAD_B
                  <= FC_COMBINED_READ_SIZE,
              "largest config frame (RollProfileData) no longer fits the combined I2C read");
static_assert(sizeof(PyroConfigFrame) <= sizeof(RollProfileData),
              "the pyro config frame (76 B with the ascent limits) must stay under RollProfileData");

static void queueOutStatusResponse(bool ready)
{
    // #1105: the FC has reported a boot since the last serve — retire what
    // was issued to the session that ended before reading the slot below.
    if (fc_boot_retire_pending)
    {
        fc_boot_retire_pending = false;
        retireOneShotCommandsForFcBoot();
    }
    retireLateCommands();   // nor a one-shot that waited too long for this poll

    // #366: serving-slot lifecycle.  When idle, first serve one cmd=0 poll
    // (the FC's dedup reset edge — #368), then pop the next queued command
    // into the serving copy.
    if (pending_out_command == 0U)
    {
        if (cmd_idle_gap_pending)
        {
            cmd_idle_gap_pending = false;   // this poll reports cmd=0
        }
        else
        {
            // #1708: the poll after the idle gap; the FC has read the last
            // delivery by now and applied it.
            retiring_out_command = 0U;
            portENTER_CRITICAL(&cmd_queue_mux);
            if (cmd_queue_count > 0)
            {
                const QueuedCommand& q = cmd_queue[cmd_queue_head];
                serving_cfg_type = q.cfg_type;
                serving_cfg_len  = q.cfg_len;
                serving_arrived_ms = q.arrived_ms;
                if (q.cfg_len > 0) memcpy(serving_cfg, q.cfg, q.cfg_len);
                pending_out_command = q.cmd;
                cmd_queue_head = (cmd_queue_head + 1) % CMD_QUEUE_DEPTH;
                cmd_queue_count--;
                cmd_delivery_count = 0;
                bumpCmdServeEpoch();   // #1137 item 4: a new serving window
            }
            portEXIT_CRITICAL(&cmd_queue_mux);
        }
    }

    const uint8_t cmd = pending_out_command;

    // Arm consent: raise it BEFORE the FC can read a fire test, because the FC
    // runs ARM -> settle -> FIRE as soon as it does. Every staging, repeats
    // included, pushes the window's end out (arm_consent_policy.h).
    if (cmd == PYRO_FIRE_TEST)
    {
        armConsentFireTestStaged((serving_cfg_len > 0) ? serving_cfg[0] : 0U);
    }

    if (cmd != 0U)
    {
        ESP_LOGI("OC", "I2C TX StatusResponse: ready=%d cmd=0x%02X attempt=%u/%u (queued=%u)",
                      ready ? 1 : 0, (unsigned)cmd,
                      (unsigned)(cmd_delivery_count + 1), (unsigned)CMD_REPEAT_LIMIT,
                      (unsigned)cmd_queue_count);
    }

    // Build a single padded buffer: FC_COMBINED_READ_SIZE of real data
    // plus I2C_TX_PAD extra byte(s) to absorb the slave-hardware
    // "eat 1 byte" bug on each master read.
    uint8_t tx_buf[I2C_TX_SIZE] = {};  // zero-padded
    size_t  tx_pos = 0;

    // Pack status response into the buffer. Byte 0 is the ready bit plus, on
    // a session the OC started by itself from a flight token, the #1188 cue
    // bit — never without ready, so an FC reading `!= 0` still sees exactly
    // "ready" (RocketComputerTypes.h, outStatusByte).
    // #1137 item 4: byte 2 is the serving-window epoch (0 while idle).  An FC
    // that predates it reads payload_len >= 2 and simply never sees the byte,
    // so this is additive on the wire.
    // CENJARS 11-01: bits 2-3 carry the camera rail's running/dark verdict for
    // the FC's RunCam start; an older FC reads `!= 0` and never sees them.
    // 2026-12-04: bit 4, a GoPro's recording draw, for the FC's GoPro start
    // and stop (gopro_close_policy.h).
    const uint8_t cam_bits = camDrawStatusBits(millis());
    uint8_t payload[OUT_STATUS_PAYLOAD_BYTES] = {
        outStatusByte(ready, boot_token_powered,
                      (cam_bits & OUT_STATUS_CAM_MONITORED_BIT) != 0,
                      (cam_bits & OUT_STATUS_CAM_DRAWING_BIT) != 0,
                      (cam_bits & OUT_STATUS_CAM_REC_DRAW_BIT) != 0),
        cmd, (cmd != 0U) ? cmd_serve_epoch : (uint8_t)0 };
    size_t frame_len = 0;
    if (!TR_I2C_Interface::packMessage(OUT_STATUS_RESPONSE,
                                       payload,
                                       sizeof(payload),
                                       tx_buf,
                                       FC_COMBINED_READ_SIZE,
                                       frame_len))
    {
        return;
    }
    tx_pos = frame_len;

    // Append the config payload when the entry carries one (#366: from the
    // SERVING snapshot — a concurrent enqueue can't tear this frame).
    // #476: cfg_len > 0 is authoritative — payloads are passed explicitly to
    // setPendingCommandWithConfig(), so there is no whitelist to desync (the
    // old isConfigCommand() list silently ate the IMU-rate frame in #473)
    // and no stale staging data to leak into command-only entries.
    if (cmd != 0U && serving_cfg_len > 0)
    {
        uint8_t cfg_frame[MAX_FRAME];
        size_t  cfg_frame_len = 0;
#if defined(TR_TEST_CFG_DROP)
        if (test_cfg_drop_count > 0 && serving_cfg_type == test_cfg_drop_type
            && cmd_delivery_count < test_cfg_drop_count)
        {
            ESP_LOGW("OC", "[TEST] config frame type=0x%02X DROPPED at pack time "
                           "(cfgdrop hook, delivery %u of %u armed) — the FC will "
                           "see the command with no frame",
                     (unsigned)serving_cfg_type,
                     (unsigned)(cmd_delivery_count + 1U), (unsigned)test_cfg_drop_count);
        }
        else
#endif
        if (TR_I2C_Interface::packMessage(serving_cfg_type,
                                           serving_cfg,
                                           serving_cfg_len,
                                           cfg_frame,
                                           sizeof(cfg_frame),
                                           cfg_frame_len))
        {
            if (tx_pos + cfg_frame_len <= FC_COMBINED_READ_SIZE)
            {
                memcpy(tx_buf + tx_pos, cfg_frame, cfg_frame_len);
                tx_pos += cfg_frame_len;
                ESP_LOGI("OC", "I2C TX Config frame type=0x%02X len=%u",
                              (unsigned)serving_cfg_type,
                              (unsigned)cfg_frame_len);
            }
            else
            {
                // #569: this drop used to be SILENT — worse, the success line
                // above printed regardless, so the log claimed a config was
                // sent that never reached the FC. The static_assert by
                // FC_COMBINED_READ_SIZE guards the known types; this is the
                // runtime backstop for anything it misses.
                ESP_LOGE("OC", "I2C TX Config frame type=0x%02X len=%u does NOT "
                              "fit combined read (%u+%u > %u) — DROPPED, never "
                              "reaches FC",
                              (unsigned)serving_cfg_type, (unsigned)cfg_frame_len,
                              (unsigned)tx_pos, (unsigned)cfg_frame_len,
                              (unsigned)FC_COMBINED_READ_SIZE);
            }
        }
        else
        {
            ESP_LOGE("OC", "I2C TX Config pack FAILED type=0x%02X data_len=%u",
                          (unsigned)serving_cfg_type,
                          (unsigned)serving_cfg_len);
        }
    }

    // Non-blocking (timeout=0): if the TX stage cannot be taken right now
    // (the TX service task holds the mutex, or the slave is mid-#402 reset),
    // this response is dropped and the next query cycle generates a fresh one.
    //
    // #1145 item 2: that drop used to be invisible to the serving-slot state
    // machine below, which advanced anyway — so a dropped stage cost one of
    // the command's CMD_REPEAT_LIMIT deliveries, and a dropped idle-gap stage
    // left the previous frame latched with cmd still set. (#1137 item 4's
    // serving epoch has since made the FC immune to the second half; the
    // first half is still a lost delivery.) A dropped stage now leaves the
    // slot exactly as it was, so the SAME frame is re-staged on the next poll.
    const int staged = i2c_interface.writeToSlave(tx_buf, I2C_TX_SIZE, 0);
    if (staged != (int)I2C_TX_SIZE)
    {
        static uint32_t stage_drop_log_ms = 0;
        const uint32_t now_ms = millis();
        if (now_ms - stage_drop_log_ms > 1000U)
        {
            stage_drop_log_ms = now_ms;
            ESP_LOGW("OC", "I2C TX stage dropped (rc=%d) for cmd 0x%02X — not counted "
                           "as a delivery; re-staging on the next poll",
                     staged, (unsigned)cmd);
        }
        return;
    }
    staged_out_command = cmd;
    staged_arrived_ms  = serving_arrived_ms;
    staged_at_ms       = millis();

    // Repeat each command for CMD_REPEAT_LIMIT polls so the FlightComputer
    // has multiple chances to receive it; then clear the serving slot and
    // schedule one idle poll before the next queued command (#366/#368).
    if (cmd != 0U)
    {
        cmd_delivery_count++;
        if (cmd_delivery_count >= CMD_REPEAT_LIMIT)
        {
            ESP_LOGI("OC", "I2C TX Cmd 0x%02X cleared after %u deliveries (queued=%u)",
                          (unsigned)cmd, (unsigned)cmd_delivery_count,
                          (unsigned)cmd_queue_count);
#if defined(TR_TEST_CFG_DROP)
            if (test_cfg_drop_count > 0 && serving_cfg_type == test_cfg_drop_type)
            {
                test_cfg_drop_count = 0;   // one command's worth; never leak into the next
                ESP_LOGW("OC", "[TEST] cfgdrop hook disarmed — the armed command was retired");
            }
#endif
            retiring_out_command = cmd;   // before the slot clears: never neither (#1708)
            pending_out_command = 0U;
            serving_cfg_len = 0;
            serving_cfg_type = 0;
            cmd_delivery_count = 0;
            cmd_idle_gap_pending = true;
        }
    }
}

// An FC that hangs with a one-shot in the staged answer would read it when it
// comes back. The answer sits in this board's memory until a read starts, so
// one that got too late is replaced by an answer without a command. loop_oc,
// every pass; an FC that polls has had it replaced long before. The FC refuses
// a pyro test then, too (PyroTestAgePolicy::AnswerWatch), for the time this
// loop is the one that is busy.
static void takeBackLateCommand()
{
    const uint8_t  cmd    = staged_out_command;
    const uint32_t now_ms = millis();
    if (!cmdTooLateForFc(cmd, now_ms - staged_arrived_ms, now_ms - staged_at_ms)) return;

    if (pending_out_command == 0U) cmd_idle_gap_pending = true;   // no command, not the next one
    queueOutStatusResponse(true);
    if (staged_out_command != cmd)   // or the stage was dropped: again on the next pass
    {
        ESP_LOGW("OC", "Cmd 0x%02X taken back: no query from the FC since it was staged",
                 (unsigned)cmd);
    }
}

// ==========================================================================
// SECTION: FC OTA relay: I2S direction flip and image feeder
// ==========================================================================
// ---- OTA relay to the Flight Computer (#8 Phase 4) ------------------------
// TR_BLE_To_APP invokes these when an OTA_BEGIN/FINISH/ABORT with target==1
// arrives over BLE. We stage the matching command (+ the 36-byte image header
// for BEGIN) for the FC to pull on its next I2C poll — identical delivery to
// servo/sim config. The FC reports progress back over I2S (OTA_STATUS_MSG),
// relayed to BLE by the frame processor. (Image bytes are Phase 4 Layer 3.)
// OTA relay status dedupe (#8 Phase 4): the FC resends each OTA status ~8x over
// ~1.4s to survive the I2S dedup storm during its flash erase
// (sendOtaRelayStatusRobust on the FC). That FC->OC (I2S) hop is lossy so the
// resend is needed there, but the OC->app (BLE/GATT) hop is reliable — relaying
// every copy just spams the app with identical notifications. Track the last
// relayed status and collapse identical (state,err,bytes) runs into a single
// notify; WRITING progress (Layer 3) still flows because bytes_written advances
// each tick. Reset at session start so a new session's first status always
// relays even if it matches the prior session's terminal status.
static uint8_t  last_relay_state_ = 0xFF;
static uint8_t  last_relay_err_   = 0xFF;
static uint32_t last_relay_bytes_ = 0xFFFFFFFFu;

// --- Phase 4 Layer 3: OC side of the I2S image pump --------------------------
// During an FC OTA the OC flips its I2S slave-RX link (normal FC->OC telemetry)
// to master-TX, pumps the image to the FC as OTA_DATA_CHUNK frames, then reverts
// to slave-RX so the FC's terminal status (READY_TO_BOOT / VERIFY_FAILED) comes
// back over the normal-direction link. i2s_stream is touched by loop_oc (the
// flip/revert) and the BLE host task (ocOtaRelayData pump), so oc_i2s_mutex
// serializes them. Flip is triggered by OTA_RELAY_READY; revert by FINISH/ABORT.
static SemaphoreHandle_t oc_i2s_mutex = nullptr;
static volatile bool oc_ota_tx_mode = false;                // flipped to master TX
static volatile bool oc_ota_await_flip = false;             // READY seen; waiting for the FC to go quiet
static volatile bool oc_ota_relay_ready_pending = false;    // relay "ready" to app once flipped to TX
static volatile bool oc_ota_revert_to_rx_requested = false; // set on FINISH/ABORT staged
// #834 item 6: oc_ota_tx_mode means "deliberately in master TX". It must NOT
// double as "the I2S channel is fine" — the original bug was exactly that
// conflation, because clearing it to stop the feeder also disabled
// ocRevertToRx(), the only route back to slave RX. This is the honest state.
static volatile bool oc_i2s_rx_broken     = false;  // no working slave RX
static uint32_t      oc_i2s_rx_last_try_ms = 0;
// #1151: the same shape for the I2C slave device. Set when resetSlaveTx()
// fails to re-create it, cleared when a retry succeeds. While it is set the OC
// is on the bus but accepts no commands, and nothing else says so.
static volatile bool oc_i2c_slave_broken   = false;
static uint32_t      oc_i2c_slave_last_try_ms = 0;
static uint32_t      oc_i2c_slave_last_log_ms = 0;
// #834 item 7: last relayed chunk, for the stall watchdog. 0 = not yet armed
// (the app has not been told "ready", so silence is expected).
static volatile uint32_t oc_ota_last_chunk_ms = 0;
static uint32_t oc_ota_frames_pumped = 0;                   // diag: frames enqueued by relay cb
static uint32_t oc_ota_feed_sent     = 0;                   // diag: frames the feeder wrote to I2S
static uint32_t oc_ota_feed_idle     = 0;                   // diag: idle-fill writes (queue empty)
static uint32_t oc_ota_silence_ref_count = 0;               // #1142 item 4: dma_cb_RAW_count snapshot for silence detect
static uint32_t oc_ota_silence_since_ms  = 0;               // when RX last went quiet
static uint32_t oc_ota_warmup_since_ms   = 0;               // post-flip RX-lock warmup start (0 = inactive)
static uint32_t oc_ota_total_size = 0;                      // image size (diag)
// OC->FC image pump. The BLE callback enqueues image frames here; a dedicated
// feeder task (ocOtaTxFeederTask) is the SOLE I2S writer while flipped to master
// TX, writing idle-fill in the gaps between BLE chunks. This is essential: I2S
// master clocks continuously, so any gap in writes makes the DMA replay its last
// buffer — the FC then sees a relentless stream of duplicate frames, its RX ring
// overflows (bench 2026-06-01: ring_ovf=1.37M, transfer stalled at 714 B), and
// that corruption shreds the real in-order frames too. This mirrors the FC's own
// i2sSenderTask, whose comment already documents exactly this replay hazard.
struct OcOtaTxFrame { uint8_t payload[MAX_PAYLOAD]; uint16_t len; };
static QueueHandle_t oc_ota_tx_queue    = nullptr;
static TaskHandle_t  oc_ota_feeder_task = nullptr;
// We must not drive BCLK as master until the FC has released it (flipped to its
// own slave RX). The FC keeps the link active (idle-fill) right up until it
// flips, so "I2S RX has gone quiet for this long" is a robust signal that the
// FC is now in slave RX — more reliable than a fixed delay coupled to the FC's
// READY-resend duration. The exact window is a bench item (#15).
static constexpr uint32_t OTA_FLIP_SILENCE_MS = 500;

// After flipping to master TX, idle-fill this long before telling the app it may
// pump real image data, so the FC's slave RX locks onto the just-started master
// BCLK first. Offset 0 pumped into a not-yet-locked RX is lost, and the
// forward-only receiver never recovers (bench 2026-06-02: frames_ok=0, every
// frame "gap", finish err=7). Generous vs the observed ~tens-of-ms lock; the OTA
// itself is ~15 s so the cost is negligible. Bench-tunable (#15).
static constexpr uint32_t OTA_RX_WARMUP_MS = 150;

static bool i2sRecvCallback(const uint8_t* buf, size_t len, void* user_ctx);  // defined below
static void ocOtaRelayClearPendingFlip();                                    // defined below

// Boot and every recovery path must build the RX channel identically — see
// the note in ocBeginSlaveRxLocked().
static constexpr uint32_t kI2sRxDmaDescNum  = 4;
// ~2.9 ms of link per descriptor, the callback cadence the parser was tuned
// against (#104): 128 frames at 44100, 256 at 88200 (#1485). 4 B a frame.
static constexpr uint32_t kI2sRxDmaFrameNum =
    (uint32_t)(((uint64_t)config::I2S_SAMPLE_RATE * 29u + 5000u) / 10000u);
static_assert(kI2sRxDmaFrameNum * 4u <= 4092u, "one I2S DMA descriptor holds at most 4092 B");

// #834 items 6/7: (re)establish slave RX. Caller holds oc_i2s_mutex. Records
// oc_i2s_rx_broken so loop_oc can keep retrying — losing the RX channel means
// the OC receives no FC telemetry at all, logs nothing and freezes both
// downlinks, so it can never be left as a terminal state.
static esp_err_t ocBeginSlaveRxLocked(const char* why)
{
    // dma_desc_num/dma_frame_num MUST match the boot init: kI2sRxDmaFrameNum
    // spans ~2.9 ms of link, which is the callback cadence the parser was
    // tuned against (#104). An old revert path passed 64 — a leftover from the
    // retired 22050 rate — which doubled the RX ISR cadence for the rest of
    // the power cycle. Recovery must restore the link the parser expects, not
    // a different one.
    esp_err_t e = i2s_stream.beginSlaveRx(config::I2S_BCLK_PIN,
                                          config::I2S_WS_PIN,
                                          config::I2S_DIN_PIN,
                                          config::I2S_FSYNC_PIN,
                                          config::I2S_SAMPLE_RATE,
                                          kI2sRxDmaDescNum, kI2sRxDmaFrameNum);
    if (e == ESP_OK)
    {
        // The callback IS the ingest path — an enabled channel with no callback
        // registered delivers nothing to processFrame, which is the same dead
        // telemetry we are recovering from. Treat its failure as RX broken, or
        // the retry loop below would never run.
        e = i2s_stream.registerRecvCallback(i2sRecvCallback, nullptr);
        if (e != ESP_OK)
            ESP_LOGE("OC", "OTA relay: registerRecvCallback FAILED (%s): %s",
                     why, esp_err_to_name(e));
    }
    if (e == ESP_OK)
    {
        if (oc_i2s_rx_broken)
            ESP_LOGW("OC", "OTA relay: slave RX restored (%s)", why);
        oc_i2s_rx_broken = false;
    }
    else
    {
        oc_i2s_rx_broken = true;
        ESP_LOGE("OC", "OTA relay: slave RX begin FAILED (%s): %s — "
                       "no FC telemetry until this succeeds; retrying",
                 why, esp_err_to_name(e));
    }
    oc_i2s_rx_last_try_ms = (uint32_t)(esp_timer_get_time() / 1000);
    return e;
}

// Flip slave-RX -> master-TX for the image pump. Runs in loop_oc once the FC's
// I2S TX has gone quiet (it has flipped to slave RX), so there's no contention.
static void ocFlipToTx()
{
    if (oc_ota_tx_mode || oc_i2s_mutex == nullptr) return;
    xSemaphoreTake(oc_i2s_mutex, portMAX_DELAY);
    i2s_stream.end();
    const esp_err_t e = i2s_stream.beginMasterTx(config::I2S_BCLK_PIN,
                                                 config::I2S_WS_PIN,
                                                 config::I2S_DIN_PIN,   // former DIN now drives DOUT
                                                 -1,                    // no frame-sync for OTA
                                                 OTA_I2S_SAMPLE_RATE_HZ,
                                                 4, 64);
    oc_ota_tx_mode = (e == ESP_OK);
    if (e != ESP_OK)
    {
        // #834 item 6: end() already deleted the channel, so right now the OC
        // has NO I2S at all. ocRevertToRx() cannot help — it returns early on
        // !oc_ota_tx_mode — so restore slave RX here, before releasing the
        // mutex. Otherwise the OC never hears the FC again this power cycle.
        //
        // end() first: beginMasterTx's later error exits call i2s_del_channel()
        // directly rather than end(), and del_channel frees the driver without
        // detaching the GPIO matrix or clearing output-enable — so BCLK/WS can
        // still be driven from the half-built master config. end() is null-safe
        // and releases those pads (its GPIO block is outside the handle guard).
        i2s_stream.end();
        ocBeginSlaveRxLocked("flip-to-TX failed");
    }
    else
    {
        // #834 item 7: arm the stall watchdog at the FLIP, not when the app is
        // told "ready". The "ready" release happens inside loop_oc's pwr_pin_on
        // gate while the watchdog is serviced outside it, so arming there left
        // a rail-off during the 150 ms warmup flipped with the watchdog asleep.
        oc_ota_last_chunk_ms = (uint32_t)(esp_timer_get_time() / 1000);
    }
    xSemaphoreGive(oc_i2s_mutex);
    ESP_LOGW("OC", "OTA relay: I2S -> master TX for image pump (%s)", esp_err_to_name(e));
    if (e != ESP_OK)
    {
        // Restoring OUR slave RX is only half the link. The FC flipped to slave
        // RX when the OTA began — that silence is what we waited for before
        // flipping — so with our flip failed BOTH ends are slave and nobody
        // drives BCLK: telemetry stays dead despite a healthy channel. Tell the
        // FC to abort so it reverts to master TX. I2C is independent of I2S, so
        // this reaches it even with the I2S link down.
        setPendingCommand(OTA_ABORT_CMD);
        // "aborted" is in the apps' vocabulary; "error" is not, and an
        // unrecognised token leaves the app waiting out its own timeout.
        // terminal=true clears ota_relay_active_/ota_session_active_.
        ble_app.relayFcOtaStatus("aborted", "i2s_flip_failed", 0, true);
        ocOtaRelayClearPendingFlip();
    }
}

// Revert master-TX -> slave-RX (normal telemetry + OTA status path). loop_oc.
static void ocRevertToRx()
{
    if (!oc_ota_tx_mode || oc_i2s_mutex == nullptr) return;
    // #1155 item 1: a FINISH tail can still be queued for the feeder (the app
    // sends FINISH right behind the last data chunk), and the fixed settle
    // below raced it: with the tail unpumped the channel was torn down and
    // the frames sat in oc_ota_tx_queue until the NEXT session, which pumped
    // them at the FC before offset 0 — a gap count its own diagnostic guide
    // reads as a transport fault. Wait, bounded, for the queue to drain; the
    // abort paths reset the queue first, so they pass straight through.
    for (int i = 0; i < 100 && oc_ota_tx_queue != nullptr &&
                    uxQueueMessagesWaiting(oc_ota_tx_queue) > 0; ++i)
    {
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    // Settle before tearing down TX: let the last pumped image frames fully
    // clock out of the DMA to the FC (a few ms at the OTA BCLK), and catch any
    // chunk that arrived just after FINISH (oc_ota_tx_mode is still true here,
    // so a late ocOtaRelayData still pumps). The FC's FINISH handler separately
    // waits for its byte count to reach the total, covering parse lag.
    vTaskDelay(pdMS_TO_TICKS(100));
    xSemaphoreTake(oc_i2s_mutex, portMAX_DELAY);
    i2s_stream.end();
    const esp_err_t e = ocBeginSlaveRxLocked("revert-to-RX");
    // #834 item 6: clear tx_mode either way — the feeder must stop pumping, and
    // the channel it was pumping into is gone regardless. A failure is carried
    // by oc_i2s_rx_broken instead, which loop_oc retries; the old code cleared
    // tx_mode and kept no record, so a failed revert was silent and permanent.
    oc_ota_tx_mode       = false;
    oc_ota_last_chunk_ms = 0;
    // Anything still queued belongs to the session that just ended. Discard
    // it here, under the mutex the feeder takes before every pump, so it can
    // never lead the next session's image (#1155 item 1).
    UBaseType_t stranded = 0;
    if (oc_ota_tx_queue != nullptr)
    {
        stranded = uxQueueMessagesWaiting(oc_ota_tx_queue);
        if (stranded > 0) xQueueReset(oc_ota_tx_queue);
    }
    xSemaphoreGive(oc_i2s_mutex);
    ESP_LOGW("OC", "OTA relay: I2S -> slave RX (%s)", esp_err_to_name(e));
    if (stranded > 0)
    {
        ESP_LOGW("OC", "OTA relay: %u stranded frame(s) discarded on revert", (unsigned)stranded);
    }
}

// Pump one relayed BLE chunk to the FC. Splits into <= (MAX_PAYLOAD-4)-byte
// OTA_DATA_CHUNK frames, each prefixed with its absolute offset so the FC writes
// in order and skips stale-repeat offsets from an I2S underrun. BLE host task;
// oc_i2s_mutex serializes vs the loop_oc flip/revert.
static void ocOtaRelayData(void* /*ctx*/, uint32_t offset, const uint8_t* data, size_t len)
{
    if (!oc_ota_tx_mode || oc_ota_tx_queue == nullptr)
    {
        ESP_LOGW("OC", "OTA relay: chunk @%u dropped — I2S not in TX mode", (unsigned)offset);
        return;
    }
    // #834 item 7: the app is alive and pumping — feed the stall watchdog.
    oc_ota_last_chunk_ms = (uint32_t)(esp_timer_get_time() / 1000);
    static constexpr size_t kMaxImg = MAX_PAYLOAD - 4;   // 4-byte offset header
    size_t sent = 0;
    while (sent < len)
    {
        OcOtaTxFrame f;
        const size_t n = (len - sent > kMaxImg) ? kMaxImg : (len - sent);
        const uint32_t off = offset + (uint32_t)sent;
        memcpy(f.payload, &off, 4);
        memcpy(f.payload + 4, data + sent, n);
        f.len = (uint16_t)(4 + n);
        // The very first frame (offset 0) is reliably lost to the I2S master-TX
        // startup transient on the FC's slave RX: bench 2026-06-01 showed the
        // whole 578 KB image streaming in order EXCEPT offset 0, so writeChunk
        // never started and every later frame was rejected as "ahead of have=0".
        // Resend offset 0 a few times back-to-back; the FC writes whichever copy
        // lands first and skips the rest (offset < bytesWritten -> benign gap).
        // Mirrors the #165 critical-one-shot-frame resend. The image streams
        // cleanly after the first frame, so only offset 0 needs this.
        const int copies = (off == 0) ? 5 : 1;
        for (int c = 0; c < copies; ++c)
        {
            // Block (back-pressure BLE) if the feeder is briefly behind; it drains
            // far faster than BLE delivers, so this should not actually wait. The
            // long timeout is only a safety valve against a BLE-host-task hang.
            if (xQueueSend(oc_ota_tx_queue, &f, pdMS_TO_TICKS(1000)) != pdTRUE)
            {
                ESP_LOGW("OC", "OTA relay: TX queue full, dropped frame @%u", (unsigned)off);
                return;
            }
            oc_ota_frames_pumped++;
        }
        sent += n;
    }
}

// Sole I2S writer while flipped to master TX. Drains the image-frame queue and
// writes idle-fill zeros in the gaps so the I2S DMA never replays a stale buffer
// (see OcOtaTxFrame comment). Idles harmlessly outside TX mode. Mirrors the FC's
// i2sSenderTask. The per-iteration mutex serialises against ocFlipToTx /
// ocRevertToRx (which recreate the channel) — the double-checked oc_ota_tx_mode
// guarantees we never writeFrame into a torn-down channel.
static void ocOtaTxFeederTask(void *)
{
    OcOtaTxFrame f;
    for (;;)
    {
        // Back off the bus once a revert is requested so ocRevertToRx() (in loop_oc,
        // LOWER priority) can take oc_i2s_mutex to tear down TX — while we keep
        // re-grabbing it at higher priority the revert never wins (bench: deadlock,
        // idle-filled forever). BUT only back off after the queue is DRAINED: the app
        // sends FINISH right after the last data chunk, so the image tail can still be
        // queued here; backing off immediately stranded it (bench: FC 1 frame short ->
        // SizeMismatch). Drain the tail first, then yield; we just stop idle-filling.
        const bool revert_drained =
            oc_ota_revert_to_rx_requested &&
            (oc_ota_tx_queue == nullptr || uxQueueMessagesWaiting(oc_ota_tx_queue) == 0);
        if (!oc_ota_tx_mode || oc_i2s_mutex == nullptr || revert_drained)
        {
            vTaskDelay(pdMS_TO_TICKS(5));
            continue;
        }
        xSemaphoreTake(oc_i2s_mutex, portMAX_DELAY);
        if (!oc_ota_tx_mode)            // flipped back to RX while we waited for the mutex
        {
            xSemaphoreGive(oc_i2s_mutex);
            continue;
        }
        if (oc_ota_tx_queue != nullptr &&
            xQueueReceive(oc_ota_tx_queue, &f, pdMS_TO_TICKS(1)) == pdTRUE)
        {
            (void)i2s_stream.writeFrame(OTA_DATA_CHUNK, f.payload, f.len);
            oc_ota_feed_sent++;
        }
        else
        {
            (void)i2s_stream.writeIdleFill(64, 1);   // keep BCLK fed; no stale replay
            oc_ota_feed_idle++;
        }
        xSemaphoreGive(oc_i2s_mutex);
        // Diag (~every 512 writes): is the app actually feeding image frames, or are
        // we only emitting idle-fill?  enq==0/sent==0 -> the app's BLE data never
        // reached ocOtaRelayData (routing/app). sent>0 while the FC sees nothing ->
        // loss on the I2S link / FC RX. This is the step neither log showed before.
        if (((oc_ota_feed_sent + oc_ota_feed_idle) & 0x1FFu) == 0u)
            ESP_LOGW("OC", "[OTA feed] enq=%u sent=%u idle=%u qdepth=%u",
                     (unsigned)oc_ota_frames_pumped, (unsigned)oc_ota_feed_sent,
                     (unsigned)oc_ota_feed_idle,
                     (unsigned)(oc_ota_tx_queue ? uxQueueMessagesWaiting(oc_ota_tx_queue) : 0u));
    }
}

// #1162: the one INFLIGHT hold behind cmd 8's power-off and the self-OTA veto
// below. Two stamps answer two questions: latest_non_sensor_rx_ms, "is the FC
// talking?", and inflight_entry_ms, "could the rocket still be flying?". The
// policy header explains why the first alone was a hole. Reads a bool, an
// enum and two aligned 32-bit statics the I2S parser task writes (atomic on
// the S3); callers run on loop_oc or the NimBLE host task, and a one-frame-
// stale answer is the worst case.
struct InflightHold
{
    bool     refuse;
    bool     restore_wait;   // #1723: a restore boot that has not heard the FC yet
    uint32_t fc_age_ms;      // since the last NonSensorData frame
    uint32_t hold_left_ms;   // silent-FC hold remaining (0 once expired)
};
static InflightHold inflightHold()
{
    const uint32_t now_ms       = millis();
    const uint32_t fc_age_ms    = now_ms - latest_non_sensor_rx_ms;
    const bool     fc_fresh     = latest_non_sensor_valid &&
                                  fc_age_ms <= config::FC_FRAME_STALE_MS;
    const uint32_t inflight_age = now_ms - inflight_entry_ms;
    InflightHold h;
    h.refuse       = InflightRefusalPolicy::refuse(latest_rocket_state == INFLIGHT,
                                                   fc_fresh, inflight_age);
    // #1723: for the power-off and the self-OTA only; arm consent reads
    // `refuse` alone and waits for the FC's own word.
    h.restore_wait = InflightRefusalPolicy::refuseAwaitingFc(
        boot_rail_restored || boot_token_restore, latest_non_sensor_valid, now_ms);
    h.fc_age_ms    = fc_age_ms;
    h.hold_left_ms = InflightRefusalPolicy::holdRemainingMs(inflight_age);
    return h;
}

// A flight the FC took up again after a restart is in progress, by a fresh
// frame of its own: the only flight BLE cmd 69 can end, and what the app offers
// it for ("fs" bit 14).  NSF2_REBOOT_RECOVERY is set for the whole of a restored
// flight and covers BOTH restore paths (the tier-2 token and a tier-1 fault
// reset), which the OC's own boot_token_restore would not.
static bool fcFrameFresh()
{
    return latest_non_sensor_valid &&
           (uint32_t)(millis() - latest_non_sensor_rx_ms) <= config::FC_FRAME_STALE_MS;
}
static bool restoredFlightInProgress()
{
    return fcFrameFresh() && latest_rocket_state == INFLIGHT &&
           (latest_non_sensor.apogee_flags & NSF2_REBOOT_RECOVERY) != 0;
}

// Arm consent: the OC's half of the Beetle's two-processor pyro arm
// (OC_ARM_EN -> Q14). The rule, what it covers and what it deliberately does
// not are in arm_consent_policy.h. After setup_oc's boot-time LOW the pin is
// RAISED only by loop_oc: every pass calls serviceArmConsent(), and
// queueOutStatusResponse() — also loop_oc, the serving slot's only writer —
// calls armConsentFireTestStaged() the moment it stages a PYRO_FIRE_TEST.
// #1553's fault-current trip (below) can also DROP it, from its task or the
// INA_ALERT ISR; armConsentApplyPin() is the only way up, and it re-checks the
// trip under the same lock.
// Every board other than the Beetle and the Mantis V10 sets ARM_CONSENT_PIN to
// -1 and compiles this out.
static ArmConsentPolicy::FireTestWindow arm_consent_fire_test;
static uint8_t                          arm_consent_fire_test_ch = 0;
static ArmConsentPolicy::Reason         arm_consent_reason = ArmConsentPolicy::Reason::None;
static bool                             arm_consent_sim_noted = false;
static bool                             arm_consent_pack_noted = false;

// ---------------------------------------------------------------------------
//  #1553: fault-current trip
// ---------------------------------------------------------------------------
// pyro_fault_trip_policy.h has the why and the rules. While consent is wanted
// the INA230 runs the guard config (ina_guard) with SOL armed, and:
//   - pyroFaultTask polls the shunt register every tick (1 ms) on core 0, off
//     loop_oc, so a slow loop pass (LoRa, the logger, a flash write) cannot
//     delay a trip; this is the Beetle's only path, and the V10's backstop;
//   - on a board with INA_ALERT_PIN, the falling edge drops OC_ARM_EN from
//     pyroFaultAlertIsr at once and leaves the bookkeeping to the task.
// pyro_fault_mux makes the three writers of the pin one: both trip paths only
// ever drive it LOW, and a loop pass that read "no trip" a moment before
// one cannot raise it back, because armConsentApplyPin() decides under the
// lock. Nothing that logs or blocks runs inside it.
static portMUX_TYPE           pyro_fault_mux        = portMUX_INITIALIZER_UNLOCKED;
static PyroFaultTrip::State   pyro_fault;                     // under pyro_fault_mux
static PyroFaultTrip::Reading pyro_fault_reading;             // under pyro_fault_mux: the poll's latest
static bool                   pyro_fault_alert_edge = false;  // under pyro_fault_mux: ISR -> task
static bool                   arm_consent_pin_level = false;  // under pyro_fault_mux: what the pin is driven to
static volatile bool          pyro_fault_guard      = false;  // loop_oc writes; the task polls while true
static volatile bool          pyro_fault_log_trip   = false;  // task -> loop_oc: a trip to report
static TaskHandle_t           pyro_fault_task       = nullptr;
// The consent reason a trip is recorded against. serviceArmConsent sets it
// BEFORE the pin can go up; arm_consent_reason itself only moves after.
static volatile uint8_t       pyro_fault_reason     = 0;
// What servicePyroOverlap last noted of the live pyro config (loop_oc): the
// recovery coincidences, the ascent channels on one trigger, and ascent groups
// set too close, packed in a byte.
static uint8_t                pyro_fault_overlap    = 0;
// Air start and staging (pyro_fault_trip_policy.h): the sustained tiers stand
// down while the FC's snapshot records an ascent channel as started. Under
// pyro_fault_mux: the snapshot handler writes it, the poll task reads it.
static PyroFaultTrip::AscentLift pyro_ascent_lift;

// The ISR's pin. -1 on a board without consent never reaches the ISR (it is
// not installed), but the shift inside gpio_ll_set_level must still compile.
static constexpr int kArmConsentGpio = config::ARM_CONSENT_PIN >= 0 ? config::ARM_CONSENT_PIN : 0;

// INA_ALERT is open drain, active low (R142 100 k to +3V3 on the V10). Pin
// first; everything else can wait for the task. IRAM, and gpio_ll rather than
// gpio_set_level, so a flash write (NVS, OTA) cannot hold the trip off.
static void IRAM_ATTR pyroFaultAlertIsr(void*)
{
    BaseType_t woken = pdFALSE;
    portENTER_CRITICAL_ISR(&pyro_fault_mux);
    if (pyro_fault_guard)
    {
        gpio_ll_set_level(&GPIO, (gpio_num_t)kArmConsentGpio, 0);
        arm_consent_pin_level = false;
        pyro_fault_alert_edge = true;
    }
    portEXIT_CRITICAL_ISR(&pyro_fault_mux);
    if (pyro_fault_task != nullptr) vTaskNotifyGiveFromISR(pyro_fault_task, &woken);
    portYIELD_FROM_ISR(woken);
}

// Caller holds pyro_fault_mux. The pin drops only while a trip holds it: a
// poll reading the policy refuses as implausible must not touch it, or every
// loop pass raises it and every poll drops it again (#1757).
static void pyroFaultApplyLocked(PyroFaultTrip::OverLimit r)
{
    if (r.drop_pin && arm_consent_pin_level)
    {
        gpio_set_level((gpio_num_t)kArmConsentGpio, 0);
        arm_consent_pin_level = false;
    }
    if (r.started) pyro_fault_log_trip = true;
}

// Caller holds pyro_fault_mux.
static void pyroFaultTripLocked(int16_t counts, PyroFaultTrip::Source src, uint32_t now_ms)
{
    pyroFaultApplyLocked(PyroFaultTrip::overLimitSeen(pyro_fault, now_ms, counts,
                                                      pyro_fault_reason, src));
}

static void pyroFaultTask(void*)
{
    using namespace PyroFaultTrip;
    for (;;)
    {
        if (!pyro_fault_guard)
        {
            ulTaskNotifyTake(pdTRUE, portMAX_DELAY);   // pyroFaultGuard(true) wakes us
            continue;
        }
        // One I2C read (~60 us at 400 kHz). The IDF master driver serialises
        // it against loop_oc's readINA230Power on the same bus.
        int16_t raw = 0;
        const bool     ok     = ina230.readShuntVoltageRaw(&raw) == TR_INA230_OK;
        const uint32_t now_ms = millis();

        // The reading, an alert edge and the pin: pollShunt() (the policy
        // header, host-tested), applied under the lock. The sustained tiers
        // stand down while an air start or staging pulse is on.
        portENTER_CRITICAL(&pyro_fault_mux);
        const bool tiers = !tiersLifted(pyro_ascent_lift, now_ms);
        pyroFaultApplyLocked(pollShunt(pyro_fault, pyro_fault_reading, pyro_fault_alert_edge,
                                       ok, raw, now_ms, pyro_fault_reason, tiers));
        portEXIT_CRITICAL(&pyro_fault_mux);

        ulTaskNotifyTake(pdTRUE, 1);   // the next tick, or at once on an alert edge
    }
}

// OC_ARM_EN to the consent rule's verdict, unless a trip holds it low.
static void armConsentApplyPin(bool wanted)
{
    portENTER_CRITICAL(&pyro_fault_mux);
    const bool high = PyroFaultTrip::pinHigh(wanted, pyro_fault.holding || pyro_fault_alert_edge);
    if (high != arm_consent_pin_level)
    {
        gpio_set_level((gpio_num_t)kArmConsentGpio, high ? 1 : 0);
        arm_consent_pin_level = high;
    }
    portEXIT_CRITICAL(&pyro_fault_mux);
}

// Enter or leave the guard: the INA230's config and alert, the alert ISR, and
// the poll. Entered BEFORE the pin goes up and left AFTER it comes down, so
// the pin is never high without it. An INA230 that does not answer leaves the
// poll running on failed reads, which trip nothing (see the policy header).
static void pyroFaultGuard(bool on)
{
    using namespace PyroFaultTrip;
    if (on == ina_guard) return;
    ina_guard = on;
    constexpr bool kAlertWired = config::INA_ALERT_PIN >= 0;
    constexpr bool kAlertTrips = config::INA_ALERT_DRIVES_ARM_TRIP;   // Beetle V3, Mantis V11

    if constexpr (kAlertWired)
    {
        if (!on) gpio_intr_disable((gpio_num_t)config::INA_ALERT_PIN);
    }
    if (ina230_ok)
    {
        // SOL while consent is up; #1409's function, when it exists, takes the
        // pin back only here, on the way down (alertOwner()). Where ALERT
        // drives the arm trip neither word carries CNVR (the policy header's
        // Mask/Enable). The limit goes in before SOL is enabled and is cleared
        // after it is disabled, so SOL never compares against a limit of 0:
        // on a board whose ALERT holds U9 off that would be a trip of its own.
        bool ok = true;
        if (on)
            ok = ina230.writeRegister(INA230_Reg::ALERT_LIMIT, kSolAlertLimit) == TR_INA230_OK;
        ok = ina230.writeRegister(INA230_Reg::MASK_ENABLE,
                                  on ? solMaskEnable(kAlertWired, kAlertTrips)
                                     : idleMaskEnable(kAlertWired, kAlertTrips)) == TR_INA230_OK && ok;
        if (!on)
            ok = ina230.writeRegister(INA230_Reg::ALERT_LIMIT, 0) == TR_INA230_OK && ok;
        // Guard or rail-on; with the rail off the low-power branch puts its
        // own averaging back on its next pass (ina_continuous is cleared).
        ina230ConfigureForRailOn();
        if (!ok)
            ESP_LOGW("PYRO", "fault-current trip: INA230 alert %s failed — the shunt poll "
                             "still runs", on ? "setup" : "restore");
    }
    if constexpr (kAlertWired)
    {
        if (on) gpio_intr_enable((gpio_num_t)config::INA_ALERT_PIN);
    }

    portENTER_CRITICAL(&pyro_fault_mux);
    pyro_fault_guard = on;
    resetRuns(pyro_fault);   // a sustained run never spans two guards
    if (!on)
    {
        // An edge the task has not reached yet is still a trip. Left as a
        // bare flag it would veto consent until the next guard came up.
        if (pyro_fault_alert_edge)
        {
            pyro_fault_alert_edge = false;
            pyroFaultTripLocked(kTripLimitCounts, Source::Alert, millis());
        }
        pyro_fault_reading = Reading{};   // a stale reading must not hold a trip
    }
    portEXIT_CRITICAL(&pyro_fault_mux);
    if (on && pyro_fault_task != nullptr) xTaskNotifyGive(pyro_fault_task);

    ESP_LOGI("PYRO", "fault-current trip %s (limit %ld A; sustained %ld A x %u or %ld A x %u polls, "
                     "not during an air start or staging pulse; %s)",
             on ? "ARMED: INA230 at 140 us, SOL" : "stood down: INA230 back to its normal config",
             (long)kTripThresholdA,
             (long)kSustainHighA, (unsigned)kSustainHighPolls,
             (long)kSustainLowA, (unsigned)kSustainLowPolls,
             kAlertWired ? "INA_ALERT edge + 1 ms shunt poll" : "1 ms shunt poll, no alert pin");
}

static const char* armConsentReasonName(uint8_t r)
{
    return r == (uint8_t)ArmConsentPolicy::Reason::Flight   ? "flight"
         : r == (uint8_t)ArmConsentPolicy::Reason::FireTest ? "fire test"
         :                                                     "none";
}

// One PYRO_FAULT_TRIP_MSG record into the flight log; dropped when no
// session is open, like every OC-self record.
static void pyroFaultLogRecord(const PyroFaultTrip::Event& ev, uint16_t index,
                               uint8_t phase, uint32_t held_ms)
{
    PyroFaultTripData rec = {};
    rec.time_us     = (uint32_t)esp_timer_get_time();
    rec.peak_counts = ev.peak_counts;
    rec.trip_index  = index;
    rec.held_ms     = held_ms > 0xFFFFu ? 0xFFFFu : (uint16_t)held_ms;
    rec.reason      = ev.reason;
    rec.source      = ev.source;
    rec.phase       = phase;
    uint8_t frame[MAX_FRAME];
    size_t  frame_len = 0;
    if (TR_I2C_Interface::packMessage(PYRO_FAULT_TRIP_MSG, (const uint8_t*)&rec, sizeof(rec),
                                      frame, sizeof(frame), frame_len))
    {
        (void)logger.enqueueFrame(frame, frame_len);
    }
}

// loop_oc: release a trip whose hold-off is over, and report both edges.
static void servicePyroFaultTrip(uint32_t now_ms)
{
    using namespace PyroFaultTrip;
    bool     report_trip = false, released = false;
    Event    ev;
    uint16_t index = 0;

    portENTER_CRITICAL(&pyro_fault_mux);
    if (pyro_fault_log_trip)
    {
        pyro_fault_log_trip = false;
        report_trip = true;
    }
    const bool was_holding = pyro_fault.holding;
    const Event held       = pyro_fault.current;
    if (was_holding && !stillHolding(pyro_fault, now_ms, pyro_fault_reading)) released = true;
    ev    = released ? held : pyro_fault.last;
    index = pyro_fault.trips;
    // Released with the reading still over the limit: only stillHolding()'s
    // kMaxHoldMs release does that, and it marks the reading implausible.
    const bool still_over = released && pyro_fault_reading.valid &&
                            overLimit(pyro_fault_reading.counts);
    portEXIT_CRITICAL(&pyro_fault_mux);

    if (report_trip)
    {
        const int16_t da = countsToDeciAmps(ev.peak_counts);
        ESP_LOGE("PYRO", "FAULT-CURRENT TRIP #%u: pack at %d.%d A%s (limit %ld A; sustained "
                         "%ld A x %u or %ld A x %u polls) with consent up for a %s; OC_ARM_EN "
                         "dropped by the %s. Held low %lu ms so the shorted channel's pulse "
                         "ends, then re-armed",
                 (unsigned)index, da / 10, da % 10,
                 ev.peak_counts >= 32767 ? " (clipped)" : "", (long)kTripThresholdA,
                 (long)kSustainHighA, (unsigned)kSustainHighPolls,
                 (long)kSustainLowA, (unsigned)kSustainLowPolls,
                 armConsentReasonName(ev.reason),
                 ev.source == (uint8_t)Source::Alert     ? "INA_ALERT edge"
                 : ev.source == (uint8_t)Source::Sustained ? "shunt poll (sustained current)"
                                                           : "shunt poll",
                 (unsigned long)kHoldOffMs);
        pyroFaultLogRecord(ev, index, PYRO_FAULT_PHASE_TRIP, 0);
    }
    if (released)
    {
        const uint32_t held_ms = now_ms - ev.at_ms;
        const int16_t  da      = countsToDeciAmps(ev.peak_counts);
        ESP_LOGW("PYRO", "fault-current trip #%u released after %lu ms (peak %d.%d A%s): "
                         "OC_ARM_EN follows the arm rule again%s",
                 (unsigned)index, (unsigned long)held_ms, da / 10, da % 10,
                 ev.peak_counts >= 32767 ? ", clipped" : "",
                 still_over ? ". The shunt still reads over the sustained floor with U9 "
                               "open, so it is taken as a bad measurement: the poll ignores "
                               "it until a reading is under the floor" : "");
        pyroFaultLogRecord(ev, index, PYRO_FAULT_PHASE_RELEASE, held_ms);
    }
}

// The live pyro config, as the trip and the console read it: the FC's own
// report while its rail is up and the report is whole, else this OC's cache.
static PyroConfigData pyroTripConfig()
{
    bool valid = false, has_pyro = false;
    const ConfigReportData r = snapshotConfigReport(&valid, &has_pyro);
    return (pwr_pin_on && valid && has_pyro) ? r.pyro : pyroCacheAsData();
}

// Coinciding triggers in the live pyro config. Until 2026-12-02 this warned
// when a config could put more channels in Firing at once than the 30 A limit
// covers (owner decision, 2026-10-04). The FC now fires recovery channels one
// at a time and an air start's channels together, with the sustained tiers
// down (pyro_fault_trip_policy.h), so these are console notes, and
// telemetry's "pfo" reads 0. Refuses nothing.
static void servicePyroOverlap()
{
    const PyroConfigData c = pyroTripConfig();
    const PyroFaultTrip::ChannelCfg ch[4] = {
        { c.ch1_enabled != 0, c.ch1_trigger_mode, c.ch1_trigger_value },
        { c.ch2_enabled != 0, c.ch2_trigger_mode, c.ch2_trigger_value },
        { c.ch3_enabled != 0, c.ch3_trigger_mode, c.ch3_trigger_value },
        { c.ch4_enabled != 0, c.ch4_trigger_mode, c.ch4_trigger_value },
    };
    const uint8_t n         = PyroFaultTrip::maxConcurrentChannels(ch);
    const uint8_t together  = PyroFaultTrip::maxAscentTogether(ch);
    const bool    too_close = PyroFaultTrip::ascentGroupsTooClose(ch);
    // One byte for the three, so a change to any is noted once.
    const uint8_t key = (uint8_t)(n | (together << 3) | (too_close ? 0x80u : 0u));
    if (key == pyro_fault_overlap) return;
    pyro_fault_overlap = key;
    if (n > 1)
    {
        ESP_LOGI("PYRO", "pyro config has %u recovery channels whose triggers coincide (< %.2f s or "
                         "< %.0f m apart): the FC fires them in turn, each pulse at least "
                         "%lu ms after the last ended, so the last fires up to ~%lu ms late",
                 (unsigned)n,
                 (double)PyroFaultTrip::kTimeOverlapS, (double)PyroFaultTrip::kAltOverlapM,
                 (unsigned long)PyroFaultTrip::kFcPulseGapMs,
                 (unsigned long)PyroFaultTrip::queuedDelayMs(n));
    }
    if (together > 2)
    {
        ESP_LOGW("PYRO", "pyro config has %u air start / staging channels on one trigger: the FC "
                         "fires them together, which is past the two-igniter limit",
                 (unsigned)together);
    }
    if (too_close)
    {
        ESP_LOGW("PYRO", "pyro config has air start / staging channels of one mode set less than "
                         "%.2f s apart: the later group fires %.2f s after the earlier one, not "
                         "when it is set",
                 (double)PyroFaultTrip::kGroupSpacingS, (double)PyroFaultTrip::kGroupSpacingS);
    }
}

// Air start and staging (pyro_fault_trip_policy.h): from each snapshot the FC
// sends, which enabled ascent channels it records as started. The first
// snapshot with one stands the sustained tiers down for that pulse; the #1760
// snapshot reaches here before the channel's FET turns on.
static void pyroAscentLiftFromSnapshot(const FlightSnapshotData& snap)
{
    if constexpr (config::ARM_CONSENT_PIN >= 0)
    {
        const PyroConfigData c = pyroTripConfig();
        const uint8_t fired[4] = { snap.pyro1_fired, snap.pyro2_fired,
                                   snap.pyro3_fired, snap.pyro4_fired };
        uint8_t started = 0, not_started = 0;
        for (int i = 0; i < 4; ++i)
        {
            const PyroConfigChannel ch = pyroConfigChannel(c, i);
            if (fired[i] == PyroFaultTrip::kSnapNotStarted) not_started |= (uint8_t)(1u << i);
            if (ch.enabled && pyroTriggerIsAscent(ch.mode) && fired[i] == PyroFaultTrip::kSnapStarted)
                started |= (uint8_t)(1u << i);
        }
        const uint32_t now_ms = millis();
        portENTER_CRITICAL(&pyro_fault_mux);
        const uint8_t fresh = PyroFaultTrip::ascentSnapshot(pyro_ascent_lift, started,
                                                            not_started, now_ms);
        portEXIT_CRITICAL(&pyro_fault_mux);
        if (fresh != 0)
        {
            ESP_LOGI("PYRO", "air start / staging: CH%s%s%s%s started; sustained-current tiers "
                             "down for its pulse (%lu ms at most), the %ld A limit stays",
                     (fresh & 1u) ? " 1" : "", (fresh & 2u) ? " 2" : "",
                     (fresh & 4u) ? " 3" : "", (fresh & 8u) ? " 4" : "",
                     (unsigned long)PyroFaultTrip::kAscentLiftMs,
                     (long)PyroFaultTrip::kTripThresholdA);
        }
    }
    else
    {
        (void)snap;
    }
}

// #1553: the trip and the concurrency warning (0 since 2026-12-02) into the
// app telemetry. Boards without a consent stage leave every field at its
// "absent" default.
static void fillPyroFaultTelem(TR_BLE_To_APP::TelemetryData& t)
{
    if constexpr (config::ARM_CONSENT_PIN >= 0)
    {
        servicePyroOverlap();
        portENTER_CRITICAL(&pyro_fault_mux);
        const uint16_t trips = pyro_fault.trips;
        const int16_t  peak  = pyro_fault.last.peak_counts;
        portEXIT_CRITICAL(&pyro_fault_mux);
        t.pyro_fault_trips  = trips;
        t.pyro_fault_peak_a = trips != 0 ? (float)peak / (float)PyroFaultTrip::kCountsPerAmp : NAN;
        t.pyro_overlap      = 0;   // concurrencyWarning() is false for every config
    }
    else
    {
        (void)t;
    }
}

// Whether the flight computer's last NonSensorData speaks for now: it is fresh,
// and not the previous session's while the FC restarts on the ground. The same
// test as "ds" LIVE on a direct link.
static bool fcWordCurrent()
{
    const uint32_t rx_ms = latest_non_sensor_rx_ms;   // read before millis(): never a negative age
    return latest_non_sensor_valid
        && !FcRebootDisplay::groundReboot(latest_rocket_state,
                                          fc_boot_status_valid && !fc_ns_since_boot)
        && (uint32_t)(millis() - rx_ms) <= config::FC_FRAME_STALE_MS;
}

// #2157: the SLOW frame's pyro byte, LORA_PYRO_*: which charges fired, and
// whether this computer cut a pulse short. ns: the caller's sample.
static uint8_t loraPyroNow(const NonSensorData& ns)
{
    bool fault_trip = false;
    if constexpr (config::ARM_CONSENT_PIN >= 0)
    {
        portENTER_CRITICAL(&pyro_fault_mux);
        fault_trip = pyro_fault.trips != 0;
        portEXIT_CRITICAL(&pyro_fault_mux);
    }
    return lora_pyro::pack(ns.pyro_status, fcWordCurrent(), fault_trip);
}

static void serviceArmConsent()
{
    if constexpr (config::ARM_CONSENT_PIN >= 0)
    {
        using ArmConsentPolicy::Reason;
        const uint32_t now_ms    = millis();
        const bool     test_open =
            ArmConsentPolicy::fireTestWindowOpen(arm_consent_fire_test, now_ms);
        const InflightHold hold  = inflightHold();
        const bool     is_sim    = arm_consent_inflight_is_sim;
        const Reason   due       = ArmConsentPolicy::decide(test_open, hold.refuse, is_sim);

        // A pack too high for the board vetoes a fire test, never a flight
        // (pack_overvoltage_policy.h).
        const Reason   why       = ArmConsentPolicy::withPackVeto(due, packRefusesFireTest());
        const bool     vetoed    = why != due;
        if (vetoed && !arm_consent_pack_noted)
            ESP_LOGE("PYRO", "arm consent LOW (OC_ARM_EN, GPIO%d): the pack reads over "
                             "%.1f V, so this fire test fires nothing",
                     (int)config::ARM_CONSENT_PIN, (double)PackOvervoltage::kOverV);
        arm_consent_pack_noted = vetoed;

        // Say once per simulated flight why consent stayed low: on the bench
        // that line is the evidence the sim ran with the arm stage shut.
        if (hold.refuse && is_sim)
        {
            if (!arm_consent_sim_noted)
            {
                arm_consent_sim_noted = true;
                ESP_LOGI("PYRO", "arm consent stays LOW (OC_ARM_EN, GPIO%d): this "
                                 "INFLIGHT is a simulation, and the FC dry-fires a sim",
                         (int)config::ARM_CONSENT_PIN);
            }
        }
        else
        {
            arm_consent_sim_noted = false;
        }

        // #1553: the guard is up before the pin, and down after it; a trip's
        // release is decided here, every pass, and the pin re-checked.
        const bool wanted = ArmConsentPolicy::pinHigh(why);
        if (wanted) pyro_fault_reason = (uint8_t)why;
        if (wanted) pyroFaultGuard(true);
        servicePyroFaultTrip(now_ms);
        armConsentApplyPin(wanted);
        if (!wanted) pyroFaultGuard(false);

        if (why == arm_consent_reason) return;
        const Reason was   = arm_consent_reason;
        arm_consent_reason = why;

        if (why == Reason::Flight)
        {
            ESP_LOGW("PYRO", "arm consent HIGH (OC_ARM_EN, GPIO%d): the FC reports "
                             "INFLIGHT — held until it reports otherwise, and "
                             "through a silent FC for up to %lu s more",
                     (int)config::ARM_CONSENT_PIN,
                     (unsigned long)(hold.hold_left_ms / 1000U));
        }
        else if (why == Reason::FireTest)
        {
            ESP_LOGW("PYRO", "arm consent HIGH (OC_ARM_EN, GPIO%d): fire test CH%u "
                             "is being served to the FC — held %lu ms past its "
                             "last delivery",
                     (int)config::ARM_CONSENT_PIN, (unsigned)arm_consent_fire_test_ch,
                     (unsigned long)ArmConsentPolicy::kFireTestHoldMs);
        }
        else if (vetoed)
        {
            // Said above.
        }
        else if (was == Reason::Flight)
        {
            ESP_LOGW("PYRO", "arm consent LOW (OC_ARM_EN, GPIO%d): flight hold "
                             "ended — FC state %u, last FC frame %lu ms ago",
                     (int)config::ARM_CONSENT_PIN, (unsigned)latest_rocket_state,
                     (unsigned long)hold.fc_age_ms);
        }
        else
        {
            ESP_LOGI("PYRO", "arm consent LOW (OC_ARM_EN, GPIO%d): fire-test window "
                             "for CH%u closed",
                     (int)config::ARM_CONSENT_PIN, (unsigned)arm_consent_fire_test_ch);
        }
    }
}

// The end of a file list, delete or download. On the ground, that is
// endPhoneIO(). In flight (#2157 E5), consent is due now: the FC's next frame is
// at most a few milliseconds away, and the rest of this loop pass is not.
static constexpr uint32_t kPhoneIoResumeWaitMs = 50;
static void finishPhoneIO(const char* what)
{
    const bool launched = phoneIoLaunchHeard();
    endPhoneIO();
    if (!launched) return;

    // processFrame publishes the state on the parser task, which preempts this.
    const uint32_t t0 = millis();
    while (latest_rocket_state != INFLIGHT && (uint32_t)(millis() - t0) < kPhoneIoResumeWaitMs)
    {
        vTaskDelay(1);
    }
    serviceArmConsent();
    if (phone_io_pre_state == INFLIGHT) return;   // a file list in flight: nothing new
    const uint32_t took_ms = millis() - phone_io_watch.firstInflightMs();
    ESP_LOGW("OC", "#2157: the rocket launched during a file %s. The transfer is over and "
                   "the FC is heard again (state %u): arm consent %s %lu ms after its first "
                   "INFLIGHT frame",
             what, (unsigned)latest_rocket_state,
             config::ARM_CONSENT_PIN < 0 ? "not fitted," : arm_consent_pin_level ? "HIGH" : "LOW",
             (unsigned long)took_ms);
}

static void armConsentFireTestStaged(uint8_t ch)
{
    if constexpr (config::ARM_CONSENT_PIN >= 0)
    {
        ArmConsentPolicy::onFireTestStaged(arm_consent_fire_test, millis());
        arm_consent_fire_test_ch = ch;
        serviceArmConsent();   // up now, not on the next loop pass
    }
    else
    {
        (void)ch;
    }
}

// #1106: the OC's veto on flashing ITS OWN image. OTA_BEGIN/OTA_FINISH for
// target==0 never reach loop_oc's dispatch — TR_BLE_To_APP handles them in
// place on the NimBLE host task — so until this the only INFLIGHT gate in the
// OTA path was the FC's, which covers only the relayed (target==1) image. A
// mid-flight self-OTA erases a partition (1-2 s of cache-off flash that stalls
// the I2S parser and the NAND flush task), then reboots through
// quiesceStorageForRestart(): flight log closed, both downlinks dead, the #846
// NAND-tail snapshot source gone, and on V7/V8 the FC rail drops with the reset
// (PWR_HOLD_PIN = -1). Same rule as cmd 8's refuse_off below: INFLIGHT only —
// PRELAUNCH is where every GNSS-locked bench sits — held through a SILENT FC
// until the flight-time bound in inflight_refusal_policy.h expires (#1162:
// latest_rocket_state never ages, and the 3 s freshness term that used to be
// the escape hatch opened this veto during an FC reboot). Runs on the NimBLE
// host task; see inflightHold() for what it reads.
//
// #2157 (GAP-U2): nor while the pyro arm line is up, and for the relayed
// image as well as our own; ota_veto_policy.h has the rule. Returns the err
// token the app is told, nullptr to go ahead.
static const char* ocOtaVeto(void* /*ctx*/)
{
    const InflightHold hold = inflightHold();
    OtaVetoPolicy::Inputs in;
    in.inflight_hold  = hold.refuse;
    in.restore_wait   = hold.restore_wait;
    in.fc_frame_fresh = latest_non_sensor_valid && hold.fc_age_ms <= config::FC_FRAME_STALE_MS;
    in.fc_says_armed  = nsFlagSet(latest_non_sensor.flags, NSF_PYRO_ARMED);
    in.consent_up     = arm_consent_reason != ArmConsentPolicy::Reason::None;
    const OtaVetoPolicy::Refusal refusal = OtaVetoPolicy::decide(in);
    if (hold.refuse)
    {
        ESP_LOGW("BLE", "update REFUSED: rocket is INFLIGHT (FC frame %lu ms ago, "
                        "silent-FC hold %lu s left)",
                 (unsigned long)hold.fc_age_ms,
                 (unsigned long)(hold.hold_left_ms / 1000U));
    }
    else if (hold.restore_wait)
    {
        ESP_LOGW("BLE", "update REFUSED: this boot restored a flight and the FC "
                        "has not been heard yet (#1723)");
    }
    else if (refusal == OtaVetoPolicy::Refusal::PyroArmed)
    {
        ESP_LOGW("BLE", "update REFUSED: the pyro arm line is up (#2157)");
    }
    return OtaVetoPolicy::token(refusal);
}

// #383: OTA_BEGIN handoff from the NimBLE host task to the loop task —
// the loop task enqueues the header via setPendingCommandWithConfig().
// volatile flag is sufficient: single producer (BLE task), single
// consumer (loop task), and the consumer is idempotent.
static volatile bool ota_begin_stage_pending = false;
static uint32_t ota_begin_total_size_staged = 0;
static uint8_t  ota_begin_sha256_staged[32] = {};

static void ocOtaRelayBegin(void* /*ctx*/, uint32_t total_size, const uint8_t* sha256)
{
    static_assert(sizeof(QueuedCommand::cfg) >= 4 + 32,
                  "QueuedCommand::cfg too small for the OTA_BEGIN_MSG payload");
    last_relay_state_ = 0xFF;
    last_relay_err_   = 0xFF;
    last_relay_bytes_ = 0xFFFFFFFFu;
    oc_ota_frames_pumped          = 0;
    oc_ota_feed_sent              = 0;
    oc_ota_feed_idle              = 0;
    // #1155 item 1: a new session starts with an empty feeder queue whatever
    // the last one left behind (the feeder is idle here — tx_mode is false).
    if (oc_ota_tx_queue != nullptr) xQueueReset(oc_ota_tx_queue);
    oc_ota_await_flip             = false;
    oc_ota_relay_ready_pending    = false;
    oc_ota_warmup_since_ms        = 0;
    oc_ota_revert_to_rx_requested = false;
    oc_ota_total_size             = total_size;
    // #1161: nothing may be stashed for a flight computer that is not powered.
    // The FC command queue deliberately HOLDS with the rail off and the cmd-8
    // power-ON path does not clear it, so a stash here is delivered to the next
    // FC boot — typically the power-on at the pad — where it erases ota_1 and
    // flips the I2S link, costing ~11 s of no telemetry, no downlink and no
    // NSF_LAUNCH edge. Refused here rather than staged and dropped later so the
    // operator's attempt fails now, while they are still at the bench.
    if (!pwr_pin_on)
    {
        ESP_LOGW("OC", "OTA relay: OTA_BEGIN REFUSED — the flight computer rail "
                       "is OFF, so this image could only be delivered at the next "
                       "power-on (#1161). Power the rocket on first.");
        ota_begin_stage_pending = false;
        return;
    }
    // #383: this callback runs on the NimBLE host task. The enqueue itself
    // is task-safe now (#476: payload passed by argument), but keep the
    // loop-task handoff so the OTA state resets and the enqueue happen in
    // loop order; the flag handoff is SPSC like prepare_request_pending_.
    memcpy(ota_begin_sha256_staged, sha256, 32);
    ota_begin_total_size_staged = total_size;
    ota_begin_stage_pending     = true;
    ESP_LOGI("OC", "OTA relay: OTA_BEGIN stashed for loop-task staging (size=%u)",
             (unsigned)total_size);
}
// #834 item 7 (review): clear the PRE-flip arming state. oc_ota_await_flip is
// armed when the FC's OTA_RELAY_READY arrives and was previously cleared only
// by a new relay or by the flip itself — so a teardown during the silence wait
// left it set and loop_oc flipped to master TX afterwards, with no session.
// That became actively harmful once teardown started staging OTA_ABORT_CMD:
// the FC's abort handler calls fcRevertToTx() with no quiet-wait (unlike its
// FINISH path, which spins until the OC goes silent precisely to avoid this),
// so both ends would drive BCLK/WS until the stall watchdog fired ~10 s later.
static void ocOtaRelayClearPendingFlip()
{
    oc_ota_await_flip          = false;
    oc_ota_relay_ready_pending = false;
    oc_ota_warmup_since_ms     = 0;
}

static void ocOtaRelayFinish(void* /*ctx*/)
{
    setPendingCommand(OTA_FINISH_CMD);
    ocOtaRelayClearPendingFlip();
    // Revert to slave-RX (in loop_oc) so we can hear the FC's terminal status,
    // which it sends over the normal-direction I2S after IT reverts to TX.
    oc_ota_revert_to_rx_requested = true;
    ESP_LOGI("OC", "OTA relay: staged OTA_FINISH for FC");
}
static void ocOtaRelayAbort(void* /*ctx*/)
{
    // #1155 item 1: nothing queued is wanted after an abort — drop it now so
    // the revert does not wait for it to be pumped at an FC that has already
    // reverted (xQueueReset is safe against the feeder mid-receive).
    if (oc_ota_tx_queue != nullptr) xQueueReset(oc_ota_tx_queue);
    setPendingCommand(OTA_ABORT_CMD);
    ocOtaRelayClearPendingFlip();
    oc_ota_revert_to_rx_requested = true;
    ESP_LOGI("OC", "OTA relay: staged OTA_ABORT for FC");
}

// ==========================================================================
// SECTION: Frame processing: FC -> OC telemetry ingest
// ==========================================================================
static const char* rocketStateToString(RocketState s)
{
    switch (s)
    {
        case INITIALIZATION: return "INITIALIZATION";
        case READY:          return "READY";
        case PRELAUNCH:      return "PRELAUNCH";
        case INFLIGHT:       return "INFLIGHT";
        case LANDED:         return "LANDED";
        case MAG_CALIBRATION: return "MAG_CAL";
        default:             return "UNKNOWN";
    }
}

// ---- Shared frame processor: used by both real I2C and sim paths ----
// Logs the frame, then dispatches by type to update latest_*_raw and derived fields.
// Known valid message types — reject anything else as a CRC false positive.
static bool isKnownMessageType(uint8_t type)
{
    switch (type)
    {
        case OUT_STATUS_QUERY:
        case GNSS_MSG:
        case ISM6HG256_MSG:
        case ISM6_BATCH_MSG:   // #1485: unpacked into ISM6HG256_MSG frames in processFrame
        case BMP585_MSG:
        case MMC5983MA_MSG:
        case IIS2MDC_MSG:
        case NON_SENSOR_MSG:
        case POWER_MSG:
        case START_LOGGING:
        case END_FLIGHT:
        case OUT_STATUS_RESPONSE:
        case CAMERA_START:
        case CAMERA_STOP:
        case SERVO_CONFIG_PENDING:
        case SERVO_CONFIG_MSG:
        case PID_CONFIG_PENDING:
        case PID_CONFIG_MSG:
        case SIM_CONFIG_PENDING:
        case SIM_CONFIG_MSG:
        case SIM_START_CMD:
        case SIM_STOP_CMD:
        case GROUND_TEST_START:
        case GROUND_TEST_STOP:
        case SERVO_TEST_PENDING:
        case SERVO_TEST_MSG:
        case ROLL_PROFILE_PENDING:
        case ROLL_PROFILE_MSG:
        case SERVO_REPLAY_MSG:
        case SERVO_REPLAY_STOP:
        case ROLL_CTRL_CONFIG_PENDING:
        case ROLL_CTRL_CONFIG_MSG:
        case FLIGHT_STABILIZATION_CONFIG_PENDING:
        case FLIGHT_STABILIZATION_CONFIG_MSG:
        case FLIGHT_STABILIZATION_POINT_PENDING:  // Drift-Cast aim point (#435) — OC→FC only,
        case FLIGHT_STABILIZATION_POINT_MSG:      // listed like the flight-stabilization-config pair
        case FIN_CONFIG_PENDING:
        case FIN_CONFIG_MSG:
        case FLIGHT_STABILIZATION_ENABLE:
        case FLIGHT_STABILIZATION_DISABLE:
        case FLIGHT_STABILIZATION_TELEM_MSG:
        case FIN_STATUS_MSG:
        case FLIGHT_STABILIZATION_ID_MSG:
        case CAMERA_CONFIG_PENDING:
        case CAMERA_CONFIG_MSG:
        case ORIENT_CONFIG_PENDING:
        case ORIENT_CONFIG_MSG:
        case IMU_RATE_CONFIG_PENDING:
        case IMU_RATE_CONFIG_MSG:
        case GNSS_LOG_CONFIG_PENDING:
        case GNSS_LOG_CONFIG_MSG:
        case ANTENNA_CONFIG_PENDING:
        case ANTENNA_CONFIG_MSG:
        case LORA_MSG:
        case SNAPSHOT_MSG:           // FC→OC over I2S during INFLIGHT
        case GET_FLIGHT_SNAPSHOT:    // FC→OC over I2C at boot recovery
        case MAG_CAL_STATUS_MSG:     // FC→OC over I2S — issue #96
        case SENSOR_CAL_STATUS_MSG:  // FC→OC over I2S — sensor-cal readback (#132)
        case ACC_CAL_APPLY_PENDING:  // #1629: the low-g hand calibration — OC→FC only,
        case ACC_CAL_APPLY_MSG:      // listed like the other cal pairs
        case ACC_CAL_READ:
        case ACC_FACE_PENDING:
        case ACC_CAL_STATUS_MSG:     // FC→OC over I2S — its readback and face windows
        case HG_CAL_APPLY_PENDING:   // the high-g's six-face alignment — OC→FC only
        case HG_CAL_APPLY_MSG:
        case SDR_ALIGN_STATUS_MSG:   // FC→OC over I2S — the gnss-sdr-dev board's IMU mounting, relayed to the app only
        case SDR_ALIGN_CMD_PENDING:  // the app's command to that board — OC→FC only
        case SDR_ALIGN_CMD_MSG:
        case OTA_STATUS_MSG:         // FC→OC over I2S — OTA relay status (#8 Phase 4)
        case FLIGHT_SETTINGS_MSG:    // FC→OC over I2S at flight-start — issue #165
        case FC_IDENTITY:            // FC→OC over I2C — FC firmware version (#8 Phase 4)
        case I2C_TX_RESYNC:          // FC→OC over I2C — slave TX desync recovery (#402)
        case FC_BOOT_STATUS_MSG:     // FC→OC over I2C during setup_fc — boot progress
        case CONFIG_REPORT_MSG:      // FC→OC over I2S — full config report (#915)
        case PYRO_ASCENT_REPORT_MSG: // FC→OC over I2S with each report — the ascent limits it holds
        case GNSS_SAT_MSG:           // FC→OC over I2S — per-satellite C/N0, logged; to the app behind 0xD3 at 1 Hz
        case GNSS_SAT_L5_MSG:        // FC→OC over I2S — a raw receiver's L5 band, the same; behind 0xD4
        case RAW_NAV_STATUS_MSG:     // FC→OC over I2S at 1 Hz on the ground — how GNSS feeds the raw-GNSS filter; behind 0xD5
        case GNSS_RTCM_MSG:          // FC→OC over I2S — the GNSS receiver's raw RTCM3 frames, log-only
        case RAW_GNSS_EKF_MSG:       // FC→OC over I2S at 10 Hz — the raw-GNSS shadow filter (#1600), log-only
        case PAD_CAL_STATUS_MSG:     // FC→OC over I2S at 1 Hz on the ground — pad calibration progress (#1600 phase 5)
        case GNSS_CHECK_MSG:         // FC→OC over I2S at 10 Hz — the receiver's fixes against the IMU (#1508), log-only
        case RAW_GNSS_ATT_MSG:       // FC→OC over I2S at 10 Hz — the raw-GNSS filter's attitude 1-sigma and IMU biases, log-only
        case IMU_TEMP_MSG:           // FC→OC over I2S at 1 Hz — the IMU's die temperature, log-only
        case GNSS_CLOCK_MSG:         // FC→OC over I2S at ~1 Hz — the GPS-to-MCU clock line, log-only
        case PAD_CONTEXT_MSG:        // FC→OC over I2S once after launch — what a replay needs from the pad, log-only
        case HEADING_FIT_MSG:        // FC→OC over I2S at ~1 Hz in flight — the heading from thrust, each fit, log-only
        case PYRO_ASCENT_TRACE_MSG:  // FC→OC over I2S at 10 Hz launch to apogee — the ascent channels' record, log-only
        case PYRO_ASCENT_SETTINGS_MSG: // FC→OC over I2S at launch — what the ascent channels fly with, log-only
        case FC_STATUS_MSG:          // FC→OC over I2S at 5 Hz — the FC's own camera truth (#1154 item 4)
            return true;
        default:
            return false;
    }
}

// Decode the FC's relayed OTA failure (TR_OTA_Receiver::Error) into a stable
// token for the app.  Every verify failure used to relay as one "fc_error",
// which threw away the only thing that distinguishes a dropped relay chunk
// (size_mismatch — bytes never all arrived) from a corrupted image
// (sha_mismatch — they arrived wrong) from a flash-side refusal (end_failed /
// set_boot_failed).  The FC logs the code over serial, but an assembled rocket
// is exactly the case where serial isn't reachable — so it has to come up the
// BLE link.  Tokens stay machine-stable and fc_-prefixed so they can't be
// confused with the OC's own OTA errors.
static const char* fcOtaErrToken(uint8_t e)
{
    switch ((TR_OTA_Receiver::Error)e)
    {
        case TR_OTA_Receiver::Error::AlreadyActive:    return "fc_already_active";
        case TR_OTA_Receiver::Error::SessionNotActive: return "fc_session_not_active";
        case TR_OTA_Receiver::Error::BeginFailed:      return "fc_begin_failed";
        case TR_OTA_Receiver::Error::BadOffset:        return "fc_bad_offset";
        case TR_OTA_Receiver::Error::SizeOverflow:     return "fc_size_overflow";
        case TR_OTA_Receiver::Error::WriteFailed:      return "fc_write_failed";
        case TR_OTA_Receiver::Error::SizeMismatch:     return "fc_size_mismatch";
        case TR_OTA_Receiver::Error::ShaMismatch:      return "fc_sha_mismatch";
        case TR_OTA_Receiver::Error::HashUnavailable:  return "fc_hash_unavailable";  // #1142
        case TR_OTA_Receiver::Error::EndFailed:        return "fc_end_failed";
        case TR_OTA_Receiver::Error::SetBootFailed:    return "fc_set_boot_failed";
        case TR_OTA_Receiver::Error::ImageIdentityMismatch:
                                                       return "fc_image_identity_mismatch";  // #1125
        case TR_OTA_Receiver::Error::BootAlreadyCommitted:
                                                       return "fc_boot_already_committed";  // #1142
        case TR_OTA_Receiver::Error::RelayRingOverflow:
                                                       return "fc_relay_ring_overflow";     // #1154
        // Ok-with-VERIFY_FAILED shouldn't happen; report it rather than imply a
        // specific cause, and keep the legacy token for anything unrecognised
        // (an FC newer than this OC could add a code we don't know yet).
        case TR_OTA_Receiver::Error::Ok:               return "fc_error";
    }
    return "fc_error";
}

static void processFrame(const uint8_t* frame, size_t frame_len,
                         uint8_t type, const uint8_t* payload, size_t payload_len)
{
    // Reject unknown message types (CRC false positives from I2S noise)
    if (!isKnownMessageType(type))
        return;

    // #1485: an IMU batch. Unpack it into ordinary ISM6HG256_MSG frames and
    // run each one through this function, so the dedup, the logger and the
    // latest-sample cache see exactly what a per-sample frame gave them: the
    // flight log and every .bin decoder keep one 0xA2 record per sample. The
    // batch frame itself never reaches the log. Depth is one: the frames it
    // makes are ISM6HG256_MSG.
    if (type == ISM6_BATCH_MSG)
    {
        const uint8_t count = (payload_len > 0) ? payload[0] : 0;
        if (count == 0 || count > ISM6_BATCH_MAX || payload_len != ism6BatchWireSize(count))
        {
            ism6_batch_bad++;
            return;
        }
        ism6_batches++;
        for (uint8_t i = 0; i < count; ++i)
        {
            uint8_t sample_frame[MAX_FRAME];
            size_t sample_len = 0;
            if (!TR_I2C_Interface::packMessage(ISM6HG256_MSG, payload + ism6BatchWireSize(i),
                                               sizeof(ISM6HG256Data), sample_frame,
                                               sizeof(sample_frame), sample_len))
            {
                ism6_batch_bad++;
                continue;
            }
            processFrame(sample_frame, sample_len, ISM6HG256_MSG,
                         sample_frame + 6, sizeof(ISM6HG256Data));
        }
        return;
    }

    // FC firmware-version push (#8 Phase 4): a version *string*, not timestamped
    // telemetry, so handle it before the time_us-based dedup below (which would
    // misread the string's first 4 bytes as a timestamp and drop it). Cache it;
    // if it changed, flag a re-publish to the app — an FC OTA never drops our
    // OC<->app BLE link, so the connect-time "fc_identity" won't refresh itself.
    if (type == FC_IDENTITY)
    {
        // #773 step 2: the payload is now "<version>\0<board rev>". An FC that
        // predates that sends only the version, and decodePayload leaves the
        // revision empty — which is exactly "unprovisioned", the honest answer.
        char incoming[sizeof(fc_fw_version)] = {0};
        char incoming_rev[sizeof(fc_board_rev)] = {0};
        board_identity::decodePayload(
            reinterpret_cast<const char*>(payload), payload_len,
            incoming, sizeof(incoming), incoming_rev, sizeof(incoming_rev));
        // Then the receiver it found, where the FC sends one (an older FC
        // sends none, which reads as none).
        char incoming_gnss[16] = {0};
        board_identity::decodeGnss(reinterpret_cast<const char*>(payload), payload_len,
                                   incoming_gnss, sizeof(incoming_gnss));
        const uint8_t gnss = gnssTypeFromName(incoming_gnss);
        // And whether its image has confirmed itself (an older FC: Unknown).
        const uint8_t ota = (uint8_t)board_identity::decodeOtaState(
            reinterpret_cast<const char*>(payload), payload_len);
        if (ota != fc_ota_state)
        {
            fc_ota_state = ota;
            fc_identity_dirty = true;
        }
        if (strncmp(incoming, fc_fw_version, sizeof(fc_fw_version)) != 0 ||
            strncmp(incoming_rev, fc_board_rev, sizeof(fc_board_rev)) != 0 ||
            gnss != fc_gnss_type)
        {
            const uint16_t imu_max_was = imuRateMaxNow();
            memcpy(fc_fw_version, incoming, sizeof(fc_fw_version));
            memcpy(fc_board_rev, incoming_rev, sizeof(fc_board_rev));
            fc_gnss_type = gnss;
            fc_identity_dirty = true;
            if (imuRateMaxNow() != imu_max_was)
            {
                ESP_LOGI("CFG", "FC GNSS receiver %s: IMU rates up to %u Hz",
                         gnss != GNSS_TYPE_NONE ? gnssTypeName(gnss) : "none", (unsigned)imuRateMaxNow());
                config_readback_dirty = true;
            }
        }
        return;
    }

    // The gnss-sdr-dev board's IMU mounting and calibration, as the FC relays
    // the board's own report: to the app on file-ops behind 0xD2, and kept out
    // of the flight log -- a bench readback, and the board's report itself is
    // logged already, among the board's frames (GNSS_RTCM_MSG).
    if (type == SDR_ALIGN_STATUS_MSG)
    {
        if (payload_len >= sizeof(SdrAlignStatusData))
            ble_app.sendSdrAlignStatus(payload, sizeof(SdrAlignStatusData));
        return;
    }

    // FC full config report (#915).  Handled here, BEFORE the log enqueue
    // below, so the periodic pre-flight readback stays out of the flight log.
    // That is not the flight's config record: logFlightConfigSnapshot() logs
    // one copy at the launch-logging edge, carrying the fin layout and the
    // flight-stabilization settings FlightSettingsData does not.  The type is therefore
    // in Data_Analysis's expected-length table for that one launch record.
    // Same early-return shape as FC_IDENTITY above.
    if (type == PYRO_ASCENT_REPORT_MSG)
    {
        // The ascent limits the FC holds, with each config report. Served as
        // the report's pyro block is ("config_pyro_lim"), re-sent to the app
        // when they move; compared with this OC's cache, logged when the two
        // part (the #1231 rule: the cache is not overwritten from here).
        if (payload_len < sizeof(PyroAscentReportData) ||
            payload[0] != PyroAscentReportData::VERSION)
        {
            static bool warned = false;
            if (!warned)
            {
                warned = true;
                ESP_LOGW("CFG", "Ascent limits report version %u (%u bytes) unsupported "
                                "(expect %u, %u bytes) — ignoring",
                         (unsigned)(payload_len > 0 ? payload[0] : 0), (unsigned)payload_len,
                         (unsigned)PyroAscentReportData::VERSION,
                         (unsigned)sizeof(PyroAscentReportData));
            }
            return;
        }
        PyroAscentReportData incoming;
        memcpy(&incoming, payload, sizeof(incoming));
        portENTER_CRITICAL(&fc_config_report_mux);
        const bool changed = !fc_pyro_limits_valid ||
                             memcmp(&fc_pyro_limits, &incoming.limits, sizeof(fc_pyro_limits)) != 0;
        fc_pyro_limits = incoming.limits;
        fc_pyro_limits_valid = true;
        portEXIT_CRITICAL(&fc_config_report_mux);
        if (changed) fc_config_report_dirty = true;

        static bool diverged = false;
        const bool differs = memcmp(&cfg_pyro_limits, &incoming.limits, sizeof(cfg_pyro_limits)) != 0;
        if (differs && (!diverged || changed))
        {
            const PyroAscentLimitsData& f = incoming.limits;
            const PyroAscentLimitsData& o = cfg_pyro_limits;
            ESP_LOGW("CFG", "FC ascent limits differ from OC cache — FC ever=[%u %u %u %u] "
                            "minh=[%.1f %.1f %.1f %.1f] minc=[%.1f %.1f %.1f %.1f] until=[%u/%u %u/%u %u/%u %u/%u] "
                            "OC ever=[%u %u %u %u] minh=[%.1f %.1f %.1f %.1f] minc=[%.1f %.1f %.1f %.1f] "
                            "until=[%u/%u %u/%u %u/%u %u/%u]; the app is shown the FC's",
                     (unsigned)f.max_tilt_ever_deg[0], (unsigned)f.max_tilt_ever_deg[1],
                     (unsigned)f.max_tilt_ever_deg[2], (unsigned)f.max_tilt_ever_deg[3],
                     (double)f.min_height_m[0], (double)f.min_height_m[1],
                     (double)f.min_height_m[2], (double)f.min_height_m[3],
                     (double)f.min_climb_mps[0], (double)f.min_climb_mps[1],
                     (double)f.min_climb_mps[2], (double)f.min_climb_mps[3],
                     (unsigned)f.until_tilt_deg[0], (unsigned)f.until_max_ms[0],
                     (unsigned)f.until_tilt_deg[1], (unsigned)f.until_max_ms[1],
                     (unsigned)f.until_tilt_deg[2], (unsigned)f.until_max_ms[2],
                     (unsigned)f.until_tilt_deg[3], (unsigned)f.until_max_ms[3],
                     (unsigned)o.max_tilt_ever_deg[0], (unsigned)o.max_tilt_ever_deg[1],
                     (unsigned)o.max_tilt_ever_deg[2], (unsigned)o.max_tilt_ever_deg[3],
                     (double)o.min_height_m[0], (double)o.min_height_m[1],
                     (double)o.min_height_m[2], (double)o.min_height_m[3],
                     (double)o.min_climb_mps[0], (double)o.min_climb_mps[1],
                     (double)o.min_climb_mps[2], (double)o.min_climb_mps[3],
                     (unsigned)o.until_tilt_deg[0], (unsigned)o.until_max_ms[0],
                     (unsigned)o.until_tilt_deg[1], (unsigned)o.until_max_ms[1],
                     (unsigned)o.until_tilt_deg[2], (unsigned)o.until_max_ms[2],
                     (unsigned)o.until_tilt_deg[3], (unsigned)o.until_max_ms[3]);
        }
        else if (!differs && diverged)
        {
            ESP_LOGI("CFG", "FC ascent limits match OC cache again");
        }
        diverged = differs;
        return;
    }

    if (type == CONFIG_REPORT_MSG)
    {
        // Version byte first, then the length that version implies.  v1
        // (#915, 169 bytes) is a byte-exact prefix of v2 (#1231, 193 bytes:
        // + the live deployment configuration), which is a prefix of v3
        // (#1472, 194 bytes: + the camera type), which is a prefix of v4
        // (201 bytes: + the GNSS antenna offset), which is a prefix of v5
        // (209 bytes: + the flight stabilization tilt limits), which is a prefix of v6
        // (213 bytes: + the ascent tilt lockouts; 214 since #1708: + roll
        // control and the gain schedule, then 222: + the rate and tilt terms,
        // both still version 6 and told apart by the length, see
        // ConfigReportData::VERSION), so an older sender is
        // still accepted — with nothing to serve for the blocks it lacks — rather
        // than refused.  The FC image is relayed through the OC, so an OC
        // updated ahead of its FC is the normal OTA order; refusing an older
        // report would put every #915 group back on the app's can't-verify
        // list for that whole window.
        constexpr size_t kV1Bytes   = offsetof(ConfigReportData, pyro);
        constexpr size_t kV2Bytes   = offsetof(ConfigReportData, camera_type);
        constexpr size_t kV3Bytes   = offsetof(ConfigReportData, antenna);
        constexpr size_t kV4Bytes   = offsetof(ConfigReportData, flight_stabilization_tilt);
        constexpr size_t kV5Bytes   = offsetof(ConfigReportData, pyro_ascent);
        constexpr size_t kV6Bytes   = offsetof(ConfigReportData, roll_ctrl);   // v6 before its roll_ctrl tail
        constexpr size_t kV6RollBytes = offsetof(ConfigReportData, rate_tilt); // v6 before its rate_tilt tail
        constexpr size_t kVersionAt = offsetof(ConfigReportData, version);
        const uint8_t ver = (payload_len > kVersionAt) ? payload[kVersionAt] : 0xFF;
        ConfigReportData incoming = {};
        bool has_pyro = false;
        bool has_camera = false;
        bool has_antenna = false;
        bool has_flight_stabilization_tilt = false;
        bool has_pyro_ascent = false;
        bool has_roll_ctrl = false;
        bool has_rate_tilt = false;
        if (ver == ConfigReportData::VERSION && payload_len >= kV6Bytes)
        {
            // #1708: roll_ctrl when the frame is long enough for it; a 213-byte
            // v6 sender's stays zeroed, and is never served. The same for
            // rate_tilt behind it.
            has_roll_ctrl = payload_len >= kV6RollBytes;
            has_rate_tilt = payload_len >= sizeof(ConfigReportData);
            memcpy(&incoming, payload, has_rate_tilt ? sizeof(incoming)
                                     : has_roll_ctrl ? kV6RollBytes : kV6Bytes);
            has_pyro = true;
            has_camera = true;
            has_antenna = true;
            has_flight_stabilization_tilt = true;
            has_pyro_ascent = true;
        }
        else if (ver == 5U && payload_len >= kV5Bytes)
        {
            memcpy(&incoming, payload, kV5Bytes);   // pyro_ascent stays zeroed, and is never served
            has_pyro = true;
            has_camera = true;
            has_antenna = true;
            has_flight_stabilization_tilt = true;
        }
        else if (ver == 4U && payload_len >= kV4Bytes)
        {
            memcpy(&incoming, payload, kV4Bytes);   // flight_stabilization_tilt stays zeroed, and is never served
            has_pyro = true;
            has_camera = true;
            has_antenna = true;
        }
        else if (ver == 3U && payload_len >= kV3Bytes)
        {
            memcpy(&incoming, payload, kV3Bytes);   // antenna stays zeroed, and is never served
            has_pyro = true;
            has_camera = true;
        }
        else if (ver == 2U && payload_len >= kV2Bytes)
        {
            memcpy(&incoming, payload, kV2Bytes);   // camera_type stays zeroed, and is never served
            has_pyro = true;
        }
        else if (ver == 1U && payload_len >= kV1Bytes)
        {
            memcpy(&incoming, payload, kV1Bytes);   // pyro stays zeroed, and is never served
        }
        else
        {
            // An FC newer than this OC, or a short frame.  Refuse rather than
            // reinterpret: every field after a layout change would be
            // silently misparsed, and the app would show it as verified.
            static uint8_t warned_version = 0xFF;
            if (warned_version != ver)
            {
                warned_version = ver;
                ESP_LOGW("CFG", "Config report version %u (%u bytes) unsupported "
                                "(expect %u, %u bytes) — ignoring",
                         (unsigned)ver, (unsigned)payload_len,
                         (unsigned)ConfigReportData::VERSION,
                         (unsigned)sizeof(ConfigReportData));
            }
            return;
        }
        // time_us changes on every push, so compare everything EXCEPT it —
        // otherwise the 5 s repeat would re-publish to the app forever.
        const bool changed =
            !fc_config_report_valid ||
            memcmp((const uint8_t*)&incoming + sizeof(incoming.time_us),
                   (const uint8_t*)&fc_config_report + sizeof(incoming.time_us),
                   sizeof(incoming) - sizeof(incoming.time_us)) != 0;
#if TR_OC_ANTENNA_OFFSET
        const AntennaReadback ant_was = antennaReadback();
#endif
        // #1708: "sen" and "gs" as the readback served them before this report.
        const RollReadback servo_was = rollReadback(ROLL_SET_SERVO);
        const RollReadback gs_was    = rollReadback(ROLL_SET_GAIN_SCHED);
        portENTER_CRITICAL(&fc_config_report_mux);   // #1149 item 3
        fc_config_report = incoming;
        fc_config_report_valid = true;
        fc_config_report_has_pyro = has_pyro;
        fc_config_report_has_camera = has_camera;
        fc_config_report_has_antenna = has_antenna;
        fc_config_report_has_flight_stabilization_tilt = has_flight_stabilization_tilt;
        fc_config_report_has_pyro_ascent = has_pyro_ascent;
        fc_config_report_has_roll_ctrl = has_roll_ctrl;
        fc_config_report_has_rate_tilt = has_rate_tilt;
        portEXIT_CRITICAL(&fc_config_report_mux);
        if (changed) fc_config_report_dirty = true;

        // #1708: roll control and the gain schedule. The report settles a
        // command the OC staged (confirmed when it carries the value, given up
        // on once the command has left the OC and the FC still reports
        // otherwise: it refused it, or never got it), then the FC's copy is
        // compared with the cache, logged when they part and once when they
        // meet again; the cache is not overwritten from here. "sen" and "gs"
        // ride the "config" frame, which a report change does not re-send on
        // its own, so the whole readback goes again when what either says
        // moves (the antenna's path, below).
        if (has_roll_ctrl)
        {
            const uint8_t gave_up = settleStagedRoll(incoming.roll_ctrl);
            static bool roll_diverged[ROLL_SET_COUNT] = {false, false};
            for (uint8_t id = 0; id < ROLL_SET_COUNT; id++)
            {
                const RollReadbackPolicy::Stage& st = roll_stage[id];
                const bool fc_on = RollReadbackPolicy::reportedOn(incoming.roll_ctrl, st.bit);
                const bool cache = (id == ROLL_SET_SERVO) ? cfg_servo_enabled : cfg_gain_sched;
                if (gave_up & (1U << id))
                {
                    ESP_LOGW("CFG", "FC reports %s %s, not the %s the OC last staged: it refused it, "
                                    "never got it, or a later command undid it",
                             st.name, fc_on ? "ON" : "OFF", fc_on ? "OFF" : "ON");
                }
                const bool differs = fc_on != cache;
                if (differs && (!roll_diverged[id] || changed))
                {
                    ESP_LOGW("CFG", "FC %s differs from OC cache — FC=%s OC=%s; the app is shown the %s",
                             st.name, fc_on ? "ON" : "OFF", cache ? "ON" : "OFF",
                             rollReadback((RollSettingId)id).from_fc ? "FC's" : "OC's");
                }
                else if (!differs && roll_diverged[id])
                {
                    ESP_LOGI("CFG", "FC %s matches OC cache again", st.name);
                }
                roll_diverged[id] = differs;
            }
        }
        {
            const RollReadback servo_now = rollReadback(ROLL_SET_SERVO);
            const RollReadback gs_now    = rollReadback(ROLL_SET_GAIN_SCHED);
            if (servo_now.on != servo_was.on || servo_now.from_fc != servo_was.from_fc ||
                gs_now.on != gs_was.on || gs_now.from_fc != gs_was.from_fc)
                config_readback_dirty = true;
        }

        // #1231: the one place both copies of the deployment configuration
        // are in hand.  Compared on EVERY report, logged when a divergence
        // appears (or the FC's side moves while one stands) and once when it
        // closes — so a cmd-34 write the FC never received shows up on the
        // next 5 s repeat, not only when the FC's copy changes.  The cache
        // is deliberately NOT overwritten from here: it is what the phone
        // last pushed (and what the rail-off readback serves, #1131), the
        // report is what the FC holds, and the app is told the second —
        // with its source — so the operator sees it.
        if (has_pyro)
        {
            static bool diverged = false;
            const PyroConfigData cache = pyroCacheAsData();
            // The tilt lockouts count only where both sides have them: a v5
            // FC has none, and refuses every ascent channel anyway.
            const PyroAscentConfigData asc_cache = pyroAscentCacheAsData();
            const bool differs = memcmp(&cache, &incoming.pyro, sizeof(cache)) != 0 ||
                                 (has_pyro_ascent &&
                                  memcmp(&asc_cache, &incoming.pyro_ascent, sizeof(asc_cache)) != 0);
            if (differs && (!diverged || changed))
            {
                char fc_s[64], oc_s[64];
                formatPyroCfg(fc_s, sizeof(fc_s), incoming.pyro);
                formatPyroCfg(oc_s, sizeof(oc_s), cache);
                ESP_LOGW("CFG", "FC deployment config differs from OC cache — "
                                "FC(%s)=[%s] tilt=[%u %u %u %u] OC=[%s] tilt=[%u %u %u %u]; "
                                "the app is shown the FC's",
                         (incoming.flags & (1U << ConfigReportData::F_PYRO_FROM_NVS)) ? "nvs" : "dflt",
                         fc_s,
                         (unsigned)incoming.pyro_ascent.max_tilt_deg[0], (unsigned)incoming.pyro_ascent.max_tilt_deg[1],
                         (unsigned)incoming.pyro_ascent.max_tilt_deg[2], (unsigned)incoming.pyro_ascent.max_tilt_deg[3],
                         oc_s,
                         (unsigned)asc_cache.max_tilt_deg[0], (unsigned)asc_cache.max_tilt_deg[1],
                         (unsigned)asc_cache.max_tilt_deg[2], (unsigned)asc_cache.max_tilt_deg[3]);
            }
            else if (!differs && diverged)
            {
                ESP_LOGI("CFG", "FC deployment config matches OC cache again");
            }
            diverged = differs;
        }

        // #1472: the same comparison for the camera type, and the same rule —
        // the cache is not overwritten from here.  This is the line that
        // would have named the 2026-09-22 bench state (FC GoPro, OC RunCam)
        // on the first report instead of leaving it to be spotted across two
        // boot logs.
        if (has_camera)
        {
            static bool cam_diverged = false;
            const uint8_t cache_type = cfg_camera_type;
            const bool differs = incoming.camera_type != cache_type;
            if (differs && (!cam_diverged || changed))
            {
                ESP_LOGW("CFG", "FC camera type differs from OC cache — "
                                "FC(%s)=%s OC=%s; the app is shown the FC's",
                         (incoming.flags & (1U << ConfigReportData::F_CAMERA_FROM_NVS)) ? "nvs" : "dflt",
                         cameraTypeName(incoming.camera_type), cameraTypeName(cache_type));
            }
            else if (!differs && cam_diverged)
            {
                ESP_LOGI("CFG", "FC camera type matches OC cache again");
            }
            cam_diverged = differs;
        }

#if TR_OC_ANTENNA_OFFSET
        // The GNSS antenna offset. First the report settles an antenna
        // command the OC staged (ant_unconfirmed): confirmed when it carries
        // the value, given up on once the command has left the queue and the
        // FC still reports something else (it refused it, or never got it).
        // Then the same comparison as above, and the same rule — the cache is
        // not overwritten from here.  Then a self-heal like the orientation's
        // (the status query's, F_ORIENT_FROM_NVS): an FC that reports no
        // record of its own has never been told (a fresh board, or its NVS
        // erased), so a measured offset the OC still holds is sent again —
        // once per FC boot (ant_heal_sent), and never INFLIGHT.  An FC with a
        // record keeps it, whatever the cache says.
        if (has_antenna)
        {
            AntennaOffsetConfigData staged = {};
            if (settleStagedAntenna(incoming.antenna, &staged))
            {
                ESP_LOGW("CFG", "FC did not take the GNSS antenna offset the OC sent (%u/%d/%d/%d): it reports "
                                "%u/%d/%d/%d (known/x/y/z mm)",
                         (unsigned)staged.known, (int)staged.x_mm, (int)staged.y_mm, (int)staged.z_mm,
                         (unsigned)incoming.antenna.known, (int)incoming.antenna.x_mm,
                         (int)incoming.antenna.y_mm, (int)incoming.antenna.z_mm);
            }

            static bool ant_diverged = false;
            const AntennaOffsetConfigData cache = antennaCache();
            const bool fc_remembers = (incoming.flags & (1U << ConfigReportData::F_ANTENNA_FROM_NVS)) != 0U;
            const bool differs = memcmp(&incoming.antenna, &cache, sizeof(cache)) != 0;
            if (differs && (!ant_diverged || changed))
            {
                ESP_LOGW("CFG", "FC GNSS antenna offset differs from OC cache — FC(%s)=%u/%d/%d/%d "
                                "OC=%u/%d/%d/%d (known/x/y/z mm); the app is shown the %s",
                         fc_remembers ? "nvs" : "dflt", (unsigned)incoming.antenna.known,
                         (int)incoming.antenna.x_mm, (int)incoming.antenna.y_mm, (int)incoming.antenna.z_mm,
                         (unsigned)cache.known, (int)cache.x_mm, (int)cache.y_mm, (int)cache.z_mm,
                         antennaReadback().from_fc ? "FC's" : "OC's");
            }
            else if (!differs && ant_diverged)
            {
                ESP_LOGI("CFG", "FC GNSS antenna offset matches OC cache again");
            }
            ant_diverged = differs;

            if (!fc_remembers && !ant_heal_sent && latest_rocket_state != INFLIGHT)
            {
                // Read again, not the copy compared above: the log lines can
                // block on the console's lock, and a cmd 81 loop_oc handled
                // meanwhile would be replaced in the queue by that older copy
                // (the queue keeps the payload staged last).
                const AntennaOffsetConfigData heal = antennaCache();
                if (heal.known == 1U)
                {
                    ant_heal_sent = true;
                    stageAntennaConfig(heal);
                    ESP_LOGI("CFG", "FC has no GNSS antenna offset of its own: re-staged the OC's (board X %d, "
                                    "Y %d, Z %d mm)",
                             (int)heal.x_mm, (int)heal.y_mm, (int)heal.z_mm);
                }
            }
        }

        // The antenna rides the "config" frame, which a report change does
        // not re-send on its own: the whole readback goes again when what it
        // says moves (the IMU limit's path), so the app hears an offset the
        // FC applied, or one it never did, without a reconnect. Compared
        // after the settle and the heal, which move it too.
        const AntennaReadback ant_now = antennaReadback();
        if (ant_now.from_fc != ant_was.from_fc || memcmp(&ant_now.cfg, &ant_was.cfg, sizeof(ant_now.cfg)) != 0)
            config_readback_dirty = true;
#endif
        return;
    }

    // ── Duplicate, replay & stale frame detection for I2S DMA ──
    // Within a boot session, each FC-side time_us (= micros() on the FC) is
    // strictly monotonically increasing for a given sensor type. So for each
    // type, any incoming frame whose time_us is <= the last-seen value for
    // that type is either an exact duplicate (== prev) or an older replay
    // (< prev). Both cases are safe to drop. This catches I2S DMA buffer
    // replays observed at boot — issue #69 documented ~170 replayed frames
    // covering the first ~70 ms of every flight log (first 65 IMU frames
    // byte-identical to frames 70-134). The cross-type 5-second stale filter
    // remains as a second line of defence against large cross-session leaks.
    if (payload_len >= 4)
    {
        static uint32_t prev_time_ism6 = 0, prev_time_bmp = 0,
                         prev_time_mmc = 0, prev_time_iis2mdc = 0,
                         prev_time_gnss = 0,
                         prev_time_ns = 0, prev_time_pwr = 0,
                         prev_time_guid = 0;
        // dma_cb_count snapshot taken when each prev_time_* was last updated.
        // Used to diagnose issue #74: when a duplicate frame arrives, compare
        // its current dma_cb_count to the prev_cb value to tell whether the
        // duplicate came from the same DMA delivery or a different one.
        static uint32_t prev_cb_ism6 = 0, prev_cb_bmp = 0,
                         prev_cb_mmc = 0, prev_cb_iis2mdc = 0,
                         prev_cb_gnss = 0,
                         prev_cb_ns = 0, prev_cb_pwr = 0,
                         prev_cb_guid = 0;
        static uint32_t max_time_us = 0;  // Monotonic high-water mark across all types
        uint32_t time_us;
        memcpy(&time_us, payload, sizeof(time_us));
        uint32_t* prev = nullptr;
        uint32_t* prev_cb = nullptr;
        switch (type) {
            case ISM6HG256_MSG:       prev = &prev_time_ism6; prev_cb = &prev_cb_ism6; break;
            case BMP585_MSG:          prev = &prev_time_bmp;  prev_cb = &prev_cb_bmp;  break;
            case MMC5983MA_MSG:       prev = &prev_time_mmc;  prev_cb = &prev_cb_mmc;  break;
            case IIS2MDC_MSG:         prev = &prev_time_iis2mdc; prev_cb = &prev_cb_iis2mdc; break;
            case GNSS_MSG:            prev = &prev_time_gnss; prev_cb = &prev_cb_gnss; break;
            case NON_SENSOR_MSG:      prev = &prev_time_ns;   prev_cb = &prev_cb_ns;   break;
            case POWER_MSG:           prev = &prev_time_pwr;  prev_cb = &prev_cb_pwr;  break;
            case FLIGHT_STABILIZATION_TELEM_MSG:  prev = &prev_time_guid; prev_cb = &prev_cb_guid; break;
            default: break;
        }
        if (prev != nullptr)
        {
            // FC-reboot detection (#16, hardened in #468). The FC's time_us
            // restarts near 0 on every reboot — including the one right after a
            // successful OTA. All the prev_time_*/max_time_us state here is from
            // the prior session, so every post-reboot frame looks non-monotonic
            // (dropped below) AND stale (dropped by the 5 s filter) until ts
            // climbs back past the old high-water mark — tens of seconds of lost
            // telemetry, so the app shows stale FC data right after an update. A
            // timestamp far behind the global high-water mark can only mean a
            // new session... OR a replayed stale TX descriptor (#468): an FC
            // sender underrun re-transmits 10+ s-old frames once per DMA ring
            // revolution, interleaved with fresh traffic. DedupRebootPolicy
            // tells them apart: only a backstep that PERSISTS (no fresh frame
            // for 100 ms) is a reboot; a lone stale frame between fresh ones is
            // dropped as a replay without touching the baselines. A uint32 µs
            // wrap (71.6 min after the FC boots) resets them at once (#1719).
            static constexpr uint32_t REBOOT_BACKSTEP_US = 10'000'000;  // 10 s
            static DedupRebootPolicy reboot_policy;  // 100 ms > 2 TX ring revolutions
            const bool far_backstep =
                (time_us != 0 && max_time_us > REBOOT_BACKSTEP_US &&
                 time_us < (max_time_us - REBOOT_BACKSTEP_US));
            const bool wrapped =
                DedupRebootPolicy::isWrap(time_us, max_time_us, REBOOT_BACKSTEP_US);
            switch (reboot_policy.onFrame(far_backstep, wrapped, millis()))
            {
                case DedupRebootPolicy::Action::RESET_BASELINE:
                    ESP_LOGW("DEDUP", "FC %s (ts=%lu << max=%lu); resetting baseline",
                             wrapped ? "clock wrapped at 2^32 us (#1719)"
                                     : "reboot confirmed (sustained backstep)",
                             (unsigned long)time_us, (unsigned long)max_time_us);
                    prev_time_ism6 = prev_time_bmp = prev_time_mmc = prev_time_iis2mdc =
                        prev_time_gnss = prev_time_ns = prev_time_pwr = prev_time_guid = 0;
                    max_time_us = 0;
                    // *prev now reads 0, so this frame passes the checks below as the
                    // first of the new session and re-seeds the baseline.
                    break;
                case DedupRebootPolicy::Action::DROP_REPLAY:
                    dedup_replay_drops++;
                    return;
                case DedupRebootPolicy::Action::PROCEED:
                    break;
            }

            // Non-monotonic or exact-duplicate frame for this type — drop.
            // time_us == 0 is excluded so the very first frame of each type
            // (which finds *prev == 0) still passes.
            if (time_us != 0 && time_us <= *prev)
            {
                const uint32_t cur_cb = dma_cb_count;
                const bool is_eq = (time_us == *prev);
                if (is_eq) dedup_drops_eq++;
                else       dedup_drops_lt++;

                // Log the first N drops of this boot with prev/cur cb values
                // so we can tell whether the duplicate came from the same DMA
                // callback (cur_cb == prev_cb) or a later one. Rate-limited
                // to avoid flooding the console during a stall-triggered burst.
                static uint32_t logged_count = 0;
                if (logged_count < 50)
                {
                    ESP_LOGW("DEDUP", "drop type=%u %s prev_ts=%lu cur_ts=%lu prev_cb=%lu cur_cb=%lu (dcb=%lu)",
                             (unsigned)type,
                             is_eq ? "==" : "<",
                             (unsigned long)*prev,
                             (unsigned long)time_us,
                             (unsigned long)*prev_cb,
                             (unsigned long)cur_cb,
                             (unsigned long)(cur_cb - *prev_cb));
                    logged_count++;
                }
                return;
            }

            // Cross-type stale filter: ts more than 5 s behind the global
            // high-water mark is almost certainly from a prior session.
            // Avoids false positives on minor jitter between sensor streams.
            static constexpr uint32_t STALE_THRESHOLD_US = 5'000'000;
            if (time_us != 0 && max_time_us > STALE_THRESHOLD_US &&
                time_us < (max_time_us - STALE_THRESHOLD_US))
            {
                stale_drops++;
                return;
            }

            *prev = time_us;
            *prev_cb = dma_cb_count;
            if (time_us > max_time_us)
                max_time_us = time_us;
        }
    }

    (void)logger.enqueueFrame(frame, frame_len); // exact bytes as received

    if (type == OUT_STATUS_QUERY)
    {
        msg_count_query++;
        if (payload_len >= sizeof(OutStatusQueryData))
        {
            // #569: commit the new generation atomically w.r.t. loop_oc's
            // snapshot readers (see last_query_cfg_mux).
            portENTER_CRITICAL(&last_query_cfg_mux);
            memcpy(&last_query_cfg, payload, sizeof(OutStatusQueryData));
            portEXIT_CRITICAL(&last_query_cfg_mux);
            sensor_converter.configureISM6HG256FullScale(
                decodeISM6LowGFS(last_query_cfg.ism6_low_g_fs_g),
                decodeISM6HighGFS(last_query_cfg.ism6_high_g_fs_g),
                decodeISM6GyroFS(last_query_cfg.ism6_gyro_fs_dps));
            sensor_converter.configureISM6HG256RotationZ(
                (float)last_query_cfg.ism6_rot_z_cdeg / 100.0f);
            sensor_converter.configureMMC5983MARotationZ(
                (float)last_query_cfg.mmc_rot_z_cdeg / 100.0f);
            // The IIS2MDC's own rotation rides v4+ (#204); this was never
            // applied here, so the OC converted the mag stream at 0 deg.
            if (last_query_cfg.format_version >= 4)
            {
                sensor_converter.configureIIS2MDCRotationZ(
                    (float)last_query_cfg.iis2mdc_rot_z_cdeg / 100.0f);
            }
            // #1312: scale the IIS2MDC-named stream as the chip the FC says
            // it drives (format v6+); an older FC is a big-board IIS2MDC.
            sensor_converter.configureMagType(
                last_query_cfg.format_version >= 6 ? last_query_cfg.mag_type
                                                   : MAG_TYPE_IIS2MDC);
            // Apply high-g bias from FlightComputer calibration (format v2+)
            if (last_query_cfg.format_version >= 2)
            {
                sensor_converter.setHighGBias(
                    (float)last_query_cfg.hg_bias_x_cmss / 100.0f,
                    (float)last_query_cfg.hg_bias_y_cmss / 100.0f,
                    (float)last_query_cfg.hg_bias_z_cmss / 100.0f);
            }
            // Apply board→rocket mounting orientation (format v3+) so the
            // OC's conversions match the FC's.  The quaternion is the
            // authoritative rotation; code/mode are descriptive.
            if (last_query_cfg.format_version >= 3)
            {
                float q[4];
                for (int i = 0; i < 4; i++)
                {
                    q[i] = (float)last_query_cfg.b2r_q[i] / ORIENT_QUAT_WIRE_SCALE;
                }
                float R[9];
                orientQuatToMatrix(q, R);
                sensor_converter.configureBoardToRocket(R);

                // Surface changes to the app (pre-arm orientation display,
                // and the six-face calibration's live line): the code, the
                // mode, or the rotation, which AUTO-exact re-derives under
                // the same code.
                if (ImuOrientMessage::changed(imu_orient_pub, last_query_cfg.b2r_code,
                                              last_query_cfg.b2r_mode, last_query_cfg.b2r_q))
                {
                    imu_orient_dirty = true;
                }

                // Self-heal a stored MANUAL setting: if the FC reports a
                // different mapping (e.g. it rebooted and fell back to
                // auto), re-stage the config.  Idempotent — once applied
                // the query reflects MANUAL+code and this goes quiet.
                // Never during flight (the FC refuses mid-flight anyway).
                //
                // #915: skipped entirely once the FC carries its own NVS
                // record.  This heal existed because the FC was the one
                // config group that could not remember its own setting; a
                // firmware that does remember must not have that memory
                // overwritten from here every time it comes up.  The gate is
                // the FC's own provenance bit, not a version number, so an
                // FC that has genuinely never been told still gets healed.
                bool heal_valid = false;
                const ConfigReportData heal_snap =
                    snapshotConfigReport(&heal_valid);   // #1149 item 3
                const bool fc_remembers_orient =
                    heal_valid &&
                    (heal_snap.flags &
                     (1U << ConfigReportData::F_ORIENT_FROM_NVS)) != 0U;
                if (!fc_remembers_orient &&
                    cfg_imu_orient != IMU_ORIENT_AUTO &&
                    latest_rocket_state != INFLIGHT &&
                    (last_query_cfg.b2r_mode != ORIENT_MODE_MANUAL ||
                     last_query_cfg.b2r_code != cfg_imu_orient))
                {
                    static uint32_t last_restage_ms = 0;
                    const uint32_t now = millis();
                    if ((now - last_restage_ms) > 5000U && pending_out_command == 0U)
                    {
                        last_restage_ms = now;
                        stageImuOrientConfig();
                        ESP_LOGI("CFG", "Re-staged MANUAL IMU orientation %u to FC",
                                 (unsigned)cfg_imu_orient);
                    }
                }
            }
            // Flight-stabilization-target echo (#435, format v5+): surface changes to the
            // app.  seq alone would suffice for cmd-28 results (it bumps on
            // every processed upload); status/rc are compared too as belt-and-
            // braces against a missed frame.
            if (last_query_cfg.format_version >= 5)
            {
                if (last_query_cfg.tgt_seq     != guid_tgt_pub_seq ||
                    last_query_cfg.tgt_status  != guid_tgt_pub_status ||
                    last_query_cfg.tgt_last_rc != guid_tgt_pub_rc)
                {
                    guid_target_dirty = true;
                }
            }
        }
        queueOutStatusResponse(true);
    }
    else if (type == ISM6HG256_MSG)
    {
        msg_count_ism6++;
        if (payload_len >= sizeof(ISM6HG256Data))
        {
            portENTER_CRITICAL(&latest_sample_mux);   // #1155 item 12
            memcpy(&latest_ism6_raw, payload, sizeof(ISM6HG256Data));
            portEXIT_CRITICAL(&latest_sample_mux);
            latest_ism6_valid = true;
        }
    }
    else if (type == BMP585_MSG)
    {
        msg_count_bmp++;
        if (payload_len >= sizeof(BMP585Data))
        {
            memcpy(&latest_bmp_raw, payload, sizeof(BMP585Data));
            latest_bmp_valid = true;
            updateDerivedAltitudeFromBMP();
        }
    }
    else if (type == MMC5983MA_MSG)
    {
        msg_count_mmc++;
        if (payload_len >= sizeof(MMC5983MAData))
        {
            memcpy(&latest_mmc_raw, payload, sizeof(MMC5983MAData));
            sensor_converter.convertMMC5983MAData(latest_mmc_raw, latest_mmc_si);
            latest_mmc_valid = true;
        }
    }
    else if (type == IIS2MDC_MSG)
    {
        msg_count_iis2mdc++;
        if (payload_len >= sizeof(IIS2MDCData))
        {
            memcpy(&latest_iis2mdc_raw, payload, sizeof(IIS2MDCData));
            sensor_converter.convertIIS2MDCData(latest_iis2mdc_raw, latest_iis2mdc_si);
            latest_iis2mdc_valid = true;
        }
    }
    else if (type == MAG_CAL_STATUS_MSG)
    {
        // Issue #96: FC→OC mag cal status frame.  Forward verbatim to BLE
        // on the file-ops characteristic with a 0xCA discriminator added
        // by sendMagCalStatus().  Only meaningful on a direct rocket BLE
        // connection — base-station relay drops these (the BS doesn't
        // process I2S frames from a remote rocket) and the cal flow runs
        // only on the connected rocket anyway.
        if (payload_len >= sizeof(MagCalStatusData))
        {
            ble_app.sendMagCalStatus(payload, sizeof(MagCalStatusData));
        }
    }
    else if (type == SENSOR_CAL_STATUS_MSG)
    {
        // Issue #132: FC→OC sensor cal readback.  Forward to BLE on file-ops
        // with a 0xCB discriminator (sibling of mag cal's 0xCA).
        if (payload_len >= sizeof(SensorCalStatusData))
        {
            ble_app.sendSensorCalStatus(payload, sizeof(SensorCalStatusData));
        }
    }
    else if (type == ACC_CAL_STATUS_MSG)
    {
        // #1629: the low-g hand calibration's readback and face windows,
        // forwarded to BLE on file-ops behind 0xD1 -- with the high-g's part
        // after it when the FC sends one (AccelCalStatusFrame): all of it, so
        // the app can tell an FC without the high-g from one with it.
        if (payload_len >= sizeof(AccelCalStatusData))
        {
            const size_t n = payload_len < sizeof(AccelCalStatusFrame) ? payload_len : sizeof(AccelCalStatusFrame);
            ble_app.sendAccelCalStatus(payload, n);
        }
    }
    else if (type == PAD_CAL_STATUS_MSG)
    {
        // #1600 phase 5: the pad calibration's progress, once a second on the
        // ground.  Logged like every frame, and forwarded to the app on
        // file-ops behind 0xD0.
        if (payload_len >= sizeof(PadCalStatusData))
        {
            ble_app.sendPadCalStatus(payload, sizeof(PadCalStatusData));
        }
    }
    else if (type == RAW_NAV_STATUS_MSG)
    {
        // How GNSS feeds the raw-GNSS filter's state, once a second on the
        // ground: logged like every frame, and forwarded to the app's GNSS
        // page on file-ops behind 0xD5 (RAW_NAV_APP_MARKER).
        if (payload_len >= sizeof(RawNavStatusData))
        {
            ble_app.sendRawNavStatus(payload, sizeof(RawNavStatusData));
        }
    }
    else if (type == GNSS_SAT_MSG || type == GNSS_SAT_L5_MSG)
    {
        // The per-satellite record: logged like every frame, and forwarded
        // to the app's GNSS page on file-ops behind 0xD3 (a raw receiver's
        // L5 band behind 0xD4), each at most once a second (a u-blox sends
        // one each epoch, in flight too; a raw receiver's flight computer
        // one a second on the ground).
        // Only the entries with a signal, as many as one notification holds
        // (185-byte MTU: 28; a good sky tracks 20-27).
        const bool l5 = (type == GNSS_SAT_L5_MSG);
        static uint32_t gnss_sat_app_ms[2] = {0, 0};
        static bool gnss_sat_app_sent[2] = {false, false};
        const uint32_t now_ms = millis();
        if (!gnss_sat_app_sent[l5] || now_ms - gnss_sat_app_ms[l5] >= GNSS_SAT_APP_PERIOD_MS)
        {
            uint8_t rec[GNSS_SAT_HEADER_BYTES + GNSS_SAT_MAX_BLOCKS * sizeof(GNSSSatBlock)];
            size_t cap = ble_app.getMaxChunkDataSize();
            cap = (cap > 1) ? cap - 1 : 0;   // the marker
            if (cap > sizeof(rec)) cap = sizeof(rec);
            const size_t n = gnssSatForApp(payload, payload_len, rec, cap);
            if (n > 0 && ble_app.sendGnssSatReport(rec, n, l5 ? GNSS_SAT_L5_APP_MARKER : GNSS_SAT_APP_MARKER))
            {
                gnss_sat_app_ms[l5] = now_ms;
                gnss_sat_app_sent[l5] = true;
            }
        }
    }
    else if (type == FC_STATUS_MSG)
    {
        // #1154 item 4: adopt the FC's camera truth.
        //
        // camera_recording_requested is what we last ASKED for. The FC can drop
        // the camera on its own — a sim reset, a camera-type change, or a start
        // serviced with no type all run cameraAbortAndPowerOff() — and nothing
        // told us. Our belief stayed true, the app kept rendering "recording",
        // and because the next press computes want_on =
        // !camera_recording_requested, it resolved to "turn off" an already-off
        // camera and did nothing the operator could see.
        //
        // Falling edge, and only while we still believe the camera is on:
        //   - the edge means a request still working through the FC dispatch
        //     queue is never clobbered (the FC has not engaged yet, so there is
        //     no edge to fall from);
        //   - the guard means an ordinary operator stop, where we have already
        //     cleared the request, produces no log and no work.
        // v1 (5 bytes, an FC image from before #1409) or v2: the flags are
        // in both, so the length gate is v1's, not sizeof.
        if (payload_len >= FC_STATUS_V1_SIZE)
        {
            FcStatusData fcs{};
            memcpy(&fcs, payload, FC_STATUS_V1_SIZE);
            const bool fc_cam = (fcs.flags & FCS_CAMERA_ENGAGED) != 0;
            if (fc_camera_engaged_prev && !fc_cam && camera_recording_requested)
            {
                camera_recording_requested = false;
                camera_state_known = true;
                ESP_LOGW("OC", "[CAMERA] flight computer stopped the camera on its "
                               "own — adopting its state so the next press turns it ON");
            }
            fc_camera_engaged_prev = fc_cam;
            fc_status_last_ms = millis();
            fc_gnss_imu.store(fcStatusGnssImu(payload, payload_len), std::memory_order_relaxed);
            fc_gnss_imu_why.store(fcStatusGnssImuWhy(payload, payload_len), std::memory_order_relaxed);
            fc_gnss_track.store(fcStatusGnssTrack(payload, payload_len), std::memory_order_relaxed);
            fc_mount.store(fcStatusMount(payload, payload_len), std::memory_order_relaxed);
            fc_no_gnss_why.store(fcStatusNoGnssWhy(payload, payload_len), std::memory_order_relaxed);

            // #1409: the hold-up cap, where the sense line is the FC's. A v1
            // frame (an FC image from before #1409) has none: ABSENT.
            if (config::SCAP_FROM_FC)
            {
                uint16_t mv = 0;
                const uint8_t rep = fcStatusScapReport(payload, payload_len, &mv);
                fc_scap_report.store(((uint32_t)rep << 16) | mv, std::memory_order_relaxed);
                fc_scap_rx_ms.store(fc_status_last_ms, std::memory_order_release);
            }
        }
    }
    else if (type == FC_BOOT_STATUS_MSG)
    {
        // FC boot progress during its ~10 s setup_fc, before any NonSensorData
        // exists.  Latch it for the telemetry builder; the app renders it under
        // the state so the operator sees which step is running (and which one it
        // stalled on) instead of an undifferentiated "INITIALIZATION".
        if (payload_len >= sizeof(FcBootStatusData))
        {
            memcpy(&fc_boot_status, payload, sizeof(FcBootStatusData));
            fc_boot_status_valid = true;
            fc_boot_status_rx_ms = millis();
            // A new boot sequence: any NonSensorData seen before this belongs
            // to the PREVIOUS FC session and must not suppress this one.
            fc_ns_since_boot = false;
            // #1105: a boot in progress means any one-shot actuating command
            // the queue holds was issued to the session that ended — have the
            // next serve retire it. FCB_COMPLETE is excluded on purpose: the
            // reporter task re-emits it up to 500 ms into loop_fc, by which
            // time the slot may hold a command tapped at the LIVE FC. The
            // earlier steps have cleaned the slot long before then, and the
            // FC's own gate covers the case where every one of them was missed.
            if (fc_boot_status.step != FCB_COMPLETE)
            {
                fc_boot_retire_pending = true;
#if TR_OC_ANTENNA_OFFSET
                ant_heal_sent = false;   // a new FC session: its first report may need the antenna again
#endif
            }
            ESP_LOGI("OC", "[FC BOOT] step=%u degraded=0x%02X t=%u ms",
                     (unsigned)fc_boot_status.step,
                     (unsigned)fc_boot_status.degraded,
                     (unsigned)fc_boot_status.elapsed_ms);
        }
    }
    else if (type == OTA_STATUS_MSG)
    {
        // #8 Phase 4: FC→OC OTA relay status. Map the FC's state byte to the
        // ota_status JSON vocabulary the app already understands for local OTA,
        // and forward it up over BLE. relayFcOtaStatus() ends the relay session
        // on a terminal state (ready_to_boot / verify_failed / aborted).
        if (payload_len >= sizeof(OtaRelayStatusData))
        {
            OtaRelayStatusData st;
            memcpy(&st, payload, sizeof(st));
            const char* state = "writing";
            const char* err   = nullptr;
            bool terminal     = false;
            switch (st.state)
            {
                case OTA_RELAY_READY:         state = "ready";
                    // FC has erased ota_1 and (after its READY resends) will flip
                    // to slave-RX. Arm the flip: loop_oc watches for the I2S link
                    // to go quiet (FC released BCLK) before flipping us to
                    // master-TX to pump the image (Phase 4 Layer 3). CRITICAL:
                    // do NOT relay "ready" to the app yet. If the app starts
                    // pumping chunks before we're in TX mode, the early chunks
                    // (including offset 0) are dropped and the FC stalls forever
                    // at bytesWritten=0 (every later chunk is a "gap"). loop_oc
                    // relays "ready" only after the flip to TX completes.
                    if (!oc_ota_tx_mode)
                    {
                        oc_ota_await_flip          = true;
                        oc_ota_relay_ready_pending = true;
                        oc_ota_silence_ref_count   = dma_cb_raw_count;   // #1142 item 4
                        oc_ota_silence_since_ms    = (uint32_t)(esp_timer_get_time() / 1000);
                    }
                    break;
                case OTA_RELAY_WRITING:       state = "writing"; break;
                // NOT terminal: the FC is mid-verify and will follow with
                // ready_to_boot or verify_failed. Relaying it keeps the app's
                // no-progress deadline alive across the FC's blocking verify.
                case OTA_RELAY_VERIFYING:     state = "verifying"; break;
                case OTA_RELAY_READY_TO_BOOT: state = "ready_to_boot"; terminal = true; break;
                case OTA_RELAY_VERIFY_FAILED: state = "verify_failed"; err = fcOtaErrToken(st.err); terminal = true; break;
                case OTA_RELAY_ABORTED:       state = "aborted"; terminal = true; break;
                default: break;
            }
            // #1116: a terminal status means the FC is back in master TX with
            // no session — nothing is left to flip for. Clear the pre-flip
            // arming here as well as on our own finish/abort paths: the FC now
            // ends a session by itself (its watchdog, or a BEGIN superseding a
            // stale one), and a READY armed on this side with no OC-side
            // teardown to clear it would flip us to master TX at the FC's next
            // silence (a reboot), with no session — the #834 item 7 hazard.
            if (terminal) ocOtaRelayClearPendingFlip();
            // Dedupe identical consecutive FC resends (see last_relay_* above):
            // keep the per-frame serial log (confirms the resends arrived over
            // I2S) but only re-notify the app when the status actually changes.
            const bool dup = (st.state == last_relay_state_ &&
                              st.err   == last_relay_err_ &&
                              st.bytes_written == last_relay_bytes_);
            // READY is held until the OC has flipped to master TX (relayed from
            // loop_oc post-flip), so the app can't start pumping into a link
            // that isn't receiving yet.
            const bool defer_ready = (st.state == OTA_RELAY_READY);
            ESP_LOGI("OC", "OTA relay: FC status state=%u err=%u bytes=%u%s",
                     (unsigned)st.state, (unsigned)st.err, (unsigned)st.bytes_written,
                     dup ? " (dup, not relayed)" : (defer_ready ? " (ready held for TX flip)" : ""));
            // The FC boots the relayed image next, PENDING_VERIFY: until it
            // says otherwise, its image is not confirmed. The app waits for
            // "fc_ok":0 and then 1 after an FC update, so the old image's
            // "confirmed" cannot end that wait (Phase 3).
            if (!dup && st.state == OTA_RELAY_READY_TO_BOOT &&
                fc_ota_state != (uint8_t)board_identity::OtaState::Unknown)
            {
                fc_ota_state = (uint8_t)board_identity::OtaState::Pending;
                fc_identity_dirty = true;
            }
            // And the version is the old image's until the new one says its
            // own: forget it, so the app reads "unknown" (no answer yet) and
            // waits, rather than reading the old string as the FC having gone
            // back. An image that never pushes its version then ends as "not
            // reported" in the app, not as a rollback (2026-12-19). A real
            // rollback still shows: the old image boots and pushes the old
            // version again. One byte, so the publisher reads either the old
            // string or an empty one.
            if (!dup && st.state == OTA_RELAY_READY_TO_BOOT && fc_fw_version[0] != '\0')
            {
                fc_fw_version[0] = '\0';
                fc_identity_dirty = true;
            }
            if (!dup && !defer_ready)
            {
                last_relay_state_ = st.state;
                last_relay_err_   = st.err;
                last_relay_bytes_ = st.bytes_written;
                ble_app.relayFcOtaStatus(state, err, st.bytes_written, terminal);
            }
        }
    }
    else if (type == GNSS_MSG)
    {
        msg_count_gnss++;
        if (payload_len >= sizeof(GNSSData))
        {
            memcpy(&latest_gnss_raw, payload, sizeof(GNSSData));
            {
                GNSSDataSI si = {};
                sensor_converter.convertGNSSData(latest_gnss_raw, si);
                portENTER_CRITICAL(&latest_sample_mux);   // #1155 item 12
                latest_gnss_si = si;
                portEXIT_CRITICAL(&latest_sample_mux);
            }
            latest_gnss_valid = true;
        }
    }
    else if (type == NON_SENSOR_MSG)
    {
        msg_count_non_sensor++;
        if (payload_len >= sizeof(NonSensorData))
        {
            const RocketState prev_state = latest_rocket_state;
            portENTER_CRITICAL(&latest_sample_mux);   // #1155 item 12
            memcpy(&latest_non_sensor, payload, sizeof(NonSensorData));
            portEXIT_CRITICAL(&latest_sample_mux);
            latest_non_sensor_valid = true;
            latest_non_sensor_rx_ms = millis();   // #831
            fc_ns_since_boot = true;   // boot sequence over — real state is flowing
            // #1162: stamp the INFLIGHT entry BEFORE publishing the state, so
            // a reader on another task that sees INFLIGHT always sees this
            // flight's stamp. A restored flight that re-enters INFLIGHT with
            // no non-INFLIGHT frame between keeps its original stamp, which
            // is the launch-side (conservative) end of the bound.
            if ((RocketState)latest_non_sensor.rocket_state == INFLIGHT &&
                prev_state != INFLIGHT)
            {
                inflight_entry_ms = latest_non_sensor_rx_ms;
            }
            // Arm consent: decide whether this INFLIGHT is a simulation before
            // publishing it too, so loop_oc never pairs a sim's INFLIGHT with a
            // previous phase's "real flight" verdict and raises consent for a
            // pass (arm_consent_policy.h).
            arm_consent_inflight_is_sim = ArmConsentPolicy::step(
                arm_consent_sim_latch,
                (RocketState)latest_non_sensor.rocket_state == INFLIGHT,
                nsFlagSet(latest_non_sensor.flags, NSF_SIM_ACTIVE));
            latest_rocket_state = (RocketState)latest_non_sensor.rocket_state;
            // #1150: INFLIGHT with no pad reference means this OC joined the
            // flight in progress (an in-flight OC reset, or a both-MCU reset
            // whose FC restored its flight in setup). Say so once per INFLIGHT
            // entry: pressure_alt holds at 0 until the FC's snapshot supplies
            // the pad pressure, and that adoption logs itself.
            if (latest_rocket_state == INFLIGHT && prev_state != INFLIGHT &&
                !ground_pressure_set)
            {
                ESP_LOGW("OC", "#1150: INFLIGHT with no pad reference — this OC "
                               "joined the flight in progress; pressure_alt holds "
                               "at 0 until the FC's snapshot supplies one");
            }
            // #317 / #1235 item 5: the post-LANDED lockout follows the frame
            // stream in arrival order. Both inputs ride this frame.
            LandedLockout::step(oc_landed_lockout, latest_rocket_state,
                                nsFlagSet(latest_non_sensor.flags, NSF_SIM_ACTIVE));
            ocPhoneIoBlindWindowCheck();   // #917: first frame after a pause
            // Update the flight-freeze sticky flag whenever the state
            // changes (issue #71).  Safe to call on every frame — the
            // function only flips the bool on INFLIGHT / READY edges.
            updateFreqLockFromState(latest_rocket_state);
            // #1147 item 1: the hop state machine is NOT driven from here any
            // more.  This runs on the I2S Parse task (core 1, prio 6), which
            // preempts loop_oc (core 1, prio 5) at an arbitrary instruction —
            // including while loop_oc owns the radio — and the comment this
            // replaces was wrong on both counts: updateHopFromState() is not
            // pure, and its ON->OFF branch calls lora_comms.reconfigure() and
            // startReceive() directly when a rendezvous visit is in progress.
            // Nothing in TR_RadioLink locks, so that was a driver call racing
            // another driver call on the same object.
            //
            // loop_oc now re-evaluates the hop state from latest_rocket_state
            // on every pass instead.  The edge is picked up within one loop
            // iteration, and every radio call ends up on the task that owns
            // the radio.  latest_rocket_state itself is a single enum written
            // here and read there, which is the existing cross-task pattern
            // in this file.

            // Latch the moment we entered READY so the slow-rendezvous
            // silence timer has a fair starting point.  Boot-time READY
            // (first frame from FC) also triggers this.
            if (latest_rocket_state == READY && prev_state != READY)
            {
                ready_entry_ms = millis();
            }
            if (latest_rocket_state != prev_state && latest_rocket_state == PRELAUNCH)
            {
                max_alt_m = 0.0f;
                max_speed_mps = 0.0f;
                alt_max_policy.reset();
                speed_max_policy.reset();
                pressure_alt_rate_mps = 0.0f;
                // Re-acquire ground pressure for new flight. pad_reference keeps
                // its history: those samples are this pad's, and the reference
                // comes back on the next baro frame instead of 0.75 s later.
                ground_pressure_set = false;

                // Pre-create log file now so there's no NAND stall at launch.
                //
                // #1235 item 5: under the same #317 lockout as the NSF_LAUNCH
                // auto-start in loop_oc. This hook had none, so an FC-only
                // reset after a real landing (its post_flight_lockout is
                // plain RAM) walked READY -> PRELAUNCH and opened a session
                // here — and flightlogBeginFlight() can #315-auto-evict the
                // oldest stored flight to make room for it.
                if (!oc_landed_lockout.locked)
                {
                    logger.prepareLogFile();
                    flightlogBeginFlight();
                    ESP_LOGI("OC", "PRELAUNCH - pre-creating log file");
                }
                else
                {
                    ESP_LOGW("OC", "PRELAUNCH after LANDED: NOT opening a log session "
                                   "(#317 lockout — reboot the OC to fly again)");
                }
            }
            // KF-filtered altitude rate from FlightComputer (or sim equivalent)
            pressure_alt_rate_mps = (float)latest_non_sensor.baro_alt_rate_dmps * 0.1f;
            updateDerivedSpeedFromNonSensor();
            updateChargeCutFromNonSensor();

            // Adopt the FlightComputer's live flight_stabilization_enabled state (carried
            // in pyro_status bit 5) as the source of truth. FC broadcasts this
            // every non-sensor frame, so OUT just tracks it in RAM — no NVS
            // persistence needed (the next boot's first FC frame repopulates
            // it). This used to write NVS inline here, which blocked flash
            // access during BLE file downloads and tripped the task watchdog
            // on CPU 1 when the I2S Parse backlog got large.
            cfg_flight_stabilization_en =
                (latest_non_sensor.apogee_flags & NSF2_FLIGHT_STABILIZATION_ENABLED) != 0;
        }
    }
    else if (type == POWER_MSG)
    {
        msg_count_power++;
        if (payload_len >= sizeof(POWERData))
        {
            memcpy(&latest_power_raw, payload, sizeof(POWERData));
            latest_power_valid = true;
        }
    }
    else if (type == START_LOGGING)
    {
        msg_count_start_logging++;
        logger.startLogging();
    }
    else if (type == END_FLIGHT)
    {
        msg_count_end_flight++;
        // #1779: the FC sends END_FLIGHT only at a flight's end (LANDED, or a
        // sim given up after launch, #1780), behind a snapshot clear. A cache
        // still reading INFLIGHT missed that clear:
        // mark it LANDED, and its RTC copy, so an FC reset after landing is
        // not handed this flight (snapshot_end_flight_policy.h). END_FLIGHT
        // comes over I2S, so this is the I2S parser task, which writes the
        // cache and the copy with every snapshot. Their other writers, setup's
        // seed from the copy and the boot's re-seed (run again by a logger
        // retry, #1228), fill only an empty cache.
        portENTER_CRITICAL(&snapshot_cache_mux);
        const bool retired = snapshot_cache_valid &&
                             SnapshotEndFlight::markLanded(snapshot_cache, kSnapFrameLen);
        portEXIT_CRITICAL(&snapshot_cache_mux);
        const bool rtc_retired = SnapshotEndFlight::markLanded(snapshot_rtc);
        if (retired || rtc_retired)
            ESP_LOGW("OC", "[RECOVERY] END_FLIGHT with the snapshot still INFLIGHT: the FC's "
                           "clear before it was lost; marked LANDED (cache %d, RTC copy %d)",
                     retired ? 1 : 0, rtc_retired ? 1 : 0);
        flightlogEndIfLogged("END_FLIGHT");
    }
    else if (type == SNAPSHOT_MSG)
    {
        // FC sent a flight snapshot (10 Hz during INFLIGHT).  Validate
        // and stash the latest in the reserved MRAM region.  Single slot,
        // serialized on the SPI bus mutex — readers (GET_FLIGHT_SNAPSHOT
        // handler below) acquire the same mutex so they never see a
        // partial write.  ~700 us per write on the SPI bus.
        if (payload_len == sizeof(FlightSnapshotData))
        {
            // #383: SNAPSHOT_MSG bypasses the sensor-frame dedup (its payload
            // starts with the magic, not a timestamp — putting it in that
            // switch would misread the constant magic as a ts and drop every
            // snapshot after the first). Guard the stores here instead: an
            // I2S DMA replay delivers a snapshot a few hundred ms OLDER than
            // the one already stored, and overwriting would hand brownout
            // recovery stale state. The rule, and what a clear does to its
            // baseline, is snapshot_replay_filter.h. A clear (any non-INFLIGHT
            // frame) is never dropped (#846 SAFETY), but one sent with no
            // flight in progress carries the FC's uptime and no longer
            // becomes the baseline the next flight's frames are held to.
            uint32_t elapsed_ms = 0;
            memcpy(&elapsed_ms, payload + offsetof(FlightSnapshotData, flight_elapsed_ms),
                   sizeof(elapsed_ms));
            uint8_t snap_state = 0;
            memcpy(&snap_state, payload + offsetof(FlightSnapshotData, rocket_state),
                   sizeof(snap_state));
            static SnapshotReplayFilter::State replay_filter;
            if (SnapshotReplayFilter::keep(replay_filter,
                                           snap_state == (uint8_t)INFLIGHT,
                                           elapsed_ms))
            {
                // #1150: the FC's snapshot carries the pad reference and the
                // running maxima this OC lost if it reset in flight. Adopt
                // them ONCE when INFLIGHT arrives with no reference of our
                // own; ground_baseline_policy.h has the rules and the reason
                // a nominal flight keeps the reference it tracked itself. The
                // frame passed the link CRC to get here; the policy re-checks
                // magic and version, so a mismatched FC image is refused and
                // said once rather than silently trusted.
                {
                    FlightSnapshotData snap = {};
                    memcpy(&snap, payload, sizeof(snap));
                    ground_baseline::Adoption adopt = {};
                    switch (ground_baseline::adoptFromSnapshot(ground_pressure_set,
                                                               snap, adopt))
                    {
                        case ground_baseline::Verdict::Adopt:
                            ground_pressure_pa  = adopt.ground_pressure_pa;
                            ground_pressure_set = true;
                            alt_max_policy.foldIn(adopt.max_alt_m);
                            speed_max_policy.foldIn(adopt.max_speed_mps);
                            max_alt_m     = alt_max_policy.max();
                            max_speed_mps = speed_max_policy.max();
                            ESP_LOGW("OC", "#1150: joined a flight in progress — pad "
                                           "reference %.0f Pa, max_alt %.1f m and "
                                           "max_speed %.1f m/s adopted from the FC's "
                                           "snapshot (flight elapsed %lu ms)",
                                     (double)adopt.ground_pressure_pa,
                                     (double)max_alt_m, (double)max_speed_mps,
                                     (unsigned long)elapsed_ms);
                            break;
                        case ground_baseline::Verdict::Rejected:
                        {
                            static bool rejected_logged = false;
                            if (!rejected_logged)
                            {
                                rejected_logged = true;
                                ESP_LOGW("OC", "#1150: snapshot refused as a pad "
                                               "reference (magic 0x%08lx version %u "
                                               "p0 %.0f Pa) — FC and OC images may "
                                               "disagree on FlightSnapshotData",
                                         (unsigned long)snap.magic,
                                         (unsigned)snap.version,
                                         (double)snap.ground_pressure_pa);
                            }
                            break;
                        }
                        case ground_baseline::Verdict::HaveBaseline:
                        case ground_baseline::Verdict::NotInflight:
                            break;
                    }
                }
                // Air start and staging: the tiers stand down for an ascent
                // channel's pulse. This frame included: the one the FC sends
                // as a channel starts (#1760), before its FET turns on.
                {
                    FlightSnapshotData snap = {};
                    memcpy(&snap, payload, sizeof(snap));
                    pyroAscentLiftFromSnapshot(snap);
                }
                // #846: RAM cache first — the store that actually serves
                // GET_FLIGHT_SNAPSHOT now. Same #383 guard protects it.
                if (frame_len == kSnapFrameLen)
                {
                    const uint32_t now_cache = millis();
                    portENTER_CRITICAL(&snapshot_cache_mux);
                    memcpy(snapshot_cache, frame, kSnapFrameLen);
                    snapshot_cache_valid = true;
                    snapshot_cache_ms = now_cache;
                    portEXIT_CRITICAL(&snapshot_cache_mux);
                    // #1717: and its RTC copy, for a reset of the OC itself.
                    // This frame included: the one the FC sends as a pyro
                    // channel starts (#1760), so a restore from it treats
                    // that channel as spent.
                    SnapshotRtcCopy::store(snapshot_rtc, frame, esp_rtc_get_time_us());
                }
                // Save the full ~224 B wire frame (SOF + type + len + payload + CRC)
                // so the recovery path can hand the bytes straight back to FC.
                // #822: a no-op returning false on a board with no MRAM
                // (V9/V10) — deliberately unlogged here, because this runs at
                // 10 Hz for the whole flight.  initPeripherals() warns once at
                // boot and the GET_FLIGHT_SNAPSHOT handler warns when the FC
                // actually comes asking; those are the two places that matter.
                (void)logger.mramRawWrite(config::SNAPSHOT_REGION_BASE,
                                          frame, frame_len);
            }
        }
    }
    else if (type == GET_FLIGHT_SNAPSHOT)
    {
        // FC is asking for the latest snapshot at boot recovery. #846: serve
        // the RAM cache first — it holds the newest frame whether it arrived
        // live over I2S or was re-seeded at boot from the NAND log stream.
        // The V7/V8 MRAM slot is the fallback (an OC-also-reset on a board
        // whose cache re-seed doesn't run because the MRAM covers it). The FC
        // validates magic/version/state/CRC32/sim on its side, so garbage
        // from either store is rejected there — no validity check needed here.
        uint8_t snap_frame[kSnapFrameLen] = {};
        bool have = false;
        uint32_t cache_age = 0;
        bool had_cache = false;
        portENTER_CRITICAL(&snapshot_cache_mux);
        if (snapshot_cache_valid)
        {
            memcpy(snap_frame, snapshot_cache, kSnapFrameLen);
            cache_age = millis() - snapshot_cache_ms;
            had_cache = true;
        }
        portEXIT_CRITICAL(&snapshot_cache_mux);

        // The MRAM slot read back as neither the zeros of a retired slot nor a
        // snapshot: possibly a torn flight frame, so never "no flight".
        bool mram_garbled = false;
        if (had_cache && snapshotServable(snap_frame, cache_age))
        {
            have = true;
            snapshot_served = true;   // #846: consumed — see the boot re-seed
        }
        if (!have && !had_cache &&
            logger.mramRawRead(config::SNAPSHOT_REGION_BASE,
                               snap_frame, sizeof(snap_frame)))
        {
            // V7/V8 fallback. Age is unknown (the slot has no clock), so only
            // the frame's own flight_elapsed_ms bounds it — enough to refuse
            // a slot left INFLIGHT by a flight that has since timed out.
            if (snapshotServable(snap_frame, 0)) have = true;
            else mram_garbled = snapshotSlotGarbled(snap_frame);
        }
        if (!have && boot_token_restore && boot_token.have_frame &&
            snapshotServable(boot_token.snap, 0))
        {
            // #1176 third source, and on V9/V10 it is the ONLY one for a reboot
            // in the first half second of a flight: the log session is still
            // being prepared then, so there are no NAND pages to tail-scan and
            // no MRAM part to fall back on. The token carries the launch-edge
            // frame precisely for that window. Age is unknown (the token has no
            // clock), so only the frame's own flight_elapsed_ms bounds it —
            // the same bound the V7/V8 MRAM slot has always had.
            //
            // WHY SERVING A LAUNCH-EDGE FRAME IS NOT A MIS-PHASING HAZARD, and
            // the residual that remains. This frame's flight_elapsed_ms is ~0,
            // so restoring it tells the FC the flight has just begun. That is
            // correct BY CONSTRUCTION in the case it exists for: this branch is
            // reached only when neither the RAM cache nor the NAND tail scan
            // produced anything, and on a flight old enough to have been
            // running for a while there WOULD be pages to scan. A young flight
            // is the only one with no pages.
            //
            // The residual: if neither the RTC copy nor the NAND tail produced
            // a frame on a flight that is genuinely old (a power-on reset, and
            // a tail that could not be read or an index that did not load),
            // this serves a frame that restarts the flight clock with no
            // burnout, no apogee and every pyro channel unfired.
            // RecoveryArmGate still requires live evidence before anything may
            // arm, and the FC latches burnout from this boot's evidence of
            // being past thrust (#1776), so the apogee call and the main come
            // late. A charge that fired before the reset reads as unfired and
            // fires again once apogee is called (#1717): harmless into a
            // burned-open e-match, but a shorted one can reset the computers
            // again. #1717's RTC copy and NAND tail are what make this branch
            // the rare one.
            memcpy(snap_frame, boot_token.snap, kSnapFrameLen);
            have = true;
            ESP_LOGW("OC", "[RECOVERY] serving the snapshot carried in the "
                           "flight token");
        }
        // A cached in-flight frame that is too old to serve is worth a line;
        // the FC's own LANDED clear, which every boot now leaves here, is not.
        if (!have && had_cache && snapshotFrameState(snap_frame) == (uint8_t)INFLIGHT)
        {
            ESP_LOGW("OC", "[RECOVERY] cached in-flight snapshot not servable "
                           "(age %lu ms, or past the flight time) — not serving it",
                     (unsigned long)cache_age);
        }

        const bool recovery_context = boot_rail_restored || boot_token_powered;
        switch (SnapshotAnswerPolicy::decide(have, mram_garbled, recovery_context,
                                             snapshot_stores_settled))
        {
        case SnapshotAnswerPolicy::Reply::Serve:
            // Non-blocking write — if the TX ringbuffer is full, drop;
            // FC's masterRead retry path will handle it.
            if (i2c_interface.writeToSlave(snap_frame, sizeof(snap_frame), 0) > 0) staged_out_command = 0U;
            break;
        case SnapshotAnswerPolicy::Reply::NoFlight:
            // Say so, so the FC stops asking at the first exchange. This used
            // to stage nothing: the FC's read then returned the last staged
            // status reply, which is not an answer, so every boot spent all
            // five tries.
            stageNoFlightAnswer();
            break;
        case SnapshotAnswerPolicy::Reply::Silent:
            // Not certain there is no flight, so say nothing, as before: the
            // FC retries (#364) and a logger retry or a clean second read can
            // still serve it. Fires at most once per FC ask.
            ESP_LOGW("OC", "[RECOVERY] FC asked for a flight snapshot and none "
                           "is servable yet (%s) — sending no reply",
                     mram_garbled ? "the MRAM slot read back garbled"
                                  : "a recovery boot whose logger has not come up");
            break;
        }
    }
    else if (type == I2C_TX_RESYNC)
    {
        // #402: the FC detected a slave TX-ring desync (aborted read left
        // residue) and has suspended ALL polling for its grace window — the
        // bus is guaranteed idle, so resetting the slave device here is safe
        // (the #279 constraint).  The next poll after the grace window gets a
        // freshly staged, aligned response.
        ESP_LOGW("OC", "[I2C] RESYNC from FC — resetting slave TX path (#402)");
        const esp_err_t rerr = i2c_interface.resetSlaveTx();
        oc_i2c_slave_last_try_ms = (uint32_t)(esp_timer_get_time() / 1000);
        if (rerr != ESP_OK)
        {
            // #1151: latch it as owed rather than logging once and moving on.
            // loop_oc retries until the device is back; without that, this one
            // allocation failure ended the FC<->OC command path for the rest
            // of the power cycle.
            oc_i2c_slave_broken = true;
            ESP_LOGE("OC", "[I2C] slave TX reset FAILED: %s — no commands can be "
                           "served until this succeeds; retrying", esp_err_to_name(rerr));
        }
        else
        {
            oc_i2c_slave_broken = false;
        }
    }
    else if (type == FLIGHT_STABILIZATION_TELEM_MSG ||
             type == FIN_STATUS_MSG ||
             type == FLIGHT_STABILIZATION_ID_MSG ||
             type == FLIGHT_SETTINGS_MSG ||
             type == LORA_MSG ||
             type == GNSS_SAT_MSG ||
             type == GNSS_RTCM_MSG ||
             type == RAW_GNSS_EKF_MSG ||
             type == RAW_GNSS_ATT_MSG ||
             type == IMU_TEMP_MSG ||
             type == GNSS_CLOCK_MSG ||
             type == PAD_CONTEXT_MSG ||
             type == HEADING_FIT_MSG ||
             type == PYRO_ASCENT_TRACE_MSG ||
             type == PYRO_ASCENT_SETTINGS_MSG ||
             type == GNSS_CHECK_MSG)
    {
        // #569: log-only types — no live handler by design (they exist for
        // the flight log; FLIGHT_STABILIZATION_TELEM streams at 250 Hz in guided
        // flight, FIN_STATUS at 5 Hz in flight, FLIGHT_STABILIZATION_ID at 500 Hz,
        // GNSS_SAT at every GNSS epoch, GNSS_RTCM ~5 frames a second,
        // RAW_GNSS_EKF and GNSS_CHECK 10 a second).
        // Count them separately so "unknown" stays a real corruption signal.
        msg_count_logonly++;
    }
    else
    {
        msg_count_unknown++;
    }
}

// ---- I2C entry point ----
static void handleReceivedFrame(const uint8_t* frame, size_t frame_len,
                                uint8_t type, const uint8_t* payload, size_t payload_len)
{
    // Sim now runs on FlightComputer — all frames (real or simulated) flow
    // through the same pipeline.  No filtering needed.
    processFrame(frame, frame_len, type, payload, payload_len);
}

static void parseRxStream()
{
    uint8_t payload[MAX_PAYLOAD];
    // Throughput note (2026-07-09 bench): the previous fixed 64-frame yield
    // slept one tick (~10 ms) per 64 frames, hard-capping parse throughput
    // at ~2.1k frames/s.  That was invisibly adequate at the pre-1920 Hz
    // inflow (~2.0k frames/s) but 30% short of the 1920 Hz-logging inflow
    // (~3.0k frames/s): rx_ring pinned at 65535, the DMA ISR dropped
    // ~45 KB/s (rx_ovf), and recordings captured ~69% of frames uniformly.
    // Yield on TIME instead — parse at full speed, and only give up the core
    // for a tick after a sustained slice so IDLE1 can pet the task watchdog
    // and loop_oc (prio 5, same core) gets serviced under overload (#74's
    // original concern).  20 ms slices = >=2/3 duty even when saturated —
    // far above inflow with the batched copies below.
    static constexpr int64_t PARSE_SLICE_US = 20000;
    int64_t slice_t0 = esp_timer_get_time();
    while (rxLen() >= (4 + 1 + 1 + 2))
    {
        if (!(rxPeek(0) == 0xAA &&
              rxPeek(1) == 0x55 &&
              rxPeek(2) == 0xAA &&
              rxPeek(3) == 0x55))
        {
            // Bulk-skip to the next SOF candidate.  ~45% of the raw stream is
            // the master's zero idle-fill; scanning it one rxPop() at a time
            // (with a 4-byte peek per iteration) was a large share of the
            // parser's per-byte cost.  Scan the contiguous span for the next
            // 0xAA and consume the whole gap in one tail advance.  Only the
            // parser advances rx_tail (#383: the ISR never touches it), so
            // reading the span directly is race-free.
            const size_t tail = rx_tail;
            const size_t head = rx_head;
            const size_t contiguous =
                (head >= tail) ? (head - tail) : (RX_STREAM_RING - tail);
            const uint8_t* p = static_cast<const uint8_t*>(
                memchr(rx_ring + tail + 1, 0xAA, contiguous - 1));
            const size_t skip =
                p ? static_cast<size_t>(p - (rx_ring + tail)) : contiguous;
            parser_resync_drops += skip;
            rx_tail = (tail + skip) % RX_STREAM_RING;
            continue;
        }

        const size_t payload_len = rxPeek(5);
        const size_t frame_len = 4 + 1 + 1 + payload_len + 2;
        if (payload_len > MAX_PAYLOAD)
        {
            parser_len_drops++;
            (void)rxPop();
            continue;
        }
        if (rxLen() < frame_len)
        {
            return;
        }

        // Copy the frame out in at most two contiguous spans (the old
        // per-byte rxPeek loop paid a modulo per byte, twice per frame).
        uint8_t frame[MAX_FRAME];
        {
            const size_t tail = rx_tail;
            const size_t to_end = RX_STREAM_RING - tail;
            const size_t first = (frame_len <= to_end) ? frame_len : to_end;
            memcpy(frame, rx_ring + tail, first);
            if (first < frame_len)
            {
                memcpy(frame + first, rx_ring, frame_len - first);
            }
        }

        uint8_t type = 0;
        size_t out_payload_len = 0;
        const bool ok = TR_I2C_Interface::unpackMessage(frame,
                                                        frame_len,
                                                        type,
                                                        payload,
                                                        sizeof(payload),
                                                        out_payload_len,
                                                        true);
        if (!ok)
        {
            frames_bad_crc++;
            (void)rxPop();
            continue;
        }

        // Consume the whole frame with one tail advance (was frame_len
        // single-byte rxPop() calls, each with a modulo).
        rx_tail = (rx_tail + frame_len) % RX_STREAM_RING;
        handleReceivedFrame(frame, frame_len, type, payload, out_payload_len);

        if ((esp_timer_get_time() - slice_t0) >= PARSE_SLICE_US)
        {
            vTaskDelay(1);
            slice_t0 = esp_timer_get_time();
        }
    }
}

// ==========================================================================
// SECTION: I2S DMA callback and parser task
// ==========================================================================
// I2S receiver task handle (for cleanup on power-down)
static TaskHandle_t i2s_rx_task_handle = nullptr;

// Zero-copy I2S DMA receive callback.
// Fires from ISR context each time a DMA buffer completes — no stale replays.
// Pushes raw bytes directly into rx_ring and notifies the parser task.
// Diagnostic: count non-zero bytes across all DMA callbacks
static volatile uint32_t dma_nonzero_bytes = 0;
static volatile uint32_t dma_total_bytes = 0;
// One-time hex dump of first DMA buffer with non-zero content after logging starts
static volatile bool dma_dump_done = false;
static volatile bool dma_dump_requested = false;
static uint8_t dma_dump_buf[64];
static volatile size_t dma_dump_len = 0;

static IRAM_ATTR bool i2sRecvCallback(const uint8_t* buf, size_t len, void* user_ctx)
{
    // Early-exit while phone transfers are in flight: we deliberately
    // drop FC sensor data so the I2S parse task doesn't compete with
    // BLE + flash on CPU 1. DMA keeps writing its own internal buffers;
    // we just skip the ring-push, and wake the task only for the FC's state
    // frames (#2157 E5). See i2s_ingest_paused declaration for rationale.
    // #1142 item 4: count the callback BEFORE the pause gate.
    //
    // dma_cb_count is deliberately gated — its other readers ask "did frames
    // reach the ring", and while ingest is paused the honest answer is no. But
    // the OTA relay's flip uses it for a different question: "has the FC gone
    // quiet", i.e. has it stopped driving BCLK. A DMA callback firing is
    // evidence of exactly that, and it fires whether or not we push the frame
    // on. Reading the gated counter meant a paused ingest — which the OC does
    // to itself during a BLE log download or flash churn — looked identical to
    // an FC that had stopped clocking, so the flip to master TX could happen
    // while the FC was still driving the line. Both ends driving BCLK is the
    // contention #1116/i2s-flip exists to avoid.
    dma_cb_raw_count = dma_cb_raw_count + 1;

    // #1659: ahead of the pause gate too. A flash stall is a fact about the
    // link whether or not the frames go on. Both calls are in IRAM.
    const int64_t now_us = esp_timer_get_time();
    if (!spi_flash_cache_enabled())
    {
        if (!rx_cb_cache_off)
            rx_flash_off_since_us = (now_us - rx_cb_prev_us <= kRxCbStaleUs) ? rx_cb_prev_us : now_us;
        rx_cb_cache_off = true;
        const uint32_t span = (uint32_t)(now_us - rx_flash_off_since_us);
        if (span > rx_flash_stall_max_us) rx_flash_stall_max_us = span;
    }
    else
    {
        rx_cb_cache_off = false;
    }
    rx_cb_prev_us = now_us;

    if (i2s_ingest_paused)
    {
        // #2157 E5: dropped, but not unread. A launch has to end the transfer.
        BaseType_t tap_wake = pdFALSE;
        if (phone_io_tap.scan(buf, len, NON_SENSOR_MSG, sizeof(NonSensorData)) &&
            i2s_rx_task_handle)
        {
            vTaskNotifyGiveFromISR(i2s_rx_task_handle, &tap_wake);
        }
        return tap_wake == pdTRUE;
    }

    dma_cb_count = dma_cb_count + 1;  // volatile: '++' deprecated in C++20 (-Wvolatile)
    dma_total_bytes += len;

    // Count non-zero bytes for diagnostics
    uint32_t nz = 0;
    for (size_t i = 0; i < len; i++)
        if (buf[i] != 0) nz++;
    dma_nonzero_bytes += nz;

    // Capture first non-trivial DMA buffer for hex dump
    if (dma_dump_requested && !dma_dump_done && nz > 0)
    {
        size_t cp = (len < 64) ? len : 64;
        memcpy(dma_dump_buf, buf, cp);
        dma_dump_len = cp;
        dma_dump_done = true;
    }

    // Push DMA bytes into ring buffer using rxPush(), which drops the NEWEST
    // byte on overflow (#383: the ISR must never advance rx_tail, which the
    // parser owns with a non-atomic RMW; #1156 item 4 corrected this comment).
    for (size_t i = 0; i < len; i++)
    {
        rxPush(buf[i]);
    }

    // #1155 item 18: these count I2S DMA callbacks/bytes and were printed as
    // "i2c raw" — pointing a bench session at the wrong bus.
    i2s_dma_reads++;
    i2s_dma_bytes += (uint64_t)len;

    // Notify parser task that data is available
    BaseType_t wake = pdFALSE;
    if (i2s_rx_task_handle)
        vTaskNotifyGiveFromISR(i2s_rx_task_handle, &wake);
    return wake == pdTRUE;
}

// Peak wall time of a single parseRxStream() call since the last reset
// (#104 follow-up).  If parser falls behind the DMA producer — for example
// because it blocks on the SPI mutex while the flush task runs a slow NAND
// op — we expect to see this spike alongside a high rx_ring_peak_fill and
// non-zero rx_ring_overflow_drops, all in the same window.
static volatile uint32_t parser_iter_max_us = 0;

// #2157 E5: the state frames the DMA callback kept while ingest is paused, into
// the launch watch. The rocket's state, and the consent that follows it, still
// change only in processFrame. The simulation latch is this task's own and is
// kept current here, because a simulation can start just before a pause: its
// first INFLIGHT frame afterwards must not pass for a real flight.
static void servicePhoneIoTap()
{
    PhoneIoLaunchWatch::Frame f;
    while (phone_io_tap.pop(f))
    {
        uint8_t type = 0;
        uint8_t payload[PhoneIoLaunchWatch::kMaxPayload];
        size_t  payload_len = 0;
        if (!TR_I2C_Interface::unpackMessage(f.bytes, f.len, type, payload, sizeof(payload),
                                             payload_len, true) ||
            payload_len < sizeof(NonSensorData))
        {
            continue;
        }
        NonSensorData ns;
        memcpy(&ns, payload, sizeof(ns));
        const uint32_t now_ms = millis();
        if (!phone_io_watch.fresh(ns.time_us, now_ms)) continue;   // sent again: never stepped twice (#1774)
        const bool inflight = ns.rocket_state == INFLIGHT;
        (void)ArmConsentPolicy::step(arm_consent_sim_latch, inflight,
                                     nsFlagSet(ns.flags, NSF_SIM_ACTIVE));
        (void)phone_io_watch.step(inflight, now_ms);
    }
}

// I2S parser task — woken by DMA callback, parses frames from rx_ring.
// Unlike the old polling approach, this never reads stale DMA data because
// the callback only fires when a fresh DMA buffer completes.
static void i2sParserTask(void *)
{
    for (;;)
    {
        // Wait for notification from DMA callback (blocks, no CPU waste)
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        servicePhoneIoTap();

        // Parse all complete frames in the ring
        const int64_t _t0 = esp_timer_get_time();
        parseRxStream();
        const uint32_t _dt = (uint32_t)(esp_timer_get_time() - _t0);
        if (_dt > parser_iter_max_us) parser_iter_max_us = _dt;
    }
}

// parseCmdRing — parses the I2C command ring buffer (same SOF framing).
static void parseCmdRing()
{
    while (cmdLen() >= 8)
    {
        if (cmdPeek(0) != 0xAA || cmdPeek(1) != 0x55 ||
            cmdPeek(2) != 0xAA || cmdPeek(3) != 0x55)
        {
            cmdConsume(1);
            continue;
        }
        const uint8_t payload_len = cmdPeek(5);
        if (payload_len > MAX_PAYLOAD) { cmdConsume(1); continue; }
        const size_t frame_len = 4 + 1 + 1 + payload_len + 2;
        if (cmdLen() < frame_len) break;

        uint8_t frame[MAX_FRAME];
        for (size_t i = 0; i < frame_len; i++) frame[i] = cmdPeek(i);

        uint8_t type = 0;
        uint8_t payload[MAX_PAYLOAD];
        size_t payload_out_len = 0;
        if (TR_I2C_Interface::unpackMessage(frame, frame_len,
                                             type, payload, sizeof(payload),
                                             payload_out_len, true))
        {
            processFrame(frame, frame_len, type, payload, payload_out_len);
            cmdConsume(frame_len);
        }
        else
        {
            cmdConsume(1);
        }
    }
}

// ==========================================================================
// SECTION: I2C ingress from the FC
// ==========================================================================
// serviceI2CIngress — reads I2C command data from the FlightComputer
// into a separate command ring buffer (not the I2S telemetry ring).
static void serviceI2CIngress()
{
    // #1134: DRAIN, don't dribble.  One read per loop pass meant a burst of
    // master writes was consumed one frame per iteration, so a backlog sat in
    // the ring while the serving slot advanced underneath it.  Bounded by the
    // ring depth so this can never spin: readFromSlave() returns 0 the moment
    // the queue is empty, and the ring holds at most SLAVE_RX_SLOTS frames.
    uint8_t inbuf[256];
    for (int guard = 0; guard < 8; ++guard)
    {
        const int n = i2c_interface.readFromSlave(inbuf, sizeof(inbuf), 0);
        if (n <= 0) break;
        ESP_LOGI("I2C_RX", "Got %d bytes from FC", n);
        for (int i = 0; i < n; ++i)
            cmdPush(inbuf[i]);
        parseCmdRing();
    }

    // #1134: a non-zero count means the slave ring overflowed and frames were
    // DISCARDED — which is the honest outcome, but it must not be silent.
    // Report it on change only; this runs at loop rate.
    const uint32_t rx_drops = i2c_interface.slaveRxDrops();
    if (rx_drops != i2c_rx_drops_seen)
    {
        ESP_LOGW("I2C_RX", "slave RX ring overflowed — %lu frame(s) dropped "
                           "since boot (was %lu). The FC is writing faster "
                           "than loop_oc drains (#1134).",
                 (unsigned long)rx_drops, (unsigned long)i2c_rx_drops_seen);
        i2c_rx_drops_seen = rx_drops;
    }
}

// ==========================================================================
// SECTION: LoRa downlink: telemetry payload and beacon
// ==========================================================================
// A listening turn (LoraHopSchedule.h) follows the frame with this seq and state
// byte: a frame of the hop schedule, on a hop channel, on the ground, not a
// start-of-hopping frame or one off the schedule.
static bool loraListenTurnFollows(uint8_t rocket_state, uint16_t seq)
{
    return lora_base_listens && hop_active_ &&
           hop_fallback_state == HopFallbackState::NORMAL && !rendezvousOwnsRadio() &&
           !loraHopStepperInBootstrap(&hop_stepper_) &&
           loraHopNeedsListenTurns(lora_sf, lora_bw_khz, lora_cr) &&
           loraHopListensInState(rocket_state) && loraHopListenTurnAfter(seq);
}

// #850: builds ONE of the two downlink frames. The caller picks the type —
// the TX path from the slot schedule, the debug printer always FAST so its
// dump shows the full picture. out_len reports what actually went in, because
// the two frames are different sizes and the buffer is sized for the larger.
static bool buildLoRaPayload(uint8_t out_payload[SIZE_OF_LORA_BUDGET], uint16_t seq,
                             uint8_t frame_type, size_t& out_len)
{
    out_len = 0;
    // #1155 item 12: one coherent sample of each cache per frame.
    const NonSensorData ns      = snapshotNonSensor();
    const GNSSDataSI    gnss    = snapshotGnssSi();
    const ISM6HG256Data ism_raw = snapshotIsm6Raw();
    if (out_payload == nullptr)
    {
        return false;
    }

    LoRaDataSI lora = {};
    // Routing header
    lora.network_id = network_id;
    lora.rocket_id  = rocket_id;
    lora.seq        = seq;
    // Hop byte (#40 / #41).  The schedule's channel one transmit period on
    // (LoraHopSchedule.h).  The BS predicts the periods after that from its
    // own copy of the network's order, so it keeps up after a missed frame.
    // Sentinel 0xFF means "not hopping; stay on lora_freq_mhz".
    if (hop_active_ && hop_fallback_state == HopFallbackState::NORMAL)
    {
        // The network's order over the effective mask (cmd-15 noise mask +
        // the #150 implicit home-channel skip).  Start-of-hopping frames
        // (#150) name the same thing as scheduled ones, so the BS can decode
        // ANY one of them and be on the right channel when the schedule
        // starts.  No table (BW invalid): not hopping.
        lora.next_channel_idx = loraHopStepperAnnounce(&hop_stepper_, hopOrder());
    }
    else if (hop_active_)
    {
        // #150 (review): rendezvous visit / coordinated-scan pause — the
        // hop session is live but this frame is off-schedule.  Tell the
        // BS the truth (0xFE) instead of "not hopping" (0xFF): a
        // fixed-mode BS gets immediate mode-mismatch evidence while we
        // are parked HERE and listening — the one window where its
        // cmd-17 push can land — and a lost BS parked on the rendezvous
        // learns the session is still alive.
        lora.next_channel_idx = LORA_NEXT_CH_HOP_OFFSCHEDULE;
    }
    else
    {
        lora.next_channel_idx = LORA_NEXT_CH_NO_HOP;
    }

    if (latest_gnss_valid)
    {
        lora.num_sats = gnss.num_sats;
        lora.pdop = gnss.pdop;
        lora.horizontal_accuracy = gnss.horizontal_accuracy;

        coord.geodeticToECEF(gnss.lat * TR_Coordinates::DEG2RAD,
                             gnss.lon * TR_Coordinates::DEG2RAD,
                             gnss.alt,
                             lora.ecef_x,
                             lora.ecef_y,
                             lora.ecef_z);
    }

    lora.rocket_state = (uint8_t)latest_rocket_state;
    lora.camera_recording = camera_recording_requested;
    lora.logging_active = logger.isLoggingActive();
    // #835 item 9: relay sim mode over LoRa.  The direct-BLE path already
    // reports it ("fs" bit 8); without this the base station affirmatively
    // reported sim_active=false for a synthetic flight.
    lora.sim_active     = nsFlagSet(ns.flags, NSF_SIM_ACTIVE);

    if (latest_non_sensor_valid)
    {
        lora.q0 = (float)ns.q0 / 10000.0f;
        lora.q1 = (float)ns.q1 / 10000.0f;
        lora.q2 = (float)ns.q2 / 10000.0f;
        lora.q3 = (float)ns.q3 / 10000.0f;
        lora.launch_flag = nsFlagSet(ns.flags, NSF_LAUNCH);
        lora.vel_u_apogee_flag = nsFlagSet(ns.flags, NSF_VEL_APOGEE);
        lora.alt_apogee_flag = nsFlagSet(ns.flags, NSF_ALT_APOGEE);
        lora.alt_landed_flag = nsFlagSet(ns.flags, NSF_ALT_LANDED);

        // #191: EKF ENU velocity components — the app's ascent landing
        // prediction integrates [vE,vN,vU].  Euler angles + instantaneous
        // speed left the wire in the same change (the BS re-derives them
        // from the quaternion / these components in unpackLoRa), which is
        // what keeps the frame at 65 B ≤ the 66 B the #150 dwell table
        // was validated at.
        lora.vel_e = (float)ns.e_vel / 100.0f;
        lora.vel_n = (float)ns.n_vel / 100.0f;
        lora.vel_u = (float)ns.u_vel / 100.0f;
        lora.burnout_detected = nsFlagSet(ns.flags, NSF_BURNOUT);
    }

    // #390: board→rocket orientation rides flags2 bits 1-7 so the base
    // station can display the mounting without a BLE link to this rocket.
    // Source is last_query_cfg — the LIVE FC status-query cache, refreshed
    // every poll regardless of BLE state.  (NOT imu_orient_pub: that
    // latches only on app-BLE-connected paths, so it is absent in the
    // BS-only field case and goes stale if the FC re-orients on the pad
    // after the app disconnects — a confidently WRONG display.)
    // Wire mode 0 = "not reported" (also what pre-#390 firmware and a
    // zero-init last_query_cfg produce), so nothing false can render.
    // #569: snapshot so mode+code come from one query generation (the parser
    // can preempt this packer and overwrite last_query_cfg between reads).
    {
    const OutStatusQueryData q = snapshotQueryCfg();
    if (q.format_version < 3)
    {
        lora.imu_orient_mode = LORA2_OMODE_NONE;   // FC not up / pre-v3 FC
        lora.imu_orient_code = 0;
    }
    else if (q.b2r_mode == ORIENT_MODE_AUTO_EXACT)
    {
        lora.imu_orient_mode = LORA2_OMODE_AUTO;
        lora.imu_orient_code = LORA2_ORIENT_CODE_NONE;  // no discrete code
    }
    else
    {
        lora.imu_orient_mode =
            (q.b2r_mode == ORIENT_MODE_MANUAL)    ? LORA2_OMODE_MANUAL :
            (q.b2r_mode == ORIENT_MODE_AUTO_SNAP) ? LORA2_OMODE_AUTO
                                                  : LORA2_OMODE_DEFAULT;
        lora.imu_orient_code = (uint8_t)(q.b2r_code & LORA2_ORIENT_CODE_MASK);
    }
    }

    if (latest_ism6_valid)
    {
        ISM6HG256DataSI ism_si = {};
        sensor_converter.convertISM6HG256Data(ism_raw, ism_si);
        lora.acc_x = (float)ism_si.low_g_acc_x;
        lora.acc_y = (float)ism_si.low_g_acc_y;
        lora.acc_z = (float)ism_si.low_g_acc_z;
        lora.gyro_x = (float)ism_si.gyro_x;
        lora.gyro_y = (float)ism_si.gyro_y;
        lora.gyro_z = (float)ism_si.gyro_z;
    }

    // #386: temp_x10 was transmitted as a hardwired 0.0 degC.  The BMP585
    // measures die temperature alongside pressure and the OC already latches
    // those frames — relay it as the board temperature.
    if (latest_bmp_valid)
    {
        BMP585DataSI bmp_si = {};
        sensor_converter.convertBMP585Data(latest_bmp_raw, bmp_si);
        lora.temp = bmp_si.temperature;
    }

    if (latest_power_valid)
    {
        POWERDataSI power_si = {};
        sensor_converter.convertPowerData(latest_power_raw, power_si);
        lora.voltage = power_si.voltage;
        lora.current = power_si.current;
        lora.soc = power_si.soc;

        // #303: relay the FC's health verdicts and OR in the battery state (the
        // FC leaves battery N/A — only the OC reads POWERData).  2S-pack
        // thresholds; tunable, and #272 may refine the low-voltage policy.
        uint32_t sh = latest_non_sensor_valid ? ns.sensor_health : 0u;
        lora.sensor_health = shSet(sh, SH_BATT_SHIFT, ocBatteryState(power_si.voltage));
    }

    // #281/#278: fold in the OC-owned flight-log storage verdict regardless of
    // power validity, so a full/failing NAND surfaces even before the pack reads.
    // Seed from the bits already assembled above (battery, when power was valid).
    {
        uint32_t sh = latest_power_valid ? lora.sensor_health
                     : (latest_non_sensor_valid ? ns.sensor_health : 0u);
        lora.sensor_health = shSet(sh, SH_STORAGE_SHIFT, ocStorageHealth());
    }

    lora.pressure_alt = pressure_alt_m;
    lora.altitude_rate = pressure_alt_rate_mps;
    lora.max_alt = max_alt_m;
    lora.max_speed = max_speed_mps;

    lora.base_station_voltage = 0.0f;
    lora.base_station_current = 0.0f;
    lora.base_station_soc = 0.0f;
    lora.rssi = 0.0f;
    lora.snr = 0.0f;

    // #850: rail currents ride the SLOW frame. Sampled by the OC on its 100 Hz
    // INA230 tick; 0 on boards with no TPS22811 monitor fitted.
    {
        POWERDataSI p{};
        sensor_converter.convertPowerData(latest_power_raw, p);
        lora.cam_current   = p.cam_current;
        lora.servo_current = p.servo_current;
    }
    // v6: the gnss-sdr-dev board's IMU aiding rides the SLOW frame too, for the
    // apps' "GNSS IMU" dot on a base-station link (as "gi" on a direct one).
    lora.gnss_imu = fcGnssImuNow();
    // #1755: and an AUTO mounting's pad confirmation, the apps' "Mounting"
    // dot (as "mo" on a direct link); bits 2-3 of the same status byte.
    lora.mount = fcMountNow();
    // And why the navigation filter started without GNSS, which the FAST
    // frame's health word reports without a reason; bits 4-5.
    lora.no_gnss_why = fcNoGnssWhyNow();
    // That it skips a frame now and then to hear commands, while it hops at a
    // modulation whose frames leave no room for them; bit 6. A frame with such
    // a turn after it names the channel of the frame after that.
    lora.listen_turns = lora_base_listens && loraHopNeedsListenTurns(lora_sf, lora_bw_khz, lora_cr);
    if (loraListenTurnFollows(lora.rocket_state, seq))
    {
        lora.next_channel_idx = loraHopStepperAfterTurn(&hop_stepper_, hopOrder());
    }
    // v7: the region this rocket transmits under, for the base station to
    // follow and the apps to show.
    lora.region = g_lora_active_region;
    // v8: which charges fired, and a pyro fault trip.
    lora.pyro = loraPyroNow(ns);
    // v8 (#2210): the flight ID, the one this flight's file is listed with
    // ("fid", flightlogBuildFileListJson). From the flight-log prepare on, so
    // on the pad too, and after the landing until the next prepare.
    lora.flight_id = flightlog.radioFlightId();

    if (frame_type == LORA_FRAME_SLOW)
    {
        sensor_converter.packLoRaSlowBytes(lora, out_payload);
        out_len = SIZE_OF_LORA_SLOW;
    }
    else
    {
        sensor_converter.packLoRaFastBytes(lora, out_payload);
        out_len = SIZE_OF_LORA_FAST;
    }
    return true;
}

// Put the radio on the hop state's channel and power.  A power change (onto or
// off a hop channel, a new hopping power, a new link mode) needs the full
// reconfigure, which sets channel and power together; a channel change alone
// is the lightweight per-frame retune.  False = not done (mid-TX or a radio
// error): the caller keeps the retune owed, and the radio keeps a channel and
// power that belong together (reconfigure sets the power last and rolls back).
static bool hopApplyRetune()
{
    const float  f = hopTargetFreqMHz();
    const int8_t p = hopTargetTxDbm();
    if (p != lora_comms.requestedTxPowerDbm())
    {
        if (!lora_comms.reconfigure(f, lora_sf, lora_bw_khz, lora_cr, p,
                                    /*wait_for_tx=*/false))
        {
            return false;
        }
        (void)lora_comms.startReceive();
        lora_in_rx_mode = true;
        return true;
    }
    return lora_comms.hopToFrequencyMHz(f);
}

static void serviceLoRa()
{
    if (!config::USE_LORA_RADIO)
    {
        return;
    }

    lora_comms.service();

    // Honour any pending hop retune as soon as the radio is idle.  The
    // post-TX path below sets hop_needs_retune_ when the previous TX
    // completed, since send() returns when the TX *starts*, not when it
    // finishes — canSend() going true is our "TX done" signal.
    //
    // #1147 item 2: skip while EITHER radio-owning state machine has it.
    // This used to check only hop_fallback_state, but the slow rendezvous
    // (rendezvous_state) is a separate machine that also parks the radio —
    // and it sets the whole rendezvous SF/BW/CR/power tuple, not just the
    // frequency.  hopToFrequencyMHz() moves ONLY the frequency, so retuning
    // underneath a rendezvous visit left the radio on the operating channel
    // with the rendezvous modulation still applied: a pair neither end
    // listens on.
    //
    // #1147 item 3: clear the flag only if the retune actually happened.
    // hop_needs_retune_ is the ONLY mechanism that gets the radio back onto
    // lora_freq_mhz when hopping stops, and at the ON->OFF transition there
    // is no later hop boundary to heal a miss — so discarding the return
    // stranded the rocket on its last hop channel for the whole recovery.
    // The comment below already spelled out that exact consequence.  Leaving
    // the flag set simply retries next pass, which is what the IRadioLink
    // contract expects of a false return.
    if (hop_needs_retune_ && lora_comms.canSend() &&
        hop_fallback_state == HopFallbackState::NORMAL &&
        !rendezvousOwnsRadio())
    {
        if (hopApplyRetune())
        {
            hop_needs_retune_ = false;
        }
        else
        {
            ESP_LOGW("LORA", "[HOP] retune to %.2f MHz FAILED — still owed, "
                             "retrying next pass (#1147)",
                     (double)hopTargetFreqMHz());
        }
    }

    // "LoRa off": every transmit path stops here.  Placed AFTER service() and
    // the pending-retune block on purpose — service() is what completes an
    // in-flight TX and drops the radio back into RX, and the retune is how the
    // ON→OFF hop transition gets the radio back onto lora_freq_mhz.  Returning
    // above either of those would strand the radio on a hop channel, muted,
    // with no way for the base station to call it back.
    if (lora_tx_disabled)
    {
        return;
    }

    const uint32_t now_ms = millis();
    const uint32_t period_ms = loraTxPeriodMs();
    // Free-running: a period since the last attempt, exactly as before slots.
    // Locked to the base station's grid: its next grid point has come (a late
    // pass sends at once and stays on the grid).
    if (!lora_slot_follow::txDue(lora_slot, now_ms, last_lora_tx_ms, period_ms))
    {
        return;
    }

    // A listening turn (LoraHopSchedule.h): the last frame told the base station
    // that no frame comes now. The radio stays on this turn's channel, where a
    // command can come until the next one. Nothing else moves: the seq
    // waits, and the hop position counts periods, so the next frame counts this
    // one. A rocket that has launched since, or left its hop schedule, sends
    // after all.
    if (lora_listen_next)
    {
        lora_listen_next = false;
        if (hop_active_ && hop_fallback_state == HopFallbackState::NORMAL &&
            !rendezvousOwnsRadio() && loraHopListensInState(latest_rocket_state) &&
            lora_slot_follow::skipTurn(lora_slot, now_ms, last_lora_tx_ms, period_ms))
        {
            lora_listen_turns++;
            lora_listened = true;
            return;
        }
    }

    if (!lora_comms.canSend())
    {
        return;
    }

    // #850: five FAST frames then one SLOW, so the slow set rides every 6th
    // transmission (3.0 s at LORA_TX_RATE_HZ = 2). #2157: except after a
    // firing, when the next two frames are SLOW, so that it is known on the
    // ground in about 1 s. The base station reads the type from the header.
    uint8_t payload[SIZE_OF_LORA_BUDGET] = {0};
    size_t  payload_len = 0;
    lora_tx_order.onReport(loraPyroNow(snapshotNonSensor()));
    const uint8_t frame_type = lora_tx_order.typeFor(loraFrameTypeForSlot(lora_tx_seq));
    const uint32_t frame_toa_ms = loraTimeOnAirMs(
        frame_type == LORA_FRAME_SLOW ? SIZE_OF_LORA_SLOW : SIZE_OF_LORA_FAST,
        lora_sf, lora_bw_khz, lora_cr, config::LORA_PREAMBLE_LEN);

    // Hopping on a grid: a pass too far behind its grid point (a loop stall)
    // skips the point rather than send a frame the base station cannot take
    // without losing the next rocket's (lora_slot_follow::lateSkip, sized from
    // this frame's airtime, #2012).  The frame keeps its seq, and the hop
    // position counts periods, so the next one lands where the base station
    // expects it.
    if (hop_active_ && lora_slot_follow::lateSkip(lora_slot, now_ms, period_ms, frame_toa_ms))
    {
        ESP_LOGW("LORA", "[SLOT] pass %ld ms after its grid point: skipped it (hopping)",
                 (long)(int32_t)(now_ms - lora_slot.next_due_ms));
        lora_slot_follow::advanceGrid(lora_slot, now_ms, period_ms);
        return;
    }

    // LoRa region: no region, no transmission; a region with an hourly airtime
    // limit spaces the pad's frames and keeps a flight's worth in reserve.  A
    // held frame keeps its seq and its type, so the frame types stay on their
    // pattern and the base station sees no gap that was not on the air.
    if (!loraRegionTxGate(now_ms, frame_toa_ms))
    {
        loraRegionLogHeld(now_ms);
        return;
    }

    // Several-rocket hopping: the hop position counts transmit periods, not
    // frames that went out, so a held or late frame still lands where the
    // base station expects it (LoraHopSchedule.h).  Counted on every attempt,
    // hopping or not; the first one seeds a random starting step.
    if (!hop_stepper_.have_last) loraHopStepperSeed(&hop_stepper_, esp_random());
    const bool     had_last  = hop_stepper_.have_last;
    const uint32_t step_prev = hop_stepper_.step;
    loraHopStepperAttempt(&hop_stepper_, now_ms, period_ms);
    // On time (one period after the last attempt) the frame goes on the
    // channel the radio waited on, the one the last frame named, even if the
    // order changed since (a new channel set, cmd 15): the base station hears
    // it there and learns the new order from the channel it names.  Late by a
    // period or more, or early after a random phase: the schedule's channel
    // for this period, not the one the radio waited on.
    // After a listening turn on time is two periods, and the channel the last
    // frame named is not the one the radio waited on.
    const bool on_time = had_last && hop_stepper_.step == step_prev + (lora_listened ? 2u : 1u);
    const bool to_named = on_time && lora_listened;
    lora_listened = false;
    if (hop_active_ && (!on_time || to_named) &&
        hopRetarget(to_named ? lora_named_ch : loraHopStepperChannel(&hop_stepper_, hopOrder())) &&
        hop_fallback_state == HopFallbackState::NORMAL && !rendezvousOwnsRadio())
    {
        hop_needs_retune_ = !hopApplyRetune();
    }

    if (!buildLoRaPayload(payload, lora_tx_seq, frame_type, payload_len))
    {
        return;
    }
    // #2010/#2017: the time the frame goes, not the pass's start. Building it
    // once waited on the flight-log lock (ocStorageHealth); a frame stamped
    // with the earlier time put the next grid point too soon and told the
    // slot controller the frame went earlier than it did.
    const uint32_t send_ms = millis();
    if ((uint32_t)(send_ms - now_ms) > 20u)
    {
        ESP_LOGW("LORA", "[SLOT] frame build took %lu ms", (unsigned long)(send_ms - now_ms));
    }
    last_lora_tx_ms = send_ms;
    // A failed attempt uses up its grid point, as it uses up the period today.
    lora_slot_follow::advanceGrid(lora_slot, send_ms, period_ms);
    lora_in_rx_mode = false;  // Exiting RX for TX
    if (lora_comms.send(payload, payload_len))
    {
        lora_tx_ok++;
        lora_tx_order.onSent(frame_type);
        loraRegionTxRecord(send_ms, frame_toa_ms);

        // Transmit slots: remember when this seq went, so an uplink 82 that
        // names it can place the grid.  The seq that went on the wire (before
        // the ++ below), and only a frame the radio took: a failed send keeps
        // its seq for the retry.
        lora_slot_follow::onFrameSent(lora_slot, lora_tx_seq, send_ms,
                                      frame_type == LORA_FRAME_SLOW);

        // Persist the exact bytes that just went on the air as a LORA_MSG
        // (0xF1) record.  #850: that is now 55 B (FAST) or 27 B (SLOW), so
        // this logs payload_len, NOT sizeof(payload) — the buffer is sized for
        // the larger frame and a slow frame would otherwise be recorded with
        // 28 bytes of trailing zeros that every parser would read as data.  The type has always been in the wire format and
        // every decoder already knows it, but nothing had emitted it — so
        // the rocket log carried no evidence the radio had even keyed up,
        // and a lost base-station log meant the whole downlink measurement
        // was gone (2026-08-08 Kaua'i range test).  The frame carries `seq`,
        // so diffing the seq set logged here against the seq column in the
        // base station's lora_*.csv yields true per-packet loss without
        // needing both logs to survive.
        //
        // Logged AFTER send() returns true and BEFORE lora_tx_seq++, so the
        // record holds the seq actually transmitted, and a failed
        // startTransmit() leaves no record — the log is exactly what was
        // radiated, which is what makes the seq diff meaningful.
        //
        // Deliberately no timestamp field: the payload stays byte-identical
        // to what was radiated (MSG_EXPECTED_LEN accepts both frame sizes),
        // and the record's position between IMU frames dates it to
        // ~256 us — better than an OC timestamp could, since esp_timer here
        // is a different clock domain from the FC time_us that every other
        // log record carries.
        //
        // enqueueFrame() drops the frame when no session is open, so this
        // costs nothing off-session; on-session it averages (5x55 + 25)/6 = 50 B
        // plus 8 B of framing at LORA_TX_RATE_HZ (~116 B/s at 2 Hz, down from
        // 146).  Name beacons are still NOT logged — they are a third,
        // variable-length payload and carry no LoRaFrameHeader to dispatch on.
        {
            uint8_t lora_frame[MAX_FRAME];
            size_t  lora_frame_len = 0;
            if (TR_I2C_Interface::packMessage(LORA_MSG,
                                              payload, payload_len,
                                              lora_frame, sizeof(lora_frame),
                                              lora_frame_len))
            {
                if (logger.enqueueFrame(lora_frame, lora_frame_len)) lora_tx_logged++;
            }
        }

        // By the state the frame carries: the base station goes by that one.
        LoRaFrameHeader hdr;
        memcpy(&hdr, payload, sizeof(hdr));
        lora_listen_next = loraListenTurnFollows((uint8_t)((hdr.flags_state >> LORA_STATE_SHIFT) & 0x07u),
                                                 lora_tx_seq);
        lora_named_ch    = hdr.next_channel_idx;

        // Advance the seq AFTER a successful send — failed startTransmit()
        // means nothing went over the air, so the BS shouldn't see a gap.
        lora_tx_seq++;
    }
    else
    {
        lora_tx_fail++;
    }

    // This frame is done, sent or not: wait on the next period's channel,
    // retuned at the top of serviceLoRa once the TX is over (send() returns
    // when it starts).  Off-schedule frames (a rendezvous visit, a scan
    // pause) count periods like any other, so the schedule picks up on time
    // afterwards and the base station's prediction holds.
    if (hop_active_)
    {
        loraHopStepperFrameDone(&hop_stepper_);
        (void)hopRetarget(loraHopStepperNextChannel(&hop_stepper_, hopOrder()));
        if (hop_fallback_state == HopFallbackState::NORMAL) hop_needs_retune_ = true;
    }
}

// Send a LoRa name beacon so the base station can learn this rocket's name.
// Only sent during READY/PRELAUNCH (suppressed in flight to save airtime).
static uint32_t last_beacon_ms = 0;

static void sendLoRaBeacon()
{
    if (!config::USE_LORA_RADIO) return;
    if (lora_tx_disabled) return;   // "LoRa off" — the beacon is a transmit too

    // Beacon in any state EXCEPT INFLIGHT.  We used to gate on
    // READY/PRELAUNCH only, but that meant a rocket whose FlightComputer
    // was slow to report state (or never did, e.g. I2C hiccup) would
    // never advertise itself — leaving the base station's recovery
    // scanning forever (issue #71 field test).  INITIALIZATION beaconing
    // costs ~25 ms TOA every 2 s = < 2% duty, so the trade is trivial.
    // INFLIGHT is still suppressed: telemetry needs the airtime, and
    // we don't change channel mid-flight anyway.  Logic shared with
    // tests via shouldBeaconInState() in RocketComputerTypes.h.
    if (!shouldBeaconInState(latest_rocket_state)) return;

    // #150: no beacons while the hop schedule is running.  They would ride
    // hop channels the BS already follows (it knows this rocket by then),
    // and a beacon inside a dwell visit can blow the FCC occupancy budget
    // (at SF10/BW250 a single beacon pushes the visit ~50% over — see the
    // BeaconSuppressionDuringHopIsLoadBearing host test).  Rendezvous
    // visits and scan pauses still beacon — that's their purpose.
    if (hop_active_ && hop_fallback_state == HopFallbackState::NORMAL) return;

    const uint32_t now_ms = millis();
    if ((now_ms - last_beacon_ms) < 2000) return;
    // Transmit slots: a locked rocket's beacon waits for a SLOW frame (below).
    if (lora_slot.locked && !lora_slot.beacon_owed) return;
    if (!lora_comms.canSend()) return;

    // Beacon format: [0xBE][network_id][rocket_id][unit_name...], then behind
    // a NUL this board's unit ID (loraBeaconBuild, RocketComputerTypes.h): the
    // base station relays it so the apps know which board a rocket number is.
    //
    // #1147 item 4: the base station tells a beacon from telemetry purely by
    // LENGTH, so a 19-character name made the beacon exactly SIZE_OF_LORA_SLOW
    // (22 B) and it was parsed as a SLOW frame, failed the protocol-version
    // check on unit_name[2], and was logged as a firmware mismatch.  A rocket
    // named with 19 characters never appeared in the BS's list at all.  The
    // builder pads with NUL past any colliding length: the BS copies
    // rx_len - 3 bytes and NUL-terminates, so an embedded NUL just ends the
    // string early and every base station already in the field reads the same
    // name it always did.  The ID sits behind such a NUL for the same reason.
    uint8_t beacon[LORA_BEACON_MAX_LEN];
    const size_t beacon_len = loraBeaconBuild(beacon, sizeof(beacon), network_id, rocket_id,
                                              unit_name, unit_id_raw_set ? unit_id_raw : nullptr);
    if (beacon_len == 0) return;

    // Transmit slots: while locked, only right after a SLOW frame and only if
    // the beacon ends inside this rocket's slot.  A FAST frame (102 ms at
    // SF8/BW250) plus a beacon overflows the 166 ms slot into the next
    // rocket's; a SLOW frame (56 ms) plus a beacon fits.  Free-running: no say.
    const uint32_t beacon_toa_ms = loraTimeOnAirMs(beacon_len, lora_sf, lora_bw_khz,
                                                   lora_cr, config::LORA_PREAMBLE_LEN);
    if (!lora_slot_follow::beaconAllowed(lora_slot, now_ms, beacon_toa_ms, loraTxPeriodMs()))
    {
        return;
    }
    // LoRa region: the beacon is a transmission too (no region: none; an
    // airtime limit: it shares the meter with the telemetry).
    if (!loraRegionTxGate(now_ms, beacon_toa_ms, /*beacon=*/true))
    {
        return;
    }

    last_beacon_ms = now_ms;
    lora_in_rx_mode = false;
    if (lora_comms.send(beacon, beacon_len))
    {
        loraRegionTxRecord(now_ms, beacon_toa_ms);
    }
    lora_slot_follow::onBeaconSent(lora_slot);
}

// ==========================================================================
// SECTION: Config readback to the app
// ==========================================================================

// #398 item 3: config-readback used to send its 4 frames inline with a
// delay(50) between each — a ~235 ms loop_oc stall per readback (pad-only
// today, but a mid-flight app readback would stall telemetry that long).
// Instead the senders enqueue frames here and loop_oc drains ONE per pass,
// paced >= the 7.5-20 ms BLE connection interval so notify_data (which already
// retries on mbuf exhaustion) rarely has to. Enqueue and drain both run in
// loop_oc, so the ring needs no locking. sendConfigJSON no-ops when
// disconnected, so any frames still queued at disconnect drain out harmlessly.
// MUST exceed the connect burst, which sendCurrentConfig() enqueues in ONE
// synchronous pass before any drain runs: config, config_pyro,
// config_identity, fc_identity, imu_orient, guid_target, the four report
// frames (#915's three + config_tilt), config_pyro_lim behind config_pyro
// when a channel is in an ascent mode, and config_region = 12.  At the old cap of 8 the ninth
// enqueue evicted the oldest — the main "config" frame — and the app silently
// never received it.
// Raise this WITH the burst, or the drop is invisible except for one warning
// line on a console nobody is watching on the pad.  The report-dirty path
// (extras + config_pyro + config_pyro_lim = 6) could land in the SAME pass as
// a connect burst; sendCurrentConfig() clears the dirty flag so the two never
// stack.
static constexpr uint8_t  CFG_RB_CAP     = 16;
static constexpr uint32_t CFG_RB_PACE_MS = 20;   // >= negotiated max conn interval
static String   cfg_rb_queue[CFG_RB_CAP];
static uint8_t  cfg_rb_head  = 0;
static uint8_t  cfg_rb_count = 0;
static uint32_t cfg_rb_last_ms = 0;

static void enqueueConfigReadback(const String& json)
{
    if (json.length() == 0) return;
    if (cfg_rb_count >= CFG_RB_CAP)
    {
        // Backed up (app hammering readback faster than the pace). Drop the
        // oldest so the freshest snapshot still gets through.
        cfg_rb_head = (cfg_rb_head + 1) % CFG_RB_CAP;
        cfg_rb_count--;
        ESP_LOGW("CFG", "readback queue full — dropped oldest frame");
    }
    cfg_rb_queue[(cfg_rb_head + cfg_rb_count) % CFG_RB_CAP] = json;
    cfg_rb_count++;
}

// Drained once per loop_oc pass. Sends at most one frame per CFG_RB_PACE_MS so
// the loop never blocks on BLE backpressure.
static void serviceConfigReadbackQueue()
{
    if (cfg_rb_count == 0) return;
    const uint32_t now = millis();
    if ((uint32_t)(now - cfg_rb_last_ms) < CFG_RB_PACE_MS) return;
    ble_app.sendConfigJSON(cfg_rb_queue[cfg_rb_head]);
    cfg_rb_queue[cfg_rb_head] = String();   // release the String's heap buffer
    cfg_rb_head = (cfg_rb_head + 1) % CFG_RB_CAP;
    cfg_rb_count--;
    cfg_rb_last_ms = now;
}

// Publish the FC's relayed firmware version to the app as a compact "fc_identity"
// config message (#8 Phase 4). Kept separate from "config_identity" so it stays
// well under the BLE notify MTU (sendConfigJSON silently drops anything over
// MTU-3). Sent on connect (from sendCurrentConfig) and re-sent whenever the FC
// version changes mid-connection (after an FC OTA), so the app verifies the
// update / spots a rollback against the FC's own version, not the OC's.
static void sendFcIdentity()
{
    const char* fc_fw = fc_fw_version[0] ? fc_fw_version : "unknown";
    // #773 step 2: both boards' PROVISIONED revisions ride along. Empty stays
    // empty rather than becoming "unknown" — the app must be able to tell "this
    // board says it is a V9" from "this board has never been asked", and a
    // placeholder string would erase that difference.
    // The GNSS receiver the FC found rides along the same way: "" when none
    // (GNSS-absent, rescue mode, or an FC that does not say), never a guess.
    // Whether each image has confirmed itself (Phase 3): "oc_ok" always,
    // "fc_ok" only when the FC says; an absent key is an image that does not.
    const uint8_t fc_ota = fc_ota_state;
    const char* fc_ok =
        fc_ota == (uint8_t)board_identity::OtaState::Confirmed ? ",\"fc_ok\":1" :
        fc_ota == (uint8_t)board_identity::OtaState::Pending   ? ",\"fc_ok\":0" : "";
    char buf[192];
    snprintf(buf, sizeof(buf),
             "{\"type\":\"fc_identity\",\"fc_fw\":\"%s\","
             "\"fc_board\":\"%s\",\"oc_board\":\"%s\",\"fc_gnss\":\"%s\","
             "\"oc_ok\":%d%s}",
             fc_fw, fc_board_rev, oc_board_rev, gnssTypeName(fc_gnss_type),
             g_ota_confirmed ? 1 : 0, fc_ok);
    enqueueConfigReadback(String(buf));   // #398 item 3
    ESP_LOGI("CFG", "Queued fc_identity (fc_fw=%s fc_board=%s oc_board=%s fc_gnss=%s)",
             fc_fw,
             fc_board_rev[0] ? fc_board_rev : "unprovisioned",
             oc_board_rev[0] ? oc_board_rev : "unprovisioned",
             fc_gnss_type != GNSS_TYPE_NONE ? gnssTypeName(fc_gnss_type) : "none");
}

// Publish the FC's active board→rocket mounting orientation as its own
// compact config message.  Lets the app show "nose = -Z (auto)" before
// arming so a wrong auto-detect is caught while the rocket is still on
// the ground.  Sent on connect and whenever the FC reports a change
// (auto-detect re-orients on the pad; the status query repeats every
// poll, so changes surface within a cycle).  Kept tiny — sendConfigJSON
// drops anything over the BLE notify MTU.
static void sendImuOrientation()
{
    // #569: snapshot so code/mode/name come from ONE query generation (the
    // parser can preempt this function and overwrite last_query_cfg mid-read).
    const OutStatusQueryData q = snapshotQueryCfg();
    if (q.format_version < 3) return;  // pre-orientation FC
    // "set" is the user's SETTING (0xFF auto / manual code), distinct from
    // code/mode/name which describe what the FC is actively applying.
    // #915: "set" is the VEHICLE's setting when the FC has one of its own.
    // Reporting the OC's cache unconditionally was a lie waiting to happen —
    // reflash the OC alone and it would tell the app AUTO while the FC flew a
    // manual clocking out of its own NVS.
    bool orient_valid = false;
    const ConfigReportData orient_snap = snapshotConfigReport(&orient_valid);   // #1149 item 3
    const bool fc_remembers =
        orient_valid &&
        (orient_snap.flags & (1U << ConfigReportData::F_ORIENT_FROM_NVS)) != 0U;
    const uint8_t reported_set =
        fc_remembers ? orient_snap.imu_orient_setting : cfg_imu_orient;
    // "q" is the rotation the FC and the OC's own conversions apply, so the
    // app can turn lx/ly/lz back into the board's frame (imu_orient_message.h).
    char buf[ImuOrientMessage::kBufLen];
    ImuOrientMessage::format(buf, sizeof(buf), q.b2r_code, q.b2r_mode, orientCodeName(q.b2r_code),
                             reported_set, q.b2r_q);
    enqueueConfigReadback(String(buf));   // #398 item 3
    imu_orient_pub = ImuOrientMessage::published(q.b2r_code, q.b2r_mode, q.b2r_q);
    ESP_LOGI("CFG", "Queued imu_orient (%s, mode %u)",
             orientCodeName(q.b2r_code),
             (unsigned)q.b2r_mode);
}

// Publish the FC's flight-stabilization-target echo (#435) as its own compact config
// message.  This is the app's cmd-28 send confirmation: DriftCast captures
// the seq baseline before sending and confirms on seq-advance + rc + a
// lat/lon tolerance match.  Kept tiny per the fc_identity/imu_orient
// pattern — sendConfigJSON silently drops frames over MTU-3, so this must
// NEVER be folded into the big "config" frame.  6-decimal degrees keep the
// f32 echo's full precision (~0.11 m/digit at the equator).
static void sendGuidTarget()
{
    // #569: snapshot — seq/status/rc/lat/lon/alt must all come from the same
    // query generation, or a preempting parser memcpy could pair a new seq
    // with an old point (the app confirms cmd-28 sends on exactly this tuple).
    const OutStatusQueryData q = snapshotQueryCfg();
    if (q.format_version < 5) return;               // pre-#435 FC — the app
                                                    // treats absence as
                                                    // unsupported firmware
    char buf[144];
    snprintf(buf, sizeof(buf),
             "{\"type\":\"guid_target\",\"seq\":%u,\"st\":%u,\"rc\":%u,"
             "\"lat\":%.6f,\"lon\":%.6f,\"alt\":%d}",
             (unsigned)q.tgt_seq,
             (unsigned)q.tgt_status,
             (unsigned)q.tgt_last_rc,
             (double)q.tgt_lat_deg,
             (double)q.tgt_lon_deg,
             (int)q.tgt_alt_m);
    enqueueConfigReadback(String(buf));   // #398 item 3: paced drain
    guid_tgt_pub_seq    = q.tgt_seq;
    guid_tgt_pub_status = q.tgt_status;
    guid_tgt_pub_rc     = q.tgt_last_rc;
    ESP_LOGI("CFG", "Queued guid_target (seq=%u st=%u rc=%u)",
             (unsigned)q.tgt_seq,
             (unsigned)q.tgt_status,
             (unsigned)q.tgt_last_rc);
}

// #915: the settings the "config" frame never carried, published from the
// FC's own report so the app can SHOW and VERIFY them instead of displaying
// its own values it has no way to check.  Split across four frames for the
// same reason everything else here is kept small — sendConfigJSON silently
// drops anything over the BLE notify MTU, so a single fat frame would vanish
// without a trace.
//
// Emitted only once a report has landed.  Absence is the app's signal that
// this rocket cannot report them, which is exactly what pre-#915 firmware
// looks like — so the "can't verify" line stays correct on an old rocket
// instead of the app silently believing stale defaults.
static void sendConfigExtras()
{
    if (!fc_config_report_valid) return;
    // #1149 item 3: a COPY, not a reference to the live global — the parser
    // task can replace it between any two of the reads below.
    bool r_valid = false;
    bool has_flight_stabilization_tilt = false;
    bool has_rate_tilt = false;
    const ConfigReportData r = snapshotConfigReport(&r_valid, nullptr, nullptr, nullptr,
                                                    &has_flight_stabilization_tilt, nullptr, nullptr,
                                                    &has_rate_tilt);
    (void)r_valid;

    // 1) Servo trim 2-4, fin travel, fin layout.
    String j = "{\"type\":\"config_servo\"";
    j += ",\"sb2\":"; j += itos(r.servo.bias_us[1]);
    j += ",\"sb3\":"; j += itos(r.servo.bias_us[2]);
    j += ",\"sb4\":"; j += itos(r.servo.bias_us[3]);
    j += ",\"fmn\":"; j += fmtf(r.servo.fin_min_deg, 2);
    j += ",\"fmx\":"; j += fmtf(r.servo.fin_max_deg, 2);
    j += ",\"faz\":[";
    for (int i = 0; i < 4; ++i) {
        if (i) j += ",";
        j += fmtf(r.fin.azimuth_deg[i], 1);
    }
    j += "]";
    j += ",\"frv\":";  j += itos(r.fin.reverse_mask);
    j += ",\"frrv\":"; j += itos(r.fin.roll_reverse_mask);
    // The piezo is gone, but apps from before its removal reject a
    // config_servo frame without "snd" and would show the whole group as
    // unreported.  A constant false keeps them working; current apps ignore it.
    j += ",\"snd\":false";
    j += "}";
    enqueueConfigReadback(j);
    ESP_LOGI("CFG", "Queued config_servo readback (%u bytes)", (unsigned)j.length());

    // 2) The PN / station-keep parameters behind the flight stabilization on/off flag.
    String g = "{\"type\":\"config_guid\"";
    g += ",\"gng\":"; g += fmtf(r.flight_stabilization.nav_gain, 2);
    g += ",\"gma\":"; g += fmtf(r.flight_stabilization.max_accel_mps2, 1);
    g += ",\"gaf\":"; g += fmtf(r.flight_stabilization.accel_to_fin_deg, 2);
    g += ",\"gmf\":"; g += fmtf(r.flight_stabilization.max_fin_deg, 1);
    g += ",\"gms\":"; g += fmtf(r.flight_stabilization.min_speed_mps, 1);
    g += ",\"gcd\":"; g += itos(r.flight_stabilization.coast_delay_ms);
    g += ",\"gtm\":"; g += itos(r.flight_stabilization.target_mode);
    g += ",\"gte\":"; g += fmtf(r.flight_stabilization.target_e_m, 1);
    g += ",\"gtn\":"; g += fmtf(r.flight_stabilization.target_n_m, 1);
    g += ",\"gta\":"; g += fmtf(r.flight_stabilization.target_alt_m, 1);
    g += ",\"gkp\":"; g += fmtf(r.flight_stabilization.kp_pos_per_s2, 2);
    g += ",\"gkd\":"; g += fmtf(r.flight_stabilization.kd_vel_per_s, 2);
    g += ",\"glw\":"; g += itos(r.flight_stabilization.flight_stabilization_law);
    // The flight computer's own flight stabilization on/off, while it is up: what it will
    // fly.  The "config" frame's "ge" is this OC's copy -- its NVS from the
    // last cmd 32 until the FC's frames flow -- and the app used to show the
    // profile over both.  GTV Blue (2026-11-01) flew with flight stabilization off while
    // the app said on.  Absent with the rail off and from older OCs, which
    // the apps show as "unverified" (the camera's #1472 rule).
    if (pwr_pin_on) {
        g += ",\"gen\":"; g += r.flight_stabilization.enable ? "true" : "false";
    }
    g += "}";
    enqueueConfigReadback(g);
    ESP_LOGI("CFG", "Queued config_guid readback (%u bytes)", (unsigned)g.length());

    // 2b) The flight stabilization tilt-limit latch angles (cmd 65's tail), in a frame of
    // their own: config_guid is already ~170 bytes against a 182-byte notify
    // at the usual iPhone MTU, and two more keys would have it skipped
    // outright.  Only from a v5 report — an older FC has no limits to show
    // but its compiled ones, and the app keeps the rocket's for it.  Keep it
    // BEFORE config_roll: an older app takes the settings over when
    // config_roll lands, and a later config_tilt would miss it.  The rate and
    // tilt terms (cmd 65's tail at 53) ride it too, all four or none: without
    // them the FC does not have those terms.
    if (has_flight_stabilization_tilt) {
        String t = "{\"type\":\"config_tilt\"";
        t += ",\"gtlb\":"; t += fmtf(r.flight_stabilization_tilt.tilt_limit_boost_deg, 1);
        t += ",\"gtlc\":"; t += fmtf(r.flight_stabilization_tilt.tilt_limit_coast_deg, 1);
        if (has_rate_tilt) {
            t += ",\"gfs\":"; t += fmtf(r.rate_tilt.gain_fall_speed_x10 * 0.1f, 1);
            t += ",\"grd\":"; t += fmtf(r.rate_tilt.rate_damp_x10 * 0.1f, 1);
            t += ",\"gbt\":"; t += fmtf(r.rate_tilt.boost_tilt_x10 * 0.1f, 1);
            t += ",\"gpl\":"; t += fmtf(r.rate_tilt.fin_pulse_x10 * 0.1f, 1);
        }
        t += "}";
        enqueueConfigReadback(t);
        ESP_LOGI("CFG", "Queued config_tilt readback (%u bytes)", (unsigned)t.length());
    }

    // 3) The roll profile.  num_waypoints == 0 is a real answer ("rate-only"),
    // not an absent one — the app must be able to tell that from "this rocket
    // doesn't report waypoints", which is why the frame is sent either way.
    String w = "{\"type\":\"config_roll\",\"n\":";
    uint8_t n = r.roll.num_waypoints;
    if (n > MAX_ROLL_WAYPOINTS) n = MAX_ROLL_WAYPOINTS;   // corrupt/forward record
    w += itos(n);
    w += ",\"wp\":[";
    for (uint8_t i = 0; i < n; ++i) {
        if (i) w += ",";
        w += "["; w += fmtf(r.roll.waypoints[i].time_s, 2);
        w += ",";  w += fmtf(r.roll.waypoints[i].angle_deg, 1);
        w += "]";
    }
    w += "]}";
    enqueueConfigReadback(w);
    ESP_LOGI("CFG", "Queued config_roll readback (%u bytes, %u wp)",
             (unsigned)w.length(), (unsigned)n);
}

// #1472: the camera type the readback reports, and where it came from — the
// FC's live runtime_camera_type whenever the FC is up and its report carries
// one (v3), the OC's cache (what the phone last pushed, #1131) otherwise.
// Same test as the pyro readback below, for the same reasons.  The cache used
// to be the only answer, so a cmd 33 the FC never applied was reported as
// the rocket's camera, the apps adopted it into the profile, and "Send all"
// then wrote it to the FC.
struct CameraReadback
{
    uint8_t type;
    bool    from_fc;
    bool    fnv;   // FC-sourced only: the FC's type is a stored record
};
static CameraReadback cameraReadback()
{
    bool valid = false, has_camera = false;
    const ConfigReportData r = snapshotConfigReport(&valid, nullptr, &has_camera);
    CameraReadback c;
    c.from_fc = pwr_pin_on && valid && has_camera;
    c.type    = c.from_fc ? r.camera_type : cfg_camera_type;
    c.fnv     = c.from_fc &&
                (r.flags & (1U << ConfigReportData::F_CAMERA_FROM_NVS)) != 0U;
    return c;
}

// #1231: the deployment configuration readback.  Served from the FC's live
// config report whenever the FC is up and has sent one that carries it (a
// v2 report); the OC's own cache — what the phone last pushed, reloaded from
// NVS after a reboot (#1131) — stands in only with the rail off or under a
// pre-#1231 FC.  "src" tells the app which it got, so it can say when the
// tiles are NOT showing what the FC will fire on; "fnv" (FC-sourced only)
// whether the FC's copy is a stored record or the all-disabled default of a
// board that has never been told.
//
// pwr_pin_on is checked as well as the report's validity.  The OC resets on
// power-off, so a held report cannot normally outlive the FC that sent it,
// but the boot-time rail restore (#825) is one path where rail state and
// cache disagree for a moment — and "FC not running" must never be served
// as "FC confirms".
//
// Staging / air start: an ascent channel (p<n>m 2 or 3) also carries its tilt
// lockout, "p<n>t" (whole degrees), from the same source as the rest of the
// channel, and its delay to 0.01 s (a recovery channel's stays at 0.1). Only
// for ascent channels: the frame is already near the notify size, and a
// recovery channel has no use for one. An app that predates the ascent modes
// ignores the key.
static void sendPyroConfigReadback()
{
    bool valid = false, has_pyro = false, has_pyro_ascent = false;
    const ConfigReportData r = snapshotConfigReport(&valid, &has_pyro, nullptr, nullptr, nullptr,
                                                    &has_pyro_ascent);
    const bool from_fc = pwr_pin_on && valid && has_pyro;
    const PyroConfigData c = from_fc ? r.pyro : pyroCacheAsData();
    // A v5 FC has no tilt lockouts, and refuses every ascent mode: zero.
    const PyroAscentConfigData a = from_fc ? (has_pyro_ascent ? r.pyro_ascent : PyroAscentConfigData{})
                                           : pyroAscentCacheAsData();
    const uint8_t en[4]   = { c.ch1_enabled,       c.ch2_enabled,
                              c.ch3_enabled,       c.ch4_enabled };
    const uint8_t mode[4] = { c.ch1_trigger_mode,  c.ch2_trigger_mode,
                              c.ch3_trigger_mode,  c.ch4_trigger_mode };
    const float   val[4]  = { c.ch1_trigger_value, c.ch2_trigger_value,
                              c.ch3_trigger_value, c.ch4_trigger_value };
    String p = "{\"type\":\"config_pyro\"";
    static const char* PE_KEYS[4] = { "p1e", "p2e", "p3e", "p4e" };
    static const char* PM_KEYS[4] = { "p1m", "p2m", "p3m", "p4m" };
    static const char* PV_KEYS[4] = { "p1v", "p2v", "p3v", "p4v" };
    static const char* PT_KEYS[4] = { "p1t", "p2t", "p3t", "p4t" };
    for (int i = 0; i < 4; ++i) {
        const bool ascent = pyroTriggerIsAscent(mode[i]);
        p += ",\""; p += PE_KEYS[i]; p += "\":"; p += en[i] ? "true" : "false";
        p += ",\""; p += PM_KEYS[i]; p += "\":"; p += itos(mode[i]);
        p += ",\""; p += PV_KEYS[i]; p += "\":"; p += fmtf(val[i], ascent ? 2 : 1);
        if (ascent) {
            p += ",\""; p += PT_KEYS[i]; p += "\":"; p += itos(a.max_tilt_deg[i]);
        }
    }
    p += ",\"src\":\""; p += from_fc ? "fc" : "oc"; p += "\"";
    if (from_fc) {
        p += ",\"fnv\":";
        p += (r.flags & (1U << ConfigReportData::F_PYRO_FROM_NVS)) ? "true" : "false";
    }
    // #1472: the camera type rides this frame, with its OWN provenance keys
    // (a v2 FC reports pyro but not camera, so the two sources can differ).
    // Not a frame of its own: both apps decode an unrecognised "type" as a
    // TELEMETRY frame — every telemetry field is optional — so a new frame
    // type would reach any app that predates it as a blank telemetry frame
    // on every connect and every config change.  This frame already carries
    // FC/OC provenance, goes out on connect and on every report change, and
    // an older app ignores keys it does not know.
    const CameraReadback cam = cameraReadback();
    p += ",\"camt\":"; p += itos(cam.type);
    p += ",\"camsrc\":\""; p += cam.from_fc ? "fc" : "oc"; p += "\"";
    if (cam.from_fc) {
        p += ",\"camfnv\":"; p += cam.fnv ? "true" : "false";
    }
    p += "}";
    enqueueConfigReadback(p);   // #398 item 3
    ESP_LOGI("CFG", "Queued pyro config readback (%u bytes, from %s)",
             (unsigned)p.length(), from_fc ? "FC report" : "OC cache");
    // Its own line: the bench scripts pin the one above to end at "from ...)".
    ESP_LOGI("CFG", "Camera type readback: %s (from %s)",
             cameraTypeName(cam.type), cam.from_fc ? "FC report" : "OC cache");

    // Staging / air start: the rest of each ascent channel's limits (its
    // since-launch tilt "p<n>te", deg; its min height "p<n>h", m; its min
    // climb "p<n>c", m/s; delay until's predicted tilt "p<n>ut", deg, 0 =
    // off, and its max delay "p<n>um", s), from the same source as the frame above, in a
    // frame of their own: with them that one would pass 390 bytes, over the
    // notify size of some links, where it would not go at all.  Sent only
    // when a channel is in an ascent mode, so an app that predates it (which
    // reads an unknown type as a blank telemetry frame) never meets it on a
    // rocket with no ascent channel; and only when the source knows them: an
    // FC from before them sends no PYRO_ASCENT_REPORT_MSG, and what it flies
    // is then not this OC's to state.  Each value is what the channel flies,
    // a "not given" one read as before the settings (PyroConfigGate.h).
    bool lim_known = !from_fc;
    const PyroAscentLimitsData lim = from_fc ? snapshotFcPyroLimits(&lim_known) : cfg_pyro_limits;
    static const char* PTE_KEYS[4] = { "p1te", "p2te", "p3te", "p4te" };
    static const char* PH_KEYS[4]  = { "p1h",  "p2h",  "p3h",  "p4h"  };
    static const char* PC_KEYS[4]  = { "p1c",  "p2c",  "p3c",  "p4c"  };
    static const char* PUT_KEYS[4] = { "p1ut", "p2ut", "p3ut", "p4ut" };
    static const char* PUM_KEYS[4] = { "p1um", "p2um", "p3um", "p4um" };
    bool any_ascent = false;
    String q = "{\"type\":\"config_pyro_lim\"";
    for (int i = 0; i < 4; ++i) {
        if (!pyroTriggerIsAscent(mode[i])) continue;
        any_ascent = true;
        const PyroAscentLimits L = pyroAscentLimits(a, lim, i);
        q += ",\""; q += PTE_KEYS[i]; q += "\":"; q += itos(pyroAscentEverLimit(L));
        q += ",\""; q += PH_KEYS[i];  q += "\":"; q += fmtf(pyroAscentMinHeight(L), 1);
        q += ",\""; q += PC_KEYS[i];  q += "\":"; q += fmtf(pyroAscentMinClimb(L), 1);
        q += ",\""; q += PUT_KEYS[i]; q += "\":"; q += itos(L.until_tilt_deg);
        q += ",\""; q += PUM_KEYS[i]; q += "\":"; q += fmtf((float)L.until_max_ms * 1e-3f, 2);
    }
    q += ",\"src\":\""; q += from_fc ? "fc" : "oc"; q += "\"}";
    if (any_ascent && lim_known) {
        enqueueConfigReadback(q);
        ESP_LOGI("CFG", "Queued ascent limits readback (%u bytes, from %s)",
                 (unsigned)q.length(), from_fc ? "FC report" : "OC cache");
    }
}

// The LoRa region readback (lora-region-ble-protocol: lrg/lrs/lro/lrf/lrl/
// lra/lrd/lru/lrp/lrk), a frame of its own in the config burst. The battery
// type ("bty") rides in it.
static void sendLoraRegionReadback()
{
    String j = "{\"type\":\"config_region\"";
    {
        LoraRegionSource rsrc = LoraRegionSource::None;
        (void)loraRegionEffective(lora_region_latch, &rsrc);
        const LoraRegionProfile* rp = loraActiveRegion();
        j += ",\"lrg\":"; j += itos(g_lora_active_region);
        j += ",\"lrs\":"; j += itos((int)rsrc);
        j += ",\"lro\":"; j += itos(lora_region_latch.override_);
        j += ",\"lrp\":"; j += lora_pad_full_rate ? "true" : "false";
        if (lora_region_latch.have_lookup)
        {
            j += ",\"lrf\":"; j += itos(lora_region_latch.last_lookup);
        }
        if (rp != nullptr)
        {
            // The limit and the power of the link mode in force: hopping, the
            // hopping power (lhp); Fixed Channel, lora_tx_power (lpw).
            const bool hopping = hopModeEffective();
            j += ",\"lrl\":"; j += itos(loraRegionLimitDbm(rp, hopping));
            j += ",\"lra\":"; j += loraRegionTxAboveLimit(rp, hopping,
                                                         hopping ? hopTxDbmNow() : lora_tx_power)
                                     ? "true" : "false";
            // The hopping power (cmd 18) and whether it is the region's
            // maximum (true) or the user's pick; lpw stays the Fixed Channel
            // power. Here, not in the main frame, which is near the notify
            // limit.
            j += ",\"lhp\":"; j += itos(hopTxDbmNow());
            j += ",\"lhpa\":"; j += lora_hop_tx_picked_ ? "false" : "true";
            j += ",\"lrd\":"; j += itos(rp->duty_permille);
            // IREC: the saved channel this rocket starts on (absent: none, so
            // it starts on the region's rendezvous).
            if (loraKeptInForce(lora_kept))
            {
                char mhz[16];
                snprintf(mhz, sizeof(mhz), "%.3f", (double)lora_kept.mhz);
                j += ",\"lrk\":"; j += mhz;
            }
            // #2030: why the region in force still sends nothing (absent: it
            // sends). 1: the region needs listen before talk, which this
            // radio path cannot do; 2: a telemetry frame at this modulation
            // is longer than the region's longest send (Japan, 200 ms).
            const uint32_t frame_ms = loraTimeOnAirMs(SIZE_OF_LORA_FAST, lora_sf, lora_bw_khz,
                                                      lora_cr, config::LORA_PREAMBLE_LEN);
            const int held = lora_region_lbt_missing ? 1
                           : !loraRegionSendTimeOk(rp, frame_ms) ? 2 : 0;
            if (held != 0)
            {
                j += ",\"lrh\":"; j += itos(held);
            }
            if (rp->duty_permille > 0)
            {
                j += ",\"lru\":"; j += itos((int)loraAirtimeUsedMs(lora_airtime, millis()));
            }
        }
    }
    // What the pack is (cmd 88): 0 LiPo or Li-ion, 1 LiFePO4, -1 nobody has set
    // it on this board. Not a region key: it rides here because the main frame
    // has no room, and an app that predates it would show a frame type of its
    // own as blank telemetry (see config_pyro's camera keys). Absent from
    // firmware with no such setting, which the apps read as "this rocket cannot
    // change it".
    j += ",\"bty\":"; j += itos(cfg_battery_type_set ? (int)cfg_battery_type : -1);
    j += "}";
    enqueueConfigReadback(j);
}

static void sendCurrentConfig()
{
    // The whole burst re-states the FC report, so a re-publish the report
    // handler may have queued while nothing was connected is redundant now.
    // Cleared BEFORE the snapshots below: a report that changes after them
    // sets it again and goes out on the next pass.  Left set, the connect
    // pass would enqueue 11 + 6 frames against the 14-deep readback ring and
    // evict the main "config" frame (see CFG_RB_CAP).
    fc_config_report_dirty = false;
    // Likewise a re-publish for a new IMU limit: this burst states it.
    config_readback_dirty = false;

    // Split config into two smaller JSON messages to stay within MTU limits.
    // Message 1: servo/PID/LoRa config ("config" type)
    String j = "{\"type\":\"config\"";
    j += ",\"sb1\":"; j += itos(cfg_servo_bias1);
    j += ",\"shz\":"; j += itos(cfg_servo_hz);
    j += ",\"smn\":"; j += itos(cfg_servo_min);
    j += ",\"smx\":"; j += itos(cfg_servo_max);
    j += ",\"kp\":";  j += fmtf(cfg_pid_kp, 4);
    j += ",\"ki\":";  j += fmtf(cfg_pid_ki, 4);
    j += ",\"kd\":";  j += fmtf(cfg_pid_kd, 4);
    j += ",\"pmn\":"; j += fmtf(cfg_pid_min, 1);
    j += ",\"pmx\":"; j += fmtf(cfg_pid_max, 1);
    // #1708: the FC's own when its report is current, the OC's cache otherwise
    // (rollReadback, roll_readback_policy.h), and which: "sensrc" / "gssrc"
    // "fc" or "oc". The apps take only the FC's into the rocket's settings.
    const RollReadback rb_servo = rollReadback(ROLL_SET_SERVO);
    const RollReadback rb_gs    = rollReadback(ROLL_SET_GAIN_SCHED);
    j += ",\"sen\":"; j += rb_servo.on ? "true" : "false";
    j += ",\"sensrc\":"; j += rb_servo.from_fc ? "\"fc\"" : "\"oc\"";
    j += ",\"gs\":";  j += rb_gs.on ? "true" : "false";
    j += ",\"gssrc\":"; j += rb_gs.from_fc ? "\"fc\"" : "\"oc\"";
    j += ",\"ac\":";  j += cfg_use_angle_ctrl ? "true" : "false";
    j += ",\"rdly\":"; j += itos(cfg_roll_delay_ms);
    // Control-authority speed gate, m/s (0 = off, time delay only).
    j += ",\"rmspd\":"; j += fmtf(cfg_roll_min_speed, 1);
    // #253: roll-control gain readback (sentinels — rcap/kpang <=0, iwind <0 —
    // mean "firmware default"; the app keeps its local value in that case).
    j += ",\"rcap\":";  j += fmtf(cfg_rate_cap_dps, 1);
    j += ",\"kpang\":"; j += fmtf(cfg_kp_angle, 2);
    j += ",\"iwind\":"; j += fmtf(cfg_iwind_dps, 1);
    j += ",\"ge\":";  j += cfg_flight_stabilization_en ? "true" : "false";
    // #1472: the FC's type when it is reporting one, so an app that predates
    // config_pyro's "camsrc" still adopts what the FC will actually drive.
    // Current apps take the camera from config_pyro (which says where it came
    // from) and treat this key as unverified.
    j += ",\"camt\":"; j += itos(cameraReadback().type);
    // The setting as the FC flies it: brought within the limit its receiver
    // sets (8k Dynamic flies as 4k Dynamic with a mosaic-G5). The stored
    // setting is kept, for when the receiver no longer lowers the limit.
    j += ",\"irate\":"; j += itos(imuRateSettingClamp(cfg_imu_rate, imuRateMaxNow()));
    // #1485: the fastest IMU rate this board flies, with the receiver its FC
    // found and the GNSS log setting. Absent from older firmware, which the
    // apps read as 3840 (nothing older could do more).
    j += ",\"irmax\":"; j += itos(imuRateMaxNow());
    // The GNSS log setting (cmd 79): 0 detailed, 1 reduced. Absent from
    // firmware that has no such setting, which the apps read as "this rocket
    // cannot change it".
    j += ",\"glog\":"; j += itos(cfg_gnss_log);
#if TR_OC_ANTENNA_OFFSET
    // The GNSS antenna offset (cmd 81): 0 unknown or 1 measured, and the board
    // frame's mm (0 when unknown); "antsrc" "fc" when it is the FC's report,
    // "oc" when the cache stands in: until the FC has taken what was sent and
    // remembers a setting (antennaReadback). Absent from firmware with no such
    // setting, and from the Beetle's, whose FC keeps none: the apps then lock
    // the setting.
    const AntennaReadback ant = antennaReadback();
    j += ",\"antk\":"; j += itos(ant.cfg.known);
    j += ",\"antx\":"; j += itos(ant.cfg.x_mm);
    j += ",\"anty\":"; j += itos(ant.cfg.y_mm);
    j += ",\"antz\":"; j += itos(ant.cfg.z_mm);
    j += ",\"antsrc\":\""; j += ant.from_fc ? "fc" : "oc"; j += "\"";
#endif
    // LoRa settings
    j += ",\"lf\":";  j += fmtf(lora_freq_mhz, 3);   // #1155 item 9: 0.1 MHz hid a 902.25 -> "902.20" (channel centres end in .125/.25)
    j += ",\"lsf\":"; j += itos(lora_sf);
    j += ",\"lbw\":"; j += fmtf(lora_bw_khz, 0);
    j += ",\"lcr\":"; j += itos(lora_cr);
    j += ",\"lpw\":"; j += itos(lora_tx_power);
    // #106; the link mode in force, not the stored pick (hopModeEffective).
    j += ",\"lhd\":"; j += hopModeEffective() ? "false" : "true";
    // "LoRa off" mute.  Both apps decode it lenient-optional, so absence
    // means "firmware predates the feature", not "transmitting".
    j += ",\"ltxd\":"; j += lora_tx_disabled ? "true" : "false";
    // Transmit slots: locked to the base station's grid (RAM only, so false
    // after any reboot).  For bench checks; the apps do not read it yet.
    j += ",\"tsl\":"; j += lora_slot.locked ? "true" : "false";
    // #150: airtime-derived hop dwell for the current preset; 0 tells the
    // app hopping is unavailable at this modulation (option greys out).
    j += ",\"lhdw\":"; j += itos(currentHopDwell());
    j += "}";
    enqueueConfigReadback(j);   // #398 item 3: paced drain in loop_oc, no delay()
    ESP_LOGI("CFG", "Queued config readback (%u bytes)", (unsigned)j.length());

    // Message 1b: the LoRa region ("config_region" type).  Its own frame: the
    // main one is near the notify limit (a frame over the MTU is skipped
    // whole), and these keys would push a Mantis board's over it.
    sendLoraRegionReadback();
#if TR_OC_ANTENNA_OFFSET
    // Its own line, like the camera type's
    if (ant.cfg.known)
        ESP_LOGI("CFG", "GNSS antenna offset readback: board X %d, Y %d, Z %d mm (from %s)", (int)ant.cfg.x_mm,
                 (int)ant.cfg.y_mm, (int)ant.cfg.z_mm, ant.from_fc ? "FC report" : "OC cache");
    else
        ESP_LOGI("CFG", "GNSS antenna offset readback: unknown (from %s)", ant.from_fc ? "FC report" : "OC cache");
#endif

    // Message 2: pyro config ("config_pyro" type) — 4 channels, from the FC's
    // report when it can be (#1231), else the OC cache.
    sendPyroConfigReadback();

    // Message 3: device identity ("config_identity" type)
    const esp_app_desc_t* app_desc = esp_app_get_description();
    const char* fw_ver = (app_desc && app_desc->version[0]) ? app_desc->version : "unknown";
    // #1155 item 4: the name is operator-supplied; a '"' or '\\' in it made
    // this frame unparseable on both phones. Escaped (never truncated —
    // 2 * sizeof covers every byte escaping); cmd 40 also refuses such names.
    char un_esc[2 * sizeof(unit_name)];
    (void)tr_json::escapeInto(un_esc, sizeof(un_esc), unit_name);
    char id_buf[192];
    snprintf(id_buf, sizeof(id_buf),
             "{\"type\":\"config_identity\""
             ",\"uid\":\"%s\""
             ",\"un\":\"%s\""
             ",\"nid\":%u"
             ",\"rid\":%u"
             ",\"dt\":\"%s\""
             ",\"fw\":\"%s\"}",
             unit_id_hex, un_esc,
             (unsigned)network_id, (unsigned)rocket_id,
             config::DEVICE_TYPE,
             fw_ver);
    String id_json(id_buf);
    enqueueConfigReadback(id_json);   // #398 item 3
    ESP_LOGI("CFG", "Queued identity readback (%u bytes)", (unsigned)id_json.length());

    // Also push the relayed FC firmware version as its own small message (#8),
    // then the FC's board→rocket mounting orientation (pre-arm display), then
    // the flight-stabilization-target echo (#435 — covers connect AND cmd 20).  All
    // enqueue too, so the whole readback drains from loop_oc without blocking.
    sendFcIdentity();
    sendImuOrientation();
    sendGuidTarget();
    sendConfigExtras();   // #915
}

// BLE cmd 88. The next power sample, at most a second away, is judged by the
// new type. Refused in flight, so one flight's log and verdict have one type;
// the readback puts back what the rocket holds after any refusal.
static void applyBatteryType(uint8_t type)
{
    const bool in_flight = latest_rocket_state == INFLIGHT;
    if (!battery::valid(type) || in_flight)
    {
        ESP_LOGW("BLE", "battery type %u refused (%s)", (unsigned)type, in_flight ? "in flight" : "no such type");
        config_readback_dirty = true;
        return;
    }
    const bool changed = !cfg_battery_type_set || type != cfg_battery_type;
    cfg_battery_type     = type;
    cfg_battery_type_set = true;
    if (changed)
    {
        prefs.begin("battery", false);
        prefs.putUChar("type", cfg_battery_type);
        prefs.end();
    }
    ESP_LOGI("BLE", "battery type: %s%s", battery::name(type), changed ? "" : " (as it was)");
    if (type == battery::LIFEPO4 && !battery::startsOnLiFePO4(config::PACK_ON_V))
        ESP_LOGW("PWR", "this board's pack switch needs more than a LiFePO4 pack rests at: the battery reads bad");
}

// Cache servo config to NVS (mirrors what FlightComputer stores)
static void cacheServoConfig(const uint8_t* payload, size_t len)
{
    // The guard was `len < 14` — ServoConfigData's size BEFORE fin travel was
    // appended — while the memcpy below copies sizeof(sc) == 22.  A 14..21
    // byte frame therefore read up to 8 bytes past the end of the payload.
    // Nothing here consumes those bytes, so it never produced a wrong value,
    // but it is an out-of-bounds read on a buffer that arrives off the wire.
    if (len < sizeof(ServoConfigData)) return;
    ServoConfigData sc;
    memcpy(&sc, payload, sizeof(sc));

    // Biases are independent of the timing and are never refused, so they are
    // cached either way — the same split the FC's SERVO_CONFIG handler makes.
    cfg_servo_bias1 = sc.bias_us[0];
    prefs.begin("servo", false);
    prefs.putShort("b1", sc.bias_us[0]);

    // #1141 item 3, OUT-computer half.  The FC refuses a timing that is not a
    // servo timing, declines to persist it, and keeps running the previous
    // one.  This cache is what the cmd-20 readback reports and what BOTH apps
    // adopt on attach, so caching a refused value showed the operator a
    // configuration the flight computer was not using — and, because it went
    // to NVS right here, kept showing it across a power cycle while the FC
    // came back on the last good value.  Measured on the V9 bench 2026-09-12:
    // push hz=0, FC logs "timing REJECTED ... the previous timing stands" and
    // restores hz=56 after a rail cycle, while the readback said "shz":0
    // before AND after.  REJECT, never clamp — see ServoConfigGate.h.
    const ServoTimingRc t_rc = servoTimingRc(sc.hz, sc.min_us, sc.max_us);
    if (t_rc == SERVO_TIMING_OK)
    {
        cfg_servo_hz    = sc.hz;
        cfg_servo_min   = sc.min_us;
        cfg_servo_max   = sc.max_us;
        prefs.putShort("hz",  sc.hz);
        prefs.putShort("min", sc.min_us);
        prefs.putShort("max", sc.max_us);
    }
    prefs.end();

    if (t_rc == SERVO_TIMING_OK)
    {
        ESP_LOGI("CFG", "Servo config cached: bias=%d hz=%d min=%d max=%d",
            sc.bias_us[0], sc.hz, sc.min_us, sc.max_us);
    }
    else
    {
        ESP_LOGE("CFG", "Servo timing REJECTED (%s): hz=%d min=%d max=%d — not "
                        "cached, not saved. The readback keeps hz=%d min=%d "
                        "max=%d, which is what the FC is running.",
            servoTimingRcName(t_rc), sc.hz, sc.min_us, sc.max_us,
            cfg_servo_hz, cfg_servo_min, cfg_servo_max);
    }
}

// Cache PID config to NVS. True when cached; the caller relays it to the FC
// only then.
static bool cachePIDConfig(const uint8_t* payload, size_t len)
{
    if (len < 20) return false;
    PIDConfigData pc;
    memcpy(&pc, payload, sizeof(pc));
    // #1727, the OUT-computer half. The FC refuses a PID config that is not a
    // roll tune (a NaN, a negative gain, limits that do not straddle 0) and
    // keeps flying the previous gains. Refused here too, whole, as the roll
    // profile and the pyro config are: not cached (the cmd-20 readback, which
    // both apps adopt on attach) and not relayed. Relayed, it would replace a
    // good config still queued for the FC (the queue keeps one per command)
    // while this cache kept the good one, and the readback would show gains
    // the FC never got.
    const PidConfigRc rc = pidConfigRc(pc.kp, pc.ki, pc.kd, pc.min_cmd, pc.max_cmd);
    if (rc != PID_CONFIG_OK)
    {
        ESP_LOGE("CFG", "PID config REJECTED (%s): Kp=%.4f Ki=%.4f Kd=%.4f [%.1f,%.1f] — "
                        "not relayed, not cached, not saved. The readback keeps Kp=%.4f "
                        "Ki=%.4f Kd=%.4f [%.1f,%.1f].",
                 pidConfigRcName(rc), pc.kp, pc.ki, pc.kd, pc.min_cmd, pc.max_cmd,
                 cfg_pid_kp, cfg_pid_ki, cfg_pid_kd, cfg_pid_min, cfg_pid_max);
        return false;
    }
    cfg_pid_kp = pc.kp; cfg_pid_ki = pc.ki; cfg_pid_kd = pc.kd;
    cfg_pid_min = pc.min_cmd; cfg_pid_max = pc.max_cmd;
    prefs.begin("pid", false);
    prefs.putFloat("kp", pc.kp);
    prefs.putFloat("ki", pc.ki);
    prefs.putFloat("kd", pc.kd);
    prefs.putFloat("mn", pc.min_cmd);
    prefs.putFloat("mx", pc.max_cmd);
    prefs.end();
    ESP_LOGI("CFG", "PID config cached: Kp=%.4f Ki=%.4f Kd=%.4f [%.1f,%.1f]",
        pc.kp, pc.ki, pc.kd, pc.min_cmd, pc.max_cmd);
    return true;
}

// The PID cache and the gain-schedule flag from the OC's NVS ("pid": kp, ki,
// kd, mn, mx, gs -- what cachePIDConfig() and cmd 22 write). #1727: the five
// PID values are taken only together and only if the FC would take them
// (PidConfigGate.h); a stored set it would refuse (older firmware cached
// anything) keeps the values the cache holds, so the readback never serves
// gains the FC is not flying.
static void loadPidCache()
{
    prefs.begin("pid", false);
    const float kp = prefs.getFloat("kp", cfg_pid_kp);
    const float ki = prefs.getFloat("ki", cfg_pid_ki);
    const float kd = prefs.getFloat("kd", cfg_pid_kd);
    const float mn = prefs.getFloat("mn", cfg_pid_min);
    const float mx = prefs.getFloat("mx", cfg_pid_max);
    cfg_gain_sched = prefs.getBool("gs", cfg_gain_sched);
    prefs.end();
    const PidConfigRc rc = pidConfigRc(kp, ki, kd, mn, mx);
    if (rc == PID_CONFIG_OK)
    {
        cfg_pid_kp = kp; cfg_pid_ki = ki; cfg_pid_kd = kd;
        cfg_pid_min = mn; cfg_pid_max = mx;
    }
    else
    {
        ESP_LOGW("CFG", "NVS PID cache refused (%s): Kp=%.4f Ki=%.4f Kd=%.4f [%.1f,%.1f] — "
                        "keeping Kp=%.4f Ki=%.4f Kd=%.4f [%.1f,%.1f]",
                 pidConfigRcName(rc), kp, ki, kd, mn, mx,
                 cfg_pid_kp, cfg_pid_ki, cfg_pid_kd, cfg_pid_min, cfg_pid_max);
    }
}

// Cache roll control config to NVS
static void cacheRollControlConfig(const uint8_t* payload, size_t len)
{
    // Accept the legacy 16-byte payload (an app built before the speed gate)
    // as well as the full struct; the missing tail means "gate off".  memcpy
    // reads whole fields, so zero-fill first and copy only what arrived.
    if (len < ROLL_CTRL_CONFIG_LEN_V1) return;
    RollControlConfigData rc = {};
    memcpy(&rc, payload, (len < sizeof(rc)) ? len : sizeof(rc));
    cfg_use_angle_ctrl = (rc.use_angle_control != 0);
    cfg_roll_delay_ms  = rc.roll_delay_ms;
    // Mirror the FC's apply rule so the readback echoes what the FC kept: a
    // negative or out-of-range value is garbage and leaves the cache alone.
    if (rc.roll_min_speed_mps >= 0.0f && rc.roll_min_speed_mps <= 300.0f)
        cfg_roll_min_speed = rc.roll_min_speed_mps;
    // #253: cache the gains too so the config readback echoes what was pushed
    // (sentinels — cap/kp <=0, iwind <0 — mean "firmware default", matching
    // the FC's apply semantics).
    cfg_rate_cap_dps = rc.kp_angle_rate_cap_dps;
    cfg_kp_angle     = rc.kp_angle;
    cfg_iwind_dps    = rc.integral_sep_threshold_dps;
    prefs.begin("roll", false);
    prefs.putBool("ac", cfg_use_angle_ctrl);
    prefs.putUShort("rdly", cfg_roll_delay_ms);
    prefs.putFloat("rmspd", cfg_roll_min_speed);
    prefs.putFloat("rcap", cfg_rate_cap_dps);
    prefs.putFloat("kpang", cfg_kp_angle);
    prefs.putFloat("iwind", cfg_iwind_dps);
    prefs.end();
    ESP_LOGI("CFG", "Roll control cached: angle_ctrl=%s delay=%u ms minspd=%.1f rcap=%.1f kpang=%.2f iwind=%.1f",
        cfg_use_angle_ctrl ? "ON" : "OFF", (unsigned)cfg_roll_delay_ms,
        (double)cfg_roll_min_speed,
        (double)cfg_rate_cap_dps, (double)cfg_kp_angle, (double)cfg_iwind_dps);
}

// Apply the "LoRa off" transmit mute (BLE cmd 68 / uplink cmd 68 both land
// here so the two transports cannot diverge).  Desired-state, not a toggle:
// `want_disabled` is what the operator asked for, and a repeat of the same
// value is a no-op rather than an inversion — a retried uplink must not
// silence a rocket the first copy already un-silenced.
//
// Returns true when the request was honoured (including the already-there
// case); false when it was refused because the rocket is airborne.
static bool applyLoRaTxMute(bool want_disabled, const char* src)
{
    if (!loraTxMuteChangeAllowed(want_disabled, latest_rocket_state))
    {
        ESP_LOGW("LORA", "%s LoRa TX mute REFUSED: rocket INFLIGHT — muting an "
                         "airborne rocket would drop the only tracking link it has",
                 src);
        return false;
    }
    if (want_disabled == lora_tx_disabled)
    {
        ESP_LOGI("LORA", "%s LoRa TX already %s", src,
                 lora_tx_disabled ? "OFF (muted)" : "ON");
        return true;
    }

    lora_tx_disabled = want_disabled;
    prefs.begin("lora", false);
    prefs.putUChar("txdis", lora_tx_disabled ? 1 : 0);
    prefs.end();
    if (lora_tx_disabled) loraSlotUnlock("LoRa muted");

    // Re-evaluate the hop schedule against the new mute: muting takes the
    // ON→OFF branch (radio back to lora_freq_mhz, rendezvous visit unwound),
    // un-muting restarts hopping if the rocket's state and link mode want it.
    updateHopFromState(latest_rocket_state);

    // Echo to a directly-connected app.  Matters most on the UPLINK path: the
    // base station can un-mute a rocket the phone is also connected to, and
    // without this the app's toggle would keep claiming the radio is off.
    // No-ops harmlessly when nothing is connected.
    sendCurrentConfig();

    ESP_LOGW("OC", "[LORA] Transmit %s (%s) — %s",
             lora_tx_disabled ? "MUTED" : "UNMUTED", src,
             lora_tx_disabled
                 ? "no telemetry, no beacon, no hopping; still listening for uplink"
                 : "telemetry and beacon resume");
    return true;
}

// ==========================================================================
// SECTION: LoRa uplink command handling
// ==========================================================================

// Uplink 82: the base station's transmit grid for this rocket (see
// lora_slot_follow_policy.h and LORA_CMD_TX_SLOT_ADJUST).  Payload
// [ref_seq u16 LE][delta_ms i16 LE]; delta LORA_TX_SLOT_RELEASE releases.
static void applyTxSlotAdjust(const uint8_t* payload, uint8_t target_rid)
{
    uint16_t ref_seq = 0;
    int16_t  delta_ms = 0;
    lora_slot_follow::decodeAdjust(payload, ref_seq, delta_ms);
    const bool release = (delta_ms == LORA_TX_SLOT_RELEASE);

    if (!lora_slot_follow::adjustAddressedToUs(target_rid, rocket_id, delta_ms))
    {
        // Only reachable as a broadcast (the RX filter drops other rids): a
        // grid names one rocket's frame, so it is never for everyone.
        ESP_LOGW("LORA", "[SLOT] broadcast adjust ignored (ref_seq=%u delta=%d): "
                         "only a release may be broadcast",
                 (unsigned)ref_seq, (int)delta_ms);
        return;
    }
    // Slots need the transmitter on; a mute also unlocks, so a lock here
    // would only be undone by the next one.
    if (!release && lora_tx_disabled)
    {
        ESP_LOGW("LORA", "[SLOT] adjust ignored (ref_seq=%u delta=%d): LoRa transmit muted",
                 (unsigned)ref_seq, (int)delta_ms);
        return;
    }
    // Hop mode keeps the grid (several-rocket hopping, decided 2026-12-10):
    // the base station retunes to each rocket's channel in that rocket's slot.

    const uint32_t now_ms = millis();
    const lora_slot_follow::AdjustOutcome o = lora_slot_follow::applyAdjust(
        lora_slot, ref_seq, delta_ms, now_ms, last_lora_tx_ms, loraTxPeriodMs());
    switch (o.result)
    {
    case lora_slot_follow::AdjustResult::Locked:
        ESP_LOGI("LORA", "[SLOT] adjust ref_seq=%u delta=%d ms -> phase shift %+ld ms, "
                         "next frame in %ld ms (%s)",
                 (unsigned)ref_seq, (int)delta_ms, (long)o.shift_ms,
                 (long)(int32_t)(o.next_due_ms - now_ms),
                 o.was_locked ? "still locked" : "LOCKED to the base station's grid");
        break;
    case lora_slot_follow::AdjustResult::Released:
        ESP_LOGI("LORA", "[SLOT] release (rid %u) -> unlocked, free-running, a frame every %u ms",
                 (unsigned)target_rid, (unsigned)loraTxPeriodMs());
        // A release is also how the base station breaks up rockets it hears
        // colliding, so every one draws a new phase, locked or not.
        loraRandomizeTxPhase("release");
        break;
    case lora_slot_follow::AdjustResult::AlreadyFree:
        ESP_LOGI("LORA", "[SLOT] release (rid %u): already free-running", (unsigned)target_rid);
        loraRandomizeTxPhase("release");
        break;
    case lora_slot_follow::AdjustResult::RefNotFound:
        ESP_LOGW("LORA", "[SLOT] adjust ignored: ref_seq=%u not among the last %u frames "
                         "(now at seq %u) -- the base station re-sends",
                 (unsigned)ref_seq, (unsigned)lora_slot_follow::kRingSize,
                 (unsigned)lora_tx_seq);
        break;
    }
}

// Make a channel + modulation the rocket's session config, the one it returns
// to after a rendezvous visit and reports to the app.  The caller has already
// put the radio on it.  Shared by uplink cmd 10 and the slow-rendezvous
// "base station is on rendezvous" adoption (rocketAdoptRendezvousOnUplink) so
// the two cannot drift: RAM copy, NVS, the skip-mask rule, the RTC session
// stamp and the slot unlock all move together.
// base_listens: the base station that asked for it knows listening turns.
static void loraCommitSessionConfig(float freq_mhz, float bw_khz, uint8_t sf,
                                    uint8_t cr, int8_t tx_power, bool base_listens = false)
{
    lora_base_listens = base_listens;
    const float old_bw = lora_bw_khz;
    lora_freq_mhz = freq_mhz;
    lora_bw_khz   = bw_khz;
    lora_sf        = sf;
    lora_cr        = cr;
    lora_tx_power  = tx_power;

    prefs.begin("lora", false);
    prefs.putFloat("freq",  lora_freq_mhz);
    prefs.putFloat("bw",    lora_bw_khz);
    prefs.putUChar("sf",    lora_sf);
    prefs.putUChar("cr",    lora_cr);
    prefs.putChar("txpwr",  lora_tx_power);
    // BW change invalidates the channel-set skip-mask (#40/#41
    // phase 3): the mask is sized for the OLD hop table.  The
    // BS will re-push after its own state settles + a new scan.
    if (old_bw != lora_bw_khz)
    {
        skip_mask_n_        = 0;
        channel_set_bw_khz_ = 0.0f;
        for (size_t i = 0; i < LORA_SKIP_MASK_MAX_BYTES; i++) skip_mask_[i] = 0;
        chset_save_owed_    = false;
        prefs.remove("chset_n");
        prefs.remove("chset_bw");
        prefs.remove("chset_mask");
        ESP_LOGI("LORA", "UPLINK [CHSET] BW changed — skip-mask invalidated");
    }
    prefs.end();

    // #1147 item 7: this is the session channel the BS is on.  Stamp it in
    // RTC memory so an in-flight reboot resumes here instead of on the
    // rendezvous preset the BS is not listening on.
    loraSessionRtcStore(lora_freq_mhz, lora_sf, lora_bw_khz,
                        lora_cr, lora_tx_power, lora_base_listens);

    // The caller put the radio on this config at tx_power; the hop state
    // (hopping, or the power rule for the link mode in force) may want another
    // channel or power, which the next retune applies.
    hop_needs_retune_ = true;

    // A new modulation changes every frame's airtime: the slots the
    // base station laid out no longer hold until it re-measures.
    loraSlotUnlock("LoRa session config changed");
}

// #2014: save the cmd-15 list to NVS, once nothing is in flight. Runs on
// loop_oc: from the cmd-15 handler on the ground, and every pass otherwise,
// so a list taken in flight is saved after it.
static void serviceChannelSetSave()
{
    if (!chset_save_owed_ || freq_locked_for_flight) return;
    chset_save_owed_ = false;
    const size_t mask_bytes = (size_t)(skip_mask_n_ + 7) / 8;
    // Persist (rdv_mhz no longer stored — see #105 / NVS schema v3)
    Preferences p;
    if (p.begin("lora", false))
    {
        p.putUChar("chset_n", skip_mask_n_);
        p.putFloat("chset_bw", channel_set_bw_khz_);
        p.putBytes("chset_mask", skip_mask_, mask_bytes);
        p.end();
    }
}

// A servo test, a ground test or a simulation that waited too long for this
// loop is not started. One gate for LoRa and Bluetooth: a simulation whose
// config was refused must not start on either.
static StartCommandAgePolicy::Gate start_command_gate;

// Why the gate refused a command that waited age_ms, for the log.
static const char* refusedStartReason(uint32_t age_ms)
{
    return (age_ms > StartCommandAgePolicy::kMaxAgeMs) ? "too late to run"
                                                       : "a simulation needs a new config after a refusal";
}

// age_ms: how long the frame can have waited here for this loop, at most.
static void processUplinkCommand(uint8_t cmd, const uint8_t* payload, size_t payload_len,
                                 uint8_t target_rid, uint32_t age_ms)
{
    ESP_LOGI("LORA", "UPLINK RX cmd=%u payload_len=%u", cmd, (unsigned)payload_len);

    // #383: the FC skips I2C polls during INFLIGHT, so camera/logging
    // commands are undeliverable mid-flight. The old path flipped
    // camera_recording_requested immediately — the downlink then reported a
    // state change that never happened, and the stale command fired on the
    // ground after landing. Refuse honestly instead (per design decision);
    // the operator re-sends after landing if still wanted.
    // cmd 28 (#435) joins the list: a flight stabilization point queued mid-flight would
    // be delivered after landing and refused by the FC's state gate — but the
    // LoRa path has no echo (#285, blind fire-and-retry), so refusing here is
    // the only honest answer.
    // cmds 35/36 (pyro cont test / TEST-FIRE via BS relay) join too: queued
    // mid-flight they would deliver at landing — a delayed FIRE pulse (or a
    // cont test's momentary ARM) firing on the ground while the recovery crew
    // walks up is exactly the stale-command hazard this gate refuses. The
    // FC's own lockout gate is the second layer, not a reason to skip this.
    // cmd 7 (#1113) joins with a carve-out, see simStopIsStrayInflight(): a
    // sim Stop during a real flight would end the log now and re-arm the
    // flight side at touchdown; a sim flight stays stoppable.
    // #1130: 5 and 6 (simulation start/stop) belong on this list too. A sim
    // START uplinked during a REAL flight is accepted, queued, and delivered on
    // the FC's first post-landing poll, where it resets the flight state — the
    // #317 terminal-LANDED lockout is exactly what that must not do. cmd 7's
    // own stray-stop case is handled by simStopIsStrayInflight() (#1113).
    // #1147 items 8/9: membership now lives in InflightRefusalPolicy so the BLE
    // dispatch applies the SAME list. It was extended once already (#1130 added
    // 5 and 6) and only this site moved.
    if ((InflightRefusalPolicy::refusedInflight(cmd) &&
         latest_rocket_state == INFLIGHT) ||
        (cmd == 7 && simStopIsStrayInflight()))
    {
        uplink_inflight_refusals++;
        ESP_LOGW("LORA", "UPLINK cmd=%u refused: rocket INFLIGHT (undeliverable"
                         " until landing; %lu refused so far)",
                 cmd, (unsigned long)uplink_inflight_refusals);
        return;
    }

    // #1724: the pyro continuity test and test fire act on this rocket's
    // channels only when the uplink names this rocket, never on a broadcast.
    if (UplinkAddressPolicy::refuseOnRocket(cmd, target_rid, rocket_id))
    {
        ESP_LOGW("LORA", "UPLINK cmd=%u refused: addressed to rid %u, not this "
                         "rocket (%u); a pyro test must name one rocket (#1724)",
                 cmd, (unsigned)target_rid, (unsigned)rocket_id);
        return;
    }

    // Nor when it may have waited in the radio's inbox while this loop was busy,
    // say with a file for a phone (PyroTestAgePolicy.h). Refused here, before
    // the duplicate window of cmd 36 opens, so the next repeat of the same
    // command counts if it comes fresh.
    if (PyroTestAgePolicy::refuseOnArrival(cmd, age_ms))
    {
        ESP_LOGW("LORA", "UPLINK cmd=%u CH%u refused: it may have waited %lu ms (limit %lu)",
                 cmd, (unsigned)(payload_len >= 1 ? payload[0] : 0U), (unsigned long)age_ms,
                 (unsigned long)PyroTestAgePolicy::kMaxAgeMs);
        return;
    }

    // The same for a servo test and a simulation. Their stops always pass.
    if (start_command_gate.refuseUplink(cmd, age_ms))
    {
        ESP_LOGW("LORA", "UPLINK cmd=%u refused, it may have waited %lu ms: %s",
                 cmd, (unsigned long)age_ms, refusedStartReason(age_ms));
        return;
    }

    if (cmd == 1)
    {
        // Camera: payload[0] = desired state (1 = on, 0 = off).
        // Payload makes retries idempotent (won't toggle back and forth).
        // Falls back to toggle if no payload (legacy compat).
        bool want_on = (payload_len >= 1) ? (payload[0] != 0)
                                          : !camera_recording_requested;
        if (want_on && cameraCloseHeld())
        {
            ESP_LOGW("LORA", "UPLINK Camera START refused: a power-off or reboot is "
                             "waiting for the camera to close its file (#1708)");
        }
        else if (want_on != camera_recording_requested || !camera_state_known)
        {
            camera_state_known = true;   // #825: see the BLE cmd-1 twin
            camera_recording_requested = want_on;
            setPendingCommand(want_on ? CAMERA_START : CAMERA_STOP);
            ESP_LOGI("LORA", "UPLINK Camera %s", want_on ? "START" : "STOP");
        }
        else
        {
            ESP_LOGI("LORA", "UPLINK Camera already %s, ignoring",
                          want_on ? "ON" : "OFF");
        }
    }
    else if (cmd == 23)
    {
        // Logging: payload[0] = desired state (1 = start, 0 = stop).
        // Payload makes retries idempotent (won't toggle back and forth).
        // Falls back to toggle if no payload (legacy compat).
        bool want_on = (payload_len >= 1) ? (payload[0] != 0)
                                          : !logger.isLoggingActive();
        if (want_on && !logger.isLoggingActive())
        {
            // Mirror the BLE cmd 23 start path: prepareLogFile opens the sink
            // session (file_open=true so enqueueFrame accepts frames) and
            // flightlogBeginFlight allocates the TR_FlightLog block range.
            // startLogging alone would flip logging_active without either, so
            // every incoming frame would be rejected at enqueue and the flight
            // would never land on NAND (#72).
            logger.prepareLogFile();
            flightlogBeginFlight();
            logger.startLogging();
            ESP_LOGI("LORA", "UPLINK Logging started");
        }
        else if (!want_on && logger.isLoggingActive())
        {
            logger.endLogging();
            flightlogEndFlight();
            ESP_LOGI("LORA", "UPLINK Logging stopped");
        }
        else
        {
            ESP_LOGI("LORA", "UPLINK Logging already %s, ignoring",
                          want_on ? "ON" : "OFF");
        }
    }
    else if (cmd == 24 && payload_len >= sizeof(ServoTestAnglesData))
    {
        // Servo test angles: relay to FlightComputer via I2C
                setPendingCommandWithConfig(SERVO_TEST_PENDING, SERVO_TEST_MSG, payload, sizeof(ServoTestAnglesData));
        ESP_LOGI("LORA", "UPLINK Servo test angles queued");
    }
    else if (cmd == 25)
    {
        // Servo test stop
        setPendingCommand(SERVO_TEST_STOP);
        ESP_LOGI("LORA", "UPLINK Servo test stop");
    }
    else if (cmd == 35 && payload_len >= 1)
    {
        // Pyro continuity test via BS relay — same handling as BLE cmd 35.
        // No duplicate suppression: the BS retry train just re-runs the
        // momentary arm→read→disarm, which keeps the reading fresh.
        uint8_t ch = payload[0];
        if (ch < 1 || ch > 4) {
            ESP_LOGW("LORA", "UPLINK Pyro continuity test: invalid channel %u", ch);
        } else if (!pwr_pin_on) {
            // Rail-off refusal, same as the cmd 36 branch below: the #366
            // queue would HOLD this and deliver the momentary ARM pulse at
            // the next power-on. Like all LoRa refusals this can only log —
            // there is no uplink feedback channel (#285 blind fire-and-retry).
            ESP_LOGW("LORA", "UPLINK Pyro continuity test CH%u refused: FC rail"
                             " off (queued arm pulse would deliver at power-on)", ch);
        } else {
            setPendingCommandWithConfig(PYRO_CONT_TEST, PYRO_CONT_TEST, &ch, 1, age_ms);
            ESP_LOGI("LORA", "UPLINK Pyro continuity test CH%u", ch);
        }
    }
    else if (cmd == 36 && payload_len >= 1)
    {
        // Pyro TEST-FIRE via BS relay — the LoRa half of the stand-back pyro
        // test (app → BS cmd 50 → here), so the operator can keep LoRa
        // distance from a live charge instead of BLE distance.
        //
        // Rail-off refusal: the FC command queue HOLDS while the rail is off
        // and drains on power-up (#366) — a fire queued now would pulse the
        // channel whenever someone next powers the FC, minutes or hours
        // later, with no telemetry telling the LoRa operator the rail was
        // even off. Same undeliverable-command philosophy as the #383
        // INFLIGHT gate above: refuse honestly, don't queue a latent fire.
        //
        // Dedup: the uplink is blind fire-and-retry with no sequence number,
        // so one FIRE tap arrives as up to UPLINK_RETRIES identical packets,
        // and each would queue a full ARM→pulse→disarm. Worst-case train
        // span is ~11 s: 7 inter-retry gaps × (100 ms pacing + the TX-window
        // gate's 1.5 s max_defer, which re-arms per attempt — bs_uplink_
        // txwin.h / serviceUplink). 13 s covers that with margin while
        // staying under the fastest deliberate re-test of the same channel
        // (5 s recording + 10 s countdown ≈ 15 s away at minimum). A base
        // station that knows PyroTestAgePolicy.h stops the train after 3 s
        // (kRelayMaxAgeMs); one that does not could hold it past this window.
        static uint32_t last_fire_uplink_ms = 0;
        static uint8_t  last_fire_uplink_ch = 0;
        constexpr uint32_t kFireDedupWindowMs = 13000;
        uint8_t ch = payload[0];
        if (ch < 1 || ch > 4) {
            ESP_LOGW("LORA", "UPLINK Pyro test fire: invalid channel %u", ch);
        } else if (!pwr_pin_on) {
            ESP_LOGW("LORA", "UPLINK Pyro test fire CH%u refused: FC rail off "
                             "(queued fire would deliver at next power-on)", ch);
        } else if (packRefusesFireTest()) {
            ESP_LOGW("LORA", "UPLINK Pyro test fire CH%u refused: pack over %.1f V, 2S only",
                     ch, (double)PackOvervoltage::kOverV);
        } else if (ch == last_fire_uplink_ch && last_fire_uplink_ms != 0 &&
                   (millis() - last_fire_uplink_ms) < kFireDedupWindowMs) {
            ESP_LOGI("LORA", "UPLINK Pyro test fire CH%u: duplicate retry ignored", ch);
        } else {
            last_fire_uplink_ch = ch;
            last_fire_uplink_ms = millis();
            setPendingCommandWithConfig(PYRO_FIRE_TEST, PYRO_FIRE_TEST, &ch, 1, age_ms);
            ESP_LOGI("LORA", "UPLINK Pyro test fire CH%u", ch);
        }
    }
    else if (cmd == 28 && payload_len >= sizeof(FlightStabilizationPointData))
    {
        // Drift-Cast flight stabilization point (#435) relayed via base station (BS cmd
        // 50 wrap).  Frame math: uplink [0xCA][nid][rid][ch][cmd][len] + 20 B
        // payload = 26 B, exactly inside the 32-byte RX buffer — this is why
        // cmd 28 is uplink-viable where the 45-byte FlightStabilizationConfigData is not
        // (#383 note above).  NO acceptance feedback reaches the BS/app over
        // LoRa; operators must verify by direct connection before flight.
        setPendingCommandWithConfig(FLIGHT_STABILIZATION_POINT_PENDING, FLIGHT_STABILIZATION_POINT_MSG,
                                    payload, sizeof(FlightStabilizationPointData));
        ESP_LOGI("LORA", "UPLINK Flight Stabilization point queued");
    }
    else if (cmd == 5 && payload_len >= 12)
    {
        // Sim config: relay to FlightComputer via I2C
        SimConfigData sim_cfg;
        float mass_g;
        memcpy(&mass_g,              payload + 0, 4);
        memcpy(&sim_cfg.thrust_n,    payload + 4, 4);
        memcpy(&sim_cfg.burn_time_s, payload + 8, 4);
        sim_cfg.mass_kg = mass_g / 1000.0f;
        sim_cfg.descent_rate_mps = 0.0f;
        if (payload_len >= 16) {
            memcpy(&sim_cfg.descent_rate_mps, payload + 12, 4);
        }
                setPendingCommandWithConfig(SIM_CONFIG_PENDING, SIM_CONFIG_MSG, &sim_cfg, sizeof(sim_cfg));
        ESP_LOGI("LORA", "UPLINK Sim config queued: mass=%.0fg thrust=%.1fN burn=%.1fs descent=%.1fm/s",
                      (double)mass_g, (double)sim_cfg.thrust_n,
                      (double)sim_cfg.burn_time_s, (double)sim_cfg.descent_rate_mps);
    }
    else if (cmd == 6)
    {
        setPendingCommand(SIM_START_CMD);
        ESP_LOGI("LORA", "UPLINK Sim start queued for FlightComputer");
    }
    else if (cmd == 7)
    {
        flightlogEndIfLogged("uplink sim Stop");
        setPendingCommand(SIM_STOP_CMD);
        ESP_LOGI("LORA", "UPLINK Sim stop queued for FlightComputer");
    }
    else if (cmd == 10 && payload_len >= 11)
    {
        // LoRa reconfiguration via uplink: [freq:4f][bw:4f][sf:1][cr:1][txpwr:1],
        // and since 2026-12-28 [flags:1] (LORA_SESSION_FLAGS_AT)

        // Reject reconfigures while the link is "committed" — either
        // freq-locked for flight (issue #71) or actively hopping
        // (#40 / #41).  Either case, changing modulation underneath the
        // hop state machine would desynchronise the channel set on the
        // two sides; the user must drop back to READY first.
        if (freq_locked_for_flight || hop_active_)
        {
            ESP_LOGW("LORA", "UPLINK Cmd 10 ignored: %s",
                     freq_locked_for_flight ? "frequency locked for flight"
                                            : "channel hopping active");
            return;
        }

        float new_freq, new_bw;
        memcpy(&new_freq, payload + 0, 4);
        memcpy(&new_bw,   payload + 4, 4);
        uint8_t new_sf   = payload[8];
        uint8_t new_cr   = payload[9];
        int8_t  new_pwr  = (int8_t)payload[10];

        // #1143 item 1: these five fields are memcpy'd straight off the air
        // with no range check, and on success they are written to NVS — so a
        // corrupt or mistyped uplink could park the rocket on a frequency
        // outside the module's matching network and make it survive a reboot.
        // The daughterboard now refuses out-of-band itself, but the OC's own
        // LLCC68 path has no modem in front of it, and a rocket that has to be
        // power-cycled to get its radio back is not recoverable from the
        // ground. Refuse the frame rather than clamp it: a clamped config the
        // operator did not ask for is a link both ends disagree about.
        if (!loraFreqInBand(new_freq))
        {
            ESP_LOGE("LORA", "UPLINK LoRa reconfigure REFUSED: %.3f MHz is "
                             "outside the %.0f-%.0f MHz band — ignoring the "
                             "frame, config unchanged (#1143)",
                     (double)new_freq, (double)LORA_BAND_MIN_MHZ,
                     (double)LORA_BAND_MAX_MHZ);
            return;
        }
        // LoRa region: the channel must lie in one of the region's bands at a
        // bandwidth it allows (the base station checks this before it sends;
        // this is the rocket's own check).  The power is the user's choice:
        // above the region's limit is allowed, and the app warns.  No region:
        // the rocket does not transmit, so there is no session to move.
        if (!loraRegionChannelAllowed(loraActiveRegion(), new_freq, new_bw) ||
            !loraRegionSendTimeOk(loraActiveRegion(),
                                  loraTimeOnAirMs(SIZE_OF_LORA_BUDGET, new_sf, new_bw, new_cr,
                                                  config::LORA_PREAMBLE_LEN)))
        {
            ESP_LOGE("LORA", "UPLINK LoRa reconfigure REFUSED: %.3f MHz BW%.0f SF%u is not a "
                             "channel and modulation of LoRa region %s — config unchanged",
                     (double)new_freq, (double)new_bw, (unsigned)new_sf,
                     g_lora_active_region ? loraRegionId(g_lora_active_region) : "none");
            return;
        }

        if (lora_comms.reconfigure(new_freq, new_sf, new_bw, new_cr, new_pwr))
        {
            // RAM, NVS, skip-mask, RTC session stamp (#1147 item 7) and the
            // slot unlock, in one place shared with the rendezvous adoption.
            loraCommitSessionConfig(new_freq, new_bw, new_sf, new_cr, new_pwr,
                                    payload_len > LORA_SESSION_FLAGS_AT &&
                                    (payload[LORA_SESSION_FLAGS_AT] & LORA_SESSION_BASE_LISTENS) != 0);

            ESP_LOGI("LORA", "UPLINK LoRa reconfigured + saved: %.1f MHz SF%u BW%.0f CR%u %d dBm",
                          (double)lora_freq_mhz, (unsigned)lora_sf,
                          (double)lora_bw_khz, (unsigned)lora_cr, (int)lora_tx_power);

            // #569: reconfigure() leaves the radio in STANDBY (it clears
            // rx_mode_ internally and does not re-enter RX). Every other
            // reconfigure site (cmd 16, rendezvous, hop visit) follows with
            // startReceive(); this one didn't — and serviceLoRaUplink's
            // rx-flag sync only ever sets lora_in_rx_mode TRUE, so the stale
            // true suppressed its startReceive() recovery. The OC sat deaf to
            // uplinks on the NEW modulation until the next telemetry TX
            // re-armed RX (~0.5–2 s), silently missing any follow-up ground
            // command in that window.
            lora_comms.startReceive();
            lora_in_rx_mode = true;
        }
        else
        {
            // #1146 item 2: the driver now restores RX itself on every
            // reconfigure failure path, but the OC's mirror of that state has
            // to follow or the next serviceLoRaUplink pass acts on a stale
            // flag. The #569 fix above was applied only to the success branch.
            lora_in_rx_mode = lora_comms.isInRxMode();
            ESP_LOGE("LORA", "UPLINK LoRa reconfigure FAILED");
        }
    }
    else if (cmd == LORA_CMD_SET_HOP_DISABLED && payload_len >= 1)
    {
        // BS-controlled hop enable/disable (#106).  Payload byte 0 = 1 to
        // disable hopping (fixed-frequency mode), 0 to re-enable.  We
        // honour the change immediately by re-evaluating the hop state
        // against the rocket's last known state — this gracefully turns
        // hopping off mid-PRELAUNCH or back on once the operator clears
        // the override.  Persist to NVS so the setting survives reboot.
        const bool new_disabled = (payload[0] != 0);
        if (new_disabled != lora_hop_disabled &&
            !loraHopChangeAllowed(new_disabled, freq_locked_for_flight))
        {
            // #1147 item 5: the in-flight frequency lock covers cmd 10 and the
            // rendezvous cycle but never covered this one, so a broadcast
            // hop-enable (the BS sends cmd 17 with target_rid 0xFF) moved an
            // AIRBORNE rocket onto a per-packet schedule 1.5 s later —
            // shouldHopInState(INFLIGHT) is true, so nothing downstream
            // objected.  A disable is still honoured; see the predicate.
            //
            // Conditioned on an actual CHANGE so the BS's cmd-17 resync train
            // (serviceHopModeResync re-pushes the mode it already holds) stays
            // silent against a rocket that took off hopping — that is a no-op,
            // not an attempt to move an airborne rocket, and logging it as a
            // refusal every resync would bury the real one.
            ESP_LOGW("LORA", "UPLINK Hop enable REFUSED: frequency locked for flight (#1147)");
        }
        else if (!new_disabled && currentHopDwell() == 0)
        {
            // #150: this modulation can't fit one packet inside the FCC
            // dwell budget — refuse the enable so we cannot be commanded
            // into a non-compliant schedule.  The BS applies the same
            // gate (and the app greys the option via "lhdw"==0), so
            // reaching here means the two ends disagree on sf/bw; the
            // cmd-10 config sync heals that, after which the enable can
            // be retried.
            ESP_LOGW("LORA", "UPLINK Hop enable REFUSED: dwell=0 at SF%u/BW%.0f",
                     (unsigned)lora_sf, (double)lora_bw_khz);
        }
        else if (new_disabled != lora_hop_disabled)
        {
            lora_hop_disabled = new_disabled;
            prefs.begin("lora", false);
            prefs.putUChar("hopdis", lora_hop_disabled ? 1 : 0);
            prefs.end();
            // The other link mode has its own power (loraFrameTxDbm): the
            // next retune puts the radio at it.
            hop_needs_retune_ = true;
            if (!lora_hop_disabled)
            {
                // #150 bench finding: don't activate while the BS is
                // still blasting its cmd-17 mirror retries (it's deaf
                // mid-TX and would miss our bootstrap, costing ~60 s of
                // fallback healing).  The poll next to
                // serviceHopFallback() applies the enable after the
                // train finishes.
                hop_enable_apply_at_ms = millis() + HOP_ENABLE_DEFER_MS;
                ESP_LOGI("LORA", "UPLINK Hop disable: ENABLED — activating in %u ms (after BS retry train)",
                         (unsigned)HOP_ENABLE_DEFER_MS);
                // The transmit slot stays: the base station follows each
                // hopping rocket in its slot.
            }
            else
            {
                hop_enable_apply_at_ms = 0;   // a disable cancels any pending enable
                ESP_LOGI("LORA", "UPLINK Hop disable: DISABLED (fixed freq) — re-evaluating hop state");
                updateHopFromState(latest_rocket_state);
            }
        }
        else
        {
            ESP_LOGI("LORA", "UPLINK Hop disable: already %s",
                     lora_hop_disabled ? "DISABLED" : "ENABLED");
        }
    }
    else if (cmd == LORA_CMD_SET_HOP_TX_POWER && payload_len >= 1)
    {
        // The hopping power the user picked, relayed by the base station to
        // every rocket it hears (decided 2026-12-11: the board hops at the
        // most the region allows; the user may pick another power, above the
        // limit too, and the apps warn).  No transaction: power does not move
        // the channel, so both ends keep hearing each other.  Allowed while
        // hopping, which is when it matters; refused in flight like cmd 10
        // and cmd 17, so a pick for a rocket on the pad cannot change one in
        // the air.  RAM only: the next power-on or region starts again at
        // the region's maximum.
        if (freq_locked_for_flight || latest_rocket_state == INFLIGHT)
        {
            ESP_LOGW("LORA", "UPLINK Hopping power REFUSED: in flight");
            return;
        }
        const int8_t pick = loraTxPickClamp((int8_t)payload[0]);
        if (lora_hop_tx_picked_ && pick == lora_hop_tx_pick_)
        {
            ESP_LOGI("LORA", "UPLINK Hopping power: already %d dBm", (int)pick);
            return;   // the base station's retries of the same pick
        }
        lora_hop_tx_pick_   = pick;
        lora_hop_tx_picked_ = true;
        hop_needs_retune_   = true;   // the next idle moment applies it
        ESP_LOGI("LORA", "UPLINK Hopping power: %d dBm (%s); one channel %d dBm",
                 (int)pick,
                 loraRegionTxAboveLimit(loraActiveRegion(), true, pick) ? "above the region's limit"
                                                                        : "within the region's limit",
                 (int)loraOneChannelTxDbm());
        sendCurrentConfig();
    }
    else if (cmd == LORA_CMD_SET_REGION && payload_len >= 1)
    {
        // The user's region override, relayed by the base station (the app
        // sends the same byte straight to a rocket it is connected to).
        (void)applyLoraRegionOverride(payload[0], "UPLINK");
    }
    else if (cmd == LORA_CMD_SET_PAD_FULL_RATE && payload_len >= 1)
    {
        // The user's pad rate override, relayed by the base station.
        (void)applyLoraPadFullRate(payload[0] != 0, "UPLINK");
    }
    else if (cmd == LORA_CMD_SET_TX_DISABLED && payload_len >= 1)
    {
        // "LoRa off" over the air.  The only genuinely useful
        // direction here is UN-muting — a muted rocket keeps listening
        // precisely so the base station can call it back — but the command is
        // symmetric so the app's toggle behaves the same whether it is talking
        // to the rocket directly or relaying through the BS.
        (void)applyLoRaTxMute(payload[0] != 0, "UPLINK");
    }
    else if (cmd == LORA_CMD_TX_SLOT_ADJUST && payload_len >= 4)
    {
        // Transmit slots: where the base station wants this rocket's grid.
        applyTxSlotAdjust(payload, target_rid);
    }
    else if (cmd == 12 && payload_len >= sizeof(ServoConfigData))
    {
        // Servo config from BaseStation: relay to FlightComputer + cache
                setPendingCommandWithConfig(SERVO_CONFIG_PENDING, SERVO_CONFIG_MSG, payload, sizeof(ServoConfigData));
        cacheServoConfig(payload, payload_len);
        ESP_LOGI("LORA", "UPLINK Servo config queued for RocketComputer");
    }
    else if (cmd == 13 && payload_len >= 20)
    {
        // PID config from BaseStation: cache + relay to FlightComputer, only
        // a config the FC would take (#1727: cachePIDConfig logs a refusal)
        if (cachePIDConfig(payload, payload_len))
        {
            setPendingCommandWithConfig(PID_CONFIG_PENDING, PID_CONFIG_MSG, payload, 20);
            ESP_LOGI("LORA", "UPLINK PID config queued for RocketComputer");
        }
    }
    else if (cmd == 14 && payload_len >= 1)
    {
        // Servo control enable/disable from BaseStation
        bool enabled = (payload[0] != 0);
        cfg_servo_enabled = enabled;
        // #1158: same persistence as the BLE twin — the setting must survive an
        // OC-only reset, or the OC reports it back as enabled and the app's
        // "rocket wins" adoption re-arms it.
        prefs.begin("servo", false);
        prefs.putBool("sen", enabled);
        prefs.end();
        stageRollSetting(ROLL_SET_SERVO, enabled);   // #1708: the readback waits for the FC's report
        ESP_LOGI("LORA", "UPLINK Servo control: %s (saved to NVS)", enabled ? "ENABLE" : "DISABLE");
    }
    else if (cmd == 22 && payload_len >= 1)
    {
        // Gain schedule enable/disable from BaseStation
        bool enabled = (payload[0] != 0);
        cfg_gain_sched = enabled;
        stageRollSetting(ROLL_SET_GAIN_SCHED, enabled);   // #1708
        ESP_LOGI("LORA", "UPLINK Gain schedule: %s", enabled ? "ENABLE" : "DISABLE");
    }
    else if (cmd == 31 && payload_len >= ROLL_CTRL_CONFIG_LEN_V1)
    {
        // Roll control config from BaseStation. Relay the FULL struct: the FC's
        // readConfigFrame matches on an exact payload length, so a short copy is
        // never found and silently drops every roll-control setting.  A legacy
        // 16-byte uplink is padded to the full struct (speed gate off), the same
        // as the BLE path.
        uint8_t rc_buf[sizeof(RollControlConfigData)] = {};
        const size_t copy_len = (payload_len < sizeof(rc_buf)) ? payload_len : sizeof(rc_buf);
        memcpy(rc_buf, payload, copy_len);
        setPendingCommandWithConfig(ROLL_CTRL_CONFIG_PENDING, ROLL_CTRL_CONFIG_MSG, rc_buf, sizeof(rc_buf));
        cacheRollControlConfig(rc_buf, sizeof(rc_buf));
        ESP_LOGI("LORA", "UPLINK Roll control config queued for RocketComputer (%u B in)",
            (unsigned)payload_len);
    }
    else if (cmd == 32 && payload_len >= 1)
    {
        // Flight stabilization enable/disable from BaseStation
        bool enabled = (payload[0] != 0);
        cfg_flight_stabilization_en = enabled;
        setPendingCommand(enabled ? FLIGHT_STABILIZATION_ENABLE : FLIGHT_STABILIZATION_DISABLE);
        ESP_LOGI("LORA", "UPLINK Flight Stabilization: %s", enabled ? "ENABLE" : "DISABLE");
    }
    // #383: no cmd-65 (FlightStabilizationConfigData) uplink branch — deliberately.
    // The LoRa uplink rx_buf is 32 bytes, so a 36-byte FlightStabilizationConfigData
    // payload can never arrive here (the old branch was dead code), and the
    // BS stopped relaying config entirely in #285 — flight stabilization config reaches
    // the FC over BLE (cmd 65 handler in the BLE dispatch above). If uplink
    // config relay ever returns, the buffer needs resizing first.
    else if (cmd == 66 && payload_len >= sizeof(FinConfigData))
    {
        // Full fin layout from BaseStation: relay to FC
                setPendingCommandWithConfig(FIN_CONFIG_PENDING, FIN_CONFIG_MSG, payload, sizeof(FinConfigData));
        ESP_LOGI("LORA", "UPLINK Fin layout queued for RocketComputer");
    }
    else if (cmd == LORA_CMD_CHANNEL_SET && payload_len >= 5)
    {
        // Channel-set push from BS (#40 / #41 phase 3).  Wire format:
        //   [bw:f4][n_channels:u1][skip_mask: ceil(n/8) bytes]
        // Rendezvous freq used to lead this payload but is now hardcoded
        // on both sides (#105) — see loraRendezvousMHz() (the region's).
        float new_bw;
        memcpy(&new_bw,  payload + 0, 4);
        const uint8_t new_n = payload[4];
        const size_t  mask_bytes = (size_t)(new_n + 7) / 8;
        if (payload_len < 5 + mask_bytes || mask_bytes > LORA_SKIP_MASK_MAX_BYTES)
        {
            ESP_LOGW("LORA", "UPLINK Cmd 15 ignored: payload truncated (len=%u, need %u)",
                     (unsigned)payload_len, (unsigned)(5 + mask_bytes));
            return;
        }
        // Reject if BW doesn't match — the BS sent a mask sized for a
        // different hop table.  Either the user just changed BW and
        // we're racing the cmd-10 transaction, or the BS NVS is stale.
        // Either way, drop this push; the BS will re-push after its
        // own state settles.
        if (new_bw != lora_bw_khz)
        {
            ESP_LOGW("LORA", "UPLINK Cmd 15 ignored: BW mismatch "
                              "(payload=%.0f kHz, ours=%.0f kHz)",
                     (double)new_bw, (double)lora_bw_khz);
            return;
        }
        uint8_t new_mask[LORA_SKIP_MASK_MAX_BYTES] = {0};
        for (size_t i = 0; i < mask_bytes; i++) new_mask[i] = payload[5 + i];
        const uint8_t min_active = loraFhssMinChannels(new_bw);
        switch (loraChannelSetVerdict(skip_mask_, skip_mask_n_, channel_set_bw_khz_,
                                      new_mask, new_n, new_bw, min_active))
        {
            case LoraChannelSetVerdict::Unchanged:
                // A retry, or the same list sent again: no NVS write (#2014).
                return;
            case LoraChannelSetVerdict::TooFewChannels:
                ESP_LOGW("LORA", "UPLINK Cmd 15 refused: leaves fewer than the "
                                  "region's %u channels for hopping (#2014)",
                         (unsigned)min_active);
                return;
            case LoraChannelSetVerdict::Apply:
                break;
        }
        // Taken in flight too (#2014). Every list the base station sends is
        // the one it predicts this rocket's channels from (its own, or every
        // channel on), so taking it costs at most the next frame and then
        // puts the rocket where the base station looks; refusing it would
        // leave the two apart for the rest of the flight. What flight does
        // hold back is the NVS write, which stalls this loop.
        skip_mask_n_        = new_n;
        channel_set_bw_khz_ = new_bw;
        memcpy(skip_mask_, new_mask, LORA_SKIP_MASK_MAX_BYTES);
        chset_save_owed_    = true;
        if (!freq_locked_for_flight) serviceChannelSetSave();

        uint8_t active = 0;
        for (uint8_t i = 0; i < skip_mask_n_; i++)
            if (!loraSkipMaskTest(skip_mask_, i)) active++;
        ESP_LOGI("LORA", "UPLINK Cmd 15: %u/%u active at BW=%.0f kHz%s",
                 (unsigned)active,
                 (unsigned)skip_mask_n_, (double)channel_set_bw_khz_,
                 chset_save_owed_ ? " (saved after the flight)" : "");
    }
    else if (cmd == LORA_CMD_HOP_PAUSE && payload_len >= 2)
    {
        // Coordinated hop pause from BS (#90).  The BS asks us to park
        // on lora_freq_mhz with our operating preset for N ms, so it can
        // run a noise scan + push cmd 15 without the link dropping.
        // Wire format: [duration_ms:u2 little-endian].
        uint16_t dur_ms;
        memcpy(&dur_ms, payload + 0, 2);
        if (dur_ms == 0)
        {
            ESP_LOGW("LORA", "UPLINK Cmd 16 ignored: zero duration");
            return;
        }
        if (dur_ms > LORA_HOP_PAUSE_MAX_MS) dur_ms = LORA_HOP_PAUSE_MAX_MS;
        // Only meaningful while we're hopping.  In non-hop states the
        // BS uses the existing direct-scan path and never sends cmd 16.
        // Slow-rendezvous (#71) doesn't need to be checked here: while
        // it's parking the radio on the rendezvous channel, the BS is on a
        // hop channel and physically can't deliver cmd 16 to us.
        if (!hop_active_)
        {
            ESP_LOGI("LORA", "UPLINK Cmd 16 ignored: not hopping");
            return;
        }
        // Idempotent if we're already paused — extend the deadline.
        if (hop_fallback_state == HopFallbackState::PAUSED_FOR_SCAN)
        {
            hop_pause_until_ms = millis() + dur_ms;
            ESP_LOGI("OC", "[HOP] Pause extended: +%u ms", (unsigned)dur_ms);
            return;
        }
        // From any other fallback state (NORMAL or mid VISITING_RENDEZVOUS)
        // we move to PAUSED_FOR_SCAN.  Reconfigure with the operating
        // preset on lora_freq_mhz; this is *not* a rendezvous visit.
        // #1155 item 10: never spin out a packet's airtime inside the main
        // loop (the stall #398 removed from the slow-rendezvous helpers, which
        // pass wait_for_tx=false). Mid-TX the base station's retry lands us here
        // again in a moment; a false from a non-blocking reconfigure is a fault.
        if (!lora_comms.canSend())
        {
            ESP_LOGW("LORA", "UPLINK Cmd 16: radio busy (mid-TX) — not reconfiguring; the base station retries");
            return;
        }
        // One channel: the one-channel power, not the hopping power.
        if (!lora_comms.reconfigure(lora_freq_mhz, lora_sf, lora_bw_khz,
                                     lora_cr, loraOneChannelTxDbm(),
                                     /*wait_for_tx=*/false))
        {
            ESP_LOGE("LORA", "UPLINK Cmd 16: reconfigure to lora_freq_mhz failed");
            return;
        }
        (void)lora_comms.startReceive();
        lora_in_rx_mode = true;
        hop_pause_until_ms = millis() + dur_ms;
        hop_fallback_state = HopFallbackState::PAUSED_FOR_SCAN;
        ESP_LOGW("OC", "[HOP] Paused for scan: %.2f MHz for %u ms",
                 (double)lora_freq_mhz, (unsigned)dur_ms);
    }
    else if (cmd == LORA_CMD_HEARTBEAT)
    {
        // Heartbeat from BS (issue #71).  No action — last_uplink_rx_ms
        // is already updated in the caller, which is all this command
        // exists to do.  Verbose-level log only, since these fire every
        // 30 s during normal operation.
        ESP_LOGV("LORA", "UPLINK heartbeat");
    }
    else
    {
        ESP_LOGW("LORA", "UPLINK Unknown cmd %u", cmd);
    }
}

// Write one LORA_UPLINK_MSG (0xF9) record for a decode the radio handed up.
//
// The rocket's only measurement of the RF path.  A transmitter cannot read its
// own downlink RSSI, so 0xF1 gives loss but not signal strength; these records
// give signal strength, on the reciprocal path, whether or not the base
// station's own log survives.  Every disposition is recorded — accepted,
// low-SNR, wrong network, not addressed to us, malformed — because a decode
// that was discarded still measures the channel just as well as one that was
// acted on.
//
// Rate is bounded by how often the base station actually transmits (a ~30 s
// heartbeat plus operator commands), so this is a handful of 13 B records per
// minute, not a stream.  enqueueFrame() drops it when no session is open.
static void logUplinkRx(const TR_LoRa_Comms::Stats& ls, uint8_t cmd, uint8_t flags)
{
    LoRaUplinkData ul = {};
    ul.time_us       = (uint32_t)esp_timer_get_time();
    ul.rssi_dbm_x10  = loraPackTenths(ls.last_rssi);
    ul.snr_db_x10    = loraPackTenths(ls.last_snr);
    const float mhz  = lora_comms.currentFrequencyMHz();
    const float khz  = (mhz - 900.0f) * 1000.0f;
    ul.freq_khz_o900 = (khz < 0.0f) ? 0u
                     : (khz > 65535.0f) ? 65535u
                     : (uint16_t)(khz + 0.5f);
    ul.sf            = lora_comms.currentSpreadingFactor();
    ul.cmd           = cmd;
    ul.flags         = flags;

    uint8_t frame[MAX_FRAME];
    size_t  frame_len = 0;
    if (TR_I2C_Interface::packMessage(LORA_UPLINK_MSG,
                                      (const uint8_t*)&ul, sizeof(ul),
                                      frame, sizeof(frame), frame_len))
    {
        if (logger.enqueueFrame(frame, frame_len)) lora_uplink_logged++;
    }
}

/// Enter RX mode between TX cycles and check for uplink commands
static void serviceLoRaUplink()
{
    if (!config::USE_LORA_RADIO) return;

    lora_comms.service();  // Complete any pending TX (auto-enters RX after TX)

    // How long the frame read below can have waited: no longer than since the
    // inbox was last seen empty. Asked on every pass, right after service() has
    // emptied the modem's UART and before the early returns.
    static PyroTestAgePolicy::LastClear uplink_inbox;
    const uint32_t inbox_ms = millis();
    if (!lora_comms.rxWaiting()) uplink_inbox.mark(inbox_ms);
    const uint32_t uplink_age_ms = uplink_inbox.ageMs(inbox_ms);

    // Watchdog BEFORE the canSend() gate. Below it, the watchdog only ran in
    // the state where it has nothing to do: a stuck TX means canSend() is
    // false, which returned out of this function right here — so the one
    // path meant to clear a wedge was unreachable from the wedge. Latent on
    // V7 (DIO1 + the driver's own polling cleared tx_ongoing_ locally); on
    // V8 the only nominal clear is the modem's TX_RESULT, so one lost UART
    // frame would have pinned canSend() false forever: no telemetry, no
    // beacons, and no uplink RX either (readPacket sits below the same
    // gate). The BS has always ordered these correctly.
    lora_comms.serviceTxWatchdog();  // Force-clear stuck TX (#105)

    // Only enter RX when radio is idle (not transmitting)
    if (!lora_comms.canSend()) return;

    // service() auto-calls startReceive() after TX completion.
    // Sync our tracking flag to avoid a redundant startReceive() that
    // would reset rx_done_ and potentially drop a received packet.
    //
    // #1146 item 2: this used to be one-directional — `if (isInRxMode())
    // lora_in_rx_mode = true;` — so it could raise the flag but never lower
    // it. Any path that left the driver out of RX without clearing the flag
    // here (a rejected reconfigure, a failed scan restore) left a stale true,
    // and the `if (!lora_in_rx_mode) startReceive();` recovery just below was
    // then suppressed for the rest of the power cycle. The driver's own flag
    // is the truth; mirror it in both directions.
    lora_in_rx_mode = lora_comms.isInRxMode();

    // Enter RX mode if not already (first call before any TX has occurred)
    if (!lora_in_rx_mode)
    {
        if (!lora_comms.startReceive()) return;
        lora_in_rx_mode = true;
    }

    // Poll DIO1 pin directly as fallback for hardware interrupt.
    // The ISR fires reliably for TX-done events, but on some ESP32-S3
    // boards the interrupt may not trigger for RX-done.  pollDio1()
    // checks the pin level and sets rx_done_ if DIO1 is asserted.
    lora_comms.pollDio1();

    // Non-blocking poll for uplink packet
    // #1155 item 11: sized to the shared air-frame bound. readPacket() DROPS a
    // frame longer than this buffer, and at 32 bytes the base station's
    // BW=125 channel-set push (33 on air) never arrived.
    uint8_t rx_buf[LORA_UPLINK_MAX_PACKET];
    size_t rx_len = 0;

    if (lora_comms.readPacket(rx_buf, sizeof(rx_buf), rx_len))
    {
        // SNR floor (#90 follow-up).  Drop noise-floor false positives
        // before they can fire processUplinkCommand — a fake cmd 10 on
        // garbage payload could put the radio on a bad channel that
        // breaks the link entirely.  Threshold tracks the current SF
        // (rendezvous + operating use different presets).
        TR_LoRa_Comms::Stats ls = {};
        lora_comms.getStats(ls);
        const float min_snr = loraMinValidSnrDb(lora_comms.currentSpreadingFactor());
        if (ls.last_snr < min_snr)
        {
            lora_low_snr_drops++;
            // Logged before the return.  These are the samples nearest the
            // floor — dropping them from the record would bias the logged
            // RSSI distribution upward exactly where the link is marginal,
            // which is the regime the log exists to characterise.
            logUplinkRx(ls, 0, LORA_UL_SNR_DROP);
            ESP_LOGW("LORA", "RX drop: SNR %.1f dB < %.1f dB floor (SF%u) "
                              "— likely noise-floor false positive",
                     (double)ls.last_snr, (double)min_snr,
                     (unsigned)lora_comms.currentSpreadingFactor());
            return;  // skip uplink processing for this iteration
        }

        // Uplink format v2: [0xCA][network_id][target_rid][next_channel_idx][cmd][len][payload...]
        // and the owner's mark behind it (LoraUplinkMark.h).
        if (rx_len >= 6 && rx_buf[0] == config::UPLINK_SYNC_BYTE)
        {
            uint8_t pkt_nid = rx_buf[1];
            uint8_t pkt_rid = rx_buf[2];
            // Filter: must match our network, and target us or broadcast (0xFF)
            if (pkt_nid == network_id &&
                (pkt_rid == rocket_id || pkt_rid == 0xFF))
            {
                // rx_buf[3] = next_channel_idx — phase 1 ignores it (sentinel only).
                // Phase 2 will hop to loraChannelMHz(bw, idx) here unless == 0xFF.
                uint8_t cmd = rx_buf[4];
                uint8_t payload_len = rx_buf[5];
                const auto mark = lora_uplink_mark::check(rx_buf, rx_len, ble_app.radioMark());
                if (mark == lora_uplink_mark::Verdict::Ok)
                {
                    // Read before the command runs: a cmd 10 retunes the radio.
                    const bool heard_on_visit = rendezvousVisiting();
                    logUplinkRx(ls, cmd, LORA_UL_ACCEPTED);
                    loraKeptOnUplink(heard_on_visit);
                    processUplinkCommand(cmd, &rx_buf[6], payload_len, pkt_rid, uplink_age_ms);
                    lora_uplink_rx_count++;
                    last_uplink_rx_ms = millis();
                    if (hop_active_) hop_session_uplink_count++;
                    // Our base station reached us on the rendezvous preset, so
                    // that is where it is listening (it restarted, #136): stay
                    // there rather than go back to the saved channel and lose
                    // it again.  Rule: rocketAdoptRendezvousOnUplink().
                    if (rocketAdoptRendezvousOnUplink(
                            heard_on_visit,
                            loraIsRendezvousPreset(lora_freq_mhz, lora_sf,
                                                   lora_bw_khz, lora_cr),
                            cmd, freq_locked_for_flight, hop_active_))
                    {
                        rendezvousAdoptMeetingPoint();
                    }
                }
                else if (mark == lora_uplink_mark::Verdict::OtherOwner)
                {
                    // #2157: a base station on our network ID that is not our
                    // owner's, or whose firmware is too old to send the mark.
                    // Like a wrong network ID: it is not heard, to everything
                    // that asks when a base station was.
                    lora_uplink_owner_drops++;
                    logUplinkRx(ls, cmd, LORA_UL_OWNER_DROP);
                    ESP_LOGW("LORA", "Uplink cmd %u ignored: it does not carry this rocket's owner's mark",
                             (unsigned)cmd);
                }
                else
                {
                    // Header said payload_len but the frame is short — a
                    // truncated decode, which is a real signal-quality data
                    // point, not a nothing.
                    logUplinkRx(ls, cmd, LORA_UL_MALFORMED);
                }
            }
            else if (pkt_nid != network_id)
            {
                lora_uplink_nid_drops++;   // #150: no more silent nid drops
                logUplinkRx(ls, 0, LORA_UL_NID_DROP);
            }
            else
            {
                // Our network, addressed to a different rocket.  Still a clean
                // decode off the air, so its RSSI is as valid a path-loss
                // sample as one addressed to us.
                logUplinkRx(ls, 0, LORA_UL_NOT_FOR_US);
            }
        }
        else
        {
            logUplinkRx(ls, 0, LORA_UL_MALFORMED);
        }
        // readPacket() internally re-enters RX mode after reading
    }
}

// ==========================================================================
// SECTION: LoRa rendezvous and hop fallback
// ==========================================================================
// If the rocket has been silent (no uplink received) for long enough, hop
// briefly to the region's rendezvous (loraRendezvousMHz()) on a duty cycle so the base station's
// Phase-A recovery has a guaranteed meeting point even when the two NVS
// freqs disagree by more than the BS's ±2 MHz scan range (e.g. the rocket
// kept a previously-scanned channel like 921.5 MHz while the BS rebooted
// to a fresh 915 MHz default).
//
// Trigger is adaptive:
//   • If we've never received an uplink (last_uplink_rx_ms == 0), fire
//     after just RENDEZVOUS_TRIGGER_INITIAL_MS — the BS may genuinely be
//     lost and we want to find it quickly.
//   • Once we've seen at least one uplink, fall back to the longer
//     RENDEZVOUS_TRIGGER_QUIET_MS — the BS is alive, it's just being
//     idle; no need to thrash the channel.
//
// Cycle (30 s period) is sized so a 30 s BS Phase A on the rendezvous
// freq always overlaps at least one full rocket window:
//   10 s on rendezvous → 20 s back on NVS → repeat.
//
// Suppressed while freq_locked_for_flight (set on INFLIGHT, cleared on
// LANDED/READY).  Allowed from any other state — including INITIALIZATION,
// so a rocket whose FlightComputer hasn't booted yet can still surface
// itself on the rendezvous channel.
//
// An uplink heard DURING a visit (anything but a cmd 10) means the base
// station itself is on the rendezvous preset — it restarted onto it — so the
// rocket stays there instead of going back to its saved channel
// (rendezvousAdoptMeetingPoint, rule rocketAdoptRendezvousOnUplink in
// RocketComputerTypes.h).  A base station that is only visiting rendezvous
// for its own silence recovery relays a cmd 10 to its session channel as soon
// as it hears us there, and that cmd 10 moves us whether or not some other
// uplink got there first.

enum class RocketRendezvousState : uint8_t {
    IDLE,
    ON_RENDEZVOUS,    // RENDEZVOUS_WINDOW_MS on the region's rendezvous preset
    ON_SAVED,         // RENDEZVOUS_SAVED_MS back on lora_freq_mhz (NVS)
};

static RocketRendezvousState rendezvous_state = RocketRendezvousState::IDLE;

// #1147 item 2 (declared far above, next to hop_needs_retune_).  ON_SAVED is
// deliberately included: the machine still owns the radio during that phase
// and will move it again when the phase ends, so a retune slipped in there
// would be silently undone.
static bool rendezvousOwnsRadio()
{
    return rendezvous_state != RocketRendezvousState::IDLE;
}
static bool rendezvousVisiting()
{
    return rendezvous_state == RocketRendezvousState::ON_RENDEZVOUS;
}
static uint32_t rendezvous_phase_start_ms = 0;

// #105 follow-up: tightened from 30 s / 120 s to 15 s for both triggers so
// the operator doesn't sit through a long silence after a flash with stale
// NVS, or after any other source of channel divergence.  Cycle (window +
// saved) still gives the BS Phase A 30 s window plenty of overlap for a
// clean handshake.
static constexpr uint32_t RENDEZVOUS_TRIGGER_INITIAL_MS = 15000;  // never heard BS yet
static constexpr uint32_t RENDEZVOUS_TRIGGER_QUIET_MS   = 15000;  // BS seen, then silent
static constexpr uint32_t RENDEZVOUS_WINDOW_MS          = 10000;  // on rendezvous freq
static constexpr uint32_t RENDEZVOUS_SAVED_MS           = 20000;  // back on saved freq

// Hop the radio to the full rendezvous mode (freq + SF/BW/CR/power).
// Uses ALL the rendezvous constants — frequency alone isn't enough if
// the user has configured a non-Standard preset (e.g. Long Range = SF10/
// BW125).  Both sides need to agree on every modulation parameter to
// decode each other; the rendezvous mode is the shared known-good
// fallback.
// #398: returns success so the state machine only advances when the radio
// actually retuned.  Passes wait_for_tx=false — a mid-TX hop returns busy
// immediately instead of spin-waiting out the packet's 100-200 ms airtime
// inside loop_oc; the rendezvous service simply retries next iteration.
// (Previously the state advanced even on failure, leaving the state machine
// and the radio on different modes until the next window boundary.)
static bool rendezvousHopToRendezvousMode()
{
    // All five values come from RocketComputerTypes.h and the LoRa region in
    // force (loraRendezvousMHz() and friends), so the BS and OC agree on the
    // meeting place even when each side's NVS has drifted (#105), as long as
    // they are in the same region; the base station follows the rocket's
    // region by sweeping every region's rendezvous.
    if (lora_comms.reconfigure(loraRendezvousMHz(),
                                LORA_FACTORY_RENDEZVOUS_SF,
                                loraRendezvousBwKHz(),
                                LORA_FACTORY_RENDEZVOUS_CR,
                                loraRendezvousTxDbm(),
                                /*wait_for_tx=*/false))
    {
        lora_comms.startReceive();
        lora_in_rx_mode = true;
        return true;
    }
    // Busy (mid-TX) or failed — caller retries next loop iteration.
    return false;
}

// Hop the radio back to whatever NVS says — i.e. the working config the
// user picked (or factory defaults if NVS empty).  Called when exiting
// rendezvous and at the end of each ON_RENDEZVOUS window.
static bool rendezvousHopToSavedMode()
{
    if (lora_comms.reconfigure(lora_freq_mhz, lora_sf, lora_bw_khz,
                                lora_cr, loraOneChannelTxDbm(),
                                /*wait_for_tx=*/false))
    {
        lora_comms.startReceive();
        lora_in_rx_mode = true;
        return true;
    }
    return false;
}

static void rendezvousExit(const char* why)
{
    if (rendezvous_state == RocketRendezvousState::IDLE) return;
    if (!rendezvousHopToSavedMode())
    {
        // Radio busy/failed — stay in the current state; the silence-broke
        // check at the top of serviceRocketRendezvous re-runs this exit on
        // the next loop iteration.
        return;
    }
    rendezvous_state = RocketRendezvousState::IDLE;
    ESP_LOGI("OC", "[RENDEZVOUS] Exit (%s); back on saved mode %.2f MHz SF%u",
             why, (double)lora_freq_mhz, (unsigned)lora_sf);
}

// The base station reached us during a rendezvous visit with something other
// than a cmd 10: it is listening on the rendezvous preset, i.e. it restarted
// (#136 puts every power-on there) while we kept a channel picked after a
// Frequency Scan.  Make rendezvous the session config — exactly what a
// power-on of both ends would give — and leave the visit.  Before this the
// exit went back to the old channel, the base station lost us again, and the
// link came and went every 30 s.  A later cmd 10 moves us as usual.
static void rendezvousAdoptMeetingPoint()
{
    const float old_freq = lora_freq_mhz;
    loraCommitSessionConfig(loraRendezvousMHz(),
                            loraRendezvousBwKHz(),
                            LORA_FACTORY_RENDEZVOUS_SF,
                            LORA_FACTORY_RENDEZVOUS_CR,
                            loraRendezvousTxDbm());
    ESP_LOGW("OC", "[RENDEZVOUS] Base station heard on rendezvous: session %.2f -> %.2f MHz SF%u",
             (double)old_freq, (double)lora_freq_mhz, (unsigned)lora_sf);
    // The radio is already on this mode; the exit retunes to the same values
    // and retries next loop if the radio is mid-TX (saved now equals
    // rendezvous, so a second uplink in between adopts nothing more).
    rendezvousExit("base station is on rendezvous");
}

// ==========================================================================
// SECTION: LoRa region (boot, GNSS fix, commands, the move to a new region)
// ==========================================================================

static const char* loraRegionSourceName(LoraRegionSource s)
{
    switch (s)
    {
        case LoraRegionSource::Saved:    return "saved";
        case LoraRegionSource::Phone:    return "phone";
        case LoraRegionSource::Fix:      return "GNSS fix";
        case LoraRegionSource::Override: return "override";
        default:                         return "none";
    }
}

// The region in force changed to another (on the ground: the latch and both
// commands refuse a change in flight).  The rocket's link settings were the
// old region's, so it goes to the new region's rendezvous preset and starts
// its session there, exactly as a power-on in that region would; the base
// station finds it by sweeping the rendezvous channels.  The radio part runs
// from loop_oc (serviceLoraRegionMove), which owns the radio.
static bool lora_region_move_owed = false;

static void loraRegionApplyEffective(const char* why)
{
    LoraRegionSource src = LoraRegionSource::None;
    const uint8_t want = loraRegionEffective(lora_region_latch, &src);
    const uint8_t old  = g_lora_active_region;
    loraSetActiveRegion(want);
    const LoraRegionProfile* p = loraActiveRegion();
    loraAirtimeConfigure(lora_airtime, p ? p->duty_permille : 0);
    lora_region_lbt_missing = !lora_comms.setListenBeforeTalk(p ? p->lbt_threshold_dbm : 0,
                                                              p ? p->lbt_sense_ms : 0);
    if (old == g_lora_active_region) return;
    // A new region starts like a power-on there: at its own maximum.
    lora_hop_tx_picked_ = false;

    ESP_LOGW("OC", "[REGION] %s -> %s (%s, %s)",
             old ? loraRegionId(old) : "none",
             g_lora_active_region ? loraRegionId(g_lora_active_region) : "none",
             loraRegionSourceName(src), why);

    if (!peripherals_initialized)
    {
        // The radio is not up yet: initPeripherals tunes it to the rendezvous
        // preset of whatever region is in force then.  RAM only here.
        lora_freq_mhz = loraRendezvousMHz();
        lora_bw_khz   = loraRendezvousBwKHz();
        lora_sf       = LORA_FACTORY_RENDEZVOUS_SF;
        lora_cr       = LORA_FACTORY_RENDEZVOUS_CR;
        lora_tx_power = loraRendezvousTxDbm();
    }
    else
    {
        lora_region_move_owed = true;
    }
    sendCurrentConfig();
}

// Save the region this board is using, so the next power-on starts there
// until its own fix decides.  The fix's verdict and the phone's region are
// saved; an override has its own key and leaves this one alone.
static void loraRegionSaveUsed()
{
    LoraRegionSource src = LoraRegionSource::None;
    const uint8_t r = loraRegionEffective(lora_region_latch, &src);
    uint8_t save = lora_region_latch.saved;
    if (src == LoraRegionSource::Fix || src == LoraRegionSource::Phone) save = r;
    else if (lora_region_latch.fix_latched) save = lora_region_latch.fix_region;   // a fix that found no region
    if (save == lora_region_latch.saved) return;
    if (lora_region_prefs.begin("lregion", false))
    {
        lora_region_prefs.putUChar("saved", save);
        lora_region_prefs.end();
    }
    lora_region_latch.saved = save;
}

// IREC's assigned channel (LoraKeptChannel.h), in the region's own namespace.
static void loraKeptWrite()
{
    if (lora_region_prefs.begin("lregion", false))
    {
        lora_region_prefs.putBytes("kept", &lora_kept, sizeof(lora_kept));
        lora_region_prefs.end();
    }
}

// An accepted uplink, before its command runs.  Heard on the session channel,
// it proves the base station is on it too: in a region that keeps its channel,
// save it.  Writes flash only when the channel is a new one.
static void loraKeptOnUplink(bool heard_on_visit)
{
    const bool in_flight = freq_locked_for_flight || latest_rocket_state == INFLIGHT;
    if (!rocketUplinkConfirmsChannel(heard_on_visit, lora_region_move_owed, in_flight)) return;
    if (!loraKeepSession(lora_kept, lora_freq_mhz, lora_sf, lora_bw_khz, lora_cr)) return;
    loraKeptWrite();
    ESP_LOGW("OC", "[REGION] base station heard on %.3f MHz SF%u: saved, this rocket now starts "
                   "here and no longer visits %.3f MHz",
             (double)lora_kept.mhz, (unsigned)lora_kept.sf, (double)loraRendezvousMHz());
    sendCurrentConfig();
}

// Once per power-on, before the #136 rendezvous reset: the region this board
// used last and the user's override, from NVS.
static void loraRegionBootLoad()
{
    if (lora_region_booted) return;
    lora_region_booted = true;
    uint8_t saved = LORA_REGION_NONE, ovr = LORA_REGION_NONE;
    if (lora_region_prefs.begin("lregion", true))
    {
        saved = lora_region_prefs.getUChar("saved", LORA_REGION_NONE);
        ovr   = lora_region_prefs.getUChar("ovr",   LORA_REGION_NONE);
        LoraKeptChannel k;
        if (lora_region_prefs.getBytes("kept", &k, sizeof(k)) == sizeof(k)) lora_kept = k;
        const bool stale_padfull = lora_region_prefs.isKey("padfull");
        lora_region_prefs.end();
        // #2032: Full rate lasts one power-on. Builds before it kept it in NVS,
        // where it stayed on at every later power-on and across region
        // changes; drop that key once.
        if (stale_padfull && lora_region_prefs.begin("lregion", false))
        {
            lora_region_prefs.remove("padfull");
            lora_region_prefs.end();
        }
    }
    loraRegionLatchBoot(lora_region_latch, saved, ovr);
    LoraRegionSource src = LoraRegionSource::None;
    loraSetActiveRegion(loraRegionEffective(lora_region_latch, &src));
    const LoraRegionProfile* p = loraActiveRegion();
    loraAirtimeConfigure(lora_airtime, p ? p->duty_permille : 0);
    lora_region_lbt_missing = !lora_comms.setListenBeforeTalk(p ? p->lbt_threshold_dbm : 0,
                                                              p ? p->lbt_sense_ms : 0);
    ESP_LOGI("CFG", "[REGION] boot: %s (%s; saved %s, override %s, pad rate %s)",
             g_lora_active_region ? loraRegionId(g_lora_active_region) : "none",
             loraRegionSourceName(src),
             lora_region_latch.saved ? loraRegionId(lora_region_latch.saved) : "none",
             lora_region_latch.override_ ? loraRegionId(lora_region_latch.override_) : "Automatic",
             lora_pad_full_rate ? "Full" : "Automatic");
    if (loraKeptInForce(lora_kept))
    {
        ESP_LOGI("CFG", "[REGION] boot: starting on the saved channel %.3f MHz SF%u BW%.0f",
                 (double)lora_kept.mhz, (unsigned)lora_kept.sf, (double)lora_kept.bw_khz);
    }
}

// Feed the latch from the FC's GNSS, once a second and only on a sample that
// is new since the last look (a stale cache must not count as another fix).
static uint32_t lora_region_fix_check_ms = 0;
static uint32_t lora_region_fix_seen     = 0;

static void serviceLoraRegionFix(uint32_t now_ms)
{
    if ((uint32_t)(now_ms - lora_region_fix_check_ms) < 1000) return;
    lora_region_fix_check_ms = now_ms;
    const bool in_flight = freq_locked_for_flight || latest_rocket_state == INFLIGHT;
    // #2020: from the first second in flight until power-off, the region stays
    // the one the rocket flew with (the fix and the phone no longer move it).
    if (in_flight && !lora_region_latch.flown)
    {
        loraRegionLatchMarkFlown(lora_region_latch);
        ESP_LOGI("OC", "[REGION] in flight: %s until power-off",
                 g_lora_active_region ? loraRegionId(g_lora_active_region) : "no region");
    }
    if (!latest_gnss_valid || msg_count_gnss == lora_region_fix_seen) return;
    lora_region_fix_seen = msg_count_gnss;

    const GNSSDataSI g = snapshotGnssSi();
    if (!loraRegionFixIsGood(g.fix_mode, g.num_sats, g.horizontal_accuracy, g.lat, g.lon)) return;
    const uint8_t r = loraRegionGridLookup(kLoraRegionGrid, kLoraRegionGridLen, g.lat, g.lon);
    // #2019: armed, the fix gives a rocket with no region its first one but
    // never moves it to another; it latches once the rocket is back in READY.
    const bool armed = latest_rocket_state == PRELAUNCH;
    const bool was_held = lora_region_latch.armed_hold;
    const bool latched = loraRegionLatchOnFix(lora_region_latch, r, now_ms, in_flight, armed);
    if (lora_region_latch.armed_hold && !was_held)
    {
        ESP_LOGW("OC", "[REGION] GNSS fix says %s, but the rocket is armed: staying on %s "
                       "until it is back in READY",
                 r ? loraRegionId(r) : "no region",
                 g_lora_active_region ? loraRegionId(g_lora_active_region) : "no region");
    }
    if (latched)
    {
        ESP_LOGW("OC", "[REGION] GNSS fix decided: %s for this power-on",
                 lora_region_latch.fix_region ? loraRegionId(lora_region_latch.fix_region)
                                              : "no region (not in the table)");
        loraRegionSaveUsed();
        loraRegionApplyEffective("GNSS fix");
        sendCurrentConfig();   // the app shows the fix's region beside the override
    }
}

// The radio half of a region change, on the task that owns the radio.  Retries
// next loop while the radio is mid-transmit.
static void serviceLoraRegionMove()
{
    if (!lora_region_move_owed) return;
    if (freq_locked_for_flight)
    {
        // Cannot happen (changes are refused in flight); never retune a flight.
        lora_region_move_owed = false;
        return;
    }
    if (!lora_comms.reconfigure(loraRendezvousMHz(), LORA_FACTORY_RENDEZVOUS_SF,
                                loraRendezvousBwKHz(), LORA_FACTORY_RENDEZVOUS_CR,
                                loraRendezvousTxDbm(), /*wait_for_tx=*/false))
    {
        return;
    }
    lora_comms.startReceive();
    lora_in_rx_mode = true;
    // A hop session ran on the old region's table: end it.  updateHopFromState
    // below starts a fresh one on the new table, if the link mode and the new
    // region allow hopping, with its bootstrap on the new rendezvous.
    hop_active_         = false;
    hop_stepper_.bootstrap_left = 0;
    hop_fallback_state  = HopFallbackState::NORMAL;
    hop_pause_until_ms  = 0;
    hop_needs_retune_   = false;   // the radio is on lora_freq_mhz already
    rendezvous_state    = RocketRendezvousState::IDLE;
    loraCommitSessionConfig(loraRendezvousMHz(), loraRendezvousBwKHz(),
                            LORA_FACTORY_RENDEZVOUS_SF, LORA_FACTORY_RENDEZVOUS_CR,
                            loraRendezvousTxDbm());
    lora_region_move_owed = false;
    ESP_LOGW("OC", "[REGION] on %s rendezvous: %.3f MHz BW%.0f %d dBm",
             g_lora_active_region ? loraRegionId(g_lora_active_region) : "no-region",
             (double)lora_freq_mhz, (double)lora_bw_khz, (int)lora_tx_power);
    updateHopFromState(latest_rocket_state);
}

// The user's override (BLE or relayed uplink cmd 85; 0 = Automatic).
static bool applyLoraRegionOverride(uint8_t code, const char* src)
{
    const bool in_flight = freq_locked_for_flight || latest_rocket_state == INFLIGHT;
    if (!loraRegionLatchSetOverride(lora_region_latch, code, in_flight))
    {
        ESP_LOGW("LORA", "%s region override %u REFUSED: %s", src, (unsigned)code,
                 in_flight ? "in flight" : "not a region this build knows");
        // #2028: the apps keep the pick they sent until a readback; send one,
        // so Settings shows the region the rocket kept.
        sendCurrentConfig();
        return false;
    }
    if (lora_region_prefs.begin("lregion", false))
    {
        lora_region_prefs.putUChar("ovr", code);
        lora_region_prefs.end();
    }
    if (loraKeptOnUserRegion(lora_kept, code)) loraKeptWrite();
    ESP_LOGI("LORA", "%s region override: %s", src, code ? loraRegionId(code) : "Automatic");
    loraRegionApplyEffective(src);
    sendCurrentConfig();
    return true;
}

// The user's pad rate override (BLE or relayed uplink cmd 87): true = Full
// rate (every frame on the pad, the hourly airtime limit not applied there),
// false = Automatic.  Refused in flight like the region override; in flight
// nothing is held for airtime either way.  RAM only (#2032): every power-on
// starts on Automatic.
static bool applyLoraPadFullRate(bool full, const char* src)
{
    const bool in_flight = freq_locked_for_flight || latest_rocket_state == INFLIGHT;
    if (in_flight)
    {
        ESP_LOGW("LORA", "%s pad rate %s REFUSED: in flight", src, full ? "Full" : "Automatic");
        sendCurrentConfig();   // #2028: the app shows what the rocket kept
        return false;
    }
    lora_pad_full_rate = full;
    ESP_LOGI("LORA", "%s pad rate: %s", src, full ? "Full (hourly airtime limit not applied on the pad)" : "Automatic");
    sendCurrentConfig();
    return true;
}

// The phone's region (BLE cmd 86): used until the rocket's own fix decides.
static void applyLoraPhoneRegion(uint8_t code)
{
    const bool in_flight = freq_locked_for_flight || latest_rocket_state == INFLIGHT;
    const uint8_t before = lora_region_latch.phone;
    // #2019, #2020: armed, no move to another region; flown, no change.
    loraRegionLatchSetPhone(lora_region_latch, code, in_flight,
                            /*armed=*/latest_rocket_state == PRELAUNCH);
    if (lora_region_latch.phone == before) return;
    ESP_LOGI("LORA", "BLE phone region: %s",
             lora_region_latch.phone ? loraRegionId(lora_region_latch.phone) : "none");
    loraRegionSaveUsed();
    loraRegionApplyEffective("phone");
}

static void serviceRocketRendezvous()
{
    if (!config::USE_LORA_RADIO)  return;
    if (!peripherals_initialized) return;
    // Suppress while in flight (#71) or actively hopping (#40 / #41).
    // The hop state machine and the slow-rendezvous cycle both want to
    // own the radio frequency; running them concurrently would have the
    // rocket disappear from the hop sequence every 30 s to visit the
    // rendezvous freq, which defeats the point.
    // INITIALIZATION/READY/LANDED stay eligible — those are recovery /
    // pre-handshake situations where rendezvous is the right behaviour.
    if (freq_locked_for_flight || hop_active_)
    {
        rendezvousExit(freq_locked_for_flight ? "flight locked" : "hopping active");
        return;
    }
    // IREC: on the saved assigned channel the rocket never leaves it (nothing
    // may be sent on another one).  The base station starts there too.
    if (rocketStaysOnKeptChannel(lora_kept, lora_freq_mhz, lora_sf, lora_bw_khz, lora_cr))
    {
        rendezvousExit("on the saved channel");
        return;
    }

    const uint32_t now = millis();

    // Adaptive trigger: short window if we've never received an uplink
    // (BS may genuinely be lost), longer otherwise (BS exists, just idle).
    const uint32_t trigger_ms = (last_uplink_rx_ms == 0)
        ? RENDEZVOUS_TRIGGER_INITIAL_MS
        : RENDEZVOUS_TRIGGER_QUIET_MS;

    // Silence reference: most-recent uplink receipt or, failing that,
    // most-recent READY entry.  If neither has happened (fresh boot,
    // never reached READY), measure from boot itself.
    const uint32_t last_activity_ms = (last_uplink_rx_ms > ready_entry_ms)
        ? last_uplink_rx_ms : ready_entry_ms;
    const uint32_t silent_for = (last_activity_ms > 0)
        ? (now - last_activity_ms) : now;

    // Any fresh uplink breaks silence and returns us to the saved mode.
    if (rendezvous_state != RocketRendezvousState::IDLE &&
        silent_for < trigger_ms)
    {
        rendezvousExit("silence broke");
        return;
    }

    switch (rendezvous_state)
    {
        case RocketRendezvousState::IDLE:
            if (silent_for >= trigger_ms)
            {
                // #398: advance only when the retune actually happened; a
                // busy radio (mid-TX) retries next loop iteration instead of
                // stalling loop_oc for the packet's airtime.
                if (rendezvousHopToRendezvousMode())
                {
                    rendezvous_phase_start_ms = now;
                    rendezvous_state = RocketRendezvousState::ON_RENDEZVOUS;
                    ESP_LOGW("OC", "[RENDEZVOUS] Silent %u s; hop to rendezvous mode %.2f MHz SF%u BW%.0f",
                             (unsigned)(silent_for / 1000),
                             (double)loraRendezvousMHz(),
                             (unsigned)LORA_FACTORY_RENDEZVOUS_SF,
                             (double)loraRendezvousBwKHz());
                }
            }
            break;

        case RocketRendezvousState::ON_RENDEZVOUS:
            if ((now - rendezvous_phase_start_ms) >= RENDEZVOUS_WINDOW_MS)
            {
                if (rendezvousHopToSavedMode())
                {
                    rendezvous_phase_start_ms = now;
                    rendezvous_state = RocketRendezvousState::ON_SAVED;
                }
            }
            break;

        case RocketRendezvousState::ON_SAVED:
            if ((now - rendezvous_phase_start_ms) >= RENDEZVOUS_SAVED_MS)
            {
                if (rendezvousHopToRendezvousMode())
                {
                    rendezvous_phase_start_ms = now;
                    rendezvous_state = RocketRendezvousState::ON_RENDEZVOUS;
                }
            }
            break;
    }
}

// ============================================================================
// Hop-silence rendezvous fallback (#40 / #41 phase 2b)
// ============================================================================
// While hop_active_, periodically check whether we've heard *anything*
// from the base station recently.  If we haven't, briefly park on the
// rendezvous channel/preset so a desynced BS — one whose 3 s
// hop-silence fallback (loop_bs) fired and dropped to its static
// channel — can find us via its existing recovery scan, which sweeps
// to the rendezvous frequency in Phase A.
//
// This mirrors slow_rendezvous (#71) but with hop-aware triggers:
//   • Reference time is the most recent LoRa uplink during the
//     current hop session (or hop entry, if no uplink heard yet).
//     Heartbeats from the BS — safe-window-scheduled, every 10 s
//     (HEARTBEAT_INTERVAL_MS) — bump last_uplink_rx_ms in nominal
//     operation, so this trigger fires only when comms have actually
//     broken.  NOTE the BS must keep heartbeating IN FLIGHT for this
//     to hold: gating heartbeats on freq_locked_for_flight starved
//     this timer and tore the session down every ~33 s (2026-07-16
//     bench; fixed BS-side in serviceHeartbeat).
//   • Visit is a single short window (no on/off oscillation), then we
//     re-bootstrap hopping with a fresh transition packet on
//     lora_freq_mhz so the BS sees a clean re-entry.
//
// Suppressed when slow_rendezvous is busy (it owns the radio in that
// case) and when not actually hopping.  HopFallbackState and its module
// variables live up with the other hop_* state; constants live here
// alongside the service function that uses them.

static constexpr uint32_t HOP_FALLBACK_TRIGGER_INITIAL_MS = 30000;  // never heard BS yet
static constexpr uint32_t HOP_FALLBACK_TRIGGER_QUIET_MS   = 60000;  // BS seen, then silent
static constexpr uint32_t HOP_FALLBACK_VISIT_MS           = 3000;   // park 3 s on rendezvous

static void serviceHopFallback()
{
    if (!hop_active_) return;
    if (rendezvous_state != RocketRendezvousState::IDLE) return;  // slow_rendezvous owns the radio

    const uint32_t now = millis();

    switch (hop_fallback_state)
    {
        case HopFallbackState::NORMAL:
        {
            uint32_t ref;
            uint32_t trigger;
            if (hop_session_uplink_count == 0)
            {
                ref     = hop_active_entered_ms;
                trigger = HOP_FALLBACK_TRIGGER_INITIAL_MS;
            }
            else
            {
                ref     = last_uplink_rx_ms;
                trigger = HOP_FALLBACK_TRIGGER_QUIET_MS;
            }
            if ((now - ref) < trigger) return;
            // #2011: never in flight. The base station follows the schedule
            // in flight anyway, and a visit sends 3 s of telemetry on the
            // rendezvous channel at its low power, where it is not listening
            // (telemetry never slows in flight). The slow rendezvous is held
            // in flight for the same reason (freq_locked_for_flight, #71).
            if (freq_locked_for_flight) return;

            // Trigger: visit the shared hardcoded rendezvous (#105).
            // reconfigure() switches BW/SF/CR/freq atomically (with
            // rollback on failure) — same machinery as slow_rendezvous
            // so the radio handling is identical and well-tested.
            // #1155 item 10: a blocking reconfigure sat in waitTxIdle() for the
            // packet's airtime. Mid-TX, come back next pass — the trigger
            // condition persists.
            if (!lora_comms.canSend()) return;
            if (!lora_comms.reconfigure(loraRendezvousMHz(),
                                         LORA_FACTORY_RENDEZVOUS_SF,
                                         loraRendezvousBwKHz(),
                                         LORA_FACTORY_RENDEZVOUS_CR,
                                         loraRendezvousTxDbm(),
                                         /*wait_for_tx=*/false))
            {
                ESP_LOGE("OC", "[HOP] Visit failed: reconfigure to rendezvous mode");
                return;
            }
            (void)lora_comms.startReceive();
            lora_in_rx_mode = true;
            hop_fallback_phase_start_ms = now;
            hop_fallback_state = HopFallbackState::VISITING_RENDEZVOUS;
            ESP_LOGW("OC", "[HOP] Silence %u s — visiting rendezvous %.2f MHz for %u s",
                     (unsigned)((now - ref) / 1000),
                     (double)loraRendezvousMHz(),
                     (unsigned)(HOP_FALLBACK_VISIT_MS / 1000));
            break;
        }
        case HopFallbackState::VISITING_RENDEZVOUS:
        {
            // A launch cuts a visit short (#2011): back to the schedule now.
            if ((now - hop_fallback_phase_start_ms) < HOP_FALLBACK_VISIT_MS &&
                !freq_locked_for_flight) return;

            // Visit done.  Reconfigure back to the saved channel and
            // restart hopping with fresh start-of-hopping frames so the BS
            // sees a clean transition on lora_freq_mhz.  The hop position
            // kept counting periods through the visit, so the entry channel
            // is where a base station still following us expects us.
            if (!lora_comms.canSend()) return;   // #1155 item 10: mid-TX, retry next pass
            loraHopStepperStart(&hop_stepper_);
            hop_fallback_state = HopFallbackState::NORMAL;   // hopTargetTxDbm: start-frame power
            const int8_t start_dbm = hopTargetTxDbm();
            if (!lora_comms.reconfigure(lora_freq_mhz, lora_sf, lora_bw_khz,
                                         lora_cr, start_dbm,
                                         /*wait_for_tx=*/false))
            {
                ESP_LOGE("OC", "[HOP] Visit failed: reconfigure back to saved params");
                // Stay in VISITING_RENDEZVOUS; will retry on next call.
                hop_fallback_state = HopFallbackState::VISITING_RENDEZVOUS;
                return;
            }
            (void)lora_comms.startReceive();
            lora_in_rx_mode = true;

            hop_idx_          = loraHopStepperNextChannel(&hop_stepper_, hopOrder());
            hop_needs_retune_ = false;  // already on lora_freq_mhz from reconfigure
            // Restart trigger reference so the next visit fires only
            // after a fresh QUIET window (or INITIAL if nothing
            // arrives during this pass either).
            hop_active_entered_ms = now;
            hop_session_uplink_count = 0;
            ESP_LOGI("OC", "[HOP] Visit done — resuming hop (%u start frame(s) at %d dBm)",
                     (unsigned)hop_stepper_.bootstrap_left, (int)start_dbm);
            break;
        }
        case HopFallbackState::PAUSED_FOR_SCAN:
        {
            // Coordinated pause for BS scan (#90).  We're parked on
            // lora_freq_mhz with the operating preset; the BS is
            // sweeping for noise + pushing cmd 15.  When the deadline
            // hits, re-bootstrap hopping identical to a fresh
            // PRELAUNCH entry — including the channel(0) anchor — so
            // both sides re-enter the table cleanly.  Use signed delta
            // to handle millis() wrap.
            if ((int32_t)(now - hop_pause_until_ms) < 0) return;
            loraHopStepperStart(&hop_stepper_);
            hop_idx_                 = loraHopStepperNextChannel(&hop_stepper_, hopOrder());
            // Already on lora_freq_mhz at the one-channel power (cmd 16), which
            // the start-of-hopping frames use too; the retune checks it.
            hop_needs_retune_        = true;
            hop_active_entered_ms    = now;
            hop_session_uplink_count = 0;
            hop_fallback_state       = HopFallbackState::NORMAL;
            hop_pause_until_ms       = 0;
            ESP_LOGI("OC", "[HOP] Pause done — resuming hop (%u start frame(s))",
                     (unsigned)hop_stepper_.bootstrap_left);
            break;
        }
    }
}

// ==========================================================================
// SECTION: Diagnostics and periodic statistics
// ==========================================================================
static void printLoRaPayloadDebug()
{
    if (!config::USE_LORA_RADIO)
    {
        return;
    }

    // #1147 item 6: BOTH frames, into the same struct.
    //
    // This used to build only a FAST frame, with a comment claiming "a SLOW
    // frame would leave most of the printed fields at zero".  It was exactly
    // backwards.  Since the #850 two-frame split, max_alt, max_speed, voltage,
    // current and soc live ONLY in LoRaSlowData, and unpackLoRaFast
    // deliberately does not touch fields it does not carry (the base station
    // depends on that for its forward-fill accumulator).  With a
    // zero-initialised struct and no accumulator here, those five printed as
    // hard zeros on every stats line regardless of the real values — a
    // diagnostic that quietly lied about the battery.
    //
    // The unpackers being additive is precisely what makes this work: FAST
    // first for the position/attitude picture, then SLOW over the top for the
    // fields it owns.
    uint8_t payload[SIZE_OF_LORA_BUDGET] = {0};
    size_t  payload_len = 0;
    if (!buildLoRaPayload(payload, lora_tx_seq, LORA_FRAME_FAST, payload_len))
    {
        return;
    }

    LoRaDataSI decoded = {};
    sensor_converter.unpackLoRaFastBytes(payload, decoded);

    uint8_t slow_payload[SIZE_OF_LORA_BUDGET] = {0};
    size_t  slow_len = 0;
    if (buildLoRaPayload(slow_payload, lora_tx_seq, LORA_FRAME_SLOW, slow_len))
    {
        sensor_converter.unpackLoRaSlowBytes(slow_payload, decoded);
    }
    ESP_LOGI("LORA", "LoRa tx sats/pdop=%u/%.1f | ecef(m)=%.0f,%.0f,%.0f | alt/rate/max/mspd=%.1f/%.1f/%.1f/%.1f",
                  (unsigned)decoded.num_sats,
                  (double)decoded.pdop,
                  (double)decoded.ecef_x,
                  (double)decoded.ecef_y,
                  (double)decoded.ecef_z,
                  (double)decoded.pressure_alt,
                  (double)decoded.altitude_rate,
                  (double)decoded.max_alt,
                  (double)decoded.max_speed);
    ESP_LOGI("LORA", "LoRa tx state/flags=%u/%u%u%u%u | acc=%.1f,%.1f,%.1f | gyro=%.1f,%.1f,%.1f | v/i/soc=%.2f/%.0f/%.0f | pyro=0x%02x | flight=%u",
                  (unsigned)decoded.rocket_state,
                  decoded.launch_flag ? 1U : 0U,
                  decoded.vel_u_apogee_flag ? 1U : 0U,
                  decoded.alt_apogee_flag ? 1U : 0U,
                  decoded.alt_landed_flag ? 1U : 0U,
                  (double)decoded.acc_x,
                  (double)decoded.acc_y,
                  (double)decoded.acc_z,
                  (double)decoded.gyro_x,
                  (double)decoded.gyro_y,
                  (double)decoded.gyro_z,
                  (double)decoded.voltage,
                  (double)decoded.current,
                  (double)decoded.soc,
                  (unsigned)decoded.pyro,
                  (unsigned)decoded.flight_id);
}

// #398: per-task CPU utilization sampler.
//
// The launch-activation window (~4 s) co-stalls everything on loop_oc, which
// the bench (issue #398 comment 2) read as core-1 CPU starvation by a task
// ABOVE the parser's prio 6 — prime suspect the prio-20 i2c_slv_tx serve, or
// ISR load during the prepareFlight erase burst. This dumps, once per stats
// interval, each task's run-time delta (µs of CPU consumed since the last
// call) as a percent of the wall interval, sorted high-to-low, plus core-1
// utilization derived from the IDLE1 idle task. During the launch window the
// hog's share spikes, naming it without a full scheduling trace.
//
// Needs configUSE_TRACE_FACILITY + configGENERATE_RUN_TIME_STATS (set in this
// project's sdkconfig.defaults). ulRunTimeCounter is the esp_timer µs clock.
#if (configUSE_TRACE_FACILITY == 1) && (configGENERATE_RUN_TIME_STATS == 1)
static void logTaskCpuDeltas(uint32_t dt_ms)
{
    if (!config::PROFILE_TASK_CPU) return;

    // Single call site (printStats on oc_loop), so these can be static — keeps
    // ~3 KB of snapshot off a stack that already runs deep into BLE sendTelemetry.
    static constexpr UBaseType_t MAXT = 48;
    struct Prev { TaskHandle_t h; uint32_t rt; };
    static Prev prev[MAXT];
    static UBaseType_t prev_n = 0;
    static bool primed = false;

    static TaskStatus_t now[MAXT];
    uint32_t total_run = 0;
    const UBaseType_t n = uxTaskGetSystemState(now, MAXT, &total_run);
    if (n == 0)
    {
        static bool warned = false;
        if (!warned) { warned = true; ESP_LOGW("TASKCPU", "task count > %u — profiler disabled", (unsigned)MAXT); }
        return;
    }

    struct Row { const char* name; UBaseType_t prio; int core; uint32_t d; };
    static Row rows[MAXT];
    UBaseType_t rown = 0;
    uint32_t idle1_d = 0;
    for (UBaseType_t i = 0; i < n; ++i)
    {
        const uint32_t cur = (uint32_t)now[i].ulRunTimeCounter;
        uint32_t before = cur;   // unseen task → 0 delta this round
        for (UBaseType_t j = 0; j < prev_n; ++j)
            if (prev[j].h == now[i].xHandle) { before = prev[j].rt; break; }
        const uint32_t d = cur - before;   // uint32 subtraction wraps correctly
        int core = -1;
        #if (configTASKLIST_INCLUDE_COREID == 1)
        core = (int)now[i].xCoreID;        // 0, 1, or tskNO_AFFINITY (-1)
        #endif
        rows[rown++] = { now[i].pcTaskName, now[i].uxCurrentPriority, core, d };
        if (now[i].pcTaskName && strcmp(now[i].pcTaskName, "IDLE1") == 0)
            idle1_d = d;
    }

    // Persist this snapshot for the next interval's delta.
    prev_n = (n < MAXT) ? n : MAXT;
    for (UBaseType_t i = 0; i < prev_n; ++i)
        prev[i] = { now[i].xHandle, (uint32_t)now[i].ulRunTimeCounter };

    if (!primed) { primed = true; return; }   // first call has no baseline

    const uint32_t win_us = dt_ms * 1000u;
    if (win_us == 0) return;

    // Partial selection sort: bring the top-K consumers to the front.
    const UBaseType_t K = (rown < 6) ? rown : 6;
    for (UBaseType_t a = 0; a < K; ++a)
    {
        UBaseType_t best = a;
        for (UBaseType_t b = a + 1; b < rown; ++b)
            if (rows[b].d > rows[best].d) best = b;
        if (best != a) { Row t = rows[a]; rows[a] = rows[best]; rows[best] = t; }
    }

    // Core-1 utilization = fraction of the interval IDLE1 did NOT run. Clamp:
    // tickless-idle skew can make idle1_d edge just past the wall interval.
    const uint32_t idle1_pct = (idle1_d >= win_us) ? 100u : (idle1_d * 100u) / win_us;
    const uint32_t core1_util = 100u - idle1_pct;

    char line[256];
    int off = snprintf(line, sizeof(line), "win=%lums core1_util=%lu%% top:",
                       (unsigned long)dt_ms, (unsigned long)core1_util);
    for (UBaseType_t a = 0; a < K && off > 0 && off < (int)sizeof(line) - 1; ++a)
    {
        const uint32_t pct = (rows[a].d * 100u) / win_us;
        off += snprintf(line + off, sizeof(line) - off, " %s[c%d p%lu]=%lu%%",
                        rows[a].name ? rows[a].name : "?", rows[a].core,
                        (unsigned long)rows[a].prio, (unsigned long)pct);
    }
    ESP_LOGW("TASKCPU", "%s", line);
}
#else
static inline void logTaskCpuDeltas(uint32_t) {}   // stats facility not compiled in
#endif

static void printStats()
{
    const uint32_t now = millis();

    // #524: re-emit the last transfer's summary for a few minutes so a BATTERY
    // download can still be read back — plug USB in afterwards and attach with
    // `idf.py monitor --no-reset`. See s_xfer_summary.
    if (s_xfer_summary[0] != '\0' && (int32_t)(s_xfer_reprint_until_ms - now) > 0 &&
        (int32_t)(now - s_xfer_next_reprint_ms) >= 0)
    {
        s_xfer_next_reprint_ms = now + XFER_REPRINT_EVERY_MS;
        ESP_LOGW("BLE", "%s", s_xfer_summary);
    }

    if ((now - last_stats_ms) < config::STATS_PERIOD_MS)
    {
        return;
    }
    const uint32_t dt = now - last_stats_ms;
    last_stats_ms = now;

    // --- Low-power mode: send minimal BLE telemetry only ---
    if (!pwr_pin_on)
    {
        // Skip the INA230 I2C poll while an OTA is in flight (#17): the slot's
        // flash erases (a 4 KB sector at a time as chunks arrive) collide with
        // the gauge transaction, logging spurious I2C timeouts.
        // The telemetry push below still runs so the app sees liveness +
        // OTA status during the flash.
        if (!ble_app.isOtaActive())
        {
            readINA230Power();
        }

        TR_BLE_To_APP::TelemetryData ble_telem = {};
        if (latest_power_valid)
        {
            POWERDataSI p = {};
            sensor_converter.convertPowerData(latest_power_raw, p);
            ble_telem.soc = p.soc;
            ble_telem.battery_code = battery::codeOf(p.soc);   // "btp"
            ble_telem.current = p.current;
            ble_telem.voltage = ocBatteryVolts(p.voltage);
            ble_telem.cam_current   = p.cam_current;    // #850
            ble_telem.servo_current = p.servo_current;  // #850
            // The wrong pack is worth saying before anyone powers the rocket
            // on. With the rail off this frame otherwise carries no health.
            if (packRefusesFireTest())
                ble_telem.sensor_health = shSet(0u, SH_BATT_SHIFT, SH_BAD);
        }
        else
        {
            ble_telem.soc = NAN;
            ble_telem.current = NAN;
            ble_telem.voltage = NAN;
        }
        // #1166: hold-up cap voltage + verdict (NaN / 0 = not on this board).
        ble_telem.scap_voltage = holdup_scap_v;
        ble_telem.holdup_state = holdup_tracker.state;
        ble_telem.gnss_imu = fcGnssImuNow();
        ble_telem.gnss_imu_why = fcGnssImuWhyNow();
        ble_telem.gnss_track = fcGnssTrackNow(false);   // no fix record here; unknown once the FC's report is old
        ble_telem.mount = fcMountNow();
        ble_telem.lora_region = g_lora_active_region;   // "lrg"
        fillModemTelem(ble_telem);
        fillPyroFaultTelem(ble_telem);   // #1553
        ble_telem.latitude = NAN;
        ble_telem.longitude = NAN;
        ble_telem.gdop = NAN;
        ble_telem.num_sats = 0;
        ble_telem.state = "OFF";
        ble_telem.camera_recording = false;
        ble_telem.logging_active = false;
        ble_telem.active_file = "";
        ble_telem.rx_kbs = NAN;
        ble_telem.wr_kbs = NAN;
        ble_telem.frames_rx = 0;
        ble_telem.frames_drop = 0;
        ble_telem.max_alt_m = NAN;
        ble_telem.max_speed_mps = NAN;
        ble_telem.pressure_alt = NAN;
        ble_telem.altitude_rate = NAN;
        ble_telem.vel_e = NAN;
        ble_telem.vel_n = NAN;
        ble_telem.vel_u = NAN;
        ble_telem.burnout_flag = false;
        ble_telem.rssi = NAN;
        ble_telem.snr = NAN;
        ble_telem.roll = NAN;
        ble_telem.pitch = NAN;
        ble_telem.yaw = NAN;
        ble_telem.roll_cmd = NAN;
        ble_telem.bs_soc = NAN;
        ble_telem.bs_voltage = NAN;
        ble_telem.bs_current = NAN;
        ble_telem.pwr_pin_on = false;
        ble_telem.battery_slept = PackSleep::tells(pack_slept_last_run, esp_timer_get_time() / 1000);   // "slp"
        ble_app.sendTelemetry(ble_telem);
        if (ble_telem.battery_slept && pack_slept_untold && ble_app.isConnected() && ble_app.isReadyForNotify())
        {
            pack_slept_untold = false;   // told: not again at the next boot
            prefs.begin("battery", false);
            prefs.remove("slept");
            prefs.end();
        }
        // OC boots into low-power mode, so this is the path that runs right
        // after a post-OTA reboot + app reconnect — the critical place to
        // validate the new image. Gate on a live connection so we only cancel
        // rollback once we've proven BLE works end-to-end with a client (#8).
        if (ble_app.isConnected() && maybeMarkOtaValid()) fc_identity_dirty = true;
        // #1155 item 16: keep the task-CPU profiler's baseline fresh while we
        // sit here, else the first active-mode window divided a whole rail-off
        // period of run time by 1 s (percentages in the thousands,
        // core1_util=0%). dt 0 = re-snapshot only, no line printed.
        logTaskCpuDeltas(0);
        return;
    }

    // --- Active mode: full stats and telemetry ---
    TR_LogToFlashStats s = {};
    logger.getStats(s);

    // Flash-space stats for the app's storage bar (every ~3 s on a live BLE
    // link): the raw block counts, how full the card is now. ocStorageHealth()
    // judges the room the next arm will leave instead (#1758). Accurate on a
    // direct rocket connection.
    if (ble_app.isConnected())
    {
        static uint32_t last_storage_stats_ms = 0;
        const uint32_t now_ss = millis();
        if (now_ss - last_storage_stats_ms >= 3000U)
        {
            last_storage_stats_ms = now_ss;
            RocketStorageStatsData rss = {};
            if (flightlog.isInitialized())
            {
                const auto& fcfg = flightlog.config();
                rss.flight_region_blocks = (uint16_t)(fcfg.flight_region_end - fcfg.flight_region_start);
                rss.used_blocks   = (uint16_t)flightlog.bitmap().countInState(tr_flightlog::BLOCK_ALLOCATED);
                rss.free_blocks   = (uint16_t)flightlog.bitmap().countInState(tr_flightlog::BLOCK_FREE);
                rss.bad_blocks    = (uint16_t)flightlog.bitmap().countInState(tr_flightlog::BLOCK_BAD);
                rss.system_blocks = (uint16_t)(fcfg.flight_region_start + 4u);  // LFS region + 4 metadata
                rss.flight_count  = (uint16_t)flightlog.index().size();
                // #671: runtime block size — 256 on the V8 part, 128 on the
                // GD5F parts. The wire struct is self-describing, so the app
                // scales by this field.
                rss.block_size_kb = (uint16_t)(flightlog.pageSize() * flightlog.pagesPerBlock() / 1024u);
                rss.flags         = RSS_FLAG_INITIALIZED;
                if (flightlog.autoEvictedCount() > 0)  // #315: rolling-buffer evicted this session
                    rss.flags |= RSS_FLAG_AUTO_EVICTED;
            }
            // #1271: DELIBERATELY outside the isInitialized() guard above. A
            // blind-window loss is a fact about a past flight, not about the
            // current state of the log surface — and if the flight log failed
            // to come up, the operator needs this MORE, not less. Inside the
            // guard it would vanish in exactly the degraded state that follows
            // a failure.
            if (oc_blind_window_launches > 0)
            {
                rss.flags |= RSS_FLAG_BLIND_LAUNCH;
                oc_blind_window_reported = oc_blind_window_launches;
            }
            rss.flags |= RSS_FLAG_HEARS_LAUNCH;   // #2157 E5: no app warning needed
            ble_app.sendStorageStats(0xCC, reinterpret_cast<const uint8_t*>(&rss), sizeof(rss));
        }
    }

    // Capture GNSS timestamp for the active log file (when available)
    if (s.logging_active && latest_gnss_valid && latest_gnss_si.year > 2000)
    {
        uint16_t ts_year   = latest_gnss_si.year;
        uint8_t  ts_month  = latest_gnss_si.month;
        uint8_t  ts_day    = latest_gnss_si.day;
        uint8_t  ts_hour   = latest_gnss_si.hour;
        uint8_t  ts_minute = latest_gnss_si.minute;
        uint8_t  ts_second = latest_gnss_si.second;

        // Sim mode uses hardcoded GNSS date (2025-01-01 12:00:xx).
        // Substitute phone-synced time for unique filenames.
        if (phone_time_valid &&
            ts_year == 2025 && ts_month == 1 && ts_day == 1 &&
            ts_hour == 12 && ts_minute == 0)
        {
            // #1155 item 3: same calendar carry as the flight filename.
            const tr_wall_clock::Civil now = tr_wall_clock::advance(
                { phone_utc_year, phone_utc_month, phone_utc_day,
                  phone_utc_hour, phone_utc_minute, phone_utc_second },
                (millis() - phone_sync_millis) / 1000);
            ts_year   = now.year;
            ts_month  = now.month;
            ts_day    = now.day;
            ts_hour   = now.hour;
            ts_minute = now.minute;
            ts_second = now.second;
        }

        logger.setFileTimestamp(logger.currentFilename(),
                               ts_year, ts_month, ts_day,
                               ts_hour, ts_minute, ts_second);
    }

    const uint64_t rx_delta = s.bytes_received - prev_bytes_rx;
    const uint64_t nand_delta = s.bytes_written_nand - prev_bytes_nand;
    const uint64_t i2s_dma_delta = i2s_dma_bytes - prev_i2s_dma_bytes;
    const uint32_t ring_overrun_delta = s.ring_overruns - prev_ring_overruns;
    const uint32_t ring_drop_oldest_delta = s.ring_drop_oldest_bytes - prev_ring_drop_oldest_bytes;
    const uint32_t ring_bad_sof_delta = s.ring_bad_sof_clears - prev_ring_bad_sof_clears;
    prev_bytes_rx = s.bytes_received;
    prev_bytes_nand = s.bytes_written_nand;
    prev_i2s_dma_bytes = i2s_dma_bytes;
    prev_ring_overruns = s.ring_overruns;
    prev_ring_drop_oldest_bytes = s.ring_drop_oldest_bytes;
    prev_ring_bad_sof_clears = s.ring_bad_sof_clears;

    const float rx_kbs = (dt > 0) ? ((float)rx_delta / (float)dt) : 0.0f;
    const float wr_kbs = (dt > 0) ? ((float)nand_delta / (float)dt) : 0.0f;
    const float raw_rx_kbs = (dt > 0) ? ((float)i2s_dma_delta / (float)dt) : 0.0f;
    const uint32_t d_query = msg_count_query - prev_msg_count_query;
    const uint32_t d_ism6 = msg_count_ism6 - prev_msg_count_ism6;
    const uint32_t d_bmp = msg_count_bmp - prev_msg_count_bmp;
    const uint32_t d_mmc = msg_count_mmc - prev_msg_count_mmc;
    const uint32_t d_iis2mdc = msg_count_iis2mdc - prev_msg_count_iis2mdc;
    const uint32_t d_gnss = msg_count_gnss - prev_msg_count_gnss;
    const uint32_t d_non_sensor = msg_count_non_sensor - prev_msg_count_non_sensor;
    const uint32_t d_power = msg_count_power - prev_msg_count_power;
    const uint32_t d_start_logging = msg_count_start_logging - prev_msg_count_start_logging;
    const uint32_t d_end_flight = msg_count_end_flight - prev_msg_count_end_flight;
    const uint32_t d_unknown = msg_count_unknown - prev_msg_count_unknown;
    const uint32_t d_logonly = msg_count_logonly - prev_msg_count_logonly;   // #569
    const float hz_scale = (dt > 0U) ? (1000.0f / (float)dt) : 0.0f;
    const float hz_query = (float)d_query * hz_scale;
    const float hz_ism6 = (float)d_ism6 * hz_scale;
    const float hz_bmp = (float)d_bmp * hz_scale;
    const float hz_mmc = (float)d_mmc * hz_scale;
    const float hz_iis2mdc = (float)d_iis2mdc * hz_scale;
    const float hz_gnss = (float)d_gnss * hz_scale;
    const float hz_non_sensor = (float)d_non_sensor * hz_scale;
    const float hz_power = (float)d_power * hz_scale;
    const float hz_start_logging = (float)d_start_logging * hz_scale;
    const float hz_end_flight = (float)d_end_flight * hz_scale;
    const float hz_unknown = (float)d_unknown * hz_scale;
    const float hz_logonly = (float)d_logonly * hz_scale;   // #569
    // #1485: IMU batches, and the samples they unpacked into. Not behind
    // VERBOSE_DEBUG: it is the one line that says the batch path is alive,
    // and it prints only while batches arrive.
    {
        static uint32_t prev_batches = 0;
        static uint32_t prev_batch_bad = 0;
        const uint32_t d_batches = ism6_batches - prev_batches;
        const uint32_t d_batch_bad = ism6_batch_bad - prev_batch_bad;
        prev_batches = ism6_batches;
        prev_batch_bad = ism6_batch_bad;
        if (d_batches > 0U || d_batch_bad > 0U)
        {
            ESP_LOGI("OC", "[I2S] imu batches %.0f/s -> samples %.0f/s, bad %lu",
                     (double)((float)d_batches * hz_scale), (double)hz_ism6,
                     (unsigned long)d_batch_bad);
        }
    }
    prev_msg_count_query = msg_count_query;
    prev_msg_count_ism6 = msg_count_ism6;
    prev_msg_count_bmp = msg_count_bmp;
    prev_msg_count_mmc = msg_count_mmc;
    prev_msg_count_iis2mdc = msg_count_iis2mdc;
    prev_msg_count_gnss = msg_count_gnss;
    prev_msg_count_non_sensor = msg_count_non_sensor;
    prev_msg_count_power = msg_count_power;
    prev_msg_count_start_logging = msg_count_start_logging;
    prev_msg_count_end_flight = msg_count_end_flight;
    prev_msg_count_unknown = msg_count_unknown;
    prev_msg_count_logonly = msg_count_logonly;   // #569

    // I2S RX-side stall instrumentation (#104 follow-up).  Snapshot the
    // counters first, then reset them so the next window measures peaks
    // since this print only.  Together they catch the FC→OC→bin loss path:
    //   rx_ovf      - bytes silently lost at DMA→rx_ring boundary
    //                 (the silent killer; nothing else flags this)
    //   rx_peak     - high-water of rx_ring fill since last print
    //                 (high but not overflowing = parser barely keeping up)
    //   parser_max  - longest single parseRxStream() call since last print
    //                 (catches parser stalls that the LFS/NAND timers miss)
    //   flash_stall - longest flash-cache-off stretch the RX ISR saw (#1659)
    // Taken before the LogBufferStats record below, which logs the same
    // window (#1659): until then they reached only the console.
    static uint32_t s_prev_rx_ovf = 0;
    const uint32_t  cur_rx_ovf  = rx_ring_overflow_drops;
    const uint32_t  d_rx_ovf    = cur_rx_ovf - s_prev_rx_ovf;
    s_prev_rx_ovf = cur_rx_ovf;
    const uint32_t  cur_rx_peak = rx_ring_peak_fill;
    rx_ring_peak_fill = 0;
    const uint32_t  cur_parser  = parser_iter_max_us;
    parser_iter_max_us = 0;
    const uint32_t  cur_flash_stall = rx_flash_stall_max_us;
    rx_flash_stall_max_us = 0;

    // Persist a LogBufferStats snapshot once per stats interval (~1 Hz) into
    // the flight log so post-flight tooling can read the per-flight peak
    // without needing VERBOSE_DEBUG serial captures.  Cheap (52 B payload +
    // 8 B frame overhead = 60 B/s) and enqueueFrame() internally drops the
    // frame when no session/file is open, so off-session traffic is zero.
    {
        LogBufferStatsData lbs = {};
        lbs.time_us = (uint32_t)esp_timer_get_time();
        lbs.ring_size = s.ring_size;
        lbs.ring_fill = s.ring_fill;
        lbs.ring_highwater = s.ring_highwater;
        lbs.ring_overruns = s.ring_overruns;
        lbs.ring_drop_oldest_bytes = s.ring_drop_oldest_bytes;
        lbs.ring_bad_sof_clears = s.ring_bad_sof_clears;
        // #1659: the link's receive side, the same window as LOG TIMING.
        lbs.rx_peak = cur_rx_peak;
        lbs.rx_overflow_bytes = cur_rx_ovf;
        lbs.rx_bad_crc = frames_bad_crc;
        lbs.rx_resync_bytes = (uint32_t)parser_resync_drops;
        lbs.parser_max_us = cur_parser;
        lbs.flash_stall_max_us = cur_flash_stall;

        uint8_t lbs_frame[MAX_FRAME];
        size_t  lbs_frame_len = 0;
        if (TR_I2C_Interface::packMessage(LOG_BUFFER_STATS_MSG,
                                           (const uint8_t*)&lbs,
                                           sizeof(lbs),
                                           lbs_frame, sizeof(lbs_frame),
                                           lbs_frame_len))
        {
            (void)logger.enqueueFrame(lbs_frame, lbs_frame_len);
        }
    }

    // #1658: and which computer this is, so a log names the computer that
    // wrote it even when no phone downloaded it. Every interval rather than
    // once at file open: the pre-launch ring keeps only about a second, so a
    // one-shot frame would be gone after a pad wait. 76 B/s; dropped, like the
    // record above, when no session is open.
    {
        OcIdentityData oid = {};   // zeroed: the string fields come out NUL-padded
        oid.time_us = (uint32_t)esp_timer_get_time();
        oid.version = OC_IDENTITY_VERSION;
        oid.network_id = network_id;
        oid.rocket_id = rocket_id;
        // As the FC fills FlightSettingsData::board_rev_code: the provisioned
        // board, else what this image was built for, marked as only a claim.
        oid.board_rev_code = oc_board_rev[0]
            ? board_identity::encodeRevCode(oc_board_rev, false)
            : board_identity::encodeRevCode(TR_BOARD_REV_STR, true);
        memcpy(oid.unit_id, unit_id_hex, strnlen(unit_id_hex, sizeof(oid.unit_id)));
        memcpy(oid.unit_name, unit_name, strnlen(unit_name, sizeof(oid.unit_name)));
        if (const esp_app_desc_t* d = esp_app_get_description())
            memcpy(oid.fw_version, d->version, strnlen(d->version, sizeof(oid.fw_version)));

        uint8_t oid_frame[MAX_FRAME];
        size_t  oid_frame_len = 0;
        if (TR_I2C_Interface::packMessage(OC_IDENTITY_MSG,
                                           (const uint8_t*)&oid, sizeof(oid),
                                           oid_frame, sizeof(oid_frame),
                                           oid_frame_len))
        {
            (void)logger.enqueueFrame(oid_frame, oid_frame_len);
        }
    }

    if (config::VERBOSE_DEBUG)
    {
    // Denominator is s.ring_size (the runtime ring capacity) — used to show
    // 64 KB when the RAM-only fallback ring is in use even with MRAM wired,
    // which obscured the real headroom on the 128 KB MR25H10.
    ESP_LOGI("OC", "RX %.1f KB/s | WR %.1f KB/s | frames rx/drop/bad=%lu/%lu/%lu | RING=%lu/%lu (hi=%lu)",
                  (double)rx_kbs,
                  (double)wr_kbs,
                  (unsigned long)s.frames_received,
                  (unsigned long)s.frames_dropped,
                  (unsigned long)frames_bad_crc,
                  (unsigned long)s.ring_fill,
                  (unsigned long)s.ring_size,
                  (unsigned long)s.ring_highwater);
    ESP_LOGI("OC", "RING interval peak/overrun/drop_oldest_bytes/bad_sof=%lu/%lu/%lu/%lu (bad_sof_total=%lu)",
                  (unsigned long)s.ring_interval_peak,   // #1235 item 6: a real high-water
                  (unsigned long)ring_overrun_delta,
                  (unsigned long)ring_drop_oldest_delta,
                  (unsigned long)ring_bad_sof_delta,
                  (unsigned long)s.ring_bad_sof_clears);
    ESP_LOGI("OC", "i2s dma reads/bytes=%lu/%llu",
                  (unsigned long)i2s_dma_reads,
                  (unsigned long long)i2s_dma_bytes);
    ESP_LOGI("OC", "i2s dma_rx=%.1f KB/s | ring_drops=%lu | cmd_drops=%lu | parser_drops resync/len/crc=%llu/%llu/%lu",
                  (double)raw_rx_kbs,
                  (unsigned long)rx_ring_overflow_drops,
                  (unsigned long)cmd_ring_drop_count,
                  (unsigned long long)parser_resync_drops,
                  (unsigned long long)parser_len_drops,
                  (unsigned long)frames_bad_crc);
    if constexpr (kSupplyStatusWired)
    {
        // The latch's counts, which the flight log carries (#1409): the
        // interrupt's falls as well as the poll's.
        portENTER_CRITICAL(&supply_mux);
        const unsigned pg_falls    = supply_rtc.pg_rail.falls;
        const unsigned vbuck_falls = supply_rtc.vbuck_ok.falls;
        portEXIT_CRITICAL(&supply_mux);
        ESP_LOGI("PWR", "[SUPPLY] PG_RAIL=%d VBUCK_OK=%d falls=%u/%u (#1593)",
                 supply_pg_rail.high ? 1 : 0, supply_vbuck_ok.high ? 1 : 0,
                 pg_falls, vbuck_falls);
    }
    // #1155 item 15: page/block were never updated after begin() and printed
    // "page=0 block=1" for the whole flight — a wedged-writer look-alike.
    ESP_LOGI("LOG", "logging=%c file=%s prog_fail=%lu erase_fail=%lu",
                  s.logging_active ? 'Y' : 'N',
                  logger.currentFilename(),
                  (unsigned long)s.nand_prog_fail,
                  (unsigned long)s.nand_erase_fail);
    ESP_LOGI("CFG", "cfg fs=%u/%u/%u rot_z(ism/mmc)=%.2f/%.2f deg v%u",
                  (unsigned)last_query_cfg.ism6_low_g_fs_g,
                  (unsigned)last_query_cfg.ism6_high_g_fs_g,
                  (unsigned)last_query_cfg.ism6_gyro_fs_dps,
                  (double)((float)last_query_cfg.ism6_rot_z_cdeg / 100.0f),
                  (double)((float)last_query_cfg.mmc_rot_z_cdeg / 100.0f),
                  (unsigned)last_query_cfg.format_version);
    ESP_LOGI("OC", "msg Hz q/ism6/bmp/mmc/iis2mdc/gnss/ns/pwr/st/en/unk/lo=%.1f/%.1f/%.1f/%.1f/%.1f/%.1f/%.1f/%.1f/%.1f/%.1f/%.1f/%.1f",
                  (double)hz_query,
                  (double)hz_ism6,
                  (double)hz_bmp,
                  (double)hz_mmc,
                  (double)hz_iis2mdc,
                  (double)hz_gnss,
                  (double)hz_non_sensor,
                  (double)hz_power,
                  (double)hz_start_logging,
                  (double)hz_end_flight,
                  (double)hz_unknown,
                  (double)hz_logonly);   // #569: log-only ≠ unknown
    if (config::USE_LORA_RADIO)
    {
        TR_LoRa_Comms::Stats ls = {};
        lora_comms.getStats(ls);
        // txmute= is here so a flat tx_ok reads as "muted on purpose" rather
        // than "radio broken" — that is the whole diagnostic value of the field.
        ESP_LOGI("LORA", "LoRa en=%c txmute=%c tx_start/ok/fail=%lu/%lu/%lu local_ok/fail=%lu/%lu last_err=%d tx=%c",
                      ls.enabled ? 'Y' : 'N',
                      lora_tx_disabled ? 'Y' : 'N',
                      (unsigned long)ls.tx_started,
                      (unsigned long)ls.tx_ok,
                      (unsigned long)ls.tx_fail,
                      (unsigned long)lora_tx_ok,
                      (unsigned long)lora_tx_fail,
                      (int)ls.last_error,
                      ls.transmitting ? 'Y' : 'N');
        printLoRaPayloadDebug();
    }
    // I2S pipeline stats
    {
        static uint32_t prev_dma_cb = 0, prev_ring_ovf = 0,
                         prev_dedup_eq = 0, prev_dedup_lt = 0,
                         prev_stale = 0;
        static uint64_t prev_dma_bytes = 0;
        uint32_t d_cb = dma_cb_count - prev_dma_cb;
        uint64_t d_bytes = i2s_dma_bytes - prev_dma_bytes;
        uint32_t d_ovf = rx_ring_overflow_drops - prev_ring_ovf;
        uint32_t d_stale = stale_drops - prev_stale;
        uint32_t d_dedup_eq = dedup_drops_eq - prev_dedup_eq;
        uint32_t d_dedup_lt = dedup_drops_lt - prev_dedup_lt;
        static uint32_t prev_replay = 0;
        uint32_t d_replay = dedup_replay_drops - prev_replay;
        prev_replay = dedup_replay_drops;
        uint32_t d_parsed = msg_count_ism6 + msg_count_bmp + msg_count_mmc + msg_count_iis2mdc + msg_count_non_sensor + msg_count_gnss;
        static uint32_t prev_total_parsed = 0;
        uint32_t d_p = d_parsed - prev_total_parsed;
        // Calculate non-zero byte percentage
        static uint32_t prev_nz = 0;
        static uint32_t prev_tot = 0;
        uint32_t d_nz = dma_nonzero_bytes - prev_nz;
        uint32_t d_tot = dma_total_bytes - prev_tot;
        float nz_pct = (d_tot > 0) ? (d_nz * 100.0f / d_tot) : 0;

        ESP_LOGI("I2S", "dma_cb=%lu KB=%.1f nz=%.1f%% ovf=%lu dedup_eq=%lu dedup_lt=%lu stale=%lu replay=%lu parsed=%lu frx=%lu fdr=%lu",
                 (unsigned long)d_cb,
                 (double)(d_bytes / 1024.0),
                 (double)nz_pct,
                 (unsigned long)d_ovf,
                 (unsigned long)d_dedup_eq,
                 (unsigned long)d_dedup_lt,
                 (unsigned long)d_stale,
                 (unsigned long)d_replay,
                 (unsigned long)d_p,
                 (unsigned long)s.frames_received,
                 (unsigned long)s.frames_dropped);

        // Print hex dump of first DMA buffer (once)
        if (dma_dump_done && dma_dump_len > 0)
        {
            char hex[64 * 3 + 1];
            size_t n = (dma_dump_len < 48) ? dma_dump_len : 48;
            for (size_t i = 0; i < n; i++)
                sprintf(hex + i * 3, "%02X ", dma_dump_buf[i]);
            hex[n * 3] = '\0';
            ESP_LOGI("I2S", "DMA sample (%u bytes): %s", (unsigned)dma_dump_len, hex);
            dma_dump_done = false;
            dma_dump_len = 0;
        }

        // Compact LoRa uplink stats
        if (config::USE_LORA_RADIO)
        {
            TR_LoRa_Comms::Stats ls = {};
            lora_comms.getStats(ls);
            // logged= counts LORA_MSG records the flight-log ring accepted.
            // Expect it to track tx= once a session is open, and to stay at 0
            // on the pad with no session — see lora_tx_logged.
            ESP_LOGI("LORA", "LoRa tx=%lu/%lu logged=%lu rx=%lu crc_fail=%lu low_snr=%lu isr=%lu uplink_rx=%lu ul_logged=%lu nid_drop=%lu owner_drop=%lu listen_turns=%lu rxmode=%c",
                          (unsigned long)ls.tx_ok,
                          (unsigned long)ls.tx_fail,
                          (unsigned long)lora_tx_logged,
                          (unsigned long)ls.rx_count,
                          (unsigned long)ls.rx_crc_fail,
                          (unsigned long)lora_low_snr_drops,
                          (unsigned long)ls.isr_count,
                          (unsigned long)lora_uplink_rx_count,
                          (unsigned long)lora_uplink_logged,
                          (unsigned long)lora_uplink_nid_drops,
                          (unsigned long)lora_uplink_owner_drops,
                          (unsigned long)lora_listen_turns,
                          ls.rx_mode ? 'Y' : 'N');
        }

        prev_dma_cb = dma_cb_count;
        prev_dma_bytes = i2s_dma_bytes;
        prev_ring_ovf = rx_ring_overflow_drops;
        prev_dedup_eq = dedup_drops_eq;
        prev_dedup_lt = dedup_drops_lt;
        prev_stale = stale_drops;
        prev_total_parsed = d_parsed;
        prev_nz = dma_nonzero_bytes;
        prev_tot = dma_total_bytes;
    }
    } // End VERBOSE_DEBUG

    // Always-on LFS/NAND stall instrumentation — prints the peak duration of
    // each potentially-slow LittleFS/NAND op observed since the last stats
    // window.  Complements the per-op ESP_LOGW("STALL: …") that fires live
    // whenever any single op exceeds 100 ms.
    ESP_LOGI("LOG TIMING",
             "write=%lu sync=%lu erase=%lu open=%lu close=%lu "
             "activate=%lu clr_ring=%lu iter=%lu us  syncs=%lu erases=%lu ring_peak=%lu "
             "bad_blocks=%lu skips=%lu  "
             "rx_ovf=%lu rx_peak=%lu parser_max=%lu flash_stall=%lu spiw=%lu spih=%lu us  "
             "dpg=%lu dby=%lu pop=%lu wsum=%lu m388=%lu/%lu us",
             (unsigned long)s.write_max_us,
             (unsigned long)s.sync_max_us,
             (unsigned long)s.erase_max_us,
             (unsigned long)s.open_max_us,
             (unsigned long)s.close_max_us,
             (unsigned long)s.activate_max_us,
             (unsigned long)s.clear_ring_max_us,
             (unsigned long)s.flush_iter_max_us,
             (unsigned long)s.syncs_performed,
             (unsigned long)s.nand_erase_ops,
             (unsigned long)s.ring_interval_peak,   // #1235 item 6: tracked in ringPush like rx_peak
             (unsigned long)s.known_bad_blocks,     //   is in rxPush — not a 1 Hz sample of ring_fill
             (unsigned long)s.bad_block_skips,
             (unsigned long)d_rx_ovf,
             (unsigned long)cur_rx_peak,
             (unsigned long)cur_parser,
             (unsigned long)cur_flash_stall,     // #1659
             (unsigned long)s.spi_wait_max_us,   // #398: parser starvation source
             (unsigned long)s.spi_hold_max_us,   // #398
             (unsigned long)s.drain_pages,       // #510: window SUMS — a burst of
             (unsigned long)s.drain_bytes,       //   sub-threshold page writes is
             (unsigned long)s.pop_sum_us,        //   invisible to the maxima above
             (unsigned long)s.write_sum_us,      // #510
             (unsigned long)flightlog.writeLockWaitMaxUs(),   // #510: #388 max/sum —
             (unsigned long)flightlog.writeLockWaitSumUs());  //   mutex share of wsum
    logger.resetIntervalTimings();
    flightlog.resetLockWaitStats();  // #510: same window as the logger sums

    // "LoRa off" reminder, at the DEFAULT log level.  The txmute= field on the
    // LoRa stats line above lives inside the VERBOSE_DEBUG block, which ships
    // false — so on a normal bench capture the only radio evidence is a tx
    // counter that never moves, which reads as a dead radio.  This says which
    // it is, once per stats interval, and costs nothing when transmitting.
    if (config::USE_LORA_RADIO && lora_tx_disabled)
    {
        ESP_LOGW("LORA", "transmit MUTED (\"LoRa off\") — no telemetry or beacon "
                         "going out; still listening for uplink on %.2f MHz",
                 (double)lora_comms.currentFrequencyMHz());
    }

    // #398: per-task CPU deltas over this same interval — pins the core-1 hog
    // that co-stalls loop_oc during the launch-activation window. Uses `dt`
    // (the actual interval) as the denominator so percentages track jitter.
    logTaskCpuDeltas(dt);

    // Send telemetry to BLE app
    TR_BLE_To_APP::TelemetryData ble_telem = {};
    // #1155 item 12: one coherent sample of each cache for this frame.
    const NonSensorData ns      = snapshotNonSensor();
    const GNSSDataSI    gnss    = snapshotGnssSi();
    const ISM6HG256Data ism_raw = snapshotIsm6Raw();
    ble_telem.soc = NAN;
    ble_telem.current = NAN;
    ble_telem.voltage = NAN;
    ble_telem.latitude = NAN;
    ble_telem.longitude = NAN;
    ble_telem.gdop = NAN;
    ble_telem.num_sats = 0;

    // FC boot progress: report it ONLY until the FC's first NonSensorData
    // arrives.  From that moment rocket_state is real and the boot keys would
    // be stale, so they stop being emitted and the app falls back to the state
    // machine.  Before ANY boot frame arrives the keys are absent too, which is
    // itself the "flight computer has not spoken" signal the app needs to
    // distinguish a powered-off FC from a booting one.
    ble_telem.boot_valid      = fc_boot_status_valid && !fc_ns_since_boot;
    ble_telem.boot_step       = fc_boot_status.step;
    ble_telem.boot_degraded   = fc_boot_status.degraded;
    ble_telem.boot_elapsed_ms = fc_boot_status.elapsed_ms;
    if (latest_power_valid)
    {
        POWERDataSI p = {};
        sensor_converter.convertPowerData(latest_power_raw, p);
        ble_telem.soc = p.soc;
        ble_telem.battery_code = battery::codeOf(p.soc);   // "btp"
        ble_telem.current = p.current;
        ble_telem.voltage = ocBatteryVolts(p.voltage);
        // #850: the rail currents ride the same INA230 sample as the pack, on
        // BOTH power states. They were only copied on the low-power path
        // above, so a direct BLE link showed them on the pre-power-on screen
        // and then lost them the moment the FC rail came up — the one place a
        // stalling servo or a dark camera is actually worth watching. The
        // relayed path never had the gap (the LoRa slow frame carries them
        // regardless), which is why #928's live check did not catch it.
        ble_telem.cam_current   = p.cam_current;
        ble_telem.servo_current = p.servo_current;
    }
    // #1166: hold-up cap voltage + verdict (NaN / 0 = not on this board).
    ble_telem.scap_voltage = holdup_scap_v;
    ble_telem.holdup_state = holdup_tracker.state;
    ble_telem.gnss_imu = fcGnssImuNow();
    ble_telem.gnss_imu_why = fcGnssImuWhyNow();
    ble_telem.mount = fcMountNow();
    ble_telem.no_gnss_why = fcNoGnssWhyNow();   // only here: the OFF frame's "h" never says GNSS-absent
    ble_telem.self_powered = boot_token_powered;   // #2157: what the FC's blue blink says (boot_cue_policy.h)
    ble_telem.restored_flight = restoredFlightInProgress();
    ble_telem.lora_region = g_lora_active_region;   // "lrg": the LoRa region this rocket transmits under
    fillModemTelem(ble_telem);
    fillPyroFaultTelem(ble_telem);   // #1553
    if (latest_gnss_valid)
    {
        ble_telem.latitude = gnss.lat;
        ble_telem.longitude = gnss.lon;
        ble_telem.gdop = gnss.pdop;
        ble_telem.num_sats = (int)gnss.num_sats;
        // #552: clamp rather than wrap — a wrapped accuracy reads as a good
        // fix, which is the one thing this field exists to prevent.
        {
            const float ha = gnss.horizontal_accuracy;
            ble_telem.gnss_h_acc_m = (!(ha >= 0.0f)) ? 255u          // NaN / negative = unknown
                                   : (ha > 254.0f)   ? 254u
                                                     : (uint8_t)(ha + 0.5f);
        }
    }
    // What the receiver tracks while it has no fix ("gt"): num_sats above is
    // the satellites in the fix, 0 until the first one, so this is what tells
    // a receiver that hears from one that hears nothing. The fix record's own
    // fix_mode decides, as the drivers set it (gnssTrackHaveFix).
    ble_telem.gnss_track = fcGnssTrackNow(latest_gnss_valid && gnssTrackHaveFix(gnss.fix_mode));
    // While the FC reboots on the ground, the apps see a fresh boot, not the
    // previous session's state (fc_reboot_display_policy.h).
    const bool fc_ground_reboot =
        FcRebootDisplay::groundReboot(latest_rocket_state, ble_telem.boot_valid);
    ble_telem.state = rocketStateToString(
        FcRebootDisplay::publishedState(latest_rocket_state, ble_telem.boot_valid));
    ble_telem.camera_recording = camera_recording_requested;
    ble_telem.logging_active = s.logging_active;
    ble_telem.active_file = logger.currentFilename();
    ble_telem.rx_kbs = rx_kbs;
    ble_telem.wr_kbs = wr_kbs;
    ble_telem.frames_rx = s.frames_received;
    ble_telem.frames_drop = s.frames_dropped;
    ble_telem.max_alt_m = max_alt_m;
    ble_telem.max_speed_mps = max_speed_mps;
    ble_telem.pressure_alt = pressure_alt_m;
    ble_telem.altitude_rate = pressure_alt_rate_mps;
    // #191: EKF ENU velocity + burnout for the app's ascent prediction
    // (direct-BLE path; the LoRa path relays the same via LoRaData).
    ble_telem.vel_e = (float)ns.e_vel / 100.0f;
    ble_telem.vel_n = (float)ns.n_vel / 100.0f;
    ble_telem.vel_u = (float)ns.u_vel / 100.0f;
    ble_telem.burnout_flag = nsFlagSet(ns.flags, NSF_BURNOUT);
    if (latest_ism6_valid)
    {
        ISM6HG256DataSI ism_si = {};
        sensor_converter.convertISM6HG256Data(ism_raw, ism_si);
        ble_telem.low_g_x = ism_si.low_g_acc_x;
        ble_telem.low_g_y = ism_si.low_g_acc_y;
        ble_telem.low_g_z = ism_si.low_g_acc_z;
        ble_telem.high_g_x = ism_si.high_g_acc_x;
        ble_telem.high_g_y = ism_si.high_g_acc_y;
        ble_telem.high_g_z = ism_si.high_g_acc_z;
        ble_telem.gyro_x = ism_si.gyro_x;
        ble_telem.gyro_y = ism_si.gyro_y;
        ble_telem.gyro_z = ism_si.gyro_z;
    }
    // Attitude quaternion from FlightComputer
    ble_telem.q0 = (float)ns.q0 / 10000.0f;
    ble_telem.q1 = (float)ns.q1 / 10000.0f;
    ble_telem.q2 = (float)ns.q2 / 10000.0f;
    ble_telem.q3 = (float)ns.q3 / 10000.0f;
    ble_telem.roll_cmd = (float)ns.roll_cmd / 100.0f;
    // Sensor health scorecard (#303) — direct-BLE path (no LoRa hop): take the
    // FC's bits and fold in the OC-owned battery verdict.  The FC never reads the
    // pack, so without this the operator would see battery = N/A on a direct link.
    {
        uint32_t sh = ns.sensor_health;
        if (latest_power_valid) {
            POWERDataSI p = {};
            sensor_converter.convertPowerData(latest_power_raw, p);
            sh = shSet(sh, SH_BATT_SHIFT, ocBatteryState(p.voltage));
        }
        sh = shSet(sh, SH_STORAGE_SHIFT, ocStorageHealth());  // #281/#278
        ble_telem.sensor_health = sh;
    }
    // #831: freshness of the FC-sourced half of this frame.
    //
    // Everything above that describes the rocket — attitude, the sensor-health
    // scorecard, the pyro bits — is copied out of latest_non_sensor, an I2C
    // snapshot the OC republishes on every BLE tick regardless of whether the
    // FC is still talking.  latest_non_sensor_valid latches once at first
    // receipt and is never cleared, so an FC that dies, reboots, or has its
    // rail cut leaves the OC sending the last good frame's continuity bits
    // forever, and the app renders a confident green CONT measured before the
    // failure.  That is precisely the held-over green #297 exists to prevent;
    // it just had no backstop on the direct path, because data_status was
    // never set here at all and defaulted to LIVE on every frame.
    //
    // Setting it costs nothing on the wire (the field already exists and is
    // only serialised when non-LIVE) and needs no app change: the app's
    // existing #297 machinery already renders a non-live stream's continuity
    // as NO DATA rather than a stale reading.
    //
    // The FC sends NonSensorData at NON_SENSOR_UPDATE_RATE = 500 Hz, so this
    // threshold is ~1500 missed frames — it cannot fire on an I2S hiccup, only
    // on an FC that has genuinely stopped.  SYNCING rather than STALE before
    // the first frame ever arrives: "no rocket data yet" is a different thing
    // from "rocket data has gone stale", and it is what the app already shows
    // during the FC's ~25 s boot. An FC that reboots on the ground while the OC
    // stays up is the same case: its earlier frames are the previous session's,
    // and the link is fine.
    {
        const uint32_t now_ms = millis();
        if (!latest_non_sensor_valid || fc_ground_reboot)
        {
            ble_telem.data_status = TR_BLE_To_APP::TelemetryData::DataStatus::SYNCING;
            ble_telem.data_age_ms = 0;
        }
        else
        {
            const uint32_t ns_age_ms = now_ms - latest_non_sensor_rx_ms;
            if (ns_age_ms > config::FC_FRAME_STALE_MS)
            {
                ble_telem.data_status = TR_BLE_To_APP::TelemetryData::DataStatus::STALE;
                ble_telem.data_age_ms = ns_age_ms;
            }
            else
            {
                ble_telem.data_status = TR_BLE_To_APP::TelemetryData::DataStatus::LIVE;
                ble_telem.data_age_ms = 0;
            }
        }
    }
    ble_telem.rssi = NAN;  // LoRa RSSI only meaningful on base station (continuous RX)
    ble_telem.snr = NAN;
    ble_telem.bs_soc = NAN;      // No base station battery
    ble_telem.bs_voltage = NAN;
    ble_telem.bs_current = NAN;
    // Flight event flags
    ble_telem.launch_flag       = nsFlagSet(ns.flags, NSF_LAUNCH);
    ble_telem.vel_u_apogee_flag = nsFlagSet(ns.flags, NSF_VEL_APOGEE);
    ble_telem.alt_apogee_flag   = nsFlagSet(ns.flags, NSF_ALT_APOGEE);
    ble_telem.alt_landed_flag   = nsFlagSet(ns.flags, NSF_ALT_LANDED);
    ble_telem.sim_active        = nsFlagSet(ns.flags, NSF_SIM_ACTIVE);  // #393
    ble_telem.pwr_pin_on        = pwr_pin_on;
    // Pyro channel status from NonSensorData (single shared armed bit
    // mirrors the live ARM pin; 4 per-channel cont/fired bits).
    ble_telem.pyro_armed = nsFlagSet(ns.flags, NSF_PYRO_ARMED);
    {
        const uint8_t ps = ns.pyro_status;
        ble_telem.pyro_cont[0]  = (ps & PSF_CH1_CONT)  != 0;
        ble_telem.pyro_fired[0] = (ps & PSF_CH1_FIRED) != 0;
        ble_telem.pyro_cont[1]  = (ps & PSF_CH2_CONT)  != 0;
        ble_telem.pyro_fired[1] = (ps & PSF_CH2_FIRED) != 0;
        ble_telem.pyro_cont[2]  = (ps & PSF_CH3_CONT)  != 0;
        ble_telem.pyro_fired[2] = (ps & PSF_CH3_FIRED) != 0;
        ble_telem.pyro_cont[3]  = (ps & PSF_CH4_CONT)  != 0;
        ble_telem.pyro_fired[3] = (ps & PSF_CH4_FIRED) != 0;
    }

    static uint32_t telem_send_count = 0;
    static uint32_t telem_skip_count = 0;
    bool connected = ble_app.isConnected();
    if (connected)
    {
        ble_app.sendTelemetry(ble_telem);
        telem_send_count++;
        // Validate a fresh OTA image once telemetry flows to a connected
        // client (#8), and tell the app it did ("oc_ok").
        if (maybeMarkOtaValid()) fc_identity_dirty = true;
    }
    else
    {
        telem_skip_count++;
    }
    if (config::VERBOSE_DEBUG)
    {
        // Log every 10 seconds
        if ((telem_send_count + telem_skip_count) % 10 == 0)
        {
            ESP_LOGI("BLE", "Telem: sent=%lu skip=%lu connected=%d",
                     (unsigned long)telem_send_count,
                     (unsigned long)telem_skip_count,
                     connected ? 1 : 0);
        }

        // Stack high-water mark (minimum free stack ever seen, in bytes)
        UBaseType_t hwm = uxTaskGetStackHighWaterMark(nullptr);
        ESP_LOGI("OC", "Stack HWM: %u bytes free",
                 (unsigned)(hwm * sizeof(StackType_t)));
    }
}

// ==========================================================================
// SECTION: Peripheral initialization (runs on power-on)
// ==========================================================================
// Initialize peripherals that are behind the PWR_PIN power rail.
// Called once when power is first turned on (deferred from setup).
// #1131: the OC's cached deployment-channel, camera, IMU-orientation and
// IMU-rate config, read from NVS.
//
// These used to be read ONLY here inside initPeripherals(), i.e. only once the
// FC rail was switched on — but the app can connect and read config with the
// rail OFF (that is documented behaviour, and sendCurrentConfig() is called
// from outside loop_oc's pwr_pin_on gate). So a phone connecting to a powered-
// down stack was told all four deployment channels were DISABLED, trigger mode
// 0, value 0.0 — the compile-time defaults — for a rocket that was in fact
// configured. Worse, editing any single channel from the dashboard pushes all
// four back from that readback, which wrote the wiped set into the OC cache,
// into OC NVS, into the FC's queued config and into the saved profile.
//
// setup_oc() already had an early-load block for exactly this reason ("so
// config readback on first connect is correct") covering servo/PID/roll/
// flight stabilization/identity, and the same argument was written down for
// lora_tx_disabled. Pyro, camera, orientation and IMU rate were simply never
// added to it. Now both call sites share this one loader.
static void loadCachedPeripheralConfigFromNvs()
{
    // Load cached camera type from NVS
    prefs.begin("cam", false);
    cfg_camera_type = prefs.getUChar("type", cfg_camera_type);
    prefs.end();
    ESP_LOGI("CFG", "NVS Camera type: %u (%s)", cfg_camera_type,
             cfg_camera_type == CAM_TYPE_GOPRO ? "GoPro" :
             cfg_camera_type == CAM_TYPE_RUNCAM ? "RunCam" : "None");

    // Load cached IMU mounting orientation setting from NVS.  A MANUAL
    // value gets pushed to the FC by the status-query self-heal once
    // the FC starts polling — no explicit boot staging needed.
    prefs.begin("orient", false);
    cfg_imu_orient = prefs.getUChar("set", cfg_imu_orient);
    prefs.end();
    ESP_LOGI("CFG", "NVS IMU orientation: %s",
             cfg_imu_orient == IMU_ORIENT_AUTO
                 ? "AUTO" : orientCodeName(cfg_imu_orient));

    // Load cached IMU logging rate.  Readback/cache only — the FC owns
    // application (its own NVS survives FC reboots independently).
    prefs.begin("imurate", false);
    {
        const uint16_t nvs_rate = prefs.getUShort("hz", cfg_imu_rate);
        // Whitelist on read: a corrupted value must not be relayed to the
        // FC or echoed to the app as if it were a real setting.
        if (imuRateSettingValid(nvs_rate, config::IMU_RATE_MAX_HZ)) cfg_imu_rate = nvs_rate;
        else ESP_LOGW("CFG", "NVS IMU logging rate %u invalid on this board (max %u Hz) "
                             "— keeping default",
                      (unsigned)nvs_rate, (unsigned)config::IMU_RATE_MAX_HZ);
    }
    prefs.end();
    if (imuRateIsDynamic(cfg_imu_rate))
        ESP_LOGI("CFG", "NVS IMU logging rate: DYNAMIC (%u Hz boost)",
                 (unsigned)imuRatePeakHz(cfg_imu_rate));
    else
        ESP_LOGI("CFG", "NVS IMU logging rate: %u Hz", (unsigned)cfg_imu_rate);

    // Load cached GNSS log setting. Readback/cache and the IMU limit only:
    // the FC owns applying it (its own NVS), as with the rate above.
    prefs.begin("gnsslog", false);
    {
        const uint8_t nvs_log = prefs.getUChar("set", cfg_gnss_log);
        if (gnssLogSettingValid(nvs_log)) cfg_gnss_log = nvs_log;
        else ESP_LOGW("CFG", "NVS GNSS log setting %u invalid — keeping detailed", (unsigned)nvs_log);
    }
    prefs.end();
    ESP_LOGI("CFG", "NVS GNSS log: %s", gnssLogName(cfg_gnss_log));

    // What the pack is (cmd 88): kept and applied here.
    prefs.begin("battery", false);
    {
        const uint8_t nvs_type = prefs.getUChar("type", 0xFF);
        cfg_battery_type_set = battery::valid(nvs_type);
        if (cfg_battery_type_set) cfg_battery_type = nvs_type;
    }
    pack_slept_last_run = pack_slept_untold = prefs.getUChar("slept", 0) != 0;
    prefs.end();
    ESP_LOGI("CFG", "NVS battery type: %s%s", battery::name(cfg_battery_type),
             cfg_battery_type_set ? "" : " (never set)");
    if (pack_slept_last_run)
        ESP_LOGW("PWR", "the last run ended with this board switching itself off: the LiPo was under %.1f V",
                 (double)PackSleep::kSleepBelowV);

    // Load the cached GNSS antenna offset, readback only (the FC applies its own).
    prefs.begin("antenna", false);
    if (prefs.isKey("ofs"))
    {
        AntennaOffsetConfigData a = {};
        if (prefs.getBytes("ofs", &a, sizeof(a)) == sizeof(a) && antennaOffsetValid(a)) setAntennaCache(a);
        else ESP_LOGW("CFG", "NVS GNSS antenna offset invalid — keeping unknown");
    }
    prefs.end();
    const AntennaOffsetConfigData ant_boot = antennaCache();
    if (ant_boot.known)
        ESP_LOGI("CFG", "NVS GNSS antenna offset: board X %d, Y %d, Z %d mm", (int)ant_boot.x_mm,
                 (int)ant_boot.y_mm, (int)ant_boot.z_mm);
    else
        ESP_LOGI("CFG", "NVS GNSS antenna offset: unknown");

    // #1271: outstanding blind-window losses, carried across the power cycle
    // between the lost flight and the operator connecting to download. This
    // is the whole reason the record is persisted rather than a RAM counter:
    // by the time anyone looks, the board has been off.
    {
        Preferences p;
        if (p.begin(kBlindWindowNvsNs, true))   // read-only: do not create the namespace on a clean board
        {
            oc_blind_window_launches = p.getUInt(kBlindWindowNvsKey, 0);
            p.end();
        }
        if (oc_blind_window_launches > 0)
        {
            ESP_LOGE("OC", "#1271: %lu launch(es) were lost to a phone-IO blind "
                           "window and have not been acknowledged. The app is "
                           "showing this on the storage view; BLE command 73 "
                           "clears it.",
                     (unsigned long)oc_blind_window_launches);
        }
    }

    // Load cached pyro config from NVS (4 channels)
    prefs.begin("pyro", true);
    size_t pyro_sz = prefs.getBytesLength("cfg");
    if (pyro_sz == sizeof(PyroConfigData)) {
        PyroConfigData pcfg;
        prefs.getBytes("cfg", &pcfg, sizeof(pcfg));
        const uint8_t en[4]   = { pcfg.ch1_enabled,      pcfg.ch2_enabled,
                                  pcfg.ch3_enabled,      pcfg.ch4_enabled };
        const uint8_t mode[4] = { pcfg.ch1_trigger_mode, pcfg.ch2_trigger_mode,
                                  pcfg.ch3_trigger_mode, pcfg.ch4_trigger_mode };
        const float   val[4]  = { pcfg.ch1_trigger_value, pcfg.ch2_trigger_value,
                                  pcfg.ch3_trigger_value, pcfg.ch4_trigger_value };
        for (int i = 0; i < 4; ++i) {
            cfg_pyro_enabled[i]       = en[i];
            cfg_pyro_trigger_mode[i]  = mode[i];
            cfg_pyro_trigger_value[i] = val[i];
        }
        // The ascent tilt when it fires, in its own key beside "cfg" (as the
        // FC keeps it), and the rest of the ascent limits in one more. A
        // record from before the ascent modes has neither, and one from
        // before the limits only the first: theirs read "not given".
        PyroConfigFrame nvs_frame = pyroConfigFrame(pcfg);
        if (prefs.getBytesLength("asc") == sizeof(PyroAscentConfigData))
        {
            prefs.getBytes("asc", &nvs_frame.ascent, sizeof(nvs_frame.ascent));
            for (int i = 0; i < 4; ++i) cfg_pyro_max_tilt[i] = nvs_frame.ascent.max_tilt_deg[i];
        }
        if (prefs.getBytesLength("ascl") == sizeof(PyroAscentLimitsData))
        {
            prefs.getBytes("ascl", &nvs_frame.limits, sizeof(nvs_frame.limits));
            cfg_pyro_limits = nvs_frame.limits;
        }
        // #1775: kept as stored. The cache is the last config this OC relayed,
        // and only the rail-off readback and the overlap warning read it; the
        // FC flies its own copy, whose pad health bit reads BAD for a channel
        // like this.
        const PyroConfigVerdict nvs_verdict = pyroConfigCheck(nvs_frame);
        if (nvs_verdict.rc != PYRO_CFG_OK)
        {
            ESP_LOGW("CFG", "NVS Pyro: channel %u fails the trigger check (%s); the FC refuses such a config",
                     (unsigned)nvs_verdict.channel, pyroConfigRcName(nvs_verdict.rc));
        }
    }
    prefs.end();
    ESP_LOGI("CFG", "NVS Pyro: ch1=%u/%u/%.1f  ch2=%u/%u/%.1f  ch3=%u/%u/%.1f  ch4=%u/%u/%.1f  tilt=[%u %u %u %u] "
                    "ever=[%u %u %u %u] minh=[%.1f %.1f %.1f %.1f] minc=[%.1f %.1f %.1f %.1f] "
                    "until=[%u/%u %u/%u %u/%u %u/%u]",
             cfg_pyro_enabled[0], cfg_pyro_trigger_mode[0], (double)cfg_pyro_trigger_value[0],
             cfg_pyro_enabled[1], cfg_pyro_trigger_mode[1], (double)cfg_pyro_trigger_value[1],
             cfg_pyro_enabled[2], cfg_pyro_trigger_mode[2], (double)cfg_pyro_trigger_value[2],
             cfg_pyro_enabled[3], cfg_pyro_trigger_mode[3], (double)cfg_pyro_trigger_value[3],
             (unsigned)cfg_pyro_max_tilt[0], (unsigned)cfg_pyro_max_tilt[1],
             (unsigned)cfg_pyro_max_tilt[2], (unsigned)cfg_pyro_max_tilt[3],
             (unsigned)cfg_pyro_limits.max_tilt_ever_deg[0], (unsigned)cfg_pyro_limits.max_tilt_ever_deg[1],
             (unsigned)cfg_pyro_limits.max_tilt_ever_deg[2], (unsigned)cfg_pyro_limits.max_tilt_ever_deg[3],
             (double)cfg_pyro_limits.min_height_m[0], (double)cfg_pyro_limits.min_height_m[1],
             (double)cfg_pyro_limits.min_height_m[2], (double)cfg_pyro_limits.min_height_m[3],
             (double)cfg_pyro_limits.min_climb_mps[0], (double)cfg_pyro_limits.min_climb_mps[1],
             (double)cfg_pyro_limits.min_climb_mps[2], (double)cfg_pyro_limits.min_climb_mps[3],
             (unsigned)cfg_pyro_limits.until_tilt_deg[0], (unsigned)cfg_pyro_limits.until_max_ms[0],
             (unsigned)cfg_pyro_limits.until_tilt_deg[1], (unsigned)cfg_pyro_limits.until_max_ms[1],
             (unsigned)cfg_pyro_limits.until_tilt_deg[2], (unsigned)cfg_pyro_limits.until_max_ms[2],
             (unsigned)cfg_pyro_limits.until_tilt_deg[3], (unsigned)cfg_pyro_limits.until_max_ms[3]);
}

// The memory bus (SPI2): the NAND's, and on the mini the radio's too (#1484).
// Begun once, whichever user needs it first, so it always exists with the
// NAND's 4 KB transfer size before a radio joins it; compat's SPIClass::begin()
// only logs an already-initialised error on a second call. When the radio
// shares it, the logger's transactions hold the bus across their manual
// chip-select windows, and the radio's HAL already does the same for its own.
static void beginMemoryBus()
{
    static bool begun = false;
    if (begun) return;
    SPI.setSharedBus(config::LORA_ON_MEMORY_BUS);
    SPI.begin(config::SPI_SCK, config::SPI_MISO, config::SPI_MOSI);
    delay(20);
    begun = true;
}

// #1228: the logging half of initPeripherals(), on its own so it can be
// retried without re-running the radio and link half.
//
// #1132 made a dead logger non-fatal — the LoRa bring-up, the I2S slave RX
// channel and the deferred I2C join now run around it — and in doing so it set
// peripherals_initialized on that path, which is the flag that had made a later
// initPeripherals() call re-run everything, logger.begin() included. That
// retry was mostly unreachable (a cmd-8 power-off is an esp_restart(), so the
// next power-on is a fresh boot anyway, and it is refused while INFLIGHT), but
// a NAND that fails once on a marginal rail and mounts on the second try is a
// plausible case. So the logging half gets its own retry: initPeripherals()
// re-enters this function alone when peripherals_initialized && !oc_logger_ok,
// and loop_oc decides when (logger_retry_policy.h).
//
// Everything a live logger depends on lives here: the SPI bus, the TR_LogToFlash
// config and begin(), and the block that needs a mounted store — flightlog,
// the MRAM replay, the snapshot re-seed and the flush task. Returns whether
// logger.begin() succeeded; oc_logger_ok mirrors it.
static bool initLoggingSubsystem()
{
    beginMemoryBus();

    TR_LogToFlashConfig log_cfg = {};
    log_cfg.nand_cs = config::NAND_CS;
    log_cfg.spi_hz_nand = config::SPI_HZ_NAND;
    log_cfg.spi_mode_nand = config::SPI_MODE_NAND;
    log_cfg.ring_buffer_size = config::RAM_RING_SIZE;
    // #822: on a board whose MRAM was replaced by in-package PSRAM, put the
    // ring there instead of in the 64 KB internal fallback. 0 on every
    // MRAM-fitted board, which keeps V7/V8 on exactly their old path.
    log_cfg.psram_ring_size = config::RING_IN_PSRAM ? config::PSRAM_RING_SIZE : 0;
    log_cfg.debug = config::DEBUG;
    // MRAM ring buffer (128 KB on shared SPI bus — replaces 64 KB RAM ring)
    log_cfg.mram_cs = config::MRAM_CS;
    log_cfg.spi_hz_mram = config::SPI_HZ_MRAM;
    log_cfg.spi_mode_mram = config::SPI_MODE_MRAM;
    // Shrink the ring so the top SNAPSHOT_REGION_SIZE bytes are reserved
    // for the FlightSnapshot store (#104 follow-up).  Ring uses [0, ring_size_),
    // snapshot region uses [SNAPSHOT_REGION_BASE, MRAM_SIZE).
    log_cfg.mram_size = config::MRAM_SIZE - config::SNAPSHOT_REGION_SIZE;

    // --- LFS shrunk to 4 MB + hot-path write sink (issue #50) ---------------
    // LFS holds 32 blocks for config/placeholder use; TR_FlightLog owns the
    // rest of the chip up to its four metadata blocks (#671: block size and
    // count are runtime chip geometry). Each (page - 16)-byte chunk the
    // flush task drains from the ring is routed through
    // flightlogWriteSink → flightlog.writeFrame(), which wraps it in a
    // PageHeader (CRC32 + seq + flight_id) and programs one NAND page
    // directly.
    log_cfg.lfs_block_count = 32;
    log_cfg.write_sink = flightlogWriteSink;
    log_cfg.write_sink_ctx = &flightlog;
    log_cfg.flush_task_hook = flightlogFlushTaskHook;
    log_cfg.dirty_marker_addr = config::MRAM_DIRTY_MARKER_ADDR;  // #274: sink-mode dirty marker

#if defined(TR_OC_BENCH_FAIL_LOGGER_BEGIN) && (TR_OC_BENCH_FAIL_LOGGER_BEGIN > 0)
    // Bench fault injection — main/CMakeLists.txt; only in a -bench image. The
    // first N calls are reported as failed WITHOUT calling begin(), so the
    // retry that follows is the board's first real begin(). What this proves
    // on hardware is the OC's plumbing (guard, schedule, INFLIGHT deferral,
    // storage health recovering); what it does not is TR_LogToFlash's own
    // re-entrancy after a genuine failure, which test_log_to_flash_begin_retry
    // covers on the host.
    static uint8_t bench_fail_logger_begin_left = TR_OC_BENCH_FAIL_LOGGER_BEGIN;
    bool logger_ok = false;
    if (bench_fail_logger_begin_left > 0)
    {
        bench_fail_logger_begin_left--;
        ESP_LOGE("PWR", "BENCH FAULT (TR_OC_BENCH_FAIL_LOGGER_BEGIN): reporting "
                        "logger.begin() as FAILED without calling it (%u more to go)",
                 (unsigned)bench_fail_logger_begin_left);
    }
    else
    {
        logger_ok = logger.begin(SPI, log_cfg);
    }
#else
    const bool logger_ok = logger.begin(SPI, log_cfg);
#endif
    oc_logger_ok = logger_ok;
    if (!logger_ok)
    {
        // Non-obvious on the RAM-ring path: begin() also fails when the 64 KB
        // internal-RAM ring can't be allocated. ocStorageHealth() reports
        // SH_BAD (flightlog is never initialized below) so the pre-launch
        // scorecard goes red — the operator does find out.
        //
        // #1132: this used to `return`, which skipped the LoRa bring-up, the
        // I2S slave RX channel and parse task, the deferred I2C-slave join and
        // `peripherals_initialized = true`. A NAND that would not mount took
        // out the downlink and the whole FC<->OC link, not just logging — and
        // nothing retried, because the 1 Hz RX retry is armed inside the
        // channel bring-up this return skipped, and the only re-entry (cmd 8)
        // is refused while the FC reports INFLIGHT. On the #825 rail-restore
        // path that is a rocket under canopy with no tracking downlink.
        // The logging bring-up below is skipped; everything after it still
        // runs, matching how the adjacent flightlog.begin() failure is already
        // handled ("deliberately non-fatal (BLE/downlink still run so the
        // fault is reachable)").
        //
        // #1228: and it IS retried now — initPeripherals()'s guard re-enters
        // this function alone, on loop_oc's schedule. The next attempt is
        // stamped here so the schedule has one owner: an initial failure and
        // a failed retry both land on this line.
        const uint32_t retry_in_ms =
            LoggerRetryPolicy::delayBeforeRetryMs(oc_logger_retries_spent);
        if (retry_in_ms > 0)
        {
            oc_logger_retry_due_ms = millis() + retry_in_ms;
            ESP_LOGE("PWR", "TR_LogToFlash begin failed — flight logging is DEAD "
                            "until a retry succeeds; LoRa, the I2S link and the "
                            "I2C command path still come up (#1132). Retry %u of "
                            "%u in %lu s, deferred while a flight is in progress "
                            "(#1228)",
                     (unsigned)(oc_logger_retries_spent + 1),
                     (unsigned)LoggerRetryPolicy::kMaxRetries,
                     (unsigned long)(retry_in_ms / 1000U));
        }
        else
        {
            ESP_LOGE("PWR", "TR_LogToFlash begin failed on the last retry (%u of "
                            "%u) — flight logging stays DEAD until the next power "
                            "cycle; storage health = BAD (#1228)",
                     (unsigned)oc_logger_retries_spent,
                     (unsigned)LoggerRetryPolicy::kMaxRetries);
        }
    }

    // #1132: everything in this block needs a live logger — the SPI bus and
    // the bad-block bitmap are initialized by logger.begin(), so flightlog,
    // the MRAM replay, the snapshot re-seed and the flush task all depend on
    // it. Skipped wholesale when the logger is dead; the radio and link
    // bring-up after it is not.
    if (logger_ok)
    {
        // #822: V9/V10 deleted the MRAM (U12, MR25H10) — the S3RH2's in-package
        // PSRAM replaced it — so board_v9.h sets MRAM_CS = -1 and TR_LogToFlash
        // falls back to a heap RAM ring. Flight logging is unaffected (the ring
        // still feeds the NAND flush task), but two things that live in the MRAM
        // region are GONE on those boards, not degraded:
        //
        //   * #104 in-flight reboot recovery. The FC asks for its last snapshot
        //     with GET_FLIGHT_SNAPSHOT after a brownout/panic; the handler reads it
        //     out of MRAM, so with no MRAM there is nothing to answer with and the
        //     FC skips recovery.
        //   * #274 dirty-ring replay. The marker sits in the same region, so an
        //     unclean shutdown can no longer be detected, and the volatile ring
        //     would not have survived the reset anyway.
        //
        // Both failures are otherwise completely silent — mramRawWrite/Read just
        // return false, nothing logs, nothing goes red — so the first evidence
        // would be a flight that browned out and never came back. Say it once,
        // loudly, at boot instead. The replacement design already exists on the
        // mini (snapshots written into the NAND log stream, recovered by a
        // tail-scan at boot); porting it to the OC/FC pair is the real fix.
        // #822: cross-check the board flag against the silicon, unconditionally —
        // this is the generalisation of the bug that motivated board_v9.h. A wrong
        // -DTR_BOARD_* flag has no runtime symptom on this MCU (the pin maps are
        // identical), so the only thing that can catch it is asking the chip.
        {
            const int psram_mb = s3PsramCapMb();
            if (psram_mb < 0)
            {
                ESP_LOGI("PWR", "In-package PSRAM per eFuse: unreadable");
            }
            else if (psram_mb == 0)
            {
                ESP_LOGI("PWR", "In-package PSRAM per eFuse: none");
            }
            else
            {
                ESP_LOGI("PWR", "In-package PSRAM per eFuse: %d MB", psram_mb);
            }

            // Disagreements are build/flash mistakes, not hardware faults, so they
            // are worth shouting about while someone is still at the bench.
            if (config::RING_IN_PSRAM && psram_mb == 0)
            {
                ESP_LOGE("PWR", "BOARD FLAG SAYS PSRAM, SILICON SAYS NONE — this is "
                                "not %s hardware, or it was built with the wrong "
                                "-DTR_BOARD_* flag. Ring falls back to internal RAM.",
                         TR_BOARD_REV_STR);
            }
            else if (!config::RING_IN_PSRAM && psram_mb > 0)
            {
                ESP_LOGW("PWR", "This chip has %d MB of in-package PSRAM that the "
                                "selected board map does not use. Expected on a V7/V8 "
                                "board (MRAM is fitted); if this IS a V9/V10 board or "
                                "the Beetle (M2), it was built with the wrong "
                                "-DTR_BOARD_* flag.", psram_mb);
            }
        }

        if (!logger.isMramEnabled())
        {
            TR_LogToFlashStats mram_st = {};
            logger.getStats(mram_st);
            ESP_LOGW("PWR", "========================================");
            ESP_LOGW("PWR", "NO MRAM ON THIS BOARD (MRAM_CS = -1).");
            ESP_LOGW("PWR", "  Log ring: %lu KB of %s, VOLATILE.",
                     (unsigned long)(mram_st.ring_size / 1024),
                     logger.isRingInPsram() ? "in-package PSRAM" : "internal RAM");
            ESP_LOGW("PWR", "  In-flight reboot recovery (#104): RAM cache + NAND");
            ESP_LOGW("PWR", "  tail-scan (#846) — no longer MRAM-dependent.");
            ESP_LOGW("PWR", "  Dirty-ring replay (#274): UNAVAILABLE.");
            ESP_LOGW("PWR", "  Expected on V9/V10 and the Beetle (M2). On a V8 board this");
            ESP_LOGW("PWR", "  means the image was built with the wrong -DTR_BOARD_* flag.");
            ESP_LOGW("PWR", "========================================");
            // #822: PSRAM is the ring's intended home on V9/V10. Landing on
            // internal RAM instead means either CONFIG_SPIRAM is off or the part
            // did not come up — the ring is then ~8x smaller than designed, which
            // is exactly the kind of quiet downgrade this block exists to prevent.
            if (config::RING_IN_PSRAM && !logger.isRingInPsram())
            {
                ESP_LOGE("PWR", "  ^ THIS BOARD EXPECTED A PSRAM RING AND DID NOT "
                                "GET ONE — see the PSRAM init line earlier in this "
                                "boot log.");
            }
        }

        // --- TR_FlightLog begin (issue #50) -------------------------------------
        // SPI bus + physical bad-block bitmap are initialized by logger.begin();
        // flightlog.begin() loads the newest-valid of the dual-copy index from the
        // metadata blocks, plus the 3-state block bitmap. #398: the bitmap now
        // persists to NAND (metadata blocks [2]/[3], = 2046/2047) instead of NVS,
        // so prepareFlight/extend/bad-block saves never hit internal flash and can't
        // trigger the NVS-compaction cache-disable that stalled core 1.
        flightlog_backend = tr_flightlog::TR_NandBackend_esp(&logger);
        // #1717: the deferred scan's task starts after the snapshot re-seed
        // below, which reads the cut-off flight's pages and must see it
        // un-indexed throughout.
        bool start_recovery_task = false;
        {
            tr_flightlog::TR_FlightLog::Config fl_cfg{};
            // #671: geometry is runtime — logger.begin() resolved the chip from
            // RDID, and everything below is denominated in ITS blocks. Region and
            // metadata come from the chip's block count (top four blocks are
            // metadata), which is what the Config sentinels would also derive —
            // but the auto-evict target and the bitmap-store bind() below need
            // the concrete numbers before flightlog.begin(), so fill explicitly.
            const auto& ngeom = logger.nandGeometry();
            fl_cfg.flight_region_end = static_cast<uint16_t>(ngeom.block_count - 4);
            for (int i = 0; i < 4; ++i)
                fl_cfg.metadata_blocks[i] = static_cast<uint16_t>(ngeom.block_count - 4 + i);
            // #398 / #492 / #671: the 3840 Hz stream makes larger files, so
            // pre-allocate 80 blocks up front — ~20 MB on the V8 bench part
            // (256 KB blocks), ~10 MB on V9's GD5F2GQ5UE (128 KB blocks); both
            // cover a typical flight (~156 KB/s x 60 s = ~9.4 MB) without the
            // extend path's in-flight erase hiccup.
            fl_cfg.prealloc_blocks = 80;
            // #315: rolling-buffer auto-eviction. When the card fills, prepareFlight
            // reclaims space at arm time by deleting the oldest finalized flight(s)
            // — never the in-progress one — down to a free-block headroom floor, so
            // the operator never hand-deletes and the pre-launch storage verdict
            // stays green. Destructive by nature (an un-downloaded flight can be
            // dropped), so it's a deliberate opt-in; it's surfaced via a log line +
            // the RSS_FLAG_AUTO_EVICTED storage-stats bit, never silent. Target ~10%
            // of the flight region (~2.5 preallocs of headroom).
            constexpr uint32_t kAutoEvictTargetFreePct = 10;
            fl_cfg.auto_evict_oldest = true;
            fl_cfg.auto_evict_target_free_blocks = static_cast<uint16_t>(
                static_cast<uint32_t>(fl_cfg.flight_region_end - fl_cfg.flight_region_start) *
                kAutoEvictTargetFreePct / 100u);
            // #1758 (owner decision, 2026-11-25): the new flight gets a fifth of
            // the flight region UNBROKEN, which the 10% total floor never
            // promised: a flight is one range, so on a full card its log ended
            // at the next stored flight, wherever eviction's hole happened to
            // end (10.4-40 MB in the review's runs). A fifth is ~52 MB on the
            // V10 board (~4 min of the GNSS board's log) and ~26 MB on the
            // Beetle (~5 min). Measured with 10-13 MB flights, the card then
            // keeps ~67% as history on average and never under ~60%; the dip
            // comes where the log wraps, as the hole left at the region's end
            // waits for the flights around it to go. A third kept ~46%, down to
            // ~33%. Oldest-first eviction grows the room in place: each flight
            // starts at the front of the roomiest stretch, so the flight after
            // the room is usually the oldest.
            fl_cfg.auto_evict_target_room_blocks = static_cast<uint16_t>(
                static_cast<uint32_t>(fl_cfg.flight_region_end - fl_cfg.flight_region_start) / 5u);
            // #1279 follow-up: do NOT scan for orphaned runs on this thread.
            // begin() is reached from loop_oc, which is also the only thing
            // that dispatches BLE commands — so a scan that takes minutes (a
            // large orphaned run does) meant the rocket could not be powered
            // on at all until it finished. The 90 s budget bounded that but
            // could not remove it, and a run bigger than the budget was
            // re-scanned and re-abandoned every boot, so it never resolved.
            // The scan now runs on its own task below, to completion.
            fl_cfg.defer_recovery = true;
            flightlog_bitmap_store.bind(&flightlog_backend,
                                        fl_cfg.metadata_blocks[2],
                                        fl_cfg.metadata_blocks[3]);
            auto st = flightlog.begin(flightlog_backend,
                                      fl_cfg,
                                      &flightlog_bitmap_store);
            if (st == tr_flightlog::Status::Ok)
            {
                ESP_LOGI("FLIGHTLOG", "up: %zu flight(s) in index, %zu bad blocks",
                         flightlog.index().size(),
                         flightlog.bitmap().countInState(tr_flightlog::BLOCK_BAD));

                // The deferred scan's task starts after the snapshot re-seed
                // (#1717), which finds the cut-off flight's tail itself and
                // must see it un-indexed. A flight armed while the scan runs
                // (an OC reboot in flight re-arms one) is left alone: the scan
                // skips the active flight's range, reads each page under the
                // flight log's lock, and the flight gets an id above every
                // orphan's.
                start_recovery_task = flightlog.recoveryDeferred();
            }
            else
            {
                // #566: deliberately non-fatal (BLE/downlink still run so the fault
                // is reachable), but flight logging is DEAD this boot — every frame
                // will be dropped. ocStorageHealth() reports SH_BAD for this state
                // so the pre-launch scorecard goes red instead of grey N/A.
                //
                // #1127: a failed brownout-recovery scan is the one begin() failure
                // that leaves the stored flights reachable — the index loaded, only
                // the orphan scan failed — so say so. Downloading and deleting a
                // flight is exactly how an operator clears an index-full failure,
                // and the old wording told them the opposite.
                if (flightlog.recoveryFailed() && flightlog.isInitialized())
                {
                    ESP_LOGE("FLIGHTLOG", "begin failed: %s — recovery scan failed, "
                             "so NO NEW FLIGHT can be logged this boot; storage "
                             "health = BAD. The %zu flight(s) already on the chip "
                             "are still listable, downloadable and deletable — "
                             "delete one to clear an index-full failure",
                             tr_flightlog::to_string(st), flightlog.index().size());
                }
                else
                {
                    ESP_LOGE("FLIGHTLOG", "begin failed: %s — flight logging DEAD this "
                             "boot (all frames will drop); storage health = BAD",
                             tr_flightlog::to_string(st));
                }
            }
        }

        // #274: if the previous session left unflushed frames in the non-volatile
        // MRAM ring (dirty sink-mode boot), replay the surviving ring through the
        // sink into a recovered flight so the touchdown data isn't wiped. Runs after
        // flightlog.begin() (the sink needs an allocated flight) and before the flush
        // task / normal logging start — the sink writes synchronously.
        if (logger.hasPendingMramRecovery())
        {
            uint32_t fid = 0;
            if (flightlog.prepareFlight(fid) == tr_flightlog::Status::Ok)
            {
                // #2210: these bytes are the end of an earlier session. They
                // were never on the radio under the flight ID this prepare
                // took, so the file is listed with none and none is sent.
                flightlog.clearRadioFlightId();
                const uint32_t bytes = logger.drainMramToSink();
                char name[40];
                // #1155 item 19: "flight_mram_recovered_%lu.bin" was 28+ chars
                // from id 10 and finalizeFlight's strncpy cut it mid-extension;
                // this form fits FlightIndexEntry::filename to 8-digit ids and
                // finalizeFlight now refuses (OutOfRange) instead of truncating.
                snprintf(name, sizeof(name), "flight_mramrec_%lu.bin",
                         (unsigned long)fid);
                const auto fst = flightlog.finalizeFlight(name, bytes);
                ESP_LOGW("FLIGHTLOG", "#274: MRAM recovery -> %s (%lu B): %s",
                         name, (unsigned long)bytes, tr_flightlog::to_string(fst));
            }
            else
            {
                ESP_LOGE("FLIGHTLOG", "#274: MRAM recovery — prepareFlight failed (no space?)");
            }
            logger.finishMramRecovery();
        }

        // #1176: retire the V7/V8 MRAM snapshot slot on any boot that is NOT a
        // recovery context.
        //
        // Until now the only thing that cleared that slot for a flight which never
        // reached LANDED was the FC's setup-time clearFlightSnapshot()
        // (flight_computer/main.cpp:4279) — a clear that fires precisely on the
        // boots the token work is about to reclassify as possible recoveries. Left
        // as it was, loosening the FC predicate would remove the slot's only
        // retirement for that case and leave an INFLIGHT frame sitting in
        // non-volatile memory indefinitely, answerable to any later fault reset.
        //
        // So retirement moves to the party that always runs, always knows the boot
        // context, and does not need the FC to be powered at all. This strictly
        // strengthens the current firmware on its own: today a flight that ended
        // by a battery pull leaves a live INFLIGHT slot until some later boot
        // happens to clear it.
        //
        // The MRAM is the V7/V8 store; V9/V10 have no MRAM part and are covered by
        // the #846 NVS once-marker below.
        if (logger.isMramEnabled() && !boot_rail_restored && !boot_token_restore)
        {
            uint8_t zeroed[kSnapFrameLen] = {};
            if (logger.mramRawWrite(config::SNAPSHOT_REGION_BASE,
                                    zeroed, sizeof(zeroed)))
            {
                ESP_LOGI("FLIGHTLOG", "#1176: MRAM snapshot slot retired — this boot "
                                      "is not a recovery context");
            }
            else
            {
                // Loud, because the consequence is a stale INFLIGHT frame that
                // outlives the flight it belongs to.
                ESP_LOGE("FLIGHTLOG", "#1176: FAILED to retire the MRAM snapshot "
                                      "slot — a stale in-flight frame may survive "
                                      "into a later boot");
            }
        }

        // #846: re-seed the RAM snapshot cache from the NAND log stream — the
        // OC-also-reset half of in-flight reboot recovery on no-MRAM boards. The
        // snapshot frames rode the flight log (every received frame is enqueued
        // byte-exact). Since #1307 the scan that recovers the un-finalized
        // flight as flight_recovered_<id>.bin runs later, on its own task, so
        // the cut-off flight is found here without it (#1717, below); the
        // flight_recovered_* path serves one an earlier boot's scan indexed.
        //
        // The staleness defense is an NVS once-marker (id + final_bytes, since
        // ids are reused after deletes), and it is load-bearing: without it a
        // recovered flight could answer an FC panic weeks later with INFLIGHT and
        // re-arm pyro on the ground. Three rules make it airtight:
        //   * the marker is written on CONSUMPTION (after the frame is actually
        //     served) or on DECLINE — never merely on seeding, or a second reset
        //     before the FC asks would burn the flight's only chance;
        //   * a POWERON boot still MARKS (without seeding): a cold start is
        //     exactly when an old recovered flight must be retired, and a crash
        //     whose next boot is a full pack dropout would otherwise leave it
        //     unmarked for some later fault reset to seed from;
        //   * NVS unavailable => do not seed at all (fail CLOSED — with no way to
        //     record consumption, seeding could repeat indefinitely).
        // The seeded frame must itself be INFLIGHT: a stream ending in the FC's
        // LANDED clear means the flight is over. The FC re-validates
        // magic/version/INFLIGHT/CRC32/sim regardless, so this is belt on braces.
        if (!logger.isMramEnabled() && flightlog.isInitialized())
        {
            // #1176: "is this a recovery context?" is now answered by the token,
            // not by the reset reason. The old test asked ESP_RST_POWERON, which
            // is both unsound (the S3 aliases chip-brownout to it) and wrong in the
            // other direction (the operator's own power-off produces ESP_RST_SW and
            // was therefore misclassified as a recovery context -- #1157).
            const bool cold_boot = !boot_rail_restored && !boot_token_restore;
            // Window buffer sized for the MAX per-page payload so one page can
            // always fill it at any chip geometry. Shared by both paths below.
            static uint8_t scan_buf[(4096 - 16) + kSnapFrameLen];
            constexpr uint32_t kTailWindow = 64u * 1024u;

            // #1717: the flight a reboot cut off, found WITHOUT the deferred
            // scan (snapshot_reseed_policy.h). The scan indexes it as
            // flight_recovered_<id>.bin, but only after reading every page of
            // it, and since #1307 it runs later on its own task, so the #846
            // path below never found the entry and the FC got the token's
            // launch-edge frame or nothing. newestOrphanTail uses the page-0
            // reads begin() has just made, then reads the last block from the
            // top and the last 64 KB: about a hundred page reads (timed in the
            // log below; this all runs before the I2C slave answers). The
            // cache already holding a frame (the RTC copy's, or the live
            // link's on a logger retry) means a newer one is in hand: the tail
            // is not read, and the flight is marked once the FC is served. An
            // RTC copy that says the flight is over declines it.
            const bool newer_in_cache = snapshot_rtc_seeded || snapshot_cache_valid;
            const bool rtc_says_over =
                snapshot_rtc_verdict == SnapshotRtcCopy::Verdict::Over;
            bool orphan_newest = false;
            SnapshotReseed::OrphanId orphan_mark;
            {
                uint8_t last_f[kSnapFrameLen] = {};
                uint8_t best_f[kSnapFrameLen] = {};
                tr_flightlog::OrphanTailFrameScan scan;
                scan.fs.frame_type  = SNAPSHOT_MSG;
                scan.fs.payload_len = (uint8_t)sizeof(FlightSnapshotData);
                scan.fs.last_out    = last_f;
                scan.fs.best_out    = best_f;
                scan.fs.order_off   = offsetof(FlightSnapshotData, flight_elapsed_ms);
                scan.scratch        = scan_buf;
                scan.scratch_len    = sizeof(scan_buf);
                const bool want_tail = !cold_boot && !newer_in_cache && !rtc_says_over;
                const uint32_t ppp = flightlog.payloadPerPage();
                const uint32_t window_pages = (kTailWindow + ppp - 1u) / ppp;
                tr_flightlog::TR_FlightLog::OrphanTail ot;
                const uint32_t t0_ms = millis();
                const auto ost = flightlog.newestOrphanTail(
                    want_tail ? window_pages : 0u,
                    want_tail ? &tr_flightlog::OrphanTailFrameScan::sink : nullptr,
                    &scan, ot);
                const uint32_t took_ms = millis() - t0_ms;
                // Before the I2C slave answers the FC's ask: worth timing on
                // every boot, found or not.
                ESP_LOGI("FLIGHTLOG", "#1717: cut-off flight search: %s, %lu page reads, "
                         "%lu ms, %lu unread in the window",
                         ost == tr_flightlog::Status::Ok ? "found" : "none",
                         (unsigned long)ot.pages_read, (unsigned long)took_ms,
                         (unsigned long)ot.gaps);
                if (ost == tr_flightlog::Status::Ok)
                {
                    orphan_newest = true;
                    const SnapshotReseed::OrphanId found{ot.flight_id, ot.start_block, ot.last_seq};
                    Preferences rp;
                    if (!rp.begin("snaprec", false))
                    {
                        ESP_LOGW("FLIGHTLOG", "#1717: snaprec NVS unavailable — not "
                                 "re-seeding from cut-off flight %lu (cannot track "
                                 "consumption)", (unsigned long)ot.flight_id);
                    }
                    else
                    {
                        orphan_mark.flight_id   = rp.getUInt("or_id", SnapshotReseed::kUnset);
                        orphan_mark.start_block = rp.getUInt("or_blk", SnapshotReseed::kUnset);
                        orphan_mark.last_seq    = rp.getUInt("or_seq", SnapshotReseed::kUnset);
                        // The LAST frame decides whether the flight ended (a
                        // LANDED clear means it did); the HIGHEST-elapsed one
                        // is restored from (an I2S DMA replay can leave an
                        // older snapshot after a newer one, #383). The tail
                        // must have been read to its last page.
                        // Any page of the window it could not read could have
                        // held the LANDED clear: refuse, as the indexed path
                        // refuses on a read error.
                        const bool tail_servable = want_tail && scan.fs.found && ot.end_fed &&
                                                   ot.gaps == 0 && !scan.overflow &&
                                                   snapshotServable(last_f, 0) &&
                                                   snapshotServable(best_f, 0);
                        auto markNow = [&](const char* why) {
                            rp.putUInt("or_id", found.flight_id);
                            rp.putUInt("or_blk", found.start_block);
                            rp.putUInt("or_seq", found.last_seq);
                            ESP_LOGW("FLIGHTLOG", "#1717: cut-off flight %lu (block %lu, "
                                     "page %lu) %s", (unsigned long)found.flight_id,
                                     (unsigned long)found.start_block,
                                     (unsigned long)found.last_seq, why);
                        };
                        switch (SnapshotReseed::orphanAction(
                                    SnapshotReseed::sameOrphan(orphan_mark, found), cold_boot,
                                    newer_in_cache, rtc_says_over, tail_servable))
                        {
                        case SnapshotReseed::OrphanAction::Nothing:
                            break;
                        case SnapshotReseed::OrphanAction::Retire:
                            markNow("retired on a cold boot (not a recovery context)");
                            break;
                        case SnapshotReseed::OrphanAction::MarkOnServe:
                            orphan_seed_pending_mark = true;
                            orphan_seed_id = found;
                            ESP_LOGW("FLIGHTLOG", "#1717: cut-off flight %lu not read: "
                                     "the cache holds a newer frame", (unsigned long)found.flight_id);
                            break;
                        case SnapshotReseed::OrphanAction::Seed:
                            portENTER_CRITICAL(&snapshot_cache_mux);
                            memcpy(snapshot_cache, best_f, kSnapFrameLen);
                            snapshot_cache_valid = true;
                            snapshot_cache_ms = millis();
                            portEXIT_CRITICAL(&snapshot_cache_mux);
                            // and into the RTC copy, which setup retired, so a
                            // second reset before a new frame still has it
                            SnapshotRtcCopy::store(snapshot_rtc, best_f, esp_rtc_get_time_us());
                            orphan_seed_pending_mark = true;
                            orphan_seed_id = found;
                            ESP_LOGW("FLIGHTLOG", "#1717: snapshot cache re-seeded from "
                                     "cut-off flight %lu (%lu page reads, %lu ms) — "
                                     "in-flight reboot recovery armed for the FC's ask",
                                     (unsigned long)found.flight_id,
                                     (unsigned long)ot.pages_read, (unsigned long)took_ms);
                            break;
                        case SnapshotReseed::OrphanAction::Decline:
                            markNow(rtc_says_over
                                        ? "declined: the RTC copy says the flight is over"
                                        : "has no in-flight snapshot to serve in its tail, it "
                                          "ended in LANDED, or a page of it was unreadable — "
                                          "recovery not re-seeded");
                            break;
                        }
                        rp.end();
                    }
                }
            }

            // #846: a flight the scan has already indexed, as before; only when
            // no cut-off flight is newer than every stored one.
            uint32_t best_id = 0;
            int best_idx = -1;
            uint32_t newest_id = 0;
            for (size_t i = 0; i < flightlog.index().size(); ++i)
            {
                const auto& e = flightlog.index().at(i);
                if (e.flight_id > newest_id) newest_id = e.flight_id;
                if (strncmp(e.filename, "flight_recovered_", 17) == 0 &&
                    e.flight_id >= best_id)
                {
                    best_id = e.flight_id;
                    best_idx = (int)i;
                }
            }
            if (!orphan_newest && best_idx >= 0 && best_id == newest_id)
            {
                const auto& e = flightlog.index().at((size_t)best_idx);
                Preferences rp;
                if (!rp.begin("snaprec", false))
                {
                    ESP_LOGW("FLIGHTLOG", "#846: snaprec NVS unavailable — not "
                             "re-seeding (cannot track consumption)");
                }
                else
                {
                    const uint32_t done_id = rp.getUInt("done_id", 0);
                    const uint32_t done_by = rp.getUInt("done_by", 0);
                    orphan_mark.flight_id   = rp.getUInt("or_id", SnapshotReseed::kUnset);
                    orphan_mark.start_block = rp.getUInt("or_blk", SnapshotReseed::kUnset);
                    orphan_mark.last_seq    = rp.getUInt("or_seq", SnapshotReseed::kUnset);
                    // #1717: or the quick path above served, declined or
                    // retired it before the scan indexed it.
                    const bool already = SnapshotReseed::indexedAlreadyDone(
                        done_id, done_by, orphan_mark, e.flight_id, e.final_bytes,
                        e.start_block, e.n_blocks);
                    switch (SnapshotReseed::indexedAction(already, cold_boot, newer_in_cache,
                                                          rtc_says_over))
                    {
                    case SnapshotReseed::IndexedAction::Nothing:
                        // this flight was seeded-and-served or declined on an
                        // earlier boot
                        break;
                    case SnapshotReseed::IndexedAction::Retire:
                        // Retire it without seeding: a cold start is not a
                        // recovery context, and leaving it unmarked would let a
                        // later fault reset seed from an arbitrarily old flight.
                        rp.putUInt("done_id", e.flight_id);
                        rp.putUInt("done_by", e.final_bytes);
                        ESP_LOGI("FLIGHTLOG", "#846: %s retired on a cold boot "
                                 "(not a recovery context)", e.filename);
                        break;
                    case SnapshotReseed::IndexedAction::MarkOnServe:
                        // #1717: the cache holds a newer frame (the RTC copy's,
                        // or the live link's on a logger retry): leave the
                        // cache alone and mark this flight once it is served.
                        snapshot_seed_pending_mark = true;
                        snapshot_seed_id = e.flight_id;
                        snapshot_seed_bytes = e.final_bytes;
                        break;
                    case SnapshotReseed::IndexedAction::Decline:
                        // #1717: the RTC copy, newer than this, says the flight
                        // is over.
                        rp.putUInt("done_id", e.flight_id);
                        rp.putUInt("done_by", e.final_bytes);
                        ESP_LOGW("FLIGHTLOG", "#846: %s declined: the RTC copy says the "
                                 "flight is over", e.filename);
                        break;
                    case SnapshotReseed::IndexedAction::Scan:
                    {
                        uint8_t last_f[kSnapFrameLen] = {};
                        uint8_t best_f[kSnapFrameLen] = {};
                        const bool got = tr_flightlog::tailScanForFrame(
                            flightlog, e.filename, e.final_bytes, SNAPSHOT_MSG,
                            (uint8_t)sizeof(FlightSnapshotData), kTailWindow,
                            last_f, scan_buf, sizeof(scan_buf),
                            best_f, offsetof(FlightSnapshotData, flight_elapsed_ms));
                        // The LAST frame decides whether the flight ended (a
                        // LANDED clear means it did); the HIGHEST-elapsed frame is
                        // the one to restore from, because an I2S DMA replay can
                        // leave an older snapshot sitting after a newer one in the
                        // stream — the same staleness the #383 guard blocks live.
                        const bool ended = !got || !snapshotServable(last_f, 0);
                        if (got && !ended && snapshotServable(best_f, 0))
                        {
                            portENTER_CRITICAL(&snapshot_cache_mux);
                            memcpy(snapshot_cache, best_f, kSnapFrameLen);
                            snapshot_cache_valid = true;
                            snapshot_cache_ms = millis();
                            portEXIT_CRITICAL(&snapshot_cache_mux);
                            SnapshotRtcCopy::store(snapshot_rtc, best_f, esp_rtc_get_time_us());   // #1717
                            snapshot_seed_pending_mark = true;
                            snapshot_seed_id = e.flight_id;
                            snapshot_seed_bytes = e.final_bytes;
                            ESP_LOGW("FLIGHTLOG", "#846: snapshot cache re-seeded "
                                     "from %s (%lu B) — in-flight reboot recovery "
                                     "armed for the FC's next ask",
                                     e.filename, (unsigned long)e.final_bytes);
                        }
                        else
                        {
                            // Declined: nothing found, or the stream's last word
                            // was a LANDED clear / an out-of-bounds elapsed. Mark
                            // now — a rescan next boot would decline identically.
                            rp.putUInt("done_id", e.flight_id);
                            rp.putUInt("done_by", e.final_bytes);
                            ESP_LOGW("FLIGHTLOG", "#846: no in-flight snapshot in "
                                     "the tail of %s — recovery not re-seeded",
                                     e.filename);
                        }
                        break;
                    }
                    }
                    rp.end();
                }
            }
        }

        // One-shot, lowest useful priority, on the core that is not running
        // the flight-critical loop. It takes the flight-log lock only in short
        // bursts (never across the page reads), so writeFrame and the download
        // path are not stalled behind it, and it exits as soon as the scan is
        // done. Allocation is safe meanwhile without any gate: an orphaned run
        // is ALLOCATED and findContiguousFree only hands out FREE blocks.
        if (start_recovery_task)
        {
            xTaskCreatePinnedToCore(
                [](void*) {
                    ESP_LOGI("FLIGHTLOG", "deferred recovery: starting "
                             "(the board is already usable)");
                    const auto rst = flightlog.runDeferredRecovery();
                    if (rst != tr_flightlog::Status::Ok) {
                        ESP_LOGE("FLIGHTLOG", "deferred recovery failed: %d",
                                 (int)rst);
                    }
                    vTaskDelete(nullptr);
                },
                "fl_recovery", 4096, nullptr, 1, nullptr, 0);
        }

        // The stores this boot serves from have had their chance: the MRAM
        // slot is readable from here on, or the re-seed above has run, whatever
        // it found. From now on the OC may answer "no flight" even on a
        // recovery boot (snapshot_answer_policy.h).
        snapshot_stores_settled = logger.isMramEnabled() || flightlog.isInitialized();

        // -------------------------------------------------------------------
        // DIAGNOSTIC ONE-SHOT — wipes the entire filesystem at boot.
        // Flip FORMAT_FS_ON_BOOT to 1, rebuild, flash, boot once, set
        // back to 0, rebuild, flash.  Or leave it on if you want every
        // boot to start with a clean FS (for stress testing).
        // LEAVES ALL EXISTING FLIGHT LOGS PERMANENTLY DELETED.
        //
        // Rationale: confirm whether the multi-hundred-ms LFS stalls we've
        // been chasing (#47) come from accumulated file-metadata bloat on
        // the chip vs from inherent LFS-on-NAND behaviour.  If stalls
        // vanish on a fresh FS, we know fill-up is the cause and can plan
        // the custom log-layer rewrite.  Turn back off once confirmed.
        #define FORMAT_FS_ON_BOOT 0   // ← flip to 1 to wipe the chip at boot
        #if FORMAT_FS_ON_BOOT
        ESP_LOGW("LOG", "============================================");
        ESP_LOGW("LOG", "   FORMAT_FS_ON_BOOT IS SET!");
        ESP_LOGW("LOG", "   WIPING ALL FLIGHT LOGS.");
        ESP_LOGW("LOG", "============================================");
        delay(500);  // make sure the warning hits the serial log before we wipe
        if (!logger.formatFilesystem())
        {
            ESP_LOGE("LOG", "Format failed — continuing with whatever state exists");
        }
        else
        {
            ESP_LOGW("LOG", "Format complete — filesystem is now empty");
        }
        #endif
        // -------------------------------------------------------------------

        // Start the NAND flush task on Core 0 — decouples LittleFS writes from
        // the main loop so the RAM ring can buffer during NAND stalls.
        logger.startFlushTask(/* core */ 0, /* stackSize */ 8192, /* priority */ 1);

        TR_LogToFlashRecoveryInfo recovery = {};
        logger.getRecoveryInfo(recovery);
        if (recovery.recovered)
        {
            ESP_LOGI("LOG", "Startup recovery wrote %lu bytes to %s",
                          (unsigned long)recovery.recovered_bytes,
                          recovery.filename);
        }
    }

    return logger_ok;
}

// #1715: the LoRa radio's bring-up, out of initPeripherals() so a restore boot
// can run it after the FC has been heard (the UART modem's probe alone can
// take 2.5 s, and loop_oc, the only task that raises arm consent, waits for
// it). Both backends refuse every call until their begin() has succeeded, so
// loop_oc's radio services are safe to run before it.
static void initLoRaRadio()
{
    bool radio_ok = false;
    if (config::USE_UART_RADIO_MODEM)
    {
        // V8: LoRa daughterboard over UART (#409/#410). NVS-restored
        // modulation params are pushed to the modem; pins/baud from the
        // board header (baud must match projects/radio_board).
        UartModemBackend::Config mcfg = {};
        mcfg.uart.tx_pin = config::LORA_UART_TX_PIN;
        mcfg.uart.rx_pin = config::LORA_UART_RX_PIN;
        mcfg.act_pin = config::LORA_ACT_PIN;
        mcfg.preamble_len = config::LORA_PREAMBLE_LEN;
        mcfg.crc_on = config::LORA_CRC_ON;
        mcfg.rx_boosted_gain = config::LORA_RX_BOOSTED_GAIN;
        mcfg.syncword_private = config::LORA_SYNCWORD_PRIVATE;
        radio_ok = lora_modem_backend.begin(mcfg, lora_freq_mhz, lora_sf,
                                            lora_bw_khz, lora_cr,
                                            lora_tx_power, config::DEBUG);
    }
    else
    {
        TR_LoRa_Comms::Config lora_cfg = {};
        lora_cfg.enabled = config::USE_LORA_RADIO;
        lora_cfg.cs_pin = config::LORA_CS_PIN;
        lora_cfg.dio1_pin = config::LORA_DIO1_PIN;
        lora_cfg.rst_pin = config::LORA_RST_PIN;
        lora_cfg.busy_pin = config::LORA_BUSY_PIN;
        // The Beetle's E220 receives only with this driven high; -1 (every
        // other board) leaves the driver's RF switch handling as it was.
        lora_cfg.rxen_pin = config::LORA_RXEN_PIN;
        lora_cfg.spi_sck = config::LORA_SPI_SCK;
        lora_cfg.spi_miso = config::LORA_SPI_MISO;
        lora_cfg.spi_mosi = config::LORA_SPI_MOSI;
        // #1484: a radio on the memory bus's pins joins that bus as a
        // second device (EspHal::spiBegin() treats an already-initialised
        // host as shared). A second host on the same pins would re-route
        // the pads and cut the NAND off. V7's radio has pins of its own.
        if (config::LORA_ON_MEMORY_BUS) beginMemoryBus();
        lora_cfg.spi_host = config::LORA_ON_MEMORY_BUS ? SPI2_HOST : SPI3_HOST;
        lora_cfg.freq_mhz = lora_freq_mhz;
        lora_cfg.spreading_factor = lora_sf;
        lora_cfg.bandwidth_khz = lora_bw_khz;
        lora_cfg.coding_rate = lora_cr;
        lora_cfg.preamble_len = config::LORA_PREAMBLE_LEN;
        lora_cfg.tx_power_dbm = lora_tx_power;
        lora_cfg.crc_on = config::LORA_CRC_ON;
        lora_cfg.rx_boosted_gain = config::LORA_RX_BOOSTED_GAIN;
        lora_cfg.syncword_private = config::LORA_SYNCWORD_PRIVATE;
        radio_ok = lora_direct_backend.begin(lora_cfg, config::DEBUG);
    }
    if (!radio_ok)
    {
        ESP_LOGE("PWR", "LoRa init failed");
    }
    // The radio starts at lora_tx_power; in the hop link mode the power rule
    // (loraFrameTxDbm) may want another, which the first retune applies.
    hop_needs_retune_ = true;
}

void initPeripherals(bool restore_boot = false)
{
    if (peripherals_initialized)
    {
        if (oc_logger_ok) return;

        // #1228: the radio and the FC link are up; only the logger is not.
        // Re-enter the logging half alone. Refused while a flight is in
        // progress — this re-enters NAND bring-up, which can hold loop_oc (the
        // downlink) for seconds — with the same INFLIGHT policy as the cmd-8
        // power-off, silent-FC hold included. loop_oc already defers before
        // calling; this is the guarantee for any caller.
        const InflightHold hold = inflightHold();
        if (hold.refuse)
        {
            ESP_LOGW("PWR", "#1228: logger retry REFUSED: rocket is INFLIGHT "
                            "(FC frame %lu ms ago, silent-FC hold %lu s left)",
                     (unsigned long)hold.fc_age_ms,
                     (unsigned long)(hold.hold_left_ms / 1000U));
            return;
        }
        if (oc_logger_retries_spent >= LoggerRetryPolicy::kMaxRetries)
        {
            ESP_LOGW("PWR", "#1228: logger retry budget (%u) already spent — "
                            "dead until the next power cycle",
                     (unsigned)LoggerRetryPolicy::kMaxRetries);
            return;
        }
        oc_logger_retries_spent++;
        ESP_LOGW("PWR", "#1228: retrying the flight logger (retry %u of %u); the "
                        "radio and the FC link are up and are not touched",
                 (unsigned)oc_logger_retries_spent,
                 (unsigned)LoggerRetryPolicy::kMaxRetries);
        const uint32_t t0_ms = millis();
        const bool ok = initLoggingSubsystem();
        const uint32_t took_ms = millis() - t0_ms;
        if (ok)
        {
            const SensorHealthState sh = ocStorageHealth();
            ESP_LOGW("PWR", "#1228: flight logger RECOVERED on retry %u after %lu ms "
                            "— storage health %s",
                     (unsigned)oc_logger_retries_spent, (unsigned long)took_ms,
                     sh == SH_OK       ? "OK" :
                     sh == SH_DEGRADED ? "DEGRADED" :
                     sh == SH_BAD      ? "BAD" : "N/A");
        }
        else
        {
            ESP_LOGE("PWR", "#1228: logger retry %u failed after %lu ms",
                     (unsigned)oc_logger_retries_spent, (unsigned long)took_ms);
        }
        return;
    }

    ESP_LOGI("PWR", "Initializing peripherals...");

    initLoggingSubsystem();

    vTaskDelay(1);  // feed watchdog after NAND init

    if (config::USE_LORA_RADIO)
    {
        // Load saved LoRa config from NVS (write config.h defaults if empty)
        prefs.begin("lora", false);  // read-write
        if (!prefs.isKey("freq"))
        {
            // First boot or NVS erased — seed with config.h factory defaults
            prefs.putFloat("freq",  config::LORA_FREQ_MHZ);
            prefs.putUChar("sf",    config::LORA_SF);
            prefs.putFloat("bw",    config::LORA_BW_KHZ);
            prefs.putUChar("cr",    config::LORA_CR);
            prefs.putChar("txpwr",  config::LORA_TX_POWER_DBM);
            prefs.putUChar("hopdis", 0);  // hopping, the default since 2026-12-10
            ESP_LOGI("CFG", "LoRa NVS empty -- wrote config.h defaults");
        }
        loraHopDefaultMigrateLogged(prefs);
        lora_freq_mhz = prefs.getFloat("freq", config::LORA_FREQ_MHZ);
        lora_sf        = prefs.getUChar("sf",   config::LORA_SF);
        lora_bw_khz    = prefs.getFloat("bw",   config::LORA_BW_KHZ);
        lora_cr        = prefs.getUChar("cr",   config::LORA_CR);
        lora_tx_power  = (int8_t)prefs.getChar("txpwr", config::LORA_TX_POWER_DBM);
        lora_hop_disabled = prefs.getUChar("hopdis", 0) != 0;  // default hopping (LORA_HOP_DEFAULT_VERSION)
        // "LoRa off" mute.  Deliberately NOT part of the first-boot seeding
        // block above, and read whether or not "freq" exists: the mute is
        // settable over BLE with the FC rail OFF, i.e. before this function
        // has ever run and written a "freq" key, so a seed-on-first-boot
        // would silently un-mute the rocket the first time the rail came up.
        // An absent key reads 0 = transmitting, the right default anyway.
        lora_tx_disabled = prefs.getUChar("txdis", 0) != 0;

        // LoRa region (once per power-on; setup_oc normally did it already).
        loraRegionBootLoad();

        // Issue #136: every rocket boot starts on the region's
        // rendezvous frequency + preset regardless of any NVS values
        // left from prior sessions.  The BS reaches here on rendezvous
        // and uses the cmd-10 transactional flow to move us as needed.
        // cmd-10's NVS write still happens during a session for
        // visibility, but boot always re-resets here so the rendezvous
        // is reliable.
        // #150: lora_hop_disabled is deliberately NOT in this override
        // anymore — the link mode is user-selected (app picker → BS →
        // uplink cmd 17) and honors NVS across reboots.  Since 2026-12-10
        // the default is 0 (hopping; LORA_HOP_DEFAULT_VERSION).
        // #1147 item 7: except on a boot that is resuming a live flight.
        // Coming back on the rendezvous preset there means transmitting where
        // the BS is not listening, and the frequency lock re-latches on the
        // first INFLIGHT frame, so the cmd-10 retune that would fix it is
        // refused for the rest of the flight.  #1718: either restore, the
        // tier-1 rail restore (an OC panic, watchdog or software reset in
        // flight) as well as the flight token.  lora_session_rtc says why a
        // ground restore is safe on the session channel too.
        if ((boot_token_restore || boot_rail_restored) && loraSessionRtcUsable())
        {
            lora_freq_mhz = lora_session_rtc.freq_mhz;
            lora_sf       = lora_session_rtc.sf;
            lora_bw_khz   = lora_session_rtc.bw_khz;
            lora_cr       = lora_session_rtc.cr;
            lora_tx_power = lora_session_rtc.tx_dbm;
            lora_base_listens = lora_session_rtc.base_listens == kLoraRtcBaseListens;
            ESP_LOGW("CFG", "#1147: %s restore — resuming the SESSION "
                            "channel %.1f MHz SF%u BW%.0f CR%u %d dBm instead of "
                            "the rendezvous preset (the BS is listening there)",
                     boot_rail_restored ? "rail" : "flight-token",
                     (double)lora_freq_mhz, (unsigned)lora_sf,
                     (double)lora_bw_khz, (unsigned)lora_cr, (int)lora_tx_power);
        }
        else
        {
            // The rendezvous preset, or in IREC the saved assigned channel.
            const LoraStartPreset start = loraStartPreset(lora_kept);
            lora_freq_mhz     = start.mhz;
            lora_sf           = start.sf;
            lora_bw_khz       = start.bw_khz;
            lora_cr           = start.cr;
            lora_tx_power     = start.tx_dbm;
        }

        // Channel-set restore (#40 / #41 phase 3): skip-mask pushed by
        // the BS via cmd 15.  Skip-mask is keyed off the BW it was
        // generated for; if NVS BW != active BW, discard the mask (the
        // BS will re-push after the user re-runs the scan).  Rendezvous
        // freq is no longer NVS-stored — see #105.
        const uint8_t chset_n  = prefs.getUChar("chset_n", 0);
        const float   chset_bw = prefs.getFloat("chset_bw", 0.0f);
        if (chset_n > 0 && chset_bw == lora_bw_khz)
        {
            const size_t mask_bytes = (size_t)(chset_n + 7) / 8;
            size_t got = prefs.getBytes("chset_mask", skip_mask_, mask_bytes);
            if (got == mask_bytes)
            {
                skip_mask_n_        = chset_n;
                channel_set_bw_khz_ = chset_bw;
            }
        }
        prefs.end();
        ESP_LOGI("CFG", "LoRa NVS: %.1f MHz SF%u BW%.0f CR%u %d dBm",
                      (double)lora_freq_mhz, (unsigned)lora_sf,
                      (double)lora_bw_khz, (unsigned)lora_cr, (int)lora_tx_power);
        if (skip_mask_n_ > 0)
        {
            uint8_t active = 0;
            for (uint8_t i = 0; i < skip_mask_n_; i++)
                if (!loraSkipMaskTest(skip_mask_, i)) active++;
            ESP_LOGI("CFG", "[CHSET] NVS: %u/%u channels active",
                     (unsigned)active, (unsigned)skip_mask_n_);
        }
        else
        {
            ESP_LOGI("CFG", "[CHSET] NVS: no skip-mask");
        }

        // Load cached servo config from NVS
        prefs.begin("servo", false);  // read-write (creates namespace on first boot)
        cfg_servo_bias1 = prefs.getShort("b1",  cfg_servo_bias1);
        cfg_servo_hz    = prefs.getShort("hz",  cfg_servo_hz);
        cfg_servo_min   = prefs.getShort("min", cfg_servo_min);
        cfg_servo_max   = prefs.getShort("max", cfg_servo_max);
        cfg_servo_enabled = prefs.getBool("sen", cfg_servo_enabled);   // #1158
        prefs.end();
        ESP_LOGI("CFG", "NVS Servo cache: bias=%d hz=%d min=%d max=%d",
            cfg_servo_bias1, cfg_servo_hz, cfg_servo_min, cfg_servo_max);

        // Load cached PID config from NVS (#1727: refused whole if the FC would refuse it)
        loadPidCache();
        ESP_LOGI("CFG", "NVS PID cache: Kp=%.4f Ki=%.4f Kd=%.4f [%.1f,%.1f] GS=%s",
            cfg_pid_kp, cfg_pid_ki, cfg_pid_kd, cfg_pid_min, cfg_pid_max,
            cfg_gain_sched ? "ON" : "OFF");

        // Load cached roll control config from NVS
        prefs.begin("roll", false);
        cfg_use_angle_ctrl = prefs.getBool("ac", cfg_use_angle_ctrl);
        cfg_roll_delay_ms  = prefs.getUShort("rdly", cfg_roll_delay_ms);
        cfg_roll_min_speed = prefs.getFloat("rmspd", cfg_roll_min_speed);
        cfg_rate_cap_dps   = prefs.getFloat("rcap", cfg_rate_cap_dps);   // #253
        cfg_kp_angle       = prefs.getFloat("kpang", cfg_kp_angle);      // #253
        cfg_iwind_dps      = prefs.getFloat("iwind", cfg_iwind_dps);     // #253
        prefs.end();
        ESP_LOGI("CFG", "NVS Roll control: angle_ctrl=%s delay=%u ms minspd=%.1f rcap=%.1f kpang=%.2f iwind=%.1f",
            cfg_use_angle_ctrl ? "ON" : "OFF", (unsigned)cfg_roll_delay_ms,
            (double)cfg_roll_min_speed,
            (double)cfg_rate_cap_dps, (double)cfg_kp_angle, (double)cfg_iwind_dps);

        // Load cached flight stabilization config from NVS
        prefs.begin("guid", false);
        cfg_flight_stabilization_en = prefs.getBool("en", cfg_flight_stabilization_en);
        prefs.end();
        ESP_LOGI("CFG", "NVS Flight Stabilization: %s", cfg_flight_stabilization_en ? "ON" : "OFF");

        loadCachedPeripheralConfigFromNvs();
    }

    if (config::USE_LORA_RADIO)
    {
        if (restore_boot)
        {
            // #1715: after an OC reset in flight, arm consent stays low until
            // loop_oc has seen the FC say INFLIGHT. initPeripherals() runs on
            // loop_oc, so the radio's probe here would hold consent low for up
            // to 2.5 s more, and a backup charge the FC fires then meets an
            // open arm stage and is spent. The I2S parser starts first; the
            // radio comes up from loop_oc once the FC has been heard
            // (RestoreRadioDefer).
            lora_radio_deferred          = true;
            lora_radio_deferred_since_ms = millis();
            ESP_LOGW("PWR", "#1715: restore boot -- LoRa radio deferred until the "
                            "FC is heard (at most %u ms)",
                     (unsigned)RestoreRadioDefer::kMaxDeferMs);
        }
        else
        {
            initLoRaRadio();
        }
    }

    vTaskDelay(1);  // feed watchdog after LoRa init

    // I2C slave init is deferred to main loop — see initI2CSlave().
    // We wait until I2S DMA callbacks confirm the FC is alive, then
    // init the slave so the bus is stable.
    ESP_LOGI("PWR", "I2C slave deferred (waiting for FC I2S activity)");

    // Mutex serializing i2s_stream across the loop_oc flip/revert and the BLE
    // task's image pump during an FC OTA (Phase 4 Layer 3). Created before the
    // channel so it's ready if an OTA starts immediately after power-on.
    if (oc_i2s_mutex == nullptr)
        oc_i2s_mutex = xSemaphoreCreateMutex();
    // Image-pump frame queue + feeder task (Phase 4 Layer 3). 16 frames (~4 KB)
    // is several BLE chunks deep; the feeder drains far faster than BLE fills.
    if (oc_ota_tx_queue == nullptr)
        oc_ota_tx_queue = xQueueCreate(16, sizeof(OcOtaTxFrame));

    // I2S telemetry stream from FlightComputer (DMA-based slave RX)
    // Small DMA buffers (4 descriptors of ~2.9 ms each) minimize latency.
    // FRAME_SYNC interrupt gating prevents stale replay regardless of
    // buffer count, but smaller buffers reduce read-to-parse latency.
    // dma_frame_num tracks the link rate (64 at 22050, 128 at 44100, 256 at
    // 88200) so each descriptor still spans ~2.9 ms — the same callback
    // cadence the parser was tuned against at the old rate.
    // #834 items 6/7 (review): go through the SAME helper the recovery paths use
    // so a boot failure sets oc_i2s_rx_broken and loop_oc's 1 Hz retry picks it
    // up. Open-coding begin+register here left the most consequential failure of
    // all — no RX from boot — as the one case the new never-give-up retry did
    // not cover, with the retry loop idle one screen away.
    // The mutex may not exist yet at this point in setup; take it if it does.
    if (oc_i2s_mutex != nullptr) xSemaphoreTake(oc_i2s_mutex, portMAX_DELAY);
    const esp_err_t rx_err = ocBeginSlaveRxLocked("boot");
    if (oc_i2s_mutex != nullptr) xSemaphoreGive(oc_i2s_mutex);
    if (rx_err != ESP_OK)
    {
        ESP_LOGE("PWR", "I2S slave RX init failed — retrying from loop_oc");
    }
    else
    {
        ESP_LOGI("PWR", "I2S slave RX ready");
    }
    // Tasks are created unconditionally: a boot failure is now recoverable, and
    // a channel that comes back via the retry needs a parser to drain rx_ring.
    // Both are harmless with no channel — i2sRecvCallback null-checks
    // i2s_rx_task_handle, and the feeder idles while !oc_ota_tx_mode.
    {
        // Parser task — woken by DMA callback, parses frames from rx_ring.
        // Pinned to Core 1 at priority 6 (one above loopTask at prio 5).
        // Parser preempts loopTask whenever DMA notifies; loopTask runs
        // in the gaps when parser blocks in ulTaskNotifyTake.  Parser is
        // bursty by design (sleeps when rx_ring is empty) so it can't
        // starve loopTask.  Originally created at prio 1 with a
        // misleading "round-robin" comment — the actual scheduling left
        // parser starved during high-throughput INFLIGHT, causing
        // rx_ring to fill until drop_oldest evicted bytes (#104).
        // 6 KB (was 4 KB): processFrame unpacks an ISM6_BATCH_MSG by calling
        // itself once per record with a MAX_FRAME buffer on the stack (#1485).
        xTaskCreatePinnedToCore(i2sParserTask, "I2S Parse", 6144,
                                nullptr, 6, &i2s_rx_task_handle, 1);

        // OTA image-pump feeder (Phase 4 Layer 3). Sole I2S writer during an FC
        // OTA, keeping the master TX DMA continuously fed (frame-or-idle-fill)
        // so it never replays stale buffers. Idles when not in TX mode. Core 1 /
        // prio 6 like the parser; during OTA the RX parser is blocked (link is
        // flipped to TX), so the feeder gets the core to itself.
        if (oc_ota_feeder_task == nullptr)
            xTaskCreatePinnedToCore(ocOtaTxFeederTask, "OTA Feed", 4096,
                                    nullptr, 6, &oc_ota_feeder_task, 1);
    }

    // NOTE: do NOT pre-queue a status response here.  With the new
    // i2c_slave driver, data sits in the TX ringbuffer until the master
    // reads it.  Pre-queued stale data misaligns subsequent reads.
    // The FC's first OUT_STATUS_QUERY write will trigger a fresh response.

    peripherals_initialized = true;
    ESP_LOGI("PWR", "Peripherals initialized.");
}

// Deferred I2C slave init — called from the main loop once I2S DMA
// confirms the FC is alive and its I2C master GPIO pins are stable.
// Deferred I2C slave init — called from main loop once FC is confirmed alive
// (I2S DMA activity detected).  The ESP-IDF v5.3 i2c_slave driver had a heap
// overflow bug in s_i2c_handle_complete() that we patched locally; see
// esp-idf/components/esp_driver_i2c/i2c_slave.c.  Re-verify on ESP-IDF upgrade.
static bool i2c_slave_init_failed = false;  // latch so we don't retry and leak

static void initI2CSlave()
{
    if (i2c_slave_initialized || i2c_slave_init_failed) return;

    esp_err_t err = i2c_interface.beginSlave(
        config::I2C_SDA_PIN,
        config::I2C_SCL_PIN,
        config::I2C_CLOCK_HZ,    // ignored by slave (master drives clock)
        256,                      // rx_buffer_len (per-transaction, new API)
        config::I2C_SLAVE_TX_BUF, // tx_buffer_len (ringbuffer depth)
        false                     // no internal pull-ups (external on PCB)
    );
    if (err != ESP_OK)
    {
        ESP_LOGE("PWR", "I2C slave init failed: %s", esp_err_to_name(err));
        i2c_slave_init_failed = true;  // latched: a persistent fault would otherwise retry every loop pass (beginSlave is all-or-nothing since #1156)
        return;
    }
    ESP_LOGI("PWR", "I2C slave addr=0x%02X SDA=%d SCL=%d (deferred init OK)",
             config::I2C_ADDRESS, config::I2C_SDA_PIN, config::I2C_SCL_PIN);

    // #1155 item 5: NO pre-filled status response here. The FC's poll is
    // pipelined read-then-query and skips the read until it has sent a query
    // (query_pending), so a staged frame is always overwritten before any
    // master read — but the call was not free: queueOutStatusResponse() pops
    // the first queued command into the serving slot and counts one of its
    // CMD_REPEAT_LIMIT deliveries, at a moment the FC cannot read. The NOTE at
    // the end of initPeripherals() said as much.

    i2c_slave_initialized = true;
}

// ==========================================================================
// SECTION: Boot setup (rail off, BLE only)
// ==========================================================================
static void setup_oc()
{
    // #1168: BEFORE anything that can raise PWR_PIN — the #825 block below
    // does exactly that — withdraw arm consent.
    //
    // The mini's rework-4 arm requires BOTH processors: FC_ARM (FC GPIO44) and
    // OC_ARM_EN (this pin) each feed a series element, and the arm FET conducts
    // only when both are high. The Tinker-Mantis V10 has the same chain, with
    // FC_ARM on P4 GPIO33 and this pin on GPIO14 (#1593). Two boot defaults
    // worked against that on the mini. FC GPIO44
    // is U0RXD, so it carries the ROM console's weak pull-up from power-on
    // until the FC configures the pad — and this pin FLOATED from reset,
    // because nothing ever drove it. A floating gate on a consent transistor is
    // not a consent decision, and it was the only thing holding back an
    // actively-pulled-high arm line: a single-fault-from-armed state on every
    // cold start.
    //
    // Driven low here. After this, serviceArmConsent() on loop_oc is the pin's
    // only writer, and it raises consent for exactly two reasons: a
    // PYRO_FIRE_TEST being served to the FC, or a real (not simulated) flight
    // in progress. The rule is in arm_consent_policy.h. Until that existed
    // nothing raised this pin, and the mini could not fire a channel at all,
    // in a ground test or in flight. A bench LED on a channel still lit
    // through R73's 2.2 k continuity path, which is how the gap was found
    // (2026-09-24).
    //
    // if constexpr, not if: every other board sets the pin to -1, and GCC
    // warns about the 1ULL << -1 below even in a branch that can never run.
    if constexpr (config::ARM_CONSENT_PIN >= 0)
    {
        gpio_set_level((gpio_num_t)config::ARM_CONSENT_PIN, 0);   // stage 0 first
        gpio_config_t arm_cfg = {};
        arm_cfg.pin_bit_mask = 1ULL << config::ARM_CONSENT_PIN;
        arm_cfg.mode         = GPIO_MODE_OUTPUT;
        arm_cfg.pull_up_en   = GPIO_PULLUP_DISABLE;
        arm_cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
        arm_cfg.intr_type    = GPIO_INTR_DISABLE;
        gpio_config(&arm_cfg);
        gpio_set_level((gpio_num_t)config::ARM_CONSENT_PIN, 0);
        ESP_LOGW("PYRO", "arm consent (OC_ARM_EN, GPIO%d) driven LOW at boot — "
                         "raised only while a fire test is served to the FC or "
                         "a real flight is in progress (#1168)",
                 (int)config::ARM_CONSENT_PIN);
    }

    // #825: FIRST thing, before NVS init and the rest of setup burn the
    // R84/C105 window (~0.8 s from the chip reset) — if the previous session
    // had the FC rail ON and this reset was not a real power-on or the
    // deliberate power-off reboot, re-assert the rail NOW. Without this, any
    // OC panic/WDT/brownout (or a self-OTA restart) mid-flight let the FC —
    // and its pyro channels — power off ~0.8 s later, ballistic.
    {
        const esp_reset_reason_t rst = esp_reset_reason();
        const bool magic_ok = (rail_rtc.magic == kRailRtcMagic);
        boot_rail_restored = RailRestorePolicy::shouldRestore(
            rst == ESP_RST_POWERON, magic_ok,
            magic_ok && rail_rtc.rail_on != 0,
            magic_ok && rail_rtc.deliberate_off != 0,
            magic_ok ? rail_rtc.restore_attempts : 0);
        // #1176: capture both of these BEFORE the blocks below consume them.
        // deliberate_off is zeroed a few lines down as a one-shot, and the
        // stand-down block clears restore_attempts — but tier 2 needs to see
        // both, or the two crash-loop bounds stop composing and the second
        // silently re-arms the first.
        const bool tier1_deliberate_off = magic_ok && rail_rtc.deliberate_off != 0;
        const bool tier1_stood_down =
            magic_ok &&
            rail_rtc.restore_attempts >= RailRestorePolicy::kMaxRestoreAttempts;
        if (!magic_ok || rst == ESP_RST_POWERON)
        {
            rail_rtc = {kRailRtcMagic, 0, 0, 0};
        }
        rail_rtc.deliberate_off = 0;   // one-shot: consumed by this boot
        if (magic_ok && rail_rtc.rail_on != 0 && !boot_rail_restored &&
            rail_rtc.restore_attempts >= RailRestorePolicy::kMaxRestoreAttempts)
        {
            // Retry budget exhausted: stand down to the stable rail-off idle
            // (the pre-#825 endpoint) instead of brownout-cycling the rail.
            rail_rtc.rail_on = 0;
            rail_rtc.restore_attempts = 0;
        }
        if (boot_rail_restored)
        {
            rail_rtc.restore_attempts++;   // cleared when the restore proves stable
            pinMode(config::PWR_PIN, OUTPUT);
            digitalWrite(config::PWR_PIN, HIGH);
            if (config::GPS_PWR_PIN >= 0)
            {
                pinMode(config::GPS_PWR_PIN, OUTPUT);
                digitalWrite(config::GPS_PWR_PIN, HIGH);
            }
        }

        // The Tinker-Beetle's ESP_I2S_WS is on MTCK (GPIO39), which the chip
        // pulls up after every reset (config::LINK_NET_ON_MTCK has the rule).
        // Turn the pull off: left on it feeds about 60 uA into the flight
        // computer's unpowered pad for the whole pad standby, until the first
        // power-off parks the link pins. An input with no pulls is what the
        // other link pads reset to, and it is right with the rail up too: a
        // tier-1 restore above means the flight computer is driving this net,
        // and the I2S driver takes the pad over when the link starts. After
        // tier 1 so the rail's ~0.8 s race does not wait on it. if constexpr:
        // no other board has a link net on this pad, and this compiles to
        // nothing there.
        if constexpr (config::LINK_NET_ON_MTCK)
        {
            gpio_set_direction((gpio_num_t)config::S3_MTCK_GPIO, GPIO_MODE_INPUT);
            gpio_set_pull_mode((gpio_num_t)config::S3_MTCK_GPIO, GPIO_FLOATING);
            ESP_LOGI("OC", "link pad GPIO%d (MTCK): reset pull-up off",
                     (int)config::S3_MTCK_GPIO);
        }

        // ── #1176 TIER 2: the durable flight token ───────────────────────────
        // Tier 1 above is untouched and stays first: it wins the ~0.8 s
        // R84/C105 decay race on fault resets, which is the whole point of
        // #825, and must not grow a millisecond. Tier 2 runs only where tier 1
        // DECLINED — by which point the rail is already fully down and there is
        // no decay window left to lose, which is what licenses touching NVS
        // here at all.
        //
        // Entry is `!boot_rail_restored`, deliberately NOT "the reset was a
        // power-on". The S3's reset-cause register aliases a chip-level
        // brownout to a power-on (both 0x01), and a glitch reset can lose the
        // RTC magic tier 1 depends on while reporting something else entirely.
        // Keying tier 2 on POWERON would exclude exactly the resets that need
        // it most.
        // The token partition is separate from the shared `nvs`, so it needs its
        // own init — and it must run on EVERY boot, not only where tier 2 needs
        // to read it. token_nvs_ok gates the WRITE sites too (ARMED, INFLIGHT,
        // the LANDED clear), and a tier-1 rail restore is a mid-flight OC reset:
        // exactly the boot where the flight continues and its token must still
        // be maintained. Scoped to the tier-2 branch, a flight that survived an
        // OC fault would never have its token cleared at LANDED, and the next
        // battery connect would self-power and restore a flight that is over.
        //
        // Placed after the tier-1 decision so it cannot intrude on that ~0.8 s
        // decay race, and a failure is not fatal: it means no token can be read
        // or written, and shouldAutoRestore refuses.
        {
            esp_err_t terr = nvs_flash_init_partition(kTokNvsPart);
            if (terr == ESP_ERR_NVS_NO_FREE_PAGES ||
                terr == ESP_ERR_NVS_NEW_VERSION_FOUND)
            {
                nvs_flash_erase_partition(kTokNvsPart);
                terr = nvs_flash_init_partition(kTokNvsPart);
            }
            token_nvs_ok = (terr == ESP_OK);
            if (!token_nvs_ok)
            {
                ESP_LOGE("PWR", "#1176: flight-token partition unavailable (%s) "
                                "— in-flight reboot recovery is DISABLED this "
                                "boot", esp_err_to_name(terr));
            }
        }

        if (!boot_rail_restored)
        {
            boot_token_valid = token_nvs_ok && tokenRead(boot_token);

            if (FlightTokenPolicy::shouldAutoRestore(
                    boot_token_valid, boot_token_valid, boot_token.state,
                    boot_token.attempts, tier1_deliberate_off,
                    tier1_stood_down, token_nvs_ok))
            {
                // Consume an attempt BEFORE raising the rail, and verify the
                // write. The counter is the only bound on repeated restores; a
                // write that silently failed would leave that bound
                // non-existent, so a failure here refuses rather than
                // proceeding with a void budget.
                FlightToken t = boot_token;
                t.attempts = (uint8_t)(t.attempts + 1);
                if (tokenWrite(t))
                {
                    boot_token = t;
                    boot_token_restore = true;
                    boot_token_powered = true;   // #1188: session-long, for the FC's cue
                    pinMode(config::PWR_PIN, OUTPUT);
                    digitalWrite(config::PWR_PIN, HIGH);
                    if (config::GPS_PWR_PIN >= 0)
                    {
                        pinMode(config::GPS_PWR_PIN, OUTPUT);
                        digitalWrite(config::GPS_PWR_PIN, HIGH);
                    }
                    // Keep the RTC view consistent with the rail we just
                    // raised, so a SUBSEQUENT fault reset is handled by tier 1
                    // in the normal way rather than falling to tier 2 again.
                    rail_rtc.rail_on = 1;
                    ESP_LOGE("PWR", "#1176: FC rail raised from the FLIGHT TOKEN "
                                    "— a flight was in progress and never ended "
                                    "cleanly (attempt %u/%u, carried frame %s). "
                                    "Deployment stays inhibited until the FC "
                                    "sees live evidence of flight.",
                             (unsigned)t.attempts,
                             (unsigned)FlightTokenPolicy::kMaxPoweronRestores,
                             t.have_frame ? "yes" : "no");
                }
                else
                {
                    ESP_LOGE("PWR", "#1176: could not record a restore attempt "
                                    "— REFUSING the token restore rather than "
                                    "retrying without a bound");
                }
            }
            else if (boot_token_valid &&
                     boot_token.state == FlightTokenPolicy::kTokInflight)
            {
                ESP_LOGE("PWR", "#1176: a flight token says a flight was in "
                                "progress, but the restore was refused "
                                "(attempts %u/%u, tier1_stood_down=%d, "
                                "deliberate_off=%d). Staying idle.",
                         (unsigned)boot_token.attempts,
                         (unsigned)FlightTokenPolicy::kMaxPoweronRestores,
                         (int)tier1_stood_down, (int)tier1_deliberate_off);
            }
        }
    }

    // Ensure NVS is initialised (ESP-IDF on ESP32-P4/S3 may not auto-init).
    // This is the DEFAULT partition's init, and it is deliberately this late:
    // everything above it is the #825/#1176 rail decision, which must not grow
    // a millisecond, and the flight-token partition up there has its own init
    // that does nothing for this one. Nothing that opens the default partition
    // may run before this line — see the #773 block below for what happens.
    esp_err_t nvs_err = nvs_flash_init();
    if (nvs_err == ESP_ERR_NVS_NO_FREE_PAGES || nvs_err == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        nvs_flash_erase();
        nvs_err = nvs_flash_init();
    }
    if (nvs_err != ESP_OK)
    {
        ESP_LOGE("OC", "NVS init failed: %s — settings will NOT persist and the "
                       "#773 board revision reads as unprovisioned",
                 esp_err_to_name(nvs_err));
    }

    // #1717: the RAM snapshot cache from its RTC copy, on a boot resuming a
    // flight, now that the rail decision above is made; retired otherwise.
    seedSnapshotCacheFromRtcCopy();

    // #773 step 2: what this BOARD says it is. Written once by BLE cmd 74 and
    // untouched by an OTA, so it survives a reflash — unlike the image's own
    // version string, which a wrong flash gets wrong forever. Absent means
    // unprovisioned, reported as its own state rather than guessed at.
    //
    // HERE, directly after nvs_flash_init(), and not at the top of setup_oc()
    // where PR #1323 first put it "before anything else uses it". The `board`
    // namespace lives in the default partition, whose init sits behind the
    // #825 rail race by design. Read ahead of it, the open failed with
    // ESP_ERR_NVS_NOT_INITIALIZED on every boot: cmd 74's write landed (NVS
    // was up by then) but the next boot read too early again, so the board
    // reported "unprovisioned" forever and the reflash protection this value
    // exists for was inert (V9 bench, 2026-09-18). Nothing in setup_oc()
    // consumes oc_board_rev — its readers are sendFcIdentity() on a BLE
    // connect and cmd 74 itself, both later — so nothing needs it earlier.
    {
        prefs.begin("board", true);
        char raw[32] = {0};
        if (prefs.isKey("rev"))
        {
            const size_t n = prefs.getBytes("rev", raw, sizeof(raw) - 1);
            raw[(n < sizeof(raw) - 1) ? n : sizeof(raw) - 1] = '\0';
        }
        prefs.end();
        board_identity::normalizeRev(raw, oc_board_rev, sizeof(oc_board_rev));
        ESP_LOGI("OC", "#773: out computer board = %s",
                 oc_board_rev[0] ? oc_board_rev : "unprovisioned");
    }

    // #1715: a boot that restored the FC rail (#825 tier 1 or the #1176 token)
    // skips this delay. Arm consent waits for the FC's first INFLIGHT frame, and
    // the OC hears no frame until setup and the loop's peripheral bring-up are
    // done, so the delay only widened the window in which a charge the FC fires
    // meets an open arm stage. The rail was raised at the top of setup and
    // needs no settle here. A cold boot keeps the delay.
    const bool restore_boot = boot_rail_restored || boot_token_restore;
    if (!restore_boot) delay(500);

    if (!boot_rail_restored && !boot_token_restore)
    {
        // #1147 item 7: a normal boot starts a fresh session, so any session
        // channel left in RTC memory describes a flight that is over.  Wipe it
        // here rather than trusting the magic alone -- RTC_NOINIT can survive a
        // brownout deep enough to have lost the flight it belonged to, and
        // resuming a stale channel would be worse than the rendezvous reset
        // this whole change exists to suppress.
        lora_session_rtc.magic = 0;

        pinMode(config::PWR_PIN, OUTPUT);
        digitalWrite(config::PWR_PIN, LOW);   // Start with power rail OFF
        if (config::GPS_PWR_PIN >= 0)  // -1: board has no separate GPS rail (#411)
        {
            pinMode(config::GPS_PWR_PIN, OUTPUT);
            digitalWrite(config::GPS_PWR_PIN, LOW);  // GPS enable rail off at boot
        }
    }
    else
    {
        ESP_LOGE("PWR", "FC rail RE-ASSERTED at boot: previous session had it "
                        "ON and this was not a power-on or a deliberate "
                        "power-off (#825). Peripherals re-init after setup.");
    }
    pwr_pin_on = boot_rail_restored || boot_token_restore;

    ESP_LOGI("OC", "Starting OutComputer (low-power mode)...");
    // TR_BOARD_REV_STR comes from the chain in config.h that picks the board
    // header, so this names the board the pins came from (#1316). V9 keeps
    // V8's pins on this MCU (see config.h) but is named separately, so the
    // boot log says which board the image was built for.
    ESP_LOGW("OC", "[BOARD] pin map: %s%s", TR_BOARD_REV_STR,
             TR_BOARD_V9 ? " (same pins as V8)" : "");

    // OTA boot-state check (#8). If this image was just OTA-installed it
    // boots PENDING_VERIFY; we hold off the "valid" mark until we've seen
    // BLE work end-to-end (first telemetry sent while connected). If the
    // app crashes or hangs before that, the bootloader auto-rolls back to
    // ota_0 on the next boot.
    {
        const esp_partition_t* running = esp_ota_get_running_partition();
        esp_ota_img_states_t state = ESP_OTA_IMG_UNDEFINED;
        if (running && esp_ota_get_state_partition(running, &state) == ESP_OK)
        {
            if (state == ESP_OTA_IMG_PENDING_VERIFY)
            {
                ESP_LOGW("OC", "OTA: running on PENDING_VERIFY image (partition '%s' @ 0x%08x); "
                              "rollback armed until first telemetry round-trip",
                         running->label, (unsigned)running->address);
                g_ota_pending_verify = true;
                g_ota_confirmed = false;
            }
            else
            {
                ESP_LOGI("OC", "OTA: running partition '%s' state=%d", running->label, (int)state);
            }
        }
    }

    // --- Load NVS settings early so config readback to app is correct ---
    {
        prefs.begin("lora", false);

        // NVS schema gate (#105 follow-up).  Stored != current → clear the
        // entire lora namespace so we fall back to the shared factory
        // rendezvous values and let the BS re-sync us via the standard
        // rendezvous flow.  Mirrors the BS side; both must agree on
        // LORA_NVS_SCHEMA_VERSION (defined in RocketComputerTypes.h).
        {
            const uint8_t stored_v = prefs.getUChar("schemv", 0);
            if (stored_v != LORA_NVS_SCHEMA_VERSION)
            {
                ESP_LOGW("CFG", "LoRa NVS schema mismatch (stored=%u, current=%u) — clearing",
                         (unsigned)stored_v, (unsigned)LORA_NVS_SCHEMA_VERSION);
                prefs.clear();
                prefs.putUChar("schemv", LORA_NVS_SCHEMA_VERSION);
            }
        }

        // The link mode, outside the isKey("freq") gate like the mute below,
        // so a board that has never run initPeripherals() reports the
        // default (hopping) as well.
        loraHopDefaultMigrateLogged(prefs);
        lora_hop_disabled = prefs.getUChar("hopdis", 0) != 0;
        if (prefs.isKey("freq"))
        {
            lora_freq_mhz = prefs.getFloat("freq", config::LORA_FREQ_MHZ);
            lora_sf        = prefs.getUChar("sf",   config::LORA_SF);
            lora_bw_khz    = prefs.getFloat("bw",   config::LORA_BW_KHZ);
            lora_cr        = prefs.getUChar("cr",    config::LORA_CR);
            lora_tx_power  = (int8_t)prefs.getChar("txpwr", config::LORA_TX_POWER_DBM);
            ESP_LOGI("CFG", "NVS LoRa early load (cached): %.1f MHz SF%u BW%.0f CR%u %d dBm hop_disabled=%d",
                          (double)lora_freq_mhz, (unsigned)lora_sf,
                          (double)lora_bw_khz, (unsigned)lora_cr, (int)lora_tx_power,
                          (int)lora_hop_disabled);
        }
        // Outside the isKey("freq") gate on purpose: "LoRa off" is settable
        // over BLE with the rail off, so a board that has never run
        // initPeripherals() can hold a mute and no "freq" key at all.  Read
        // here as well as there so the config readback the app pulls before
        // power-on already tells the truth about the radio.
        lora_tx_disabled = prefs.getUChar("txdis", 0) != 0;
        if (lora_tx_disabled)
        {
            ESP_LOGW("CFG", "NVS LoRa: transmit MUTED (\"LoRa off\") — no telemetry "
                            "or beacon will go out until it is turned back on");
        }
        prefs.end();

        // LoRa region: before the #136 reset below, which tunes to the
        // region's rendezvous, and before loraSessionRtcUsable(), which
        // compares against it.
        loraRegionBootLoad();

        // Issue #136: same boot-time rendezvous override as the later
        // peripheral init.  Done here too so any code between this early
        // load and initPeripherals() (e.g., config-readback construction)
        // sees the rendezvous values rather than stale NVS.  #150: the
        // hopdis override is gone — link mode honors NVS (see the
        // peripheral-init comment).
        // #1147 item 7: except on a boot that is resuming a live flight.
        // Coming back on the rendezvous preset there means transmitting where
        // the BS is not listening, and the frequency lock re-latches on the
        // first INFLIGHT frame, so the cmd-10 retune that would fix it is
        // refused for the rest of the flight.  #1718: either restore, the
        // tier-1 rail restore (an OC panic, watchdog or software reset in
        // flight) as well as the flight token.  lora_session_rtc says why a
        // ground restore is safe on the session channel too.  Both flags are
        // set at the top of setup_oc(), before this load.
        if ((boot_token_restore || boot_rail_restored) && loraSessionRtcUsable())
        {
            lora_freq_mhz = lora_session_rtc.freq_mhz;
            lora_sf       = lora_session_rtc.sf;
            lora_bw_khz   = lora_session_rtc.bw_khz;
            lora_cr       = lora_session_rtc.cr;
            lora_tx_power = lora_session_rtc.tx_dbm;
            lora_base_listens = lora_session_rtc.base_listens == kLoraRtcBaseListens;
            ESP_LOGW("CFG", "#1147: %s restore — resuming the SESSION "
                            "channel %.1f MHz SF%u BW%.0f CR%u %d dBm instead of "
                            "the rendezvous preset (the BS is listening there)",
                     boot_rail_restored ? "rail" : "flight-token",
                     (double)lora_freq_mhz, (unsigned)lora_sf,
                     (double)lora_bw_khz, (unsigned)lora_cr, (int)lora_tx_power);
        }
        else
        {
            // The rendezvous preset, or in IREC the saved assigned channel.
            const LoraStartPreset start = loraStartPreset(lora_kept);
            lora_freq_mhz     = start.mhz;
            lora_sf           = start.sf;
            lora_bw_khz       = start.bw_khz;
            lora_cr           = start.cr;
            lora_tx_power     = start.tx_dbm;
        }

        prefs.begin("servo", false);
        if (prefs.isKey("b1"))
        {
            cfg_servo_bias1 = prefs.getShort("b1", 0);
            cfg_servo_hz    = prefs.getUShort("hz",  50);
            cfg_servo_min   = prefs.getUShort("min", 1000);
            cfg_servo_max   = prefs.getUShort("max", 2000);
        }
        // #1158: OUTSIDE the isKey("b1") guard. That guard asks whether servo
        // GEOMETRY was ever saved; the enable flag is independent, and an
        // operator who disabled servo control without ever touching the trim
        // values would otherwise still get the true default back.
        cfg_servo_enabled = prefs.getBool("sen", cfg_servo_enabled);
        prefs.end();

        // #1145 item 4: the PID gains and the gain-schedule flag live in the
        // "pid" namespace under kp/ki/kd/mn/mx/gs — that is what cachePIDConfig()
        // and BLE cmd 22 write. This block used to read them from "servo" under
        // "mincmd"/"maxcmd", so every read missed and returned the literal
        // passed as the default; for the gains that literal happened to equal
        // the static initialiser, but for gain scheduling it was `false`
        // against a `true` default, silently inverting it — and
        // initPeripherals() then read the flag with THIS corrupted value as
        // its default, so a rocket that never had cmd 22 pushed reported gain
        // scheduling OFF for the whole session. Same keys and same
        // current-value defaults as initPeripherals() now (one reader since
        // #1727, which also refuses a stored set the FC would refuse).
        loadPidCache();

        prefs.begin("guid", false);
        cfg_flight_stabilization_en = prefs.getBool("en", false);
        prefs.end();

        prefs.begin("roll", false);
        cfg_use_angle_ctrl = prefs.getBool("ac", false);
        cfg_roll_delay_ms  = prefs.getUShort("rdly", 0);
        cfg_roll_min_speed = prefs.getFloat("rmspd", 0.0f);  // 0 = speed gate off
        cfg_rate_cap_dps   = prefs.getFloat("rcap", 0.0f);   // #253 (<=0 = fw default)
        cfg_kp_angle       = prefs.getFloat("kpang", 0.0f);  // #253 (<=0 = fw default)
        cfg_iwind_dps      = prefs.getFloat("iwind", -1.0f); // #253 (<0 = fw default)
        prefs.end();

        // #1131: pyro / camera / IMU-orientation / IMU-rate caches, so the
        // rail-OFF config readback tells the truth about the deployment
        // configuration instead of reporting the compile-time defaults.
        loadCachedPeripheralConfigFromNvs();

        // Early identity load (so config readback on first connect is correct)
        uint8_t mac[6];
        esp_efuse_mac_get_default(mac);
        snprintf(unit_id_hex, sizeof(unit_id_hex), "%02x%02x%02x%02x",
                 mac[2], mac[3], mac[4], mac[5]);
        memcpy(unit_id_raw, &mac[2], sizeof(unit_id_raw));   // the beacon's copy, same order
        unit_id_raw_set = true;

        prefs.begin("identity", false);

        // #150: the identity namespace versions SEPARATELY from the lora
        // namespace and MIGRATES instead of wiping — a wipe here is what
        // caused the #133-era regression (BS came back nid=0, rocket kept
        // nid=180, network-id filter silently dropped everything).
        //
        // v0 -> v1 resets nid to the compile-time default ONCE (review
        // finding): the #136 boot-force this branch removes was RAM-only,
        // so fielded devices still store whatever nid the #133 era left
        // behind — values that have been masked, divergent, and
        // unreachable for months.  Making them live would kill the link
        // on the first post-flash boot with no over-the-air recovery
        // (both directions are nid-filtered).  The pre-upgrade EFFECTIVE
        // nid was always the default, so resetting to it is the
        // behavior-preserving migration.  `un` (user data) and `rid`
        // (never boot-forced) are preserved.
        {
            const uint8_t stored_v = prefs.getUChar("schemv", 0);
            if (stored_v != IDENTITY_NVS_SCHEMA_VERSION)
            {
                if (stored_v == 0)
                {
                    const uint8_t old_nid =
                        prefs.getUChar("nid", config::DEFAULT_NETWORK_ID);
                    if (old_nid != config::DEFAULT_NETWORK_ID)
                    {
                        ESP_LOGW("CFG", "Identity migration: stale masked nid=%u reset to default %u",
                                 (unsigned)old_nid, (unsigned)config::DEFAULT_NETWORK_ID);
                        prefs.putUChar("nid", config::DEFAULT_NETWORK_ID);
                    }
                }
                ESP_LOGW("CFG", "Identity NVS schema %u -> %u (migrated)",
                         (unsigned)stored_v, (unsigned)IDENTITY_NVS_SCHEMA_VERSION);
                prefs.putUChar("schemv", IDENTITY_NVS_SCHEMA_VERSION);
            }
        }

        if (!prefs.isKey("un"))
        {
            char default_name[24];
            snprintf(default_name, sizeof(default_name), "TR-R-%.4s", &unit_id_hex[4]);
            prefs.putBytes("un", default_name, strlen(default_name) + 1);
            prefs.putUChar("nid", config::DEFAULT_NETWORK_ID);
            prefs.putUChar("rid", config::DEFAULT_ROCKET_ID);
        }
        // Read unit name from NVS (stored as blob with null terminator)
        char nvs_name_buf[24] = "TinkerRocket";
        size_t un_len = prefs.getBytes("un", nvs_name_buf, sizeof(nvs_name_buf) - 1);
        if (un_len > 0) nvs_name_buf[un_len] = '\0';  // ensure null-terminated
        strncpy(unit_name, nvs_name_buf, sizeof(unit_name) - 1);
        unit_name[sizeof(unit_name) - 1] = '\0';
        network_id = prefs.getUChar("nid", config::DEFAULT_NETWORK_ID);
        rocket_id  = prefs.getUChar("rid", config::DEFAULT_ROCKET_ID);
        prefs.end();

        // #150: the #136 boot-time force of network_id back to default is
        // gone.  Per-network IDs are user-set again (BLE cmd 41 / the
        // network-name UI), survive reboot, and drift is now VISIBLE
        // instead of silent: both ends count nid-mismatch drops (the BS
        // surfaces its count to the app as "nidd") and identity NVS
        // migrates rather than wipes.

        ESP_LOGI("CFG", "Identity early load: uid=%s name=%s nid=%u rid=%u",
                 unit_id_hex, unit_name, (unsigned)network_id, (unsigned)rocket_id);
        ble_app.setName(unit_name);
    }

    // --- INA230 power monitor (always-on, not behind PWR_PIN) ---
    {
        i2c_master_bus_config_t bus_cfg = {};
        bus_cfg.i2c_port = I2C_NUM_1;
        bus_cfg.sda_io_num = static_cast<gpio_num_t>(config::PWR_SDA);
        bus_cfg.scl_io_num = static_cast<gpio_num_t>(config::PWR_SCL);
        bus_cfg.clk_source = I2C_CLK_SRC_DEFAULT;
        bus_cfg.glitch_ignore_cnt = 7;
        bus_cfg.flags.enable_internal_pullup = false;

        esp_err_t err = i2c_new_master_bus(&bus_cfg, &ina230_bus);
        if (err != ESP_OK)
        {
            ESP_LOGW("PWR", "I2C bus init failed: %s", esp_err_to_name(err));
        }
    }
    if (ina230_bus != nullptr && ina230.begin(ina230_bus, 400000) == TR_INA230_OK)
    {
        // Where ALERT drives the hardware arm trip, empty Mask/Enable before
        // anything below can fail: a calibrate failure leaves ina230_ok false,
        // and then nothing else writes the register, so a CNVR an older image
        // left would hold U9 off for the whole boot.
        if constexpr (config::INA_ALERT_DRIVES_ARM_TRIP) ina230BootMaskEnable();
        // Start in power-down mode (0.5 uA): the rail is off at boot, and
        // low-power mode switches to its own 1024-sample averaging on its
        // first pass. Powering the rail on selects the continuous rail-on
        // config (ina230ConfigureForRailOn).
        ina230.setConfiguration(INA230_Avg::AVG_1,
                                INA230_ConvTime::CT_332us,
                                INA230_ConvTime::CT_332us,
                                INA230_Mode::POWER_DOWN);
        // #297: gate ina230_ok on a successful calibrate so a bad calibration
        // (guarded divide returns ERROR) can't leave us reading a flat 0 A with
        // an "OK" status.
        if (ina230.calibrate(INA230_R_SHUNT_OHM, INA230_CURRENT_LSB_A) == TR_INA230_OK)
        {
            // CNVR onto ALERT, as every board has run it (CVRF is polled either
            // way). Where ALERT drives the arm trip this already ran above.
            if constexpr (!config::INA_ALERT_DRIVES_ARM_TRIP) ina230BootMaskEnable();
            ina230_ok = true;
            ESP_LOGI("PWR", "INA230 OK (continuous while the rail is on, CVRF-checked)");
        }
        else
        {
            ESP_LOGW("PWR", "INA230 calibrate failed — battery monitoring disabled");
        }
    }
    else
    {
        ESP_LOGW("PWR", "INA230 not found -- battery monitoring disabled");
    }

    // #1553: the fault-current trip, on every board with a consent stage. Up
    // whether or not the INA230 answered: with no gauge its poll reads fail
    // and trip nothing, and consent is exactly what arm_consent_policy.h says.
    if constexpr (config::ARM_CONSENT_PIN >= 0)
    {
        // Core 0, above loop_oc's 5 and the parser's 6 on core 1, and below
        // NimBLE. It sleeps unless consent is wanted.
        if (xTaskCreatePinnedToCore(pyroFaultTask, "PyroTrip", 3072, nullptr, 10,
                                    &pyro_fault_task, 0) != pdPASS)
        {
            pyro_fault_task = nullptr;
            ESP_LOGE("PYRO", "fault-current trip task not created — consent runs unguarded");
        }
        if constexpr (config::INA_ALERT_PIN >= 0)
        {
            // Open drain, active low, with its own pull-up (R142 on the V10).
            gpio_config_t al = {};
            al.pin_bit_mask = 1ULL << config::INA_ALERT_PIN;
            al.mode         = GPIO_MODE_INPUT;
            al.pull_up_en   = GPIO_PULLUP_DISABLE;
            al.pull_down_en = GPIO_PULLDOWN_DISABLE;
            al.intr_type    = GPIO_INTR_NEGEDGE;
            gpio_config(&al);
            // TR_LoRa_Comms installs the service with the same IRAM flag;
            // whichever comes second gets INVALID_STATE, which is fine.
            const esp_err_t isr_err = gpio_install_isr_service(ESP_INTR_FLAG_IRAM);
            if ((isr_err == ESP_OK || isr_err == ESP_ERR_INVALID_STATE) &&
                gpio_isr_handler_add((gpio_num_t)config::INA_ALERT_PIN,
                                     pyroFaultAlertIsr, nullptr) == ESP_OK)
            {
                gpio_intr_disable((gpio_num_t)config::INA_ALERT_PIN);   // pyroFaultGuard enables it
            }
            else
            {
                ESP_LOGE("PYRO", "INA_ALERT (GPIO%d) ISR not installed — the shunt poll is "
                                 "the only fault-current trip", (int)config::INA_ALERT_PIN);
            }
        }
    }

    // #850: the rail-current ADC is independent of the INA230 — bring it up
    // whether or not the gauge answered, so a dead or absent INA230 does not
    // also cost the camera/servo current readings.
    initRailCurrentAdc();
    initHoldupAdc();   // #1166: V_SCAP on the same ADC unit, its own attenuation
    initSupplyStatus();   // #1593: the V10's PG_RAIL / VBUCK_OK, levels at boot; #1409: the run before

    // #519: the OC owns its connection-parameter policy — slow (200 ms, latency 4)
    // while the rail is off to save idle power, fast (30 ms) once it comes on for
    // file transfer. TR_BLE_To_APP's own connect-time request is for the base
    // station, which has no policy; here the two collide, and the bench caught it:
    //
    //   BLE: Slow (low-power) conn params requested (handle=1)
    //   NimBLE: GAP update_params: update already in progress; conn_handle=0x0001
    //   W BLE: Connection param update request failed to send, rc=2
    //
    // The OC won that race, but had it lost, the idle link would have stayed at
    // 30 ms and thrown away most of the power saving. Take ownership instead of
    // relying on who gets there first.
    ble_app.setAutoConnParams(false);

    // One BLE status line a minute: connected, advertising and in which phase, or
    // NOT ADVERTISING and why (BleAdvStatus.h). The rocket has gone missing over
    // BLE with no central connected, and a reset clears whatever caused it; with
    // this line any console capture shows the state as it stands.
    ble_app.setStatusLogPeriod(60000);

    // #541: must run BEFORE ble_app.begin() — the BT controller samples the
    // RTC slow-clock source once at init to choose its low-power clock.
    // #1715: not on a restore boot. A restore boot is a warm reset, where #541
    // saw the crystal fail, and the retry can hold setup up to 2 s while arm
    // consent waits on it. That boot never enters light sleep (only setup's
    // cold-boot branch calls enterLowPowerMode()), so the crystal buys it
    // nothing: BT's low-power clock falls back to the main crystal, as it does
    // when the retry fails.
    if (!restore_boot)
    {
        retry32kCrystal();
    }
#if defined(CONFIG_RTC_CLK_SRC_EXT_CRYS)
    else if (rtc_clk_slow_src_get() != SOC_RTC_SLOW_CLK_SRC_XTAL32K)
    {
        ESP_LOGW("PWR", "#1715: restore boot -- the 32k crystal failed at boot; "
                        "not retrying it (BT low-power clock on the main crystal "
                        "this boot, which runs no light sleep)");
    }
#endif

    // #2157: the owner code. This board takes the radio mark of the network it
    // is on. And a battery that was just connected lets a new owner in for two
    // minutes, but not with the flight computer on: a board that restored a
    // flight above is in one.
    ble_app.setTakesRadioMark(true);
    if (esp_reset_reason() == ESP_RST_POWERON && !pwr_pin_on) ble_app.openTakeBack();

    // Only BLE starts at boot — everything else is behind PWR_PIN
    if (!ble_app.begin())
    {
        ESP_LOGE("BLE", "BLE app interface failed to start");
    }
    // Relay target==1 (Flight Computer) OTA to the FC over I2C (#8 Phase 4).
    ble_app.setOtaRelayDelegate(ocOtaRelayBegin, ocOtaRelayFinish, ocOtaRelayAbort,
                                ocOtaRelayData, nullptr);
    // #1106, #2157: no update while the FC reports INFLIGHT or the arm line is up.
    ble_app.setOtaVetoCallback(ocOtaVeto, nullptr);

    if (boot_rail_restored || boot_token_restore)
    {
        // #1176: a token restore takes the same path as a #825 rail restore —
        // the rail is up, the FC is booting, and the peripheral bring-up must
        // be DEFERRED to the loop core for the same GDMA/interrupt-affinity
        // reason. Stamp the restore time so the split-brain guard has a floor
        // to measure against.
        if (boot_token_restore) boot_token_restore_ms = millis();
        // #825: the rail came back up at the top of setup. Stay OUT of
        // low-power mode — the FC is running — but DEFER the cmd-8 power-ON
        // side effects (initPeripherals etc.) to the first loop_oc iteration:
        // loop_oc is pinned to core 1, where every other initPeripherals call
        // runs, and the I2S RX GDMA / LoRa interrupts are allocated on the
        // calling core. Running them here (setup_oc = core 0 = the BT core)
        // would park the ~3 ms-cadence I2S ISR against the BLE stack for the
        // rest of the resumed flight.
        boot_rail_restore_init_pending = true;
        // #825: the restored FC may still be mid-recording — our reset wiped
        // the commanded camera state, so the explicit-state dedup must not
        // trust it until the first command re-synchronizes it.
        camera_state_known = false;
        last_stats_ms = millis();
        ESP_LOGW("OC", "OutComputer ready (FC rail RESTORED after reset — "
                       "peripheral re-init deferred to the loop task).");
    }
    else
    {
        // Enter low-power mode: 80 MHz, DFS to 40 MHz when idle
        enterLowPowerMode();

        last_stats_ms = millis();
        ESP_LOGI("OC", "OutComputer ready (PWR_PIN OFF, waiting for power-on command).");
    }
}

// ==========================================================================
// SECTION: Main loop
// ==========================================================================
// ============================================================================
// loop_oc stall instrumentation (#90 follow-up — periodic 745 ms Core-1 stall)
// ============================================================================
// Bench analysis showed all six sensor streams freezing for ~745 ms every
// ~15 s with the Core-1 sensor pipeline resuming within 5 ms across streams
// — a single Core-1 blocker preempting the I2S parser long enough to
// overflow the DMA ring.  These macros log any blocking call inside loop_oc
// (or the LoRa internals) that exceeds LOOP_STALL_THRESHOLD_US so the next
// bench run names the offending op directly.  Modeled on the existing
// LFS_TIMING / STALL_THRESHOLD_US instrumentation in TR_LogToFlash.cpp.
static constexpr int64_t LOOP_STALL_THRESHOLD_US = 100'000;  // 100 ms

// Idle (FC-off / low-power) loop period.  loop_oc drains ONE BLE command per
// iteration via ble_app.getCommand().  This used to be a correctness
// constraint: the BLE command buffer was a single slot, so a loop slower than
// the ~60-90 ms connect-time command spacing let a burst overwrite itself —
// the root cause of #221 (was delay(1000)).  #517 gave that buffer depth, so a
// burst now queues instead of collapsing and correctness no longer rides on the
// loop period.  20 ms stays for RESPONSIVENESS (a 16-deep ring still drains one
// command per pass, and in-loop connection setup lagged up to 1 s at delay(1000)),
// with negligible power cost — light sleep is disabled while BLE is on, so the
// CPU idles at 40 MHz either way.
static constexpr uint32_t IDLE_LOOP_DELAY_MS = 20;

#define LOOP_STALL_INSTR(name, expr) do {                                       \
    const int64_t _stall_t0_ = esp_timer_get_time();                            \
    expr;                                                                       \
    const int64_t _stall_dt_ = esp_timer_get_time() - _stall_t0_;               \
    if (_stall_dt_ > LOOP_STALL_THRESHOLD_US) {                                 \
        ESP_LOGW("LOOP_STALL", "%s took %lld us", (name), (long long)_stall_dt_); \
    }                                                                           \
} while (0)

// True when the FC reports its camera engaged (recording, stopping or powered)
// and that report is recent.  An FC that has gone silent — dead, rebooting, or
// on firmware too old to send FC_STATUS_MSG — gives no reason to wait.
static bool fcCameraEngagedNow()
{
    return fc_camera_engaged_prev && (millis() - fc_status_last_ms) < 1500U;
}

// Longest a power-off or an OTA reboot waits for the FC to close the camera's
// file.  Both drop the FC rail, which is a hard power cut to the camera.  The
// FC's GoPro stop can be held up to 3 s after a fresh start press, then keeps
// the gate up until the camera is off its recording draw, at least 15 s after
// the last press and at most 35 s from the stop (a RunCam needs ~5.5 s), plus
// the command's trip through the FC dispatch queue.  Shared with the FC, which
// static_asserts its stops fit (RocketComputerTypes.h).
static constexpr uint32_t POWER_OFF_CAMERA_WAIT_MS = CAMERA_CLOSE_WAIT_MS;

// A cmd-8 power-off waiting on the camera (see the cmd-8 handler).
static bool     power_off_after_camera          = false;
static uint32_t power_off_after_camera_since_ms = 0;

// The cmd-8 power-off itself: drop the rail, park storage and pins, and reset.
// Does not return.  The camera must already be stopped (cmd-8 handler).
static void executePowerOff()
{
    pwr_pin_on = false;
    // Power off: drop the FC rail and reset the OC.
    //
    // Surgically tearing down each peripheral on power-off
    // (I2S DMA + APB lock, SPI bus, I2C master+slave bus,
    // logger flush task, LittleFS, NAND/MRAM driver state,
    // dedup filter prev_ts, BLE connection) is error-prone
    // and leaves residual state that breaks the next
    // power-on cycle (#9 — observed: I2S APB lock held,
    // i2c_new_slave_device fails because bus is still
    // acquired, dedup drops every post-reset frame). A
    // clean reset gets us to the same idle state as cold
    // boot (~16 mA baseline, BLE advertising, all driver
    // state freshly initialised).
    //
    // The iOS app already handles the brief disconnect /
    // reconnect because the existing brownout-on-power-on
    // hardware quirk exercises the same recovery path.
    ESP_LOGI("PWR", "Power off: resetting OC for clean idle state (#9)...");
    // #825: mark this restart as the DELIBERATE power-off so the
    // boot-time re-assert stands down — boot-time rail-LOW is
    // load-bearing for this flow (the reset IS the power-off).
    // #1176: the operator is deliberately powering down, so any
    // flight is over as far as recovery is concerned. Clear the
    // token BEFORE the reboot that implements the power-off, or
    // the next boot would restore the rail the operator just
    // asked to drop.
    if (token_nvs_ok)
    {
        FlightToken t = {};
        t.state = FlightTokenPolicy::kTokNone;
        if (!tokenWrite(t))
            ESP_LOGE("PWR", "#1176: token clear at power-off FAILED");
    }
    rail_rtc = {kRailRtcMagic, 0, 1, 0};

    // Drop the rail, and get the log onto the NAND before the reset (#834 item
    // 2). Which comes first is a board fact (power_off_policy.h):
    //   * NAND on the always-on +3V3 (every Mantis, the legacy boards): the log
    //     AFTER the rail drop on purpose — the wait doubles as rail-discharge
    //     time (PWR_PIN is already LOW) and the FC's frame source is gone.
    //   * NAND on the switched rail (the Beetle): the log first, or the drop
    //     cuts the NAND's power with the flight still open.
    // Both come BEFORE the GPIO teardown below, because gpio_reset_pin()
    // detaches the pads from the SPI matrix, after which no NAND command can
    // complete.
    if constexpr (config::NAND_ON_SWITCHED_RAIL && config::ARM_CONSENT_PIN >= 0)
    {
        // The FC keeps running while the log closes, and this task, the only
        // one that lowers consent, does not come back. Take it back now: a
        // fire-test window still open would otherwise stay open until the reset.
        arm_consent_fire_test = {};
        armConsentApplyPin(false);
    }
    for (const PowerOffPolicy::Step step : PowerOffPolicy::steps(config::NAND_ON_SWITCHED_RAIL))
    {
        if (step == PowerOffPolicy::Step::CloseLog)
        {
            quiesceStorageForRestart("power-off");
            continue;
        }
        digitalWrite(config::PWR_PIN, LOW);
        if (config::GPS_PWR_PIN >= 0)
        {
            digitalWrite(config::GPS_PWR_PIN, LOW);  // drop GNSS rail in lockstep
        }
    }

    // Prevent back-feed into peripherals whose VCC is about to
    // disappear: current from the still-powered OC side through a
    // peripheral's input ESD diode into its dead rail shows up as
    // steady draw on the OC's input. gpio_reset_pin detaches the
    // pad from any peripheral-matrix routing left over from
    // initPeripherals(); gpio_set_level(0) holds it LOW for the
    // brief window before the reset. Post-reset IOs default to
    // high-Z, which is also fine — high-Z is not a back-feed
    // source. (#9)
    //
    // #834 item 2: this list used to name "LoRa, NAND, MRAM" and
    // lead with the SPI bus. Every part of that was wrong for the
    // V9, verified against the KiCad netlist:
    //   * U11 (GD5F2GQ5UE SPI NAND — "the flash") has VCC on +3V3,
    //     generated by U18 (TPS62152) whose EN is tied to its own
    //     AVIN: ALWAYS ON. It never loses power here, so there is
    //     no dead rail to protect — and SPI_MISO is an output U11
    //     DRIVES, so forcing the pad low was a push-pull fight with
    //     a live chip. (Same reason the FC's I2S pins were moved to
    //     the high-Z list below.)
    //   * There is no MRAM on V9/V10 at all (#822) — MRAM_CS is -1.
    //   * The switched rail V_MCU_SWTCH (U30) feeds the FC (U17)
    //     and its sensors (U2/U3/U4/U20), none of which are here.
    //   * LoRa is NOT on V_MCU_SWTCH: it is a J5 daughterboard fed
    //     from VBATT through U29, enabled by LoRa_ACT, and talks
    //     over UART — so the pins that genuinely need this are
    //     LORA_UART_TX/RX, which the old list omitted entirely
    //     while listing V7-only SPI-LoRa constants that are all -1
    //     here and skipped. On V9 the loop therefore did nothing
    //     except fight the flash.
    // (There is no TPS22918 on this board either; the load
    // switches are U29/U30 TPS22810 and U26/U28 TPS22811.)
    //
    // The Beetle is the opposite: U11 and its SPI radio (U16) are both
    // on V_MCU_SWTCH, so the bus, both chip selects and the radio's
    // receive enable are driven low there, and SPI_MISO, which the
    // dead parts no longer drive, is left high-Z.
    //
    // Split by direction: OC OUTPUTS into a soon-dead peripheral
    // get driven LOW; anything the peripheral drives is left
    // high-Z so we never contend with a still-powered part.
    // LORA_ACT_PIN first: it is U29's enable, so dropping it is
    // what actually removes the daughterboard's VBATT rail.
    // Driving LORA_UART_TX low while the module is still powered
    // would just hold a break condition on a live receiver; the
    // back-feed this list exists to prevent only becomes possible
    // once the rail is gone.
    static constexpr auto kSwitchedRailPins = PowerOffPolicy::drivenLowPins<config>();
    // I2S signals from the FC (slave RX on the OC) are handled
    // separately: they are FC OUTPUTS, and since #848 the FC can
    // legitimately still be POWERED here (its P4_EN_HOLD latch
    // during a sim/flight means dropping PWR_PIN no longer cuts
    // its rail). Driving a live I2S bit clock hard LOW for the
    // 100 ms below would be a sustained push-pull drive fight.
    // gpio_reset_pin leaves them high-Z inputs — per the comment
    // above, high-Z is not a back-feed source, which was the only
    // reason these were ever in the driven-LOW list (#9).
    // #834 item 2: the LoRa lines the DAUGHTERBOARD drives join
    // them, for the same reason — and so do the flash's, which are
    // simply left alone on those boards: U11 stays powered, and the quiesce
    // above has parked the SPI mutex with CS HIGH and no byte on
    // the wire. (The park takes the mutex; it does NOT tear down
    // the SPI driver — see TR_LogToFlash::parkSpiBusForReset. It
    // does not need to: nothing can start a transaction while the
    // bus is parked.)
    static const gpio_num_t kHighZPins[] = {
        (gpio_num_t)config::I2S_BCLK_PIN,
        (gpio_num_t)config::I2S_WS_PIN,
        (gpio_num_t)config::I2S_DIN_PIN,
        (gpio_num_t)config::I2S_FSYNC_PIN,
        (gpio_num_t)config::LORA_UART_RX_PIN,  // J5 -> OC
        (gpio_num_t)config::LORA_SPI_MISO,     // an SPI radio (the NAND's MISO too on the Beetle)
        (gpio_num_t)config::LORA_DIO1_PIN,
        (gpio_num_t)config::LORA_BUSY_PIN,
    };
    for (const int pin_no : kSwitchedRailPins) {
        if (pin_no < 0) continue;  // peripheral absent on this board (#411)
        const gpio_num_t pin = (gpio_num_t)pin_no;
        gpio_reset_pin(pin);
        gpio_set_direction(pin, GPIO_MODE_OUTPUT);
        gpio_set_pull_mode(pin, GPIO_FLOATING);
        gpio_set_level(pin, 0);
    }
    for (gpio_num_t pin : kHighZPins) {
        if ((int)pin < 0) continue;
        gpio_reset_pin(pin);
        // gpio_reset_pin() ENABLES the internal pull-up, so on its
        // own it does not give the high-Z this list promises — a
        // ~45 kOhm pull to 3V3 still injects into an unpowered
        // peripheral, and still fights a live driver. Float it.
        gpio_set_pull_mode(pin, GPIO_FLOATING);
    }

    vTaskDelay(pdMS_TO_TICKS(100));   // let rail drop, caps discharge
    esp_restart();
    // not reached
}

// Switch this board off to save a nearly empty LiPo (pack_sleep_policy.h): deep
// sleep with nothing set to wake it. Only the battery, and USB where it is
// plugged in, coming off and on again brings it back, as a cold boot. The rail
// is already down, so the log is closed and the flight computer is off. Does
// not return.
static void enterPackSleep(float volts)
{
    ESP_LOGE("PWR", "LiPo at %.2f V, under %.1f V, and nobody is using this board: switching it off to "
                    "save the pack. Unplug the battery and plug in a charged one to go on",
             (double)volts, (double)PackSleep::kSleepBelowV);
    prefs.begin("battery", false);
    prefs.putUChar("slept", 1);
    prefs.end();
    // The current monitor stays on its supply and draws more than this chip
    // does asleep. Mode 0 of its configuration register: power-down.
    if (ina230_ok) ina230.writeRegister(INA230_Reg::CONFIGURATION, 0x0000);

    // Every pad keeps its level in deep sleep, so the rail's enable stays low
    // and does not float; the same for the other enables. Power coming back
    // releases them.
    digitalWrite(config::PWR_PIN, LOW);
    for (const int pin : {config::PWR_PIN, config::GPS_PWR_PIN, config::ARM_CONSENT_PIN})
        if (pin >= 0) gpio_hold_en((gpio_num_t)pin);
    gpio_deep_sleep_hold_en();
    esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);
    vTaskDelay(pdMS_TO_TICKS(100));   // the log line above
    esp_deep_sleep_start();
}

// Every pass with the rail off (loop_oc).
static void servicePackSleep()
{
    if constexpr (PackSleep::boardNeedsIt(config::PACK_OFF_V))
    {
        PackSleep::Inputs in;
        in.lipo          = cfg_battery_type == battery::LIPO;
        in.rail_on       = pwr_pin_on;
        in.consent_up    = arm_consent_pin_level;
        in.flight_open   = boot_token_valid && boot_token.state == FlightTokenPolicy::kTokInflight;
        in.phone         = ble_app.isConnected();
        in.usb           = usb_serial_jtag_is_connected();
        in.updating      = ble_app.isOtaActive() || g_ota_pending_verify;
        in.volts_valid   = latest_power_valid;
        in.volts         = latest_power_bus_v;
        in.since_boot_ms = esp_timer_get_time() / 1000;
        if (PackSleep::due(pack_sleep_watch, in)) enterPackSleep(in.volts);
    }
}

// The OTA reboot's camera hold (loop_oc): on the first due pass with the FC
// reporting its camera engaged, send it a stop; then hold until the FC reports
// the camera off or POWER_OFF_CAMERA_WAIT_MS runs out.
static bool     ota_camera_hold          = false;  // cleared when no reboot is due
static uint32_t ota_camera_hold_since_ms = 0;
static bool cameraCloseHeld()
{
    return power_off_after_camera || ota_camera_hold;
}
static bool holdOtaRestartForCamera()
{
    if (!ota_camera_hold)
    {
        if (!fcCameraEngagedNow()) return false;
        ota_camera_hold = true;
        ota_camera_hold_since_ms = millis();
        camera_recording_requested = false;
        camera_state_known = true;
        setPendingCommand(CAMERA_STOP);
        ESP_LOGW("OC", "OTA: reboot held — camera is on; stopping it so its file "
                       "closes before the rail drops (up to %lu s)",
                 (unsigned long)(POWER_OFF_CAMERA_WAIT_MS / 1000U));
        return true;
    }
    const uint32_t waited = millis() - ota_camera_hold_since_ms;
    if (fcCameraEngagedNow() && waited < POWER_OFF_CAMERA_WAIT_MS) return true;
    ESP_LOGI("OC", "OTA: camera %s after %lu ms — rebooting",
             fcCameraEngagedNow() ? "STILL ON" : "off", (unsigned long)waited);
    return false;
}

// Finish a deferred power-off once the FC reports the camera off, or at the
// bound.  A power-on in the meantime cancels it (cmd-8 handler), and it is
// re-checked against the in-flight rule a fresh power-off gets.
static void servicePowerOffAfterCamera()
{
    if (!power_off_after_camera) return;
    const uint32_t waited = millis() - power_off_after_camera_since_ms;
    const bool engaged = fcCameraEngagedNow();
    if (engaged && waited < POWER_OFF_CAMERA_WAIT_MS) return;
    power_off_after_camera = false;
    const InflightHold hold = inflightHold();
    if (hold.refuse || hold.restore_wait)   // #1723: a restore boot not yet heard from the FC
    {
        ESP_LOGW("PWR", "Deferred power off CANCELLED: rocket is INFLIGHT");
        return;
    }
    if (engaged)
        ESP_LOGW("PWR", "Camera still on after %lu ms — powering off anyway",
                 (unsigned long)waited);
    else
        ESP_LOGI("PWR", "Camera off after %lu ms — powering off",
                 (unsigned long)waited);
    executePowerOff();
}

static void loop_oc()
{
    // #825: one-shot completion of a boot rail restore, on THIS task/core
    // (core 1) so the I2S RX GDMA and LoRa interrupts land where every other
    // initPeripherals() call puts them. The rail has been up since the top of
    // setup_oc. A restore boot no longer spends setup's 500 ms boot delay
    // (#1715), so on a token restore that can be less than the cmd-8 path's
    // 500 ms settle; nothing here needs it, since PWR_PIN is the FC's enable
    // and these are the OC's own peripherals.
    if (boot_rail_restore_init_pending)
    {
        boot_rail_restore_init_pending = false;
        vTaskDelay(1);  // feed watchdog before long init
        initPeripherals(/*restore_boot=*/true);   // #1715: the radio after the FC's word
        if (ina230_ok) ina230ConfigureForRailOn();
        // #1129: the budget is NOT cleared here any more.
        //
        // This block is the first loop_oc pass, right after initPeripherals()
        // — the OC has been up for roughly its own init (a restore boot skips
        // the boot delay, #1715), and the FC is still inside setup_fc. The
        // load this budget exists to bound is the FC's: GPS_ACT and
        // servo_control.wiggle() come later in the FC's own setup, and the
        // FC's comment puts the wiggle alone at 4.2 s. Clearing here meant
        // every brownout restarted from zero, so
        // shouldRestore() kept saying yes and the stand-down branch was
        // unreachable: a sagging pack cycled the FC rail forever instead of
        // settling into the stable rail-off idle the bound exists to restore.
        //
        // Cleared from the loop instead, once the FC has actually been heard
        // from under that load — see RailRestorePolicy::restoreProven.
        ESP_LOGW("OC", "FC rail restore complete — peripherals re-initialized "
                       "on the loop core, telemetry resuming. Retry budget "
                       "stays at %u until the FC is heard from under load "
                       "(#1129).", (unsigned)rail_rtc.restore_attempts);
    }

    // #1129: hand back a fresh retry budget only once the FC has been heard
    // from under the restored load. One-shot per boot — the counter is in RTC
    // memory and this writes it, so it must not run every pass.
    {
        static bool restore_budget_cleared = false;
        if (!restore_budget_cleared &&
            RailRestorePolicy::restoreProven(boot_rail_restored,
                                             latest_non_sensor_valid,
                                             (uint32_t)millis()))
        {
            restore_budget_cleared = true;
            rail_rtc.restore_attempts = 0;
            ESP_LOGW("OC", "FC rail restore PROVEN — the FC is sending frames "
                           "with GNSS and servos powered; retry budget reset "
                           "(#1129)");
        }
    }

    // #846: a boot-re-seeded snapshot is marked consumed only after the FC has
    // actually been served it — writing the marker at seed time would burn the
    // flight's one chance if another reset wiped the RAM cache before the ask.
    // Done here (loop context) so the NVS write never lands in the I2C ingress
    // path that serves the frame.
    if (snapshot_seed_pending_mark && snapshot_served)
    {
        snapshot_seed_pending_mark = false;
        Preferences rp;
        if (rp.begin("snaprec", false))
        {
            rp.putUInt("done_id", snapshot_seed_id);
            rp.putUInt("done_by", snapshot_seed_bytes);
            rp.end();
            ESP_LOGI("FLIGHTLOG", "#846: re-seeded snapshot consumed by the FC "
                     "— flight %lu marked evaluated",
                     (unsigned long)snapshot_seed_id);
        }
    }
    // #1717: the same for the cut-off flight found before the deferred scan,
    // whether its tail or the newer RTC copy was the frame served.
    if (orphan_seed_pending_mark && snapshot_served)
    {
        orphan_seed_pending_mark = false;
        Preferences rp;
        if (rp.begin("snaprec", false))
        {
            rp.putUInt("or_id", orphan_seed_id.flight_id);
            rp.putUInt("or_blk", orphan_seed_id.start_block);
            rp.putUInt("or_seq", orphan_seed_id.last_seq);
            rp.end();
            ESP_LOGI("FLIGHTLOG", "#1717: the FC was served — cut-off flight %lu "
                     "marked evaluated",
                     (unsigned long)orphan_seed_id.flight_id);
        }
    }

    // Serial debug console removed (was Arduino Serial.available/read).
    // Use ESP-IDF console component or BLE commands for debug interaction.
    const int64_t _loop_oc_t0 = esp_timer_get_time();

    // Preemption catch: wall time spent OUTSIDE this function, measured from
    // the previous iteration's exit to this one's entry.  The catch-all below
    // times the body only, so it is structurally blind to the case where
    // oc_loop passes its body-end timer, yields at vTaskDelay(1), and then a
    // higher-priority Core-1 task (the I2S parser at prio 6, NimBLE, an IRQ)
    // holds the core for a long stretch before oc_loop is scheduled again.
    // That window looks like a clean loop from inside the body but still gaps
    // every stream the loop feeds.
    //
    // Measured exit→entry, not entry→entry, so a slow body is reported once by
    // the catch-all rather than twice.  Nominal gap is the ~1 ms vTaskDelay(1)
    // (CONFIG_FREERTOS_HZ=1000) in both active and idle mode — the 20 ms
    // IDLE_LOOP_DELAY_MS sleep happens inside the body — so at a 100 ms
    // threshold this only fires on a genuine multi-tick deschedule.
    static int64_t _loop_oc_last_exit_us = 0;
    if (_loop_oc_last_exit_us != 0) {
        const int64_t _preempt_dt = _loop_oc_t0 - _loop_oc_last_exit_us;
        if (_preempt_dt > LOOP_STALL_THRESHOLD_US) {
            ESP_LOGW("LOOP_STALL",
                     "loop_oc off-core %lld us between iterations (preempted)",
                     (long long)_preempt_dt);
        }
    }

    // A one-shot the FC has not come for goes on time, every pass, even when
    // no poll comes: from the queue, and from the answer staged for it.
    retireLateCommands();
    takeBackLateCommand();

    // Arm consent (arm_consent_policy.h), every pass: the flight hold follows
    // the FC's reported state within one pass, and a fire-test window closes
    // on time. Outside the pwr_pin_on gate so consent can drop whatever the
    // rail is doing.
    serviceArmConsent();

    // #1715: a restore boot's deferred radio bring-up, once the FC has been
    // heard. Consent is serviced again first: the parser task can land the
    // FC's first frame between the call above and here, and the probe below
    // holds this task for up to 2.5 s.
    if (lora_radio_deferred &&
        RestoreRadioDefer::due(latest_non_sensor_valid,
                               millis() - lora_radio_deferred_since_ms))
    {
        lora_radio_deferred = false;
        serviceArmConsent();
        ESP_LOGW("PWR", "#1715: restore boot -- %s at %lu ms, state %d; LoRa radio up now",
                 latest_non_sensor_valid ? "FC heard" : "FC still silent",
                 (unsigned long)millis(), (int)latest_rocket_state);
        initLoRaRadio();
    }

    // #398 item 3: drain one paced config-readback frame (if any) per pass.
    // Outside the pwr_pin_on gate so connect-time readback (low-power mode)
    // drains too. Replaces the old inline delay(50) chain in sendCurrentConfig.
    serviceConfigReadbackQueue();

    // --- Active mode: FlightComputer + sensors powered on ---
    if (pwr_pin_on)
    {
        // Phase 4 Layer 3: service the I2S direction flip for an FC OTA image
        // pump. Done here (not in the BLE/parser task) so all i2s_stream
        // lifecycle calls live in one place. After READY we wait for the FC's
        // I2S TX to go quiet — proof it has flipped to slave RX and released
        // BCLK — before we flip to master TX, so the two never drive BCLK at
        // once. (The FC idle-fills until it flips, so quiet == flipped.)
        if (oc_ota_await_flip && !oc_ota_tx_mode)
        {
            const uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
            // #1142 item 4: the RAW callback count, not the ingest-gated one.
            // The question here is "is the FC still driving BCLK", and a DMA
            // callback fires whether or not we push the frame on. The gated
            // counter freezes whenever the OC pauses its own ingest — a BLE
            // log download, flash churn — which made a busy OC look exactly
            // like a quiet FC and could flip us to master TX while the FC was
            // still clocking. Both ends driving BCLK is the contention this
            // wait exists to prevent.
            if (dma_cb_raw_count != oc_ota_silence_ref_count)
            {
                oc_ota_silence_ref_count = dma_cb_raw_count;   // still clocking — reset timer
                oc_ota_silence_since_ms  = now_ms;
            }
            else if ((now_ms - oc_ota_silence_since_ms) >= OTA_FLIP_SILENCE_MS)
            {
                oc_ota_await_flip = false;
                ocFlipToTx();                              // FC is quiet → safe to drive
                // Don't release "ready" yet: the FC's slave RX needs a few ms to
                // lock onto the just-started master BCLK. Offset 0 pumped before
                // then is lost and the forward-only receiver never recovers
                // (bench: frames_ok=0, every frame "gap"). Start a warmup window —
                // the feeder idle-fills (BCLK live) so RX can lock; the gate below
                // releases the app once it has. #15.
                if (oc_ota_tx_mode)
                    oc_ota_warmup_since_ms = now_ms;
            }
        }
        // Post-flip RX warmup gate: hold the app's "ready" until the FC slave RX
        // has had time to lock onto BCLK (feeder idle-filling meanwhile), so the
        // first real image frame (offset 0) lands. (Held since READY so the app
        // can't drop offset 0 into a not-yet-locked link.) #8 Phase 4 / #15.
        if (oc_ota_tx_mode && oc_ota_relay_ready_pending && oc_ota_warmup_since_ms != 0)
        {
            const uint32_t warm_now_ms = (uint32_t)(esp_timer_get_time() / 1000);
            if ((warm_now_ms - oc_ota_warmup_since_ms) >= OTA_RX_WARMUP_MS)
            {
                oc_ota_relay_ready_pending = false;
                oc_ota_warmup_since_ms     = 0;
                // #834 item 7: arm the stall watchdog only now. Before "ready"
                // the silence is deliberate (the warmup window idle-fills so the
                // FC's slave RX can lock onto BCLK), so arming earlier would
                // abort every OTA.
                oc_ota_last_chunk_ms = warm_now_ms;
                ble_app.relayFcOtaStatus("ready", nullptr, 0, false);
            }
        }
        // Deferred I2C slave init: wait for I2S DMA activity confirming
        // the FC is alive before enabling the slave on the bus.
        if (!i2c_slave_initialized && dma_cb_count > 50)
        {
            initI2CSlave();
        }

        // Sim now runs on FlightComputer — I2C data always flows normally
        // Skip during blocking flash ops (file list/delete/download) to avoid
        // stalling the I2C slave response and causing FC timeout storms.
        if (i2c_slave_initialized && !flash_op_active)
            LOOP_STALL_INSTR("serviceI2CIngress", serviceI2CIngress());

        // Launch-triggered logging: start when NSF_LAUNCH appears in NonSensorData
        {
            static bool prev_ns_launch = false;
            // #317: once the vehicle has reported LANDED, refuse to start a new
            // flight log until a reboot. Post-flight ground handling can re-trip
            // the FC launch-detect and would otherwise open a bogus session that
            // only closes on power-off (-> a junk recovered_*.bin full of ground
            // data).
            //
            // #1235 item 5: the lockout is file-scope now (oc_landed_lockout,
            // stepped in processFrame) so the PRELAUNCH pre-create is under the
            // same gate, and it no longer clears on ANY departure from LANDED —
            // "the FC only leaves LANDED on a sim re-arm" was wrong, because an
            // FC-only reset clears its RAM lockout and walks back to PRELAUNCH
            // with the OC still up. It clears only on a demonstrable sim re-arm;
            // landed_lockout_policy.h has the rule. prev_rs_lockout stays: the
            // #1176 token writes below key on its edges.
            static RocketState prev_rs_lockout = INITIALIZATION;
            // ── #1176 flight-token write sites ──────────────────────────
            // All on loop_oc, never in the I2S parser task or an ISR: the
            // measured core-1 stall that moved the flightlog bitmap off NVS
            // is the precedent (see initPeripherals).
            {
                // W1 — ARMED, on reaching PRELAUNCH. A pad state; it never
                // auto-restores, it only marks that a session was set up.
                // #1659: then make room for W2 on the active NVS page, so the
                // launch-edge write never pays for a sector erase in the boost.
                if (latest_rocket_state == PRELAUNCH &&
                    prev_rs_lockout != PRELAUNCH && token_nvs_ok)
                {
                    if (!tokenSetState(FlightTokenPolicy::kTokArmed, false, nullptr))
                        ESP_LOGE("PWR", "#1176: ARMED token write FAILED");
                    else
                        tokenTurnPageForFlight();
                }
                // W2 — INFLIGHT, on every launch edge (#1714).
                //
                // Keyed on the FC's state edges, NOT the NSF_LAUNCH rising
                // edge, and that is load-bearing: a restored flight enters
                // INFLIGHT with no PRELAUNCH behind it, and a write there would
                // refill its own restore budget (the write zeroes the count).
                // Until #1714 the edge was PRELAUNCH -> INFLIGHT alone, so the
                // FC's launches from READY (#382), INITIALIZATION (a dead
                // barometer) and MAG_CALIBRATION wrote no token, and an OC
                // reset that read as a power-on left the OC idle for the rest
                // of the flight. Now PRELAUNCH, READY and MAG_CALIBRATION ->
                // INFLIGHT always write (a restored FC never reports those
                // first), and INITIALIZATION -> INFLIGHT, which a restore also
                // reads as, writes only over a token that is not INFLIGHT
                // already (the flush task reads it first), and never on a boot
                // the token powered. token_launch_edge_policy.h has the table.
                //
                // Only the RAM staging happens here. The blob write runs on the
                // Core-0 flush task so the single in-flight flash write never
                // lands in a latency-critical path.
                const TokenLaunchEdge::Stamp w2_stamp =
                    TokenLaunchEdge::onEdge(prev_rs_lockout, latest_rocket_state,
                                            boot_token_powered);
                if (w2_stamp != TokenLaunchEdge::Stamp::None && token_nvs_ok)
                {
                    portENTER_CRITICAL(&token_pending_mux);
                    if (snapshot_cache_valid)
                    {
                        memcpy(token_pending_frame, snapshot_cache, kSnapFrameLen);
                        token_pending_have_frame = true;
                    }
                    else
                    {
                        token_pending_have_frame = false;
                    }
                    token_pending_stamp = w2_stamp;
                    portEXIT_CRITICAL(&token_pending_mux);
                    token_inflight_write_pending = true;
                }
                // W4 — clear on LANDED, the primary retirement. Refutation of a
                // stale restore reaches LANDED too, so a wrongly-restored board
                // retires its own token after ONE restore; that is what lets
                // the attempt budget be generous about genuine repeated power
                // loss in the air.
                if (latest_rocket_state == LANDED &&
                    prev_rs_lockout != LANDED && token_nvs_ok)
                {
                    FlightToken t = {};
                    t.state = FlightTokenPolicy::kTokNone;
                    t.attempts = 0;
                    if (tokenWrite(t))
                        ESP_LOGI("PWR", "#1176: flight token cleared at LANDED");
                    else
                        ESP_LOGE("PWR", "#1176: token clear at LANDED FAILED");
                }
                // Split-brain guard: a token-driven restore whose FC reports a
                // non-INFLIGHT state was a stale restore, so retire the token.
                // Floored at kTokenClearFloorMs because the FC reports
                // INITIALIZATION while it is still deciding, and clearing on
                // that would destroy the record it is in the middle of asking
                // for. Clears the TOKEN ONLY — never the MRAM slot.
                if (boot_token_restore && token_nvs_ok &&
                    latest_non_sensor_valid &&
                    latest_rocket_state != INFLIGHT &&
                    (uint32_t)(millis() - boot_token_restore_ms) > kTokenClearFloorMs)
                {
                    FlightToken t = {};
                    t.state = FlightTokenPolicy::kTokNone;
                    if (tokenWrite(t))
                    {
                        boot_token_restore = false;   // one-shot
                        ESP_LOGW("PWR", "#1176: token retired — the restored FC "
                                        "reports state %u, not INFLIGHT",
                                 (unsigned)latest_rocket_state);
                    }
                }
                // #1781: a sim that the operator stopped, or that the landing
                // hold gave up, drops the FC to READY with W2's INFLIGHT token
                // still in place, and W4 never runs. Clear it at that READY,
                // once W2's write is out of the way, so a pack pulled before
                // the next PRELAUNCH does not make the next connect power the
                // FC on. sim_token_retire_policy.h has the rule.
                static SimTokenRetire::State sim_token_retire;
                if (token_nvs_ok)
                {
                    SimTokenRetire::step(sim_token_retire, latest_rocket_state,
                                         arm_consent_inflight_is_sim);
                    const SimTokenRetire::Outcome o = SimTokenRetire::service(
                        sim_token_retire, [] { return tokenInflightWriteSettled(); },
                        [] {
                            FlightToken t = {};
                            t.state = FlightTokenPolicy::kTokNone;
                            t.attempts = 0;
                            return tokenWrite(t);
                        });
                    if (o == SimTokenRetire::Outcome::Cleared)
                        ESP_LOGI("PWR", "#1781: flight token cleared — the sim "
                                        "ended without LANDED");
                    else if (o == SimTokenRetire::Outcome::Failed)
                        ESP_LOGE("PWR", "#1781: token clear after the sim FAILED "
                                        "— the next pack connect may power the FC on");
                }
            }

            // #1176 step 6: report the override's real OUTCOME rather than the
            // fact that it was queued. The OC->FC channel has no
            // acknowledgement at all, and the FC refuses unless the vehicle is
            // demonstrably still, so "sent" proves nothing. Success is the FC
            // actually reaching LANDED.
            if (recovery_end_req_ms != 0)
            {
                if (latest_rocket_state == LANDED)
                {
                    recovery_end_req_ms = 0;
                    ESP_LOGW("OC", "#1176: the FC ended the restored flight — "
                                   "power-cycle for a normal session");
                    ble_app.sendRecoveryEndResult(3);
                }
                else if ((uint32_t)(millis() - recovery_end_req_ms) > 5000U)
                {
                    recovery_end_req_ms = 0;
                    ESP_LOGE("OC", "#1176: the FC did NOT end the restored flight "
                                   "— it refused, or the command was never "
                                   "delivered. Nothing was changed.");
                    ble_app.sendRecoveryEndResult(4);
                }
            }

            prev_rs_lockout = latest_rocket_state;
            const bool ns_launch = latest_non_sensor_valid &&
                                   nsFlagSet(latest_non_sensor.flags, NSF_LAUNCH);
            if (ns_launch && !prev_ns_launch && !oc_landed_lockout.locked)
            {
                // Mirror the cmd 23 lifecycle so a launch detected without a
                // prior PRELAUNCH transition still gets a flightlog flight
                // and an opened sink session. Each call is a no-op when the
                // matching state has already been set, so the normal
                // PRELAUNCH→LAUNCH path is unaffected.
                logger.prepareLogFile();
                flightlogBeginFlight();
                logger.startLogging();
                logFlightConfigSnapshot();
                ESP_LOGI("OC", "Launch detected - logging started");
            }
            prev_ns_launch = ns_launch;
        }
        LOOP_STALL_INSTR("logger.service", logger.service());

        // Read power data at ~100 Hz (always, so BLE telemetry has fresh data
        // even before launch).  Only log to flash when logging is active.
        {
            static uint32_t last_pwr_log_ms = 0;
            uint32_t now_ms = millis();
            if ((now_ms - last_pwr_log_ms) >= 10) {
                last_pwr_log_ms = now_ms;
                LOOP_STALL_INSTR("readINA230Power", readINA230Power());
                if (latest_power_valid && logger.isLoggingActive()) {
                    uint8_t pwr_frame[MAX_FRAME];
                    size_t  pwr_frame_len = 0;
                    if (TR_I2C_Interface::packMessage(POWER_MSG,
                                                       (const uint8_t*)&latest_power_raw,
                                                       sizeof(POWERData),
                                                       pwr_frame, sizeof(pwr_frame),
                                                       pwr_frame_len)) {
                        LOOP_STALL_INSTR("logger.enqueueFrame(pwr)",
                                         logger.enqueueFrame(pwr_frame, pwr_frame_len));
                    }
                }
            }
        }

        LOOP_STALL_INSTR("serviceLoRa", serviceLoRa());

        // Check for LoRa uplink commands between TX cycles
        LOOP_STALL_INSTR("serviceLoRaUplink", serviceLoRaUplink());

        // Slow-rendezvous cycle: brief visits to the region's rendezvous when
        // the rocket has been silent in READY for a long time, so the base
        // station's Phase-A recovery has a meeting point (issue #71).
        LOOP_STALL_INSTR("serviceRocketRendezvous", serviceRocketRendezvous());

        // LoRa region: the GNSS fix feeds the once-per-power-on latch, and a
        // region change on the ground moves the radio to the new rendezvous.
        serviceLoraRegionFix(millis());
        serviceLoraRegionMove();

        // #1147 item 1: re-evaluate the hop state from the FC's latest
        // reported state, on the task that owns the radio.  processFrame()
        // used to do this from the I2S Parse task, which could call
        // reconfigure()/startReceive() underneath loop_oc mid-transaction.
        // Unconditional and idempotent: the OFF->ON and ON->OFF branches
        // inside only fire on an actual edge, so a steady state costs one
        // predicate per pass.  Placed here rather than above serviceLoRa() to
        // leave the existing service ordering untouched; the cost is that a
        // retune this edge owes is honoured on the NEXT pass instead of the
        // current one.  That is a sub-millisecond delay on a transition that
        // used to be applied immediately but from the wrong task.
        updateHopFromState(latest_rocket_state);

        // #150: deferred hop-enable (see the cmd-17 handler) — activate
        // once the BS's mirror-retry train has finished so the bootstrap
        // packet lands on a listening BS.
        if (hop_enable_apply_at_ms != 0 &&
            (int32_t)(millis() - hop_enable_apply_at_ms) >= 0)
        {
            hop_enable_apply_at_ms = 0;
            updateHopFromState(latest_rocket_state);
        }

        // Hop-silence rendezvous: same idea but gated for the hopping
        // case (#40 / #41 phase 2b).  Active only while hop_active_ and
        // suppressed when slow_rendezvous owns the radio.
        LOOP_STALL_INSTR("serviceHopFallback", serviceHopFallback());
        // A channel list taken in flight goes to NVS once it is over (#2014).
        serviceChannelSetSave();

        // Send name beacon so base station can identify us
        LOOP_STALL_INSTR("sendLoRaBeacon", sendLoRaBeacon());
    }
    else
    {
        // --- Low-power mode: only BLE active ---
        // INA230 runs in continuous averaging mode (1024 samples ≈ 680ms window).
        // Just read the latest averaged result once per second — no trigger needed,
        // and the reading captures the true average including idle periods.
        {
            // ina_continuous is file-scope (reset on power-ON)
            // #1553: not while consent is up — the guard config stays, rail
            // or no rail (pyro_fault_trip_policy.h inaConfig()).
            if (!ina_continuous && ina230_ok && !ina_guard) {
                ina230.writeRegister(INA230_Reg::CONFIGURATION,
                                     PyroFaultTrip::configWord(PyroFaultTrip::InaConfig::LowPower));
                ina_continuous = true;
                ESP_LOGI("PWR", "INA230 switched to continuous averaging (1024 samples)");
            }
            static uint32_t last_ina_ms = 0;
            uint32_t now_ms = millis();
            if ((now_ms - last_ina_ms) >= 1000) {
                last_ina_ms = now_ms;
                // Read directly — INA230 is free-running, no trigger needed
                if (ina230_ok) {
                    float bus_v = 0.0f, current_a = 0.0f;
                    const bool read_ok =
                        ina230.readBusVoltage_V(&bus_v) == TR_INA230_OK &&
                        ina230.readCurrent_A(&current_a) == TR_INA230_OK;
                    // #2157: put back on after a while without: the same as a
                    // start on a fresh battery (setup_oc).
                    static BatteryReturn::Watch battery_return;
                    if (battery_return.onReading(read_ok, bus_v)) ble_app.openTakeBack();
                    // Same validity + SOC + commit policy as the rail-on path
                    // (#272).  Continuous mode is free-running — no CVRF to check.
                    commitPowerSample(read_ok ? bus_v : 0.0f, read_ok ? current_a : 0.0f);
                }
            }
        }
        servicePackSleep();

        // Yield to FreeRTOS.  This was delay(1000) for power; a 1 s loop period
        // let a connect-time command burst overwrite the then-single-slot BLE
        // command buffer (only the last survived) and lagged in-loop connection
        // setup up to 1 s, surfacing as flaky connects / dropped config+cal sync
        // (#221).  The buffer is now a ring (#517) so a burst queues rather than
        // collapsing, but stay responsive anyway: one command drains per pass,
        // and connection setup still runs in this loop.  Light sleep is disabled
        // while BLE is on, so the CPU idles at 40 MHz (DFS min) regardless and
        // the long delay saved little real power.
        delay(IDLE_LOOP_DELAY_MS);

    }

    // ----------------------------------------------------------------------
    // I2S link recovery — deliberately OUTSIDE the pwr_pin_on gate above.
    // #834 items 6/7: every path that can strand the OC's I2S is serviced here.
    // Losing slave RX means no FC telemetry, no logging and two frozen
    // downlinks until a power cycle, so recovery must not depend on the app,
    // the FC, or the switched rail being on — a rail-off mid-relay used to
    // strand it exactly this way, because the revert lived inside that gate.
    // ----------------------------------------------------------------------
    {
        const uint32_t i2s_now_ms = (uint32_t)(esp_timer_get_time() / 1000);

        // The app vanished mid-transfer (walked out of range, screen lock, app
        // killed). onDisconnect stages an abort, but a link that simply stops
        // pumping without disconnecting leaves no event at all — hence a
        // timeout on chunk arrival as well.
        if (OtaRelayPolicy::relayStalled(oc_ota_tx_mode, oc_ota_last_chunk_ms,
                                         i2s_now_ms))
        {
            ESP_LOGE("OC", "OTA relay: no chunk for %u ms while flipped — "
                           "abandoning and reverting to slave RX",
                     (unsigned)OtaRelayPolicy::kRelayStallTimeoutMs);
            oc_ota_last_chunk_ms          = 0;   // disarm before the revert
            if (oc_ota_tx_queue != nullptr) xQueueReset(oc_ota_tx_queue);   // #1155 item 1
            setPendingCommand(OTA_ABORT_CMD);
            oc_ota_revert_to_rx_requested = true;
            // End the BLE-side session too. A stall with the link still UP
            // produces no onDisconnect, so without this ota_relay_active_ and
            // ota_session_active_ stay set: battery/power reads remain gated
            // off and a later OTA_BEGIN is rejected as already-in-progress.
            ble_app.relayFcOtaStatus("aborted", "relay_stalled", 0, true);
            ocOtaRelayClearPendingFlip();
        }

        if (oc_ota_revert_to_rx_requested)
        {
            // Clear AFTER the revert completes, not before. The feeder watches this
            // flag to back off oc_i2s_mutex so ocRevertToRx() can acquire it (see the
            // feeder's comment). Clearing first would let the higher-priority feeder
            // resume mid-revert and starve ocRevertToRx()'s mutex take — the FINISH
            // deadlock. ocRevertToRx() sets oc_ota_tx_mode=false, so the feeder idles
            // regardless once it returns.
            ocRevertToRx();
            oc_ota_revert_to_rx_requested = false;
        }

        // A begin that failed anywhere above leaves us with no channel. Keep
        // retrying: a transient DMA-allocation failure (BLE buffers, the
        // flightlog scratch and the 64 KB rx_ring are all live during a relay)
        // costs about a second of telemetry instead of the whole flight.
        // Re-sample: ocRevertToRx() above sleeps 100 ms and stamps
        // oc_i2s_rx_last_try_ms, which would then be AHEAD of the i2s_now_ms
        // captured at the top of this block — unsigned subtraction turns that
        // into ~49 days and fires the retry immediately.
        const uint32_t retry_now_ms = (uint32_t)(esp_timer_get_time() / 1000);
        if (OtaRelayPolicy::shouldRetryRx(oc_i2s_rx_broken, retry_now_ms,
                                          oc_i2s_rx_last_try_ms) &&
            oc_i2s_mutex != nullptr)
        {
            xSemaphoreTake(oc_i2s_mutex, portMAX_DELAY);
            i2s_stream.end();          // drop whatever half-state is there
            ocBeginSlaveRxLocked("retry");
            xSemaphoreGive(oc_i2s_mutex);
        }

        // #1151: the I2C slave device, same shape. resetSlaveTx() is now
        // retry-capable (its guard is "wanted", not "exists"), so keep asking
        // until the OC can serve commands again. Safe to call from here for
        // the same reason the RESYNC handler is: the FC suspends all polling
        // for its grace window after sending RESYNC, and once the device is
        // absent there is no master read to interrupt anyway.
        if (I2cSlaveRecoveryPolicy::shouldRetry(oc_i2c_slave_broken, retry_now_ms,
                                                oc_i2c_slave_last_try_ms))
        {
            oc_i2c_slave_last_try_ms = retry_now_ms;
            const esp_err_t serr = i2c_interface.resetSlaveTx();
            if (serr == ESP_OK)
            {
                oc_i2c_slave_broken = false;
                ESP_LOGW("OC", "[I2C] slave device restored — commands are being "
                               "served again (#1151)");
            }
            else if (I2cSlaveRecoveryPolicy::shouldComplain(oc_i2c_slave_broken,
                                                            retry_now_ms,
                                                            oc_i2c_slave_last_log_ms))
            {
                oc_i2c_slave_last_log_ms = retry_now_ms;
                ESP_LOGE("OC", "[I2C] slave device STILL absent (%s) — this board is "
                               "accepting no commands (#1151)", esp_err_to_name(serr));
            }
        }

        // #1228: a flight logger that failed to come up is retried from here,
        // on LoggerRetryPolicy's schedule — three attempts over ~100 s,
        // deferred (not spent) while a flight is in progress, after LANDED
        // (the #317 lockout would refuse the recovered logger a session this
        // boot anyway) and during an FC OTA relay. initPeripherals() re-enters
        // only the logging half and holds its own INFLIGHT refusal; this block
        // decides WHEN, so the stall of seconds a NAND bring-up costs lands
        // where the cmd-8 power-on already puts one.
        if (peripherals_initialized && !oc_logger_ok)
        {
            const bool flight_hold = inflightHold().refuse ||
                                     latest_rocket_state == LANDED;
            const bool ota_relay   = oc_ota_tx_mode || oc_ota_await_flip;
            // Logged once per REASON, not once per pass: a flight that lands
            // with the retry still deferred moves from "flight in progress"
            // to "LANDED", and the console should say so.
            static const char* deferral_logged = nullptr;
            switch (LoggerRetryPolicy::decide(oc_logger_ok, oc_logger_retries_spent,
                                              millis(), oc_logger_retry_due_ms,
                                              flight_hold, ota_relay))
            {
                case LoggerRetryPolicy::Verdict::Retry:
                    deferral_logged = nullptr;
                    vTaskDelay(1);  // feed watchdog before long init
                    initPeripherals();
                    break;
                case LoggerRetryPolicy::Verdict::Deferred:
                {
                    const char* reason =
                        ota_relay ? "FC OTA relay in progress" :
                        latest_rocket_state == LANDED
                            ? "LANDED, no new flight log this boot (#317)"
                            : "flight in progress";
                    if (reason != deferral_logged)
                    {
                        deferral_logged = reason;
                        ESP_LOGW("PWR", "#1228: logger retry due but deferred: %s", reason);
                    }
                    break;
                }
                default:   // Idle, Wait, Exhausted: nothing to do this pass
                    break;
            }
        }
    }

    // Auto-send config once the BLE connection is fully ready — MTU negotiated
    // AND the app has enabled notifications on the telemetry/config char.
    // Edge-armed on connect, then deferred (no blocking delay) until ready.
    // Pushing earlier dropped the config notifies (#224): the faster idle loop
    // (#221) made the old fixed delay(500) race the MTU exchange + CCCD
    // subscribe, so the pushes were skipped (recovered only by the app's later
    // config re-request).  ble_app.isReadyForNotify() is the deterministic gate.
    {
        static bool ble_was_connected = false;
        static bool config_push_pending = false;
        static uint32_t slow_params_due_ms = 0;   // #542: deferred idle-param drop
        bool ble_now = ble_app.isConnected();
        if (ble_now && !ble_was_connected) config_push_pending = true;    // arm on connect
        if (!ble_now) {                                                   // disarm on disconnect
            config_push_pending = false;
            slow_params_due_ms = 0;
        }
        if (config_push_pending && ble_app.isReadyForNotify()) {
            config_push_pending = false;
            sendCurrentConfig();
            // #542: in low-power mode, SCHEDULE the slow (idle) params instead
            // of requesting them here. This point is ~1 s after connect — the
            // middle of the app's connect burst — and dropping to the 200 ms/
            // latency-4 set here made every remaining handshake exchange cost
            // ~500 ms (see kSlowParamsDeferMs). Let the burst run on the fast
            // params onConnect requested, then drop.
            if (!pwr_pin_on) {
                slow_params_due_ms = (uint32_t)millis() + kSlowParamsDeferMs;
            }
        }
        // #542: fire the deferred drop once the burst window has passed.
        // Rail-on cancels it (fast params are the powered-on policy — see the
        // transfer paths); disconnect cancels above.
        if (slow_params_due_ms != 0 && ble_now) {
            if (pwr_pin_on) {
                slow_params_due_ms = 0;
            } else if ((int32_t)((uint32_t)millis() - slow_params_due_ms) >= 0) {
                slow_params_due_ms = 0;
                requestSlowBLEParams();
            }
        }
        ble_was_connected = ble_now;
    }

    // The FC's receiver or the GNSS log setting (cmd 79) moved the IMU limit
    // the "config" frame states: the whole readback again, as cmd 20 sends
    // it (fc_identity included), once the ring has drained. Two bursts in it
    // at once would evict the first one's frames (CFG_RB_CAP); a connect
    // burst still going out is what usually precedes this, and it already
    // carries the new limit.
    if (config_readback_dirty && cfg_rb_count == 0 &&
        ble_app.isConnected() && ble_app.isReadyForNotify())
    {
        fc_identity_dirty = false;
        sendCurrentConfig();   // clears config_readback_dirty
    }

    // Re-publish the FC version to the app when it changes mid-connection: an FC
    // OTA reboots the FC (new version) but never drops the OC<->app BLE link, so
    // the connect-time fc_identity won't refresh on its own. This is what lets
    // the app's FC-OTA verify see the new version (or catch a rollback). #8.
    if (fc_identity_dirty && ble_app.isConnected() && ble_app.isReadyForNotify())
    {
        fc_identity_dirty = false;
        sendFcIdentity();
    }

    // Same pattern for the board→rocket orientation: the pad auto-detect
    // can re-orient mid-connection, and the app's pre-arm display should
    // follow without a reconnect.
    if (imu_orient_dirty && ble_app.isConnected() && ble_app.isReadyForNotify())
    {
        imu_orient_dirty = false;
        sendImuOrientation();
    }

    // Same pattern for the flight-stabilization-target echo (#435): the FC bumps tgt_seq
    // on every processed cmd 28 (and on echo-changing cmd-65 applies), the
    // status-query ingest flags the change, and this pushes the fresh
    // "guid_target" frame the app's send confirmation is waiting on.
    if (guid_target_dirty && ble_app.isConnected() && ble_app.isReadyForNotify())
    {
        guid_target_dirty = false;
        sendGuidTarget();
    }

    // Same pattern for the #915 config report: an edit the app made lands in
    // the FC's NVS and comes back through the report, and a change made over
    // LoRa (or by another phone) reaches this phone without a reconnect.
    if (fc_config_report_dirty && ble_app.isConnected() && ble_app.isReadyForNotify())
    {
        fc_config_report_dirty = false;
        sendConfigExtras();
        // #1231: the report carries the deployment configuration too, so a
        // pyro write the FC applied (or one it never received — the frame
        // then re-states the FC's previous values) reaches the tiles here.
        // #1472: and the camera type, which rides the same frame.
        sendPyroConfigReadback();
    }

    // #2157: nobody takes this board over with the flight computer on. Before
    // ble_app.loop(), which is where a new owner is stored.
    if (pwr_pin_on) ble_app.closeTakeBack();

    // Service the BLE library's poll-style work — the owner code's flash
    // writes and the OTA deferred-restart watchdog. handleOtaFinish() sets the boot partition and
    // schedules esp_restart() ~500 ms out, but the reboot only fires from here.
    // Without this, an OTA completes and sets ota_1 yet the device never reboots
    // into the new image (#8 Phase-3 OC bench finding; loop_bs always called it).
    // #834 item 2: ble_app.loop() below fires the OTA deferred reboot — on
    // THIS task, with the flush task still programming pages, and with none of
    // the power-off path's protection: no rail drop, no settle, no GPIO
    // teardown. The 500 ms it waits is a BLE-notify drain window, not a
    // storage window. Gated on otaRestartDue() (ELAPSED, not merely scheduled)
    // so the ring keeps draining for that whole window and we only quiesce on
    // the pass that will actually restart.
    // The reboot drops the FC rail, a hard power cut to a recording camera, so
    // it waits (bounded) for the camera's file to close first.  ble_app.loop()
    // would fire the restart itself, so it is skipped while held; an OTA_ABORT
    // clears the due flag and lets it run again.
    if (ble_app.otaRestartDue() && holdOtaRestartForCamera())
    {
        // held — nothing else this pass
    }
    else if (ble_app.otaRestartDue())
    {
        // Atomic with the restart on purpose. The quiesce is IRREVERSIBLE (the
        // SPI bus is parked and never handed back, ingest stays paused), while
        // ota_pending_restart_at_ms_ lives on the NimBLE host task and can be
        // cleared by an OTA_ABORT arriving between these two lines. Letting
        // ble_app.loop() re-derive the decision would then leave the OC
        // quiesced and never rebooted — storage dead until a power cycle.
        quiesceStorageForRestart("ota-reboot");
        ESP_LOGW("OC", "OTA: rebooting now to load new partition (#834 item 2)");
        esp_restart();
    }
    else
    {
        ota_camera_hold = false;  // no reboot due (or an OTA_ABORT cleared it)
        ble_app.loop();
    }
    servicePowerOffAfterCamera();

    // Check for BLE commands
    // #383: stage a stashed OTA_BEGIN from the loop task (see ocOtaRelayBegin).
    if (ota_begin_stage_pending)
    {
        ota_begin_stage_pending = false;
        // #1161: the FC command queue deliberately HOLDS with the rail off and
        // is not cleared by the cmd-8 power-ON path, so staging here with no
        // rail gate handed the next FC boot a stale OTA_BEGIN. That FC erases
        // ota_1 and flips its I2S to slave RX, so the OC follows it to master
        // TX and idle-fills until the 10 s stall timeout: ~11 s with no
        // telemetry, no LoRa downlink and no NSF_LAUNCH edge — at the pad, on
        // the power-on the operator does just before flying. The queue header
        // documents exactly this hazard for pyro tests and refuses them at
        // every entry point; OTA_BEGIN never got the guard. ocOtaRelayBegin()
        // refuses at receipt; this is the second gate, for a rail that dropped
        // between the request and this staging pass.
        if (!pwr_pin_on)
        {
            ESP_LOGW("OC", "OTA relay: OTA_BEGIN DISCARDED — the FC rail is off, "
                           "so this would be delivered at the next power-on "
                           "instead (#1161). Power the rocket on and retry.");
            // Deliberately NOT `return`: this block runs inside loop_oc, and
            // bailing out of the whole iteration would skip the telemetry,
            // LoRa and I2C service below it. Just do not stage the command.
        }
        else
        {
            uint8_t ota_hdr[36];
            memcpy(ota_hdr, (const void*)&ota_begin_total_size_staged, 4);
            memcpy(ota_hdr + 4, ota_begin_sha256_staged, 32);
            setPendingCommandWithConfig(OTA_BEGIN_PENDING, OTA_BEGIN_MSG,
                                        ota_hdr, sizeof(ota_hdr));
            ESP_LOGI("OC", "OTA relay: staged OTA_BEGIN for FC (size=%u)",
                     (unsigned)ota_begin_total_size_staged);
        }
    }

    // ==========================================================================
    // SECTION: BLE command dispatch
    // ==========================================================================
    uint8_t ble_cmd = ble_app.getCommand();
    // It sat in the Bluetooth ring while this loop was busy, most likely with a
    // file for the phone: a servo test, a ground test or a simulation the
    // operator asked for then is not started now. Their stops always pass.
    const uint32_t ble_cmd_age_ms = ble_app.getCommandAgeMs();
    if (start_command_gate.refuseBle(ble_cmd, ble_cmd_age_ms))
    {
        ESP_LOGW("OC_CMD", "BLE cmd=%u refused, it waited %lu ms: %s", (unsigned)ble_cmd,
                 (unsigned long)ble_cmd_age_ms, refusedStartReason(ble_cmd_age_ms));
        start_refusals.refused(ble_cmd);
        ble_cmd = 0;   // no branch below may see it
    }
    else if (ble_cmd != 0)
    {
        start_refusals.settled(ble_cmd);
    }
    else
    {
        tellRefusedStart();   // the ring is empty
    }
    if (ble_cmd != 0)
    {
        ESP_LOGI("OC_CMD", "BLE cmd=%u", (unsigned)ble_cmd);
        // #1422: a command matching no branch below used to be acknowledged on
        // the wire, logged here as though it were about to be handled, and then
        // dropped with nothing further printed — indistinguishable from success.
        // Found on the bench sending cmd 17 (HOP_DISABLE_BS, a BASE-STATION
        // command) to a rocket: it did exactly this, twice, and cost three
        // diagnostic rounds to notice that nothing had happened.
        //
        // The dispatch below is TWO separate if/else-if statements, not one, so
        // neither can carry the verdict alone — a terminal else on the second
        // would fire for every command the first one handles. Each chain instead
        // reports whether the command fell past it, and the terminal else on the
        // last chain turns "past both" into the warning. No command numbers are
        // listed anywhere here, so adding a branch to either chain needs no
        // update: the new branch simply stops setting the flag.
        bool ble_cmd_missed_first_chain = false;
        if (ble_cmd == 1)
        {
            // Camera: payload[0] = desired state (1 = on, 0 = off), same
            // semantics as the LoRa uplink (processUplinkCommand cmd 1) and
            // the BS relay.  A blind toggle inverts whenever the app's idea
            // of the state and ours disagree — bench-observed 2026-08-16: the
            // OC held recording_requested=true across an FC reboot, so the
            // next "start" tap stopped the camera 11 ms after the FC had sent
            // START_RECORDING.  Falls back to toggle with no payload (legacy
            // app compat).
            const uint8_t* payload = ble_app.getCommandPayload();
            const size_t   plen    = ble_app.getCommandPayloadLength();
            const bool want_on = (plen >= 1) ? (payload[0] != 0)
                                             : !camera_recording_requested;
            // #1147 item 8: the LoRa twin refuses cmd 1 while INFLIGHT; the BLE
            // half accepted it, flipped the reported state immediately, and
            // queued a command the FC cannot receive until after landing —
            // where a CAMERA_START then powers the camera on with NO STOP
            // ARMED, because the FC's cameraStop() early-returns on
            // !camera_recording so the LANDED auto-stop never schedules one.
            // The flag mutation is deliberately skipped too: leaving it alone
            // makes the app's toggle correct again on the next telemetry
            // frame, since iOS renders telemetry.camera_recording directly.
            if (inflightHold().refuse)
            {
                ble_inflight_refusals++;
                ESP_LOGW("BLE", "Camera command refused: rocket is INFLIGHT "
                                "(the FC cannot receive it until landing) (#1147)");
            }
            else if (want_on && cameraCloseHeld())
            {
                ESP_LOGW("BLE", "Camera START refused: a power-off or reboot is waiting "
                                "for the camera to close its file (#1708)");
            }
            else if (want_on != camera_recording_requested || !camera_state_known)
            {
                // #825: after a boot rail restore the flag is a guess (our
                // reset zeroed it; the FC kept running) — forward the first
                // explicit command unconditionally so a stop can always stop.
                camera_state_known = true;
                camera_recording_requested = want_on;
                setPendingCommand(want_on ? CAMERA_START : CAMERA_STOP);
                ESP_LOGI("BLE", "Camera %s%s", want_on ? "START" : "STOP",
                         (plen >= 1) ? "" : " (legacy toggle)");
            }
            else
            {
                ESP_LOGI("BLE", "Camera already %s, ignoring",
                         want_on ? "ON" : "OFF");
            }
        }
        else if (ble_cmd == 2)
        {
            // Send file list with pagination (5 files per page). Encoder lives
            // in wire_format:: and is byte-tested against golden fixtures.
            // #1145 item 5: with the rail off the flight log is never
            // initialised (initPeripherals() runs only on the rail-on paths),
            // so this answers "[]" — by design, but it used to do so silently
            // and the docs said the opposite. Say it, once per request.
            if (!flightlog.isInitialized())
            {
                ESP_LOGW("BLE", "File list requested with the flight log not "
                                "initialised (rail off): the list is EMPTY by "
                                "design — power the rail on (cmd 8) to list, "
                                "download or delete flights (#1145)");
            }
            beginPhoneIO();
            uint8_t page = ble_app.getFileListPage();
            uint8_t per_page = ble_app.getFileListPerPage();   // #1144: 0 = unset
            String json = flightlogBuildFileListJson(page, per_page, ble_app.maxNotifyBytes()).c_str();
            ble_app.sendFileList(json);
            finishPhoneIO("list");
            ESP_LOGI("BLE", "Sent file list page %u: %u bytes",
                     page, (unsigned)json.length());
        }
        else if (ble_cmd == 23)
        {
            // Logging: payload[0] = desired state (1 = start, 0 = stop),
            // matching the LoRa uplink and BS relay.  Same desync hazard as
            // cmd 1 above — a blind toggle turns "start" into "stop" whenever
            // the app's view disagrees with ours.  Falls back to toggle with
            // no payload (legacy app compat).
            const uint8_t* payload = ble_app.getCommandPayload();
            const size_t   plen    = ble_app.getCommandPayloadLength();
            const bool logging_now = logger.isLoggingActive();
            const bool want_on = (plen >= 1) ? (payload[0] != 0) : !logging_now;
            if (want_on == logging_now)
            {
                ESP_LOGI("OC_CMD", "Logging already %s, ignoring",
                         logging_now ? "ACTIVE" : "STOPPED");
            }
            else if (!want_on)
            {
                // #1159: the LoRa twin of this command refuses cmd 23 while
                // INFLIGHT; the BLE path had no state gate at all, and this is
                // an OC-LOCAL action that takes effect immediately rather than
                // being queued for the FC. One tap mid-flight ended the NAND
                // record on the spot — and nothing restarts it, because the
                // auto-start is the one-shot NSF_LAUNCH rising edge, long past.
                // Apogee and every deployment event after the tap were lost
                // while telemetry kept streaming, so nothing looked wrong.
                //
                // Uses the #1162 policy rather than a raw INFLIGHT test so a
                // silent FC still has a way out: the hold is bounded by flight
                // time, after which no flight could still be in progress.
                const InflightHold hold = inflightHold();
                if (hold.refuse)
                {
                    ESP_LOGW("OC_CMD", "Logging STOP REFUSED: rocket is INFLIGHT "
                                       "(FC frame %lu ms ago, silent-FC hold %lu s left) (#1159)",
                             (unsigned long)hold.fc_age_ms,
                             (unsigned long)(hold.hold_left_ms / 1000u));
                }
                else
                {
                    logger.endLogging();
                    flightlogEndFlight();
                    ESP_LOGI("OC_CMD", "Logging STOPPED (manual)");
                }
            }
            else
            {
                logger.prepareLogFile();
                flightlogBeginFlight();
                logger.startLogging();
                dma_dump_requested = true;  // trigger DMA hex dump
                dma_dump_done = false;
                ESP_LOGI("OC_CMD", "Logging STARTED (manual)");
            }
        }
        else if (ble_cmd == 24)
        {
            // Servo test: set angles
            const uint8_t* payload = ble_app.getCommandPayload();
            const size_t plen = ble_app.getCommandPayloadLength();
            if (plen >= sizeof(ServoTestAnglesData))
            {
                                setPendingCommandWithConfig(SERVO_TEST_PENDING, SERVO_TEST_MSG, payload, sizeof(ServoTestAnglesData));
                ESP_LOGI("BLE", "Servo test angles received");
            }
        }
        else if (ble_cmd == 25)
        {
            // Servo test: stop
            setPendingCommand(SERVO_TEST_STOP);
            ESP_LOGI("BLE", "Servo test stop");
        }
        else if (ble_cmd == 3)
        {
            // Delete file, then return the refreshed page-0 listing.
            String filename = ble_app.getDeleteFilename();
            // #383: deletes erase NAND and pause I2S ingest + I2C service for
            // the duration — never while flying (per design decision the gate
            // is INFLIGHT only; pad-state file ops remain allowed). Answer
            // with the current listing so the app UI refreshes truthfully.
            if (filename.length() > 0 && latest_rocket_state == INFLIGHT)
            {
                ESP_LOGW("BLE", "Delete '%s' refused: rocket INFLIGHT",
                         filename.c_str());
                String json = flightlogBuildFileListJson(/*page=*/0, /*per_page=*/0, ble_app.maxNotifyBytes()).c_str();
                ble_app.sendFileList(json);
            }
            else if (filename.length() > 0)
            {
                beginPhoneIO();
                auto st = flightlog.deleteFlight(filename.c_str());
                bool success = (st == tr_flightlog::Status::Ok);
                String json = flightlogBuildFileListJson(/*page=*/0, /*per_page=*/0, ble_app.maxNotifyBytes()).c_str();
                ESP_LOGI("BLE", "Delete '%s': %s", filename.c_str(),
                         success ? "OK" : "FAIL");
                ble_app.sendFileList(json);
                finishPhoneIO("delete");
            }
        }
        else
        {
            ble_cmd_missed_first_chain = true;   // #1422
        }

        // #2157 E5: the app is still owed the end of a download that a launch
        // ended on an earlier pass.
        if (phone_io_abort_notice.due(millis()))
        {
            phone_io_abort_notice.tried(ble_app.trySendFileAbort(phone_io_abort_notice.offset()),
                                        millis());
        }

        // Handle file download requests from BLE app
        String download_filename = ble_app.getDownloadFilename();
        // #383: a download pauses I2S ingest + I2C service for the whole
        // multi-second transfer — mid-flight that would blind the OC and
        // drop the flight data it exists to record. Terminate the request
        // cleanly. (A launch during a download ends it: #2157 E5, below.)
        // #526: send EOF|ABORT, not a bare EOF — a refusal is NOT a
        // complete zero-length file. Without the abort bit the app writes the
        // empty download to disk and reports success (completeDownload's
        // short-transfer guard is gated on the stall timer, not this path).
        // INFLIGHT-only per design decision.
        if (download_filename.length() > 0 && latest_rocket_state == INFLIGHT)
        {
            ESP_LOGW("BLE", "Download '%s' refused: rocket INFLIGHT",
                     download_filename.c_str());
            (void)ble_app.sendFileChunk(0, nullptr, 0, true, /*abort=*/true);
            download_filename = "";
        }
        // #1145 item 5: with the rail off the flight log is never initialised,
        // so every read returned NotInitialized and the loop took the abort
        // path with nothing in the log naming the cause. Refuse up front and
        // say why — the same EOF|ABORT the app already handles.
        if (download_filename.length() > 0 && !flightlog.isInitialized())
        {
            ESP_LOGW("BLE", "Download '%s' refused: flight log not initialised "
                            "(rail off) — power the rail on (cmd 8) first (#1145)",
                     download_filename.c_str());
            (void)ble_app.sendFileChunk(0, nullptr, 0, true, /*abort=*/true);
            download_filename = "";
        }
        if (download_filename.length() > 0)
        {
            beginPhoneIO();  // pause I2C servicing + I2S ingest during blocking flash reads
            bool phone_io_open = true;       // until finishPhoneIO()
            phone_io_abort_notice.clear();   // this download has its own end
            ESP_LOGI("BLE", "Download file request: %s", download_filename.c_str());

            // #524: read RSSI on the QUIET link, before we put any load on it.
            //
            // The 2026-07-14 run reported -107 dBm with the phone six inches away and
            // real antennas on both ends — which is ~60 dB of loss that the physics does
            // not allow. So this is very likely NOT a weak link but a broken instrument:
            // ble_gap_conn_rssi() issues HCI_Read_RSSI, a command inherited from Classic
            // Bluetooth whose LE behaviour on the ESP32 controller we have never checked.
            //
            // This line settles it without a single guess: if the QUIET link also reads
            // ~-107 at six inches, HCI_Read_RSSI is not usable here and every rssi= number
            // in the XFER line must be thrown away. Cross-check against the app, which
            // reads its own RSSI from CoreBluetooth (BLEDevice.connectedRSSI).
            ESP_LOGI("BLE", "Link before transfer: %lu ms effective, rssi=%d dBm "
                            "(cross-check against the app's own RSSI — if these disagree, "
                            "believe the app)",
                     (unsigned long)ble_app.effectiveEventMs(), (int)ble_app.connRssi());

            // The link must be the fast one before we stream a single byte.
            ensureFastLinkForTransfer();

            // Dynamic chunk size based on negotiated MTU (falls back to 170 if not yet negotiated)
            const size_t chunk_data_size = ble_app.getMaxChunkDataSize();
            ESP_LOGI("BLE", "Chunk data size: %u  (link %lu ms effective)",
                     (unsigned)chunk_data_size, (unsigned long)ble_app.effectiveEventMs());

            if (chunk_data_size == 0)
            {
                ESP_LOGE("BLE", "chunk data size is 0, aborting download");
                // #526: this is a failure, not a completed empty file.
                (void)ble_app.sendFileChunk(0, nullptr, 0, true, /*abort=*/true);
            }
            else
            {

            // The stream is the stored file, byte for byte: the listing (cmd 2)
            // reports its stored size and both apps reject a download that
            // falls short of it. Whole log frames are still packed into one
            // notification where they fit; bytes outside a frame (and a partial
            // frame at the end) go out as they are — tr_ble::nextSegment.
            //
            // Frame format: [AA][55][AA][55][type(1)][len(1)][payload(len)][CRC(2)]
            // Max frame = 4+1+1+255+2 = 263 bytes, the most the carry-over holds.

            const size_t MAX_FRAME_SIZE = 263;
            const size_t FLASH_READ_SIZE = 4096;
            // read_buf holds carryover from previous iteration + new flash data
            static uint8_t read_buf[FLASH_READ_SIZE + MAX_FRAME_SIZE];
            static uint8_t ble_buf[502];  // Notification payload (max MTU data)

            uint32_t file_offset = 0;     // Current position in flash file
            size_t carryover = 0;         // Bytes carried from previous flash read
            size_t ble_used = 0;          // Bytes accumulated in ble_buf
            uint32_t bytes_sent = 0;      // Total BLE bytes sent
            uint32_t frames_sent = 0;
            uint32_t loose_bytes = 0;     // sent outside a whole frame
            uint32_t loose_runs = 0;
            uint32_t start_ms = millis();
            bool eof = false;

            // #524 diagnostic: split the wall clock between the two things a
            // download actually does. The NAND read path is bit-banged, so its
            // share is a genuine unknown — if flash owns a meaningful slice of the
            // transfer then no amount of BLE tuning will show up.
            uint64_t flash_us = 0;
            uint64_t ble_us   = 0;
            ble_app.resetXferStats();

            // #524: there is no per-chunk delay any more.
            //
            // There used to be a fixed 30 ms one, with this rationale: "the bursty
            // 3-at-a-time batch scheme overwhelmed the iOS BLE notification queue,
            // causing ~50% data loss. A consistent per-chunk delay keeps the queue
            // shallow and reliable."
            //
            // The data loss was real, but the delay was treating the symptom. File
            // chunks went out through the same best-effort notify path as telemetry,
            // which retries 3 x 5 ms and then DROPS the notification — fine for a
            // telemetry frame, data loss for a file. So the queue was kept shallow
            // enough that the drop path never fired, which pinned the transfer to one
            // notification per connection event: 502 B / 30 ms ~ 16 kB/s, with the
            // radio idle ~90% of the time.
            //
            // sendFileChunk now applies real backpressure instead — it waits for the
            // controller to drain rather than dropping — and returns false only if it
            // genuinely could not send. So chunks can be fed as fast as the stack
            // accepts them (several per connection event), with no drops.
            bool send_failed = false;

            while (!eof && !phoneIoLaunchHeard())
            {
                // Read next block from flash, appended after any carryover bytes
                size_t flash_bytes_read = 0;
                const uint32_t t_flash = micros();
                bool read_ok = flightlogReadChunk(download_filename.c_str(), file_offset,
                                                  read_buf + carryover, FLASH_READ_SIZE,
                                                  flash_bytes_read, eof);
                flash_us += (uint32_t)(micros() - t_flash);
                if (!read_ok)
                {
                    // #558: funnel through the unified post-loop abort handler
                    // instead of emitting an inline abort-EOF here. The inline
                    // abort-EOF did NOT set send_failed, so the post-loop fell
                    // through to a BARE EOF and the final redundant EOF also
                    // carried abort=false — so if this one inline abort-EOF was
                    // dropped on the link the app saw only bare EOFs and saved the
                    // truncated flight as complete, defeating #526's redundant-
                    // abort drop guard. Set the flag + break; the post-loop emits
                    // the abort-EOF AND a matching redundant one.
                    ESP_LOGE("BLE", "File read error at offset %lu, aborting download",
                             (unsigned long)file_offset);
                    send_failed = true;
                    break;
                }
                file_offset += flash_bytes_read;

                size_t buf_len = carryover + flash_bytes_read;
                size_t pos = 0;

                // Every stored byte goes out: a whole frame, or the bytes up to
                // the next frame start, or (at end of file) whatever is left.
                // This loop used to step over any byte that did not start a
                // frame and drop a partial frame left at the end, so the stream
                // came up short of the listed size and the apps refused the
                // file (a V5 flight: 6,901,811 listed, 6,901,781 streamed).
                for (;;)
                {
                    const tr_ble::Segment seg =
                        tr_ble::nextSegment(read_buf + pos, buf_len - pos, eof);
                    if (seg.len == 0)
                    {
                        break;  // the rest waits for the next read (carry-over)
                    }
                    const size_t frame_size = seg.len;
                    if (!seg.frame)
                    {
                        // Not a log frame. Name where it sits in the file (the
                        // first few), so a short download can be traced to it.
                        if (loose_runs < 8)
                        {
                            ESP_LOGW("BLE", "%u bytes outside a frame at file offset %lu%s",
                                     (unsigned)frame_size,
                                     (unsigned long)(file_offset - (buf_len - pos)),
                                     eof && pos + frame_size == buf_len ? " (end of file)" : "");
                        }
                        loose_runs++;
                        loose_bytes += frame_size;
                    }

                    // #1160: decide how the segment goes out. The
                    // old rule flushed only while the stage was non-empty, so a
                    // frame larger than chunk_data_size arriving at an EMPTY
                    // stage was appended and sent whole — an over-MTU
                    // notification NimBLE truncates while returning success.
                    // SNAPSHOT_MSG is 232 B at 10 Hz; the common iOS MTU of 185
                    // fits 175. Chunks are opaque byte ranges to the apps, so
                    // an oversized frame is streamed in pieces instead.
                    const tr_ble::AppendPlan plan =
                        tr_ble::planAppend(ble_used, frame_size, chunk_data_size);

                    if (plan.flush_first)
                    {
                        const uint32_t t_ble = micros();
                        const bool sent = ble_app.sendFileChunk(bytes_sent, ble_buf, ble_used, false);
                        ble_us += (uint32_t)(micros() - t_ble);
                        if (!sent)
                        {
                            // #524: could not send even after full backpressure. Do
                            // NOT keep going — that would hand the app a file with a
                            // hole in it and call it a success.
                            if (!phoneIoLaunchHeard())   // #2157 E5: told to stop
                                ESP_LOGE("BLE", "BLE send failed mid-transfer, aborting download");
                            send_failed = true;
                            break;
                        }
                        bytes_sent += ble_used;
                        ble_used = 0;
                    }

                    if (plan.direct_pieces == 0)
                    {
                        // Append the segment to the BLE buffer
                        memcpy(ble_buf + ble_used, read_buf + pos, frame_size);
                        ble_used += frame_size;
                    }
                    else
                    {
                        // Larger than any chunk: stream it straight from read_buf
                        // as consecutive pieces. Offsets stay contiguous, which is
                        // all the apps check.
                        size_t off = 0;
                        for (size_t i = 0; i < plan.direct_pieces && !send_failed; ++i)
                        {
                            const size_t piece = tr_ble::pieceLen(frame_size, chunk_data_size, i);
                            const uint32_t t_ble = micros();
                            const bool sent = ble_app.sendFileChunk(bytes_sent, read_buf + pos + off, piece, false);
                            ble_us += (uint32_t)(micros() - t_ble);
                            if (!sent)
                            {
                                if (!phoneIoLaunchHeard())
                                    ESP_LOGE("BLE", "BLE send failed mid-transfer (piece %u/%u of a %u B segment), aborting download",
                                             (unsigned)(i + 1), (unsigned)plan.direct_pieces, (unsigned)frame_size);
                                send_failed = true;
                                break;
                            }
                            bytes_sent += piece;
                            off += piece;
                        }
                        if (send_failed) break;
                    }
                    if (seg.frame) frames_sent++;
                    pos += frame_size;
                }

                if (send_failed) break;   // #524: abort the transfer, don't limp on

                // Move the bytes still waiting to the start of the buffer
                carryover = buf_len - pos;
                if (carryover > 0 && pos > 0)
                {
                    memmove(read_buf, read_buf + pos, carryover);
                }
            }

            // #2157 E5: the rocket launched. Nothing here may wait for the phone
            // before consent is up, and the last chunk is no exception. The app
            // hears of it from the next loop passes.
            if (phoneIoLaunchHeard())
            {
                send_failed = true;
            }
            else if (send_failed)
            {
                // #526: EOF|ABORT, not a bare EOF. The app must REJECT the partial
                // file, not save the truncated bytes and call it complete. #558:
                // this branch now covers a flash read error as well as a BLE send
                // failure, so the specific cause is logged at each break point
                // rather than named here.
                ESP_LOGE("BLE", "Download ABORTED after %lu bytes",
                         (unsigned long)bytes_sent);
                (void)ble_app.sendFileChunk(bytes_sent, nullptr, 0, true, /*abort=*/true);
            }
            // Send remaining data with EOF flag
            else if (ble_used > 0)
            {
                (void)ble_app.sendFileChunk(bytes_sent, ble_buf, ble_used, true);
                bytes_sent += ble_used;
            }
            else
            {
                (void)ble_app.sendFileChunk(bytes_sent, nullptr, 0, true);
            }

            // Redundant EOF in case the last notification was dropped. #526: it
            // must carry the SAME abort bit — otherwise a dropped abort-EOF
            // followed by a bare redundant EOF would resurrect the truncation bug
            // (the app would complete the partial file as if it were whole).
            for (int i = 0; i < 10 && !phoneIoLaunchHeard(); ++i) delay(5);
            if (!phoneIoLaunchHeard())
            {
                (void)ble_app.sendFileChunk(bytes_sent, nullptr, 0, true, /*abort=*/send_failed);
            }
            // Asked again after the sends: a launch can have cut one of them
            // short. Where the app did get the whole file, it ignores the notice.
            if (phoneIoLaunchHeard())
            {
                phone_io_abort_notice.begin(bytes_sent, millis());
                finishPhoneIO("download");   // before the summary below is printed
                phone_io_open = false;
            }

            uint32_t elapsed_ms = millis() - start_ms;
            float kbps = (elapsed_ms > 0) ? (bytes_sent / 1024.0f) / (elapsed_ms / 1000.0f) : 0;
            ESP_LOGI("BLE", "Download %s: %lu frames, %lu bytes in %.1fs (%.1f KB/s); "
                            "%lu bytes outside a frame in %lu runs",
                          send_failed ? "ended early" : "complete",
                          (unsigned long)frames_sent, (unsigned long)bytes_sent,
                          elapsed_ms / 1000.0f, kbps,
                          (unsigned long)loose_bytes, (unsigned long)loose_runs);

            // #524 diagnostic — where did the time go, and why can't we put more
            // packets in each connection event?
            //
            //   flash% large        -> the bit-banged NAND read is a real cost and
            //                          BLE tuning is chasing the wrong thing
            //   qdepth ~2 chunks    -> the controller's outbound queue is the cap;
            //                          there may be a knob
            //   qdepth deep + slow  -> iOS just won't drain more per event, and the
            //                          only way past it is an L2CAP channel (#526)
            //
            // pm= and rssi= exist to explain the battery-vs-USB gap (battery measured
            // ~2.7x slower). They separate the two candidate causes, which point in
            // opposite directions:
            //   pm=0                -> the PM lock never engaged; we ARE light-sleeping
            //                          through the transfer and the fix is here
            //   pm=1 + rssi much
            //   worse than on USB   -> PM is fine and the link is the problem (the LL
            //                          is silently retransmitting, eating the per-event
            //                          packet budget) — a rail/antenna issue, not code
            const auto xs = ble_app.xferStats();
            const float total_ms = (elapsed_ms > 0) ? (float)elapsed_ms : 1.0f;
            const int rssi_avg = (xs.rssi_n > 0) ? (int)(xs.rssi_sum / (int32_t)xs.rssi_n) : 0;
            snprintf(s_xfer_summary, sizeof(s_xfer_summary),
                     "XFER: %.1f KB/s  flash=%llu ms (%.0f%%)  ble=%llu ms (%.0f%%)  |  "
                     "chunks=%lu  waits=%lu (max %lu)  |  queue depth=%lu chunks  |  "
                     "link=%lu ms pm=%d  rssi avg=%d min=%d max=%d dBm (n=%lu)",
                     kbps,
                     (unsigned long long)(flash_us / 1000),
                     100.0f * (flash_us / 1000.0f) / total_ms,
                     (unsigned long long)(ble_us / 1000),
                     100.0f * (ble_us / 1000.0f) / total_ms,
                     (unsigned long)xs.chunks, (unsigned long)xs.retries_total,
                     (unsigned long)xs.retries_max, (unsigned long)xs.burst_max,
                     (unsigned long)ble_app.effectiveEventMs(),
                     s_phone_io_pm_held ? 1 : 0,
                     rssi_avg, (int)xs.rssi_min, (int)xs.rssi_max,
                     (unsigned long)xs.rssi_n);
            ESP_LOGW("BLE", "%s", s_xfer_summary);

            // JUDGE THE LINK BY max, NOT avg OR min. Bench 2026-07-14, phone six inches
            // away: quiet link -64 dBm; during the transfer avg=-79 min=-113 max=-59
            // over 74 samples.
            //
            // -113 dBm is BELOW the receiver's noise floor — it is not a measurement.
            // HCI_Read_RSSI reports whatever the controller last saw, and under load that
            // includes idle moments between connection events, so the low samples are
            // junk. The MAX tracks the quiet-link reading (-59 vs -64), and that is the
            // real link quality.
            //
            // This is not a nitpick: a single such outlier (-107) was used to explain away
            // a slow run, and it explained nothing — three later runs on the same hardware
            // all hit 35 KB/s. If you are about to blame RSSI for a slow transfer, look at
            // max first, and check the app's own CoreBluetooth RSSI before believing it.
            if (xs.rssi_n > 0 && xs.rssi_max < -85)
            {
                ESP_LOGW("BLE", "  ^ link genuinely WEAK (best sample %d dBm). The LL will "
                                "be retransmitting, and every retransmit costs one of the "
                                "~4 packet slots per connection event that the transfer "
                                "rate is made of.", (int)xs.rssi_max);
            }

            // Keep saying it, so a battery run can be read back over USB afterwards.
            s_xfer_reprint_until_ms = millis() + XFER_REPRINT_WINDOW_MS;
            s_xfer_next_reprint_ms  = millis() + XFER_REPRINT_EVERY_MS;
            } // else (chunk_data_size > 0)
            if (phone_io_open) finishPhoneIO("download");

            // #524 follow-up: ensureFastLinkForTransfer() above moves an FC-off
            // download onto the FAST link, and nothing asked for the slow set back
            // — the slow request only fires on the connect edge — so after one
            // idle-time download the OC sat at the fast link's ~7 mA instead of
            // ~1 mA until the app disconnected. Mirror the connect-edge policy:
            // rail off -> slow link. Sits after finishPhoneIO() so it also covers the
            // abort paths (chunk size 0, flash read error, send_failed), which all
            // run after the fast-link switch. A redundant ask when the link never
            // left slow is one LL procedure, not a loop: requestConnParams records
            // the intent and collision-retries the SAME set.
            if (!pwr_pin_on && ble_app.isConnected())
            {
                requestSlowBLEParams();
            }
        }

        // Flight simulator commands — relay to FlightComputer via I2C
        if (ble_cmd == 5)
        {
            // Found while fixing #1147 items 8/9, covered by no finding: #1130
            // added 5 and 6 to the LoRa refusal list because a sim START
            // delivered post-landing resets the flight state the #317 terminal
            // LANDED lockout exists to protect — and the BLE twins had no
            // state gate at all. Same rule, same bounded hold.
            const bool sim_refused_inflight = inflightHold().refuse;
            if (sim_refused_inflight)
            {
                ble_inflight_refusals++;
                ESP_LOGW("BLE", "Simulation config refused: rocket is INFLIGHT (#1130)");
            }
            // Configure simulation: [mass_g:4][thrust_n:4][burn_s:4][descent_rate_mps:4]
            const uint8_t* payload = ble_app.getCommandPayload();
            const size_t plen = ble_app.getCommandPayloadLength();
            if (!sim_refused_inflight && plen >= 12)
            {
                SimConfigData sim_cfg;
                float mass_g;
                memcpy(&mass_g,              payload + 0, 4);
                memcpy(&sim_cfg.thrust_n,    payload + 4, 4);
                memcpy(&sim_cfg.burn_time_s, payload + 8, 4);
                sim_cfg.mass_kg = mass_g / 1000.0f;
                sim_cfg.descent_rate_mps = 0.0f;
                if (plen >= 16) {
                    memcpy(&sim_cfg.descent_rate_mps, payload + 12, 4);
                }
                                setPendingCommandWithConfig(SIM_CONFIG_PENDING, SIM_CONFIG_MSG, &sim_cfg, sizeof(sim_cfg));
                ESP_LOGI("OC", "SIM Config queued: mass=%.0fg thrust=%.1fN burn=%.1fs descent=%.1fm/s",
                              (double)mass_g, (double)sim_cfg.thrust_n,
                              (double)sim_cfg.burn_time_s, (double)sim_cfg.descent_rate_mps);
            }
        }
        else if (ble_cmd == 6)
        {
            // Found while fixing #1147 items 8/9, covered by no finding: #1130
            // added 5 and 6 to the LoRa refusal list because a sim START
            // delivered post-landing resets the flight state the #317 terminal
            // LANDED lockout exists to protect — and the BLE twins had no
            // state gate at all. Same rule, same bounded hold.
            const bool sim_refused_inflight = inflightHold().refuse;
            if (sim_refused_inflight)
            {
                ble_inflight_refusals++;
                ESP_LOGW("BLE", "Simulation start refused: rocket is INFLIGHT (#1130)");
            }
            else
            {
                setPendingCommand(SIM_START_CMD);
                ESP_LOGI("OC", "SIM Start queued for FlightComputer");
            }
        }
        else if (ble_cmd == 7)
        {
            if (simStopIsStrayInflight())
            {
                // #1113: see the uplink twin.
                ESP_LOGW("OC", "SIM Stop refused: rocket INFLIGHT and not simulating (#1113)");
            }
            else
            {
                flightlogEndIfLogged("SIM Stop");
                setPendingCommand(SIM_STOP_CMD);
                ESP_LOGI("OC", "SIM Stop queued for FlightComputer");
            }
        }
        else if (ble_cmd == 15)
        {
            setPendingCommand(GROUND_TEST_START);
            ESP_LOGI("OC", "GROUND TEST Start queued for FlightComputer");
        }
        else if (ble_cmd == 16)
        {
            setPendingCommand(GROUND_TEST_STOP);
            ESP_LOGI("OC", "GROUND TEST Stop queued for FlightComputer");
        }
        else if (ble_cmd == 8)
        {
            // Power rail: payload[0] = desired state (1 = on, 0 = off), same
            // semantics as cmds 1/23.  A blind toggle inverts whenever the
            // app's view and ours disagree — and here that means cutting the
            // FC's rail when the operator asked to power it up (or a repeated
            // command double-toggling).  The app knows the true state: the OC
            // stays alive with the rail down and keeps reporting pwr_pin_on,
            // and the UI gates the button on having received telemetry
            // (#377).  No payload still means toggle (legacy app compat).
            const uint8_t* payload = ble_app.getCommandPayload();
            const size_t   plen    = ble_app.getCommandPayloadLength();
            const bool was_on  = pwr_pin_on;
            const bool want_on = (plen >= 1) ? (payload[0] != 0) : !pwr_pin_on;

            // #834 item 2: refuse an OFF while flying, matching the gates
            // delete and download already have. Two reasons. (1) Post-#848 the
            // FC holds its own rail through P4_EN_HOLD, so this no longer
            // powers anything down — it just resets the OC and kills the
            // downlink mid-flight. (2) The quiesce above now CLOSES the
            // session, and the #846 boot re-seed only ever reads a
            // flight_recovered_* entry; a properly finalized flight is
            // skipped. Without this gate a mid-flight power-off would destroy
            // the FC's only NAND-side snapshot source while it is still
            // flying. Gating removes that trade-off rather than weakening the
            // quiesce.
            // The escape hatch is load-bearing too: latest_rocket_state NEVER
            // AGES, and cmd 8 is the OC's only reset path, so gating on the
            // latched value alone means an FC that died mid-flight — exactly
            // when you most want to recover the OC — would refuse every
            // power-off for the rest of the boot, with no way out but a
            // battery pull. #1162: that hatch used to be the 3 s
            // FC_FRAME_STALE_MS freshness term, which opened the gate during
            // an FC panic/WDT reboot (~10 s of setup_fc with no NonSensorData)
            // while the rocket was still under canopy — on V7/V8 a power-off
            // then cut the rebooting FC's rail. The hatch is now the
            // flight-time bound in inflight_refusal_policy.h: a live FC saying
            // INFLIGHT is always refused, a silent one until no flight could
            // remain.
            const InflightHold hold = inflightHold();
            const bool refuse_off = !want_on && was_on && (hold.refuse || hold.restore_wait);
            if (refuse_off && !hold.refuse)
            {
                ESP_LOGW("BLE", "Power off REFUSED: this boot restored a flight and "
                                "the FC has not been heard yet (#1723)");
            }
            else if (refuse_off)
            {
                ESP_LOGW("BLE", "Power off REFUSED: rocket is INFLIGHT "
                                "(FC frame %lu ms ago, silent-FC hold %lu s left)",
                         (unsigned long)hold.fc_age_ms,
                         (unsigned long)(hold.hold_left_ms / 1000U));
            }
            else if (want_on && power_off_after_camera)
            {
                power_off_after_camera = false;
                ESP_LOGI("BLE", "Deferred power off CANCELLED by a power-on "
                                "(the camera stop already sent stands)");
            }
            else if (want_on == was_on)
            {
                ESP_LOGI("BLE", "Power rail already %s, ignoring",
                         was_on ? "ON" : "OFF");
            }
            else if (want_on)
            {
                pwr_pin_on = true;
                // Exit low-power mode BEFORE powering peripherals — need
                // full CPU speed and no auto light-sleep during init.
                exitLowPowerMode();

                // Power on the FlightComputer + sensors. New PCB also gates
                // the GNSS rail off a separate enable that comes up at the
                // same time so the receiver can start its cold-start
                // acquisition concurrently with FC boot.
                digitalWrite(config::PWR_PIN, HIGH);
                if (config::GPS_PWR_PIN >= 0)
                {
                    digitalWrite(config::GPS_PWR_PIN, HIGH);
                }
                rail_rtc = {kRailRtcMagic, 1, 0, 0};  // #825: whole-struct write (see invariant)
                vTaskDelay(pdMS_TO_TICKS(500));  // Allow power rail to stabilize
                vTaskDelay(1);  // feed watchdog before long init
                initPeripherals();  // Initialize SPI, NAND, LoRa, I2C

                // Back to the fast rail-on config (low-power mode sets
                // 1024-sample averaging, ~680 ms a sample).
                if (ina230_ok) ina230ConfigureForRailOn();

                // Restore fast BLE connection params for file transfer
                if (ble_app.isConnected())
                {
                    requestFastBLEParams();
                }
            }
            else if (power_off_after_camera)
            {
                ESP_LOGI("BLE", "Power off already pending on the camera, ignoring");
            }
            else if (fcCameraEngagedNow())
            {
                // The rail drop cuts the camera's power too.  Close its file
                // first: ask the FC to stop it, and finish the power-off once
                // the FC reports it off (servicePowerOffAfterCamera).
                camera_recording_requested = false;
                camera_state_known = true;
                setPendingCommand(CAMERA_STOP);
                power_off_after_camera = true;
                power_off_after_camera_since_ms = millis();
                ESP_LOGW("PWR", "Power off deferred: camera is on — stopping it and "
                                "waiting for its file to close (up to %lu s)",
                         (unsigned long)(POWER_OFF_CAMERA_WAIT_MS / 1000U));
            }
            else
            {
                executePowerOff();
            }

            // Only on an actual state change — an ignored duplicate must not
            // claim the rail was switched, nor re-push config.
            // #834 item 2: a REFUSED off never changed the rail, so it must
            // not claim it did — the epilogue logs the transition, stalls the
            // loop 100 ms and re-pushes config, all of which are wrong (and
            // mid-flight, actively harmful) on a refusal.  Keyed on the rail
            // itself, so an off deferred on the camera (still ON) and a
            // cancel of one do not claim a transition either.
            if (pwr_pin_on != was_on)
            {
                ESP_LOGI("BLE", "Power rail: %s%s", pwr_pin_on ? "ON" : "OFF",
                         (plen >= 1) ? "" : " (legacy toggle)");

                // After power-on, NVS config is freshly loaded — resend config
                // readback so the app gets the actual persisted values.
                if (pwr_pin_on && ble_app.isConnected()) {
                    delay(100);  // let peripherals finish init
                    sendCurrentConfig();
                }
            }
        }
        else if (ble_cmd == 9)
        {
            // Phone time sync: [year_lo][year_hi][month][day][hour][minute][second]
            const uint8_t* payload = ble_app.getCommandPayload();
            const size_t plen = ble_app.getCommandPayloadLength();
            if (plen >= 7)
            {
                phone_utc_year   = payload[0] | ((uint16_t)payload[1] << 8);
                phone_utc_month  = payload[2];
                phone_utc_day    = payload[3];
                phone_utc_hour   = payload[4];
                phone_utc_minute = payload[5];
                phone_utc_second = payload[6];
                phone_sync_millis = millis();
                phone_time_valid = true;
                ESP_LOGI("BLE", "Time sync: %u-%02u-%02u %02u:%02u:%02u UTC",
                              phone_utc_year, phone_utc_month, phone_utc_day,
                              phone_utc_hour, phone_utc_minute, phone_utc_second);
            }
        }
        else if (ble_cmd == 10)
        {
            // Direct LoRa reconfig over BLE is no longer accepted on the
            // rocket side (#106).  LoRa link parameters are owned by the
            // base station; allowing the rocket to change them out-of-band
            // can desync the pair (the BS keeps its own copy in NVS and
            // never learns about a rocket-only change).  The iOS Settings
            // view should be sending cmd 10 to the BS, which then relays
            // via uplink cmd 10 (handled separately above) and persists.
            //
            // We send a config readback so the app's UI snaps back to the
            // rocket's actual LoRa values rather than appearing to apply.
            ESP_LOGW("BLE", "Cmd 10 refused on rocket: LoRa params are BS-controlled (#106). Send to base station instead.");
            sendCurrentConfig();
        }
        else if (ble_cmd == 11)
        {
            // Retired: sounds enable/disable.  The piezo is gone; an older
            // app may still send this, so swallow it rather than fall through
            // to the unknown-command path.
            ESP_LOGI("BLE", "Cmd 11 (sounds) ignored: no piezo on this rocket");
        }
        else if (ble_cmd == 12)
        {
            // Servo config: [bias1:2][bias2:2][bias3:2][bias4:2][hz:2][min:2][max:2][fin_min:4][fin_max:4] = 22 bytes
            const uint8_t* payload = ble_app.getCommandPayload();
            const size_t plen = ble_app.getCommandPayloadLength();
            if (plen >= sizeof(ServoConfigData))
            {
                                setPendingCommandWithConfig(SERVO_CONFIG_PENDING, SERVO_CONFIG_MSG, payload, sizeof(ServoConfigData));
                cacheServoConfig(payload, plen);
                ESP_LOGI("BLE", "Servo config queued for RocketComputer");
            }
        }
        else if (ble_cmd == 13)
        {
            // PID configuration: [kp:4f][ki:4f][kd:4f][min_cmd:4f][max_cmd:4f] = 20 bytes
            const uint8_t* payload = ble_app.getCommandPayload();
            const size_t plen = ble_app.getCommandPayloadLength();
            if (plen >= 20)
            {
                // #1727: cached and relayed only if the FC would take it.
                if (cachePIDConfig(payload, plen))
                {
                    setPendingCommandWithConfig(PID_CONFIG_PENDING, PID_CONFIG_MSG, payload, 20);
                    ESP_LOGI("BLE", "PID config queued for RocketComputer");
                }
                else
                {
                    // The apps write what they sent into their copy of the
                    // rocket's config before any answer; the readback puts
                    // back what the rocket holds.
                    config_readback_dirty = true;
                }
            }
        }
        else if (ble_cmd == 14)
        {
            // Servo control enable/disable: [enabled:1]
            const uint8_t* payload = ble_app.getCommandPayload();
            const size_t plen = ble_app.getCommandPayloadLength();
            if (plen >= 1)
            {
                bool enabled = (payload[0] != 0);
                cfg_servo_enabled = enabled;
                // #1158: persist it. cfg_servo_enabled was the only one of
                // three sibling settings handled neither way — cfg_gain_sched
                // is written to OC NVS by cmd 22 and reloaded at boot,
                // cfg_flight_stabilization_en is adopted from the FC's live bit every
                // NonSensor frame, and this one was RAM-only, re-initialising
                // to TRUE on every OC reboot. The FC persists it
                // (prefs "servo_en"), so after any OC-only reset — a cmd-8
                // power-off is an esp_restart() of the OC by design, and a
                // brownout or self-OTA does the same — the two boards
                // disagreed and the OC is the one the app believes. The app's
                // "rocket wins" adoption then overwrote the profile with true
                // and the next push sent cmd 14 ENABLE, silently re-arming fin
                // control the operator had deliberately disabled.
                //
                // #1708: the FC's config report now carries its own setting
                // (roll_ctrl), and the readback serves that once nothing staged
                // here is still on its way ("sensrc":"fc", rollReadback); this
                // cache answers with the rail off, before a report, and while a
                // command is on its way ("oc"). The apps take only the FC's.
                prefs.begin("servo", false);
                prefs.putBool("sen", enabled);
                prefs.end();
                stageRollSetting(ROLL_SET_SERVO, enabled);   // #1708: the readback waits for the FC's report
                ESP_LOGI("BLE", "Servo control: %s (pending for RocketComputer, saved to NVS)",
                              enabled ? "ENABLE" : "DISABLE");
            }
        }
        else if (ble_cmd == 20)
        {
            // Config readback request
            sendCurrentConfig();
        }
        else if (ble_cmd == 21)
        {
            // Gyro & accel calibration alone: the pre-#1600 app's, kept for it.
            setPendingCommand(GYRO_CAL_CMD);
            ESP_LOGI("BLE", "Gyro cal request -> FlightComputer");
        }
        else if (ble_cmd == 75)
        {
            // Pad calibration (#1600 phase 5): [iono i8 x8][gps_day u16 LE] —
            // the GPS broadcast ionosphere the app read from the day's
            // navigation file, and that file's date (0: the app has none).
            // The FC stores it for the raw-GNSS filter, runs the gyro/accel
            // window GYRO_CAL_CMD runs, and reports both as PAD_CAL_STATUS_MSG.
            // A bare 75 is a pad calibration with no ionosphere.
            const uint8_t* payload = ble_app.getCommandPayload();
            const size_t plen = ble_app.getCommandPayloadLength();
            PadCalConfigData cfg = {};
            if (plen >= sizeof(cfg))
            {
                memcpy(&cfg, payload, sizeof(cfg));
            }
            setPendingCommandWithConfig(PAD_CAL_PENDING, PAD_CAL_CONFIG_MSG, &cfg, sizeof(cfg));
            ESP_LOGI("BLE", "Pad calibration -> FlightComputer (ionosphere of GPS day %u)",
                     (unsigned)cfg.iono_gps_day);
        }
        else if (ble_cmd == 84)
        {
            // The broadcast ionosphere on its own: [iono i8 x8][gps_day u16 LE],
            // laid out as command 75 carries it. The app sends it when the
            // rocket's 0xD0 status shows an older set than the phone holds;
            // the FC stores it (iono_offer_policy.h) without opening the
            // gyro/accel window or restarting the pad average.
            const uint8_t* payload = ble_app.getCommandPayload();
            const size_t plen = ble_app.getCommandPayloadLength();
            if (plen >= sizeof(PadCalConfigData))
            {
                PadCalConfigData cfg = {};
                memcpy(&cfg, payload, sizeof(cfg));
                setPendingCommandWithConfig(IONO_SET_PENDING, PAD_CAL_CONFIG_MSG, &cfg, sizeof(cfg));
                ESP_LOGI("BLE", "Ionosphere of GPS day %u -> FlightComputer",
                         (unsigned)cfg.iono_gps_day);
            }
            else
            {
                ESP_LOGW("BLE", "Ionosphere: %u-byte payload, %u needed; dropped",
                         (unsigned)plen, (unsigned)sizeof(PadCalConfigData));
            }
        }
        else if (ble_cmd == 22)
        {
            // Gain schedule enable/disable: [enabled:1]
            const uint8_t* payload = ble_app.getCommandPayload();
            const size_t plen = ble_app.getCommandPayloadLength();
            if (plen >= 1) {
                bool enabled = (payload[0] != 0);
                cfg_gain_sched = enabled;
                stageRollSetting(ROLL_SET_GAIN_SCHED, enabled);   // #1708
                // Cache in OutComputer NVS for config readback
                prefs.begin("pid", false);
                prefs.putBool("gs", enabled);
                prefs.end();
                ESP_LOGI("BLE", "Gain schedule: %s -> FlightComputer",
                              enabled ? "ENABLE" : "DISABLE");
            }
        }
        else if (ble_cmd == 26)
        {
            // Roll profile set: [num_wp:1][pad:3][wp0_time:4f][wp0_angle:4f]...[wp7_time:4f][wp7_angle:4f]
            const uint8_t* payload = ble_app.getCommandPayload();
            const size_t plen = ble_app.getCommandPayloadLength();
            if (plen >= sizeof(RollProfileData))
            {
                // #1115: refuse an out-of-range profile HERE, so a garbage
                // waypoint never reaches the FC's NVS at all.  The FC gates it
                // again on both of its own acceptance points — this is not
                // redundancy for its own sake: the OC is the only hop that can
                // refuse the frame while the operator is still standing at the
                // pad with the app open, and it keeps the whole exchange out
                // of the flight task.  Both apps check the same bounds before
                // they send (settings_limits.json); from an older one a ten-digit
                // typo or a pasted "inf" arrives verbatim.  REJECT, never clamp —
                // see RollProfileGate.h.
                RollProfileData incoming;
                memcpy(&incoming, payload, sizeof(RollProfileData));
                const RollProfileRc prof_rc = rollProfileRc(incoming);
                if (prof_rc != ROLL_PROF_OK)
                {
                    ESP_LOGW("BLE", "Roll profile REJECTED (%s) — not relayed to RocketComputer",
                                  rollProfileRcName(prof_rc));
                    for (uint8_t i = 0; i < MAX_ROLL_WAYPOINTS &&
                                        i < incoming.num_waypoints; ++i)
                    {
                        ESP_LOGW("BLE", "  offered WP%d: t=%.1fs angle=%.1f",
                                      i, (double)incoming.waypoints[i].time_s,
                                      (double)incoming.waypoints[i].angle_deg);
                    }
                }
                else
                {
                    setPendingCommandWithConfig(ROLL_PROFILE_PENDING, ROLL_PROFILE_MSG, payload, sizeof(RollProfileData));
                    ESP_LOGI("BLE", "Roll profile (%d waypoints) queued for RocketComputer",
                                  payload[0]);
                }
            }
            else
            {
                ESP_LOGW("BLE", "Roll profile payload too short (%u < %u)",
                              (unsigned)plen, (unsigned)sizeof(RollProfileData));
            }
        }
        else if (ble_cmd == 27)
        {
            // Roll profile clear (no payload)
            setPendingCommand(ROLL_PROFILE_CLEAR);
            ESP_LOGI("BLE", "Roll profile CLEAR -> FlightComputer");
        }
        else if (ble_cmd == 28)
        {
            // Drift-Cast flight stabilization point (#435): relay the 20-byte
            // FlightStabilizationPointData {lat f64, lon f64, alt f32} LE to the FC.
            // No OC-side INFLIGHT gate here: the FC's state gate is
            // authoritative and its rejection is VISIBLE to the app via the
            // guid_target echo (unlike the LoRa path, which refuses INFLIGHT
            // below because it has no echo).
            const uint8_t* payload = ble_app.getCommandPayload();
            const size_t plen = ble_app.getCommandPayloadLength();
            if (plen >= sizeof(FlightStabilizationPointData))
            {
                setPendingCommandWithConfig(FLIGHT_STABILIZATION_POINT_PENDING, FLIGHT_STABILIZATION_POINT_MSG,
                                            payload, sizeof(FlightStabilizationPointData));
                ESP_LOGI("BLE", "Flight stabilization point queued for RocketComputer");
            }
            else
            {
                ESP_LOGW("BLE", "Flight stabilization point payload too short (%u < %u)",
                              (unsigned)plen, (unsigned)sizeof(FlightStabilizationPointData));
            }
        }
        else if (ble_cmd == 29)
        {
            // Servo replay: send flight data sample through control loop
            const uint8_t* payload = ble_app.getCommandPayload();
            const size_t plen = ble_app.getCommandPayloadLength();
            if (plen >= sizeof(ServoReplayData))
            {
                                setPendingCommandWithConfig(SERVO_REPLAY_PENDING, SERVO_REPLAY_MSG, payload, sizeof(ServoReplayData));
                ESP_LOGI("BLE", "Servo replay data queued");
            }
        }
        else if (ble_cmd == 30)
        {
            // Servo replay: stop
            setPendingCommand(SERVO_REPLAY_STOP);
            ESP_LOGI("BLE", "Servo replay stop");
        }
        else if (ble_cmd == 31)
        {
            // Roll control config (RollControlConfigData, 20 B):
            // [use_angle_control:1][pad:1][roll_delay_ms:2]
            // [kp_angle_rate_cap_dps:4][kp_angle:4][integral_sep_threshold_dps:4]
            // [roll_min_speed_mps:4]
            // Relay the FULL struct: the FC's readConfigFrame matches on an
            // exact payload length, so a short copy is not merely truncated —
            // the frame is never found and every roll-control setting is
            // silently dropped.
            //
            // A phone built before the speed gate sends only the first 16
            // bytes.  Pad that to the full struct with roll_min_speed_mps = 0
            // (gate off, which is what that app means) instead of refusing it,
            // so an older app on newer firmware still configures roll control.
            const uint8_t* payload = ble_app.getCommandPayload();
            const size_t plen = ble_app.getCommandPayloadLength();
            if (plen >= ROLL_CTRL_CONFIG_LEN_V1)
            {
                uint8_t rc_buf[sizeof(RollControlConfigData)] = {};
                const size_t copy_len = (plen < sizeof(rc_buf)) ? plen : sizeof(rc_buf);
                memcpy(rc_buf, payload, copy_len);
                setPendingCommandWithConfig(ROLL_CTRL_CONFIG_PENDING, ROLL_CTRL_CONFIG_MSG, rc_buf, sizeof(rc_buf));
                cacheRollControlConfig(rc_buf, sizeof(rc_buf));
                ESP_LOGI("BLE", "Roll control config queued (%u B in%s)",
                    (unsigned)plen,
                    (plen < sizeof(RollControlConfigData)) ? ", legacy - speed gate off" : "");
            }
            else
            {
                ESP_LOGW("BLE", "Roll control config too short (%u < %u)",
                    (unsigned)plen, (unsigned)ROLL_CTRL_CONFIG_LEN_V1);
            }
        }
        else if (ble_cmd == 32)
        {
            // Flight stabilization enable/disable: [enabled:1]
            const uint8_t* payload = ble_app.getCommandPayload();
            const size_t plen = ble_app.getCommandPayloadLength();
            if (plen >= 1) {
                bool enabled = (payload[0] != 0);
                cfg_flight_stabilization_en = enabled;
                setPendingCommand(enabled ? FLIGHT_STABILIZATION_ENABLE : FLIGHT_STABILIZATION_DISABLE);
                // Cache in NVS so config readback stays in sync
                Preferences prefs;
                prefs.begin("guid", false);
                prefs.putBool("en", enabled);
                prefs.end();
                ESP_LOGI("BLE", "Flight stabilization: %s", enabled ? "ENABLE" : "DISABLE");
            }
        }
        else if (ble_cmd == 65)
        {
            // Full flight stabilization config (FlightStabilizationConfigFrame): relay the whole frame to the FC.
            // A 45-byte frame from an app that predates the tilt limits, or a
            // 53-byte one from an app that predates the rate and tilt terms,
            // is relayed with its tail zero-filled; the FC reads that as "keep
            // what you have" (FlightStabilizationConfigFrame).
            const uint8_t* payload = ble_app.getCommandPayload();
            const size_t plen = ble_app.getCommandPayloadLength();
            if (plen >= sizeof(FlightStabilizationConfigData))
            {
                uint8_t frame[sizeof(FlightStabilizationConfigFrame)] = {};
                memcpy(frame, payload, plen < sizeof(frame) ? plen : sizeof(frame));
                setPendingCommandWithConfig(FLIGHT_STABILIZATION_CONFIG_PENDING, FLIGHT_STABILIZATION_CONFIG_MSG, frame, sizeof(frame));
                ESP_LOGI("BLE", "Flight stabilization config queued for RocketComputer (%u-byte app frame)",
                         (unsigned)plen);
            }
        }
        else if (ble_cmd == 66)
        {
            // Full fin layout (FinConfigData): relay the whole struct to the FC
            const uint8_t* payload = ble_app.getCommandPayload();
            const size_t plen = ble_app.getCommandPayloadLength();
            if (plen >= sizeof(FinConfigData))
            {
                                setPendingCommandWithConfig(FIN_CONFIG_PENDING, FIN_CONFIG_MSG, payload, sizeof(FinConfigData));
                ESP_LOGI("BLE", "Fin layout queued for RocketComputer");
            }
        }
        else if (ble_cmd == 33)
        {
            // Camera type config: [camera_type:1]
            const uint8_t* payload = ble_app.getCommandPayload();
            const size_t plen = ble_app.getCommandPayloadLength();
            if (plen >= 1 && payload[0] <= CAM_TYPE_RUNCAM) {
                cfg_camera_type = payload[0];
                // Send to FC via I2C config
                CameraConfigData cam_cfg;
                cam_cfg.camera_type = cfg_camera_type;
                                setPendingCommandWithConfig(CAMERA_CONFIG_PENDING, CAMERA_CONFIG_MSG, &cam_cfg, sizeof(cam_cfg));
                // Cache in NVS
                Preferences prefs;
                prefs.begin("cam", false);
                prefs.putUChar("type", cfg_camera_type);
                prefs.end();
                ESP_LOGI("BLE", "Camera type: %u (%s)",
                         cfg_camera_type,
                         cfg_camera_type == CAM_TYPE_GOPRO ? "GoPro" :
                         cfg_camera_type == CAM_TYPE_RUNCAM ? "RunCam" : "None");
            }
        }
        else if (ble_cmd == 64)
        {
            // IMU mounting orientation: [setting:1] — IMU_ORIENT_AUTO or
            // a TR_Orientation code (0..23, manual incl. roll clocking).
            const uint8_t* payload = ble_app.getCommandPayload();
            const size_t plen = ble_app.getCommandPayloadLength();
            if (plen >= 1 &&
                (payload[0] == IMU_ORIENT_AUTO || payload[0] < ORIENT_CODE_COUNT))
            {
                cfg_imu_orient = payload[0];
                stageImuOrientConfig();
                Preferences prefs;
                prefs.begin("orient", false);
                prefs.putUChar("set", cfg_imu_orient);
                prefs.end();
                ESP_LOGI("BLE", "IMU orientation setting: %s",
                         cfg_imu_orient == IMU_ORIENT_AUTO
                             ? "AUTO" : orientCodeName(cfg_imu_orient));
            }
        }
        else if (ble_cmd == 67)
        {
            // IMU logging rate: [rate_hz:2 LE] — IMU_RATE_DYNAMIC (0, "4k
            // Dynamic"), IMU_RATE_DYNAMIC_8K (1) or a whitelisted ISM6HG256
            // ODR, up to this board's IMU_RATE_MAX_HZ.  Relayed to the FC,
            // which applies the ODR live (except INFLIGHT) and persists it in
            // FC NVS.  The FC checks the same limit for the same board.  Where
            // its receiver lowers the limit (imuRateMaxNow: the mosaic-G5) both
            // keep the setting as sent and the FC flies the fastest that fits,
            // which the readback's "irate" reports: checking the lower limit
            // here would refuse what the FC keeps, or keep what it refuses
            // before its identity push has named the receiver.
            const uint8_t* payload = ble_app.getCommandPayload();
            const size_t plen = ble_app.getCommandPayloadLength();
            if (plen >= 2)
            {
                uint16_t rate_hz;
                memcpy(&rate_hz, payload, sizeof(rate_hz));
                if (imuRateSettingValid(rate_hz, config::IMU_RATE_MAX_HZ))
                {
                    cfg_imu_rate = rate_hz;
                    stageImuRateConfig();
                    Preferences p2;
                    p2.begin("imurate", false);
                    p2.putUShort("hz", cfg_imu_rate);
                    p2.end();
                    if (imuRateIsDynamic(rate_hz))
                    {
                        ESP_LOGI("BLE", "IMU logging rate: DYNAMIC (%u Hz boost) -> FlightComputer",
                                 (unsigned)imuRatePeakHz(rate_hz));
                    }
                    else
                    {
                        ESP_LOGI("BLE", "IMU logging rate: %u Hz -> FlightComputer",
                                 (unsigned)cfg_imu_rate);
                    }
                }
                else
                {
                    ESP_LOGW("BLE", "IMU logging rate setting %u rejected "
                                    "(not dynamic or an ODR step up to %u Hz)",
                             (unsigned)rate_hz, (unsigned)config::IMU_RATE_MAX_HZ);
                }
            }
        }
        else if (ble_cmd == 79)
        {
            // GNSS log setting: [setting:1] — GNSS_LOG_DETAILED (0, every SBF
            // block of a mosaic-G5) or GNSS_LOG_REDUCED (1, its raw
            // measurements once a second, which lets the IMU fly 8k).
            // Relayed to the FC, which applies it (except INFLIGHT) and keeps
            // it in FC NVS. With a mosaic-G5 it moves the IMU limit, so the
            // readback goes out again and the apps' rate menus follow.
            const uint8_t* payload = ble_app.getCommandPayload();
            const size_t plen = ble_app.getCommandPayloadLength();
            if (plen >= 1)
            {
                const uint8_t setting = payload[0];
                if (gnssLogSettingValid(setting))
                {
                    const uint16_t imu_max_was = imuRateMaxNow();
                    cfg_gnss_log = setting;
                    stageGnssLogConfig();
                    Preferences p2;
                    p2.begin("gnsslog", false);
                    p2.putUChar("set", cfg_gnss_log);
                    p2.end();
                    ESP_LOGI("BLE", "GNSS log: %s -> FlightComputer", gnssLogName(setting));
                    if (imuRateMaxNow() != imu_max_was)
                    {
                        ESP_LOGI("CFG", "GNSS log %s with the %s: IMU rates up to %u Hz",
                                 gnssLogName(setting), gnssTypeName(fc_gnss_type), (unsigned)imuRateMaxNow());
                        config_readback_dirty = true;
                    }
                }
                else
                {
                    ESP_LOGW("BLE", "GNSS log setting %u rejected (not detailed or reduced)",
                             (unsigned)setting);
                }
            }
        }
        else if (ble_cmd == 81)
        {
            // GNSS antenna offset: [known:1][x_mm:2][y_mm:2][z_mm:2], LE — the
            // antenna's phase centre from the FC's IMU in the board's own frame
            // (known 1), or unknown (known 0, every component 0). Relayed to the
            // FC, which keeps it in FC NVS and gives it to the mosaic image's
            // navigation filter on the ground (one it gets INFLIGHT is held
            // until it is not). The readback serves this value until an FC
            // report carries it (or the FC is found not to take it), then the
            // FC's report, so the app hears what the FC applied.
            const uint8_t* payload = ble_app.getCommandPayload();
            const size_t plen = ble_app.getCommandPayloadLength();
            if (plen >= sizeof(AntennaOffsetConfigData))
            {
                AntennaOffsetConfigData a;
                memcpy(&a, payload, sizeof(a));
                if (antennaOffsetValid(a))
                {
                    setAntennaCache(a);
                    stageAntennaConfig(a);
                    Preferences p2;
                    p2.begin("antenna", false);
                    p2.putBytes("ofs", &a, sizeof(a));
                    p2.end();
                    if (a.known)
                        ESP_LOGI("BLE", "GNSS antenna offset: board X %d, Y %d, Z %d mm -> FlightComputer",
                                 (int)a.x_mm, (int)a.y_mm, (int)a.z_mm);
                    else
                        ESP_LOGI("BLE", "GNSS antenna offset: unknown -> FlightComputer");
                    config_readback_dirty = true;
                }
                else
                {
                    ESP_LOGW("BLE", "GNSS antenna offset rejected (known %u, %d/%d/%d mm: over %d mm, or not 0 "
                                    "when unknown)",
                             (unsigned)a.known, (int)a.x_mm, (int)a.y_mm, (int)a.z_mm, (int)ANTENNA_OFFSET_MAX_MM);
                }
            }
        }
        else if (ble_cmd == LORA_CMD_SET_REGION)
        {
            // LoRa region override: [code], 0 = Automatic.  Works with the FC
            // rail off: it is NVS, and the radio takes it when it comes up.
            const uint8_t* payload = ble_app.getCommandPayload();
            if (ble_app.getCommandPayloadLength() >= 1)
            {
                (void)applyLoraRegionOverride(payload[0], "BLE");
            }
        }
        else if (ble_cmd == LORA_CMD_SET_PAD_FULL_RATE)
        {
            // Pad telemetry rate: [full], 1 = Full rate, 0 = Automatic.
            const uint8_t* payload = ble_app.getCommandPayload();
            if (ble_app.getCommandPayloadLength() >= 1)
            {
                (void)applyLoraPadFullRate(payload[0] != 0, "BLE");
            }
        }
        else if (ble_cmd == BLE_CMD_SET_BATTERY_TYPE)
        {
            // What the pack is: [type], 0 = LiPo or Li-ion, 1 = LiFePO4.
            const uint8_t* payload = ble_app.getCommandPayload();
            if (ble_app.getCommandPayloadLength() >= 1)
            {
                applyBatteryType(payload[0]);
            }
        }
        else if (ble_cmd == BLE_CMD_SET_PHONE_REGION)
        {
            // The phone's region from its own location: [code], 0 = none.
            const uint8_t* payload = ble_app.getCommandPayload();
            if (ble_app.getCommandPayloadLength() >= 1)
            {
                applyLoraPhoneRegion(payload[0]);
            }
        }
        else if (ble_cmd == LORA_CMD_SET_TX_DISABLED)
        {
            // "LoRa off": [disabled:1] — 1 mutes every LoRa transmit, 0
            // resumes.  Same constant (and therefore the same number) as the
            // uplink command, so the app's toggle means one thing whether it
            // reaches the rocket over BLE or relayed through the base station.
            //
            // Rail state is irrelevant: with the FC rail off the radio isn't
            // even initialized, and the setting simply sits in NVS until
            // initPeripherals reads it — which is exactly how an operator
            // arms "fly quiet" before powering the stack up.
            const uint8_t* payload = ble_app.getCommandPayload();
            const size_t plen = ble_app.getCommandPayloadLength();
            if (plen >= 1)
            {
                (void)applyLoRaTxMute(payload[0] != 0, "BLE");
            }
        }
#if defined(TR_TEST_CFG_DROP)
        else if (ble_cmd == 200)
        {
            // Bench-only: arm config-frame drops, see test_cfg_drop_count.
            const uint8_t* payload = ble_app.getCommandPayload();
            const size_t plen = ble_app.getCommandPayloadLength();
            if (plen >= 2)
            {
                test_cfg_drop_count = payload[0];
                test_cfg_drop_type  = payload[1];
                ESP_LOGW("BLE", "[TEST] armed %u config-frame drop(s) of type 0x%02X (cfgdrop hook)",
                         (unsigned)payload[0], (unsigned)payload[1]);
            }
        }
#endif
        else if (ble_cmd == 34)
        {
            // Pyro config: PyroConfigFrame = 4 × {enabled:1, mode:1, value:4f}
            // (24 bytes), then the ascent channels' tilt when it fires (4 × u8)
            // and the rest of their limits (PyroAscentLimitsData, 48 bytes, delay
            // until last).
            // An app that predates the ascent modes sends the 24 bytes; the
            // tail is zero-filled, which refuses an ascent channel (it has none
            // to send) and leaves a recovery channel as it was. One that
            // predates the limits sends 28: theirs read "not given", and its
            // channels fly as that app set them (PyroConfigGate.h).
            const uint8_t* payload = ble_app.getCommandPayload();
            const size_t plen = ble_app.getCommandPayloadLength();
            if (plen >= sizeof(PyroConfigData)) {
                PyroConfigFrame frame = {};
                memcpy(&frame, payload, plen < sizeof(frame) ? plen : sizeof(frame));
                const PyroConfigData& pcfg = frame.config;
                const PyroConfigVerdict verdict = pyroConfigCheck(frame);
                if (verdict.rc != PYRO_CFG_OK) {
                    // #1775: refuse it HERE, so the bad config reaches neither this
                    // cache, this NVS nor the FC (which checks it again). REFUSE,
                    // never clamp (PyroConfigGate.h). The iOS dashboard sheet writes
                    // the offered value into its own cache before sending, so the
                    // readback is re-sent now: the tiles then show what the rocket
                    // holds, from the FC's report or this cache.
                    ESP_LOGW("BLE", "Pyro config REFUSED (channel %u: %s), not relayed or saved: "
                                    "ch1=%u/%u/%.1f  ch2=%u/%u/%.1f  ch3=%u/%u/%.1f  ch4=%u/%u/%.1f  "
                                    "tilt=[%u %u %u %u] ever=[%u %u %u %u] minh=[%.1f %.1f %.1f %.1f] "
                                    "minc=[%.1f %.1f %.1f %.1f] until=[%u/%u %u/%u %u/%u %u/%u] (%u-byte frame)",
                             (unsigned)verdict.channel, pyroConfigRcName(verdict.rc),
                             pcfg.ch1_enabled, pcfg.ch1_trigger_mode, (double)pcfg.ch1_trigger_value,
                             pcfg.ch2_enabled, pcfg.ch2_trigger_mode, (double)pcfg.ch2_trigger_value,
                             pcfg.ch3_enabled, pcfg.ch3_trigger_mode, (double)pcfg.ch3_trigger_value,
                             pcfg.ch4_enabled, pcfg.ch4_trigger_mode, (double)pcfg.ch4_trigger_value,
                             (unsigned)frame.ascent.max_tilt_deg[0], (unsigned)frame.ascent.max_tilt_deg[1],
                             (unsigned)frame.ascent.max_tilt_deg[2], (unsigned)frame.ascent.max_tilt_deg[3],
                             (unsigned)frame.limits.max_tilt_ever_deg[0], (unsigned)frame.limits.max_tilt_ever_deg[1],
                             (unsigned)frame.limits.max_tilt_ever_deg[2], (unsigned)frame.limits.max_tilt_ever_deg[3],
                             (double)frame.limits.min_height_m[0], (double)frame.limits.min_height_m[1],
                             (double)frame.limits.min_height_m[2], (double)frame.limits.min_height_m[3],
                             (double)frame.limits.min_climb_mps[0], (double)frame.limits.min_climb_mps[1],
                             (double)frame.limits.min_climb_mps[2], (double)frame.limits.min_climb_mps[3],
                             (unsigned)frame.limits.until_tilt_deg[0], (unsigned)frame.limits.until_max_ms[0],
                             (unsigned)frame.limits.until_tilt_deg[1], (unsigned)frame.limits.until_max_ms[1],
                             (unsigned)frame.limits.until_tilt_deg[2], (unsigned)frame.limits.until_max_ms[2],
                             (unsigned)frame.limits.until_tilt_deg[3], (unsigned)frame.limits.until_max_ms[3],
                             (unsigned)plen);
                    sendPyroConfigReadback();
                } else {
                    const uint8_t en[4]   = { pcfg.ch1_enabled,      pcfg.ch2_enabled,
                                              pcfg.ch3_enabled,      pcfg.ch4_enabled };
                    const uint8_t mode[4] = { pcfg.ch1_trigger_mode, pcfg.ch2_trigger_mode,
                                              pcfg.ch3_trigger_mode, pcfg.ch4_trigger_mode };
                    const float   val[4]  = { pcfg.ch1_trigger_value, pcfg.ch2_trigger_value,
                                              pcfg.ch3_trigger_value, pcfg.ch4_trigger_value };
                    for (int i = 0; i < 4; ++i) {
                        cfg_pyro_enabled[i]       = en[i];
                        cfg_pyro_trigger_mode[i]  = mode[i];
                        cfg_pyro_trigger_value[i] = val[i];
                        cfg_pyro_max_tilt[i]      = frame.ascent.max_tilt_deg[i];
                    }
                    cfg_pyro_limits = frame.limits;
                    // Queue for FC via I2C: the whole 76-byte frame
                    setPendingCommandWithConfig(PYRO_CONFIG_PENDING, PYRO_CONFIG_MSG, &frame, sizeof(frame));
                    // Persist to NVS: "cfg" stays the 24-byte record older
                    // firmware reads; the tilt when it fires and the rest of
                    // the ascent limits go in keys of their own (as the FC
                    // keeps them).
                    Preferences prefs;
                    prefs.begin("pyro", false);
                    size_t written = prefs.putBytes("cfg", &pcfg, sizeof(pcfg));
                    written += prefs.putBytes("asc", &frame.ascent, sizeof(frame.ascent));
                    written += prefs.putBytes("ascl", &frame.limits, sizeof(frame.limits));
                    prefs.end();
                    ESP_LOGI("BLE", "Pyro config: ch1=%u/%u/%.1f  ch2=%u/%u/%.1f  ch3=%u/%u/%.1f  ch4=%u/%u/%.1f  "
                                    "tilt=[%u %u %u %u] ever=[%u %u %u %u] minh=[%.1f %.1f %.1f %.1f] "
                                    "minc=[%.1f %.1f %.1f %.1f] until=[%u/%u %u/%u %u/%u %u/%u] (%u-byte app frame, NVS wrote %u bytes)",
                             pcfg.ch1_enabled, pcfg.ch1_trigger_mode, (double)pcfg.ch1_trigger_value,
                             pcfg.ch2_enabled, pcfg.ch2_trigger_mode, (double)pcfg.ch2_trigger_value,
                             pcfg.ch3_enabled, pcfg.ch3_trigger_mode, (double)pcfg.ch3_trigger_value,
                             pcfg.ch4_enabled, pcfg.ch4_trigger_mode, (double)pcfg.ch4_trigger_value,
                             (unsigned)frame.ascent.max_tilt_deg[0], (unsigned)frame.ascent.max_tilt_deg[1],
                             (unsigned)frame.ascent.max_tilt_deg[2], (unsigned)frame.ascent.max_tilt_deg[3],
                             (unsigned)frame.limits.max_tilt_ever_deg[0], (unsigned)frame.limits.max_tilt_ever_deg[1],
                             (unsigned)frame.limits.max_tilt_ever_deg[2], (unsigned)frame.limits.max_tilt_ever_deg[3],
                             (double)frame.limits.min_height_m[0], (double)frame.limits.min_height_m[1],
                             (double)frame.limits.min_height_m[2], (double)frame.limits.min_height_m[3],
                             (double)frame.limits.min_climb_mps[0], (double)frame.limits.min_climb_mps[1],
                             (double)frame.limits.min_climb_mps[2], (double)frame.limits.min_climb_mps[3],
                             (unsigned)frame.limits.until_tilt_deg[0], (unsigned)frame.limits.until_max_ms[0],
                             (unsigned)frame.limits.until_tilt_deg[1], (unsigned)frame.limits.until_max_ms[1],
                             (unsigned)frame.limits.until_tilt_deg[2], (unsigned)frame.limits.until_max_ms[2],
                             (unsigned)frame.limits.until_tilt_deg[3], (unsigned)frame.limits.until_max_ms[3],
                             (unsigned)plen, (unsigned)written);
                }
            } else {
                ESP_LOGW("BLE", "Pyro config: payload too short (%u < %u)",
                         (unsigned)plen, (unsigned)sizeof(PyroConfigData));
            }
        }
        else if (ble_cmd == 35)
        {
            // Pyro continuity test — 1 byte payload: channel (1..4)
            const uint8_t* payload = ble_app.getCommandPayload();
            const size_t plen = ble_app.getCommandPayloadLength();
            uint8_t ch = (plen >= 1) ? payload[0] : 0;
            const uint32_t age_ms = ble_app.getCommandAgeMs();
            if (ch < 1 || ch > 4) {
                ESP_LOGW("BLE", "Pyro continuity test: invalid channel %u", ch);
            } else if (PyroTestAgePolicy::refuseOnArrival(35, age_ms)) {
                // It sat in the Bluetooth ring while this loop was busy, most
                // likely streaming a file to the phone. The test arms the
                // channel, and the operator meant then, not now.
                ble_app.sendPyroTestRefusal(35, ch, PyroTestAgePolicy::kRefusalTooOld);
                ESP_LOGW("BLE", "Pyro continuity test CH%u refused: it waited %lu ms (limit %lu)", ch,
                         (unsigned long)age_ms, (unsigned long)PyroTestAgePolicy::kMaxAgeMs);
            } else if (inflightHold().refuse) {
                // #1147 item 9: the LoRa twin of this command refuses while
                // INFLIGHT; the BLE half never inherited the rule. Reachable
                // even though both shipped apps hide the buttons in flight —
                // via the command ring drained after the state flipped, an
                // older or third-party app, or a stale telemetry state.
                // Uses #1162's BOUNDED hold, not a raw INFLIGHT test, so a
                // silent FC still releases once no flight could remain.
                ble_app.sendPyroTestRefusal(35, ch, 2 /* rocket INFLIGHT */);
                ESP_LOGW("BLE", "Pyro continuity test CH%u refused: rocket is INFLIGHT (#1147)", ch);
            } else if (!pwr_pin_on) {
                // Rail off: the FC queue would HOLD this and deliver the
                // momentary ARM pulse at the next power-on (see the queue
                // header's pyro exception). Refuse and tell the app.
                ble_app.sendPyroTestRefusal(35, ch, 1 /* FC rail off */);
                ESP_LOGW("BLE", "Pyro continuity test CH%u refused: FC rail off"
                                " (queued arm pulse would deliver at power-on)", ch);
            } else {
                setPendingCommandWithConfig(PYRO_CONT_TEST, PYRO_CONT_TEST, &ch, 1, age_ms);
                ESP_LOGI("BLE", "Pyro continuity test CH%u", ch);
            }
        }
        else if (ble_cmd == 36)
        {
            // Pyro test fire — 1 byte payload: channel (1..4)
            const uint8_t* payload = ble_app.getCommandPayload();
            const size_t plen = ble_app.getCommandPayloadLength();
            uint8_t ch = (plen >= 1) ? payload[0] : 0;
            const uint32_t age_ms = ble_app.getCommandAgeMs();
            if (ch < 1 || ch > 4) {
                ESP_LOGW("BLE", "Pyro test fire: invalid channel %u", ch);
            } else if (PyroTestAgePolicy::refuseOnArrival(36, age_ms)) {
                // It sat in the Bluetooth ring while this loop was busy, most
                // likely streaming a file to the phone. That countdown is long
                // over, and somebody may be at the rocket by now.
                ble_app.sendPyroTestRefusal(36, ch, PyroTestAgePolicy::kRefusalTooOld);
                ESP_LOGW("BLE", "Pyro test fire CH%u refused: it waited %lu ms (limit %lu)", ch,
                         (unsigned long)age_ms, (unsigned long)PyroTestAgePolicy::kMaxAgeMs);
            } else if (inflightHold().refuse) {
                // #1147 item 9: the LoRa twin of this command refuses while
                // INFLIGHT; the BLE half never inherited the rule. Reachable
                // even though both shipped apps hide the buttons in flight —
                // via the command ring drained after the state flipped, an
                // older or third-party app, or a stale telemetry state.
                // Uses #1162's BOUNDED hold, not a raw INFLIGHT test, so a
                // silent FC still releases once no flight could remain.
                ble_app.sendPyroTestRefusal(36, ch, 2 /* rocket INFLIGHT */);
                ESP_LOGW("BLE", "Pyro test fire CH%u refused: rocket is INFLIGHT (#1147)", ch);
            } else if (!pwr_pin_on) {
                // Rail off: the FC queue would HOLD this and FIRE the channel
                // at the next power-on — a latent fire delivered while someone
                // may be handling the rocket (see the queue header's pyro
                // exception). Refuse and tell the app.
                ble_app.sendPyroTestRefusal(36, ch, 1 /* FC rail off */);
                ESP_LOGW("BLE", "Pyro test fire CH%u refused: FC rail off"
                                " (queued fire would deliver at power-on)", ch);
            } else if (packRefusesFireTest()) {
                // The wrong pack for this board (pack_overvoltage_policy.h).
                // Consent would stay low anyway; say so instead of running a
                // test that fires nothing.
                ble_app.sendPyroTestRefusal(36, ch, 3 /* pack overvoltage */);
                ESP_LOGW("BLE", "Pyro test fire CH%u refused: pack over %.1f V, 2S only",
                         ch, (double)PackOvervoltage::kOverV);
            } else {
                setPendingCommandWithConfig(PYRO_FIRE_TEST, PYRO_FIRE_TEST, &ch, 1, age_ms);
                ESP_LOGI("BLE", "Pyro test fire CH%u", ch);
            }
        }
        // ---- Device Identity Commands ----
        else if (ble_cmd == 40)
        {
            // Set unit name — payload is UTF-8 string, max 20 bytes
            const uint8_t* payload = ble_app.getCommandPayload();
            const size_t plen = ble_app.getCommandPayloadLength();
            if (plen > 0 && plen <= 20 &&
                !tr_json::isPlainString((const char*)payload, plen))
            {
                // #1155 item 4: a quote, backslash or control byte would break the
                // config_identity readback both apps parse strictly. Refused here so
                // the advertising name and the LoRa beacon stay plain as well.
                ESP_LOGW("BLE", "Unit name refused: quote, backslash or control byte in payload");
            }
            else if (plen > 0 && plen <= 20)
            {
                char new_name[24];
                memcpy(new_name, payload, plen);
                new_name[plen] = '\0';
                strncpy(unit_name, new_name, sizeof(unit_name) - 1);
                unit_name[sizeof(unit_name) - 1] = '\0';
                // Persist to NVS
                Preferences prefs;
                prefs.begin("identity", false);
                prefs.putBytes("un", new_name, strlen(new_name) + 1);
                prefs.end();
                // Update BLE advertising name
                ble_app.setName(unit_name);
                // Send updated identity readback to app
                sendCurrentConfig();
                ESP_LOGI("BLE", "Unit name set: %s", unit_name);
            }
        }
        else if (ble_cmd == 41)
        {
            // Set network_id — payload: [nid:1]
            const uint8_t* payload = ble_app.getCommandPayload();
            const size_t plen = ble_app.getCommandPayloadLength();
            if (plen >= 1)
            {
                const bool changed = (payload[0] != network_id);
                network_id = payload[0];
                Preferences prefs;
                prefs.begin("identity", false);
                prefs.putUChar("nid", network_id);
                prefs.end();
                sendCurrentConfig();
                ESP_LOGI("BLE", "Network ID set: %u", (unsigned)network_id);
                // Transmit slots: the grid was laid out for the old identity,
                // and a rocket renamed off a shared ID may sit on another's
                // grid point — drop it and move to a random phase.
                if (changed)
                {
                    loraSlotUnlock("network ID changed");
                    loraRandomizeTxPhase("network ID changed");
                }
            }
        }
        else if (ble_cmd == 42)
        {
            // Set rocket_id — payload: [rid:1]
            const uint8_t* payload = ble_app.getCommandPayload();
            const size_t plen = ble_app.getCommandPayloadLength();
            if (plen >= 1 && payload[0] > 0 && payload[0] < 255)
            {
                const bool changed = (payload[0] != rocket_id);
                rocket_id = payload[0];
                Preferences prefs;
                prefs.begin("identity", false);
                prefs.putUChar("rid", rocket_id);
                prefs.end();
                sendCurrentConfig();
                ESP_LOGI("BLE", "Rocket ID set: %u", (unsigned)rocket_id);
                // Transmit slots: a rocket that shared an ID with another may
                // have followed that ID's adjusts onto the other's grid point
                // (bench 2026-10-21) — drop the lock and move to a random phase.
                if (changed)
                {
                    loraSlotUnlock("rocket ID changed");
                    loraRandomizeTxPhase("rocket ID changed");
                }
            }
        }
        // ---- Magnetometer hard-iron calibration (issue #96) ----
        // Four single-byte commands grouped at 50–53.  Each is a thin
        // pass-through: setPendingCommand routes to the FC over I2C, FC
        // owns all the state-machine + sphere-fit logic.
        else if (ble_cmd == 50)
        {
            setPendingCommand(MAG_CAL_START);
            ESP_LOGI("BLE", "Mag cal START -> FlightComputer");
        }
        else if (ble_cmd == 51)
        {
            setPendingCommand(MAG_CAL_ABORT);
            ESP_LOGI("BLE", "Mag cal ABORT -> FlightComputer");
        }
        else if (ble_cmd == 52)
        {
            setPendingCommand(MAG_CAL_ACCEPT);
            ESP_LOGI("BLE", "Mag cal ACCEPT -> FlightComputer");
        }
        else if (ble_cmd == 53)
        {
            setPendingCommand(MAG_CAL_RETRY);
            ESP_LOGI("BLE", "Mag cal RETRY -> FlightComputer");
        }
        else if (ble_cmd == 54)
        {
            setPendingCommand(MAG_CAL_COMPUTE_FIT);
            ESP_LOGI("BLE", "Mag cal COMPUTE_FIT -> FlightComputer");
        }
        // #148 — user-driven verify completion / reset.
        else if (ble_cmd == 56)
        {
            setPendingCommand(MAG_CAL_VERIFY_DONE);
            ESP_LOGI("BLE", "Mag cal VERIFY_DONE -> FlightComputer");
        }
        else if (ble_cmd == 57)
        {
            setPendingCommand(MAG_CAL_VERIFY_RESET);
            ESP_LOGI("BLE", "Mag cal VERIFY_RESET -> FlightComputer");
        }
        // #148 — user-override save (user explicitly accepting a
        // borderline cal where the iOS-side gates are partially red).
        else if (ble_cmd == 58)
        {
            setPendingCommand(MAG_CAL_FORCE_APPLY);
            ESP_LOGI("BLE", "Mag cal FORCE_APPLY -> FlightComputer");
        }
        // Issue #132 — app pushes the cal it has saved for this board back into
        // FC NVS when it connects.  14-byte payload mirrors the
        // values cmd 52 would have persisted after a fresh sphere fit.
        else if (ble_cmd == 55)
        {
            const uint8_t* payload = ble_app.getCommandPayload();
            const size_t plen = ble_app.getCommandPayloadLength();
            if (plen >= sizeof(MagCalApplyData))
            {
                                setPendingCommandWithConfig(MAG_CAL_APPLY_PENDING, MAG_CAL_APPLY_MSG, payload, sizeof(MagCalApplyData));
                ESP_LOGI("BLE", "Mag cal APPLY queued for FlightComputer");
            }
            else
            {
                ESP_LOGW("BLE", "Mag cal APPLY: payload too short (%u < %u)",
                              (unsigned)plen, (unsigned)sizeof(MagCalApplyData));
            }
        }
        // #132 saved-cal READ + sensor APPLY/READ.  Renumbered from
        // 56/57/58 to 61/62/63: the #148 mag-cal verify commands
        // (VERIFY_DONE/RESET/FORCE_APPLY) own 56/57/58 and are matched first
        // in this if/else-if chain, so at 56/57/58 these three branches were
        // dead and the app's connect-time cal reads mis-fired as
        // mag-verify commands.  Must stay in sync with BLEDevice.swift
        // (sendMagCalRead / sendSensorCalApply / sendSensorCalRead).
        else if (ble_cmd == 61)
        {
            setPendingCommand(MAG_CAL_READ);
            ESP_LOGI("BLE", "Mag cal READ -> FlightComputer");
        }
        // Issue #132 — app pushes the sensor cal (gyro + high-g) it has saved
        // for this board back into FC NVS when it connects.
        // (Renumbered 57 -> 62, see note on the MAG_CAL_READ case above.)
        else if (ble_cmd == 62)
        {
            const uint8_t* payload = ble_app.getCommandPayload();
            const size_t plen = ble_app.getCommandPayloadLength();
            if (plen >= sizeof(SensorCalApplyData))
            {
                                setPendingCommandWithConfig(SENSOR_CAL_APPLY_PENDING, SENSOR_CAL_APPLY_MSG, payload, sizeof(SensorCalApplyData));
                ESP_LOGI("BLE", "Sensor cal APPLY queued for FlightComputer");
            }
            else
            {
                ESP_LOGW("BLE", "Sensor cal APPLY: payload too short (%u < %u)",
                              (unsigned)plen, (unsigned)sizeof(SensorCalApplyData));
            }
        }
        // (Renumbered 58 -> 63, see note on the MAG_CAL_READ case above.)
        else if (ble_cmd == 63)
        {
            setPendingCommand(SENSOR_CAL_READ);
            ESP_LOGI("BLE", "Sensor cal READ -> FlightComputer");
        }
        // #1629 — the low-g accelerometer's six-face hand calibration
        // (tools/accel_cal_six_face.py): store and apply the solved offset
        // (12-byte AccelCalApplyData, board frame m/s^2; all zero clears it).
        else if (ble_cmd == 76)
        {
            const uint8_t* payload = ble_app.getCommandPayload();
            const size_t plen = ble_app.getCommandPayloadLength();
            if (plen >= sizeof(AccelCalApplyData))
            {
                setPendingCommandWithConfig(ACC_CAL_APPLY_PENDING, ACC_CAL_APPLY_MSG, payload, sizeof(AccelCalApplyData));
                ESP_LOGI("BLE", "Accel cal APPLY queued for FlightComputer");
            }
            else
            {
                ESP_LOGW("BLE", "Accel cal APPLY: payload too short (%u < %u)",
                              (unsigned)plen, (unsigned)sizeof(AccelCalApplyData));
            }
        }
        // The gnss-sdr-dev board's IMU on its flight board: save, clear or
        // restart its mounting, or ask for its report (2-byte SdrAlignCmdData:
        // op, the app's id). The FC sends it to the board and relays the
        // board's answer (SDR_ALIGN_STATUS_MSG, 0xD2).
        else if (ble_cmd == 83)
        {
            const uint8_t* payload = ble_app.getCommandPayload();
            const size_t plen = ble_app.getCommandPayloadLength();
            if (plen >= sizeof(SdrAlignCmdData))
            {
                setPendingCommandWithConfig(SDR_ALIGN_CMD_PENDING, SDR_ALIGN_CMD_MSG, payload, sizeof(SdrAlignCmdData));
                ESP_LOGI("BLE", "SDR board IMU op %u (id %u) queued for FlightComputer",
                         (unsigned)payload[0], (unsigned)payload[1]);
            }
            else
            {
                ESP_LOGW("BLE", "SDR board IMU command: payload too short (%u < %u)",
                         (unsigned)plen, (unsigned)sizeof(SdrAlignCmdData));
            }
        }
        // #1629 — read the stored low-g offset and the last face window back.
        else if (ble_cmd == 77)
        {
            setPendingCommand(ACC_CAL_READ);
            ESP_LOGI("BLE", "Accel cal READ -> FlightComputer");
        }
        // #1629 — average the low-g accelerometer over one face, the board still.
        else if (ble_cmd == 78)
        {
            setPendingCommand(ACC_FACE_PENDING);
            ESP_LOGI("BLE", "Accel cal FACE -> FlightComputer");
        }
        // The high-g's six-face alignment to the low-g: store and apply the
        // fitted matrix and bias, or clear the matrix (49-byte
        // HighGCalApplyData). Read back with 77, as the low-g offset is.
        else if (ble_cmd == 80)
        {
            const uint8_t* payload = ble_app.getCommandPayload();
            const size_t plen = ble_app.getCommandPayloadLength();
            if (plen >= sizeof(HighGCalApplyData))
            {
                setPendingCommandWithConfig(HG_CAL_APPLY_PENDING, HG_CAL_APPLY_MSG, payload, sizeof(HighGCalApplyData));
                ESP_LOGI("BLE", "High-g cal APPLY queued for FlightComputer");
            }
            else
            {
                ESP_LOGW("BLE", "High-g cal APPLY: payload too short (%u < %u)",
                              (unsigned)plen, (unsigned)sizeof(HighGCalApplyData));
            }
        }
        else if (ble_cmd == 69)
        {
            // #1176 step 6 — the operator's manual end of a restored flight.
            //
            // BLE ONLY, by decision: this number is deliberately absent from
            // processUplinkCommand, because a command that ends a flight must
            // require physical proximity rather than being reachable from a
            // ground station over the radio link.
            //
            // THE OC DOES NOT DECIDE, AND IT DOES NOT TOUCH THE TOKEN. Only the
            // FC can see the arming interlock, and only the interlock can tell
            // a restored flight that is sitting on a bench from one that is
            // genuinely airborne with its deployments still outstanding. So
            // this relays the request and nothing else: every failure mode is
            // "nothing happened" rather than "the recovery record is gone and
            // the rocket is still flying". The token is retired only by the
            // existing LANDED clear, which fires when the FC actually agrees.
            if (!fcFrameFresh())
            {
                ESP_LOGW("OC", "#1176: end-restored-flight refused — no fresh FC "
                               "telemetry, so the rocket's state is unknown");
                ble_app.sendRecoveryEndResult(1);
            }
            else if (!restoredFlightInProgress())
            {
                // The load-bearing refusal: a normal, never-restored flight is
                // untouchable from the ground.
                ESP_LOGW("OC", "#1176: end-restored-flight refused — this is not "
                               "a restored flight in progress (state=%u)",
                         (unsigned)latest_rocket_state);
                ble_app.sendRecoveryEndResult(2);
            }
            else
            {
                setPendingCommand(RECOVERY_END_PENDING);
                recovery_end_req_ms = millis();
                ESP_LOGW("OC", "#1176: end-restored-flight relayed to the FC — "
                               "it decides, and it refuses unless the vehicle is "
                               "demonstrably still");
                ble_app.sendRecoveryEndResult(0);
            }
        }
        else if (ble_cmd == 74)
        {
            // #773 step 2 — provision this OUT COMPUTER's board revision.
            //
            // BLE ONLY, like cmd 73 above and for the same reason: this writes
            // the one value that says what the hardware IS, and it should need
            // someone standing at the rocket rather than being reachable over
            // the radio.
            //
            // Payload: [force][ascii revision...]. force != 0 overwrites an
            // existing value. Without it an already-provisioned board refuses,
            // because silently re-stamping identity is how a board ends up
            // claiming to be something it is not — which is the whole failure
            // this feature exists to make visible.
            //
            // This provisions the OC only. The FC reads its own NVS and is a
            // separate board with a separate identity; a command that set both
            // from one place would defeat the point of having two.
            const uint8_t* payload = ble_app.getCommandPayload();
            const size_t   plen74  = ble_app.getCommandPayloadLength();
            char want[board_identity::kMaxRev + 1] = {0};
            const bool force = (plen74 > 0) && (payload[0] != 0);
            if (plen74 > 1)
            {
                char raw[32] = {0};
                const size_t n = ((plen74 - 1) < sizeof(raw) - 1)
                               ? (plen74 - 1) : sizeof(raw) - 1;
                memcpy(raw, payload + 1, n);
                board_identity::normalizeRev(raw, want, sizeof(want));
            }
            if (want[0] == '\0')
            {
                ESP_LOGW("OC", "#773: cmd 74 refused — no usable revision in the "
                               "payload (expected [force][ascii], e.g. 00 'V9')");
            }
            else if (oc_board_rev[0] != '\0' && !force)
            {
                ESP_LOGW("OC", "#773: cmd 74 refused — this board is already "
                               "provisioned as %s. Re-send with force=1 if that "
                               "is genuinely wrong.", oc_board_rev);
            }
            else
            {
                prefs.begin("board", false);
                prefs.putBytes("rev", want, strlen(want));
                prefs.end();
                ESP_LOGI("OC", "#773: out computer provisioned as %s%s",
                         want, force ? " (forced)" : "");
                memcpy(oc_board_rev, want, sizeof(oc_board_rev));
                fc_identity_dirty = true;   // re-publish so the app sees it now
            }
        }
        else if (ble_cmd == 73)
        {
            // #1271 — the operator acknowledges the blind-window loss(es).
            //
            // BLE ONLY, and deliberately absent from processUplinkCommand: this
            // clears the only record that flight data was lost, so it should
            // require someone standing at the rocket rather than being reachable
            // over the radio link.
            //
            // Clears only up to what the app was actually SHOWN. The operator
            // taps on the strength of a storage frame up to ~3 s old; if a
            // further loss latched in between, clearing it would destroy the
            // very notice this exists to deliver. Refusing is safe — the next
            // frame re-shows the flag and they can tap again.
            if (oc_blind_window_launches == 0)
            {
                ESP_LOGI("OC", "#1271: blind-window ack ignored — nothing outstanding");
            }
            else if (oc_blind_window_reported < oc_blind_window_launches)
            {
                ESP_LOGW("OC", "#1271: blind-window ack REFUSED as stale — %lu "
                               "outstanding but only %lu had been reported. A "
                               "further loss landed after the frame you acted on; "
                               "the next storage update will show it.",
                         (unsigned long)oc_blind_window_launches,
                         (unsigned long)oc_blind_window_reported);
            }
            else
            {
                const uint32_t cleared = oc_blind_window_launches;
                oc_blind_window_launches = 0;
                oc_blind_window_reported = 0;
                Preferences bp;
                if (bp.begin(kBlindWindowNvsNs, false))
                {
                    bp.remove(kBlindWindowNvsKey);
                    bp.end();
                    ESP_LOGW("OC", "#1271: blind-window record acknowledged and "
                                   "cleared (%lu loss(es))", (unsigned long)cleared);
                }
                else
                {
                    // RAM is already clear so the flag drops off the wire and the
                    // tap visibly takes effect — but it returns at the next boot.
                    // Say so rather than let it reappear inexplicably.
                    ESP_LOGE("OC", "#1271: acknowledged, but the NVS clear FAILED "
                                   "— this warning will return after a reboot");
                }
            }
        }
        // #1422: past both chains, so nothing above owns this command. The one
        // exception is the file download (cmd 4), which TR_BLE_To_APP forwards
        // but which is driven by getDownloadFilename() above rather than by a
        // ble_cmd branch, so it never matches either chain. (OTA, 70-72, cannot
        // reach here at all — TR_BLE_To_APP handles those in place and returns
        // without queueing.)
        else if (ble_cmd_missed_first_chain && ble_cmd != 4)
        {
            ESP_LOGW("OC_CMD", "BLE cmd=%u has no handler on this device — "
                     "DROPPED (base-station commands sent to a rocket land here)",
                     (unsigned)ble_cmd);
        }
    }

    // #1271: perform any NVS write staged by the frame-parse path.
    blindWindowServiceWrite();

    LOOP_STALL_INSTR("printStats", printStats());

    // Catch-all: any iteration whose total wall time exceeds the threshold
    // gets logged even if no individual wrapped callsite tripped.  This
    // surfaces blocking work outside the named LOOP_STALL_INSTR sites.
    const int64_t _loop_oc_dt = esp_timer_get_time() - _loop_oc_t0;
    if (_loop_oc_dt > LOOP_STALL_THRESHOLD_US) {
        ESP_LOGW("LOOP_STALL", "loop_oc iteration took %lld us (catch-all)",
                 (long long)_loop_oc_dt);
    }

    _loop_oc_last_exit_us = esp_timer_get_time();
    vTaskDelay(1);  // yield to FreeRTOS scheduler
}

// ==========================================================================
// SECTION: FreeRTOS entry point
// ==========================================================================
extern "C" void app_main(void)
{
    setup_oc();
    xTaskCreatePinnedToCore([](void*) { while (true) { loop_oc(); } },
                            "oc_loop", 12 * 1024, NULL, 5, NULL, 1);
}
