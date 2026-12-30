// ==========================================================================
// SECTION: Includes, board selection, and compile-time configuration
// ==========================================================================
#include <compat.h>
#include <TR_NVS.h>
#include <algorithm>
#include <atomic>                // log writer task flags (#2000)

#include <esp_app_desc.h>         // esp_app_get_description for firmware version readback (#8)
#include <esp_log.h>
#include <esp_mac.h>              // esp_efuse_mac_get_default for unit_id
#include <esp_ota_ops.h>          // esp_ota_mark_app_valid_cancel_rollback (#8)
#include <esp_partition.h>        // esp_ota_get_running_partition for rollback gate (#8)
#include <esp_rom_sys.h>          // esp_rom_delay_us — sub-tick NAND reset settle (#761)
#include <esp_system.h>           // esp_reset_reason: no boot scan after an unexpected restart
#include <esp_vfs_fat.h>
#include <esp_spiffs.h>
#include <nvs_flash.h>            // nvs_flash_init — must run before any Preferences use (#500)
#include <sdmmc_cmd.h>
#include <driver/sdmmc_host.h>
#include <driver/spi_common.h>
#include <driver/spi_master.h>
#include <esp_vfs_fat_nand.h>
#include <esp_flash.h>              // Tinker-Base V2: the U23 SPI NOR log flash
#include <esp_flash_spi_init.h>     //   spi_bus_add_flash_device on SPI3_HOST
#include <wear_levelling.h>         //   FAT on NOR goes through wear levelling
#include <driver/i2c_master.h>
#include <esp_adc/adc_oneshot.h>   // #835 item 2: own-battery divider read
#include <esp_adc/adc_cali.h>
#include <esp_adc/adc_cali_scheme.h>

#include <cstdio>
#include <memory>                // unique_ptr — file-list top-N window (#835)
#include <cstdlib>                // setenv() — UTC TZ for the log-rename helper (#168)
#include <cstring>
#include <cerrno>
#include <ctime>                  // mktime / gmtime_r for the rename-on-time-sync path (#168)
#include <string>
#include <dirent.h>
#include <sys/stat.h>
#include <unistd.h>               // fsync() — periodic-flush SD commit (#107)

#include "config.h"
#include "bs_log_policy.h"        // parseSequentialFilename() (#137)
#include "bs_uplink_policy.h"     // mayTransmitUplink() scan gate (#379)
#include "bs_uplink_queue.h"      // uplink command FIFO (#502)
#include "bs_pyro_relay.h"        // a relayed pyro test's place in it, and when it is too old
#include "bs_start_relay.h"       // a relayed servo test or simulation: never late, never without its stop
#include "bs_uplink_txwin.h"      // TX-in-the-RX-gap window policy (#506)
#include "bs_dup_detect.h"        // duplicate rocket-ID flag (three-rocket support)
#include "bs_name_cache.h"        // each rocket's last name, kept across restarts
#include "bs_last_fix.h"          // where a rocket last had a usable fix, for a phone that comes later
#include "bs_board_id.h"          // which board a rocket number is: its beacon's unit ID ("rui")
#include "bs_tx_slots.h"          // base-station-run transmit slots (three-rocket support)
#include "bs_hop_follow.h"        // several-rocket hopping: one hop follow per rocket
#include "bs_boot_scan.h"         // boot noise scan + each rocket's channel list on the ground
#include "bs_collision_watch.h"   // release rockets heard colliding (three-rocket support)
#include "bs_battery_soc.h"       // voltage-based SoC fallback (#501)
#include "bs_cell_current.h"      // Tinker-Base V2 INA230 -> cell volts / mA, charge positive
#include "bs_pack_sense_policy.h"  // flight-pack dividers -> pack / cells (#714)
#include "bs_download_policy.h"   // nextChunk()/mayEmitChunk() pacing (#380)
#include "bs_storage_policy.h"    // NAND bring-up retry / demotion policy (#761)
#include "bs_file_list.h"       // top-N file-list window (#835)
#include "bs_log_writer.h"        // log writes off the radio loop (#2000)
#include <freertos/message_buffer.h>
#include <esp_timer.h>
#include <WireFormat.h>        // #1144: shared file-list page-size arithmetic

#include <TR_LoRa_Comms.h>
#include <LoRaDirectBackend.h>
#include <UartModemBackend.h>
#include <TR_Sensor_Data_Converter.h>
#include <TR_Coordinates.h>
#include <TR_I2C_Interface.h>   // binary log framing: packMessage(), same records as the OC
#include <TR_BLE_To_APP.h>
#include <TR_MAX17205G.h>
#include <TR_MAX17303.h>
#include <TR_MP2672.h>
#include <TR_BQ27Z746.h>
#include <TR_INA230.h>            // Tinker-Base V2 cell-current monitor (U24, board_v5.h)
#include <RocketComputerTypes.h>
#include <LoraPyroReport.h>   // #2157: which charges a rocket says it fired, and how long that holds
#include <LoraKeptChannel.h>  // IREC: the assigned channel, saved through power-off
#include <LoraRegionGrid.h>   // shared with the rocket; the base station takes its region from the rocket
#include "bs_region_follow.h"      // #2004: rockets that disagree never flip the region
#include "bs_region_sweep.h"       // a region picked by hand: look for the rocket elsewhere, report it
#include "BatteryType.h"          // the charge field's codes for a pack with no percentage
#include <UplinkAddressPolicy.h>   // #1724: never relay a pyro test to every rocket
#include <PyroTestAgePolicy.h>     // a pyro test that waited too long is refused, not sent late
#include <JsonEscape.h>           // #1155 item 4: unit name in the identity readback
// #1155 item 11: the queue's packet bound and the rocket's receive buffer are
// the same number, or a command the queue accepts is one the rocket drops.
static_assert(bs_uplink_queue::kMaxPacket == LORA_UPLINK_MAX_PACKET,
              "bs_uplink_queue::kMaxPacket must equal LORA_UPLINK_MAX_PACKET");
static_assert(bs_uplink_queue::kMarkBytes == LORA_UPLINK_MARK_BYTES,
              "bs_uplink_queue::kMarkBytes must equal LORA_UPLINK_MARK_BYTES");

// The Tinker-Base V2 (TR_BS_BOARD=5) boots from the 4 MB inside its
// ESP32-S3FH4R2. Declaring more is the fatal direction: the bootloader finds
// less flash than the header claims and stops before any firmware runs, and a
// 16 MB table would put spiffs at an address that wraps onto the app. The
// project CMakeLists applies sdkconfig.defaults.flash4mb for board 5; a build
// dir configured before that (or with another board's flag) keeps its old
// declaration, because IDF does not re-apply defaults to an existing sdkconfig.
#if defined(ESP_PLATFORM) && TR_BS_BOARD == 5 && !defined(CONFIG_ESPTOOLPY_FLASHSIZE_4MB)
#error "Stale sdkconfig: a Tinker-Base V2 (TR_BS_BOARD=5) image must declare 4 MB of flash (CONFIG_ESPTOOLPY_FLASHSIZE_4MB, from sdkconfig.defaults.flash4mb). rm build_v5/sdkconfig && idf.py -B build_v5 -DTR_BS_BOARD=5 build"
#endif

static const char* TAG = "BS";

// OTA rollback gate (#8). True only between boot and the first successful
// telemetry-while-connected event when we booted PENDING_VERIFY (i.e., a
// fresh OTA image). On first hit we call esp_ota_mark_app_valid_cancel_rollback
// once and clear the flag. If we never get there (panic, hang, BLE init
// failure) the bootloader auto-reverts to ota_0 on next boot.
static bool g_ota_pending_verify = false;

// ==========================================================================
// SECTION: OTA boot validation
// ==========================================================================
static inline void maybeMarkOtaValid()
{
    if (!g_ota_pending_verify) return;
    esp_err_t err = esp_ota_mark_app_valid_cancel_rollback();
    if (err == ESP_OK)
    {
        ESP_LOGW(TAG, "OTA: new image validated, rollback cancelled");
    }
    else
    {
        ESP_LOGE(TAG, "OTA: mark_app_valid_cancel_rollback failed: %s",
                 esp_err_to_name(err));
    }
    g_ota_pending_verify = false;
}

// Forward declarations
static const char* rocketStateToString(uint8_t state);
// Three-rocket support (defined in the "Transmit slots" section).
static void noteDupEdge(int idx, bs_dup_detect::Edge edge);
static void serviceTxSlotsOnFrame(int idx, uint16_t seq, bool fast, bool timed,
                                  uint32_t start_ms, uint32_t rx_key, int32_t prev_seq,
                                  uint32_t now_ms);
static void txSlotAdjustDone(uint8_t rid);

// Radio backend seam (#410/#414): direct SPI LLCC68 (V1/V2 boards) or the
// UART radio-daughterboard modem (V3), selected by the board header. The
// reference keeps the historical `lora_comms` name so every call site below
// is untouched; the unused backend is never begun.
static LoRaDirectBackend lora_direct_backend;
static UartModemBackend lora_modem_backend;
static IRadioLink& lora_comms =
    config::USE_UART_RADIO_MODEM
        ? static_cast<IRadioLink&>(lora_modem_backend)
        : static_cast<IRadioLink&>(lora_direct_backend);
static SensorConverter sensor_converter;
static TR_Coordinates coord;
static TR_BLE_To_APP ble_app("TinkerBaseStation");

// NVS persistence for LoRa settings (config.h values are factory defaults)
static Preferences prefs;
static float   lora_freq_mhz  = config::LORA_FREQ_MHZ;
static uint8_t lora_sf         = config::LORA_SF;
static float   lora_bw_khz    = config::LORA_BW_KHZ;
static uint8_t lora_cr         = config::LORA_CR;
static int8_t  lora_tx_power   = config::LORA_TX_POWER_DBM;
// The hopping power the user picked (BLE cmd 18), while bs_hop_tx_picked;
// else the region's maximum (bsHopTxDbmNow).  RAM only: a power-on or a change
// of region starts again at the maximum.  lora_tx_power is the Fixed Channel
// power.
static int8_t  bs_hop_tx_pick   = 0;
static bool    bs_hop_tx_picked = false;

// Stats tracking
static uint32_t last_stats_ms = 0;
static uint32_t last_rx_count = 0;
// Last time we heard OUR rocket: bumped only on a network-id-matched beacon
// or telemetry decode (#384). Drives the cmd-10 VERIFYING predicate, silence
// recovery, and hop-liveness — none of which should trust foreign traffic.
static uint32_t last_packet_ms = 0;
// CRC-passing decodes whose SNR was below loraMinValidSnrDb(current_sf)
// — almost certainly noise-floor false positives.  Counted but otherwise
// dropped so they don't update last_packet_ms / hop / recovery state.
// (#90 follow-up; the field-confirmed t=79 -12.8 dB SF8 catch is the
// motivating example.)
static uint32_t lora_low_snr_drops = 0;

// #329: telemetry packets dropped by the network_id filter.  Otherwise fully
// silent (no CSV row, no counter) — a top suspect for a base-station log that
// stays empty while the rocket is clearly transmitting, if the rocket's nid
// drifts from the BS default (forced to 0 at boot, see #136).
static uint32_t lora_netid_mismatch_drops = 0;

// Three-rocket limit: telemetry from a fourth live rocket, turned away whole
// (no tracker entry, CSV row, BLE forward or focus) so the three followed keep
// their state. Counted and logged so a missing rocket is attributable.
static uint32_t lora_tracker_full_drops = 0;

// #150 (Seam B finding): the counter is lifetime-cumulative, so the app's
// mismatch banner keyed on "drops > 0" never cleared after the link healed.
// Report drops over BLE only while they are RECENT — the banner then
// self-clears shortly after a fix, and a reconnecting app doesn't
// resurrect a stale warning.  The log/stats lines keep the lifetime count.
static constexpr uint32_t NETID_DROP_REPORT_WINDOW_MS = 30000;
static uint32_t lora_netid_last_drop_ms = 0;
// The network ID of the last dropped frame ("nidh" beside "nidd"), so the
// app can name the network it hears instead of only saying "mismatch".
static uint8_t  lora_netid_last_heard = 0;

// #570: CRC-valid packets dropped because their length is neither a beacon
// nor either telemetry frame size — the classic mixed-flash trap
// (rocket and BS built from commits with different LoRaData sizes drops 100%
// of telemetry while the app just shows "Searching"). Mirrors the #329
// netid-drop pattern: lifetime count for logs, recency-windowed "szd"
// surface over BLE (same window as nidd).
static uint32_t lora_size_mismatch_drops = 0;
static uint32_t lora_size_last_drop_ms   = 0;

// Base station battery (MAX17205G fuel gauge via I2C)
static float bs_voltage = NAN;
static float bs_soc = NAN;
static float bs_current = NAN;
static float bs_temperature = NAN;
// #714: the external 2S flight pack on the charger jack, from its own
// dividers. NaN = no pack (or no dividers on this board); the cells are NaN
// when the mid tap cannot be read as a cell.
static float bs_pack_voltage = NAN;
static float bs_pack_cell1   = NAN;
static float bs_pack_cell2   = NAN;
// #501: true when bs_soc came from the voltage curve rather than the gauge's own
// coulomb count, because the gauge's SoC failed the plausibility check.
static bool  bs_soc_estimated = false;
static bs_battery_soc::Estimator bq_soc_estimator(config::SOC_FILTER_ALPHA);
static uint32_t last_battery_ms = 0;
static i2c_master_bus_handle_t i2c_bus = nullptr;
static TR_MAX17205G fuel_gauge(config::MAX17205_ADDR);
static TR_BQ27Z746  bq_gauge(config::BQ27Z746_ADDR);
// Tinker-Base V2 (HAS_CELL_INA230): the INA230 on the cell. Present = it
// answered and took its configuration at boot. Until its first averaging
// window completes its registers still hold the power-on zeros, so nothing
// is taken from it until the conversion-ready flag has been seen once: the
// board's divider stands in if it has one (BATT_VSENSE_GPIO >= 0), else
// the cell reads NaN. The V2 has none since 2026-12-02.
static TR_INA230 cell_ina(config::CELL_INA230_ADDR);
static bool      cell_ina_present   = false;
static bool      cell_ina_converted = false;
static bool      bs_current_from_ina = false;   // this poll's numbers came from the INA230
// What the cell falls back to when the INA230 cannot be read.
static constexpr const char* kCellFallback =
    config::BATT_VSENSE_GPIO >= 0 ? "voltage from the Volt_Read divider, no current"
                                  : "no divider on this board: no cell voltage or current";

// ==========================================================================
// SECTION: Peripheral objects and board hardware
// ==========================================================================
static TR_MAX17303  max17303_gauge(config::MAX17303_ADDR);  // V3; shares 0x36 with MAX17205, split by DevName
static TR_MP2672    pack_charger(config::MP2672_ADDR);      // V3 flight-pack charger (HAS_PACK_CHARGER)
// Which gauge runtime detection found (one firmware image, both PCBs).
enum class GaugeKind { None, MAX17205, BQ27Z746, MAX17303 };
static GaugeKind gauge_kind = GaugeKind::None;
static bool fuel_gauge_present = false;   // true if EITHER gauge is present

// Servo/PID config cache (for BLE readback — mirrors what was sent to rocket)
static int16_t cfg_servo_bias1 = 0;
static int16_t cfg_servo_hz    = 50;
static int16_t cfg_servo_min   = 1000;
static int16_t cfg_servo_max   = 2000;
static float   cfg_pid_kp  = 0.10f;
static float   cfg_pid_ki  = 0.0f;
static float   cfg_pid_kd  = 0.0f;
static float   cfg_pid_min = -20.0f;
static float   cfg_pid_max = 20.0f;
static bool    cfg_servo_enabled = true;

// Device identity (loaded from NVS "identity" namespace)
static char    unit_id_hex[9] = {0};              // last 4 bytes of MAC as "a1b2c3d4"
static char    unit_name[24]  = "TinkerBaseStation"; // default until NVS loads
static uint8_t network_id     = config::DEFAULT_NETWORK_ID;

// LoRa uplink state (BaseStation → OutComputer).
// #502: a FIFO, not a single slot — see bs_uplink_queue.h. The uplink is blind
// (no command ACK from the rocket), so a command's retries ARE its delivery;
// overwriting a pending command threw those away.
static bs_uplink_queue::Queue uplink_q;
static uint32_t uplink_last_tx_ms = 0;
// When the queue last moved, or waited for nothing but a gap between the
// rockets' frames (bs_start_relay.h).
static uint32_t uplink_moved_ms  = 0;
static bool     uplink_tx_failed = false;   // the last try, and none is out since
static bs_start_relay::SimGate sim_gate;   // the rockets whose simulation config was lost
// #2009: the Base V3's radio is a UART modem (921,600 baud): a power change
// before an uplink sends a config frame and waits for the modem's STATUS ack.
// Both frames take well under 1 ms on the wire; the allowance covers the modem
// reconfiguring its radio and its own loop.  An estimate, not measured.
static constexpr uint32_t BS_MODEM_POWER_SET_MS = 10;

// ==========================================================================
// SECTION: Uplink queue state
// ==========================================================================
// "The uplink is busy" — successor to the old `uplink_pending` flag. True while
// anything is queued or mid-retry, so the transaction / recovery / heartbeat /
// mask-drift paths keep their original meaning: don't touch the radio, and
// don't consider a relay finished, until the queue has fully drained.
static inline bool uplinkBusy() { return uplink_q.busy(); }

// #506: the rocket's downlink cadence, learned from RX timestamps, so uplink
// retries can be fired into the quiet stretch between telemetry packets instead
// of straight over the top of them.
static bs_uplink_txwin::RxCadence rx_cadence;
static uint32_t uplink_defer_start_ms = 0;   // when the head command was first held back
static uint32_t uplink_tx_count       = 0;   // TXs actually emitted (stats)
static uint32_t uplink_tx_airtime_ms  = 0;   // cumulative uplink time-on-air (stats)
static uint32_t uplink_defer_count    = 0;   // passes deferred to protect the downlink
static uint32_t uplink_rx_holds       = 0;   // passes held for a frame on its way in (#2001)
static uint32_t uplink_defer_override = 0;   // liveness backstop fired (should be ~0)
// Three-rocket support: the multi-rocket gap gate (bs_uplink_txwin.h). The
// budget belongs to the head command and is reset whenever a new one gets there.
static bs_uplink_txwin::GapBudget uplink_gap_budget;
static uint32_t uplink_gap_tx_count  = 0;   // TXs the gap gate sent (into a predicted hole)
static uint32_t uplink_gap_fallbacks = 0;   // commands that spent their budget -> focused gate
// Three-rocket support: the transmit-slot controller ("Transmit slots" section).
static bs_tx_slots::Controller tx_slots;     // .enabled from NVS "txslot"/"on" (default on)

// Storage mount state. Preferred backend is SD over SDMMC; if that fails at boot
// we fall back to SPIFFS on internal flash (partitions.csv: "spiffs",
// 0x1F0000 = ~1.9 MB — NOT the ~5 MB this said, which overstated the
// surviving log capacity by 2.6x on the one comment a reader hits first
// when triaging a demoted boot; #837 item 13).
// The pointer is reassigned to /flash on fallback so all downstream paths
// (logger, BLE file list/delete/download) keep working via VFS unchanged.
static const char* SD_MOUNT_POINT = "/sdcard";
static sdmmc_card_t* sd_card = nullptr;
static bool using_internal_flash = false;
static bool using_external_flash = false;   // V2/V3: FAT on the external SPI flash
// #761: true when this board HAS primary storage and we are on SPIFFS anyway.
// Distinct from using_internal_flash, which on a hypothetical board with no
// primary storage would be the intended backend rather than a failure.
static bool storage_demoted      = false;
static spi_device_handle_t      s_ext_spi = nullptr;
static spi_nand_flash_device_t *s_nand    = nullptr;
// HAS_EXT_NOR (the Tinker-Base V2's U23): the esp_flash chip, the partition
// registered over the whole of it, and the wear-levelling handle FAT sits on.
static esp_flash_t*             s_nor      = nullptr;
static const esp_partition_t*   s_nor_part = nullptr;
static wl_handle_t              s_nor_wl   = WL_INVALID_HANDLE;

// ==========================================================================
// SECTION: External flash and FAT mount
// ==========================================================================
// NAND bring-up diagnostics, latched at boot (#761).  Before these existed, a
// demotion to internal SPIFFS was only inferable from the storage frame's
// `backend` field, which says where we ended up and not why — so a field report
// of "it logged to internal flash again" carried no information about which of
// the five bring-up steps failed, and the boot log had usually scrolled away.
enum : uint8_t
{
    NAND_STEP_NONE      = 0,
    NAND_STEP_BUS_INIT  = 1,   // spi_bus_initialize
    NAND_STEP_ADD_DEV   = 2,   // spi_bus_add_device
    NAND_STEP_READY     = 3,   // RESET + ready poll (below; not in the driver)
    NAND_STEP_NAND_INIT = 4,   // spi_nand_flash_init_device (probe + FTL attach)
    NAND_STEP_FAT_MOUNT = 5,   // esp_vfs_fat_nand_mount
    // The external SPI NOR (HAS_EXT_NOR) shares the latches; its own steps.
    // BUS_INIT and ADD_DEV above apply to it too.
    NOR_STEP_READY      = 6,   // WIP poll on the raw device, before esp_flash
    NOR_STEP_FLASH_INIT = 7,   // spi_bus_add_flash_device + esp_flash_init
    NOR_STEP_PART_REG   = 8,   // esp_partition_register_external
    NOR_STEP_FAT_MOUNT  = 9,   // esp_vfs_fat_spiflash_mount_rw_wl
};
static uint8_t   nand_fail_step = NAND_STEP_NONE;  // step that failed on the LAST attempt
static esp_err_t nand_fail_err  = ESP_OK;          // its error code
static uint8_t   nand_attempts  = 0;               // attempts actually made
static uint8_t   nand_mfr_id    = 0x00;            // raw byte from the 9Fh pre-probe
static uint32_t  nor_jedec_id   = 0;               // NOR: raw 3-byte 9Fh pre-probe (expect 0xC84018)

static const char* nandStepName(uint8_t step)
{
    switch (step)
    {
        case NAND_STEP_BUS_INIT:  return "spi_bus_initialize";
        case NAND_STEP_ADD_DEV:   return "spi_bus_add_device";
        case NAND_STEP_READY:     return "NAND reset/ready poll";
        case NAND_STEP_NAND_INIT: return "spi_nand_flash_init_device";
        case NAND_STEP_FAT_MOUNT: return "esp_vfs_fat_nand_mount";
        case NOR_STEP_READY:      return "NOR WIP poll";
        case NOR_STEP_FLASH_INIT: return "esp_flash_init";
        case NOR_STEP_PART_REG:   return "esp_partition_register_external";
        case NOR_STEP_FAT_MOUNT:  return "esp_vfs_fat_spiflash_mount_rw_wl";
        default:                  return "none";
    }
}

// Opcodes we have to issue ourselves, before the driver is up.
//
// The vendored spi_nand_flash component sends READ ID as the literal first
// transaction on the bus: nand_init_device() -> detect_chip() ->
// spi_nand_read_manufacturer_id().  There is no RESET and no ready poll
// anywhere in the component — grep it, opcode 0xFF does not appear — and no
// post-power-on settle.  That is harmless on a chip sitting idle and wrong in
// exactly the case the field reports: the reset that follows a flash leaves the
// NAND powered and possibly still running the PROGRAM or ERASE that was in
// flight when the flasher took the MCU.  Commands issued while OIP is set are
// unreliable, and a SET FEATURE is simply ignored — so unprotect_chip()'s write
// clearing REG_PROTECT can silently do nothing, leaving the block-protect bits
// armed.  That failure does NOT surface as a detect error; it surfaces two
// steps later when the FTL cannot erase and the FAT mount fails.
static constexpr uint8_t NAND_CMD_RESET       = 0xFF;
static constexpr uint8_t NAND_CMD_GET_FEATURE = 0x0F;
static constexpr uint8_t NAND_CMD_READ_ID     = 0x9F;
static constexpr uint8_t NAND_REG_STATUS      = 0xC0;
static constexpr uint8_t NAND_STAT_OIP        = 0x01;   // operation in progress

// One raw half-duplex command on the not-yet-driver-owned NAND.  Mirrors the
// component's own transaction shape (variable cmd/addr/dummy, 8-bit command),
// so anything that works here works once the driver takes over.  rx_len <= 4:
// SPI_TRANS_USE_RXDATA lands the reply in the transaction's inline buffer.
static esp_err_t nandRawCmd(uint8_t cmd, uint8_t addr, uint8_t addr_bytes,
                            uint8_t* rx, uint8_t rx_len)
{
    spi_transaction_ext_t t = {};
    t.base.flags    = SPI_TRANS_VARIABLE_CMD | SPI_TRANS_VARIABLE_ADDR | SPI_TRANS_VARIABLE_DUMMY;
    t.base.cmd      = cmd;
    t.base.addr     = addr;
    t.base.length   = 0;              // half-duplex: nothing beyond cmd + addr
    t.base.rxlength = rx_len * 8;
    t.command_bits  = 8;
    t.address_bits  = addr_bytes * 8;
    t.dummy_bits    = 0;
    if (rx_len) t.base.flags |= SPI_TRANS_USE_RXDATA;

    esp_err_t e = spi_device_transmit(s_ext_spi, &t.base);
    if (e == ESP_OK && rx_len) memcpy(rx, t.base.rx_data, rx_len);
    return e;
}

// Put the NAND in a known state and wait for it to report ready, so the
// driver's first command lands on an idle chip.  See the opcode block above for
// why the driver not doing this is the leading suspect for the demotions.
static esp_err_t nandResetAndWaitReady()
{
    esp_err_t e = nandRawCmd(NAND_CMD_RESET, 0, 0, nullptr, 0);
    if (e != ESP_OK) return e;

    // Let OIP actually assert before the first poll. Without this the poll can
    // win the race and read a stale not-busy, which would quietly give up the
    // one thing this function exists to do — wait out an operation that was
    // still running when the MCU reset.
    esp_rom_delay_us(200);

    // tRST depends on what the chip was doing when RESET arrived (idle is a few
    // microseconds, mid-erase is the worst case) — poll rather than guess.
    const uint32_t deadline = millis() + config::NAND_READY_TIMEOUT_MS;
    for (;;)
    {
        uint8_t status = 0xFF;
        e = nandRawCmd(NAND_CMD_GET_FEATURE, NAND_REG_STATUS, 1, &status, 1);
        if (e != ESP_OK) return e;
        if ((status & NAND_STAT_OIP) == 0) return ESP_OK;
        if ((int32_t)(millis() - deadline) >= 0) return ESP_ERR_TIMEOUT;
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

// Undo whatever this attempt managed to set up, so the next one starts from a
// cold bus rather than a half-initialised one.
//
// s_nand is nulled WITHOUT deinit when the probe itself failed: on that path
// nand_init_device() has already freed the handle but leaves the caller's
// pointer pointing at it, so s_nand is dangling and must not be passed back in.
// (The only other way spi_nand_flash_init_device can fail is a NULL ops table,
// which is a compile-time-constant struct — unreachable — so nulling is safe
// rather than a leak.)
static void tearDownExtFlash(bool bus_up, bool nand_handle_valid)
{
    if (s_nand)
    {
        if (nand_handle_valid) spi_nand_flash_deinit_device(s_nand);
        s_nand = nullptr;
    }
    if (s_ext_spi)
    {
        spi_bus_remove_device(s_ext_spi);
        s_ext_spi = nullptr;
    }
    if (bus_up) spi_bus_free(SPI3_HOST);
}

// One bring-up attempt.  On success repoints SD_MOUNT_POINT and sets
// using_external_flash; on failure records (nand_fail_step, nand_fail_err),
// tears everything back down and returns the error.
//
// allow_format gates esp_vfs_fat_nand_mount's format_if_mount_failed.  Only the
// LAST attempt may format: a transient FTL or mount error that a retry would
// have fixed must not reach f_mkfs, because that trades a recoverable boot for
// every flight log on the chip.  A genuinely blank NAND still gets formatted,
// just one attempt later.
static esp_err_t mountExternalFlashFatAttempt(uint8_t attempt, uint32_t clock_hz, bool allow_format)
{
    const uint8_t attempts = config::NAND_MOUNT_ATTEMPTS;
    bool bus_up = false;

    spi_bus_config_t buscfg = {};
    buscfg.mosi_io_num     = config::FLASH_MOSI;
    buscfg.miso_io_num     = config::FLASH_MISO;
    buscfg.sclk_io_num     = config::FLASH_SCK;
    buscfg.quadwp_io_num   = -1;
    buscfg.quadhd_io_num   = -1;
    buscfg.max_transfer_sz = 4096 + 256;     // page + spare
    esp_err_t e = spi_bus_initialize(SPI3_HOST, &buscfg, SPI_DMA_CH_AUTO);
    if (e != ESP_OK)
    {
        ESP_LOGW(TAG, "ext-flash [%u/%u] SPI bus init failed (0x%x)", attempt, attempts, (int)e);
        nand_fail_step = NAND_STEP_BUS_INIT; nand_fail_err = e;
        // INVALID_STATE means the host is still claimed — a teardown that did
        // not complete, which every later attempt would trip over identically.
        // Release it so the retry has something to retry into; without this the
        // "bounded retry" would be three copies of the same failure.
        if (e == ESP_ERR_INVALID_STATE) spi_bus_free(SPI3_HOST);
        return e;
    }
    bus_up = true;

    const uint32_t spi_flags = SPI_DEVICE_HALFDUPLEX;
    spi_device_interface_config_t devcfg = {};
    devcfg.clock_speed_hz = clock_hz;
    devcfg.mode           = 0;
    devcfg.spics_io_num   = config::FLASH_CS;
    devcfg.queue_size     = 10;
    devcfg.flags          = spi_flags;
    e = spi_bus_add_device(SPI3_HOST, &devcfg, &s_ext_spi);
    if (e != ESP_OK)
    {
        ESP_LOGW(TAG, "ext-flash [%u/%u] add SPI device failed (0x%x)", attempt, attempts, (int)e);
        nand_fail_step = NAND_STEP_ADD_DEV; nand_fail_err = e;
        tearDownExtFlash(bus_up, false);
        return e;
    }

    // Let the rail settle, then reset the chip and wait for ready before the
    // driver's first command.
    vTaskDelay(pdMS_TO_TICKS(config::NAND_SETTLE_MS));
    e = nandResetAndWaitReady();
    if (e != ESP_OK)
    {
        ESP_LOGW(TAG, "ext-flash [%u/%u] NAND reset/ready poll failed (0x%x)%s",
                 attempt, attempts, (int)e,
                 e == ESP_ERR_TIMEOUT ? " -- chip never cleared OIP (absent, unpowered or wedged)" : "");
        nand_fail_step = NAND_STEP_READY; nand_fail_err = e;
        tearDownExtFlash(bus_up, false);
        return e;
    }

    // Read the manufacturer byte ourselves purely so it reaches the log. The
    // driver checks the same byte but reports only "unsupported chip or
    // wiring"; the raw value separates the cases that need different fixes —
    // 0xCD is the FORESEE part, 0x00 / 0xFF is a floating MISO (chip absent,
    // unpowered, or CS/MISO not connected — cf. #714, where board_v4 dropped
    // the NAND entirely), and anything else is a genuinely different chip.
    nandRawCmd(NAND_CMD_READ_ID, 0, 1, &nand_mfr_id, 1);

    spi_nand_flash_config_t nand_cfg = {};
    nand_cfg.device_handle = s_ext_spi;
    nand_cfg.io_mode       = SPI_NAND_IO_MODE_SIO;
    nand_cfg.flags         = spi_flags;
    e = spi_nand_flash_init_device(&nand_cfg, &s_nand);
    if (e != ESP_OK)
    {
        ESP_LOGW(TAG, "ext-flash [%u/%u] SPI NAND init failed (0x%x) -- unsupported chip or wiring "
                      "(mfr id read back as 0x%02x, expected 0xcd)",
                 attempt, attempts, (int)e, nand_mfr_id);
        nand_fail_step = NAND_STEP_NAND_INIT; nand_fail_err = e;
        tearDownExtFlash(bus_up, false);   // handle already freed by the driver
        return e;
    }

    uint32_t blocks = 0, block_sz = 0, page_sz = 0;
    spi_nand_flash_get_block_num(s_nand, &blocks);
    spi_nand_flash_get_block_size(s_nand, &block_sz);
    spi_nand_flash_get_page_size(s_nand, &page_sz);
    ESP_LOGI(TAG, "SPI NAND up [%u/%u]: mfr 0x%02x, %lu blocks x %lu B (page %lu B) = %llu MB @ %lu MHz",
             attempt, attempts, nand_mfr_id,
             (unsigned long)blocks, (unsigned long)block_sz, (unsigned long)page_sz,
             (unsigned long long)((uint64_t)blocks * block_sz / (1024 * 1024)),
             (unsigned long)(clock_hz / 1000000));

    esp_vfs_fat_mount_config_t mcfg = {};
    mcfg.format_if_mount_failed = allow_format;
    mcfg.max_files              = 5;
    mcfg.allocation_unit_size   = 0;   // FATFS default cluster size
    e = esp_vfs_fat_nand_mount("/extflash", s_nand, &mcfg);
    if (e != ESP_OK)
    {
        ESP_LOGW(TAG, "ext-flash [%u/%u] FAT mount failed (0x%x)%s", attempt, attempts, (int)e,
                 allow_format ? "" : " -- format withheld until the final attempt");
        nand_fail_step = NAND_STEP_FAT_MOUNT; nand_fail_err = e;
        tearDownExtFlash(bus_up, true);
        return e;
    }

    SD_MOUNT_POINT = "/extflash";
    using_external_flash = true;
    // nand_fail_step/_err are deliberately NOT cleared here: after a recovered
    // boot they are the record of what the retry had to work around, which is
    // the whole point of collecting them.
    ESP_LOGI(TAG, "External-flash FAT mounted at %s", SD_MOUNT_POINT);
    return ESP_OK;
}

// Mount a FAT filesystem (Dhara wear-leveling FTL) on the external SPI NAND
// flash used for logging on the V2/V3 PCBs (M_* pins on SPI3_HOST; LoRa owns
// SPI2_HOST on V2). The chip is a FORESEE F35SQB004G (mfr 0xCD, 512 MB), supported via
// the vendored+patched spi_nand_flash component (components/spi_nand_flash/src/
// devices/nand_foresee.c). On success repoints SD_MOUNT_POINT and sets
// using_external_flash; otherwise returns the error so the caller falls back to
// internal SPIFFS.
//
// #761: this used to be single-shot — any one of the four steps returned
// straight to the caller, which then mounted the ~1.9 MB internal SPIFFS
// partition and logged there for the rest of the boot, so one transient error
// cost 512 MB of flight log and truncated the flight. Now each attempt tears
// itself back down and the next one starts from a cold bus, and the last
// attempt also halves the SPI clock.
static esp_err_t mountExternalFlashFat()
{
    esp_err_t e = ESP_FAIL;
    for (uint8_t attempt = 1; attempt <= config::NAND_MOUNT_ATTEMPTS; ++attempt)
    {
        const auto plan = bs_storage_policy::planAttempt(
            attempt, config::NAND_MOUNT_ATTEMPTS,
            config::NAND_CLOCK_HZ, config::NAND_CLOCK_FALLBACK_HZ);

        nand_attempts = attempt;
        e = mountExternalFlashFatAttempt(attempt, plan.clock_hz, plan.allow_format);
        if (e == ESP_OK)
        {
            if (attempt > 1)
            {
                ESP_LOGW(TAG, "SPI NAND came up on attempt %u/%u (last failure: %s, 0x%x)%s",
                         attempt, config::NAND_MOUNT_ATTEMPTS,
                         nandStepName(nand_fail_step), (int)nand_fail_err,
                         plan.clock_hz != config::NAND_CLOCK_HZ ? " -- on the reduced bring-up clock" : "");
            }
            return ESP_OK;
        }
        if (!plan.is_last) vTaskDelay(pdMS_TO_TICKS(config::NAND_MOUNT_RETRY_DELAY_MS));
    }

    ESP_LOGE(TAG, "SPI NAND bring-up failed on all %u attempts; last failing step: %s (0x%x)",
             config::NAND_MOUNT_ATTEMPTS, nandStepName(nand_fail_step), (int)nand_fail_err);
    return e;
}

// ── External SPI NOR (HAS_EXT_NOR: the Tinker-Base V2's U23) ─────────
//
// A GD25Q128E (16 MB) on SPI3_HOST, 1-bit (/WP and /HOLD are pulled up, not
// wired to the MCU). esp_flash drives the chip; the whole of it is registered
// as one external data/fat partition; FAT mounts on it through wear levelling
// (a NOR has no FTL of its own, and FAT rewrites its table and directory
// sectors on every commit); and the result is /extflash, the NAND's mount
// point, so everything downstream of the mount is the same code.
//
// The bring-up mirrors the NAND's (#761): bounded attempts, each torn back
// down to a cold bus, format only on the last, the last on the fallback clock.
static constexpr uint8_t NOR_CMD_RDSR    = 0x05;
static constexpr uint8_t NOR_CMD_READ_ID = 0x9F;
static constexpr uint8_t NOR_SR_WIP      = 0x01;   // write/erase in progress

// Wait out an erase or program the chip may still be running: a reset of the
// MCU alone (the one that follows a flash, a watchdog, a panic) leaves U23
// powered and can land mid-erase. A NOR ignores
// everything but RDSR while WIP is set, so esp_flash's first command (READ ID)
// would read nothing and fail the probe. Waiting lets the erase finish rather
// than aborting it with a software reset, which would leave a half-erased
// sector under the wear-levelling layer.
static esp_err_t norWaitReady()
{
    const uint32_t deadline = millis() + config::NOR_READY_TIMEOUT_MS;
    for (;;)
    {
        uint8_t sr = 0xFF;
        esp_err_t e = nandRawCmd(NOR_CMD_RDSR, 0, 0, &sr, 1);   // raw half-duplex command, no address
        if (e != ESP_OK) return e;
        if ((sr & NOR_SR_WIP) == 0) return ESP_OK;
        if ((int32_t)(millis() - deadline) >= 0) return ESP_ERR_TIMEOUT;
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

// Undo whatever this attempt set up, in reverse order. The FAT/WL mount cleans
// up after itself when it fails, so it never needs undoing here.
static void tearDownExtNor(bool bus_up)
{
    if (s_nor_part) { esp_partition_deregister_external(s_nor_part); s_nor_part = nullptr; }
    if (s_nor)      { spi_bus_remove_flash_device(s_nor);            s_nor      = nullptr; }
    if (s_ext_spi)  { spi_bus_remove_device(s_ext_spi);              s_ext_spi  = nullptr; }
    if (bus_up) spi_bus_free(SPI3_HOST);
}

static esp_err_t mountExternalNorFatAttempt(uint8_t attempt, uint32_t clock_hz, bool allow_format)
{
    const uint8_t attempts  = config::NAND_MOUNT_ATTEMPTS;
    const int     clock_mhz = (int)(clock_hz / 1000000);

    spi_bus_config_t buscfg = {};
    buscfg.mosi_io_num   = config::FLASH_MOSI;
    buscfg.miso_io_num   = config::FLASH_MISO;
    buscfg.sclk_io_num   = config::FLASH_SCK;
    buscfg.quadwp_io_num = -1;   // pulled up on the board (R59), not on the MCU
    buscfg.quadhd_io_num = -1;   // R60, likewise
    esp_err_t e = spi_bus_initialize(SPI3_HOST, &buscfg, SPI_DMA_CH_AUTO);
    if (e != ESP_OK)
    {
        ESP_LOGW(TAG, "ext-NOR [%u/%u] SPI bus init failed (0x%x)", attempt, attempts, (int)e);
        nand_fail_step = NAND_STEP_BUS_INIT; nand_fail_err = e;
        if (e == ESP_ERR_INVALID_STATE) spi_bus_free(SPI3_HOST);   // see the NAND path
        return e;
    }

    // A plain device first, for the WIP poll and the raw ID; esp_flash gets the
    // bus once the chip is idle. Same CS, so the two never coexist.
    spi_device_interface_config_t devcfg = {};
    devcfg.clock_speed_hz = clock_mhz * 1000 * 1000;
    devcfg.mode           = 0;
    devcfg.spics_io_num   = config::FLASH_CS;
    devcfg.queue_size     = 1;
    devcfg.flags          = SPI_DEVICE_HALFDUPLEX;
    e = spi_bus_add_device(SPI3_HOST, &devcfg, &s_ext_spi);
    if (e != ESP_OK)
    {
        ESP_LOGW(TAG, "ext-NOR [%u/%u] add raw SPI device failed (0x%x)", attempt, attempts, (int)e);
        nand_fail_step = NAND_STEP_ADD_DEV; nand_fail_err = e;
        tearDownExtNor(true);
        return e;
    }

    vTaskDelay(pdMS_TO_TICKS(config::NAND_SETTLE_MS));
    e = norWaitReady();
    // The raw ID goes to the log either way: C8 40 18 is the GD25Q128E, and
    // 00 00 00 / FF FF FF is a floating MISO (absent or unpowered chip, or a
    // CS/MISO fault), which needs a different fix from a wrong part.
    uint8_t id[3] = {0, 0, 0};
    if (e == ESP_OK) nandRawCmd(NOR_CMD_READ_ID, 0, 0, id, 3);
    nor_jedec_id = ((uint32_t)id[0] << 16) | ((uint32_t)id[1] << 8) | id[2];
    spi_bus_remove_device(s_ext_spi);
    s_ext_spi = nullptr;
    if (e != ESP_OK)
    {
        ESP_LOGW(TAG, "ext-NOR [%u/%u] WIP poll failed (0x%x)%s", attempt, attempts, (int)e,
                 e == ESP_ERR_TIMEOUT ? " -- busy past the longest sector erase (absent, unpowered or wedged)" : "");
        nand_fail_step = NOR_STEP_READY; nand_fail_err = e;
        tearDownExtNor(true);
        return e;
    }

    esp_flash_spi_device_config_t fcfg = {};
    fcfg.host_id        = SPI3_HOST;
    fcfg.cs_io_num      = config::FLASH_CS;
    fcfg.io_mode        = SPI_FLASH_FASTRD;   // 1-bit, 0Bh with a dummy byte
    fcfg.input_delay_ns = 0;                   // unknown; 0 is the documented default
    fcfg.cs_id          = 0;                   // ignored off SPI1
    fcfg.freq_mhz       = clock_mhz;
    e = spi_bus_add_flash_device(&s_nor, &fcfg);
    if (e == ESP_OK) e = esp_flash_init(s_nor);
    if (e != ESP_OK)
    {
        ESP_LOGW(TAG, "ext-NOR [%u/%u] esp_flash init failed (0x%x) -- raw JEDEC id 0x%06lx, expected 0xc84018",
                 attempt, attempts, (int)e, (unsigned long)nor_jedec_id);
        nand_fail_step = NOR_STEP_FLASH_INIT; nand_fail_err = e;
        tearDownExtNor(true);
        return e;
    }

    uint32_t size = 0, id_read = 0;
    esp_flash_get_size(s_nor, &size);
    esp_flash_read_id(s_nor, &id_read);
    ESP_LOGI(TAG, "SPI NOR up [%u/%u]: JEDEC 0x%06lx, %lu MB @ %d MHz",
             attempt, attempts, (unsigned long)id_read,
             (unsigned long)(size / (1024 * 1024)), clock_mhz);
    if (size != config::NOR_EXPECTED_BYTES)
        ESP_LOGW(TAG, "ext-NOR: chip reports %lu bytes, U23 is %lu -- mounting what the chip reports",
                 (unsigned long)size, (unsigned long)config::NOR_EXPECTED_BYTES);

    e = esp_partition_register_external(s_nor, 0, size, config::NOR_PARTITION_LABEL,
                                        ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_FAT,
                                        &s_nor_part);
    if (e != ESP_OK)
    {
        ESP_LOGW(TAG, "ext-NOR [%u/%u] partition register failed (0x%x)", attempt, attempts, (int)e);
        nand_fail_step = NOR_STEP_PART_REG; nand_fail_err = e;
        s_nor_part = nullptr;
        tearDownExtNor(true);
        return e;
    }

    esp_vfs_fat_mount_config_t mcfg = {};
    mcfg.format_if_mount_failed = allow_format;
    mcfg.max_files              = 5;
    mcfg.allocation_unit_size   = CONFIG_WL_SECTOR_SIZE;   // one cluster per erase sector
    e = esp_vfs_fat_spiflash_mount_rw_wl("/extflash", config::NOR_PARTITION_LABEL, &mcfg, &s_nor_wl);
    if (e != ESP_OK)
    {
        ESP_LOGW(TAG, "ext-NOR [%u/%u] FAT mount failed (0x%x)%s", attempt, attempts, (int)e,
                 allow_format ? "" : " -- format withheld until the final attempt");
        nand_fail_step = NOR_STEP_FAT_MOUNT; nand_fail_err = e;
        s_nor_wl = WL_INVALID_HANDLE;
        tearDownExtNor(true);
        return e;
    }

    SD_MOUNT_POINT = "/extflash";
    using_external_flash = true;
    ESP_LOGI(TAG, "External NOR FAT mounted at %s (wear-levelled, %d KB sectors)",
             SD_MOUNT_POINT, CONFIG_WL_SECTOR_SIZE / 1024);
    return ESP_OK;
}

static esp_err_t mountExternalNorFat()
{
    esp_err_t e = ESP_FAIL;
    for (uint8_t attempt = 1; attempt <= config::NAND_MOUNT_ATTEMPTS; ++attempt)
    {
        const auto plan = bs_storage_policy::planAttempt(
            attempt, config::NAND_MOUNT_ATTEMPTS,
            config::NOR_CLOCK_HZ, config::NOR_CLOCK_FALLBACK_HZ);

        nand_attempts = attempt;
        e = mountExternalNorFatAttempt(attempt, plan.clock_hz, plan.allow_format);
        if (e == ESP_OK)
        {
            if (attempt > 1)
                ESP_LOGW(TAG, "SPI NOR came up on attempt %u/%u (last failure: %s, 0x%x)%s",
                         attempt, config::NAND_MOUNT_ATTEMPTS,
                         nandStepName(nand_fail_step), (int)nand_fail_err,
                         plan.clock_hz != config::NOR_CLOCK_HZ ? " -- on the reduced bring-up clock" : "");
            return ESP_OK;
        }
        if (!plan.is_last) vTaskDelay(pdMS_TO_TICKS(config::NAND_MOUNT_RETRY_DELAY_MS));
    }

    ESP_LOGE(TAG, "SPI NOR bring-up failed on all %u attempts; last failing step: %s (0x%x)",
             config::NAND_MOUNT_ATTEMPTS, nandStepName(nand_fail_step), (int)nand_fail_err);
    return e;
}

// What the log is on, for the log lines. The storage frame's `backend` says
// 2 for either external flash: the apps know 0/1/2 only.
static const char* storageBackendName()
{
    if (using_internal_flash) return "Internal flash";
    if (using_external_flash) return config::HAS_EXT_NOR ? "External NOR" : "External NAND";
    return "SD card";
}
static const char* SPIFFS_PARTITION_LABEL = "spiffs";

// CSV logging state
static bool logging_active = false;
static uint32_t log_start_ms = 0;
static uint32_t log_last_write_ms = 0;
// Throttle for repeated fopen() attempts when startLogging() fails (#107).
// Auto-start fires on every packet until logging_active is true; without
// a throttle a stuck SD card would spam ESP_LOGE on every downlink.
// Reset to 0 by stopLogging() so the next flight can retry immediately
// rather than waiting out the residual window.
static uint32_t log_last_open_attempt_ms = 0;
// #329: CSV writes/flushes that failed.  fprintf() usually buffers a row and
// returns OK even on a full card, so a full disk surfaces only at fflush/fsync
// (ENOSPC) — counting both makes otherwise-silent row loss visible instead of
// vanishing with no warning. (Declared here so startLogging/stopLogging can
// count header-write and close failures too — the #384 gaps.)
static std::atomic<uint32_t> log_write_fail_count{0};   // the writer task counts too (#2000)
// State-transition tracking (INFLIGHT safety arm time, last state, boot-edge
// guard, per-rocket freq lock) lives per tracked rocket in
// TrackedRocket::log_state (#381) — one global here made two interleaved
// rockets read as a state transition on every packet, closing and reopening
// the CSV once per interleave cycle. See bs_log_policy.h.
// Sticky inhibit set by a manual cmd 23 stop so auto-start doesn't immediately
// re-open on the next packet (#107).  Cleared on any rocket state change or
// by a manual cmd 23 start, so a real next flight is still captured.
static bool     log_manual_inhibit = false;
static bool     last_known_camera_recording = false;  // Track rocket camera state for idempotent uplink
static bool     last_known_rocket_logging = false;    // Actual rocket logging state from LoRa downlink

// Frequency lock for flight (issue #71).  Set when any tracked rocket
// reports INFLIGHT; cleared on LANDED or READY (matches the rocket-side
// sticky flag).  PRELAUNCH does NOT clear, since a post-flight
// LANDED → PRELAUNCH transition (rocket regains GPS on the ground) would
// otherwise leave the lock stuck on indefinitely.  While set:
//   • Silence recovery is suppressed (we don't hop/scan during flight).
//   • Silence tolerance is extended so momentary SNR dips don't alarm.
//   • Transactional Cmd 10 handler still refuses on the rocket side, but
//     we refuse on the base station side too as belt-and-braces.
// The transition logic is shared with the rocket side via
// computeFreqLockForFlight() in RocketComputerTypes.h.
//
// #381: this is now the AGGREGATE across tracked rockets — locked while any
// fresh rocket's per-rocket lock is latched (bs_log_policy::aggregateFreqLock).
// The old single global was overwritten by whichever rocket's packet arrived
// last, so a second rocket's READY cleared the lock mid-flight of the first,
// once per interleaved packet.
//
// #835 item 6: the aggregate is a CACHE, and a cache only decays if something
// recomputes it.  Until this fix the sole writer was the accepted-telemetry RX
// path, so a rocket that went silent while INFLIGHT froze the last `true` for
// the rest of the power cycle: the freshness window was unreachable and cmd-10,
// silence recovery and fixed-mode heartbeats stayed suppressed until reboot.
// loop_bs now re-evaluates every pass (see the log-lifecycle section), and the
// latch expires reads older than the window even if that call is ever lost.
//
// Two windows — see bs_log_policy::FreqLockLatch for why.  The short one gates
// the passive consumers; the long one gates anything that physically retunes
// the radio, which must stay shut for the whole plausible flight.
static bs_log_policy::FreqLockLatch freq_lock_latch;

// Passive consumers: silence recovery, fixed-mode heartbeats, auto-acquire.
static inline bool freqLockedForFlight()
{
    return freq_lock_latch.flightLockedAt(millis(), config::LOG_SILENCE_TIMEOUT_MS);
}

// Radio-moving consumers: the cmd-10 LoRa reconfigure transaction.
static inline bool freqLockedForRetune()
{
    return freq_lock_latch.retuneLockedAt(millis(), config::LOG_INFLIGHT_SAFETY_MS);
}

// #2157 (GAP-U2): no update of this board while a rocket is in flight: it ends
// in a restart, and nothing is received or logged until that is over. Runs on
// the NimBLE host task; the latch is a flag and a time stamp, each read whole.
static const char* bsOtaVeto(void* /*ctx*/)
{
    if (!freqLockedForRetune()) return nullptr;
    ESP_LOGW(TAG, "[OTA] update REFUSED: a rocket is in flight");
    return "inflight_refused";
}

// ----------------------------------------------------------------------------
// Per-packet channel-hop state (issues #40 / #41, phase 2a — BS side)
// ----------------------------------------------------------------------------
// The rockets own their hop schedules; the BS follows them.  Several-rocket
// hopping (decided 2026-12-10): every tracked rocket has its own hop follow
// (TrackedRocket::hop, bs_hop_follow.h), predicted from each frame's
// next_channel_idx and on-air start, and serviceHopRx() puts the radio on
// each rocket's channel in that rocket's slot, and on lora_freq_mhz between.
//   hop_active_       some followed rocket is hopping (recomputed every pass)
//   hop_idx_          the last hop channel the radio was put on (app, logs)
//   bs_rx_ch_         where the radio is now: a hop channel index, or
//                     bs_hop_follow::kHome for lora_freq_mhz
//   hop_needs_retune_ retune to the scheduler's choice even if bs_rx_ch_
//                     already names it (another path moved the radio)
//   hop_last_rx_ms_   last frame from a hopping rocket (coordinated scan)
static bool     hop_active_       = false;
static uint8_t  hop_idx_          = 0;
static bool     hop_needs_retune_ = false;
static uint32_t hop_last_rx_ms_   = 0;
static uint8_t  bs_rx_ch_         = bs_hop_follow::kHome;
// After a restart with hop mode on, rockets may be hopping that this BS does
// not know: park on the order's first channel for two cycles (parkMs).
static bool     hop_park_armed_    = false;
static uint32_t hop_park_until_ms_ = 0;
// This BS's own airtime per hop channel (bs_hop_follow::TxLedger).
static bs_hop_follow::TxLedger hop_tx_ledger_;
static uint32_t hop_ledger_refusals_ = 0;
static uint32_t hop_retunes_         = 0;   // scheduler retunes, for [STATS]
// #2001: retunes held for a frame on its way in, and holds that ran out.
static uint32_t hop_rx_holds_        = 0;
static uint32_t hop_rx_hold_expired_ = 0;
static uint32_t hop_rx_hold_since_ms_ = 0;   // 0 = not holding

// Link mode (#106 origin, user-facing since #150): suppress hopping and
// stay on lora_freq_mhz.  BS is the authority; the BLE handler for cmd 17
// (driven by the app's Fixed/Hopping picker) updates this flag, persists
// to NVS, and uplinks the same byte to the rocket via
// LORA_CMD_SET_HOP_DISABLED so both sides stay aligned —
// serviceHopModeResync() re-pushes on evidence of a mismatch.
// The NVS default is hopping (0) since 2026-12-10 (LORA_HOP_DEFAULT_VERSION).
// Initialized true so the window between boot and the NVS load never hops.
static bool     lora_hop_disabled = true;

// ==========================================================================
// SECTION: LoRa channel hopping
// ==========================================================================
// #150: packets-per-channel dwell for the CURRENT modulation, derived
// from real airtime so the FCC occupancy bound holds at every preset.
// 0 means hopping is not permitted at this (sf, bw, cr): the cmd-17
// enable is refused and the hop-follow path stays inert.  Uses the link
// gate (not the raw config function): CR-only changes are unverifiable
// over the air, so hopping is only offered at the factory CR — see
// loraHopDwellForLink.  Must match the rocket's computation — both call
// the same shared function.
static inline uint8_t currentHopDwell()
{
    return loraHopDwellForLink(lora_sf, lora_bw_khz, SIZE_OF_LORA_BUDGET, lora_cr);
}

// ----------------------------------------------------------------------------
// Channel-set state (#40 / #41 phase 3)
// ----------------------------------------------------------------------------
// Selected by `loraSelectChannelSet()` after the pre-launch scan finishes,
// persisted to NVS, and pushed to the rocket via LORA_CMD_CHANNEL_SET.
// `channel_set_bw_khz_` is the BW the mask was generated against — used
// to detect when a cmd-10 BW change invalidates the mask (we revert to
// "no skips" until the user re-runs the scan on the new BW).
//
// Rendezvous freq used to live here too (NVS-stored, scan-selected) but
// that allowed the BS and rocket to drift apart with no recovery path —
// see issue #105.  It's now compile-time hardcoded to the shared
// loraRendezvousMHz() (the LoRa region's) on both sides.
static uint8_t skip_mask_[LORA_SKIP_MASK_MAX_BYTES] = {0};
static uint8_t skip_mask_n_        = 0;        // 0 = no mask yet
static float   channel_set_bw_khz_ = 0.0f;     // BW the mask was built for

// #150: effective skip mask for the hop schedule = the scan mask (when
// valid for the current BW) + the implicit home-channel skip — identical
// derivation to the rocket's, so the expected-next sanity check compares
// like with like.  `buf` must hold LORA_SKIP_MASK_MAX_BYTES.
static const uint8_t* effectiveHopMask(uint8_t* buf, uint8_t n_channels)
{
    const bool mask_valid = (skip_mask_n_ == n_channels &&
                              channel_set_bw_khz_ == lora_bw_khz);
    if (mask_valid) memcpy(buf, skip_mask_, LORA_SKIP_MASK_MAX_BYTES);
    else            memset(buf, 0, LORA_SKIP_MASK_MAX_BYTES);
    (void)loraApplyHomeChannelSkip(buf, lora_bw_khz, lora_freq_mhz);
    return buf;
}

// The network's hop order over the effective mask (LoraHopSchedule.h): the
// order every rocket of this network builds from the same inputs.  Rebuilt
// when the network ID, the channel table or the mask changes.
// When this BS's own hop order last changed (a new mask, the session channel
// moved): rockets switch to it when its cmd 15 reaches them, so for a while a
// frame may be heard on a channel from the old order naming one from the new.
static uint32_t hop_order_changed_ms_ = 0;
static constexpr uint32_t HOP_DRIFT_GRACE_MS = 10000;

static const LoraHopOrder& hopOrderBs()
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
        if (built) hop_order_changed_ms_ = millis();
        loraHopOrderBuild(&order, network_id, n, mask);
        built = true;
        built_n = n;
        built_nid = network_id;
        memcpy(built_mask, mask, sizeof(mask));
    }
    return order;
}

// Mask-drift auto-recovery (#105 follow-up).  Set in the hop RX path
// when a rocket's announced next_channel_idx is not the channel after the
// one it was heard on in this BS's order — that means BS and OC have diverged
// skip-masks (typically: scan ran, cmd-15 push got displaced by a
// follow-on cmd-10, OC never received the new mask).  serviceMaskDriftRepush
// re-queues cmd 15 with a cooldown so it can't spam.
static bool     chset_drift_repush_pending = false;
static uint32_t chset_drift_repush_last_ms_ = 0;
static constexpr uint32_t CHSET_DRIFT_REPUSH_COOLDOWN_MS = 30000;
static uint32_t chset_drift_repush_count   = 0;  // for [STATS]

// Forward declarations — definitions live further down with the other
// channel-set machinery, but a couple of call sites (cmd-10 commit,
// boot-time NVS load) need them earlier in the file.
static void loadChannelSetFromNvs();
static void invalidateSkipMaskForBwChange();
static void analyzeAndPushFromCachedScan();
static void pushDriftChannelSet();
static void serviceMaskDriftRepush();
static void serviceHopModeResync();
static void serviceHopDisableDrain();
static void hopFollowResetAll();
static bool hopAnyHopping();
static void hopSessionUpdate(bool active, bool any_hopping, uint32_t silence_ms, uint32_t now);
static uint32_t bsSweepSilenceMs();

// ==========================================================================
// SECTION: Auto-acquire state
// ==========================================================================
// Auto-acquire + auto-scan state (#136).  Full definitions live just
// before setup_bs(); the enum + state variable are declared here so
// finalizeNoiseScan() can branch on them without forward-decl gymnastics.
enum class AutoAcquireState : uint8_t {
    AWAITING_ROCKET,
    GRACE_DELAY,
    SCANNING,
    COMMITTING,
    DONE,
};
static AutoAcquireState auto_acquire_state = AutoAcquireState::AWAITING_ROCKET;
static void autoAcquireOnScanFinalize();

// Noise-scan pass counter — actual scan machinery lives further down,
// but serviceHeartbeat() needs to see this to skip beats mid-scan.
// Moved up from its original spot near the scan code (#136 follow-up: a
// heartbeat TX during the auto-acquire scan caused subsequent passes
// of the multi-pass scan to refuse to start because tx_ongoing_ was
// still set when startScan() was retried).
static uint8_t scan_passes_remaining_ = 0;
// When the running noise scan started and how long it should take, for the
// apps' countdown ("bscn", bs_boot_scan::secondsLeft).
static uint32_t scan_started_ms_  = 0;
static uint32_t scan_expected_ms_ = 0;

// ==========================================================================
// LoRa region (LoraRegion.h; profiles in tools/lora_regions/regions.json)
// ==========================================================================
// The rocket leads and the base station follows: it takes the region a rocket
// reports in its v7 SLOW frames, and moves to that region's rendezvous preset
// when it changes (the rocket does the same on its side).  Before any rocket
// is heard the base station uses the user's override (BLE cmd 85), else the
// phone's region (cmd 86), else the region it used last (NVS "lregion").
// With none of those it makes NO transmission (no uplink, no heartbeat) and
// only listens.  While it hears no rocket it also sweeps every region's
// rendezvous, listening only (serviceRegionSweep).  The region sets the
// rendezvous preset, the hop table, the channels a cmd 10 may pick and the
// hourly airtime meter.
static LoraRegionLatch  bs_region;                 // fix_* = the region a rocket reported
static Preferences      bs_region_prefs;           // own namespace: "lora" is wiped on a schema bump
static LoraKeptChannel  bs_kept;                   // IREC's assigned channel (LoraKeptChannel.h)
static LoraAirtimeMeter bs_airtime;
static uint8_t          bs_region_heard      = LORA_REGION_NONE;   // latest a rocket reported ("lrr")
static uint32_t         bs_region_heard_ms   = 0;
static uint32_t         bs_region_old_slow_ms = 0;                 // a v5/v6 SLOW frame: a rocket with no region
static bool             bs_region_sweeping   = false;              // the radio is on a sweep channel
static bool             bs_region_move_owed  = false;              // session -> the new region's rendezvous
static float            bs_region_move_mhz   = 0.0f;               // ...or to where a sweep heard the rocket
static float            bs_region_move_bw    = 0.0f;               //    (0 = the region's rendezvous)
static uint32_t         bs_region_held_log_ms = 0;
static void sendCurrentConfig();

static const char* bsRegionName(uint8_t code) { return code ? loraRegionId(code) : "none"; }

static void bsKeptWrite()
{
    if (bs_region_prefs.begin("lregion", false))
    {
        bs_region_prefs.putBytes("kept", &bs_kept, sizeof(bs_kept));
        bs_region_prefs.end();
    }
}

// The rocket was heard on the session channel: in a region that keeps its
// channel (IREC), save it.  Writes flash only when the channel is a new one.
static void bsKeepSession()
{
    if (!loraKeepSession(bs_kept, lora_freq_mhz, lora_sf, lora_bw_khz, lora_cr)) return;
    bsKeptWrite();
    ESP_LOGW(TAG, "[REGION] saved %.3f MHz SF%u: this base station now starts here",
             (double)bs_kept.mhz, (unsigned)bs_kept.sf);
}

// On the saved channel: the rocket does not come to the rendezvous, so silence
// recovery and the region sweep must leave this one alone most of the time.
static bool bsOnKeptChannel()
{
    return loraKeptInForce(bs_kept) &&
           loraKeptIs(bs_kept, lora_freq_mhz, lora_sf, lora_bw_khz, lora_cr);
}

// Three of the gaps a rocket's airtime limit puts between its pad frames in
// this region (loraRegionPadGapMs; 0 without a limit, ~2 min at 1 %).  Below
// that, silence is a quiet pad, not a lost rocket: the region sweep and the
// silence recovery wait at least this long.
static uint32_t bsRegionPadGap3Ms()
{
    const uint32_t fast = loraTimeOnAirMs(SIZE_OF_LORA_FAST, lora_sf, lora_bw_khz, lora_cr,
                                          LORA_TELEM_PREAMBLE_SYMS);
    const uint32_t slow = loraTimeOnAirMs(SIZE_OF_LORA_SLOW, lora_sf, lora_bw_khz, lora_cr,
                                          LORA_TELEM_PREAMBLE_SYMS);
    return 3u * loraRegionPadGapMs(loraActiveRegion(), fast, slow, 2u);
}

enum class BsRegionTx : uint8_t { Go, Wait, Drop };

// May an uplink of toa_ms go now?  No region: never (the command is dropped,
// loudly).  On a sweep channel: not yet.  The session channel must be one of
// the region's (a hop schedule's channels are the region's by construction).
// An hourly airtime limit: wait for the meter.
static bool bs_region_lbt_missing = false;   // the region needs listen before talk; this radio path has none

static BsRegionTx bsRegionTxVerdict(uint32_t now_ms, uint32_t toa_ms, uint32_t reserve_ms = 0)
{
    const LoraRegionProfile* p = loraActiveRegion();
    if (p == nullptr || bs_region_lbt_missing) return BsRegionTx::Drop;
    if (!loraRegionSendTimeOk(p, toa_ms)) return BsRegionTx::Drop;
    if (bs_region_sweeping) return BsRegionTx::Wait;
    if (!hop_active_ && !loraRegionChannelAllowed(p, lora_comms.currentFrequencyMHz(), lora_bw_khz))
        return BsRegionTx::Drop;
    // reserve_ms: a heartbeat leaves that much of the hour for commands (#2033).
    if (bs_airtime.budget_ms != 0 &&
        !(reserve_ms == 0
              ? loraAirtimeAllow(bs_airtime, now_ms, toa_ms, /*in_flight=*/true, /*reserve_ms=*/0)
              : loraAirtimeAllow(bs_airtime, now_ms, toa_ms, /*in_flight=*/false, reserve_ms)))
        return BsRegionTx::Wait;
    return BsRegionTx::Go;
}

// #2027: the channel an uplink actually goes out on, once the radio is there
// (after hopTxRetune): one of the region's fixed channels, or, while following
// hopping rockets, a channel inside the region's hop bands.  After a region
// change the follow may still sit on the old region's table.
static bool bsRegionTxChannelOk()
{
    const LoraRegionProfile* p = loraActiveRegion();
    const float f = lora_comms.currentFrequencyMHz();
    return loraRegionChannelAllowed(p, f, lora_bw_khz) ||
           (hop_active_ && loraRegionHopChannelInside(p, f, lora_bw_khz));
}

static void bsRegionTxRecord(uint32_t now_ms, uint32_t toa_ms)
{
    if (bs_airtime.budget_ms != 0) loraAirtimeRecord(bs_airtime, now_ms, toa_ms);
}

static void bsRegionLogHeld(const char* what, BsRegionTx v)
{
    const uint32_t now = millis();
    if (bs_region_held_log_ms != 0 && (uint32_t)(now - bs_region_held_log_ms) < 30000) return;
    bs_region_held_log_ms = now ? now : 1;
    if (loraActiveRegion() == nullptr)
        ESP_LOGW(TAG, "[REGION] %s not sent: no LoRa region yet (a rocket's report, the "
                      "phone's region or a region picked in the app); listening only", what);
    else if (v == BsRegionTx::Drop)
        ESP_LOGW(TAG, "[REGION] %s not sent: %.3f MHz BW%.0f is not a %s channel", what,
                 (double)lora_comms.currentFrequencyMHz(), (double)lora_bw_khz,
                 bsRegionName(g_lora_active_region));
    else
        ESP_LOGI(TAG, "[REGION] %s waiting: %s", what,
                 bs_region_sweeping ? "sweeping the rendezvous channels" : "hourly airtime limit");
}

// The region in force may have changed: take it, and owe the move of the
// session to its rendezvous preset (serviceBsRegionMove, on the radio's task).
static void bsRegionApplyEffective(const char* why)
{
    LoraRegionSource src = LoraRegionSource::None;
    const uint8_t want = loraRegionEffective(bs_region, &src);
    const uint8_t old  = g_lora_active_region;
    loraSetActiveRegion(want);
    const LoraRegionProfile* p = loraActiveRegion();
    loraAirtimeConfigure(bs_airtime, p ? p->duty_permille : 0);
    bs_region_lbt_missing = !lora_comms.setListenBeforeTalk(p ? p->lbt_threshold_dbm : 0,
                                                            p ? p->lbt_sense_ms : 0);
    if (old == g_lora_active_region) return;
    ESP_LOGW(TAG, "[REGION] %s -> %s (%s)", bsRegionName(old),
             bsRegionName(g_lora_active_region), why);
    bs_hop_tx_picked = false;   // a new region starts at its own maximum
    bs_region_move_owed = true;
    // #2027: a hopping rocket follows a region change with a full move (the
    // new region's rendezvous, then a hop restart), and so does the base
    // station: its follow on the old table ends here, and serviceBsRegionMove
    // takes it to the rendezvous once nothing else holds the radio.
    if (hop_active_ || hopAnyHopping())
    {
        hopFollowResetAll();
        hopSessionUpdate(false, false, 0, millis());
    }
    sendCurrentConfig();
}

// Save the region this base station is using for its next power-on: a
// rocket's report or the phone's region (an override has its own key).
static void bsRegionSaveUsed()
{
    LoraRegionSource src = LoraRegionSource::None;
    const uint8_t r = loraRegionEffective(bs_region, &src);
    if (src != LoraRegionSource::Fix && src != LoraRegionSource::Phone) return;
    if (r == bs_region.saved) return;
    if (bs_region_prefs.begin("lregion", false))
    {
        bs_region_prefs.putUChar("saved", r);
        bs_region_prefs.end();
    }
    bs_region.saved = r;
}

// If we're following a hopping rocket and packets dry up for this long,
// give up and fall back to lora_freq_mhz so the existing silence /
// recovery machinery can take over.  Sized to swallow a handful of
// missed hop windows even at the slowest preset (Long Range = ~2 Hz),
// without holding the radio hostage if the rocket really has vanished.
static constexpr uint32_t HOP_SILENCE_FALLBACK_MS = 3000;

// ----------------------------------------------------------------------------
// Hop-session diagnostics (#105)
// ----------------------------------------------------------------------------
// A "hop session" begins when hop_active_ flips false→true (BS starts
// following the rocket's hop schedule) and ends on either silence-fallback
// or rocket-state-change.  The counters here let the operator see, after a
// flight, how often lock was lost, how long sessions lasted, and how many
// packets the BS *observed* missing during each session — together with
// the seq-derived per-packet loss in the CSV, this is the post-flight
// view that issue #105 was opened to enable.
static uint32_t hop_silence_events_count   = 0;   // lifetime, since boot
static uint32_t hop_session_started_ms     = 0;   // 0 = no active session
static uint32_t hop_session_total_pkts     = 0;   // accepted while hop_active_
static uint32_t hop_session_observed_loss  = 0;   // sum of observed gaps (#105)
static uint32_t lora_total_observed_loss   = 0;   // lifetime, since boot: frames missed in gaps under 10 s
// #2008: the rest of a lifetime loss figure.
static uint32_t lora_total_telem_pkts      = 0;   // telemetry frames from tracked rockets
static uint32_t lora_total_outage_frames   = 0;   // frames missed in gaps of 10 s or more
static uint32_t lora_seq_restarts          = 0;   // seq jumps that mean a rocket restarted

// ----------------------------------------------------------------------------
// Hop-mode resync (#150)
// ----------------------------------------------------------------------------
// The BS is the link-mode authority, but a rocket that rebooted before a
// cmd-17 change persisted (or missed it entirely) can disagree.  The RX
// path collects evidence and serviceHopModeResync() re-uplinks cmd 17
// with the BS's mode.  Two directions, different bars:
//   • BS hop-enabled, rocket announces NO_HOP in a hop state: legitimate
//     during rendezvous visits / coordinated-scan pauses, so require
//     HOP_MODE_RESYNC_STREAK consecutive frames before acting.
//   • BS fixed, rocket announces a real channel idx: never legitimate —
//     act on first evidence (cooldown still applies).
static constexpr uint8_t  HOP_MODE_RESYNC_STREAK      = 6;
static constexpr uint32_t HOP_MODE_RESYNC_COOLDOWN_MS = 10000;
static bool     hop_mode_resync_pending    = false;
static uint32_t hop_mode_resync_last_ms_   = 0;
static uint32_t hop_mode_resync_count_     = 0;

// #150 (review): graceful hop disable.  A cmd-17 disable taken while we
// are FOLLOWING a hop must drain its uplink retries on the channel the
// rocket is listening on BEFORE we stop following and retune away — the
// naive order (flip, retune, then let serviceUplink fire) put at most one
// blind retry on the hop channel and the rocket essentially never heard
// the disable.  Non-zero deadline = drain in progress; commit happens in
// serviceHopDisableDrain().
static constexpr uint32_t HOP_DISABLE_DRAIN_MAX_MS = 1500;
// Where the rocket hears commands in its listening turns only (LoraHopSchedule.h),
// one turn in three: three of those turns.
static constexpr uint32_t HOP_DISABLE_DRAIN_LISTEN_MS = 4500;
static uint32_t hop_disable_drain_deadline_ms = 0;

// Per-rocket tracker (replaces single last_decoded for multi-rocket support).
// One rocket per transmit slot: a fourth would have no slot and collide with
// the others, so it is turned away instead (findOrAllocRocket).
static constexpr int MAX_TRACKED_ROCKETS = LORA_TX_SLOT_COUNT;   // 3

// ==========================================================================
// SECTION: Multi-rocket tracker
// ==========================================================================
struct TrackedRocket {
    bool       active = false;
    uint8_t    rocket_id = 0;
    // From this rocket's name beacons, or until the first one the name saved
    // in NVS (bs_name_cache): that one is shown, but it is no beacon, so the
    // duplicate check never sees it and it brings no unit ID (board.ident
    // stays empty and board.kind Unknown).
    char       unit_name[24] = {0};
    // Which board this is, as its beacons say (the frame's "rui"), and the
    // last beacon's identity for the duplicate check.
    bs_board_id::State board = {};
    LoRaDataSI last_data = {};
    float      last_rssi = NAN;
    float      last_snr  = NAN;
    double     last_lat_deg = NAN;
    double     last_lon_deg = NAN;
    double     last_alt_m = NAN;
    bs_last_fix::LastFix last_fix = {};   // the last usable position (#2157, C4)
    uint32_t   last_seen_ms = 0;
    // #835 item 6 residual: last accepted TELEMETRY packet. last_seen_ms
    // above is also stamped by a NAME BEACON, which must not hold the
    // flight frequency lock alive.
    uint32_t   last_telem_ms = 0;
    // Free-running TX seq from the rocket (#105, widened to 16 bits in
    // proto v4).  -1 = no prior packet ("first contact"); on an
    // implausible forward delta we reset to -1 and treat the next
    // packet as fresh contact — most likely the rocket rebooted and
    // lora_tx_seq restarted at 0.  int32_t to hold the full uint16
    // range plus the -1 sentinel.
    int32_t    last_seq = -1;
    // Per-rocket CSV/freq-lock transition state (#381) — replaces the old
    // globals last_rocket_state / have_seen_first_state / inflight_entry_ms.
    bs_log_policy::RocketLogState log_state = {};
    // Three-rocket support. dup: two rockets on this rid (Tier 1 "dup").
    // phase: the last frame's on-air start, for the uplink gap gate. txslot:
    // the transmit-slot controller's timing window and lock state; slot_key is
    // the channel/modulation its window was measured on. hopping: the last
    // frame announced a hop channel (never slot-adjusted while it does).
    bs_dup_detect::State          dup     = {};
    bs_uplink_txwin::RocketPhase  phase   = {};
    bs_tx_slots::RocketSlot       txslot  = {};
    uint32_t                      slot_key = 0;
    bool                          hopping = false;
    // Several-rocket hopping: where this rocket is in its hop schedule, and
    // when its own heartbeat last went (one per hopping rocket, on its channel).
    bs_hop_follow::Follow         hop     = {};
    uint32_t                      last_hb_ms = 0;
    uint32_t                      slow_key = 0;       // operatingChanKey() when its last SLOW frame came
    uint8_t                       hop_mismatch = 0;   // #150 direction A, this rocket's run
    uint32_t                      chset_sent_gen = 0; // the channel list sent to it on the ground
    uint8_t                       region = LORA_REGION_NONE;  // its v7 SLOW frames' region (#2004)
    lora_pyro::Kept               pyro    = {};       // #2157: its v8 SLOW frames' pyro byte ("pr")
};
static TrackedRocket tracked_rockets[MAX_TRACKED_ROCKETS];

// A rocket's v7 SLOW frame said which region it transmits under.  The rocket
// leads: follow it on the ground, including the one change a rocket makes
// when its own fix overrules the region it booted with.  Never in flight.
// Rockets that disagree never flip the base station (#2004, owner decision
// 2026-12-11; bs_region_follow.h): it stays on the region it picked while a
// rocket it still hears reports that one.  "Still hears": within the silence
// that starts a region sweep (bsSweepSilenceMs), so a rocket on a 1 % pad,
// one frame every ~40 s, still holds it.
static uint32_t bs_region_stay_log_ms = 0;
static void bsRegionHeard(int slot, uint8_t code)
{
    if (code == LORA_REGION_NONE) return;
    const uint32_t now = millis();
    const bool news    = (bs_region_heard != code);
    bs_region_heard    = code;
    bs_region_heard_ms = now;
    if (slot >= 0 && slot < MAX_TRACKED_ROCKETS) tracked_rockets[slot].region = code;
    // With a region picked by hand nothing below changes the region in force,
    // so nothing would tell the app: "lrr" goes out here.
    if (news && bs_region.override_ != LORA_REGION_NONE) sendCurrentConfig();
    if (!loraRegionKnown(code)) return;           // a newer build's region: shown, not followed
    if (freqLockedForFlight()) return;
    bs_region_follow::Heard heard[MAX_TRACKED_ROCKETS];
    for (int i = 0; i < MAX_TRACKED_ROCKETS; i++)
    {
        heard[i].active       = tracked_rockets[i].active;
        heard[i].region       = tracked_rockets[i].region;
        heard[i].last_seen_ms = tracked_rockets[i].last_seen_ms;
    }
    const uint8_t picked = bs_region.fix_latched ? bs_region.fix_region : LORA_REGION_NONE;
    int holder = -1;
    const bs_region_follow::Verdict v =
        bs_region_follow::decide(picked, code, heard, MAX_TRACKED_ROCKETS, now, bsSweepSilenceMs(), &holder);
    if (v == bs_region_follow::Verdict::Same) return;
    if (v == bs_region_follow::Verdict::Stay)
    {
        if (bs_region_stay_log_ms == 0 || (uint32_t)(now - bs_region_stay_log_ms) >= 30000)
        {
            bs_region_stay_log_ms = now ? now : 1;
            ESP_LOGW(TAG, "[REGION] rocket %u reports %s; staying on %s, which rocket %u still reports",
                     slot >= 0 ? (unsigned)tracked_rockets[slot].rocket_id : 0u, bsRegionName(code),
                     bsRegionName(picked),
                     holder >= 0 ? (unsigned)tracked_rockets[holder].rocket_id : 0u);
        }
        return;
    }
    ESP_LOGI(TAG, "[REGION] a rocket reports %s", bsRegionName(code));
    bs_region.fix_latched = true;                 // "Fix" here = the rocket's report
    bs_region.fix_region  = code;
    bsRegionSaveUsed();
    bsRegionApplyEffective("rocket");
}
static_assert(bs_region_follow::kNone == LORA_REGION_NONE, "bs_region_follow uses the same none");

// The last name each rocket beaconed, per network ID, kept in NVS across
// restarts (bs_name_cache.h: a hopping rocket sends no beacon, #150).
static bs_name_cache::Table rocket_names;
static Preferences          bs_names_prefs;   // own namespace: "lora" is wiped on a schema bump
static uint8_t active_rocket_idx = 0;  // Which rocket the BLE telemetry currently shows

// ── Radio focus (#390) ──
// One rocket owns this BS's radio: hop-follow, the stale re-push subject
// (active_rocket_idx), and the default target for untargeted uplinks.
// Before #390 all of those keyed off "whichever packet arrived last",
// which flip-flopped at packet rate with two rockets in range.
//   focus_rid_pinned — app's explicit pin (cmd 45); survives until the app
//                      changes it or BLE resets us (RAM-only by design:
//                      the app re-sends on every connect).
//   focus_rid_auto   — sticky FIRST-heard rocket. One-way fallback to a
//                      fresh rocket only after the sticky one has been
//                      silent > FOCUS_AUTO_FALLBACK_MS; never ping-pongs
//                      between two live rockets.
static uint8_t focus_rid_pinned = 0;   // 0 = auto
static uint8_t focus_rid_auto   = 0;   // 0 = nothing heard yet
static constexpr uint32_t FOCUS_AUTO_FALLBACK_MS = 30000;

static uint8_t effectiveFocusRid()
{
    return focus_rid_pinned != 0 ? focus_rid_pinned : focus_rid_auto;
}

/// Tracker slot of a rocket id, or -1.
static int slotOfRid(uint8_t rid)
{
    for (int i = 0; i < MAX_TRACKED_ROCKETS; i++)
        if (tracked_rockets[i].active && tracked_rockets[i].rocket_id == rid)
            return i;
    return -1;
}

/// True when `rid` is the rocket this BS's radio is dedicated to.  With no
/// focus at all yet (nothing heard, no pin) every rocket qualifies — the
/// first packet then latches the auto focus.
static bool isFocusedRocket(uint8_t rid)
{
    const uint8_t f = effectiveFocusRid();
    return f == 0 || f == rid;
}

// Several-rocket hopping is on: the hop link mode, at a modulation that may hop.
static bool hopFollowEnabled()
{
    return !lora_hop_disabled && currentHopDwell() > 0;
}

// The hopping power in force: the user's pick (cmd 18) or the region's maximum.
static int8_t bsHopTxDbmNow()
{
    return loraHopTxDbm(loraActiveRegion(), bs_hop_tx_picked, bs_hop_tx_pick);
}

// The power for one uplink (loraFrameTxDbm, decided 2026-12-11): Fixed
// Channel, lora_tx_power; hopping, the hopping power on a rocket's hop channel
// and on lora_freq_mhz the hopping power but never above the region's
// one-channel default.
static int8_t bsUplinkTxDbm(bool on_hop_channel)
{
    return loraFrameTxDbm(loraActiveRegion(), hopFollowEnabled(), on_hop_channel,
                          lora_tx_power, bsHopTxDbmNow());
}

// Followed rockets: every tracked one when three FAST frames fit the slots;
// at a slower modulation (SF9 and up at BW250) only the focused one (#390),
// since their frames cannot be kept apart.
static bool hopFollowUse(int i)
{
    if (!tracked_rockets[i].active) return false;
    if (bs_tx_slots::airtimeFits(lora_sf, lora_bw_khz, lora_cr)) return true;
    return isFocusedRocket(tracked_rockets[i].rocket_id);
}

// Forget every rocket's hop position (the channel table or the link mode
// changed under them); their next frames place them again.
static void hopFollowResetAll()
{
    for (int i = 0; i < MAX_TRACKED_ROCKETS; i++) tracked_rockets[i].hop = bs_hop_follow::Follow{};
}

// Some followed rocket is on its hop schedule (heard lately or not).
static bool hopAnyHopping()
{
    for (int i = 0; i < MAX_TRACKED_ROCKETS; i++)
    {
        if (hopFollowUse(i) && tracked_rockets[i].hop.mode == bs_hop_follow::Mode::Hopping) return true;
    }
    return false;
}

// A followed hopping rocket heard within bs_hop_follow::kLostHoldMs: the
// follow is still searching for it, so silence recovery keeps off the radio.
static bool hopLostRocketHoldsRadio(uint32_t now_ms)
{
    bs_hop_follow::Follow fs[MAX_TRACKED_ROCKETS];
    bool use[MAX_TRACKED_ROCKETS];
    for (int i = 0; i < MAX_TRACKED_ROCKETS; i++)
    {
        fs[i]  = tracked_rockets[i].hop;
        use[i] = hopFollowUse(i);
    }
    return bs_hop_follow::lostHopperHoldsRadio(fs, use, MAX_TRACKED_ROCKETS, now_ms);
}

// #150 direction-A evidence starts over (a new link mode, or cmd 17 re-pushed).
static void hopMismatchResetAll()
{
    for (int i = 0; i < MAX_TRACKED_ROCKETS; i++) tracked_rockets[i].hop_mismatch = 0;
}

// The radio is where the hop scheduler last put it, on a hop channel (not
// lora_freq_mhz, and nobody else has moved it since).
static bool hopRadioOnHopChannel()
{
    if (bs_rx_ch_ == bs_hop_follow::kHome) return false;
    if (lora_comms.currentSpreadingFactor() != lora_sf) return false;
    const float f = loraChannelMHz(lora_bw_khz, bs_rx_ch_);
    return f > 0.0f && fabsf(lora_comms.currentFrequencyMHz() - f) < 0.0005f;
}

// The hop scheduler may move the radio (defined with serviceHopRx).
static bool hopRadioOurs();
// The radio is on the session link, where the power rule applies (ditto).
static bool bsRadioOnSessionLink();

/// Uplink target for rocket-directed commands: the focused rocket, or
/// broadcast while nothing has been heard yet (pre-#390 behaviour).
static uint8_t focusTargetRid()
{
    const uint8_t f = effectiveFocusRid();
    return f != 0 ? f : 0xFF;
}

/// Fold one received packet into the focus state: latch the first-heard
/// rocket, and (auto mode only) fall back one-way to a fresh rocket when
/// the sticky one has gone silent past the fallback window.
static void updateFocusOnPacket(uint8_t rid, uint32_t now_ms)
{
    if (focus_rid_auto == 0)
    {
        focus_rid_auto = rid;
        ESP_LOGI(TAG, "[FOCUS] Auto focus latched on rocket %u (first heard)",
                 (unsigned)rid);
        return;
    }
    if (focus_rid_pinned != 0 || rid == focus_rid_auto) return;
    const int fslot = slotOfRid(focus_rid_auto);
    if (fslot < 0 ||
        (now_ms - tracked_rockets[fslot].last_seen_ms) > FOCUS_AUTO_FALLBACK_MS)
    {
        ESP_LOGW(TAG, "[FOCUS] Auto focus fallback: rocket %u silent > %u s, following rocket %u",
                 (unsigned)focus_rid_auto,
                 (unsigned)(FOCUS_AUTO_FALLBACK_MS / 1000), (unsigned)rid);
        focus_rid_auto = rid;
    }
}

/// Hand tracker slot `i` to rocket `rid` with nothing of its previous occupant:
/// not the forward-fill accumulator (the RX path seeds every frame from
/// last_data, so an evicted rocket's fields would surface under the new rid),
/// not its seq (a phantom gap, and a duplicate-rid anomaly), position, link
/// stats, CSV transition state, duplicate flag or slot timing.
static void claimTrackerSlot(int i, uint8_t rid)
{
    tracked_rockets[i]              = TrackedRocket{};
    tracked_rockets[i].active       = true;
    tracked_rockets[i].rocket_id    = rid;
    tracked_rockets[i].last_seen_ms = millis();

    // A rocket this base station has heard before shows its last name at once:
    // a hopping one sends no beacon until it leaves its hop schedule.
    if (const char* name = bs_name_cache::lookup(rocket_names, network_id, rid))
    {
        TrackedRocket& tr = tracked_rockets[i];
        strncpy(tr.unit_name, name, sizeof(tr.unit_name) - 1);
        tr.unit_name[sizeof(tr.unit_name) - 1] = '\0';
        ESP_LOGI(TAG, "[NAME] rid=%u: showing its last name \"%s\" until it beacons",
                 (unsigned)rid, tr.unit_name);
    }
}

// Load the saved names (boot). A blob from another layout is dropped.
static void loadRocketNames()
{
    rocket_names = bs_name_cache::Table{};
    if (!bs_names_prefs.begin("rnames", true)) return;
    bs_name_cache::Table t;
    const size_t got = bs_names_prefs.getBytes("tbl", &t, sizeof(t));
    bs_names_prefs.end();
    if (got == sizeof(t) && bs_name_cache::valid(t))
    {
        rocket_names = t;
        ESP_LOGI(TAG, "[NAME] %u rocket name(s) remembered", (unsigned)rocket_names.n);
    }
}

// A beacon named this rocket: keep the name for the next restart. NVS is
// written only when the table changes (a rocket not held, or a rename).
static void rememberRocketName(uint8_t rid, const char* name)
{
    if (!bs_name_cache::remember(rocket_names, network_id, rid, name)) return;
    if (!bs_names_prefs.begin("rnames", false)) return;
    bs_names_prefs.putBytes("tbl", &rocket_names, sizeof(rocket_names));
    bs_names_prefs.end();
    ESP_LOGI(TAG, "[NAME] rid=%u name=%s saved for the next restart", (unsigned)rid, name);
}

static void buildRocketViews(bs_log_policy::RocketView out[MAX_TRACKED_ROCKETS]);

/// The tracker entry a rocket not yet followed may take, or -1 when all three
/// hold live rockets (bs_log_policy::replaceableIndex has the rule).
static int replaceableTrackerSlot(uint32_t now_ms)
{
    bs_log_policy::RocketView views[MAX_TRACKED_ROCKETS];
    buildRocketViews(views);
    return bs_log_policy::replaceableIndex(views, MAX_TRACKED_ROCKETS, now_ms,
                                           config::TRACKER_REPLACE_QUIET_MS,
                                           config::LOG_INFLIGHT_SAFETY_MS);
}

/// May a packet from `rid` be followed? Yes if it is followed already or the
/// tracker has an entry it may take; no for a fourth live rocket.
static bool trackerAdmits(uint8_t rid)
{
    return slotOfRid(rid) >= 0 || replaceableTrackerSlot(millis()) >= 0;
}

/// Find or allocate a tracker slot for a given rocket_id.
/// Returns index, or -1 when the tracker is full of live rockets: the
/// newcomer is turned away rather than a followed rocket evicted.
static int findOrAllocRocket(uint8_t rid) {
    const int have = slotOfRid(rid);
    if (have >= 0) return have;
    const int idx = replaceableTrackerSlot(millis());
    if (idx < 0) return -1;
    if (tracked_rockets[idx].active) {
        ESP_LOGW(TAG, "[RX] Tracker full: rocket %u (silent %lu s) replaced by rocket %u",
                 (unsigned)tracked_rockets[idx].rocket_id,
                 (unsigned long)((millis() - tracked_rockets[idx].last_seen_ms) / 1000),
                 (unsigned)rid);
    }
    claimTrackerSlot(idx, rid);
    return idx;
}

// Snapshot the tracked slots for the aggregate log-close / freq-lock
// decisions (#381). Pure data out; bs_log_policy does the reasoning.
static void buildRocketViews(bs_log_policy::RocketView out[MAX_TRACKED_ROCKETS])
{
    for (int i = 0; i < MAX_TRACKED_ROCKETS; i++) {
        out[i].active            = tracked_rockets[i].active;
        out[i].last_seen_ms      = tracked_rockets[i].last_seen_ms;
        out[i].state             = tracked_rockets[i].log_state.last_state;
        out[i].inflight_entry_ms = tracked_rockets[i].log_state.inflight_entry_ms;
        out[i].freq_lock         = tracked_rockets[i].log_state.freq_lock;
        out[i].last_telem_ms     = tracked_rockets[i].last_telem_ms;
    }
}

// The single write point for the aggregate flight lock, so every edge is
// logged once with the site that caused it.  Pre-#835 the RX-path write was
// silent, which is much of why a permanently stuck lock went unnoticed: the
// only trace in a capture was a secondary "[TXN] Refused" or an
// recoveryEnd("flight locked") — the symptom, never the state.
//
// The edge guard wraps only the logging.  latch.update() ALWAYS runs, because
// its last_eval_ms stamp is what the read-side backstop measures against; a
// stamp that advanced only on an edge would expire the lock one window after
// the first INFLIGHT packet regardless of ongoing telemetry.
static void updateFreqLock(const bs_log_policy::RocketView* views,
                           uint32_t now_ms, const char* why)
{
    const bool was_flight = freq_lock_latch.flight;
    const bool was_retune = freq_lock_latch.retune;
    freq_lock_latch.update(views, MAX_TRACKED_ROCKETS, now_ms,
                           config::LOG_SILENCE_TIMEOUT_MS,
                           config::LOG_INFLIGHT_SAFETY_MS);

    if (freq_lock_latch.flight != was_flight)
    {
        if (freq_lock_latch.flight)
            ESP_LOGI(TAG, "[LOG] Flight freq lock SET (%s) — silence recovery "
                          "and fixed-channel heartbeats suppressed", why);
        else
            ESP_LOGW(TAG, "[LOG] Flight freq lock CLEARED (%s) — silence "
                          "recovery and heartbeats re-enabled", why);
    }
    if (freq_lock_latch.retune != was_retune)
    {
        if (freq_lock_latch.retune)
            ESP_LOGI(TAG, "[LOG] Retune lock SET (%s) — cmd-10 refused for the "
                          "flight", why);
        else
            ESP_LOGW(TAG, "[LOG] Retune lock CLEARED (%s) — cmd-10 reconfigure "
                          "accepted again", why);
    }
}

// State of the most recently heard tracked rocket (0 = INITIALIZATION when
// none). The single-rocket predecessor was the last_rocket_state global —
// "state of whichever packet arrived last" — which matches the hop-follow
// code's one-rocket-drives-the-hop semantics (#40/#41 caveat).
static uint8_t lastSeenRocketState()
{
    uint32_t newest_ms = 0;
    uint8_t  state     = 0;
    for (int i = 0; i < MAX_TRACKED_ROCKETS; i++) {
        if (tracked_rockets[i].active &&
            tracked_rockets[i].log_state.have_seen_first &&
            tracked_rockets[i].last_seen_ms >= newest_ms) {
            newest_ms = tracked_rockets[i].last_seen_ms;
            state     = tracked_rockets[i].log_state.last_state;
        }
    }
    return state;
}

/// State of the FOCUSED rocket when it is tracked, else fall back to the
/// most recently heard one (#390).  Radio coordination (scan pauses) should
/// reason about the rocket that owns the hop, not whoever spoke last.
static uint8_t focusedRocketState()
{
    const int fslot = slotOfRid(effectiveFocusRid());
    if (fslot >= 0 && tracked_rockets[fslot].log_state.have_seen_first)
        return tracked_rockets[fslot].log_state.last_state;
    return lastSeenRocketState();
}
static char log_filename[64] = "";

// Time sync state (UTC time reference from phone via BLE)
static bool time_synced = false;
static uint32_t time_sync_millis = 0;
static uint16_t sync_year = 0;
static uint8_t  sync_month = 0, sync_day = 0;
static uint8_t  sync_hour = 0, sync_minute = 0, sync_second = 0;

// ── MAX17205G fuel gauge helpers ──
// The chip is read/configured through the TR_MAX17205G component.
// updateBattery() fans the latest readings into the global fields used by
// the BLE telemetry builder.

// ==========================================================================
// SECTION: Battery monitoring and charger FETs
// ==========================================================================
// Keep the new-board (BQ27Z746) battery protection FETs enabled. The gauge
// ships with FET_EN=0 (and a reset reverts to it), so we (re)enable whenever
// FET_EN has dropped and there is no active safety fault -- never overriding a
// real protection event. Also flags the "commanded on but not conducting" case
// (gate-drive / assembly fault, e.g. the EFC8811 open joint we hit). No-op on
// the MAX17205 board. Call right after bq_gauge.update() so the flags are fresh.
static void maintainBatteryFets()
{
    if (gauge_kind != GaugeKind::BQ27Z746) return;
    const TR_BQ27Z746_Data& d = bq_gauge.data();

    if (!d.fet_en)
    {
        // enableFetsIfNeeded() re-reads status and refuses while a fault is
        // active, so this is safe even mid-fault; it logs its own result.
        bq_gauge.enableFetsIfNeeded();
    }
    else if (!d.chg_fet_on || !d.dsg_fet_on)
    {
        static uint8_t throttle = 0;            // rate-limit (~every 15th cycle)
        if ((throttle++ % 15) == 0)
        {
            if (d.safety_active)
                ESP_LOGW(TAG, "BQ27Z746 safety protection holding a FET off (BattStatus=0x%04X)",
                         d.batt_status);
            else
                ESP_LOGW(TAG, "BQ27Z746 FET_EN=1, no fault, but CHG=%d DSG=%d -- FETs not conducting "
                              "(gate-drive/assembly?)", d.chg_fet_on, d.dsg_fet_on);
        }
    }
}

// ── Own-battery voltage via ADC (#835 item 2) ────────────────────────
//
// Boards with no fuel gauge (board_v3: the MAX17303 was deleted in 15da738,
// two weeks before the fab tag) measure the cell through a resistor divider
// instead. That commit said SoC "now reads a 1M/1M divider on GPIO1"; the
// firmware was never written, so bs_voltage/bs_soc sat at NaN forever.
//
// Every failure path here yields NaN rather than a number. A wrong battery
// reading is worse than an admitted unknown: the operator plans a recovery
// walk around it. In particular the esp-idf calibration curve is
// per-attenuation, so if the cali handle cannot be created we report nothing
// rather than scaling a raw count by a nominal full-scale and hoping.
//
// #714 generalised this from one hard-coded channel to every divider the
// board declares: one ADC1 unit, and per channel its own attenuation, its own
// calibration handle and its own divider. A second channel could not reuse
// the first's handle — the curve is per-attenuation, and the pack sense runs
// at 6 dB where the cell senses run at 12 dB.
struct AdcSense {
    const char*       name;
    int               gpio;        // -1 = the board has no such divider
    int               atten_db;
    float             divider;
    adc_channel_t     channel = ADC_CHANNEL_0;
    adc_cali_handle_t cali    = nullptr;
    bool              ready   = false;
};
static adc_oneshot_unit_handle_t sense_adc_unit = nullptr;
static AdcSense batt_sense     {"BATT",     config::BATT_VSENSE_GPIO,     config::BATT_VSENSE_ATTEN_DB,     config::BATT_VSENSE_DIVIDER};
static AdcSense pack_sense     {"PACK",     config::PACK_VSENSE_GPIO,     config::PACK_VSENSE_ATTEN_DB,     config::PACK_VSENSE_DIVIDER};
static AdcSense pack_mid_sense {"PACK MID", config::PACK_MID_VSENSE_GPIO, config::PACK_MID_VSENSE_ATTEN_DB, config::PACK_MID_VSENSE_DIVIDER};

static bool attenFromDb(int db, adc_atten_t* out)
{
    switch (db) {
        case 0:  *out = ADC_ATTEN_DB_0;   return true;
        case 2:  *out = ADC_ATTEN_DB_2_5; return true;
        case 6:  *out = ADC_ATTEN_DB_6;   return true;
        case 12: *out = ADC_ATTEN_DB_12;  return true;
        default: return false;
    }
}

static void initAdcSense(AdcSense& s)
{
    if (s.gpio < 0) return;   // not on this board

    if (sense_adc_unit == nullptr) {
        adc_oneshot_unit_init_cfg_t unit_cfg = {};
        unit_cfg.unit_id  = ADC_UNIT_1;
        unit_cfg.ulp_mode = ADC_ULP_MODE_DISABLE;
        if (adc_oneshot_new_unit(&unit_cfg, &sense_adc_unit) != ESP_OK) {
            ESP_LOGE(TAG, "[ADC] unit init failed — no divider can be read");
            return;
        }
    }

    // The header names a GPIO; let the driver say which channel that is,
    // and refuse a pin that is not on ADC1 rather than read the wrong one.
    adc_unit_t unit = ADC_UNIT_1;
    if (adc_oneshot_io_to_channel(s.gpio, &unit, &s.channel) != ESP_OK || unit != ADC_UNIT_1) {
        ESP_LOGE(TAG, "[ADC] %s: GPIO%d is not an ADC1 pin — unavailable", s.name, s.gpio);
        return;
    }
    adc_atten_t atten;
    if (!attenFromDb(s.atten_db, &atten)) {
        ESP_LOGE(TAG, "[ADC] %s: %d dB is not an attenuation — unavailable", s.name, s.atten_db);
        return;
    }

    adc_oneshot_chan_cfg_t chan_cfg = {};
    chan_cfg.atten    = atten;
    chan_cfg.bitwidth = ADC_BITWIDTH_DEFAULT;
    if (adc_oneshot_config_channel(sense_adc_unit, s.channel, &chan_cfg) != ESP_OK) {
        ESP_LOGE(TAG, "[ADC] %s: channel config failed — unavailable", s.name);
        return;
    }

    // Curve fitting is the S3's scheme. Created FOR THIS attenuation — the
    // curve is per-atten and mixing them mis-scales every read silently.
    adc_cali_curve_fitting_config_t cali_cfg = {};
    cali_cfg.unit_id  = ADC_UNIT_1;
    cali_cfg.atten    = atten;
    cali_cfg.bitwidth = ADC_BITWIDTH_DEFAULT;
    if (adc_cali_create_scheme_curve_fitting(&cali_cfg, &s.cali) != ESP_OK) {
        ESP_LOGE(TAG, "[ADC] %s: calibration unavailable (no eFuse cal data?) — "
                      "reporting no voltage rather than an uncalibrated guess", s.name);
        return;
    }

    s.ready = true;
    ESP_LOGI(TAG, "[ADC] %s ready: GPIO%d (ADC1_CH%d), divider %.3f, %d dB",
             s.name, s.gpio, (int)s.channel, (double)s.divider, s.atten_db);
}

// The voltage at the TOP of the divider, or NaN if it cannot be measured.
static float readAdcSense(const AdcSense& s)
{
    if (!s.ready) return NAN;
    // Average a handful: the dividers are high-impedance (up to 1M||1M =
    // 500k) and the 100 nF at each pin is the only reservoir, so single
    // reads are noisy.
    constexpr int kSamples = 8;
    int mv_sum = 0, taken = 0;
    for (int i = 0; i < kSamples; ++i) {
        int raw = 0;
        if (adc_oneshot_read(sense_adc_unit, s.channel, &raw) != ESP_OK) continue;
        int mv = 0;
        if (adc_cali_raw_to_voltage(s.cali, raw, &mv) != ESP_OK) continue;
        mv_sum += mv;
        ++taken;
    }
    if (taken == 0) return NAN;
    return ((float)mv_sum / (float)taken) * 0.001f * s.divider;
}

static void initSenseAdc()
{
    // Each is a no-op on a board that declares no such pin, so this runs
    // unconditionally: a gauged board simply has nothing to bring up.
    initAdcSense(batt_sense);
    initAdcSense(pack_sense);
    initAdcSense(pack_mid_sense);
}

// Returns the cell terminal voltage, or NaN if it cannot be measured.
static float readBatteryVolts() { return readAdcSense(batt_sense); }

// ── Cell current via the INA230 (Tinker-Base V2, board_v5.h) ─────────
//
// Averaging: 1024 samples of a 1.1 ms shunt conversion and a 1.1 ms bus
// conversion is one result every 2.25 s, just longer than the 2 s battery
// poll, so every poll reads the mean over the whole interval rather than
// whichever LoRa transmit burst a short window happened to catch. The current
// the operator wants is the mean one, the one that empties the cell.
static constexpr INA230_Avg      CELL_INA230_AVG = INA230_Avg::AVG_1024;
static constexpr INA230_ConvTime CELL_INA230_CT  = INA230_ConvTime::CT_1100us;
static constexpr uint16_t INA230_MASK_CVRF = 1u << 3;   // Mask/Enable: conversion ready

// Bring the INA230 up on the bus main.cpp just created. Any failure leaves
// cell_ina_present false, and updateBattery() falls back (kCellFallback).
static void initCellIna230()
{
    if (i2c_master_probe(i2c_bus, config::CELL_INA230_ADDR, 50 /* ms */) != ESP_OK)
    {
        ESP_LOGW(TAG, "[BATT] No INA230 at 0x%02X on the cell — %s",
                 config::CELL_INA230_ADDR, kCellFallback);
        return;
    }

    uint16_t cal_read = 0;
    const bool ok =
        cell_ina.begin(i2c_bus, config::I2C_FREQ_HZ) == TR_INA230_OK &&
        cell_ina.reset() == TR_INA230_OK &&
        cell_ina.setConfiguration(CELL_INA230_AVG, CELL_INA230_CT, CELL_INA230_CT,
                                  INA230_Mode::SHUNT_BUS_CONTINUOUS) == TR_INA230_OK &&
        cell_ina.calibrate(config::CELL_INA230_SHUNT_OHM,
                           config::CELL_INA230_CURRENT_LSB_A) == TR_INA230_OK &&
        cell_ina.readRegister(INA230_Reg::CALIBRATION, &cal_read) == TR_INA230_OK;

    // calibrate() returns OK on the write; read it back, because a CAL that
    // did not land reads as a confident 0 mA rather than as a fault.
    uint16_t cal_want = 0;
    (void)tr_ina230::computeCalibration(config::CELL_INA230_SHUNT_OHM,
                                        config::CELL_INA230_CURRENT_LSB_A, cal_want);
    if (!ok || cal_read != cal_want)
    {
        ESP_LOGW(TAG, "[BATT] INA230 at 0x%02X answered but did not configure (CAL 0x%04X, want 0x%04X) — %s",
                 config::CELL_INA230_ADDR, cal_read, cal_want, kCellFallback);
        return;
    }

    cell_ina_present = true;
    ESP_LOGI(TAG, "[BATT] INA230 on the cell at 0x%02X: %.0f mOhm shunt, %.3f mA/bit, CAL %u, "
                  "one result per %.2f s; current reads + charging / - discharging",
             config::CELL_INA230_ADDR, (double)(config::CELL_INA230_SHUNT_OHM * 1000.0f),
             (double)(config::CELL_INA230_CURRENT_LSB_A * 1000.0f), (unsigned)cal_read,
             1024.0 * 2.0 * 1.1e-3);
}

enum class CellInaRead { Ok, NotReady, Failed };

// One reading, in the base station's convention (bs_cell_current.h): the
// cell's own terminal volts and its current in mA, positive when charging.
static CellInaRead readCellIna230(float& cell_v, float& current_ma)
{
    if (!cell_ina_converted)
    {
        uint16_t me = 0;
        if (cell_ina.readMaskEnable(&me) != TR_INA230_OK) return CellInaRead::Failed;
        if (!(me & INA230_MASK_CVRF)) return CellInaRead::NotReady;   // still the power-on zeros
        cell_ina_converted = true;
    }
    float bus_v = NAN, shunt_mv = NAN, current_a = NAN;
    if (cell_ina.readBusVoltage_V(&bus_v)        != TR_INA230_OK ||
        cell_ina.readShuntVoltage_mV(&shunt_mv)  != TR_INA230_OK ||
        cell_ina.readCurrent_A(&current_a)       != TR_INA230_OK)
        return CellInaRead::Failed;
    const bs_cell_current::Reading r = bs_cell_current::fromIna230(bus_v, shunt_mv, current_a);
    cell_v     = r.cell_v;
    current_ma = r.current_ma;
    return CellInaRead::Ok;
}

// #714: the external 2S flight pack on J4 — PosADC for the whole pack, MidADC
// for cell 1. What the two pins mean (presence floor, the cell split, a mid
// tap that is not a cell) is bs_pack_sense, host-tested; this reads them and
// asks the charger whether it is regulating onto an empty jack.
static void updatePackSense()
{
    if (!pack_sense.ready) return;   // no pack divider on this board, or the ADC is dead: stays NaN
    const float pos_v = readAdcSense(pack_sense);
    const float mid_v = readAdcSense(pack_mid_sense);
    const bool charger_says_absent =
        config::HAS_PACK_CHARGER && pack_charger.present() && pack_charger.data().battery_absent;
    const bs_pack_sense::Reading r = bs_pack_sense::derive(pos_v, mid_v, charger_says_absent);

    const bool was_present = !isnan(bs_pack_voltage);
    bs_pack_voltage = r.pack_v;
    bs_pack_cell1   = r.cell1_v;
    bs_pack_cell2   = r.cell2_v;
    const bool now_present = !isnan(bs_pack_voltage);
    // Say it on the transition, not every poll.
    if (now_present && !was_present)
        ESP_LOGI(TAG, "[PACK] flight pack present: %.2f V (cells %.2f / %.2f)",
                 (double)bs_pack_voltage, (double)bs_pack_cell1, (double)bs_pack_cell2);
    else if (!now_present && was_present)
        ESP_LOGI(TAG, "[PACK] flight pack gone");
}
static void updateBattery()
{
    // #714: the flight pack on the charger jack rides the same cadence.
    // First, because the no-gauge branch below returns early.
    updatePackSense();

    // constexpr, not #if: HAS_FUEL_GAUGE is a config struct member, and an
    // #if on an undefined macro silently evaluates to 0 — which would have
    // run the ADC path on the gauged boards too.
    if constexpr (!config::HAS_FUEL_GAUGE)
    {
        // No gauge on this board. The Tinker-Base V2 has an INA230 on the cell
        // and reads it first; when it is absent, has not finished its first
        // averaging window, or stops answering, the divider is the source on a
        // board that has one, as on every other gauge-less board (#835 item 2).
        // The V2 has none (2026-12-02): readBatteryVolts() is NaN there, and so
        // is the cell until the INA230 answers.
        CellInaRead ina = CellInaRead::Failed;
        float ina_v = NAN, ina_ma = NAN;
        if (cell_ina_present) ina = readCellIna230(ina_v, ina_ma);

        bs_current_from_ina = (ina == CellInaRead::Ok);
        if (bs_current_from_ina) {
            bs_voltage = ina_v;
            bs_current = ina_ma;
        } else {
            bs_voltage = readBatteryVolts();
            bs_current = NAN;   // a divider has no current; NaN with no divider too
        }

        // Say it when the INA230 drops out or comes back, not every poll. The
        // wait for its first window is not a fault and says nothing.
        if (cell_ina_present && ina != CellInaRead::NotReady) {
            static int last_ok = -1;
            const int now_ok = bs_current_from_ina ? 1 : 0;
            if (now_ok != last_ok) {
                if (now_ok)
                    ESP_LOGI(TAG, "[BATT] cell from the INA230: %.3f V, %+.0f mA",
                             (double)bs_voltage, (double)bs_current);
                else
                    ESP_LOGW(TAG, "[BATT] INA230 read failed — %s", kCellFallback);
                last_ok = now_ok;
            }
        }

        if (isnan(bs_voltage)) {
            bs_soc           = NAN;
            bs_soc_estimated = false;
        } else {
            // 1S: BT2 is a single 18650 on a BQ21040 linear charger, so the
            // estimator's per-cell curve applies directly. The current is
            // passed in the estimator's own convention (+ = charging), but
            // BATTERY_INTERNAL_R_OHM is 0, so it does not compensate yet.
            bs_soc           = bq_soc_estimator.update(bs_voltage, 1,
                                                       isnan(bs_current) ? 0.0f : bs_current,
                                                       config::BATTERY_INTERNAL_R_OHM);
            bs_soc_estimated = true;
        }
        return;
    }

    if (!fuel_gauge_present) return;
    if (gauge_kind == GaugeKind::BQ27Z746)
    {
        bq_gauge.update();
        maintainBatteryFets();
        bs_voltage     = bq_gauge.voltage();
        bs_current     = bq_gauge.current();
        bs_temperature = bq_gauge.temperature();

        // #501: this gauge reported 0% SoC on a 4.17 V pack, with
        // RemainingCapacity=0 and FullChargeCapacity ~10x design. Impedance Track
        // derives all three by integrating current, and this part's CC Gain was
        // never calibrated (and GAUGE_EN ships at 0), so they are garbage — while
        // Voltage() is a direct ADC read and is correct. Prefer the gauge when it
        // is actually believable; otherwise estimate from voltage, which is at
        // least honest and gives us a low-battery warning.
        const bool gauge_ok = bs_battery_soc::gaugeSocPlausible(
            bq_gauge.gaugingEnabled(), bq_gauge.soc(), bq_gauge.fullCapacity(),
            (float)config::BATTERY_DESIGN_MAH, bs_voltage, config::BQ27Z746_CELLS);

        if (gauge_ok)
        {
            bs_soc           = bq_gauge.soc();
            bs_soc_estimated = false;
        }
        else
        {
            bs_soc = bq_soc_estimator.update(bs_voltage, config::BQ27Z746_CELLS,
                                             bs_current, config::BATTERY_INTERNAL_R_OHM);
            bs_soc_estimated = true;
        }

        // Say it once, and again only if the verdict flips — the operator needs to
        // know whether the number on the app is gauged or inferred.
        static int last_verdict = -1;
        const int verdict = gauge_ok ? 1 : 0;
        if (verdict != last_verdict)
        {
            if (gauge_ok)
                ESP_LOGI(TAG, "[BATT] BQ27Z746 gauge SoC is plausible — using it (%.0f%%)",
                         (double)bs_soc);
            else
                ESP_LOGW(TAG, "[BATT] BQ27Z746 SoC not trustworthy "
                              "(GAUGE_EN=%d, raw SOC=%.0f%%, FullCap=%.0f vs design %u mAh) — "
                              "falling back to voltage estimate (#501)",
                         bq_gauge.gaugingEnabled(), (double)bq_gauge.soc(),
                         (double)bq_gauge.fullCapacity(),
                         (unsigned)config::BATTERY_DESIGN_MAH);
            last_verdict = verdict;
        }
    }
    else if (gauge_kind == GaugeKind::MAX17303)
    {
        max17303_gauge.update();
        bs_voltage     = max17303_gauge.voltage();
        bs_soc         = max17303_gauge.soc();
        bs_current     = max17303_gauge.current();
        bs_temperature = max17303_gauge.temperature();

        // Protector observability (BQ FET saga lesson). No enable action
        // exists or is needed on this part — the protector runs the FETs —
        // but log WHY the battery path opened, once per transition.
        static bool last_fets_on = true;
        static uint16_t last_prot = 0;
        const bool fets_on = max17303_gauge.fetsOn();
        const uint16_t prot = max17303_gauge.protStatus();
        if (fets_on != last_fets_on || (prot != last_prot && prot != 0))
        {
            if (!fets_on || prot != 0)
                ESP_LOGW(TAG, "MAX17303 protector: FETs %s, ProtStatus=0x%04X",
                         fets_on ? "on" : "OFF", prot);
            else
                ESP_LOGI(TAG, "MAX17303 protector: FETs back on, faults clear");
        }
        last_fets_on = fets_on;
        last_prot = prot;
    }
    else
    {
        fuel_gauge.update();
        bs_voltage     = fuel_gauge.voltage();
        bs_soc         = fuel_gauge.soc();
        bs_current     = fuel_gauge.current();
        bs_temperature = fuel_gauge.temperature();
    }
}

// ==========================================================================
// SECTION: CSV logging: clock, file lifecycle, and writers
// ==========================================================================

// Days in each month (non-leap / leap year)
static const uint8_t days_in_month[2][12] = {
    {31,28,31,30,31,30,31,31,30,31,30,31},  // non-leap
    {31,29,31,30,31,30,31,31,30,31,30,31}   // leap
};

static bool isLeapYear(uint16_t y)
{
    return (y % 4 == 0 && y % 100 != 0) || (y % 400 == 0);
}

/// Compute current UTC time from the phone-synced reference + elapsed millis
static void getCurrentTime(uint16_t& year, uint8_t& month, uint8_t& day,
                           uint8_t& hour, uint8_t& minute, uint8_t& second)
{
    uint32_t elapsed_s = (millis() - time_sync_millis) / 1000;

    // Start from sync values
    year   = sync_year;
    month  = sync_month;
    day    = sync_day;
    hour   = sync_hour;
    minute = sync_minute;
    second = sync_second;

    // Add elapsed seconds with carry
    uint32_t total_sec = (uint32_t)second + elapsed_s;
    second = total_sec % 60;

    uint32_t total_min = (uint32_t)minute + total_sec / 60;
    minute = total_min % 60;

    uint32_t total_hr = (uint32_t)hour + total_min / 60;
    hour = total_hr % 24;

    uint32_t extra_days = total_hr / 24;
    while (extra_days > 0)
    {
        uint8_t dim = days_in_month[isLeapYear(year) ? 1 : 0][month - 1];
        if (day + extra_days <= dim)
        {
            day += extra_days;
            extra_days = 0;
        }
        else
        {
            extra_days -= (dim - day + 1);
            day = 1;
            month++;
            if (month > 12)
            {
                month = 1;
                year++;
            }
        }
    }
}

// Sync time → UTC seconds since the Unix epoch.  Relies on TZ=UTC0 being
// set in setup_bs() so mktime() interprets the broken-down time as UTC
// rather than local.  Returns 0 if no sync has happened yet.
static time_t syncedEpoch()
{
    if (!time_synced) return 0;
    struct tm tm_sync = {};
    tm_sync.tm_year = (int)sync_year - 1900;
    tm_sync.tm_mon  = (int)sync_month - 1;
    tm_sync.tm_mday = (int)sync_day;
    tm_sync.tm_hour = (int)sync_hour;
    tm_sync.tm_min  = (int)sync_minute;
    tm_sync.tm_sec  = (int)sync_second;
    return mktime(&tm_sync);
}

// Build "<mount>/lora_YYYYMMDD_HHMMSS.bin" for the given UTC epoch, walking
// _2/_3/.. suffixes on collision until a free path is found.  Mirrors the
// inline collision loop in startLogging() — extracted so the rename-on-
// time-sync path (#168) reuses the same naming + collision rules.
static void buildTimestampedLogPathForEpoch(time_t epoch,
                                             char* out_path, size_t out_len)
{
    struct tm tm_buf = {};
    gmtime_r(&epoch, &tm_buf);
    char basename[40];
    snprintf(basename, sizeof(basename),
             "lora_%04d%02d%02d_%02d%02d%02d.bin",
             tm_buf.tm_year + 1900, tm_buf.tm_mon + 1, tm_buf.tm_mday,
             tm_buf.tm_hour, tm_buf.tm_min, tm_buf.tm_sec);
    snprintf(out_path, out_len, "%s/%s", SD_MOUNT_POINT, basename);

    struct stat st;
    if (stat(out_path, &st) != 0) return;

    char base_no_ext[40];
    const size_t blen = strlen(basename);
    const size_t copy = (blen >= 4) ? (blen - 4) : blen;  // strip ".bin"
    memcpy(base_no_ext, basename, copy);
    base_no_ext[copy] = '\0';
    for (int suffix = 2; suffix < 100; suffix++)
    {
        snprintf(out_path, out_len, "%s/%s_%d.bin",
                 SD_MOUNT_POINT, base_no_ext, suffix);
        if (stat(out_path, &st) != 0) return;
    }
}

static uint16_t findNextFileNumber()
{
    uint16_t max_num = 0;
    DIR* dir = opendir(SD_MOUNT_POINT);
    if (!dir) return 1;

    struct dirent* entry;
    while ((entry = readdir(dir)) != nullptr)
    {
        // #137: use the strict parser so timestamped siblings (e.g.
        // lora_20260509_164143.bin) don't get matched as "lora_NNN.bin"
        // with the leading digits truncated to the low 16 bits (= 9885).
        // Pre-fix, that quirk made the BS pick lora_9886.bin after every
        // no-time-sync boot whose SD already held timestamped flights.
        uint16_t num = 0;
        if (bs_log_policy::parseSequentialFilename(entry->d_name, num))
        {
            if (num > max_num) max_num = num;
        }
    }
    closedir(dir);
    // parseSequentialFilename caps at 65535, so a card that somehow reached
    // the ceiling would wrap to 0 and start overwriting.  Saturate instead:
    // reusing the last slot is bad, silently reusing the FIRST is worse.
    if (max_num >= 0xFFFFu) return 0xFFFFu;
    return (uint16_t)(max_num + 1);
}

// ----------------------------------------------------------------------------
// Log writer task (#2000)
// ----------------------------------------------------------------------------
// Every file operation of the LoRa log runs on this task, never on the radio
// loop: the open (with its directory scan and collision checks), each record,
// the periodic flush, the rename on time sync and the close. The loop packs a
// record and copies it into log_mb; a write on SPIFFS can stall for hundreds of
// ms in garbage collection, which on the loop cost the next rocket's frame
// (bs_log_writer.h has the bench numbers). The task runs on the loop's core at
// a lower priority, so the loop preempts it between flash operations, and it
// starts a write only when bs_log_writer::mayWrite allows (the radio already
// on the next frame's channel while it follows hopping rockets).
//
// Messages are one type byte and a payload. The loop is the only sender and
// this task the only receiver, as a FreeRTOS message buffer requires.
enum : uint8_t
{
    LOGW_REC    = 1,   // a packed record (BS_LORA_RX_MSG or BS_EVENT_MSG)
    LOGW_START  = 2,   // payload: the timestamped basename, or "" for the next sequential number
    LOGW_STOP   = 3,
    LOGW_RENAME = 4,   // payload: time_t, when the open log opened (wall clock)
    LOGW_LIST   = 5,   // payload: [page u8][per_page u8] (#2007)
    LOGW_DELETE = 6,   // payload: [per_page u8][basename]; then page 0 of the list (#2007)
};
static MessageBufferHandle_t log_mb = nullptr;
static std::atomic<bool>     log_gate_following{false};
static std::atomic<uint32_t> log_gate_safe_until_ms{0};
static std::atomic<bool>     log_open_failed{false};   // the writer could not open a log
static std::atomic<uint32_t> log_ring_drops{0};        // records the buffer had no room for
static std::atomic<uint32_t> log_forced_writes{0};     // writes started outside the gate
static std::atomic<uint32_t> log_max_call_ms{0};       // longest file call since the last STATS
// log_filename is the writer's; the loop reads a copy (activeLogFilename).
static portMUX_TYPE log_name_mux = portMUX_INITIALIZER_UNLOCKED;

static bool bsQueryStorage(uint64_t& total, uint64_t& used);
static std::string buildFileListJson(uint8_t page, size_t per_page, const char* skip_basename);
static void deleteLogFile(const char* basename, const char* active_basename);

// The file list the writer built for the loop to send (#2007): the writer
// fills it while list_reply_state is 0 and sets 1; the loop takes it (2),
// sends it over BLE and sets 0. BLE stays on the loop.
static char                 list_reply[1024];
static std::atomic<uint8_t> list_reply_state{0};

static void setLogFilename(const char* path)
{
    portENTER_CRITICAL(&log_name_mux);
    snprintf(log_filename, sizeof(log_filename), "%s", path);
    portEXIT_CRITICAL(&log_name_mux);
}

// The open log's path as the writer last set it ("" before the first open).
static void activeLogFilename(char* out, size_t n)
{
    portENTER_CRITICAL(&log_name_mux);
    snprintf(out, n, "%s", log_filename);
    portEXIT_CRITICAL(&log_name_mux);
}

// Writer-task state: only logWriterTask and the functions it calls touch these.
static FILE*    w_file           = nullptr;
static char     w_path[64]       = "";
static uint32_t w_last_flush_ms  = 0;
static uint32_t w_write_count    = 0;

static void writerClose()
{
    if (!w_file) return;
    // #384 (#329 residual): fclose flushes the final buffered rows -- the
    // LANDED-close tail of a flight. A card-full here was fully silent.
    if (fclose(w_file) != 0)
    {
        log_write_fail_count++;
        ESP_LOGW(TAG, "[LOG] fclose() failed — final buffered rows may be lost (errno=%d %s)",
                 errno, strerror(errno));
    }
    w_file = nullptr;
    ESP_LOGI(TAG, "[LOG] Closed log: %s", w_path);
}

static void writerOpen(const char* basename)
{
    writerClose();   // a start while a log is open closes it first

    char path[64];
    if (basename[0] != '\0')
    {
        snprintf(path, sizeof(path), "%s/%s", SD_MOUNT_POINT, basename);
        // The LANDED-transition close (#107) closes and lets the next packet
        // auto-restart, which can land within the same wall-clock second as
        // the previous open -- `fopen("w")` on the same path would truncate
        // the just-finished flight. If the timestamped name already exists,
        // append _2/_3/.. so each flight stays on its own file. Sequential
        // names are already unique because findNextFileNumber returns max+1.
        struct stat st;
        if (stat(path, &st) == 0)
        {
            char base_no_ext[40];
            const size_t blen = strlen(basename);
            const size_t copy = (blen >= 4) ? (blen - 4) : blen;  // strip ".bin"
            memcpy(base_no_ext, basename, copy);
            base_no_ext[copy] = '\0';
            for (int suffix = 2; suffix < 100; suffix++)
            {
                snprintf(path, sizeof(path), "%s/%s_%d.bin", SD_MOUNT_POINT, base_no_ext, suffix);
                if (stat(path, &st) != 0) break;
            }
        }
    }
    else
    {
        // No time sync yet: the next sequential number. #897: fixed width at
        // 5 digits so every name sorts lexicographically in numeric order.
        const uint16_t num = findNextFileNumber();
        snprintf(path, sizeof(path), "%s/lora_%05u.bin", SD_MOUNT_POINT, num);
    }

    w_file = fopen(path, "wb");
    if (!w_file)
    {
        ESP_LOGE(TAG, "[LOG] Failed to open %s for writing! errno=%d (%s)",
                 path, errno, strerror(errno));
        log_open_failed = true;
        return;
    }

    // #850 follow-up: this file is BINARY, not CSV. Instead of a column
    // header it opens with a magic + version so a reader can identify it
    // without trusting the extension, and refuse a file it does not understand
    // rather than walking arbitrary bytes as records.
    //
    // The records that follow use the SAME framing as the rocket computer's log
    // (TR_I2C_Interface::packMessage — SOF/type/len/CRC16), so the same walker
    // reads both.
    const uint8_t magic[8] = {
        'T', 'R', 'B', 'S', 'L', 'O', 'G',        // "TRBSLOG"
        BS_LOG_FORMAT_VERSION,
    };
    const size_t hdr_written = fwrite(magic, 1, sizeof(magic), w_file);
    if (hdr_written != sizeof(magic))
    {
        // #384 (#329 residual): a full/wedged card at open used to fail the
        // header silently; every later consumer then sees a headerless file.
        log_write_fail_count++;
        ESP_LOGW(TAG, "[LOG] magic fwrite() failed (%u/%u, errno=%d %s)",
                 (unsigned)hdr_written, (unsigned)sizeof(magic),
                 errno, strerror(errno));
    }
    strncpy(w_path, path, sizeof(w_path) - 1);
    w_path[sizeof(w_path) - 1] = '\0';
    setLogFilename(w_path);
    w_last_flush_ms = millis();
    ESP_LOGI(TAG, "[LOG] Started logging: %s", w_path);
}

// Time sync arrived after a log opened under a sequential `lora_NNNNN.bin`
// name: rename it on disk to `lora_YYYYMMDD_HHMMSS.bin` for the wall-clock time
// at which it opened (#168). No-op when no log is open or it is already
// timestamped.
static void writerRename(time_t epoch_open)
{
    if (!w_file) return;
    const char* slash = strrchr(w_path, '/');
    const char* basename = slash ? (slash + 1) : w_path;
    uint16_t parsed_num = 0;
    if (!bs_log_policy::parseSequentialFilename(basename, parsed_num)) return;

    char new_path[64];
    buildTimestampedLogPathForEpoch(epoch_open, new_path, sizeof(new_path));

    // Flush + close, rename on disk, then reopen append. fflush alone
    // wouldn't be enough -- FATFS needs the file closed before rename().
    fflush(w_file);
    if (!using_internal_flash) fsync(fileno(w_file));
    fclose(w_file);
    w_file = nullptr;

    if (rename(w_path, new_path) != 0)
    {
        ESP_LOGW(TAG, "[LOG] rename %s -> %s failed (errno=%d %s); reopening original",
                 w_path, new_path, errno, strerror(errno));
        w_file = fopen(w_path, "ab");
        if (!w_file)
        {
            ESP_LOGE(TAG, "[LOG] Could not reopen %s after failed rename — logging stopped", w_path);
            log_open_failed = true;
        }
        return;
    }

    w_file = fopen(new_path, "ab");
    if (!w_file)
    {
        ESP_LOGE(TAG, "[LOG] Could not open %s after rename — logging stopped", new_path);
        log_open_failed = true;
        return;
    }
    strncpy(w_path, new_path, sizeof(w_path) - 1);
    w_path[sizeof(w_path) - 1] = '\0';
    setLogFilename(w_path);
    w_last_flush_ms = millis();
    ESP_LOGI(TAG, "[LOG] Time-sync arrived; renamed sequential log -> %s", w_path);
}

static void writerRecord(const uint8_t* rec, size_t rec_len)
{
    if (!w_file) return;   // the open failed, or a stop came first: the loop restarts it

    // Periodic storage usage check (every 100 writes)
    if (++w_write_count % 100 == 0)
    {
        uint64_t total = 0, used = 0;
        bsQueryStorage(total, used);
        if (total > 0 && used > (total * 9 / 10))
        {
            ESP_LOGW(TAG, "[LOG] %s nearly full! %llu/%llu bytes (%.0f%%)",
                     storageBackendName(),
                     (unsigned long long)used, (unsigned long long)total,
                     (double)used * 100.0 / (double)total);
        }
    }

    const size_t wrote = fwrite(rec, 1, rec_len, w_file);
    if (wrote != rec_len)
    {
        log_write_fail_count++;
        ESP_LOGW(TAG, "[LOG] fwrite() short (%u/%u, errno=%d %s)",
                 (unsigned)wrote, (unsigned)rec_len, errno, strerror(errno));
    }
}

// Periodic flush to flash. fflush() only pushes stdio buffers down to the OS --
// fsync() forces FATFS to commit dirty sectors to the card, so a power loss
// within the flush window doesn't lose buffered telemetry. Skip fsync on the
// SPIFFS fallback: SPIFFS persists writes synchronously and fsync is a no-op
// there. (#107)
static void writerFlushIfDue(uint32_t now)
{
    if (!w_file || (uint32_t)(now - w_last_flush_ms) < config::LOG_FLUSH_INTERVAL_MS) return;
    // #329: check the return values. A full card typically doesn't fail at
    // fwrite() (it buffers) -- it fails HERE, when fflush/fsync push the
    // buffered rows to FATFS (ENOSPC).
    bool ok = (fflush(w_file) == 0);
    if (ok && !using_internal_flash && fsync(fileno(w_file)) != 0) ok = false;
    if (!ok)
    {
        log_write_fail_count++;
        ESP_LOGE(TAG, "[LOG] flush/fsync failed (errno=%d %s) — buffered "
                      "rows may be lost (card full?)", errno, strerror(errno));
    }
    w_last_flush_ms = now;
}

// The open log's basename ("" when none is open): the list leaves it out, and
// a delete refuses it.
static const char* writerActiveBasename()
{
    if (w_file == nullptr) return "";
    const char* slash = strrchr(w_path, '/');
    return slash ? slash + 1 : w_path;
}

static void writerList(uint8_t page, size_t per_page)
{
    const std::string json = buildFileListJson(page, per_page, writerActiveBasename());
    // The loop takes a reply within a pass or two; a reply it has not taken
    // in a second is dropped (the app asks again).
    for (int i = 0; i < 1000 && list_reply_state.load() != 0; i++) vTaskDelay(1);
    if (list_reply_state.load() != 0)
    {
        ESP_LOGE(TAG, "[BLE] File list page %u not sent: the last one is still waiting", (unsigned)page);
        return;
    }
    if (json.size() >= sizeof(list_reply))
    {
        ESP_LOGE(TAG, "[BLE] File list page %u is %u B, over the reply buffer", (unsigned)page,
                 (unsigned)json.size());
        snprintf(list_reply, sizeof(list_reply), "[]");
    }
    else
    {
        memcpy(list_reply, json.c_str(), json.size() + 1);
    }
    list_reply_state = 1;
}

static void writerHandle(const uint8_t* m, size_t n)
{
    if (n == 0) return;
    switch (m[0])
    {
        case LOGW_REC:
            writerRecord(m + 1, n - 1);
            break;
        case LOGW_START:
        {
            char basename[40];
            const size_t len = std::min(n - 1, sizeof(basename) - 1);
            memcpy(basename, m + 1, len);
            basename[len] = '\0';
            writerOpen(basename);
            break;
        }
        case LOGW_STOP:
            writerClose();
            break;
        case LOGW_RENAME:
        {
            time_t epoch_open = 0;
            if (n - 1 == sizeof(epoch_open))
            {
                memcpy(&epoch_open, m + 1, sizeof(epoch_open));
                writerRename(epoch_open);
            }
            break;
        }
        case LOGW_LIST:
            if (n >= 3) writerList(m[1], m[2]);
            break;
        case LOGW_DELETE:
        {
            if (n < 3) break;
            char basename[64];
            const size_t len = std::min(n - 2, sizeof(basename) - 1);
            memcpy(basename, m + 2, len);
            basename[len] = '\0';
            deleteLogFile(basename, writerActiveBasename());
            writerList(0, m[1]);
            break;
        }
        default:
            break;
    }
}

static bs_log_writer::Gate logGate()
{
    bs_log_writer::Gate g;
    g.following_hop = log_gate_following.load();
    g.safe_until_ms = log_gate_safe_until_ms.load();
    return g;
}

static void logWriterTask(void*)
{
    static uint8_t m[1 + MAX_FRAME + 16];
    bool     pending       = false;
    uint32_t pending_since = 0;
    while (true)
    {
        const uint32_t now = millis();
        if (xMessageBufferIsEmpty(log_mb) == pdTRUE)
        {
            pending = false;
            if (bs_log_writer::mayWrite(logGate(), now, now, 0)) writerFlushIfDue(now);
            vTaskDelay(pdMS_TO_TICKS(2));
            continue;
        }
        if (!pending)
        {
            pending       = true;
            pending_since = now;
        }
        size_t pend = bs_log_writer::kRingBytes - xMessageBufferSpacesAvailable(log_mb);
        bs_log_writer::Gate g = logGate();
        if (!bs_log_writer::mayWrite(g, now, pending_since, pend))
        {
            vTaskDelay(1);
            continue;
        }
        if (g.following_hop && (int32_t)(g.safe_until_ms - now) <= 0) log_forced_writes++;

        // Drain while the gate stays open (a forced write drains it all).
        while (true)
        {
            const size_t n = xMessageBufferReceive(log_mb, m, sizeof(m), 0);
            if (n == 0) break;
            const int64_t t0 = esp_timer_get_time();
            writerHandle(m, n);
            const uint32_t ms = (uint32_t)((esp_timer_get_time() - t0) / 1000);
            if (ms > log_max_call_ms.load()) log_max_call_ms = ms;
            pend = bs_log_writer::kRingBytes - xMessageBufferSpacesAvailable(log_mb);
            if (!bs_log_writer::mayWrite(logGate(), millis(), pending_since, pend)) break;
        }
        writerFlushIfDue(millis());
    }
}

// Start the writer once storage is up (setup_bs). Without it nothing is
// logged, and STATS says so.
static void startLogWriter()
{
    log_mb = xMessageBufferCreate(bs_log_writer::kRingBytes);
    if (log_mb == nullptr)
    {
        ESP_LOGE(TAG, "[LOG] No RAM for the log buffer: the base station will not log");
        return;
    }
    // Core 1 with the loop (priority 5), below it, so the loop preempts it.
    if (xTaskCreatePinnedToCore(logWriterTask, "bs_logw", 6 * 1024, nullptr, 2, nullptr, 1) != pdPASS)
    {
        ESP_LOGE(TAG, "[LOG] Could not start the log writer: the base station will not log");
        vMessageBufferDelete(log_mb);
        log_mb = nullptr;
    }
}

// Loop side: queue one message for the writer. A record that would eat into the
// room kept for control messages is dropped and counted; a control message
// always fits that room.
static bool logPost(uint8_t type, const void* payload, size_t len, bool control)
{
    if (log_mb == nullptr) return false;
    uint8_t m[1 + MAX_FRAME + 16];
    if (len + 1 > sizeof(m)) return false;
    m[0] = type;
    if (len) memcpy(m + 1, payload, len);
    if (!control && !bs_log_writer::recordFits(xMessageBufferSpacesAvailable(log_mb), len + 1))
    {
        log_ring_drops++;
        return false;
    }
    if (xMessageBufferSend(log_mb, m, len + 1, 0) != len + 1)
    {
        if (control) ESP_LOGE(TAG, "[LOG] Log buffer full: control message %u lost", (unsigned)type);
        else         log_ring_drops++;
        return false;
    }
    return true;
}

// The writer could not open (or reopen) the log: the loop sees logging stop,
// and the auto-start retries after LOG_OPEN_RETRY_MS.
static void serviceLogWriterFeedback()
{
    if (log_open_failed.exchange(false)) logging_active = false;
    uint8_t ready = 1;
    if (list_reply_state.compare_exchange_strong(ready, 2))
    {
        ble_app.sendFileList(String(list_reply));
        list_reply_state = 0;
    }
}

static void startLogging()
{
    // The name is decided here for a synced clock (the writer adds _2/_3/.. on
    // a collision), or by the writer from the directory without one.
    char basename[40] = "";
    if (time_synced)
    {
        // Use timestamped filename (matches rocket's flight_YYYYMMDD_HHMMSS naming)
        uint16_t y; uint8_t mo, d, h, mi, s;
        getCurrentTime(y, mo, d, h, mi, s);
        snprintf(basename, sizeof(basename),
                 "lora_%04u%02u%02u_%02u%02u%02u.bin",
                 y, mo, d, h, mi, s);
    }
    log_open_failed = false;
    if (!logPost(LOGW_START, basename, strlen(basename), true))
    {
        logging_active = false;
        return;
    }
    logging_active    = true;
    log_start_ms      = millis();
    log_last_write_ms = millis();
}

static void stopLogging()
{
    if (!logging_active) return;
    logPost(LOGW_STOP, nullptr, 0, true);
    logging_active = false;
    log_last_open_attempt_ms = 0;  // allow the next packet to retry immediately (#107)

    // Disarm every rocket's INFLIGHT safety timer with the file it bounds
    // (#381) — a timer that expired while another rocket kept the log open
    // must not instantly close the NEXT session's file.
    for (int i = 0; i < MAX_TRACKED_ROCKETS; i++) {
        tracked_rockets[i].log_state.inflight_entry_ms = 0;
    }
}

// Called from the BLE time-sync command (#9) right after the sync clock is
// established. If the open log was opened pre-sync under a sequential
// `lora_NNNNN.bin` name, the writer renames it on disk to its proper
// `lora_YYYYMMDD_HHMMSS.bin` form, using the wall-clock at which the file
// actually opened (sync time minus the millis elapsed since the open). This is
// the root-cause fix for #168 -- the 5/17/26 test day produced `lora_002.bin` /
// `lora_003.bin` / `lora_004.bin` halves of three flights alongside their
// timestamped post-landing remnants because iOS BLE time-sync landed within a
// few seconds of each launch.
static void renameOpenLogIfSequential()
{
    if (!logging_active || !time_synced) return;

    const time_t epoch_sync = syncedEpoch();
    if (epoch_sync <= 0) return;
    // #902: ask the wrap-safe question: has the sync happened at or after the
    // log opened?
    const bool sync_after_open = (int32_t)(time_sync_millis - log_start_ms) >= 0;
    const uint32_t back_s = sync_after_open
                              ? (time_sync_millis - log_start_ms) / 1000U
                              : 0U;
    const time_t epoch_open = epoch_sync - (time_t)back_s;
    logPost(LOGW_RENAME, &epoch_open, sizeof(epoch_open), true);
}



// Query the active log filesystem (SPIFFS or FAT) for total/used bytes.
// Returns true if a backend is mounted and the query succeeded.
static bool bsQueryStorage(uint64_t& total, uint64_t& used)
{
    total = 0; used = 0;
    if (using_internal_flash)
    {
        size_t t = 0, u = 0;
        if (esp_spiffs_info(SPIFFS_PARTITION_LABEL, &t, &u) != ESP_OK) return false;
        total = t; used = u;
        return true;
    }
    // Ask by MOUNT POINT, not by FAT drive number. This used to be
    // f_getfree("0:"), which is only correct as long as our volume happens to
    // land on pdrv 0 — esp_vfs_fat_nand_mount() takes whatever ff_diskio_get_drive()
    // hands it, so nothing guarantees that, and a second FAT volume would make
    // this silently report the WRONG volume's free space. esp_vfs_fat_info()
    // resolves base_path -> drive itself, which also drops the manual
    // cluster/sector arithmetic (the external NAND mounts 4096-byte sectors, so
    // the old hardcoded-512 version of this under-reported by 8x).
    uint64_t total_b = 0, free_b = 0;
    if (esp_vfs_fat_info(SD_MOUNT_POINT, &total_b, &free_b) != ESP_OK) return false;
    total = total_b;
    used  = (total_b > free_b) ? (total_b - free_b) : 0;
    return true;
}

// ----------------------------------------------------------------------------
// Binary LoRa RX record
// ----------------------------------------------------------------------------
// Logs the bytes we actually received, plus the three things only the base
// station knows: when it arrived, how strong it was, and which channel it
// landed on. Everything else the old CSV carried is either inside the frame or
// derived from it, so it is recomputed by whatever renders the log.
//
// Takes the RAW frame, not the decoded LoRaDataSI, deliberately. With FAST and
// SLOW interleaved, the accumulator is a running picture rather than a record
// of this packet — writing it would log the same forward-filled values over and
// over and lose which fields actually arrived when. The raw bytes are the
// evidence; the picture can always be rebuilt from them.
static void logLoRaPacket(const uint8_t* frame, size_t frame_len,
                          float rssi, float snr, float rx_freq_mhz)
{
    if (!logging_active) return;
    if (frame == nullptr || frame_len == 0) return;

    BsLoRaRxHeader hdr{};
    hdr.time_ms = millis() - log_start_ms;
    // NaN is what the radio reports when it has no reading; it must not become
    // a plausible-looking 0 dBm in the log.
    hdr.rssi_dbm_x10 = (rssi == rssi) ? (int16_t)lroundf(rssi * 10.0f) : BS_RSSI_UNKNOWN;
    hdr.snr_db_x10   = (snr  == snr)  ? (int16_t)lroundf(snr  * 10.0f) : BS_RSSI_UNKNOWN;
    hdr.rx_freq_hz   = (uint32_t)lroundf(rx_freq_mhz * 1e6f);

    uint8_t payload[sizeof(BsLoRaRxHeader) + SIZE_OF_LORA_FAST];
    if (frame_len > SIZE_OF_LORA_FAST) return;   // cannot happen; never truncate silently
    memcpy(payload, &hdr, sizeof(hdr));
    memcpy(payload + sizeof(hdr), frame, frame_len);

    uint8_t rec[MAX_FRAME];
    size_t  rec_len = 0;
    if (!TR_I2C_Interface::packMessage(BS_LORA_RX_MSG, payload,
                                       sizeof(hdr) + frame_len,
                                       rec, sizeof(rec), rec_len))
    {
        log_write_fail_count++;
        ESP_LOGW(TAG, "[LOG] packMessage(BS_LORA_RX) failed");
        return;
    }

    // The writer task writes it (#2000); a full buffer drops it and counts it.
    logPost(LOGW_REC, rec, rec_len, false);
    log_last_write_ms = millis();
}

// ----------------------------------------------------------------------------
// Binary hop-event record (#105)
// ----------------------------------------------------------------------------
// Interleaved with the RX records in the same file and the same framing, so a
// single pass over the log sees telemetry and events in arrival order — the
// property the old CSV got by padding event rows out to the full column count.
// Binary needs no padding: the record type distinguishes them.  The text is
// free-form; downstream scripts match on it to plot session timelines and loss
// histograms.
//
// Skipped when logging_active=false so we don't open a file just to record
// an event with no surrounding telemetry.  Hop transitions still go to
// ESP_LOG via the existing logging at the call site, so nothing is lost.
static void logHopEvent(const char* event_str, float rx_freq_mhz)
{
    if (!logging_active || event_str == nullptr) return;

    size_t text_len = strnlen(event_str, BS_EVENT_TEXT_MAX);

    BsEventHeader hdr{};
    hdr.time_ms    = millis() - log_start_ms;
    hdr.rx_freq_hz = (uint32_t)lroundf(rx_freq_mhz * 1e6f);
    hdr.text_len   = (uint8_t)text_len;

    uint8_t payload[sizeof(BsEventHeader) + BS_EVENT_TEXT_MAX];
    memcpy(payload, &hdr, sizeof(hdr));
    memcpy(payload + sizeof(hdr), event_str, text_len);

    uint8_t rec[MAX_FRAME];
    size_t  rec_len = 0;
    if (!TR_I2C_Interface::packMessage(BS_EVENT_MSG, payload,
                                       sizeof(hdr) + text_len,
                                       rec, sizeof(rec), rec_len))
    {
        log_write_fail_count++;
        ESP_LOGW(TAG, "[LOG] packMessage(BS_EVENT) failed");
        return;
    }

    logPost(LOGW_REC, rec, rec_len, false);   // the writer task writes it (#2000)
    log_last_write_ms = millis();
}

// Returns the radio's currently-tuned RX frequency for the hop diagnostics
// CSV — i.e. the channel the BS was sitting on when this packet arrived
// (or when this hop event fired).  Single source of truth so callers don't
// have to re-derive lora_freq_mhz vs loraChannelMHz(...) inline.
static inline float currentRxFreqMHz()
{
    if (bs_rx_ch_ != bs_hop_follow::kHome) {
        const float f = loraChannelMHz(lora_bw_khz, bs_rx_ch_);
        if (f > 0.0f) return f;
    }
    return lora_freq_mhz;
}

// Record the operator's phone fix as an EVENT row (BLE_BS_CMD_SET_PHONE_FIX).
//
// This is the base station's position, which nothing else in the system
// captures: the BS has no GNSS, so every lat/lon in this CSV is the ROCKET's
// relayed position. Range -- the whole point of a range test -- was therefore
// unreconstructable from the logs alone.
//
// Emitted as an EVENT row rather than a new column because the schema already
// has the mechanism (state == "EVENT", free-text `event`), every existing
// parser already skips those rows, and the fix arrives on its own cadence
// rather than per packet. Range is then a one-line offline computation
// against the rocket lat/lon on the surrounding telemetry rows.
//
// The event text is space-separated: `event` is a CSV field and a comma here
// would silently shift every column to its right.
static void logPhoneFixEvent(int32_t lat_e7, int32_t lon_e7,
                             int16_t alt_m, uint8_t h_acc_m)
{
    if (!logging_active) return;
    char ev[96];
    snprintf(ev, sizeof(ev),
             "phone_fix lat=%.7f lon=%.7f alt=%d hacc=%u",
             (double)lat_e7 * 1e-7, (double)lon_e7 * 1e-7,
             (int)alt_m, (unsigned)h_acc_m);
    logHopEvent(ev, currentRxFreqMHz());
}

// ==========================================================================
// SECTION: BLE file operations (list, delete, download)
// ==========================================================================

// The list and delete run on the log writer task (#2007): a SPIFFS directory
// scan reads every block's lookup page, and a delete writes, so on the radio
// loop opening LoRa Logs or deleting logs stalled every hopping rocket for
// hundreds of ms or more. The loop posts the request; the writer does the file
// work in its gate and hands the page back for the loop to send over BLE.
// Without a writer (no RAM for it at boot) the loop does it, as before.
// The download still opens, seeks and reads on the loop (#380).

// One page of the file list as JSON, leaving out skip_basename (the open log).
static std::string buildFileListJson(uint8_t page, size_t files_per_page, const char* skip_basename)
{
    // Stream the WHOLE directory past a window that keeps only the N greatest
    // names (#835 item 5).  This used to read into `FileEntry entries[64]` and
    // stop at 64 BEFORE sorting; readdir returns on-disk slot order, so the
    // entries it never reached were the newest logs and the just-recorded
    // flight became unlistable and undownloadable once the directory held 64+
    // files.  N is sized to the requested page, so page 0 is correct for any
    // directory size and only paging depth is bounded.
    const size_t want = bs_file_list::windowFor(page, files_per_page,
                                                config::FILE_LIST_MAX_WINDOW);
    if (want == 0)
    {
        // Past the deepest page we will build a window for.  An empty page is
        // the "list ended" signal both apps already stop on.
        ESP_LOGW(TAG, "[BLE] File list page %u beyond max window (%u entries)",
                 (unsigned)page, (unsigned)config::FILE_LIST_MAX_WINDOW);
        return "[]";
    }

    std::unique_ptr<bs_file_list::Entry[]> storage(
        new (std::nothrow) bs_file_list::Entry[want]);
    if (!storage)
    {
        ESP_LOGE(TAG, "[BLE] File list page %u: out of memory for %u entries",
                 (unsigned)page, (unsigned)want);
        return "[]";
    }
    bs_file_list::TopNames window(storage.get(), want);

    DIR* dir = opendir(SD_MOUNT_POINT);
    if (dir)
    {
        struct dirent* entry;
        while ((entry = readdir(dir)) != nullptr)
        {
            if (entry->d_type == DT_DIR) continue;
            if (skip_basename[0] != '\0' && strcmp(entry->d_name, skip_basename) == 0) continue;
            window.offer(entry->d_name);
        }
        closedir(dir);
    }

    // Build JSON.  stat() only the rows we actually emit -- the old code
    // stat()ed every file it collected, which on FAT is a directory walk each.
    const size_t start = (size_t)page * files_per_page;
    std::string json = "[";
    size_t emitted = 0;
    for (size_t i = start; i < window.count() && emitted < files_per_page; ++i)
    {
        const char* name = window.at(i);
        if (emitted > 0) json += ",";

        char fullpath[64];
        snprintf(fullpath, sizeof(fullpath), "%s/%s", SD_MOUNT_POINT, name);
        struct stat st;
        const uint32_t fsize = (stat(fullpath, &st) == 0) ? (uint32_t)st.st_size : 0;

        json += "{\"name\":\"";
        json += name;
        json += "\",\"size\":";
        json += std::to_string(fsize);
        json += "}";
        ++emitted;
    }
    json += "]";

    ESP_LOGI(TAG, "[BLE] File list page %u: %u files (total %u)",
             (unsigned)page, (unsigned)emitted, (unsigned)window.total());
    return json;
}

// Delete one log, never the open one.
static void deleteLogFile(const char* basename, const char* active_basename)
{
    if (basename[0] == '\0') return;
    if (active_basename[0] != '\0' && strcmp(basename, active_basename) == 0)
    {
        ESP_LOGW(TAG, "[BLE] Cannot delete active log: %s", basename);
        return;
    }
    char path[64];
    snprintf(path, sizeof(path), "%s/%s", SD_MOUNT_POINT, basename);
    if (remove(path) == 0) ESP_LOGI(TAG, "[BLE] Deleted: %s", basename);
    else                   ESP_LOGE(TAG, "[BLE] Delete failed: %s", basename);
}

// The open log's basename as the loop knows it (for the no-writer fallback).
static void loopActiveBasename(char* out, size_t n)
{
    out[0] = '\0';
    if (!logging_active) return;
    char path[64];
    activeLogFilename(path, sizeof(path));
    const char* slash = strrchr(path, '/');
    snprintf(out, n, "%s", slash ? slash + 1 : path);
}

// #1144: the page size is what the app asked for, clamped to what one
// notification can carry. 0 means the app sent no per_page byte, which keeps
// the historical 5 that every shipped app assumes. The base station lists
// filenames rather than index entries, but the budget arithmetic is the same
// and shares the wire-format constants.
static uint8_t fileListPerPage()
{
    return (uint8_t)tr_flightlog::wire_format::clampFileListPerPage(
        ble_app.getFileListPerPage(), ble_app.maxNotifyBytes());
}

static void handleFileListCommand()
{
    const uint8_t page     = ble_app.getFileListPage();
    const uint8_t per_page = fileListPerPage();
    const uint8_t req[2]   = {page, per_page};
    if (logPost(LOGW_LIST, req, sizeof(req), true)) return;

    char active[64];
    loopActiveBasename(active, sizeof(active));
    ble_app.sendFileList(buildFileListJson(page, per_page, active));
}

static void handleDeleteCommand()
{
    String filename = ble_app.getDeleteFilename();
    if (filename.length() == 0) return;
    // The list that follows: page 0, at the page size the next list request
    // would get (as before, when the delete called handleFileListCommand).
    const uint8_t per_page = fileListPerPage();

    uint8_t req[1 + 63];
    const size_t len = std::min((size_t)filename.length(), sizeof(req) - 1);
    req[0] = per_page;
    memcpy(req + 1, filename.c_str(), len);
    if (logPost(LOGW_DELETE, req, 1 + len, true)) return;

    char active[64];
    loopActiveBasename(active, sizeof(active));
    deleteLogFile(filename.c_str(), active);
    ble_app.sendFileList(buildFileListJson(0, per_page, active));
}

// ---------------------------------------------------------------------------
// Cooperative BLE file download (#380).
//
// The download used to run to completion inside the command dispatch — a
// synchronous fread/sendFileChunk/delay(15 ms) loop on the single bs_loop
// task. A 120 KB CSV blocked the loop ~11 s (a multi-MB log for minutes),
// starving telemetry RX, uplink retries, heartbeats, the LoRa transaction /
// recovery state machines, and CSV flushes; a >5 min download silence-closed
// the active log. It is now a state machine serviced once per loop iteration
// (mirroring coord_scan_state_): startDownload() opens the file and captures
// state, serviceDownload() emits at most one chunk per pass, gated on the
// same 15 ms wall-time spacing the BLE notify path needs to drain its mbufs
// (bs_download_policy::mayEmitChunk — the loop runs ~1 ms, so pacing must be
// wall-time, not loop cadence). Throughput is unchanged (~11 KB/s); the loop
// keeps servicing everything else between chunks.
static FILE*    dl_file_          = nullptr;
static uint32_t dl_file_size_     = 0;
static uint32_t dl_offset_        = 0;
static uint32_t dl_last_chunk_ms_ = 0;
static char     dl_name_[40]      = {0};  // for logging only

static void finishDownload(const char* outcome)
{
    ESP_LOGI(TAG, "[BLE] Download %s: %s (%lu of %lu bytes sent)",
             outcome, dl_name_, (unsigned long)dl_offset_,
             (unsigned long)dl_file_size_);
    if (dl_file_ != nullptr) fclose(dl_file_);
    dl_file_          = nullptr;
    dl_file_size_     = 0;
    dl_offset_        = 0;
    dl_last_chunk_ms_ = 0;
    dl_name_[0]       = '\0';
}

static void startDownload()
{
    // getDownloadFilename() clears on read — capture everything now; the
    // per-iteration service below must not touch the BLE pending slot.
    String filename = ble_app.getDownloadFilename();
    if (filename.length() == 0) return;

    if (dl_file_ != nullptr)
    {
        // A new request supersedes an in-flight transfer (same "latest wins"
        // semantics as the uplink slot). The app only runs one download UI.
        ESP_LOGW(TAG, "[BLE] New download request supersedes active transfer");
        finishDownload("superseded");
    }

    char path[64];
    snprintf(path, sizeof(path), "%s/%s", SD_MOUNT_POINT, filename.c_str());
    FILE* f = fopen(path, "r");
    if (!f)
    {
        ESP_LOGE(TAG, "[BLE] Download failed, file not found: %s", filename.c_str());
        // #526: EOF|ABORT, not a bare EOF.  A bare EOF is indistinguishable
        // from a successful zero-byte transfer, and the app saves it and
        // reports success — so a log rotated or bulk-deleted between the
        // listing and the request lands as a 0-byte "downloaded" file.
        (void)ble_app.sendFileChunk(0, nullptr, 0, true, /*abort=*/true);
        return;
    }

    // Size measured at open bounds the whole transfer — a still-growing active
    // log downloads the bytes that existed at request time and terminates.
    fseek(f, 0, SEEK_END);
    dl_file_size_ = (uint32_t)ftell(f);
    fseek(f, 0, SEEK_SET);

    dl_file_          = f;
    dl_offset_        = 0;
    dl_last_chunk_ms_ = 0;
    snprintf(dl_name_, sizeof(dl_name_), "%s", filename.c_str());

    ESP_LOGI(TAG, "[BLE] Starting download: %s (%lu bytes)",
             dl_name_, (unsigned long)dl_file_size_);
}

static void serviceDownload()
{
    if (dl_file_ == nullptr) return;

    if (!ble_app.isConnected())
    {
        // Abort without an EOF chunk, matching the old behavior — the peer is
        // gone, and a reconnecting app re-requests from scratch.
        ESP_LOGW(TAG, "[BLE] Disconnected during download, aborting");
        finishDownload("aborted");
        return;
    }

    const uint32_t now = millis();
    if (!bs_download_policy::mayEmitChunk(now, dl_last_chunk_ms_,
                                          config::BLE_CHUNK_DELAY_MS))
    {
        return;  // BLE notify path still draining — try next iteration
    }

    const auto plan = bs_download_policy::nextChunk(
        dl_file_size_, dl_offset_, config::BLE_FILE_CHUNK_SIZE);

    uint8_t chunk_buf[config::BLE_FILE_CHUNK_SIZE];
    size_t got = 0;
    if (plan.read_len > 0)
    {
        got = fread(chunk_buf, 1, plan.read_len, dl_file_);
        if (got == 0)
        {
            // Unexpected short read (SD error / file truncated underneath us).
            // Terminate with an empty EOF chunk so the app doesn't hang — the
            // old loop just stopped here without ever flagging EOF.
            ESP_LOGE(TAG, "[BLE] Download read failed at offset %lu of %s",
                     (unsigned long)dl_offset_, dl_name_);
            (void)ble_app.sendFileChunk(dl_offset_, nullptr, 0, true, /*abort=*/true);
            finishDownload("failed");
            return;
        }
    }

    const bool eof = plan.eof && (got == plan.read_len);
    if (!ble_app.sendFileChunk(dl_offset_, got ? chunk_buf : nullptr, got, eof))
    {
        // sendFileChunk only returns false once the whole reliable-send
        // backpressure budget is spent (#524), i.e. the chunk is genuinely
        // lost.  Its contract requires the caller to abort rather than carry
        // on: the app appends chunks sequentially and never inspects the
        // offset field, so continuing past a dropped chunk splices the file
        // silently and hands over a CSV with an invisible hole in the middle
        // that still parses.  The out_computer and the mini already do this;
        // the base station was the one downloader that did not (#827).
        ESP_LOGE(TAG, "[BLE] Download chunk send failed at offset %lu of %s, aborting",
                 (unsigned long)dl_offset_, dl_name_);
        (void)ble_app.sendFileChunk(dl_offset_, nullptr, 0, true, /*abort=*/true);
        finishDownload("failed");
        return;
    }
    dl_offset_ += got;
    dl_last_chunk_ms_ = now;

    if (eof) finishDownload("complete");
}

// ==========================================================================
// SECTION: BLE telemetry frame and console output
// ==========================================================================

static const char* rocketStateToString(uint8_t state)
{
    switch (state)
    {
        case 0:  return "INIT";
        case 1:  return "READY";
        case 2:  return "PRELAUNCH";
        case 3:  return "INFLIGHT";
        case 4:  return "LANDED";
        case 5:  return "MAG_CAL";
        default: return "UNKNOWN";
    }
}

// #2210: the flight ID a rocket's last v8 SLOW frame carried, for the phone
// ("fid"): the apps join the rocket's own log to ours with it. 0 from an older
// rocket, or one that has prepared no flight log since it started: not sent.
//
// On some frames only (`its_turn`). The key is 12 B at most and a relayed
// frame at MTU 512 is already cut at its tail, so on every frame it would
// keep the same key or two off for good. It changes once a flight, and a
// phone that misses it reads it from our log, where every SLOW frame has it.
static void bsRelayFlightId(const LoRaDataSI& lora, bool its_turn, TR_BLE_To_APP::TelemetryData& out)
{
    out.flight_id = its_turn ? lora.flight_id : 0;
}

// #2157 (C4): a relayed frame without a position says where the rocket last
// had one, and how long ago.
static void addLastFix(const bs_last_fix::LastFix& f, TR_BLE_To_APP::TelemetryData& out)
{
    out.last_fix_reported = bs_last_fix::sendWith(f, out.latitude, out.longitude, out.num_sats);
    if (!out.last_fix_reported) return;
    out.last_fix_lat   = f.lat_deg;
    out.last_fix_lon   = f.lon_deg;
    out.last_fix_age_s = bs_last_fix::ageSeconds(f, millis());
}

static void buildBLETelemetry(const LoRaDataSI& lora, float rssi, float snr,
                              double lat_deg, double lon_deg, double gnss_alt_m,
                              TR_BLE_To_APP::TelemetryData& out)
{
    memset(&out, 0, sizeof(out));

    // Power
    out.soc = lora.soc;
    out.battery_code = battery::codeOf(lora.soc);   // "btp"
    out.current = lora.current;
    out.voltage = lora.voltage;
    // #850: the camera / servo rail currents ride the SLOW frame and land in
    // this rocket's accumulator, so they are forwarded like any other relayed
    // field. Without this the CSV got them and the app did not — the keys
    // stayed at their NaN default, addFloat dropped them, and a base-station
    // link showed "no reading" forever on hardware that was measuring fine.
    //
    // A rocket with no monitors fitted (V7/V8, mini) sends 0 rather than NaN,
    // because the LoRa frame has no way to encode "absent". That is a known
    // wrinkle of the relay path: on a DIRECT link absent and zero stay
    // distinguishable, on a relayed one they do not.
    out.cam_current   = lora.cam_current;
    out.servo_current = lora.servo_current;
    // v6: the gnss-sdr-dev board's IMU aiding, from the SLOW frame (every 3 s;
    // 0 from a v5 rocket or one without the board: "gi" not sent).
    out.gnss_imu = lora.gnss_imu;
    // #1755: an AUTO mounting's pad confirmation, bits 2-3 of the same byte
    // (0 from a rocket without it, a manual code or off the pad: "mo" not sent).
    out.mount = lora.mount;
    // Why its navigation filter started without GNSS, bits 4-5 of the same byte
    // (0 from a rocket without it). Up to 3 s after the health word says that
    // it did: that rides the FAST frame.
    out.no_gnss_why = lora.no_gnss_why;
    // v7: the LoRa region the rocket transmits under (0 from a v6/v5 rocket:
    // "lrg" not sent).
    out.lora_region = lora.region;
    // v8 (#2210): the flight ID is not set here: bsRelayFlightId, at the two
    // places a frame goes to the phone, says which frames carry it.

    // GPS (pre-computed lat/lon)
    out.latitude = lat_deg;
    out.longitude = lon_deg;
    out.gdop = lora.pdop;
    out.num_sats = (int)lora.num_sats;
    // #552: the relayed rocket's horizontal accuracy. hacc_u8 has been on the
    // LoRa fast frame all along next to num_sats; it just stopped here.
    {
        const float ha = lora.horizontal_accuracy;
        out.gnss_h_acc_m = (!(ha >= 0.0f)) ? 255u
                         : (ha > 254.0f)   ? 254u
                                           : (uint8_t)(ha + 0.5f);
    }

    // Sensor health scorecard bitfield (#303) — relayed straight from the
    // FC/OC LoRa downlink; iOS unpacks the 2-bit-per-sensor states.
    out.sensor_health = lora.sensor_health;

    // State
    out.state = rocketStateToString(lora.rocket_state);

    // Camera recording (from LoRa downlink flags)
    out.camera_recording = lora.camera_recording;
    // Rocket logging state (actual, from LoRa downlink).  #390: read the
    // packet's own flag, not the last_known_* global — the global tracks
    // whichever rocket spoke last, which is wrong for a re-push of a
    // different (focused) rocket's cached frame.
    out.logging_active = lora.logging_active;
    // #835 item 9: without this the memset() above left sim_active=false on
    // EVERY relayed frame — an affirmative "real flight", not an absence.  A
    // pad sim watched through the base station looked identical to a real one,
    // including in the CSV the flight-report tooling reads afterwards.
    out.sim_active     = lora.sim_active;
    // Surface the BS log basename as a heartbeat so the operator can
    // confirm logging is live before each flight (#107).  The rocket-side
    // filename isn't shipped over LoRa, so this slot is otherwise unused
    // when the iOS app is connected via the base station.
    if (logging_active)
    {
        // A copy: the writer task sets log_filename (#2000). out keeps the
        // pointer past this call, so the copy is static.
        static char active_copy[64];
        activeLogFilename(active_copy, sizeof(active_copy));
        const char* slash = strrchr(active_copy, '/');
        out.active_file = slash ? slash + 1 : active_copy;
    }
    else
    {
        out.active_file = "";
    }

    // Base station's own CSV logging state (shown as separate indicator)
    out.bs_logging_active = logging_active;
    // Seconds remaining until silence-timeout fires (#137 follow-up).  When
    // the log is open, iOS renders a countdown next to the Base Stn Log
    // badge so the operator can see the auto-close approaching during long
    // post-flight idles.  We sit-clamp at 0 rather than going negative
    // because the close runs out of band with this packet build.
    if (logging_active)
    {
        const uint32_t age_ms   = millis() - log_last_write_ms;
        const uint32_t remain_ms = (age_ms >= config::LOG_SILENCE_TIMEOUT_MS)
                                 ? 0
                                 : (config::LOG_SILENCE_TIMEOUT_MS - age_ms);
        out.bs_log_silence_remaining_s = (uint16_t)(remain_ms / 1000U);
    }
    else
    {
        out.bs_log_silence_remaining_s = 0xFFFF;  // sentinel — omit from JSON
    }

    // Data rates -- not applicable for base station
    out.rx_kbs = NAN;
    out.wr_kbs = NAN;
    out.frames_rx = 0;
    out.frames_drop = 0;

    // Performance
    out.max_alt_m = lora.max_alt;
    out.max_speed_mps = lora.max_speed;

    // Altitude
    out.pressure_alt = lora.pressure_alt;
    out.altitude_rate = lora.altitude_rate;
    out.gnss_alt = isnan(gnss_alt_m) ? NAN : (float)gnss_alt_m;

    // #191: EKF ENU velocity + burnout (ascent landing prediction)
    out.vel_e = lora.vel_e;
    out.vel_n = lora.vel_n;
    out.vel_u = lora.vel_u;
    out.burnout_flag = lora.burnout_detected;

    // #390: board→rocket orientation from flags2 (0 = not reported)
    out.imu_orient_code = lora.imu_orient_code;
    out.imu_orient_mode = lora.imu_orient_mode;

    // IMU -- low-g only (high-g not in LoRa packet)
    out.low_g_x = lora.acc_x;
    out.low_g_y = lora.acc_y;
    out.low_g_z = lora.acc_z;
    out.high_g_x = NAN;
    out.high_g_y = NAN;
    out.high_g_z = NAN;
    out.gyro_x = lora.gyro_x;
    out.gyro_y = lora.gyro_y;
    out.gyro_z = lora.gyro_z;

    // Attitude
    out.roll  = lora.roll;
    out.pitch = lora.pitch;
    out.yaw   = lora.yaw;
    out.q0    = lora.q0;
    out.q1    = lora.q1;
    out.q2    = lora.q2;
    out.q3    = lora.q3;

    // LoRa signal quality
    out.rssi = rssi;
    out.snr = snr;

    // #150: hop-state + nid-drop surface (rides the droppable tier-3 tail
    // of the telemetry JSON; both keys are omitted entirely in fixed mode
    // with a healthy nid).
    out.hop_active      = hop_active_;
    out.hop_channel_idx = hop_idx_;
    // Only surface nid drops while they're recent — see the counter's
    // declaration for why (lifetime count kept for logs/stats).
    out.netid_drops     = (lora_netid_mismatch_drops > 0 &&
                           (millis() - lora_netid_last_drop_ms) < NETID_DROP_REPORT_WINDOW_MS)
                          ? lora_netid_mismatch_drops : 0;
    out.netid_heard     = lora_netid_last_heard;
    // A noise scan (the boot scan or a requested one) makes the base station
    // deaf until it ends: the apps say so, with the seconds left ("bscn").
    out.bs_scan_s       = scan_passes_remaining_
                          ? bs_boot_scan::secondsLeft(scan_started_ms_, millis(), scan_expected_ms_)
                          : 0;
    // #570: same recency treatment for size-mismatch drops ("szd") — the
    // mixed-flash trap the netid surface doesn't catch.
    out.size_drops      = (lora_size_mismatch_drops > 0 &&
                           (millis() - lora_size_last_drop_ms) < NETID_DROP_REPORT_WINDOW_MS)
                          ? lora_size_mismatch_drops : 0;

    // Base station battery (local measurement)
    out.bs_soc = bs_soc;
    out.bs_voltage = bs_voltage;
    out.bs_current = bs_current;
    // #714: the flight pack on the charger jack (NaN = omitted).
    out.bs_pack_voltage = bs_pack_voltage;
    out.bs_pack_cell1   = bs_pack_cell1;
    out.bs_pack_cell2   = bs_pack_cell2;

    // Flight event flags (from LoRa packet)
    out.launch_flag       = lora.launch_flag;
    out.vel_u_apogee_flag = lora.vel_u_apogee_flag;
    out.alt_apogee_flag   = lora.alt_apogee_flag;
    out.alt_landed_flag   = lora.alt_landed_flag;

    // Source rocket identity (for app-side multi-rocket demux)
    out.source_rocket_id  = lora.rocket_id;
    out.source_unit_name  = nullptr;  // Caller sets from tracker if available
}

static uint32_t last_telem_print_ms = 0;
static uint8_t  last_printed_state  = 0xFF;

static void printTelemetry(const LoRaDataSI& data, float rssi, float snr,
                           double lat_deg, double lon_deg, double alt_m)
{
    const uint32_t now = millis();
    const bool state_changed = (data.rocket_state != last_printed_state);
    const bool timer_elapsed = (now - last_telem_print_ms >= 5000);

    if (!state_changed && !timer_elapsed) return;

    last_telem_print_ms = now;
    last_printed_state  = data.rocket_state;

    // next_channel_idx is logged so we can verify the framing byte is
    // crossing the wire correctly before phase 2 starts using it.  0xFF
    // ("--") is the phase-1 sentinel meaning "no hop"; anything else is
    // already a hop intent.
    char hop_str[8];
    if (data.next_channel_idx == LORA_NEXT_CH_NO_HOP)
        snprintf(hop_str, sizeof(hop_str), "--");
    else
        snprintf(hop_str, sizeof(hop_str), "%u", (unsigned)data.next_channel_idx);

    // A LiFePO4 pack sends no percentage (BatteryType.h).
    char charge_str[12];
    if (battery::codeOf(data.soc) != battery::CODE_NONE)
        snprintf(charge_str, sizeof(charge_str), "LiFePO4");
    else
        snprintf(charge_str, sizeof(charge_str), "%.0f%%", (double)data.soc);

    // #504: spd= used to be fed data.max_speed, so a landed rocket read 99 m/s —
    // alarming to watch, and flatly contradicted by the CSV (speed=1.0,
    // max_speed=99.0). Print the live speed under spd=, and keep the peak under
    // its own max= label, which is what you actually want side by side on the bench.
    ESP_LOGI(TAG, "[RX] %s | alt=%.0fm spd=%.1fm/s max=%.1fm/s | %.0fdBm SNR=%.1f | sats=%u | %.2fV %s | nextCh=%s",
             rocketStateToString(data.rocket_state),
             (double)data.pressure_alt,
             (double)data.speed,
             (double)data.max_speed,
             (double)rssi,
             (double)snr,
             (unsigned)data.num_sats,
             (double)data.voltage,
             charge_str,
             hop_str);
}

static void printStats()
{
    if (!config::DEBUG)
    {
        return;
    }

    const uint32_t now = millis();
    if ((now - last_stats_ms) < config::STATS_PERIOD_MS)
    {
        return;
    }
    const uint32_t dt = now - last_stats_ms;
    last_stats_ms = now;

    TR_LoRa_Comms::Stats ls = {};
    lora_comms.getStats(ls);

    const uint32_t rx_delta = ls.rx_count - last_rx_count;
    const float rx_hz = (dt > 0) ? ((float)rx_delta * 1000.0f / (float)dt) : 0.0f;
    last_rx_count = ls.rx_count;

    // "Last pkt N ms ago" was misleading when N == 0 (looked like "just
    // received" but actually meant "never received").  Print "never" in
    // that case so a fresh-BS-no-rocket scenario is unambiguous in logs.
    char last_pkt_str[24];
    if (last_packet_ms > 0)
    {
        snprintf(last_pkt_str, sizeof(last_pkt_str), "%lu ms ago",
                 (unsigned long)(now - last_packet_ms));
    }
    else
    {
        snprintf(last_pkt_str, sizeof(last_pkt_str), "never");
    }

    // #520: dup-rx = stale DIO1 latches caught before they could re-read the
    // radio buffer and emit a byte-identical duplicate packet. Nonzero is
    // EXPECTED and healthy — it means the race still occurs and is being caught.
    ESP_LOGI(TAG, "[STATS] RX: %lu pkts (%.1f Hz) | CRC fail: %lu | len drop: %lu | dup-rx caught: %lu | low-SNR drop: %lu | netid drop: %lu | log wr-fail: %lu | ISR: %lu | rx_mode: %d | TX wdog: %lu | Last RSSI: %.0f dBm SNR: %.1f dB | Last pkt %s",
             (unsigned long)ls.rx_count,
             (double)rx_hz,
             (unsigned long)ls.rx_crc_fail,
             (unsigned long)ls.rx_len_drop,
             (unsigned long)ls.rx_spurious,
             (unsigned long)lora_low_snr_drops,
             (unsigned long)lora_netid_mismatch_drops,
             (unsigned long)log_write_fail_count.load(),
             (unsigned long)ls.isr_count,
             (int)ls.rx_mode,
             (unsigned long)ls.tx_watchdog_fires,
             (double)ls.last_rssi,
             (double)ls.last_snr,
             last_pkt_str);

    // The log writer task (#2000): bytes waiting, records the buffer had no
    // room for, writes started outside the radio's safe window, and the longest
    // single file call since the last line (a SPIFFS garbage collection shows
    // here as hundreds of ms).
    if (log_mb != nullptr)
    {
        ESP_LOGI(TAG, "[STATS] LOG: waiting %u B | dropped %lu | forced %lu | longest call %lu ms",
                 (unsigned)(bs_log_writer::kRingBytes - xMessageBufferSpacesAvailable(log_mb)),
                 (unsigned long)log_ring_drops.load(),
                 (unsigned long)log_forced_writes.load(),
                 (unsigned long)log_max_call_ms.exchange(0));
    }

    // A board that came up without a working radio — a failed on-board init,
    // or no daughterboard answering on V3 — otherwise prints the same zeros as
    // a healthy radio with no rocket in range.
    if (!ls.enabled)
    {
        ESP_LOGW(TAG, "[STATS] RADIO DOWN — no working LoRa radio; nothing can be received or sent");
    }

    // Uplink airtime (#506).  The radio is half-duplex, so uplink time-on-air is
    // time we are deaf — and it used to be silently charged to the downlink loss
    // counters above, making a self-inflicted hole look like an RF problem. txwin
    // = retries held back to land in the gap between telemetry packets; forced =
    // the liveness backstop transmitting over the downlink anyway (want ~0).
    ESP_LOGI(TAG, "[UPLINK] TX: %lu sent, %lu ms airtime | txwin: %lu deferred, %lu forced, %lu held for RX | gap: %lu sent, %lu fell back | rocket cadence: %u ms%s",
             (unsigned long)uplink_tx_count,
             (unsigned long)uplink_tx_airtime_ms,
             (unsigned long)uplink_defer_count,
             (unsigned long)uplink_defer_override,
             (unsigned long)uplink_rx_holds,
             (unsigned long)uplink_gap_tx_count,
             (unsigned long)uplink_gap_fallbacks,
             (unsigned)rx_cadence.periodMs(),
             rx_cadence.valid() ? "" : " (est, not yet learned)");

    // Three-rocket support: per rocket, its slot (- = none), last measured
    // error from its target (ms, + = late; ? = not measured), adjusts sent,
    // L = locked / A = adjust in the queue, and D = duplicate rid.
    {
        char line[256];
        int n = snprintf(line, sizeof(line), "[STATS] SLOTS: %s base=%c",
                         tx_slots.enabled ? "on" : "off", tx_slots.have_base ? 'Y' : 'N');
        for (int i = 0; i < MAX_TRACKED_ROCKETS && n > 0 && (size_t)n < sizeof(line); i++)
        {
            const TrackedRocket& tr = tracked_rockets[i];
            if (!tr.active) continue;
            const auto& ts = tr.txslot;
            char slot_s[4], err_s[8];
            if (ts.slot >= 0) snprintf(slot_s, sizeof(slot_s), "%d", (int)ts.slot);
            else              snprintf(slot_s, sizeof(slot_s), "-");
            if (ts.have_err)  snprintf(err_s, sizeof(err_s), "%+d", (int)ts.last_err_ms);
            else              snprintf(err_s, sizeof(err_s), "?");
            n += snprintf(line + n, sizeof(line) - (size_t)n,
                          " | rid=%u slot=%s err=%s adj=%u%s%s%s",
                          (unsigned)tr.rocket_id, slot_s, err_s, (unsigned)ts.adjusts_sent,
                          ts.locked ? " L" : "", ts.awaiting_uplink ? " A" : "",
                          tr.dup.flagged ? " D" : "");
        }
        ESP_LOGI(TAG, "%s", line);
    }

    // Base-station battery.  The (est) marker says the SoC came from the voltage
    // curve rather than the gauge's coulomb count (#501) — without it, a plausible
    // number gives no hint that the gauge underneath it is untrustworthy.
    if (fuel_gauge_present)
    {
        ESP_LOGI(TAG, "[BATT] %.2f V | %.0f%% SoC (%s) | %.0f mA | %.1f C",
                 (double)bs_voltage, (double)bs_soc,
                 bs_soc_estimated ? "est from voltage" : "gauge",
                 (double)bs_current, (double)bs_temperature);
    }
    else if (config::HAS_CELL_INA230)
    {
        // Tinker-Base V2: + is charging, - is the base station running on the cell.
        ESP_LOGI(TAG, "[BATT] %.3f V | %.0f%% SoC (est from voltage) | %+.0f mA | from %s",
                 (double)bs_voltage, (double)bs_soc, (double)bs_current,
                 bs_current_from_ina ? "INA230"
                                     : (config::BATT_VSENSE_GPIO >= 0 ? "Volt_Read divider" : "nothing (no INA230 reading)"));
    }

    // Hop diagnostics (#105).  hop_active=Y/N is the live link state; the
    // session counters reflect the *current* session and reset on each
    // hop_inactive / hop_silence event, so a "0 / 0" reading mid-flight
    // means we just lost lock.  lifetime totals let the operator spot a
    // run with abnormally many silence events at a glance.  drift_repush
    // counts auto re-pushes of cmd 15 in response to BS/OC mask divergence.
    // lifetime: loss = frames missed in gaps under 10 s, of pkts + loss heard
    // and missed; outage = frames missed in longer gaps; restarts = seq jumps
    // a rocket cannot count in the time; low_snr = frames the SNR floor
    // dropped, which show in the loss too (#2008).
    ESP_LOGI(TAG, "[STATS] HOP: active=%c idx=%u session(pkts=%lu loss=%lu) lifetime(silence=%lu loss=%lu pkts=%lu outage=%lu restarts=%lu low_snr=%lu drift_repush=%lu) retunes=%lu ledger_held=%lu rx_holds=%lu (ran out %lu)",
             hop_active_ ? 'Y' : 'N',
             (unsigned)hop_idx_,
             (unsigned long)hop_session_total_pkts,
             (unsigned long)hop_session_observed_loss,
             (unsigned long)hop_silence_events_count,
             (unsigned long)lora_total_observed_loss,
             (unsigned long)lora_total_telem_pkts,
             (unsigned long)lora_total_outage_frames,
             (unsigned long)lora_seq_restarts,
             (unsigned long)lora_low_snr_drops,
             (unsigned long)chset_drift_repush_count,
             (unsigned long)hop_retunes_,
             (unsigned long)hop_ledger_refusals_,
             (unsigned long)hop_rx_holds_,
             (unsigned long)hop_rx_hold_expired_);
}

// ==========================================================================
// SECTION: Config readback to the app
// ==========================================================================

static void sendCurrentConfig()
{
    char buf[512];   // + the LoRa region keys
    int n = snprintf(buf, sizeof(buf),
             "{\"type\":\"config\""
             ",\"sb1\":%d,\"shz\":%d,\"smn\":%d,\"smx\":%d"
             ",\"kp\":%.4f,\"ki\":%.4f,\"kd\":%.4f"
             ",\"pmn\":%.1f,\"pmx\":%.1f"
             ",\"sen\":%s"
             ",\"lf\":%.3f,\"lsf\":%u,\"lbw\":%.0f,\"lcr\":%u,\"lpw\":%d"
             ",\"lhp\":%d,\"lhpa\":%s"
             ",\"lhd\":%s,\"lhdw\":%u,\"lts\":%s",
             (int)cfg_servo_bias1, (int)cfg_servo_hz,
             (int)cfg_servo_min, (int)cfg_servo_max,
             (double)cfg_pid_kp, (double)cfg_pid_ki, (double)cfg_pid_kd,
             (double)cfg_pid_min, (double)cfg_pid_max,
             cfg_servo_enabled ? "true" : "false",
             (double)lora_freq_mhz, (unsigned)lora_sf,
             (double)lora_bw_khz, (unsigned)lora_cr, (int)lora_tx_power,
             // The hopping power (cmd 18) and whether it is the region's
             // maximum (true) or the user's pick; lpw stays the Fixed Channel
             // power, which cmd 10 sets.
             (int)bsHopTxDbmNow(), bs_hop_tx_picked ? "false" : "true",
             // The link mode in force, not the stored pick: hopping is the
             // default (2026-12-10) and also stored in regions that cannot
             // hop, where the link stays on one channel and reads Fixed.
             hopFollowEnabled() ? "false" : "true",
             // #150: airtime-derived hop dwell; 0 = hopping unavailable at
             // this preset (the app greys the picker option).
             (unsigned)currentHopDwell(),
             // Three-rocket support: the base station runs transmit slots.
             tx_slots.enabled ? "true" : "false");
    // LoRa region (lora-region-ble-protocol: lrg/lrs/lro/lrl/lra/lrd/lru/lrr/lrk).
    if (n > 0 && (size_t)n < sizeof(buf))
    {
        LoraRegionSource rsrc = LoraRegionSource::None;
        (void)loraRegionEffective(bs_region, &rsrc);
        const LoraRegionProfile* rp = loraActiveRegion();
        int m = snprintf(buf + n, sizeof(buf) - (size_t)n,
                         ",\"lrg\":%u,\"lrs\":%u,\"lro\":%u,\"lrr\":%u",
                         (unsigned)g_lora_active_region, (unsigned)rsrc,
                         (unsigned)bs_region.override_, (unsigned)bs_region_heard);
        if (m > 0) n += m;
        if (rp != nullptr && n > 0 && (size_t)n < sizeof(buf))
        {
            // The limit and the power of the link mode in force: hopping, the
            // hopping power (lhp); Fixed Channel, lora_tx_power (lpw).
            const bool hopping = hopFollowEnabled();
            m = snprintf(buf + n, sizeof(buf) - (size_t)n,
                         ",\"lrl\":%d,\"lra\":%s,\"lrd\":%u",
                         (int)loraRegionLimitDbm(rp, hopping),
                         loraRegionTxAboveLimit(rp, hopping,
                                                hopping ? bsHopTxDbmNow() : lora_tx_power)
                             ? "true" : "false",
                         (unsigned)rp->duty_permille);
            if (m > 0) n += m;
            // IREC: the saved channel this base station starts on (absent: none).
            if (loraKeptInForce(bs_kept) && n > 0 && (size_t)n < sizeof(buf))
            {
                m = snprintf(buf + n, sizeof(buf) - (size_t)n, ",\"lrk\":%.3f", (double)bs_kept.mhz);
                if (m > 0) n += m;
            }
            if (rp->duty_permille > 0 && n > 0 && (size_t)n < sizeof(buf))
            {
                m = snprintf(buf + n, sizeof(buf) - (size_t)n, ",\"lru\":%lu",
                             (unsigned long)loraAirtimeUsedMs(bs_airtime, millis()));
                if (m > 0) n += m;
            }
            // #2030: the region needs listen before talk, which this radio
            // path cannot do, so the base station sends nothing (absent: it
            // sends).
            if (bs_region_lbt_missing && n > 0 && (size_t)n < sizeof(buf))
            {
                m = snprintf(buf + n, sizeof(buf) - (size_t)n, ",\"lrh\":1");
                if (m > 0) n += m;
            }
        }
        if (n > 0 && (size_t)n < sizeof(buf))
        {
            m = snprintf(buf + n, sizeof(buf) - (size_t)n, "}");
            if (m > 0) n += m;
        }
    }
    if (n < 0 || (size_t)n >= sizeof(buf)) {
        ESP_LOGW(TAG, "[CFG] Config JSON truncated! (%d bytes, buf=%u)", n, (unsigned)sizeof(buf));
    }
    String j(buf);
    ble_app.sendConfigJSON(j);
    ESP_LOGI(TAG, "[CFG] Sent config readback to app");

    // #570: the fixed delay(50) that used to sit here was legacy pre-#524
    // pacing. It parked the single bs_loop task for 50 ms per config command
    // (no RX decode, no uplink retries, no heartbeat, no CSV flush) — a
    // connect-time burst chained several of those. notify_data now applies
    // MTU-aware backpressure itself, so back-to-back sends are safe.

    // Message 2: device identity ("config_identity" type)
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
             ",\"dt\":\"%s\""
             ",\"fw\":\"%s\"}",
             unit_id_hex, un_esc,
             (unsigned)network_id,
             config::DEVICE_TYPE,
             fw_ver);
    String id_json(id_buf);
    ble_app.sendConfigJSON(id_json);
    ESP_LOGI(TAG, "[CFG] Sent identity readback (%u bytes)", (unsigned)id_json.length());
}

// #285: cacheServoConfig() / cachePIDConfig() were removed along with the
// servo/PID config-relay handlers that were their only callers.  The cfg_servo_*
// / cfg_pid_* globals remain as a read-only readback (loaded from NVS at boot,
// surfaced via sendCurrentConfig) but are no longer written from a relay path,
// consistent with the base station never configuring the rocket.

// ==========================================================================
// SECTION: LoRa uplink to the rocket
// ==========================================================================

// Another command is at the head of the queue now: its own defer clock (#506)
// and gap budget.
static void startUplinkHead()
{
    uplink_defer_start_ms = 0;
    uplink_gap_budget.reset();
}

/// Build an uplink packet with routing header.
/// target_rid: destination rocket_id (0xFF = broadcast to all rockets in network)
/// retries: number of TX attempts.  Defaults to config::UPLINK_RETRIES (8) for
///   reliability on important commands; heartbeat-style traffic can pass a
///   smaller value to keep airtime low.
/// age_ms: how long the command had already waited on this board. The pyro
///   tests, the servo test and a simulation need it: their limits count from
///   arrival.
static bool buildUplinkPacket(uint8_t cmd, const uint8_t* payload, size_t payload_len,
                              uint8_t target_rid = 0xFF,
                              uint8_t retries = config::UPLINK_RETRIES,
                              uint32_t age_ms = 0)
{
    // Not a servo test or a simulation that sat in the Bluetooth ring while this
    // loop was busy.
    if (bs_start_relay::refuseOnArrival(sim_gate, cmd, target_rid, age_ms))
    {
        ESP_LOGW(TAG, "[UPLINK] cmd=%u -> rid=%u REFUSED: it waited %lu ms for this loop, limit %lu",
                 (unsigned)cmd, (unsigned)target_rid, (unsigned long)age_ms,
                 (unsigned long)bs_start_relay::kMaxRingMs);
        return false;
    }

    // An idle queue transmits immediately; a busy one keeps pacing off the last
    // TX so a queued command can't fire back-to-back with the one ahead of it.
    const bool was_idle = uplink_q.empty();

    // Newer servo angles, or a newer simulation, take out the older ones that
    // still wait, and a stop what it stops. Not for a command the queue rejects
    // as oversized.
    if (payload_len <= bs_uplink_queue::kMaxPayload &&
        bs_start_relay::takeOut(uplink_q, sim_gate, cmd, target_rid))
    {
        startUplinkHead();
    }
    if (bs_start_relay::renewStop(uplink_q, cmd, target_rid, retries))
    {
        ESP_LOGI(TAG, "[UPLINK] cmd=%u -> rid=%u still waits: it starts over",
                 (unsigned)cmd, (unsigned)target_rid);
        return true;
    }

    const auto res = uplink_q.push(config::UPLINK_SYNC_BYTE,   // 0xCA
                                   network_id, target_rid,
                                   LORA_NEXT_CH_NO_HOP,        // phase 1: hop logic deferred
                                   cmd, payload, payload_len, retries, millis() - age_ms,
                                   ble_app.radioMark());       // #2157: every command, whoever asked
    sim_gate.offered(cmd, target_rid, res == bs_uplink_queue::PushResult::Queued);

    switch (res)
    {
        case bs_uplink_queue::PushResult::RejectedOversized:
            // #286: reject (do NOT truncate) an oversized payload.  Truncating
            // would send a malformed command with a wrong-but-consistent length
            // and no error surfaced.  The queue checks this before anything else,
            // so a rejected command leaves the pending ones untouched.
            ESP_LOGE(TAG, "[UPLINK] cmd=%u payload %u B exceeds max %u — REJECTED, not queued",
                     cmd, (unsigned)payload_len, (unsigned)bs_uplink_queue::kMaxPayload);
            return false;

        case bs_uplink_queue::PushResult::RejectedFull:
            // #502: the queue is the fix for silent clobbering, so a genuinely
            // full queue must be loud rather than quietly dropping the oldest.
            ESP_LOGE(TAG, "[UPLINK] queue full (%u) — cmd=%u DROPPED, not queued",
                     (unsigned)bs_uplink_queue::kDepth, cmd);
            return false;

        case bs_uplink_queue::PushResult::Queued:
            break;
    }

    if (was_idle)
    {
        uplink_last_tx_ms = 0;
        uplink_gap_budget.reset();   // a new head command: a fresh gap budget
    }
    // A pyro test means now: it does not wait for the log command's repeats,
    // nor for a heartbeat's.
    else if (bs_pyro_relay::place(uplink_q))
    {
        startUplinkHead();
    }

    ESP_LOGI(TAG, "[UPLINK] Queued cmd=%u -> rid=%u payload=%u bytes, %u retries (queue=%u)",
             cmd, target_rid, (unsigned)payload_len, (unsigned)retries,
             (unsigned)uplink_q.size());
    return true;
}

// Retire the head command (retries spent, or dropped): the next one starts
// with its own defer clock and gap budget, and the slot controller learns that
// an adjust's retries are over.
static void popUplinkHead()
{
    const bs_uplink_queue::Entry* tx = uplink_q.head();
    if (tx == nullptr) return;
    if (tx->cmd() == LORA_CMD_TX_SLOT_ADJUST) txSlotAdjustDone(tx->buf[2]);
    sim_gate.leaves(*tx);
    uplink_q.pop();
    startUplinkHead();
}

// A pyro test still waiting for its turn on the air, or for the rest of its
// turns, after PyroTestAgePolicy::kRelayMaxAgeMs goes: a scan, the commands
// ahead of it or the region's hourly airtime held it, and its moment is over.
// The app hears of it, unless one of its transmissions went out: the rocket may
// have acted on that one. Runs before every transmission, on every pass.
static void dropOldPyroTests()
{
    const uint32_t now = millis();
    for (size_t i; (i = bs_pyro_relay::firstTooOld(uplink_q, now)) < uplink_q.size();)
    {
        const bs_uplink_queue::Entry& e = uplink_q.at(i);
        const uint8_t cmd  = e.cmd();
        const uint8_t ch   = e.firstPayloadByte();
        const uint8_t sent = e.sent;
        ESP_LOGW(TAG, "[UPLINK] pyro test cmd=%u CH%u dropped: %lu ms old (limit %lu), %u of its "
                      "transmissions went out",
                 (unsigned)cmd, (unsigned)ch, (unsigned long)(now - e.arrived_ms),
                 (unsigned long)PyroTestAgePolicy::kRelayMaxAgeMs, (unsigned)sent);
        if (i == 0) popUplinkHead();
        else        uplink_q.removeAt(i);
        if (sent == 0) ble_app.sendPyroTestRefusal(cmd, ch, PyroTestAgePolicy::kRefusalTooOld);
    }
}

// The same for a servo test or a simulation that waited too long, and for a
// simulation whose config was not sent (bs_start_relay.h). The app does not hear
// of it.
static void dropLateStarts()
{
    const uint32_t now = millis();
    for (size_t i; (i = bs_start_relay::firstToDrop(uplink_q, sim_gate, now, uplink_moved_ms)) < uplink_q.size();)
    {
        const bs_uplink_queue::Entry& e = uplink_q.at(i);
        ESP_LOGW(TAG, "[UPLINK] cmd=%u -> rid=%u dropped: %s (it is %lu ms old, the queue last moved "
                      "%lu ms ago, %u of its transmissions went out)",
                 (unsigned)e.cmd(), (unsigned)e.buf[2],
                 bs_start_relay::tooLate(e, now, uplink_moved_ms) ? "it waited too long"
                                                                  : "its simulation config was not sent",
                 (unsigned long)(now - e.arrived_ms), (unsigned long)(now - uplink_moved_ms),
                 (unsigned)e.sent);
        if (i == 0) popUplinkHead();
        else        { sim_gate.leaves(e); uplink_q.removeAt(i); }
    }
}

// And for what this rocket refuses in flight, at a setting where it hears no
// command before it has landed (bs_start_relay.h). The app does not hear of it.
static void dropRefusedInFlight(uint8_t rid)
{
    for (size_t i; (i = bs_start_relay::firstToDropInFlight(uplink_q, rid)) < uplink_q.size();)
    {
        const bs_uplink_queue::Entry& e = uplink_q.at(i);
        ESP_LOGW(TAG, "[UPLINK] cmd=%u -> rid=%u dropped: the rocket is in flight and takes "
                      "no commands at SF%u BW%.0f",
                 (unsigned)e.cmd(), (unsigned)e.buf[2], (unsigned)lora_sf, (double)lora_bw_khz);
        if (i == 0) popUplinkHead();
        else        { sim_gate.leaves(e); uplink_q.removeAt(i); }
    }
}

// Channel + modulation as one comparable key: a rocket heard under another key
// is not on the air the radio is listening to now. kHz in the low 20 bits,
// SF in the next 4, BW in 15.625 kHz units above that.
static uint32_t chanKey(float freq_mhz, uint8_t sf, float bw_khz)
{
    const uint32_t khz = (uint32_t)lroundf(freq_mhz * 1000.0f) & 0xFFFFFu;
    const uint32_t bwc = (uint32_t)lroundf(bw_khz / 15.625f) & 0xFFu;
    return khz | ((uint32_t)(sf & 0x0F) << 20) | (bwc << 24);
}
// What the radio is tuned to right now (follows hops, scans, rendezvous).
static uint32_t radioChanKey()
{
    return chanKey(lora_comms.currentFrequencyMHz(), lora_comms.currentSpreadingFactor(),
                   lora_bw_khz);
}
// The operating channel this base station and its rockets are meant to be on.
static uint32_t operatingChanKey()
{
    return chanKey(lora_freq_mhz, lora_sf, lora_bw_khz);
}

// Several-rocket hopping: where the head command goes.  A rocket that hops
// waits for uplinks on the channel of its next frame (it retunes right after
// each frame), so a command for it goes there, at most once per channel visit
// and within this BS's airtime on that channel (bs_hop_follow::TxLedger).  In a
// listening turn (LoraHopSchedule.h) the rocket's frame is missing from the
// visit, and more than one may go (bs_hop_follow::repeatInVisit).  A
// broadcast takes turns over the followed rockets, a retry each.  Anything
// else (no rocket hopping, a rocket on lora_freq_mhz or not placed yet) goes
// on lora_freq_mhz as before.
struct HopTxPlan
{
    bool     hold = false;   // wait: this visit or this channel's airtime is used up
    bool     hop  = false;   // transmit on ch
    bool     no_turns = false;   // it needs listening turns to be reached, and takes none now
    uint8_t  ch   = bs_hop_follow::kHome;
    int      idx  = -1;      // tracker index of the rocket it goes to
    uint32_t next_start_ms = 0;
};

// The uplink gap gate's view of the second phase a rocket's hop follow keeps
// (bs_hop_follow::Follow::alt_*): ph's frames, moved alt_off_ms from the
// follow's anchor. False when there is none.
static bool hopAltPhase(int i, const bs_uplink_txwin::RocketPhase& ph,
                        bs_uplink_txwin::RocketPhase& alt)
{
    const bs_hop_follow::Follow& f = tracked_rockets[i].hop;
    if (!ph.valid || !f.alt_valid || !f.timed || f.mode == bs_hop_follow::Mode::Unknown)
        return false;
    alt = ph;
    alt.start_ms = f.anchor_ms + (uint32_t)(int32_t)f.alt_off_ms;
    return true;
}

static HopTxPlan hopUplinkPlan(const bs_uplink_queue::Entry& e, uint32_t now_ms, uint32_t air_ms,
                               uint32_t fast_air_ms)
{
    HopTxPlan plan;
    if (!hopFollowEnabled() || !hopRadioOurs()) return plan;
    const uint8_t target = e.buf[2];
    int i = -1;
    if (target == 0xFF)
    {
        bs_hop_follow::Follow fs[MAX_TRACKED_ROCKETS];
        bool use[MAX_TRACKED_ROCKETS];
        for (int k = 0; k < MAX_TRACKED_ROCKETS; k++)
        {
            fs[k]  = tracked_rockets[k].hop;
            use[k] = hopFollowUse(k);
        }
        i = bs_hop_follow::broadcastTurn(fs, use, MAX_TRACKED_ROCKETS, e.retries_left);
    }
    else
    {
        i = slotOfRid(target);
    }
    if (i < 0) return plan;
    plan.idx = i;
    const bs_hop_follow::Follow& f = tracked_rockets[i].hop;
    const LoRaDataSI& last = tracked_rockets[i].last_data;
    plan.no_turns = f.mode == bs_hop_follow::Mode::Hopping &&
                    loraHopNeedsListenTurns(lora_sf, lora_bw_khz, lora_cr) &&
                    !(last.listen_turns && loraHopListensInState(last.rocket_state));
    if (bs_hop_follow::inStartFrames(f, now_ms, fast_air_ms))
    {
        plan.hold = true;   // its start frames: it listens on lora_freq_mhz, and they time it
        return plan;
    }
    const LoraHopOrder& order = hopOrderBs();
    uint8_t  ch = bs_hop_follow::kHome;
    uint32_t next_start = 0;
    if (!bs_hop_follow::listenChannel(f, order, now_ms, ch, next_start) ||
        ch == bs_hop_follow::kHome)
    {
        // On lora_freq_mhz, or not placed: lora_freq_mhz. But not in a listening
        // turn, which is on a hop channel this BS's order does not give (the
        // masks drifted): the next one may do.
        plan.hold = bs_hop_follow::listenTurnNow(f, now_ms);
        return plan;
    }
    if (plan.no_turns)
    {
        plan.hold = true;   // no room beside its frames (ledgerBudgetMs would say the same)
        return plan;
    }
    if (bs_hop_follow::listenBusy(f, now_ms, fast_air_ms))
    {
        plan.hold = true;   // between its two possible phases: wait for the gap after
        return plan;
    }
    const uint32_t visits = loraHopVisitsPerWindow(order.n_active, 1, lora_bw_khz);
    const bool listen_turn = bs_hop_follow::listenTurnNow(f, now_ms);
    if (!bs_hop_follow::visitFree(f, next_start) &&
        !bs_hop_follow::repeatInVisit(listen_turn, visits))
    {
        plan.hold = true;
        return plan;
    }
    // Room for the frames of the rockets followed now, not always for three.
    uint32_t followed = 0;
    for (int k = 0; k < MAX_TRACKED_ROCKETS; k++)
    {
        if (hopFollowUse(k)) followed++;
    }
    // In a listening turn the frame of the one rocket followed is missing.
    const uint32_t window_ms = listen_turn
                                   ? bs_hop_follow::listenWindowMs(order.n_active, lora_bw_khz)
                                   : bs_hop_follow::ledgerWindowMs(order.n_active);
    const uint32_t budget_ms = listen_turn
                                   ? bs_hop_follow::listenBudgetMs(fast_air_ms, order.n_active, lora_bw_khz)
                                   : bs_hop_follow::ledgerBudgetMs(fast_air_ms, followed, visits);
    if (!hop_tx_ledger_.allows(ch, air_ms, now_ms, window_ms, budget_ms))
    {
        static uint32_t last_counted_start = 0;
        if (next_start != last_counted_start)
        {
            last_counted_start = next_start;
            hop_ledger_refusals_++;
        }
        plan.hold = true;
        return plan;
    }
    plan.hop = true;
    plan.ch  = ch;
    plan.next_start_ms = next_start;
    return plan;
}

// Put the radio where this uplink goes: the rocket's hop channel, or back on
// lora_freq_mhz when the scheduler left it on a hop channel. False: the radio
// cannot retune now (mid-TX); the caller tries again on a later pass.
static bool hopTxRetune(const HopTxPlan& plan)
{
    const bool on_hop = hopRadioOnHopChannel();
    uint8_t want = bs_hop_follow::kHome;
    if (plan.hop)
    {
        if (on_hop && bs_rx_ch_ == plan.ch) return true;
        want = plan.ch;
    }
    else if (!on_hop)
    {
        return true;   // already on lora_freq_mhz, or another mode owns the radio
    }
    const float f = (want == bs_hop_follow::kHome) ? lora_freq_mhz
                                                   : loraChannelMHz(lora_bw_khz, want);
    if (f <= 0.0f || !lora_comms.hopToFrequencyMHz(f)) return false;
    bs_rx_ch_ = want;
    if (want != bs_hop_follow::kHome) hop_idx_ = want;
    hop_retunes_++;
    return true;
}

static void serviceUplink()
{
    dropOldPyroTests();
    dropLateStarts();

    bs_uplink_queue::Entry* tx = uplink_q.head();
    if (tx == nullptr) return;  // nothing queued

    if (tx->retries_left == 0)
    {
        // #285: the uplink is blind fire-and-retry — the rocket sends no
        // command ACK, so completing all retries is NOT proof of delivery.
        // Log it honestly so the operator does not read retry completion as
        // success.  (Safety-relevant rocket state — pyro armed/fired,
        // camera, logging — is confirmed separately via the rocket's own
        // telemetry echo, not via this path.)
        ESP_LOGW(TAG, "[UPLINK] cmd=%u: blind retries exhausted — delivery "
                      "UNCONFIRMED (rocket sends no ACK)",
                 (unsigned)tx->cmd());
        // service() already auto-entered RX after the last TX.  Do NOT call
        // startReceive() here: it would reset rx_done_ and drop any downlink
        // packet that arrived between the TX completion and this point.
        popUplinkHead();  // next queued command (if any) starts on the following pass
        return;
    }

    lora_comms.pollDio1();  // Catch TX-done if ISR didn't fire (critical in drain loop)
    lora_comms.service();   // Complete any pending TX

    const uint32_t now = millis();
    if (uplink_last_tx_ms != 0 &&
        (now - uplink_last_tx_ms) < config::UPLINK_RETRY_INTERVAL_MS)
    {
        return;  // Wait between retries
    }

    // #379: gate the transmit on radio-ready AND not-scanning. A TX during a
    // frequency scan goes out on the scan's dwell channel (silently missing the
    // rocket, no ACK to catch it) and corrupts that pass's RSSI — so defer.
    // Returning here before send() preserves retries_left, so the command
    // fires once the scan completes instead of being lost. Mirrors
    // serviceHeartbeat's scan_passes_remaining_ gate.
    if (!bs_uplink_policy::mayTransmitUplink(/*uplink_pending=*/true, tx->retries_left,
                                             scan_passes_remaining_,
                                             lora_comms.canSend()))
    {
        uplink_gap_budget.pause();
        return;  // radio busy, or a scan owns the channel — retry next pass
    }

    // LoRa region: no region, no transmission (the command is dropped, so
    // the queue stays live and nothing waits forever); a sweep channel or the
    // hourly airtime limit: wait.
    {
        const uint32_t toa = bs_uplink_txwin::timeOnAirMs(tx->len, lora_sf, lora_bw_khz, lora_cr,
                                                          LORA_TELEM_PREAMBLE_SYMS);
        // #2033: a heartbeat keeps half the hour for commands and never
        // waits on the meter in front of one: it is dropped instead, and the
        // next one goes when the meter allows (serviceHeartbeat).
        const bool hb = tx->cmd() == LORA_CMD_HEARTBEAT;
        const BsRegionTx v = bsRegionTxVerdict(now, toa,
                                               hb ? loraHeartbeatReserveMs(bs_airtime.budget_ms) : 0u);
        if (v != BsRegionTx::Go)
        {
            if (hb && v == BsRegionTx::Wait)
            {
                popUplinkHead();
                return;
            }
            bsRegionLogHeld(hb ? "heartbeat" : "uplink", v);
            if (v == BsRegionTx::Drop) popUplinkHead();
            else uplink_gap_budget.pause();
            return;
        }
    }

    // From here on the command waits for nothing but the rockets' own frames,
    // unless the radio failed the last time (bs_start_relay.h).
    const uint32_t moved_before = uplink_moved_ms;
    if (!uplink_tx_failed) uplink_moved_ms = now;

    // #506: the radio is half-duplex, so this TX is a deaf window. At SF8/BW250 a
    // downlink packet is ~82 ms on air and the gaps between our retries are only
    // ~49 ms, so a blind burst loses essentially EVERY packet that arrives during
    // it (bench-measured: 3 of 3, and they were the run's ONLY losses). Fire into
    // the quiet stretch between the rocket's ~500 ms telemetry packets instead.
    // Transmitting right after the rocket's own TX is also when it is listening,
    // so this should help uplink delivery too.
    bs_uplink_txwin::Params win;
    win.period_ms     = rx_cadence.periodMs();
    // Three-rocket support: the base station transmits with the same 12-symbol
    // preamble as the rockets (LORA_PREAMBLE_LEN); the historical default of 8
    // under-counted every uplink by ~4 ms, which the gap gate cannot afford.
    win.tx_airtime_ms = bs_uplink_txwin::timeOnAirMs(tx->len, lora_sf, lora_bw_khz, lora_cr,
                                                     LORA_TELEM_PREAMBLE_SYMS);
    // #150: reserve = the REAL downlink airtime at the live modulation plus
    // margin.  The old flat 140 ms was sized for SF8's ~82 ms downlink and
    // under-reserved at higher SFs, sanctioning attempts that collided with
    // the head of the next downlink (see config.h UPLINK_RX_RESERVE_MARGIN_MS).
    win.rx_reserve_ms = loraTimeOnAirMs(SIZE_OF_LORA_BUDGET, lora_sf, lora_bw_khz,
                                        lora_cr, LORA_TELEM_PREAMBLE_SYMS)
                        + config::UPLINK_RX_RESERVE_MARGIN_MS;
    win.link_stale_ms = config::UPLINK_LINK_STALE_MS;
    win.max_defer_ms  = config::UPLINK_MAX_DEFER_MS;

    // No established telemetry cadence yet => nothing to protect; don't gate.
    const uint32_t rx_anchor = rx_cadence.valid() ? rx_cadence.lastMs() : 0;
    if (uplink_defer_start_ms == 0) uplink_defer_start_ms = now;
    const uint32_t deferred_for = now - uplink_defer_start_ms;

    bool focused_ok = bs_uplink_txwin::mayStartTx(now, rx_anchor, deferred_for, win);

    // Several-rocket hopping: which channel the command's rocket waits on.
    const uint32_t fast_air = loraTimeOnAirMs(SIZE_OF_LORA_FAST, lora_sf, lora_bw_khz, lora_cr,
                                              LORA_TELEM_PREAMBLE_SYMS);
    const HopTxPlan plan = hopUplinkPlan(*tx, now, win.tx_airtime_ms, fast_air);
    if (plan.hold)
    {
        uplink_gap_budget.pause();
        uplink_defer_count++;
        if (plan.no_turns)
        {
            // Not a gap it waits for but the landing: the queue stands still,
            // and what the rocket refuses in flight goes, also from behind the
            // command held here.
            uplink_moved_ms = moved_before;
            const TrackedRocket& held = tracked_rockets[plan.idx];
            if (held.last_data.rocket_state == INFLIGHT) dropRefusedInFlight(held.rocket_id);
        }
        return;
    }

    // Three-rocket support: with several rockets on the air the focused
    // rocket's quiet stretch is somebody else's frame. Predict every fresh
    // rocket's frames and go only in a hole between them; a command that
    // finds none within its budget finishes under the focused gate above.
    // In hop mode every rocket's frame is on the radio's air (it retunes to
    // each in its slot), and the TX costs a retune either side; for a command
    // to a hopping rocket the fallback is that rocket only: it must be
    // listening, between two of its frames.
    const bool gap_applicable = true;
    bool gap_ok = false;
    {
        const bool hop_mode = hopFollowEnabled();
        const uint32_t key = hop_mode ? operatingChanKey() : radioChanKey();
        // #2009: on the Base V3 the power change ahead of this TX (below) waits
        // for the UART modem's ack; on the SPI boards it is under 1 ms.
        const bool power_set = config::USE_UART_RADIO_MODEM && bsRadioOnSessionLink() &&
                               bsUplinkTxDbm(plan.hop) != lora_comms.requestedTxPowerDbm();
        const uint32_t air = win.tx_airtime_ms + (hop_mode ? 2u * bs_hop_follow::kRetuneMs : 0u) +
                             (power_set ? BS_MODEM_POWER_SET_MS : 0u);
        // Each rocket's phase, and the second one its hop follow keeps while
        // a frame came off its phase or a slot adjust is on its way (the
        // rocket may send on either).
        bs_uplink_txwin::RocketPhase phases[2 * MAX_TRACKED_ROCKETS];
        size_t n_phases = 0;
        for (int i = 0; i < MAX_TRACKED_ROCKETS; i++)
        {
            bs_uplink_txwin::RocketPhase ph = tracked_rockets[i].active
                                                  ? tracked_rockets[i].phase
                                                  : bs_uplink_txwin::RocketPhase{};
            if (hop_mode && ph.valid) ph.chan_key = key;
            phases[n_phases++] = ph;
            bs_uplink_txwin::RocketPhase alt;
            if (hopAltPhase(i, ph, alt)) phases[n_phases++] = alt;
        }
        gap_ok = bs_uplink_txwin::gapClear(now, air, fast_air, phases, n_phases, key);
        if (plan.hop)
        {
            // The rocket retunes to the channel its frame named once that
            // frame is over (the top of its next LoRa pass): not before
            // kGapMarginMs after the end of the frame heard last.
            const bs_uplink_txwin::RocketPhase& ph = tracked_rockets[plan.idx].phase;
            const bool settled = !ph.valid ||
                                 (uint32_t)(now - ph.heard_ms) >= bs_uplink_txwin::kGapMarginMs;
            bs_uplink_txwin::RocketPhase alt;
            const bool alt_clear = !hopAltPhase(plan.idx, ph, alt) ||
                                   bs_uplink_txwin::clearOfRocket(now, air, fast_air, alt);
            gap_ok     = gap_ok && settled;
            // #2005: never over another rocket's frame before the backstop.
            focused_ok = bs_uplink_txwin::hopFallbackAllows(
                settled && alt_clear && bs_uplink_txwin::clearOfRocket(now, air, fast_air, ph),
                gap_ok, deferred_for, win.max_defer_ms);
        }
    }
    const bool was_exhausted = uplink_gap_budget.exhausted;
    bs_uplink_txwin::GateMode gate = bs_uplink_txwin::GateMode::Focused;
    const bool go = bs_uplink_txwin::gateDecide(uplink_gap_budget, now, gap_applicable,
                                                gap_ok, focused_ok, gate);
    if (!was_exhausted && uplink_gap_budget.exhausted)
    {
        uplink_gap_fallbacks++;
        ESP_LOGW(TAG, "[UPLINK] cmd=%u: no gap between the rockets' frames in its %u ms "
                      "budget — focused-rocket gate for the rest of its retries",
                 (unsigned)tx->cmd(), (unsigned)bs_uplink_txwin::kGapBudgetMs);
    }
    if (!go)
    {
        uplink_defer_count++;
        return;  // inside a rocket's next frame — wait for the gap
    }
    if (gate == bs_uplink_txwin::GateMode::Gap) uplink_gap_tx_count++;
    if (gate == bs_uplink_txwin::GateMode::Focused &&
        deferred_for >= win.max_defer_ms && rx_anchor != 0)
    {
        // The liveness backstop fired: we transmitted over the downlink rather
        // than starve a blind, safety-relevant command. Should be ~0 in practice;
        // if it climbs, the cadence estimate or the reserve is wrong.
        uplink_defer_override++;
        ESP_LOGW(TAG, "[UPLINK] cmd=%u: TX window never opened for %ums — transmitting anyway",
                 (unsigned)tx->cmd(), (unsigned)deferred_for);
    }

    // Never transmit over a frame on its way in (a valid header, no RxDone
    // yet): wait for it to end (#2001).
    if (lora_comms.rxFrameInProgress())
    {
        uplink_rx_holds++;
        uplink_gap_budget.pause();
        return;
    }

    uplink_tx_failed = true;   // until this one is out

    // Put the radio where the command's rocket listens; the receive scheduler
    // (serviceHopRx) brings it back once the TX is over.
    if (!hopTxRetune(plan))
    {
        uplink_gap_budget.pause();
        return;   // mid-TX: retry next pass
    }

    // ...at the power for that channel (bsUplinkTxDbm): the hopping power on a
    // rocket's hop channel, the one-channel power on lora_freq_mhz.  Only on
    // the session link: a recovery hunt, a region sweep or a reconfigure's
    // verify carries its own modulation and power.  The receive scheduler's
    // retunes move the frequency only, so the radio keeps this power until an
    // uplink on the other kind of channel.
    if (bsRadioOnSessionLink())
    {
        const int8_t want = bsUplinkTxDbm(plan.hop);
        if (want != lora_comms.requestedTxPowerDbm())
        {
            if (!lora_comms.reconfigure(lora_comms.currentFrequencyMHz(), lora_sf, lora_bw_khz,
                                        lora_cr, want, /*wait_for_tx=*/false))
            {
                uplink_gap_budget.pause();
                return;   // busy or a radio error: retry next pass
            }
            (void)lora_comms.startReceive();   // as every other reconfigure: RX until the send
        }
    }

    // The early verdict checked the session channel; following hopping
    // rockets, the radio is only now on the channel this uplink goes out on.
    if (hop_active_ && !bsRegionTxChannelOk())
    {
        bsRegionLogHeld(tx->cmd() == LORA_CMD_HEARTBEAT ? "heartbeat" : "uplink", BsRegionTx::Drop);
        popUplinkHead();
        return;
    }

    if (lora_comms.send(tx->buf, tx->len))
    {
        bsRegionTxRecord(now, win.tx_airtime_ms);
        if (plan.hop)
        {
            hop_tx_ledger_.add(plan.ch, win.tx_airtime_ms, now);
            bs_hop_follow::onUplinkSent(tracked_rockets[plan.idx].hop, plan.next_start_ms);
        }
        uplink_defer_start_ms = 0;   // this attempt got out; re-arm for the next
        uplink_tx_count++;
        uplink_tx_airtime_ms += win.tx_airtime_ms;
        tx->retries_left--;
        tx->sent++;
        tx->send_failures = 0;  // #565: the radio works again — count CONSECUTIVE failures
        uplink_last_tx_ms = now;
        uplink_moved_ms   = now;
        uplink_tx_failed  = false;
        // #285: "blind" + "unconfirmed" so the log is not mistaken for an ACK.
        ESP_LOGI(TAG, "[UPLINK] blind TX cmd=%u, %u attempt(s) left (unconfirmed, no ACK)",
                 (unsigned)tx->cmd(), tx->retries_left);
        // Continuity tests of several channels share the air. The gap budget
        // goes on: it bounds what the gate adds to all of them together.
        (void)bs_pyro_relay::takeTurns(uplink_q);   // tx is not the head any more
    }
    else
    {
        // #565: a failed send() put NOTHING on air (startTransmit error;
        // tx_ongoing_ is never set on this path, so the TX watchdog can't
        // recover it either). This branch used to log-and-return without
        // bounding anything: retries_left never decremented, so a radio whose
        // startTransmit fails persistently wedged the head command — and with
        // it the entire queue — until reboot, RejectedFull-dropping every
        // later command. Count consecutive failures (NOT retries_left: a
        // transient hiccup must not eat the blind delivery budget), pace them
        // like retries via uplink_last_tx_ms (this also stops the old
        // busy-retry-every-pass spin), and at the cap drop the command LOUDLY
        // so the queue stays live for the ones behind it.
        tx->send_failures++;
        uplink_last_tx_ms = now;
        if (tx->send_failures >= config::UPLINK_MAX_SEND_FAILURES)
        {
            ESP_LOGE(TAG, "[UPLINK] cmd=%u DROPPED after %u consecutive send() "
                          "failures (radio TX fault) — command was NEVER transmitted",
                     (unsigned)tx->cmd(), (unsigned)tx->send_failures);
            popUplinkHead();            // unwedge: next command gets its chance
        }
        else
        {
            ESP_LOGW(TAG, "[UPLINK] cmd=%u send() failed (%u/%u), will retry",
                     (unsigned)tx->cmd(), (unsigned)tx->send_failures,
                     (unsigned)config::UPLINK_MAX_SEND_FAILURES);
        }
    }
}

// ==========================================================================
// SECTION: Transactional LoRa reconfigure
// ==========================================================================
// Transactional commit of a new LoRa config (freq / bw / sf / cr / pwr).
// Sequence:
//   1. On BLE Cmd 10 the base station takes a rollback snapshot, then queues
//      a broadcast uplink of inner Cmd 10 to every rocket on the OLD channel.
//   2. Once the uplink retries finish (or the upper-bound timer fires), the
//      base station switches its radio to the NEW channel and listens for
//      proof of life (any rocket beacon or telemetry packet bumps
//      last_packet_ms).
//   3. On proof → commit to NVS + send BLE readback.
//      On timeout → reconfigure back to OLD, send BLE readback with OLD
//      values, and leave NVS untouched.  The silence-recovery layer is
//      then responsible for healing any residual divergence.
// The handler is a non-blocking state machine serviced from loop_bs();
// the whole transaction takes ~3 s under normal conditions.

enum class LoRaTxnState : uint8_t {
    IDLE,
    RELAYING,       // Uplink retries in flight on OLD channel
    VERIFYING,      // Listening for rocket beacon/telem on NEW channel
    ROLLING_BACK,   // Restoring OLD channel after verify timed out
};

static LoRaTxnState lora_txn_state = LoRaTxnState::IDLE;

// Target config
static float   txn_new_freq = 0.0f, txn_new_bw = 0.0f;
static uint8_t txn_new_sf = 0, txn_new_cr = 0;
static int8_t  txn_new_pwr = 0;
// Rollback snapshot
static float   txn_old_freq = 0.0f, txn_old_bw = 0.0f;
static uint8_t txn_old_sf = 0, txn_old_cr = 0;
static int8_t  txn_old_pwr = 0;

static uint32_t txn_phase_start_ms = 0;
// last_packet_ms value at the moment we switched to NEW.  Any increase
// during the verify window proves the rocket joined us on NEW.
// #901/#902: a TIME baseline (wrap-safe comparisons) plus the set of rockets
// that must be heard again before the reconfigure is allowed to commit.
static uint32_t txn_verify_baseline_ms   = 0;
static uint32_t txn_verify_expected_mask = 0;
// A rocket silent longer than this before the switch cannot be stranded by it.
static constexpr uint32_t TXN_VERIFY_FRESH_MS = 15000;

static constexpr uint32_t TXN_VERIFY_WINDOW_MS = 5000;  // Listen 5 s on NEW
static constexpr uint32_t TXN_MAX_RELAY_MS     = 3000;  // Upper bound on relay phase

/// Begin a transactional LoRa reconfigure.  Returns false (and leaves the
/// BS config unchanged, BLE readback sent) if the preconditions fail: the
/// frequency is locked for flight, hopping is active, a transaction is already
/// running, or the new channel does not fit inside the ISM band.
static bool startLoRaTransaction(float new_freq, float new_bw,
                                 uint8_t new_sf, uint8_t new_cr, int8_t new_pwr)
{
    if (freqLockedForRetune() || hop_active_)
    {
        // #835 item 6: deliberately the LONG window.  This is the one consumer
        // that physically retunes the radio, and the relay is a broadcast whose
        // transaction commits on any netid-matching packet — a second rocket on
        // the pad can answer on the new channel and strand an airborne one.
        ESP_LOGW(TAG, "[TXN] Refused: %s",
                 freqLockedForRetune() ? "frequency locked for flight"
                                       : "channel hopping active");
        sendCurrentConfig();
        return false;
    }
    if (lora_txn_state != LoRaTxnState::IDLE)
    {
        ESP_LOGW(TAG, "[TXN] Refused: transaction already in progress");
        sendCurrentConfig();
        return false;
    }
    if (!loraRegionChannelAllowed(loraActiveRegion(), new_freq, new_bw) ||
        !loraRegionSendTimeOk(loraActiveRegion(),
                              loraTimeOnAirMs(SIZE_OF_LORA_BUDGET, new_sf, new_bw, new_cr,
                                              LORA_TELEM_PREAMBLE_SYMS)))
    {
        // A BLE cmd 10 carries any float, and nothing downstream stopped one
        // (#1143's 902.000 MHz at BW250 was relayed, applied and committed on
        // both ends).  Since regions the channel must lie in one of the LoRa
        // region's bands, at a bandwidth it allows, on its channel grid
        // (loraRegionChannelAllowed); with no region nothing is allowed, since
        // the base station does not transmit.  Refuse before the relay goes
        // out; the readback snaps the app back.  The apps offer only channels
        // that pass this same check.  The power is the user's choice: above
        // the region's limit is allowed, and the app warns.
        ESP_LOGW(TAG, "[TXN] Refused: %.3f MHz at BW%.0f is not a channel of LoRa region %s",
                 (double)new_freq, (double)new_bw, bsRegionName(g_lora_active_region));
        sendCurrentConfig();
        return false;
    }

    // Take rollback snapshot BEFORE queuing the uplink, so we can always
    // restore whatever was active when the transaction started.
    txn_old_freq = lora_freq_mhz;
    txn_old_bw   = lora_bw_khz;
    txn_old_sf   = lora_sf;
    txn_old_cr   = lora_cr;
    txn_old_pwr  = lora_tx_power;

    txn_new_freq = new_freq;
    txn_new_bw   = new_bw;
    txn_new_sf   = new_sf;
    txn_new_cr   = new_cr;
    txn_new_pwr  = new_pwr;

    // Three-rocket support: a slot adjust still retrying at the head of the
    // queue gives way — the relay has TXN_MAX_RELAY_MS for all its retries,
    // and an adjust that is still needed is simply sent again later.
    if (bs_uplink_queue::Entry* head = uplink_q.head())
    {
        if (head->cmd() == LORA_CMD_TX_SLOT_ADJUST) head->retries_left = 0;
    }

    // Broadcast uplink to every rocket in the network on the OLD channel.
    // buildUplinkPacket queues + runs 8 retries on its own (~800 ms total).
    uint8_t loraPayload[LORA_SESSION_FLAGS_AT + 1];
    memcpy(loraPayload + 0, &new_freq, 4);
    memcpy(loraPayload + 4, &new_bw,   4);
    loraPayload[8]  = new_sf;
    loraPayload[9]  = new_cr;
    loraPayload[10] = (uint8_t)new_pwr;
    loraPayload[LORA_SESSION_FLAGS_AT] = LORA_SESSION_BASE_LISTENS;   // LoraHopSchedule.h, listening turns
    buildUplinkPacket(10, loraPayload, sizeof(loraPayload), /* target_rid = broadcast */ 0xFF);

    lora_txn_state = LoRaTxnState::RELAYING;
    txn_phase_start_ms = millis();
    ESP_LOGI(TAG, "[TXN] Start: relay %.2f MHz SF%u BW%.0f on OLD, then verify on NEW",
             (double)new_freq, (unsigned)new_sf, (double)new_bw);
    return true;
}

/// Run the transaction state machine — call from loop_bs() every iteration.
static void serviceLoRaTransaction()
{
    switch (lora_txn_state)
    {
        case LoRaTxnState::IDLE:
            return;

        case LoRaTxnState::RELAYING:
        {
            const uint32_t now = millis();
            // serviceUplink() drains the queue once the last retry has
            // fired; at that point the rocket has either joined NEW or not.
            // TXN_MAX_RELAY_MS is a safety net in case uplink state is stuck.
            // Waiting for the whole queue (not just this command) also keeps
            // any command queued behind us from firing after the reconfigure
            // below has already retuned the radio to the NEW channel.
            const bool relay_done   = !uplinkBusy();
            const bool relay_timeout = (now - txn_phase_start_ms) > TXN_MAX_RELAY_MS;
            if (!relay_done && !relay_timeout) return;

            if (!lora_comms.reconfigure(txn_new_freq, txn_new_sf, txn_new_bw,
                                        txn_new_cr, txn_new_pwr))
            {
                ESP_LOGE(TAG, "[TXN] reconfigure(NEW) failed — rolling back");
                lora_txn_state = LoRaTxnState::ROLLING_BACK;
                txn_phase_start_ms = now;
                return;
            }
            lora_comms.startReceive();  // listen on NEW freq

            // #901: snapshot WHICH rockets have to follow us.  cmd-10 relays
            // as a BROADCAST (target_rid 0xFF), so it is a fleet operation —
            // every rocket in the network is told to retune.  The commit test
            // therefore has to be "did they all arrive on NEW", not "did
            // anybody transmit".
            txn_verify_baseline_ms   = now;
            txn_verify_expected_mask = 0;
            for (int i = 0; i < MAX_TRACKED_ROCKETS; i++)
            {
                // Only rockets we were actually hearing before the switch.  A
                // slot that had already gone quiet cannot be stranded by this
                // transaction and must not block it forever.
                if (tracked_rockets[i].active &&
                    (now - tracked_rockets[i].last_seen_ms) <= TXN_VERIFY_FRESH_MS)
                {
                    txn_verify_expected_mask |= (uint32_t)1u << i;
                }
            }
            lora_txn_state = LoRaTxnState::VERIFYING;
            txn_phase_start_ms = now;
            ESP_LOGI(TAG, "[TXN] On NEW %.2f MHz; verifying for %u ms",
                     (double)txn_new_freq, (unsigned)TXN_VERIFY_WINDOW_MS);
            break;
        }

        case LoRaTxnState::VERIFYING:
        {
            const uint32_t now = millis();
            // #901: this used to be `last_packet_ms > txn_verify_baseline_ms`
            // — ANY netid-matching packet from ANY rocket, compared with a raw
            // `>` on absolute millis() into the bargain (#902).  Two rockets,
            // one on the pad and one airborne: the pad rocket hears the
            // broadcast, follows to NEW, and its very first packet commits the
            // transaction.  The airborne one that never heard it is left on
            // OLD, and the BS has just persisted NEW to NVS.  The rollback on
            // the timeout path — which would have put the BS back where the
            // stranded rocket still is — never runs.
            //
            // Require every rocket we were hearing before the switch to be
            // heard again after it.  If any is missing we simply do not
            // commit, and the existing VERIFY timeout rolls the BS back to
            // OLD, which is exactly where a rocket that missed the broadcast
            // still is.
            uint32_t followed_mask = 0;
            for (int i = 0; i < MAX_TRACKED_ROCKETS; i++)
            {
                if ((txn_verify_expected_mask & ((uint32_t)1u << i)) == 0) continue;
                // Wrap-safe "seen at or after the baseline" (#902).
                if ((int32_t)(tracked_rockets[i].last_seen_ms - txn_verify_baseline_ms) >= 0)
                {
                    followed_mask |= (uint32_t)1u << i;
                }
            }
            // No tracked rocket at all: nothing can be stranded, so a bare
            // packet is enough — this is the single-rocket / bench case, and
            // refusing to ever commit here would make cmd-10 unusable.
            if (bs_log_policy::reconfigureMayCommit(
                    txn_verify_expected_mask, followed_mask,
                    last_packet_ms, txn_verify_baseline_ms))
            {
                // COMMIT: radio already on NEW; persist to NVS + update
                // runtime vars so the rest of the firmware sees the new
                // config in readbacks.
                const float old_bw = lora_bw_khz;
                lora_freq_mhz = txn_new_freq;
                lora_bw_khz   = txn_new_bw;
                lora_sf       = txn_new_sf;
                lora_cr       = txn_new_cr;
                lora_tx_power = txn_new_pwr;

                prefs.begin("lora", false);
                prefs.putFloat("freq",  lora_freq_mhz);
                prefs.putFloat("bw",    lora_bw_khz);
                prefs.putUChar("sf",    lora_sf);
                prefs.putUChar("cr",    lora_cr);
                prefs.putChar("txpwr",  lora_tx_power);
                prefs.end();
                bsKeepSession();

                // BW change invalidates the skip-mask (it's sized for
                // the old hop table).  Rendezvous freq survives.
                if (old_bw != lora_bw_khz)
                {
                    invalidateSkipMaskForBwChange();
                }

                // Re-push the channel-set if we have a recent scan
                // (#40 / #41 phase 3).  The original post-scan cmd-15
                // would have been displaced from the uplink queue by
                // this very cmd-10 transaction; re-pushing here is the
                // simplest way to guarantee delivery, and it also
                // re-sizes the skip-mask if BW just changed.  Inert if
                // no scan has happened this session.
                analyzeAndPushFromCachedScan();

                ESP_LOGI(TAG, "[TXN] COMMIT: heard rocket on NEW %.2f MHz, saved",
                         (double)lora_freq_mhz);
                lora_txn_state = LoRaTxnState::IDLE;
                sendCurrentConfig();
                return;
            }
            if ((now - txn_phase_start_ms) >= TXN_VERIFY_WINDOW_MS)
            {
                ESP_LOGW(TAG, "[TXN] TIMEOUT: no rocket on NEW %.2f MHz, rolling back",
                         (double)txn_new_freq);
                lora_txn_state = LoRaTxnState::ROLLING_BACK;
                txn_phase_start_ms = now;
            }
            break;
        }

        case LoRaTxnState::ROLLING_BACK:
        {
            // Restore the OLD config.  If this fails the radio may be stuck;
            // log loudly and return to IDLE — silence recovery is the last
            // line of defence.
            if (lora_comms.reconfigure(txn_old_freq, txn_old_sf, txn_old_bw,
                                       txn_old_cr, txn_old_pwr))
            {
                lora_freq_mhz = txn_old_freq;
                lora_bw_khz   = txn_old_bw;
                lora_sf       = txn_old_sf;
                lora_cr       = txn_old_cr;
                lora_tx_power = txn_old_pwr;
                lora_comms.startReceive();
                ESP_LOGI(TAG, "[TXN] ROLLED BACK to %.2f MHz", (double)txn_old_freq);
            }
            else
            {
                ESP_LOGE(TAG, "[TXN] Rollback reconfigure FAILED — radio may be stuck");
            }
            lora_txn_state = LoRaTxnState::IDLE;
            sendCurrentConfig();
            break;
        }
    }
}

// ==========================================================================
// SECTION: Silence recovery
// ==========================================================================
// If the base station hears nothing from any rocket for RECOVERY_SILENCE_MS
// while on the ground (not freqLockedForFlight()), hop through known-good
// frequencies looking for the rocket:
//   Phase A (rendezvous): tune to the region's rendezvous (loraRendezvousMHz()) and listen.  If a
//     beacon / telem arrives, relay Cmd 10 with the saved NVS config to
//     push the rocket back, then return to the saved NVS freq.
//   Phase B (grid scan): if Phase A was silent, scan the saved NVS freq ±
//     2 MHz in 200 kHz steps (21 channels), dwelling one beacon cycle per
//     step.  On hit, relay Cmd 10 on that channel and return to NVS.
//     If the grid completes with nothing heard, give up this cycle and
//     wait for the next silence trip.
// While in flight (freqLockedForFlight()) recovery is fully disabled —
// momentary silence during flight is expected (SNR dips) and hopping would
// guarantee we lose the rest of the telemetry stream.
// In Fixed Channel it runs only while the session channel is not the
// rendezvous preset (Phase A only), to bring back a rocket that restarted
// onto rendezvous — see bsSilenceRecoveryAllowed() in RocketComputerTypes.h.

enum class RecoveryState : uint8_t {
    IDLE,
    PHASE_A_RENDEZVOUS,
    PHASE_B_SCAN,
    COMPLETE,               // Relay in flight; hop home once it drains
};

static RecoveryState recovery_state = RecoveryState::IDLE;
static uint32_t recovery_phase_start_ms     = 0;
static bool     recovery_has_ended          = false;   // a cycle has run since power-on
static uint32_t recovery_end_ms             = 0;       // ... and ended then (bsRecoveryMayStart)
static uint32_t recovery_baseline_packet_ms = 0;
static int      recovery_scan_index         = 0;
static float    recovery_scan_current_mhz   = 0.0f;

static constexpr uint32_t RECOVERY_SILENCE_MS       = 10000; // idle trigger
// Phase A dwells on the rendezvous frequency long enough to (a) catch
// many beacons from a rocket sitting permanently on rendezvous (factory
// default case, ~15 beacons in 30 s) and (b) deterministically overlap
// the rocket's 5 s slow-rendezvous window when the two NVS freqs differ.
// Anything shorter than ~10 s is statistical and was the root of the
// "BS comes up, never sees rocket" symptom from the field test.
static constexpr uint32_t RECOVERY_PHASE_A_DWELL_MS = 30000;
static constexpr uint32_t RECOVERY_PHASE_B_DWELL_MS = 2500;  // one beacon cycle + slack
static constexpr int      RECOVERY_PHASE_B_CHANNELS = 21;    // ±10 steps of 200 kHz
static constexpr float    RECOVERY_PHASE_B_STEP_MHZ = 0.200f;
static constexpr float    RECOVERY_PHASE_B_SPAN_MHZ = 2.0f;  // ±2 MHz around NVS

// Hop to the full rendezvous mode (freq + SF/BW/CR/power).  Used for
// Phase A — both ends agree on this exact config as a known-good
// fallback, regardless of what the user set in NVS.  All five values
// come from RocketComputerTypes.h and the LoRa region in force, so a BS
// and an OC in the same region cannot disagree on the meeting place
// (#105 follow-up); the region sweep finds a rocket in another one.
static void recoveryHopToRendezvousMode()
{
    if (lora_comms.reconfigure(loraRendezvousMHz(),
                                LORA_FACTORY_RENDEZVOUS_SF,
                                loraRendezvousBwKHz(),
                                LORA_FACTORY_RENDEZVOUS_CR,
                                loraRendezvousTxDbm()))
    {
        lora_comms.startReceive();
    }
    else
    {
        ESP_LOGE(TAG, "[RECOVER] reconfigure to rendezvous mode failed");
    }
}

// Hop to a target frequency keeping the user-configured NVS modulation
// (SF/BW/CR/power).  Used for Phase B local scan and the post-recovery
// return to the saved channel.  This catches the common case of "rocket
// is on a slightly off frequency but same SF/BW as the BS".
static void recoveryHopToFreq(float freq_mhz)
{
    if (lora_comms.reconfigure(freq_mhz, lora_sf, lora_bw_khz, lora_cr, lora_tx_power))
    {
        lora_comms.startReceive();
    }
    else
    {
        ESP_LOGE(TAG, "[RECOVER] reconfigure to %.2f MHz failed", (double)freq_mhz);
    }
}

static uint32_t recoveryPhaseADwellMs()
{
    return bsOnKeptChannel() ? BS_KEPT_DWELL_MS : RECOVERY_PHASE_A_DWELL_MS;
}

static void recoveryEnterPhaseA()
{
    recoveryHopToRendezvousMode();
    recovery_baseline_packet_ms = last_packet_ms;
    recovery_phase_start_ms     = millis();
    recovery_state              = RecoveryState::PHASE_A_RENDEZVOUS;
    ESP_LOGW(TAG, "[RECOVER] Silent — Phase A rendezvous mode (%.2f MHz SF%u BW%.0f) for %u ms",
             (double)loraRendezvousMHz(),
             (unsigned)LORA_FACTORY_RENDEZVOUS_SF,
             (double)loraRendezvousBwKHz(),
             (unsigned)recoveryPhaseADwellMs());
}

static void recoveryEnterPhaseB()
{
    recovery_scan_index       = 0;
    recovery_scan_current_mhz = lora_freq_mhz - RECOVERY_PHASE_B_SPAN_MHZ;
    recoveryHopToFreq(recovery_scan_current_mhz);
    recovery_baseline_packet_ms = last_packet_ms;
    recovery_phase_start_ms     = millis();
    recovery_state              = RecoveryState::PHASE_B_SCAN;
    ESP_LOGW(TAG, "[RECOVER] Phase B scan: %d channels around %.2f MHz",
             RECOVERY_PHASE_B_CHANNELS, (double)lora_freq_mhz);
}

static void recoveryEnd(const char* why)
{
    // Always come back to the saved NVS frequency so we're either settled
    // on the committed channel or poised to hear the rocket once it
    // returns there.
    recoveryHopToFreq(lora_freq_mhz);
    recovery_state = RecoveryState::IDLE;
    recovery_has_ended = true;
    recovery_end_ms    = millis();
    ESP_LOGI(TAG, "[RECOVER] Done (%s). Back on %.2f MHz",
             why, (double)lora_freq_mhz);
}

/// Relay Cmd 10 on the current channel to push the rocket back to the
/// saved NVS config.  Used when we re-locate the rocket during recovery.
static void recoveryPushRocketHome()
{
    uint8_t payload[LORA_SESSION_FLAGS_AT + 1];
    memcpy(payload + 0, &lora_freq_mhz, 4);
    memcpy(payload + 4, &lora_bw_khz,   4);
    payload[8]  = lora_sf;
    payload[9]  = lora_cr;
    payload[10] = (uint8_t)lora_tx_power;
    payload[LORA_SESSION_FLAGS_AT] = LORA_SESSION_BASE_LISTENS;
    buildUplinkPacket(10, payload, sizeof(payload), /* target_rid = broadcast */ 0xFF);
    ESP_LOGI(TAG, "[RECOVER] Relay Cmd 10 -> %.2f MHz (saved NVS)",
             (double)lora_freq_mhz);
}

static void serviceRecovery()
{
    // #136/#150: in fixed mode ON THE RENDEZVOUS PRESET the recovery state
    // machine is redundant — both ends start there at every power-on, so
    // Phase A's reconfigure is a no-op and the "push rocket home" cmd 10
    // just blasts redundant TX retries at a rocket that's already on the
    // right channel.  But once a cmd 10 has moved the session off it (a
    // channel picked after a Frequency Scan), a rocket that restarts, or is
    // switched on later, comes up on rendezvous where we are not listening:
    // Phase A is then the only way to find it and move it back.  Hopping
    // mode keeps running recovery as before.  Rule and both restart cases:
    // bsSilenceRecoveryAllowed() in RocketComputerTypes.h.
    // "Fixed" here is the link mode in force (!hopFollowEnabled()): hopping is
    // stored by default even where the region or modulation cannot hop.
    if (!bsSilenceRecoveryAllowed(!hopFollowEnabled(),
                                  loraIsRendezvousPreset(lora_freq_mhz, lora_sf,
                                                         lora_bw_khz, lora_cr)))
    {
        if (recovery_state != RecoveryState::IDLE)
            recoveryEnd("fixed channel on rendezvous — recovery suppressed");
        return;
    }
    // A noise scan owns the radio until the driver's finishScan() puts it
    // back on the frequency it was last configured to.  Don't start or step
    // recovery under it: a retune mid-scan would cut the sweep short, and
    // the freeze leaves the radio where recovery last put it, so the state
    // still matches when the scan ends.  (Before Fixed Channel could recover,
    // only a hopping-mode BS with no rocket heard could hit this.)
    if (scan_passes_remaining_ != 0) return;
    // While locked for flight, or while actively hopping with the rocket,
    // accept silence — neither is a recovery scenario.  In flight, momentary
    // SNR dips look like silence; while hopping (#40 / #41), the recovery
    // hop scan and the hop sequence would fight each other for the radio.
    if (freqLockedForFlight() || hop_active_)
    {
        if (recovery_state != RecoveryState::IDLE)
            recoveryEnd(freqLockedForFlight() ? "flight locked" : "hopping active");
        return;
    }
    // A hopping rocket lost for less than bs_hop_follow::kLostHoldMs is still
    // being searched for by the hop follow, between its windows and on the
    // session channel, where its start-of-hopping frames come after each of
    // its rendezvous visits. Recovery's scan would take the radio off both
    // (hop bench 2026-12-11: 82 s of recovery from 3 s after the lost rocket's
    // last frame, and its visits came during the scan).
    if (hopFollowEnabled() && hopLostRocketHoldsRadio(millis()))
    {
        if (recovery_state != RecoveryState::IDLE) recoveryEnd("hop follow searching");
        return;
    }
    // Transactional reconfigure takes priority.  A BLE Cmd 10 arriving
    // mid-recovery aborts the recovery cycle; the transaction then
    // self-rolls-back-or-commits, and any residual divergence is healed
    // by the next recovery pass.
    if (lora_txn_state != LoRaTxnState::IDLE)
    {
        if (recovery_state != RecoveryState::IDLE) recoveryEnd("transaction");
        return;
    }

    const uint32_t now = millis();

    switch (recovery_state)
    {
        case RecoveryState::IDLE:
        {
            // The region sweep owns the radio while it runs (listening only).
            if (bs_region_sweeping) return;
            // Avoid firing during the first RECOVERY_SILENCE_MS after boot
            // — it's normal to be silent while the rocket is still booting.
            if (last_packet_ms == 0 && now < RECOVERY_SILENCE_MS) return;
            const uint32_t silent_for = (last_packet_ms > 0)
                ? (now - last_packet_ms)
                : now;
            // In a region with an airtime limit a pad rocket's frames come
            // far apart (one every ~40 s at 1 %): wait out three of those.
            const uint32_t gap3 = bsRegionPadGap3Ms();
            if (bsRecoveryMayStart(bsOnKeptChannel(), silent_for, RECOVERY_SILENCE_MS,
                                   recovery_has_ended, now - recovery_end_ms) &&
                silent_for >= gap3)
                recoveryEnterPhaseA();
            break;
        }

        case RecoveryState::PHASE_A_RENDEZVOUS:
        {
            if (last_packet_ms > recovery_baseline_packet_ms)
            {
                recoveryPushRocketHome();
                recovery_phase_start_ms = now;
                recovery_state = RecoveryState::COMPLETE;
                break;
            }
            if ((now - recovery_phase_start_ms) >= recoveryPhaseADwellMs())
            {
                // #136: Phase B scans ±2 MHz around lora_freq_mhz to catch
                // a hopping rocket that drifted to an unknown channel.
                // With hopping disabled, the rocket is fixed on its
                // configured channel — walking the BS off-frequency only
                // hides the rocket from us during the very window it's
                // beaconing.  Just end the recovery cycle; next silence
                // tick will start another Phase A dwell on rendezvous.
                // A fixed-channel rocket is either on our session channel
                // (and will be heard there) or, after a restart, on
                // rendezvous — never in between.  Fixed = the link mode in
                // force, so a region that cannot hop counts as fixed.
                if (!hopFollowEnabled())
                {
                    recoveryEnd("hop disabled — skipping Phase B scan");
                }
                else
                {
                    recoveryEnterPhaseB();
                }
            }
            break;
        }

        case RecoveryState::PHASE_B_SCAN:
        {
            if (last_packet_ms > recovery_baseline_packet_ms)
            {
                recoveryPushRocketHome();
                recovery_phase_start_ms = now;
                recovery_state = RecoveryState::COMPLETE;
                break;
            }
            if ((now - recovery_phase_start_ms) >= RECOVERY_PHASE_B_DWELL_MS)
            {
                recovery_scan_index++;
                if (recovery_scan_index >= RECOVERY_PHASE_B_CHANNELS)
                {
                    // Exhausted grid with no hits — give up this cycle.
                    // Silence will trip us again after RECOVERY_SILENCE_MS.
                    recoveryEnd("scan exhausted");
                    return;
                }
                recovery_scan_current_mhz += RECOVERY_PHASE_B_STEP_MHZ;
                recoveryHopToFreq(recovery_scan_current_mhz);
                recovery_baseline_packet_ms = last_packet_ms;
                recovery_phase_start_ms = now;
            }
            break;
        }

        case RecoveryState::COMPLETE:
        {
            // Give uplink retries time to land on the current channel
            // before we hop back to NVS — otherwise the rocket might miss
            // the push command and we'd just rediscover it next cycle.
            if (!uplinkBusy() ||
                (now - recovery_phase_start_ms) > TXN_MAX_RELAY_MS)
            {
                recoveryEnd("pushed rocket home");
            }
            break;
        }
    }
}

// ==========================================================================
// SECTION: LoRa region (sweep, the move to a new region, commands)
// ==========================================================================

// The modulation used on a sweep channel: every rendezvous has the factory SF
// and CR; the saved IREC channel has its own.
static LoraStartPreset bsSweepPreset(float mhz, float bw_khz)
{
    LoraStartPreset s{mhz, bw_khz, LORA_FACTORY_RENDEZVOUS_SF, LORA_FACTORY_RENDEZVOUS_CR,
                      loraRendezvousTxDbm()};
    if (loraKeptValid(bs_kept) && bs_kept.mhz == mhz && bs_kept.bw_khz == bw_khz)
    {
        s.sf = bs_kept.sf;
        s.cr = bs_kept.cr;
    }
    return s;
}

// The session moves to the new region's rendezvous preset, where the rocket
// goes too when its region changes (and where every power-on in that region
// starts).  Waits for anything that owns the radio.
static void serviceBsRegionMove()
{
    if (!bs_region_move_owed) return;
    if (freqLockedForFlight() || hop_active_ || bs_region_sweeping ||
        lora_txn_state != LoRaTxnState::IDLE || scan_passes_remaining_ != 0)
        return;
    if (recovery_state != RecoveryState::IDLE) recoveryEnd("LoRa region changed");
    const bool  to_rv = !(bs_region_move_mhz > 0.0f &&
                          loraRegionChannelAllowed(loraActiveRegion(), bs_region_move_mhz, bs_region_move_bw));
    // The region's rendezvous, or in IREC the saved channel; else where the
    // sweep heard the rocket.
    const LoraStartPreset at = to_rv ? loraStartPreset(bs_kept)
                                     : bsSweepPreset(bs_region_move_mhz, bs_region_move_bw);
    const float rv_f  = at.mhz;
    const float rv_bw = at.bw_khz;
    const int8_t rv_p = at.tx_dbm;
    if (!lora_comms.reconfigure(rv_f, at.sf, rv_bw, at.cr, rv_p))
    {
        return;   // busy: next pass
    }
    lora_comms.startReceive();
    const float old_bw = lora_bw_khz;
    lora_freq_mhz = rv_f;
    lora_bw_khz   = rv_bw;
    lora_sf       = at.sf;
    lora_cr       = at.cr;
    lora_tx_power = rv_p;
    prefs.begin("lora", false);
    prefs.putFloat("freq",  lora_freq_mhz);
    prefs.putFloat("bw",    lora_bw_khz);
    prefs.putUChar("sf",    lora_sf);
    prefs.putUChar("cr",    lora_cr);
    prefs.putChar("txpwr",  lora_tx_power);
    prefs.end();
    if (old_bw != lora_bw_khz) invalidateSkipMaskForBwChange();
    if (!to_rv) bsKeepSession();   // a rocket is here
    bs_region_move_owed = false;
    bs_region_move_mhz  = 0.0f;
    bs_region_move_bw   = 0.0f;
    ESP_LOGW(TAG, "[REGION] %s %s: %.3f MHz BW%.0f %d dBm",
             to_rv ? "on the starting channel of" : "where the sweep heard the rocket, in",
             g_lora_active_region ? loraRegionId(g_lora_active_region) : "no region",
             (double)lora_freq_mhz, (double)lora_bw_khz, (int)lora_tx_power);
    sendCurrentConfig();
}

// Region sweep.  While no rocket is heard, listen in turn on every other
// region's rendezvous preset (loraRendezvousPresets), never transmitting
// there.  The base station's own session channel is where it listens between
// sweeps, and its own region's rendezvous is the silence recovery's (Phase A)
// or the session itself, so both are left out.  On a hit it waits for a SLOW
// frame to say the rocket's region and follows it (bsRegionHeard); a rocket
// from before regions says none, and its channel is taken only if it is one
// of this base station's region.  A rocket in a region whose airtime limit
// spaces its pad frames (1 % of the hour: one frame every ~40 s) is found
// only by chance this way; the phone's region or a saved one finds it first.
// A sweep starts only after three of the region's pad gaps of silence
// (bsSweepSilenceMs), so a quiet pad in a 1 % region is not taken for a lost
// rocket, and it listens on a hit until a SLOW frame says the region.
//
// With a region picked by hand it looks at one channel at a time and is home
// in between, and a rocket heard in another region is reported to the app, not
// followed: bs_region_sweep.h.
enum class BsSweepState : uint8_t { IDLE, DWELL, HEARD };
static BsSweepState bs_sweep_state = BsSweepState::IDLE;
static LoraRendezvousPreset bs_sweep_list[LORA_RENDEZVOUS_PRESETS_MAX + 1];   // + the saved channel
static uint8_t  bs_sweep_n = 0, bs_sweep_idx = 0;
static uint32_t bs_sweep_phase_ms = 0, bs_sweep_baseline_ms = 0;
static uint32_t bs_sweep_heard_baseline_ms = 0, bs_sweep_last_end_ms = 0;
static uint32_t bs_sweep_old_baseline_ms = 0;
static uint8_t  bs_sweep_cursor = 0;                         // region picked by hand: the next look
static constexpr uint32_t REGION_SWEEP_SILENCE_MS = 20000;   // no rocket for this long
static constexpr uint32_t REGION_SWEEP_DWELL_MS   = 3000;    // per channel
static constexpr uint32_t REGION_SWEEP_HEARD_MS   = 300000;  // after a hit: wait for a SLOW frame
                                                             // (every 6th frame: ~4 min at 1 %)
static constexpr uint32_t REGION_SWEEP_REPEAT_MS  = 30000;   // home listening between sweeps

static uint32_t bsSweepSilenceMs()
{
    const uint32_t gap3 = bsRegionPadGap3Ms();
    return gap3 > REGION_SWEEP_SILENCE_MS ? gap3 : REGION_SWEEP_SILENCE_MS;
}

static bool bsSweepMayRun()
{
    return !freqLockedForFlight() && !hop_active_ &&
           lora_txn_state == LoRaTxnState::IDLE && scan_passes_remaining_ == 0 &&
           recovery_state == RecoveryState::IDLE && !bs_region_move_owed;
}

static void bsSweepTune(uint8_t i)
{
    // Listening only: the power is irrelevant, and bsRegionTxVerdict holds
    // every uplink while bs_region_sweeping.
    const LoraStartPreset at = bsSweepPreset(bs_sweep_list[i].mhz, bs_sweep_list[i].bw_khz);
    (void)lora_comms.reconfigure(at.mhz, at.sf, at.bw_khz, at.cr, LORA_REGION_MODULE_MIN_DBM);
    lora_comms.startReceive();
    bs_sweep_baseline_ms = last_packet_ms;
    bs_sweep_phase_ms    = millis();
}

static void bsSweepEnd(const char* why, bool back_home)
{
    if (back_home) recoveryHopToFreq(lora_freq_mhz);
    bs_region_sweeping   = false;
    bs_sweep_state       = BsSweepState::IDLE;
    bs_sweep_last_end_ms = millis();
    ESP_LOGI(TAG, "[REGION] sweep done (%s)%s", why, back_home ? "; back on the session channel" : "");
}

static void serviceRegionSweep()
{
    const uint32_t now = millis();
    const bool picked = (bs_region.override_ != LORA_REGION_NONE);
    // The rocket heard here is flying: home is a channel it is not on, so
    // stay with it (listening only) until the flight lock ends.
    if (bs_sweep_state == BsSweepState::HEARD && freqLockedForFlight()) return;
    if (bs_sweep_state != BsSweepState::IDLE && !bsSweepMayRun() && !bs_region_move_owed)
    {
        bsSweepEnd("something else needs the radio", true);
        return;
    }
    switch (bs_sweep_state)
    {
        case BsSweepState::IDLE:
        {
            if (!bsSweepMayRun()) return;
            // The pick says where the rocket should be: a fade in flight is no
            // reason to look elsewhere, for as long as a flight can last.
            if (picked && freqLockedForRetune()) return;
            // Silence means "lost" only past the gap the region's airtime
            // limit puts between a pad rocket's frames (one every ~40 s in a
            // 1 % region): three of those, and never under 20 s.
            const uint32_t silent_for = last_packet_ms ? (now - last_packet_ms) : now;
            if (silent_for < bsSweepSilenceMs()) return;
            const uint32_t repeat_ms = picked ? bs_region_sweep::pickedHomeMs(bsOnKeptChannel())
                                     : bsOnKeptChannel() ? BS_KEPT_SWEEP_REPEAT_MS : REGION_SWEEP_REPEAT_MS;
            if (bs_sweep_last_end_ms != 0 && (now - bs_sweep_last_end_ms) < repeat_ms) return;
            LoraRendezvousPreset all[LORA_RENDEZVOUS_PRESETS_MAX];
            const uint8_t n_all = loraRendezvousPresets(all, LORA_RENDEZVOUS_PRESETS_MAX);
            bs_sweep_n = 0;
            // First the channel an IREC rocket was last on: it does not visit
            // the IREC rendezvous below.
            if (loraKeptValid(bs_kept) &&
                !loraKeptIs(bs_kept, lora_freq_mhz, lora_sf, lora_bw_khz, lora_cr))
                bs_sweep_list[bs_sweep_n++] = LoraRendezvousPreset{bs_kept.mhz, bs_kept.bw_khz};
            for (uint8_t i = 0; i < n_all; i++)
            {
                const bool session = (all[i].mhz == lora_freq_mhz && all[i].bw_khz == lora_bw_khz);
                const bool own_rv  = (loraActiveRegion() != nullptr &&
                                      all[i].mhz == loraRendezvousMHz() &&
                                      all[i].bw_khz == loraRendezvousBwKHz());
                if (!session && !own_rv) bs_sweep_list[bs_sweep_n++] = all[i];
            }
            if (bs_sweep_n == 0) return;
            bs_sweep_idx       = 0;
            if (picked)
            {
                // Likeliest first: the region used before this pick, then the
                // phone's.
                size_t at = 0;
                for (uint8_t code : {bs_region.saved, bs_region.phone})
                {
                    const LoraRegionProfile* p = loraRegionProfile(code);
                    if (p) at = bs_region_sweep::bringForward(bs_sweep_list, bs_sweep_n, at,
                                                              p->rendezvous_mhz, p->rendezvous_bw_khz);
                }
                const bool home_since = last_packet_ms > bs_sweep_last_end_ms;
                bs_sweep_idx = (uint8_t)bs_region_sweep::lookIndex(bs_sweep_cursor, bs_sweep_n, home_since);
            }
            bs_region_sweeping = true;
            bs_sweep_state     = BsSweepState::DWELL;
            if (!picked)
                ESP_LOGI(TAG, "[REGION] no rocket for %lu s: sweeping %u rendezvous channels, listening only",
                         (unsigned long)(silent_for / 1000), (unsigned)bs_sweep_n);
            else
                ESP_LOGI(TAG, "[REGION] no rocket on %s (picked) for %lu s: a look at %.3f MHz BW%.0f, listening only",
                         bsRegionName(g_lora_active_region), (unsigned long)(silent_for / 1000),
                         (double)bs_sweep_list[bs_sweep_idx].mhz, (double)bs_sweep_list[bs_sweep_idx].bw_khz);
            bsSweepTune(bs_sweep_idx);
            break;
        }
        case BsSweepState::DWELL:
        {
            if (last_packet_ms > bs_sweep_baseline_ms)
            {
                bs_sweep_state             = BsSweepState::HEARD;
                bs_sweep_phase_ms          = now;
                bs_sweep_heard_baseline_ms = bs_region_heard_ms;
                bs_sweep_old_baseline_ms   = bs_region_old_slow_ms;
                ESP_LOGI(TAG, "[REGION] a rocket on %.3f MHz BW%.0f: listening there for its region",
                         (double)bs_sweep_list[bs_sweep_idx].mhz,
                         (double)bs_sweep_list[bs_sweep_idx].bw_khz);
                break;
            }
            if ((now - bs_sweep_phase_ms) >= REGION_SWEEP_DWELL_MS)
            {
                if (picked)
                {
                    bs_sweep_cursor = bs_sweep_idx + 1;
                    bsSweepEnd("nothing on that channel", true);
                    break;
                }
                if (++bs_sweep_idx >= bs_sweep_n)
                {
                    bsSweepEnd("no rocket heard", true);
                    break;
                }
                bsSweepTune(bs_sweep_idx);
            }
            break;
        }
        case BsSweepState::HEARD:
        {
            if (bs_region_heard_ms > bs_sweep_heard_baseline_ms &&
                bs_region_sweep::onReport(picked, bs_region_heard, g_lora_active_region) ==
                    bs_region_sweep::OnReport::Report)
            {
                // bsRegionHeard told the app ("lrr").  The pick stands.
                bs_sweep_cursor = bs_sweep_idx;
                ESP_LOGW(TAG, "[REGION] the rocket is on %s; this base station is on %s, picked in the app",
                         bsRegionName(bs_region_heard), bsRegionName(g_lora_active_region));
                bsSweepEnd("the rocket is in another region than the picked one", true);
                break;
            }
            if (bs_region_heard_ms > bs_sweep_heard_baseline_ms)
            {
                // bsRegionHeard followed it.  A new region owes the move to
                // its rendezvous, which is where we are; the same region (a
                // rocket on one of our channels) means our session was wrong
                // for it: take this channel if it is one of the region's.
                const LoraRendezvousPreset here = bs_sweep_list[bs_sweep_idx];
                bs_region_sweeping = false;
                bs_sweep_state     = BsSweepState::IDLE;
                bs_sweep_last_end_ms = now;
                if (loraRegionChannelAllowed(loraActiveRegion(), here.mhz, here.bw_khz))
                {
                    // The rocket is here, and the region allows it: make
                    // this the session (serviceBsRegionMove).
                    bs_region_move_owed = true;
                    bs_region_move_mhz  = here.mhz;
                    bs_region_move_bw   = here.bw_khz;
                }
                else if (!bs_region_move_owed)
                {
                    recoveryHopToFreq(lora_freq_mhz);
                }
                ESP_LOGI(TAG, "[REGION] sweep done: the rocket reports %s",
                         bsRegionName(bs_region_heard));
                break;
            }
            if (bs_region_old_slow_ms != bs_sweep_old_baseline_ms ||
                (now - bs_sweep_phase_ms) >= (picked ? bs_region_sweep::kPickedHeardMs : REGION_SWEEP_HEARD_MS))
            {
                // A SLOW frame with no region (a rocket from before v7), or
                // none in time.  Its channel becomes ours only if our region
                // allows it.
                const LoraRendezvousPreset here = bs_sweep_list[bs_sweep_idx];
                if (loraRegionChannelAllowed(loraActiveRegion(), here.mhz, here.bw_khz))
                {
                    bs_region_move_owed = true;
                    bs_region_move_mhz  = here.mhz;
                    bs_region_move_bw   = here.bw_khz;
                    bs_region_sweeping  = false;
                    bs_sweep_state      = BsSweepState::IDLE;
                    bs_sweep_last_end_ms = now;
                    ESP_LOGW(TAG, "[REGION] a rocket with no region (older firmware) on %.3f MHz: "
                                  "staying here", (double)here.mhz);
                }
                else if (picked || ++bs_sweep_idx >= bs_sweep_n)
                {
                    bs_sweep_cursor = bs_sweep_idx + 1;
                    bsSweepEnd("only a rocket with no region, on another region's channel", true);
                }
                else
                {
                    bs_sweep_state = BsSweepState::DWELL;
                    bsSweepTune(bs_sweep_idx);
                }
            }
            break;
        }
    }
}

// The user's override (BLE cmd 85; 0 = Automatic) and the phone's region
// (BLE cmd 86).  Neither changes anything in flight.
static void bsRegionOverrideCommit(uint8_t code)
{
    if (!loraRegionLatchSetOverride(bs_region, code, freqLockedForFlight()))
    {
        ESP_LOGW(TAG, "[REGION] override %u REFUSED: %s", (unsigned)code,
                 freqLockedForFlight() ? "in flight" : "not a region this build knows");
        sendCurrentConfig();
        return;
    }
    if (bs_region_prefs.begin("lregion", false))
    {
        bs_region_prefs.putUChar("ovr", code);
        bs_region_prefs.end();
    }
    if (loraKeptOnUserRegion(bs_kept, code)) bsKeptWrite();
    ESP_LOGI(TAG, "[REGION] override: %s", code ? loraRegionId(code) : "Automatic");
    if (code != LORA_REGION_NONE && bs_region_sweeping) bsSweepEnd("override set", true);
    bsRegionApplyEffective("override");
    sendCurrentConfig();
}

// #2018: a region picked on the base station while it hears rockets on the
// current link.  The app sends cmd 85 to the base station first and relays
// it to the rockets after; applied at once, the base station's region (and
// soon its channel) had already changed, the relay was judged against the new
// region on the old channel and dropped, and a rocket with only a LoRa link
// stayed behind.  Now the base station sends the 85 to every rocket itself,
// on the current channel under the current region, and switches once its
// uplinks have gone (or after BS_REGION_OVR_RELAY_MS, as a cmd-10 relay).
// The app's own relay, right behind, goes out on the old link too.
static constexpr uint32_t BS_REGION_OVR_RELAY_MS = 3000;
static bool     bs_region_ovr_pending = false;
static uint8_t  bs_region_ovr_code    = LORA_REGION_NONE;
static uint32_t bs_region_ovr_ms      = 0;

static void applyBsRegionOverride(uint8_t code)
{
    LoraRegionLatch next = bs_region;
    if (!loraRegionLatchSetOverride(next, code, freqLockedForFlight()))
    {
        bsRegionOverrideCommit(code);   // logs the refusal and sends the settings back
        return;
    }
    const uint32_t now = millis();
    const bool rockets_here = last_packet_ms != 0 && (uint32_t)(now - last_packet_ms) < TXN_VERIFY_FRESH_MS;
    const bool changes      = loraRegionEffective(next) != g_lora_active_region;
    if (loraActiveRegion() != nullptr && rockets_here && !bs_region_sweeping &&
        (changes || bs_region_ovr_pending))
    {
        // A hopping rocket hears uplinks only on its own channel: one each,
        // as the heartbeats go (serviceHeartbeat); otherwise one broadcast.
        const uint8_t pl = code;
        if (hop_active_ || hopAnyHopping())
        {
            for (int i = 0; i < MAX_TRACKED_ROCKETS; i++)
            {
                const TrackedRocket& tr = tracked_rockets[i];
                if (!tr.active || tr.last_seen_ms == 0) continue;
                if ((uint32_t)(now - tr.last_seen_ms) >= TXN_VERIFY_FRESH_MS) continue;
                buildUplinkPacket(85, &pl, 1, tr.rocket_id);
            }
        }
        else
        {
            buildUplinkPacket(85, &pl, 1, /* target_rid = broadcast */ 0xFF);
        }
        bs_region_ovr_pending = true;
        bs_region_ovr_code    = code;
        bs_region_ovr_ms      = now;
        ESP_LOGI(TAG, "[REGION] override %s: sending it to the rockets on this channel first",
                 code ? loraRegionId(code) : "Automatic");
        return;
    }
    bs_region_ovr_pending = false;
    bsRegionOverrideCommit(code);
}

static void serviceBsRegionOverride()
{
    if (!bs_region_ovr_pending) return;
    const uint32_t waited = millis() - bs_region_ovr_ms;
    if (uplinkBusy() && waited < BS_REGION_OVR_RELAY_MS) return;
    bs_region_ovr_pending = false;
    ESP_LOGI(TAG, "[REGION] override sent%s: switching", uplinkBusy() ? " (timed out)" : "");
    bsRegionOverrideCommit(bs_region_ovr_code);
}

static void applyBsPhoneRegion(uint8_t code)
{
    const uint8_t before = bs_region.phone;
    loraRegionLatchSetPhone(bs_region, code, freqLockedForFlight());
    if (bs_region.phone == before) return;
    ESP_LOGI(TAG, "[REGION] phone: %s", bsRegionName(bs_region.phone));
    bsRegionSaveUsed();
    bsRegionApplyEffective("phone");
}

// ==========================================================================
// SECTION: Heartbeat to the rocket
// ==========================================================================
// Periodic uplink that gives the rocket positive proof of comms.  Without
// this, a rocket happily streaming telemetry to a base station that's
// receiving fine would still fall into its slow-rendezvous cycle every
// time the user goes a couple of minutes without sending a command —
// because beacons go one way and the rocket has no signal that anyone is
// listening.
//
// Only sent while we ARE hearing the rocket (last_packet_ms recent).  If
// rocket goes silent, the recovery state machine takes over and we stop
// heartbeating until comms are restored.  Uses 2 retries instead of 8 to
// keep airtime per beat small (~100 ms total).
//
// Interval must be < OC RENDEZVOUS_TRIGGER_QUIET_MS (15 s in #105) with
// margin for at least one missed beat — otherwise the rocket fires its
// slow-rendezvous in steady state, drops to the rendezvous channel, and
// the BS spends ~30 s syncing it back via Cmd-10 relay.  10 s gives the
// OC two heartbeats per silence-tolerance window and keeps airtime ~1%.
// (Defined here, after the LoRa transaction & recovery sections, so the
// state-machine enums it depends on are in scope.)

// Every 10 s (#105) with no hourly airtime limit.  Under one (#2033) a single
// attempt, spaced so heartbeats take at most half the hour, never past 14 s
// (loraHeartbeatIntervalMs); and a heartbeat goes only while that half is
// free, so it never waits on the meter in front of a command.
static uint32_t bsHeartbeatToaMs()
{
    const size_t mark = ble_app.radioMark() != 0 ? bs_uplink_queue::kMarkBytes : 0;   // #2157
    return loraTimeOnAirMs(bs_uplink_queue::kHeaderBytes + mark, lora_sf, lora_bw_khz, lora_cr,
                           LORA_TELEM_PREAMBLE_SYMS);
}
static uint32_t bsHeartbeatIntervalMs()
{
    return loraHeartbeatIntervalMs(bs_airtime.budget_ms, bsHeartbeatToaMs());
}
static bool bsHeartbeatAirtimeOk(uint32_t now_ms)
{
    if (bs_airtime.budget_ms == 0) return true;
    return loraAirtimeAllow(bs_airtime, now_ms,
                            loraHeartbeatAttempts(bs_airtime.budget_ms) * bsHeartbeatToaMs(),
                            /*in_flight=*/false, loraHeartbeatReserveMs(bs_airtime.budget_ms));
}

// #150 bench finding: a heartbeat TX can land exactly in the rocket's
// post-enable bootstrap window and eat the handoff (the BS is deaf while
// transmitting).  Hold heartbeats briefly after we send a cmd-17 ENABLE so
// the bootstrap packets meet a listening receiver.
static constexpr uint32_t HEARTBEAT_HOLD_AFTER_ENABLE_MS = 4000;
static uint32_t heartbeat_hold_until_ms = 0;
static constexpr uint32_t HEARTBEAT_RX_FRESH_MS = 5000;   // rocket "alive"
static uint32_t last_heartbeat_tx_ms = 0;

static void serviceHeartbeat()
{
    // The flight freq-lock freezes radio PARAMETERS mid-flight (#106); a
    // zero-payload broadcast heartbeat changes none, and while hopping the
    // heartbeats are load-bearing: without them the rocket hears no uplink,
    // its rendezvous fallback fires every 30 s (HOP_FALLBACK_TRIGGER_
    // INITIAL_MS), and each 3 s visit trips our own 3 s silence teardown —
    // ~8 packets lost per ~33 s, ~5% flight loss (2026-07-16 bench, three
    // sim flights; loss <0.2% in every non-flight state). Fixed-channel
    // flights keep the old behavior: no hop fallback to feed, and staying
    // RX-only in flight costs nothing.
    const bool hopping = hopFollowEnabled() && hopAnyHopping();
    if (freqLockedForFlight() && !hopping) return;      // fixed-channel flight only
    if (lora_txn_state != LoRaTxnState::IDLE)  return;  // Don't interfere with txn
    if (recovery_state != RecoveryState::IDLE) return;  // Recovery owns the radio
    if (scan_passes_remaining_ != 0)           return;  // #136: don't TX mid-scan
    if (uplinkBusy())                          return;  // Don't compete with a real cmd
    // #150: stay quiet through the rocket's post-enable bootstrap window
    // so we can't be deaf (mid-TX) when the handoff packets arrive.
    if (heartbeat_hold_until_ms != 0 &&
        (int32_t)(millis() - heartbeat_hold_until_ms) < 0) return;
    const uint32_t now = millis();
    if (hopping)
    {
        // Several-rocket hopping: a hopping rocket hears uplinks only on its
        // own channel, and every rocket needs them (without, a hopping one's
        // hop_session_uplink_count stays 0 and its rendezvous fallback fires
        // every 30 s, HOP_FALLBACK_TRIGGER_INITIAL_MS; one on lora_freq_mhz
        // starts its slow-rendezvous cycle, #71). A broadcast reaches one
        // channel, so while any rocket hops, every rocket heard lately gets
        // its own heartbeat, the longest-waiting first; serviceUplink sends
        // it on that rocket's channel between its frames (lora_freq_mhz for a
        // rocket that does not hop).
        int pick = -1;
        for (int i = 0; i < MAX_TRACKED_ROCKETS; i++)
        {
            const TrackedRocket& tr = tracked_rockets[i];
            if (!tr.active || tr.last_seen_ms == 0) continue;
            if ((uint32_t)(now - tr.last_seen_ms) > HEARTBEAT_RX_FRESH_MS) continue;
            if (tr.last_hb_ms != 0 && (uint32_t)(now - tr.last_hb_ms) < bsHeartbeatIntervalMs()) continue;
            if (pick < 0 || tr.last_hb_ms == 0 ||
                (tracked_rockets[pick].last_hb_ms != 0 &&
                 (int32_t)(tr.last_hb_ms - tracked_rockets[pick].last_hb_ms) < 0))
            {
                pick = i;
            }
        }
        if (pick < 0) return;
        if (!bsHeartbeatAirtimeOk(now)) return;
        buildUplinkPacket(LORA_CMD_HEARTBEAT, nullptr, 0, tracked_rockets[pick].rocket_id,
                          loraHeartbeatAttempts(bs_airtime.budget_ms));
        tracked_rockets[pick].last_hb_ms = now;
        last_heartbeat_tx_ms = now;
        return;
    }

    // Only heartbeat when we've recently heard the rocket.  If rocket has
    // gone silent, recovery will engage and ramp through rendezvous/scan;
    // beating into the void during that is just wasted airtime.
    if (last_packet_ms == 0)                                  return;
    if ((now - last_packet_ms) > HEARTBEAT_RX_FRESH_MS)       return;
    if ((now - last_heartbeat_tx_ms) < bsHeartbeatIntervalMs()) return;
    if (!bsHeartbeatAirtimeOk(now)) return;

    buildUplinkPacket(LORA_CMD_HEARTBEAT, nullptr, 0,
                      /* target_rid = broadcast */ 0xFF,
                      /* retries */ loraHeartbeatAttempts(bs_airtime.budget_ms));
    last_heartbeat_tx_ms = now;
}

// ==========================================================================
// SECTION: Coordinated noise scan and channel set
// ==========================================================================
// On BLE cmd 60 we run a 5-pass noise scan (max-RSSI accumulation per
// channel) instead of a single sweep, so an intermittent jammer that
// only fires every couple of seconds is more likely to be captured.
// When all passes complete, we ship the accumulated grid to the iOS app
// (preserving the existing single-result protocol), run the channel-set
// analyzer locally, persist the result to NVS, and push it to the
// rocket via LORA_CMD_CHANNEL_SET.

static constexpr uint8_t LORA_NOISE_SCAN_PASSES = 5;

static int8_t   scan_peak_rssi_[TR_LoRa_Comms::SCAN_MAX_SAMPLES] = {0};
static size_t   scan_peak_count_ = 0;
static float    scan_peak_start_mhz_ = 0.0f;
static float    scan_peak_step_khz_  = 0.0f;
// scan_passes_remaining_ is declared near the top of the file so
// serviceHeartbeat() can read it.
// Set true after a multi-pass scan completes; used by the cmd-10
// commit path to re-push the channel-set selection (the original
// post-scan push gets clobbered when the iOS app's auto-channel-select
// queues cmd 10 immediately after seeing scan results).
static bool     scan_results_valid_ = false;

// Bumps each time this base station's channel list changes (a scan, the NVS
// load at boot, a bandwidth change): a rocket heard on the ground whose
// TrackedRocket::chset_sent_gen is older is sent the list (bs_boot_scan.h).
static uint32_t chset_gen_ = 0;

// The boot scan (bs_boot_scan.h): once per power-on, before any rocket is
// heard.  PENDING asks bs_boot_scan::decide on every loop pass; RUNNING is the
// five-pass noise scan; DONE is final (it ran, or a rule skipped it).
enum class BootScanState : uint8_t { PENDING, RUNNING, DONE };
static BootScanState boot_scan_state_            = BootScanState::PENDING;
static bool          boot_scan_unexpected_reset_ = false;    // setup_bs, from esp_reset_reason()
static bool          boot_scan_power_on_         = true;     // setup_bs: ESP_RST_POWERON
static const char*   boot_scan_wait_logged_      = nullptr;  // the Wait reason last printed

// Held across passes so subsequent calls re-use the same parameters.
static float    scan_param_start_mhz_ = 0.0f;
static float    scan_param_stop_mhz_  = 0.0f;
static uint16_t scan_param_step_khz_  = 0;
static uint16_t scan_param_dwell_ms_  = 0;

// ----------------------------------------------------------------------------
// Coordinated hop pause for in-flight scan (#90)
// ----------------------------------------------------------------------------
// When a BLE cmd 60 arrives while we're already following a hopping rocket
// (hop_active_ == true), running the scan directly would silence the link
// for ~9 s and trip the rocket's hop fallback.  Instead, we ask the rocket
// to park on lora_freq_mhz for a known window via cmd 16, then run the
// scan + push cmd 15 inside that window, then both sides re-bootstrap hop.
//
// State flow:
//   IDLE          → AWAITING_PAUSE  (cmd 16 queued; wait for retries done)
//   AWAITING_PAUSE → SCANNING       (reconfigure to lora_freq_mhz, kick scan)
//   SCANNING       → PUSHING_CHSET  (scan finalized, cmd 15 queued)
//   PUSHING_CHSET  → RESUMING       (cmd 15 retries done)
//   RESUMING       → IDLE           (rocket bootstrap RX, or timeout)
enum class CoordScanState : uint8_t {
    IDLE,
    AWAITING_PAUSE,
    SCANNING,
    PUSHING_CHSET,
    RESUMING,
};

static CoordScanState coord_scan_state_       = CoordScanState::IDLE;
static uint32_t       coord_scan_phase_ms_    = 0;
static uint32_t       coord_scan_resume_anchor_ms_ = 0;  // hop_last_rx_ms_ snapshot at RESUMING entry
// Stored scan params so we can re-issue startNoiseScan() after the pause is acked.
static float    coord_scan_start_mhz_ = 0.0f;
static float    coord_scan_stop_mhz_  = 0.0f;
static uint16_t coord_scan_step_khz_  = 0;
static uint16_t coord_scan_dwell_ms_  = 0;

// After cmd 16 retries finish, give the rocket a moment to actually swap
// to lora_freq_mhz before we reconfigure the BS radio.
static constexpr uint32_t COORD_SCAN_PAUSE_GRACE_MS  = 500;
// If the rocket never resumes hopping after we push cmd 15, give up so
// the normal silence/recovery machinery can take over.
static constexpr uint32_t COORD_SCAN_RESUMING_MAX_MS = 5000;
// #570: SCANNING-state budget — the driver scan's own worst case at the
// stored params (steps × (dwell + 250 ms/step of loop-pacing margin) + 5 s
// slack, matching the #567 in-driver backstop sizing), so a healthy slow
// scan can never trip it. Guards the coordinated-scan machine against a
// scan that finishes with nothing pushable (see the SCANNING case).
static uint32_t coordScanScanningBudgetMs()
{
    if (coord_scan_step_khz_ == 0) return 30000u;  // defensive; startScan rejects 0
    const uint32_t steps = (uint32_t)(((coord_scan_stop_mhz_ - coord_scan_start_mhz_) * 1000.0f)
                                      / (float)coord_scan_step_khz_) + 1u;
    return steps * (uint32_t)(coord_scan_dwell_ms_ + 250u) + 5000u;
}

// Slack on top of the computed scan + cmd 15 retry budget so the rocket's
// pause comfortably outlasts our work window.
// #150 Seam B finding: the rocket's pause clock starts at cmd-16 RECEIPT,
// but the BS only starts spending the budget once it has confirmed the
// park (~2 s later: remaining cmd-16 retries + grace).  With 2 s of slack
// the cmd-15 mask push landed exactly at the rocket's resume deadline and
// collided with its resume bootstraps (half-duplex), costing ~46 s of
// fallback healing after every mid-hop scan.  5 s absorbs the start
// latency + the push train with margin; the rocket-side cap is 60 s.
static constexpr uint32_t COORD_SCAN_PAUSE_SLACK_MS  = 5000;
// "Recent enough" window for treating a non-hop_active_ rocket as still
// in a hop state (#90).  A packet within this window showing PRELAUNCH
// or INFLIGHT means the rocket is conceptually hopping (possibly
// bootstrapping or visiting rendezvous) and a direct scan would still
// drop the link — so route through the coordinated-pause path.  Sized
// to match RECOVERY_SILENCE_MS (10 s): beyond that the recovery layer
// has already taken over and we don't presume anything.
static constexpr uint32_t COORD_HOP_RECENT_MS        = 10000;

// Persist channel-set selection to NVS.  Skip-mask is keyed off the BW
// it was generated for so a later cmd-10 BW change invalidates it
// cleanly (loadChannelSetFromNvs detects mismatch and clears).
// Rendezvous freq is no longer persisted — see #105 / LORA_NVS_SCHEMA_VERSION
// v3 in RocketComputerTypes.h.
static void saveChannelSetToNvs(const LoRaChannelSetSelection& sel,
                                float bw_khz)
{
    Preferences p;
    if (!p.begin("lora", false)) return;
    p.putUChar("chset_n", sel.n_channels);
    p.putFloat("chset_bw", bw_khz);
    const size_t bytes_used = (sel.n_channels + 7) / 8;
    p.putBytes("chset_mask", sel.skip_mask, bytes_used);
    p.end();
}

// Restore channel-set selection from NVS.  If the stored BW doesn't
// match the active operating BW, the skip-mask is treated as stale and
// the runtime state is reset to "no skips".  Rendezvous freq is no
// longer NVS-stored (#105) — it's a compile-time constant.
static void loadChannelSetFromNvs()
{
    Preferences p;
    if (!p.begin("lora", true)) return;
    const uint8_t n_stored  = p.getUChar("chset_n", 0);
    const float   bw_stored = p.getFloat("chset_bw", 0.0f);
    if (n_stored > 0 && bw_stored > 0.0f && bw_stored == lora_bw_khz)
    {
        const size_t bytes_used = (n_stored + 7) / 8;
        size_t got = p.getBytes("chset_mask", skip_mask_, bytes_used);
        if (got == bytes_used)
        {
            skip_mask_n_        = n_stored;
            channel_set_bw_khz_ = bw_stored;
            chset_gen_++;   // rockets heard on the ground get it (bs_boot_scan.h)
        }
    }
    else
    {
        skip_mask_n_        = 0;
        channel_set_bw_khz_ = 0.0f;
        for (size_t i = 0; i < LORA_SKIP_MASK_MAX_BYTES; i++) skip_mask_[i] = 0;
    }
    p.end();
}

// Clear stored skip-mask — called on cmd-10 BW change so the rocket
// doesn't follow a stale skip-mask sized for the previous BW.
static void invalidateSkipMaskForBwChange()
{
    skip_mask_n_        = 0;
    channel_set_bw_khz_ = 0.0f;
    chset_gen_++;
    for (size_t i = 0; i < LORA_SKIP_MASK_MAX_BYTES; i++) skip_mask_[i] = 0;
    Preferences p;
    if (p.begin("lora", false))
    {
        p.remove("chset_n");
        p.remove("chset_bw");
        p.remove("chset_mask");
        p.end();
    }
    ESP_LOGI(TAG, "[CHSET] BW changed — skip-mask invalidated");
}

// Queue LORA_CMD_CHANNEL_SET with this base station's list, to one rocket or
// to every rocket (0xFF).  Wire format: [bw:f4][n:u1][mask: ceil(n/8)].
// Rendezvous freq used to lead this payload but is now hardcoded on both
// sides (#105) — see loraRendezvousMHz() (the region's).
static bool queueChannelSetPush(uint8_t target_rid)
{
    if (skip_mask_n_ == 0) return false;
    const size_t bytes_used = (skip_mask_n_ + 7) / 8;
    uint8_t payload[40] = {0};
    size_t  off = 0;
    memcpy(payload + off, &channel_set_bw_khz_, 4); off += 4;
    payload[off++] = skip_mask_n_;
    for (size_t i = 0; i < bytes_used; i++) payload[off++] = skip_mask_[i];
    return buildUplinkPacket(LORA_CMD_CHANNEL_SET, payload, off, target_rid,
                             /*retries=*/config::UPLINK_RETRIES);
}

// Adopt a freshly computed selection: runtime state, NVS, and a new list
// generation, so each rocket heard on the ground is sent it.
static void adoptChannelSet(const LoRaChannelSetSelection& sel, float bw_khz)
{
    skip_mask_n_        = sel.n_channels;
    channel_set_bw_khz_ = bw_khz;
    const size_t bytes_used = (sel.n_channels + 7) / 8;
    for (size_t i = 0; i < LORA_SKIP_MASK_MAX_BYTES; i++) skip_mask_[i] = 0;
    for (size_t i = 0; i < bytes_used; i++) skip_mask_[i] = sel.skip_mask[i];
    chset_gen_++;

    saveChannelSetToNvs(sel, bw_khz);

    // Count active for the log so user sees how many channels survived
    uint8_t active = 0;
    for (uint8_t i = 0; i < sel.n_channels; i++)
        if (!loraSkipMaskTest(sel.skip_mask, i)) active++;
    ESP_LOGI(TAG, "[CHSET] %u/%u channels active at BW=%.0f kHz (min FCC floor %u)",
             (unsigned)active,
             (unsigned)sel.n_channels, (double)bw_khz,
             (unsigned)loraFhssMinChannels(bw_khz));
}

// Apply a freshly computed selection to runtime state and queue a push
// to every rocket so their NVS + runtime mirror ours.
static void applyAndPushChannelSet(const LoRaChannelSetSelection& sel,
                                    float bw_khz)
{
    adoptChannelSet(sel, bw_khz);
    ESP_LOGI(TAG, "[CHSET] Pushing the list to every rocket");
    (void)queueChannelSetPush(/*target_rid=*/0xFF);
}

// Called on a fresh BLE cmd-60 to start the multi-pass scan sequence.
// Returns true if the first pass started successfully.
static bool startNoiseScan(float start_mhz, float stop_mhz,
                            uint16_t step_khz, uint16_t dwell_ms)
{
    if (scan_passes_remaining_ != 0) return false;  // already scanning

    scan_param_start_mhz_  = start_mhz;
    scan_param_stop_mhz_   = stop_mhz;
    scan_param_step_khz_   = step_khz;
    scan_param_dwell_ms_   = dwell_ms;
    scan_peak_count_       = 0;  // signals "first pass, copy not max"
    scan_results_valid_    = false;  // becomes true on finalize
    for (size_t i = 0; i < TR_LoRa_Comms::SCAN_MAX_SAMPLES; i++)
        scan_peak_rssi_[i] = INT8_MIN;

    if (!lora_comms.startScan(start_mhz, stop_mhz, step_khz, dwell_ms))
        return false;

    scan_passes_remaining_ = LORA_NOISE_SCAN_PASSES;
    scan_started_ms_  = millis();
    scan_expected_ms_ = bs_boot_scan::expectedMs(start_mhz, stop_mhz, step_khz, dwell_ms,
                                                 LORA_NOISE_SCAN_PASSES);
    ESP_LOGI(TAG, "[CHSET] Noise scan started: %u passes × %u ms dwell, %.1f..%.1f MHz",
             (unsigned)LORA_NOISE_SCAN_PASSES, (unsigned)dwell_ms,
             (double)start_mhz, (double)stop_mhz);
    return true;
}

// Merge the just-completed pass's samples into scan_peak_rssi_[] (max).
// On the first pass we also capture the geometry (start_mhz, step_khz)
// for the analyzer.  Returns true if more passes are needed.
static bool absorbScanPass()
{
    const auto* samples = lora_comms.getScanSamples();
    const size_t n = lora_comms.getScanSampleCount();

    if (scan_peak_count_ == 0)
    {
        scan_peak_start_mhz_ = lora_comms.getScanStartMHz();
        scan_peak_step_khz_  = lora_comms.getScanStepKHz();
        scan_peak_count_     = (n > TR_LoRa_Comms::SCAN_MAX_SAMPLES)
                                ? TR_LoRa_Comms::SCAN_MAX_SAMPLES : n;
        for (size_t i = 0; i < scan_peak_count_; i++)
            scan_peak_rssi_[i] = samples[i].rssi_dbm;
    }
    else
    {
        const size_t cap = (n < scan_peak_count_) ? n : scan_peak_count_;
        for (size_t i = 0; i < cap; i++)
            if (samples[i].rssi_dbm > scan_peak_rssi_[i])
                scan_peak_rssi_[i] = samples[i].rssi_dbm;
    }
    lora_comms.consumeScanDone();
    return (--scan_passes_remaining_) > 0;
}

// The channel-set analyzer over the most recent scan grid at `lora_bw_khz`,
// without a push: the boot scan adopts its list this way (finalizeNoiseScan).
static bool selectFromCachedScan(LoRaChannelSetSelection* sel)
{
    if (!scan_results_valid_ || scan_peak_count_ == 0) return false;

    float scan_freqs[TR_LoRa_Comms::SCAN_MAX_SAMPLES];
    for (size_t i = 0; i < scan_peak_count_; i++)
    {
        scan_freqs[i] = scan_peak_start_mhz_
                        + (scan_peak_step_khz_ * (float)i) / 1000.0f;
    }
    loraSelectChannelSet(scan_freqs, scan_peak_rssi_, scan_peak_count_,
                          lora_bw_khz, sel);
    return true;
}

// Re-run the channel-set analyzer over the most recent scan grid using
// `lora_bw_khz` (whatever it is right now), then push to the rocket.
// Used by both finalizeNoiseScan() and the cmd-10 commit path — the
// latter to re-push after the auto-select cmd-10 race clobbered the
// initial cmd-15 in the uplink queue.
static void analyzeAndPushFromCachedScan()
{
    if (!scan_results_valid_ || scan_peak_count_ == 0) return;

    float scan_freqs[TR_LoRa_Comms::SCAN_MAX_SAMPLES];
    for (size_t i = 0; i < scan_peak_count_; i++)
    {
        scan_freqs[i] = scan_peak_start_mhz_
                        + (scan_peak_step_khz_ * (float)i) / 1000.0f;
    }
    LoRaChannelSetSelection sel{};
    loraSelectChannelSet(scan_freqs, scan_peak_rssi_, scan_peak_count_,
                          lora_bw_khz, &sel);
    applyAndPushChannelSet(sel, lora_bw_khz);
}

// Re-push the channel set this BS hops on — used by the mask-drift
// auto-recovery (#105 follow-up) when a rocket's announced next channel
// doesn't match this BS's order.  No re-analysis and nothing adopted or
// saved here: it delivers what effectiveHopMask() already uses.  That is
// the BS's own mask when it holds one for this table, else every channel
// active (bs_hop_follow::packDriftChannelSet), so a rocket that kept a mask
// from another BS drops it.  Before the hop bench of 2026-12-11 a BS with no
// mask of its own pushed nothing, and a rocket with a stale mask (67 of 69
// channels) kept an order that differed from the BS's until it rebooted.
static void pushDriftChannelSet()
{
    const uint8_t table_n   = loraChannelCount(lora_bw_khz);
    const bool    own_valid = (skip_mask_n_ == table_n &&
                               channel_set_bw_khz_ == lora_bw_khz);
    uint8_t payload[5 + LORA_SKIP_MASK_MAX_BYTES] = {0};
    const size_t len = bs_hop_follow::packDriftChannelSet(payload, lora_bw_khz, table_n,
                                                          own_valid, skip_mask_);
    ESP_LOGI(TAG, "[CHSET] Re-pushing cmd 15: %s, %u channels at BW=%.0f kHz",
             own_valid ? "own mask" : "all channels active",
             (unsigned)table_n, (double)lora_bw_khz);
    buildUplinkPacket(LORA_CMD_CHANNEL_SET, payload, len, /*target_rid=*/0xFF,
                      /*retries=*/config::UPLINK_RETRIES);
}

// Mask-drift auto-recovery service (#105 follow-up).  Watches the flag
// set by the hop RX path and re-pushes cmd 15 when the radio state is
// quiet enough to do so safely.  Cooldown prevents spam if drift
// persists across multiple packets.
static void serviceMaskDriftRepush()
{
    if (!chset_drift_repush_pending) return;
    // Only push when nothing else is using the radio for TX.
    if (uplinkBusy())                          return;
    if (lora_txn_state != LoRaTxnState::IDLE)  return;
    if (recovery_state != RecoveryState::IDLE) return;
    // Cooldown: don't re-push more than once every CHSET_DRIFT_REPUSH_COOLDOWN_MS.
    // First-ever push (last_ms_=0) bypasses the cooldown.
    const uint32_t now = millis();
    if (chset_drift_repush_last_ms_ != 0 &&
        (now - chset_drift_repush_last_ms_) < CHSET_DRIFT_REPUSH_COOLDOWN_MS)
    {
        // Cooldown active; clear the flag so we don't spin checking.
        // Next drift event after the cooldown will set it again.
        chset_drift_repush_pending = false;
        return;
    }
    // A BS with no mask of its own pushes every channel active (see
    // pushDriftChannelSet): the drift is then a rocket's stale mask.
    chset_drift_repush_pending = false;
    chset_drift_repush_last_ms_ = now;
    chset_drift_repush_count++;
    ESP_LOGI(TAG, "[CHSET] Mask drift detected — re-pushing cmd 15 (count=%lu)",
             (unsigned long)chset_drift_repush_count);
    pushDriftChannelSet();
}

// Hop-mode resync (#150).  Consumes the evidence flag set by the hop RX
// path (see the streak/direction rules at the state definitions) and
// re-uplinks cmd 17 with the BS's current link mode so a rocket that
// rebooted or missed the change converges back.  Same radio-idle gating
// and cooldown pattern as serviceMaskDriftRepush.
static void serviceHopModeResync()
{
    if (!hop_mode_resync_pending) return;
    if (uplinkBusy())                          return;
    if (lora_txn_state != LoRaTxnState::IDLE)  return;
    if (recovery_state != RecoveryState::IDLE) return;
    const uint32_t now = millis();
    if (hop_mode_resync_last_ms_ != 0 &&
        (now - hop_mode_resync_last_ms_) < HOP_MODE_RESYNC_COOLDOWN_MS)
    {
        // Cooldown active; clear so we don't spin.  Fresh evidence after
        // the cooldown re-arms it.
        hop_mode_resync_pending = false;
        return;
    }
    hop_mode_resync_pending   = false;
    hopMismatchResetAll();
    hop_mode_resync_last_ms_  = now;
    hop_mode_resync_count_++;
    const uint8_t desired = lora_hop_disabled ? 1 : 0;
    ESP_LOGW(TAG, "[HOP] Mode mismatch evidence — re-pushing cmd 17 (%s, count=%lu)",
             lora_hop_disabled ? "disable" : "enable",
             (unsigned long)hop_mode_resync_count_);
    if (!lora_hop_disabled)
    {
        // #150: same heartbeat hold as the BLE enable path — the resync
        // enable also triggers a deferred bootstrap on the rocket.
        heartbeat_hold_until_ms = millis() + HEARTBEAT_HOLD_AFTER_ENABLE_MS;
    }
    buildUplinkPacket(LORA_CMD_SET_HOP_DISABLED, &desired, 1);
}

// #150 (review): completes a graceful hop disable — see the cmd-17 BLE
// handler.  The uplink retries were queued while we kept following the
// hop so they'd go out on the channel the rocket is listening on; once
// they drain (or the deadline passes) commit the mode locally.
static void serviceHopDisableDrain()
{
    if (hop_disable_drain_deadline_ms == 0) return;
    if (uplinkBusy() &&
        (int32_t)(millis() - hop_disable_drain_deadline_ms) < 0) return;
    hop_disable_drain_deadline_ms = 0;
    lora_hop_disabled = true;
    prefs.begin("lora", false);
    prefs.putUChar("hopdis", 1);
    prefs.end();
    hop_needs_retune_ = true;   // serviceHopRx returns the radio to lora_freq_mhz
    hopMismatchResetAll();
    ESP_LOGI(TAG, "[BLE->UPLINK] Hop disable: drain complete — fixed mode");
    sendCurrentConfig();
}

// All passes done.  Ship results to BLE (preserving the existing
// single-result protocol so the iOS app doesn't need to change), then
// dispatch to either the auto-acquire single-channel picker (#136) or
// the skip-mask push for the hopping path (#150: user-selectable, gated
// off by default).
static void finalizeNoiseScan()
{
    ble_app.sendScanResults(scan_peak_start_mhz_, scan_peak_step_khz_,
                            scan_peak_rssi_, (uint8_t)scan_peak_count_);
    scan_results_valid_ = true;

    // #136: when our auto-acquire flow kicked off this scan, the
    // post-scan action is "pick one channel + cmd-10 move", not
    // "compute skip-mask + cmd-15 push".  Any other scan (BLE cmd 60,
    // coordinated scan) falls through to the existing skip-mask path.
    if (auto_acquire_state == AutoAcquireState::SCANNING)
    {
        autoAcquireOnScanFinalize();
    }
    else if (boot_scan_state_ == BootScanState::RUNNING)
    {
        // The boot scan ran before any rocket was heard, so a broadcast would
        // reach no one: adopt the list, and each rocket heard on the ground
        // is sent it (bs_boot_scan::listPushDue in the RX path).
        boot_scan_state_ = BootScanState::DONE;
        LoRaChannelSetSelection sel{};
        if (selectFromCachedScan(&sel)) adoptChannelSet(sel, lora_bw_khz);
        ESP_LOGI(TAG, "[SCAN] Boot scan done after %lu ms: carrying on, listening for "
                      "rockets (each one heard on the ground gets the list)",
                 (unsigned long)(millis() - scan_started_ms_));
    }
    else
    {
        analyzeAndPushFromCachedScan();
    }
}

// Compute the cmd 16 pause duration (ms) for a coordinated scan.  Sized
// to comfortably cover scan + cmd 15 retries + slack, and capped to the
// rocket-side max so a too-large value doesn't silently get truncated
// to a different value than we accounted for.
static uint16_t computeCoordPauseMs(float start_mhz, float stop_mhz,
                                     uint16_t step_khz, uint16_t dwell_ms)
{
    if (step_khz == 0 || stop_mhz <= start_mhz) return LORA_HOP_PAUSE_MAX_MS;
    const uint32_t span_khz   = (uint32_t)((stop_mhz - start_mhz) * 1000.0f);
    const uint32_t channels   = span_khz / step_khz + 1;
    const uint32_t scan_ms    = (uint32_t)LORA_NOISE_SCAN_PASSES * channels
                                * (uint32_t)dwell_ms;
    const uint32_t cmd15_ms   = (uint32_t)config::UPLINK_RETRIES
                                * (uint32_t)config::UPLINK_RETRY_INTERVAL_MS;
    uint32_t total = scan_ms + cmd15_ms + COORD_SCAN_PAUSE_GRACE_MS
                     + COORD_SCAN_PAUSE_SLACK_MS;
    if (total > LORA_HOP_PAUSE_MAX_MS) total = LORA_HOP_PAUSE_MAX_MS;
    return (uint16_t)total;
}

// Kick off a coordinated scan: queue cmd 16 to the rocket and stash the
// scan params for use once retries finish.  Caller has already verified
// hop_active_ and that no coordinated scan is in progress.
static void startCoordinatedScan(float start_mhz, float stop_mhz,
                                  uint16_t step_khz, uint16_t dwell_ms)
{
    coord_scan_start_mhz_ = start_mhz;
    coord_scan_stop_mhz_  = stop_mhz;
    coord_scan_step_khz_  = step_khz;
    coord_scan_dwell_ms_  = dwell_ms;

    const uint16_t pause_ms = computeCoordPauseMs(start_mhz, stop_mhz,
                                                   step_khz, dwell_ms);
    uint8_t payload[2];
    memcpy(payload, &pause_ms, 2);
    buildUplinkPacket(LORA_CMD_HOP_PAUSE, payload, 2,
                      /*target_rid=*/0xFF, config::UPLINK_RETRIES);
    coord_scan_state_    = CoordScanState::AWAITING_PAUSE;
    coord_scan_phase_ms_ = millis();
    ESP_LOGI(TAG, "[CHSET] Coordinated scan start: pausing rocket for %u ms "
                  "(scan range %.1f..%.1f MHz, %u kHz, %u ms dwell)",
             (unsigned)pause_ms, (double)start_mhz, (double)stop_mhz,
             (unsigned)step_khz, (unsigned)dwell_ms);
}

// Drive the coordinated-scan state machine.  Called every loop iteration
// before the scan-done detection so that AWAITING_PAUSE → SCANNING can
// kick off a fresh scan in the same iteration where it transitions.
static void serviceCoordinatedScan()
{
    if (coord_scan_state_ == CoordScanState::IDLE) return;

    const uint32_t now = millis();
    switch (coord_scan_state_)
    {
        case CoordScanState::IDLE: return;
        case CoordScanState::AWAITING_PAUSE:
        {
            // Cmd 16 retries still going — push out the grace anchor so
            // we wait COORD_SCAN_PAUSE_GRACE_MS after the *last* retry,
            // not after we queued the command.
            if (uplinkBusy())
            {
                coord_scan_phase_ms_ = now;
                return;
            }
            if ((now - coord_scan_phase_ms_) < COORD_SCAN_PAUSE_GRACE_MS) return;

            // Cmd 16 has been pushed (8 retries / ~800 ms).  We don't
            // get an explicit ack — the rocket pause is fire-and-forget.
            // Reconfigure the BS radio to lora_freq_mhz so we (a) can
            // verify the rocket is actually parked there, and (b) the
            // scan starts from a known frequency.
            if (!lora_comms.reconfigure(lora_freq_mhz, lora_sf, lora_bw_khz,
                                         lora_cr, lora_tx_power))
            {
                ESP_LOGE(TAG, "[CHSET] Coord scan: reconfigure to %.2f MHz failed — abandoning",
                         (double)lora_freq_mhz);
                coord_scan_state_ = CoordScanState::IDLE;
                return;
            }
            (void)lora_comms.startReceive();
            // The radio is on lora_freq_mhz now, and every rocket that took
            // cmd 16 waits there through its pause: they keep their schedule
            // positions (the rocket counts periods through a pause), and the
            // cmd-15 push after the scan goes on lora_freq_mhz to all of them.
            bs_rx_ch_ = bs_hop_follow::kHome;
            for (int i = 0; i < MAX_TRACKED_ROCKETS; i++)
            {
                if (tracked_rockets[i].hop.mode == bs_hop_follow::Mode::Hopping)
                    tracked_rockets[i].hop.off_schedule = true;
            }

            if (!startNoiseScan(coord_scan_start_mhz_, coord_scan_stop_mhz_,
                                 coord_scan_step_khz_, coord_scan_dwell_ms_))
            {
                ESP_LOGE(TAG, "[CHSET] Coord scan: startNoiseScan failed — abandoning");
                coord_scan_state_ = CoordScanState::IDLE;
                return;
            }
            coord_scan_state_    = CoordScanState::SCANNING;
            coord_scan_phase_ms_ = now;
            ESP_LOGI(TAG, "[CHSET] Coord scan: rocket should be parked, scan started");
            break;
        }
        case CoordScanState::SCANNING:
        {
            // finalizeNoiseScan() runs from the existing scan-done path
            // and (a) sets scan_results_valid_ = true, (b) queues cmd 15
            // via applyAndPushChannelSet().  Either signal works as a
            // transition trigger; combining them is most precise.
            if (scan_results_valid_ && uplinkBusy())
            {
                coord_scan_state_    = CoordScanState::PUSHING_CHSET;
                coord_scan_phase_ms_ = now;
            }
            // #570: this state had NO timeout — the only exit needed BOTH a
            // valid scan AND a queued cmd 15. A zero-sample pass (quiet /
            // wedged radio: analyzeAndPushFromCachedScan early-returns, no
            // cmd 15) or a RejectedFull cmd 15 left it stuck in SCANNING
            // forever, which suppresses the hop-silence fallback and rejects
            // every future scan until reboot. Budget = the driver scan's own
            // worst case (steps × (dwell+250 ms) + 5 s, the #567 sizing) so
            // it can never fire on a healthy slow scan; on expiry drop to
            // IDLE and let the normal recovery machinery take over.
            else if ((now - coord_scan_phase_ms_) > coordScanScanningBudgetMs())
            {
                ESP_LOGW(TAG, "[CHSET] Coord scan: no pushable result within "
                              "%lu ms (empty scan or cmd-15 not queued) — "
                              "abandoning to normal recovery",
                         (unsigned long)coordScanScanningBudgetMs());
                coord_scan_state_ = CoordScanState::IDLE;
            }
            break;
        }
        case CoordScanState::PUSHING_CHSET:
        {
            if (uplinkBusy()) return;  // cmd 15 retries still going
            // Cmd 15 has been delivered (or all retries exhausted).
            // Rocket should resume hopping when its pause deadline hits.
            // Snapshot hop_last_rx_ms_ so we can detect a fresh RX.
            coord_scan_resume_anchor_ms_ = hop_last_rx_ms_;
            coord_scan_state_            = CoordScanState::RESUMING;
            coord_scan_phase_ms_         = now;
            ESP_LOGI(TAG, "[CHSET] Coord scan: cmd 15 pushed, awaiting rocket hop resume");
            break;
        }
        case CoordScanState::RESUMING:
        {
            // The rocket-side pause expires and a bootstrap packet hits
            // us on lora_freq_mhz.  The existing RX path adopts the new
            // hop_idx_ and sets hop_active_ + hop_last_rx_ms_.  Detect
            // either: a fresh RX (anchor changed) or a timeout.
            if (hop_last_rx_ms_ != coord_scan_resume_anchor_ms_)
            {
                ESP_LOGI(TAG, "[CHSET] Coord scan complete — hop resumed");
                coord_scan_state_ = CoordScanState::IDLE;
            }
            else if ((now - coord_scan_phase_ms_) > COORD_SCAN_RESUMING_MAX_MS)
            {
                ESP_LOGW(TAG, "[CHSET] Coord scan: rocket did not resume hop within %u ms — "
                              "letting normal recovery take over",
                         (unsigned)COORD_SCAN_RESUMING_MAX_MS);
                coord_scan_state_ = CoordScanState::IDLE;
            }
            break;
        }
    }
}

// ----------------------------------------------------------------------------
// Auto-acquire + auto-scan (#136)
// ----------------------------------------------------------------------------
// Every BS power cycle starts on its LoRa region's rendezvous.  Once we
// confirm the rocket is alive on that channel (one RX is enough; the
// rocket beacons at ~2 Hz on the ground), we run a 902..928 MHz noise
// scan, pick the single quietest channel, and drive the existing cmd-10
// transactional reconfigure to move the rocket onto it.  The txn's
// verify/rollback semantics naturally fall back to rendezvous if the
// rocket doesn't follow — exactly the handshake/ack-with-fallback the
// issue calls for.
//
// Why wait for an RX before scanning?  Running the scan immediately on
// boot would race the rocket's own boot.  If the rocket isn't up yet we
// move to a channel it can't hear cmd-10 on, the txn times out and we
// roll back, and we've burned 14 s for no reason.  Acquiring first means
// every scan we run results in a real move (or stays put because the
// rendezvous is already the quietest channel).
//
// One-shot per power cycle.  Re-runs require a BS reboot — keeps the
// behaviour predictable on the bench and means we never drop the link
// mid-flight to chase a different channel.
//
// Enum + auto_acquire_state are forward-declared near the top so
// finalizeNoiseScan() can branch on them; values:
//   AWAITING_ROCKET → No packet seen yet; just listening on rendezvous
//   GRACE_DELAY     → First packet seen; brief settle before we scan
//   SCANNING        → startNoiseScan() running — finalize will dispatch
//   COMMITTING      → cmd-10 transaction in flight — wait for IDLE
//   DONE            → Settled (committed or rolled back); inert
static uint32_t auto_acquire_grace_start_ms = 0;
// Brief settle window after first RX so the rocket has a moment to
// stabilize its beacon cadence and we aren't tearing down the link
// halfway through its first packet.  Short enough to feel responsive,
// long enough to avoid colliding with an in-flight uplink retry.
static constexpr uint32_t AUTO_ACQUIRE_GRACE_MS = 750;
// Scan parameters — matches what the iOS Frequency Scan view used to
// send via BLE cmd 60.  Wide enough to cover the entire US ISM band,
// fine enough that every BW=250 channel has a sample within ±250 kHz.
static constexpr float    AUTO_ACQUIRE_SCAN_START_MHZ = LORA_BAND_LO_MHZ;
static constexpr float    AUTO_ACQUIRE_SCAN_STOP_MHZ  = LORA_BAND_HI_MHZ;
static constexpr uint16_t AUTO_ACQUIRE_SCAN_STEP_KHZ  = 500;
static constexpr uint16_t AUTO_ACQUIRE_SCAN_DWELL_MS  = 30;

// ==========================================================================
// SECTION: Auto-acquire
// ==========================================================================
// Called from finalizeNoiseScan() when the auto-acquire scan completes.
// Walks the scan grid, picks the quietest channel snapped to the BW
// table, and hands off to the existing cmd-10 transaction.  If the
// quietest channel is the rendezvous we're already on, short-circuit
// to DONE rather than burning a verify window on a no-op move.
static void autoAcquireOnScanFinalize()
{
    if (scan_peak_count_ == 0)
    {
        ESP_LOGW(TAG, "[AUTO] Scan finalized with no samples — staying on %.2f MHz",
                 (double)lora_freq_mhz);
        auto_acquire_state = AutoAcquireState::DONE;
        return;
    }

    float scan_freqs[TR_LoRa_Comms::SCAN_MAX_SAMPLES];
    for (size_t i = 0; i < scan_peak_count_; i++)
    {
        scan_freqs[i] = scan_peak_start_mhz_
                        + (scan_peak_step_khz_ * (float)i) / 1000.0f;
    }
    const float quietest = loraPickQuietestChannelMHz(
        scan_freqs, scan_peak_rssi_, scan_peak_count_, lora_bw_khz);

    // No-op move detection.  loraChannelMHz() returns multiples of the
    // BW spacing offset from LORA_BAND_LO_MHZ + bw/2, so equality here
    // is exact in principle, but compare with a tolerance well below the
    // channel spacing just to be safe against float quirks.
    if (fabsf(quietest - lora_freq_mhz) < 0.05f)
    {
        ESP_LOGI(TAG, "[AUTO] Rendezvous %.2f MHz is already the quietest — staying put",
                 (double)lora_freq_mhz);
        auto_acquire_state = AutoAcquireState::DONE;
        return;
    }

    if (startLoRaTransaction(quietest, lora_bw_khz, lora_sf, lora_cr, lora_tx_power))
    {
        auto_acquire_state = AutoAcquireState::COMMITTING;
        ESP_LOGI(TAG, "[AUTO] Scan done — moving rocket to %.2f MHz (was %.2f MHz)",
                 (double)quietest, (double)lora_freq_mhz);
    }
    else
    {
        // startLoRaTransaction refuses if freq is locked for flight or a
        // txn is already in progress.  Neither is expected this early in
        // a power cycle, but if it happens we just stay on rendezvous.
        ESP_LOGW(TAG, "[AUTO] startLoRaTransaction refused — staying on %.2f MHz",
                 (double)lora_freq_mhz);
        auto_acquire_state = AutoAcquireState::DONE;
    }
}

// Drive the auto-acquire state machine.  Called every loop iteration.
// Cheap when in AWAITING_ROCKET / DONE — most calls are a single switch.
//
// #136 v2: scan-and-move was removed.  The whole point of the issue is to
// stay on the hardcoded rendezvous (915 MHz SF8 BW250) for the duration
// of the test so we can measure raw link performance.  Picking a
// "quieter" channel and moving via cmd 10 adds a fragile transaction
// where any cmd-10 loss makes the BS roll back to 915 — which is
// exactly the no-op we'd have wanted in the first place.  Field-tested
// on 2026-05-11: the BS picked 923.5, the OC didn't follow, BS rolled
// back, and the user (rightly) flagged the BS as no longer "on a
// single frequency".
//
// State machine now just waits for first RX and declares success.
// #150 decision (2026-07-15): the scan-and-move pathway stays retired
// even with hopping re-enabled — hopping starts over the FULL channel
// set (trivially satisfies the FCC floor) and the operator's manual
// Frequency Scan pushes an optional skip-mask via cmd 15 instead.  The
// scan helpers (autoAcquireOnScanFinalize, AUTO_ACQUIRE_SCAN_*) remain
// in source only as dead code; delete them if they rot.
static void serviceAutoAcquire()
{
    if (auto_acquire_state == AutoAcquireState::DONE) return;

    // Only the AWAITING_ROCKET state is reachable now; the rest of the
    // enum is dead-code preserved for #150's follow-up.  Belt-and-braces:
    // if anything ever leaves us in a non-AWAITING state, flush to DONE
    // so we don't get stuck.
    if (auto_acquire_state != AutoAcquireState::AWAITING_ROCKET)
    {
        ESP_LOGW(TAG, "[AUTO] Unexpected state %d — forcing DONE",
                 (int)auto_acquire_state);
        auto_acquire_state = AutoAcquireState::DONE;
        return;
    }

    if (freqLockedForFlight())
    {
        ESP_LOGW(TAG, "[AUTO] Rocket INFLIGHT before first acquire — done");
        auto_acquire_state = AutoAcquireState::DONE;
        return;
    }
    if (last_packet_ms != 0)
    {
        ESP_LOGI(TAG, "[AUTO] First rocket packet acquired — locked on %.2f MHz "
                      "for this flight (no scan, no move)",
                 (double)lora_freq_mhz);
        auto_acquire_state = AutoAcquireState::DONE;
    }
}

// The boot scan (bs_boot_scan.h has the rules and the reasons): once per
// power-on, before any rocket is heard, the five-pass noise scan over the
// region's hop band sets this base station's channel list.  It is not the
// retired #136 scan-and-move above: the session channel stays where it is,
// only the list of hop channels changes.  The console and the apps ("bscn")
// say the base station is scanning and carries on after the scan.
static void serviceBootScan()
{
    if (boot_scan_state_ != BootScanState::PENDING) return;

    const LoraHopBands hb = loraActiveHopBands();   // the US band with no region: checked below
    bs_boot_scan::Inputs in;
    in.unexpected_reset = boot_scan_unexpected_reset_;
    in.power_on         = boot_scan_power_on_;
    in.rocket_heard     = (last_packet_ms != 0);
    in.flight_locked    = freqLockedForFlight();
    in.scan_finished    = scan_results_valid_;
    in.region_hops      = (loraActiveRegion() != nullptr && hb.n > 0 && hopFollowEnabled());
    in.radio_busy       = (scan_passes_remaining_ != 0 || lora_comms.isScanDone() ||
                           coord_scan_state_ != CoordScanState::IDLE ||
                           lora_txn_state != LoRaTxnState::IDLE ||
                           bs_sweep_state != BsSweepState::IDLE || bs_region_sweeping ||
                           bs_region_move_owed || uplinkBusy());
    const bs_boot_scan::Decision d = bs_boot_scan::decide(in);

    if (d.verdict == bs_boot_scan::Verdict::Skip)
    {
        boot_scan_state_ = BootScanState::DONE;
        ESP_LOGI(TAG, "[SCAN] No boot scan: %s", d.why);
        return;
    }
    if (d.verdict == bs_boot_scan::Verdict::Wait)
    {
        if (boot_scan_wait_logged_ != d.why)
        {
            boot_scan_wait_logged_ = d.why;
            ESP_LOGI(TAG, "[SCAN] Boot scan waiting: %s", d.why);
        }
        return;
    }

    const float lo[2] = {hb.band[0].lo_mhz, hb.band[1].lo_mhz};
    const float hi[2] = {hb.band[0].hi_mhz, hb.band[1].hi_mhz};
    bs_boot_scan::Band band;
    if (!bs_boot_scan::scanSpan(hb.n, lo, hi, &band))
    {
        boot_scan_state_ = BootScanState::DONE;
        ESP_LOGW(TAG, "[SCAN] No boot scan: the region's hop band makes no span");
        return;
    }
    if (!startNoiseScan(band.lo_mhz, band.hi_mhz,
                        bs_boot_scan::kStepKHz, bs_boot_scan::kDwellMs))
    {
        // The driver refused (a transmit still going out, or no radio): ask
        // again on a later pass, and say so once.
        static const char* const kRefused = "the radio refused the scan";
        if (boot_scan_wait_logged_ != kRefused)
        {
            boot_scan_wait_logged_ = kRefused;
            ESP_LOGW(TAG, "[SCAN] Boot scan waiting: %s", kRefused);
        }
        return;
    }
    boot_scan_state_ = BootScanState::RUNNING;
    ESP_LOGI(TAG, "[SCAN] Boot scan: checking %.1f-%.1f MHz for noise, about %lu s. "
                  "The base station carries on after the scan.",
             (double)band.lo_mhz, (double)band.hi_mhz,
             (unsigned long)((scan_expected_ms_ + 999u) / 1000u));
}

// ==========================================================================
// SECTION: Transmit slots and duplicate rocket IDs (three-rocket support)
// ==========================================================================
// Up to three rockets share this base station's channel. Free-running at 2 Hz
// their frames collide in streaks as their clocks slide past each other, so
// the BASE STATION runs a TDMA grid: it times every rocket's frames on its own
// clock and moves each rocket onto its own third of the 500 ms period with a
// targeted LORA_CMD_TX_SLOT_ADJUST. bs_tx_slots.h has the rules and the
// reasons; this section feeds it and acts on its decisions. BLE
// BLE_BS_CMD_SET_TX_SLOTS turns it off in the field (a broadcast release puts
// every rocket back to free-running). Every adjust, lock and unlock is a BS
// log event "slot <what> rid= slot= err= ms" — the bench analysis reads them.

// One slot event: console + the BS log (when a session is open).
static void logSlotEvent(const char* what, const TrackedRocket& tr, int err_ms,
                         const char* tail = "")
{
    char ev[BS_EVENT_TEXT_MAX + 1];
    snprintf(ev, sizeof(ev), "slot %s rid=%u slot=%d err=%+d ms%s",
             what, (unsigned)tr.rocket_id, (int)tr.txslot.slot, err_ms, tail);
    ESP_LOGI(TAG, "[SLOT] %s", ev);
    logHopEvent(ev, currentRxFreqMHz());
}

// Queue a release (LORA_TX_SLOT_RELEASE) to one rid or to every rocket (0xFF):
// each rocket that hears it drops its lock and moves to a random phase.
static bool queueSlotRelease(uint8_t target_rid)
{
    uint8_t payload[4];
    bs_tx_slots::packAdjust(payload, 0, LORA_TX_SLOT_RELEASE);
    return buildUplinkPacket(LORA_CMD_TX_SLOT_ADJUST, payload, sizeof(payload),
                             target_rid, config::TX_SLOT_RELEASE_RETRIES);
}

// A duplicate-rid edge from bs_dup_detect: say so on the console and in the log.
// A rid found shared after the controller already timed it has had its adjusts
// followed by every rocket on it — onto one grid point — so release it: each of
// them draws its own phase and they stop wiping out each other's frames.
static void noteDupEdge(int idx, bs_dup_detect::Edge edge)
{
    if (edge == bs_dup_detect::Edge::None || idx < 0) return;
    TrackedRocket& tr = tracked_rockets[idx];
    if (edge == bs_dup_detect::Edge::Set &&
        (tr.txslot.locked || tr.txslot.adjusts_sent > 0))
    {
        logSlotEvent("unlock", tr, tr.txslot.last_err_ms, " why=dup");
        tr.txslot.resetTiming();
        tr.txslot.awaiting_uplink = false;
        const bool queued = queueSlotRelease(tr.rocket_id);
        ESP_LOGW(TAG, "[SLOT] rid=%u is shared: release %s", (unsigned)tr.rocket_id,
                 queued ? "queued" : "NOT queued");
    }
    char ev[BS_EVENT_TEXT_MAX + 1];
    if (edge == bs_dup_detect::Edge::Set)
    {
        const uint8_t why = tr.dup.reasons;
        snprintf(ev, sizeof(ev), "dup set rid=%u why=%s%s%s", (unsigned)tr.rocket_id,
                 (why & bs_dup_detect::kReasonNames) ? "names" : "",
                 (why == (bs_dup_detect::kReasonNames | bs_dup_detect::kReasonSeq)) ? "+" : "",
                 (why & bs_dup_detect::kReasonSeq) ? "seq" : "");
        ESP_LOGW(TAG, "[RX] Rocket ID %u is used by more than one rocket (%s) — give "
                      "each rocket its own ID", (unsigned)tr.rocket_id, ev);
    }
    else
    {
        snprintf(ev, sizeof(ev), "dup clear rid=%u", (unsigned)tr.rocket_id);
        ESP_LOGI(TAG, "[RX] Rocket ID %u: duplicate flag cleared", (unsigned)tr.rocket_id);
    }
    logHopEvent(ev, currentRxFreqMHz());
}

// "While any tracked rocket is INFLIGHT": its INFLIGHT safety timer is armed
// and has not expired (bs_log_policy disarms it on leaving INFLIGHT; a rocket
// lost mid-flight counts for LOG_INFLIGHT_SAFETY_MS, like the log does).
static bool rocketInFlight(int i, uint32_t now_ms)
{
    const auto& ls = tracked_rockets[i].log_state;
    return tracked_rockets[i].active && ls.inflight_entry_ms != 0 &&
           (now_ms - ls.inflight_entry_ms) < config::LOG_INFLIGHT_SAFETY_MS;
}

static bool anyRocketInFlight(uint32_t now_ms)
{
    for (int i = 0; i < MAX_TRACKED_ROCKETS; i++)
    {
        if (rocketInFlight(i, now_ms)) return true;
    }
    return false;
}

// (Re)assign slots over the rockets heard within TX_SLOT_STALE_MS (a hopping
// one: TX_SLOT_HOP_HOLD_MS); frozen
// (a rocket in flight) keeps every slot held, a silent holder's included —
// it may only be out of range for now.
static void assignTxSlots(bool frozen, uint32_t now_ms)
{
    uint8_t rids[MAX_TRACKED_ROCKETS];
    int8_t  keep[MAX_TRACKED_ROCKETS];
    int8_t  out[MAX_TRACKED_ROCKETS];
    for (int i = 0; i < MAX_TRACKED_ROCKETS; i++)
    {
        const TrackedRocket& tr = tracked_rockets[i];
        const bool fresh = tr.active &&
                           bs_tx_slots::keepsSlot(now_ms, tr.last_telem_ms,
                                                  tr.hop.mode == bs_hop_follow::Mode::Hopping,
                                                  config::TX_SLOT_STALE_MS,
                                                  config::TX_SLOT_HOP_HOLD_MS);
        const bool held  = frozen && tr.active && tr.txslot.slot >= 0;
        rids[i] = (fresh || held) ? tr.rocket_id : 0;
        keep[i] = frozen ? tr.txslot.slot : (int8_t)-1;
    }
    bs_tx_slots::assignSlots(rids, keep, MAX_TRACKED_ROCKETS, out);
    for (int i = 0; i < MAX_TRACKED_ROCKETS; i++)
    {
        auto& ts = tracked_rockets[i].txslot;
        if (!tracked_rockets[i].active || out[i] == ts.slot) continue;
        ESP_LOGI(TAG, "[SLOT] rid=%u slot %d -> %d", (unsigned)tracked_rockets[i].rocket_id,
                 (int)ts.slot, (int)out[i]);
        ts.slot = out[i];   // the controller sees the new target on its next check
    }
}

// One accepted telemetry frame from tracker slot idx (both FAST and SLOW: a
// SLOW frame can still reveal a reboot or a channel move; only FAST ones are
// timed, and only when timed = its RX time can be trusted). prev_seq is the
// tracker's seq before this frame.
static void serviceTxSlotsOnFrame(int idx, uint16_t seq, bool fast, bool timed,
                                  uint32_t start_ms, uint32_t rx_key, int32_t prev_seq,
                                  uint32_t now_ms)
{
    TrackedRocket& tr = tracked_rockets[idx];
    auto& ts = tr.txslot;

    // A seq that went backwards or jumped implausibly: most likely a reboot,
    // and a lock lives in the rocket's RAM. A window from another channel or
    // modulation does not describe this one. Either way: free-running again.
    const bool reboot = prev_seq >= 0 && loraComputeObservedLoss(prev_seq, seq) < 0;
    const bool moved  = (tr.slot_key != 0 && tr.slot_key != rx_key);
    if (reboot || moved)
    {
        if (ts.locked && !tr.dup.flagged)
            logSlotEvent("unlock", tr, ts.last_err_ms, reboot ? " why=reboot" : " why=chan");
        ts.resetTiming();
    }
    tr.slot_key = rx_key;
    if (!fast || !timed) return;

    ts.onFast(seq, start_ms, now_ms);
    const bool in_flight = anyRocketInFlight(now_ms);
    assignTxSlots(in_flight, now_ms);

    // Never a rid two rockets share, or one heard off the operating
    // modulation (a hop channel at the operating modulation counts as the
    // operating channel: rx_key); never while a scan, a reconfigure or silence
    // recovery owns the radio. Hopping rockets too (several-rocket hopping:
    // each keeps its own slot, and its hop schedule counts periods, so a slot
    // move does not move it on its schedule); a rocket on firmware older than
    // that refuses the adjust, and the controller backs off. And only into an
    // idle uplink queue: the rocket keeps the send times of its last 16
    // frames, so ref_seq must still be among them when the adjust goes out.
    const bool eligible = tx_slots.enabled &&
                          bs_dup_detect::identitySettled(tr.dup, tr.hopping) &&
                          rx_key == operatingChanKey() &&
                          recovery_state == RecoveryState::IDLE &&
                          lora_txn_state == LoRaTxnState::IDLE &&
                          scan_passes_remaining_ == 0 &&
                          coord_scan_state_ == CoordScanState::IDLE;
    if (!eligible || uplinkBusy()) return;

    const bool airtime_ok = bs_tx_slots::airtimeFits(lora_comms.currentSpreadingFactor(),
                                                     lora_bw_khz, lora_cr);
    const bs_tx_slots::Decision d = tx_slots.evaluate(ts, true, airtime_ok, in_flight);

    if (d.lock)   logSlotEvent("lock", tr, d.err_ms);
    // A locked rocket off target in one window stays locked until a window of
    // fresh frames agrees (one late frame can set a window: bs_tx_slots.h).
    if (d.check)  logSlotEvent("check", tr, d.err_ms, " why=one window");
    if (d.unlock) logSlotEvent("unlock", tr, d.err_ms, " why=drift");
    if (!d.adjust) return;

    uint8_t payload[4];
    bs_tx_slots::packAdjust(payload, d.ref_seq, d.delta_ms);
    if (!buildUplinkPacket(LORA_CMD_TX_SLOT_ADJUST, payload, sizeof(payload),
                           tr.rocket_id, config::TX_SLOT_ADJUST_RETRIES))
    {
        return;   // logged by buildUplinkPacket; the next frame tries again
    }
    bs_tx_slots::Controller::onAdjustQueued(ts, now_ms);
    // The follow listens on the phase the adjust moves it to as well as on the
    // one it is on, until a frame shows which (hop bench 2026-12-11: an adjust
    // sent from one early frame was a no-op on the rocket, and the windows,
    // anchored on that frame, missed every frame after it for minutes).
    bs_hop_follow::expectPhase(tr.hop, d.ref_start_ms + (uint32_t)(int32_t)d.delta_ms,
                               now_ms + bs_tx_slots::kAwaitMaxMs);
    char tail[48];
    snprintf(tail, sizeof(tail), " ref=%u d=%+d%s%s", (unsigned)d.ref_seq, (int)d.delta_ms,
             d.base_set ? " base" : "", d.partial ? " part" : "");
    logSlotEvent("adjust", tr, d.err_ms, tail);
}

// popUplinkHead(): an adjust's retries are over. Broadcasts (the release) and
// a rid evicted meanwhile have nobody to tell.
static void txSlotAdjustDone(uint8_t rid)
{
    if (rid == 0xFF) return;
    const int idx = slotOfRid(rid);
    if (idx < 0) return;
    bs_tx_slots::Controller::onAdjustDone(tracked_rockets[idx].txslot);
    // The last retry went out: from two periods on (the rocket's next frame
    // after it), a frame on the old phase means the adjust did not land.
    bs_hop_follow::expectPhaseUntil(tracked_rockets[idx].hop,
                                    millis() + 2u * bs_hop_follow::kPeriodMs);
}

// Every pass: an adjust that never reached popUplinkHead (cannot happen while
// the queue drains, but a wedged queue must not freeze a rocket's slot).
static void serviceTxSlotTimeouts(uint32_t now_ms)
{
    for (int i = 0; i < MAX_TRACKED_ROCKETS; i++)
    {
        auto& ts = tracked_rockets[i].txslot;
        if (tracked_rockets[i].active && bs_tx_slots::awaitingExpired(ts, now_ms))
        {
            ESP_LOGW(TAG, "[SLOT] rid=%u: adjust never left the uplink queue — re-checking",
                     (unsigned)tracked_rockets[i].rocket_id);
            bs_tx_slots::Controller::onAdjustDone(ts);
            bs_hop_follow::expectPhaseUntil(tracked_rockets[i].hop, now_ms);
        }
    }
}

// Every pass: rockets heard colliding (a steady stream of CRC failures, see
// bs_collision_watch.h) get a broadcast release so they come apart, and the
// controller starts over from free-running timing.
static bs_collision_watch::Watch collision_watch;

static void serviceCollisionWatch(uint32_t now_ms)
{
    TR_LoRa_Comms::Stats ls = {};
    lora_comms.getStats(ls);
    // Hop mode too: two rockets on one phase and one step share every channel.
    const bool armed = tx_slots.enabled;
    if (!collision_watch.onTick(now_ms, ls.rx_crc_fail, armed, anyRocketInFlight(now_ms)))
    {
        return;
    }
    for (int i = 0; i < MAX_TRACKED_ROCKETS; i++)
    {
        TrackedRocket& tr = tracked_rockets[i];
        if (!tr.active) continue;
        if (tr.txslot.locked) logSlotEvent("unlock", tr, tr.txslot.last_err_ms, " why=crc");
        tr.txslot.resetTiming();
        tr.txslot.awaiting_uplink = false;
    }
    tx_slots.resetBase();
    const bool queued = queueSlotRelease(/*target_rid=*/0xFF);
    char ev[BS_EVENT_TEXT_MAX + 1];
    snprintf(ev, sizeof(ev), "slot release why=crc fails=%lu in %lu s",
             (unsigned long)collision_watch.last_window_fails,
             (unsigned long)(bs_collision_watch::kWindowMs / 1000U));
    ESP_LOGW(TAG, "[SLOT] %s — rockets colliding, release broadcast %s", ev,
             queued ? "queued" : "NOT queued");
    logHopEvent(ev, currentRxFreqMHz());
}

// BLE BLE_BS_CMD_SET_TX_SLOTS. Off: stop adjusting, forget the grid and tell
// every rocket to go back to free-running (broadcast release). Sent on every
// "off", not only on the change, so the operator can repeat it for a rocket
// that missed it. On: start over from free-running timing.
static void setTxSlotsEnabled(bool on)
{
    const bool was = tx_slots.enabled;
    tx_slots.enabled = on;
    if (on != was)
    {
        Preferences sp;
        sp.begin("txslot", false);
        sp.putUChar("on", on ? 1 : 0);
        sp.end();
    }
    if (on && was) return;

    for (int i = 0; i < MAX_TRACKED_ROCKETS; i++)
    {
        TrackedRocket& tr = tracked_rockets[i];
        if (!tr.active) continue;
        if (!on && tr.txslot.locked) logSlotEvent("unlock", tr, tr.txslot.last_err_ms, " why=off");
        tr.txslot.resetTiming();
        tr.txslot.awaiting_uplink = false;
    }
    tx_slots.resetBase();

    if (on)
    {
        ESP_LOGI(TAG, "[SLOT] Transmit slots ON — the base station times and slots the rockets");
        logHopEvent("slots on", currentRxFreqMHz());
        return;
    }
    const bool queued = queueSlotRelease(/*target_rid=*/0xFF);
    ESP_LOGI(TAG, "[SLOT] Transmit slots OFF — release broadcast %s (x%u)",
             queued ? "queued" : "NOT queued", (unsigned)config::TX_SLOT_RELEASE_RETRIES);
    logHopEvent("slots off release broadcast", currentRxFreqMHz());
}

// ==========================================================================
// SECTION: Boot setup
// ==========================================================================
static void setup_bs()
{
    // NVS first — before BLE/LoRa and before any Preferences use (#500).
    // The BS was missing the block OC/FC have always had, so nvs_open()
    // returned ESP_ERR_NVS_NOT_INITIALIZED: every Preferences read fell
    // back to the caller's default and every write no-op'd, silently. The
    // PHY couldn't cache its RF calibration either, forcing a full recal
    // on every boot.
    esp_err_t nvs_err = nvs_flash_init();
    if (nvs_err == ESP_ERR_NVS_NO_FREE_PAGES || nvs_err == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        nvs_flash_erase();
        nvs_err = nvs_flash_init();
    }
    if (nvs_err != ESP_OK)
    {
        ESP_LOGE(TAG, "[NVS] nvs_flash_init failed: %s — settings will NOT persist",
                 esp_err_to_name(nvs_err));
    }

    delay(500);
    ESP_LOGI(TAG, "======================================");
    ESP_LOGI(TAG, "  TinkerRocket Base Station");
    // Board banner = the wrong-build-dir flash guard (same lesson as the
    // FC/OC -B build_v8 gotcha): if this line doesn't match the physical
    // board, stop and flash the right variant.
    ESP_LOGI(TAG, "  Board: %s (TR_BS_BOARD=%d)", config::BOARD_NAME, TR_BS_BOARD);
    ESP_LOGI(TAG, "======================================");

    // The boot scan (bs_boot_scan.h) runs only after a power-on, and never
    // after an unexpected restart: a base station that crashed or browned out
    // may be in the middle of a flight, and the scan would cost the rocket
    // ~8 s of telemetry.
    {
        const esp_reset_reason_t rr = esp_reset_reason();
        boot_scan_unexpected_reset_ =
            (rr == ESP_RST_PANIC || rr == ESP_RST_INT_WDT || rr == ESP_RST_TASK_WDT ||
             rr == ESP_RST_WDT || rr == ESP_RST_BROWNOUT || rr == ESP_RST_PWR_GLITCH ||
             rr == ESP_RST_CPU_LOCKUP);
        boot_scan_power_on_ = (rr == ESP_RST_POWERON);
        ESP_LOGI(TAG, "  Reset reason: %d%s", (int)rr,
                 boot_scan_unexpected_reset_ ? " (unexpected: no boot scan)"
                 : boot_scan_power_on_       ? " (power-on)"
                                             : " (not a power-on: no boot scan)");
        // #2157: switched off and on: for two minutes a new owner may take this
        // board, if the owner code is lost. Before ble_app.begin().
        if (boot_scan_power_on_) ble_app.openTakeBack();
    }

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
                ESP_LOGW(TAG, "OTA: running on PENDING_VERIFY image (partition '%s' @ 0x%08x); "
                              "rollback armed until first telemetry round-trip",
                         running->label, (unsigned)running->address);
                g_ota_pending_verify = true;
            }
            else
            {
                ESP_LOGI(TAG, "OTA: running partition '%s' state=%d", running->label, (int)state);
            }
        }
    }

    // BLE time-sync arrives as broken-down UTC; pin TZ so mktime() in the
    // log-rename helper (#168) interprets it as UTC seconds, not local.
    setenv("TZ", "UTC0", 1);
    tzset();

    // Initialize storage. V2/V3 -> wear-leveled FAT on the external SPI NAND;
    // the Tinker-Base V2 -> wear-levelled FAT on its external SPI NOR;
    // V1 -> SD over SDMMC 4-bit. Either way, fall back to SPIFFS on
    // internal flash. Logging is backend-agnostic (uses SD_MOUNT_POINT + the
    // standard file API), so only the mount differs per board.
    {
        esp_err_t ret = ESP_ERR_NOT_FOUND;
        if (config::HAS_EXT_NAND)
        {
            ret = mountExternalFlashFat();   // logs its own info; repoints SD_MOUNT_POINT on success
        }
        else if (config::HAS_EXT_NOR)
        {
            ret = mountExternalNorFat();     // likewise, /extflash on success
        }
        else if (config::HAS_SDMMC)
        {
            sdmmc_host_t host = SDMMC_HOST_DEFAULT();
            host.max_freq_khz = SDMMC_FREQ_DEFAULT;

            sdmmc_slot_config_t slot = SDMMC_SLOT_CONFIG_DEFAULT();
            slot.width = 4;
            slot.clk = (gpio_num_t)config::SD_CLK;
            slot.cmd = (gpio_num_t)config::SD_CMD;
            slot.d0  = (gpio_num_t)config::SD_D0;
            slot.d1  = (gpio_num_t)config::SD_D1;
            slot.d2  = (gpio_num_t)config::SD_D2;
            slot.d3  = (gpio_num_t)config::SD_D3;
            slot.flags |= SDMMC_SLOT_FLAG_INTERNAL_PULLUP;

            esp_vfs_fat_sdmmc_mount_config_t mount_cfg = {};
            mount_cfg.format_if_mount_failed = false;
            mount_cfg.max_files = 5;
            mount_cfg.allocation_unit_size = 16 * 1024;

            ret = esp_vfs_fat_sdmmc_mount(SD_MOUNT_POINT, &host, &slot, &mount_cfg, &sd_card);
            if (ret == ESP_OK)
            {
                sdmmc_card_print_info(stdout, sd_card);

                // By mount point, not FAT drive "0:" — see bsQueryStorage().
                uint64_t total = 0, free_bytes = 0;
                if (esp_vfs_fat_info(SD_MOUNT_POINT, &total, &free_bytes) == ESP_OK)
                {
                    const uint64_t used = (total > free_bytes) ? (total - free_bytes) : 0;
                    ESP_LOGI(TAG, "SD card mounted: %llu MB total, %llu MB used, %llu MB free",
                             (unsigned long long)(total / (1024 * 1024)),
                             (unsigned long long)(used / (1024 * 1024)),
                             (unsigned long long)(free_bytes / (1024 * 1024)));
                }
            }
        }
        if (ret != ESP_OK)
        {
            ESP_LOGW(TAG, "Primary storage mount failed (0x%x) — falling back to internal flash (SPIFFS)",
                     (int)ret);
            sd_card = nullptr;

            esp_vfs_spiffs_conf_t spiffs_conf = {};
            spiffs_conf.base_path              = "/flash";
            spiffs_conf.partition_label        = SPIFFS_PARTITION_LABEL;
            spiffs_conf.max_files              = 5;
            spiffs_conf.format_if_mount_failed = true;

            esp_err_t sret = esp_vfs_spiffs_register(&spiffs_conf);
            if (sret != ESP_OK)
            {
                ESP_LOGE(TAG, "SPIFFS fallback mount FAILED (0x%x) — no logging available",
                         (int)sret);
            }
            else
            {
                SD_MOUNT_POINT = "/flash";
                using_internal_flash = true;

                size_t total = 0, used = 0;
                if (esp_spiffs_info(SPIFFS_PARTITION_LABEL, &total, &used) == ESP_OK)
                {
                    ESP_LOGI(TAG, "SPIFFS mounted at %s: %u KB total, %u KB used, %u KB free",
                             SD_MOUNT_POINT,
                             (unsigned)(total / 1024),
                             (unsigned)(used / 1024),
                             (unsigned)((total - used) / 1024));
                }
            }
        }

        // #761: on a board fitted with primary storage, landing on SPIFFS is a
        // demotion, not a configuration — this boot logs into ~1.9 MB instead
        // of 512 MB and a flight will truncate. Latch it so the storage frame
        // can say so (BSS_FLAG_FALLBACK) rather than leaving the operator to
        // infer it from a backend label, and say it once, loudly, in the boot
        // log with the step that actually failed.
        storage_demoted = bs_storage_policy::demoted(
            config::HAS_PRIMARY_STORAGE, using_internal_flash);
        if (storage_demoted)
        {
            ESP_LOGE(TAG, "**** STORAGE DEMOTED: logging to internal flash (~1.9 MB), NOT the "
                          "%s ****", config::HAS_EXT_NAND ? "512 MB NAND"
                                   : config::HAS_EXT_NOR  ? "16 MB NOR log flash" : "SD card");
            if (config::HAS_EXT_NAND)
            {
                ESP_LOGE(TAG, "**** last failing step: %s (0x%x) after %u attempt(s); "
                              "NAND mfr id read back 0x%02x (expect 0xcd) ****",
                         nandStepName(nand_fail_step), (int)nand_fail_err,
                         nand_attempts, nand_mfr_id);
            }
            else if (config::HAS_EXT_NOR)
            {
                ESP_LOGE(TAG, "**** last failing step: %s (0x%x) after %u attempt(s); "
                              "NOR JEDEC id read back 0x%06lx (expect 0xc84018) ****",
                         nandStepName(nand_fail_step), (int)nand_fail_err,
                         nand_attempts, (unsigned long)nor_jedec_id);
            }
            ESP_LOGE(TAG, "**** a flight logged in this state truncates at the partition size ****");
        }

        // Write test covers both backends
        if (sd_card || using_internal_flash || using_external_flash)
        {
            char test_path[48];
            snprintf(test_path, sizeof(test_path), "%s/.write_test", SD_MOUNT_POINT);
            FILE* test = fopen(test_path, "w");
            if (test)
            {
                fprintf(test, "ok\n");
                fclose(test);
                remove(test_path);
                ESP_LOGI(TAG, "Storage write test: OK (%s)", storageBackendName());
            }
            else
            {
                ESP_LOGE(TAG, "Storage write test FAILED! errno=%d (%s)",
                         errno, strerror(errno));
            }
        }
    }
    startLogWriter();   // every log write runs on it, off the radio loop (#2000)

    // Configure I2C and auto-detect the fuel gauge (one firmware, both PCBs):
    // probe the new-PCB BQ27Z746 (0x55) first, then the original MAX17205 (0x36).
    // A board with no I2C bus at all (the Tinker-Base V1, board_v4.h) declares -1
    // pins: skip the bring-up rather than hand the driver an invalid pin and log
    // "battery readings unavailable" on a board that reads its cell by ADC.
    // The Tinker-Base V2 (board_v5.h) has a bus whose only device is the
    // INA230 on the cell at 0x40: probe that and nothing else, so a gauge-less
    // board does not log "No fuel gauge found".
    if constexpr (config::I2C_SDA_PIN < 0 || config::I2C_SCL_PIN < 0)
    {
        ESP_LOGI(TAG, "No I2C bus on this board (no fuel gauge, no pack charger)");
    }
    else
    {
        i2c_master_bus_config_t bus_cfg = {};
        bus_cfg.i2c_port     = I2C_NUM_0;
        bus_cfg.sda_io_num   = (gpio_num_t)config::I2C_SDA_PIN;
        bus_cfg.scl_io_num   = (gpio_num_t)config::I2C_SCL_PIN;
        bus_cfg.clk_source   = I2C_CLK_SRC_DEFAULT;
        bus_cfg.glitch_ignore_cnt = 7;
        bus_cfg.flags.enable_internal_pullup = false;

        esp_err_t err = i2c_new_master_bus(&bus_cfg, &i2c_bus);
        if (err != ESP_OK)
        {
            ESP_LOGW(TAG, "I2C bus init failed (%d) — battery readings unavailable", (int)err);
        }
        else if (config::HAS_CELL_INA230)
        {
            initCellIna230();   // on failure: the divider below if the board has one, else NaN
        }
        else if (i2c_master_probe(i2c_bus, config::BQ27Z746_ADDR, pdMS_TO_TICKS(50)) == ESP_OK)
        {
            // New PCB: BQ27Z746 single-cell gauge + protection.
            TR_BQ27Z746_Config bq_cfg;
            bq_cfg.current_invert   = false;  // TODO: verify SRP/SRN polarity on the new board
            bq_cfg.auto_enable_fets = false;  // FET enable/maintenance owned by maintainBatteryFets()
                                              //   (runs via updateBattery() at boot + every cycle)
            if (bq_gauge.begin(i2c_bus, bq_cfg, config::I2C_FREQ_HZ) == ESP_OK)
            {
                gauge_kind = GaugeKind::BQ27Z746;
                fuel_gauge_present = true;
                ESP_LOGI(TAG, "BQ27Z746 fuel gauge found on I2C (0x%02X), devtype 0x%04X",
                         config::BQ27Z746_ADDR, bq_gauge.deviceType());
                updateBattery();
                ESP_LOGI(TAG, "Battery: %.2f V, %.1f%% SoC, %.0f mA",
                         (double)bs_voltage, (double)bs_soc, (double)bs_current);
                bq_gauge.logDiagnostics(TAG);

                // New-PCB gauge bring-up: the BQ27Z746 ships with a 5300 mAh
                // default DesignCapacity and was never configured for our 2800 mAh
                // 18650, so SoC/capacity are meaningless until provisioned. One-shot,
                // self-gated (no-op once correct), read-back verified.
                bq_gauge.provisionDesignCapacity((int16_t)config::BATTERY_DESIGN_MAH);
                // Read-only diagnostic: raw coulomb-counter ADC. If this tracks real
                // battery current (charge vs discharge) the current path is good and
                // only CC Gain needs a known-current calibration; if it's frozen, the
                // shunt/Kelvin sense is the problem.
                int16_t bq_raw_cc = 0;
                (void)bq_gauge.readRawCcCurrent(bq_raw_cc);
            }
            else
            {
                ESP_LOGW(TAG, "BQ27Z746 probe succeeded but begin() failed");
            }
        }
        else if (i2c_master_probe(i2c_bus, config::MAX17205_ADDR, pdMS_TO_TICKS(50)) == ESP_OK)
        {
            // 0x36 is shared by two ModelGauge m5 parts: MAX17303 (V3 PCB,
            // 1S + protector) and MAX17205 (V1 PCB, 2S). Try the MAX17303
            // driver first — its begin() reads DevName and hands the address
            // back (ESP_ERR_NOT_FOUND) when the part isn't a MAX1730x.
            TR_MAX17303_Config m3_cfg;
            m3_cfg.design_mah     = config::BATTERY_DESIGN_MAH;
            m3_cfg.rsense_mohm    = config::RSENSE_MOHM;   // TODO: verify V3 Rsense on the bench
            m3_cfg.current_invert = false;                  // TODO: verify CSP/CSN polarity on V3
            m3_cfg.assume_when_unidentified = config::EXPECT_MAX17303;

            if (max17303_gauge.begin(i2c_bus, m3_cfg, config::I2C_FREQ_HZ) == ESP_OK)
            {
                gauge_kind = GaugeKind::MAX17303;
                fuel_gauge_present = true;
                ESP_LOGI(TAG, "MAX17303 fuel gauge found on I2C (0x%02X), DevName 0x%04X",
                         config::MAX17303_ADDR, max17303_gauge.devName());
                max17303_gauge.initIfNeeded();
                updateBattery();
                ESP_LOGI(TAG, "Battery: %.2f V, %.1f%% SoC, %.0f mA",
                         (double)bs_voltage, (double)bs_soc, (double)bs_current);
                max17303_gauge.logDiagnostics(TAG);
            }
            else
            {
                // Original PCB: MAX17205 gauge.
                TR_MAX17205G_Config fg_cfg;
                fg_cfg.design_mah     = config::BATTERY_DESIGN_MAH;
                fg_cfg.rsense_mohm    = config::RSENSE_MOHM;
                fg_cfg.current_invert = true;   // CSP/CSN swapped on schematic (U7) vs.
                                                //   datasheet typical app circuit; flips
                                                //   displayed current so charge reads
                                                //   positive. Driver uses VFSOC for SoC
                                                //   because the chip's m5 can't be told.
                fg_cfg.num_cells      = config::NUM_BATTERY_CELLS;

                if (fuel_gauge.begin(i2c_bus, fg_cfg, config::I2C_FREQ_HZ) == ESP_OK)
                {
                    gauge_kind = GaugeKind::MAX17205;
                    fuel_gauge_present = true;
                    ESP_LOGI(TAG, "MAX17205G fuel gauge found on I2C (0x%02X)", config::MAX17205_ADDR);
                    fuel_gauge.initIfNeeded();
                    updateBattery();
                    ESP_LOGI(TAG, "Battery: %.2f V, %.1f%% SoC, %.0f mA",
                             (double)bs_voltage, (double)bs_soc, (double)bs_current);
                    fuel_gauge.logDiagnostics(TAG);
                }
                else
                {
                    ESP_LOGW(TAG, "MAX17205G probe succeeded but begin() failed");
                }
            }
        }
        else
        {
            ESP_LOGW(TAG, "No fuel gauge found (neither BQ27Z746 0x55 nor MAX17205/MAX17303 0x36) — battery readings unavailable");
        }
    }

    // #835 item 2: boards with no gauge measure the cell through a divider
    // instead. Unconditional on the board flag rather than on the probe
    // result: a gauged board whose gauge failed to answer should stay silent
    // (its divider does not exist) rather than start reporting a voltage
    // from an unconnected pin.
    // #714: every divider the board declares — the cell on a no-gauge board,
    // the flight pack on a board with the charger — comes up here; a board
    // without a pin declares -1 and skips it.
    initSenseAdc();
    if constexpr (!config::HAS_FUEL_GAUGE)
    {
        updateBattery();   // seed bs_voltage/bs_soc before the first telemetry
    }

    // V3: external flight-pack charger on the same I2C bus as the gauge.
    // begin() succeeds even with no charge input attached (the chip is
    // unpowered then); the periodic service() detects plug-in and applies
    // the charge config each time.
    if (config::HAS_PACK_CHARGER && i2c_bus != nullptr)
    {
        TR_MP2672_Config chg_cfg;
        chg_cfg.vbatt_reg_code = config::PACK_VBATT_REG_CODE;
        chg_cfg.icc_code       = config::PACK_CHARGE_ICC_CODE;
        chg_cfg.chg_timer_code = config::PACK_CHG_TIMER_CODE;
        if (pack_charger.begin(i2c_bus, chg_cfg, config::I2C_FREQ_HZ) != ESP_OK)
        {
            ESP_LOGW(TAG, "MP2672 pack-charger driver init failed");
        }
    }

    // Load saved LoRa config from NVS (write config.h defaults if empty)
    prefs.begin("lora", false);  // read-write

    // NVS schema gate (#105 follow-up).  If the stored schema version
    // doesn't match the current build, wipe the lora namespace so the
    // device falls back to the shared factory rendezvous and re-syncs
    // with the BS via the standard rendezvous flow.  Without this, a
    // re-flashed device can come up on a stale operating freq the BS
    // doesn't know about — exactly the chicken-and-egg that motivated
    // this gate.  Single namespace clear is fine: every LoRa-related
    // key (freq, sf, bw, cr, txpwr, hopdis, chset_*, plus the now-defunct
    // rdv_mhz from v2 schema) lives under "lora", so one clear() takes
    // them all together.
    {
        const uint8_t stored_v = prefs.getUChar("schemv", 0);
        if (stored_v != LORA_NVS_SCHEMA_VERSION)
        {
            ESP_LOGW(TAG, "[CFG] LoRa NVS schema mismatch (stored=%u, current=%u) — clearing",
                     (unsigned)stored_v, (unsigned)LORA_NVS_SCHEMA_VERSION);
            prefs.clear();
            prefs.putUChar("schemv", LORA_NVS_SCHEMA_VERSION);
        }
    }

    if (!prefs.isKey("freq"))
    {
        // First boot or NVS erased — seed with config.h factory defaults
        prefs.putFloat("freq",  config::LORA_FREQ_MHZ);
        prefs.putUChar("sf",    config::LORA_SF);
        prefs.putFloat("bw",    config::LORA_BW_KHZ);
        prefs.putUChar("cr",    config::LORA_CR);
        prefs.putChar("txpwr",  config::LORA_TX_POWER_DBM);
        prefs.putUChar("hopdis", 0);  // hopping, the default since 2026-12-10
        ESP_LOGI(TAG, "[CFG] LoRa NVS empty -- wrote config.h defaults");
    }
    // Hopping is the link-mode default since 2026-12-10: a base station that
    // saved the old default (Fixed Channel) moves to hopping once
    // (LORA_HOP_DEFAULT_VERSION); a Fixed choice made after that sticks.
    if (loraHopDefaultMigrate(prefs))
    {
        ESP_LOGW(TAG, "[CFG] Link mode: hopping is the default now -- moved this base "
                      "station off Fixed Channel once (a Fixed choice made later sticks)");
    }
    lora_freq_mhz = prefs.getFloat("freq", config::LORA_FREQ_MHZ);
    lora_sf        = prefs.getUChar("sf",   config::LORA_SF);
    lora_bw_khz    = prefs.getFloat("bw",   config::LORA_BW_KHZ);
    lora_cr        = prefs.getUChar("cr",   config::LORA_CR);
    lora_tx_power  = (int8_t)prefs.getChar("txpwr", config::LORA_TX_POWER_DBM);
    lora_hop_disabled = prefs.getUChar("hopdis", 0) != 0;  // default hopping (LORA_HOP_DEFAULT_VERSION)
    prefs.end();
    // Three-rocket support: transmit slots, own namespace so the lora schema
    // gate above never resets the operator's choice. Default on.
    {
        Preferences sp;
        sp.begin("txslot", true);
        tx_slots.enabled = sp.getUChar("on", 1) != 0;
        sp.end();
        ESP_LOGI(TAG, "[CFG] Transmit slots: %s", tx_slots.enabled ? "on" : "off");
    }
    ESP_LOGI(TAG, "[CFG] LoRa NVS (cached): %.1f MHz SF%u BW%.0f CR%u %d dBm hop_disabled=%d",
             (double)lora_freq_mhz, (unsigned)lora_sf,
             (double)lora_bw_khz, (unsigned)lora_cr, (int)lora_tx_power,
             (int)lora_hop_disabled);

    // LoRa region: the saved one and the user's override, before the #136
    // reset below tunes to the region's rendezvous.
    {
        uint8_t saved = LORA_REGION_NONE, ovr = LORA_REGION_NONE;
        if (bs_region_prefs.begin("lregion", true))
        {
            saved = bs_region_prefs.getUChar("saved", LORA_REGION_NONE);
            ovr   = bs_region_prefs.getUChar("ovr",   LORA_REGION_NONE);
            LoraKeptChannel k;
            if (bs_region_prefs.getBytes("kept", &k, sizeof(k)) == sizeof(k)) bs_kept = k;
            bs_region_prefs.end();
        }
        loraRegionLatchBoot(bs_region, saved, ovr);
        LoraRegionSource src = LoraRegionSource::None;
        loraSetActiveRegion(loraRegionEffective(bs_region, &src));
        const LoraRegionProfile* rp = loraActiveRegion();
        loraAirtimeConfigure(bs_airtime, rp ? rp->duty_permille : 0);
        bs_region_lbt_missing = !lora_comms.setListenBeforeTalk(rp ? rp->lbt_threshold_dbm : 0,
                                                                rp ? rp->lbt_sense_ms : 0);
        ESP_LOGI(TAG, "[CFG] LoRa region at boot: %s (saved %s, override %s)%s",
                 bsRegionName(g_lora_active_region), bsRegionName(bs_region.saved),
                 ovr ? loraRegionId(ovr) : "Automatic",
                 g_lora_active_region ? "" : " -- listening only until a rocket, the phone or the app sets one");
    }

    // Issue #136: every BS power cycle starts on the region's rendezvous
    // frequency + preset, regardless of any NVS values left over from
    // prior sessions.  This guarantees that BS and rocket meet on a known
    // channel.  cmd-10 commits still write through to NVS during a
    // session for visibility and BLE-readback, but those values no longer
    // drive boot config.
    // #150: lora_hop_disabled is deliberately NOT in this override
    // anymore — the link mode is user-selected (app Fixed/Hopping picker
    // via BLE cmd 17) and honors NVS across reboots.  Since 2026-12-10 the
    // default is 0 (hopping; LORA_HOP_DEFAULT_VERSION).
    // IREC is the exception: its assigned channel is saved, and this starts on
    // it (LoraKeptChannel.h).
    const LoraStartPreset start = loraStartPreset(bs_kept);
    lora_freq_mhz     = start.mhz;
    lora_sf           = start.sf;
    lora_bw_khz       = start.bw_khz;
    lora_cr           = start.cr;
    lora_tx_power     = start.tx_dbm;
    ESP_LOGI(TAG, "[CFG] LoRa boot (%s): %.1f MHz SF%u BW%.0f CR%u %d dBm",
             loraKeptInForce(bs_kept) ? "saved channel" : "forced rendezvous",
             (double)lora_freq_mhz, (unsigned)lora_sf,
             (double)lora_bw_khz, (unsigned)lora_cr, (int)lora_tx_power);

    // Channel-set: skip-mask from the most recent pre-launch scan
    // (#40 / #41 phase 3).  Falls back to no-skips if never scanned, or
    // if the stored mask was generated for a different BW.  Rendezvous
    // freq is no longer scan-selected; both sides use the shared
    // per-region loraRendezvousMHz() (#105).
    loadChannelSetFromNvs();
    if (skip_mask_n_ > 0)
    {
        uint8_t active = 0;
        for (uint8_t i = 0; i < skip_mask_n_; i++)
            if (!loraSkipMaskTest(skip_mask_, i)) active++;
        ESP_LOGI(TAG, "[CHSET] NVS: %u/%u channels active",
                 (unsigned)active, (unsigned)skip_mask_n_);
    }
    else
    {
        ESP_LOGI(TAG, "[CHSET] NVS: no skip-mask");
    }

    // Load cached servo config from NVS
    prefs.begin("servo", true);
    cfg_servo_bias1 = prefs.getShort("b1",  cfg_servo_bias1);
    cfg_servo_hz    = prefs.getShort("hz",  cfg_servo_hz);
    cfg_servo_min   = prefs.getShort("min", cfg_servo_min);
    cfg_servo_max   = prefs.getShort("max", cfg_servo_max);
    prefs.end();

    // Load cached PID config from NVS
    prefs.begin("pid", true);
    cfg_pid_kp  = prefs.getFloat("kp",  cfg_pid_kp);
    cfg_pid_ki  = prefs.getFloat("ki",  cfg_pid_ki);
    cfg_pid_kd  = prefs.getFloat("kd",  cfg_pid_kd);
    cfg_pid_min = prefs.getFloat("mn",  cfg_pid_min);
    cfg_pid_max = prefs.getFloat("mx",  cfg_pid_max);
    prefs.end();
    ESP_LOGI(TAG, "[NVS] Config cache: servo bias=%d hz=%d, PID Kp=%.4f",
             cfg_servo_bias1, cfg_servo_hz, cfg_pid_kp);

    // --- Device Identity (NVS "identity" namespace) ---
    {
        uint8_t mac[6];
        esp_efuse_mac_get_default(mac);
        snprintf(unit_id_hex, sizeof(unit_id_hex), "%02x%02x%02x%02x",
                 mac[2], mac[3], mac[4], mac[5]);

        prefs.begin("identity", false);

        // #150: the identity namespace versions SEPARATELY from the lora
        // namespace and MIGRATES instead of wiping — a wipe is what caused
        // the #133-era regression (this BS came back nid=0 while the
        // rocket kept nid=180 and the network-id filter silently dropped
        // everything).
        //
        // v0 -> v1 resets nid to the compile-time default ONCE (review
        // finding): the #136 boot-force this branch removes was RAM-only,
        // so fielded devices still store whatever nid the #133 era left
        // behind — masked, divergent, and unreachable for months.  Making
        // those live would kill the link on the first post-flash boot
        // with no over-the-air recovery (both directions are
        // nid-filtered).  The pre-upgrade EFFECTIVE nid was always the
        // default, so resetting to it is the behavior-preserving
        // migration.  `un` (user data) is preserved.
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
                        ESP_LOGW(TAG, "[CFG] Identity migration: stale masked nid=%u reset to default %u",
                                 (unsigned)old_nid, (unsigned)config::DEFAULT_NETWORK_ID);
                        prefs.putUChar("nid", config::DEFAULT_NETWORK_ID);
                    }
                }
                ESP_LOGW(TAG, "[CFG] Identity NVS schema %u -> %u (migrated)",
                         (unsigned)stored_v, (unsigned)IDENTITY_NVS_SCHEMA_VERSION);
                prefs.putUChar("schemv", IDENTITY_NVS_SCHEMA_VERSION);
            }
        }

        if (!prefs.isKey("un"))
        {
            char default_name[24];
            snprintf(default_name, sizeof(default_name), "TR-B-%.4s", &unit_id_hex[4]);
            prefs.putBytes("un", default_name, strlen(default_name) + 1);
            prefs.putUChar("nid", config::DEFAULT_NETWORK_ID);
            ESP_LOGI(TAG, "[CFG] Identity NVS empty — seeded: name=%s nid=%u",
                     default_name, config::DEFAULT_NETWORK_ID);
        }
        char nvs_name_buf[24] = "TinkerBaseStation";
        size_t un_len = prefs.getBytes("un", nvs_name_buf, sizeof(nvs_name_buf) - 1);
        if (un_len > 0) nvs_name_buf[un_len] = '\0';
        strncpy(unit_name, nvs_name_buf, sizeof(unit_name) - 1);
        unit_name[sizeof(unit_name) - 1] = '\0';
        network_id = prefs.getUChar("nid", config::DEFAULT_NETWORK_ID);
        prefs.end();
        loadRocketNames();

        // #150: the #136 boot-time force of network_id back to default is
        // gone.  Per-network IDs are user-set again (BLE cmd 41 / the
        // network-name UI), survive reboot, and drift is now VISIBLE
        // instead of silent: the RX filter counts nid-mismatch drops and
        // surfaces them to the app ("nidd"), and identity NVS migrates
        // rather than wipes.

        ESP_LOGI(TAG, "[CFG] Identity: uid=%s name=%s nid=%u",
                 unit_id_hex, unit_name, (unsigned)network_id);

        ble_app.setName(unit_name);
    }

    // Configure LoRa radio (uses NVS-saved config or factory defaults).
    // Backend per board header (#410 pattern): V3 talks to the radio
    // daughterboard over UART; V1/V2 drive the on-board LLCC68 over SPI.
    bool radio_ok = false;
    if (config::USE_UART_RADIO_MODEM)
    {
        UartModemBackend::Config mcfg = {};
        mcfg.uart.tx_pin      = config::LORA_UART_TX_PIN;
        mcfg.uart.rx_pin      = config::LORA_UART_RX_PIN;
        mcfg.act_pin          = config::LORA_ACT_PIN;
        mcfg.preamble_len     = config::LORA_PREAMBLE_LEN;
        mcfg.crc_on           = config::LORA_CRC_ON;
        mcfg.rx_boosted_gain  = config::LORA_RX_BOOSTED_GAIN;
        mcfg.syncword_private = config::LORA_SYNCWORD_PRIVATE;
        radio_ok = lora_modem_backend.begin(mcfg, lora_freq_mhz, lora_sf,
                                            lora_bw_khz, lora_cr,
                                            lora_tx_power, config::DEBUG);
        if (!radio_ok)
        {
            // Unlike the direct-SPI boards, a missing daughterboard must not
            // brick the BS: bench bring-up runs gauge/charger/storage/BLE
            // without a radio, and the backend hot-joins a modem that BOOTs
            // later (service() keeps polling the UART).
            ESP_LOGE(TAG, "LoRa modem init FAILED — continuing radio-less "
                          "(daughterboard can hot-join)");
        }
    }
    else
    {
        TR_LoRa_Comms::Config lora_cfg = {};
        lora_cfg.enabled           = true;
        lora_cfg.cs_pin            = config::LORA_CS_PIN;
        lora_cfg.dio1_pin          = config::LORA_DIO1_PIN;
        lora_cfg.rst_pin           = config::LORA_RST_PIN;
        lora_cfg.busy_pin          = config::LORA_BUSY_PIN;
        // V2 PCB: MCU-driven RX half of the RF switch (was defined but never
        // driven — RXEN floated in RX). -1 on the original PCB (no switch).
        lora_cfg.rxen_pin          = config::LORA_RXEN_PIN;
        lora_cfg.spi_sck           = config::LORA_SPI_SCK;
        lora_cfg.spi_miso          = config::LORA_SPI_MISO;
        lora_cfg.spi_mosi          = config::LORA_SPI_MOSI;
        lora_cfg.spi_host          = SPI2_HOST;
        lora_cfg.freq_mhz          = lora_freq_mhz;
        lora_cfg.spreading_factor  = lora_sf;
        lora_cfg.bandwidth_khz     = lora_bw_khz;
        lora_cfg.coding_rate       = lora_cr;
        lora_cfg.preamble_len      = config::LORA_PREAMBLE_LEN;
        lora_cfg.tx_power_dbm      = lora_tx_power;
        lora_cfg.crc_on            = config::LORA_CRC_ON;
        lora_cfg.rx_boosted_gain   = config::LORA_RX_BOOSTED_GAIN;
        lora_cfg.syncword_private  = config::LORA_SYNCWORD_PRIVATE;

        radio_ok = lora_direct_backend.begin(lora_cfg, config::DEBUG);
        if (!radio_ok)
        {
            // The radio is soldered to this board, so a failed init is a
            // hardware or assembly fault. This used to stop the boot here,
            // before BLE, which left a unit with a bad radio unreachable: no
            // OTA, no log download, nothing to diagnose it with. Carry on
            // radio-less, as the UART path does. Every TR_LoRa_Comms call is a
            // no-op while it is down, and [STATS] says RADIO DOWN.
            ESP_LOGE(TAG, "LoRa init FAILED — continuing radio-less "
                          "(on-board radio: a hardware fault; BLE stays up)");
        }
    }

    ESP_LOGI(TAG, "LoRa config: %.1f MHz SF%u BW%.0f kHz CR%u %d dBm",
             (double)lora_freq_mhz,
             (unsigned)lora_sf,
             (double)lora_bw_khz,
             (unsigned)lora_cr,
             (int)lora_tx_power);

    // Start continuous receive mode
    if (radio_ok && !lora_comms.startReceive())
    {
        // Same policy as a failed init: say so and keep the unit reachable.
        ESP_LOGE(TAG, "LoRa startReceive FAILED — continuing without receive");
    }

    // #2157 (GAP-U2): no update of this board while a rocket is in flight.
    ble_app.setOtaVetoCallback(bsOtaVeto, nullptr);
    // Initialize BLE app interface
    if (!ble_app.begin())
    {
        ESP_LOGE(TAG, "BLE init FAILED!");
        // Continue anyway - LoRa RX still works without BLE
    }
    else
    {
        // The live unit name, not the compile-time default: this line read
        // "TinkerBaseStation" on a board named "BaseStation V4", which is
        // exactly the wrong thing to print while chasing a naming bug.
        ESP_LOGI(TAG, "BLE advertising as '%s'", unit_name);
    }

    last_stats_ms = millis();
    ESP_LOGI(TAG, "Listening for rocket telemetry...");
}

// ==========================================================================
// SECTION: Several-rocket hop following
// ==========================================================================
// The hop scheduler may move the radio: no noise scan, silence-recovery hunt,
// reconfigure transaction or region sweep owns it, a coordinated scan has not
// gone past its cmd-16 push (the rockets then wait on lora_freq_mhz), and the
// radio is on the session modulation.
static bool hopRadioOurs()
{
    return (coord_scan_state_ == CoordScanState::IDLE ||
            coord_scan_state_ == CoordScanState::AWAITING_PAUSE) &&
           scan_passes_remaining_ == 0 &&
           recovery_state == RecoveryState::IDLE &&
           lora_txn_state == LoRaTxnState::IDLE &&
           !bs_region_sweeping &&
           lora_comms.currentSpreadingFactor() == lora_sf;
}

// The radio is on the session link (lora_freq_mhz or a rocket's hop channel,
// at the session modulation), so an uplink's power follows the power rule
// (bsUplinkTxDbm).  Not while a recovery hunt, a region sweep or move, a
// noise scan, or a reconfigure's verify or rollback holds the radio: those set
// their own modulation and power.  A reconfigure's relay goes out on the OLD
// session channel, so it does follow the rule.
static bool bsRadioOnSessionLink()
{
    return scan_passes_remaining_ == 0 &&
           recovery_state == RecoveryState::IDLE &&
           (lora_txn_state == LoRaTxnState::IDLE || lora_txn_state == LoRaTxnState::RELAYING) &&
           !bs_region_sweeping && !bs_region_move_owed &&
           lora_comms.currentSpreadingFactor() == lora_sf;
}

// hop_active_ and the hop-session diagnostics (#105): a session runs while
// some followed rocket is on its hop schedule and was heard within
// HOP_SILENCE_FALLBACK_MS. It ends in silence (a hopping rocket went quiet)
// or a state change (no rocket hops any more).
static void hopSessionUpdate(bool active, bool any_hopping, uint32_t silence_ms, uint32_t now)
{
    if (active == hop_active_) return;
    hop_active_ = active;
    if (active)
    {
        hop_session_started_ms    = now;
        hop_session_total_pkts    = 1;   // the frame that started it
        hop_session_observed_loss = 0;
        const LoraHopOrder& o = hopOrderBs();
        ESP_LOGI(TAG, "[HOP] Active: following hopping rockets over %u of %u channels "
                      "at BW=%.0f kHz, dwell=%u",
                 (unsigned)o.n_active, (unsigned)o.n_channels, (double)lora_bw_khz,
                 (unsigned)currentHopDwell());
        char ev[96];
        snprintf(ev, sizeof(ev), "hop_active idx=%u nch=%u dwell=%u",
                 (unsigned)hop_idx_, (unsigned)o.n_active, (unsigned)currentHopDwell());
        logHopEvent(ev, currentRxFreqMHz());
        return;
    }
    const uint32_t dur_ms = (hop_session_started_ms != 0) ? (now - hop_session_started_ms) : 0;
    // A coordinated scan silences the rockets on purpose (#90).
    if (coord_scan_state_ == CoordScanState::IDLE)
    {
        char ev[96];
        if (any_hopping)
        {
            hop_silence_events_count++;
            ESP_LOGW(TAG, "[HOP] No hopping rocket heard for %u ms — still following, "
                          "searching their channels", (unsigned)silence_ms);
            snprintf(ev, sizeof(ev), "hop_silence duration_ms=%u pkts=%u loss=%u silence_ms=%u",
                     (unsigned)dur_ms, (unsigned)hop_session_total_pkts,
                     (unsigned)hop_session_observed_loss, (unsigned)silence_ms);
        }
        else
        {
            ESP_LOGI(TAG, "[HOP] Inactive (no rocket hopping): %.2f MHz", (double)lora_freq_mhz);
            snprintf(ev, sizeof(ev), "hop_inactive duration_ms=%u pkts=%u loss=%u reason=state",
                     (unsigned)dur_ms, (unsigned)hop_session_total_pkts,
                     (unsigned)hop_session_observed_loss);
        }
        logHopEvent(ev, currentRxFreqMHz());
    }
    hop_session_started_ms    = 0;
    hop_session_total_pkts    = 0;
    hop_session_observed_loss = 0;
}

// Every pass, after the receive path: keep hop_active_ and the session
// statistics, and put the radio on the channel of the next frame it expects
// (bs_hop_follow::chooseRx): a rocket's window, the park channel after a
// restart, or between windows the session channel and the channels of rockets
// being searched. A retune right after a frame would drop it unread, so this
// runs after the receive path and the windows close kTailMs after a frame.
static void serviceHopRx()
{
    const uint32_t now     = millis();
    const bool     enabled = hopFollowEnabled();

    // A new link mode, channel table or network: every rocket's position is void.
    static bool    seen_enabled = false;
    static uint8_t seen_n = 0, seen_nid = 0;
    const uint8_t  n = loraChannelCount(lora_bw_khz);
    if (enabled != seen_enabled || n != seen_n || network_id != seen_nid)
    {
        hopFollowResetAll();
        seen_enabled = enabled;
        seen_n       = n;
        seen_nid     = network_id;
    }

    bs_hop_follow::Follow fs[MAX_TRACKED_ROCKETS];
    bool     use[MAX_TRACKED_ROCKETS];
    bool     any_hopping = false;
    bool     heard_any = false;
    uint32_t last_heard = 0;
    for (int i = 0; i < MAX_TRACKED_ROCKETS; i++)
    {
        fs[i]  = tracked_rockets[i].hop;
        use[i] = enabled && hopFollowUse(i);
        if (!use[i]) continue;
        if (fs[i].mode != bs_hop_follow::Mode::Hopping) continue;
        any_hopping = true;
        if (!heard_any || (int32_t)(fs[i].heard_ms - last_heard) > 0)
        {
            last_heard = fs[i].heard_ms;
            heard_any  = true;
        }
    }
    const uint32_t silence_ms = heard_any ? (now - last_heard) : 0;
    hopSessionUpdate(any_hopping && heard_any && silence_ms <= HOP_SILENCE_FALLBACK_MS,
                     any_hopping, silence_ms, now);

    // Hop mode on at boot: rockets may be hopping that this BS does not know
    // yet (it restarted under them), so park (bs_hop_follow::parkMs).
    static bool park_checked = false;
    if (!park_checked)
    {
        park_checked = true;
        if (enabled)
        {
            hop_park_armed_    = true;
            hop_park_until_ms_ = now + bs_hop_follow::parkMs(hopOrderBs().n_active);
        }
    }
    if (hop_park_armed_ && (!enabled || (int32_t)(now - hop_park_until_ms_) >= 0))
        hop_park_armed_ = false;

    if (!hopRadioOurs())
    {
        log_gate_following = false;   // another mode owns the radio: the log writer may write
        return;
    }
    // Another mode moved the radio since this scheduler last placed it (a
    // recovery hunt, a scan, a region move): place it again.
    const float placed = (bs_rx_ch_ == bs_hop_follow::kHome) ? lora_freq_mhz
                                                             : loraChannelMHz(lora_bw_khz, bs_rx_ch_);
    const bool moved = !(placed > 0.0f) ||
                       fabsf(lora_comms.currentFrequencyMHz() - placed) >= 0.0005f;

    uint8_t want = bs_hop_follow::kHome;
    bs_hop_follow::RxChoice choice;
    const uint32_t fast_air = loraTimeOnAirMs(SIZE_OF_LORA_FAST, lora_sf, lora_bw_khz, lora_cr,
                                              LORA_TELEM_PREAMBLE_SYMS);
    if (enabled)
    {
        const LoraHopOrder& order = hopOrderBs();
        // A rocket in flight keeps its frames from the search for a rocket
        // that went missing on the ground; that search resumes when the last
        // flight ends (bs_hop_follow::kLostTurnMs).
        static bool     was_flight      = false;
        static uint32_t flight_start_ms = 0;
        static uint32_t flight_end_ms   = 0;
        bool in_flight[MAX_TRACKED_ROCKETS];
        bool any_flight = false;
        for (int i = 0; i < MAX_TRACKED_ROCKETS; i++)
        {
            in_flight[i] = rocketInFlight(i, now);
            any_flight   = any_flight || in_flight[i];
        }
        if (!was_flight && any_flight) flight_start_ms = now;
        if (was_flight && !any_flight) flight_end_ms = (now != 0) ? now : 1;
        was_flight = any_flight;
        choice = bs_hop_follow::chooseRx(fs, use, MAX_TRACKED_ROCKETS, order, now, fast_air,
                                         hop_park_armed_, in_flight, flight_end_ms,
                                         flight_end_ms - flight_start_ms);
        want = choice.ch;
    }

    // The log writer's gate (#2000): while the radio follows hopping rockets,
    // the writer starts only while the radio sits on a rocket's window, until
    // that frame's predicted end. A flash stall then delays reading the frame,
    // which the radio receives on its own, instead of a retune.
    const bool following = enabled && any_hopping;
    auto setLogGate = [&](bool on_channel)
    {
        log_gate_following = following;
        uint32_t until = now;
        if (following && on_channel && choice.rocket >= 0)
        {
            const bs_hop_follow::Window w =
                bs_hop_follow::nextWindow(fs[(size_t)choice.rocket], hopOrderBs(), now, fast_air);
            if (w.valid) until = bs_log_writer::safeUntil(w.start_ms, fast_air);
        }
        log_gate_safe_until_ms = until;
    };

    // Retune only on a change: the UART radio board takes every retune over
    // its link, even to the channel it is on.
    if (want == bs_rx_ch_ && !moved && !hop_needs_retune_)
    {
        hop_rx_hold_since_ms_ = 0;
        setLogGate(true);
        return;
    }

    // A frame on its way in (a valid header, no RxDone yet) keeps the radio
    // where it is until it ends (#2001): a frame that started late, past its
    // window's close, was cut by this retune and counted as lost with no CRC
    // failure. The hold ends after one FAST frame's airtime, so a header with
    // no RxDone cannot keep the radio here for good.
    if (lora_comms.rxFrameInProgress())
    {
        if (hop_rx_hold_since_ms_ == 0)
        {
            hop_rx_hold_since_ms_ = (now != 0) ? now : 1;
            hop_rx_holds_++;
        }
        if ((uint32_t)(now - hop_rx_hold_since_ms_) < fast_air)
        {
            setLogGate(false);
            return;
        }
        hop_rx_hold_expired_++;
    }
    hop_rx_hold_since_ms_ = 0;
    const float f = (want == bs_hop_follow::kHome) ? lora_freq_mhz
                                                   : loraChannelMHz(lora_bw_khz, want);
    if (f <= 0.0f || !lora_comms.hopToFrequencyMHz(f))   // mid-TX: next pass
    {
        setLogGate(false);
        return;
    }
    bs_rx_ch_ = want;
    if (want != bs_hop_follow::kHome) hop_idx_ = want;
    hop_needs_retune_ = false;
    hop_retunes_++;
    setLogGate(true);
}

// ==========================================================================
// SECTION: Main loop
// ==========================================================================
static void loop_bs()
{
    // #289: set when the RX path sends a (fresh) telemetry notification this
    // iteration, so the periodic battery push below can skip a redundant second
    // notify — two back-to-back sends double the notify pressure exactly when
    // the queue may be full, making an RX-path drop more likely.
    bool rx_sent_telem_this_iter = false;

    // ==========================================================================
    // SECTION: LoRa service and hop management
    // ==========================================================================
    // Service LoRa (complete any pending TX before checking for RX)
    lora_comms.service();
    lora_comms.pollDio1();          // Fallback if DIO1 interrupt doesn't fire
    lora_comms.serviceTxWatchdog(); // Force-clear stuck tx_ongoing_ (#105)

    // Drive the coordinated-scan state machine first so AWAITING_PAUSE
    // → SCANNING transitions can kick off a scan in the same iteration
    // serviceUplink finishes the cmd 16 retries (#90).
    serviceCoordinatedScan();

    // ==========================================================================
    // SECTION: Packet receive: beacon, telemetry, tracker
    // ==========================================================================
    // Check for received packet
    uint8_t rx_buf[256];
    size_t rx_len = 0;

    bool rx_packet_accepted = false;
    // Three-rocket slots + the uplink gap gate time each rocket's frames from
    // the moment the radio finished receiving them: the DIO1 RxDone stamp on
    // the direct radio, this pass's time where the backend has none (the UART
    // modem) or the stamp is implausible. And which channel/modulation the
    // radio was on for it.
    uint32_t rx_done_ms   = 0;
    uint32_t rx_chan_key  = 0;
    bool     rx_timed     = false;   // rx_done_ms is good enough to time the frame
    uint8_t  rx_lead_slack = 0;      // gap-gate lead margin for a loop-time stamp
    // Several-rocket hopping: the hop channel the radio was on, or kHome.
    uint8_t  rx_hop_ch    = bs_hop_follow::kHome;
    if (lora_comms.readPacket(rx_buf, sizeof(rx_buf), rx_len))
    {
        const uint32_t now_rx = millis();
        rx_chan_key = radioChanKey();
        if (hopRadioOnHopChannel())
        {
            // A hop channel at the operating modulation is the operating
            // link: every rocket on it keeps its slot timing and gap phase.
            rx_hop_ch   = bs_rx_ch_;
            rx_chan_key = operatingChanKey();
        }
        const uint32_t stamp = lora_comms.lastRxDoneMs();
        if (stamp != 0)
        {
            // A stamp older than this packet's own airtime may be the previous
            // packet's (bs_tx_slots::rxStampIsThisPackets): then the frame is
            // simply not timed.
            const uint32_t toa = loraTimeOnAirMs(rx_len, lora_comms.currentSpreadingFactor(),
                                                 lora_bw_khz, lora_cr,
                                                 LORA_TELEM_PREAMBLE_SYMS);
            rx_done_ms = stamp;
            rx_timed   = bs_tx_slots::rxStampIsThisPackets(now_rx, stamp, toa);
        }
        else
        {
            rx_done_ms    = now_rx;
            rx_timed      = true;
            rx_lead_slack = config::GAP_MARGIN_NO_RX_STAMP_MS;
        }

        // SNR floor (#90 follow-up).  Defends against noise-floor
        // false-positive decodes that confuse recovery + hop tracking.
        // The threshold tracks the radio's currently-configured SF
        // because Phase A rendezvous can run at a different SF than
        // operating mode.
        TR_LoRa_Comms::Stats ls_pre = {};
        lora_comms.getStats(ls_pre);
        const float min_snr = loraMinValidSnrDb(lora_comms.currentSpreadingFactor());
        if (ls_pre.last_snr < min_snr)
        {
            lora_low_snr_drops++;
            ESP_LOGW(TAG, "[RX] Drop: SNR %.1f dB < %.1f dB floor "
                          "(SF%u) — likely noise-floor false positive",
                     (double)ls_pre.last_snr, (double)min_snr,
                     (unsigned)lora_comms.currentSpreadingFactor());
            // Fall through; the `if (rx_packet_accepted)` guard below
            // skips state updates while letting the rest of loop_bs
            // (serviceUplink etc.) keep running on schedule.
        }
        else
        {
            rx_packet_accepted = true;
        }
    }

    if (rx_packet_accepted)
    {
        // #384: last_packet_ms deliberately NOT bumped here — this point is
        // before the network-id filter, so foreign-network packets (or any
        // SNR-passing decode of the right shape) counted as proof of life.
        // That suppressed silence recovery and, worse, satisfied the cmd-10
        // VERIFYING predicate ("any last_packet_ms increase = the rocket
        // followed us"), committing a new frequency to NVS on the strength
        // of somebody else's traffic and stranding the BS on a channel our
        // rocket isn't on. The bump now lives in the two netid-matched
        // branches below (beacon + telemetry).

        // --- Name beacon: [0xBE][network_id][rocket_id][unit_name...] ---
        // #384: a telemetry frame whose first byte (network_id) happens to
        // equal LORA_BEACON_SYNC (0xBE = nid 190) would otherwise parse as a
        // beacon and shadow 100% of telemetry. Inert today (boot forces
        // nid 0), so require the frame not to be telemetry: its header's
        // version, type and length must not agree (loraTelemetryLenOk). Since
        // v6 the length alone cannot say: a v5 rocket pads its beacon only
        // around 22 and 55, so a 20-character name sends 23 bytes, v6's SLOW.
        const bool rx_telem = rx_len >= sizeof(LoRaFrameHeader)
            && loraTelemetryLenOk(loraFrameVersion(rx_buf[offsetof(LoRaFrameHeader, ver_type)]),
                                  loraFrameType(rx_buf[offsetof(LoRaFrameHeader, ver_type)]), rx_len);
        if (rx_len >= 3 && rx_len < SIZE_OF_LORA_FAST && !rx_telem && rx_buf[0] == LORA_BEACON_SYNC)
        {
            uint8_t bcn_nid = rx_buf[1];
            uint8_t bcn_rid = rx_buf[2];
            if (bcn_nid == network_id)
            {
                last_packet_ms = millis();  // netid-matched proof of life (#384)
                int slot = findOrAllocRocket(bcn_rid);
                LoraBeaconFields bcn;
                if (slot >= 0 && rx_len > 3 && loraBeaconParse(rx_buf, rx_len, bcn))
                {
                    TrackedRocket& tr = tracked_rockets[slot];
                    static_assert(sizeof(bcn.name) == sizeof(tr.unit_name), "beacon name fits the tracker");
                    // Three-rocket support: two rockets on one rid take turns
                    // naming it. Compared against the last BEACON on this rid
                    // (none yet since allocation/eviction = not a change; a
                    // name remembered from NVS is no beacon). What is compared
                    // is the beacon's unit ID when it carries one, else its
                    // name (bs_board_id::beaconIdent): two boards with the
                    // same name are two, and one board renamed is one.
                    char ident[bs_board_id::kIdentLen];
                    bs_board_id::beaconIdent(bcn.name, bcn.has_uid, bcn.uid, ident);
                    noteDupEdge(slot, bs_dup_detect::onBeacon(tr.dup, tr.board.ident, ident));
                    // Which board this rid is, for the apps ("rui").
                    if (bs_board_id::onBeacon(tr.board, bcn.name, bcn.has_uid, bcn.uid))
                    {
                        ESP_LOGI(TAG, "[RX] Beacon: rid=%u is board %s", bcn_rid,
                                 tr.board.kind == bs_board_id::Kind::Known
                                     ? tr.board.hex : "(no unit ID: older rocket firmware)");
                    }
                    memcpy(tr.unit_name, bcn.name, sizeof(tr.unit_name));
                    rememberRocketName(bcn_rid, tr.unit_name);
                    tr.last_seen_ms = millis();
                    ESP_LOGI(TAG, "[RX] Beacon: rid=%u name=%s",
                             bcn_rid, tr.unit_name);
                }
            }
        }
        // --- Telemetry packet: FAST or SLOW, v8 down to v5 ---
        // (#570: no literal here — a stale "(73)" outlived two frame diets.)
        else if (loraIsTelemetryLen(rx_len))
        {
            // #850: both frames open with the same 7-byte LoRaFrameHeader, so
            // the routing fields and ver_type can be read before we know which
            // frame this is. That is the whole point of the shared prefix.
            LoRaFrameHeader hdr{};
            memcpy(&hdr, rx_buf, sizeof(hdr));
            const uint8_t frame_ver  = loraFrameVersion(hdr.ver_type);
            const uint8_t frame_type = loraFrameType(hdr.ver_type);

            // #837 item 14: the version is now CHECKED, not decorative. Before
            // this it was never transmitted at all and `rx_len` was the only
            // guard — which two frame sizes would have quietly defeated, since
            // a stale build's 65 B frame is neither of ours but a future
            // layout change at the same length would have been invisible.
            // Type and length must agree. A frame claiming SLOW at 55 bytes is
            // corrupt in a way the CRC did not catch, and decoding it would
            // read 28 bytes past the struct. Each older rocket's SLOW frame is
            // shorter and still read.
            const bool len_ok = loraTelemetryLenOk(frame_ver, frame_type, rx_len);

            // Header only for now — enough for the network filter and the slot
            // lookup below. The payload is merged into the per-rocket
            // accumulator once we know which rocket it belongs to.
            LoRaDataSI decoded = {};
            sensor_converter.unpackLoRaHeader(hdr, decoded);

            // Drop ladder, most-fundamental first: a frame we cannot parse,
            // then one we can parse but is malformed, then one that parses
            // fine but belongs to somebody else's network.
            if (loraSlowLenForVersion(frame_ver) == 0)   // no version this build reads
            {
                lora_size_mismatch_drops++;
                lora_size_last_drop_ms = millis();
                if (lora_size_mismatch_drops == 1 || lora_size_mismatch_drops % 100 == 0)
                {
                    ESP_LOGW(TAG, "[RX] Drop: LoRa proto v%u != ours v%u (%lu dropped) "
                                  "— rocket and base station flashed from different builds",
                             (unsigned)frame_ver, (unsigned)LORA_PROTO_VERSION,
                             (unsigned long)lora_size_mismatch_drops);
                }
            }
            else if (!len_ok)
            {
                lora_size_mismatch_drops++;
                lora_size_last_drop_ms = millis();
                ESP_LOGW(TAG, "[RX] Drop: frame type %u with %u bytes (fast=%u slow=%u)",
                         (unsigned)frame_type, (unsigned)rx_len,
                         (unsigned)SIZE_OF_LORA_FAST, (unsigned)SIZE_OF_LORA_SLOW);
            }
            // Filter by network_id
            else if (decoded.network_id != network_id)
            {
                // Not our network — drop.  Previously fully silent (#329): if
                // the rocket's nid drifts from the BS default (0, #136), every
                // packet lands here and the flight log stays empty with no
                // clue why.  Count it + a throttled warning so it's attributable.
                lora_netid_mismatch_drops++;
                lora_netid_last_drop_ms = millis();   // #150: recency for BLE reporting
                lora_netid_last_heard = decoded.network_id;
                if (lora_netid_mismatch_drops == 1 ||
                    lora_netid_mismatch_drops % 100 == 0)
                {
                    ESP_LOGW(TAG, "[RX] Drop: network_id %u != ours %u "
                                  "(%lu dropped) — rocket on a different network?",
                             (unsigned)decoded.network_id, (unsigned)network_id,
                             (unsigned long)lora_netid_mismatch_drops);
                }
            }
            // Three-rocket limit: the tracker follows one rocket per transmit
            // slot. A fourth live rocket is turned away here, before it can
            // claim an entry, focus or a log row; it is followed once one of
            // the three has gone quiet (bs_log_policy::replaceableIndex).
            else if (!trackerAdmits(decoded.rocket_id))
            {
                lora_tracker_full_drops++;
                if (lora_tracker_full_drops == 1 || lora_tracker_full_drops % 100 == 0)
                {
                    ESP_LOGW(TAG, "[RX] Drop: rocket %u, already following %d rockets "
                                  "(%lu dropped)",
                             (unsigned)decoded.rocket_id, MAX_TRACKED_ROCKETS,
                             (unsigned long)lora_tracker_full_drops);
                }
            }
            else
            {
                last_packet_ms = millis();  // netid-matched proof of life (#384)
                // #506: learn the downlink cadence from the TELEMETRY stream only.
                // Beacons are sporadic (~2 s) and would corrupt the estimate; this
                // is the steady ~500 ms stream whose gaps the uplink aims for.
                // #570: and ONLY from the FOCUSED rocket — with two rockets up,
                // feeding every packet drove the learned period toward the
                // inter-rocket spacing (~100-400 ms) instead of the true
                // per-rocket ~500 ms, collapsing the #506 TX window until
                // mayStartTx stopped gating and uplinks fired blind over
                // downlinks. (No focus yet → isFocusedRocket is true for all,
                // so single-rocket learning is unchanged.)
                if (isFocusedRocket(decoded.rocket_id))
                {
                    const int known = slotOfRid(decoded.rocket_id);
                    rx_cadence.onPacket(last_packet_ms, known >= 0 &&
                        bs_hop_follow::listenTurnNext(tracked_rockets[known].hop));
                }

                // Route to per-rocket tracker
                int slot = findOrAllocRocket(decoded.rocket_id);

                // #850: FORWARD-FILL. Each frame carries only its own subset,
                // so seed from this rocket's last known state and let the frame
                // overwrite what it actually contains. `decoded` is therefore
                // always the complete picture — which is what lets every
                // consumer below (CSV row, BLE telemetry, logging policy) stay
                // written against a whole telemetry record, and what makes the
                // CSV a rectangular table with a row per received packet rather
                // than alternating half-empty rows.
                //
                // The unpackers deliberately do not clear the fields they do
                // not carry; see the note in TR_Sensor_Data_Converter.cpp.
                if (slot >= 0)
                {
                    decoded = tracked_rockets[slot].last_data;
                }
                if (frame_type == LORA_FRAME_SLOW && rx_len == SIZE_OF_LORA_SLOW_V5)
                {
                    sensor_converter.unpackLoRaSlowV5Bytes(rx_buf, decoded);   // a v5 rocket
                    bs_region_old_slow_ms = millis();
                }
                else if (frame_type == LORA_FRAME_SLOW && rx_len == SIZE_OF_LORA_SLOW_V6)
                {
                    sensor_converter.unpackLoRaSlowV6Bytes(rx_buf, decoded);   // a v6 rocket: no region
                    bs_region_old_slow_ms = millis();
                }
                else if (frame_type == LORA_FRAME_SLOW)
                {
                    if (rx_len == SIZE_OF_LORA_SLOW_V7)
                        sensor_converter.unpackLoRaSlowV7Bytes(rx_buf, decoded);   // a v7 rocket: no pyro, no flight ID
                    else
                        sensor_converter.unpackLoRaSlowBytes(rx_buf, decoded);
                    bsRegionHeard(slot, decoded.region);   // v7: the rocket leads, we follow
                }
                else
                {
                    sensor_converter.unpackLoRaFastBytes(rx_buf, decoded);
                }

                TR_LoRa_Comms::Stats ls = {};
                lora_comms.getStats(ls);

                // Observed-loss attribution (#105, #2008).  The rocket's free-
                // running seq, read against the time since its last frame
                // (loraClassifySeqGap), gives the frames missed: lost in a
                // short gap, an outage in one of 10 s or more, nothing after a
                // restart (lora_tx_seq resets to 0).  last_seq is updated
                // unconditionally so the next RX gets a clean baseline either
                // way.
                int32_t prev_seq = -1;
                if (slot >= 0) {
                    prev_seq = tracked_rockets[slot].last_seq;
                    const LoraSeqGap gap = loraClassifySeqGap(
                        prev_seq, decoded.seq, millis() - tracked_rockets[slot].last_telem_ms,
                        bs_tx_slots::kPeriodMs);
                    tracked_rockets[slot].last_seq = (int32_t)decoded.seq;
                    // Three-rocket support: two seq counters interleaved on one
                    // rid are a duplicate rocket ID.
                    noteDupEdge(slot, bs_dup_detect::onTelemetry(tracked_rockets[slot].dup,
                                                                 prev_seq, decoded.seq,
                                                                 decoded.rocket_state));
                    lora_total_telem_pkts++;
                    lora_total_observed_loss += gap.lost;
                    lora_total_outage_frames += gap.outage;
                    if (gap.restart) lora_seq_restarts++;
                    // A frame counter that starts over is a board that
                    // restarted, or another one switched on in its place on
                    // this rid: the last beacon no longer says which board
                    // this is. "rui" reads "not known" until the next one.
                    if (gap.restart && bs_board_id::onSeqRestart(tracked_rockets[slot].board))
                    {
                        ESP_LOGI(TAG, "[RX] rid=%u: frame counter restarted, its board is not known until it beacons",
                                 (unsigned)decoded.rocket_id);
                    }
                    // #2210: nor is the flight ID kept from before the restart
                    // this rocket's: a board that started again has prepared
                    // no flight log yet. Its next SLOW frame says.
                    if (gap.restart && frame_type != LORA_FRAME_SLOW) decoded.flight_id = 0;
                    if (hop_active_) hop_session_observed_loss += gap.lost;
                    if (hop_active_) hop_session_total_pkts++;

                    // #2157: which charges fired, as this rocket last reported
                    // it, for the phone's "pr". Its version is told by the SLOW
                    // frame alone: a v8 rocket's FAST frame is a v7 one.
                    lora_pyro::Kept& pyro = tracked_rockets[slot].pyro;
                    const lora_pyro::Kept before = pyro;
                    pyro.onFrame(decoded.rocket_state, gap.restart);
                    if (frame_type == LORA_FRAME_SLOW)
                    {
                        if (rx_len == SIZE_OF_LORA_SLOW) pyro.onReport(decoded.pyro, decoded.rocket_state);
                        else                             pyro.onNoReport();
                    }
                    if (pyro.reported() != before.reported()
                        || (pyro.reported() && pyro.appValue() != before.appValue()))
                    {
                        if (pyro.reported())
                            ESP_LOGI(TAG, "[RX] rid=%u pyro report 0x%03x (bits 0-3 fired, 4 flight computer's "
                                          "word current, 5 fault trip, 8 from a LANDED frame)",
                                     (unsigned)decoded.rocket_id, (unsigned)pyro.appValue());
                        else
                            ESP_LOGI(TAG, "[RX] rid=%u pyro: not reported", (unsigned)decoded.rocket_id);
                    }
                }

                // Convert ECEF to lat/lon — but only when the rocket reports
                // an actual GPS fix.  The rocket sometimes packs nonzero ECEF
                // even with num_sats == 0 (stale GNSS register read), which
                // would otherwise yield a "valid-looking" lat/lon while the
                // fix is invalid (#95).
                double lat_deg = NAN, lon_deg = NAN, alt_m = NAN;
                if (decoded.num_sats > 0 &&
                    (decoded.ecef_x != 0.0 || decoded.ecef_y != 0.0 || decoded.ecef_z != 0.0))
                {
                    coord.ecefToGeodetic(decoded.ecef_x, decoded.ecef_y, decoded.ecef_z,
                                         lat_deg, lon_deg, alt_m);
                }

                printTelemetry(decoded, ls.last_rssi, ls.last_snr, lat_deg, lon_deg, alt_m);

                // Base station CSV logging policy (#107, refined in #168,
                // multi-rocket in #381):
                //   • Start a log whenever a non-LANDED packet arrives and
                //     we aren't already logging.  Every flight state counts
                //     — even READY pre-flight setup is worth keeping.
                //   • Refuse to auto-open while the rocket reports LANDED
                //     (#168).  Without this gate, the close-on-LANDED-
                //     transition (below) would be immediately undone by
                //     the next LANDED packet, generating a remnant file
                //     that only contains post-landing telemetry — that's
                //     the LANDED-only files in the 5/17/26 flight folders.
                //     Operators can still capture LANDED telemetry via the
                //     manual BLE cmd 23 start, which bypasses this gate.
                //   • Close on a rocket's LANDED transition ONLY when it is
                //     the last fresh rocket flying (#381): state edges are
                //     tracked per tracked_rockets slot, so a landed rocket's
                //     repeat LANDED packets interleaved with another rocket's
                //     READY no longer read as close/reopen transitions once
                //     per packet pair (the one-file-per-second shred).
                //   • Throttled by LOG_OPEN_RETRY_MS so a persistent
                //     fopen() failure (wedged SD) doesn't log-spam.
                if (!logging_active && !log_manual_inhibit &&
                    decoded.rocket_state != LANDED &&
                    (log_last_open_attempt_ms == 0 ||
                     (millis() - log_last_open_attempt_ms) >= config::LOG_OPEN_RETRY_MS))
                {
                    log_last_open_attempt_ms = millis();
                    startLogging();
                }

                last_known_rocket_logging = decoded.logging_active;

                if (logging_active)
                {
                    // The RAW frame, not `decoded`: with FAST and SLOW
                    // interleaved, `decoded` is the forward-filled accumulator
                    // and logging it would repeat the same values and lose
                    // which fields actually arrived in this packet. lat/lon,
                    // Euler and the seq gap are all recomputed from these bytes
                    // by whatever renders the log.
                    logLoRaPacket(rx_buf, rx_len, ls.last_rssi, ls.last_snr,
                                  currentRxFreqMHz());
                }

                if (slot >= 0)
                {
                    const uint32_t now_ms = millis();
                    auto& rls = tracked_rockets[slot].log_state;
                    const bool was_inflight_armed = (rls.inflight_entry_ms != 0);

                    // Fold this packet into the rocket's own transition state:
                    // detects edges, arms/disarms its INFLIGHT safety timer,
                    // latches its freq lock (bs_log_policy #381).
                    const auto edges =
                        bs_log_policy::updateRocketLogState(rls,
                                                            decoded.rocket_state,
                                                            now_ms);
                    if (!was_inflight_armed && rls.inflight_entry_ms != 0)
                    {
                        ESP_LOGI(TAG, "[LOG] Rocket %u INFLIGHT entry — safety timer armed (%u min)",
                                 (unsigned)decoded.rocket_id,
                                 (unsigned)(config::LOG_INFLIGHT_SAFETY_MS / 60000));
                    }

                    // Freshness for the aggregate decisions below uses
                    // last_seen_ms; stamp it now (the tracker mirror further
                    // down stamps it again — idempotent).
                    tracked_rockets[slot].last_seen_ms  = now_ms;

                    // #835 item 6 residual: telemetry-only clock for the freq lock.

                    tracked_rockets[slot].last_telem_ms = now_ms;

                    bs_log_policy::RocketView views[MAX_TRACKED_ROCKETS];
                    buildRocketViews(views);   // KEEP: the landed_edge close below uses it
                    updateFreqLock(views, now_ms, "rx");

                    // Close on LANDED transition — but only when no other
                    // fresh rocket is still flying (#381). Boot edge is
                    // handled inside updateRocketLogState (no edge on a
                    // rocket's first packet), so a post-flight BS reboot
                    // seeing LANDED first doesn't produce a zero-byte file.
                    if (edges.landed_edge && logging_active)
                    {
                        if (bs_log_policy::noFreshRocketFlying(
                                views, MAX_TRACKED_ROCKETS, now_ms,
                                config::LOG_SILENCE_TIMEOUT_MS,
                                config::LOG_INFLIGHT_SAFETY_MS))
                        {
                            ESP_LOGI(TAG, "[LOG] Rocket %u LANDED (last fresh rocket) — closing flight log",
                                     (unsigned)decoded.rocket_id);
                            stopLogging();
                        }
                        else
                        {
                            ESP_LOGI(TAG, "[LOG] Rocket %u LANDED — log stays open (another rocket still active)",
                                     (unsigned)decoded.rocket_id);
                        }
                    }

                    // This rocket changing state clears the manual stop
                    // inhibit so the next flight gets logged automatically
                    // (#107). Keyed per rocket: a second rocket's steady
                    // stream no longer fabricates state changes.
                    if (edges.state_changed && log_manual_inhibit)
                    {
                        log_manual_inhibit = false;
                        ESP_LOGI(TAG, "[LOG] State change cleared manual stop inhibit");
                    }
                }

                // #150 direction B evidence: a rocket announces a live hop
                // channel — or the off-schedule marker 0xFE — while our link
                // mode is fixed.  Never legitimate (it rebooted with a stale
                // hopdis=0 or missed our disable).  Queue a cmd-17 re-push
                // immediately; the service applies the cooldown.  The 0xFE
                // case is the valuable one: the rocket is parked on the
                // shared rendezvous LISTENING for the full visit window, so
                // the push queued off this very frame lands while it can
                // still hear us.  (Direction A, and every rocket's hop
                // follow, are with the per-rocket tracker update below.)
                if (lora_hop_disabled &&
                    decoded.next_channel_idx != LORA_NEXT_CH_NO_HOP)
                {
                    hop_mode_resync_pending = true;
                }

                last_known_camera_recording = decoded.camera_recording;

                // Update per-rocket tracker
                if (slot >= 0)
                {
                    tracked_rockets[slot].last_data = decoded;
                    tracked_rockets[slot].last_rssi = ls.last_rssi;
                    tracked_rockets[slot].last_snr  = ls.last_snr;
                    tracked_rockets[slot].last_lat_deg = lat_deg;
                    tracked_rockets[slot].last_lon_deg = lon_deg;
                    tracked_rockets[slot].last_alt_m   = alt_m;
                    bs_last_fix::onPacket(tracked_rockets[slot].last_fix, lat_deg, lon_deg,
                                          (int)decoded.num_sats, millis());
                    tracked_rockets[slot].last_seen_ms = millis();
                    // #390: the stale re-push subject follows the FOCUSED
                    // rocket, not whichever packet arrived last — two live
                    // rockets used to flip active_rocket_idx per packet.
                    updateFocusOnPacket(decoded.rocket_id, millis());
                    if (decoded.rocket_id == effectiveFocusRid())
                        active_rocket_idx = (uint8_t)slot;

                    // Three-rocket support: this frame's on-air start (RX done
                    // minus its time on air at the radio's modulation) feeds
                    // the uplink gap gate and the slot controller.
                    TrackedRocket& tr = tracked_rockets[slot];
                    const uint32_t toa = loraTimeOnAirMs(rx_len,
                                                         lora_comms.currentSpreadingFactor(),
                                                         lora_bw_khz, lora_cr,
                                                         LORA_TELEM_PREAMBLE_SYMS);
                    const uint32_t start_ms = rx_done_ms - toa;
                    // It takes listening turns: its last SLOW frame said so, at
                    // a modulation that needs them (not one it has left since),
                    // and this is a frame of its schedule, not in flight.
                    if (frame_type == LORA_FRAME_SLOW) tr.slow_key = operatingChanKey();
                    const bool may_listen = loraHopNeedsListenTurns(lora_sf, lora_bw_khz, lora_cr) &&
                                            loraHopListensInState(decoded.rocket_state) &&
                                            rx_hop_ch != bs_hop_follow::kHome &&
                                            decoded.next_channel_idx < LORA_NEXT_CH_HOP_OFFSCHEDULE;
                    const bool listens    = may_listen && decoded.listen_turns;
                    if (rx_timed)
                    {
                        tr.phase.valid         = true;
                        tr.phase.start_ms      = start_ms;
                        tr.phase.heard_ms      = rx_done_ms;
                        tr.phase.chan_key      = rx_chan_key;
                        tr.phase.lead_extra_ms = rx_lead_slack;
                        tr.phase.listen_next   = listens && loraHopListenTurnAfter(decoded.seq);
                        // #2005: a hopping rocket sends no beacon behind
                        // its frame, so the frame's own length ends it.
                        tr.phase.heard_air_ms =
                            (decoded.next_channel_idx != LORA_NEXT_CH_NO_HOP && toa <= UINT16_MAX)
                                ? (uint16_t)toa : 0;
                    }
                    tr.hopping = (decoded.next_channel_idx != LORA_NEXT_CH_NO_HOP);
                    // A rid settled once stays settled through a restart, so
                    // the slot controller moves a restarted rocket at once.
                    bs_dup_detect::noteSettled(tr.dup, tr.hopping);

                    // The channel list reaches each rocket on the ground (rules:
                    // bs_boot_scan::listPushDue): the first session-channel
                    // frame from this rocket after this base station's list
                    // changed sends it the list, so both hop over the same
                    // channels from the hop start.
                    {
                        bs_boot_scan::ListPushInputs lp;
                        lp.base_hops       = hopFollowEnabled();
                        lp.base_has_list   = (skip_mask_n_ > 0 && channel_set_bw_khz_ == lora_bw_khz);
                        lp.list_gen        = chset_gen_;
                        lp.rocket_sent_gen = tr.chset_sent_gen;
                        lp.rocket_state    = decoded.rocket_state;
                        lp.frame_hopping   = tr.hopping;
                        lp.flight_locked   = freqLockedForFlight();
                        lp.radio_busy      = (uplinkBusy() ||
                                              lora_txn_state != LoRaTxnState::IDLE ||
                                              scan_passes_remaining_ != 0 ||
                                              coord_scan_state_ != CoordScanState::IDLE ||
                                              recovery_state != RecoveryState::IDLE);
                        if (bs_boot_scan::listPushDue(lp) && queueChannelSetPush(tr.rocket_id))
                        {
                            tr.chset_sent_gen = chset_gen_;
                            uint8_t active = 0;
                            for (uint8_t i = 0; i < skip_mask_n_; i++)
                                if (!loraSkipMaskTest(skip_mask_, i)) active++;
                            ESP_LOGI(TAG, "[CHSET] rid=%u on the ground: sending it this base "
                                          "station's channel list (%u/%u active)",
                                     (unsigned)tr.rocket_id, (unsigned)active,
                                     (unsigned)skip_mask_n_);
                        }
                    }

                    // Several-rocket hopping (decided 2026-12-10): fold the
                    // frame into this rocket's own hop follow.  #106/#150:
                    // only in the hop link mode at a modulation that may hop;
                    // #390: at a modulation too slow for three slots, only the
                    // focused rocket is followed.
                    if (hopFollowEnabled() && hopFollowUse(slot))
                    {
                        bs_hop_follow::FrameIn in;
                        in.next_ch_byte  = decoded.next_channel_idx;
                        in.heard_ch      = rx_hop_ch;
                        in.timed         = rx_timed;
                        in.start_ms      = start_ms;
                        in.now_ms        = millis();
                        in.lead_extra_ms = rx_lead_slack;
                        in.listens       = listens;
                        in.may_listen    = may_listen && tr.slow_key != operatingChanKey();
                        in.seq           = decoded.seq;
                        const bool drift = bs_hop_follow::onFrame(tr.hop, hopOrderBs(), in);
                        if (decoded.next_channel_idx < LORA_NEXT_CH_HOP_OFFSCHEDULE)
                            hop_last_rx_ms_ = millis();
                        if (drift && (uint32_t)(millis() - hop_order_changed_ms_) > HOP_DRIFT_GRACE_MS)
                        {
                            // The rocket's order is not ours: the skip masks
                            // drifted (a cmd-15 push missed it).  Keep
                            // following what it announces, and re-push ours
                            // (cooldown in serviceMaskDriftRepush).
                            ESP_LOGW(TAG, "[HOP] rid=%u heard on idx=%u names next=%u, "
                                          "not the next in our order (mask drift)",
                                     (unsigned)decoded.rocket_id, (unsigned)rx_hop_ch,
                                     (unsigned)decoded.next_channel_idx);
                            chset_drift_repush_pending = true;
                        }
                    }

                    // #150 direction A evidence: hop mode on here, the rocket
                    // in a hop state, announcing NO_HOP.  Legitimate briefly
                    // (older firmware during rendezvous visits and scan
                    // pauses), so it takes a run of this rocket's frames.
                    if (!lora_hop_disabled && currentHopDwell() > 0 &&
                        shouldHopInState(decoded.rocket_state))
                    {
                        if (decoded.next_channel_idx == LORA_NEXT_CH_NO_HOP)
                        {
                            if (tr.hop_mismatch < 255) tr.hop_mismatch++;
                            if (tr.hop_mismatch >= HOP_MODE_RESYNC_STREAK)
                                hop_mode_resync_pending = true;
                        }
                        else
                        {
                            tr.hop_mismatch = 0;
                        }
                    }

                    serviceTxSlotsOnFrame(slot, decoded.seq, frame_type == LORA_FRAME_FAST,
                                          rx_timed, start_ms, rx_chan_key, prev_seq, millis());
                }

                // Forward telemetry to BLE app (with rocket_id for app-side demux)
                TR_BLE_To_APP::TelemetryData ble_telem = {};
                buildBLETelemetry(decoded, ls.last_rssi, ls.last_snr,
                                  lat_deg, lon_deg, alt_m, ble_telem);
                if (slot >= 0 && tracked_rockets[slot].unit_name[0]) {
                    ble_telem.source_unit_name = tracked_rockets[slot].unit_name;
                }
                if (slot >= 0) {
                    ble_telem.source_dup_rid = tracked_rockets[slot].dup.flagged;
                    ble_telem.source_unit_id = bs_board_id::relayed(tracked_rockets[slot].board);
                    ble_telem.pyro_reported  = tracked_rockets[slot].pyro.reported();
                    ble_telem.pyro_report    = tracked_rockets[slot].pyro.appValue();
                    addLastFix(tracked_rockets[slot].last_fix, ble_telem);
                    // #2210: with the frame relayed for a SLOW frame, the one
                    // that brought it: one in six, every 3 s.
                    bsRelayFlightId(decoded, frame_type == LORA_FRAME_SLOW, ble_telem);
                }
                ble_app.sendTelemetry(ble_telem);
                rx_sent_telem_this_iter = true;   // #289
                // #2157: only with a phone that got in. An image whose Bluetooth
                // or owner check is broken must not confirm itself on a rocket's
                // packet: the old one has to come back at the next start.
                if (ble_app.isConnected()) maybeMarkOtaValid();
            }
        }
        else
        {
            // #570: count + surface (was a bare WARN — a mixed-flash size
            // mismatch dropped 100% of telemetry with no counter and nothing
            // over BLE; the netid path got this treatment in #329, this
            // didn't).
            lora_size_mismatch_drops++;
            lora_size_last_drop_ms = millis();
            ESP_LOGW(TAG, "[RX] Unexpected packet size: %u (expected %u fast, %u slow, "
                          "or a beacon) — %lu dropped; mixed-firmware flash? A 65 B "
                          "packet here is a pre-#850 rocket that still speaks the "
                          "single-frame protocol",
                     (unsigned)rx_len, (unsigned)SIZE_OF_LORA_FAST,
                     (unsigned)SIZE_OF_LORA_SLOW,
                     (unsigned long)lora_size_mismatch_drops);
        }
    }

    // Several-rocket hopping: the radio goes where the next frame is.
    serviceHopRx();

    // ==========================================================================
    // SECTION: Log lifecycle timeouts and flush
    // ==========================================================================
    // INFLIGHT safety timeout (#107, per-rocket in #381): close the log if a
    // rocket has been in INFLIGHT too long without a LANDED — lost-LoRa-
    // during-descent / stuck-rocket-state-machine — UNLESS another fresh
    // rocket is still flying (its own flight keeps the file open; the expired
    // rocket already counts as "presumed down" in that aggregate, so the log
    // closes when the last fresh rocket lands). Timers disarm in
    // stopLogging(). Does NOT inhibit the auto-restart on the next packet —
    // a rocket genuinely stuck INFLIGHT past the cap starts a fresh file and
    // the operator sees two files instead of one.
    // One view snapshot serves BOTH the freq-lock freshness sweep and the
    // INFLIGHT-safety close.
    {
        const uint32_t now_ms = millis();
        bs_log_policy::RocketView views[MAX_TRACKED_ROCKETS];
        buildRocketViews(views);

        // #835 item 6: re-evaluate the aggregate freq lock EVERY pass, not
        // only when a packet arrives.  Deliberately OUTSIDE the
        // logging_active gate below — the lock outlives the log file, and a
        // lock that only decayed while a file happened to be open would be
        // the same bug in a smaller box.  Cheap enough to run unthrottled:
        // buildRocketViews is 3 x 6 scalar copies (MAX_TRACKED_ROCKETS = 3)
        // and each aggregate is at most 3 compares, against a loop_bs that
        // vTaskDelay(1)s at 1 kHz.
        // #835 item 6 residual: also CLEAR the underlying per-rocket latch
        // once its telemetry has gone stale, not just the aggregate.
        // computeFreqLockForFlight() leaves log_state.freq_lock UNCHANGED
        // through INITIALIZATION and PRELAUNCH, so a recovered, rebooted
        // rocket's first packet would otherwise re-latch the aggregate from
        // the stale bit and re-lock the base station until READY arrived —
        // on exactly the path where the operator is trying to get the radio
        // back. Uses the RETUNE window (the longer of the two): a latch is
        // only truly dead once even the radio-moving consumers would release.
        for (int i = 0; i < MAX_TRACKED_ROCKETS; ++i)
        {
            if (bs_log_policy::freqLockExpired(views[i], now_ms,
                                               config::LOG_INFLIGHT_SAFETY_MS))
            {
                tracked_rockets[i].log_state.freq_lock = false;
                views[i].freq_lock                     = false;
                ESP_LOGW(TAG, "[LOG] Per-rocket freq latch cleared: rid=%u "
                              "no telemetry for %lu s",
                         (unsigned)tracked_rockets[i].rocket_id,
                         (unsigned long)((now_ms -
                                          tracked_rockets[i].last_telem_ms) / 1000U));
            }
        }

        updateFreqLock(views, now_ms, "freshness sweep");

        if (logging_active &&
            bs_log_policy::anySafetyExpired(views, MAX_TRACKED_ROCKETS, now_ms,
                                            config::LOG_INFLIGHT_SAFETY_MS) &&
            bs_log_policy::noFreshRocketFlying(views, MAX_TRACKED_ROCKETS, now_ms,
                                               config::LOG_SILENCE_TIMEOUT_MS,
                                               config::LOG_INFLIGHT_SAFETY_MS))
        {
            ESP_LOGW(TAG, "[LOG] INFLIGHT safety timeout (%u min), closing log",
                     (unsigned)(config::LOG_INFLIGHT_SAFETY_MS / 60000));
            stopLogging();
        }
    }

    // Silence timeout: close log if no packets for LOG_SILENCE_TIMEOUT_MS
    // (5 min, #137).  Applies in every rocket state — pre-#137 this was 30 s
    // which closed mid-flight on altitude-driven RX gaps near apogee, but
    // bumping to 5 min handles even the worst-case descent silence on the
    // Estes-class flights we test with while still flushing the log a
    // reasonable interval after the rocket is powered off post-recovery.
    if (logging_active &&
        (millis() - log_last_write_ms) >= config::LOG_SILENCE_TIMEOUT_MS)
    {
        ESP_LOGW(TAG, "[LOG] Silence timeout (state=%s), closing log file",
                 rocketStateToString(lastSeenRocketState()));
        stopLogging();
    }

    // The writer task flushes the log (#2000). A failed open there stops
    // logging here, and the auto-start retries.
    serviceLogWriterFeedback();

    // ==========================================================================
    // SECTION: Battery read and standalone BLE update
    // ==========================================================================
    // Periodic battery read + standalone BLE update
    if (millis() - last_battery_ms >= config::PWR_UPDATE_PERIOD_MS)
    {
        last_battery_ms = millis();
        // Skip the I2C gauge poll while an OTA is in flight (#17): the slot's
        // flash erases (a 4 KB sector at a time as chunks arrive) collide
        // with the gauge transaction, logging spurious
        // i2c_master_transmit_receive failures. The telemetry push below
        // still runs so the app sees liveness + OTA status during the flash.
        if (!ble_app.isOtaActive())
        {
            updateBattery();
            // V3: reconcile the flight-pack charger (presence detect, config
            // re-apply after plug-in / watchdog, 40 s WD kick, status/fault
            // transition logs). Cheap no-op while no charge input is present.
            if (config::HAS_PACK_CHARGER)
            {
                pack_charger.service();
            }
        }

        // Always push base station stats to BLE, even without LoRa packets,
        // so BS battery / logging state / RSSI stay live.  Tag each push
        // with a freshness status (#95) so the iOS app can distinguish:
        //   • LIVE    — re-pushing telemetry that's still recent
        //   • STALE   — re-pushing cached telemetry older than the threshold
        //               (iOS dims + shows "stale (Ns ago)")
        //   • SYNCING — no rocket has ever been caught
        //               (iOS hides rocket fields, shows "Searching for rocket…")
        // The RX path always sends LIVE because it fires on a fresh decode.
        if (ble_app.isConnected())
        {
            TR_BLE_To_APP::TelemetryData ble_telem = {};
            auto& tr = tracked_rockets[active_rocket_idx];
            if (tr.active)
            {
                buildBLETelemetry(tr.last_data, tr.last_rssi, tr.last_snr,
                                  tr.last_lat_deg, tr.last_lon_deg, tr.last_alt_m, ble_telem);
                if (tr.unit_name[0]) {
                    ble_telem.source_unit_name = tr.unit_name;
                }
                ble_telem.source_dup_rid = tr.dup.flagged;
                ble_telem.source_unit_id = bs_board_id::relayed(tr.board);
                ble_telem.pyro_reported  = tr.pyro.reported();
                ble_telem.pyro_report    = tr.pyro.appValue();
                addLastFix(tr.last_fix, ble_telem);
                // #2210: and with every third of these pushes (6 s), for a
                // phone that connects once the rocket has gone quiet.
                static uint8_t fid_push = 0;
                bsRelayFlightId(tr.last_data, ++fid_push % 3 == 0, ble_telem);
                const uint32_t age_ms = millis() - tr.last_seen_ms;
                if (age_ms > config::BLE_TELEMETRY_STALE_MS)
                {
                    ble_telem.data_status = TR_BLE_To_APP::TelemetryData::DataStatus::STALE;
                    ble_telem.data_age_ms = age_ms;
                }
            }
            else
            {
                // No rocket tracked — publish base-station-only fields with
                // a SYNCING tag so the iOS app shows "Searching for rocket…"
                // rather than rendering the empty zero-init values as if
                // they were a rocket sitting in INIT.
                LoRaDataSI empty = {};
                buildBLETelemetry(empty, NAN, NAN, NAN, NAN, NAN, ble_telem);
                ble_telem.data_status = TR_BLE_To_APP::TelemetryData::DataStatus::SYNCING;
            }
            // #289: skip this push if the RX path already sent a fresher frame
            // this iteration — the periodic push exists to keep BS stats/liveness
            // current when no packet arrived, so it's redundant right after a
            // fresh decode.  The battery read above still runs every period.
            if (!rx_sent_telem_this_iter)
            {
                ble_app.sendTelemetry(ble_telem);
                maybeMarkOtaValid();
            }

            // Flash-space stats for the app's storage bar (every ~5 s).
            static uint32_t last_bs_storage_ms = 0;
            const uint32_t now_bs = millis();
            if (now_bs - last_bs_storage_ms >= 5000U)
            {
                last_bs_storage_ms = now_bs;
                BaseStationStorageStatsData bss = {};
                uint64_t total = 0, used = 0;
                const bool mounted = bsQueryStorage(total, used);
                bss.total_bytes = total;
                bss.used_bytes  = used;
                bss.free_bytes  = (total > used) ? (total - used) : 0;
                bss.backend = using_internal_flash ? 0 : (using_external_flash ? 2 : 1);
                bss.flags   = (mounted         ? BSS_FLAG_MOUNTED  : 0)
                            | (storage_demoted ? BSS_FLAG_FALLBACK : 0)
                            | (bs_storage_policy::recovered(storage_demoted, nand_attempts)
                                               ? BSS_FLAG_RETRIED  : 0);
                ble_app.sendStorageStats(0xCD, reinterpret_cast<const uint8_t*>(&bss), sizeof(bss));
            }
        }
    }

    // ==========================================================================
    // SECTION: BLE command dispatch
    // ==========================================================================
    // Handle BLE commands (file list, delete, download)
    ble_app.loop();

    // Detect BLE connect (rising edge) — no auto-config send since
    // the base station's cached config may not match the rocket's actual values
    {
        static bool ble_was_connected = false;
        bool ble_now = ble_app.isConnected();
        ble_was_connected = ble_now;
    }

    uint8_t ble_cmd = ble_app.getCommand();
    if (ble_cmd == BLE_BS_CMD_FILE_LIST)
    {
        handleFileListCommand();
    }
    else if (ble_cmd == BLE_BS_CMD_FILE_DELETE)
    {
        handleDeleteCommand();
    }
    else if (ble_cmd == BLE_BS_CMD_FILE_DOWNLOAD)
    {
        // #380: only STARTS the transfer (opens the file, captures state).
        // Chunks go out one per loop pass via serviceDownload() below, so the
        // RX/uplink/heartbeat/flush services keep running during the download.
        startDownload();
    }
    else if (ble_cmd == BLE_BS_CMD_CAMERA_TOGGLE)
    {
        // Camera toggle: send desired state (inverse of last known) so LoRa
        // retries are idempotent — won't toggle back and forth on the rocket.
        // #390: keyed to the FOCUSED rocket (state + target) — the old
        // globals read whichever rocket spoke last and broadcast to all.
        const uint8_t frid  = effectiveFocusRid();
        const int     fslot = frid ? slotOfRid(frid) : -1;
        const bool recording = (fslot >= 0)
            ? tracked_rockets[fslot].last_data.camera_recording
            : last_known_camera_recording;
        uint8_t desired = recording ? 0 : 1;
        buildUplinkPacket(1, &desired, 1, frid ? frid : 0xFF);
        ESP_LOGI(TAG, "[BLE->UPLINK] Camera %s -> rid=%u",
                 desired ? "START" : "STOP", (unsigned)(frid ? frid : 0xFF));
    }
    else if (ble_cmd == BLE_BS_CMD_LOGGING_TOGGLE)
    {
        // Logging toggle: starts/stops BOTH rocket flash recording (via LoRa
        // uplink) and base station SD card logging simultaneously.
        // Base station logging state is the toggle authority — rocket follows.
        // #390: the rocket half keys state + target off the FOCUSED rocket
        // (globals tracked whichever rocket spoke last, and the uplink hit
        // every rocket in range).
        const uint8_t frid  = effectiveFocusRid();
        const int     fslot = frid ? slotOfRid(frid) : -1;
        const bool rocket_logging = (fslot >= 0)
            ? tracked_rockets[fslot].last_data.logging_active
            : last_known_rocket_logging;
        if (!logging_active)
        {
            log_manual_inhibit = false;  // explicit start clears any prior inhibit (#107)
            startLogging();
            ESP_LOGI(TAG, "[LOG] Base station logging started (manual)");

            if (!rocket_logging)
            {
                uint8_t desired = 1;
                buildUplinkPacket(23, &desired, 1, frid ? frid : 0xFF);
                ESP_LOGI(TAG, "[BLE->UPLINK] Rocket logging START -> rid=%u",
                         (unsigned)(frid ? frid : 0xFF));
            }
        }
        else
        {
            stopLogging();
            // Sticky inhibit: don't auto-restart on the next packet.  Cleared
            // on the next rocket state change so a real next flight is still
            // captured automatically.  (#107)
            log_manual_inhibit = true;
            ESP_LOGI(TAG, "[LOG] Base station logging stopped (manual; auto-restart inhibited until state change)");

            if (rocket_logging)
            {
                uint8_t desired = 0;
                buildUplinkPacket(23, &desired, 1, frid ? frid : 0xFF);
                ESP_LOGI(TAG, "[BLE->UPLINK] Rocket logging STOP -> rid=%u",
                         (unsigned)(frid ? frid : 0xFF));
            }
        }
    }
    else if (ble_cmd == BLE_BS_CMD_SERVO_TEST_ANGLES)
    {
        // Servo test angles: relay 8-byte payload to OutComputer via LoRa uplink
        const uint8_t* payload = ble_app.getCommandPayload();
        const size_t plen = ble_app.getCommandPayloadLength();
        if (plen >= 8)
        {
            buildUplinkPacket(24, payload, 8, focusTargetRid(),   // #390: focused rocket
                              config::UPLINK_RETRIES, ble_app.getCommandAgeMs());
            ESP_LOGI(TAG, "[BLE->UPLINK] Servo test angles -> rid=%u", (unsigned)focusTargetRid());
        }
    }
    else if (ble_cmd == BLE_BS_CMD_SERVO_TEST_STOP)
    {
        // Servo test stop: relay to OutComputer via LoRa uplink
        buildUplinkPacket(25, nullptr, 0, focusTargetRid());   // #390: focused rocket
        ESP_LOGI(TAG, "[BLE->UPLINK] Servo test stop -> rid=%u", (unsigned)focusTargetRid());
    }
    else if (ble_cmd == BLE_BS_CMD_SIM_CONFIG)
    {
        // Sim config: relay to OutComputer via LoRa uplink
        // Payload is 16 bytes: [mass_g:4][thrust_n:4][burn_s:4][descent_rate_mps:4]
        const uint8_t* payload = ble_app.getCommandPayload();
        size_t payload_len = ble_app.getCommandPayloadLength();
        if (payload_len > 16) payload_len = 16;
        buildUplinkPacket(5, payload, payload_len, focusTargetRid(),   // #390: focused rocket
                          config::UPLINK_RETRIES, ble_app.getCommandAgeMs());

        if (payload_len >= 12)
        {
            float mass_g, thrust_n, burn_s;
            memcpy(&mass_g,   payload + 0, 4);
            memcpy(&thrust_n, payload + 4, 4);
            memcpy(&burn_s,   payload + 8, 4);
            float descent = 0.0f;
            if (payload_len >= 16)
            {
                memcpy(&descent, payload + 12, 4);
            }
            ESP_LOGI(TAG, "[BLE->UPLINK] Sim config: mass=%.0fg thrust=%.1fN burn=%.1fs descent=%.1fm/s",
                     (double)mass_g, (double)thrust_n, (double)burn_s, (double)descent);
        }
    }
    else if (ble_cmd == BLE_BS_CMD_SIM_START)
    {
        buildUplinkPacket(6, nullptr, 0, focusTargetRid(),   // #390: focused rocket
                          config::UPLINK_RETRIES, ble_app.getCommandAgeMs());
        ESP_LOGI(TAG, "[BLE->UPLINK] Sim start -> rid=%u", (unsigned)focusTargetRid());
    }
    else if (ble_cmd == BLE_BS_CMD_SIM_STOP)
    {
        buildUplinkPacket(7, nullptr, 0, focusTargetRid());   // #390: focused rocket
        ESP_LOGI(TAG, "[BLE->UPLINK] Sim stop -> rid=%u", (unsigned)focusTargetRid());
    }
    else if (ble_cmd == BLE_BS_CMD_TIME_SYNC)
    {
        // Time sync from phone: [year_lo][year_hi][month][day][hour][minute][second]
        const uint8_t* payload = ble_app.getCommandPayload();
        size_t payload_len = ble_app.getCommandPayloadLength();
        if (payload_len >= 7)
        {
            sync_year   = (uint16_t)payload[0] | ((uint16_t)payload[1] << 8);
            sync_month  = payload[2];
            sync_day    = payload[3];
            sync_hour   = payload[4];
            sync_minute = payload[5];
            sync_second = payload[6];
            time_sync_millis = millis();
            time_synced = true;

            ESP_LOGI(TAG, "[BLE] Time synced: %04u-%02u-%02u %02u:%02u:%02u UTC",
                     sync_year, sync_month, sync_day,
                     sync_hour, sync_minute, sync_second);

            // If a sequential-named log was opened before sync arrived,
            // promote it to its proper timestamped name now (#168).
            renameOpenLogIfSequential();
        }
    }
    else if (ble_cmd == BLE_BS_CMD_SET_PHONE_FIX)
    {
        // Where the base station actually is.  Logged, never acted on --
        // nothing in the BS behaviour depends on this, it exists purely so
        // the CSV records the range.
        const uint8_t* payload = ble_app.getCommandPayload();
        size_t payload_len = ble_app.getCommandPayloadLength();
        if (payload_len >= 11)
        {
            int32_t lat_e7, lon_e7;
            int16_t alt_m;
            memcpy(&lat_e7, payload + 0, 4);
            memcpy(&lon_e7, payload + 4, 4);
            memcpy(&alt_m,  payload + 8, 2);
            const uint8_t h_acc_m = payload[10];
            logPhoneFixEvent(lat_e7, lon_e7, alt_m, h_acc_m);
            ESP_LOGI(TAG, "[LOG] phone fix %.7f, %.7f alt=%d hacc=%u%s",
                     (double)lat_e7 * 1e-7, (double)lon_e7 * 1e-7,
                     (int)alt_m, (unsigned)h_acc_m,
                     logging_active ? "" : " (no session open -- not logged)");
        }
    }
    else if (ble_cmd == BLE_BS_CMD_LORA_RECONFIG)
    {
        // LoRa reconfiguration — transactional (issue #71).  The base
        // station relays the new config to every rocket on the OLD channel,
        // then switches to NEW and verifies the rocket joined before
        // committing to NVS.  On timeout, both sides stay on OLD and the
        // silence-recovery layer heals any residual divergence.
        const uint8_t* payload = ble_app.getCommandPayload();
        size_t payload_len = ble_app.getCommandPayloadLength();
        if (payload_len >= 11)
        {
            float new_freq, new_bw;
            memcpy(&new_freq, payload + 0, 4);
            memcpy(&new_bw,   payload + 4, 4);
            uint8_t new_sf   = payload[8];
            uint8_t new_cr   = payload[9];
            int8_t  new_pwr  = (int8_t)payload[10];
            startLoRaTransaction(new_freq, new_bw, new_sf, new_cr, new_pwr);
        }
    }
    // #285: ble_cmd 12/13/14/65/66 (servo / PID / servo-enable / flight stabilization /
    // fin-layout config relay to the rocket) were removed.  The base station
    // is a read-only display of the active rocket and never configures it: the
    // iOS app gates all config editing to a direct rocket connection
    // (SettingsView renders base stations read-only; ActiveRocketSyncer never
    // pushes a profile to a BS).  These relays were therefore unreachable dead
    // paths — and a foot-gun if a future app build ever sent config to a BS —
    // so they are intentionally absent.  Rocket config flows app->rocket over
    // a direct BLE link only.
    else if (ble_cmd == LORA_CMD_SET_HOP_DISABLED)
    {
        // BS-controlled hop enable/disable (#106).  Persist locally,
        // re-tune to lora_freq_mhz immediately if we were tracking a hop,
        // and uplink the same byte to the rocket so both sides agree.
        const uint8_t* payload = ble_app.getCommandPayload();
        size_t payload_len = ble_app.getCommandPayloadLength();
        if (payload_len >= 1)
        {
            const bool new_disabled = (payload[0] != 0);
            if (new_disabled != lora_hop_disabled &&
                !loraHopModeSendAllowed(freqLockedForFlight()))
            {
                // #1147 item 5, #2016: buildUplinkPacket defaults to target_rid
                // 0xFF, so a change for a rocket on the pad was broadcast to
                // every airborne rocket on the network: an enable put it on a
                // schedule, a disable took it off one. Either way it is refused
                // here, so the command never goes out (the rocket refuses only
                // the enable; see loraHopModeSendAllowed). sendCurrentConfig()
                // snaps the app's picker back.
                ESP_LOGW(TAG, "[BLE] Hop %s REFUSED: a rocket is locked for flight (#1147, #2016)",
                         new_disabled ? "disable" : "enable");
                sendCurrentConfig();
            }
            else if (!new_disabled && currentHopDwell() == 0)
            {
                // #150: the current modulation can't fit one packet inside
                // the FCC dwell budget — refuse the enable and re-send
                // config so the app's picker snaps back.  The app also
                // greys the option via "lhdw" == 0; this is the belt to
                // that brace.
                ESP_LOGW(TAG, "[BLE] Hop enable REFUSED: dwell=0 at SF%u/BW%.0f",
                         (unsigned)lora_sf, (double)lora_bw_khz);
                sendCurrentConfig();
            }
            else if (new_disabled && !lora_hop_disabled && hop_active_)
            {
                // #150 (review): we are FOLLOWING a hop — drain the
                // disable retries on the channel the rocket is listening
                // on before we stop following and retune away.  Keep
                // tracking the hop while the retries run; the flag flip,
                // NVS persist, retune, and config readback happen in
                // serviceHopDisableDrain() once the queue empties (or the
                // deadline passes).  No sendCurrentConfig() here: the app
                // keeps its optimistic picker state and gets one clean
                // readback when the mode actually commits (~1 s).
                hop_disable_drain_deadline_ms =
                    millis() + (loraHopNeedsListenTurns(lora_sf, lora_bw_khz, lora_cr)
                                    ? HOP_DISABLE_DRAIN_LISTEN_MS : HOP_DISABLE_DRAIN_MAX_MS);
                buildUplinkPacket(LORA_CMD_SET_HOP_DISABLED, payload, 1);
                ESP_LOGI(TAG, "[BLE->UPLINK] Hop disable: draining retries on the hop channel first");
            }
            else
            {
                hop_disable_drain_deadline_ms = 0;  // an enable cancels a pending drain
                if (new_disabled != lora_hop_disabled)
                {
                    lora_hop_disabled = new_disabled;
                    prefs.begin("lora", false);
                    prefs.putUChar("hopdis", lora_hop_disabled ? 1 : 0);
                    prefs.end();
                    // serviceHopRx drops every rocket's hop follow and, in
                    // the fixed mode, returns the radio to lora_freq_mhz.
                    hop_needs_retune_ = true;
                    hopMismatchResetAll();          // fresh mode, fresh evidence
                }
                if (!new_disabled)
                {
                    // #150: hold heartbeats through the rocket's deferred
                    // activation + bootstrap so we're listening when the
                    // handoff packets arrive.
                    heartbeat_hold_until_ms = millis() + HEARTBEAT_HOLD_AFTER_ENABLE_MS;
                }
                buildUplinkPacket(LORA_CMD_SET_HOP_DISABLED, payload, 1);
                ESP_LOGI(TAG, "[BLE->UPLINK] Hop disable: %s",
                         lora_hop_disabled ? "DISABLED (fixed freq)" : "ENABLED");
                sendCurrentConfig();
            }
        }
    }
    else if (ble_cmd == LORA_CMD_SET_HOP_TX_POWER)
    {
        // The hopping power the user picked: [dbm:i8] (decided 2026-12-11:
        // both ends hop at the most the region allows; the user may pick
        // another power, above the limit too, and the apps warn). This base
        // station takes it and relays it to every rocket it hears. No
        // transaction: power does not move the channel, so both ends keep
        // hearing each other, and it works while hopping, unlike cmd 10.
        // Refused while a rocket flies, like cmd 17, so a pick for the pad
        // cannot change an airborne rocket. RAM only on both ends.
        const uint8_t* payload = ble_app.getCommandPayload();
        const size_t payload_len = ble_app.getCommandPayloadLength();
        if (payload_len >= 1)
        {
            if (freqLockedForFlight())
            {
                ESP_LOGW(TAG, "[BLE] Hopping power REFUSED: a rocket is in flight");
            }
            else
            {
                const int8_t pick = loraTxPickClamp((int8_t)payload[0]);
                bs_hop_tx_pick   = pick;
                bs_hop_tx_picked = true;
                const uint8_t relay = (uint8_t)pick;
                buildUplinkPacket(LORA_CMD_SET_HOP_TX_POWER, &relay, 1);
                ESP_LOGI(TAG, "[BLE->UPLINK] Hopping power: %d dBm (%s); one channel %d dBm",
                         (int)pick,
                         loraRegionTxAboveLimit(loraActiveRegion(), true, pick)
                             ? "above the region's limit" : "within the region's limit",
                         (int)bsUplinkTxDbm(false));
            }
            sendCurrentConfig();   // the app's stepper snaps to what is in force
        }
    }
    else if (ble_cmd == BLE_BS_CMD_CONFIG_READBACK)
    {
        // Config readback request
        sendCurrentConfig();
    }
    // ---- Device Identity Commands ----
    else if (ble_cmd == BLE_BS_CMD_SET_UNIT_NAME)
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
            Preferences id_prefs;
            id_prefs.begin("identity", false);
            id_prefs.putBytes("un", new_name, strlen(new_name) + 1);
            id_prefs.end();
            ble_app.setName(unit_name);
            sendCurrentConfig();
            ESP_LOGI(TAG, "[BLE] Unit name set: %s", unit_name);
        }
    }
    else if (ble_cmd == BLE_BS_CMD_SET_NETWORK_ID)
    {
        // Set network_id — payload: [nid:1]
        const uint8_t* payload = ble_app.getCommandPayload();
        const size_t plen = ble_app.getCommandPayloadLength();
        if (plen >= 1)
        {
            network_id = payload[0];
            Preferences id_prefs;
            id_prefs.begin("identity", false);
            id_prefs.putUChar("nid", network_id);
            id_prefs.end();
            sendCurrentConfig();
            ESP_LOGI(TAG, "[BLE] Network ID set: %u", (unsigned)network_id);
        }
    }
    else if (ble_cmd == BLE_BS_CMD_SET_FOCUS_ROCKET)
    {
        // #390: pin the radio focus to one rocket. Payload: [rid], 0 = back
        // to auto (sticky first-heard). RAM-only on purpose — the app owns
        // the choice and re-sends it on every BLE connect, so a BS reboot
        // can't resurrect a stale pin.
        const uint8_t* payload = ble_app.getCommandPayload();
        const size_t plen = ble_app.getCommandPayloadLength();
        if (plen >= 1)
        {
            focus_rid_pinned = payload[0];
            const int fslot = focus_rid_pinned ? slotOfRid(focus_rid_pinned) : -1;
            if (fslot >= 0)
            {
                // Re-point the BLE re-push subject immediately so the app's
                // stale banner describes the newly focused rocket without
                // waiting for its next packet.
                active_rocket_idx = (uint8_t)fslot;
            }
            // Log the EFFECTIVE focus: on a pin-clear the subject falls back
            // to the auto rid, whose tracked-ness is what matters (checking
            // the cleared pin's slot printed "not heard yet" for a rocket
            // the BS was actively receiving).
            const uint8_t log_rid = focus_rid_pinned ? focus_rid_pinned : focus_rid_auto;
            const int log_slot = log_rid ? slotOfRid(log_rid) : -1;
            ESP_LOGI(TAG, "[FOCUS] %s rid=%u (%s)",
                     focus_rid_pinned ? "Pinned to" : "Auto (pin cleared),",
                     (unsigned)log_rid,
                     log_slot >= 0 ? "tracked" : "not heard yet");
        }
    }
    else if (ble_cmd == BLE_BS_CMD_SET_BS_LOGGING)
    {
        // #390: BS-only CSV logging control for the app's base-station
        // screen. Payload: [on]. Unlike legacy cmd 23 this never uplinks a
        // rocket-logging command; same manual-inhibit semantics (#107).
        const uint8_t* payload = ble_app.getCommandPayload();
        const size_t plen = ble_app.getCommandPayloadLength();
        if (plen >= 1)
        {
            const bool want_on = (payload[0] != 0);
            if (want_on && !logging_active)
            {
                log_manual_inhibit = false;
                startLogging();
                ESP_LOGI(TAG, "[LOG] Base station logging started (manual, BS-only cmd)");
            }
            else if (!want_on && logging_active)
            {
                stopLogging();
                log_manual_inhibit = true;
                ESP_LOGI(TAG, "[LOG] Base station logging stopped (manual, BS-only cmd; auto-restart inhibited until state change)");
            }
        }
    }
    else if (ble_cmd == BLE_BS_CMD_SET_LORA_REGION)
    {
        // LoRa region override for this base station: [code], 0 = Automatic.
        // The app sends the rocket the same byte (directly, or relayed with
        // cmd 50 as uplink LORA_CMD_SET_REGION).
        const uint8_t* payload = ble_app.getCommandPayload();
        if (ble_app.getCommandPayloadLength() >= 1) applyBsRegionOverride(payload[0]);
    }
    else if (ble_cmd == BLE_BS_CMD_SET_PHONE_REGION)
    {
        // The phone's region from its own location: [code], 0 = none.
        const uint8_t* payload = ble_app.getCommandPayload();
        if (ble_app.getCommandPayloadLength() >= 1) applyBsPhoneRegion(payload[0]);
    }
    else if (ble_cmd == BLE_BS_CMD_RELAY_TO_ROCKET)
    {
        // Relay command to a specific rocket via LoRa uplink
        // Payload: [target_rid:1][inner_cmd:1][inner_payload:0..33 (bs_uplink_queue::kMaxPayload)]
        // (was documented as 0..18 — stale; the queue accepts 33, and #435's
        // cmd-28 flight stabilization point needs a 20-byte inner payload.)
        const uint8_t* payload = ble_app.getCommandPayload();
        const size_t plen = ble_app.getCommandPayloadLength();
        if (plen >= 2)
        {
            uint8_t target_rid = payload[0];
            uint8_t inner_cmd  = payload[1];
            const uint8_t* inner_payload = (plen > 2) ? &payload[2] : nullptr;
            size_t inner_len = (plen > 2) ? (plen - 2) : 0;
            const uint32_t age_ms = ble_app.getCommandAgeMs();
            // #1724: a pyro continuity test or test fire goes to one rocket,
            // never to the broadcast id every rocket on the network accepts.
            if (UplinkAddressPolicy::refuseRelay(inner_cmd, target_rid))
            {
                ESP_LOGW(TAG, "[BLE->UPLINK] Relay cmd=%u to rid=%u REFUSED: a pyro "
                              "test must name one rocket (#1724)",
                         inner_cmd, target_rid);
            }
            // Nor one that sat in this board's Bluetooth ring while its loop
            // was busy: the operator meant then, not now.
            else if (PyroTestAgePolicy::refuseOnArrival(inner_cmd, age_ms))
            {
                const uint8_t ch = (inner_len >= 1) ? inner_payload[0] : 0;
                ble_app.sendPyroTestRefusal(inner_cmd, ch, PyroTestAgePolicy::kRefusalTooOld);
                ESP_LOGW(TAG, "[BLE->UPLINK] Relay cmd=%u CH%u to rid=%u REFUSED: it waited %lu ms "
                              "(limit %lu)",
                         inner_cmd, (unsigned)ch, target_rid, (unsigned long)age_ms,
                         (unsigned long)PyroTestAgePolicy::kMaxAgeMs);
            }
            else
            {
                buildUplinkPacket(inner_cmd, inner_payload, inner_len, target_rid,
                                  config::UPLINK_RETRIES, age_ms);
                ESP_LOGI(TAG, "[BLE->UPLINK] Relay cmd=%u -> rid=%u (%u bytes)",
                         inner_cmd, target_rid, (unsigned)inner_len);
            }
        }
    }
    else if (ble_cmd == BLE_BS_CMD_FREQ_SCAN)
    {
        // Frequency scan (base-station radio, pre-launch collision avoidance).
        // Payload: [start_mhz f32][stop_mhz f32][step_khz u16][dwell_ms u16]
        // All fields are little-endian.
        //
        // Two paths (#90):
        //   • Direct: rocket isn't presumed to be hopping (no recent RX, or
        //     last seen in READY/INIT/LANDED) — scan immediately.
        //   • Coordinated: rocket is presumed hopping → cmd 16 to park it
        //     on lora_freq_mhz, scan, push cmd 15, then re-bootstrap hop.
        //
        // The coordinated trigger uses rocketLikelyHopping() so it also
        // fires when the BS recently caught the rocket in a hop state but
        // the packet's next_channel_idx was NO_HOP (bootstrap, visiting
        // rendezvous, or paused).  In all those cases a direct scan would
        // still drop the link, even though hop_active_ is currently false.
        const uint8_t* payload = ble_app.getCommandPayload();
        const size_t plen = ble_app.getCommandPayloadLength();
        // #2157 (GAP-U18): a scan takes the radio off the flight channel for its
        // whole length. The LONG window, as for a channel change: a rocket that
        // fell silent under its parachute is still in flight.
        if (freqLockedForRetune())
        {
            ESP_LOGW(TAG, "[BLE] Scan REFUSED: a rocket is in flight");
            (void)ble_app.sendStartRefusal(BLE_BS_CMD_FREQ_SCAN, 2 /* rocket INFLIGHT */);
        }
        else if (plen >= 12)
        {
            float start_mhz, stop_mhz;
            uint16_t step_khz, dwell_ms;
            memcpy(&start_mhz, payload + 0, 4);
            memcpy(&stop_mhz,  payload + 4, 4);
            memcpy(&step_khz,  payload + 8, 2);
            memcpy(&dwell_ms,  payload + 10, 2);

            // #150 (review): in fixed mode the rocket cannot legitimately
            // be hopping, and shouldHopInState(LANDED) is now true — a
            // recently-heard landed rocket would otherwise force the
            // coordinated-pause path (pointless cmd 16 + a RESUMING
            // stall) where pre-#150 the scan ran directly.
            // hopFollowEnabled(): hopping stored in a region or at a
            // modulation that cannot hop is a fixed link too.
            const bool need_coord = hopFollowEnabled() && rocketLikelyHopping(
                hop_active_, last_packet_ms, millis(),
                focusedRocketState(), COORD_HOP_RECENT_MS);   // #390

            if (!need_coord)
            {
                if (startNoiseScan(start_mhz, stop_mhz, step_khz, dwell_ms))
                {
                    ESP_LOGI(TAG, "[BLE] Scan started: %.1f..%.1f MHz, %u kHz, %u ms (×%u passes)",
                             (double)start_mhz, (double)stop_mhz,
                             (unsigned)step_khz, (unsigned)dwell_ms,
                             (unsigned)LORA_NOISE_SCAN_PASSES);
                }
                else
                {
                    ESP_LOGW(TAG, "[BLE] Scan start rejected (busy or invalid range)");
                }
            }
            else if (coord_scan_state_ != CoordScanState::IDLE)
            {
                ESP_LOGW(TAG, "[BLE] Scan rejected: coordinated scan already in progress");
            }
            else if (uplinkBusy())
            {
                ESP_LOGW(TAG, "[BLE] Scan rejected: uplink busy — retry shortly");
            }
            else
            {
                startCoordinatedScan(start_mhz, stop_mhz, step_khz, dwell_ms);
            }
        }
    }
    else if (ble_cmd == BLE_BS_CMD_SET_TX_SLOTS)
    {
        // Three-rocket support: transmit slots on/off. Payload [on]: 1 = the
        // base station runs slots (default), 0 = it stops and broadcasts a
        // release. NVS; readback "lts". Not a toggle.
        const uint8_t* payload = ble_app.getCommandPayload();
        const size_t plen = ble_app.getCommandPayloadLength();
        if (plen >= 1)
        {
            setTxSlotsEnabled(payload[0] != 0);
            sendCurrentConfig();
        }
    }
    // #1422: the mirror of the rocket-side gap — a rocket command sent to a
    // base station was acknowledged and dropped in silence. One chain here, so
    // one terminal else does it; the `!= 0` is load-bearing, because unlike the
    // rocket dispatchers this chain is not wrapped in a "command present" guard
    // and runs on every loop pass. (OTA, 70-72, never reaches it: TR_BLE_To_APP
    // handles those in place and returns without queueing.)
    else if (ble_cmd != 0)
    {
        ESP_LOGW(TAG, "[BLE] cmd=%u has no handler on this device — DROPPED "
                 "(rocket commands sent to a base station land here)",
                 (unsigned)ble_cmd);
    }

    // ==========================================================================
    // SECTION: Scan completion and periodic service chain
    // ==========================================================================
    // Service scan state machine (no-op when idle).  Must come before
    // serviceUplink so a TX retry doesn't fire while we're mid-scan —
    // the scan temporarily owns the radio's frequency.
    serviceBootScan();
    lora_comms.serviceScan();
    if (lora_comms.isScanDone())
    {
        if (scan_passes_remaining_ > 0)
        {
            // Multi-pass mode (#40 / #41 phase 3): merge this pass's
            // samples into the running max-RSSI accumulator, then
            // either kick off the next pass or finalize.
            const bool more = absorbScanPass();
            if (more)
            {
                (void)lora_comms.startScan(scan_param_start_mhz_,
                                           scan_param_stop_mhz_,
                                           scan_param_step_khz_,
                                           scan_param_dwell_ms_);
            }
            else
            {
                finalizeNoiseScan();
            }
        }
        else
        {
            // Defensive: a scan finished but we have no pass count
            // (shouldn't happen — startNoiseScan is the only path that
            // starts a scan).  Drain to keep the radio sane.
            (void)lora_comms.getScanSampleCount();
            lora_comms.consumeScanDone();
        }
    }

    // Service LoRa uplink retries (TX commands, then resume RX)
    serviceUplink();
    serviceTxSlotTimeouts(millis());
    serviceCollisionWatch(millis());

    // Advance the transactional reconfigure state machine (issue #71).
    // Must run after serviceUplink so we observe the uplink queue draining
    // to empty in the same loop iteration it happens.
    serviceLoRaTransaction();

    // Silence recovery runs after the transaction service so a freshly
    // started transaction always wins over any pending recovery cycle.
    serviceRecovery();

    // LoRa region: follow a rocket's region to its rendezvous, and sweep the
    // other regions' rendezvous channels (listening only) while none is heard.
    serviceBsRegionOverride();
    serviceBsRegionMove();
    serviceRegionSweep();

    // Mask-drift auto-recovery (#105 follow-up).  Re-pushes cmd 15 if
    // the hop RX path detected a divergence between our skip-mask and
    // the rocket's.  Cheap when no drift is pending; only acts when
    // the radio is otherwise idle.
    serviceMaskDriftRepush();

    // Hop-mode resync (#150).  Re-pushes cmd 17 if frame evidence says
    // the rocket's link mode disagrees with ours.  Same idle-only /
    // cooldown discipline as the mask repush.
    serviceHopModeResync();

    // Graceful hop-disable commit (#150 review): flips to fixed mode once
    // the disable retries have drained on the hop channel.
    serviceHopDisableDrain();

    // Auto-acquire (#136): one-shot per power cycle.  Waits to hear the
    // rocket on rendezvous, runs a noise scan, picks the quietest
    // channel, and uses the existing cmd-10 transactional flow to move
    // both ends onto it.  Inert once DONE.
    serviceAutoAcquire();

    // Heartbeat — quietly tells the rocket "we're hearing you" so its
    // slow-rendezvous timer doesn't expire during normal idle operation.
    // Gates itself on recovery/transaction state internally.
    serviceHeartbeat();

    // BLE file download — at most one 170 B chunk per pass, paced to the BLE
    // notify drain interval. No-op unless a transfer is active (#380).
    serviceDownload();

    printStats();

    // Must use vTaskDelay(1) instead of yield() on ESP-IDF.
    // yield() only yields to equal-or-higher priority tasks, so IDLE
    // (priority 0) never runs and the task watchdog fires.
    vTaskDelay(1);
}

// ==========================================================================
// SECTION: FreeRTOS entry point
// ==========================================================================

extern "C" void app_main(void)
{
    setup_bs();
    xTaskCreatePinnedToCore([](void*) { while (true) { loop_bs(); } },
                            "bs_loop", 8 * 1024, NULL, 5, NULL, 1);
}
