#include "TR_BLE_To_APP.h"

#include <cstring>
#include <cstdio>
#include <cmath>

#include <esp_app_desc.h>           // esp_app_get_description for fw version in ota_status (#8)
#include <esp_log.h>
#include <esp_random.h>             // esp_fill_random for the hello's random number (#2157)
#include <esp_system.h>             // esp_restart for the post-OTA reboot (#8)
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <nimble/nimble_port.h>
#include <nimble/nimble_port_freertos.h>
#include <host/ble_hs.h>
#include <host/ble_att.h>          // ble_att_mtu — authoritative live MTU (#283)
#include "BleChunkSize.h"          // #524: LL-fragment-aligned chunk sizing
#include "OwnerHash.h"             // #2157: the SHA-256 behind OwnerGate.h
#include "TelemetryJsonPacker.h"   // #282: the telemetry frame's fit rules (host-tested)
#include "TR_NVS.h"                // #2157: where the owner is stored
#include <host/util/util.h>
#include <services/gap/ble_svc_gap.h>
#include <services/gatt/ble_svc_gatt.h>

static const char* BLE_TAG = "BLE";

// LE PHY name for logging (#519 follow-up: 2M doubles the raw data rate).
static const char* phyName(uint8_t phy)
{
    switch (phy)
    {
        case BLE_GAP_LE_PHY_1M:    return "1M";
        case BLE_GAP_LE_PHY_2M:    return "2M";
        case BLE_GAP_LE_PHY_CODED: return "Coded";
        default:                   return "?";
    }
}

// Disconnect reasons arrive as NimBLE host codes. Controller-originated ones are
// BLE_HS_HCI_ERR(x) = 0x200 + x, so the raw number tells you nothing without the
// spec open — the 2026-08-03 bench burned real time working out that the "520"
// flooding the console was a supervision timeout and not somebody hanging up.
// Decode the handful that actually show up on this link; anything else still
// prints its number.
//
// The three worth recognising instantly:
//   520 (0x08) timeout  — link died ON AIR. Nobody asked for it: RF, PHY or
//                         connection-parameter margin. See the 1M|2M PHY fix.
//   531 (0x13) remote   — the peer hung up cleanly (app backgrounded, user tap).
//   534 (0x16) local    — we hung up. Normal after our own disconnect() call.
static const char* disconnectReasonName(int reason)
{
    switch (reason)
    {
        case BLE_HS_HCI_ERR(BLE_ERR_CONN_SPVN_TMO):    return "supervision timeout — link lost on air";
        case BLE_HS_HCI_ERR(BLE_ERR_REM_USER_CONN_TERM): return "remote user terminated";
        case BLE_HS_HCI_ERR(BLE_ERR_CONN_TERM_LOCAL):  return "terminated locally";
        case BLE_HS_HCI_ERR(BLE_ERR_CONN_ESTABLISHMENT): return "connection failed to be established";
        case BLE_HS_HCI_ERR(BLE_ERR_CONN_TERM_MIC):    return "MIC failure";
        case BLE_HS_HCI_ERR(BLE_ERR_UNSUPP_REM_FEATURE): return "unsupported remote feature";
        case BLE_HS_HCI_ERR(BLE_ERR_INSTANT_PASSED):   return "instant passed — PHY/param update desync";
        default:                                       return "see BLE_ERR_* / BLE_HS_*";
    }
}

// Max airtime for a 251-octet LL PDU on the 1M PHY, per Core spec Vol 6 Part B
// 4.5.10: (1 preamble + 4 access-address + 2 header + 251 payload + 4 MIC + 3 CRC)
// bytes = 265 * 8 us = 2120 us. The 2M figure is half that; requesting the 1M
// number is the safe ask because it covers whichever PHY the link settles on.
static constexpr uint16_t kDleTxTime1MUs = 2120;

// Spinlock protecting the command ring (#517) against races between the BLE
// callback (runs on the NimBLE host task) and the main loop reading it.
static portMUX_TYPE s_cmd_mux = portMUX_INITIALIZER_UNLOCKED;

// Spinlock around adv_status_, the status line's inputs: written by the GAP
// callbacks on the host task, copied whole by logStatus() on the loop task, so
// the line never mixes one advertising start's phase with another's deadline.
// Nothing logs while holding it.
static portMUX_TYPE s_status_mux = portMUX_INITIALIZER_UNLOCKED;

// #2157: posted by loop(), run by the host task. An owner change is on flash;
// the board can be taken back from now on, or no longer.
static struct ble_npl_event s_owner_stored_ev;
static struct ble_npl_event s_take_back_ev;

// ============================================================================
// Static instance pointer (needed for C-style NimBLE callbacks)
// ============================================================================

TR_BLE_To_APP* TR_BLE_To_APP::s_instance_ = nullptr;

// ============================================================================
// UUID helpers — convert "xxxxxxxx-xxxx-xxxx-xxxx-xxxxxxxxxxxx" to ble_uuid128_t
// ============================================================================

static ble_uuid128_t uuid128_from_string(const char* s)
{
    ble_uuid128_t u;
    u.u.type = BLE_UUID_TYPE_128;

    // Parse 32 hex chars from the UUID string (skip dashes) into 16 bytes
    // NimBLE stores 128-bit UUIDs in little-endian byte order.
    uint8_t buf[16];
    int idx = 0;
    for (int i = 0; s[i] && idx < 16; ++i)
    {
        if (s[i] == '-') continue;
        uint8_t nibble_hi = 0, nibble_lo = 0;
        // high nibble
        if      (s[i] >= '0' && s[i] <= '9') nibble_hi = s[i] - '0';
        else if (s[i] >= 'a' && s[i] <= 'f') nibble_hi = s[i] - 'a' + 10;
        else if (s[i] >= 'A' && s[i] <= 'F') nibble_hi = s[i] - 'A' + 10;
        ++i;
        if (!s[i]) break;
        // low nibble
        if      (s[i] >= '0' && s[i] <= '9') nibble_lo = s[i] - '0';
        else if (s[i] >= 'a' && s[i] <= 'f') nibble_lo = s[i] - 'a' + 10;
        else if (s[i] >= 'A' && s[i] <= 'F') nibble_lo = s[i] - 'A' + 10;
        buf[idx++] = (nibble_hi << 4) | nibble_lo;
    }

    // Reverse into little-endian
    for (int i = 0; i < 16; ++i)
    {
        u.value[i] = buf[15 - i];
    }
    return u;
}

// ============================================================================
// Pre-computed UUIDs (file-scope, initialised once)
// ============================================================================

static ble_uuid128_t s_svc_uuid;
static ble_uuid128_t s_telemetry_uuid;
static ble_uuid128_t s_command_uuid;
static ble_uuid128_t s_file_ops_uuid;
static ble_uuid128_t s_file_transfer_uuid;

static void init_uuids()
{
    static bool done = false;
    if (done) return;
    s_svc_uuid           = uuid128_from_string("4fafc201-1fb5-459e-8fcc-c5c9c331914b");
    s_telemetry_uuid     = uuid128_from_string("beb5483e-36e1-4688-b7f5-ea07361b26a8");
    s_command_uuid       = uuid128_from_string("cba1d466-344c-4be3-ab3f-189f80dd7518");
    s_file_ops_uuid      = uuid128_from_string("8d53dc1d-1db7-4cd3-868b-8a527460aa84");
    s_file_transfer_uuid = uuid128_from_string("1a2b3c4d-5e6f-7a8b-9c0d-1e2f3a4b5c6d");
    done = true;
}

// ============================================================================
// GATT service table — built as a static array for ble_gatts_count_cfg /
// ble_gatts_add_svcs.  NimBLE requires characteristic value handles be
// stored via a pointer at registration time; we point to the member
// variables of the singleton instance (s_instance_).
// ============================================================================

// Forward-declare access callback
static int gatt_access_cb(uint16_t conn_handle, uint16_t attr_handle,
                          struct ble_gatt_access_ctxt* ctxt, void* arg);

// We build the table dynamically in registerGattServices() because
// we need runtime-initialised UUID objects and handle pointers.

// ============================================================================
// Constructor
// ============================================================================

TR_BLE_To_APP::TR_BLE_To_APP(const char* device_name)
    : device_connected_(false),
      negotiated_mtu_(0),
      ll_tx_octets_(27),  // #524: pre-DLE minimum until DATA_LEN_CHG says otherwise
      telem_notify_subscribed_(false),
      conn_handle_(0),
      file_list_json_(""),
      chunk_buffer_(nullptr),
      chunk_buffer_size_(0),
      telemetry_val_handle_(0),
      command_val_handle_(0),
      file_ops_val_handle_(0),
      file_transfer_val_handle_(0),
      // 2026-12-11: erase this device's slot one sector at a time as chunks
      // arrive, not all at once in OTA_BEGIN. See TR_OTA_Backend_esp::Erase.
      ota_backend_(TR_OTA_Backend_esp::Erase::SectorAsWritten),
      ota_receiver_(ota_backend_)
{
    // Copy initial name into the mutable buffer
    strncpy(device_name_, device_name, MAX_DEVICE_NAME_LEN);
    device_name_[MAX_DEVICE_NAME_LEN] = '\0';

    ota_receiver_.setStatusCallback(&TR_BLE_To_APP::otaStatusCallback, this);

    // #1125: refuse an image built for another project or another board.
    // The project name comes from the RUNNING app (stable — it is the CMake
    // project() name, not the version string), and the board suffix from
    // TR_BOARD_OTA_SUFFIX, which the project CMakeLists derives from the same
    // TR_BOARD_SUFFIX it stamps into PROJECT_VER. Deliberately NOT read back
    // out of the running image's own version: PROJECT_VER is configure-time,
    // so an incremental build keeps the previous string, and a stale value must
    // not be able to decide whether firmware installs.
#ifdef TR_BOARD_OTA_SUFFIX
    {
        const esp_app_desc_t* self = esp_app_get_description();
        ota_receiver_.setExpectedIdentity(self ? self->project_name : nullptr,
                                          TR_BOARD_OTA_SUFFIX);
    }
#endif
}

void TR_BLE_To_APP::setName(const char* name)
{
    strncpy(device_name_, name, MAX_DEVICE_NAME_LEN);
    device_name_[MAX_DEVICE_NAME_LEN] = '\0';

    // If BLE stack is already running, update GAP name and restart advertising
    // so scanners see the new name immediately.
    if (s_instance_ == this)
    {
        int rc = ble_svc_gap_device_name_set(device_name_);
        if (rc != 0)
        {
            ESP_LOGE(BLE_TAG, "ble_svc_gap_device_name_set('%s') failed, rc=%d",
                     device_name_, rc);
        }
        ble_gap_adv_stop();
        startAdvertising();
        ESP_LOGI(BLE_TAG, "BLE name changed to: %s", device_name_);
    }
}

// ============================================================================
// NimBLE host callbacks (static)
// ============================================================================

void TR_BLE_To_APP::on_ble_hs_reset(int reason)
{
    ESP_LOGW(BLE_TAG, "NimBLE host reset, reason=%d", reason);
    if (s_instance_)
    {
        // A reset stops advertising; the next host sync starts it again.
        portENTER_CRITICAL(&s_status_mux);
        s_instance_->adv_status_.host_resets++;
        s_instance_->adv_status_.last_host_reset_reason = reason;
        s_instance_->adv_status_.adv_active = false;
        portEXIT_CRITICAL(&s_status_mux);
    }
}

void TR_BLE_To_APP::on_ble_hs_sync()
{
    ESP_LOGI(BLE_TAG, "NimBLE host synced");

    // Make sure we have proper identity address set
    int rc = ble_hs_util_ensure_addr(0);
    if (rc != 0)
    {
        ESP_LOGE(BLE_TAG, "ble_hs_util_ensure_addr failed, rc=%d", rc);
        return;
    }

    if (s_instance_)
    {
        // #541: boot counts as a "someone may be trying to connect" moment.
        s_instance_->armFastAdvWindow();
        s_instance_->startAdvertising();
    }
}

// ============================================================================
// GAP event handler
// ============================================================================

int TR_BLE_To_APP::gap_event_cb(struct ble_gap_event* event, void* arg)
{
    TR_BLE_To_APP* self = static_cast<TR_BLE_To_APP*>(arg);

    switch (event->type)
    {
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0)
        {
            struct ble_gap_conn_desc desc;
            int rc = ble_gap_conn_find(event->connect.conn_handle, &desc);
            if (rc == 0)
            {
                self->onConnect(event->connect.conn_handle, &desc);
            }
        }
        else
        {
            ESP_LOGW(BLE_TAG, "Connection failed, status=%d", event->connect.status);
            self->startAdvertising();
        }
        break;

    case BLE_GAP_EVENT_DISCONNECT:
        self->onDisconnect(event->disconnect.conn.conn_handle,
                           event->disconnect.reason);
        break;

    case BLE_GAP_EVENT_MTU:
        self->onMtuChanged(event->mtu.conn_handle, event->mtu.value);
        break;

    case BLE_GAP_EVENT_DATA_LEN_CHG:
        // #524: the LL payload size is not just a number to report — it is what we
        // size chunks against, so latch it. 27 octets means DLE did not take and
        // every notification is still fragmenting ~19 ways; downloads would stay
        // slow while we assumed otherwise. Same discipline as the connection
        // interval (#503) and the PHY.
        self->ll_tx_octets_ = event->data_len_chg.max_tx_octets;

        // Quote the resulting chunk size ONLY once the MTU is real. DLE and the
        // MTU exchange race, and iOS runs DLE first: at this point effectiveMtu()
        // is usually still 23, so a chunk size printed here would be the 170-byte
        // pre-MTU fallback — which reads exactly like DLE having failed, on the
        // very line you would check to see whether it worked. onMtuChanged() logs
        // the settled size either way.
        if (self->effectiveMtu() > tr_ble::kMinUsableMtu)
        {
            ESP_LOGI(BLE_TAG, "LL data length now: TX=%u octets (%u us), RX=%u octets "
                              "-> chunk %u bytes",
                     (unsigned)event->data_len_chg.max_tx_octets,
                     (unsigned)event->data_len_chg.max_tx_time,
                     (unsigned)event->data_len_chg.max_rx_octets,
                     (unsigned)self->getMaxChunkDataSize());
        }
        else
        {
            ESP_LOGI(BLE_TAG, "LL data length now: TX=%u octets (%u us), RX=%u octets "
                              "(chunk size pending MTU exchange)",
                     (unsigned)event->data_len_chg.max_tx_octets,
                     (unsigned)event->data_len_chg.max_tx_time,
                     (unsigned)event->data_len_chg.max_rx_octets);
        }
        break;

    case BLE_GAP_EVENT_PHY_UPDATE_COMPLETE:
        // Report the PHY we ACTUALLY ended up on, not the one we asked for — the
        // same lesson as the connection interval (#503). 2M doubles the raw rate;
        // if the peer declines we silently stay on 1M and downloads stay slow, so
        // this needs to be visible rather than assumed.
        if (event->phy_updated.status == 0)
        {
            ESP_LOGI(BLE_TAG, "PHY now: TX=%s RX=%s",
                     phyName(event->phy_updated.tx_phy),
                     phyName(event->phy_updated.rx_phy));
        }
        else
        {
            ESP_LOGW(BLE_TAG, "PHY update failed, status=%d — staying on 1M",
                     event->phy_updated.status);
        }
        break;

    case BLE_GAP_EVENT_CONN_UPDATE:
        // #503: this used to log an unconditional "Connection parameters updated,
        // status=%d" at INFO — which read as success even when it wasn't (the
        // 2026-07-14 bench logged status=554 and nobody noticed), and which never
        // said what interval we actually ENDED UP with. status=0 only means the
        // procedure completed; the peer is free to counter with its own values,
        // and iOS always will. Report the negotiated interval, not the request.
        self->onConnParamsUpdated(event->conn_update.conn_handle,
                                  event->conn_update.status);
        break;

    case BLE_GAP_EVENT_ADV_COMPLETE:
        // Advertising ended. With the #541 fast window this fires at the fast
        // phase's duration expiry — startAdvertising() then picks the slow
        // 1000 ms phase (deadline passed). Skip while connected: we advertise
        // for ONE central; re-advertising mid-connection would invite a second.
        portENTER_CRITICAL(&s_status_mux);
        self->adv_status_.adv_active = false;
        portEXIT_CRITICAL(&s_status_mux);
        if (!self->device_connected_)
        {
            self->startAdvertising();
        }
        break;

    case BLE_GAP_EVENT_SUBSCRIBE:
        ESP_LOGI(BLE_TAG, "Subscribe event: attr_handle=%u, cur_notify=%d",
                 event->subscribe.attr_handle, event->subscribe.cur_notify);
        // Track notify-enable on the telemetry/config characteristic so the
        // connect-time config push can wait until the app can actually receive
        // it (#224).
        if (event->subscribe.attr_handle == self->telemetry_val_handle_)
            self->telem_notify_subscribed_ = event->subscribe.cur_notify;
        // #2157: the hello goes out as soon as the app can hear it. A board with
        // an owner sends nothing else until the proof.
        if (event->subscribe.attr_handle == self->file_ops_val_handle_ &&
            event->subscribe.cur_notify)
            self->sendHello();
        break;

    default:
        break;
    }

    return 0;
}

// ============================================================================
// GAP event helpers
// ============================================================================

void TR_BLE_To_APP::onConnect(uint16_t conn_handle,
                               const struct ble_gap_conn_desc* desc)
{
    device_connected_ = true;
    conn_handle_ = conn_handle;
    negotiated_mtu_ = 0;  // Reset until MTU exchange completes
    ll_tx_octets_   = 27; // #524: and back to the pre-DLE minimum until DATA_LEN_CHG
    telem_notify_subscribed_ = false;
    // #524: latch the cadence the peer opened with. CONN_UPDATE only fires on a
    // CHANGE, so without this the initial parameters would never be recorded.
    eff_event_ms_ = (desc != nullptr) ? effFromDesc(*desc) : 30;

    // #2157: open at once on a board without an owner, else after the proof.
    uint8_t nonce[tr_owner::kNonceBytes];
    esp_fill_random(nonce, sizeof(nonce));
    link_no_++;
    owner_gate_.connect(nonce);
    proof_due_ms_ = owner_gate_.open()
                        ? 0 : (((uint32_t)millis() + tr_owner::kProofDeadlineMs) | 1u);
    phone_open_   = owner_gate_.open();

    // A connection ends undirected advertising in the controller.
    portENTER_CRITICAL(&s_status_mux);
    adv_status_.adv_active         = false;
    adv_status_.connects++;
    adv_status_.connected_since_ms = (uint32_t)millis();
    portEXIT_CRITICAL(&s_status_mux);

    ESP_LOGI(BLE_TAG, "Device connected! handle=%u%s", conn_handle,
             phone_open_ ? "" : ", waiting for the owner's code");

    // #524: request Data Length Extension. We had never called this, so the link
    // layer stayed at its 27-byte default PDU and every 502-byte notification was
    // fragmented into ~19 LL packets, each with its own header and inter-frame
    // spacing. 251 octets collapses that to two. Purely a request — if the peer
    // declines, the link simply stays at 27 and nothing breaks.
    //
    // Ask for the octet maximum but NOT the time maximum. BLE_HCI_SET_DATALEN_TX_TIME_MAX
    // is 0x4290 = 17040 us, which is the LE CODED PHY ceiling — the time it takes to
    // put 251 octets on air at 125 kbps. We never use Coded. On 1M the same 251 octets
    // occupy 2120 us, and on 2M about 1064 us, so asking for 17040 requests an airtime
    // budget ~8x larger than the PDU can possibly need. Controllers are expected to
    // clamp it, but it is a request no honest 1M/2M link should make, and an oversized
    // max_tx_time is one of the inputs a controller uses when deciding what fits in a
    // connection event. Ask for the real 1M ceiling instead; the octet count is what
    // actually buys the throughput, and it is unchanged.
    const int dle_rc = ble_gap_set_data_len(conn_handle,
                                            BLE_HCI_SET_DATALEN_TX_OCTETS_MAX,
                                            kDleTxTime1MUs);
    if (dle_rc != 0)
    {
        ESP_LOGW(BLE_TAG, "Data-length extension request failed, rc=%d "
                          "— staying on 27-byte LL PDUs", dle_rc);
    }

    // Ask for the LE 2M PHY. This is the throughput lever, and we had never used
    // it — the controller supports it (boot log: "Feature Config ... BLE_50:1") but
    // nobody asked, so every connection ran on 1M.
    //
    // It matters because #503 made our connection-parameter request spec-legal, and
    // that cost us speed: the old request was 7.5-20 ms — below iOS's 15 ms floor —
    // which iOS accepted anyway (status=0) and served at ~15-20 ms. Apple's envelope
    // (min >= 15 ms AND max >= min + 15 ms) means the tightest LEGAL ask is 15-30,
    // and iOS grants the top of it: we measure exactly 30 ms. So file downloads got
    // ~1.5-2x slower as the price of being correct.
    //
    // 2M doubles the raw PHY rate and is independent of the connection interval, so
    // it more than buys that back without going back outside the spec.
    //
    // BOTH bits, and this is load-bearing. The mask is not "which PHY do I prefer",
    // it is "which PHYs am I willing to use at all" — a 2M-only mask forbids 1M, so
    // the controller has nowhere to retreat to when 2M stops closing. 2M trades ~3 dB
    // of sensitivity for the rate, and on a board whose BLE antenna is marginal that
    // is the difference between a link and a supervision timeout: bench 2026-08-03
    // saw connect -> DLE -> "PHY now: TX=2M RX=2M" -> reason=520 (HCI 0x08) within
    // 0.6-1.6 s, every cycle, forever. With 1M in the mask the controller simply
    // stays on (or falls back to) 1M and the link survives, slower but alive.
    //
    // The original comment here claimed "if the peer declines, the link simply stays
    // on 1M". That was the intent and it was NOT what the code did — a peer that
    // accepts 2M and then cannot sustain it is a different case from a peer that
    // declines, and only the second one was handled. The PHY_UPDATE_COMPLETE handler
    // still logs what we actually got rather than what we hoped for.
    const int phy_rc = ble_gap_set_prefered_le_phy(conn_handle,
                                                   BLE_GAP_LE_PHY_1M_MASK | BLE_GAP_LE_PHY_2M_MASK,
                                                   BLE_GAP_LE_PHY_1M_MASK | BLE_GAP_LE_PHY_2M_MASK,
                                                   BLE_GAP_LE_PHY_CODED_ANY);
    if (phy_rc != 0)
    {
        ESP_LOGW(BLE_TAG, "2M PHY request failed to send, rc=%d — staying on 1M", phy_rc);
    }

    // #503: do NOT request the parameter update from inside the connect callback.
    // iOS runs its OWN connection-update procedure immediately after connecting,
    // and firing ours into the middle of it collides: the 2026-07-14 bench logged
    // status=554, which is NimBLE's HCI base (0x200) + 0x2A = "Different
    // Transaction Collision". Schedule it instead and let the peer go first;
    // loop() fires it once the link has settled.
    conn_param_attempts_ = 0;
    // Skip when the app owns the parameter policy (the OC does — see
    // setAutoConnParams). Otherwise the two requests race and whichever lands
    // second is rejected with "update already in progress".
    conn_param_due_ms_   = auto_conn_params_ ? ((uint32_t)millis() + kConnParamDelayMs) : 0;
}

// #503: Apple's Accessory Design Guidelines are strict about what a peripheral may
// ask for, and iOS rejects anything outside them. We were asking for 7.5 ms, which
// is below iOS's 15 ms floor — so even without the collision it could never have
// been granted, and the "Requested fast connection parameters (7.5-20ms)" log line
// was describing something that was never going to happen.
//
//   interval min  >= 15 ms                        -> 0x0C (12 * 1.25 ms)
//   interval max  >= interval min + 15 ms         -> 0x18 (24 * 1.25 ms = 30 ms)
//   slave latency <= 30                           -> 0
//   supervision timeout: <= 6 s, and greater than
//     interval_max * (latency + 1) * 3 = 90 ms    -> 2 s (200 * 10 ms)
// Public entry point: caller states what it wants, we remember it, then ask.
void TR_BLE_To_APP::requestConnParams(uint16_t itvl_min, uint16_t itvl_max,
                                      uint16_t latency, uint16_t timeout,
                                      const char* what)
{
    cp_itvl_min_ = itvl_min;
    cp_itvl_max_ = itvl_max;
    cp_latency_  = latency;
    cp_timeout_  = timeout;
    cp_what_     = (what != nullptr) ? what : "Unnamed";

    // A new intent supersedes any in-flight retry of the old one.
    conn_param_attempts_ = 0;
    requestConnParams();
}

// Send whatever the last stated intent was. This is also the collision-retry path,
// which is exactly why it must NOT hardcode a parameter set (#524): re-asking for
// 15-30 ms after a SLOW request collided would quietly cancel low-power mode.
void TR_BLE_To_APP::requestConnParams()
{
    if (!device_connected_) { conn_param_due_ms_ = 0; return; }

    struct ble_gap_upd_params params = {};
    params.itvl_min = cp_itvl_min_;
    params.itvl_max = cp_itvl_max_;
    params.latency = cp_latency_;
    params.supervision_timeout = cp_timeout_;
    params.min_ce_len = 0;
    params.max_ce_len = 0;

    conn_param_attempts_++;
    const int rc = ble_gap_update_params(conn_handle_, &params);
    if (rc == 0)
    {
        ESP_LOGI(BLE_TAG, "%s conn params requested (%u-%u ms, latency %u), attempt %u",
                 cp_what_,
                 (unsigned)(cp_itvl_min_ * 5 / 4), (unsigned)(cp_itvl_max_ * 5 / 4),
                 (unsigned)cp_latency_, (unsigned)conn_param_attempts_);
        conn_param_due_ms_ = 0;   // wait for the CONN_UPDATE event
    }
    else
    {
        ESP_LOGW(BLE_TAG, "%s conn param request failed to send, rc=%d", cp_what_, rc);
        conn_param_due_ms_ = (conn_param_attempts_ < kConnParamMaxAttempts)
                                 ? (uint32_t)millis() + kConnParamRetryMs
                                 : 0;
    }
}

// conn_itvl is in 1.25 ms units. conn_latency is how many connection events the
// peripheral may SKIP, so real data opportunities are (latency + 1) intervals apart —
// on the idle link (200 ms, latency 4) that is a full second.
uint32_t TR_BLE_To_APP::effFromDesc(const struct ble_gap_conn_desc& desc)
{
    const uint32_t itvl_ms = ((uint32_t)desc.conn_itvl * 5u) / 4u;
    const uint32_t eff     = itvl_ms * ((uint32_t)desc.conn_latency + 1u);
    return (eff > 0) ? eff : 30;
}

void TR_BLE_To_APP::onConnParamsUpdated(uint16_t conn_handle, int status)
{
    // Report what we ACTUALLY got. status==0 means the procedure completed, not
    // that the peer honoured our request — iOS routinely counters with its own
    // values, so the negotiated interval is the only number worth logging.
    struct ble_gap_conn_desc desc;
    const bool have_desc = (ble_gap_conn_find(conn_handle, &desc) == 0);

    if (status == 0)
    {
        if (have_desc)
        {
            eff_event_ms_ = effFromDesc(desc);   // latch: this is the ONLY place it changes
            ESP_LOGI(BLE_TAG, "Connection parameters now: interval=%.2f ms, latency=%u, "
                              "timeout=%u ms (%lu ms effective)",
                     (double)desc.conn_itvl * 1.25, (unsigned)desc.conn_latency,
                     (unsigned)desc.supervision_timeout * 10,
                     (unsigned long)eff_event_ms_);
        }
        else
        {
            ESP_LOGI(BLE_TAG, "Connection parameters updated (peer accepted)");
        }
        conn_param_due_ms_ = 0;
        return;
    }

    // Decode the failure instead of printing a bare number. NimBLE returns HCI
    // errors offset by BLE_HS_ERR_HCI_BASE (0x200), which is why the raw value
    // looks like a nonsense "554".
    const char* why = "unknown";
    bool collision = false;
    if (status >= BLE_HS_ERR_HCI_BASE && status < BLE_HS_ERR_HCI_BASE + 0x100)
    {
        switch (status - BLE_HS_ERR_HCI_BASE)
        {
            case 0x0C: why = "command disallowed"; break;
            case 0x1E: why = "invalid LMP parameters"; break;
            case 0x23: why = "LMP/LL transaction collision"; collision = true; break;
            case 0x2A: why = "different transaction collision"; collision = true; break;
            case 0x3B: why = "unacceptable connection parameters"; break;
            default: break;
        }
    }

    const bool retry = collision && (conn_param_attempts_ < kConnParamMaxAttempts);
    ESP_LOGW(BLE_TAG, "Connection param update REJECTED: status=%d (HCI 0x%02X: %s)%s",
             status,
             (status >= BLE_HS_ERR_HCI_BASE) ? (unsigned)(status - BLE_HS_ERR_HCI_BASE) : 0u,
             why,
             retry ? " — retrying" : "");

    if (have_desc)
    {
        ESP_LOGW(BLE_TAG, "  link stays at interval=%.2f ms (peer's choice)",
                 (double)desc.conn_itvl * 1.25);
    }

    // #524: back off. 0x2A says the PEER already has a transaction in flight; firing
    // straight back into the same window just collides again — the bench logged four
    // in a row, then we gave up (kConnParamMaxAttempts) and ran an entire download on
    // the 200 ms idle link. Give the peer's procedure room to finish.
    conn_param_due_ms_ = retry
        ? ((uint32_t)millis() + kConnParamRetryMs * (uint32_t)(conn_param_attempts_ + 1))
        : 0;
}

void TR_BLE_To_APP::onDisconnect(uint16_t conn_handle, int reason)
{
    phone_open_ = false;
    device_connected_ = false;
    owner_gate_.disconnect();
    proof_due_ms_ = 0;
    negotiated_mtu_ = 0;
    ll_tx_octets_ = 27;  // #524: DLE is per-connection; do not carry it into the next one
    telem_notify_subscribed_ = false;
    conn_handle_ = 0;
    // #503: cancel any pending/retrying parameter request — it belongs to the
    // connection that just went away, and firing it on the next one's handle
    // would be wrong.
    conn_param_due_ms_ = 0;
    conn_param_attempts_ = 0;

    // #1124: the queued commands belong to that connection too — the same
    // argument as conn_param_due_ms_ three lines up, but with teeth. loop_oc
    // drains one ring entry per iteration with no connection gate, so a command
    // pushed during a multi-second stall (a log download holds the loop for
    // minutes) is dispatched after the link has gone. For cmd 36 that is a
    // deployment channel firing seconds-to-minutes after the operator tapped
    // it, saw nothing happen and walked toward the rocket, with nobody
    // connected — the latent-fire hazard #804's rail-off refusal exists to
    // prevent, arriving by a path that refusal does not cover.
    portENTER_CRITICAL(&s_cmd_mux);
    const size_t dropped = cmd_ring_.size();
    cmd_ring_.clear();
    if (owner_ask_.what != OwnerAsk::None)   // #2157: an owner change not yet written, the same
    {
        owner_ask_      = OwnerChange{};
        owner_changing_ = false;
    }
    portEXIT_CRITICAL(&s_cmd_mux);
    // consumed_ holds the entry loop_oc is midway through reading (the
    // file_list_page / delete_name / download_name "clears after reading"
    // contract); drop it too so nothing from the dead link survives.
    consumed_ = tr_ble::PendingCommand{};

    portENTER_CRITICAL(&s_status_mux);
    adv_status_.disconnects++;
    adv_status_.last_disconnect_reason = reason;
    portEXIT_CRITICAL(&s_status_mux);

    ESP_LOGW(BLE_TAG, "Device DISCONNECTED, reason=%d (%s)", reason, disconnectReasonName(reason));
    if (dropped > 0)
    {
        ESP_LOGW(BLE_TAG, "dropped %u queued command(s) on disconnect (#1124) — "
                 "they belonged to the connection that just went away",
                 (unsigned)dropped);
    }

    // #834 item 7: an app that vanishes mid-OTA must not strand the session.
    // For a RELAY (target == 1) the cost is severe and silent: the OC is left
    // flipped to I2S master TX, the feeder pumps idle fill forever, no FC
    // telemetry is received or logged, and both downlinks freeze at their last
    // values until a power cycle. Reconnecting does not help — a fresh
    // OTA_BEGIN skips arming the flip because the link is already flipped. So
    // fire the same abort path handleOtaAbort() uses, minus the status
    // notification, since there is nobody left to notify.
    if (ota_relay_active_)
    {
        ESP_LOGE(BLE_TAG, "OTA relay was ACTIVE at disconnect — aborting so the "
                          "OC reverts to slave RX");
        if (ota_relay_abort_cb_) ota_relay_abort_cb_(ota_relay_ctx_);
        ota_relay_active_   = false;
        ota_session_active_ = false;
    }
    else if (ota_session_active_ && ota_pending_restart_at_ms_ == 0)
    {
        // A local (OC's own) OTA that can no longer complete. Leaving the flag
        // set keeps updateBattery()/readINA230Power() gated off indefinitely.
        // Skipped when a restart is already armed — that session succeeded and
        // the disconnect is just the reboot starting.
        ESP_LOGW(BLE_TAG, "Local OTA session was active at disconnect — aborting");
        (void)ota_receiver_.abort();
    }

    // Restart advertising so new devices can connect. Disconnect re-opens the
    // fast window (#541): reconnects are the common case right here.
    armFastAdvWindow();
    startAdvertising();
    ESP_LOGI(BLE_TAG, "Advertising restarted");
}

void TR_BLE_To_APP::onMtuChanged(uint16_t conn_handle, uint16_t mtu)
{
    negotiated_mtu_ = mtu;
    ESP_LOGI(BLE_TAG, "MTU negotiated: %u -> max chunk data: %u bytes",
             mtu, (unsigned)getMaxChunkDataSize());
}

// ============================================================================
// GATT access callback
// ============================================================================

static int gatt_access_cb(uint16_t conn_handle, uint16_t attr_handle,
                          struct ble_gatt_access_ctxt* ctxt, void* arg)
{
    return TR_BLE_To_APP::gatt_svc_access_cb(conn_handle, attr_handle, ctxt, arg);
}

int TR_BLE_To_APP::gatt_svc_access_cb(uint16_t conn_handle,
                                       uint16_t attr_handle,
                                       struct ble_gatt_access_ctxt* ctxt,
                                       void* arg)
{
    TR_BLE_To_APP* self = s_instance_;
    if (!self) return BLE_ATT_ERR_UNLIKELY;

    switch (ctxt->op)
    {
    case BLE_GATT_ACCESS_OP_WRITE_CHR:
    {
        if (attr_handle == self->command_val_handle_)
        {
            // Flatten the mbuf chain into a contiguous buffer
            uint16_t om_len = OS_MBUF_PKTLEN(ctxt->om);
            if (om_len == 0) return 0;

            uint8_t buf[256];
            uint16_t copy_len = (om_len < sizeof(buf)) ? om_len : sizeof(buf);
            uint16_t out_len = 0;
            int rc = ble_hs_mbuf_to_flat(ctxt->om, buf, copy_len, &out_len);
            if (rc != 0) return BLE_ATT_ERR_UNLIKELY;

            self->onCommandWrite(buf, out_len);
        }
        else if (attr_handle == self->file_transfer_val_handle_)
        {
            // OTA image chunks (#8). Frame: [offset:4 LE][length:2 LE][flags:1][data:N].
            // Big enough for a 512 MTU minus ATT overhead.
            if (!self->owner_gate_.open()) return 0;   // #2157
            uint16_t om_len = OS_MBUF_PKTLEN(ctxt->om);
            if (om_len == 0) return 0;

            uint8_t buf[520];
            uint16_t copy_len = (om_len < sizeof(buf)) ? om_len : sizeof(buf);
            uint16_t out_len = 0;
            int rc = ble_hs_mbuf_to_flat(ctxt->om, buf, copy_len, &out_len);
            if (rc != 0) return BLE_ATT_ERR_UNLIKELY;

            self->onFileTransferWrite(buf, out_len);
        }
        return 0;
    }

    case BLE_GATT_ACCESS_OP_READ_CHR:
        // For read-only characteristics (telemetry, file_ops, file_transfer):
        // the value is delivered via notifications, reads return empty.
        return 0;

    default:
        return BLE_ATT_ERR_UNLIKELY;
    }
}

// ============================================================================
// Command write handler (mirrors old CommandCallbacks::onWrite)
// ============================================================================

void TR_BLE_To_APP::onCommandWrite(const uint8_t* data, size_t length)
{
    if (length == 0 || data == nullptr) return;

    uint8_t cmd = data[0];

    // #2157: before anything else looks at it. A command from a phone without
    // the owner's code is not run, not queued and not answered.
    switch (owner_gate_.admit(cmd))
    {
    case tr_owner::Gate::Write::Pass:
        break;
    case tr_owner::Gate::Write::Owner:
        onOwnerCommand(cmd, data + 1, length - 1);
        return;
    case tr_owner::Gate::Write::Refuse:
        ESP_LOGW(BLE_TAG, "command %u ignored: this phone has not given the owner's code",
                 (unsigned)cmd);
        return;
    }

    // #384: parse into locals; nothing shared is touched until the single
    // atomic commit at the end. The old per-branch writes let bs_loop observe
    // a command with the WRONG payload/filename (a second BLE write between
    // getCommand() and getCommandPayload() swapped the latch), and the String
    // filename members did heap ops from two tasks with no lock.
    char    name_local[64];
    bool    have_delete = false, have_download = false;
    int     page_local  = -1;
    int     per_page_local = -1;   // #1144: -1 = the app did not ask
    uint8_t payload_local[tr_ble::kMaxPayload];
    size_t  payload_len_local = 0;
    bool    have_payload = false;

    auto copyName = [&](const uint8_t* src, size_t n) {
        if (n >= sizeof(name_local)) n = sizeof(name_local) - 1;
        memcpy(name_local, src, n);
        name_local[n] = '\0';
    };

    if (cmd == 2 && length > 1)
    {
        // Command 2: File list request — [cmd][page]{[per_page]}
        page_local = data[1];
        // #1144: the optional per_page byte. Every shipped app sends only the
        // page, so its absence has to keep meaning the historical 5 — the
        // length check IS the version negotiation, and it costs nothing
        // because the parser already keyed on length.
        if (length > 2)
        {
            per_page_local = data[2];
            ESP_LOGI(BLE_TAG, "File list request, page: %u, per_page: %u",
                     (unsigned)page_local, (unsigned)per_page_local);
        }
        else
        {
            ESP_LOGI(BLE_TAG, "File list request, page: %u (no per_page — "
                              "defaulting)", (unsigned)page_local);
        }
    }
    else if (cmd == 2)
    {
        // Command 2 without page number defaults to page 0
        page_local = 0;
    }
    else if (cmd == 3 && length > 1)
    {
        // Command 3: Delete file (filename follows command byte)
        copyName(data + 1, length - 1);
        have_delete = true;
        ESP_LOGI(BLE_TAG, "Delete file request: %s", name_local);
    }
    else if (cmd == 4 && length > 1)
    {
        // Command 4: Download file (filename follows command byte)
        copyName(data + 1, length - 1);
        have_download = true;
        ESP_LOGI(BLE_TAG, "Download file request: %s", name_local);
    }
    else if (cmd == 5 && length >= 13)
    {
        // Command 5: Sim config [cmd][mass_g:4][thrust_n:4][burn_s:4]
        payload_len_local = length - 1;
        if (payload_len_local > sizeof(payload_local))
        {
            payload_len_local = sizeof(payload_local);
        }
        memcpy(payload_local, data + 1, payload_len_local);
        have_payload = true;
        ESP_LOGI(BLE_TAG, "Sim config received");
    }
    else if (cmd == 6)
    {
        // Command 6: Start simulation
        ESP_LOGI(BLE_TAG, "Sim start");
    }
    else if (cmd == 7)
    {
        // Command 7: Stop simulation
        ESP_LOGI(BLE_TAG, "Sim stop");
    }
    else if (cmd == 8)
    {
        // Command 8: power rail (PWR_PIN).  [desired u8] (1 = on, 0 = off);
        // bare = legacy toggle.  This branch matches ANY length, so it has to
        // capture the payload itself — it shadows the generic handler below,
        // and without this the state byte was silently dropped and the rail
        // stayed a blind toggle no matter what the app sent.
        if (length > 1)
        {
            payload_len_local = length - 1;
            if (payload_len_local > sizeof(payload_local))
            {
                payload_len_local = sizeof(payload_local);
            }
            memcpy(payload_local, data + 1, payload_len_local);
            have_payload = true;
            ESP_LOGI(BLE_TAG, "Power %s", data[1] ? "ON" : "OFF");
        }
        else
        {
            ESP_LOGI(BLE_TAG, "Power toggle (legacy, no state byte)");
        }
    }
    else if (cmd == 9 && length >= 8)
    {
        // Command 9: Time sync [cmd][year_lo][year_hi][month][day][hour][minute][second]
        payload_len_local = length - 1;
        if (payload_len_local > sizeof(payload_local))
        {
            payload_len_local = sizeof(payload_local);
        }
        memcpy(payload_local, data + 1, payload_len_local);
        have_payload = true;
        ESP_LOGI(BLE_TAG, "Time sync received");
    }
    else if (cmd == 70)
    {
        // OTA_BEGIN (#8). Payload: [target:1][total_size:4 LE][sha256:32] = 37 bytes.
        // Cmd codes 70/71/72 picked to clear the existing 1-60 range used by
        // LoRa/servo/PID/etc. dispatch in main.cpp; see docs/plans/08-…
        handleOtaBegin(data + 1, length - 1);
        return;  // handled in-place, no main-loop dispatch
    }
    else if (cmd == 71)
    {
        // OTA_FINISH (#8). No payload.
        handleOtaFinish();
        return;
    }
    else if (cmd == 72)
    {
        // OTA_ABORT (#8). No payload.
        handleOtaAbort();
        return;
    }
    else if (length > 1)
    {
        // Generic payload handler for any other command carrying data
        payload_len_local = length - 1;
        if (payload_len_local > sizeof(payload_local))
        {
            payload_len_local = sizeof(payload_local);
        }
        memcpy(payload_local, data + 1, payload_len_local);
        have_payload = true;
    }

    // Build the entry in a local first — the parse/copy work stays OUT of the
    // critical section, which now only has to do the ring push.
    tr_ble::PendingCommand entry;   // zero-initialised: empty payload/name/page
    entry.cmd = cmd;
    entry.arrived_ms = millis();    // the loop may take it out minutes from now
    if (have_payload)
    {
        memcpy(entry.payload, payload_local, payload_len_local);
        entry.payload_len = payload_len_local;
    }
    if (page_local >= 0)   entry.file_list_page = (uint8_t)page_local;
    if (per_page_local >= 0) entry.file_list_per_page = (uint8_t)per_page_local;
    if (have_delete)       strlcpy(entry.delete_name,   name_local, sizeof(entry.delete_name));
    if (have_download)     strlcpy(entry.download_name, name_local, sizeof(entry.download_name));

    // #384: the command and everything travelling with it are committed in ONE
    // critical section, so the loop task can never pair a command with a
    // different write's payload/filename/page.
    // #517: append to the ring instead of overwriting a single latch.
    portENTER_CRITICAL(&s_cmd_mux);
    const bool   queued = cmd_ring_.push(entry);
    const size_t depth  = cmd_ring_.size();
    portEXIT_CRITICAL(&s_cmd_mux);

    if (!queued)
    {
        // The loop task isn't draining (a multi-second blocking op, or it died).
        // Drop the NEWEST: the older commands are the ones the app sent first
        // and is still waiting on, so rotating them out would be worse.
        ESP_LOGE(BLE_TAG, "Command ring full (%u) — cmd %u DROPPED",
                 (unsigned)tr_ble::kRingDepth, cmd);
        return;
    }

    ESP_LOGI(BLE_TAG, "Received command: %u (queued, depth=%u)", cmd, (unsigned)depth);
}

// ============================================================================
// GATT service registration
// ============================================================================

// We must keep the GATT service definition array alive for the lifetime of
// the BLE host, so we make it file-static.
static struct ble_gatt_svc_def s_gatt_svcs[2];   // 1 service + terminator
static struct ble_gatt_chr_def s_gatt_chrs[5];    // 4 chars + terminator

void TR_BLE_To_APP::registerGattServices()
{
    init_uuids();

    // ---------- Characteristics ----------

    // 0: Telemetry (READ + NOTIFY)
    memset(&s_gatt_chrs[0], 0, sizeof(s_gatt_chrs[0]));
    s_gatt_chrs[0].uuid       = &s_telemetry_uuid.u;
    s_gatt_chrs[0].access_cb  = gatt_access_cb;
    s_gatt_chrs[0].flags      = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY;
    s_gatt_chrs[0].val_handle = &telemetry_val_handle_;

    // 1: Command (WRITE)
    memset(&s_gatt_chrs[1], 0, sizeof(s_gatt_chrs[1]));
    s_gatt_chrs[1].uuid       = &s_command_uuid.u;
    s_gatt_chrs[1].access_cb  = gatt_access_cb;
    s_gatt_chrs[1].flags      = BLE_GATT_CHR_F_WRITE;
    s_gatt_chrs[1].val_handle = &command_val_handle_;

    // 2: File Operations (READ + NOTIFY)
    memset(&s_gatt_chrs[2], 0, sizeof(s_gatt_chrs[2]));
    s_gatt_chrs[2].uuid       = &s_file_ops_uuid.u;
    s_gatt_chrs[2].access_cb  = gatt_access_cb;
    s_gatt_chrs[2].flags      = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY;
    s_gatt_chrs[2].val_handle = &file_ops_val_handle_;

    // 3: File Transfer (READ + NOTIFY + WRITE + WRITE_NO_RSP).
    // Both write properties are needed: WRITE_NO_RSP is what iOS picks for
    // high-throughput OTA chunks (writeValue(.withoutResponse) — see #16),
    // and WRITE stays advertised so older iOS builds / debug tools that
    // expect write-with-response still work. Notifies still carry
    // device→app file downloads from the existing flow.
    memset(&s_gatt_chrs[3], 0, sizeof(s_gatt_chrs[3]));
    s_gatt_chrs[3].uuid       = &s_file_transfer_uuid.u;
    s_gatt_chrs[3].access_cb  = gatt_access_cb;
    s_gatt_chrs[3].flags      = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY
                              | BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP;
    s_gatt_chrs[3].val_handle = &file_transfer_val_handle_;

    // 4: Terminator
    memset(&s_gatt_chrs[4], 0, sizeof(s_gatt_chrs[4]));

    // ---------- Service ----------
    memset(&s_gatt_svcs[0], 0, sizeof(s_gatt_svcs[0]));
    s_gatt_svcs[0].type            = BLE_GATT_SVC_TYPE_PRIMARY;
    s_gatt_svcs[0].uuid            = &s_svc_uuid.u;
    s_gatt_svcs[0].characteristics = s_gatt_chrs;

    // Terminator
    memset(&s_gatt_svcs[1], 0, sizeof(s_gatt_svcs[1]));

    int rc;

    rc = ble_gatts_count_cfg(s_gatt_svcs);
    if (rc != 0)
    {
        ESP_LOGE(BLE_TAG, "ble_gatts_count_cfg failed, rc=%d", rc);
        return;
    }

    rc = ble_gatts_add_svcs(s_gatt_svcs);
    if (rc != 0)
    {
        ESP_LOGE(BLE_TAG, "ble_gatts_add_svcs failed, rc=%d", rc);
        return;
    }

    ESP_LOGI(BLE_TAG, "GATT services registered");
}

// ============================================================================
// Advertising
// ============================================================================

void TR_BLE_To_APP::armFastAdvWindow()
{
    // #541: (re)open the fast-advertising window. Called at host sync (boot)
    // and on disconnect — the two moments a central is likely to be trying to
    // find us. startAdvertising() picks the phase from this deadline.
    fast_adv_until_ms_ = (uint32_t)millis() + kFastAdvWindowMs;
}

void TR_BLE_To_APP::startAdvertising()
{
    struct ble_gap_adv_params adv_params = {};
    adv_params.conn_mode = BLE_GAP_CONN_MODE_UND;  // Undirected connectable
    adv_params.disc_mode = BLE_GAP_DISC_MODE_GEN;  // General discoverable

    // #541: two-phase advertising. A fixed 1000 ms interval made discovery
    // and connection latency poor on every central — each connect attempt
    // waits for an adv event, so a 1 s interval adds up to a second before
    // the CONNECT_IND can even be sent (and made this Mac's duty-cycled
    // scanner miss the boards in a large fraction of scan windows). Advertise
    // FAST (152.5 ms, an Apple-recommended value) for the first
    // kFastAdvWindowMs after boot and after every disconnect — exactly when
    // someone is trying to connect — then drop back to the 1000 ms power
    // interval for the long idle wait. The fast phase uses NimBLE's duration
    // so BLE_GAP_EVENT_ADV_COMPLETE hands us the phase transition for free.
    const uint32_t now_ms = (uint32_t)millis();
    const bool fast = (fast_adv_until_ms_ != 0) &&
                      ((int32_t)(fast_adv_until_ms_ - now_ms) > 0);
    int32_t duration_ms = BLE_HS_FOREVER;
    if (fast)
    {
        adv_params.itvl_min = 0x00F4;   // 244 * 0.625 ms = 152.5 ms
        adv_params.itvl_max = 0x00F4;
        duration_ms = (int32_t)(fast_adv_until_ms_ - now_ms);
        if (duration_ms < 100) duration_ms = 100;
    }
    else
    {
        // Advertising interval: 1000 ms (in 0.625 ms units = 1600)
        adv_params.itvl_min = 0x0640;   // 1000 ms
        adv_params.itvl_max = 0x0640;   // 1000 ms
    }

    // Build advertising data: flags + complete 128-bit service UUID
    struct ble_hs_adv_fields fields = {};
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;

    init_uuids();
    ble_uuid128_t svc_uuid = s_svc_uuid;
    fields.uuids128 = &svc_uuid;
    fields.num_uuids128 = 1;
    fields.uuids128_is_complete = 1;

    // #2157: says whether the board has an owner, and which, so an app can mark
    // its own boards in the list. 28 of the 31 bytes are now used.
    uint8_t owner_field[tr_owner::kAdvFieldBytes];
    owner_gate_.advField(owner_field, take_back_.isOpen(now_ms));
    fields.mfg_data     = owner_field;
    fields.mfg_data_len = sizeof(owner_field);

    int rc = ble_gap_adv_set_fields(&fields);
    if (rc != 0)
    {
        ESP_LOGW(BLE_TAG, "ble_gap_adv_set_fields failed, rc=%d", rc);
    }

    // Scan response: device name + min connection interval hint
    struct ble_hs_adv_fields rsp_fields = {};
    rsp_fields.name = (const uint8_t*)device_name_;
    rsp_fields.name_len = strlen(device_name_);
    rsp_fields.name_is_complete = 1;

    // Slave connection interval range hint (7.5 ms min)
    // The range is encoded as two uint16 values: min and max interval
    // in 1.25ms units.  We use the adv field for it.
    rsp_fields.slave_itvl_range = nullptr; // rely on conn param update instead

    rc = ble_gap_adv_rsp_set_fields(&rsp_fields);
    if (rc != 0)
    {
        ESP_LOGW(BLE_TAG, "ble_gap_adv_rsp_set_fields failed, rc=%d", rc);
    }

    rc = ble_gap_adv_start(BLE_OWN_ADDR_PUBLIC, nullptr, duration_ms,
                           &adv_params, gap_event_cb, this);

    // For the status line. EALREADY leaves the running advertisement, and its
    // phase, as they were.
    portENTER_CRITICAL(&s_status_mux);
    if (rc == 0)
    {
        adv_status_.adv_active    = true;
        adv_status_.adv_fast      = fast;
        adv_status_.adv_since_ms  = now_ms;
        adv_status_.fast_until_ms = fast ? now_ms + (uint32_t)duration_ms : 0;
        adv_status_.adv_starts++;
        adv_status_.last_adv_rc   = 0;
    }
    else if (rc != BLE_HS_EALREADY)
    {
        adv_status_.adv_active    = false;
        adv_status_.adv_start_fails++;
        adv_status_.last_adv_rc   = rc;
    }
    portEXIT_CRITICAL(&s_status_mux);

    if (rc != 0 && rc != BLE_HS_EALREADY)
    {
        ESP_LOGE(BLE_TAG, "ble_gap_adv_start failed, rc=%d", rc);
    }
    else if (fast)
    {
        ESP_LOGI(BLE_TAG, "Advertising FAST (152.5 ms interval) for %ld ms, "
                          "then 1000 ms", (long)duration_ms);
    }
    else
    {
        ESP_LOGI(BLE_TAG, "Advertising started (1000ms interval)");
    }
}

// ============================================================================
// NimBLE host task (runs on its own FreeRTOS task)
// ============================================================================

static void nimble_host_task(void* param)
{
    ESP_LOGI("BLE", "NimBLE host task started");
    nimble_port_run();          // Blocks until nimble_port_stop()
    nimble_port_freertos_deinit();
}

// ============================================================================
// Public API
// ============================================================================

bool TR_BLE_To_APP::begin()
{
    ESP_LOGI(BLE_TAG, "Initializing BLE server (NimBLE)...");

    s_instance_ = this;
    loadOwner();

    // Initialize the NimBLE host stack
    int rc = nimble_port_init();
    if (rc != ESP_OK)
    {
        ESP_LOGE(BLE_TAG, "nimble_port_init failed, rc=%d", rc);
        return false;
    }
    // Not before nimble_port_init(), which makes the pool events come from.
    ble_npl_event_init(&s_owner_stored_ev,
                       [](struct ble_npl_event* ev) {
                           static_cast<TR_BLE_To_APP*>(ble_npl_event_get_arg(ev))->onOwnerStored();
                       },
                       this);
    ble_npl_event_init(&s_take_back_ev,
                       [](struct ble_npl_event* ev) {
                           static_cast<TR_BLE_To_APP*>(ble_npl_event_get_arg(ev))->onTakeBackChanged();
                       },
                       this);
    owner_events_up_ = true;

    // Request larger MTU (default is 23, max is 517)
    rc = ble_att_set_preferred_mtu(512);
    if (rc != 0)
    {
        ESP_LOGW(BLE_TAG, "ble_att_set_preferred_mtu failed, rc=%d", rc);
    }
    ESP_LOGI(BLE_TAG, "Requested MTU: 512 bytes");

    // Register mandatory GAP and GATT services
    ble_svc_gap_init();
    ble_svc_gatt_init();

    // Set the GAP device name — AFTER ble_svc_gap_init(), never before.
    //
    // IDF v6 defaults CONFIG_BT_NIMBLE_STATIC_TO_DYNAMIC=y, and in that mode
    // ble_svc_gap_init() calls ble_svc_gap_init_name(), which unconditionally
    // reallocates the name buffer and copies the Kconfig default back into it
    // ("nimble").  A name set before init is therefore silently thrown away
    // (and leaked).  Under v5.3.2 the name was a plain static array that init
    // never touched, so set-then-init worked — which is why every board's GAP
    // Device Name characteristic read back as "nimble" after the v5 -> v6
    // upgrade.  The scan response still carried the right name, but any
    // scanner that falls back to the cached GAP name (CoreBluetooth's
    // peripheral.name — the iOS scanner list, and bleak on macOS) showed
    // "nimble" instead of TR-R-xxxx / TR-B-xxxx.
    rc = ble_svc_gap_device_name_set(device_name_);
    if (rc != 0)
    {
        ESP_LOGE(BLE_TAG, "ble_svc_gap_device_name_set('%s') failed, rc=%d",
                 device_name_, rc);
    }

    // Register our custom GATT services
    registerGattServices();

    // Configure host callbacks
    ble_hs_cfg.reset_cb = on_ble_hs_reset;
    ble_hs_cfg.sync_cb  = on_ble_hs_sync;

    // Start the NimBLE host task
    nimble_port_freertos_init(nimble_host_task);

    ESP_LOGI(BLE_TAG, "Server started (NimBLE)");
    // Read the name back OUT of the stack rather than echoing our own copy:
    // the bug this line now guards was the stack silently keeping "nimble"
    // while device_name_ held the right string, so a log of device_name_
    // looked perfectly healthy and proved nothing.
    ESP_LOGI(BLE_TAG, "Device name: %s (GAP reports '%s')",
             device_name_, ble_svc_gap_device_name());

    return true;
}

// #834 item 2: see the header. Tolerates millis() wraparound (49.7 days) the
// same way the original inline test did — a large backward jump reads as wrap
// and restarts now rather than waiting out the counter.
bool TR_BLE_To_APP::otaRestartDue() const
{
    if (ota_pending_restart_at_ms_ == 0) return false;
    const uint32_t now = (uint32_t)millis();
    return (now >= ota_pending_restart_at_ms_) ||
           ((ota_pending_restart_at_ms_ - now) > 0x7FFFFFFFu);
}

void TR_BLE_To_APP::loop()
{
    // #503: deferred connection-parameter request. Fired from here, on the main
    // loop, rather than from the connect callback — so it lands AFTER iOS has
    // finished its own connection-update procedure instead of colliding with it.
    if (conn_param_due_ms_ != 0 && device_connected_)
    {
        const uint32_t now = (uint32_t)millis();
        // Same wraparound tolerance as the OTA timer below.
        const bool elapsed = (now >= conn_param_due_ms_) ||
                             ((conn_param_due_ms_ - now) > 0x7FFFFFFFu);
        if (elapsed)
        {
            requestConnParams();
        }
    }

    serviceOwner();

    // BLE stack handles events via callbacks on the NimBLE host task.
    // Only OTA's deferred-restart watchdog needs poll-style handling here.
    if (ota_pending_restart_at_ms_ != 0)
    {
        // #834 item 2: one predicate, one wrap rule — otaRestartDue() is the
        // same test, exposed so the OC can quiesce storage before we restart.
        if (otaRestartDue())
        {
            ESP_LOGW(BLE_TAG, "OTA: rebooting now to load new partition");
            esp_restart();
        }
    }

    if (status_log_period_ms_ != 0)
    {
        const uint32_t now = (uint32_t)millis();
        if ((uint32_t)(now - status_last_log_ms_) >= status_log_period_ms_)
        {
            status_last_log_ms_ = now;
            logStatus(now);
        }
    }
}

void TR_BLE_To_APP::logStatus(uint32_t now_ms)
{
    portENTER_CRITICAL(&s_status_mux);
    tr_ble::AdvStatus snap = adv_status_;
    portEXIT_CRITICAL(&s_status_mux);
    snap.connected = device_connected_;

    char line[256];
    tr_ble::formatStatus(snap, now_ms, line, sizeof line);
    if (tr_ble::isAlarm(tr_ble::classify(snap, now_ms)))
        ESP_LOGW(BLE_TAG, "%s", line);
    else
        ESP_LOGI(BLE_TAG, "%s", line);
}

// #283: authoritative current ATT MTU.  BLE_GAP_EVENT_MTU populates the
// cached negotiated_mtu_, but some iOS reconnect paths reuse the prior MTU
// without re-firing that event — leaving the cache at 0 while the link MTU is
// actually 185/512.  ble_att_mtu() reads the stack's true per-connection MTU
// (locks ble_hs internally, safe from the loop task) so every notify-size
// decision uses reality, not a possibly-missed callback.  Returns 0 when
// disconnected; falls back to the cache only if the stack query fails.
uint16_t TR_BLE_To_APP::effectiveMtu() const
{
    if (!device_connected_) return 0;
    uint16_t live = ble_att_mtu(conn_handle_);
    return live ? live : negotiated_mtu_;
}

size_t TR_BLE_To_APP::maxNotifyBytes() const
{
    const uint16_t mtu = effectiveMtu();
    return (mtu > 3) ? (size_t)(mtu - 3) : 20;
}

void TR_BLE_To_APP::resetXferStats()
{
    xfer_ = XferStats{};
    xfer_.rssi_min = 127;    // so the first real sample wins
    xfer_.rssi_max = -128;
    xfer_burst_ = 0;
}

int8_t TR_BLE_To_APP::connRssi() const
{
    if (!device_connected_) return 0;
    int8_t rssi = 0;
    if (ble_gap_conn_rssi(conn_handle_, &rssi) != 0) return 0;
    return rssi;
}

size_t TR_BLE_To_APP::getMaxChunkDataSize() const
{
    // #524: this used to return the MTU-maximal size (mtu - 3 - 7 = 502 at MTU
    // 512). That is the largest chunk, but not the fastest one: it puts 516 bytes
    // on the wire, which the link layer sends as 251 + 251 + 14 — a third packet
    // for fourteen bytes. Throughput here is packets-per-connection-event bound,
    // so that stub packet was costing ~a third of the download. See BleChunkSize.h.
    return tr_ble::maxChunkDataSize(effectiveMtu(),  // #283: live MTU, not the stale cache
                                    ll_tx_octets_);
}

bool TR_BLE_To_APP::isConnected() const
{
    return phone_open_;
}

// ============================================================================
// The owner code (#2157). The rules are in OwnerGate.h; see the members' comment
// in the header for which task does what.
// ============================================================================

static constexpr const char* kOwnerNamespace = "owner";
static constexpr const char* kOwnerKey       = "rec";

static size_t readOwnerRecord(uint8_t rec[tr_owner::kRecordBytes])
{
    Preferences store;
    if (!store.begin(kOwnerNamespace, true)) return 0;
    const size_t held = store.getBytesLength(kOwnerKey);
    if (held == 0) return 0;
    // One of another size, or one that will not read, is damaged and not absent:
    // hand back a length that says so.
    const size_t got = held == tr_owner::kRecordBytes
        ? store.getBytes(kOwnerKey, rec, tr_owner::kRecordBytes) : 0;
    return got != 0 ? got : 1;
}

void TR_BLE_To_APP::loadOwner()
{
    uint8_t rec[tr_owner::kRecordBytes] = {};
    const size_t len = readOwnerRecord(rec);
    owner_gate_.load(tr_owner::psaSha256, rec, len);
    radio_mark_     = owner_gate_.mark();
    take_back_told_ = take_back_.isOpen((uint32_t)millis());   // the first broadcast says it
    if (owner_gate_.hasOwner())
        ESP_LOGI(BLE_TAG, "This board has an owner: a phone needs the owner's code%s",
                 take_back_told_ ? ". It can be taken back for the next two minutes" : "");
    else if (len != 0)
        ESP_LOGE(BLE_TAG, "The stored owner cannot be read: any phone may connect");
}

// Host task. Straight to the stack, not through notify_data(): this is the one
// frame a closed link gets, and waiting for a full queue here would stop the
// very task that empties it. An app that missed it asks again (89, no payload).
void TR_BLE_To_APP::sendHello()
{
    if (!device_connected_) return;
    uint8_t frame[tr_owner::kHelloBytes];
    owner_gate_.hello(frame, take_back_.secondsLeft((uint32_t)millis()));
    struct os_mbuf* om = ble_hs_mbuf_from_flat(frame, sizeof(frame));
    const int rc = (om != nullptr)
        ? ble_gatts_notify_custom(conn_handle_, file_ops_val_handle_, om) : BLE_HS_ENOMEM;
    if (rc != 0) ESP_LOGW(BLE_TAG, "Hello not sent, rc=%d", rc);
}

void TR_BLE_To_APP::dropLink(const char* why)
{
    ESP_LOGW(BLE_TAG, "Dropping the phone: %s", why);
    const int rc = ble_gap_terminate(conn_handle_, BLE_ERR_REM_USER_CONN_TERM);
    if (rc != 0 && rc != BLE_HS_ENOTCONN && rc != BLE_HS_EALREADY)
    {
        // It holds the only connection there is, so try again.
        ESP_LOGW(BLE_TAG, "Drop failed, rc=%d", rc);
        proof_due_ms_ = ((uint32_t)millis() + 1000u) | 1u;
    }
}

// Host task: commands 89 to 92.
void TR_BLE_To_APP::onOwnerCommand(uint8_t cmd, const uint8_t* payload, size_t length)
{
    using tr_owner::Gate;

    if (cmd == tr_owner::kCmdProof)
    {
        switch (owner_gate_.onProof(payload, length))
        {
        case Gate::Proof::Right:
            proof_due_ms_ = 0;
            phone_open_   = true;
            ESP_LOGI(BLE_TAG, "The phone has the owner's code");
            sendHello();
            break;
        case Gate::Proof::SendHello:
            sendHello();
            break;
        case Gate::Proof::Wrong:
            dropLink("wrong code");
            break;
        }
        return;
    }

    const uint32_t now = (uint32_t)millis();
    OwnerChange ask;
    ask.what      = OwnerAsk::Set;
    ask.take_back = !owner_gate_.open();
    ask.link      = link_no_;
    bool allowed  = false;
    if (cmd == tr_owner::kCmdSetOwner)
    {
        allowed = owner_gate_.newOwner(payload, length, take_back_.isOpen(now), ask.owner);
    }
    else if (cmd == tr_owner::kCmdSetRadioMark)
    {
        allowed = takes_radio_mark_ && owner_gate_.newMark(payload, length, ask.owner);
    }
    else
    {
        ask.what = OwnerAsk::Remove;
        allowed  = owner_gate_.mayRemoveOwner();
    }
    if (!allowed || owner_changing_)
    {
        ESP_LOGW(BLE_TAG, "Owner change refused (command %u, %u bytes)%s", (unsigned)cmd,
                 (unsigned)length, owner_changing_ ? ": the last one is not stored yet" : "");
        sendHello();   // unchanged, which is the answer
        return;
    }
    // Not dropped for the missing proof while its new owner is being stored.
    if (ask.take_back) proof_due_ms_ = (now + tr_owner::kProofDeadlineMs) | 1u;
    owner_changing_ = true;
    portENTER_CRITICAL(&s_cmd_mux);
    owner_ask_ = ask;
    portEXIT_CRITICAL(&s_cmd_mux);
}

// Loop task. True only when a restart would find what was asked for.
bool TR_BLE_To_APP::storeOwner(const OwnerChange& change)
{
    // The same question as for an update (#1106): no flash write in flight.
    if (otaVeto() != nullptr)
    {
        ESP_LOGW(BLE_TAG, "Owner change refused: not while the rocket may be in flight");
        return false;
    }
    // Asked again here: the flight computer may have been turned on since.
    if (change.take_back && !take_back_.isOpen((uint32_t)millis()))
    {
        ESP_LOGW(BLE_TAG, "Owner change refused: this board can no longer be taken back");
        return false;
    }
    uint8_t rec[tr_owner::kRecordBytes] = {};
    const bool set = change.what == OwnerAsk::Set;
    if (set) tr_owner::encodeRecord(change.owner, rec);
    {
        Preferences store;
        if (!store.begin(kOwnerNamespace, false)) return false;
        if (set) store.putBytes(kOwnerKey, rec, sizeof(rec));
        else     store.remove(kOwnerKey);
    }   // closes the store, which commits

    uint8_t back[tr_owner::kRecordBytes] = {};
    const size_t len = readOwnerRecord(back);
    return set ? (len == sizeof(rec) && memcmp(back, rec, sizeof(rec)) == 0) : (len == 0);
}

// Loop task, from loop().
void TR_BLE_To_APP::serviceOwner()
{
    const uint32_t due = proof_due_ms_;
    if (due != 0 && device_connected_ && !phone_open_ &&
        (int32_t)((uint32_t)millis() - due) >= 0)
    {
        proof_due_ms_ = 0;
        dropLink("no code from it in time");
    }

    const uint32_t now = (uint32_t)millis();
    take_back_.service(now);
    if (take_back_.isOpen(now) != take_back_told_ && owner_events_up_)
    {
        take_back_told_ = !take_back_told_;
        ble_npl_eventq_put(nimble_port_get_dflt_eventq(), &s_take_back_ev);
    }

    if (owner_stored_busy_) return;   // the host task has not taken the last one yet
    portENTER_CRITICAL(&s_cmd_mux);
    const OwnerChange ask = owner_ask_;
    owner_ask_ = OwnerChange{};
    portEXIT_CRITICAL(&s_cmd_mux);
    if (ask.what == OwnerAsk::None) return;

    owner_stored_      = ask;
    owner_stored_.ok   = storeOwner(ask);
    owner_stored_busy_ = true;
    ble_npl_eventq_put(nimble_port_get_dflt_eventq(), &s_owner_stored_ev);
}

// Host task: the change is on flash, or was refused.
void TR_BLE_To_APP::onOwnerStored()
{
    const OwnerChange done = owner_stored_;
    owner_stored_ = OwnerChange{};
    owner_stored_busy_ = false;
    owner_changing_    = false;

    if (!done.ok)
    {
        ESP_LOGE(BLE_TAG, "Owner change not stored: nothing changed");
    }
    else if (done.what == OwnerAsk::Set)
    {
        owner_gate_.setOwner(done.owner, device_connected_ && done.link == link_no_);
        take_back_.close();
        ESP_LOGI(BLE_TAG, "Owner %s: a phone needs the owner's code",
                 done.take_back ? "taken over" : "stored");
    }
    else
    {
        owner_gate_.removeOwner();
        ESP_LOGI(BLE_TAG, "Owner removed: any phone may connect");
    }
    radio_mark_ = owner_gate_.mark();
    if (owner_gate_.open()) proof_due_ms_ = 0;
    phone_open_ = owner_gate_.open();
    if (device_connected_) sendHello();
    else                   restartAdvertising();
}

// Host task: the board can be taken back from now on, or no longer.
void TR_BLE_To_APP::onTakeBackChanged()
{
    if (!owner_gate_.hasOwner()) return;   // nothing to take back
    const bool open = take_back_.isOpen((uint32_t)millis());
    ESP_LOGI(BLE_TAG, "%s", open ? "The battery was reconnected: this board can be taken back for two minutes"
                                 : "This board can no longer be taken back");
    if (device_connected_)
    {
        sendHello();
        return;
    }
    if (open) armFastAdvWindow();   // somebody stands next to it
    restartAdvertising();
}

void TR_BLE_To_APP::restartAdvertising()
{
    if (!ble_hs_synced()) return;   // the next sync starts it
    ble_gap_adv_stop();
    startAdvertising();
}

// ============================================================================
// Helper: send a BLE notification on a given characteristic handle
// ============================================================================

// #524: the retry budget is now the CALLER's choice, because the two kinds of
// traffic want opposite things.
//
// BEST-EFFORT (telemetry, scan results, cal status): losing a frame is fine —
// another one is along in a moment — but stalling the main loop is not. A 500 ms
// retry budget used to blow 50-60 ms holes in INA230 polling and other
// time-critical work, which is why this was cut to 3 x 5 ms.
//
// RELIABLE (file chunks): a dropped chunk is LOST DATA. Applying the best-effort
// policy to a download meant chunks really were dropped under congestion (the
// "~50% data loss" the old code fought), so the download loop compensated with a
// fixed 30 ms delay per chunk to keep the queue too shallow for the drop path to
// fire — capping transfers at ~16 kB/s and leaving the radio idle ~90% of the
// time. We were throttling the transfer to hide a data-loss bug instead of fixing
// it. Waiting is safe here: the OC pauses I2S ingest and I2C service for the whole
// transfer (beginPhoneIO), so there is no time-critical polling to protect.
//
// Except for a launch (#2157 E5). The task that waits here is the one that
// raises the out computer's pyro consent, so a file chunk can be told to stop
// waiting: setFileSendStop().
//
// Retry PACING matters as much as the budget. A blocked notification can only
// clear when the controller drains, and the controller only drains at a
// connection event — every ~30 ms. Retrying every 2 ms therefore made ~15
// doomed attempts per event, and each attempt is not free: it allocates an
// mbuf, copies ~500 bytes into it, calls into the host stack (which logs), and
// frees it again. All of that runs on the NimBLE host task — the same task that
// has to do the draining. We were competing with the thing we were waiting for.
//
// 5 ms still probes ~6 times per connection event, which is ample to refill the
// queue promptly after a drain (there are ~25 ms of slack before the next
// event), at a third of the churn.
static constexpr int NOTIFY_BEST_EFFORT_RETRIES  = 3;
static constexpr int NOTIFY_BEST_EFFORT_DELAY_MS = 5;
static constexpr int NOTIFY_RELIABLE_DELAY_MS    = 5;

// #524: the RELIABLE budget is no longer a constant, because a constant cannot know
// how often the link actually carries data.
//
// It was 500 ms. Bench 2026-07-14: the fast-parameter request lost a collision race
// with iOS (status=554 four times, then kConnParamMaxAttempts gave up), so a download
// ran on the IDLE link — 200 ms interval, latency 4. Latency is events the peripheral
// may SKIP, so the effective period was 200 x (4+1) = ONE SECOND. A 500 ms budget
// cannot span even a single connection event on that link: every chunk exhausted its
// retries, and the transfer aborted after 5 kB of an 8.5 MB file.
//
// Budget against the EFFECTIVE event period instead, so a slow link makes a download
// slow rather than impossible:
//     fast link (30 ms)  -> 240 ms, floored to 500 ms
//     idle link (1000 ms)-> 8 s
static constexpr uint32_t NOTIFY_RELIABLE_EVENTS        = 8;      // events worth of patience
static constexpr uint32_t NOTIFY_RELIABLE_MIN_BUDGET_MS = 500;
static constexpr uint32_t NOTIFY_RELIABLE_MAX_BUDGET_MS = 10000;  // a stuck link is still a bug

// #2157 E5: notify_data() gave up because its caller's stop said so. Clear of
// the BLE_HS_* codes, which are positive.
static constexpr int NOTIFY_STOPPED = -1;

static int notify_data(uint16_t conn_handle, uint16_t attr_handle,
                       const uint8_t* data, size_t len,
                       int max_retries = NOTIFY_BEST_EFFORT_RETRIES,
                       int retry_delay_ms = NOTIFY_BEST_EFFORT_DELAY_MS,
                       int* attempts_out = nullptr,  // #524: how long we were blocked
                       TR_BLE_To_APP::SendStopFn stop = nullptr)  // #2157 E5
{
    for (int attempt = 0; attempt < max_retries; attempt++)
    {
        if (attempts_out) *attempts_out = attempt;
        // #2157: every try, not once: a phone without the owner's code may have
        // connected, on the same handle, while this one waited for a free slot.
        if (!TR_BLE_To_APP::phoneMayHear()) return BLE_HS_ENOTCONN;
        struct os_mbuf* om = ble_hs_mbuf_from_flat(data, len);
        if (!om)
        {
            // Out of mbufs — wait for BLE controller to drain and retry
            if (attempt < max_retries - 1)
            {
                if (stop != nullptr && stop()) return NOTIFY_STOPPED;
                vTaskDelay(pdMS_TO_TICKS(retry_delay_ms));
                continue;
            }
            ESP_LOGE("BLE", "ble_hs_mbuf_from_flat failed after %d retries (len=%u)",
                     max_retries, (unsigned)len);
            return BLE_HS_ENOMEM;
        }

        int rc = ble_gatts_notify_custom(conn_handle, attr_handle, om);
        if (rc == BLE_HS_ENOMEM)
        {
            // Controller queue full — wait and retry
            if (attempt < max_retries - 1)
            {
                if (stop != nullptr && stop()) return NOTIFY_STOPPED;
                vTaskDelay(pdMS_TO_TICKS(retry_delay_ms));
                continue;
            }
            ESP_LOGE("BLE", "ble_gatts_notify_custom failed after %d retries, rc=%d",
                     max_retries, rc);
        }
        if (rc != 0 && rc != BLE_HS_ENOMEM)
        {
            ESP_LOGW("BLE", "notify_data failed, rc=%d", rc);
        }
        if (attempt > 0 && rc == 0)
        {
            // #524: was ESP_LOGI. Backpressure is the NORMAL state during a file
            // transfer — every chunk waits for the controller — so at INFO this
            // printed a console line per chunk, thousands of times, on the host
            // task in the middle of the transfer's hot path. It is a debug detail,
            // not news.
            ESP_LOGD("BLE", "notify_data succeeded after %d retries", attempt);
        }
        return rc;
    }
    return BLE_HS_ENOMEM;
}

// ============================================================================
// sendTelemetry
// ============================================================================

void TR_BLE_To_APP::sendTelemetry(const TelemetryData& data)
{
    static bool first_call = true;
    if (first_call)
    {
        ESP_LOGI(BLE_TAG, "sendTelemetry called, phone_open_=%s",
                 phone_open_ ? "true" : "false");
        first_call = false;
    }

    if (!phone_open_) return;

    // Build JSON string
    String json = buildTelemetryJSON(data);

    // Check if JSON exceeds MTU — truncated notifications produce unparseable JSON
    size_t max_notify = maxNotifyBytes();  // #283: live MTU, 20-B floor
    if (json.length() > max_notify)
    {
        static uint32_t last_warn_ms = 0;
        if (millis() - last_warn_ms > 5000)
        {
            ESP_LOGW(BLE_TAG, "Telemetry JSON %u bytes > MTU limit %u (mtu=%u), SKIPPING",
                     (unsigned)json.length(), (unsigned)max_notify,
                     (unsigned)effectiveMtu());
            last_warn_ms = millis();
        }
        return;
    }

    // Send via BLE notification
    int rc = notify_data(conn_handle_, telemetry_val_handle_,
                         (const uint8_t*)json.c_str(), json.length());
    if (rc != 0)
    {
        ESP_LOGW(BLE_TAG, "Telemetry notify failed, rc=%d", rc);
        return;
    }

    // Debug: Print first telemetry send (then every 10 seconds)
    static uint32_t last_print_ms = 0;
    if (millis() - last_print_ms > 10000)
    {
        ESP_LOGI(BLE_TAG, "Sent telemetry (%u bytes)", (unsigned)json.length());
        ESP_LOGI(BLE_TAG, "JSON: %s", json.c_str());
        last_print_ms = millis();
    }
}

uint8_t TR_BLE_To_APP::getCommand()
{
    // #384: consume the command and snapshot everything travelling with it in
    // the SAME critical section — a later BLE write can then only append to the
    // ring, never mutate the copy this command's handler is about to read via
    // getCommandPayload() / getDeleteFilename() / getDownloadFilename() /
    // getFileListPage().
    // #517: pop the OLDEST entry rather than clearing a single latch, so a
    // burst of commands is delivered in order instead of collapsing to the last.
    portENTER_CRITICAL(&s_cmd_mux);
    const bool got = cmd_ring_.pop(consumed_);
    portEXIT_CRITICAL(&s_cmd_mux);

    if (!got)
    {
        consumed_ = tr_ble::PendingCommand{};   // no command: empty payload/name/page
        return 0;
    }
    return consumed_.cmd;
}

// The three accessors below read the loop-task-only snapshot taken by
// getCommand(), so they need no lock: the NimBLE task can no longer reach the
// data this command's handler is using. (They used to read the live latch under
// the mux, which still let a BLE write arriving mid-handler swap the filename
// or page out from under it — the gap #384 left open.)

uint8_t TR_BLE_To_APP::getFileListPage()
{
    uint8_t page = consumed_.file_list_page;
    consumed_.file_list_page = 0;   // "clears after reading" contract
    return page;
}

// #1144: entries the app asked for, or 0 if it sent no per_page byte. Same
// clears-after-reading contract as the page, for the same reason (#384).
uint8_t TR_BLE_To_APP::getFileListPerPage()
{
    uint8_t n = consumed_.file_list_per_page;
    consumed_.file_list_per_page = 0;
    return n;
}

String TR_BLE_To_APP::getDeleteFilename()
{
    // Empty unless the command just consumed was a delete (cmd 3) — the name
    // belongs to that entry, so it can't leak onto an unrelated command the
    // way the shared latch could.
    String name(consumed_.delete_name);
    consumed_.delete_name[0] = '\0';   // "clears after reading" contract
    return name;
}

String TR_BLE_To_APP::getDownloadFilename()
{
    // Empty unless the command just consumed was a download (cmd 4). The OC
    // calls this on EVERY command (main.cpp: after the cmd dispatch chain), so
    // a stale name here would kick off a spurious file transfer.
    String name(consumed_.download_name);
    consumed_.download_name[0] = '\0';   // "clears after reading" contract
    return name;
}

void TR_BLE_To_APP::sendConfigJSON(const String& json)
{
    if (!phone_open_) return;

    // Guard against MTU truncation
    size_t max_notify = maxNotifyBytes();  // #283: live MTU, 20-B floor
    if (json.length() > max_notify)
    {
        ESP_LOGW(BLE_TAG, "Config JSON %u bytes > MTU limit %u, SKIPPING",
                 (unsigned)json.length(), (unsigned)max_notify);
        return;
    }

    int rc = notify_data(conn_handle_, telemetry_val_handle_,
                         (const uint8_t*)json.c_str(), json.length());
    if (rc != 0)
    {
        ESP_LOGW(BLE_TAG, "Config notify failed, rc=%d", rc);
    }
}

void TR_BLE_To_APP::sendFileList(const String& files_json)
{
    if (!phone_open_) return;

    // Store JSON in member variable so it persists
    file_list_json_ = files_json;

    // #1144 item 1: the one file-ops JSON path that never had the guard
    // sendConfigJSON/sendTelemetryJSON have. A full page (FILES_PER_PAGE = 5,
    // ~53 B per entry, ~270 B) does not fit an ATT MTU of 185; NimBLE trims
    // the notification to the MTU and returns 0, so the app parsed truncated
    // JSON while this logged the full length as sent. Skip and say so. The
    // page size itself is a wire contract shared with both apps (they compute
    // page counts from it), so it is not derived from the MTU here.
    {
        const size_t max_notify = maxNotifyBytes();
        if (file_list_json_.length() > max_notify)
        {
            ESP_LOGW(BLE_TAG, "File list JSON %u B > MTU limit %u (mtu=%u), SKIPPING — "
                              "a truncated page is unparseable; the app will time out "
                              "this page instead",
                     (unsigned)file_list_json_.length(), (unsigned)max_notify,
                     (unsigned)effectiveMtu());
            return;
        }
    }

    int rc = notify_data(conn_handle_, file_ops_val_handle_,
                         (const uint8_t*)file_list_json_.c_str(),
                         file_list_json_.length());
    if (rc != 0)
    {
        ESP_LOGW(BLE_TAG, "File list notify failed, rc=%d", rc);
        return;
    }

    static uint32_t file_list_send_count = 0;
    file_list_send_count++;
    ESP_LOGI(BLE_TAG, "Sent file list (%u bytes) #%lu",
             (unsigned)file_list_json_.length(), (unsigned long)file_list_send_count);
}

void TR_BLE_To_APP::sendScanResults(float start_mhz, float step_khz,
                                     const int8_t* rssi, uint8_t n)
{
    if (!phone_open_ || rssi == nullptr) return;

    uint8_t buf[10 + 128];
    buf[0] = 0xAA;
    memcpy(&buf[1], &start_mhz, 4);
    memcpy(&buf[5], &step_khz,  4);
    buf[9] = n;
    for (uint8_t i = 0; i < n; ++i)
    {
        buf[10 + i] = (uint8_t)rssi[i];
    }
    const size_t total = 10u + (size_t)n;

    int rc = notify_data(conn_handle_, file_ops_val_handle_, buf, total);
    if (rc != 0)
    {
        ESP_LOGW(BLE_TAG, "Scan result notify failed, rc=%d", rc);
        return;
    }
    ESP_LOGI(BLE_TAG, "Sent scan results (%u bytes, %u samples)",
             (unsigned)total, (unsigned)n);
}

void TR_BLE_To_APP::sendMagCalStatus(const uint8_t* status_bytes, size_t len)
{
    if (!phone_open_ || status_bytes == nullptr || len == 0) return;
    // 0xCA marker + payload.  Cap len defensively so a malformed FC frame
    // can't blow the local buffer; the real payload is fixed at 22 bytes
    // (sizeof(MagCalStatusData)).
    constexpr size_t MAX_PAYLOAD = 64;
    if (len > MAX_PAYLOAD) len = MAX_PAYLOAD;

    uint8_t buf[1 + MAX_PAYLOAD];
    buf[0] = 0xCA;
    memcpy(&buf[1], status_bytes, len);

    int rc = notify_data(conn_handle_, file_ops_val_handle_, buf, 1 + len);
    if (rc != 0)
    {
        // Don't spam at high cadence — log once per failure burst.
        static uint32_t fail_count = 0;
        if ((fail_count++ % 32) == 0)
        {
            ESP_LOGW(BLE_TAG, "Mag-cal status notify failed, rc=%d (count=%lu)",
                     rc, (unsigned long)fail_count);
        }
    }
}

void TR_BLE_To_APP::sendSensorCalStatus(const uint8_t* status_bytes, size_t len)
{
    if (!phone_open_ || status_bytes == nullptr || len == 0) return;
    // 0xCB marker + payload (sibling of mag cal's 0xCA).  Real payload is
    // fixed at sizeof(SensorCalStatusData); cap defensively.
    constexpr size_t MAX_PAYLOAD = 64;
    if (len > MAX_PAYLOAD) len = MAX_PAYLOAD;

    uint8_t buf[1 + MAX_PAYLOAD];
    buf[0] = 0xCB;
    memcpy(&buf[1], status_bytes, len);

    int rc = notify_data(conn_handle_, file_ops_val_handle_, buf, 1 + len);
    if (rc != 0)
    {
        static uint32_t fail_count = 0;
        if ((fail_count++ % 32) == 0)
        {
            ESP_LOGW(BLE_TAG, "Sensor-cal status notify failed, rc=%d (count=%lu)",
                     rc, (unsigned long)fail_count);
        }
    }
}

void TR_BLE_To_APP::sendRawNavStatus(const uint8_t* status_bytes, size_t len)
{
    if (!phone_open_ || status_bytes == nullptr || len == 0) return;
    // 0xD5 marker (RAW_NAV_APP_MARKER) + payload (sizeof(RawNavStatusData)); cap defensively.
    constexpr size_t MAX_PAYLOAD = 64;
    if (len > MAX_PAYLOAD) len = MAX_PAYLOAD;

    uint8_t buf[1 + MAX_PAYLOAD];
    buf[0] = 0xD5;
    memcpy(&buf[1], status_bytes, len);

    int rc = notify_data(conn_handle_, file_ops_val_handle_, buf, 1 + len);
    if (rc != 0)
    {
        static uint32_t fail_count = 0;
        if ((fail_count++ % 32) == 0)
        {
            ESP_LOGW(BLE_TAG, "Raw-nav status notify failed, rc=%d (count=%lu)",
                     rc, (unsigned long)fail_count);
        }
    }
}

void TR_BLE_To_APP::sendPadCalStatus(const uint8_t* status_bytes, size_t len)
{
    if (!phone_open_ || status_bytes == nullptr || len == 0) return;
    // 0xD0 marker + payload (sizeof(PadCalStatusData)); cap defensively.
    constexpr size_t MAX_PAYLOAD = 64;
    if (len > MAX_PAYLOAD) len = MAX_PAYLOAD;

    uint8_t buf[1 + MAX_PAYLOAD];
    buf[0] = 0xD0;
    memcpy(&buf[1], status_bytes, len);

    int rc = notify_data(conn_handle_, file_ops_val_handle_, buf, 1 + len);
    if (rc != 0)
    {
        static uint32_t fail_count = 0;
        if ((fail_count++ % 32) == 0)
        {
            ESP_LOGW(BLE_TAG, "Pad-cal status notify failed, rc=%d (count=%lu)",
                     rc, (unsigned long)fail_count);
        }
    }
}

void TR_BLE_To_APP::sendAccelCalStatus(const uint8_t* status_bytes, size_t len)
{
    if (!phone_open_ || status_bytes == nullptr || len == 0) return;
    // 0xD1 marker + payload (AccelCalStatusData, and AccelCalHighGStatus after
    // it from an FC that sends one: 114 B); cap defensively.
    constexpr size_t MAX_PAYLOAD = 128;
    if (len > MAX_PAYLOAD) len = MAX_PAYLOAD;

    uint8_t buf[1 + MAX_PAYLOAD];
    buf[0] = 0xD1;
    memcpy(&buf[1], status_bytes, len);

    int rc = notify_data(conn_handle_, file_ops_val_handle_, buf, 1 + len);
    if (rc != 0)
    {
        static uint32_t fail_count = 0;
        if ((fail_count++ % 32) == 0)
        {
            ESP_LOGW(BLE_TAG, "Accel-cal status notify failed, rc=%d (count=%lu)",
                     rc, (unsigned long)fail_count);
        }
    }
}

void TR_BLE_To_APP::sendSdrAlignStatus(const uint8_t* status_bytes, size_t len)
{
    if (!phone_open_ || status_bytes == nullptr || len == 0) return;
    // 0xD2 marker + SdrAlignStatusData (111 B); cap defensively.
    constexpr size_t MAX_PAYLOAD = 128;
    if (len > MAX_PAYLOAD) len = MAX_PAYLOAD;

    uint8_t buf[1 + MAX_PAYLOAD];
    buf[0] = 0xD2;
    memcpy(&buf[1], status_bytes, len);

    int rc = notify_data(conn_handle_, file_ops_val_handle_, buf, 1 + len);
    if (rc != 0)
    {
        static uint32_t fail_count = 0;
        if ((fail_count++ % 32) == 0)
        {
            ESP_LOGW(BLE_TAG, "SDR board IMU status notify failed, rc=%d (count=%lu)",
                     rc, (unsigned long)fail_count);
        }
    }
}

bool TR_BLE_To_APP::sendGnssSatReport(const uint8_t* record_bytes, size_t len, uint8_t marker)
{
    if (!phone_open_ || record_bytes == nullptr || len == 0) return false;
    // The marker (0xD3, or 0xD4 for the L5 band) + the record as the out computer trimmed it to one
    // notification (GNSSSatData: 10 + 6 * 32 = 202 B at most); cap defensively.
    constexpr size_t MAX_PAYLOAD = 202;
    if (len > MAX_PAYLOAD) len = MAX_PAYLOAD;

    uint8_t buf[1 + MAX_PAYLOAD];
    buf[0] = marker;
    memcpy(&buf[1], record_bytes, len);

    int rc = notify_data(conn_handle_, file_ops_val_handle_, buf, 1 + len);
    if (rc != 0)
    {
        static uint32_t fail_count = 0;
        if ((fail_count++ % 32) == 0)
        {
            ESP_LOGW(BLE_TAG, "GNSS satellites notify failed, rc=%d (count=%lu)",
                     rc, (unsigned long)fail_count);
        }
        return false;
    }
    return true;
}

void TR_BLE_To_APP::sendStorageStats(uint8_t marker, const uint8_t* bytes, size_t len)
{
    if (!phone_open_ || bytes == nullptr || len == 0) return;
    // marker (0xCC rocket / 0xCD base station) + packed struct; cap defensively.
    constexpr size_t MAX_PAYLOAD = 64;
    if (len > MAX_PAYLOAD) len = MAX_PAYLOAD;

    uint8_t buf[1 + MAX_PAYLOAD];
    buf[0] = marker;
    memcpy(&buf[1], bytes, len);

    int rc = notify_data(conn_handle_, file_ops_val_handle_, buf, 1 + len);
    if (rc != 0)
    {
        static uint32_t fail_count = 0;
        if ((fail_count++ % 32) == 0)
        {
            ESP_LOGW(BLE_TAG, "Storage-stats notify failed, rc=%d (count=%lu)",
                     rc, (unsigned long)fail_count);
        }
    }
}

void TR_BLE_To_APP::sendRecoveryEndResult(uint8_t result)
{
    if (!phone_open_) return;
    // 0xCF marker + the command it answers + the result. Next free
    // discriminator after 0xCA-0xCE; an unknown one is not rejected loudly on
    // the app side, it is fed to the file-list JSON parser, so the number
    // matters.
    uint8_t buf[3] = { 0xCF, 69, result };
    int rc = notify_data(conn_handle_, file_ops_val_handle_, buf, sizeof(buf));
    if (rc != 0)
    {
        // An outcome the app never hears looks like a dead button — and here
        // the operator is deciding whether the rocket is safe to handle, so a
        // silent failure is worse than usual.
        ESP_LOGW(BLE_TAG, "Recovery-end notify failed, rc=%d (result=%u)",
                 rc, (unsigned)result);
    }
}

void TR_BLE_To_APP::sendPyroTestRefusal(uint8_t refused_cmd, uint8_t channel, uint8_t reason)
{
    if (!phone_open_) return;
    // 0xCE marker + refused cmd + channel + reason (sibling of 0xCA..0xCD).
    uint8_t buf[4] = { 0xCE, refused_cmd, channel, reason };
    int rc = notify_data(conn_handle_, file_ops_val_handle_, buf, sizeof(buf));
    if (rc != 0)
    {
        // A refusal the app never hears about looks like a dead button, so
        // log every failure (these are one-shot, not a periodic stream).
        ESP_LOGW(BLE_TAG, "Pyro-refusal notify failed, rc=%d (cmd=%u ch=%u)",
                 rc, (unsigned)refused_cmd, (unsigned)channel);
    }
}

bool TR_BLE_To_APP::sendStartRefusal(uint8_t refused_start, uint8_t reason)
{
    if (!phone_open_) return true;
    uint8_t buf[3] = { 0xD6, refused_start, reason };
    return notify_data(conn_handle_, file_ops_val_handle_, buf, sizeof(buf)) == 0;
}

bool TR_BLE_To_APP::sendFileChunk(uint32_t offset, const uint8_t* data,
                                   size_t len, bool eof, bool abort)
{
    if (!phone_open_) return false;

    // Build chunk packet: [offset(4)][length(2)][flags(1)][data(N)]
    const size_t header_size = 7;
    const size_t packet_size = header_size + len;

    // #1160 / #1155 item 2: refuse an over-MTU packet rather than let the
    // controller clip it. NimBLE's ble_att_tx_dflt() calls
    // ble_att_truncate_to_mtu(), drops the excess and RETURNS 0, so without
    // this the chunk "succeeds", the caller counts the bytes as sent, and the
    // app receives a header promising more bytes than arrived. Every other
    // notify path already checks maxNotifyBytes(); this was the one that
    // carries the data. maxNotifyBytes() reads the same live per-connection
    // MTU the stack truncates against, so this can never refuse a packet that
    // would have survived.
    {
        const size_t max_notify = maxNotifyBytes();
        if (packet_size > max_notify)
        {
            ESP_LOGE(BLE_TAG, "File chunk %u B (data %u) > MTU limit %u (mtu=%u) — "
                              "REFUSED, not truncated. The caller sized this chunk "
                              "against a different MTU.",
                     (unsigned)packet_size, (unsigned)len, (unsigned)max_notify,
                     (unsigned)effectiveMtu());
            return false;
        }
    }

    // Reallocate buffer if needed (persistent across calls)
    if (chunk_buffer_size_ < packet_size)
    {
        if (chunk_buffer_ != nullptr)
        {
            delete[] chunk_buffer_;
        }
        chunk_buffer_ = new uint8_t[packet_size];
        chunk_buffer_size_ = packet_size;
    }

    // Offset (4 bytes, little-endian)
    chunk_buffer_[0] = (offset >> 0) & 0xFF;
    chunk_buffer_[1] = (offset >> 8) & 0xFF;
    chunk_buffer_[2] = (offset >> 16) & 0xFF;
    chunk_buffer_[3] = (offset >> 24) & 0xFF;

    // Length (2 bytes, little-endian)
    chunk_buffer_[4] = (len >> 0) & 0xFF;
    chunk_buffer_[5] = (len >> 8) & 0xFF;

    // Flags (1 byte): bit 0 = EOF, bit 1 = ABORT (#526). ABORT only ever rides an
    // EOF chunk — it means "this is the end AND it failed".
    chunk_buffer_[6] = (uint8_t)((eof ? kChunkFlagEof : 0) | (abort ? kChunkFlagAbort : 0));

    // Data
    if (len > 0 && data != nullptr)
    {
        memcpy(chunk_buffer_ + header_size, data, len);
    }

    // #524: RELIABLE budget — wait for the controller to drain rather than drop.
    // A dropped file chunk is lost data, unlike a dropped telemetry frame. Sized
    // against the link's EFFECTIVE event period, not a constant (see above).
    uint32_t budget_ms = effectiveEventMs() * NOTIFY_RELIABLE_EVENTS;
    if (budget_ms < NOTIFY_RELIABLE_MIN_BUDGET_MS) budget_ms = NOTIFY_RELIABLE_MIN_BUDGET_MS;
    if (budget_ms > NOTIFY_RELIABLE_MAX_BUDGET_MS) budget_ms = NOTIFY_RELIABLE_MAX_BUDGET_MS;

    int attempts = 0;
    const int rc = notify_data(conn_handle_, file_transfer_val_handle_,
                               chunk_buffer_, packet_size,
                               (int)(budget_ms / NOTIFY_RELIABLE_DELAY_MS),
                               NOTIFY_RELIABLE_DELAY_MS,
                               &attempts, file_send_stop_);

    // #2157 E5: the caller wants out now, and logs why. Nothing below is worth
    // the time: a zero-attempt stop is no sample of the queue either.
    if (rc == NOTIFY_STOPPED) return false;

    // #524 diagnostic. A run of zero-wait sends is the controller queue emptying
    // into us; its length is the queue depth in chunks. See XferStats.
    xfer_.chunks++;
    xfer_.retries_total += (uint32_t)attempts;
    if ((uint32_t)attempts > xfer_.retries_max) xfer_.retries_max = (uint32_t)attempts;
    if (attempts == 0)
    {
        if (++xfer_burst_ > xfer_.burst_max) xfer_.burst_max = xfer_burst_;
    }
    else
    {
        xfer_burst_ = 0;
    }

    // Track the link, don't just read it once at the end. Bench 2026-07-14 finished a
    // download at rssi=-107 dBm — the sensitivity floor — where the LL is retransmitting
    // and each retransmit eats one of the ~4 packet slots per connection event that the
    // transfer rate is made of. One sample cannot distinguish that from a stray reading.
    if ((xfer_.chunks % kRssiSampleEveryChunks) == 1)
    {
        const int8_t r = connRssi();
        if (r != 0)
        {
            if (r < xfer_.rssi_min) xfer_.rssi_min = r;
            if (r > xfer_.rssi_max) xfer_.rssi_max = r;
            xfer_.rssi_sum += r;
            xfer_.rssi_n++;
        }
    }

    if (rc != 0)
    {
        // Report it. The caller must abort the transfer rather than carry on and
        // hand the app a file with a hole in it.
        ESP_LOGW(BLE_TAG, "File chunk notify FAILED after full backpressure, rc=%d "
                          "(offset=%lu len=%u)",
                 rc, (unsigned long)offset, (unsigned)len);
        return false;
    }

    // Minimal debug: only log first and last chunks
    if (offset == 0 || eof)
    {
        ESP_LOGI(BLE_TAG, "Chunk offset=%lu, len=%u, eof=%s",
                 (unsigned long)offset, (unsigned)len, eof ? "true" : "false");
    }
    return true;
}

// #2157 E5. Not sendFileChunk with a small budget: that one asks the stop
// function, which is still saying "stop" when this is wanted.
bool TR_BLE_To_APP::trySendFileAbort(uint32_t offset)
{
    if (!phone_open_) return false;
    // offset(4, LE) + length(2) = 0 + flags(1): sendFileChunk's empty EOF|ABORT.
    const uint8_t pkt[7] = {
        (uint8_t)(offset >> 0),  (uint8_t)(offset >> 8),
        (uint8_t)(offset >> 16), (uint8_t)(offset >> 24),
        0, 0, (uint8_t)(kChunkFlagEof | kChunkFlagAbort),
    };
    struct os_mbuf* om = ble_hs_mbuf_from_flat(pkt, sizeof(pkt));
    if (om == nullptr) return false;
    return ble_gatts_notify_custom(conn_handle_, file_transfer_val_handle_, om) == 0;
}

// ============================================================================
// Private Helpers
// ============================================================================

String TR_BLE_To_APP::buildTelemetryJSON(const TelemetryData& data)
{
    // Stack buffer for JSON construction.  Sized with comfortable headroom
    // above the negotiated BLE MTU (typically 512, payload window 509) so
    // a near-full frame still has slack — every add* lambda below does an
    // upfront fit check and silently drops the field rather than memcpy'ing
    // past the end.  Unchecked overflow here previously crashed the BS
    // (cache-disabled MMU fault from corrupted stack) and silently dropped
    // every telemetry update once size crept past 512.  See #138 / memory:
    // "BLE telemetry JSON exceeding MTU silently drops all updates".
    char buf[640];
    // #282/#283: the frame is capped at the live link's payload window
    // (maxNotifyBytes reads ble_att_mtu, so a missed BLE_GAP_EVENT_MTU callback
    // can't strand us at the 0 cache). sendTelemetry() drops the WHOLE
    // notification when the finished JSON exceeds (negotiated_mtu_ - 3), so
    // building past that window silently blacked out the live dashboard during
    // the highest-information phase of flight. Instead the low-priority tail
    // falls off and the frame carries "tr" (2 when only Tiers 2 and 3 lost
    // fields, 1 when Tier 1 did): a trimmed-but-valid frame always goes out.
    // Before the MTU exchange completes the window is the 23-B default, so only
    // the top of Tier 1 fits, which is correct.
    //
    // TelemetryJsonPacker.h holds the fit rules: each field at the width it
    // really prints (2026-11-22; a number used to be charged 24 B, which trimmed
    // frames up to ~30 B short of the window), the bytes held back for "tr",
    // what its 1 and 2 mean, and the Tier 1 floor. Fields go in below in
    // priority order, recovery- and dashboard-critical first, so what falls off
    // is what the operator can most afford to lose live.
    tr_ble::TelemetryJsonPacker pk(buf, sizeof(buf), maxNotifyBytes());
    auto addFloat  = [&](const char* key, float value, int decimals)  { pk.addFloat(key, value, decimals); };
    auto addDouble = [&](const char* key, double value, int decimals) { pk.addDouble(key, value, decimals); };
    auto addInt    = [&](const char* key, int value)                   { pk.addInt(key, value); };
    auto addUint   = [&](const char* key, uint32_t value)              { pk.addUint(key, value); };
    auto addString = [&](const char* key, const char* value)           { pk.addString(key, value); };
    // (addBool removed — every bool now lives in the "fs" bitfield.)

    // Fields are emitted in priority order (#282): recovery- and
    // dashboard-critical first, diagnostics last.  When a worst-case frame
    // exceeds the MTU window, the packer drops fields from the tail — so the
    // operator keeps state, flight-phase/pyro/health flags, position, altitude,
    // and battery live, and only loses low-value extras (filename, link
    // stats, unit name) during the brief peak-payload window.

    // ── Tier 1: recovery + dashboard-critical ─────────────────────────────
    // "Never sacrificed" in the sense that nothing BELOW this tier is emitted
    // once any of it has been dropped (see the floor at the Tier 2 boundary).
    // Under a genuinely tiny MTU some of Tier 1 can still be lost — the frame
    // then carries only what fit, plus "tr":1 (the value the apps show their
    // trim advisory for; "tr":2 says Tier 1 went in whole). It is not a
    // guarantee that every field here always ships; it is a guarantee that
    // they outrank everything that follows, which is what the old wording
    // wrongly implied was already true.

    // #570: source rocket id FIRST — it is the multi-rocket DEMUX KEY. The BS
    // relays every rocket on one characteristic and the app attributes each
    // frame by "rid"; it used to ride Tier 2, where a peak-payload frame
    // (boost + GPS fix under a small MTU) could trim it and the app would
    // book rocket B's telemetry to the selected rocket A. ~6 B, never
    // droppable. (Direct FC/OC connections have no rid — omitted as before.)
    if (data.source_rocket_id > 0) {
        addInt("rid", data.source_rocket_id);
        // Three-rocket support: the base station saw two rockets on this rid.
        // Tier 1 beside the key it qualifies (~8 B, only when set): the frame
        // it rides may be a blend of two rockets, and the app must say so.
        if (data.source_dup_rid) {
            addInt("dup", 1);
        }
        // Which board this rid is, from its name beacon's unit ID. Tier 1
        // beside the key it qualifies (17 B; 9 B while not known): the apps
        // find the board in My Devices by it and stop guessing from the
        // number and the name, and the name ("run") is the first thing a full
        // frame leaves out. "" says the base station cannot vouch for a board
        // right now, and the apps then do not go by the name either. Left out
        // for a rocket whose beacons carry no ID: the apps go by the name, as
        // before. The value is eight hex digits, so nothing to escape.
        if (data.source_unit_id) {
            addString("rui", data.source_unit_id);
        }
    }

    // State
    addString("st", data.state);

    // FC boot progress — Tier 1, immediately after the state, because it
    // QUALIFIES the state: during the FC's ~10 s setup_fc there is no
    // rocket_state at all, and the app would otherwise show a bare
    // "INITIALIZATION" that is really just a zeroed field.  Both keys are
    // omitted once the FC starts sending real state, so this costs nothing in
    // the peak-payload case the tiering exists to protect (boost + GPS fix
    // under a small MTU) — by then boot_valid is false.  "bd" is further
    // omitted when no step degraded, which is the normal boot.
    if (data.boot_valid) {
        addUint("bs", data.boot_step);
        addUint("bt", data.boot_elapsed_ms);
        if (data.boot_degraded != 0) {
            addUint("bd", data.boot_degraded);
        }
    }

    // #95: data freshness status.  LIVE is the default and is omitted
    // entirely to save bytes — the iOS app treats "ds" absent as LIVE.
    // Kept up front so a stale frame is always *flagged* as stale.
    if (data.data_status != TelemetryData::DataStatus::LIVE) {
        addInt("ds", (int)data.data_status);
        if (data.data_status == TelemetryData::DataStatus::STALE) {
            addUint("age", data.data_age_ms);
        }
    }

    // Packed flight-status bits (saves ~90 B vs 8 separate JSON booleans).
    // The pyro flags use the same trick via "ps" — same pattern.  "fs" is a
    // JSON int, so bits past 7 are fine (older app builds just mask them off).
    //   b0  launch_flag           b4  pwr_pin_on
    //   b1  vel_u_apogee_flag     b5  camera_recording
    //   b2  alt_apogee_flag       b6  logging_active
    //   b3  alt_landed_flag       b7  bs_logging_active
    //   b8  sim_active (#393)     b9  burnout_flag (#191)
    //   b10 NEVER sent: both apps keep their own "past apogee" latch in it
    //       (pastApogeeBit, #968), and one that reads it set takes the flight
    //       for past apogee
    //   b11-12 no_gnss_why, a 2-bit code
    //   b13 self_powered          b14 restored_flight
    // no_gnss_why sits here and not in a key of its own because the frame it is
    // for has no room: a V10's with a log open and no fix is 2 B short of
    // trimming (test_telemetry_json_packer), and two more digits are what this
    // costs.  b13 and b14 are a fifth digit, sent only in a session the user
    // did not begin, and with it that frame is full to the byte.
    {
        uint16_t fs = (data.launch_flag        ? 0x001 : 0)
                    | (data.vel_u_apogee_flag  ? 0x002 : 0)
                    | (data.alt_apogee_flag    ? 0x004 : 0)
                    | (data.alt_landed_flag    ? 0x008 : 0)
                    | (data.pwr_pin_on         ? 0x010 : 0)
                    | (data.camera_recording   ? 0x020 : 0)
                    | (data.logging_active     ? 0x040 : 0)
                    | (data.bs_logging_active  ? 0x080 : 0)
                    | (data.sim_active         ? 0x100 : 0)
                    | (data.burnout_flag       ? 0x200 : 0)
                    | ((data.no_gnss_why & 0x3u) << 11)
                    | (data.self_powered       ? 0x2000 : 0)
                    | (data.restored_flight    ? 0x4000 : 0);
        addInt("fs", fs);
    }

    // Pyro channel status — 9 bits packed into one JSON int. New-PCB
    // layout: bit 0 = global armed (single ARM FET), then per-channel
    // (cont, fired) pairs for channels 1..4. Omitted when all zero.
    {
        uint32_t ps = data.pyro_armed ? 0x001u : 0u;
        if (data.pyro_cont[0])  ps |= 0x002u;
        if (data.pyro_fired[0]) ps |= 0x004u;
        if (data.pyro_cont[1])  ps |= 0x008u;
        if (data.pyro_fired[1]) ps |= 0x010u;
        if (data.pyro_cont[2])  ps |= 0x020u;
        if (data.pyro_fired[2]) ps |= 0x040u;
        if (data.pyro_cont[3])  ps |= 0x080u;
        if (data.pyro_fired[3]) ps |= 0x100u;
        if (ps != 0) { addInt("ps", (int)ps); }
    }
    // #2157: the same over the radio, from the base station. Tier 1: after a
    // landing it says which charge is still live. At most 9 B, and only on a
    // relayed frame, which has no "ps".
    if (data.pyro_reported) { addUint("pr", data.pyro_report); }

    // Sensor health scorecard bitfield (#303): 2 bits/sensor, NA/OK/DEGRADED/BAD.
    // Omitted when zero (nothing reported) to save MTU; iOS unpacks per SH_*_SHIFT.
    if (data.sensor_health != 0) { addInt("h", (int)data.sensor_health); }
    // #1755: an AUTO mounting's pad confirmation (a SensorHealthState), the
    // apps' "Mounting" dot. Tier 1 beside "h" because it gates the same
    // go/no-go: trimmed, it would read N/A and let "Ready to fly" through.
    // Absent on a manual code and off the pad, so in flight, the
    // peak-payload case, it costs nothing.
    if (data.mount != 0) { addUint("mo", data.mount); }
    if (data.lora_region != 0) { addUint("lrg", data.lora_region); }

    // GPS — 5 decimals = ~1.1 m precision, plenty for tracking and saves
    // ~4 B/frame vs 7 decimals.  iOS decodes as Double regardless.
    addDouble("lat", data.latitude, 5);
    addDouble("lon", data.longitude, 5);
    addInt("nsat", data.num_sats);
    // #2157 (C4): the last usable position, from the base station's memory.
    // Beside a missing "lat"/"lon" it costs what those would have.
    if (data.last_fix_reported)
    {
        addDouble("fla", data.last_fix_lat, 5);
        addDouble("flo", data.last_fix_lon, 5);
        addUint("fag", data.last_fix_age_s);
    }
    // #552: horizontal accuracy, metres. Omitted when not reported (255), so
    // a board whose receiver has no equivalent costs nothing and the app can
    // tell "no value" from "a good value". Already travels on the LoRa frame
    // as hacc_u8 — this is the BLE half that was missing, so the app never
    // saw it on either link type.
    if (data.gnss_h_acc_m != 255) { addInt("hacc", (int)data.gnss_h_acc_m); }

    // Altitude / vertical rate — apogee tracking, recovery-critical.
    addFloat("palt", data.pressure_alt, 1);
    addFloat("arate", data.altitude_rate, 1);
    addFloat("galt", data.gnss_alt, 1);

    // #191: EKF ENU velocity — the ascent landing prediction integrates
    // [vE,vN,vU], so these are recovery-critical like arate.  NAN (no FC
    // data yet) is omitted by addFloat.
    addFloat("ve", data.vel_e, 1);
    addFloat("vn", data.vel_n, 1);
    addFloat("vu", data.vel_u, 1);

    // Max values
    addFloat("malt", data.max_alt_m, 1);
    addFloat("mspd", data.max_speed_mps, 1);

    // Battery
    if (data.battery_code != 0) addUint("btp", data.battery_code);   // shorter than the soc it replaces
    else                        addFloat("soc", data.soc, 1);
    addFloat("cur", data.current, 1);
    addFloat("vol", data.voltage, 2);
    if (data.battery_slept) addUint("slp", 1);

    // Tier 1 is over. If ANY of it was dropped, stop here — do not let Tiers 2
    // and 3 backfill the space it could not use.
    //
    // The packer is best-fit, not priority-ordered: it skips a field that
    // does not fit and keeps going, so a SMALLER field further down slips into
    // the gap a bigger, more important one just failed to fill. Worse,
    // a key costs one byte less while it is the frame's first, so a field
    // reached after everything above it was dropped is actively CHEAPER than
    // the ones it outranks. At MTU 23 those two effects combine to emit
    // {"af":"","tr":1} — the empty active-filename, a Tier 3 diagnostic, as the
    // sole survivor while state, position, altitude and battery were all
    // dropped. Observed on the bench 2026-08-03 and initially mistaken for a
    // wire-format break. The header above claimed Tier 1 was "never
    // sacrificed"; it was the only tier fully sacrificed.
    //
    // Best-fit is still right WITHIN the discretionary tiers — losing one bulky
    // field to keep three small ones is a good trade there — so the floor is
    // applied only at this boundary, not between Tier 2 and Tier 3.
    pk.endTier1();

    // ── Tier 2: attitude + IMU detail (dropped only under MTU pressure) ───
    // ("rid" moved to the head of Tier 1 — #570: it is the demux key.)

    // #2210: the flight ID of a relayed rocket, at most 12 B. Not Tier 1: the
    // base station's log has it in every SLOW frame, so a phone whose link is
    // too narrow for it loses a shortcut and nothing else. First in Tier 2
    // because a relayed frame is already cut in Tier 3 at MTU 512: anywhere
    // lower it would never be sent. The base station sets it on one frame in
    // a few (bsRelayFlightId), so what it pushes off the tail is back on the
    // next frame.
    if (data.flight_id != 0) { addUint("fid", data.flight_id); }

    // Roll command + quaternion — quat at 3 decimals gives ~0.06° angle
    // error in the derived Euler display, well under the dashboard's
    // %.1f° formatting.  Saves ~4 B per frame vs 4 decimals.
    addFloat("rcmd", data.roll_cmd, 1);
    addFloat("q0", data.q0, 3);
    addFloat("q1", data.q1, 3);
    addFloat("q2", data.q2, 3);
    addFloat("q3", data.q3, 3);

    // IMU - Gyroscope (deg/s)
    addFloat("gx", data.gyro_x, 1);
    addFloat("gy", data.gyro_y, 1);
    addFloat("gz", data.gyro_z, 1);

    // IMU - Low-G accelerometer (m/s^2)
    addFloat("lx", data.low_g_x, 1);
    addFloat("ly", data.low_g_y, 1);
    addFloat("lz", data.low_g_z, 1);

    // #850: camera / servo high-side-switch load currents, amps.
    //
    // NaN when the board carries no monitor (V7/V8, mini) or the ADC failed,
    // and addFloat drops NaN — so those boards pay ZERO bytes and the apps see
    // the keys simply absent. Absent must render as "no reading", never as
    // 0.0 A: a camera that is off and a camera whose monitor does not exist
    // look identical at 0 A, and only one of them is a fact.
    //
    // Two decimals. The GIMON gain spread is +/-13% so absolute accuracy is
    // ~+/-0.2 A, but that error is a stable per-board GAIN term — relative
    // movement is faithful, which is what watching for a stalled servo needs.
    addFloat("ccur", data.cam_current, 2);
    addFloat("scur", data.servo_current, 2);

    // #1166: hold-up supercap voltage and the OC's verdict on it.  Both absent
    // on boards without the V_SCAP sense line (addFloat drops NaN; state 0 is
    // not emitted), so V7/V8/V9 pay nothing.  "hu" 3 = under the charged bar
    // for the whole grace window: the apps show one quiet advisory line.
    // Two decimals: the bar is 2.2 V on a 2.5 V termination, 10 mV is plenty.
    addFloat("scap", data.scap_voltage, 2);
    if (data.holdup_state != 0) { addUint("hu", data.holdup_state); }

    // The gnss-sdr-dev board's IMU aiding (a SensorHealthState): absent with
    // no board, so every other build pays nothing. The apps' "GNSS IMU" dot.
    if (data.gnss_imu != 0) { addUint("gi", data.gnss_imu); }
    // And why it is amber or red (FC_STATUS v4's FCS_GNSS_IMU_WHY_*): the
    // apps' line under the dots. Absent while green, and from older firmware,
    // where the apps show the colour's own line.
    if (data.gnss_imu >= 2 && data.gnss_imu_why != 0) { addUint("gw", data.gnss_imu_why); }

    // #1553: the pyro fault-current trip, same shape — absent until there is
    // something to say. A channel that did nothing in a flight has no other
    // explanation on the phone, so this rides tier 2 with the hold-up.
    if (data.pyro_fault_trips != 0)
    {
        addUint("pft", data.pyro_fault_trips);
        addFloat("pfa", data.pyro_fault_peak_a, 1);
    }
    if (data.pyro_overlap != 0) { addUint("pfo", data.pyro_overlap); }

    // #412: the daughterboard modem. Absent on every board that has no
    // daughterboard — state 0 is not emitted and the fw string stays empty —
    // so the direct-radio boards pay nothing, same shape as "hu" above.
    // "mst" 2 (absent) and 3 (protocol mismatch) are deliberately separate:
    // 3 is a matched-pair problem a reflash fixes, 2 is a cable, a rail or a
    // dead board. Both mean the radio is off, which is why this rides the
    // DIRECT link — a mismatch cannot announce itself over LoRa.
    if (data.modem_state != 0)
    {
        addUint("mst", data.modem_state);
        if (data.modem_fw[0] != '\0') { addString("mfw", data.modem_fw); }
    }

    // ── Tier 3: diagnostics / link / base station (first to drop) ─────────

    // LoRa signal quality (NaN on direct connection — will be omitted)
    addFloat("rssi", data.rssi, 0);
    addFloat("snr", data.snr, 1);

    // #150: hop-state surface.  "hch" (current hop channel index) is only
    // emitted while the BS is actually following a hop schedule; "nidd"
    // (network-id mismatch drops) only once any occurred.  Fixed-mode
    // frames with a healthy nid pay zero bytes for either.
    if (data.hop_active) {
        addUint("hch", data.hop_channel_idx);
    }
    if (data.netid_drops > 0) {
        addUint("nidd", data.netid_drops);
        // The ID those frames carry, so the apps can say which network the
        // base station hears (2026-12-11 bench: 153 vs 240, and the app could
        // only say "mismatch"). Always sent with "nidd": 0 is a real ID.
        addUint("nidh", data.netid_heard);
    }
    // #570: size-mismatch drops (mixed-flash SIZE_OF_LORA_DATA trap) — the
    // sibling of "nidd". Zero bytes on a healthy link.
    if (data.size_drops > 0) {
        addUint("szd", data.size_drops);
    }

    // Base station
    // A noise scan in progress: the seconds left, so the apps can say the
    // base station is scanning and carries on after the scan. Absent
    // otherwise.
    if (data.bs_scan_s != 0) {
        addUint("bscn", data.bs_scan_s);
    }
    addFloat("bsoc", data.bs_soc, 1);
    addFloat("bvol", data.bs_voltage, 2);
    addFloat("bcur", data.bs_current, 0);
    // #714: the flight pack on the charger jack. NaN skips the key, so a
    // rocket and a base station with an empty jack cost nothing here.
    addFloat("pvol", data.bs_pack_voltage, 2);
    addFloat("pc1",  data.bs_pack_cell1, 2);
    addFloat("pc2",  data.bs_pack_cell2, 2);
    // Countdown to the silence-timeout close — only emitted while the log
    // is actually open (saves ~10 B per telemetry packet when idle).  iOS
    // renders this next to the Base Stn Log badge so the operator can see
    // the auto-close approaching during a long quiet stretch.
    if (data.bs_logging_active && data.bs_log_silence_remaining_s != 0xFFFF) {
        addUint("slrm", data.bs_log_silence_remaining_s);
    }

    // Data rates
    addFloat("rxk", data.rx_kbs, 1);
    addFloat("wrk", data.wr_kbs, 1);
    addUint("frx", data.frames_rx);
    addUint("fdr", data.frames_drop);

    // IMU - High-G accelerometer (NaN on base station — will be omitted)
    addFloat("hx", data.high_g_x, 1);
    addFloat("hy", data.high_g_y, 1);
    addFloat("hz", data.high_g_z, 1);

    // #390: rocket's board→rocket mounting orientation, packed
    // (mode << 5) | code.  Static per-flight context for the BS view —
    // rides the droppable tail, and is omitted entirely when the rocket
    // hasn't reported one (mode 0: pre-#390 firmware or FC not up yet).
    if (data.imu_orient_mode != 0) {
        addUint("imo", (uint32_t)(((data.imu_orient_mode & 0x3u) << 5)
                                  | (data.imu_orient_code & 0x1Fu)));
    }

    // Unit name + active log filename — variable-length and not needed live;
    // these are the first real bytes to fall off the tail under MTU pressure
    // (#282 explicitly calls out af/run as in-flight-droppable).
    if (data.source_rocket_id > 0 && data.source_unit_name && data.source_unit_name[0]) {
        addString("run", data.source_unit_name);
    }
    // No log file open: no "af" at all (both apps read it absent as ""). Its 8 B
    // keep a V10's READY frame with "gw" whole, if only just (test_telemetry_json_packer).
    if (data.active_file && data.active_file[0]) { addString("af", data.active_file); }

    // What the receiver tracks while it has no fix (FC_STATUS v5; the low byte
    // its satellites with a signal, the high byte the strongest's C/N0 in
    // dB-Hz): "nsat" is the satellites IN THE FIX, 0 until the first one, so
    // this is what tells a receiver that hears from one that hears nothing.
    // The out computer sends 0xFFFF (nothing) once there is a fix. Last, and
    // only where the owed fields left room: a frame that was whole without
    // "gt" never trims for it. Without it (an older image, a base station's
    // relay, no room) the apps show the fix's count alone, as before.
    if (data.gnss_track != 0xFFFF) { pk.addUintIfRoom("gt", data.gnss_track); }

    // #282: if any field was dropped to stay under the MTU window, "tr" tells
    // the app, so the partial frame isn't a silent blackout: 1 when a Tier 1
    // field went, 2 when only Tiers 2 and 3 did (the apps stay quiet for 2).
    // Its bytes are held back from every fit check, so it always fits.
    pk.finish();

    return String(buf);
}

// ============================================================================
// OTA receive (#8 phase 2) — owns the BLE-side state machine for OTAReceiver.
// ============================================================================

// Translate a TR_OTA_Receiver::Error to a short stable token the iOS app
// can switch on without reproducing the enum. nullptr for Ok.
static const char* ota_err_token(TR_OTA_Receiver::Error e)
{
    using E = TR_OTA_Receiver::Error;
    switch (e)
    {
        case E::Ok:                  return nullptr;
        case E::AlreadyActive:       return "already_active";
        case E::SessionNotActive:    return "session_not_active";
        case E::BeginFailed:         return "begin_failed";
        case E::BadOffset:           return "bad_offset";
        case E::SizeOverflow:        return "size_overflow";
        case E::WriteFailed:         return "write_failed";
        case E::SizeMismatch:        return "size_mismatch";
        case E::ShaMismatch:         return "sha_mismatch";
        case E::HashUnavailable:     return "hash_unavailable";   // #1142 item 1
        case E::EndFailed:           return "end_failed";
        case E::SetBootFailed:       return "set_boot_failed";
        case E::ImageIdentityMismatch: return "image_identity_mismatch";   // #1125
        case E::BootAlreadyCommitted:  return "boot_already_committed";    // #1142
        case E::RelayRingOverflow:     return "relay_ring_overflow";       // #1154
    }
    return "unknown";
}

void TR_BLE_To_APP::sendOtaStatusJSON(const char* state, const char* err,
                                       size_t bytes, const char* fw)
{
    if (!phone_open_) return;

    char buf[160];
    int n = 0;
    if (err && fw)
    {
        n = snprintf(buf, sizeof(buf),
                     "{\"type\":\"ota_status\",\"state\":\"%s\",\"bytes\":%u,\"err\":\"%s\",\"fw\":\"%s\"}",
                     state, (unsigned)bytes, err, fw);
    }
    else if (err)
    {
        n = snprintf(buf, sizeof(buf),
                     "{\"type\":\"ota_status\",\"state\":\"%s\",\"bytes\":%u,\"err\":\"%s\"}",
                     state, (unsigned)bytes, err);
    }
    else if (fw)
    {
        n = snprintf(buf, sizeof(buf),
                     "{\"type\":\"ota_status\",\"state\":\"%s\",\"bytes\":%u,\"fw\":\"%s\"}",
                     state, (unsigned)bytes, fw);
    }
    else
    {
        n = snprintf(buf, sizeof(buf),
                     "{\"type\":\"ota_status\",\"state\":\"%s\",\"bytes\":%u}",
                     state, (unsigned)bytes);
    }
    if (n < 0 || (size_t)n >= sizeof(buf)) return;

    size_t max_notify = maxNotifyBytes();  // #283: live MTU, 20-B floor
    if ((size_t)n > max_notify) return;  // silent skip per the project-wide MTU guard

    notify_data(conn_handle_, file_ops_val_handle_, (const uint8_t*)buf, n);
}

void TR_BLE_To_APP::otaStatusCallback(void* user, TR_OTA_Receiver::State state,
                                       TR_OTA_Receiver::Error err, size_t bytes_written)
{
    auto* self = static_cast<TR_BLE_To_APP*>(user);
    using S = TR_OTA_Receiver::State;

    // Authoritative clear of the OTA-active flag (#17): any terminal,
    // non-rebooting state means the I2C battery poll can resume. Covers
    // begin-fail, mid-stream chunk-fail, finish-verify-fail, and abort —
    // all of which the receiver routes through here. ReadyToBoot keeps the
    // flag set because the device reboots within ~500 ms.
    if (state == S::Idle || state == S::VerifyFailed)
    {
        self->ota_session_active_ = false;
    }

    const char* state_str = nullptr;
    const char* fw_str = nullptr;
    switch (state)
    {
        case S::Idle:         state_str = "idle";          break;
        case S::Writing:      state_str = "ready";         break;
        // Not terminal: ota_session_active_ deliberately stays set (only Idle
        // and VerifyFailed clear it above), because the device is mid-flash.
        case S::Verifying:    state_str = "verifying";     break;
        case S::ReadyToBoot:  state_str = "ready_to_boot"; {
            // The "fw" in this status reflects the firmware ABOUT to boot
            // (i.e., the freshly-flashed image). We can't read it from the
            // staged partition cheaply, so we report the version embedded
            // in the running image as a debug anchor; the iOS app compares
            // its expected version against the post-reboot identity.
            const esp_app_desc_t* d = esp_app_get_description();
            fw_str = (d && d->version[0]) ? d->version : nullptr;
        } break;
        case S::VerifyFailed: state_str = "verify_failed"; break;
    }
    self->sendOtaStatusJSON(state_str, ota_err_token(err), bytes_written, fw_str);
}

void TR_BLE_To_APP::handleOtaBegin(const uint8_t* data, size_t length)
{
    // Payload: [target:1][total_size:4 LE][sha256:32] = 37 bytes
    if (length < 37)
    {
        ESP_LOGW(BLE_TAG, "OTA_BEGIN payload too short (%u bytes)", (unsigned)length);
        sendOtaStatusJSON("verify_failed", "bad_payload", 0, nullptr);
        return;
    }

    uint8_t target = data[0];
    uint32_t total_size = (uint32_t)data[1] | ((uint32_t)data[2] << 8) |
                          ((uint32_t)data[3] << 16) | ((uint32_t)data[4] << 24);

    if (target == 1)
    {
        // FC relay (#8 Phase 4). Hand off to the OC-registered delegate, which
        // stages OTA_BEGIN to the FC over I2C. Devices without a delegate (BS)
        // can't relay → bad_target.
        const char* veto = ota_relay_begin_cb_ ? otaVeto() : nullptr;
        if (veto)
        {
            // #2157: before any relay state is up, as for this device's own image.
            ESP_LOGW(BLE_TAG, "OTA_BEGIN target=1 refused by the host: %s", veto);
            sendOtaStatusJSON("verify_failed", veto, 0, nullptr);
        }
        else if (ota_relay_begin_cb_)
        {
            ESP_LOGI(BLE_TAG, "OTA_BEGIN target=1 (FC relay): size=%u bytes", (unsigned)total_size);
            ota_relay_active_   = true;
            ota_session_active_ = true;  // gate the OC's periodic I2C poll, as for a local OTA
            ota_relay_begin_cb_(ota_relay_ctx_, total_size, data + 5);
        }
        else
        {
            ESP_LOGW(BLE_TAG, "OTA_BEGIN target=1 but no relay delegate on this device");
            sendOtaStatusJSON("verify_failed", "bad_target", 0, nullptr);
        }
        return;
    }
    if (target != 0)
    {
        ESP_LOGW(BLE_TAG, "OTA_BEGIN target=%u not supported on this device", target);
        sendOtaStatusJSON("verify_failed", "bad_target", 0, nullptr);
        return;
    }

    // #1106: the host's veto on flashing this device's own image. Refuse
    // BEFORE anything changes — no session flag, no erase, no receiver state —
    // so a refused begin leaves whatever was there exactly as it was, and any
    // chunks or OTA_FINISH the app still sends fall into the receiver's normal
    // session_not_active path. verify_failed is the state both apps already
    // treat as terminal at begin (bad_target/bad_payload use it too).
    if (const char* veto = otaVeto())
    {
        ESP_LOGW(BLE_TAG, "OTA_BEGIN refused by the host: %s", veto);
        sendOtaStatusJSON("verify_failed", veto, 0, nullptr);
        return;
    }

    ESP_LOGI(BLE_TAG, "OTA_BEGIN: size=%u bytes", (unsigned)total_size);
    ota_last_writing_notify_ms_ = 0;
    ota_pending_restart_at_ms_ = 0;

    // Raise the OTA-active flag BEFORE begin() and keep it up for the whole
    // session: the target slot is erased one 4 KB sector at a time as the
    // chunks arrive (TR_OTA_Backend_esp::Erase::SectorAsWritten), and the main
    // loop's gauge I2C poll collides with those erases, logging spurious
    // i2c_master_transmit_receive failures (#17). main.cpp gates its gauge poll
    // on isOtaActive(). The status callback clears it if begin() fails.
    //
    // begin() itself erases nothing, so "ready" goes out at once. It used to
    // erase the whole image range here, on this (the NimBLE host) task:
    // 2026-12-11, V9 out computer, 985,216 B image, ~3.5 s of erase with the
    // main loop stalled throughout, and the phone's link dropped with reason
    // 520 (supervision timeout; the OC's fast link set asks for 2 s) in the
    // millisecond the erase ended. The app saw "did not accept OTA_BEGIN
    // within 5s". docs/plans/08-ota-firmware-update.md §2.7 has what was
    // measured and what is assumed.
    ota_session_active_ = true;
    (void)ota_receiver_.begin(total_size, data + 5);  // status pushed via callback
}

void TR_BLE_To_APP::handleOtaFinish()
{
    if (ota_relay_active_)
    {
        ESP_LOGI(BLE_TAG, "OTA_FINISH (FC relay)");
        if (ota_relay_finish_cb_) ota_relay_finish_cb_(ota_relay_ctx_);
        return;  // session ends when the OC relays the FC's terminal status
    }
    // #1106: a session begun on the pad is legal, and the rocket can launch
    // during the transfer. finish() would set the boot partition and arm the
    // reboot that closes the flight log (and on V7/V8 drops the FC rail), so
    // ask again here. abort() discards the staged image — esp_ota_abort():
    // no boot-partition change, no erase — and returns the receiver to Idle,
    // whose status callback also clears ota_session_active_ so the host's
    // I2C gauge poll resumes. Order matters for the apps: the abort's "idle"
    // status goes out first so the terminal verify_failed is what they read.
    if (const char* veto = otaVeto())
    {
        const size_t staged = ota_receiver_.bytesWritten();
        ESP_LOGW(BLE_TAG, "OTA_FINISH refused by the host: %s — "
                          "staged image (%u bytes) discarded", veto, (unsigned)staged);
        (void)ota_receiver_.abort();   // -> Idle -> callback clears ota_session_active_
        sendOtaStatusJSON("verify_failed", veto, staged, nullptr);
        return;
    }
    ESP_LOGI(BLE_TAG, "OTA_FINISH (bytes_written=%u)", (unsigned)ota_receiver_.bytesWritten());
    TR_OTA_Receiver::Error e = ota_receiver_.finish();
    // What was compared, on every finish. A refusal used to say sha_mismatch
    // and nothing else, so wrong bytes in flash, a wrong hash over right bytes
    // and a read-back that never ran all looked the same (bench 2026-12-31).
    {
        char line[160];
        ota_receiver_.describeVerify(line, sizeof(line));
        if (e == TR_OTA_Receiver::Error::ShaMismatch || ota_receiver_.streamHashDisagreed())
            ESP_LOGW(BLE_TAG, "OTA check: %s", line);
        else
            ESP_LOGI(BLE_TAG, "OTA check: %s", line);
    }
    if (ota_receiver_.streamHashDisagreed())
        ESP_LOGW(BLE_TAG, "OTA: the hash kept while receiving disagreed; the image read back from "
                          "flash matches, so it is accepted");
    if (e == TR_OTA_Receiver::Error::Ok)
    {
        // Defer the actual reboot by 500ms so the ready_to_boot status
        // notification can drain through the BLE stack before the radio
        // dies. loop() polls ota_pending_restart_at_ms_.
        // Leave ota_session_active_ true — the device reboots momentarily.
        ota_pending_restart_at_ms_ = (uint32_t)millis() + 500;
        ESP_LOGW(BLE_TAG, "OTA: ready to boot, restart scheduled in 500ms");
    }
    // On failure the receiver transitions to VerifyFailed, whose status
    // callback clears ota_session_active_ (#17).
}

void TR_BLE_To_APP::handleOtaAbort()
{
    ESP_LOGW(BLE_TAG, "OTA_ABORT");
    if (ota_relay_active_)
    {
        if (ota_relay_abort_cb_) ota_relay_abort_cb_(ota_relay_ctx_);
        ota_relay_active_   = false;
        ota_session_active_ = false;
        sendOtaStatusJSON("aborted", nullptr, 0, nullptr);
        return;
    }
    ota_pending_restart_at_ms_ = 0;
    (void)ota_receiver_.abort();   // -> Idle -> callback clears ota_session_active_
}

// #1106: see the header. Unset = permitted, so devices that never register
// (bench projects) keep flashing exactly as before.
const char* TR_BLE_To_APP::otaVeto() const
{
    return ota_veto_cb_ ? ota_veto_cb_(ota_veto_ctx_) : nullptr;
}

void TR_BLE_To_APP::setOtaVetoCallback(const char* (*cb)(void* ctx), void* ctx)
{
    ota_veto_cb_  = cb;
    ota_veto_ctx_ = ctx;
}

void TR_BLE_To_APP::setOtaRelayDelegate(void (*begin_cb)(void*, uint32_t, const uint8_t*),
                                        void (*finish_cb)(void*),
                                        void (*abort_cb)(void*),
                                        void (*data_cb)(void*, uint32_t, const uint8_t*, size_t),
                                        void* ctx)
{
    ota_relay_begin_cb_  = begin_cb;
    ota_relay_finish_cb_ = finish_cb;
    ota_relay_abort_cb_  = abort_cb;
    ota_relay_data_cb_   = data_cb;
    ota_relay_ctx_       = ctx;
}

void TR_BLE_To_APP::relayFcOtaStatus(const char* state, const char* err,
                                     uint32_t bytes_written, bool terminal)
{
    if (!ota_relay_active_) return;  // ignore stray FC status outside a relay session
    sendOtaStatusJSON(state, err, bytes_written, nullptr);
    if (terminal)
    {
        ota_relay_active_   = false;
        ota_session_active_ = false;
    }
}

void TR_BLE_To_APP::onFileTransferWrite(const uint8_t* data, size_t length)
{
    // Frame: [offset:4 LE][length:2 LE][flags:1][payload:N]
    if (length < 7)
    {
        ESP_LOGW(BLE_TAG, "OTA chunk too short (%u bytes)", (unsigned)length);
        return;
    }
    uint32_t offset = (uint32_t)data[0] | ((uint32_t)data[1] << 8) |
                       ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24);
    uint16_t chunk_len = (uint16_t)data[4] | ((uint16_t)data[5] << 8);
    // data[6] = flags; bit 0 = EOF. We don't act on EOF here — OTA_FINISH
    // is the explicit close. Keeping the flag for symmetry with the
    // download-direction wire format.
    if ((size_t)7 + chunk_len > length)
    {
        ESP_LOGW(BLE_TAG, "OTA chunk truncated: declared %u, frame %u",
                 (unsigned)chunk_len, (unsigned)length);
        return;
    }

    // During a target==1 (FC relay) session the image doesn't belong to this
    // device's OTA partition — hand each chunk to the relay delegate, which
    // pumps it to the FC over the flipped I2S link (Phase 4 Layer 3). The local
    // OTA receiver stays idle. (Before Layer 3 existed, chunks were dropped.)
    if (ota_relay_active_)
    {
        if (ota_relay_data_cb_)
            ota_relay_data_cb_(ota_relay_ctx_, offset, data + 7, chunk_len);
        return;
    }

    TR_OTA_Receiver::Error e = ota_receiver_.writeChunk(offset, data + 7, chunk_len);
    if (e != TR_OTA_Receiver::Error::Ok)
    {
        // writeChunk pushes its own status via the receiver callback on
        // failure (state -> VerifyFailed). Nothing more to do here.
        return;
    }

    // Rate-limit "writing" notifications to ~2 Hz so we don't drown the BLE
    // notify queue mid-flash. The iOS app uses this only for the progress bar.
    uint32_t now = (uint32_t)millis();
    if ((now - ota_last_writing_notify_ms_) >= 500)
    {
        ota_last_writing_notify_ms_ = now;
        sendOtaStatusJSON("writing", nullptr, ota_receiver_.bytesWritten(), nullptr);
    }
}
