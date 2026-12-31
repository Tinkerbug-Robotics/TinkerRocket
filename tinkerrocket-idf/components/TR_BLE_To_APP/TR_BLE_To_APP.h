#ifndef TR_BLE_TO_APP_H
#define TR_BLE_TO_APP_H

/*
 * TR_BLE_To_APP — BLE GATT server for TinkerRocket telemetry / commands.
 *
 * Back-end: ESP-IDF NimBLE host stack (host/ble_hs.h).
 * Public API is unchanged from the Arduino-BLE version so that OC and
 * base-station main.cpp files compile without modification.
 */

#include <string>
#include "compat.h"             // millis(), delay(), etc.
using String = std::string;     // API-compatible subset used by callers

#include <cstdint>
#include <cstddef>
#include <cmath>                 // #850: NAN defaults on the rail-current fields

#include "BleCommandRing.h"      // #517: depth for the command intake
#include "BleAdvStatus.h"        // the once-a-minute status line
#include "OwnerGate.h"           // #2157: which phone may command this board
#include "OwnerTakeBack.h"       // #2157: and what happens when its code is lost
#include "TR_OTA_Receiver.h"
#include "TR_OTA_Backend_esp.h"

class TR_BLE_To_APP
{
public:
    // Telemetry data structure matching web GUI
    // #1166: the out computer's verdict on the hold-up supercap, carried as
    // the telemetry key "hu".  The apps render NOT_CHARGING as one quiet
    // advisory line under the state banner — never a recolour, never an arm
    // block (the hardware fix in #999 makes a non-charging cap unlikely; this
    // is the diagnostic that says so if it happens anyway).
    enum HoldupState : uint8_t
    {
        HOLDUP_NONE         = 0,  // no sense line, or not read yet — key absent
        HOLDUP_CHARGING     = 1,  // under the charged bar, inside the grace window
        HOLDUP_CHARGED      = 2,  // at or above the charged bar
        HOLDUP_NOT_CHARGING = 3,  // under the bar for the whole grace window — advisory
        HOLDUP_NO_READING   = 4,  // the sense exists but the ADC did not answer — advisory
        HOLDUP_NOT_FITTED   = 5,  // the sense line moves faster than a capacitor can — advisory
    };

    struct TelemetryData
    {
        float soc;              // Battery state of charge %
        // "btp": 0 = soc is a percentage; 1 = a LiFePO4 pack, 2 = the same on a
        // board that does not start on one, and no "soc" goes out
        // (BatteryType.h, battery::codeOf()).
        uint8_t battery_code = 0;
        // "slp": the run before this one ended with the board switching itself
        // off to save a nearly empty LiPo (the out computer's
        // pack_sleep_policy.h). Sent only while true.
        bool battery_slept = false;
        float current;          // Battery current mA
        // #850: camera / servo high-side-switch load currents, AMPS (not mA —
        // these are load rails, not the battery shunt). NaN when the board has
        // no TPS22811 monitor fitted (V7/V8, mini) or the ADC read failed;
        // addFloat drops NaN, so the JSON key is simply absent and the apps
        // must render that as "no reading", never as 0.0 A.
        //
        // DEFAULTED TO NaN, deliberately. Every construction site uses
        // `TelemetryData t = {}`, which zero-initialises — so without these
        // initialisers the mini, the base station's relayed-rocket frames and
        // the OC's second builder would all have emitted "ccur":0.00 and
        // claimed a measured zero on hardware that has no monitor at all.
        float cam_current   = NAN;  // Camera rail current A  (NaN = not measured)
        float servo_current = NAN;  // Servo rail current A   (NaN = not measured)
        // #1166: the hold-up supercap (the Tinker-Beetle: V_SCAP_ADC lands
        // on the out computer).  Cap voltage in volts, NaN where the board has
        // no sense line (V7/V8/V9) so the key is simply absent; and the OC's
        // verdict on it — one of the HoldupState values below, 0 = not
        // reported.  A hold-up that silently is not there looks exactly like
        // one that is, which is why the verdict travels at all.
        float   scap_voltage = NAN;
        uint8_t holdup_state = 0;
        // Whether the gnss-sdr-dev board's own IMU aids its tracking loops, as
        // the flight computer reports it (FC_STATUS_MSG, FCS_GNSS_IMU_*): a
        // SensorHealthState, 0 = no board on J1 or no recent report (not
        // emitted), 1 fully aiding, 2 not yet or not fully aiding (the
        // vertical only), 3 will not aid (off, watched only, refused or
        // dropped). Advisory.
        uint8_t gnss_imu = 0;
        // And why it is 2 or 3 (FC_STATUS_MSG v4's gnss_imu_why, an
        // FCS_GNSS_IMU_WHY_* code): the apps' line under the dots ("gw"). 0 =
        // none or not known (not emitted: the apps show the colour's own line).
        uint8_t gnss_imu_why = 0;
        // #1755: on AUTO mounting, whether a still pad window confirmed the
        // frame lately, as the flight computer reports it (FC_STATUS_MSG,
        // FCS_MOUNT_*): a SensorHealthState, 0 = a manual code, off the pad
        // or no recent report (not emitted), 1 confirmed in the last 30 s,
        // 2 not (the apps hold "Ready to fly" to amber).
        uint8_t mount = 0;
        // Why the navigation filter started without GNSS (FC_STATUS_MSG v7's
        // no_gnss_why, an FCS_NO_GNSS_WHY_* code): 0 it did not, or not known;
        // 1 the receiver does not answer, 2 it answers and gave no usable fix,
        // 3 left out this boot. "fs" bits 11-12: the reason for bits 22-23 of
        // sensor_health, which say only that it did.
        uint8_t no_gnss_why = 0;
        // #2157: the flight computer was switched on by the board itself, from
        // a flight that never ended cleanly (the flight token), not by the
        // user; and a flight taken up again after a restart is in progress, the
        // one cmd 69 can end. "fs" bits 13 and 14.
        bool    self_powered = false;
        bool    restored_flight = false;
        // LoRa region (LoraRegion.h code) the rocket transmits under: the
        // rocket's own on a direct link, the v7 SLOW frame's on a relayed one.
        // 0 = none, or a rocket from before v7 (not emitted).
        uint8_t lora_region = 0;
        // #2210: the flight ID ("fid"), the number that joins a rocket's log to
        // a base station's, as the rocket's last v8 SLOW frame said. For the
        // base station, and not on every frame it relays (bsRelayFlightId).
        // 0 = not emitted: none to report (no flight log prepared since the
        // rocket started, a rocket from before it) or not this frame's turn.
        // A rocket never sets it: on a direct link the file list has each
        // flight's ("fid" there too), and its frames have no room to spare.
        uint16_t flight_id = 0;
        // #2157: which charges a relayed rocket fired, as its last v8 SLOW
        // frame said, for the base station ("pr"): bits 0-3 CH1 to CH4 fired,
        // bit 4 the flight computer's word was current, bit 5 a pyro fault
        // trip since the out computer started (LORA_PYRO_*), bit 8 the frame
        // that said so was a LANDED one (lora_pyro::kAppLanded). Left out when
        // the rocket reports none (older firmware, nothing heard since the
        // launch or a restart), and sent when it is 0: a phone must never read
        // "not fired" out of a missing key. A direct link has "ps" and "pft".
        bool     pyro_reported = false;
        uint16_t pyro_report   = 0;
        // #2157 (C4): where the rocket last had a usable fix, on a relayed
        // frame whose own packet has none ("fla", "flo", and its age in
        // seconds "fag"). Not "lat"/"lon": an app would take those for where
        // the rocket is now.
        bool     last_fix_reported = false;
        double   last_fix_lat      = 0.0;
        double   last_fix_lon      = 0.0;
        uint32_t last_fix_age_s    = 0;
        // #1553: the pyro fault-current trip. Trips this boot ("pft"; 0 = none,
        // not emitted), the last trip's peak pack current in amps ("pfa"; NaN
        // = no trip; 40.9 = the INA230 clipped), and the most channels the
        // live pyro config can fire at once, emitted ("pfo") only when it is
        // more than the 30 A trip covers. Since 2026-12-02 the FC fires
        // deployment channels one at a time and an air start's together with
        // the sustained tiers down, so the OC leaves "pfo" at 0 and never
        // emits it; older firmware still can. All absent on boards without a consent
        // stage (V7/V8/V9), which have no trip.
        uint16_t pyro_fault_trips  = 0;
        float    pyro_fault_peak_a = NAN;
        uint8_t  pyro_overlap      = 0;
        // #412: the LoRa daughterboard's own firmware version and the OC's
        // verdict on it. Both were console-only, so from the phone a
        // radio-dead rocket was indistinguishable from a quiet one.
        // 0 = no daughterboard on this board (nothing emitted, so V7/V8/V9
        // and the mini pay nothing), 1 = up, 2 = absent, 3 = protocol
        // mismatch. Empty fw string = it never identified itself.
        char    modem_fw[33] = {0};
        uint8_t modem_state = 0;
        float voltage;          // Battery voltage V
        double latitude;        // GPS latitude degrees
        double longitude;       // GPS longitude degrees
        float gdop;             // GPS dilution of precision
        int num_sats;           // Number of GPS satellites
        // #552: GNSS horizontal accuracy, metres. The app derives a velocity
        // by differencing the lat/lon it receives, and that derivative is only
        // as good as the fixes: on the 2026-08-29 Rolly Polly V flight, with
        // h_acc reaching 29 m, the derived velocity over-read the truth by 4x
        // (150 m/s against 37). num_sats does NOT separate that case — the
        // healthy Rolly Polly 54 mm flight also drops to 5 satellites — so
        // this is the field that says when to widen the landing radius.
        // 255 = not reported (the LC86G's $PQTMEPE has no equivalent).
        uint8_t gnss_h_acc_m = 255;
        // What the receiver tracks while it has no fix ("gt"): the satellites
        // with a signal in the low byte, the strongest signal's C/N0 (dB-Hz)
        // in the high byte (RocketComputerTypes.h gnssTrackWord, from the
        // flight computer's FC_STATUS_MSG v5). num_sats is the satellites in
        // the fix, 0 until the first one; this tells a receiver that hears
        // from one that hears nothing. 0xFFFF (GNSS_TRACK_UNKNOWN) = not
        // sent: the receiver has a fix, its driver gives no count, an older
        // flight computer image, or a base station's relay (LoRa has no room).
        uint16_t gnss_track = 0xFFFF;
        const char* state;      // Rocket state string ("READY", "PRELAUNCH", etc.)
        bool camera_recording;  // Camera recording active
        bool logging_active;    // Data logging active
        const char* active_file;// Active log filename
        float rx_kbs;           // I2C RX rate kB/s
        float wr_kbs;           // Flash write rate kB/s
        uint32_t frames_rx;     // Frames received from FlightComputer
        uint32_t frames_drop;   // Frames dropped
        float max_alt_m;        // Maximum altitude meters
        float max_speed_mps;    // Maximum speed m/s
        float pressure_alt;     // Barometric pressure altitude meters
        float altitude_rate;    // Vertical rate m/s
        float gnss_alt;         // GNSS altitude meters (from ECEF conversion)

        // #191: EKF launch-relative ENU velocity (m/s) — the app's ascent
        // landing prediction integrates [vE,vN,vU].  NAN = no FC data.
        float vel_e;
        float vel_n;
        float vel_u;

        // IMU data (ISM6HG256) - SI converted
        float low_g_x, low_g_y, low_g_z;     // Low-G accelerometer m/s²
        float high_g_x, high_g_y, high_g_z;  // High-G accelerometer m/s²
        float gyro_x, gyro_y, gyro_z;        // Gyroscope deg/s

        // Attitude (from FlightComputer onboard estimation)
        float roll;             // Roll angle degrees
        float pitch;            // Pitch angle degrees
        float yaw;              // Yaw angle degrees
        float roll_cmd;         // Roll command degrees (PID output)
        float q0, q1, q2, q3;  // Quaternion (scalar-first, body-to-NED)

        // LoRa signal quality (base station only, NaN for direct connection)
        float rssi;             // LoRa RSSI dBm
        float snr;              // LoRa SNR dB

        // #150: hop-state surface (base station only; zero-defaults keep
        // FC/OC direct connections silent).  hop_channel_idx is only
        // meaningful while hop_active; netid_drops counts RX packets the
        // network-id filter dropped (nid-drift diagnostic — the #133-era
        // drift bug was invisible because these drops were silent).
        bool     hop_active = false;
        uint8_t  hop_channel_idx = 0;
        uint32_t netid_drops = 0;
        // The network ID of the last frame the filter dropped, so the apps
        // can name it ("nidh", sent beside "nidd" only). Meaningless while
        // netid_drops is 0.
        uint8_t  netid_heard = 0;
        // Seconds left in the base station's noise scan (the boot scan or a
        // requested one), rounded up; 0 (the default) emits nothing. The apps
        // say the base station is scanning and carries on after the scan
        // ("bscn"). Base station only.
        uint16_t bs_scan_s = 0;
        // #570: CRC-valid packets dropped for a wrong length (mixed-flash
        // SIZE_OF_LORA_DATA trap). BS-only, recency-windowed like netid_drops;
        // 0 (the default) emits nothing on the wire.
        uint32_t size_drops = 0;

        // Base station (only meaningful when connected via base station)
        float bs_soc;           // Base station battery SOC %
        float bs_voltage;       // Base station battery voltage V
        float bs_current;       // Base station battery current mA (NaN if no sensor)
        // #714: the external 2S flight pack on the base station's charger
        // jack, read through its own dividers. NaN — omitted from the JSON —
        // when no pack is connected, on a rocket, and on any board without
        // the dividers; the cells are NaN when the mid tap is not a cell.
        float bs_pack_voltage = NAN;   // whole pack V
        float bs_pack_cell1   = NAN;   // cell 1 (the mid tap) V
        float bs_pack_cell2   = NAN;   // cell 2 (pack minus mid) V
        bool  bs_logging_active;// Base station CSV logging active
        // Seconds until the silence-timeout closes the current BS log,
        // when bs_logging_active is true.  Counts down from
        // LOG_SILENCE_TIMEOUT_MS/1000 (300 s today) on every RX and decreases
        // as the BS goes longer without a packet.  Omitted from the BLE
        // payload when bs_logging_active is false (0xFFFF sentinel).
        uint16_t bs_log_silence_remaining_s;

        // Flight event flags (from FlightComputer state machine)
        bool launch_flag;       // Launch detected
        bool vel_u_apogee_flag; // Velocity apogee (vertical vel crossed zero)
        bool alt_apogee_flag;   // Altitude apogee (alt started decreasing)
        bool alt_landed_flag;   // Landing detected
        bool sim_active;        // #393: simulated flight in progress (NSF_SIM_ACTIVE)
        bool burnout_flag;      // #191: motor burnout detected (NSF_BURNOUT)

        // #390: rocket's board→rocket mounting orientation, relayed over
        // LoRa flags2 so the BS view can display it.  mode 0 = not reported
        // (pre-#390 rocket firmware, or the FC hasn't published yet).
        uint8_t imu_orient_code;  // 0-23; 31 = auto-exact (no discrete code)
        uint8_t imu_orient_mode;  // 0 none / 1 default / 2 manual / 3 auto

        // Power rail state
        bool pwr_pin_on;        // true = FlightComputer + sensors powered on

        // Pyro channel status — new PCB shares one ARM FET across 4
        // channels, so "armed" is a single global bit mirroring the live
        // ARM-pin state (HIGH only during a cont test or fire pulse).
        bool pyro_armed;
        bool pyro_cont[4];      // true = continuity OK (load present, closed)
        bool pyro_fired[4];

        // Per-sensor health scorecard (#303): 2 bits/sensor, NA/OK/DEGRADED/BAD.
        // Layout in RocketComputerTypes.h (SH_*_SHIFT). 0 = nothing reported.
        uint32_t sensor_health;

        // Source rocket identity (base station only — for multi-rocket demux)
        uint8_t source_rocket_id;       // 0 = not set (direct connection)
        const char* source_unit_name;   // nullptr = not set
        // Base station only: more than one rocket transmits as this rid (names
        // alternating, or two seq streams interleaved) — "dup":1 right after
        // "rid", omitted when false. Zero-initialised (`= {}`) everywhere else.
        bool source_dup_rid;
        // Base station only: which BOARD this rid is, from its name beacon's
        // unit ID (bs_board_id.h). Tier 1 "rui", right after "rid"/"dup", so
        // it is on every relayed frame where the name ("run", the tail of
        // Tier 3) is not. The eight hex digits the board reports as "uid";
        // "" = not known now (no beacon yet on this contact, or the frame
        // counter restarted since); nullptr = the key is left out (a rocket
        // whose beacons carry no ID, and every direct connection).
        const char* source_unit_id = nullptr;

        // Telemetry freshness status (#95).  LIVE = packet just decoded
        // (default).  STALE = BS re-pushing cached data older than
        // BLE_TELEMETRY_STALE_MS; iOS dims + shows "stale (Ns ago)".
        // SYNCING = no rocket has ever been caught; iOS hides rocket
        // fields and shows "Searching for rocket…".
        //
        // A DIRECT rocket connection ages its own FC data the same way (#831):
        // every rocket-derived field in the frame is republished from the last
        // NonSensorData snapshot, so an FC that dies while the OC stays up
        // would otherwise hold a green continuity reading over indefinitely.
        // SYNCING until the first FC frame, STALE past
        // config::FC_FRAME_STALE_MS without one.
        enum class DataStatus : uint8_t { LIVE = 0, STALE = 1, SYNCING = 2 };
        DataStatus data_status;
        uint32_t   data_age_ms;         // only meaningful when STALE

        // FC boot progress, live ONLY while the flight computer is still in
        // setup_fc() and has never sent a NonSensorData frame.  The FC's setup
        // takes ~10 s, during which rocket_state does not exist and the app
        // would otherwise show a bare "INITIALIZATION" (in fact the zero value
        // of a never-written field) for the whole window — indistinguishable
        // from "flight computer powered off".  boot_step is FcBootStep,
        // boot_degraded is the FCB_DEG_* bitmask of steps that finished
        // degraded but did not stop the boot.  Set boot_valid false once real
        // state frames arrive; the app then ignores these entirely.
        bool     boot_valid;
        uint8_t  boot_step;
        uint8_t  boot_degraded;
        uint16_t boot_elapsed_ms;
    };

    // Constructor
    // device_name: BLE device name (e.g., "TR-R-A1B2")
    explicit TR_BLE_To_APP(const char* device_name);

    // Change the advertised BLE device name at runtime.
    // Safe to call before or after begin().  If called after begin(),
    // stops and restarts advertising so scanners see the new name.
    void setName(const char* name);

    // Initialize BLE server and services
    // Returns true on success
    bool begin();

    // Call frequently from main loop (handles BLE events)
    void loop();


    // #834 item 2: true when the NEXT loop() call will esp_restart() to load a
    // new OTA partition. The restart fires from inside loop(), on the caller's
    // task, with no chance to intervene afterwards — this lets the caller
    // quiesce storage first. ELAPSED, not merely scheduled, so the log ring
    // keeps draining for the whole pre-reboot window.
    bool otaRestartDue() const;
    // Is a phone connected that may see and command this board? On a board with
    // an owner that is only so after the phone's proof (OwnerGate.h): one
    // without the owner's code counts as nobody.
    bool isConnected() const;
    // The same, for this component's static sender.
    static bool phoneMayHear() { return s_instance_ != nullptr && s_instance_->phone_open_; }

    // The owner's four bytes behind every command by radio (#2157,
    // LoraUplinkMark.h): a base station puts them there, a rocket wants to see
    // them. 0 = none. Any task.
    uint32_t radioMark() const { return radio_mark_; }

    // Whether a phone may give this board the mark of another owner's network
    // (command 92). A rocket yes: it obeys the base station whose network it is
    // on. A base station no, the default: it always sends its own owner's. Call
    // it before begin().
    void setTakesRadioMark(bool takes) { takes_radio_mark_ = takes; }

    // The owner code is lost (OwnerTakeBack.h): the battery was reconnected with
    // the flight computer off, so for two minutes any phone may name a new
    // owner. Close it when the flight computer is turned on. Loop task, or
    // before begin().
    void openTakeBack() { take_back_.open((uint32_t)millis()); }
    void closeTakeBack() { take_back_.close(); }

    // Whether this component should request connection parameters itself on
    // connect (#503). Default true, which is what the base station wants — it has
    // no policy of its own.
    //
    // The out computer DOES have one (slow 200 ms while idle, fast 30 ms once the
    // rail is on for file transfer), and the two collide: the bench logged
    // "GAP update_params: update already in progress ... rc=2" as our deferred
    // request landed on top of the OC's. The OC happened to win that race, but had
    // it lost, the idle link would have sat at 30 ms and thrown away most of #519's
    // power saving. So the OC turns this off and owns the policy end to end.
    void setAutoConnParams(bool enabled) { auto_conn_params_ = enabled; }

    // Log a BLE status line from loop() every period_ms: connected, advertising
    // (fast or slow phase), or NOT ADVERTISING and why (BleAdvStatus.h). 0, the
    // default, is off. The first line comes one period after this call.
    void setStatusLogPeriod(uint32_t period_ms)
    {
        status_log_period_ms_ = period_ms;
        status_last_log_ms_   = (uint32_t)millis();
    }

    // NimBLE's handle for the current connection; 0xFFFF when not connected.
    // #519: the out computer was calling ble_gap_update_params(0, ...) with a
    // HARDCODED zero because this was never exposed. NimBLE handed out handle 1,
    // so every one of its connection-parameter requests failed with "connection
    // not found; conn_handle=0x0000" — including the slow/low-power params that
    // exist precisely to cut idle power. Callers must pass this, not a literal.
    uint16_t connHandle() const { return device_connected_ ? conn_handle_ : 0xFFFF; }

    // Send telemetry update to connected device
    // Sends JSON via BLE notification
    void sendTelemetry(const TelemetryData& data);

    // Get last received command (0 = none, 1 = camera toggle, 2 = file list request,
    // 5 = sim config, 6 = sim start, 7 = sim stop, 8 = power toggle)
    // Clears the command after reading
    uint8_t getCommand();

    // Get file list page number (0-based)
    // Clears the page number after reading
    uint8_t getFileListPage();
    /// #1144: per_page the app requested with cmd 2, or 0 if it sent none
    /// (every app predating #1144). Clears after reading, like the page.
    uint8_t getFileListPerPage();

    /// Max payload bytes for one GATT notification = effectiveMtu() - ATT(3),
    /// with a defensive 20-byte floor. Public since #1144: the file-list page
    /// size is clamped to what a notification can actually carry, and that
    /// clamp runs in the caller that builds the page.
    size_t maxNotifyBytes() const;

    // Get raw command payload (for commands that carry data, e.g. sim config)
    // #384: return the loop-task snapshot taken atomically by getCommand(),
    // not the live latch — a second BLE write between getCommand() and this
    // call could otherwise swap (or tear) the payload under the command.
    const uint8_t* getCommandPayload() const { return consumed_.payload; }
    size_t getCommandPayloadLength() const { return consumed_.payload_len; }

    // How long ago the command getCommand() returned arrived over Bluetooth:
    // its wait in the ring, plus the time since it was taken out. A handler
    // that must act now or not at all (the pyro tests) refuses an old one.
    uint32_t getCommandAgeMs() const { return consumed_.ageMs(millis()); }

    // Get pending delete filename (empty if none)
    // Clears the filename after reading
    String getDeleteFilename();

    // Send file list as JSON array
    // files: JSON string like [{"name":"file1.bin","size":1234},...]
    void sendFileList(const String& files_json);

    // Send frequency-scan result as a compact binary blob on the file-ops
    // characteristic.  Format (little-endian):
    //   [0][0xAA marker] [1..4][start_mhz f32] [5..8][step_khz f32]
    //   [9][n u8] [10..10+n-1][rssi i8 dBm]
    // The 0xAA leading byte disambiguates this from the JSON responses
    // (file list, config) that also use this characteristic.
    void sendScanResults(float start_mhz, float step_khz,
                         const int8_t* rssi, uint8_t n);

    // Send a magnetometer calibration status frame as a compact binary
    // blob on the file-ops characteristic (issue #96).  Format:
    //   [0][0xCA marker] [1..22][MagCalStatusData LE bytes]
    // Distinct discriminator from sendScanResults' 0xAA so the iOS app
    // can route both off the same subscription.  The JSON responses (file
    // list, config) start with '[' or '{' which can never collide with
    // 0xAA / 0xCA, so all four payload kinds coexist on this channel.
    void sendMagCalStatus(const uint8_t* status_bytes, size_t len);

    // Send a sensor (gyro + high-g) calibration readback frame on the
    // file-ops characteristic (issue #132).  Format:
    //   [0][0xCB marker] [1..19][SensorCalStatusData LE bytes]
    // Sibling discriminator to mag cal's 0xCA.
    void sendSensorCalStatus(const uint8_t* status_bytes, size_t len);

    // Send the pad calibration's progress (#1600 phase 5) on the file-ops
    // characteristic.  Format:
    //   [0][0xD0 marker] [1..40][PadCalStatusData LE bytes]
    // The next discriminator after 0xCF; an app that does not know it drops it.
    void sendPadCalStatus(const uint8_t* status_bytes, size_t len);

    // Send how GNSS feeds the raw-GNSS filter (RawNavStatusData) on the
    // file-ops characteristic.  Format:
    //   [0][0xD5 marker, RAW_NAV_APP_MARKER] [1..20][RawNavStatusData LE bytes]
    // An app that does not know the marker drops it.
    void sendRawNavStatus(const uint8_t* status_bytes, size_t len);

    // Send the low-g accelerometer hand calibration's status (#1629) on the
    // file-ops characteristic.  Format:
    //   [0][0xD1 marker] [1..40][AccelCalStatusData LE bytes]
    //   [41..114][AccelCalHighGStatus LE bytes] from an FC that sends the high-g
    // The next discriminator after 0xD0.
    void sendAccelCalStatus(const uint8_t* status_bytes, size_t len);

    // Send the gnss-sdr-dev board's IMU mounting, as the FC relays the
    // board's report, on the file-ops characteristic.  Format:
    //   [0][0xD2 marker] [1..111][SdrAlignStatusData LE bytes]
    // The next discriminator after 0xD1.
    void sendSdrAlignStatus(const uint8_t* status_bytes, size_t len);

    // Send the flight computer's per-satellite record (GNSS_SAT_MSG) for the
    // app's GNSS page, on the file-ops characteristic.  Format:
    //   [0][marker] [1..][GNSSSatData header, then its entries with a
    //   signal, as many as one notification holds]
    // The marker is 0xD3, the next discriminator after 0xD2, or 0xD4 for a
    // raw receiver's L5-band record (GNSS_SAT_L5_MSG).  The out computer
    // trims the record to getMaxChunkDataSize() - 1 first (RocketComputerTypes.h
    // gnssSatForApp).  False when no app is connected or the notify failed.
    bool sendGnssSatReport(const uint8_t* record_bytes, size_t len, uint8_t marker = 0xD3);

    // Send a flash-space stats frame for the storage bar on the file-ops
    // characteristic.  Format: [0]=marker (0xCC rocket / 0xCD base station)
    // [1..]=packed struct LE bytes (RocketStorageStatsData / BaseStationStorageStatsData).
    void sendStorageStats(uint8_t marker, const uint8_t* bytes, size_t len);

    // Tell the app a pyro test command was refused (not queued) on the
    // file-ops characteristic.  Format:
    //   [0][0xCE marker] [1][refused BLE cmd: 35 cont / 36 fire]
    //   [2][channel 1..4]
    //   [3][reason: 1 = FC power rail off, 2 = rocket INFLIGHT,
    //       3 = pack overvoltage (fire only),
    //       4 = the command waited too long to still be run
    //           (PyroTestAgePolicy.h; from the base station too)]
    // Binary (not a telemetry-char JSON) on purpose: an unknown "type" on
    // the telemetry characteristic falls through to the app's telemetry
    // decoder and lands as a phantom all-defaults frame on pre-refusal
    // apps, while an unknown file-ops discriminator is dropped safely.
    void sendPyroTestRefusal(uint8_t refused_cmd, uint8_t channel, uint8_t reason);
    // Tell the app that a simulation, a ground test or a servo test it asked
    // for was not started, on the file-ops characteristic.  Format:
    //   [0][0xD6 marker] [1][the start: 6 simulation / 15 ground test /
    //   24 servo test / 60 frequency scan, from the base station]
    //   [2][reason: the list of 0xCE; 4, waited too long
    //   (start_command_age_policy.h), and for a scan 2, a rocket INFLIGHT]
    // Not a 0xCE: the apps before this one take that, with a command they do
    // not know, for a refused test fire.  True when it is out, or when no app
    // is connected to hear it.
    bool sendStartRefusal(uint8_t refused_start, uint8_t reason);
    // #1176 step 6: outcome of an "end the restored flight" request (cmd 69).
    // result: 0 relayed to the FC, 1 no fresh FC telemetry, 2 not a restored
    // flight, 3 the FC ended it, 4 the FC refused or never received it.
    // 0 and 3 are both reported: 0 means "asked", 3 means "done", and on a
    // channel with no acknowledgement those are genuinely different claims.
    void sendRecoveryEndResult(uint8_t result);

    // Get pending download filename (empty if none)
    // Clears the filename after reading
    String getDownloadFilename();

    // Send config JSON to connected device (config readback on connect)
    void sendConfigJSON(const String& json);

    // Send file data chunk
    // offset: byte offset in file
    // data: chunk data
    // len: chunk length
    // eof: true if this is the last chunk
    // Send one file-transfer chunk. Returns false if the chunk could NOT be
    // notified even after the full reliable backpressure budget (#524) — the
    // caller must then abort the transfer rather than carry on and hand the app a
    // file with a hole in it. Unlike telemetry, a dropped chunk is lost data.
    // GATT file-transfer chunk header flag bits (byte 6 of the 7-byte header).
    static constexpr uint8_t kChunkFlagEof   = 0x01;  // last chunk of the transfer
    static constexpr uint8_t kChunkFlagAbort = 0x02;  // #526: transfer FAILED, discard it

    // `abort=true` sets kChunkFlagAbort alongside EOF: the transfer ended because
    // the firmware could not finish it (INFLIGHT refusal, flash read error, send
    // failure), NOT because the file was fully sent. The app must FAIL the download
    // instead of saving the bytes it has. Old apps ignore bit1 and behave as today.
    // Defaulted so the base-station call sites are unchanged and byte-identical.
    // [[nodiscard]] (#827): the base station shipped for months silently
    // dropping this return and handing the app spliced CSVs.  Two other
    // downloaders honoured the contract by convention alone; now the compiler
    // enforces it.  Terminal sends (an EOF or EOF|ABORT that ends the
    // transfer) have nothing left to do on failure and cast to (void).
    [[nodiscard]] bool sendFileChunk(uint32_t offset, const uint8_t* data,
                                     size_t len, bool eof, bool abort = false);

    // #2157 E5: a reason to stop WAITING in sendFileChunk. Its budget is up to
    // 10 s on a slow link, and the out computer has to give a download up the
    // moment the rocket launches. Asked before each wait (5 ms apart), on the
    // caller's task; true ends the send, which returns false with the chunk
    // unsent. A chunk the stack takes at once is never held back by it.
    // nullptr (the default, and the base station) waits the budget out.
    using SendStopFn = bool (*)();
    void setFileSendStop(SendStopFn stop) { file_send_stop_ = stop; }

    // #2157 E5: tell the app that a transfer was given up (EOF|ABORT), in one
    // attempt that never waits. False when the stack had no room for it.
    [[nodiscard]] bool trySendFileAbort(uint32_t offset);

    // Get the negotiated MTU (after connection established)
    // Returns 0 if not yet negotiated
    uint16_t getNegotiatedMTU() const { return negotiated_mtu_; }

    // True once the central is ready to receive a notify-based push: it has
    // negotiated a larger MTU AND enabled notifications (CCCD) on the
    // telemetry/config characteristic.  loop_oc gates the connect-time config
    // auto-push on this so the notifies aren't dropped (#224 — the faster idle
    // loop from #221 made the old fixed delay(500) race the MTU + subscribe).
    bool isReadyForNotify() const {
        // #283: gate on the LIVE ATT MTU (effectiveMtu), not the cached
        // negotiated_mtu_.  Some iOS reconnect paths reuse the prior MTU
        // without re-firing BLE_GAP_EVENT_MTU, leaving negotiated_mtu_ stuck
        // at 0 even though the link MTU is already large — which would block
        // the connect-time config push forever.  "> 23" (the default ATT MTU)
        // means the MTU actually grew, preserving the #224 "wait for MTU
        // before pushing" intent.
        return phone_open_ && effectiveMtu() > 23 && telem_notify_subscribed_;
    }

    // Max data bytes per BLE file chunk. NOT simply "MTU minus headers" — that
    // wastes a whole link-layer packet on a 14-byte stub. See BleChunkSize.h.
    // Falls back to 170 if the MTU has not been negotiated yet.
    size_t getMaxChunkDataSize() const;

    // #524 bench diagnostic. We know the transfer is bounded by packets per
    // connection event (~4.4 of a possible ~21). What we do NOT know is WHY, and
    // there are two very different answers:
    //
    //   - the controller's outbound queue is shallow, so we cannot keep enough
    //     data staged for iOS to drain a full event  -> maybe tunable, or
    //   - iOS simply refuses to pull more notifications per event  -> nothing we
    //     do on this side matters, and the answer is an L2CAP channel.
    //
    // burst_max separates them: it is the longest run of chunks the stack accepted
    // with ZERO waiting, i.e. how many chunks actually fit in the queue. If it is
    // ~2, we are queue-limited. If it is deep and we are still slow, iOS is the cap.
    struct XferStats
    {
        uint32_t chunks;         // notifications sent
        uint32_t retries_total;  // summed backpressure waits
        uint32_t retries_max;    // worst single chunk
        uint32_t burst_max;      // longest run accepted with no wait == queue depth

        // Link quality sampled DURING the transfer, not once at the end. A single
        // end-of-run reading cannot tell a genuinely bad link from a stray sample,
        // and the difference matters: at the sensitivity floor the link layer
        // retransmits, and each retransmit burns one of the ~4 packet slots per
        // connection event that the whole transfer rate is made of.
        int8_t   rssi_min;
        int8_t   rssi_max;
        int32_t  rssi_sum;
        uint32_t rssi_n;
    };
    void resetXferStats();
    XferStats xferStats() const { return xfer_; }

    // Ask the peer for a parameter set, and REMEMBER it so a collision retry re-asks
    // for the same one. Units are raw BLE: interval in 1.25 ms, timeout in 10 ms.
    // `what` is a label for the log ("Fast (transfer)", "Slow (low-power)").
    void requestConnParams(uint16_t itvl_min, uint16_t itvl_max,
                           uint16_t latency, uint16_t timeout, const char* what);

    // How often the link ACTUALLY carries data, in ms: interval x (latency + 1).
    //
    // Latency is the number of connection events the peripheral may skip, so this —
    // not the interval — is the real cadence. On the idle link (200 ms, latency 4)
    // it is a FULL SECOND. Anything that waits on the controller draining must be
    // measured against this, or it will time out on a perfectly healthy link.
    // Returns 30 (the fast link) if the parameters are not known yet.
    //
    // Cached, NOT queried. It used to call ble_gap_conn_find() — which takes the
    // NimBLE host lock — and sendFileChunk calls this once per chunk, so a download
    // was grabbing the host stack's own lock ~19,000 times while that same host task
    // was trying to drain the queue we were waiting on. The value only changes when
    // the parameters change, so it is latched in onConnect/onConnParamsUpdated.
    uint32_t effectiveEventMs() const { return eff_event_ms_; }

    // Live RSSI of the phone link, dBm (0 if not connected / unavailable). A weak
    // link means the link layer is silently retransmitting, which eats exactly the
    // per-event packet budget the transfer is bounded by — so it is a candidate
    // explanation any time throughput drops without the code changing.
    int8_t connRssi() const;

    // True from OTA_BEGIN until the session ends (finish→reboot, abort, or
    // failure). main.cpp gates I2C battery-gauge polling on this so the slot's
    // sector erases, which run as the chunks arrive, don't collide with the
    // I2C bus (#17).
    bool isOtaActive() const { return ota_session_active_; }

private:
    static constexpr size_t MAX_DEVICE_NAME_LEN = 29;   // BLE adv name limit
    char device_name_[MAX_DEVICE_NAME_LEN + 1];          // mutable, null-terminated

    SendStopFn file_send_stop_ = nullptr;   // #2157 E5
    XferStats xfer_{};        // #524 diagnostic, reset at each download
    uint32_t  xfer_burst_{0}; // current run of zero-wait sends

    // Latched link cadence, interval x (latency + 1) ms. See effectiveEventMs().
    volatile uint32_t eff_event_ms_ = 30;

    // Sample RSSI every N chunks — often enough to see a link go bad mid-transfer,
    // rare enough that taking the host lock for it costs nothing.
    static constexpr uint32_t kRssiSampleEveryChunks = 256;

    volatile bool device_connected_;   // the link itself, for this component's own upkeep
    // The link is up and its phone may see and command the board: what every
    // sender and isConnected() go by. The same as device_connected_ on a board
    // without an owner.
    volatile bool phone_open_ = false;
    volatile uint16_t negotiated_mtu_;
    // #524: LL max TX payload from BLE_GAP_EVENT_DATA_LEN_CHG. 27 is the pre-DLE
    // minimum every link starts at, so it is the safe assumption until the peer
    // agrees to more. getMaxChunkDataSize() sizes chunks to a whole number of
    // these, which is where the download throughput is.
    volatile uint16_t ll_tx_octets_;
    volatile bool telem_notify_subscribed_;  // central enabled notifications on telemetry/config char
    volatile uint16_t conn_handle_;          // NimBLE connection handle
    // #517: a RING, not a single latch (see BleCommandRing.h). It used to be
    // one slot overwritten by the NimBLE write callback, so two commands
    // arriving between two loop polls lost the first outright.
    //
    // #384 (keep): the ring is written on the NimBLE host task and read on the
    // loop task; push() and pop() each run inside the s_cmd_mux critical
    // section, so a command and its payload/filename/page still travel as one
    // atomic unit and can never be mismatched.
    tr_ble::CommandRing cmd_ring_;

    // Loop-task-only snapshot, filled by getCommand() under the mux. The
    // payload/filename/page accessors read THIS, never the ring, so a later
    // BLE write can't mutate what the current command's handler is using.
    tr_ble::PendingCommand consumed_;
    String file_list_json_;              // Persistent storage for file list
    uint8_t* chunk_buffer_;              // Persistent storage for file chunks
    size_t chunk_buffer_size_;

    // UUIDs for BLE service and characteristics
    static constexpr const char* SERVICE_UUID           = "4fafc201-1fb5-459e-8fcc-c5c9c331914b";
    static constexpr const char* TELEMETRY_CHAR_UUID    = "beb5483e-36e1-4688-b7f5-ea07361b26a8";
    static constexpr const char* COMMAND_CHAR_UUID      = "cba1d466-344c-4be3-ab3f-189f80dd7518";
    static constexpr const char* FILE_OPS_CHAR_UUID     = "8d53dc1d-1db7-4cd3-868b-8a527460aa84";
    static constexpr const char* FILE_TRANSFER_CHAR_UUID= "1a2b3c4d-5e6f-7a8b-9c0d-1e2f3a4b5c6d";

    // NimBLE GATT attribute handles (filled during registration)
    uint16_t telemetry_val_handle_;
    uint16_t command_val_handle_;
    uint16_t file_ops_val_handle_;
    uint16_t file_transfer_val_handle_;

    // Authoritative current ATT MTU for this connection (#283).  Reads the live
    // NimBLE value (ble_att_mtu) so a missed BLE_GAP_EVENT_MTU callback can't
    // strand us at the stale cached negotiated_mtu_; falls back to the cache if
    // the stack query fails.  Returns 0 when disconnected, 23 before the
    // exchange completes, the negotiated value after.
    uint16_t effectiveMtu() const;



    // Helper to build JSON string
    String buildTelemetryJSON(const TelemetryData& data);

    // ---- OTA receive state (#8) --------------------------------------------
    // Owned here because the OTA flow lives entirely on BLE characteristics
    // (cmd 10/11/12 on the command channel, chunks on file-transfer, status
    // JSON on file-ops). main.cpp only needs to drive validation post-boot.
    // Constructed with Erase::SectorAsWritten (see the constructor): every
    // call into it runs on the NimBLE host task, so no call may erase more
    // than the sector a chunk reaches.
    TR_OTA_Backend_esp ota_backend_;
    TR_OTA_Receiver    ota_receiver_;
    // When non-zero, loop() calls esp_restart() once millis() reaches it.
    // Set by the OTA_FINISH handler after the ready_to_boot notification
    // flushes so the iOS app sees the new partition selection.
    uint32_t ota_pending_restart_at_ms_ = 0;

    // #503: deferred connection-parameter request. Firing it from the connect
    // callback collided with iOS's own connection-update procedure (bench:
    // status=554 = HCI 0x2A "different transaction collision"). Let the peer go
    // first, then ask — and retry if we still lose the race.
    uint32_t conn_param_due_ms_   = 0;   // 0 = nothing scheduled
    uint8_t  conn_param_attempts_ = 0;
    bool     auto_conn_params_    = true;  // see setAutoConnParams()

    // #524: WHAT we last asked for, so a collision retry re-asks for the SAME set.
    // The retry used to re-send a hardcoded 15-30 ms / latency 0 no matter what the
    // caller had wanted — so a SLOW (low-power) request that lost a collision race
    // would come back as a FAST one and silently undo low-power mode. Defaults are
    // the fast set, which is what the shared/auto path asks for.
    uint16_t cp_itvl_min_ = 0x0C;   // 15 ms (1.25 ms units)
    uint16_t cp_itvl_max_ = 0x18;   // 30 ms
    uint16_t cp_latency_  = 0;
    uint16_t cp_timeout_  = 200;    // 2 s (10 ms units)
    const char* cp_what_  = "Default";

    static constexpr uint32_t kConnParamDelayMs = 1000;  // let iOS settle the link first
    // #524: 0x2A means the PEER has a transaction in flight. Retrying straight back
    // into the same window just collides again — the bench logged four in a row, then
    // we gave up and ran a whole download on the 200 ms idle link. Back off instead
    // (750, 1500, 2250 ...) and allow more tries.
    static constexpr uint32_t kConnParamRetryMs = 750;
    static constexpr uint8_t  kConnParamMaxAttempts = 6;
    // Throttle the per-chunk "writing" status notifications. Updated on
    // every successful chunk; we notify at most ~2 Hz so the BLE notify
    // queue isn't saturated mid-flash.
    uint32_t ota_last_writing_notify_ms_ = 0;
    // True for the duration of an OTA session (#17). Read cross-task by
    // main.cpp via isOtaActive() to pause I2C battery polling while the slot
    // is erased and written. volatile: written on the NimBLE host task, read
    // on the main loop task.
    volatile bool ota_session_active_ = false;

    // ---- OTA relay delegate (#8 Phase 4, OC only) --------------------------
    // When set, an OTA_BEGIN with target==1 is relayed to the FC over I2C (the
    // handlers below invoke these) instead of flashing this device. BS leaves
    // them null → target==1 returns bad_target. Invoked on the NimBLE host task.
    void (*ota_relay_begin_cb_)(void* ctx, uint32_t total_size, const uint8_t* sha256) = nullptr;
    void (*ota_relay_finish_cb_)(void* ctx) = nullptr;
    void (*ota_relay_abort_cb_)(void* ctx) = nullptr;
    // Image chunk handler (Phase 4 Layer 3): the OC pumps each relayed chunk to
    // the FC over the flipped I2S link. offset is the absolute byte offset.
    void (*ota_relay_data_cb_)(void* ctx, uint32_t offset, const uint8_t* data, size_t len) = nullptr;
    void* ota_relay_ctx_ = nullptr;
    bool  ota_relay_active_ = false;  // a target==1 relay session is in progress

    // ---- Self-flash veto (#1106) -------------------------------------------
    // The host's answer to "why may no image be flashed right now?".
    // Unset = always permitted. See setOtaVetoCallback().
    const char* (*ota_veto_cb_)(void* ctx) = nullptr;
    void* ota_veto_ctx_ = nullptr;
    const char* otaVeto() const;   // the err token, nullptr = go ahead

    void onFileTransferWrite(const uint8_t* data, size_t length);
    void handleOtaBegin(const uint8_t* data, size_t length);
    void handleOtaFinish();
    void handleOtaAbort();
    void sendOtaStatusJSON(const char* state, const char* err,
                           size_t bytes, const char* fw);
    static void otaStatusCallback(void* user, TR_OTA_Receiver::State state,
                                   TR_OTA_Receiver::Error err, size_t bytes_written);

public:
    // ---- OTA relay wiring (#8 Phase 4, OC only) ----------------------------
    // The OC registers callbacks that relay OTA_BEGIN/FINISH/ABORT to the FC
    // over I2C. relayFcOtaStatus() pushes the FC's status (already mapped to
    // the ota_status JSON vocabulary) back up to the app and ends the relay
    // session on a terminal state. BS never registers → target==1 = bad_target.
    void setOtaRelayDelegate(void (*begin_cb)(void*, uint32_t, const uint8_t*),
                             void (*finish_cb)(void*),
                             void (*abort_cb)(void*),
                             void (*data_cb)(void*, uint32_t, const uint8_t*, size_t),
                             void* ctx);
    bool isOtaRelayActive() const { return ota_relay_active_; }
    void relayFcOtaStatus(const char* state, const char* err,
                          uint32_t bytes_written, bool terminal);

    // ---- Self-flash veto (#1106) -------------------------------------------
    // OTA_BEGIN/OTA_FINISH for target==0 are handled entirely in this class,
    // on the NimBLE host task, and never reach the host's main-loop dispatch
    // — so the host, the only party that knows the rocket state, registers a
    // veto instead. Consulted before esp_ota_begin() opens the session and
    // again before OTA_FINISH sets the boot partition and arms the reboot. A
    // token (inflight_refused, pyro_armed) refuses with ota_status
    // verify_failed / that token and changes nothing else (no session flag, no
    // erase, no receiver state); nullptr lets the update go ahead.
    // Unset (bench projects) = always permitted, so devices that never
    // register flash exactly as before. Invoked on the NimBLE host task: the
    // callback must only read state its host publishes for cross-task use.
    // Asked for a relayed begin (target==1) too (#2157): the FC refuses one in
    // flight by itself, but not one while its arm line is up.
    void setOtaVetoCallback(const char* (*cb)(void* ctx), void* ctx);

    // ---- NimBLE callbacks (static, forwarded via user-data pointer) --------
    static int  gap_event_cb(struct ble_gap_event* event, void* arg);
    static int  gatt_svc_access_cb(uint16_t conn_handle, uint16_t attr_handle,
                                   struct ble_gatt_access_ctxt* ctxt, void* arg);
private:
    void onConnect(uint16_t conn_handle, const struct ble_gap_conn_desc* desc);
    void onDisconnect(uint16_t conn_handle, int reason);
    void onMtuChanged(uint16_t conn_handle, uint16_t mtu);
    // #503: connection-parameter negotiation. Deferred out of the connect
    // callback so it doesn't collide with the peer's own update procedure.
    void requestConnParams();
    static uint32_t effFromDesc(const struct ble_gap_conn_desc& desc);
    void onConnParamsUpdated(uint16_t conn_handle, int status);
    void onCommandWrite(const uint8_t* data, size_t length);

    // ---- The owner code (#2157, OwnerGate.h) -------------------------------
    // The gate is touched on the NimBLE host task only (and by begin(), before
    // that task runs). Its result for everybody else is phone_open_.
    //
    // Naming or removing an owner writes to flash, which is the loop task's
    // work, like every other setting. So it goes round: the host task checks
    // the request and leaves it in owner_ask_, loop() writes it down, reads it
    // back and posts an event, and the host task changes the gate and tells the
    // phone. The gate therefore never holds an owner that a restart would
    // forget. One change at a time: the next one builds on the last (command 92
    // keeps the key), so it has to wait for the hello that ends it.
    enum class OwnerAsk : uint8_t { None, Set, Remove };
    struct OwnerChange
    {
        OwnerAsk what      = OwnerAsk::None;
        bool     ok        = false;
        bool     take_back = false;   // asked for by a phone without the code
        uint32_t link      = 0;       // link_no_ of the phone that asked
        tr_owner::Owner owner{};      // Set: what to store, key and mark
    };
    tr_owner::Gate    owner_gate_;
    OwnerChange       owner_ask_{};             // under s_cmd_mux
    OwnerChange       owner_stored_{};          // loop task's while !busy, then the host task's
    volatile bool     owner_stored_busy_ = false;
    volatile uint32_t proof_due_ms_      = 0;   // 0 = no proof awaited
    volatile uint32_t radio_mark_        = 0;   // owner_gate_.mark(), for every task
    bool              owner_changing_    = false;   // host task: asked for, not in force yet
    uint32_t          link_no_           = 0;   // host task: one more for each connection
    bool              takes_radio_mark_  = false;
    tr_owner::TakeBackWindow take_back_;
    bool              take_back_told_    = false;   // loop task: what the host task last heard
    bool              owner_events_up_   = false;   // begin() got as far as the events

    void loadOwner();
    void onOwnerCommand(uint8_t cmd, const uint8_t* payload, size_t length);
    void onOwnerStored();
    void onTakeBackChanged();
    void serviceOwner();
    bool storeOwner(const OwnerChange& change);
    void sendHello();
    void dropLink(const char* why);

    // Start/restart BLE advertising. Two-phase since #541: FAST (152.5 ms
    // interval) for kFastAdvWindowMs after boot and after every disconnect —
    // the moments a central is actually trying to find us — then the 1000 ms
    // power interval for the long idle wait. A fixed 1 s interval made every
    // central's discovery/connect slow (each connect attempt waits for an adv
    // event) and made duty-cycled scanners (macOS) miss the boards outright.
    void startAdvertising();
    void restartAdvertising();   // host task, nobody connected: what it says has changed
    void armFastAdvWindow();
    static constexpr uint32_t kFastAdvWindowMs = 30000;
    uint32_t fast_adv_until_ms_ = 0;   // 0 = window never armed (slow phase)

    // The status line's inputs, recorded on the host task by the callbacks that
    // start and end advertising and connections, and copied on the loop task.
    // Both sides hold s_status_mux (TR_BLE_To_APP.cpp).
    tr_ble::AdvStatus adv_status_{};
    uint32_t status_log_period_ms_ = 0;   // 0 = no status line
    uint32_t status_last_log_ms_   = 0;
    void logStatus(uint32_t now_ms);

    // Register GATT services with the NimBLE host
    void registerGattServices();

    // NimBLE host-reset and host-sync callbacks
    static void on_ble_hs_reset(int reason);
    static void on_ble_hs_sync();

    // Static instance pointer so NimBLE callbacks can reach 'this'
    static TR_BLE_To_APP* s_instance_;
};

#endif // TR_BLE_TO_APP_H
