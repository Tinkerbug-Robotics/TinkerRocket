package com.tinkerbug.tinkerrocket.protocol

/**
 * BLE command numbers — the app→device byte that leads every command frame
 * `[cmd u8][payload]` on the command characteristic.
 *
 * PARSED BY `tools/check_ble_command_ids.py` (wire-codes CI): every command
 * number in this object is diffed against the Swift app's send sites and the
 * firmware dispatch chains.  Rules the checker enforces / relies on:
 *  - `const val NAME = N` declarations only, all in THIS file.
 *  - The OC and BS command spaces are INDEPENDENT — the same number can mean
 *    different things per device type.  Suffix conventions make that visible:
 *    `_OC` = out-computer/rocket link only, `_BS` = base-station link only,
 *    unsuffixed = same meaning on both.
 *  - cmds 70..72 (OTA) dispatch inside TR_BLE_To_APP.cpp, not the main.cpp
 *    chains the checker greps — they are legitimate despite not appearing in
 *    either dispatch.
 *
 * Payload layouts are pinned byte-exactly by tests_cpp/fixtures/wire/commands/.
 */
public object BleCommandId {
    // Camera on/off. `[desired u8]` (1 = record, 0 = stop) on BOTH links —
    // BS relayed to the FOCUSED rocket (#390 — the legacy broadcast keyed off
    // whichever rocket was heard last), direct link state-based too since a
    // blind toggle inverts on any app/OC desync. Firmware still accepts the
    // bare form as a legacy toggle.
    public const val CAMERA_TOGGLE: Int = 1

    // File operations (sent as raw writes in iOS — Data([N, ...]), not
    // sendCommand; the checker's KNOWN_RAW_WRITE_CMDS covers them).
    public const val FILE_LIST: Int = 2            // [page u8]
    public const val FILE_DELETE: Int = 3          // [name utf8]
    public const val FILE_DOWNLOAD: Int = 4        // [name utf8]

    // Simulated launch (sent from SimulationView on iOS).
    public const val SIM_CONFIG: Int = 5           // SimConfigData 16 B
    public const val SIM_START: Int = 6
    public const val SIM_STOP: Int = 7

    public const val POWER_TOGGLE: Int = 8         // BLIND toggle — UI gate #377
    public const val TIME_SYNC: Int = 9            // [year u16][mo][d][h][m][s] UTC
    public const val LORA_CONFIG: Int = 10         // [freq f32][bw f32][sf][cr][txpwr i8]
    // 11 is retired (was piezo sounds on/off) — do not reuse.
    public const val SERVO_CONFIG: Int = 12        // ServoConfigData 22 B (#267)
    public const val PID_CONFIG: Int = 13          // PIDConfigData 20 B
    public const val SERVO_ENABLE: Int = 14        // [bool]
    public const val GROUND_TEST_START: Int = 15
    public const val GROUND_TEST_STOP: Int = 16
    public const val HOP_DISABLE_BS: Int = 17      // [bool] — BS only
    public const val HOP_TX_POWER_BS: Int = 18     // [dbm i8] — BS only: the hopping power, relayed to its rockets
    public const val REQUEST_CONFIG: Int = 20
    public const val SENSOR_CAL_RUN: Int = 21      // on-pad gyro+high-g cal, ~12 s; PAD_CAL_RUN's fallback
    public const val GAIN_SCHED_ENABLE: Int = 22   // [bool]
    public const val TOGGLE_LOGGING: Int = 23      // [desired u8]; bare = legacy toggle
    public const val SERVO_TEST: Int = 24          // ServoTestAnglesData 8 B
    public const val SERVO_TEST_STOP: Int = 25
    public const val ROLL_PROFILE: Int = 26        // RollProfileData 76 B
    public const val FLIGHT_STABILIZATION_POINT: Int = 28      // FlightStabilizationPointData 20 B (#435)
    public const val ROLL_CTRL_CONFIG: Int = 31    // RollControlConfigData 20 B
    public const val CAMERA_CONFIG: Int = 33       // CameraConfigData 1 B
    public const val PYRO_CONFIG: Int = 34         // PyroConfigFrame 76 B (24 B PyroConfigData + 4 u8 tilts when it fires + 4 u8 since launch + 4 f32 min heights + 4 f32 min climbs + 4 u8 predicted tilts + 4 u16 max delays, ms)
    public const val PYRO_CONT_TEST: Int = 35      // [ch]
    public const val PYRO_FIRE_TEST: Int = 36      // [ch]
    public const val SET_NAME: Int = 40            // utf8, firmware rejects > 20 B
    public const val SET_NETWORK_ID: Int = 41      // [nid u8]
    public const val SET_ROCKET_ID: Int = 42       // [rid u8] 1..254
    public const val SET_FOCUS_ROCKET_BS: Int = 45 // [rid u8], 0 = auto (#390)
    public const val BS_LOGGING: Int = 46          // [bool] (#390)
    // Phone GPS fix -> BS CSV as an EVENT row. The BS has no GNSS, so this is
    // the only record of where the base station was, i.e. of the range.
    // [lat_e7 i32][lon_e7 i32][alt_m i16][h_acc_m u8] = 11 B, little-endian.
    public const val SET_PHONE_FIX_BS: Int = 47

    // cmd 50 is the canonical dual-namespace number (the checker's docstring
    // example): mag-cal start on a rocket link, relay envelope on a BS link.
    public const val MAG_CAL_START_OC: Int = 50
    public const val RELAY_TO_ROCKET_BS: Int = 50  // [target_rid][inner cmd+payload ≤26 B]

    public const val MAG_CAL_ABORT_OC: Int = 51
    public const val MAG_CAL_ACCEPT_OC: Int = 52
    public const val MAG_CAL_RETRY_OC: Int = 53
    public const val MAG_CAL_COMPUTE_FIT_OC: Int = 54
    public const val MAG_CAL_APPLY_OC: Int = 55    // MagCalApplyData 14 B
    // 56/57/58 were double-assigned once (#132/#148) — that history is why
    // profile-driven cal I/O lives at 61/62/63, not here.
    public const val MAG_CAL_VERIFY_DONE_OC: Int = 56
    public const val MAG_CAL_VERIFY_RESET_OC: Int = 57
    public const val MAG_CAL_FORCE_APPLY_OC: Int = 58
    public const val FREQ_SCAN_BS: Int = 60        // [start f32][stop f32][step u16][dwell u16] — BS only, scan runs on the BS radio
    public const val MAG_CAL_READ_OC: Int = 61
    public const val SENSOR_CAL_APPLY_OC: Int = 62 // SensorCalApplyData 18 B
    public const val SENSOR_CAL_READ_OC: Int = 63
    public const val IMU_ORIENT: Int = 64          // [0xFF auto | code 0..23]
    public const val FLIGHT_STABILIZATION_CONFIG: Int = 65     // FlightStabilizationConfigFrame 53 B — first 36 FROZEN (#534)
    public const val FIN_CONFIG: Int = 66          // FinConfigData 18 B
    public const val IMU_RATE: Int = 67            // [rate_hz u16] 960/1920/3840
    // "LoRa off" — [bool] 1 = hold radio silence.  Rocket link only: the BS
    // has no such mode (it is the receiver).  The SAME number is also the
    // LoRa uplink command (LORA_CMD_SET_TX_DISABLED in RocketComputerTypes.h),
    // so a relayed toggle and a direct one mean exactly one thing.
    public const val LORA_TX_DISABLE_OC: Int = 68

    // #1176 step 6 — end a RESTORED flight (one the rocket resumed after an
    // in-flight reboot) without waiting for it to time itself out. BLE ONLY,
    // deliberately: it is absent from the LoRa uplink so that ending a flight
    // requires physical proximity. The firmware decides — the flight computer
    // refuses unless the vehicle is demonstrably still — and the outcome
    // arrives as a 0xCF file-ops notification.
    public const val END_RESTORED_FLIGHT: Int = 69

    // OTA — dispatched in TR_BLE_To_APP.cpp, invisible to the main.cpp greps.
    public const val OTA_BEGIN: Int = 70           // [target u8][size u32][sha256 32 B]
    public const val OTA_FINISH: Int = 71
    public const val OTA_ABORT: Int = 72

    /**
     * #1271: acknowledge the blind-window launch record, clearing
     * RSS_FLAG_BLIND_LAUNCH (RocketStorageStats.blindLaunch) on the out
     * computer and its NVS copy.
     *
     * BLE only, deliberately absent from the LoRa uplink table: it erases the
     * only record that a flight's data was lost, so it should require physical
     * proximity rather than being reachable from a ground station.
     *
     * The out computer refuses the clear if a further loss latched after the
     * storage frame the operator acted on; the next frame then re-shows it.
     */
    public const val ACK_BLIND_LAUNCH: Int = 73

    /**
     * #1600 phase 5: pad calibration. `[iono i8 ×8][gps_day u16]` — the GPS
     * broadcast ionosphere the app read from the day's navigation file, and
     * that file's date ([Klobuchar]); all zero when the app has none, and the
     * rocket then keeps any set it stored. The flight computer runs the same
     * gyro/accel window as [SENSOR_CAL_RUN] and stores the ionosphere for the
     * raw-GNSS filter (its pad survey is a rolling window, not restarted);
     * progress comes back as
     * 0xD0 file-ops frames. Firmware that predates it ignores it, which is
     * why 21 stays.
     */
    public const val PAD_CAL_RUN: Int = 75

    // #1629: the low-g accelerometer's six-face hand calibration
    // (tools/accel_cal_six_face.py is the reference flow).  The offset is a
    // property of the flight computer board, kept in its NVS: only the
    // calibration screen writes it — never the settings sync.  Every answer
    // is a 0xD1 file-ops frame ([AccelCalStatus]).

    /**
     * `[offset_x f32][offset_y f32][offset_z f32]` (AccelCalApplyData 12 B),
     * board frame, m/s²: store and apply; all zero clears it.  Refused past
     * 1.0 m/s² on any axis (answered with what it kept) and in flight or
     * after landing (not answered at all), so the read-back (77) is what
     * tells.
     */
    public const val ACC_CAL_APPLY: Int = 76

    /** No payload: answered with one 0xD1 frame (the stored offset, the last face window). */
    public const val ACC_CAL_READ: Int = 77

    /**
     * No payload: average the low-g accelerometer over one 3 s face window.
     * A MEASURING 0xD1 frame comes back at once, then DONE or FAILED; a
     * refusal (in flight, after landing, in a sim) is a FAILED frame with no
     * samples and no MEASURING before it.
     */
    public const val ACC_FACE_MEASURE: Int = 78

    /**
     * GNSS log: `[setting u8]` — 0 detailed (all of a Septentrio mosaic-G5's
     * data in the log, the IMU at most 4k), 1 reduced (its position at 20 Hz
     * and raw measurements once a second, the 8k rates open). The out
     * computer relays it to the flight computer, which keeps it in its NVS,
     * reports it as the config readback's `glog`, and moves `irmax` with it.
     * Firmware that predates it ignores it.
     */
    public const val GNSS_LOG: Int = 79

    /**
     * #1629, the high-g: HighGCalApplyData 49 B, `[op u8][matrix f32 ×9]
     * [bias f32 ×3]` ([HighGCalApply]) — the high-g accelerometer's six-face
     * alignment to the low-g, M row-major and b in m/s², board frame.  op 1
     * stores and applies them; op 0 clears M back to identity and keeps b.
     * Answered, like 76, with a 0xD1 frame that now carries the high-g, and
     * read back with 77.  Refused past HG_CAL_* and in flight; an older
     * flight or out computer does not answer it at all.
     */
    public const val HG_CAL_APPLY: Int = 80

    /**
     * GNSS antenna offset: `[known u8][x_mm i16][y_mm i16][z_mm i16]` (7 B,
     * little-endian) — from the flight computer's IMU to the GNSS antenna's
     * phase center along the board's own axes (+X forward, +Y left, +Z up out
     * of the component side), or unknown (known 0, then all zeros). The
     * flight computer refuses a component outside -2000..2000 mm, keeps the
     * rest in its NVS, rotates it into the rocket frame with its own mounting
     * setting, and reports it as the config readback's `antk`/`antx`/`anty`/
     * `antz`. Only the raw-GNSS navigation filter uses it (a mosaic-G5, a
     * PX1105R / PX100 or the GNSS board). Firmware that predates it ignores it.
     */
    public const val ANTENNA_OFFSET: Int = 81

    /**
     * Base station only (BLE_BS_CMD_SET_TX_SLOTS): transmit slots on or off,
     * `[on u8]`. 1 = the base station runs slots, placing each rocket's
     * frames in its own third of the 500 ms period (slot (rid - 1) % 3 unless
     * taken) and telling each rocket where to put them; 0 = it stops and
     * releases every rocket to free-running. Desired-state, never a toggle.
     * It saves the setting and answers with a config readback whose `lts`
     * confirms it. Rockets refuse a slot while hopping, so slots apply only on
     * a fixed channel at SF8. Firmware that predates it reports no `lts` and
     * is never sent it ([DeviceSession.sendLoraTxSlots]). Not 70: that is
     * OTA_BEGIN. #1676 item 7; iOS `sendLoRaTxSlots`.
     */
    public const val SET_TX_SLOTS_BS: Int = 82

    /**
     * The gnss-sdr-dev board's IMU mounting: SdrAlignCmdData 2 B, `[op u8]
     * [id u8]` ([SdrAlignCommand]: 1 save, 2 clear, 3 restart, 4 report; the
     * app's id). The flight computer sends it to the board until the board
     * echoes it and answers with 0xD2 frames ([SdrAlignStatus]) carrying the
     * id; it refuses in flight, after a flight, during a magnetometer
     * calibration and with no board on J1.
     */
    public const val SDR_ALIGN: Int = 83

    /**
     * The broadcast ionosphere on its own: PadCalConfigData 10 B,
     * `[iono i8 ×8][gps_day u16]`, laid out as [PAD_CAL_RUN] carries it.
     * [DeviceSession] sends it when a rocket's 0xD0 status shows an older
     * stored set than the phone holds, once per connection; the flight
     * computer stores it on the ground when it is newer than its own, and
     * runs no calibration and leaves the pad survey alone. Firmware that
     * predates it ignores it, which is why [PAD_CAL_RUN] still carries a set.
     */
    public const val IONO_SET: Int = 84

    /**
     * The user's LoRa region override, `[code u8]` (0 = Automatic, 1-22 a
     * region code). The same number on both devices: rocket
     * `LORA_CMD_SET_REGION` (also a LoRa uplink command, so the base station
     * relays it with [RELAY_TO_ROCKET_BS]) and base station
     * `BLE_BS_CMD_SET_LORA_REGION`. Saved in NVS; the rocket refuses it in
     * flight. iOS `sendLoRaRegionOverride`.
     */
    public const val SET_LORA_REGION: Int = 85

    /**
     * The region the phone's own location looks up to, `[code u8]` (0 =
     * unknown; a border cell is sent as 0). Rocket `BLE_CMD_SET_PHONE_REGION`,
     * base station `BLE_BS_CMD_SET_PHONE_REGION`. Not saved; ignored in flight
     * and once the rocket's own fix has decided. Only the code leaves the
     * phone, never the location. iOS `sendPhoneRegion`.
     */
    public const val SET_PHONE_REGION: Int = 86

    /**
     * The rocket's pad telemetry rate, `[full u8]`: 1 = Full rate (every frame
     * on the pad, the hourly airtime limit not applied there; Settings warns),
     * 0 = Automatic. Rocket `LORA_CMD_SET_PAD_FULL_RATE`, also a LoRa uplink
     * command. Saved in NVS; refused in flight. In flight the rocket sends
     * every frame either way. iOS `sendLoRaPadFullRate`.
     */
    public const val SET_LORA_PAD_FULL_RATE: Int = 87

    /**
     * The battery type, `[type u8]` ([BatteryType]: 0 LiPo or Li-ion, 1
     * LiFePO4). The out computer measures the pack, so it keeps the setting in
     * its NVS, judges the pack by it and reports it as `bty` in the
     * `config_region` readback; the flight computer is not told. Refused in
     * flight. Firmware that predates it ignores it. iOS `sendBatteryType`.
     */
    public const val SET_BATTERY_TYPE: Int = 88

    /**
     * The board's owner (docs/architecture/protocols.md, "Device ↔ App"; rules:
     * OwnerGate.h), each answered with a new [OwnerHello]. The proof that this
     * phone has the code, `[16 bytes]`; empty: say hello again. Until it is in,
     * a board with an owner drops everything but this and, just after its
     * battery was reconnected, [SET_OWNER].
     */
    public const val OWNER_PROOF: Int = 89

    /** `[key, 16 bytes]`: the board has this owner from now on. Refused in flight, as the next two. */
    public const val SET_OWNER: Int = 90

    /** Any phone can connect again. */
    public const val REMOVE_OWNER: Int = 91

    /** `[mark, 4 bytes]`: the base stations a rocket takes commands from; zeros: every one. */
    public const val SET_RADIO_MARK: Int = 92

    /**
     * The commands that stay in the out computer.  It acknowledges every other
     * one at once too, but keeps it in memory and hands the flight computer
     * about one a second: how long a setting takes to get there depends on how
     * many of those were written before it (`SettingsLink`).  A command missing
     * here is taken for one it hands on, which costs a second and no more.
     * The same list on iOS (docs/plans/rockets-and-devices.md).
     */
    public val KEPT_BY_OUT_COMPUTER: Set<Int> = setOf(
        FILE_LIST, FILE_DELETE,
        POWER_TOGGLE, TIME_SYNC, LORA_CONFIG, 11,   // 11 is retired
        HOP_DISABLE_BS, HOP_TX_POWER_BS, REQUEST_CONFIG, TOGGLE_LOGGING,
        SET_NAME, SET_NETWORK_ID, SET_ROCKET_ID, SET_FOCUS_ROCKET_BS, BS_LOGGING,
        FREQ_SCAN_BS, LORA_TX_DISABLE_OC, SET_TX_SLOTS_BS,
        SET_LORA_REGION, SET_PHONE_REGION, SET_LORA_PAD_FULL_RATE,
        OWNER_PROOF, SET_OWNER, REMOVE_OWNER, SET_RADIO_MARK,
    )
}
