package com.tinkerbug.tinkerrocket.protocol

import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonNull
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.JsonPrimitive
import kotlinx.serialization.json.jsonObject
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.asin
import kotlin.math.atan2
import kotlin.math.withSign

/**
 * How the FC determined its board→rocket mounting orientation
 * (mirrors TR_Orientation ORIENT_MODE_*; iOS SensorTypes.swift
 * IMUOrientationMode).  Lives here until the FlightSettingsData chunk lands —
 * if that chunk also defines it, keep ONE copy (coordinator: dedupe).
 */
public enum class IMUOrientationMode(public val raw: Int) {
    UNKNOWN(-1),
    DEFAULT_MOUNTING(0),   // identity, nothing configured
    MANUAL(1),             // user/config supplied
    AUTO_SNAP(2),          // pad-gravity detect, snapped to an axis
    AUTO_EXACT(3);         // pad-gravity detect, exact off-axis rotation

    public val label: String
        get() = when (this) {
            UNKNOWN -> "—"
            DEFAULT_MOUNTING -> "default"
            MANUAL -> "manual"
            AUTO_SNAP -> "auto"
            AUTO_EXACT -> "auto, off-axis"
        }
}

/**
 * "−Z r90"-style mounting name (mirrors firmware orientCodeName and iOS
 * FlightSettingsData.b2rName): which board axis points at the nose plus the
 * quarter-turn clocking.  Codes 0..23; anything else is "?".
 * Internal until the FlightSettingsData chunk lands (coordinator: dedupe).
 */
internal fun b2rOrientationName(code: Int): String {
    val axes = listOf("+X", "-X", "+Y", "-Y", "+Z", "-Z")
    if (code !in 0 until 24) return "?"
    val base = axes[code / 4]
    val clock = (code % 4) * 90
    return if (clock == 0) base else "$base r$clock"
}

/**
 * Flight-computer boot progress (mirrors RocketComputerTypes.h FcBootStep,
 * carried FC->OC as FC_BOOT_STATUS_MSG 0xFA and re-emitted as the "bs"
 * telemetry key; iOS twin FcBootStep).
 *
 * The wire enum is APPEND-ONLY, so an unrecognised raw value is newer
 * firmware talking, not an error: [fromRaw] returns null and the caller falls
 * back to [FC_BOOT_UNKNOWN_LABEL] rather than dropping the line — a boot the
 * app cannot name is still a boot the operator must see.
 */
public enum class FcBootStep(public val raw: Int) {
    LINKS(0),      // I2C + I2S up (first reportable step)
    NVS(1),        // reading stored config
    SENSORS(2),    // IMU / baro / mag bring-up — and GNSS: begin() BLOCKS
                   // here for ~35 s when the module is dead, so a boot parked
                   // on this step IS the dead-GNSS stall
    GNSS(3),       // GNSS receiver bring-up
    SERVOS(4),     // servo init + neutral settle
    COMPLETE(5),   // setup_fc done; the state machine takes over
    // FCB_RESCUE: not a step but where a boot that cannot finish ends up. The
    // FC's last boots stalled in setup or kept resetting, so it brought up only
    // the out-computer link and serves firmware updates and nothing else, until
    // an update lands or the rocket is power-cycled (flight_computer
    // fc_rescue_policy.h). Outside the progress range on the wire.
    RESCUE(64),
    // FCB_NO_FLIGHT_LOOP: setup finished, but the flight task could not be
    // created (too little internal RAM for its stack), so no flight loop runs:
    // no data, no commands, no flight. It used to stop at COMPLETE and read
    // "Flight computer ready" while the dashboard sat on "Syncing…" (Beetle
    // bench image, 2026-10-26). Only another image fixes it, flashed over USB:
    // the app's update needs the flight loop.
    NO_FLIGHT_LOOP(65);

    public val label: String
        get() = when (this) {
            LINKS -> "Linking to flight computer"
            NVS -> "Loading saved settings"
            SENSORS -> "Starting sensors"
            GNSS -> "Starting GNSS"
            SERVOS -> "Starting servos"
            COMPLETE -> "Flight computer ready"
            RESCUE -> "Rescue mode \u2014 ready for a firmware update"
            NO_FLIGHT_LOOP -> "Flight computer not running \u2014 no flight loop"
        }

    public companion object {
        /**
         * FCB_STEP_COUNT — the count of PROGRESS steps (LINKS..COMPLETE), the
         * progress denominator.  RESCUE and NO_FLIGHT_LOOP are not among them.
         */
        public const val STEP_COUNT: Int = 6

        public fun fromRaw(raw: Int): FcBootStep? = entries.firstOrNull { it.raw == raw }
    }
}

// FCB_DEG_* bitmask ("bd").  A set bit means that step finished DEGRADED and
// boot CONTINUED — the "carry on but tell the operator" case, which nothing
// else on the dashboard surfaces during boot.
public const val FCB_DEG_SENSORS: Int = 0x01
public const val FCB_DEG_GNSS: Int = 0x02
public const val FCB_DEG_SERVOS: Int = 0x04
public const val FCB_DEG_NVS: Int = 0x08

/**
 * Seconds watching the SAME boot step before the line calls it stuck (iOS
 * FcBootProgress.stallAfter).  PER STEP, because their legitimate durations
 * differ by four orders of magnitude -- measured on the bench 2026-08-19 (FC
 * boot, healthy board): LINKS 3 ms, NVS 12 ms, SENSORS ~21 s, GNSS 11 ms,
 * SERVOS 4.2 s, setup_fc complete at 25.4 s.
 *
 * SENSORS is the outlier and must not be judged by the others: GNSS bootstrap
 * runs INSIDE sensor_collector.begin(), which blocks until a ~35 s deadline
 * when the module is unresponsive, so a healthy board legitimately sits here
 * for tens of seconds.  A single 12 s threshold (what this shipped with before
 * the bench run) flagged EVERY normal boot as stalled -- the precise way to
 * train an operator to ignore the one warning this feature exists to give.
 */
public fun fcBootStallAfterS(step: FcBootStep?): Int = when (step) {
    FcBootStep.SENSORS -> 45   // ~35 s GNSS bring-up deadline + margin
    FcBootStep.SERVOS  -> 15   // neutral settle measured at 4.2 s
    else               -> 8    // links/NVS/GNSS are all milliseconds
}

/** Shown for a step this build has no name for (append-only wire enum). */
public const val FC_BOOT_UNKNOWN_LABEL: String = "Starting up\u2026"

/**
 * Shown while the app is connected but the FC has not spoken at all: either
 * the rail is off (the OC waits for a power-on command) or the FC is silent.
 * The wire cannot tell those apart — "bs" is absent in both — but neither is
 * INITIALIZATION, which is what the zeroed rocket_state would otherwise read
 * as.
 */
public const val FC_BOOT_SILENT_LABEL: String = "Waiting for flight computer\u2026"

/**
 * Live BLE telemetry JSON model — a semantics-exact port of iOS
 * `TelemetryData.swift` (the behavioral reference; short JSON keys mirror its
 * CodingKeys, which in turn mirror TR_BLE_To_APP.cpp:buildTelemetryJSON).
 *
 * Decode leniency is deliberately ASYMMETRIC and must stay that way:
 *  - every INTEGER key goes through flexInt (#293/#571) — accepts JSON int,
 *    float (truncated toward zero, like Swift `Int(d)`), or numeric string;
 *    garbage degrades that ONE field to its default, never the frame;
 *  - Float / Double / String keys are STRICT — a type mismatch (e.g. "vol"
 *    carrying a string) fails the WHOLE frame, exactly like iOS's throwing
 *    `decodeIfPresent` whose caller catches and discards.  Do not make these
 *    tolerant: iOS shipped bugs in BOTH directions (#293 too strict, and
 *    over-leniency would un-pin the contract).
 *  - missing keys fall back to iOS defaults: state "UNKNOWN", numSats 0,
 *    bitfields 0, dataStatus LIVE, u32/u16 conversions clamp into range.
 */
public data class TelemetryData(
    val soc: Float? = null,                   // Battery state of charge %, null for a LiFePO4 pack
    /** "btp", in place of "soc": the pack is LiFePO4 ([BatteryCode]). */
    val batteryTypeCode: Int? = null,
    /** "slp": the board had switched itself off to save its LiPo. */
    val batterySlept: Boolean = false,
    val current: Float? = null,               // "cur"  Battery current mA
    // #850: camera / servo high-side-switch load currents, AMPS (not mA — the
    // battery `current` above is the shunt; these are load rails). null means
    // the key was absent, i.e. this board has no TPS22811 monitor fitted or the
    // read failed. Render as "--", never as 0.0 A — "off" and "no monitor" look
    // identical at zero and only one of them is a measurement.
    val camCurrent: Float? = null,            // "ccur" Camera rail current A
    val servoCurrent: Float? = null,          // "scur" Servo rail current A
    // #1166: the hold-up supercap on rocket-computer-mini (V_SCAP, volts) and
    // the out computer's verdict on it ("hu": 1 charging, 2 charged, 3 never
    // charged — HoldupState).  null = no sense line on this board, or a relay
    // link (LoRa does not carry it).  Rendered as one quiet advisory line.
    val scapVoltage: Float? = null,           // "scap" Hold-up cap voltage V
    val holdupState: Int? = null,             // "hu"   HoldupState code
    // #1553: the pyro fault-current trip — trips this OC boot, the last trip's
    // peak pack current (40.9 = INA230 clipped), and the most channels the
    // live pyro config fires at once (only sent above the 2 the 30 A trip
    // covers).  null = no trip / no overlap, a board without the arm-consent
    // stage, or a relay link.
    val pyroFaultTrips: Int? = null,          // "pft"  trips this boot
    val pyroFaultPeakA: Float? = null,        // "pfa"  last trip's peak A
    val pyroOverlap: Int? = null,             // "pfo"  max simultaneous channels
    // "pr" (#2157): what a base station last heard this rocket say of its
    // charges, see [radioPyro].  null: nothing, so nobody may read "not fired"
    // out of it.  Never on the rocket's own link, which has "ps".
    val pyroRadioReport: Int? = null,
    // #412: the LoRa daughterboard's own firmware version and the OC's verdict
    // on it. Direct link only — a protocol mismatch disables the radio, so the
    // fault cannot announce itself over LoRa.
    val modemFirmware: String? = null,        // "mfw"  daughterboard fw string
    val modemState: Int? = null,              // "mst"  ModemState code
    val voltage: Float? = null,               // "vol"  Battery voltage V
    val latitude: Double? = null,             // "lat"  GPS latitude degrees
    val longitude: Double? = null,            // "lon"  GPS longitude degrees
    // gdop exists on the iOS struct but is ABSENT from CodingKeys and never
    // read in init(from:) — it is vestigial and always nil after a decode.
    // Ported as-is: decode() never sets it.
    val gdop: Float? = null,
    val numSats: Int = 0,                     // "nsat"
    /**
     * #552: GNSS horizontal accuracy in metres, or null when the rocket does
     * not report it (pre-#552 firmware, or a receiver with no equivalent).
     *
     * Null is not "good". The landing radius derives a GNSS velocity by
     * differencing successive fixes, and that derivative is only as good as
     * the fixes: on the 2026-08-29 Rolly Polly V flight, where this reached
     * 29 m, the derived velocity over-read the truth fourfold. `numSats` does
     * NOT substitute — the healthy Rolly Polly 54 mm flight also dropped to 5
     * satellites — so this is the field that says when to widen.
     *
     * Zero is only meaningful WITH a fix. Bench 2026-09-13: with no
     * fix the firmware zeroes the whole GNSS block — `nsat` 0, lat/lon
     * 0.0, and this 0 — so read it only once [numSats] shows a usable
     * fix, exactly as position already is. With a fix, 0 genuinely is a
     * good one (Eagle Claw flew at 0 m on 14+ satellites).
     */
    val gnssHAccM: Int? = null,               // "hacc"
    /**
     * What the rocket's GNSS receiver tracks while it has no fix ("gt"): the
     * satellites it tracks with a signal in the low byte, the strongest of
     * those signals in dB-Hz in the high byte (the flight computer's FC_STATUS
     * v5 word, gnssTrackWord in RocketComputerTypes.h).
     *
     * [numSats] is the satellites IN THE FIX, 0 until the first one, so on its
     * own a receiver that hears and one that hears nothing read the same: on
     * 2026-12-12 a PX100 on a new antenna tracked seven satellites, the
     * strongest at 42 dB-Hz, and the dashboard showed "0 sats".
     *
     * The out computer sends it on a direct link, only while the receiver has
     * no fix, and only where the frame has room. Null with a fix, from older
     * firmware, from a receiver whose driver gives no count (the mosaic-G5,
     * the GNSS board) and on a base-station link (LoRa has no room): the
     * satellite count then shows alone, as before. iOS `gnss_track`.
     */
    val gnssTrack: Int? = null,               // "gt"
    val state: String = "UNKNOWN",            // "st"
    /**
     * #1766: "st" was in the frame. Absent, [state] "UNKNOWN" means no state
     * yet; present, it is the firmware not naming the state (a newer FC's
     * state through an older OC or base station, a corrupt byte).
     */
    val stateReceived: Boolean = false,

    // FC boot progress, emitted ONLY while the FC is still in setup_fc()
    // (the OC gates all three on boot_valid = fc_boot_status_valid &&
    // !latest_non_sensor_valid).  Their absence therefore means "the FC is
    // past boot" OR "the FC has never spoken" — see [fcBootStatusLine].
    val fcBootStepRaw: Int? = null,           // "bs"  FcBootStep now STARTING
    val fcBootElapsedMs: Int? = null,         // "bt"  u16 ms since FC reset
    // "bd" is omitted on the normal boot, so 0 is the honest default.
    val fcBootDegraded: Int = 0,              // "bd"  FCB_DEG_* bitmask
    val activeFile: String = "",              // "af"
    val rxKbs: Float? = null,                 // "rxk"  I2C RX rate kB/s
    val wrKbs: Float? = null,                 // "wrk"  Flash write rate kB/s
    val framesRx: Long = 0,                   // "frx"  u32 (UInt32 clamping)
    val framesDrop: Long = 0,                 // "fdr"  u32 (UInt32 clamping)
    /**
     * #2210: the flight ID a base station relays from the rocket's SLOW frame,
     * on one frame in a few. null on any other frame, on a direct link, and
     * from a rocket that sends none.
     */
    val flightId: Int? = null,                // "fid"  1...65535
    val maxAltM: Float? = null,               // "malt"
    val maxSpeedMps: Float? = null,           // "mspd"
    val pressureAlt: Float? = null,           // "palt" baro pressure altitude m
    val altitudeRate: Float? = null,          // "arate" vertical rate m/s
    val gnssAlt: Float? = null,               // "galt" GNSS altitude m (BS only)

    /**
     * Where the rocket last had a usable fix, from the base station's memory
     * (#2157, `T05-S1`), and how many whole seconds ago that was. Sent only on
     * a relayed frame whose own packet has no usable position. Never where the
     * rocket is now: that is [latitude] and [longitude].
     */
    val lastFixLat: Double? = null,           // "fla"
    val lastFixLon: Double? = null,           // "flo"
    val lastFixAgeS: Int? = null,             // "fag"

    // EKF launch-relative ENU velocity (#191).  null = firmware predates the
    // fields or no FC data — the ascent landing prediction gates on these.
    val velE: Float? = null,                  // "ve" East m/s
    val velN: Float? = null,                  // "vn" North m/s
    val velU: Float? = null,                  // "vu" Up m/s (EKF; altitudeRate is the baro KF)

    // IMU data (ISM6HG256)
    val lowGX: Float? = null,                 // "lx" m/s²
    val lowGY: Float? = null,                 // "ly"
    val lowGZ: Float? = null,                 // "lz"
    val highGX: Float? = null,                // "hx"
    val highGY: Float? = null,                // "hy"
    val highGZ: Float? = null,                // "hz"
    val gyroX: Float? = null,                 // "gx" deg/s
    val gyroY: Float? = null,                 // "gy"
    val gyroZ: Float? = null,                 // "gz"

    // Attitude (FlightComputer onboard estimation)
    val rollCmd: Float? = null,               // "rcmd" Roll command deg (PID output)
    val q0: Float? = null,                    // Quaternion w (scalar-first, body-to-NED)
    val q1: Float? = null,                    // x
    val q2: Float? = null,                    // y
    val q3: Float? = null,                    // z

    // LoRa signal quality (base station only)
    val rssi: Float? = null,                  // dBm
    val snr: Float? = null,                   // dB
    // #150: hop-state surface — present only while hopping / after nid drops.
    val hopChannel: Int? = null,              // "hch"
    val netidDrops: Int? = null,              // "nidd"
    /**
     * "nidh": the network ID of the last frame the base station dropped, so
     * the dashboard can name it (2026-12-11 bench: a rocket on 153, the base
     * station on 240, and the app could only say "mismatch").  Sent beside
     * "nidd" only; absent from older firmware.  0 is a real ID here.
     */
    val netidHeard: Int? = null,              // "nidh"
    /**
     * "bscn": seconds left in the base station's noise scan (its boot scan,
     * or one asked for in Frequency Scan), rounded up.  The base station hears
     * no rocket while it scans; the dashboard says so and that it carries on
     * after the scan.  Absent when no scan runs.  iOS: `bs_scan_s`.
     */
    val bsScanS: Int? = null,                 // "bscn"
    /**
     * "szd" — LoRa frames dropped because the rocket and this base station
     * disagree about the protocol (#570, #838 item 4).  Sibling of [netidDrops]
     * and populated with the same recency window, but a different fault: nidd
     * means somebody else's traffic, szd means OUR rocket is unreadable because
     * the two were flashed from different builds.  Since #925 it also counts
     * frames whose LORA_PROTO_VERSION nibble is not ours, which is exactly the
     * mixed-fleet case the two-frame split created.
     *
     * The base station has emitted this since #570; neither app decoded it, so
     * the blackout it exists to explain stayed silent.
     */
    val sizeDrops: Int? = null,               // "szd"

    // Base station (base station only)
    val bsSoc: Float? = null,                 // "bsoc"
    val bsVoltage: Float? = null,             // "bvol"
    val bsCurrent: Float? = null,             // "bcur"
    // #714: the flight pack on the base station's charger jack, from its own
    // dividers — absent unless a pack is connected.
    val packVoltage: Float? = null,           // "pvol"
    val packCell1: Float? = null,             // "pc1"
    val packCell2: Float? = null,             // "pc2"
    // Seconds until the BS silence-timeout closes the active log; the BS omits
    // the key unless bsLoggingActive — null = no countdown.  (iOS UInt16?)
    val bsLogSilenceRemainingS: Int? = null,  // "slrm"

    // #390: rocket board→rocket mounting orientation relayed over LoRa flags2,
    // packed (mode << 5) | code.  null = not reported (pre-#390 firmware, FC
    // not up, or trimmed tail).
    val imuOrientPacked: Int? = null,         // "imo"

    // Packed flight-status bits ("fs") — bit layout must stay in sync with
    // TR_BLE_To_APP.cpp:buildTelemetryJSON.
    val flightStatusBits: Int = 0,
    // Packed pyro status ("ps"): b0 = global armed, then (cont, fired) pairs
    // for channels 1..4.  9 bits total.
    val pyroStatusBits: Int = 0,
    // #303 sensor health scorecard ("h"): 2 bits/item, shifts mirror
    // RocketComputerTypes.h SH_*_SHIFT.  0 = nothing reported → card hidden.
    val sensorHealth: Int = 0,
    // The GNSS board's own IMU ("gi"): a plain integer with the SensorHealth
    // values (0 not applicable, 1 OK, 2 degraded, 3 bad), NOT part of "h".  The
    // out computer sends it while the flight computer reports it, and a base
    // station relays it from the LoRa slow frame, so on a base-station link it
    // updates every 3 s.  It is absent from older firmware and from a v5 rocket
    // or base station, so null means "not applicable", never "fine".  Advisory
    // only, like Mag.  iOS `gnss_imu_state`.
    val gnssImuState: Int? = null,            // "gi"
    // Why that dot is amber or red ("gw"): one FCS_GNSS_IMU_WHY_* code from the
    // flight computer's FC_STATUS v4 (RocketComputerTypes.h), which the out
    // computer sends only while "gi" is 2 or 3.  Absent from older firmware
    // and on a base-station link (LoRa carries the colour only), so null shows
    // the colour's own line, as does a code this build does not know (13+).
    // iOS `gnss_imu_why`.
    val gnssImuWhy: Int? = null,              // "gw"
    // #1755: on AUTO board-to-rocket mounting, whether a still moment on the
    // pad confirmed the frame lately ("mo"): a plain integer with the
    // SensorHealth values (0 not applicable, 1 OK: a window in the last 30 s,
    // 2 degraded: none), NOT part of "h".  0 or absent on a manual mounting
    // code, off the pad (anything but READY and PRELAUNCH), from older firmware
    // on either board, and from an older base station, so null means "not
    // applicable", never "fine".  On a base-station link it updates every 3 s.
    // Degraded holds "Ready to fly" to amber, never red.  iOS `mount_state`.
    val mountState: Int? = null,              // "mo"
    // The rocket's LoRa region code: on the rocket's own telemetry, and on a
    // base station's relay from the rocket's v7 slow frames (every 3 s).
    // Absent (null) when 0: no region, or a rocket from before regions.
    // iOS `lora_region`.
    val loraRegion: Int? = null,              // "lrg"

    // Source rocket identity (base station relay only, null for direct BLE)
    val sourceRocketId: Int? = null,          // "rid"
    val sourceUnitName: String? = null,       // "run"
    /**
     * Base station: which BOARD is on this board ID ("rui"): the hardware ID
     * its name beacon carries, as My Devices keys the board. Three cases,
     * read by `KnownDeviceStore.rocketIn`: the ID; "" = the base station
     * cannot say right now (no beacon yet on this contact, or the board's
     * frame counter restarted since); null = the key was not sent (a base
     * station or a board from before it), and the board ID and the name are
     * all there is. iOS `source_unit_id`.
     */
    val sourceUnitId: String? = null,         // "rui"
    /**
     * Base station: two rockets appear to share this rocket ID ("dup", 1 =
     * suspected; omitted when clear). Any nonzero value counts — it gates
     * pyro commands, so an unexpected value fails toward blocking. iOS
     * `duplicate_id` (#1650).
     */
    val duplicateId: Int? = null,             // "dup"

    // Telemetry freshness (#95): missing "ds" → LIVE (older firmware).
    val dataStatus: DataStatus = DataStatus.LIVE,
    val dataAgeMs: Long = 0,                  // "age" u32, only meaningful when STALE

    // #282: the firmware set "tr" (1 or 2) — frame trimmed to fit the BLE MTU
    // window; frame is valid, low-priority tail fields absent by design.
    val fieldsTrimmed: Boolean = false,

    // Which trim. "tr":1 = a Tier 1 field (state, flags, position, altitude,
    // battery) was left out, or firmware older than "tr":2, which sends 1 for
    // every trim. "tr":2 = Tier 1 arrived whole and only attitude, IMU detail
    // or diagnostics were left out: a base station's relay of a rocket with a
    // fix trims like that on every frame. Only this one drives the trim
    // advisory ([TrimAdvisory]). iOS twin: `tier1_trimmed`.
    val tier1Trimmed: Boolean = false,
    /**
     * "fs" and "nsat" were in the frame.  The firmware sends both on every
     * frame they fit in, so absent they did not fit: the flags then read
     * clear and the count 0, and neither is the rocket's word.  Asked only of
     * a frame marked "tr":1, where the pre-flight checklist judges a value by
     * whether its own key came (PreflightChecklist.autoStatus): firmware from
     * before "tr":2 marks every trim 1, with Tier 1 whole.
     */
    val flagsReceived: Boolean = false,
    val numSatsReceived: Boolean = false,
) {
    /**
     * iOS `socDisplay` twin.  Clamped to 0..100 for display only — the stored
     * value and the CSV keep whatever came off the wire.  SOC is packed as an
     * i16 spanning -25..125% for headroom, so an exact 0% round-trips to
     * -0.00077 and "%.1f%%" prints it as "-0.0%", which is what a rocket
     * running off USB shows on every line.  Em dash for absent, as elsewhere
     * on this dashboard (iOS says "N/A" here).
     */
    /**
     * #1071: lat/lon for display, or "N/A" when there is no fix. iOS twin:
     * `TelemetryData.coordinatesDisplay`.
     *
     * The dashboard used to format this inline with `latitude ?: 0.0`, which
     * printed `0.000000, 0.000000` in the same six-decimal monospace a real
     * position uses — a null island off the Gulf of Guinea, rendered as a
     * measurement. Null is the NORMAL state here, not an error: the emitters
     * skip `lat`/`lon` entirely when the value is NaN, and every source sets
     * NaN with no fix, so an absent key is what "no fix yet" looks like on the
     * wire.
     *
     * Em dash is this dashboard's convention for absent elsewhere, but iOS says
     * "N/A" for these two specifically and a coordinate pair is exactly where
     * the platforms must not disagree — so this is the one place Android
     * follows iOS's wording rather than its own.
     */
    public val coordinatesDisplay: String
        get() {
            val la = latitude
            val lo = longitude
            return if (la != null && lo != null) {
                String.format(java.util.Locale.ROOT, "%.6f, %.6f", la, lo)
            } else {
                "N/A"
            }
        }

    /** The satellites a receiver tracks and its strongest signal, from "gt". */
    public data class GnssTracking(val sats: Int, val strongestDbHz: Int)

    /**
     * The satellites the receiver tracks and its strongest signal (dB-Hz),
     * from "gt"; null without it. A low byte of 255 is the firmware's "no
     * count" (it sends no key then), and anything outside 16 bits is not the
     * word: both read as absent. iOS twin: `gnssTracking`.
     */
    public val gnssTracking: GnssTracking?
        get() {
            val word = gnssTrack ?: return null
            if (word !in 0..0xFFFF || (word and 0xFF) == 0xFF) return null
            return GnssTracking(sats = word and 0xFF, strongestDbHz = word shr 8)
        }

    /**
     * The satellite count with what the receiver tracks beside it: "0 in the
     * fix, 7 tracked, strongest 42 dB-Hz"; with nothing tracked there is no
     * strongest signal, "0 in the fix, 0 tracked". Null without "gt": the
     * count shows alone. Shown under the GPS row and read by [satsNoFixText].
     * iOS twin: `gnssTrackingLine`, word for word.
     */
    public val gnssTrackingLine: String?
        get() {
            val tracking = gnssTracking ?: return null
            val counts = "$numSats in the fix, ${tracking.sats} tracked"
            return if (tracking.sats > 0) "$counts, strongest ${tracking.strongestDbHz} dB-Hz" else counts
        }

    /**
     * The satellites for a "no fix yet" line (the preflight checklist):
     * [gnssTrackingLine] where the rocket sends "gt", the count alone
     * ("0 sats") where it does not. iOS twin: `satsNoFixText`.
     */
    public val satsNoFixText: String
        get() = gnssTrackingLine ?: "$numSats sats"

    /**
     * #714: the flight pack on the base station's charger jack, as one line
     * under the Base Stn row — the pack, the two cells, and how far apart
     * they are once that is worth saying. Null when no pack is connected.
     * iOS renders the identical string.
     */
    public val packDisplay: String?
        get() {
            val pack = packVoltage ?: return null
            val sb = StringBuilder(String.format(java.util.Locale.ROOT, "Flight pack %.2f V", pack))
            val c1 = packCell1
            val c2 = packCell2
            if (c1 != null && c2 != null) {
                sb.append(String.format(java.util.Locale.ROOT, " · cells %.2f / %.2f V", c1, c2))
                val delta = abs(c1 - c2)
                if (delta > PACK_CELL_DELTA_NOTE_V) {
                    sb.append(String.format(java.util.Locale.ROOT, " · differ by %.2f V", delta))
                }
            }
            return sb.toString()
        }

    /** The base station's own pack, same formatting rules as [socDisplay]. */
    public val bsSocDisplay: String
        get() = bsSoc?.let {
            String.format(java.util.Locale.ROOT, "%.1f%%", it.coerceIn(0f, 100f) + 0f)
        } ?: "—"

    public val socDisplay: String
        get() = soc?.let {
            // The `+ 0f` is what actually kills "-0.0%", and it is not
            // redundant with coerceIn: the OC prints SOC to one decimal, so an
            // exact 0% arrives as the literal -0.0, and -0.0 == 0.0 means
            // coerceIn considers it already in range and hands it back
            // untouched.  Adding positive zero is the IEEE way to drop the
            // sign.  coerceIn still earns its place for a genuinely
            // out-of-range value.
            String.format(java.util.Locale.ROOT, "%.1f%%", it.coerceIn(0f, 100f) + 0f)
        } ?: lifepo4Charge ?: "—"

    /** The Charge reading of a LiFePO4 pack, which has no percentage. */
    private val lifepo4Charge: String? get() = BatteryText.charge(batteryCode, voltage, battHealth)

    /** What this frame says of the pack's type. */
    public val batteryCode: BatteryCode get() = BatteryCode.of(batteryTypeCode) ?: BatteryCode.PERCENT

    /** Neither a percentage nor, for a LiFePO4 pack, a voltage to judge it by. */
    public val chargeUnknown: Boolean get() = if (batteryCode == BatteryCode.PERCENT) soc == null else voltage == null

    // ── Telemetry freshness (#95) ─────────────────────────────────────────
    public enum class DataStatus(public val raw: Int) {
        LIVE(0), STALE(1), SYNCING(2);

        public companion object {
            /** Unknown raw values read as LIVE, mirroring iOS `?? .live`. */
            public fun fromRaw(raw: Int): DataStatus =
                entries.firstOrNull { it.raw == raw } ?: LIVE
        }
    }

    // ── Quaternion-derived attitude (not sent over BLE) ───────────────────
    // Guard: reject malformed quaternions (e.g. all zeros from uninitialized
    // EKF) via the norm window.  All-Float math, matching Swift.

    public val roll: Float?
        get() {
            val w = q0 ?: return null; val x = q1 ?: return null
            val y = q2 ?: return null; val z = q3 ?: return null
            val norm = w * w + x * x + y * y + z * z
            if (!(norm > 0.1f && norm < 2.0f)) return null
            // Body-Z roll, matching the FC roll controller
            // (actual_roll_deg = -atan2(z_east, z_north)); well-defined when
            // vertical, unlike ZYX-Euler roll which gimbal-locks near ±90° pitch.
            val zNorth = 2.0f * (x * z + w * y)
            val zEast = 2.0f * (y * z - w * x)
            return -atan2(zEast, zNorth) * 180.0f / PI.toFloat()
        }

    public val pitch: Float?
        get() {
            val w = q0 ?: return null; val x = q1 ?: return null
            val y = q2 ?: return null; val z = q3 ?: return null
            val norm = w * w + x * x + y * y + z * z
            if (!(norm > 0.1f && norm < 2.0f)) return null
            val sinp = 2.0f * (w * y - z * x)
            if (abs(sinp) >= 1.0f) return 90.0f.withSign(sinp)
            return asin(sinp) * 180.0f / PI.toFloat()
        }

    public val yaw: Float?
        get() {
            val w = q0 ?: return null; val x = q1 ?: return null
            val y = q2 ?: return null; val z = q3 ?: return null
            val norm = w * w + x * x + y * y + z * z
            if (!(norm > 0.1f && norm < 2.0f)) return null
            val siny = 2.0f * (w * z + x * y)
            val cosy = 1.0f - 2.0f * (y * y + z * z)
            return atan2(siny, cosy) * 180.0f / PI.toFloat()
        }

    // ── Flight-status bitfield ("fs", #138 MTU pack) ──────────────────────
    public val launchFlag: Boolean get() = (flightStatusBits and 0x01) != 0
    public val velApo: Boolean get() = (flightStatusBits and 0x02) != 0
    public val altApo: Boolean get() = (flightStatusBits and 0x04) != 0
    public val landedFlag: Boolean get() = (flightStatusBits and 0x08) != 0
    public val pwrPinOn: Boolean get() = (flightStatusBits and 0x10) != 0
    public val cameraRecording: Boolean get() = (flightStatusBits and 0x20) != 0
    public val loggingActive: Boolean get() = (flightStatusBits and 0x40) != 0
    public val bsLoggingActive: Boolean get() = (flightStatusBits and 0x80) != 0
    // #393: simulated flight in progress (NSF_SIM_ACTIVE → fs bit 8).
    public val simActive: Boolean get() = (flightStatusBits and 0x100) != 0
    // #191: motor burnout detected (fs bit 9) — gates ascent landing prediction.
    public val burnoutFlag: Boolean get() = (flightStatusBits and 0x200) != 0

    // #968: LATCHED "this flight is past apogee" (fs bit 10).
    //
    // [altApo] and [velApo] above are LIVE VOTES, not phase latches: the FC
    // builds them from a leaky counter whose baro test requires
    // `alt_est > 15.0f`, so both CLEAR below ~15 m AGL and every consumer that
    // read them as "we are past apogee" silently flipped back to "pre-apogee"
    // for the last seconds of every flight (measured: 130.96 s -> 138.84 s on
    // the 2026-08-27 sim flight).  That is what let a stale burnout be
    // announced just before landing (#964), and the same clearing caused #235.
    //
    // The firmware HAS a latched master vote (NSF2_MASTER_APOGEE) but does not
    // put it on the wire, and there is no room to add it: LoRa `flags_state`
    // is fully allocated and `num_sats` has only 6 bits left against a real
    // 0-40 range.  So the app latches it itself (DeviceSession.onTelemetry),
    // into the bit position the firmware would use — if a future protocol
    // version does send it, this reads through unchanged.
    public val pastApogee: Boolean get() = (flightStatusBits and PAST_APOGEE_BIT) != 0

    /**
     * Why the flight computer started its navigation filter without GNSS: its
     * FCS_NO_GNSS_WHY_* code (RocketComputerTypes.h), in fs bits 11-12.
     */
    public enum class NoGnssReason(
        public val raw: Int,
        /**
         * For the banner and the checklist.  A fix can still come once the
         * filter has started without one, and in flight it is held out, so of
         * [NO_FIX] this says only how it started.
         */
        public val text: String,
    ) {
        /**
         * The receiver does not answer: it failed its bring-up, or it has sent
         * nothing for 30 s.  The only one that means a faulty or unplugged module.
         */
        NO_ANSWER(1, "The GNSS module does not answer"),

        /** The receiver answers and has given no usable fix. */
        NO_FIX(2, "There was no GNSS fix in time"),

        /**
         * The flight computer left the receiver out of this boot (after a crash
         * restart), or its image only logs it.  Says nothing about the module.
         */
        LEFT_OUT(3, "The flight computer started without its GNSS module"),
    }

    /**
     * The reason behind [gnssAbsentMode], or null: not in that mode, or the
     * rocket does not say (firmware from before it on any board of the link, or
     * not known yet).  Null in that mode is not "the module is fine".  It can
     * come later than the mode itself: up to 3 s on a base-station link (the
     * LoRa slow frame), a fraction of a second on a direct one.  It can also
     * change while the mode lasts, when the receiver goes silent or starts to
     * answer.  iOS twin: `noGnssReason`.
     */
    public val noGnssReason: NoGnssReason?
        get() {
            if (!gnssAbsentMode) return null
            val raw = (flightStatusBits shr 11) and 0x3
            return NoGnssReason.entries.firstOrNull { it.raw == raw }
        }

    /**
     * The board switched its flight computer on by itself, from a flight that
     * never ended cleanly.  A direct link only, like the next (#2157 T03-S8).
     */
    public val selfPowered: Boolean get() = (flightStatusBits and 0x2000) != 0

    /**
     * It took a flight up again after a restart, and that flight goes on: the
     * one command 69 can end.
     */
    public val restoredFlight: Boolean get() = (flightStatusBits and 0x4000) != 0

    // ── Pyro status bitfield ("ps") ───────────────────────────────────────
    public val pyroArmed: Boolean get() = (pyroStatusBits and 0x001) != 0
    public val pyro1Cont: Boolean get() = (pyroStatusBits and 0x002) != 0
    public val pyro1Fired: Boolean get() = (pyroStatusBits and 0x004) != 0
    public val pyro2Cont: Boolean get() = (pyroStatusBits and 0x008) != 0
    public val pyro2Fired: Boolean get() = (pyroStatusBits and 0x010) != 0
    public val pyro3Cont: Boolean get() = (pyroStatusBits and 0x020) != 0
    public val pyro3Fired: Boolean get() = (pyroStatusBits and 0x040) != 0
    public val pyro4Cont: Boolean get() = (pyroStatusBits and 0x080) != 0
    public val pyro4Fired: Boolean get() = (pyroStatusBits and 0x100) != 0

    public fun pyroCont(channel: Int): Boolean = when (channel) {
        1 -> pyro1Cont; 2 -> pyro2Cont; 3 -> pyro3Cont; 4 -> pyro4Cont
        else -> false
    }

    public fun pyroFired(channel: Int): Boolean = when (channel) {
        1 -> pyro1Fired; 2 -> pyro2Fired; 3 -> pyro3Fired; 4 -> pyro4Fired
        else -> false
    }

    // ── Sensor health scorecard (#303) ────────────────────────────────────
    public enum class SensorHealth(public val raw: Int) {
        NA(0), OK(1), DEGRADED(2), BAD(3);

        public val label: String
            get() = when (this) {
                NA -> "N/A"; OK -> "OK"; DEGRADED -> "DEGRADED"; BAD -> "BAD"
            }
    }

    private fun shState(shift: Int): SensorHealth {
        val raw = (sensorHealth shr shift) and 0x3
        return SensorHealth.entries.firstOrNull { it.raw == raw } ?: SensorHealth.NA
    }

    public val baroHealth: SensorHealth get() = shState(0)
    public val imuHealth: SensorHealth get() = shState(2)
    public val ekfHealth: SensorHealth get() = shState(4)   // init + isHealthy + covariance converged
    public val magHealth: SensorHealth get() = shState(6)   // advisory only — never gates go/no-go
    public val gnssHealth: SensorHealth get() = shState(8)
    public val battHealth: SensorHealth get() = shState(10)
    public val storageHealth: SensorHealth get() = shState(20)  // #281/#278: flight-log NAND

    // #557: GNSS-absent degraded flight (shift 22) — DISTINCT from gnssHealth
    // (fix health, shift 8).  BAD (0b11) = FC initialized the EKF on the
    // baro+IMU path: no absolute position, flight stabilization off.  It does not
    // say why: a dead/deaf module, or, since #1762, a working one that gave no
    // usable fix within 2 minutes of the start.  Never call it a missing module
    // (user, 2026-12-28).
    public val gnssAbsentMode: Boolean get() = shState(22) == SensorHealth.BAD

    /** The GNSS board's IMU ([gnssImuState]); absent or unknown values read NA. */
    public val gnssImuHealth: SensorHealth
        get() = SensorHealth.entries.firstOrNull { it.raw == gnssImuState } ?: SensorHealth.NA

    /**
     * The line under the health dots while the GNSS IMU dot is amber or red:
     * why, from [gnssImuWhy], or the colour's own line without it.  Null while
     * the dot is green or hidden.  The same sentence is the dot's TalkBack
     * state.  iOS twin: `gnssImuReasonLine`.
     */
    public val gnssImuReasonLine: String?
        get() = when (gnssImuHealth) {
            SensorHealth.DEGRADED, SensorHealth.BAD -> gnssImuHealthDetail(gnssImuHealth, gnssImuWhy)
            SensorHealth.OK, SensorHealth.NA -> null
        }

    /** #1755: the AUTO mounting's pad confirmation ([mountState]); absent or unknown values read NA. */
    public val mountHealth: SensorHealth
        get() = SensorHealth.entries.firstOrNull { it.raw == mountState } ?: SensorHealth.NA

    /** #1166: the one quiet advisory line for a hold-up cap that never charged, or null. */
    public val holdupAdvisoryText: String? get() = holdupAdvisoryText(holdupState)

    /** The pack is too high for the board: see the function of the same name. */
    public val batteryHighAdvisoryText: String?
        get() =
            // LiFePO4 on a board that does not start on one is BAD at any
            // voltage: only from 8.8 V can it be the refusal as well.
            if (batteryCode == BatteryCode.LIFEPO4_UNFIT && (voltage ?: 0f) < 8.8f) null
            else batteryHighAdvisoryText(battHealth, voltage, state)

    /**
     * What the color of the battery does not say, or cannot while the flight
     * computer is off.  [family]: the board's, where it is known.  Null:
     * nothing to add.
     */
    public fun batteryAdvisoryText(family: BoardFamily?): String? {
        val now = batteryHighAdvisoryText
            ?: BatteryText.advisory(batteryCode, voltage, battHealth, state, flightComputerOff = !pwrPinOn, family)
        return if (batterySlept) listOfNotNull(BatteryText.SLEPT, now).joinToString(" ") else now
    }

    /** What a base station last heard this rocket say of its charges, or null. */
    public val radioPyro: RadioPyroReport? get() = pyroRadioReport?.let(::RadioPyroReport)

    /**
     * #1553: see the function of the same name.  Over the radio only that there
     * was a trip is known, not how many or the current (#2157).
     */
    public val pyroFaultAdvisoryText: String?
        get() = pyroFaultAdvisoryText(
            pyroFaultTrips ?: if (radioPyro?.faultTrip == true) 1 else null, pyroFaultPeakA,
        )

    /** #1553: see [pyroOverlapAdvisoryText]. */
    public val pyroOverlapAdvisoryText: String? get() = pyroOverlapAdvisoryText(pyroOverlap)

    /** #412: see [modemAdvisoryText]. */
    public val modemAdvisoryText: String? get() = modemAdvisoryText(modemState)

    /** Channel 1..4; NA = not configured (and for out-of-range channels). */
    public fun pyroHealth(channel: Int): SensorHealth {
        if (channel !in 1..4) return SensorHealth.NA
        return shState(12 + (channel - 1) * 2)
    }

    /**
     * MEASURED continuity (SH_PYRO_MEAS_SHIFT, bits 24-30) — reported for every
     * channel whether or not it is configured for flight, unlike [pyroHealth],
     * which is config-gated because it feeds the go/no-go rollup. This is the
     * ground-test answer: NA = never tested this session, OK = continuity, BAD =
     * tested and open. Never DEGRADED.
     *
     * Returns null when the rocket predates the field (all four read NA), so
     * callers fall back to [pyroHealth] rather than showing "never tested"
     * forever against older firmware. iOS twin: pyroMeasuredContinuity.
     */
    public fun pyroMeasuredContinuity(channel: Int): SensorHealth? {
        if (channel !in 1..4) return null
        val anyReported = (1..4).any { shState(24 + (it - 1) * 2) != SensorHealth.NA }
        if (!anyReported) return null
        return shState(24 + (channel - 1) * 2)
    }

    public val hasSensorHealth: Boolean get() = sensorHealth != 0

    /** The base station flags this rocket ID as two rockets ([duplicateId]). */
    public val duplicateIdSuspected: Boolean get() = (duplicateId ?: 0) != 0

    /**
     * One row of the pre-launch health card (iOS SensorHealthRow; id = name).
     * [detail] is an optional plain-language line (the dot's TalkBack state).
     */
    public data class SensorHealthRow(
        val name: String,
        val state: SensorHealth,
        val detail: String? = null,
    )

    // Core sensors always shown; GNSS IMU, Mounting and Storage only when
    // reported; a pyro channel only when configured for the flight (state != NA),
    // and one grey "Pyro" stands for none of them (user, 2026-12-28).
    // What is most often wrong comes first; the IMU and the barometer almost
    // never are, so they are last (user, 2026-12-28). PadVerdict gives its
    // reasons in the same order.
    public val sensorHealthRows: List<SensorHealthRow>
        get() = buildList {
            for (ch in 1..4) {
                if (pyroHealth(ch) != SensorHealth.NA) add(SensorHealthRow("Pyro $ch", pyroHealth(ch)))
            }
            if (isEmpty()) add(SensorHealthRow("Pyro", SensorHealth.NA))
            add(SensorHealthRow("Battery", battHealth))
            if (storageHealth != SensorHealth.NA) add(SensorHealthRow("Storage", storageHealth))
            add(SensorHealthRow("GNSS", gnssHealth))
            add(SensorHealthRow("Mag", magHealth))
            add(SensorHealthRow("Nav", ekfHealth))
            if (mountHealth != SensorHealth.NA) {     // "mo": absent on a manual code, off the pad, or from older firmware / BS
                add(SensorHealthRow("Mounting", mountHealth, mountHealthDetail(mountHealth)))
            }
            if (gnssImuHealth != SensorHealth.NA) {   // "gi": absent from older firmware / a v5 rocket or BS
                add(SensorHealthRow("GNSS IMU", gnssImuHealth, gnssImuHealthDetail(gnssImuHealth, gnssImuWhy)))
            }
            add(SensorHealthRow("IMU", imuHealth))
            add(SensorHealthRow("Baro", baroHealth))
        }

    /** LiFePO4 is set, and the pack's voltage is too high for one. */
    public val isNotItsBatteryType: Boolean
        get() = battHealth == SensorHealth.DEGRADED && lifepo4Charge == BatteryText.CHECK_TYPE

    // ── Go/no-go rollup (#303) ────────────────────────────────────────────
    public enum class FlightReadiness {
        UNKNOWN, READY, CAUTION, CHECK_BATTERY_TYPE, NOT_READY, LANDED, LANDED_SIM, IN_FLIGHT;

        public val label: String
            get() = when (this) {
                UNKNOWN -> "Waiting for telemetry…"
                READY -> "Ready to fly"
                CAUTION -> "Not ready — check sensors"
                // LiFePO4 is set, and the pack's voltage is too high for one.
                CHECK_BATTERY_TYPE -> "Not ready: check battery type"
                NOT_READY -> "Do not fly"
                LANDED -> "Do not fly — LANDED: restart the flight computer to re-arm"
                LANDED_SIM -> "Do not fly — the sim's LANDED: press Stop on the SIM banner to re-arm"
                IN_FLIGHT -> "In flight"
            }
    }

    // Red = a hard fault waiting won't fix (baro/IMU/battery BAD, full/failing
    // flight-log store, or a configured pyro with no continuity).  Green needs
    // every required item OK — including EKF converged and a GNSS fix.  Mag and
    // the GNSS board's IMU ("gi") are advisory and never gate: neither is read
    // below.  Storage absent (NA, older firmware) is ignored, not red.  #1755:
    // an AUTO mounting not confirmed on the pad lately ("mo" degraded) holds
    // green back to amber but never turns it red: the frame is most often still
    // right, and the flight computer's thrust-axis check stands guard in the
    // boost.  NA (a manual code, off the pad, older firmware or BS) is ignored.
    // Amber = anything in between.
    // #1766: and only on the pad. A launch is armed in READY and PRELAUNCH; in
    // any other state the sensors say nothing about flying. LANDED above all:
    // the flight computer holds it (#317) until a power-cycle, or a flown-out
    // sim's ([simActive], NSF_SIM_ACTIVE) until its Stop, and a rocket launched
    // from it never enters INFLIGHT -- no deployment, no flight log. Its card
    // said "Ready to fly". INFLIGHT reads "In flight" (grey, no alarm); any
    // other state, a state the firmware could not name ("UNKNOWN" received)
    // included, reads "Do not fly". No state received yet: the sensors alone.
    public val flightReadiness: FlightReadiness
        get() {
            if (!hasSensorHealth) return FlightReadiness.UNKNOWN
            when {
                state == "READY" || state == "PRELAUNCH" -> {}
                state == "LANDED" -> return if (simActive) FlightReadiness.LANDED_SIM else FlightReadiness.LANDED
                state == "INFLIGHT" -> return FlightReadiness.IN_FLIGHT
                state == "UNKNOWN" && !stateReceived -> {}   // no state yet: the sensors alone
                else -> return FlightReadiness.NOT_READY
            }
            val hardFault =
                listOf(baroHealth, imuHealth, battHealth, storageHealth).contains(SensorHealth.BAD) ||
                    (1..4).any { pyroHealth(it) == SensorHealth.BAD }
            if (hardFault) return FlightReadiness.NOT_READY
            val mustBeOK = mutableListOf(baroHealth, imuHealth, battHealth, ekfHealth, gnssHealth)
            if (storageHealth != SensorHealth.NA) mustBeOK.add(storageHealth)  // #281/#278
            if (mountHealth != SensorHealth.NA) mustBeOK.add(mountHealth)      // #1755: amber at worst (not in hardFault)
            for (ch in 1..4) {
                if (pyroHealth(ch) != SensorHealth.NA) mustBeOK.add(pyroHealth(ch))
            }
            return when {
                mustBeOK.all { it == SensorHealth.OK } -> FlightReadiness.READY
                isNotItsBatteryType -> FlightReadiness.CHECK_BATTERY_TYPE
                else -> FlightReadiness.CAUTION
            }
        }

    // ── Logging indicator (#137) ──────────────────────────────────────────
    // Suppress only during the post-flight drain window (state == LANDED),
    // where loggingActive stays true while the end-flight queue drains (and
    // can stick if the drain wedges).  Trust the flag in every other state —
    // manual pre-flight bench logging from READY/PRELAUNCH is real, and a
    // stuck-true surviving a reset to READY is worth surfacing, not hiding.
    public val rocketLoggingActive: Boolean
        get() {
            if (state == "LANDED") return false
            return loggingActive
        }

    // ── Relayed IMU orientation (#390) ────────────────────────────────────
    // Wire layout mirrors LORA2_ORIENT_*: bits 0-4 = discrete code (31 =
    // auto-exact, no code), bits 5-6 = mode (1 default / 2 manual / 3 auto;
    // 0 never arrives — the BS omits "imo").

    public val relayedOrientationMode: IMUOrientationMode
        get() {
            val packed = imuOrientPacked ?: return IMUOrientationMode.UNKNOWN
            val code = packed and 0x1F
            return when ((packed shr 5) and 0x3) {
                1 -> IMUOrientationMode.DEFAULT_MOUNTING
                2 -> IMUOrientationMode.MANUAL
                3 -> if (code == 31) IMUOrientationMode.AUTO_EXACT else IMUOrientationMode.AUTO_SNAP
                else -> IMUOrientationMode.UNKNOWN
            }
        }

    public val relayedOrientationName: String
        get() {
            val packed = imuOrientPacked ?: return ""
            if (relayedOrientationMode == IMUOrientationMode.UNKNOWN) return ""
            val code = packed and 0x1F
            // Auto-exact carries no discrete code — name it so the IMU card's
            // line still renders (it gates on a non-empty name).
            return if (code < 24) b2rOrientationName(code) else "custom"
        }

    // ── FC boot progress ("bs"/"bt"/"bd") ─────────────────────────────────

    /** True while the OC is still reporting FC boot steps. */
    public val fcBooting: Boolean get() = fcBootStepRaw != null

    /** Null when the FC is not booting, or reports a step this build predates. */
    public val fcBootStep: FcBootStep? get() = fcBootStepRaw?.let(FcBootStep::fromRaw)

    /** Step name (generic for an unknown step); null when the FC is not booting. */
    public val fcBootStepLabel: String?
        get() = if (!fcBooting) null else fcBootStep?.label ?: FC_BOOT_UNKNOWN_LABEL

    /**
     * Degraded subsystems, in "bd" bit order; empty on the normal boot (iOS
     * FcBootProgress.degradedSubsystems).
     */
    public val fcBootDegradedSubsystems: List<String>
        get() = buildList {
            if ((fcBootDegraded and FCB_DEG_SENSORS) != 0) add("sensors")
            if ((fcBootDegraded and FCB_DEG_GNSS) != 0) add("GNSS")
            if ((fcBootDegraded and FCB_DEG_SERVOS) != 0) add("servos")
            if ((fcBootDegraded and FCB_DEG_NVS) != 0) add("saved settings")
        }

    /**
     * [dwellS] is the APP's own time on the current step, NOT [fcBootElapsedMs]:
     * "bt" is stamped when the step STARTS and then repeats unchanged in every
     * frame, so a wedged boot and a just-started one carry the same "bt" — only
     * the dwell separates them.  FcBootStep.COMPLETE is exempt: setup_fc() has
     * finished and the app is merely waiting for the first real NonSensorData.
     * So are RESCUE and NO_FLIGHT_LOOP, which stay put by design: "no
     * progress" would only tell the operator to keep waiting.
     */
    public fun fcBootStalled(dwellS: Int): Boolean =
        fcBooting && fcBootStep != FcBootStep.COMPLETE && !fcRescue && !fcNoFlightLoop &&
            dwellS >= fcBootStallAfterS(fcBootStep)

    /**
     * The FC is in rescue mode: it will not finish booting on its own, and a
     * flight computer firmware update is what it is waiting for.
     */
    public val fcRescue: Boolean get() = fcBootStep == FcBootStep.RESCUE

    /**
     * The FC finished starting but runs no flight loop, and nothing the app can
     * send will change that.
     */
    public val fcNoFlightLoop: Boolean get() = fcBootStep == FcBootStep.NO_FLIGHT_LOOP

    /**
     * The one secondary line under the state label (iOS twin: RocketStateView
     * bootLine over FcBootProgress.line).  Null means the FC is up and the
     * state label already tells the whole story.
     *
     * The other two returns both happen while that label reads INITIALIZATION,
     * which by itself is a lie of omission: rocket_state is zero for a rail
     * that is off, for a boot still in setup_fc(), and for a genuine
     * INITIALIZATION alike.  A boot step names the middle case; with no step at
     * all, the honest thing to say is that nothing has been heard from the FC —
     * never "initializing".
     *
     * [dwellS] defaults to 0 = "just seen", so a caller with no clock of its
     * own still gets the step and any degraded bits.
     */
    public fun fcBootStatusLine(dwellS: Int = 0): String? {
        val step = fcBootStepLabel
            ?: return if (state == "INITIALIZATION") FC_BOOT_SILENT_LABEL else null
        val parts = mutableListOf(step)
        if (fcBootStalled(dwellS)) {
            // FcBootStep.SENSORS covers GNSS bring-up too — sensor_collector
            // .begin() blocks to its ~35 s deadline when the module is dead —
            // so a boot parked there IS the dead-GNSS stall, and naming it is
            // the difference between "wait longer" and "check the receiver".
            parts.add(
                if (fcBootStep == FcBootStep.SENSORS) "no progress for ${dwellS}s, GNSS may be dead"
                else "no progress for ${dwellS}s"
            )
        }
        val degraded = fcBootDegradedSubsystems
        if (degraded.isNotEmpty()) parts.add("degraded: " + degraded.joinToString(", "))
        return parts.joinToString(" — ")
    }

    public companion object {
        /** #968: fs bit 10 — the app-latched "past apogee" phase. */
        public const val PAST_APOGEE_BIT: Int = 0x400


        /** Strict-field type mismatch → the whole frame is discarded. */
        private class FrameTypeMismatch : RuntimeException(null, null, false, false)

        /**
         * Parse + decode one telemetry notification.  Returns null on
         * malformed JSON, a non-object top level, or a strict-field type
         * mismatch — mirroring the iOS caller's try/catch-and-skip.
         */
        public fun decode(text: String): TelemetryData? = try {
            decode(Json.parseToJsonElement(text).jsonObject)
        } catch (_: Exception) {
            null
        }

        /** Decode a parsed frame; null on a strict-field type mismatch. */
        /** #714: cells further apart than this get a note on the pack line. */
        public const val PACK_CELL_DELTA_NOTE_V: Float = 0.10f

        public fun decode(json: JsonObject): TelemetryData? = try {
            decodeOrThrow(json).let {
                // As a base station from before the setting relays the type.
                val relayed = BatteryCode.ofSoc(it.soc?.toDouble())
                if (relayed == BatteryCode.PERCENT) it else it.copy(soc = null, batteryTypeCode = relayed.raw)
            }
        } catch (_: FrameTypeMismatch) {
            null
        }

        // #293/#571 tolerant integer read: JSON int, float (truncate toward
        // zero, like Swift Int(d)), or numeric string ("5", "3.9").  Garbage
        // (bool/object/array/non-numeric string) → null, NEVER a frame fail.
        // Swift's flexInt yields a 64-bit Int; the per-field UInt32/UInt16
        // clamps happen at the call sites, so keep the full Long here.
        private fun flexLong(json: JsonObject, key: String): Long? {
            val el = json[key] ?: return null
            if (el is JsonNull) return null
            val p = el as? JsonPrimitive ?: return null
            return if (p.isString) swiftNumericString(p.content) else jsonNumberToLong(p.content)
        }

        // Int-typed iOS fields are 64-bit; Kotlin Int is 32-bit.  Coerce into
        // Int range (values on this wire are far smaller; see NOTES).
        private fun flexInt(json: JsonObject, key: String): Int? =
            flexLong(json, key)?.coerceIn(Int.MIN_VALUE.toLong(), Int.MAX_VALUE.toLong())?.toInt()

        /** JSON number literal → Long, integral literals exact, floats truncated toward zero. */
        private fun jsonNumberToLong(content: String): Long? {
            content.toLongOrNull()?.let { return it }
            val d = content.toDoubleOrNull() ?: return null
            if (!d.isFinite()) return null
            return d.toLong()   // truncates toward zero, saturates at Long bounds
        }

        // Swift `Int(s) ?? Double(s).map { Int($0) }`.  Java's parseDouble is
        // MORE lenient than Swift Double(String) — it trims whitespace and
        // accepts f/F/d/D suffixes — so reject those to avoid being more
        // lenient than iOS.  NaN/inf strings are rejected instead of ported:
        // Swift Int(NaN) would trap (app crash) — we degrade the field.
        private fun swiftNumericString(s: String): Long? {
            s.toLongOrNull()?.let { return it }
            if (s.isEmpty() || s.trim() != s) return null
            if (s.last() in "fFdD") return null
            val d = s.toDoubleOrNull() ?: return null
            if (!d.isFinite()) return null
            return d.toLong()
        }

        // Strict reads — mirror Swift's throwing decodeIfPresent: absent or
        // JSON null → null; any type mismatch kills the WHOLE frame.

        private fun strictFloat(json: JsonObject, key: String): Float? {
            val el = json[key] ?: return null
            if (el is JsonNull) return null
            val p = el as? JsonPrimitive ?: throw FrameTypeMismatch()
            if (p.isString) throw FrameTypeMismatch()
            val d = p.content.toDoubleOrNull() ?: throw FrameTypeMismatch()  // true/false land here
            // Swift throws when a JSON number does not fit in Float.
            if (abs(d) > Float.MAX_VALUE.toDouble()) throw FrameTypeMismatch()
            return d.toFloat()
        }

        private fun strictDouble(json: JsonObject, key: String): Double? {
            val el = json[key] ?: return null
            if (el is JsonNull) return null
            val p = el as? JsonPrimitive ?: throw FrameTypeMismatch()
            if (p.isString) throw FrameTypeMismatch()
            return p.content.toDoubleOrNull() ?: throw FrameTypeMismatch()
        }

        private fun strictString(json: JsonObject, key: String): String? {
            val el = json[key] ?: return null
            if (el is JsonNull) return null
            val p = el as? JsonPrimitive ?: throw FrameTypeMismatch()
            if (!p.isString) throw FrameTypeMismatch()
            return p.content
        }

        /**
         * A string, or null when the key is absent or holds anything else:
         * never fails the frame (iOS `try? decodeIfPresent(String.self)`).
         */
        private fun lenientString(json: JsonObject, key: String): String? {
            val p = json[key] as? JsonPrimitive ?: return null
            return if (p.isString) p.content else null
        }

        private fun clampU32(v: Long): Long = v.coerceIn(0L, 0xFFFF_FFFFL)
        private fun clampU16(v: Long): Int = v.coerceIn(0L, 0xFFFFL).toInt()

        private fun decodeOrThrow(json: JsonObject): TelemetryData = TelemetryData(
            soc = strictFloat(json, "soc"),
            batteryTypeCode = flexInt(json, "btp"),
            batterySlept = flexInt(json, "slp") == 1,
            current = strictFloat(json, "cur"),
            camCurrent = strictFloat(json, "ccur"),      // #850
            servoCurrent = strictFloat(json, "scur"),    // #850
            scapVoltage = strictFloat(json, "scap"),     // #1166
            holdupState = flexInt(json, "hu"),           // #1166
            pyroFaultTrips = flexInt(json, "pft"),       // #1553
            pyroFaultPeakA = strictFloat(json, "pfa"),   // #1553
            pyroOverlap = flexInt(json, "pfo"),          // #1553
            pyroRadioReport = flexInt(json, "pr"),       // #2157: absent stays null, and 0 is a report
            modemFirmware = strictString(json, "mfw"),   // #412
            modemState = flexInt(json, "mst"),           // #412
            voltage = strictFloat(json, "vol"),
            latitude = strictDouble(json, "lat"),
            longitude = strictDouble(json, "lon"),
            // gdop: intentionally NOT decoded — absent from iOS CodingKeys.
            numSats = flexInt(json, "nsat") ?: 0,                       // #571
            numSatsReceived = flexInt(json, "nsat") != null,
            gnssHAccM = flexInt(json, "hacc"),                          // #552
            gnssTrack = flexInt(json, "gt"),                            // absent stays null: the count alone
            state = strictString(json, "st") ?: "UNKNOWN",
            stateReceived = strictString(json, "st") != null,
            fcBootStepRaw = flexInt(json, "bs"),
            fcBootElapsedMs = flexInt(json, "bt"),
            fcBootDegraded = flexInt(json, "bd") ?: 0,
            activeFile = strictString(json, "af") ?: "",
            rxKbs = strictFloat(json, "rxk"),
            wrKbs = strictFloat(json, "wrk"),
            framesRx = clampU32(flexLong(json, "frx") ?: 0),            // #571
            framesDrop = clampU32(flexLong(json, "fdr") ?: 0),          // #571
            flightId = flexLong(json, "fid")?.takeIf { it in 1L..65535L }?.toInt(),   // #2210
            maxAltM = strictFloat(json, "malt"),
            maxSpeedMps = strictFloat(json, "mspd"),
            pressureAlt = strictFloat(json, "palt"),
            altitudeRate = strictFloat(json, "arate"),
            gnssAlt = strictFloat(json, "galt"),
            lastFixLat = strictDouble(json, "fla"),
            lastFixLon = strictDouble(json, "flo"),
            lastFixAgeS = flexInt(json, "fag"),
            velE = strictFloat(json, "ve"),
            velN = strictFloat(json, "vn"),
            velU = strictFloat(json, "vu"),
            lowGX = strictFloat(json, "lx"),
            lowGY = strictFloat(json, "ly"),
            lowGZ = strictFloat(json, "lz"),
            highGX = strictFloat(json, "hx"),
            highGY = strictFloat(json, "hy"),
            highGZ = strictFloat(json, "hz"),
            gyroX = strictFloat(json, "gx"),
            gyroY = strictFloat(json, "gy"),
            gyroZ = strictFloat(json, "gz"),
            rollCmd = strictFloat(json, "rcmd"),
            q0 = strictFloat(json, "q0"),
            q1 = strictFloat(json, "q1"),
            q2 = strictFloat(json, "q2"),
            q3 = strictFloat(json, "q3"),
            rssi = strictFloat(json, "rssi"),
            snr = strictFloat(json, "snr"),
            hopChannel = flexInt(json, "hch"),                          // #571
            netidDrops = flexInt(json, "nidd"),                         // #571
            netidHeard = flexInt(json, "nidh"),
            bsScanS = flexInt(json, "bscn"),
            sizeDrops = flexInt(json, "szd"),                           // #838 item 4
            bsSoc = strictFloat(json, "bsoc"),
            bsVoltage = strictFloat(json, "bvol"),
            bsCurrent = strictFloat(json, "bcur"),
            packVoltage = strictFloat(json, "pvol"),                    // #714
            packCell1 = strictFloat(json, "pc1"),
            packCell2 = strictFloat(json, "pc2"),
            bsLogSilenceRemainingS = flexLong(json, "slrm")?.let(::clampU16),  // #571
            imuOrientPacked = flexInt(json, "imo"),          // #293: tolerant, like fs/ps
            flightStatusBits = flexInt(json, "fs") ?: 0,     // #293: tolerant
            flagsReceived = flexInt(json, "fs") != null,
            pyroStatusBits = flexInt(json, "ps") ?: 0,       // #293: tolerant
            sensorHealth = flexInt(json, "h") ?: 0,                     // #571
            gnssImuState = flexInt(json, "gi"),                         // absent stays null = NA
            gnssImuWhy = flexInt(json, "gw"),                           // absent stays null: the colour's own line
            mountState = flexInt(json, "mo"),                           // #1755: absent stays null = NA
            loraRegion = flexInt(json, "lrg"),                          // absent stays null: none reported
            sourceRocketId = flexInt(json, "rid"),           // #571: rid is the demux key
            sourceUnitName = strictString(json, "run"),
            sourceUnitId = lenientString(json, "rui"),       // off-type reads as not sent
            duplicateId = flexInt(json, "dup"),                         // #1650
            // #95: missing "ds" → LIVE (older firmware doesn't emit it);
            // unknown raw values also read as LIVE.
            dataStatus = DataStatus.fromRaw(flexInt(json, "ds") ?: 0),  // #571
            dataAgeMs = clampU32(flexLong(json, "age") ?: 0),           // #293: tolerant
            fieldsTrimmed = (flexInt(json, "tr") ?: 0) != 0,            // #282
            // 2 is the one value that says Tier 1 is whole; 1, or a value this
            // app predates, reads as the case the operator needs told about.
            tier1Trimmed = (flexInt(json, "tr") ?: 0).let { it != 0 && it != 2 },
        )
    }
}

/**
 * #850: format a high-side-switch load current (camera / servo) for display.
 *
 * Amps with 2 decimals at 1 A and above, whole milliamps below. The TPS22811
 * GIMON spread is +/-13%, so finer ABSOLUTE precision would be a fiction — but
 * that error is a stable per-board GAIN term, so relative movement is faithful,
 * and watching for a stalled servo depends on the latter.
 *
 * null renders as an em dash: the key was absent, meaning the board carries no
 * monitor. Never render that as 0 — "off" and "not measured" both sit at zero
 * and only one of them is something we observed.
 *
 * iOS twin: `TelemetryData.railAmpsDisplay(_:)`.
 */
/** #1166: the out computer's verdict on the hold-up supercap (telemetry key "hu"). */
public enum class HoldupState(public val code: Int) {
    CHARGING(1), CHARGED(2), NOT_CHARGING(3), NO_READING(4), NOT_FITTED(5);

    public companion object {
        public fun fromCode(code: Int?): HoldupState? = values().firstOrNull { it.code == code }
    }
}

/**
 * The one quiet advisory line, or null when there is nothing to say: a cap
 * that never charged speaks, and so does a sense that exists but does not
 * answer — a dead ADC must not be silence either.  Charging and charged stay
 * quiet.  iOS twin: `TelemetryData.holdupAdvisoryText`.
 */
/**
 * #412: the out computer's verdict on the LoRa daughterboard, as one quiet
 * line — or null when there is nothing to say.
 *
 * `up` is silent, and so is a null code, which means the board has no
 * daughterboard at all rather than that one is fine. The two faults are kept
 * apart because the fix differs: a mismatch is a reflash of the daughterboard,
 * an absent modem is a cable, a rail or a dead board. Either way the radio is
 * off, which is why this only ever arrives over the direct link.
 *
 * iOS twin: `TelemetryData.modemAdvisoryText`.
 */
public fun modemAdvisoryText(state: Int?): String? = when (state) {
    2 -> "Radio daughterboard not answering — no LoRa"
    3 -> "Radio daughterboard firmware mismatch — no LoRa"
    else -> null
}

/**
 * One plain sentence on what the GNSS IMU dot ("gi") means, or null when the
 * row is hidden (NA). Read out by TalkBack as the dot's state, and shown under
 * the dots while the dot is amber or red ([TelemetryData.gnssImuReasonLine]).
 *
 * Amber and red say why, from the flight computer's reason [why] ("gw"). With
 * no reason (older firmware, a base-station link) or one this build does not
 * know, they fall back to the colour's own line. The line follows the code,
 * not the colour: WATCH_ONLY is amber for its first 10 s, then red. Green has
 * one sentence whatever [why] says.
 *
 * iOS twin: `TelemetryData.gnssImuHealthDetail(_:why:)`; both apps show the
 * same strings.
 */
public fun gnssImuHealthDetail(state: TelemetryData.SensorHealth, why: Int? = null): String? = when (state) {
    TelemetryData.SensorHealth.OK -> "The GNSS board's IMU is fully aiding its tracking loops."
    TelemetryData.SensorHealth.DEGRADED ->
        why?.let { GNSS_IMU_WHY_LINES[it] } ?: "The GNSS board's IMU isn't fully aiding yet."
    TelemetryData.SensorHealth.BAD ->
        why?.let { GNSS_IMU_WHY_LINES[it] } ?: "The GNSS board's IMU isn't aiding."
    TelemetryData.SensorHealth.NA -> null
}

/**
 * One line per FCS_GNSS_IMU_WHY_* code (RocketComputerTypes.h). The codes are
 * append-only; 0 (none) and any code missing here get the colour's own line
 * in [gnssImuHealthDetail]. iOS twin: `gnssImuWhyLines`.
 */
private val GNSS_IMU_WHY_LINES: Map<Int, String> = mapOf(
    1 /* NO_WORD */ to "Waiting for the GNSS board to report on its IMU.",
    2 /* STARTING */ to "The GNSS board's IMU is starting.",
    3 /* NO_FIX */ to "The GNSS board's IMU starts aiding once the board has a fix.",
    4 /* SETTLING */ to "The GNSS board's IMU is getting ready to aid. Keep the rocket still.",
    5 /* NO_MOUNT */ to "The GNSS board doesn't know how it's mounted, so its IMU can't fully aid. Run Accelerometer Calibration in Settings.",
    6 /* NO_ATT */ to "The GNSS board's IMU aids the vertical only until the flight computer's attitude and heading are ready. Check the Nav and Mag dots.",
    7 /* MATCHING */ to "The GNSS board's IMU aids the vertical only while it checks the flight computer's attitude.",
    8 /* DISAGREE */ to "The GNSS board's mounting doesn't match the flight computer's attitude, so its IMU aids the vertical only. If the board moved, rerun Accelerometer Calibration.",
    9 /* IMU_OFF */ to "The GNSS board's IMU is off or didn't start, so it won't aid. Restart the flight computer; if the dot stays red, check the GNSS board's settings.",
    10 /* WATCH_ONLY */ to "The GNSS board's IMU runs but won't aid: its settings keep it out, or it failed its at-rest check. Keep the rocket still and restart the flight computer; if the dot stays red, check the GNSS board's settings.",
    11 /* PAD_CHECK */ to "The GNSS board's IMU failed its at-rest check, so it won't aid. Keep the rocket still and restart the flight computer; if the dot stays red, rerun Accelerometer Calibration before flying.",
    12 /* DROPPED */ to "The GNSS board stopped using its IMU when its data dropped out. If the dot stays red on the pad, restart the flight computer.",
)

/**
 * #1755: one plain sentence on what the Mounting dot ("mo") means, or null
 * when the row is hidden (NA). Read out by TalkBack as the dot's state.
 *
 * iOS twin: `TelemetryData.mountHealthDetail(_:)`.
 */
public fun mountHealthDetail(state: TelemetryData.SensorHealth): String? = when (state) {
    TelemetryData.SensorHealth.OK ->
        "The board found which way its nose points from a still moment on the pad in the last 30 s."
    TelemetryData.SensorHealth.DEGRADED, TelemetryData.SensorHealth.BAD ->
        "The AUTO mounting has not been confirmed by a still moment on the pad in the last 30 s:" +
            " let the rocket sit still on the rail, or set a manual mounting code."
    TelemetryData.SensorHealth.NA -> null
}

public fun holdupAdvisoryText(state: Int?): String? = when (HoldupState.fromCode(state)) {
    // One line for all three (user, 2026-12-30): what it means for the flight
    // and what to do is the same.  Not fitted (#1485): the sense line jumps
    // faster than a capacitor can move, so there is none, or an open joint.
    HoldupState.NOT_CHARGING, HoldupState.NO_READING, HoldupState.NOT_FITTED -> "Hold-up capacitor not detected"
    else -> null
}

/**
 * Why the battery is red when it is not low: the pack is too high for the
 * board. The Beetle takes a 2S pack only, and a 3S fits its connector; over
 * 9.0 V the out computer refuses fire tests until it is back under 8.8 V
 * (pack_overvoltage_policy.h). No key of its own: a battery is BAD either under
 * 7.0 V or for this, so the voltage says which. No figure either, because a
 * relayed voltage stops near 10 V. Quiet in flight, where nobody can change
 * the pack and the channels fire anyway.
 *
 * iOS twin: `TelemetryData.batteryHighAdvisoryText(battery:volts:state:)`.
 */
public fun batteryHighAdvisoryText(battery: TelemetryData.SensorHealth, volts: Float?, state: String): String? {
    if (battery != TelemetryData.SensorHealth.BAD || volts == null || !(volts > 8.0f)) return null
    if (state == "INFLIGHT") return null
    return "Battery voltage too high. Use a 2S pack."
}

/**
 * #1553: the out computer dropped arm consent for 250 ms because the pack went
 * over 30 A with consent up — a shorted e-match or harness mid-pulse.  Not
 * quiet: the channel that tripped it likely did not fire, and nothing else on
 * the phone says why.  null = no trip this boot.
 *
 * iOS twin: `TelemetryData.pyroFaultAdvisoryText`.
 */
public fun pyroFaultAdvisoryText(trips: Int?, peakA: Float?): String? {
    if (trips == null || trips <= 0) return null
    var head = if (trips == 1) "Pyro fault-current trip" else "Pyro fault-current trip ×$trips"
    if (peakA != null) {
        // 40.9 is the INA230's ceiling, not a measurement.
        head += if (peakA >= 40.9f) " — pack ≥ 40.9 A (clipped)"
                else String.format(java.util.Locale.US, " — pack %.1f A", peakA)
    }
    return head + ". A shorted e-match or harness likely kept that channel from firing." +
        " Inspect before flying."
}

/**
 * #1553: the live pyro config can fire more channels at once than the 30 A
 * trip covers (2), so a clean multi-channel event could trip and lose those
 * pulses.  ~9.6 A per e-match plus ~5 A of board.  Advisory only — the fix is
 * to stagger deployment triggers; an air start is never staggered (owner rule
 * 2026-12-02), so there the fix is two igniters at most.  Firmware from
 * 2026-12-02 on fires deployment channels one at a time and an air start's
 * together, and never sends "pfo", so this shows only for older firmware.
 *
 * iOS twin: `TelemetryData.pyroOverlapAdvisoryText`.
 */
public fun pyroOverlapAdvisoryText(channels: Int?): String? {
    if (channels == null || channels <= 2) return null
    val amps = Math.round(channels * 9.6 + 5)
    return "$channels pyro channels fire at once (~$amps A), over the 30 A fault trip," +
        " so some may not fire. Stagger deployment triggers." +
        " Never stagger an air start: light no more than two igniters at once."
}

public fun railAmpsDisplay(amps: Float?): String {
    if (amps == null) return "\u2014"
    return if (amps >= 1.0f) String.format(java.util.Locale.ROOT, "%.2f A", amps)
           else String.format(java.util.Locale.ROOT, "%.0f mA", amps * 1000f)
}
