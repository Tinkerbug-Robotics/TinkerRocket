package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.BoardFamily
import com.tinkerbug.tinkerrocket.protocol.Commands
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonArray
import kotlinx.serialization.json.JsonNull
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.JsonPrimitive
import kotlinx.serialization.json.buildJsonArray
import kotlinx.serialization.json.buildJsonObject
import kotlinx.serialization.json.put
import java.text.BreakIterator

/**
 * App-side registry of every physical device (rocket / base station) the app
 * has ever completed an identity readback with, keyed by the immutable
 * hardware unitID — a semantics-exact port of iOS `KnownDeviceStore.swift`
 * (#547).  Backs the "My Devices" management screen: names and network IDs
 * live ON the device (identity NVS, #150), so this registry is a cache of
 * the last readback plus a queue of edits made while the device was offline.
 * Pending edits are pushed on the next config_identity readback; the
 * firmware echoes a fresh readback after every identity-set command (cmds
 * 40/41/42), which folds device truth back into the record.
 *
 * Subsumes the legacy "knownDeviceIDs" UserDefaults array that only gated
 * the first-connect provisioning sheet — migrated once, then removed.
 */

/** Rocket / base-station discriminator (iOS BLEDeviceType, raw "R"/"B"/"?"). */
public enum class BleDeviceType(public val raw: String) {
    ROCKET("R"),
    BASE_STATION("B"),
    UNKNOWN("?");

    public companion object {
        public fun fromRaw(raw: String): BleDeviceType? = entries.firstOrNull { it.raw == raw }

        /**
         * Parse from BLE advertised name (e.g. "TR-R-Atlas" → ROCKET).
         *
         * Precedence at the scan site is: known-device registry match FIRST
         * (see [KnownDeviceStore.deviceTypeForAdvertisedName]), then the
         * TR-R-/TR-B- factory prefix, then the legacy substring heuristic.
         * Only factory-default names carry the prefix — a device renamed
         * through My Devices advertises its raw name and MUST come back
         * UNKNOWN here (the registry then recovers the type).  The scanner
         * must NEVER filter on this: the scan is service-UUID-gated (#547).
         *
         * Regression-pinned oddity, ported verbatim: the legacy substring
         * rules ("Base"/"BS" → base station, "Tinker" → rocket) misparse a
         * rocket named e.g. "SUBSONIC" as a base station ("BS" substring).
         * The registry hint outranks this at the scan site, so it only bites
         * fresh installs — do not "fix" it here without changing iOS too.
         */
        public fun fromName(name: String): BleDeviceType {
            if (name.startsWith("TR-R-")) return ROCKET
            if (name.startsWith("TR-B-")) return BASE_STATION
            // Legacy names
            if (name.contains("Base") || name.contains("BS")) return BASE_STATION
            if (name.contains("Tinker")) return ROCKET
            return UNKNOWN
        }
    }
}

/**
 * The three identity pushes + nothing else, so the store can be unit-tested
 * with a spy instead of a live BLE connection (same seam as the iOS
 * DeviceIdentityPusher protocol; the device session implements it).
 */
public interface DeviceIdentityPusher {
    public fun sendSetUnitName(name: String)
    public fun sendSetNetworkId(nid: Int)
    public fun sendSetRocketId(rid: Int)
}

/**
 * Persistence seam (iOS: UserDefaults).  [loadDevicesJson]/[saveDevicesJson]
 * carry the registry under the "knownDevices.v1" key; the legacy pair mirrors
 * the one-time "knownDeviceIDs" migration source.  The stored JSON schema is
 * IDENTICAL to the iOS Codable output — see [KnownDevice] — so a value synced
 * or restored across platforms round-trips.
 */
public interface KnownDeviceStorage {
    /** The JSON array previously passed to [saveDevicesJson], or null. */
    public fun loadDevicesJson(): String?

    public fun saveDevicesJson(json: String)

    /** The legacy "knownDeviceIDs" string array, or null when absent. */
    public fun loadLegacyKnownIds(): List<String>?

    public fun removeLegacyKnownIds()
}

/**
 * One physical device as last seen over BLE, plus queued offline edits.
 *
 * Stored-JSON schema (must stay byte-compatible with iOS JSONEncoder output
 * of the Swift struct): keys are the Swift property names — `unitID`, `name`,
 * `deviceType` (raw string "R"/"B"/"?"), `networkID`, `rocketID`,
 * `provisioned`, `lastSeen`, `pendingName`, `pendingNetworkID`,
 * `pendingRocketID`, `calibration`, and since #1676 `ocFirmware`,
 * `fcFirmware`, `ocBoard`, `fcBoard`, `firmwareSeen`; null optionals are
 * OMITTED.  `lastSeen` (and `firmwareSeen`) use the Swift
 * default Date encoding: a Double of seconds since the reference date
 * 2001-01-01T00:00:00Z (epochSeconds − 978307200).
 */
public data class KnownDevice(
    val unitID: String,             // immutable hardware id — the key
    val name: String = "",          // device's own unit_name at last readback
    val deviceType: BleDeviceType = BleDeviceType.UNKNOWN,
    val networkID: Int = 0,         // u8; last readback nid (0 = factory/unset)
    val rocketID: Int = 0,          // u8; rockets only; 0 = unset
    val provisioned: Boolean = false, // user finished (or skipped) first-connect setup
    /** Swift-Date seconds since 2001-01-01T00:00:00Z; see [REFERENCE_DATE_EPOCH_SECONDS]. */
    val lastSeenRefSeconds: Double? = null,

    // Edits queued while the device was offline; cleared when pushed.
    val pendingName: String? = null,
    val pendingNetworkID: Int? = null,
    val pendingRocketID: Int? = null,

    /**
     * #1629: what this board's flight computer holds for calibration, as last
     * read over Bluetooth; null = never read.  JSON key `calibration`, an
     * object of optional `mag`, `accel`, `gyro`, `highGAligned` (Bool) and
     * `readAt` (reference-date seconds), like iOS `BoardCalibration`.
     */
    val calibration: BoardCalibration? = null,

    /**
     * #1676: firmware and boards as last reported over Bluetooth, so a rocket
     * heard only through a base station can still say what it runs (iOS
     * `KnownDevice`). [ocFirmware] is the MCU that answers BLE (config_identity
     * "fw"): the out computer on a rocket, the base station itself on a base
     * station. The other three come from the out computer's fc_identity
     * relay. null = never reported.
     */
    val ocFirmware: String? = null,
    val fcFirmware: String? = null,
    val ocBoard: String? = null,
    val fcBoard: String? = null,
    /** When those four were last written (a Bluetooth link); Swift-Date seconds, like [lastSeenRefSeconds]. */
    val firmwareSeenRefSeconds: Double? = null,
) {
    public val id: String get() = unitID

    public val hasPendingChanges: Boolean
        get() = pendingName != null || pendingNetworkID != null || pendingRocketID != null

    // Target state for display: what the device will be once pending applies.
    public val effectiveName: String get() = pendingName ?: name
    public val effectiveNetworkID: Int get() = pendingNetworkID ?: networkID
    public val effectiveRocketID: Int get() = pendingRocketID ?: rocketID

    /**
     * Whether it is on another network than [id].  A record that was never
     * read ([KnownDeviceStore.keep]) does not say on which one the device is.
     */
    public fun isOffNetwork(id: Int): Boolean =
        effectiveNetworkID != id && (effectiveNetworkID != 0 || lastSeenRefSeconds != null)

    /**
     * Its name where it is listed: a board without one goes by its hardware ID
     * ([BoardText.boardName]).  Empty for another device that has none.
     */
    public val listName: String
        get() = if (deviceType == BleDeviceType.ROCKET) BoardText.boardName(effectiveName, unitID) else effectiveName

    /**
     * The flight computer's family, from what it last reported.  Null when it
     * has not been read since those fields existed, and for a base station:
     * its firmware carries a board suffix too, which names no flight computer.
     */
    public val boardFamily: BoardFamily?
        get() = if (deviceType == BleDeviceType.ROCKET) BoardFamily.of(fcBoard, ocBoard, fcFirmware, ocFirmware) else null

    /** [firmwareSeenRefSeconds] as Unix epoch milliseconds. */
    public val firmwareSeenEpochMillis: Long?
        get() = firmwareSeenRefSeconds?.let {
            ((it + REFERENCE_DATE_EPOCH_SECONDS) * 1000.0).toLong()
        }

    /** [lastSeenRefSeconds] converted to Unix epoch milliseconds, for display. */
    public val lastSeenEpochMillis: Long?
        get() = lastSeenRefSeconds?.let {
            ((it + REFERENCE_DATE_EPOCH_SECONDS) * 1000.0).toLong()
        }

    public companion object {
        /** Unix epoch seconds of the Swift Date reference date (2001-01-01T00:00:00Z). */
        public const val REFERENCE_DATE_EPOCH_SECONDS: Long = 978_307_200L
    }
}

/**
 * Rocket IDs a rocket will actually take: BLE cmd 42 silently refuses 0 (the
 * "unset" sentinel) and 255 (the uplink broadcast address), so an ID outside
 * this range is stored by the app and never reaches the rocket (#1650).
 */
public val VALID_ROCKET_IDS: IntRange = 1..254

public class KnownDeviceStore(
    private val storage: KnownDeviceStorage,
    private val nowEpochMillis: () -> Long = System::currentTimeMillis,
) {
    /** Rockets first, then base stations, each sorted by display name. */
    private val _devices = MutableStateFlow<List<KnownDevice>>(emptyList())
    public val devices: StateFlow<List<KnownDevice>> = _devices.asStateFlow()

    /** The stored registry could be read.  Without one, a missing record says nothing of the device. */
    private var wasRead = false

    init {
        load()
        migrateLegacyIfNeeded()
    }

    // MARK: - Lookup

    public fun device(unitID: String): KnownDevice? =
        _devices.value.firstOrNull { it.unitID == unitID }

    /** The registry could be read, and has no record of the device: it was forgotten, or never met. */
    public fun isForgotten(unitID: String): Boolean = wasRead && device(unitID) == null

    /**
     * The registry record for a board a base station relays as [rocketID] on
     * [networkID] (iOS `rocket(networkID:rocketID:name:relayedID:shared:)`).
     *
     * [relayedId] is the base station's word on which board that is
     * ([RelayedRocket.relayedUnitId], the hardware ID from the board's name
     * beacon), and it comes first:
     *
     * - **an ID**: the board with that hardware ID, whatever network, board ID
     *   or name My Devices last read from it (a board renumbered from another
     *   phone is still that board).  A board My Devices does not have is
     *   nobody's here: null, never the board that happens to be on the ID.
     * - **""** (it cannot say right now): the one board on the board ID, by its
     *   last REPORTED identity; with two, null.  The name is not asked: after
     *   a swap it is still the last board's.
     * - **null** (none sent: a base station or a board from before it): the
     *   board ID as above, and with two boards on it [name] (the relayed unit
     *   name) picks between them; with no name to go on, null rather than a
     *   guess.
     *
     * While the board ID looks [shared] by two boards in range, name and
     * hardware ID alternate between them about once a second, and what is
     * shown by them would flip.  Then neither is asked: the one board on the
     * board ID (the other in range is then somebody else's), and with two or
     * more, the likely pair, null.
     */
    public fun rocket(
        networkID: Int,
        rocketID: Int,
        name: String? = null,
        relayedId: String? = null,
        shared: Boolean = false,
    ): KnownDevice? = rocketIn(_devices.value, networkID, rocketID, name, relayedId, shared)

    /**
     * Gates the first-connect provisioning sheet.  Empty unitID reads as
     * provisioned so the sheet never pops before the identity readback.
     */
    public fun isProvisioned(unitID: String): Boolean {
        if (unitID.isEmpty()) return true
        return device(unitID)?.provisioned ?: false
    }

    // MARK: - Rocket IDs (three rockets, one base station; #1676)

    /**
     * Rocket IDs the OTHER known rockets on [networkID] hold (iOS
     * `rocketIDsInUse(networkID:excluding:)`): target values, so an ID queued
     * for a rocket that is offline counts as taken. Base stations carry no
     * rocket ID; a record of unknown type (pre-"dt" firmware) counts when it
     * has one.
     */
    public fun rocketIDsInUse(networkID: Int, excluding: String): Set<Int> =
        rocketIDsInUseIn(_devices.value, networkID, excluding)

    /**
     * Other known rockets on the same network with the same rocket ID as
     * [unitID] (iOS `rocketIDConflicts(for:)`): the base station cannot tell
     * them apart, and its transmit slots and the LoRa pyro test refuse that
     * ID. Target values, like the list. Two different IDs that ask for the
     * same transmit slot are not a conflict: the base station gives the
     * second one a free slot.
     */
    public fun sameRocketID(unitID: String): List<KnownDevice> =
        sameRocketIDIn(_devices.value, unitID)

    /**
     * Best-effort device type for a scan result, matched by advertised
     * name.  The firmware advertises the raw unit name, and renames happen
     * through this app, so a renamed device's adv name equals its record's
     * name.  null when there's no single unambiguous match (unknown name,
     * or two records sharing one).
     */
    public fun deviceTypeForAdvertisedName(name: String): BleDeviceType? {
        if (name.isEmpty()) return null
        val matches = _devices.value.filter {
            it.name == name && it.deviceType != BleDeviceType.UNKNOWN
        }
        if (matches.size != 1) return null
        return matches[0].deviceType
    }

    // MARK: - Readback intake

    /**
     * #1629: fold one calibration answer from the board into its record.
     * Each reply answers some of the fields, so only those change.
     */
    public fun deviceDidReportCalibration(unitID: String, reading: BoardCalibration) {
        if (unitID.isEmpty()) return
        withRecord(unitID) { rec ->
            rec.copy(calibration = (rec.calibration ?: BoardCalibration()).merged(reading))
        }
    }

    /**
     * Fold a config_identity readback into the registry, then push any
     * pending offline edits.  Pending fields are cleared at push time
     * (fire-and-forget): the firmware echoes a fresh readback after each
     * identity-set command, so the record converges on device truth, and
     * clearing first makes the echo pass a plain upsert — no re-push loop
     * even if the firmware rejects or clamps a value.
     */
    public fun deviceDidReportIdentity(
        unitID: String,
        name: String,
        deviceType: BleDeviceType,
        networkID: Int,
        rocketID: Int,
        pusher: DeviceIdentityPusher?,
        /** The readback's "fw" (#1676); null or empty (pre-#8 firmware) keeps what an earlier link said. */
        firmware: String? = null,
    ) {
        if (unitID.isEmpty()) return
        withRecord(unitID) { rec0 ->
            val now = nowEpochMillis() / 1000.0 - KnownDevice.REFERENCE_DATE_EPOCH_SECONDS
            var rec = rec0.copy(
                name = name,
                // Keep a previously learned type if this readback doesn't know
                // it (pre-"dt" firmware) — a device never changes species.
                deviceType = if (deviceType != BleDeviceType.UNKNOWN) deviceType else rec0.deviceType,
                networkID = networkID,
                rocketID = rocketID,
                lastSeenRefSeconds = now,
            )
            if (!firmware.isNullOrEmpty()) {
                rec = rec.copy(ocFirmware = firmware, firmwareSeenRefSeconds = now)
            }
            rec = applyPending(
                rec, readback = name,
                getPending = { it.pendingName },
                clearPending = { it.copy(pendingName = null) },
                setCurrent = { r, v -> r.copy(name = v) },
                push = pusher?.let { p -> { v: String -> p.sendSetUnitName(v) } },
            )
            rec = applyPending(
                rec, readback = networkID,
                getPending = { it.pendingNetworkID },
                clearPending = { it.copy(pendingNetworkID = null) },
                setCurrent = { r, v -> r.copy(networkID = v) },
                push = pusher?.let { p -> { v: Int -> p.sendSetNetworkId(v) } },
            )
            rec = applyPending(
                rec, readback = rocketID,
                getPending = { it.pendingRocketID },
                clearPending = { it.copy(pendingRocketID = null) },
                setCurrent = { r, v -> r.copy(rocketID = v) },
                push = pusher?.let { p -> { v: Int -> p.sendSetRocketId(v) } },
            )
            rec
        }
    }

    /**
     * Apply one queued offline edit against a fresh readback.  The queue is
     * cleared BEFORE pushing so the firmware's echo readback runs this as a
     * plain upsert — no re-push loop even if the device rejects or clamps
     * the value.  A queued value the device already has is just dropped.
     */
    private fun <V> applyPending(
        rec: KnownDevice,
        readback: V,
        getPending: (KnownDevice) -> V?,
        clearPending: (KnownDevice) -> KnownDevice,
        setCurrent: (KnownDevice, V) -> KnownDevice,
        push: ((V) -> Unit)?,
    ): KnownDevice {
        val queued = getPending(rec) ?: return rec
        var out = clearPending(rec)
        if (queued == readback) return out
        out = setCurrent(out, queued)
        push?.invoke(queued)
        return out
    }

    /**
     * #1676: fold an fc_identity readback (the out computer's relay of the
     * flight computer's version, plus both boards' provisioned revisions)
     * into the record (iOS `deviceDidReportFlightComputer`). Boards are
     * written as reported, null included ("unprovisioned" is a real answer);
     * a firmware version the OC could not read ("unknown", or empty) keeps
     * the last good one.
     */
    public fun deviceDidReportFlightComputer(
        unitID: String,
        fcFirmware: String,
        fcBoard: String?,
        ocBoard: String?,
    ) {
        if (unitID.isEmpty()) return
        withRecord(unitID) { rec ->
            rec.copy(
                fcFirmware = if (fcFirmware.isNotEmpty() && fcFirmware != "unknown") fcFirmware else rec.fcFirmware,
                fcBoard = fcBoard,
                ocBoard = ocBoard,
                firmwareSeenRefSeconds = nowEpochMillis() / 1000.0 - KnownDevice.REFERENCE_DATE_EPOCH_SECONDS,
            )
        }
    }

    /**
     * Called by the provisioning sheet on Save/Skip so the device stops
     * re-prompting.  Creates the record if the readback hasn't yet.
     */
    public fun markProvisioned(unitID: String) {
        if (unitID.isEmpty()) return
        withRecord(unitID) { it.copy(provisioned = true) }
    }

    /**
     * A record for each of these flight computers, which are in rockets, when no
     * registry could be read.  The one that is written next would otherwise say
     * of all but the first that connects that they were forgotten ([isForgotten]).
     */
    public fun keep(unitIDs: Collection<String>) {
        if (wasRead) return
        for (id in unitIDs) withRecord(id) { it.copy(deviceType = BleDeviceType.ROCKET, provisioned = true) }
    }

    /**
     * Write the registry again: the phone may have had no room for it.  Not an
     * empty one over one that could not be read: every board would be forgotten.
     */
    public fun saveAgain() {
        if (wasRead || _devices.value.isNotEmpty()) persist()
    }

    // MARK: - Edits (push now when connected, queue when offline)

    /**
     * Rename.  With a live pusher the new name is sent immediately and the
     * record updated optimistically (the firmware's readback echo confirms);
     * offline it's queued for the next connect.  Clamped to the firmware's
     * 20-byte payload limit so the device can never silently reject it.
     */
    public fun setName(newName: String, unitID: String, pusher: DeviceIdentityPusher?) {
        val clamped = Commands.utf8Clamped(newName.trim(), maxBytes = 20)
        if (clamped.isEmpty() || unitID.isEmpty()) return
        applyEdit(
            clamped, unitID,
            getCurrent = { it.name },
            setCurrent = { r, v -> r.copy(name = v) },
            setPending = { r, v -> r.copy(pendingName = v) },
            push = pusher?.let { p -> { v: String -> p.sendSetUnitName(v) } },
        )
    }

    public fun setNetworkId(nid: Int, unitID: String, pusher: DeviceIdentityPusher?) {
        // 0 is the unset sentinel (#150); u8 range mirrors the iOS UInt8 type.
        if (nid !in 1..255 || unitID.isEmpty()) return
        applyEdit(
            nid, unitID,
            getCurrent = { it.networkID },
            setCurrent = { r, v -> r.copy(networkID = v) },
            setPending = { r, v -> r.copy(pendingNetworkID = v) },
            push = pusher?.let { p -> { v: Int -> p.sendSetNetworkId(v) } },
        )
    }

    public fun setRocketId(rid: Int, unitID: String, pusher: DeviceIdentityPusher?) {
        if (rid !in VALID_ROCKET_IDS || unitID.isEmpty()) return   // firmware rejects 0/255
        applyEdit(
            rid, unitID,
            getCurrent = { it.rocketID },
            setCurrent = { r, v -> r.copy(rocketID = v) },
            setPending = { r, v -> r.copy(pendingRocketID = v) },
            push = pusher?.let { p -> { v: Int -> p.sendSetRocketId(v) } },
        )
    }

    /**
     * Shared push-now-vs-queue tail for the setters above.  Connected:
     * push + optimistic record update + clear any stale queue.  Offline:
     * queue the target, where queueing the device's current value just
     * clears the queue (a changed-my-mind no-op).
     */
    private fun <V> applyEdit(
        value: V,
        unitID: String,
        getCurrent: (KnownDevice) -> V,
        setCurrent: (KnownDevice, V) -> KnownDevice,
        setPending: (KnownDevice, V?) -> KnownDevice,
        push: ((V) -> Unit)?,
    ) {
        withRecord(unitID) { rec ->
            if (push != null) {
                push(value)
                setPending(setCurrent(rec, value), null)
            } else {
                setPending(rec, if (value == getCurrent(rec)) null else value)
            }
        }
    }

    /** Drop all queued offline edits without touching the device. */
    public fun clearPending(unitID: String) {
        if (device(unitID)?.hasPendingChanges != true) return
        withRecord(unitID) {
            it.copy(pendingName = null, pendingNetworkID = null, pendingRocketID = null)
        }
    }

    /**
     * Drop the record entirely.  The device is treated as brand new on its
     * next connect (provisioning sheet pops again).
     */
    public fun forget(unitID: String) {
        _devices.value = _devices.value.filterNot { it.unitID == unitID }
        persist()
    }

    // MARK: - Record plumbing

    /** Get-or-create the record, transform it, then sort + persist + publish. */
    private fun withRecord(unitID: String, mutate: (KnownDevice) -> KnownDevice) {
        val rec = mutate(device(unitID) ?: KnownDevice(unitID = unitID))
        val rest = _devices.value.filterNot { it.unitID == unitID }
        _devices.value = sorted(rest + rec)
        persist()
    }

    private fun rank(t: BleDeviceType): Int = when (t) {
        BleDeviceType.ROCKET -> 0
        BleDeviceType.BASE_STATION -> 1
        BleDeviceType.UNKNOWN -> 2
    }

    // iOS uses localizedCaseInsensitiveCompare (locale collation); plain
    // case-insensitive ordering here — see docs/android-parity-ledger.md.
    private fun sorted(list: List<KnownDevice>): List<KnownDevice> =
        list.sortedWith(
            compareBy<KnownDevice> { rank(it.deviceType) }
                .thenBy(String.CASE_INSENSITIVE_ORDER) { it.effectiveName }
                .thenBy { it.unitID },
        )

    // MARK: - Persistence

    // iOS: JSONDecoder over the "knownDevices.v1" blob, wrapped in try? — ANY
    // malformed record (bad type on a strict field, missing unitID) discards
    // the WHOLE load, leaving an empty registry.  deviceType alone is
    // decoded tolerantly ((try? …) ?? .unknown).  Mirrored exactly.
    private fun load() {
        val text = storage.loadDevicesJson() ?: return
        val decoded = try {
            val arr = Json.parseToJsonElement(text) as? JsonArray ?: return
            arr.map { el -> decodeRecord(el as? JsonObject ?: throw MalformedRecord()) }
        } catch (_: Exception) {
            return
        }
        _devices.value = sorted(decoded)
        wasRead = true
    }

    private class MalformedRecord : RuntimeException(null, null, false, false)

    private fun decodeRecord(obj: JsonObject): KnownDevice = KnownDevice(
        unitID = reqString(obj, "unitID"),
        name = optString(obj, "name") ?: "",
        // Tolerate additive schema changes: unknown/garbage deviceType raw
        // degrades to UNKNOWN instead of failing the load.
        deviceType = tolerantDeviceType(obj),
        networkID = optU8(obj, "networkID") ?: 0,
        rocketID = optU8(obj, "rocketID") ?: 0,
        provisioned = optBool(obj, "provisioned") ?: false,
        lastSeenRefSeconds = optDouble(obj, "lastSeen"),
        pendingName = optString(obj, "pendingName"),
        pendingNetworkID = optU8(obj, "pendingNetworkID"),
        pendingRocketID = optU8(obj, "pendingRocketID"),
        calibration = decodeCalibration(obj["calibration"]),
        ocFirmware = optString(obj, "ocFirmware"),
        fcFirmware = optString(obj, "fcFirmware"),
        ocBoard = optString(obj, "ocBoard"),
        fcBoard = optString(obj, "fcBoard"),
        firmwareSeenRefSeconds = optDouble(obj, "firmwareSeen"),
    )

    /** Tolerant: a calibration this app cannot read is dropped, never the record. */
    private fun decodeCalibration(el: kotlinx.serialization.json.JsonElement?): BoardCalibration? {
        val obj = el as? JsonObject ?: return null
        return try {
            BoardCalibration(
                mag = optBool(obj, "mag"),
                accel = optBool(obj, "accel"),
                gyro = optBool(obj, "gyro"),
                highGAligned = optBool(obj, "highGAligned"),
                readAtMs = optDouble(obj, "readAt")?.let {
                    ((it + KnownDevice.REFERENCE_DATE_EPOCH_SECONDS) * 1000.0).toLong()
                },
            )
        } catch (_: MalformedRecord) {
            null
        }
    }

    private fun prim(obj: JsonObject, key: String): JsonPrimitive? {
        val el = obj[key] ?: return null
        if (el is JsonNull) return null
        return el as? JsonPrimitive ?: throw MalformedRecord()
    }

    private fun reqString(obj: JsonObject, key: String): String {
        val p = prim(obj, key) ?: throw MalformedRecord()
        if (!p.isString) throw MalformedRecord()
        return p.content
    }

    private fun optString(obj: JsonObject, key: String): String? {
        val p = prim(obj, key) ?: return null
        if (!p.isString) throw MalformedRecord()
        return p.content
    }

    private fun optU8(obj: JsonObject, key: String): Int? {
        val p = prim(obj, key) ?: return null
        if (p.isString) throw MalformedRecord()
        val v = p.content.toLongOrNull() ?: throw MalformedRecord()
        if (v !in 0..255) throw MalformedRecord()   // UInt8 decode range
        return v.toInt()
    }

    private fun optBool(obj: JsonObject, key: String): Boolean? {
        val p = prim(obj, key) ?: return null
        return when {
            p.isString -> throw MalformedRecord()
            p.content == "true" -> true
            p.content == "false" -> false
            else -> throw MalformedRecord()
        }
    }

    private fun optDouble(obj: JsonObject, key: String): Double? {
        val p = prim(obj, key) ?: return null
        if (p.isString) throw MalformedRecord()
        return p.content.toDoubleOrNull() ?: throw MalformedRecord()
    }

    // Encoded shape mirrors Swift's synthesized Codable encode: property-name
    // keys, nil optionals omitted (encodeIfPresent), Date as reference-date
    // seconds Double.
    private fun persist() {
        val arr = buildJsonArray {
            for (d in _devices.value) {
                add(
                    buildJsonObject {
                        put("unitID", d.unitID)
                        put("name", d.name)
                        put("deviceType", d.deviceType.raw)
                        put("networkID", d.networkID)
                        put("rocketID", d.rocketID)
                        put("provisioned", d.provisioned)
                        d.lastSeenRefSeconds?.let { put("lastSeen", it) }
                        d.pendingName?.let { put("pendingName", it) }
                        d.pendingNetworkID?.let { put("pendingNetworkID", it) }
                        d.pendingRocketID?.let { put("pendingRocketID", it) }
                        d.calibration?.let { c ->
                            put(
                                "calibration",
                                buildJsonObject {
                                    c.mag?.let { put("mag", it) }
                                    c.accel?.let { put("accel", it) }
                                    c.gyro?.let { put("gyro", it) }
                                    c.highGAligned?.let { put("highGAligned", it) }
                                    c.readAtMs?.let {
                                        put("readAt", it / 1000.0 - KnownDevice.REFERENCE_DATE_EPOCH_SECONDS)
                                    }
                                },
                            )
                        }
                        d.ocFirmware?.let { put("ocFirmware", it) }
                        d.fcFirmware?.let { put("fcFirmware", it) }
                        d.ocBoard?.let { put("ocBoard", it) }
                        d.fcBoard?.let { put("fcBoard", it) }
                        d.firmwareSeenRefSeconds?.let { put("firmwareSeen", it) }
                    },
                )
            }
        }
        storage.saveDevicesJson(arr.toString())
    }

    public companion object {
        /** [rocketIDsInUse] over a list a screen has already collected. */
        public fun rocketIDsInUseIn(devices: List<KnownDevice>, networkID: Int, excluding: String): Set<Int> =
            devices.asSequence()
                .filter { it.unitID != excluding && it.deviceType != BleDeviceType.BASE_STATION }
                .filter { it.effectiveNetworkID == networkID && it.effectiveRocketID > 0 }
                .map { it.effectiveRocketID }
                .toSet()

        /** [sameRocketID] over a list a screen has already collected. */
        public fun sameRocketIDIn(devices: List<KnownDevice>, unitID: String): List<KnownDevice> {
            val rec = devices.firstOrNull { it.unitID == unitID } ?: return emptyList()
            if (rec.deviceType == BleDeviceType.BASE_STATION || rec.effectiveRocketID <= 0) return emptyList()
            return devices.filter {
                it.unitID != unitID && it.deviceType != BleDeviceType.BASE_STATION &&
                    it.effectiveNetworkID == rec.effectiveNetworkID &&
                    it.effectiveRocketID == rec.effectiveRocketID
            }
        }

        /** Lowest rocket ID from 1 that nothing in [taken] holds (1 if all are). */
        public fun lowestFreeRocketID(taken: Set<Int>): Int =
            VALID_ROCKET_IDS.firstOrNull { it !in taken } ?: 1

        /**
         * What the setup dialog pre-fills (iOS `provisioningRocketID`): the
         * board's own ID when it is valid and nobody else holds it, else the
         * lowest free one. Keeping a taken ID is how two rockets end up
         * interleaving under one ID on the base station (the `dup` warning).
         */
        public fun provisioningRocketID(reported: Int, taken: Set<Int>): Int =
            if (reported in VALID_ROCKET_IDS && reported !in taken) reported else lowestFreeRocketID(taken)

        /**
         * The My Devices badge (iOS `DeviceManagerView.conflictBadges`):
         * "Same Board ID as <name>", naming every board involved; null when none.
         */
        public fun sameIDBadge(others: List<KnownDevice>): String? {
            if (others.isEmpty()) return null
            return "Same Board ID as " + others.joinToString(", ") { it.listName.ifEmpty { it.unitID } }
        }

        /**
         * Every board record in [devices] on [rocketID] of [networkID], by its
         * last REPORTED identity: the ones [rocketIn] picks among when the
         * base station names no board (iOS `boards(networkID:rocketID:)`).
         */
        public fun boardsIn(devices: List<KnownDevice>, networkID: Int, rocketID: Int): List<KnownDevice> {
            if (rocketID <= 0) return emptyList()
            return devices.filter {
                it.deviceType != BleDeviceType.BASE_STATION && it.networkID == networkID && it.rocketID == rocketID
            }
        }

        /** [rocket] over a list a screen has already collected. */
        public fun rocketIn(
            devices: List<KnownDevice>,
            networkID: Int,
            rocketID: Int,
            name: String? = null,
            relayedId: String? = null,
            shared: Boolean = false,
        ): KnownDevice? {
            if (shared) return boardsIn(devices, networkID, rocketID).singleOrNull()
            if (!relayedId.isNullOrEmpty()) {
                return devices.firstOrNull {
                    it.unitID == relayedId && it.deviceType != BleDeviceType.BASE_STATION
                }
            }
            val matches = boardsIn(devices, networkID, rocketID)
            if (matches.size <= 1) return matches.firstOrNull()
            if (relayedId != null) return null
            if (name.isNullOrEmpty()) return null
            return matches.filter { it.name == name }.singleOrNull()
        }

        /**
         * Which board of [devices] a base station on [networkID] hears as
         * [boardID]: [rocketIn] for [remote], what it relays of that ID, null
         * before it has heard it on this connection.  Every screen that shows
         * something of a relayed board asks this, so they all mean the same
         * one (iOS `heardBoard(boardID:by:now:)`).
         */
        public fun heardBoard(
            devices: List<KnownDevice>,
            networkID: Int,
            boardID: Int,
            remote: RelayedRocket?,
            shared: Boolean,
        ): KnownDevice? = rocketIn(devices, networkID, boardID, remote?.unitName, remote?.relayedUnitId, shared)

        /**
         * What every screen calls the board that is heard as [boardID] on
         * [networkID]: the relayed [name] as it comes, and until there is one
         * the name its record has in My Devices, the record its rocket is
         * looked up by ([rocketIn]).  [shared]: the frame says two boards are
         * on the ID (the other sign of it, a name that alternates, is a name).
         */
        public fun heardName(
            devices: List<KnownDevice>,
            networkID: Int,
            boardID: Int,
            name: String?,
            relayedId: String? = null,
            shared: Boolean = false,
        ): String = BoardText.heardName(
            name.orEmpty(), rocketIn(devices, networkID, boardID, name, relayedId, shared)?.listName, boardID,
        )
    }

    private fun tolerantDeviceType(obj: JsonObject): BleDeviceType {
        return try {
            val p = prim(obj, "deviceType") ?: return BleDeviceType.UNKNOWN
            if (!p.isString) return BleDeviceType.UNKNOWN
            BleDeviceType.fromRaw(p.content) ?: BleDeviceType.UNKNOWN
        } catch (_: MalformedRecord) {
            BleDeviceType.UNKNOWN
        }
    }

    /**
     * One-time fold of the legacy provisioning-gate array ("knownDeviceIDs",
     * bare unitIDs) into real records.  Names/types arrive on each device's
     * next readback.  The legacy key is deleted afterwards so a forgotten
     * device can't be resurrected by re-migration.
     */
    private fun migrateLegacyIfNeeded() {
        val legacy = storage.loadLegacyKnownIds() ?: return
        var list = _devices.value
        for (unitID in legacy) {
            if (unitID.isEmpty()) continue
            val idx = list.indexOfFirst { it.unitID == unitID }
            list = if (idx >= 0) {
                list.toMutableList().also { it[idx] = it[idx].copy(provisioned = true) }
            } else {
                list + KnownDevice(unitID = unitID, provisioned = true)
            }
        }
        _devices.value = sorted(list)
        persist()
        storage.removeLegacyKnownIds()
    }

}
