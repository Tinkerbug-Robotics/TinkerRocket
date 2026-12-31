package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.TelemetryData

/**
 * #390: the rocket-centric model — port of iOS RocketRoster.swift.  A
 * [RocketSubject] is one logical rocket merged across every link that can
 * currently reach it: a direct BLE connection and/or one or more base
 * stations relaying it over LoRa.  Identity is (networkId, rocketId) —
 * rocket ids are only unique within a network, and two BS/rocket pairs on
 * different network ids may legitimately reuse the same rocket id.
 *
 * The roster holds REFERENCES ([FleetDevice]/[RelayedRocket]), not copies:
 * UI observes the leaf flows for per-frame updates and only re-derives the
 * roster when the set of links/rockets changes (never snapshot telemetry
 * into roster items — the iOS rule).
 */
public object RocketRoster {

    /**
     * Build the merged roster from the currently connected links.  Pure with
     * respect to its inputs; keys derive from the LIVE networkId so an entry
     * migrates from (0, rid) to (nid, rid) when the identity readback lands —
     * the roster never splits one rocket in two.
     *
     * @param known My Devices, for the name of a board that no link has given
     *   one yet.
     * @param lost the boards whose link dropped, with what they said last
     */
    public fun build(
        devices: Collection<FleetDevice<DeviceSession>>,
        known: List<KnownDevice>,
        lost: List<LostLink<DeviceSession>> = emptyList(),
    ): List<RocketSubject> {
        val direct = mutableMapOf<RocketKey, FleetDevice<DeviceSession>>()
        val identifying = mutableListOf<Pair<String, FleetDevice<DeviceSession>>>()
        val relays = mutableMapOf<RocketKey, MutableList<RelayPath>>()

        val stations = lost.map { it.device }.filter { it.session.isBaseStation }
        for (device in devices.filter { it.session.isConnected.value } + stations) {
            val session = device.session
            val identity = session.identity.value
            when (identity.deviceType) {
                BleDeviceType.ROCKET, BleDeviceType.UNKNOWN -> {
                    val rid = identity.rocketId ?: 0
                    // UNKNOWN still gets a provisional row: the link exists
                    // and the user connected it on purpose; the role usually
                    // resolves within a beat (#330).  rid 0 must not mint a
                    // known (nid, 0) identity.
                    if (identity.deviceType == BleDeviceType.ROCKET && rid > 0) {
                        direct[RocketKey(identity.networkId ?: 0, rid)] = device
                    } else {
                        identifying += device.deviceId to device
                    }
                }
                BleDeviceType.BASE_STATION -> {
                    for (remote in session.remoteRockets.value) {
                        val key = RocketKey(identity.networkId ?: 0, remote.rocketId)
                        relays.getOrPut(key) { mutableListOf() } += RelayPath(device, remote)
                    }
                }
            }
        }

        // A dropped rocket, until something newer is heard of it. After Power
        // off that takes a frame from after the drop: the last one before the
        // board restarted can come over the radio.
        val dropped = mutableMapOf<RocketKey, FleetDevice<DeviceSession>>()
        val droppedIdentifying = mutableListOf<FleetDevice<DeviceSession>>()
        for (link in lost) {
            val session = link.device.session
            if (session.isBaseStation) continue
            val identity = session.identity.value
            val rid = identity.rocketId ?: 0
            if (identity.deviceType != BleDeviceType.ROCKET || rid <= 0) {
                droppedIdentifying += link.device
                continue
            }
            val key = RocketKey(identity.networkId ?: 0, rid)
            val since = if (link.poweringOff) link.droppedAtMs else session.lastTelemetryAtMs ?: link.droppedAtMs
            if (key !in direct && relays[key].orEmpty().none { it.remote.lastSeenMs > since }) dropped[key] = link.device
        }

        val subjects = mutableListOf<RocketSubject>()
        val knownKeys = (direct.keys + relays.keys + dropped.keys)
            .sortedWith(compareBy({ it.networkId }, { it.rocketId }))
        for (key in knownKeys) {
            val dev = direct[key]
            val paths = relays[key].orEmpty()
            subjects += RocketSubject(
                id = RocketSubject.Identity.Known(key),
                name = KnownDeviceStore.heardName(
                    known, key.networkId, key.rocketId, givenName(dev ?: dropped[key], paths),
                    paths.maxByOrNull { it.remote.lastSeenMs }?.remote?.relayedUnitId,
                    shared = paths.any { it.remote.telemetry.duplicateIdSuspected },
                ),
                direct = dev,
                relays = paths,
                lost = dropped[key],
            )
        }
        for (device in droppedIdentifying) {
            subjects += RocketSubject(
                id = RocketSubject.Identity.Identifying(device.deviceId),
                name = device.session.displayName,
                direct = null,
                relays = emptyList(),
                lost = device,
            )
        }
        for ((deviceId, device) in identifying) {
            subjects += RocketSubject(
                id = RocketSubject.Identity.Identifying(deviceId),
                name = device.session.displayName,
                direct = device,
                relays = emptyList(),
            )
        }
        return subjects
    }

    /**
     * Rocket IDs the rockets the fleet hears right now hold on [networkId]
     * (the fleet half of iOS `BLEFleet.rocketIDsInUse`): a rocket heard only
     * through a base station has no registry record, but it still holds the
     * ID it transmits under. The board being set up ([excludingUnitId]), heard
     * directly and merged with its own relay under the same key, is not
     * "someone else".
     */
    public fun rocketIdsHeard(
        subjects: List<RocketSubject>,
        networkId: Int,
        excludingUnitId: String,
    ): Set<Int> = subjects.mapNotNull { subject ->
        val key = subject.key ?: return@mapNotNull null
        if (key.networkId != networkId) return@mapNotNull null
        if (subject.direct?.session?.identity?.value?.unitId == excludingUnitId) return@mapNotNull null
        key.rocketId
    }.toSet()

    /** A direct link's own name for a rocket, else the one its board sends over the radio. */
    internal fun givenName(direct: FleetDevice<DeviceSession>?, relays: List<RelayPath>): String? =
        direct?.session?.displayName?.ifEmpty { null }
            ?: relays.firstOrNull { it.remote.unitName.isNotEmpty() }?.remote?.unitName
}

/**
 * Rocket IDs taken on [networkId] by anything but [excludingUnitId] (iOS
 * `BLEFleet.rocketIDsInUse(networkID:excludingUnitID:)`): the registry's
 * records plus every rocket the fleet hears right now. The setup dialog
 * pre-fills a free ID from it (#1676).
 */
public fun FleetManager<DeviceSession>.rocketIdsInUse(networkId: Int, excludingUnitId: String): Set<Int> =
    knownDevices.rocketIDsInUse(networkId, excludingUnitId) +
        RocketRoster.rocketIdsHeard(
            RocketRoster.build(devices.value.values, knownDevices.devices.value), networkId, excludingUnitId,
        )

/**
 * What a link calls the rocket of [key]; null until one does.  For a saved
 * landing ([LandingLog.nameFor]), which outlives what My Devices has on a board
 * ID.
 */
public fun FleetManager<DeviceSession>.givenNameOf(key: RocketKey): String? =
    RocketRoster.build(devices.value.values, knownDevices.devices.value)
        .firstOrNull { subject -> subject.key?.let { LandingLog.sameRocket(it, key) } == true }
        ?.givenName

/** One base station currently relaying a rocket. */
public data class RelayPath(
    val baseStation: FleetDevice<DeviceSession>,
    val remote: RelayedRocket,
)

/** The transport a rocket-targeted command should take. */
public sealed interface RocketCommandLink {
    public data class Direct(val device: FleetDevice<DeviceSession>) : RocketCommandLink

    /** Send via this base station's targeted relay (BS cmd 50 → rid). */
    public data class Relay(
        val baseStation: FleetDevice<DeviceSession>,
        val rocketId: Int,
    ) : RocketCommandLink
}

/**
 * How recently a rocket was heard, across its best link.  Thresholds mirror
 * the BS firmware's BLE_TELEMETRY_STALE_MS (3 s) so the app and the base
 * station agree on what "stale" means.
 *
 * A relayed rocket on the ground in a region with an hourly airtime limit
 * sends one frame every [Paced.everyMs] ([LoraPadPacing]): up to ~80 s apart
 * at SF8 in Israel.  Between those frames it is [Paced], not stale; it goes
 * stale once the next frame is 3 s late, and lost after three missed frames
 * (never sooner than the usual minute).  In flight the usual rule applies.
 * iOS `RocketFreshness`.
 */
public sealed interface RocketFreshness {
    public data object Live : RocketFreshness
    /** Heard within its expected spacing on the ground; [everyMs] is that spacing. */
    public data class Paced(val ageMs: Long, val everyMs: Long) : RocketFreshness
    public data class Stale(val ageMs: Long) : RocketFreshness
    public data class Lost(val lastSeenMs: Long?) : RocketFreshness

    /**
     * How much to fade a card stack fed by this stream (iOS `cardOpacity`).
     * Stale matches the focused dashboard's own 0.5 so a rocket does not
     * change appearance when it gains or loses focus (#1650).
     */
    public val cardOpacity: Float
        get() = when (this) {
            Live, is Paced -> 1f
            is Stale -> 0.5f
            is Lost -> 0.35f
        }

    /** The same once the link has dropped: never live, no next frame is due. */
    public fun withoutLink(lastSeenMs: Long?, nowMs: Long): RocketFreshness = when (this) {
        Live, is Paced -> Stale(lastSeenMs?.let { maxOf(0, nowMs - it) } ?: 0)
        is Stale, is Lost -> this
    }

    /**
     * Age to hold the go/no-go verdict at, or null while live. A paced rocket's
     * verdict is not held: its last frame is the newest it will send until the
     * next one is due.
     */
    public fun staleAgeSec(nowMs: Long): Double? = when (this) {
        Live, is Paced -> null
        is Stale -> ageMs / 1000.0
        is Lost -> lastSeenMs?.let { (nowMs - it) / 1000.0 } ?: Double.POSITIVE_INFINITY
    }

    public companion object {
        public const val STALE_AFTER_MS: Long = 3_000
        public const val LOST_AFTER_MS: Long = 60_000

        /** iOS `RocketFreshness.ageText`: "47 s" under a minute, else "3 min". */
        public fun ageText(ageMs: Long): String {
            if (ageMs < 0) return "unknown"
            val sec = ageMs / 1000
            return if (sec < 60) "$sec s" else "${sec / 60} min"
        }

        /**
         * [padGapMs]: the spacing the rocket keeps between frames right now
         * ([LoraPadPacing.relayGapMs]); 0 = the usual rate.
         */
        public fun from(lastSeenMs: Long?, nowMs: Long, padGapMs: Long = 0): RocketFreshness {
            if (lastSeenMs == null) return Lost(null)
            val age = nowMs - lastSeenMs
            val paced = LoraPadPacing.isPaced(padGapMs)
            val staleAfter = if (paced) LoraPadPacing.staleAfterMs(padGapMs) else STALE_AFTER_MS
            val lostAfter = maxOf(LOST_AFTER_MS, LoraPadPacing.lostAfterMs(padGapMs))
            return when {
                age <= staleAfter -> if (paced) Paced(age, padGapMs) else Live
                age <= lostAfter -> Stale(age)
                else -> Lost(lastSeenMs)
            }
        }
    }
}

/** One logical rocket as the app sees it right now. */
public data class RocketSubject(
    val id: Identity,
    /** What the screens call it ([KnownDeviceStore.heardName]). */
    val name: String,
    val direct: FleetDevice<DeviceSession>?,
    val relays: List<RelayPath>,
    /**
     * Its own link, which dropped by itself, while nothing newer was heard of it
     * ([LostLink]).  Never beside [direct].
     */
    val lost: FleetDevice<DeviceSession>? = null,
) {
    /**
     * Stable identity: network-scoped for identified rockets; a direct link
     * whose config_identity readback hasn't arrived yet (rocketId 0) is
     * provisionally identified by its deviceId so it can render as
     * "identifying…" without colliding with anything.
     */
    public sealed interface Identity {
        public data class Known(val key: RocketKey) : Identity
        public data class Identifying(val deviceId: String) : Identity
    }

    public val key: RocketKey? get() = (id as? Identity.Known)?.key

    /** The name that one of its links gives it; null until one does. */
    public val givenName: String? get() = RocketRoster.givenName(direct ?: lost, relays)

    /** True while only reachable through a base station. */
    public val isRelayOnly: Boolean get() = direct == null && relays.isNotEmpty()

    public val freshestRelay: RelayPath?
        get() = relays.maxByOrNull { it.remote.lastSeenMs }

    /**
     * Latest telemetry from the best source: a connected direct link wins,
     * otherwise the most recently heard relay.
     */
    public val telemetry: TelemetryData?
        get() {
            direct?.let { if (it.session.isConnected.value) return it.session.telemetry.value }
            return lost?.session?.telemetry?.value ?: freshestRelay?.remote?.telemetry
        }

    /** When this rocket was last heard on ANY link. */
    public val lastSeenMs: Long?
        get() {
            val candidates = relays.map { it.remote.lastSeenMs }.toMutableList()
            direct?.let { d ->
                if (d.session.isConnected.value) {
                    d.session.lastTelemetryAtMs?.let { candidates += it }
                }
            }
            lost?.session?.lastTelemetryAtMs?.let { candidates += it }
            return candidates.maxOrNull()
        }

    public fun freshness(nowMs: Long): RocketFreshness {
        val freshness = RocketFreshness.from(lastSeenMs, nowMs, padGapMs)
        // The link its newest frame came over is gone: old from the first second.
        val gone = lost != null || direct == null && freshestRelay?.baseStation?.session?.droppedAtMs != null
        return if (gone) freshness.withoutLink(lastSeenMs, nowMs) else freshness
    }

    /**
     * The spacing this rocket keeps between frames right now, ms: 0 over a
     * direct link (Bluetooth is not paced) or at the usual rate, else its
     * freshest relay's pad spacing ([LoraPadPacing.relayGapMs]).  iOS
     * `RocketSubject.padGapMs`.
     */
    public val padGapMs: Long
        get() {
            direct?.let { if (it.session.isConnected.value) return 0 }
            val relay = freshestRelay ?: return 0
            return relay.remote.padGapMs(relay.baseStation.session.rocketConfig.value)
        }

    /**
     * Preferred transport for commands: a live direct BLE link
     * unconditionally (writes work even between telemetry frames), else the
     * foreground base station when it carries this rocket, else the relay
     * that heard it most recently.  The foreground preference is honoured
     * ONLY when one is actually set — a bare `id == foregroundBSID` would
     * match null == null and pick an arbitrary relay instead of the
     * freshest (the iOS nil-guard, pinned by test).
     */
    public fun commandLink(foregroundBSID: String? = null): RocketCommandLink? {
        direct?.let { if (it.session.isConnected.value) return RocketCommandLink.Direct(it) }
        // Not through a base station whose link dropped.
        val relays = relays.filter { it.baseStation.session.droppedAtMs == null }
        val foreground = foregroundBSID?.let { fg ->
            relays.firstOrNull { it.baseStation.deviceId == fg }
        }
        val relay = foreground ?: relays.maxByOrNull { it.remote.lastSeenMs } ?: return null
        return RocketCommandLink.Relay(relay.baseStation, relay.remote.rocketId)
    }
}
