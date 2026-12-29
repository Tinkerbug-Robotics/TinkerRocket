package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.Commands
import kotlinx.coroutines.flow.Flow
import kotlinx.coroutines.flow.combine
import kotlinx.coroutines.flow.flowOf

/**
 * #1650: which rockets are on the dashboard, and what it says of the links they
 * are heard over: the port of `BLEFleet`'s roster scoping, ShownRocket.swift
 * and iOS `RocketLink` (FleetDashboardComponents.swift).  Pulled out of Compose
 * so they can be pinned by tests: `:app` renders, this decides.  Switching from
 * one rocket to another is in ShownRocket.kt.
 *
 * Base stations are compared by deviceId, never by reference: a
 * [FleetDevice] is a data class the fleet re-copies on every identity
 * readback, where iOS compares `BLEDevice` objects with `===`.
 */
public object FleetDashboard {

    /**
     * The roster, rebuilt whenever a link connects or drops, an identity
     * readback lands, a base station's relayed roster changes, or [known] (My
     * Devices) does.  Direct links' telemetry is not an input: sections collect
     * it themselves.
     */
    public fun rosterFlow(
        devices: Collection<FleetDevice<DeviceSession>>,
        known: KnownDeviceStore,
        lost: List<LostLink<DeviceSession>> = emptyList(),
    ): Flow<List<RocketSubject>> {
        if (devices.isEmpty() && lost.isEmpty()) return flowOf(emptyList())
        val inputs: List<Flow<Any?>> = devices.flatMap { d ->
            listOf(d.session.isConnected, d.session.identity, d.session.remoteRockets)
        } + known.devices
        return combine(inputs) { RocketRoster.build(devices, known.devices.value, lost) }
    }

    /** Connected base-station links, in connection order. */
    public fun baseStations(devices: Collection<FleetDevice<DeviceSession>>): List<FleetDevice<DeviceSession>> =
        devices.filter { it.session.isConnected.value && it.session.isBaseStation }

    /**
     * The base station whose pair is on screen (iOS `foregroundBaseStation`):
     * the user's pick while it is still connected, else the first one.
     */
    public fun foregroundBaseStation(
        devices: Collection<FleetDevice<DeviceSession>>,
        foregroundBSID: String?,
    ): FleetDevice<DeviceSession>? {
        val stations = baseStations(devices)
        return stations.firstOrNull { it.deviceId == foregroundBSID } ?: stations.firstOrNull()
    }

    /**
     * The base station of the page: [foregroundBaseStation], or the one whose
     * link dropped.  Only to show it: commands and voice go by the former.
     */
    public fun shownBaseStation(
        devices: Collection<FleetDevice<DeviceSession>>,
        foregroundBSID: String?,
        lost: List<LostLink<DeviceSession>>,
        heldId: String?,
    ): FleetDevice<DeviceSession>? {
        val stations = lost.map { it.device }.filter { it.session.isBaseStation }
        return stations.firstOrNull { it.deviceId == heldId }
            ?: foregroundBaseStation(devices, foregroundBSID) ?: stations.lastOrNull()
    }

    /** iOS `scopedRockets`: the foreground pair's rockets; an explicit direct connection always shows. */
    public fun scoped(
        roster: List<RocketSubject>,
        foreground: FleetDevice<DeviceSession>?,
    ): List<RocketSubject> = roster.filter { s ->
        s.direct != null || s.lost != null || (foreground != null && s.isHeardBy(foreground))
    }

    /**
     * iOS `dashboardRockets`: [scoped] minus the ones the user hid, one row
     * each on the dashboard. [shown], the rocket on screen, is never hidden,
     * and an identifying link has no key to hide by. The map takes [scoped]: a
     * hidden rocket keeps its pin.
     */
    public fun displayed(
        scoped: List<RocketSubject>,
        hidden: Set<RocketKey>,
        shown: RocketSubject?,
    ): List<RocketSubject> = scoped.filter { s -> s.key == null || s.key !in hidden || s.id == shown?.id }

    /**
     * The rocket whose cards are on the dashboard (iOS `shownRocket`), null
     * while there is none: the [active] board when it is connected directly,
     * else the rocket [foreground] follows.  There is no choice of its own to
     * keep in step: through a base station the cards, the arrow, the pyro test
     * and the radio are always the same rocket's.
     *
     * @param foreground from [shownBaseStation]
     * @param focusRocketId the rocket [foreground]'s radio follows
     * @param heldId the board whose link dropped while it was on screen
     *   ([FleetManager.heldId]), which keeps the page
     */
    public fun shown(
        scoped: List<RocketSubject>,
        active: FleetDevice<DeviceSession>?,
        foreground: FleetDevice<DeviceSession>?,
        focusRocketId: Int?,
        heldId: String? = null,
    ): RocketSubject? {
        fun followed() = scoped.firstOrNull { it.isFollowed(foreground, focusRocketId) }
        if (heldId != null) {
            scoped.firstOrNull { it.lost?.deviceId == heldId }?.let { return it }
            if (heldId == foreground?.deviceId) followed()?.let { return it }
        }
        return active?.let { a -> scoped.firstOrNull { it.direct?.deviceId == a.deviceId } }
            ?: followed()
            ?: scoped.firstOrNull { it.direct != null }
            ?: scoped.firstOrNull { it.lost != null }
    }

    /**
     * The link whose own telemetry is [shown]'s, and where its commands go;
     * null when it is neither connected nor followed.
     */
    public fun section(
        shown: RocketSubject,
        foreground: FleetDevice<DeviceSession>?,
        focusRocketId: Int?,
    ): DashboardSection? = when {
        shown.direct != null -> DashboardSection.Direct(shown, shown.direct)
        // Its last values. Its session is closed, so nothing is written.
        shown.lost != null -> DashboardSection.Direct(shown, shown.lost)
        foreground != null && focusRocketId != null && shown.isFollowed(foreground, focusRocketId) ->
            DashboardSection.FocusedRelay(shown, foreground, focusRocketId)
        else -> null
    }

    private fun RocketSubject.isFollowed(bs: FleetDevice<DeviceSession>?, focusRocketId: Int?): Boolean =
        bs != null && focusRocketId != null && key?.rocketId == focusRocketId && isHeardBy(bs)

    // ── What is said of its links (iOS RocketLink) ───────────────────────

    /**
     * "Direct BLE", "via Base 1", "via Base 1 · 12 s ago", and once nothing
     * has heard the rocket for a minute "via Base 1 · lost, last seen over LoRa
     * 3 minutes ago". [bluetoothSeenMs]: when it last reported over Bluetooth
     * (its My Devices record), so the lost line can name whichever link heard
     * it last. While any link hears it, no "last seen" is shown.
     * iOS `RocketLink.sourceLine`.
     */
    public fun sourceLine(subject: RocketSubject, nowMs: Long, bluetoothSeenMs: Long? = null): String {
        if (subject.direct?.session?.isConnected?.value == true) return "Direct BLE"
        val relay = subject.freshestRelay ?: return "No link"
        val via = "via ${relay.baseStation.session.displayName}"
        return when (val f = subject.freshness(nowMs)) {
            RocketFreshness.Live -> via
            is RocketFreshness.Paced ->
                "$via · every ${LoraPadPacing.gapText(f.everyMs)}, last ${RocketFreshness.ageText(f.ageMs)} ago"
            is RocketFreshness.Stale -> "$via · ${f.ageMs / 1000} s ago"
            is RocketFreshness.Lost ->
                lastSeenText(f.lastSeenMs, bluetoothSeenMs, nowMs)?.let { "$via · lost, $it" } ?: "$via · lost"
        }
    }

    /**
     * "last seen over LoRa 3 minutes ago" or "last seen over Bluetooth 2 days
     * ago": whichever link heard the rocket last (LoRa on a tie), or null when
     * neither ever did. Both times are wall-clock ms. iOS
     * `RocketLink.lastSeenText`.
     */
    public fun lastSeenText(loraMs: Long?, bluetoothMs: Long?, nowMs: Long): String? {
        val (link, seen) = when {
            bluetoothMs != null && (loraMs == null || bluetoothMs > loraMs) -> "Bluetooth" to bluetoothMs
            loraMs != null -> "LoRa" to loraMs
            else -> return null
        }
        return "last seen over $link ${FirmwareStamp.relative(seen, nowMs)}"
    }

    /**
     * This rocket's board ID looks shared by two boards: the base station's
     * "dup", or the relayed name alternating.
     */
    public fun sharesId(subject: RocketSubject, nowMs: Long): Boolean =
        subject.relays.any { it.remote.duplicateIdSuspected(nowMs) }

    /** The warning for such a board ID, or null. */
    public fun duplicateIdWarning(subject: RocketSubject, nowMs: Long): String? {
        val key = subject.key ?: return null
        if (!sharesId(subject, nowMs)) return null
        return "Two boards may be using board ID ${key.rocketId}, so pyro testing is blocked. " +
            "Disconnect, then give one a different ID in My Devices."
    }
}

/**
 * The link the rocket on screen is shown through, and where its rocket commands
 * go: always to that rocket.
 */
public sealed interface DashboardSection {
    public val subject: RocketSubject

    /** The link this section's rocket commands are written on. */
    public val commandDevice: FleetDevice<DeviceSession>

    /** Wrap a rocket-targeted `[cmd][payload]` frame for [commandDevice]. */
    public fun commandFrame(inner: ByteArray): ByteArray

    /** [commandFrame] + write on [commandDevice]'s command characteristic. */
    public fun send(inner: ByteArray) {
        commandDevice.session.sendCommandFrame(commandFrame(inner))
    }

    /** A directly connected rocket (or a link still identifying): bare commands on its own link. */
    public data class Direct(
        override val subject: RocketSubject,
        val device: FleetDevice<DeviceSession>,
    ) : DashboardSection {
        override val commandDevice: FleetDevice<DeviceSession> get() = device
        override fun commandFrame(inner: ByteArray): ByteArray = inner
    }

    /** The rocket [baseStation] follows: that link's full, mirrored dashboard. */
    public data class FocusedRelay(
        override val subject: RocketSubject,
        val baseStation: FleetDevice<DeviceSession>,
        val rocketId: Int,
    ) : DashboardSection {
        override val commandDevice: FleetDevice<DeviceSession> get() = baseStation
        override fun commandFrame(inner: ByteArray): ByteArray = Commands.relayToRocket(rocketId, inner)
    }
}
