package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.ConfigGroup
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.SyncState

/*
 * Which rocket the dashboard shows, switching to another one, and what each
 * rocket's pinned row is made from.  The words are [PinnedRow]'s.
 *
 * iOS twin: ShownRocket.swift.
 */

// ── The rocket on screen ─────────────────────────────────────────────────

/** The link that the pinned rows and the cards of the foreground pair hang on. */
public fun FleetManager<DeviceSession>.foregroundStation(): FleetDevice<DeviceSession>? =
    FleetDashboard.foregroundBaseStation(devices.value.values, foregroundBSID.value)

/** The base station of the page, also once its link has dropped ([FleetDashboard.shownBaseStation]). */
public fun FleetManager<DeviceSession>.shownStation(): FleetDevice<DeviceSession>? =
    FleetDashboard.shownBaseStation(devices.value.values, foregroundBSID.value, lostLinks.value, heldId.value)

/** Every rocket the links know, with those that dropped. */
public fun FleetManager<DeviceSession>.roster(): List<RocketSubject> =
    RocketRoster.build(devices.value.values, knownDevices.devices.value, lostLinks.value)

/** The rockets of the pair on screen and the direct links, as they stand now. */
public fun FleetManager<DeviceSession>.scopedRockets(): List<RocketSubject> =
    FleetDashboard.scoped(roster(), shownStation())

/** The rocket whose cards are on the dashboard ([FleetDashboard.shown]). */
public fun FleetManager<DeviceSession>.shownRocket(): RocketSubject? {
    val station = shownStation()
    return FleetDashboard.shown(
        scopedRockets(), activeDeviceId.value?.let { devices.value[it] }, station,
        station?.session?.focusRocketId?.value, heldId.value,
    )
}

/**
 * The board whose values the page shows.  What [FleetManager] is given for
 * `onScreen`.
 */
public fun FleetManager<DeviceSession>.pageDeviceId(): String? {
    val shown = shownRocket()
    return (shown?.direct ?: shown?.lost ?: shownStation())?.deviceId
}

/**
 * Whether the rocket of [link] still has its row by that link.  What
 * [FleetManager] is given for `hasRow`.
 */
public fun FleetManager<DeviceSession>.hasLostRow(link: LostLink<DeviceSession>): Boolean =
    RocketRoster.build(devices.value.values, knownDevices.devices.value, listOf(link))
        .any { it.lost?.deviceId == link.deviceId }

/**
 * The board that page is from has dropped: its files are not to be had, over the
 * radio either.
 */
public fun FleetManager<DeviceSession>.pageIsFromLostLink(): Boolean {
    val shown = shownRocket()
    val stationLost = shownStation()?.session?.droppedAtMs != null
    return if (shown == null) stationLost else shown.lost != null || shown.direct == null && stationLost
}

/**
 * The board whose files the top bar opens: that of the rocket on
 * screen (user, 2026-12-28), null where the app only has it over the radio
 * ([RadioOnlyPrompt]).  With no rocket on screen the base station's, which are
 * always in its own line as well.
 */
public fun FleetManager<DeviceSession>.barDevice(): FleetDevice<DeviceSession>? {
    val shown = shownRocket() ?: return foregroundStation() ?: activeDeviceId.value?.let { devices.value[it] }
    return shown.direct
}

/**
 * The board the top bar's Settings open for: that of the rocket on screen, else
 * the base station's.  Either way they are the one page for both.  Null: neither
 * is connected.
 */
public fun FleetManager<DeviceSession>.settingsDevice(): FleetDevice<DeviceSession>? =
    shownRocket()?.direct ?: foregroundStation()
        ?: activeDeviceId.value?.takeIf { shownRocket() == null }?.let { devices.value[it] }

/** What a tap on [rocket]'s row does. */
public fun FleetManager<DeviceSession>.tapOn(rocket: RocketSubject): RowTap {
    if (rocket.lost != null) return RowTap.SELECT
    val bs = foregroundStation()?.takeIf(rocket::isHeardBy) ?: return RowTap.SELECT
    val target = rocket.key?.rocketId ?: return RowTap.SELECT
    val followed = bs.session.focusRocketId.value
    if (followed == null || followed == target) return RowTap.SELECT
    val left = bs.session.remoteRockets.value.firstOrNull { it.rocketId == followed } ?: return RowTap.SELECT
    val radio = bs.session.rocketConfig.value
    return RowTap.of(
        DisplayPhase.of(left.telemetry, relayed = true),
        sf = radio?.loraSF, bwKHz = radio?.loraBwKHz?.toDouble(), cr = radio?.loraCR,
    )
}

/**
 * Switch the whole dashboard to [rocket]: the cards, and where the base station
 * hears it, the rocket its radio follows (owner, 2026-12-27).  Voice and the
 * arrow follow the radio.
 */
public fun FleetManager<DeviceSession>.show(rocket: RocketSubject) {
    rocket.key?.takeIf { it in hiddenRocketKeys.value }?.let(::unhideRocket)
    // Its link dropped, or that of the base station that heard it: the last
    // values, and the base station is told whom to follow once it is back.
    val own = if (rocket.direct != null) null
    else rocket.lost ?: shownStation()?.takeIf { it.session.droppedAtMs != null && rocket.isHeardBy(it) }
    hold(own?.deviceId)
    if (own != null) {
        if (own.session.isBaseStation) rocket.key?.rocketId?.let { own.follow(it) }
        return
    }
    val bs = foregroundStation()?.takeIf(rocket::isHeardBy)
    (rocket.direct ?: bs)?.deviceId?.takeIf { it != activeDeviceId.value }?.let(::setActiveDevice)
    rocket.key?.rocketId?.let { bs?.follow(it) }
}

/**
 * The dropped link of [rocket] to put under its row: while nothing newer was
 * heard of it, and as long as the app looks for it, also when a base station
 * hears it meanwhile, so that Stop is there.
 */
public fun RocketSubject.lostLink(among: List<LostLink<DeviceSession>>): LostLink<DeviceSession>? {
    lost?.let { own -> return among.firstOrNull { it.deviceId == own.deviceId } }
    if (direct != null || key == null) return null
    return among.firstOrNull {
        val board = it.device.session.identity.value
        it.isLooking && !it.device.session.isBaseStation && RocketKey(board.networkId ?: 0, board.rocketId ?: 0) == key
    }
}

/** A base station's pair: its rocket's cards, not those of a board on its own link. */
public fun FleetManager<DeviceSession>.showPair(deviceId: String) {
    hold(deviceId)
    if (heldId.value != null) return
    setForegroundBS(deviceId)
    setActiveDevice(deviceId)
}

/**
 * The Bluetooth link of the rocket on screen has gone, as it does at every
 * launch.  Where the base station hears that rocket too, the dashboard stays on
 * it: its radio follows it from here on.  Not when that would let go of another
 * rocket in the air ([RowTap]).  What [FleetManager] is given for `takeOver`.
 */
public fun FleetManager<DeviceSession>.baseStationTakingOver(dropped: FleetDevice<DeviceSession>): String? {
    if (dropped.session.isBaseStation) return null
    val bs = foregroundStation() ?: return null
    val identity = dropped.session.identity.value
    val key = RocketKey(identity.networkId ?: 0, identity.rocketId ?: return null)
    val rocket = scopedRockets().firstOrNull { it.key == key && it.isHeardBy(bs) } ?: return null
    if (tapOn(rocket.copy(lost = null)) != RowTap.SELECT) return null
    bs.follow(key.rocketId)
    return bs.deviceId
}

/** Moves the radio, and tells it so, only when it follows another rocket. */
private fun FleetDevice<DeviceSession>.follow(rocketId: Int) {
    if (session.focusRocketId.value != rocketId) session.setFocusRocket(rocketId)
}

/** Base stations by their id, never by reference ([FleetDashboard]). */
public fun RocketSubject.isHeardBy(baseStation: FleetDevice<DeviceSession>): Boolean =
    relays.any { it.baseStation.deviceId == baseStation.deviceId }

/**
 * The frames the dashboard shows of it: its own link's, else those of the base
 * station on screen, else of the one that heard it last.
 */
public fun RocketSubject.shownFrame(through: FleetDevice<DeviceSession>?): TelemetryData {
    (direct ?: lost)?.let { return it.session.telemetry.value }
    val relay = relays.firstOrNull { it.baseStation.deviceId == through?.deviceId } ?: freshestRelay
    return relay?.remote?.telemetry ?: TelemetryData()
}

/** How old that frame is. */
public fun RocketSubject.shownFreshness(nowMs: Long): RocketFreshness {
    val own = direct?.session ?: return freshness(nowMs)
    val link = RocketFreshness.from(own.lastTelemetryAtMs, nowMs)
    // The out computer keeps sending when the flight computer has gone quiet
    // (#831): the values are as old as it says.
    val frame = own.telemetry.value
    if (link != RocketFreshness.Live || frame.dataStatus != TelemetryData.DataStatus.STALE) return link
    return RocketFreshness.Stale(maxOf(frame.dataAgeMs.toLong(), RocketFreshness.STALE_AFTER_MS))
}

/**
 * Whether [baseStation] hears it too, for the base station's line while the
 * rocket is on screen by its own link: it is all that is left of the rocket once
 * the phone is out of Bluetooth range.  Null where there is nothing to say: its
 * row is the base station's already, the board has not said which one it is, or
 * the rocket is off and sends no telemetry.
 */
public fun RocketSubject.heardSlot(baseStation: FleetDevice<DeviceSession>, nowMs: Long): PinnedRow.Slot? {
    val own = direct?.session ?: return null
    if (key == null || DisplayPhase.of(own.telemetry.value, relayed = false) == DisplayPhase.OFF) return null
    val remote = relays.firstOrNull { it.baseStation.deviceId == baseStation.deviceId }?.remote
        ?: return PinnedRow.Slot("Not Connected", StatusLevel.CAUTION)
    if (radioFrame(baseStation, nowMs) != null) return PinnedRow.Slot("Connected", StatusLevel.OK)
    return PinnedRow.Slot("Last Heard ${RocketFreshness.ageText(nowMs - remote.lastSeenMs)} Ago", StatusLevel.CAUTION)
}

/**
 * The newest frame [baseStation] has of it over the radio, null once that is
 * old: how well it is received, also while its own link has the page.
 */
public fun RocketSubject.radioFrame(baseStation: FleetDevice<DeviceSession>, nowMs: Long): TelemetryData? {
    val remote = relays.firstOrNull { it.baseStation.deviceId == baseStation.deviceId }?.remote ?: return null
    val gap = remote.padGapMs(baseStation.session.rocketConfig.value)
    return when (RocketFreshness.from(remote.lastSeenMs, nowMs, gap)) {
        RocketFreshness.Live, is RocketFreshness.Paced -> remote.telemetry
        is RocketFreshness.Stale, is RocketFreshness.Lost -> null
    }
}

// ── What a row is made from ──────────────────────────────────────────────

/**
 * Whether the board has the pyro settings of its rocket.  [state] is the sync
 * state of its own link; null when it is heard through a base station, which
 * can send it none.
 *
 * A rocket with no channel enabled misses nothing, unless the board still has
 * one enabled by its newest [frame]: it would fire that one by the old settings
 * (owner, 2026-12-28).
 */
public fun RocketProfileStore.pyroSettings(
    unitId: String,
    frame: TelemetryData,
    state: SyncState?,
): PadVerdict.PyroSettings {
    val settings = profileBoundTo(unitId)
    if (settings == null || ConfigGroup.PYRO !in owedTo(unitId)) return PadVerdict.PyroSettings.ON_BOARD
    if (PreflightChecklist.enabledPyroChannels(settings).isEmpty() && PadVerdict.enabledChannels(frame).isEmpty()) {
        return PadVerdict.PyroSettings.ON_BOARD
    }
    if (SettingsLimits.notSentText(ConfigGroup.PYRO, settings) != null) return PadVerdict.PyroSettings.NOT_SENT
    return when (state) {
        SyncState.Reading, is SyncState.Sending, SyncState.ConfirmingPyro -> PadVerdict.PyroSettings.SENDING
        else -> PadVerdict.PyroSettings.NOT_SENT
    }
}

/**
 * What this phone knows of a board and its frame does not say, for the verdict
 * of its pinned row and of its checklist.  [direct]: its own link; null when it
 * is heard through a base station.
 */
public fun RocketProfileStore.padKnown(
    unitId: String,
    frame: TelemetryData,
    direct: DeviceSession?,
    known: List<KnownDevice>,
    syncer: ActiveRocketSyncer?,
    sharesId: Boolean = false,
): PadVerdict.Known = PadVerdict.Known(
    pyroSettings(unitId, frame, direct?.let { syncer?.stateOf(it) }),
    sharesId = sharesId,
    updateUnfinished = direct?.let { syncer?.settingsHold?.invoke(it) } == true,
    family = direct?.boardFamily ?: known.firstOrNull { it.unitID == unitId }?.boardFamily,
)

/** The state of the flight computer on [session]; null while another one is synced. */
private fun ActiveRocketSyncer.stateOf(session: DeviceSession): SyncState? {
    val synced = attachedTo.value
    return when {
        synced === session -> syncState.value
        synced == null || synced.isBaseStation || !session.isConnected.value -> SyncState.Reading
        else -> null
    }
}

/** One rocket's row: what it is called and what it says. */
public data class NamedRow(
    val rocket: RocketSubject,
    /** The rocket its board flies in, or the board while it is in none. */
    val name: String,
    /** The board, where [name] is not it. */
    val board: String?,
    /** Another row has the same [name]. */
    val isTwin: Boolean,
    val row: PinnedRow,
) {
    /** What to call it where there is room for one name. */
    public val shortName: String get() = if (isTwin) board ?: name else name

    public companion object {
        /**
         * The rows of [rockets], in their order.
         *
         * @param through the base station on screen
         * @param phone where the phone is (latitude, longitude); null while
         *   that is not known
         * @param fixes the last fix of each rocket ([FleetManager.lastValidRocketFixes])
         */
        public fun of(
            rockets: List<RocketSubject>,
            through: FleetDevice<DeviceSession>?,
            known: List<KnownDevice>,
            store: RocketProfileStore,
            syncer: ActiveRocketSyncer?,
            fixes: Map<RocketKey, LastValidRocketFix>,
            phone: Pair<Double, Double>?,
            nowMs: Long,
            lost: List<LostLink<DeviceSession>> = emptyList(),
        ): List<NamedRow> {
            val units = rockets.map { it.unitId(known, nowMs) }
            val names = units.map { store.rocketOfBoard(it)?.name }
            return rockets.mapIndexed { i, rocket ->
                val name = names[i]
                val fix = rocket.key?.let(fixes::get)
                val frame = rocket.shownFrame(through)
                val row = PinnedRow.of(
                    frame, relayed = rocket.direct == null && rocket.lost == null,
                    freshness = rocket.shownFreshness(nowMs), nowMs = nowMs,
                    // On its own link it is next to the phone, and whether a
                    // charge is still live matters more than where it is.
                    away = if (phone == null || fix == null || rocket.direct != null) null
                    else PinnedRow.Away.between(phone, fix),
                    known = store.padKnown(
                        units[i], frame, rocket.direct?.session, known, syncer,
                        sharesId = FleetDashboard.sharesId(rocket, nowMs),
                    ),
                    powerOffSent = lost.any { it.deviceId == rocket.lost?.deviceId && it.poweringOff },
                )
                NamedRow(
                    rocket, name = name ?: rocket.name, board = rocket.name.takeIf { name != null && name != it },
                    isTwin = name != null && names.count { it == name } > 1, row = row,
                )
            }
        }
    }
}

/** The rocket its board flies in, or the board while it is in none. */
public fun RocketSubject.nameIn(store: RocketProfileStore, known: List<KnownDevice>, nowMs: Long): String =
    store.rocketOfBoard(unitId(known, nowMs))?.name ?: name

/** The hardware ID of its board; empty while nothing says which one it is. */
public fun RocketSubject.unitId(known: List<KnownDevice>, nowMs: Long): String =
    (direct ?: lost)?.session?.identity?.value?.unitId ?: FirmwareStamp.record(this, known, nowMs)?.unitID.orEmpty()
