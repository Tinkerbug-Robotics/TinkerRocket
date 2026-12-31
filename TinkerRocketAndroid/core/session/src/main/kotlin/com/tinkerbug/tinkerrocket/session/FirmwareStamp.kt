package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.EspImage

/**
 * Three rockets, one base station (#1676 item 5): which board and firmware
 * each rocket on the dashboard runs, and whether the units disagree on the
 * commit. A rocket heard only through the base station never reports either
 * over LoRa, so its values come from the My Devices record: what the rocket
 * said the last time it was on a direct Bluetooth link. Port of iOS
 * `FirmwareStamp` and `FirmwareMismatchRow.units` (FleetFirmware.swift,
 * FleetDashboardComponents.swift).
 */
public object FirmwareStamp {

    /**
     * The commit part of a version stamp. Stamps read
     * `<sha>[-dirty]<board suffix>[bench suffix]+<build date>`, for example
     * `ee4fe786-dirty-v9-bench+20261019-1830`; only the sha says which source
     * the image came from, so that is all the mismatch check compares. Null
     * for an empty stamp or the out computer's "unknown" (FC unreachable).
     */
    public fun gitSha(version: String?): String? {
        val trimmed = version?.trim() ?: return null
        if (trimmed.isEmpty() || trimmed.equals("unknown", ignoreCase = true)) return null
        val sha = trimmed.takeWhile { it != '-' && it != '+' }
        return sha.ifEmpty { null }
    }

    /**
     * One unit's firmware for the mismatch check: who, and the stamp.
     * [rocket] is set on the two entries of a rocket whose own computers
     * disagree, and names that rocket.
     */
    public data class Unit(val label: String, val version: String?, val rocket: String? = null)

    /** Where every one of these lines sends the reader. The form `pinned_rows.json` pins. */
    public const val WHERE: String = "Settings › Firmware"

    /**
     * One sentence that says which unit to update, and where, or null when
     * every unit that reported a version is on the same commit (or fewer than
     * two reported) (#2157, `T10-S8`). Before this it listed the commits
     * ("Firmware differs — ee4fe786: Base 1, Booster · ab12cd34: Dart"), which
     * says neither. Pinned by
     * tests_cpp/fixtures/app_behavior/firmware_mismatch.json; iOS twin:
     * `FirmwareStamp.mismatchLine`.
     *
     *  - A rocket whose own two computers disagree comes first: its update
     *    did not finish, and running it again is the whole fix.
     *  - Otherwise the units on the older firmware are named, by the build
     *    time in the stamp. Only when every stamp has one, none is a
     *    developer's build, and the newest commit's builds are all later than
     *    every other's: a wrong "older" would send the reader to update the
     *    wrong unit.
     *  - Otherwise every unit is named, and none is called older.
     */
    public fun mismatchLine(units: List<Unit>): String? {
        val groups = LinkedHashMap<String, MutableList<Unit>>()
        for (unit in units) {
            val sha = gitSha(unit.version) ?: continue
            val list = groups.getOrPut(sha) { mutableListOf() }
            if (list.none { it.label == unit.label }) list += unit
        }
        if (groups.size < 2) return null

        groups.values.flatten().firstNotNullOfOrNull { it.rocket }?.let { rocket ->
            return "Firmware versions differ inside $rocket: run its firmware update again in $WHERE."
        }

        val newest = newestGroup(groups)
        if (newest == null) {
            val all = groups.values.flatten().map { it.label }
            return "Firmware versions differ: ${listed(all)} are not on the same release. " +
                "Update them all in $WHERE."
        }
        val older = groups.filterKeys { it != newest }
        val names = older.values.flatten().map { it.label }
        val one = names.size == 1
        return "Firmware versions differ: ${listed(names)} ${if (one) "is" else "are"} on " +
            "${if (older.size == 1) "an older release" else "older releases"} than " +
            "${listed(groups.getValue(newest).map { it.label })}. " +
            "Update ${if (one) "it" else "them"} in $WHERE."
    }

    /**
     * The commit whose builds are all later than every other commit's, or
     * null when the stamps cannot say (see [mismatchLine]).
     */
    private fun newestGroup(groups: Map<String, List<Unit>>): String? {
        val times = groups.mapValues { (_, units) ->
            units.map { unit ->
                val version = unit.version.orEmpty()
                if (DEVELOPER_MARKS.any { it in version }) return null
                RocketUpdatePlan.buildStamp(version) ?: return null
            }
        }
        val newest = times.maxByOrNull { it.value.max() }?.key ?: return null
        val earliest = times.getValue(newest).min()
        if (times.any { (sha, t) -> sha != newest && t.max() >= earliest }) return null
        return newest
    }

    /** A stamp with one of these is a developer's build, whose time says nothing about a release. */
    private val DEVELOPER_MARKS = listOf("-dirty", "-bench")

    /** "A", "A and B", "A, B, and C". */
    private fun listed(names: List<String>): String = when (names.size) {
        0 -> ""
        1 -> names[0]
        2 -> "${names[0]} and ${names[1]}"
        else -> names.dropLast(1).joinToString(", ") + ", and " + names.last()
    }

    /**
     * The Signal card's line for packets of our own rocket that the base
     * station could not read because the two run different firmware (#2157,
     * `T10-S8`). Once "Protocol mismatch: 12 packets dropped. Flash the rocket
     * and base station from the same build."
     */
    public fun unreadPacketsLine(count: Int): String =
        "The rocket and the base station are on different firmware: $count " +
            "${if (count == 1) "packet" else "packets"} could not be read. " +
            "Update both to the same release in $WHERE."

    /**
     * The units to compare: the base station first (it leads the line), then
     * each rocket on the dashboard. A direct link reports its own versions; a
     * relayed rocket's come from its My Devices record (its last Bluetooth
     * link). A rocket whose two computers share a commit is one entry.
     */
    public fun units(
        baseStation: FleetDevice<DeviceSession>?,
        rockets: List<RocketSubject>,
        knownDevices: List<KnownDevice>,
        nowMs: Long,
    ): List<Unit> {
        val out = mutableListOf<Unit>()
        baseStation?.let { bs ->
            out += Unit(bs.session.displayName, bs.session.identity.value.firmwareVersion)
        }
        for (subject in rockets) {
            val direct = subject.direct?.takeIf { it.session.isConnected.value }
            val oc: String?
            val fc: String?
            if (direct != null) {
                oc = direct.session.identity.value.firmwareVersion
                fc = direct.session.identity.value.fcFirmwareVersion
            } else {
                val rec = record(subject, knownDevices, nowMs) ?: continue
                oc = rec.ocFirmware
                fc = rec.fcFirmware
            }
            val ocSha = gitSha(oc)
            val fcSha = gitSha(fc)
            when {
                ocSha != null && fcSha != null && ocSha != fcSha -> {
                    out += Unit("${subject.name} OC", oc, rocket = subject.name)
                    out += Unit("${subject.name} FC", fc, rocket = subject.name)
                }
                ocSha != null -> out += Unit(subject.name, oc)
                else -> out += Unit(subject.name, fc)
            }
        }
        return out
    }

    /**
     * The My Devices record of a relayed rocket's board
     * ([KnownDeviceStore.heardBoard], iOS `heardBoard(_:now:)`): by the
     * hardware ID the base station relays, else by network and board ID.
     */
    public fun record(subject: RocketSubject, knownDevices: List<KnownDevice>, nowMs: Long): KnownDevice? {
        val key = subject.key ?: return null
        return KnownDeviceStore.heardBoard(
            knownDevices, key.networkId, key.rocketId, subject.freshestRelay?.remote,
            shared = subject.relays.any { it.remote.duplicateIdSuspected(nowMs) },
        )
    }

    /**
     * Board and firmware for a relayed rocket's section header, from its
     * record (what the rocket said on its last Bluetooth link):
     * "Board v9 · fw ee4fe786". Null when the record holds neither. The board
     * is the provisioned one, falling back to the image's own board suffix.
     *
     * No "last seen" here: while the rocket is heard over LoRa that read as
     * though it were not. The header's source line says when and over which
     * link it was last seen, once nothing hears it ([FleetDashboard.sourceLine]).
     */
    public fun identityLine(rec: KnownDevice): String? {
        val parts = mutableListOf<String>()

        val oc = rec.ocBoard ?: EspImage.boardSuffix(rec.ocFirmware)
        val fc = rec.fcBoard ?: EspImage.boardSuffix(rec.fcFirmware)
        when {
            oc != null && fc != null && !oc.equals(fc, ignoreCase = true) -> parts += "OC $oc / FC $fc"
            oc != null -> parts += "Board $oc"
            fc != null -> parts += "Board $fc"
        }

        val ocSha = gitSha(rec.ocFirmware)
        val fcSha = gitSha(rec.fcFirmware)
        when {
            ocSha != null && fcSha != null && ocSha != fcSha -> parts += "OC fw $ocSha / FC fw $fcSha"
            ocSha != null -> parts += "fw $ocSha"
            fcSha != null -> parts += "FC fw $fcSha"
        }

        if (parts.isEmpty()) return null
        return parts.joinToString(" · ")
    }

    /**
     * "5 seconds ago", "1 minute ago", "2 days ago": the largest whole unit,
     * like iOS's RelativeDateTimeFormatter (full style, en_US) for a past date.
     */
    internal fun relative(thenMs: Long, nowMs: Long): String {
        val s = maxOf(0L, (nowMs - thenMs) / 1000)
        val (n, unit) = when {
            s < 60 -> s to "second"
            s < 3_600 -> s / 60 to "minute"
            s < 86_400 -> s / 3_600 to "hour"
            s < 7 * 86_400 -> s / 86_400 to "day"
            s < 30 * 86_400 -> s / (7 * 86_400) to "week"
            s < 365 * 86_400 -> s / (30 * 86_400) to "month"
            else -> s / (365 * 86_400) to "year"
        }
        return "$n $unit${if (n == 1L) "" else "s"} ago"
    }
}
