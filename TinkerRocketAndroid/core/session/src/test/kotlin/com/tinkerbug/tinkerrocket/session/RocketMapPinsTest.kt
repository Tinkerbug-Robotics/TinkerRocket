package com.tinkerbug.tinkerrocket.session

import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertNull
import kotlin.test.assertTrue

/**
 * #1676 item 4: one map pin per rocket on the dashboard, titled by name, the
 * followed one marked (iOS `MapView.rocketPins`). The demo case (three
 * relayed rockets, three latched fixes) is in FleetSessionCompositionTest.
 */
class RocketMapPinsTest {

    private fun subject(nid: Int, rid: Int, name: String) = RocketSubject(
        id = RocketSubject.Identity.Known(RocketKey(nid, rid)),
        name = name,
        direct = null,
        relays = emptyList(),
    )

    private fun fix(rid: Int, lat: Double, sats: Int = 9, at: Long = 1_000L) =
        LastValidRocketFix(rocketId = rid, latitude = lat, longitude = -155.0, numSats = sats, fixEpochMillis = at)

    @Test
    fun onePinPerRocketWithAFix_titledByName_followedOneMarked() {
        val subjects = listOf(subject(7, 1, "Booster"), subject(7, 2, "Pad Rocket"), subject(7, 3, "Dart"))
        val fixes = mapOf(
            RocketKey(7, 1) to fix(1, 19.1),
            RocketKey(7, 2) to fix(2, 19.2, sats = 5, at = 2_000L),
            RocketKey(7, 3) to fix(3, 19.3),
        )
        val pins = RocketMapPins.build(subjects, fixes, focused = RocketKey(7, 2))

        assertEquals(listOf("Booster", "Pad Rocket", "Dart"), pins.map { it.title }, "dashboard order")
        assertEquals(listOf("Pad Rocket"), pins.filter { it.focused }.map { it.title })
        val pad = pins[1]
        assertEquals(19.2, pad.latitude)
        assertEquals(5, pad.numSats)
        assertEquals(2_000L, pad.fixEpochMillis)
    }

    @Test
    fun noFix_noPin_andAFixFromAnotherNetworkIsNotThisRocket() {
        val subjects = listOf(subject(7, 1, "Booster"), subject(7, 2, "Silent"))
        val fixes = mapOf(
            RocketKey(7, 1) to fix(1, 19.1),
            RocketKey(9, 2) to fix(2, 40.0),   // rocket 2 on another network
        )
        val pins = RocketMapPins.build(subjects, fixes, focused = null)
        assertEquals(listOf("Booster"), pins.map { it.title })
        assertTrue(pins.none { it.focused }, "nothing followed, nothing red")
    }

    @Test
    fun aRocketStillIdentifying_hasNoPin() {
        val identifying = RocketSubject(
            id = RocketSubject.Identity.Identifying("dev-1"),
            name = "identifying…",
            direct = null,
            relays = emptyList(),
        )
        val pins = RocketMapPins.build(listOf(identifying), mapOf(RocketKey(0, 0) to fix(0, 1.0)), null)
        assertTrue(pins.isEmpty())
    }

    @Test
    fun aHiddenRocket_leavesTheDashboard_andKeepsItsPin() {
        // The pin is how it is found: the map takes the scoped rockets.
        val scoped = listOf(subject(7, 1, "Booster"), subject(7, 2, "Dart"))
        val displayed = FleetDashboard.displayed(scoped, hidden = setOf(RocketKey(7, 2)), shown = scoped[0])
        assertEquals(listOf("Booster"), displayed.map { it.name })
        val fixes = mapOf(RocketKey(7, 1) to fix(1, 19.1), RocketKey(7, 2) to fix(2, 19.2))
        assertEquals(listOf("Booster", "Dart"), RocketMapPins.build(scoped, fixes, null).map { it.title })
    }

    @Test
    fun focusedKey_baseStationFollows_directLinkIsItself() {
        assertEquals(
            RocketKey(7, 2),
            RocketMapPins.focusedKey(isBaseStation = true, networkId = 7, rocketId = 0, focusRocketId = 2),
        )
        assertNull(RocketMapPins.focusedKey(isBaseStation = true, networkId = 7, rocketId = 0, focusRocketId = null))
        assertEquals(
            RocketKey(7, 3),
            RocketMapPins.focusedKey(isBaseStation = false, networkId = 7, rocketId = 3, focusRocketId = null),
        )
        assertNull(
            RocketMapPins.focusedKey(isBaseStation = false, networkId = 7, rocketId = 0, focusRocketId = null),
            "a board before its identity readback follows nothing",
        )
    }
}
