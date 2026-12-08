package com.tinkerbug.tinkerrocket.session

import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertNull
import kotlin.test.assertTrue

/**
 * #1676 items 2 and 3, the registry side of three rockets on one base
 * station: the free radio ID the setup dialog pre-fills, and the "Same ID
 * as …" badge in My Devices. Port of the matching iOS
 * MultiRocketRegistryTests cases (the fleet half is in
 * FleetSessionCompositionTest and RocketRosterTest).
 */
class MultiRocketRegistryTest {

    private fun store(): KnownDeviceStore = KnownDeviceStore(InMemoryKnownStorage())

    private fun KnownDeviceStore.addRocket(unitID: String, name: String, nid: Int = 7, rid: Int) =
        deviceDidReportIdentity(
            unitID = unitID, name = name, deviceType = BleDeviceType.ROCKET,
            networkID = nid, rocketID = rid, pusher = null,
        )

    // ── Next free rocket ID (item 2) ─────────────────────────────────────

    @Test
    fun rocketIDsInUse_otherRocketsOnTheSameNetworkOnly() {
        val s = store()
        s.addRocket("aaa", "Booster", rid = 1)
        s.addRocket("bbb", "Dart", rid = 2)
        s.addRocket("ccc", "Elsewhere", nid = 9, rid = 3)
        s.deviceDidReportIdentity("bs1", "Base", BleDeviceType.BASE_STATION, 7, 0, null)

        assertEquals(setOf(1, 2), s.rocketIDsInUse(networkID = 7, excluding = "new"))
        assertEquals(
            setOf(2), s.rocketIDsInUse(networkID = 7, excluding = "aaa"),
            "the rocket being set up does not block its own ID",
        )
    }

    @Test
    fun rocketIDsInUse_countsAQueuedIDChange() {
        val s = store()
        s.addRocket("aaa", "Booster", rid = 1)
        s.setRocketId(4, "aaa", pusher = null) // offline: queued
        assertEquals(
            setOf(4), s.rocketIDsInUse(networkID = 7, excluding = "new"),
            "the target ID is the one that will collide",
        )
    }

    @Test
    fun rocketIDsInUse_countsAnUnknownTypeRecordWithAnID() {
        // Pre-"dt" firmware reports no type; its rocket ID still counts.
        val s = store()
        s.deviceDidReportIdentity("old", "Legacy", BleDeviceType.UNKNOWN, 7, 5, null)
        assertEquals(setOf(5), s.rocketIDsInUse(networkID = 7, excluding = "new"))
    }

    @Test
    fun lowestFreeRocketID_fromOne() {
        assertEquals(1, KnownDeviceStore.lowestFreeRocketID(emptySet()))
        assertEquals(2, KnownDeviceStore.lowestFreeRocketID(setOf(1, 3)))
        assertEquals(4, KnownDeviceStore.lowestFreeRocketID(setOf(1, 2, 3)))
        assertEquals(1, KnownDeviceStore.lowestFreeRocketID((1..254).toSet()), "none free: 1, as iOS")
    }

    @Test
    fun provisioningRocketID_keepsAFreeReportedID_elseNextFree() {
        assertEquals(5, KnownDeviceStore.provisioningRocketID(reported = 5, taken = setOf(1, 2)))
        assertEquals(
            3, KnownDeviceStore.provisioningRocketID(reported = 1, taken = setOf(1, 2)),
            "a factory-default ID 1 already in use must not be pre-filled",
        )
        assertEquals(2, KnownDeviceStore.provisioningRocketID(reported = 0, taken = setOf(1)))
        assertEquals(1, KnownDeviceStore.provisioningRocketID(reported = 255, taken = emptySet()))
    }

    // ── "Same ID as …" (item 3) ──────────────────────────────────────────

    @Test
    fun sameRocketID_sameIDOnly() {
        val s = store()
        s.addRocket("aaa", "Booster", rid = 1)
        s.addRocket("bbb", "Twin", rid = 1)
        s.addRocket("ccc", "Fourth", rid = 4) // asks for rid 1's slot: not a conflict
        s.addRocket("ddd", "Dart", rid = 2)
        s.addRocket("eee", "Far", nid = 9, rid = 1) // other network

        val same = s.sameRocketID("aaa")
        assertEquals(listOf("bbb"), same.map { it.unitID })
        assertTrue(
            s.sameRocketID("ccc").isEmpty(),
            "the base station gives a rocket whose slot is taken a free one",
        )
        assertTrue(s.sameRocketID("ddd").isEmpty())
        assertEquals("Same ID as Twin", KnownDeviceStore.sameIDBadge(same))
    }

    @Test
    fun sameRocketID_threeRocketsOnOneToThree_haveNone() {
        val s = store()
        s.addRocket("aaa", "Booster", rid = 1)
        s.addRocket("bbb", "Pad Rocket", rid = 2)
        s.addRocket("ccc", "Dart", rid = 3)
        for (id in listOf("aaa", "bbb", "ccc")) {
            assertNull(KnownDeviceStore.sameIDBadge(s.sameRocketID(id)), id)
        }
    }

    @Test
    fun sameIDBadge_namesEveryBoard_unnamedByUnitID() {
        val s = store()
        s.addRocket("aaa", "Booster", rid = 1)
        s.addRocket("bbb", "Twin", rid = 1)
        s.addRocket("c3c3", "", rid = 1)
        // In the registry's order (sorted by name, so the unnamed one first).
        assertEquals("Same ID as c3c3, Twin", KnownDeviceStore.sameIDBadge(s.sameRocketID("aaa")))
    }

    @Test
    fun sameRocketID_followsAQueuedIDChange_andSkipsBaseStations() {
        val s = store()
        s.addRocket("aaa", "Booster", rid = 1)
        s.addRocket("bbb", "Sustainer", rid = 2)
        s.deviceDidReportIdentity("bs1", "Base", BleDeviceType.BASE_STATION, 7, 0, null)
        assertTrue(s.sameRocketID("aaa").isEmpty())
        assertTrue(s.sameRocketID("bs1").isEmpty(), "a base station has no rocket ID to share")

        // Moving Sustainer onto ID 1 while it is offline already collides.
        s.setRocketId(1, "bbb", pusher = null)
        assertEquals(listOf("bbb"), s.sameRocketID("aaa").map { it.unitID })
        assertEquals(
            listOf("bbb"),
            KnownDeviceStore.sameRocketIDIn(s.devices.value, "aaa").map { it.unitID },
            "the list form a screen uses gives the same answer",
        )
    }
}
