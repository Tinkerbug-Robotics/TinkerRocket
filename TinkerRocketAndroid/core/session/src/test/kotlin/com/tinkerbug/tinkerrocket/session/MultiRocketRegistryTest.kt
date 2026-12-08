package com.tinkerbug.tinkerrocket.session

import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertNotNull
import kotlin.test.assertNull
import kotlin.test.assertTrue

/**
 * #1676 items 2 and 3, the registry side of three rockets on one base
 * station: the free radio ID the setup dialog pre-fills, and the "Same ID
 * as …" badge in My Devices. Port of the matching iOS
 * MultiRocketRegistryTests cases (the fleet half is in
 * FleetSessionCompositionTest and RocketRosterTest). Item 5's firmware and
 * board copy, the registry half, is at the end.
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

    // ── Firmware and boards from the last Bluetooth link (item 5) ────────

    private val t0 = 1_800_000_000_000L

    private fun refSeconds(epochMs: Long): Double =
        epochMs / 1000.0 - KnownDevice.REFERENCE_DATE_EPOCH_SECONDS

    @Test
    fun identityReadback_keepsTheBoardsOwnFirmware_andStampsWhen() {
        var now = t0
        val s = KnownDeviceStore(InMemoryKnownStorage(), nowEpochMillis = { now })
        s.deviceDidReportIdentity("aaa", "Booster", BleDeviceType.ROCKET, 7, 1, null, firmware = "ee4fe786-v9+20261019-1830")
        val rec = assertNotNull(s.device("aaa"))
        assertEquals("ee4fe786-v9+20261019-1830", rec.ocFirmware)
        assertEquals(t0, rec.firmwareSeenEpochMillis)

        // Pre-#8 firmware sends no "fw": what an earlier link said stays.
        now = t0 + 60_000
        s.deviceDidReportIdentity("aaa", "Booster", BleDeviceType.ROCKET, 7, 1, null, firmware = "")
        s.deviceDidReportIdentity("aaa", "Booster", BleDeviceType.ROCKET, 7, 1, null)
        val kept = assertNotNull(s.device("aaa"))
        assertEquals("ee4fe786-v9+20261019-1830", kept.ocFirmware)
        assertEquals(t0, kept.firmwareSeenEpochMillis, "nothing new was learned")
        assertEquals(t0 + 60_000, kept.lastSeenEpochMillis)
    }

    @Test
    fun flightComputerReadback_keepsTheLastGoodVersion_writesBoardsAsReported() {
        var now = t0
        val s = KnownDeviceStore(InMemoryKnownStorage(), nowEpochMillis = { now })
        s.addRocket("aaa", "Booster", rid = 1)
        s.deviceDidReportFlightComputer("aaa", fcFirmware = "ab12cd34-v9+20261001-0900", fcBoard = "V9", ocBoard = "V9")
        assertEquals("ab12cd34-v9+20261001-0900", s.device("aaa")?.fcFirmware)
        assertEquals("V9", s.device("aaa")?.fcBoard)

        // The OC could not reach the FC this time: "unknown" is not a version.
        now = t0 + 1_000
        s.deviceDidReportFlightComputer("aaa", fcFirmware = "unknown", fcBoard = null, ocBoard = "V10")
        val rec = assertNotNull(s.device("aaa"))
        assertEquals("ab12cd34-v9+20261001-0900", rec.fcFirmware)
        assertNull(rec.fcBoard, "unprovisioned is a real answer and replaces the old board")
        assertEquals("V10", rec.ocBoard)
        assertEquals(t0 + 1_000, rec.firmwareSeenEpochMillis)
        s.deviceDidReportFlightComputer("aaa", fcFirmware = "", fcBoard = null, ocBoard = null)
        assertEquals("ab12cd34-v9+20261001-0900", s.device("aaa")?.fcFirmware)
    }

    @Test
    fun firmwareCopy_persistsUnderTheIosKeys() {
        val storage = InMemoryKnownStorage()
        val s = KnownDeviceStore(storage, nowEpochMillis = { t0 })
        s.deviceDidReportIdentity("aaa", "Booster", BleDeviceType.ROCKET, 7, 1, null, firmware = "ee4fe786+20261019-1830")
        s.deviceDidReportFlightComputer("aaa", "ab12cd34+20261001-0900", fcBoard = "M2", ocBoard = "V10")
        val json = assertNotNull(storage.loadDevicesJson())
        for (key in listOf("ocFirmware", "fcFirmware", "ocBoard", "fcBoard", "firmwareSeen")) {
            assertTrue("\"$key\"" in json, "$key in $json")
        }

        val rec = assertNotNull(KnownDeviceStore(storage).device("aaa"))
        assertEquals("ee4fe786+20261019-1830", rec.ocFirmware)
        assertEquals("ab12cd34+20261001-0900", rec.fcFirmware)
        assertEquals("V10", rec.ocBoard)
        assertEquals("M2", rec.fcBoard)
        assertEquals(t0, rec.firmwareSeenEpochMillis)
    }

    @Test
    fun iosRecords_withAndWithoutTheFirmwareKeys_decode() {
        // What iOS writes: Swift property names, Date as reference-date seconds.
        val seen = refSeconds(t0)
        val storage = InMemoryKnownStorage()
        storage.saveDevicesJson(
            """[{"unitID":"old","name":"Legacy","deviceType":"R","networkID":7,"rocketID":2,"provisioned":true,"lastSeen":$seen},""" +
                """{"unitID":"new","name":"Dart","deviceType":"R","networkID":7,"rocketID":3,"provisioned":true,""" +
                """"ocFirmware":"ee4fe786-v9+20261019-1830","fcFirmware":"ee4fe786-v9+20261019-1830",""" +
                """"ocBoard":"v9","fcBoard":"v9","firmwareSeen":$seen}]""",
        )
        val s = KnownDeviceStore(storage)
        val old = assertNotNull(s.device("old"), "a record from before #1676 is kept")
        assertNull(old.ocFirmware)
        assertNull(old.firmwareSeenEpochMillis)
        assertFalse(old.ocBoard != null || old.fcBoard != null || old.fcFirmware != null)
        val new = assertNotNull(s.device("new"))
        assertEquals("v9", new.fcBoard)
        assertEquals(t0, new.firmwareSeenEpochMillis)
        assertEquals(
            "Board v9 · fw ee4fe786 · last seen over Bluetooth 1 hour ago",
            FirmwareStamp.identityLine(new, t0 + 3_600_000),
        )
    }
}
