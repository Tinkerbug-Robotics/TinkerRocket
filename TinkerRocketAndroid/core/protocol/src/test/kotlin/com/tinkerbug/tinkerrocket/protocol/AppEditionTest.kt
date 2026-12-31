package com.tinkerbug.tinkerrocket.protocol

import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertNull
import kotlin.test.assertTrue

/**
 * The store / dev edition rules (AppEdition.kt). iOS twin:
 * `AppEditionTests.swift`, case for case. The edition is passed in, so the
 * store rules are checked from any build.
 */
class AppEditionTest {

    // ── Board family ────────────────────────────────────────────────────

    @Test
    fun `the revision letter names the family`() {
        assertEquals(BoardFamily.BEETLE, BoardFamily.fromRevision("M2"))
        assertEquals(BoardFamily.BEETLE, BoardFamily.fromRevision("M2 (asserted)"))
        assertEquals(BoardFamily.BEETLE, BoardFamily.fromRevision("m3"))
        assertEquals(BoardFamily.MANTIS, BoardFamily.fromRevision("V10"))
        assertEquals(BoardFamily.MANTIS, BoardFamily.fromRevision(" v9 "))
    }

    @Test
    fun `text that names no board is unknown`() {
        assertNull(BoardFamily.fromRevision(null))
        assertNull(BoardFamily.fromRevision(""))
        assertNull(BoardFamily.fromRevision("unknown"))
        assertNull(BoardFamily.fromRevision("M"))        // a letter with no revision
        assertNull(BoardFamily.fromRevision("Mantis"))
        assertNull(BoardFamily.fromRevision("B1"))       // not a family this app gates on
    }

    @Test
    fun `the provisioned board beats the firmware build`() {
        // A Beetle flashed with a V10 build still says what it is.
        assertEquals(
            BoardFamily.BEETLE,
            BoardFamily.of("M2", null, "3d1f5ca2-v10+20261120", null),
        )
        assertEquals(
            BoardFamily.MANTIS,
            BoardFamily.of(null, "V10", "", "3d1f5ca2-m2+20261120"),
        )
    }

    @Test
    fun `an unprovisioned board falls back to its firmware build`() {
        assertEquals(BoardFamily.BEETLE, BoardFamily.of(null, "", "3d1f5ca2-m2+20261120", ""))
        assertEquals(BoardFamily.MANTIS, BoardFamily.of(null, null, "", "d7017c0-v10+20260827-1919"))
        assertNull(BoardFamily.of(null, null, "unknown", "3d1f5ca2-dirty"))
    }

    // ── Features ────────────────────────────────────────────────────────

    @Test
    fun `the store edition has no fin or camera screens for any board`() {
        for (board in listOf(BoardFamily.BEETLE, BoardFamily.MANTIS, null)) {
            val f = AppFeatures(AppEdition.STORE, board)
            assertFalse(f.finControl, "$board")
            assertFalse(f.camera, "$board")
        }
    }

    @Test
    fun `the dev edition follows the board`() {
        assertFalse(AppFeatures(AppEdition.DEV, BoardFamily.BEETLE).finControl)
        assertFalse(AppFeatures(AppEdition.DEV, BoardFamily.BEETLE).camera)
        assertTrue(AppFeatures(AppEdition.DEV, BoardFamily.MANTIS).finControl)
        assertTrue(AppFeatures(AppEdition.DEV, BoardFamily.MANTIS).camera)
        // Cannot tell (nothing connected, a relay, an unprovisioned board):
        // the dev edition shows everything.
        assertTrue(AppFeatures(AppEdition.DEV, null).finControl)
        assertTrue(AppFeatures(AppEdition.DEV, null).camera)
    }

    @Test
    fun `the GNSS board is the dev edition's and not on a Beetle`() {
        for (board in listOf(BoardFamily.BEETLE, BoardFamily.MANTIS, null)) {
            assertFalse(AppFeatures(AppEdition.STORE, board).gnssBoard, "$board")
        }
        assertFalse(AppFeatures(AppEdition.DEV, BoardFamily.BEETLE).gnssBoard)
        assertTrue(AppFeatures(AppEdition.DEV, BoardFamily.MANTIS).gnssBoard)
        assertTrue(AppFeatures(AppEdition.DEV, null).gnssBoard)
    }

    @Test
    fun `the Beetle axes diagram shows where the board is a Beetle`() {
        for (board in listOf(BoardFamily.BEETLE, BoardFamily.MANTIS, null)) {
            assertTrue(AppFeatures(AppEdition.STORE, board).beetleAxesDiagram, "$board")
        }
        assertTrue(AppFeatures(AppEdition.DEV, BoardFamily.BEETLE).beetleAxesDiagram)
        assertFalse(AppFeatures(AppEdition.DEV, BoardFamily.MANTIS).beetleAxesDiagram)
        assertFalse(AppFeatures(AppEdition.DEV, null).beetleAxesDiagram)
    }

    @Test
    fun `the store edition supports the Beetle only`() {
        assertTrue(AppFeatures(AppEdition.STORE, BoardFamily.BEETLE).boardSupported)
        assertFalse(AppFeatures(AppEdition.STORE, BoardFamily.MANTIS).boardSupported)
        // A Beetle reads as unknown until its identity arrives: no warning yet.
        assertTrue(AppFeatures(AppEdition.STORE, null).boardSupported)
        for (board in listOf(BoardFamily.BEETLE, BoardFamily.MANTIS, null)) {
            assertTrue(AppFeatures(AppEdition.DEV, board).boardSupported)
        }
    }

    // ── Firmware catalog ────────────────────────────────────────────────

    private fun img(project: String, board: String?) = """
        {"file":"$project-${board ?: "any"}.bin","project":"$project",
         "version":"3d1f5ca2+1","chip_id":9,"chip":"ESP32-S3","size":644336,
         "sha256":"${"a".repeat(64)}"${if (board == null) "" else ""","board":"$board""""}}
    """.trimIndent()

    private val manifest: FirmwareManifest = FirmwareManifest.parse(
        """{"manifest_version":1,"tag":"fw-v1.0.0","images":[${
            listOf(
                img("flight_computer", "v10"), img("flight_computer", "m2"),
                img("flight_computer", null),
                img("out_computer", "v10"), img("out_computer", "m2"),
                img("base_station", "v3"), img("base_station", "v4"), img("base_station", "v5"),
            ).joinToString(",")
        }]}""",
    )!!

    private fun boards(project: String, edition: AppEdition, provisioned: String? = null) =
        FirmwareCatalog.forUnit(manifest, project, provisioned, edition).map { it.board }

    @Test
    fun `the store catalog offers only Beetle rocket images`() {
        assertEquals(listOf("m2", null), boards("flight_computer", AppEdition.STORE, "m2"))
        assertEquals(listOf<String?>("m2"), boards("out_computer", AppEdition.STORE, "m2"))
        // A Mantis connected to the store app is offered nothing of its own.
        assertEquals(listOf<String?>("m2"), boards("out_computer", AppEdition.STORE, "v10"))
        assertNull(FirmwareCatalog.best(manifest, "out_computer", "v10", AppEdition.STORE))
    }

    @Test
    fun `both catalogs offer a base station its own image`() {
        for (edition in AppEdition.entries) {
            for (board in listOf("v3", "v4", "v5")) {
                assertEquals(listOf<String?>(board), boards("base_station", edition, board))
            }
            assertEquals(emptyList(), boards("base_station", edition))
        }
    }

    @Test
    fun `the dev catalog is unchanged`() {
        assertEquals(listOf("v10", null, "m2"), boards("flight_computer", AppEdition.DEV, "v10"))
        assertEquals(setOf<String?>("m2", "v10"), boards("out_computer", AppEdition.DEV).toSet())
    }

    @Test
    fun `a rocket's settings follow the boards in it`() {
        val beetle = BoardFamily.BEETLE
        for (all in listOf(listOf(beetle), listOf(beetle, beetle))) {
            assertEquals(AppFeatures(AppEdition.DEV, beetle), AppFeatures.ofRocket(AppEdition.DEV, all), "$all")
        }
        val others = listOf(
            emptyList(), listOf(null), listOf(beetle, null), listOf(beetle, BoardFamily.MANTIS), listOf(BoardFamily.MANTIS),
        )
        for (families in others) {
            val features = AppFeatures.ofRocket(AppEdition.DEV, families)
            assertTrue(features.finControl && features.camera && features.antennaOffsetSetting, "$families")
            assertFalse(AppFeatures.ofRocket(AppEdition.STORE, families).finControl, "$families")
        }
    }

    /** User 2026-11-30: the Beetle flies its built-in antenna offset, so there is no setting for it. */
    @Test
    fun `the antenna offset setting is never shown for a Beetle`() {
        for (board in listOf(BoardFamily.BEETLE, BoardFamily.MANTIS, null)) {
            assertFalse(AppFeatures(AppEdition.STORE, board).antennaOffsetSetting, "$board")
        }
        assertFalse(AppFeatures(AppEdition.DEV, BoardFamily.BEETLE).antennaOffsetSetting)
        assertTrue(AppFeatures(AppEdition.DEV, BoardFamily.MANTIS).antennaOffsetSetting)
        assertTrue(AppFeatures(AppEdition.DEV, null).antennaOffsetSetting)
    }

    /** #2157, T08-S13: by the board that flew, and only names the picker has. */
    @Test
    fun `a flight's chart leaves out what its board doesn't have`() {
        val hidden = AppFeatures(AppEdition.DEV, BoardFamily.BEETLE).hiddenChartColumns
        assertEquals(
            setOf(
                "Roll Command (deg)", "FC Flight Stabilization Enabled", "FC Guidance Enabled",
                "EKF Ticks", "EKF Shock Gate Trips",
            ),
            hidden,
        )
        assertEquals(emptySet(), hidden - FlightCsvData.columnGroups.flatMap { it.columns }.toSet())
        for (board in listOf(BoardFamily.BEETLE, BoardFamily.MANTIS, null)) {
            assertEquals(hidden, AppFeatures(AppEdition.STORE, board).hiddenChartColumns, "$board")
        }
        assertEquals(emptySet(), AppFeatures(AppEdition.DEV, BoardFamily.MANTIS).hiddenChartColumns)
        assertEquals(emptySet(), AppFeatures(AppEdition.DEV, null).hiddenChartColumns)
    }

    /** User 2026-11-30: no Rail Current card without a camera or fins. */
    @Test
    fun `the rail current card follows the camera and the fins`() {
        for (board in listOf(BoardFamily.BEETLE, BoardFamily.MANTIS, null)) {
            assertFalse(AppFeatures(AppEdition.STORE, board).railCurrent, "$board")
        }
        assertFalse(AppFeatures(AppEdition.DEV, BoardFamily.BEETLE).railCurrent)
        assertTrue(AppFeatures(AppEdition.DEV, BoardFamily.MANTIS).railCurrent)
        assertTrue(AppFeatures(AppEdition.DEV, null).railCurrent)
    }

    /**
     * #2157, T10-S4: the app on GitHub is the dev edition's, so only the dev
     * edition is offered it. Android only: iOS has no such check.
     */
    @Test
    fun `only the dev edition is offered the app on GitHub`() {
        assertTrue(AppFeatures.offersAppUpdate(AppEdition.DEV))
        assertFalse(AppFeatures.offersAppUpdate(AppEdition.STORE))
    }
}
