package com.tinkerbug.tinkerrocket.protocol

/*
 * Which app this build is, and what it shows for the rocket it talks to.
 * iOS twin: AppEdition.swift — keep the two in step.
 *
 * One codebase, two editions (docs/app-editions.md):
 *
 *   STORE  The Play Store app, com.tinkerbug.rocket, "Tinker Rocket".
 *          Supports the Beetle only, the first flight computer
 *          released. The `store` product flavor (BuildConfig.TR_STORE).
 *   DEV    Every board. The `dev` flavor, com.tinkerbug.tinkerrocket,
 *          "Tinker Rocket Dev": the app already sideloaded on the bench
 *          phones, so its flights and settings stay where they are.
 *
 * A feature here follows what the BOARD has, not just the edition. The board
 * files say it: board_m2.h has "no servos -- no fin control" and no camera
 * channel; board_v10.h has three servo outputs and a GoPro/RunCam port. So the
 * dev edition hides the fin and camera screens too while a Beetle is the
 * rocket in front of it, and shows them when it cannot tell.
 *
 * The edition is passed in rather than read here: this module cannot see the
 * app's BuildConfig, and passing it is what lets the store rules be tested
 * from any build.
 */

public enum class AppEdition { STORE, DEV }

/** The family a board revision names, from its letter: "M2", "M2 (asserted)", "M3", "V10". */
public enum class BoardFamily(
    /** What the app calls such a board. */
    public val displayName: String,
) {
    /** The M family: the Beetle (M2 = Beetle V2, M3 = Beetle V3). */
    BEETLE("Beetle"),

    /** The V family: the Mantis (V10, V11) and the V boards before it (V9). */
    MANTIS("Mantis"),
    ;

    public companion object {
        /**
         * Null when the text names no family this app knows: empty,
         * unprovisioned, or a letter without a revision number after it.
         */
        public fun fromRevision(revision: String?): BoardFamily? {
            val r = revision?.trim()?.uppercase() ?: return null
            if (r.length < 2 || !r[1].isDigit()) return null
            return when (r[0]) {
                'M' -> BEETLE
                'V' -> MANTIS
                else -> null
            }
        }

        /**
         * The rocket's family from everything the link says about it, best
         * source first: what each board was PROVISIONED as (#773 step 2), then
         * the board its running firmware was built for — every board
         * provisioned before #773 reports no revision, so that fallback is the
         * ordinary case.
         */
        public fun of(
            fcBoard: String?,
            ocBoard: String?,
            fcFirmware: String?,
            ocFirmware: String?,
        ): BoardFamily? =
            fromRevision(fcBoard)
                ?: fromRevision(ocBoard)
                ?: fromRevision(EspImage.boardSuffix(fcFirmware))
                ?: fromRevision(EspImage.boardSuffix(ocFirmware))
    }
}

/**
 * What this build shows for the rocket in front of it. [board] is null when
 * nothing is connected, on a base station relay, or for a board that has not
 * said what it is.
 */
public data class AppFeatures(val edition: AppEdition, val board: BoardFamily?) {

    /**
     * The fin servos and everything that only reaches the fins through them:
     * servo control, PID gains, servo calibration, control mode, roll
     * control, roll profile, flight stabilization, fin layout, Servo Test and Ground
     * Test (and Drift Cast's send, which iOS has and Android has not ported).
     * The Beetle has no servo outputs.
     */
    public val finControl: Boolean
        get() = when (edition) {
            AppEdition.STORE -> false
            AppEdition.DEV -> board != BoardFamily.BEETLE
        }

    /**
     * The camera (GoPro / RunCam): its settings, the Start camera control,
     * the Status card's Camera badge, the camera in the rocket's summary, and
     * the pre-flight "camera recording" check. The Beetle has no camera port.
     */
    public val camera: Boolean
        get() = when (edition) {
            AppEdition.STORE -> false
            AppEdition.DEV -> board != BoardFamily.BEETLE
        }

    /**
     * The dashboard's Rail Current card: the camera and servo load currents
     * (user 2026-11-30). A board with neither a camera nor fin servos (the
     * Beetle) has nothing on those rails.
     */
    public val railCurrent: Boolean
        get() = camera || finControl

    /**
     * Settings' GNSS antenna offset. The Beetle's patch antenna is part of the
     * board, so its flight computer always flies the offset measured on the
     * layout (firmware board_m2.h) and has no setting.
     */
    public val antennaOffsetSetting: Boolean
        get() = when (edition) {
            AppEdition.STORE -> false
            AppEdition.DEV -> board != BoardFamily.BEETLE
        }

    /**
     * The GNSS board (gnss-sdr-dev, on the flight computer's J1): its IMU's
     * mounting and accelerometer calibration on the six-face screen, and the
     * commands that run it. A development board only: the Beetle carries its
     * own receiver (the PX100) and has no place for one (user 2026-12-20).
     */
    public val gnssBoard: Boolean
        get() = when (edition) {
            AppEdition.STORE -> false
            AppEdition.DEV -> board != BoardFamily.BEETLE
        }

    /**
     * The columns of a flight's CSV that its chart doesn't offer: what fin
     * control was told to do, and the navigation filter's own counters, which
     * are for development. [board] is the flight's own (`SavedFlight.boardFamily`),
     * whatever is connected.
     */
    public val hiddenChartColumns: Set<String>
        get() = if (finControl) emptySet() else setOf(
            "Roll Command (deg)",
            "FC Flight Stabilization Enabled",
            "FC Guidance Enabled",      // before the rename to flight stabilization
            "EKF Ticks",
            "EKF Shock Gate Trips",
        )

    /**
     * The picture of the board's axes, on the six-face screen and in IMU
     * Mounting's manual mode (BoardAxes). It is a picture of
     * the Beetle, so it shows where the board is one: always in the store
     * edition, and in the dev edition while a Beetle is connected. Any other
     * board gets the axes in a line of text.
     */
    public val beetleAxesDiagram: Boolean
        get() = when (edition) {
            AppEdition.STORE -> true
            AppEdition.DEV -> board == BoardFamily.BEETLE
        }

    /**
     * Whether this edition supports the rocket at all. The store edition
     * supports the Beetle only; an unknown board gets the benefit of the
     * doubt, because a Beetle reads as unknown until its identity arrives.
     */
    public val boardSupported: Boolean
        get() = edition != AppEdition.STORE || board == null || board == BoardFamily.BEETLE

    public companion object {
        /**
         * What a rocket's settings screen shows, whatever is connected: for a
         * rocket with boards ([families]) that are all Beetles, what a Beetle
         * has; else what the edition shows for an unknown board.
         */
        public fun ofRocket(edition: AppEdition, families: List<BoardFamily?>): AppFeatures =
            AppFeatures(edition, families.distinct().singleOrNull()?.takeIf { it == BoardFamily.BEETLE })

        /**
         * Whether to offer a release image in the firmware catalog. The store
         * edition offers rocket images for the Beetle only (plus images built
         * for every board, which carry no board suffix). Neither edition
         * leaves out a base station's; [FirmwareCatalog.forUnit] picks those
         * by board.
         */
        public fun offersFirmware(image: FirmwareImage, edition: AppEdition): Boolean {
            if (edition != AppEdition.STORE || image.project == EspImage.PROJECT_BS) return true
            val board = image.board ?: return true
            return BoardFamily.fromRevision(board) == BoardFamily.BEETLE
        }

        /**
         * Whether this edition looks on GitHub for a newer app and offers it
         * on the front page ("Update available", `UpdateChecker`). Only the
         * dev edition does: what GitHub holds is the dev edition's APK, which
         * a phone with the store edition would install as a second app
         * without its rockets and flights. Google Play updates the store
         * edition (#2157 `T10-S4`). No iOS twin: that app has no such check.
         */
        public fun offersAppUpdate(edition: AppEdition): Boolean = edition == AppEdition.DEV
    }
}
