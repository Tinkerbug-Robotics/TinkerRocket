package com.tinkerbug.tinkerrocket.protocol

import kotlin.math.pow
import kotlin.math.sqrt

/** #1099: null for NaN/±inf, which the JSON writer refuses. */
internal fun Double?.finiteOrNull(): Double? = this?.takeIf { it.isFinite() }

/**
 * Device type auto-detected from binary log data — port of iOS `DeviceType`.
 */
public enum class DeviceType {
    /** ISM6HG256 22-byte IMU payload. */
    MINI,

    /** ICM45686 36-byte IMU payload + separate H3LIS331 high-G. */
    LEGACY,
}

/** Port of iOS `CSVError.noData` — the log contains no parseable rows. */
public class CsvNoDataException : Exception("binary log contains no usable data")


/**
 * Generate CSV files (and the flight-summary sidecar) from binary log bytes.
 * One row per IMU update; other sensors forward-filled.  Supports both Mini
 * (ISM6HG256) and Legacy (ICM45686 + H3LIS331) devices.
 *
 * Direct port of iOS TinkerRocketApp/Models/CSVGenerator.swift — the iOS
 * source is the behavioral reference, including regression-pinned oddities
 * (#142 apogee gate fallback, #196 burnout-flag-only, #514 comma-free column
 * names + quat-blank rule, #529 ekf_ticks blank-vs-0).  Pure JVM: output goes
 * to an [Appendable] sink, no file I/O.
 */
public class CsvGenerator {

    /**
     * Detect device type by inspecting the first IMU frame's payload size.
     * Legacy ICM45686 = 36 bytes, Mini ISM6HG256 = 22 bytes.
     */
    public fun detectDeviceType(frames: List<MessageFrame>): DeviceType {
        val imuFrame = frames.firstOrNull { it.type == MsgType.IMU } ?: return DeviceType.MINI
        return if (imuFrame.payload.size >= 36) DeviceType.LEGACY else DeviceType.MINI
    }

    /**
     * Convenience for tests / in-memory use: parse [binary], render the whole
     * CSV into a String and return it with the [FlightSummary].
     */
    public fun writeCsv(binary: ByteArray): Pair<String, FlightSummary> {
        val sb = StringBuilder()
        val summary = generateCsv(binary, sb)
        return sb.toString() to summary
    }

    /** Parse [binary] into frames, then stream the CSV into [sink]. */
    public fun generateCsv(
        binary: ByteArray,
        sink: Appendable,
        progressCallback: ((Double) -> Unit)? = null,
    ): FlightSummary = generateCsv(MessageParser.parse(binary), sink, progressCallback)

    /**
     * Port of iOS `generateCSV(from:to:progressCallback:)`.
     *
     * @throws CsvNoDataException when no frames, no IMU frames, or no IMU
     *   frames survive the pre-launch trim (iOS `CSVError.noData`).
     */
    public fun generateCsv(
        frames: List<MessageFrame>,
        sink: Appendable,
        progressCallback: ((Double) -> Unit)? = null,
    ): FlightSummary = generate(frames, sink, progressCallback)

    /** The summary alone, for a flight whose CSV is already saved. */
    public fun summary(binary: ByteArray): FlightSummary = generate(MessageParser.parse(binary), null, null)

    private fun generate(
        frames: List<MessageFrame>,
        sink: Appendable?,
        progressCallback: ((Double) -> Unit)?,
    ): FlightSummary {
        if (frames.isEmpty()) throw CsvNoDataException()

        // 2. Detect device type
        val deviceType = detectDeviceType(frames)

        // 3. Configure sensor converter with rotation from status query
        val converter = SensorConverter()
        configureRotation(converter, deviceType, frames)

        // 4. Convert frames to SI units (unparseable frames skipped, like iOS
        //    catch-and-continue — the Kotlin decoders return null instead of
        //    throwing).
        val gnssData = ArrayList<Timed<GnssDataSi>>()
        val imuData = ArrayList<Timed<Ism6Hg256DataSi>>()
        val baroData = ArrayList<Timed<Bmp585DataSi>>()
        val magData = ArrayList<Timed<Mmc5983MaDataSi>>()
        val powerData = ArrayList<Timed<PowerDataSi>>()
        val nonSensorData = ArrayList<Timed<NonSensorDataSi>>()
        val highGData = ArrayList<Timed<SensorConverter.HighGDataSi>>()  // Legacy only
        val alongData = ArrayList<Pair<Long, Double>>()  // toward the nose, for the summary
        val thrustAxis = FlightNumbers.ThrustAxis(statusQuery(frames))
        var lowGRailed = false

        for (frame in frames) {
            when (frame.type) {
                MsgType.GNSS -> {
                    // GNSS struct is the same for both devices
                    val raw = GnssData.decode(frame.payload) ?: continue
                    gnssData.add(Timed(raw.timeUs, converter.convertGNSS(raw)))
                }

                MsgType.IMU -> when (deviceType) {
                    DeviceType.MINI -> {
                        val raw = Ism6hg256Data.decode(frame.payload) ?: continue
                        val si = converter.convertISM6HG256(raw)
                        imuData.add(Timed(raw.timeUs, si))
                        val nearRail = thrustAxis.isNearRail(raw)
                        lowGRailed = lowGRailed || nearRail
                        alongData.add(raw.timeUs to thrustAxis.accel(si, highG = nearRail))
                    }
                    DeviceType.LEGACY -> {
                        val raw = LegacyIcm45686Data.decode(frame.payload) ?: continue
                        val si = converter.convertLegacyICM45686(raw)
                        imuData.add(Timed(raw.timeUs, si))
                        alongData.add(raw.timeUs to si.lowGAccX)
                    }
                }

                MsgType.BARO -> when (deviceType) {
                    DeviceType.MINI -> {
                        val raw = Bmp585Data.decode(frame.payload) ?: continue
                        baroData.add(Timed(raw.timeUs, converter.convertBMP585(raw)))
                    }
                    DeviceType.LEGACY -> {
                        val raw = LegacyMs5611Data.decode(frame.payload) ?: continue
                        baroData.add(Timed(raw.timeUs, converter.convertLegacyMS5611(raw)))
                    }
                }

                MsgType.MAG -> when (deviceType) {
                    DeviceType.MINI -> {
                        val raw = Mmc5983Data.decode(frame.payload) ?: continue
                        magData.add(Timed(raw.timeUs, converter.convertMMC5983MA(raw)))
                    }
                    DeviceType.LEGACY -> {
                        val raw = LegacyLis3mdlData.decode(frame.payload) ?: continue
                        magData.add(Timed(raw.timeUs, converter.convertLegacyLIS3MDL(raw)))
                    }
                }

                MsgType.IIS2MDC -> {
                    // New Mini PCB rev: IIS2MDC replaces MMC5983MA.  Converter
                    // output type is Mmc5983MaDataSi so the downstream Magnetic
                    // Field X/Y/Z (µT) columns emit the same way regardless of
                    // which mag chip is fitted.
                    val raw = Iis2mdcData.decode(frame.payload) ?: continue
                    magData.add(Timed(raw.timeUs, converter.convertIIS2MDC(raw)))
                }

                MsgType.POWER -> {
                    // Power encoding is the same for both devices
                    val raw = PowerData.decode(frame.payload) ?: continue
                    powerData.add(Timed(raw.timeUs, converter.convertPOWER(raw)))
                }

                MsgType.NON_SENSOR -> when (deviceType) {
                    DeviceType.MINI -> {
                        val raw = NonSensorData.decode(frame.payload) ?: continue
                        nonSensorData.add(Timed(raw.timeUs, converter.convertNonSensor(raw)))
                    }
                    DeviceType.LEGACY -> {
                        val raw = LegacyNonSensorData.decode(frame.payload) ?: continue
                        nonSensorData.add(Timed(raw.timeUs, converter.convertLegacyNonSensor(raw)))
                    }
                }

                MsgType.HIGH_G_LEGACY -> {
                    // Legacy-only high-G accelerometer
                    val raw = LegacyH3lis331Data.decode(frame.payload) ?: continue
                    highGData.add(Timed(raw.timeUs, converter.convertLegacyH3LIS331(raw)))
                }

                else -> {} // Skip non-sensor messages
            }
        }

        // 5. The pad pressure, from the baro readings before the ignition
        //    (BaroApogee.groundPressure, as iOS).
        val groundPressure = BaroApogee.groundPressure(
            baroData.map { it.timeUs to it.data.pressure },
            nonSensorData.firstOrNull { it.data.launchFlag }?.timeUs,
        )

        // 6. Determine time range from IMU timestamps (one row per IMU update)
        if (imuData.isEmpty()) throw CsvNoDataException()

        // Sort all sensor data by timestamp
        gnssData.sortBy { it.timeUs }
        imuData.sortBy { it.timeUs }
        baroData.sortBy { it.timeUs }
        magData.sortBy { it.timeUs }
        powerData.sortBy { it.timeUs }
        nonSensorData.sortBy { it.timeUs }
        highGData.sortBy { it.timeUs }
        alongData.sortBy { it.first }

        // If launch was detected, start CSV 4 seconds before launch to avoid
        // hundreds of seconds of dead pre-launch rows when the MRAM buffer
        // spans a long boot period.
        val preLaunchPadding = 4_000_000L  // 4 seconds in μs
        val launchTimestamp = nonSensorData.firstOrNull { it.data.launchFlag }?.timeUs

        val firstImuTime = imuData.first().timeUs
        val firstTime: Long = if (launchTimestamp != null && launchTimestamp > preLaunchPadding) {
            maxOf(firstImuTime, launchTimestamp - preLaunchPadding)
        } else {
            firstImuTime
        }

        // Filter out frames before the valid window
        gnssData.removeAll { it.timeUs < firstTime }
        imuData.removeAll { it.timeUs < firstTime }
        baroData.removeAll { it.timeUs < firstTime }
        magData.removeAll { it.timeUs < firstTime }
        powerData.removeAll { it.timeUs < firstTime }
        nonSensorData.removeAll { it.timeUs < firstTime }
        highGData.removeAll { it.timeUs < firstTime }

        if (imuData.isEmpty()) throw CsvNoDataException()

        // 8. Write CSV header
        sink?.append(buildCsvHeader())

        // 9. Generate one row per IMU update, forward-filling other sensors
        val totalRows = imuData.size
        var rowsWritten = 0

        // Track flight summary stats (the max altitude comes after the rows,
        // from BaroApogee.maxAltitude)
        var maxSpeed: Double? = null
        var launchTimeUs: Long? = null
        var burnoutTimeUs: Long? = null  // first NSF_BURNOUT flag latch (#196)
        var apogeeTimeUs: Long? = null

        // Running indices for forward-fill (O(n+m) total)
        var gnssIdx = -1
        var baroIdx = -1
        var magIdx = -1
        var powerIdx = -1
        var nsIdx = -1
        var highGIdx = -1

        val progressBatch = 500  // iOS batch flush + progress cadence

        for (imuSample in imuData) {
            val t = imuSample.timeUs

            // Advance each index to the last sample at or before t
            while (gnssIdx + 1 < gnssData.size && gnssData[gnssIdx + 1].timeUs <= t) gnssIdx++
            while (baroIdx + 1 < baroData.size && baroData[baroIdx + 1].timeUs <= t) baroIdx++
            while (magIdx + 1 < magData.size && magData[magIdx + 1].timeUs <= t) magIdx++
            while (powerIdx + 1 < powerData.size && powerData[powerIdx + 1].timeUs <= t) powerIdx++
            while (nsIdx + 1 < nonSensorData.size && nonSensorData[nsIdx + 1].timeUs <= t) nsIdx++
            while (highGIdx + 1 < highGData.size && highGData[highGIdx + 1].timeUs <= t) highGIdx++

            val gnss = if (gnssIdx >= 0) gnssData[gnssIdx].data else null
            val baro = if (baroIdx >= 0) baroData[baroIdx].data else null
            val mag = if (magIdx >= 0) magData[magIdx].data else null
            val power = if (powerIdx >= 0) powerData[powerIdx].data else null
            val nonSensor = if (nsIdx >= 0) nonSensorData[nsIdx].data else null
            val highG = if (highGIdx >= 0) highGData[highGIdx].data else null

            // For Legacy: merge H3LIS331 high-G data into the IMU row
            var imu = imuSample.data
            if (highG != null) {
                imu = imu.copy(
                    highGAccX = highG.accX,
                    highGAccY = highG.accY,
                    highGAccZ = highG.accZ,
                )
            }

            // Build CSV row
            val timeMs = (t - firstTime).toDouble() / 1000.0
            sink?.append(
                buildCsvRow(
                    timeMs = timeMs,
                    gnss = gnss,
                    imu = imu,
                    baro = baro,
                    groundPressure = groundPressure,
                    mag = mag,
                    power = power,
                    nonSensor = nonSensor,
                ),
            )

            // Track max 3D speed from EKF velocity for the max_speed_mps
            // metric. Only update before apogee — IMU integration drifts
            // after apogee so post-apogee speeds are unreliable.
            //
            // Gate on the master voted apogee_flag — a single per-detector
            // false positive (#142) previously gated off max-speed tracking
            // ~6s before real apogee, missing the burnout peak entirely.
            // Legacy 43-byte logs predate the master flag, so fall back to
            // requiring BOTH baro and velocity detectors to agree.
            if (nonSensor != null) {
                val postApogee = nonSensor.apogeeFlag ||
                    (nonSensor.altApogeeFlag && nonSensor.velUApogeeFlag)
                if (!postApogee) {
                    val speed = sqrt(
                        nonSensor.eVel * nonSensor.eVel +
                            nonSensor.nVel * nonSensor.nVel +
                            nonSensor.uVel * nonSensor.uVel,
                    )
                    if (maxSpeed == null || speed > maxSpeed!!) {
                        maxSpeed = speed
                    }
                }

                if (nonSensor.launchFlag && launchTimeUs == null) {
                    launchTimeUs = t
                }

                // burnout_time_s is the first NSF_BURNOUT flag latch (#196).
                // Legacy logs predating the burnout bit decode as false →
                // burnoutTimeUs stays null → the sidecar omits the key rather
                // than emitting a wrong peak-velocity proxy value.
                if (nonSensor.burnoutFlag && burnoutTimeUs == null) {
                    burnoutTimeUs = t
                }

                // Source apogee timestamp from the master voted flag — not
                // from a per-detector OR — to avoid a single noisy detector
                // (e.g. baro during boost, see #142) polluting the sidecar's
                // canonical apogee_time_s.  Legacy 43-byte logs decode the
                // master flag as false, so apogeeTimeUs stays null.
                if (nonSensor.apogeeFlag && apogeeTimeUs == null) {
                    apogeeTimeUs = t
                }
            }

            rowsWritten++
            if (rowsWritten % progressBatch == 0) {
                progressCallback?.invoke(rowsWritten.toDouble() / totalRows.toDouble())
            }
        }

        progressCallback?.invoke(1.0)

        // Compute event times relative to launch (seconds)
        val launch = launchTimeUs
        val burnoutTime: Double? =
            if (launch != null && burnoutTimeUs != null && burnoutTimeUs!! > launch) {
                (burnoutTimeUs!! - launch).toDouble() / 1_000_000.0
            } else {
                null
            }
        val apogeeTime: Double? =
            if (launch != null && apogeeTimeUs != null && apogeeTimeUs!! > launch) {
                (apogeeTimeUs!! - launch).toDouble() / 1_000_000.0
            } else {
                null
            }

        // Decode the flight settings snapshot (#165), if present.  Exactly
        // like iOS: only the FIRST 0xE1 frame is attempted — if it fails to
        // decode there is no fallback scan to later copies.
        val rawFlightSettings: FlightSettingsData? = frames
            .firstOrNull { it.type == MsgType.FLIGHT_SETTINGS }
            ?.let { FlightSettingsData.decode(it.payload) }
        val flightSettings: FlightSettings? = rawFlightSettings?.let { FlightSettings.from(it) }

        // The max altitude, by the flight report's rules: each recovery
        // charge's pressure pulse cut out, a motor's own too, and a 0.1 s
        // running median over the rest (BaroApogee, as iOS). The plain maximum
        // took the pulse: Monarch 2026-12-13 saved 1,233.6 m for a 1,126 m flight.
        val pressures = baroData.map { it.timeUs to it.data.pressure }
        val nonSensors = nonSensorData.map { it.timeUs to it.data }
        val ascentChannels = BaroApogee.ascentChannels(rawFlightSettings)
        // The report doesn't read legacy logs, so there is no rule for theirs.
        val motorEjection = if (deviceType == DeviceType.LEGACY) {
            null
        } else {
            MotorEjection.charge(
                imuData.map { thrustAxis.shock(it.data, highG = lowGRailed) },
                launchUs = launchTimestamp,
                landedUs = nonSensorData.firstOrNull { it.data.altLandedFlag }?.timeUs,
                ascentFires = BaroApogee.fires(nonSensors).filterKeys { it in ascentChannels }.values.toList(),
            )
        }
        val charges = BaroApogee.charges(nonSensors, ascentChannels, motorEjection)
        val maxPressureAlt: Double? = groundPressure?.let { p0 -> BaroApogee.maxAltitude(pressures, p0, charges) }

        // #1658: the out computer's own record of which computer wrote the
        // log, when its firmware wrote one. Repeated ~1 Hz; like iOS, the LAST
        // frame is decoded. The app adds what only it knows at download.
        // #2054: the flight computer's PCX_GNSS pad-context record, written
        // 5 s after launch, names the GNSS receiver + firmware that flew. The
        // live fc_identity names whichever receiver is fitted at download, and
        // none on a dead link, so where the log has the record
        // FlightSource.merged takes the receiver from it. A log without one
        // (older firmware, or no flight of 5 s) leaves both fields to the link.
        val logSource: FlightSource? = run {
            val oc = frames
                .lastOrNull { it.type == MsgType.OC_IDENTITY }
                ?.let { OcIdentityData.decode(it.payload) }
            val gnss = PadContextGnss.flown(
                frames.mapNotNull { if (it.type == MsgType.PAD_CONTEXT) PadContextGnss.decode(it.payload) else null },
            )
            when {
                oc == null && gnss == null -> null
                else -> {
                    val base = oc?.let(FlightSource::fromLog) ?: FlightSource()
                    if (gnss != null) {
                        base.copy(fcGnss = gnss.summaryName, fcGnssFw = gnss.firmwareVersion)
                    } else {
                        base
                    }
                }
            }
        }

        // #1099: a non-finite value cannot be JSON-encoded; sanitise where the
        // numbers are made, as iOS's CSVGenerator does, so the two stay twins.
        val summary = FlightSummary(
            maxAltitudeM = maxPressureAlt.finiteOrNull(),
            maxSpeedMps = maxSpeed.finiteOrNull(),
            burnoutTimeS = burnoutTime.finiteOrNull(),
            apogeeTimeS = apogeeTime.finiteOrNull(),
            settings = flightSettings,
            source = logSource,
            summaryVersion = FlightSummary.CURRENT_VERSION,
            // #2210: every frame the rocket sent is in its log as sent (0xF1).
            radio = RadioFrames.sent(frames.filter { it.type == MsgType.LORA }.map { it.payload }),
        )
        // T08-S8 (#2157): a bench recording has none of these.
        if (launchTimestamp == null) return summary
        fun first(flag: (NonSensorDataSi) -> Boolean): Long? =
            nonSensors.firstOrNull { it.first > launchTimestamp && flag(it.second) }?.first
        val landed = first { it.altLandedFlag }
        val rates = if (landed != null && groundPressure != null) {
            FlightNumbers.descentRates(pressures, groundPressure, launchTimestamp, landed, charges, gnssData.map { it.data })
        } else {
            null
        }
        return summary.copy(
            maxThrustAccelMps2 = FlightNumbers.maxThrustAccel(
                alongData,
                launchUs = launchTimestamp,
                burnoutUs = first { it.burnoutFlag },
                apogeeUs = first { it.apogeeFlag || (it.altApogeeFlag && it.velUApogeeFlag) },
                charges = charges,
            ).finiteOrNull(),
            flightTimeS = landed?.let { (it - launchTimestamp) / 1_000_000.0 },
            descentRateDrogueMps = rates?.drogue.finiteOrNull(),
            descentRateMainMps = rates?.main.finiteOrNull(),
            landing = FlightNumbers.landing(gnssData.map { it.data }, landed = landed != null),
            // Legacy logs say nothing about pyro channels.
            pyroEvents = if (deviceType == DeviceType.MINI) {
                FlightNumbers.pyroEvents(nonSensors, pressures, groundPressure, launchTimestamp, charges)
            } else {
                null
            },
        )
    }

    /** The first status record (0xA0), if it can be read. */
    private fun statusQuery(frames: List<MessageFrame>): OutStatusQueryData? =
        frames.firstOrNull { it.type == MsgType.OUT_STATUS_QUERY }?.let { OutStatusQueryData.decode(it.payload) }

    // MARK: - Rotation Configuration

    /**
     * Extract rotation config from the binary log and apply to the converter.
     * Mini: reads the FIRST 0xA0 (statusQuery) frame for per-board rotation
     * angles (no fallback scan if it fails to decode, like iOS).
     * Legacy: data is raw (unrotated), apply 180° in app.
     */
    private fun configureRotation(
        converter: SensorConverter,
        deviceType: DeviceType,
        frames: List<MessageFrame>,
    ) {
        when (deviceType) {
            DeviceType.MINI -> {
                val config = statusQuery(frames)
                if (config != null) {
                    converter.configureMiniRotation(
                        imuDeg = config.imuRotationDeg,
                        magDeg = config.magRotationDeg,
                        iisDeg = config.iisRotationDegApplied,
                    )
                    // v6 mag_type keys the mag count scale (pre-v6 logs
                    // resolve to the IIS2MDC default).
                    converter.configureMagScale(config.magUtPerLsb)
                    converter.configureMagChipSigns(config.magChipSigns)
                }
                // else: default rotation (0°) and IIS2MDC scale
            }
            DeviceType.LEGACY -> {
                // Legacy data is raw (unrotated), apply 180° rotation in app
                converter.configureLegacyRotation()  // defaults to 180°
            }
        }
    }

    // MARK: - Helper Functions

    /** Convert pressure to altitude AGL using the barometric formula. */
    private fun pressureToAltitude(pressure: Double, groundPressure: Double): Double =
        44330.0 * (1.0 - (pressure / groundPressure).pow(1.0 / 5.255))

    /** Build CSV header row — the exact 62 iOS column names (#514: no commas). */
    internal fun buildCsvHeader(): String {
        val columns = ArrayList<String>(62)

        // Time
        columns.add("Time (ms)")

        // GNSS
        columns.add("Latitude (deg)")
        columns.add("Longitude (deg)")
        columns.add("GNSS Altitude (m)")
        columns.add("Number of Satellites")
        columns.add("PDOP")
        columns.add("GNSS East Velocity (m/s)")
        columns.add("GNSS North Velocity (m/s)")
        columns.add("GNSS Up Velocity (m/s)")
        columns.add("GNSS Horizontal Accuracy (m)")
        columns.add("GNSS Vertical Accuracy (m)")

        // IMU - Low-G Accel
        columns.add("Low-G Acceleration X (m/s2)")
        columns.add("Low-G Acceleration Y (m/s2)")
        columns.add("Low-G Acceleration Z (m/s2)")

        // IMU - High-G Accel
        columns.add("High-G Acceleration X (m/s2)")
        columns.add("High-G Acceleration Y (m/s2)")
        columns.add("High-G Acceleration Z (m/s2)")

        // IMU - Gyro
        columns.add("Gyro X (deg/s)")
        columns.add("Gyro Y (deg/s)")
        columns.add("Gyro Z (deg/s)")

        // Barometer
        columns.add("Pressure (Pa)")
        columns.add("Barometer Temperature (C)")
        columns.add("Pressure Altitude (m)")

        // Magnetometer
        columns.add("Magnetic Field X (uT)")
        columns.add("Magnetic Field Y (uT)")
        columns.add("Magnetic Field Z (uT)")

        // Power
        columns.add("Voltage (V)")
        columns.add("Current (mA)")
        columns.add("State of Charge (%)")

        // NonSensor
        // #514: the quaternion is the ONLY reconstructable attitude in this
        // file.  Roll below is the body-Z azimuth (matches the FC roll
        // controller, doesn't gimbal-lock) while Pitch/Yaw are ZYX-Euler — two
        // different conventions, so Roll/Pitch/Yaw is NOT a valid Euler triple.
        // Column names must never contain a comma: this writer does not quote
        // fields and the readers split rows blind (the original #514 names
        // carried commas and shifted every column after "Quat q3").
        columns.add("Quat q0")
        columns.add("Quat q1")
        columns.add("Quat q2")
        columns.add("Quat q3")
        columns.add("Roll (deg; body-Z azimuth)")
        columns.add("Pitch (deg; ZYX Euler)")
        columns.add("Yaw (deg; ZYX Euler)")
        columns.add("Roll Command (deg)")
        columns.add("Position East (m)")
        columns.add("Position North (m)")
        columns.add("Position Up (m)")
        columns.add("Velocity East (m/s)")
        columns.add("Velocity North (m/s)")
        columns.add("Velocity Up (m/s)")
        columns.add("Altitude Rate (m/s)")
        columns.add("Landed Flag")
        // Per #142/#143: per-detector outputs renamed for clarity and master
        // voted result added alongside.  Old logs (43-byte NonSensorData)
        // emit 0 for the GPS/Pitch/Master columns.
        columns.add("Apogee Detector: Baro")
        columns.add("Apogee Detector: Velocity")
        columns.add("Apogee Detector: GPS")
        columns.add("Apogee Detector: Pitch")
        columns.add("Apogee Flag (Master)")
        columns.add("Launch Flag")
        // Sticky recovery-deployment latch. In dynamic logging mode this is
        // also the row where the IMU sample rate steps down. Flights
        // predating the detector emit 0.
        columns.add("Deployed Flag")

        // Pyro status bits — 4 channels (legacy files emit 0s for ch3/4)
        columns.add("Pyro 1 Continuity")
        columns.add("Pyro 2 Continuity")
        columns.add("Pyro 3 Continuity")
        columns.add("Pyro 4 Continuity")
        columns.add("Pyro 1 Fired")
        columns.add("Pyro 2 Fired")
        columns.add("Pyro 3 Fired")
        columns.add("Pyro 4 Fired")
        columns.add("Reboot Recovery")
        columns.add("FC Flight Stabilization Enabled")
        // #529: free-running EKF update-tick counter (uint16 wrap).  Blank on
        // logs predating the 50-byte NonSensorData.
        columns.add("EKF Ticks")
        // #1190: EKF shock-gate trips (u16 wrap); blank before the 52-byte layout.
        columns.add("EKF Shock Gate Trips")

        return columns.joinToString(",") + "\n"
    }

    /** Build a CSV row — format specifiers verbatim from iOS `buildCSVRow`. */
    private fun buildCsvRow(
        timeMs: Double,
        gnss: GnssDataSi?,
        imu: Ism6Hg256DataSi,
        baro: Bmp585DataSi?,
        groundPressure: Double?,
        mag: Mmc5983MaDataSi?,
        power: PowerDataSi?,
        nonSensor: NonSensorDataSi?,
    ): String {
        val values = ArrayList<String>(62)

        // Time — %.3f
        values.add(formatFixed(timeMs, 3))

        // GNSS — %.7f lat/lon, %.3f alt/vel, bare int sats, %.1f pdop/acc
        values.add(gnss?.let { formatFixed(it.lat, 7) } ?: "")
        values.add(gnss?.let { formatFixed(it.lon, 7) } ?: "")
        values.add(gnss?.let { formatFixed(it.alt, 3) } ?: "")
        values.add(gnss?.numSats?.toString() ?: "")
        values.add(gnss?.let { formatFixed(it.pdop, 1) } ?: "")
        values.add(gnss?.let { formatFixed(it.velE, 3) } ?: "")
        values.add(gnss?.let { formatFixed(it.velN, 3) } ?: "")
        values.add(gnss?.let { formatFixed(it.velU, 3) } ?: "")
        values.add(gnss?.let { formatFixed(it.hAcc, 1) } ?: "")
        values.add(gnss?.let { formatFixed(it.vAcc, 1) } ?: "")

        // IMU - Low-G Accel — %.6f
        values.add(formatFixed(imu.lowGAccX, 6))
        values.add(formatFixed(imu.lowGAccY, 6))
        values.add(formatFixed(imu.lowGAccZ, 6))

        // IMU - High-G Accel — %.6f
        values.add(formatFixed(imu.highGAccX, 6))
        values.add(formatFixed(imu.highGAccY, 6))
        values.add(formatFixed(imu.highGAccZ, 6))

        // IMU - Gyro — %.6f
        values.add(formatFixed(imu.gyroX, 6))
        values.add(formatFixed(imu.gyroY, 6))
        values.add(formatFixed(imu.gyroZ, 6))

        // Barometer — %.2f
        values.add(baro?.let { formatFixed(it.pressure, 2) } ?: "")
        values.add(baro?.let { formatFixed(it.temperature, 2) } ?: "")
        if (baro != null && groundPressure != null) {
            values.add(formatFixed(pressureToAltitude(baro.pressure, groundPressure), 2))
        } else {
            values.add("")
        }

        // Magnetometer — %.6f
        values.add(mag?.let { formatFixed(it.magX, 6) } ?: "")
        values.add(mag?.let { formatFixed(it.magY, 6) } ?: "")
        values.add(mag?.let { formatFixed(it.magZ, 6) } ?: "")

        // Power — %.3f V, %.1f mA, %.1f %
        values.add(power?.let { formatFixed(it.voltage, 3) } ?: "")
        values.add(power?.let { formatFixed(it.current, 1) } ?: "")
        // LiFePO4: no charge.
        values.add(power?.takeIf { BatteryCode.ofSoc(it.soc) == BatteryCode.PERCENT }?.let { formatFixed(it.soc, 1) } ?: "")

        // NonSensor
        // #514: quaternion first — the only unambiguous attitude here.  A zero
        // (non-unit) quaternion means "absent" (legacy log) → write blanks.
        val quatValid = nonSensor != null &&
            (
                nonSensor.q0 * nonSensor.q0 + nonSensor.q1 * nonSensor.q1 +
                    nonSensor.q2 * nonSensor.q2 + nonSensor.q3 * nonSensor.q3
                ) > 0.5
        values.add(if (quatValid) formatFixed(nonSensor!!.q0, 5) else "")
        values.add(if (quatValid) formatFixed(nonSensor!!.q1, 5) else "")
        values.add(if (quatValid) formatFixed(nonSensor!!.q2, 5) else "")
        values.add(if (quatValid) formatFixed(nonSensor!!.q3, 5) else "")
        values.add(nonSensor?.let { formatFixed(it.roll, 2) } ?: "")
        values.add(nonSensor?.let { formatFixed(it.pitch, 2) } ?: "")
        values.add(nonSensor?.let { formatFixed(it.yaw, 2) } ?: "")
        values.add(nonSensor?.let { formatFixed(it.rollCmd, 2) } ?: "")
        values.add(nonSensor?.let { formatFixed(it.ePos, 2) } ?: "")
        values.add(nonSensor?.let { formatFixed(it.nPos, 2) } ?: "")
        values.add(nonSensor?.let { formatFixed(it.uPos, 2) } ?: "")
        values.add(nonSensor?.let { formatFixed(it.eVel, 2) } ?: "")
        values.add(nonSensor?.let { formatFixed(it.nVel, 2) } ?: "")
        values.add(nonSensor?.let { formatFixed(it.uVel, 2) } ?: "")
        values.add(nonSensor?.let { formatFixed(it.altitudeRate, 1) } ?: "")
        values.add(nonSensor?.let { if (it.altLandedFlag) "1" else "0" } ?: "")
        values.add(nonSensor?.let { if (it.altApogeeFlag) "1" else "0" } ?: "")
        values.add(nonSensor?.let { if (it.velUApogeeFlag) "1" else "0" } ?: "")
        values.add(nonSensor?.let { if (it.gpsApogeeFlag) "1" else "0" } ?: "")
        values.add(nonSensor?.let { if (it.pitchApogeeFlag) "1" else "0" } ?: "")
        values.add(nonSensor?.let { if (it.apogeeFlag) "1" else "0" } ?: "")
        values.add(nonSensor?.let { if (it.launchFlag) "1" else "0" } ?: "")
        values.add(nonSensor?.let { if (it.deployedFlag) "1" else "0" } ?: "")

        // Pyro status bits (4 channels)
        values.add(nonSensor?.let { if (it.pyro1Continuity) "1" else "0" } ?: "")
        values.add(nonSensor?.let { if (it.pyro2Continuity) "1" else "0" } ?: "")
        values.add(nonSensor?.let { if (it.pyro3Continuity) "1" else "0" } ?: "")
        values.add(nonSensor?.let { if (it.pyro4Continuity) "1" else "0" } ?: "")
        values.add(nonSensor?.let { if (it.pyro1Fired) "1" else "0" } ?: "")
        values.add(nonSensor?.let { if (it.pyro2Fired) "1" else "0" } ?: "")
        values.add(nonSensor?.let { if (it.pyro3Fired) "1" else "0" } ?: "")
        values.add(nonSensor?.let { if (it.pyro4Fired) "1" else "0" } ?: "")
        values.add(nonSensor?.let { if (it.rebootRecovery) "1" else "0" } ?: "")
        values.add(nonSensor?.let { if (it.flightStabilizationEnabled) "1" else "0" } ?: "")
        // #529: bare int or blank (blank when no NonSensor OR pre-50-B log)
        values.add(nonSensor?.ekfTicks?.toString() ?: "")
        values.add(nonSensor?.shockGateTrips?.toString() ?: "")

        return values.joinToString(",") + "\n"
    }

    /** Timestamped SI sample — mirrors the iOS `(time_us, data)` tuples. */
    private class Timed<T>(val timeUs: Long, val data: T)
}
