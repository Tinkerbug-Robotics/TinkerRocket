//
//  CSVGenerator.swift
//  TinkerRocketApp
//
//  Created by Claude Code
//  Generate CSV files from binary log files.
//  One row per IMU update; other sensors forward-filled.
//  Supports both Mini (ISM6HG256) and Legacy (ICM45686 + H3LIS331) devices.
//

import Foundation

/// Device type auto-detected from binary log data
enum DeviceType {
    case mini    // ISM6HG256 22-byte IMU payload
    case legacy  // ICM45686 36-byte IMU payload + separate H3LIS331 high-G
}

/// nonisolated: CSV generation runs on a background DispatchQueue — must not
/// inherit the module-level @MainActor default isolation.
nonisolated class CSVGenerator {

    typealias ProgressCallback = (Double) -> Void

    // MARK: - Device Auto-Detection

    /// Detect device type by inspecting the first IMU frame's payload size.
    /// Legacy ICM45686 = 36 bytes, Mini ISM6HG256 = 22 bytes.
    func detectDeviceType(frames: [MessageFrame]) -> DeviceType {
        if let imuFrame = frames.first(where: { $0.type == MessageType.imu.rawValue }) {
            return imuFrame.payload.count >= 36 ? .legacy : .mini
        }
        return .mini  // default
    }

    // MARK: - Main CSV Generation

    @discardableResult
    func generateCSV(
        from binaryURL: URL,
        to csvURL: URL,
        progressCallback: ProgressCallback? = nil
    ) throws -> FlightSummary {
        try generate(from: binaryURL, to: csvURL, progressCallback: progressCallback)
    }

    /// The summary alone, for a flight whose CSV is already saved.
    func summary(of binaryURL: URL) throws -> FlightSummary {
        try generate(from: binaryURL, to: nil, progressCallback: nil)
    }

    private func generate(
        from binaryURL: URL,
        to csvURL: URL?,
        progressCallback: ProgressCallback?
    ) throws -> FlightSummary {
        // 1. Parse binary file → [MessageFrame]
        let parser = MessageParser()
        let frames = try parser.parseLogFile(binaryURL)

        guard !frames.isEmpty else {
            throw CSVError.noData
        }

        // 2. Detect device type
        let deviceType = detectDeviceType(frames: frames)

        // 3. Configure sensor converter with rotation from status query
        let converter = SensorConverter()
        configureRotation(converter: converter, deviceType: deviceType, frames: frames)

        // 4. Convert frames to SI units
        var gnssData: [(time_us: UInt32, data: GNSSDataSI)] = []
        var imuData: [(time_us: UInt32, data: ISM6HG256DataSI)] = []
        var baroData: [(time_us: UInt32, data: BMP585DataSI)] = []
        var magData: [(time_us: UInt32, data: MMC5983MADataSI)] = []
        var powerData: [(time_us: UInt32, data: POWERDataSI)] = []
        var nonSensorData: [(time_us: UInt32, data: NonSensorDataSI)] = []
        var highGData: [(time_us: UInt32, data: SensorConverter.HighGDataSI)] = []  // Legacy only
        var alongData: [(time_us: UInt32, x: Double)] = []  // toward the nose, for the summary
        let thrustAxis = FlightNumbers.ThrustAxis(statusQuery(in: frames))
        var lowGRailed = false

        for frame in frames {
            guard let msgType = MessageType(rawValue: frame.type) else {
                continue  // Skip unknown message types
            }

            do {
                switch msgType {
                case .gnss:
                    // GNSS struct is the same for both devices
                    let raw = try GNSSData(from: frame.payload)
                    let si = converter.convertGNSS(raw)
                    gnssData.append((raw.time_us, si))

                case .imu:
                    switch deviceType {
                    case .mini:
                        let raw = try ISM6HG256Data(from: frame.payload)
                        let si = converter.convertISM6HG256(raw)
                        imuData.append((raw.time_us, si))
                        let nearRail = thrustAxis.isNearRail(raw)
                        lowGRailed = lowGRailed || nearRail
                        alongData.append((raw.time_us, thrustAxis.accel(si, highG: nearRail)))
                    case .legacy:
                        let raw = try LegacyICM45686Data(from: frame.payload)
                        let si = converter.convertLegacyICM45686(raw)
                        imuData.append((raw.time_us, si))
                        alongData.append((raw.time_us, si.low_g_acc_x))
                    }

                case .baro:
                    switch deviceType {
                    case .mini:
                        let raw = try BMP585Data(from: frame.payload)
                        let si = converter.convertBMP585(raw)
                        baroData.append((raw.time_us, si))
                    case .legacy:
                        let raw = try LegacyMS5611Data(from: frame.payload)
                        let si = converter.convertLegacyMS5611(raw)
                        baroData.append((raw.time_us, si))
                    }

                case .mag:
                    switch deviceType {
                    case .mini:
                        let raw = try MMC5983MAData(from: frame.payload)
                        let si = converter.convertMMC5983MA(raw)
                        magData.append((raw.time_us, si))
                    case .legacy:
                        let raw = try LegacyLIS3MDLData(from: frame.payload)
                        let si = converter.convertLegacyLIS3MDL(raw)
                        magData.append((raw.time_us, si))
                    }

                case .iis2mdc:
                    // New Mini PCB rev: IIS2MDC replaces MMC5983MA.
                    // Converter output type is MMC5983MADataSI so the
                    // downstream Magnetic Field X/Y/Z (µT) columns
                    // emit the same way regardless of which mag chip
                    // is fitted.
                    let raw = try IIS2MDCData(from: frame.payload)
                    let si = converter.convertIIS2MDC(raw)
                    magData.append((raw.time_us, si))

                case .power:
                    // Power encoding is the same for both devices
                    let raw = try POWERData(from: frame.payload)
                    let si = converter.convertPOWER(raw)
                    powerData.append((raw.time_us, si))

                case .nonSensor:
                    switch deviceType {
                    case .mini:
                        let raw = try NonSensorData(from: frame.payload)
                        let si = converter.convertNonSensor(raw)
                        nonSensorData.append((raw.time_us, si))
                    case .legacy:
                        let raw = try LegacyNonSensorData(from: frame.payload)
                        let si = converter.convertLegacyNonSensor(raw)
                        nonSensorData.append((raw.time_us, si))
                    }

                case .h3lis331:
                    // Legacy-only high-G accelerometer
                    let raw = try LegacyH3LIS331Data(from: frame.payload)
                    let si = converter.convertLegacyH3LIS331(raw)
                    highGData.append((raw.time_us, si))

                default:
                    continue  // Skip non-sensor messages
                }
            } catch {
                // Skip frames that fail to parse
                print("Failed to parse frame type \(frame.type): \(error)")
                continue
            }
        }

        // 5. The pad pressure, from the baro readings before the ignition
        // (BaroApogee.groundPressure).
        let groundPressure = BaroApogee.groundPressure(
            baro: baroData.map { ($0.time_us, $0.data.pressure) },
            launchUs: nonSensorData.first(where: { $0.data.launch_flag })?.time_us)

        // 6. Determine time range from IMU timestamps (one row per IMU update)
        guard !imuData.isEmpty else {
            throw CSVError.noData
        }

        // Sort all sensor data by timestamp
        gnssData.sort { $0.time_us < $1.time_us }
        imuData.sort { $0.time_us < $1.time_us }
        baroData.sort { $0.time_us < $1.time_us }
        magData.sort { $0.time_us < $1.time_us }
        powerData.sort { $0.time_us < $1.time_us }
        nonSensorData.sort { $0.time_us < $1.time_us }
        highGData.sort { $0.time_us < $1.time_us }
        alongData.sort { $0.time_us < $1.time_us }

        // If launch was detected, start CSV 4 seconds before launch to avoid
        // hundreds of seconds of dead pre-launch rows when the MRAM buffer
        // spans a long boot period.
        let preLaunchPadding: UInt32 = 4_000_000  // 4 seconds in μs
        let launchTimestamp = nonSensorData.first(where: { $0.data.launch_flag })?.time_us

        let firstIMUTime = imuData.first!.time_us
        let firstTime: UInt32
        if let lt = launchTimestamp, lt > preLaunchPadding {
            firstTime = max(firstIMUTime, lt - preLaunchPadding)
        } else {
            firstTime = firstIMUTime
        }

        // Filter out frames before the valid window
        gnssData.removeAll { $0.time_us < firstTime }
        imuData.removeAll { $0.time_us < firstTime }
        baroData.removeAll { $0.time_us < firstTime }
        magData.removeAll { $0.time_us < firstTime }
        powerData.removeAll { $0.time_us < firstTime }
        nonSensorData.removeAll { $0.time_us < firstTime }
        highGData.removeAll { $0.time_us < firstTime }

        guard !imuData.isEmpty else {
            throw CSVError.noData
        }

        // 7. Create CSV file
        var fileHandle: FileHandle?
        if let csvURL {
            FileManager.default.createFile(atPath: csvURL.path, contents: nil)
            guard let handle = FileHandle(forWritingAtPath: csvURL.path) else {
                throw CSVError.cannotCreateFile
            }
            fileHandle = handle
        }

        defer {
            try? fileHandle?.close()
        }

        // 8. Write CSV header
        let header = buildCSVHeader()
        fileHandle?.write(header.data(using: .utf8)!)

        // 9. Generate one row per IMU update, forward-filling other sensors
        let totalRows = imuData.count
        var rowsWritten = 0

        // Track flight summary stats (the max altitude comes after the rows,
        // from BaroApogee.maxAltitude)
        var maxSpeed: Double?
        var launchTime_us: UInt32?
        var burnoutTime_us: UInt32?  // first NSF_BURNOUT flag latch (#196)
        var apogeeTime_us: UInt32?

        // Running indices for forward-fill (O(n+m) total)
        var gnssIdx = -1
        var baroIdx = -1
        var magIdx = -1
        var powerIdx = -1
        var nsIdx = -1
        var highGIdx = -1

        // Batch writes for disk performance
        let batchSize = 500
        var batchBuffer = ""
        batchBuffer.reserveCapacity(batchSize * 600)

        for (_, imuSample) in imuData.enumerated() {
            let t = imuSample.time_us

            // Advance each index to the last sample at or before t
            while gnssIdx + 1 < gnssData.count && gnssData[gnssIdx + 1].time_us <= t { gnssIdx += 1 }
            while baroIdx + 1 < baroData.count && baroData[baroIdx + 1].time_us <= t { baroIdx += 1 }
            while magIdx + 1 < magData.count && magData[magIdx + 1].time_us <= t { magIdx += 1 }
            while powerIdx + 1 < powerData.count && powerData[powerIdx + 1].time_us <= t { powerIdx += 1 }
            while nsIdx + 1 < nonSensorData.count && nonSensorData[nsIdx + 1].time_us <= t { nsIdx += 1 }
            while highGIdx + 1 < highGData.count && highGData[highGIdx + 1].time_us <= t { highGIdx += 1 }

            let gnss: GNSSDataSI? = gnssIdx >= 0 ? gnssData[gnssIdx].data : nil
            let baro: BMP585DataSI? = baroIdx >= 0 ? baroData[baroIdx].data : nil
            let mag: MMC5983MADataSI? = magIdx >= 0 ? magData[magIdx].data : nil
            let power: POWERDataSI? = powerIdx >= 0 ? powerData[powerIdx].data : nil
            let nonSensor: NonSensorDataSI? = nsIdx >= 0 ? nonSensorData[nsIdx].data : nil
            let highG: SensorConverter.HighGDataSI? = highGIdx >= 0 ? highGData[highGIdx].data : nil

            // For Legacy: merge H3LIS331 high-G data into the IMU row
            var imu = imuSample.data
            if let hg = highG {
                imu = ISM6HG256DataSI(
                    time_us: imu.time_us,
                    low_g_acc_x: imu.low_g_acc_x,
                    low_g_acc_y: imu.low_g_acc_y,
                    low_g_acc_z: imu.low_g_acc_z,
                    high_g_acc_x: hg.acc_x,
                    high_g_acc_y: hg.acc_y,
                    high_g_acc_z: hg.acc_z,
                    gyro_x: imu.gyro_x,
                    gyro_y: imu.gyro_y,
                    gyro_z: imu.gyro_z
                )
            }

            // Build CSV row
            if csvURL != nil {
                let time_ms = Double(t - firstTime) / 1000.0
                let row = buildCSVRow(
                    time_ms: time_ms,
                    gnss: gnss,
                    imu: imu,
                    baro: baro,
                    groundPressure: groundPressure,
                    mag: mag,
                    power: power,
                    nonSensor: nonSensor
                )
                batchBuffer.append(row)
            }

            // Track max 3D speed from EKF velocity for the max_speed_mps
            // metric. Only update before apogee — IMU integration drifts
            // after apogee so post-apogee speeds are unreliable.
            //
            // Gate on the master voted apogee_flag — a single per-detector
            // false positive (#142) previously gated off max-speed tracking
            // ~6s before real apogee, missing the burnout peak entirely.
            // Legacy 43-byte logs predate the master flag, so fall back to
            // requiring BOTH baro and velocity detectors to agree.
            if let ns = nonSensor {
                let postApogee = ns.apogee_flag ||
                                 (ns.alt_apogee_flag && ns.vel_u_apogee_flag)
                if !postApogee {
                    let speed = sqrt(ns.e_vel * ns.e_vel + ns.n_vel * ns.n_vel + ns.u_vel * ns.u_vel)
                    if maxSpeed == nil || speed > maxSpeed! {
                        maxSpeed = speed
                    }
                }

                if ns.launch_flag && launchTime_us == nil {
                    launchTime_us = t
                }

                // burnout_time_s is the first NSF_BURNOUT flag latch (#196).
                // Previously the sidecar used peak-velocity time as a
                // burnout proxy ("peak = burnout"), but that diverges from
                // the firmware's own decision by multiple seconds on flights
                // where peak |v| comes later than motor cutoff (RIM-66 5/17
                // had FW burnout at T+2.13s vs peak |v| at T+9.30s).
                // Read the flag directly so the sidecar timing agrees with
                // pyro / kinematic_checks / every other consumer of the bin.
                // Legacy logs predating the burnout bit set in firmware
                // decode as false → burnoutTime_us stays nil → JSON emits
                // null rather than a wrong proxy value.
                if ns.burnout_flag && burnoutTime_us == nil {
                    burnoutTime_us = t
                }

                // Source apogee timestamp from the master voted flag — not
                // from a per-detector OR — to avoid a single noisy detector
                // (e.g. baro during boost, see #142) polluting the sidecar's
                // canonical apogee_time_s.  Legacy 43-byte logs decode the
                // master flag as false, so apogeeTime_us stays nil and the
                // JSON emits null rather than a per-detector first-fire time.
                if ns.apogee_flag && apogeeTime_us == nil {
                    apogeeTime_us = t
                }
            }

            rowsWritten += 1

            // Flush batch to disk and report progress
            if rowsWritten % batchSize == 0 {
                fileHandle?.write(batchBuffer.data(using: .utf8)!)
                batchBuffer.removeAll(keepingCapacity: true)
                progressCallback?(Double(rowsWritten) / Double(totalRows))
            }
        }

        // Flush remaining rows
        if !batchBuffer.isEmpty {
            fileHandle?.write(batchBuffer.data(using: .utf8)!)
        }

        progressCallback?(1.0)

        // Compute event times relative to launch (seconds)
        let burnoutTime: Double? = {
            guard let launch = launchTime_us, let burnout = burnoutTime_us,
                  burnout > launch else { return nil }
            return Double(burnout - launch) / 1_000_000.0
        }()
        let apogeeTime: Double? = {
            guard let launch = launchTime_us, let apogee = apogeeTime_us,
                  apogee > launch else { return nil }
            return Double(apogee - launch) / 1_000_000.0
        }()

        // Decode the flight settings snapshot (#165), if present. The FC emits
        // it a few times right after launch for redundancy, and (since #452)
        // every 5 s outside of flight so command-started bench recordings get
        // provenance too. Copies within one flight are identical; take the
        // first one that decodes.
        let rawFlightSettings: FlightSettingsData? = frames
            .first(where: { $0.type == MessageType.flightSettings.rawValue })
            .flatMap { try? FlightSettingsData(from: $0.payload) }
        let flightSettings: FlightSettings? = rawFlightSettings.map { FlightSettings(from: $0) }

        // The max altitude, by the flight report's rules: each recovery
        // charge's pressure pulse cut out, a motor's own too, and a 0.1 s
        // running median over the rest (BaroApogee). The plain maximum took
        // the pulse: Monarch 2026-12-13 saved 1,233.6 m for a 1,126 m flight.
        let pressures: FlightNumbers.Pressures = baroData.map { ($0.time_us, $0.data.pressure) }
        let ascentChannels = BaroApogee.ascentChannels(rawFlightSettings)
        // The report doesn't read legacy logs, so there is no rule for theirs.
        let motorEjection = deviceType == .legacy ? nil : MotorEjection.charge(
            imu: imuData.map { thrustAxis.shock($0.data, highG: lowGRailed) },
            launchUs: launchTimestamp.map(Int64.init),
            landedUs: nonSensorData.first(where: { $0.data.alt_landed_flag }).map { Int64($0.time_us) },
            ascentFires: BaroApogee.fires(nonSensor: nonSensorData)
                .filter { ascentChannels.contains($0.key) }.map(\.value))
        let charges = BaroApogee.charges(nonSensor: nonSensorData, ascentChannels: ascentChannels,
                                         motorEjection: motorEjection)
        let maxPressureAlt: Double? = groundPressure.flatMap { p0 in
            BaroApogee.maxAltitude(baro: pressures, groundPressure: p0, charges: charges)
        }

        // #1099: a non-finite value cannot be JSON-encoded, and it used to
        // surface as a thrown encode that discarded the CSV. Sanitise where
        // the numbers are made, not where they are written; Android's
        // CsvGenerator does the same so the two stay twins.
        // #1658: the out computer's own record of which computer wrote the
        // log, when its firmware wrote one. Repeated ~1 Hz; the last one is
        // kept. The app adds what only it knows at download (FlightSource.merged).
        // #2054: the flight computer's PCX_GNSS pad-context record, written
        // 5 s after launch, names the GNSS receiver + firmware that flew. The
        // live fc_identity names whichever receiver is fitted at download, and
        // none on a dead link, so where the log has the record
        // FlightSource.merged takes the receiver from it. A log without one
        // (older firmware, or no flight of 5 s) leaves both fields to the link.
        let logSource: FlightSource? = {
            let oc = frames
                .last(where: { $0.type == MessageType.ocIdentity.rawValue })
                .flatMap { try? OcIdentityData(from: $0.payload) }
            let gnss = PadContextGnss.flown(frames.compactMap {
                $0.type == MessageType.padContext.rawValue
                    ? PadContextGnss(padContextPayload: $0.payload) : nil
            })
            guard oc != nil || gnss != nil else { return nil }
            var source = oc.map(FlightSource.init(log:)) ?? FlightSource()
            if let gnss {
                source.fc_gnss = gnss.summaryName
                source.fc_gnss_fw = gnss.firmwareVersion
            }
            return source
        }()

        var summary = FlightSummary(
            max_altitude_m: finiteOrNil(maxPressureAlt),
            max_speed_mps: finiteOrNil(maxSpeed),
            burnout_time_s: finiteOrNil(burnoutTime),
            apogee_time_s: finiteOrNil(apogeeTime),
            settings: flightSettings,
            source: logSource
        )
        summary.summary_version = FlightSummary.currentVersion
        // #2210: every frame the rocket sent is in its log as sent (0xF1).
        summary.radio = RadioFrames.sent(frames.compactMap {
            $0.type == MessageType.lora.rawValue ? [UInt8]($0.payload) : nil
        })
        // T08-S8 (#2157): a bench recording has none of these.
        if let launch = launchTimestamp {
            func first(_ flag: (NonSensorDataSI) -> Bool) -> UInt32? {
                nonSensorData.first { $0.time_us > launch && flag($0.data) }?.time_us
            }
            let landed = first(\.alt_landed_flag)
            summary.max_thrust_accel_mps2 = finiteOrNil(FlightNumbers.maxThrustAccel(
                along: alongData, launchUs: launch, burnoutUs: first(\.burnout_flag),
                apogeeUs: first { $0.apogee_flag || ($0.alt_apogee_flag && $0.vel_u_apogee_flag) },
                charges: charges))
            if let landed {
                summary.flight_time_s = Double(landed - launch) / 1_000_000.0
                if let p0 = groundPressure {
                    let rates = FlightNumbers.descentRates(baro: pressures, gnss: gnssData, groundPressure: p0,
                                                           launchUs: launch, landedUs: landed, charges: charges)
                    summary.descent_rate_drogue_mps = finiteOrNil(rates.drogue)
                    summary.descent_rate_main_mps = finiteOrNil(rates.main)
                }
            }
            summary.landing = FlightNumbers.landing(gnss: gnssData, landed: landed != nil)
            // Legacy logs say nothing about pyro channels.
            if deviceType == .mini {
                summary.pyro_events = FlightNumbers.pyroEvents(
                    nonSensor: nonSensorData, baro: pressures, groundPressure: groundPressure,
                    launchUs: launch, charges: charges)
            }
        }
        return summary
    }

    /// The first status record (0xA0), if it can be read.
    private func statusQuery(in frames: [MessageFrame]) -> OutStatusQueryData? {
        frames.first { $0.type == MessageType.statusQuery.rawValue }
            .flatMap { try? OutStatusQueryData(from: $0.payload) }
    }

    /// Write a flight summary to a JSON file (pretty-printed for human readability)
    func writeSummary(_ summary: FlightSummary, to url: URL) throws {
        let encoder = JSONEncoder()
        encoder.outputFormatting = [.prettyPrinted, .sortedKeys]
        let data = try encoder.encode(summary)
        try data.write(to: url)
    }

    // MARK: - Rotation Configuration

    /// Extract rotation config from the binary log and apply to the converter.
    /// Mini: reads 0xA0 (statusQuery) frame for per-board rotation angles.
    /// Legacy: data is raw (unrotated), apply 180° in app.
    private func configureRotation(
        converter: SensorConverter,
        deviceType: DeviceType,
        frames: [MessageFrame]
    ) {
        switch deviceType {
        case .mini:
            // Look for the first statusQuery (0xA0) frame with rotation config
            if let config = statusQuery(in: frames) {
                converter.configureMiniRotation(
                    imuDeg: config.imuRotationDeg,
                    magDeg: config.magRotationDeg,
                    iisDeg: config.iisRotationDegApplied
                )
                // v6 mag_type keys the mag count scale (pre-v6 logs resolve
                // to the IIS2MDC default).
                converter.configureMagScale(utPerLsb: config.magUtPerLsb)
                converter.configureMagChipSigns(config.magChipSigns)
                print("[CSV] Mini rotation config: IMU=\(config.imuRotationDeg)° MAG=\(config.magRotationDeg)° IIS=\(config.iisRotationDegApplied.map { String($0) } ?? "n/a")° magScale=\(config.magUtPerLsb) µT/LSB magChipSigns=\(config.magChipSigns)")
            } else {
                print("[CSV] No statusQuery frame found — using default rotation (0°) and IIS2MDC scale")
            }

        case .legacy:
            // Legacy data is raw (unrotated), apply 180° rotation in app
            converter.configureLegacyRotation()  // defaults to 180°
            print("[CSV] Legacy device — raw data, app rotation = 180°")
        }
    }

    // MARK: - Helper Functions

    /// Convert pressure to altitude AGL using the barometric formula.
    private func pressureToAltitude(pressure: Double, groundPressure: Double) -> Double {
        return 44330.0 * (1.0 - pow(pressure / groundPressure, 1.0 / 5.255))
    }

    /// Build CSV header row
    /// `internal` rather than `private` so the column-group parity test can
    /// read the authoritative header (#838 item 5).
    func buildCSVHeader() -> String {
        var columns: [String] = []

        // Time
        columns.append("Time (ms)")

        // GNSS
        columns.append("Latitude (deg)")
        columns.append("Longitude (deg)")
        columns.append("GNSS Altitude (m)")
        columns.append("Number of Satellites")
        columns.append("PDOP")
        columns.append("GNSS East Velocity (m/s)")
        columns.append("GNSS North Velocity (m/s)")
        columns.append("GNSS Up Velocity (m/s)")
        columns.append("GNSS Horizontal Accuracy (m)")
        columns.append("GNSS Vertical Accuracy (m)")

        // IMU - Low-G Accel
        columns.append("Low-G Acceleration X (m/s2)")
        columns.append("Low-G Acceleration Y (m/s2)")
        columns.append("Low-G Acceleration Z (m/s2)")

        // IMU - High-G Accel
        columns.append("High-G Acceleration X (m/s2)")
        columns.append("High-G Acceleration Y (m/s2)")
        columns.append("High-G Acceleration Z (m/s2)")

        // IMU - Gyro
        columns.append("Gyro X (deg/s)")
        columns.append("Gyro Y (deg/s)")
        columns.append("Gyro Z (deg/s)")

        // Barometer
        columns.append("Pressure (Pa)")
        columns.append("Barometer Temperature (C)")
        columns.append("Pressure Altitude (m)")

        // Magnetometer
        columns.append("Magnetic Field X (uT)")
        columns.append("Magnetic Field Y (uT)")
        columns.append("Magnetic Field Z (uT)")

        // Power
        columns.append("Voltage (V)")
        columns.append("Current (mA)")
        columns.append("State of Charge (%)")

        // NonSensor
        // #514: the quaternion is the ONLY reconstructable attitude in this file.
        // Roll below is the body-Z azimuth (matches the FC roll controller, doesn't
        // gimbal-lock) while Pitch/Yaw are ZYX-Euler — two different conventions, so
        // Roll/Pitch/Yaw is NOT a valid Euler triple and cannot be combined into an
        // orientation. Anything needing the actual attitude must use q0..q3.
        // Blank for legacy logs, whose wire format carried no quaternion.
        //
        // Column names must never contain a comma: this writer does not quote
        // fields, and the readers (CSVParser here, pandas/awk in Data_Analysis)
        // split rows blind. The original #514 names carried commas, so the
        // header row had three more tokens than every data row and every
        // column after "Quat q3" loaded shifted (exports 2026-07-14…07-16;
        // CSVParser.repairSplitHeaderNames rescues those files on read).
        columns.append("Quat q0")
        columns.append("Quat q1")
        columns.append("Quat q2")
        columns.append("Quat q3")
        columns.append("Roll (deg; body-Z azimuth)")
        columns.append("Pitch (deg; ZYX Euler)")
        columns.append("Yaw (deg; ZYX Euler)")
        columns.append("Roll Command (deg)")
        columns.append("Position East (m)")
        columns.append("Position North (m)")
        columns.append("Position Up (m)")
        columns.append("Velocity East (m/s)")
        columns.append("Velocity North (m/s)")
        columns.append("Velocity Up (m/s)")
        columns.append("Altitude Rate (m/s)")
        columns.append("Landed Flag")
        // Per #142/#143: per-detector outputs renamed for clarity and master
        // voted result added alongside.  Old logs (43-byte NonSensorData)
        // emit 0 for the GPS/Pitch/Master columns.
        columns.append("Apogee Detector: Baro")
        columns.append("Apogee Detector: Velocity")
        columns.append("Apogee Detector: GPS")
        columns.append("Apogee Detector: Pitch")
        columns.append("Apogee Flag (Master)")
        columns.append("Launch Flag")
        // Sticky recovery-deployment latch. In dynamic logging mode this is
        // also the row where the IMU sample rate steps down. Flights predating
        // the detector emit 0.
        columns.append("Deployed Flag")

        // Pyro status bits — 4 channels (legacy files emit 0s for ch3/4)
        columns.append("Pyro 1 Continuity")
        columns.append("Pyro 2 Continuity")
        columns.append("Pyro 3 Continuity")
        columns.append("Pyro 4 Continuity")
        columns.append("Pyro 1 Fired")
        columns.append("Pyro 2 Fired")
        columns.append("Pyro 3 Fired")
        columns.append("Pyro 4 Fired")
        columns.append("Reboot Recovery")
        columns.append("FC Flight Stabilization Enabled")
        // #529: free-running EKF update-tick counter (uint16 wrap). Deltas of
        // this against Time give the achieved EKF rate — the number the EKF
        // replay tool needs. Blank on logs predating the 50-byte NonSensorData.
        columns.append("EKF Ticks")
        // #1190: EKF shock-gate trips (uint16 wrap); blank before the 52-byte layout.
        columns.append("EKF Shock Gate Trips")

        return columns.joined(separator: ",") + "\n"
    }

    /// Build a CSV row
    private func buildCSVRow(
        time_ms: Double,
        gnss: GNSSDataSI?,
        imu: ISM6HG256DataSI?,
        baro: BMP585DataSI?,
        groundPressure: Double?,
        mag: MMC5983MADataSI?,
        power: POWERDataSI?,
        nonSensor: NonSensorDataSI?
    ) -> String {
        var values: [String] = []

        // Time
        values.append(String(format: "%.3f", time_ms))

        // GNSS
        values.append(gnss.map { String(format: "%.7f", $0.lat) } ?? "")
        values.append(gnss.map { String(format: "%.7f", $0.lon) } ?? "")
        values.append(gnss.map { String(format: "%.3f", $0.alt) } ?? "")
        values.append(gnss.map { String($0.num_sats) } ?? "")
        values.append(gnss.map { String(format: "%.1f", $0.pdop) } ?? "")
        values.append(gnss.map { String(format: "%.3f", $0.vel_e) } ?? "")
        values.append(gnss.map { String(format: "%.3f", $0.vel_n) } ?? "")
        values.append(gnss.map { String(format: "%.3f", $0.vel_u) } ?? "")
        values.append(gnss.map { String(format: "%.1f", $0.h_acc) } ?? "")
        values.append(gnss.map { String(format: "%.1f", $0.v_acc) } ?? "")

        // IMU - Low-G Accel
        values.append(imu.map { String(format: "%.6f", $0.low_g_acc_x) } ?? "")
        values.append(imu.map { String(format: "%.6f", $0.low_g_acc_y) } ?? "")
        values.append(imu.map { String(format: "%.6f", $0.low_g_acc_z) } ?? "")

        // IMU - High-G Accel
        values.append(imu.map { String(format: "%.6f", $0.high_g_acc_x) } ?? "")
        values.append(imu.map { String(format: "%.6f", $0.high_g_acc_y) } ?? "")
        values.append(imu.map { String(format: "%.6f", $0.high_g_acc_z) } ?? "")

        // IMU - Gyro
        values.append(imu.map { String(format: "%.6f", $0.gyro_x) } ?? "")
        values.append(imu.map { String(format: "%.6f", $0.gyro_y) } ?? "")
        values.append(imu.map { String(format: "%.6f", $0.gyro_z) } ?? "")

        // Barometer
        values.append(baro.map { String(format: "%.2f", $0.pressure) } ?? "")
        values.append(baro.map { String(format: "%.2f", $0.temperature) } ?? "")
        if let pressure = baro?.pressure, let p0 = groundPressure {
            let alt = pressureToAltitude(pressure: pressure, groundPressure: p0)
            values.append(String(format: "%.2f", alt))
        } else {
            values.append("")
        }

        // Magnetometer
        values.append(mag.map { String(format: "%.6f", $0.mag_x) } ?? "")
        values.append(mag.map { String(format: "%.6f", $0.mag_y) } ?? "")
        values.append(mag.map { String(format: "%.6f", $0.mag_z) } ?? "")

        // Power
        values.append(power.map { String(format: "%.3f", $0.voltage) } ?? "")
        values.append(power.map { String(format: "%.1f", $0.current) } ?? "")
        values.append(power.map {
            BatteryCode.ofSoc(Float($0.soc)) == .percent ? String(format: "%.1f", $0.soc) : ""   // LiFePO4: no charge
        } ?? "")

        // NonSensor
        // #514: quaternion first — it is the only unambiguous attitude here.
        // A zero (non-unit) quaternion means "absent" (legacy log) → write blanks.
        let q = nonSensor.flatMap { ns -> (Double, Double, Double, Double)? in
            let n = ns.q0*ns.q0 + ns.q1*ns.q1 + ns.q2*ns.q2 + ns.q3*ns.q3
            return n > 0.5 ? (ns.q0, ns.q1, ns.q2, ns.q3) : nil
        }
        values.append(q.map { String(format: "%.5f", $0.0) } ?? "")
        values.append(q.map { String(format: "%.5f", $0.1) } ?? "")
        values.append(q.map { String(format: "%.5f", $0.2) } ?? "")
        values.append(q.map { String(format: "%.5f", $0.3) } ?? "")
        values.append(nonSensor.map { String(format: "%.2f", $0.roll) } ?? "")
        values.append(nonSensor.map { String(format: "%.2f", $0.pitch) } ?? "")
        values.append(nonSensor.map { String(format: "%.2f", $0.yaw) } ?? "")
        values.append(nonSensor.map { String(format: "%.2f", $0.roll_cmd) } ?? "")
        values.append(nonSensor.map { String(format: "%.2f", $0.e_pos) } ?? "")
        values.append(nonSensor.map { String(format: "%.2f", $0.n_pos) } ?? "")
        values.append(nonSensor.map { String(format: "%.2f", $0.u_pos) } ?? "")
        values.append(nonSensor.map { String(format: "%.2f", $0.e_vel) } ?? "")
        values.append(nonSensor.map { String(format: "%.2f", $0.n_vel) } ?? "")
        values.append(nonSensor.map { String(format: "%.2f", $0.u_vel) } ?? "")
        values.append(nonSensor.map { String(format: "%.1f", $0.altitude_rate) } ?? "")
        values.append(nonSensor.map { $0.alt_landed_flag ? "1" : "0" } ?? "")
        values.append(nonSensor.map { $0.alt_apogee_flag ? "1" : "0" } ?? "")
        values.append(nonSensor.map { $0.vel_u_apogee_flag ? "1" : "0" } ?? "")
        values.append(nonSensor.map { $0.gps_apogee_flag ? "1" : "0" } ?? "")
        values.append(nonSensor.map { $0.pitch_apogee_flag ? "1" : "0" } ?? "")
        values.append(nonSensor.map { $0.apogee_flag ? "1" : "0" } ?? "")
        values.append(nonSensor.map { $0.launch_flag ? "1" : "0" } ?? "")
        values.append(nonSensor.map { $0.deployed_flag ? "1" : "0" } ?? "")

        // Pyro status bits (4 channels)
        values.append(nonSensor.map { $0.pyro1_continuity ? "1" : "0" } ?? "")
        values.append(nonSensor.map { $0.pyro2_continuity ? "1" : "0" } ?? "")
        values.append(nonSensor.map { $0.pyro3_continuity ? "1" : "0" } ?? "")
        values.append(nonSensor.map { $0.pyro4_continuity ? "1" : "0" } ?? "")
        values.append(nonSensor.map { $0.pyro1_fired ? "1" : "0" } ?? "")
        values.append(nonSensor.map { $0.pyro2_fired ? "1" : "0" } ?? "")
        values.append(nonSensor.map { $0.pyro3_fired ? "1" : "0" } ?? "")
        values.append(nonSensor.map { $0.pyro4_fired ? "1" : "0" } ?? "")
        values.append(nonSensor.map { $0.reboot_recovery ? "1" : "0" } ?? "")
        values.append(nonSensor.map { $0.flight_stabilization_enabled ? "1" : "0" } ?? "")
        values.append(nonSensor.flatMap { $0.ekf_ticks.map(String.init) } ?? "")
        values.append(nonSensor.flatMap { $0.shock_gate_trips.map(String.init) } ?? "")

        return values.joined(separator: ",") + "\n"
    }
}

// MARK: - Flight Summary

/// nonisolated: FlightSummary is decoded on background queues (FileCache, CSVGenerator).
nonisolated struct FlightSummary: Codable, Sendable {
    /// Maximum pressure altitude above ground level (meters)
    let max_altitude_m: Double?
    /// Maximum 3D speed from EKF velocity estimate (m/s)
    let max_speed_mps: Double?
    /// Time from launch to motor burnout (seconds). Burnout = moment of peak speed.
    let burnout_time_s: Double?
    /// Time from launch to apogee (seconds). Apogee = first altitude or velocity apogee flag.
    let apogee_time_s: Double?
    /// Runtime roll-control / IMU settings the FC flew with, snapshotted into
    /// the log at launch (#165). nil for flights logged before the firmware
    /// emitted the settings frame.
    let settings: FlightSettings?
    /// #1658: the rocket and computer this flight came from. The converter
    /// fills the out computer's part and the GNSS receiver from the log's own
    /// records (firmware that writes them); the app adds the rest at download.
    /// nil when neither knows, and for flights downloaded before this existed.
    var source: FlightSource? = nil

    // T08-S8 (#2157), by FlightNumbers. What the log can't support is left out.

    /// Which numbers this file holds: from 2 on those below, from 3 on a max
    /// altitude without the pressure pulse of a motor's own ejection charge,
    /// from 4 on what the radio frames say (`radio`; a base station log's
    /// summary has the same on each flight it heard). The app works an older
    /// one out again from the kept log (FileCache.refreshSummary).
    static let currentVersion = 4
    var summary_version: Int? = nil
    /// The highest acceleration along the rocket held under thrust (m/s²).
    var max_thrust_accel_mps2: Double? = nil
    /// Time from launch to the flight computer's landed flag (seconds).
    var flight_time_s: Double? = nil
    /// The descent under a drogue (m/s), where a main slowed it later.
    var descent_rate_drogue_mps: Double? = nil
    /// The descent under the main, or the whole way in with one parachute (m/s).
    var descent_rate_main_mps: Double? = nil
    /// The last position in the log.
    var landing: FlightLanding? = nil
    /// The pyro channels that fired after launch; empty when none did.
    var pyro_events: [FlightPyroEvent]? = nil
    /// #2210: what the frames the rocket recorded as sent say of the flight;
    /// its frame list is empty for a log without any. FlightPairing puts the
    /// flight together with the base station log that heard those frames.
    var radio: FlightRadio? = nil
    /// #2210: the base station logs put on this flight by hand, and taken off
    /// it. The ones the app puts on by itself are not written down: they are
    /// worked out from the two summaries each time.
    var base_logs: FlightBaseLogs? = nil
}

/// #2210: what a person decided about a flight's base station logs, by the
/// logs' names on this phone ("lora_20261230_101000.bin").
nonisolated struct FlightBaseLogs: Codable, Sendable, Equatable {
    var added: [String] = []
    var removed: [String] = []

    init(added: [String] = [], removed: [String] = []) {
        self.added = added
        self.removed = removed
    }

    /// From a summary file's object. A list of an unexpected kind is empty.
    init(json: [String: Any]) {
        added = (json["added"] as? [Any] ?? []).compactMap { $0 as? String }
        removed = (json["removed"] as? [Any] ?? []).compactMap { $0 as? String }
    }

    var isEmpty: Bool { added.isEmpty && removed.isEmpty }

    /// With `log` put on the flight, or taken off it.
    func with(_ log: String, on: Bool) -> FlightBaseLogs {
        FlightBaseLogs(added: added.filter { $0 != log } + (on ? [log] : []),
                       removed: removed.filter { $0 != log } + (on ? [] : [log]))
    }
}

/// #1658: where a flight came from. Filled from the live identity of the
/// computer the app was downloading from (config_identity, fc_identity) and
/// the rocket its board flies in. Every field is optional and omitted when
/// unknown, so "not reported" never reads as a value. Android writes the same
/// keys (FlightSource in FlightSummary.kt).
nonisolated struct FlightSource: Codable, Sendable, Equatable {
    /// Last 4 bytes of the out computer's MAC, hex ("a1cae150").
    var unit_id: String?
    /// The out computer's unit name ("TR-R-e150" until renamed).
    var unit_name: String?
    /// The name of the rocket that board was in at download, else of its last.
    var rocket_profile: String?
    var rocket_id: Int?
    /// #2210: the radio network the rocket was on, and the flight ID its
    /// rocket listed this flight with ("fid"; nil: none, or an older rocket).
    var network_id: Int?
    var flight_id: Int?
    /// Provisioned board revisions (#773), e.g. "V9" or "M1 (asserted)".
    var fc_board: String?
    var oc_board: String?
    /// Firmware stamps, "<sha>[-dirty]+<build>".
    var fc_fw: String?
    var oc_fw: String?
    /// The GNSS receiver the flight flew with ("u-blox", "mosaic-G5"), from the
    /// log's PCX_GNSS record; "none" when that says no receiver was running.
    /// Without the record, the one the flight computer reports at download.
    var fc_gnss: String?
    /// #2054: that receiver's own firmware version ("3.6.0 1.7.33 230831" for a
    /// PX1105R/PX100; nil for receivers that report none). Log-only — it has no
    /// live fc_identity field. It does NOT distinguish the e5weak image from its
    /// base (a provenance stamp, not image verification).
    var fc_gnss_fw: String?
    /// When this phone downloaded the flight, ISO 8601 UTC.
    var downloaded_at: String?
}

extension FlightSource {
    /// The out computer's part, from its record in the log (#1658 step 3).
    init(log id: OcIdentityData) {
        func text(_ s: String) -> String? { s.isEmpty ? nil : s }
        self.init(unit_id: text(id.unit_id), unit_name: text(id.unit_name),
                  rocket_id: Int(id.rocket_id), network_id: id.network_id == 0 ? nil : Int(id.network_id),
                  oc_board: id.board_rev_code == 0 ? nil : id.boardRevName,
                  oc_fw: text(id.fw_version))
    }

    /// The log's record wins for what it knows: the computer that wrote the
    /// log, its name and IDs as they were at the flight, its board and
    /// firmware, and the GNSS receiver that flew (another may be fitted by the
    /// download). The live identity at download fills the rest (the rocket,
    /// the flight computer, when) and anything the log lacks.
    static func merged(log: FlightSource?, live: FlightSource?) -> FlightSource? {
        guard let log else { return live }
        guard let live else { return log }
        return FlightSource(
            unit_id: log.unit_id ?? live.unit_id,
            unit_name: log.unit_name ?? live.unit_name,
            rocket_profile: live.rocket_profile ?? log.rocket_profile,
            rocket_id: log.rocket_id ?? live.rocket_id,
            network_id: log.network_id ?? live.network_id,
            flight_id: live.flight_id ?? log.flight_id,
            fc_board: live.fc_board ?? log.fc_board,
            oc_board: log.oc_board ?? live.oc_board,
            fc_fw: live.fc_fw ?? log.fc_fw,
            oc_fw: log.oc_fw ?? live.oc_fw,
            fc_gnss: log.fc_gnss ?? live.fc_gnss,
            fc_gnss_fw: log.fc_gnss_fw ?? live.fc_gnss_fw,
            downloaded_at: live.downloaded_at ?? log.downloaded_at
        )
    }
}

// MARK: - Flight Settings (#165)

/// Round a float32 to `digits` significant figures so the JSON shows clean
/// gains (e.g. 0.04, not 0.039999999105930) instead of float32→Double noise.
/// `nonisolated` (pure math, no shared state) so the nonisolated `FlightSettings`
/// initializers can call it without a main-actor hop under default MainActor isolation.
/// #1099: nil for NaN/±inf, which JSONEncoder refuses.
private nonisolated func finiteOrNil(_ v: Double?) -> Double? {
    guard let v, v.isFinite else { return nil }
    return v
}

private nonisolated func sigFig(_ v: Float, _ digits: Int = 6) -> Double {
    let d = Double(v)
    if d == 0 || !d.isFinite { return d }
    let mag = floor(log10(abs(d)))
    let factor = pow(10.0, Double(digits - 1) - mag)
    return (d * factor).rounded() / factor
}

/// Settings block written into the per-flight summary JSON. Mirrors every
/// per-rocket setting editable in the app's settings UI (#165) plus the
/// issue's IMU full-scale and outer-loop knobs.
nonisolated struct FlightSettings: Codable, Sendable {
    let fw_git_sha: String
    let fw_dirty: Bool
    let roll_control: RollControlSettings
    let servo: ServoSettings
    let camera: CameraSettings
    let pyro: PyroSettings
    let imu: IMUSettings
    /// #1658: the FC's board revision from the log (v9+, #413), e.g. "V9" or
    /// "M1 (asserted)". nil for logs that predate the field.
    let board: String?

    init(from raw: FlightSettingsData) {
        fw_git_sha = raw.fw_git_sha
        fw_dirty = raw.fwDirty
        board = raw.boardRevName
        roll_control = RollControlSettings(from: raw)
        servo = ServoSettings(from: raw)
        camera = CameraSettings(type: CameraSettings.label(raw.camera_type))
        pyro = PyroSettings(from: raw)
        imu = IMUSettings(
            gyro_fs_dps: Int(raw.ism6_gyro_fs_dps),
            low_g_fs_g: Int(raw.ism6_low_g_fs_g),
            high_g_fs_g: Int(raw.ism6_high_g_fs_g),
            update_rate_hz: raw.ism6_update_rate_hz.map(Int.init),
            dynamic_rate: raw.imuRateDynamic,
            mounting: MountingSettings(from: raw)
        )
    }
}

nonisolated struct RollControlSettings: Codable, Sendable {
    /// "rate" (null-rate inner loop), "angle" (cascaded, single setpoint),
    /// or "angle_profile" (cascaded, follows the waypoint profile).
    let mode: String
    let kp: Double
    let ki: Double
    let kd: Double
    let d_lpf_hz: Double
    let kp_angle: Double
    let cmd_limit_min_deg: Double
    let cmd_limit_max_deg: Double
    let delay_ms: Int
    /// Control-authority speed gate (m/s) that flew; nil on pre-v8 firmware,
    /// which had no speed gate. Control waited for the delay AND this speed.
    let min_speed_mps: Double?
    let rate_cap_dps: Double
    let roll_rate_set_point: Double
    let flight_stabilization_enabled: Bool
    let gain_schedule: GainScheduleSettings
    let profile_semantics: String  // "ramp" (fw v4+: lerp between waypoints) or "step" (pre-v4)
    let profile: [RollWaypointJSON]

    // #1077: `profile_semantics` was added mid-2026. A sidecar written before
    // it existed has no such key, and the synthesized decoder threw
    // keyNotFound — taking the whole summary, headline numbers included,
    // down with it. Absent means the documented pre-v4 value. Every field
    // added to this block from now on needs the same treatment.
    /// Keys an older sidecar holds a field under.
    private enum LegacyKeys: String, CodingKey {
        case guidance_enabled
    }

    init(from decoder: Decoder) throws {
        let c = try decoder.container(keyedBy: CodingKeys.self)
        mode                = try c.decode(String.self, forKey: .mode)
        kp                  = try c.decode(Double.self, forKey: .kp)
        ki                  = try c.decode(Double.self, forKey: .ki)
        kd                  = try c.decode(Double.self, forKey: .kd)
        d_lpf_hz            = try c.decode(Double.self, forKey: .d_lpf_hz)
        kp_angle            = try c.decode(Double.self, forKey: .kp_angle)
        cmd_limit_min_deg   = try c.decode(Double.self, forKey: .cmd_limit_min_deg)
        cmd_limit_max_deg   = try c.decode(Double.self, forKey: .cmd_limit_max_deg)
        delay_ms            = try c.decode(Int.self, forKey: .delay_ms)
        min_speed_mps       = try c.decodeIfPresent(Double.self, forKey: .min_speed_mps)
        rate_cap_dps        = try c.decode(Double.self, forKey: .rate_cap_dps)
        roll_rate_set_point = try c.decode(Double.self, forKey: .roll_rate_set_point)
        // A sidecar written before the rename to flight stabilization holds
        // this under "guidance_enabled".
        if let on = try c.decodeIfPresent(Bool.self, forKey: .flight_stabilization_enabled) {
            flight_stabilization_enabled = on
        } else {
            flight_stabilization_enabled = try decoder.container(keyedBy: LegacyKeys.self)
                .decode(Bool.self, forKey: .guidance_enabled)
        }
        gain_schedule       = try c.decode(GainScheduleSettings.self, forKey: .gain_schedule)
        profile_semantics   = try c.decodeIfPresent(String.self, forKey: .profile_semantics) ?? "step"
        profile             = try c.decodeIfPresent([RollWaypointJSON].self, forKey: .profile) ?? []
    }

    init(from raw: FlightSettingsData) {
        // The firmware only runs the angle cascade when use_angle_control is
        // set (Null Roll / Track Profile toggle) — a stored waypoint profile
        // alone is inert, so it must not decide the exported mode.
        if !raw.useAngleControl {
            mode = "rate"
        } else if raw.num_waypoints > 0 {
            mode = "angle_profile"
        } else {
            mode = "angle"
        }
        kp = sigFig(raw.kp)
        ki = sigFig(raw.ki)
        kd = sigFig(raw.kd)
        d_lpf_hz = sigFig(raw.d_lpf_hz)
        kp_angle = sigFig(raw.kp_angle)
        cmd_limit_min_deg = sigFig(raw.min_cmd_deg)
        cmd_limit_max_deg = sigFig(raw.max_cmd_deg)
        delay_ms = Int(raw.roll_delay_ms)
        min_speed_mps = raw.roll_min_speed_mps.map { sigFig($0) }
        rate_cap_dps = sigFig(raw.kp_angle_rate_cap_dps)
        roll_rate_set_point = sigFig(raw.roll_rate_set_point)
        flight_stabilization_enabled = raw.flightStabilizationEnabled
        gain_schedule = GainScheduleSettings(
            enabled: raw.gainScheduleEnabled,
            v_ref: sigFig(raw.gs_v_ref),
            v_min: sigFig(raw.gs_v_min),
            scale_cap: sigFig(raw.gs_scale_cap)
        )
        // v4+ firmware ramps the target linearly between waypoints and ignores
        // the legacy per-waypoint mode bytes; pre-v4 stepped to the NEXT
        // waypoint's angle honoring per-waypoint null_rate modes. Post-flight
        // analysis branches on this marker, so it must reflect the FIRMWARE
        // version that flew, not what this app version would send.
        profile_semantics = raw.version >= 4 ? "ramp" : "step"
        profile = raw.waypoints.map {
            RollWaypointJSON(
                time_s: sigFig($0.time_s),
                angle_deg: sigFig($0.angle_deg),
                mode: raw.version >= 4 ? nil : ($0.mode == 1 ? "null_rate" : "angle")
            )
        }
    }
}

nonisolated struct GainScheduleSettings: Codable, Sendable {
    let enabled: Bool
    let v_ref: Double
    let v_min: Double
    let scale_cap: Double
}

nonisolated struct RollWaypointJSON: Codable, Sendable {
    let time_s: Double
    let angle_deg: Double
    let mode: String?  // pre-v4 only: "angle" or "null_rate"; omitted on ramp-semantics exports
}

nonisolated struct ServoSettings: Codable, Sendable {
    let enabled: Bool
    let bias_us: [Int]
    let frequency_hz: Int
    let min_pulse_us: Int
    let max_pulse_us: Int
    let fin_min_deg: Double?   // #267: physical fin angle at min_pulse_us (nil pre-v3)
    let fin_max_deg: Double?   // #267: physical fin angle at max_pulse_us (nil pre-v3)

    init(from raw: FlightSettingsData) {
        enabled = raw.servoEnabled
        bias_us = raw.servo_bias_us.map { Int($0) }
        frequency_hz = Int(raw.servo_hz)
        min_pulse_us = Int(raw.servo_min_us)
        max_pulse_us = Int(raw.servo_max_us)
        fin_min_deg = raw.fin_min_deg.map { sigFig($0) }
        fin_max_deg = raw.fin_max_deg.map { sigFig($0) }
    }
}

nonisolated struct CameraSettings: Codable, Sendable {
    let type: String   // "none" | "gopro" | "runcam"

    static func label(_ t: UInt8) -> String {
        switch t {
        case 1: return "gopro"
        case 2: return "runcam"
        default: return "none"
        }
    }
}

nonisolated struct PyroSettings: Codable, Sendable {
    let ch1: PyroChannelSettings
    let ch2: PyroChannelSettings
    let ch3: PyroChannelSettings
    let ch4: PyroChannelSettings

    init(from raw: FlightSettingsData) {
        ch1 = PyroChannelSettings(enabled: raw.pyro_enabled[0],
                                  mode: raw.pyro_trigger_mode[0],
                                  value: raw.pyro_trigger_value[0])
        ch2 = PyroChannelSettings(enabled: raw.pyro_enabled[1],
                                  mode: raw.pyro_trigger_mode[1],
                                  value: raw.pyro_trigger_value[1])
        ch3 = PyroChannelSettings(enabled: raw.pyro_enabled[2],
                                  mode: raw.pyro_trigger_mode[2],
                                  value: raw.pyro_trigger_value[2])
        ch4 = PyroChannelSettings(enabled: raw.pyro_enabled[3],
                                  mode: raw.pyro_trigger_mode[3],
                                  value: raw.pyro_trigger_value[3])
    }
}

nonisolated struct PyroChannelSettings: Codable, Sendable {
    let enabled: Bool
    /// "time_after_apogee" (value = seconds), "altitude_on_descent" (value =
    /// meters AGL), or an ascent mode (staging, air start; value = seconds):
    /// "time_after_launch", "time_after_burnout" (the names
    /// Data_Analysis/flight_report/flight_settings.py uses).
    let trigger_mode: String
    let trigger_value: Double

    init(enabled: Bool, mode: UInt8, value: Float) {
        self.enabled = enabled
        self.trigger_mode = Self.modeName(mode)
        self.trigger_value = sigFig(value)
    }

    /// Firmware `PyroTriggerMode`. Any other byte reads as time after apogee,
    /// as every mode but 1 always did here.
    static func modeName(_ mode: UInt8) -> String {
        switch mode {
        case 1: return "altitude_on_descent"
        case 2: return "time_after_launch"
        case 3: return "time_after_burnout"
        default: return "time_after_apogee"
        }
    }
}

nonisolated struct IMUSettings: Codable, Sendable {
    let gyro_fs_dps: Int
    let low_g_fs_g: Int
    let high_g_fs_g: Int
    /// Logged IMU sample rate in Hz (v5 settings frames). nil on older
    /// logs, which ran the then-fixed build default. When `dynamic_rate` is
    /// true this is the rate at the snapshot — i.e. the boost rate — not the
    /// rate for the whole flight.
    let update_rate_hz: Int?
    /// The rocket flew the dynamic logging rate: `update_rate_hz` through
    /// boost and coast, then a step down to a lower rate at the first row
    /// whose "Deployed Flag" column is 1.
    let dynamic_rate: Bool
    /// Board→rocket mounting orientation (v2 settings frames). nil on
    /// pre-orientation logs, which always meant the +X-nose mounting.
    let mounting: MountingSettings?
}

// #1077: `dynamic_rate` was added mid-2026; a sidecar without it must decode
// as the then-fixed rate (false), not fail. Extension so the memberwise
// initialiser the generator uses stays available.
extension IMUSettings {
    init(from decoder: Decoder) throws {
        let c = try decoder.container(keyedBy: CodingKeys.self)
        gyro_fs_dps    = try c.decode(Int.self, forKey: .gyro_fs_dps)
        low_g_fs_g     = try c.decode(Int.self, forKey: .low_g_fs_g)
        high_g_fs_g    = try c.decode(Int.self, forKey: .high_g_fs_g)
        update_rate_hz = try c.decodeIfPresent(Int.self, forKey: .update_rate_hz)
        dynamic_rate   = try c.decodeIfPresent(Bool.self, forKey: .dynamic_rate) ?? false
        mounting       = try c.decodeIfPresent(MountingSettings.self, forKey: .mounting)
    }
}

nonisolated struct MountingSettings: Codable, Sendable {
    /// Which board axis pointed at the nose + clocking, e.g. "+X", "-Z r90".
    let orientation: String
    /// How it was determined: "default" | "manual" | "auto_snap" | "auto_exact".
    let mode: String
    /// Auto-snap residual angle (deg); 0 for default/manual.
    let residual_deg: Double

    init?(from raw: FlightSettingsData) {
        guard let code = raw.b2r_code, let mode = raw.b2r_mode else { return nil }
        orientation = FlightSettingsData.b2rName(code: code)
        switch mode {
        case 1: self.mode = "manual"
        case 2: self.mode = "auto_snap"
        case 3: self.mode = "auto_exact"
        default: self.mode = "default"
        }
        residual_deg = sigFig(raw.b2r_residual_deg ?? 0, 3)
    }
}

// MARK: - CSV Errors

enum CSVError: Error {
    case noData
    case cannotCreateFile
}
