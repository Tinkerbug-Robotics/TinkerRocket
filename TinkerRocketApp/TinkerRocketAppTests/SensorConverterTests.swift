import XCTest
@testable import TinkerRocketApp

// These structs expose only binary-data initialisers, so each test builds
// a Data blob with the fields it needs and lets the struct's init(from:)
// parse it.  Helpers below keep the byte-packing out of the test bodies.

private extension Data {
    mutating func appendLE<T: FixedWidthInteger>(_ v: T) {
        var le = v.littleEndian
        Swift.withUnsafeBytes(of: &le) { buf in self.append(contentsOf: buf) }
    }
}

private func makeISM6Data(
    timeUs: UInt32 = 0,
    accLow: (Int16, Int16, Int16) = (0, 0, 0),
    accHigh: (Int16, Int16, Int16) = (0, 0, 0),
    gyro: (Int16, Int16, Int16) = (0, 0, 0)
) throws -> ISM6HG256Data {
    var d = Data()
    d.appendLE(timeUs)
    d.appendLE(accLow.0); d.appendLE(accLow.1); d.appendLE(accLow.2)
    d.appendLE(accHigh.0); d.appendLE(accHigh.1); d.appendLE(accHigh.2)
    d.appendLE(gyro.0); d.appendLE(gyro.1); d.appendLE(gyro.2)
    return try ISM6HG256Data(from: d)
}

private func makeBMP585Data(timeUs: UInt32 = 0, tempC: Double, pressurePa: Double) throws -> BMP585Data {
    var d = Data()
    d.appendLE(timeUs)
    d.appendLE(Int32(tempC * 65536.0))   // temp_q16
    d.appendLE(UInt32(pressurePa * 64.0)) // press_q6
    return try BMP585Data(from: d)
}

private func makeMag(timeUs: UInt32 = 0, x: UInt32, y: UInt32, z: UInt32) throws -> MMC5983MAData {
    var d = Data()
    d.appendLE(timeUs)
    d.appendLE(x); d.appendLE(y); d.appendLE(z)
    return try MMC5983MAData(from: d)
}

private func makeIIS2MDC(timeUs: UInt32 = 0, x: Int16, y: Int16, z: Int16) throws -> IIS2MDCData {
    var d = Data()
    d.appendLE(timeUs)
    d.appendLE(x); d.appendLE(y); d.appendLE(z)
    return try IIS2MDCData(from: d)
}

private func makeGNSS(
    timeUs: UInt32 = 0,
    latE7: Int32, lonE7: Int32, altMm: Int32,
    numSats: UInt8 = 0, pdopX10: UInt8 = 0
) throws -> GNSSData {
    var d = Data()
    d.appendLE(timeUs)
    d.appendLE(UInt16(0))                 // year
    d.append(contentsOf: [0, 0])          // month, day
    d.append(contentsOf: [0, 0, 0])       // hour, minute, second
    d.appendLE(UInt16(0))                 // milli_second
    d.append(contentsOf: [0])             // fix_mode
    d.append(contentsOf: [numSats, pdopX10])
    d.appendLE(latE7); d.appendLE(lonE7); d.appendLE(altMm)
    d.appendLE(Int32(0)); d.appendLE(Int32(0)); d.appendLE(Int32(0))  // velocities
    d.append(contentsOf: [0, 0])          // h_acc, v_acc
    return try GNSSData(from: d)
}

private func makeNonSensor(
    timeUs: UInt32 = 0,
    flags: UInt8 = 0,
    rocketState: UInt8 = 0,
    pyroStatus: UInt8 = 0,
    apogeeFlags: UInt8 = 0
) throws -> NonSensorData {
    var d = Data()
    d.appendLE(timeUs)
    // q0..q3 + roll_cmd (5 × Int16 = 10 bytes)
    for _ in 0..<5 { d.appendLE(Int16(0)) }
    // e/n/u_pos + e/n/u_vel (6 × Int32 = 24 bytes)
    for _ in 0..<6 { d.appendLE(Int32(0)) }
    d.append(contentsOf: [flags, rocketState])
    d.appendLE(Int16(0))           // baro_alt_rate_dmps
    d.append(contentsOf: [pyroStatus, apogeeFlags])
    return try NonSensorData(from: d)
}

final class SensorConverterTests: XCTestCase {

    let converter = SensorConverter()

    // MARK: - IMU

    func testIMU_ZeroRaw_ZeroSI() throws {
        let raw = try makeISM6Data(timeUs: 1000)
        let si = converter.convertISM6HG256(raw)

        XCTAssertEqual(si.time_us, 1000)
        XCTAssertEqual(si.low_g_acc_x, 0.0, accuracy: 1e-6)
        XCTAssertEqual(si.low_g_acc_y, 0.0, accuracy: 1e-6)
        XCTAssertEqual(si.low_g_acc_z, 0.0, accuracy: 1e-6)
        XCTAssertEqual(si.gyro_x, 0.0, accuracy: 1e-6)
        XCTAssertEqual(si.gyro_y, 0.0, accuracy: 1e-6)
        XCTAssertEqual(si.gyro_z, 0.0, accuracy: 1e-6)
    }

    func testIMU_FullScale_CorrectConversion() throws {
        // 16g full-scale, 16-bit two's complement: raw 32767 → (16*g) * 32767/32768.
        let raw = try makeISM6Data(accLow: (32767, 0, 0))
        let si = converter.convertISM6HG256(raw)

        let expected = 16.0 * 9.80665 * (32767.0 / 32768.0)
        XCTAssertEqual(si.low_g_acc_x, expected, accuracy: 0.1)
    }

    func testIMU_GyroSensitivity_MatchesFirmware369Fix() throws {
        // #564: ST gyros use a FIXED per-FS sensitivity, NOT FS/32768. The
        // ISM6HG256 datasheet gives 8.75 mdps/LSB at ±250 dps, doubling each
        // FS step → 140 mdps/LSB at ±4000 (mdps/LSB = FS * 0.035). The
        // firmware converter was fixed in #369 (TR_Sensor_Data_Converter.cpp);
        // this pins the app converter to the same 0.14 dps/LSB so the two
        // can't drift apart again. The stale FS/32768 form (122.07 mdps/LSB)
        // understated every post-flight CSV gyro value by ~12.8%.
        let raw = try makeISM6Data(gyro: (1000, -2000, 500))
        let si = converter.convertISM6HG256(raw)

        // Default zero rotation: raw maps straight through at 0.14 dps/LSB.
        XCTAssertEqual(si.gyro_x,  140.0, accuracy: 1e-9)
        XCTAssertEqual(si.gyro_y, -280.0, accuracy: 1e-9)
        XCTAssertEqual(si.gyro_z,   70.0, accuracy: 1e-9)

        // Guard the exact regression: FS/32768 would give 122.07 dps here.
        let staleDps = 1000.0 * (4000.0 / 32768.0)
        XCTAssertNotEqual(si.gyro_x, staleDps, accuracy: 0.01,
                          "gyro scale regressed to the pre-#369 FS/32768 form")
    }

    // MARK: - GNSS

    func testGNSS_LatLonAlt() throws {
        let raw = try makeGNSS(
            latE7: 337000000,     // 33.7 deg
            lonE7: -1184000000,   // -118.4 deg
            altMm: 150000,        // 150 m
            numSats: 12,
            pdopX10: 15           // PDOP 1.5
        )
        let si = converter.convertGNSS(raw)

        XCTAssertEqual(si.lat, 33.7, accuracy: 1e-6)
        XCTAssertEqual(si.lon, -118.4, accuracy: 1e-6)
        XCTAssertEqual(si.alt, 150.0, accuracy: 1e-3)
        XCTAssertEqual(si.num_sats, 12)
        XCTAssertEqual(si.pdop, 1.5, accuracy: 0.01)
    }

    // MARK: - Baro

    func testBaro_Conversion() throws {
        let raw = try makeBMP585Data(timeUs: 5000, tempC: 25.0, pressurePa: 101325.0)
        let si = converter.convertBMP585(raw)

        XCTAssertEqual(si.temperature, 25.0, accuracy: 0.01)
        XCTAssertEqual(si.pressure, 101325.0, accuracy: 1.0)
    }

    // MARK: - Magnetometer

    func testMag_ZeroCentered() throws {
        // Centre value is 2^17 = 131072; converted output should be 0.
        let raw = try makeMag(timeUs: 2000, x: 131072, y: 131072, z: 131072)
        let si = converter.convertMMC5983MA(raw)

        XCTAssertEqual(si.mag_x, 0.0, accuracy: 0.01)
        XCTAssertEqual(si.mag_y, 0.0, accuracy: 0.01)
        XCTAssertEqual(si.mag_z, 0.0, accuracy: 0.01)
    }

    func testIIS2MDC_ZeroRaw() throws {
        // Raw 0 -> 0 µT; signed-int axes so no centering needed.
        let raw = try makeIIS2MDC(timeUs: 3000, x: 0, y: 0, z: 0)
        let si = converter.convertIIS2MDC(raw)

        XCTAssertEqual(si.time_us, 3000)
        XCTAssertEqual(si.mag_x, 0.0, accuracy: 1e-9)
        XCTAssertEqual(si.mag_y, 0.0, accuracy: 1e-9)
        XCTAssertEqual(si.mag_z, 0.0, accuracy: 1e-9)
    }

    func testIIS2MDC_SensitivityIs0_15uTPerLSB() throws {
        // Datasheet 9.13: 0.15 µT/LSB.  With zero rotation (default),
        // raw 100 should map to 15 µT on each axis — chip X reversed, since
        // the IIS2MDC's axes are left-handed (see the frame tests below).
        let raw = try makeIIS2MDC(x: 100, y: 200, z: -100)
        let si = converter.convertIIS2MDC(raw)

        XCTAssertEqual(si.mag_x, -15.0, accuracy: 1e-6)
        XCTAssertEqual(si.mag_y,  30.0, accuracy: 1e-6)
        XCTAssertEqual(si.mag_z, -15.0, accuracy: 1e-6)
    }

    // MARK: - IIS2MDC chip frame (left-handed)
    // ST's IIS2MDC axes are a left-handed set, so a sensor→board rotation
    // alone mirrors board y.  Pinned to the #204 bench (config.h): board +X
    // north reads the field on chip -Y, board +X east reads it on chip -X.

    private func assertBenchReadings(_ c: SensorConverter, file: StaticString = #filePath, line: UInt = #line) throws {
        // Board +X north: field on chip -Y → board +X.
        let north = c.convertIIS2MDC(try makeIIS2MDC(x: 0, y: -150, z: 0))
        XCTAssertEqual(north.mag_x, 22.5, accuracy: 1e-6, file: file, line: line)
        XCTAssertEqual(north.mag_y,  0.0, accuracy: 1e-6, file: file, line: line)
        // Board +X east (north is board +Y): field on chip -X → board +Y.
        let east = c.convertIIS2MDC(try makeIIS2MDC(x: -150, y: 0, z: 0))
        XCTAssertEqual(east.mag_x,  0.0, accuracy: 1e-6, file: file, line: line)
        XCTAssertEqual(east.mag_y, 22.5, accuracy: 1e-6, file: file, line: line)
        // Chip Z is board Z.
        let up = c.convertIIS2MDC(try makeIIS2MDC(x: 0, y: 0, z: 300))
        XCTAssertEqual(up.mag_z, 45.0, accuracy: 1e-6, file: file, line: line)
    }

    func testIIS2MDC_BenchReadingsLandOnTheBoardAxes() throws {
        let c = SensorConverter()
        c.configureMiniRotation(imuDeg: -45.0, magDeg: 180.0, iisDeg: 90.0)
        try assertBenchReadings(c)
    }

    func testIIS2MDC_PreV4LogFallsBackToThe90DegPlacement() throws {
        // format_version < 4 carries no IIS2MDC rotation; every such log with
        // an IIS2MDC stream is a V8/V9 at +90 deg — not the MMC's angle.
        let c = SensorConverter()
        c.configureMiniRotation(imuDeg: -45.0, magDeg: 180.0, iisDeg: nil)
        try assertBenchReadings(c)
    }

    // MARK: - QMC5883P chip frame (#1590)
    // As TR_QMC5883P configures it the chip's Z points into the board; its
    // signs (+1, -1, -1) bring Z out of the top, and the board rotation is
    // then the placement: Beetle -90 (measured on a bench log), V10 180.

    private func qmcMatrix(_ c: SensorConverter) throws -> [[Double]] {
        let cols = try [(Int16(3750), Int16(0), Int16(0)), (0, 3750, 0), (0, 0, 3750)].map { v -> [Double] in
            let si = c.convertIIS2MDC(try makeIIS2MDC(x: v.0, y: v.1, z: v.2))
            return [si.mag_x / 100.0, si.mag_y / 100.0, si.mag_z / 100.0]
        }
        return (0..<3).map { r in (0..<3).map { k in cols[k][r] } }
    }

    private func qmcConverter(stampDeg: Double) throws -> SensorConverter {
        var d = Data()
        d.appendLE(UInt8(16)); d.appendLE(UInt16(256)); d.appendLE(UInt16(4000))
        d.appendLE(Int16(-4500)); d.appendLE(Int16(18000)); d.appendLE(UInt8(6))
        d.appendLE(Int16(0)); d.appendLE(Int16(0)); d.appendLE(Int16(0))           // hg bias
        d.appendLE(UInt8(0)); d.appendLE(UInt8(0))                                 // b2r code/mode
        d.appendLE(Int16(10000)); d.appendLE(Int16(0)); d.appendLE(Int16(0)); d.appendLE(Int16(0))
        d.appendLE(Int16(stampDeg * 100.0))                                        // v4 iis rotation
        d.append(contentsOf: [UInt8](repeating: 0, count: 13))                     // v5 flight stabilization echo
        d.appendLE(OutStatusQueryData.magTypeQMC5883P)                              // v6 mag_type
        let q = try OutStatusQueryData(from: d)
        let c = SensorConverter()
        c.configureMiniRotation(imuDeg: q.imuRotationDeg, magDeg: q.magRotationDeg,
                                iisDeg: q.iisRotationDegApplied)
        c.configureMagScale(utPerLsb: q.magUtPerLsb)
        c.configureMagChipSigns(q.magChipSigns)
        return c
    }

    func testQMC5883P_BeetleMapsAsMeasured() throws {
        let want: [[Double]] = [[0, -1, 0], [-1, 0, 0], [0, 0, -1]]
        // Stamped -90 (after #1590), or +90 by the firmware before it.
        for stamp in [-90.0, 90.0] {
            let m = try qmcMatrix(try qmcConverter(stampDeg: stamp))
            for r in 0..<3 { for k in 0..<3 {
                XCTAssertEqual(m[r][k], want[r][k], accuracy: 1e-9, "stamp \(stamp) row \(r) col \(k)")
            } }
        }
    }

    func testQMC5883P_V10MapsAsInferred() throws {
        let want: [[Double]] = [[-1, 0, 0], [0, 1, 0], [0, 0, -1]]
        let m = try qmcMatrix(try qmcConverter(stampDeg: 180.0))
        for r in 0..<3 { for k in 0..<3 {
            XCTAssertEqual(m[r][k], want[r][k], accuracy: 1e-9, "row \(r) col \(k)")
        } }
    }

    // MARK: - NonSensor flag extraction (#196)

    func testNonSensor_BurnoutFlag_FalseWhenBitClear() throws {
        // No NSF_BURNOUT bit set
        let raw = try makeNonSensor(flags: 0b0000_0000)
        let si = converter.convertNonSensor(raw)
        XCTAssertFalse(si.burnout_flag,
                       "burnout_flag should be false when NSF_BURNOUT bit is clear")
    }

    func testNonSensor_BurnoutFlag_TrueWhenBitSet() throws {
        // NSF_BURNOUT is bit 4 (1 << 4 = 0x10)
        let raw = try makeNonSensor(flags: 1 << 4)
        let si = converter.convertNonSensor(raw)
        XCTAssertTrue(si.burnout_flag,
                      "burnout_flag should be true when NSF_BURNOUT bit is set")
    }

    func testNonSensor_BurnoutFlag_IndependentOfOtherFlags() throws {
        // All other NSF_* bits set, NSF_BURNOUT clear
        let otherBits: UInt8 = (1<<0) | (1<<1) | (1<<2) | (1<<3) | (1<<5) | (1<<6) | (1<<7)
        let raw = try makeNonSensor(flags: otherBits)
        let si = converter.convertNonSensor(raw)
        XCTAssertFalse(si.burnout_flag,
                       "burnout_flag must not be set by neighboring flag bits")
        // Sanity: the bits we DID set should be reflected.
        XCTAssertTrue(si.alt_landed_flag)
        XCTAssertTrue(si.alt_apogee_flag)
        XCTAssertTrue(si.vel_u_apogee_flag)
        XCTAssertTrue(si.launch_flag)
    }
}
