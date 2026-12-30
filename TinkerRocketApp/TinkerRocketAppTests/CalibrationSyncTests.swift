//
//  CalibrationSyncTests.swift
//  TinkerRocketAppTests
//
//  Which calibration counts when a phone connects to a board (#2157 T09-S3),
//  against the cases both apps share
//  (tests_cpp/fixtures/app_behavior/calibration_sync.json). Android twin:
//  CalibrationSyncTest.kt. What is asked and sent on a link is in
//  SettingsSyncTests.
//

import XCTest
@testable import TinkerRocketApp

@MainActor
final class CalibrationSyncTests: XCTestCase {

    private let then = Date(timeIntervalSince1970: 5)
    private let now = Date(timeIntervalSince1970: 9)

    private func cases(_ list: String, atLeast count: Int) throws -> [SharedCases.Object] {
        let cases = try XCTUnwrap(SharedCases.file("calibration_sync.json")[list] as? [SharedCases.Object])
        XCTAssertGreaterThanOrEqual(cases.count, count, "the file lost its cases")
        return cases
    }

    private func advisory(_ says: Any?) throws -> CalibrationSync.Advisory? {
        switch try XCTUnwrap(says as? String) {
        case "none": return CalibrationSync.Advisory.none
        case "missing": return .missing
        case "sent": return .sent
        case "same": return nil
        case let other: throw NSError(domain: "unknown: \(other)", code: 0)
        }
    }

    func testTheMagnetometer() throws {
        let rocket = UUID()
        func cal(_ offset: Any?, at date: Date, rocketId: UUID? = nil) -> MagCalData? {
            (offset as? [NSNumber]).map {
                MagCalData(offsetX: $0[0].int16Value, offsetY: $0[1].int16Value, offsetZ: $0[2].int16Value,
                           fieldR_uT: 49.5, residualUT: 1.2, calibratedOnUnitID: "B1", calibratedAt: date,
                           rocketId: rocketId)
            }
        }
        let subTypes: [String: MagCalSubType] = ["idle": .idle, "sampling": .sampling, "review": .review,
                                                 "applied": .applied, "aborted": .aborted, "verifying": .verifying]
        for c in try cases("mag", atLeast: 12) {
            let board = try XCTUnwrap(c["board"] as? [Any])
            let offset = board.dropFirst().compactMap { ($0 as? NSNumber)?.int16Value } + [0, 0, 0]
            let status = MagCalStatus(
                subType: try XCTUnwrap(subTypes[try XCTUnwrap(board.first as? String)]), coverageBins: 0,
                sampleCount: 0, instantaneousFieldUT: 0, offsetX: offset[0], offsetY: offset[1], offsetZ: offset[2],
                fieldR_uT: 49.5, residualUT: 1.2, rejectCode: .ok, coverageMask: 0,
                liveX_uT: 0, liveY_uT: 0, liveZ_uT: 0, partialMask: 0)
            let step = CalibrationSync.mag(status, saved: cal(c["phone"], at: then, rocketId: rocket),
                                           sent: try XCTUnwrap(c["sent"] as? Bool), unitID: "B1", now: now)
            // Nobody knows which rocket one that was only read was made in.
            XCTAssertEqual(step, .init(keep: cal(c["keep"], at: now), send: cal(c["send"], at: then, rocketId: rocket),
                                       advisory: try advisory(c["says"]), done: try XCTUnwrap(c["done"] as? Bool)),
                           "\(c)")
        }
    }

    func testTheGyroAndTheHighG() throws {
        func cal(_ parts: Any?, at date: Date) -> SensorCalData? {
            (parts as? [[NSNumber]]).map {
                SensorCalData(gyroX: $0[0][0].int16Value, gyroY: $0[0][1].int16Value, gyroZ: $0[0][2].int16Value,
                              hgX: $0[1][0].floatValue, hgY: $0[1][1].floatValue, hgZ: $0[1][2].floatValue,
                              calibratedOnUnitID: "B1", calibratedAt: date)
            }
        }
        for c in try cases("gyro", atLeast: 12) {
            let board = cal(c["board"], at: now)
            let status = SensorCalStatus(valid: board != nil, gyroX: board?.gyroX ?? 0, gyroY: board?.gyroY ?? 0,
                                         gyroZ: board?.gyroZ ?? 0, hgX: board?.hgX ?? 0, hgY: board?.hgY ?? 0,
                                         hgZ: board?.hgZ ?? 0)
            let step = CalibrationSync.gyro(status, saved: cal(c["phone"], at: then),
                                            sent: try XCTUnwrap(c["sent"] as? Bool), unitID: "B1", now: now)
            // A copy goes out as it was saved; one that was filled in is new.
            XCTAssertEqual(step, .init(keep: cal(c["keep"], at: now), send: cal(c["send"], at: board == nil ? then : now),
                                       advisory: try advisory(c["says"]), done: try XCTUnwrap(c["done"] as? Bool)),
                           "\(c)")
        }
    }

    func testTheLines() throws {
        for c in try cases("texts", atLeast: 6) {
            let kind = try XCTUnwrap(CalibrationSync.Kind(rawValue: XCTUnwrap(c["kind"] as? String)))
            XCTAssertEqual(CalibrationSync.text(kind, try XCTUnwrap(advisory(c["says"]))), c["text"] as? String, "\(c)")
        }
    }
}
