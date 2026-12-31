//
//  ActiveRocketSyncerTests.swift
//  TinkerRocketAppTests
//
//  What a board that is owed nothing is read for (issues #132, #915): its
//  values win over the rocket's, at the precision it reports them. And its
//  calibrations: pushed from the board's record, or asked for.
//

import XCTest
@testable import TinkerRocketApp

@MainActor
final class ActiveRocketSyncerTests: XCTestCase {

    private func cal(on unitID: String) -> MagCalData {
        MagCalData(offsetX: 1, offsetY: 2, offsetZ: 3,
                   fieldR_uT: 48, residualUT: 2,
                   calibratedOnUnitID: unitID, calibratedAt: Date())
    }

    // MARK: - Adoption: the board wins (#915)

    /// A readback whose values all match RocketProfile's factory defaults, so
    /// a test only has to state the field it cares about.
    private func matchingConfig() -> RocketConfig {
        let p = RocketProfile.makeDefault(name: "x")
        var c = RocketConfig()
        c.servoBias1 = p.servoBias1
        c.servoHz = p.servoHz
        c.servoMinUs = p.servoMinUs
        c.servoMaxUs = p.servoMaxUs
        c.pidKp = p.pidKp; c.pidKi = p.pidKi; c.pidKd = p.pidKd
        c.pidMinCmd = p.pidMinCmd; c.pidMaxCmd = p.pidMaxCmd
        c.servoEnabled = p.servoControlEnabled
        c.gainScheduleEnabled = p.gainScheduleEnabled
        c.servoEnabledFromFlightComputer = true   // #1708: current firmware, rail up
        c.gainScheduleFromFlightComputer = true
        c.useAngleControl = p.useAngleControl
        c.rollDelayMs = p.rollDelayMs
        c.rollMinSpeedMps = p.rollMinSpeedMps
        c.rateCapDps = p.rateCapDps
        c.kpAngle = p.kpAngle
        c.integralSepThreshold = p.integralSepThreshold
        c.rollGainsReported = true
        c.flightStabilizationEnabled = p.flightStabilizationEnabled
        c.cameraType = p.cameraType
        c.cameraSource = .flightComputer   // #1472: current firmware, rail up
        c.imuOrientSetting = p.imuOrientSetting
        c.imuRateHz = p.imuRateHz
        c.pyro1Enabled = p.pyro1Enabled
        c.pyro1TriggerMode = p.pyro1TriggerMode
        c.pyro1TriggerValue = p.pyro1TriggerValue
        c.pyro2Enabled = p.pyro2Enabled
        c.pyro2TriggerMode = p.pyro2TriggerMode
        c.pyro2TriggerValue = p.pyro2TriggerValue
        c.pyro3Enabled = p.pyro3Enabled
        c.pyro3TriggerMode = p.pyro3TriggerMode
        c.pyro3TriggerValue = p.pyro3TriggerValue
        c.pyro4Enabled = p.pyro4Enabled
        c.pyro4TriggerMode = p.pyro4TriggerMode
        c.pyro4TriggerValue = p.pyro4TriggerValue
        c.pyroSource = .flightComputer
        c.pyroStoredOnFlightComputer = true
        return c
    }

    func testAgreementReportsNothingChanged() {
        var p = RocketProfile.makeDefault(name: "Rolly Polly")
        XCTAssertEqual(BoardRig.read(&p, from: matchingConfig()), [])
    }

    func testRocketValueOverwritesTheProfile() {
        var p = RocketProfile.makeDefault(name: "Rolly Polly")
        p.pidKp = 0.30
        var cfg = matchingConfig()
        cfg.pidKp = 0.12
        let changed = BoardRig.read(&p, from: cfg)
        XCTAssertEqual(changed, [.pid])
        XCTAssertEqual(p.pidKp, 0.12, "the rocket's gain wins, not the phone's")
    }

    /// The whole point of #915: the rocket the phone connected to must come
    /// away flying what it already had, and the rocket's settings must say so.
    func testAnotherAirframesOrientationDoesNotSurvive() {
        var p = RocketProfile.makeDefault(name: "Wrong airframe")
        p.imuOrientSetting = 7            // manual, from a different rocket
        var cfg = matchingConfig()
        cfg.imuOrientSetting = 0xFF       // this rocket is on pad auto-detect
        let changed = BoardRig.read(&p, from: cfg)
        XCTAssertEqual(changed, [.imuOrient])
        XCTAssertEqual(p.imuOrientSetting, 0xFF)
    }

    /// Wire rounding must not manufacture a diff on every single connect:
    /// kp crosses at 4 decimals, kpAngle at 2, pyro values at 1.
    func testWireRoundingIsNotADifference() {
        var p = RocketProfile.makeDefault(name: "x")
        p.pidKp = 0.120004            // rounds to 0.1200 on the wire
        p.kpAngle = 2.001             // rounds to 2.00
        p.pyro2TriggerValue = 100.04  // rounds to 100.0
        var cfg = matchingConfig()
        cfg.pidKp = 0.12
        cfg.kpAngle = 2.0
        cfg.pyro2TriggerValue = 100.0
        XCTAssertEqual(BoardRig.read(&p, from: cfg), [])
    }

    /// #253 sentinels mean "the firmware is on its own default", and
    /// RocketConfig then holds the APP's defaults — adopting those would
    /// overwrite deliberately-tuned settings with a number nobody chose.
    func testUnreportedRollGainsAreLeftAlone() {
        var p = RocketProfile.makeDefault(name: "x")
        p.rateCapDps = 120
        p.kpAngle = 5
        var cfg = matchingConfig()
        cfg.rollGainsReported = false     // rocket sent the sentinels
        XCTAssertEqual(BoardRig.read(&p, from: cfg), [])
        XCTAssertEqual(p.rateCapDps, 120)
        XCTAssertEqual(p.kpAngle, 5)
    }

    /// Firmware too old to report orientation / IMU rate leaves those nil;
    /// the rocket keeps its own rather than being reset to an invention.
    func testFieldsThisFirmwareNeverReportsAreKept() {
        var p = RocketProfile.makeDefault(name: "x")
        p.imuOrientSetting = 7
        p.imuRateHz = 1920
        var cfg = matchingConfig()
        cfg.imuOrientSetting = nil
        cfg.imuRateHz = nil
        XCTAssertEqual(BoardRig.read(&p, from: cfg), [])
        XCTAssertEqual(p.imuOrientSetting, 7)
        XCTAssertEqual(p.imuRateHz, 1920)
    }

    /// Groups the readback never covers must survive untouched — adoption
    /// may not silently reset what it cannot see.
    func testUnreportedGroupsSurviveAdoption() {
        var p = RocketProfile.makeDefault(name: "x")
        p.servoBias2 = 40
        p.finTravelDeg = 90
        p.finRingMode = 1
        p.pnNavGain = 9
        p.rollWaypoints = [RollWaypoint(timeSeconds: 1, angleDeg: 90)]
        _ = BoardRig.read(&p, from: matchingConfig())
        XCTAssertEqual(p.servoBias2, 40)
        XCTAssertEqual(p.finTravelDeg, 90)
        XCTAssertEqual(p.finRingMode, 1)
        XCTAssertEqual(p.pnNavGain, 9)
        XCTAssertEqual(p.rollWaypoints.count, 1)
    }

    /// The four channels are one group, named once: they are one command, and
    /// one board's four are owed to the rocket's other boards together. (Each
    /// channel had a label of its own while settings were kept per board.)
    func testAnyPyroChannelIsAdoptedAsPyro() {
        var p = RocketProfile.makeDefault(name: "x")
        var cfg = matchingConfig()
        cfg.pyro1Enabled = !p.pyro1Enabled
        cfg.pyro3TriggerValue = p.pyro3TriggerValue + 50
        XCTAssertEqual(BoardRig.read(&p, from: cfg), [.pyro])
        XCTAssertEqual(p.pyro1Enabled, cfg.pyro1Enabled)
        XCTAssertEqual(p.pyro3TriggerValue, cfg.pyro3TriggerValue)
    }

    func testAdoptionIsIdempotent() {
        var p = RocketProfile.makeDefault(name: "x")
        p.cameraType = 0
        var cfg = matchingConfig()
        cfg.cameraType = 1
        XCTAssertEqual(BoardRig.read(&p, from: cfg),
                       [.camera])
        XCTAssertEqual(BoardRig.read(&p, from: cfg), [],
                       "a second connect with the same rocket reports nothing")
    }

    // MARK: - The firmware config report (#915 follow-up)

    private func servoExtras() -> RocketServoExtras {
        RocketServoExtras(bias2: 0, bias3: 0, bias4: 0,
                          finMinDeg: -60, finMaxDeg: 60,
                          finAzimuths: [0, 90, 180, 270],
                          finReverseMask: 0, finRollReverseMask: 0)
    }

    private func flightStabilizationExtras() -> RocketFlightStabilizationExtras {
        let p = RocketProfile.makeDefault(name: "x")
        return RocketFlightStabilizationExtras(
            navGain: p.pnNavGain, maxAccel: p.pnMaxAccel,
            accelToFin: p.pnAccelToFin, maxFinDeg: p.pnMaxFinDeg,
            minSpeed: p.pnMinSpeed, coastDelayMs: p.pnCoastDelayMs,
            targetMode: p.pnTargetMode, targetE: p.pnTargetE, targetN: p.pnTargetN,
            targetAltM: p.pnTargetAltM, kpPos: p.pnKpPos, kdVel: p.pnKdVel,
            flightStabilizationLaw: p.pnFlightStabilizationLaw, enabled: p.flightStabilizationEnabled)
    }

    /// A rocket that reports everything and agrees about all of it.
    private func fullyReportingConfig() -> RocketConfig {
        var c = matchingConfig()
        c.servoExtras = servoExtras()
        c.flightStabilizationExtras = flightStabilizationExtras()
        c.rollWaypoints = []
        return c
    }

    func testFullReportWithNoDisagreementChangesNothing() {
        var p = RocketProfile.makeDefault(name: "x")
        XCTAssertEqual(BoardRig.read(&p, from: fullyReportingConfig()), [])
    }

    /// The group that motivated the firmware work: a fin layout from another
    /// airframe used to be invisible AND unverifiable.
    func testFinLayoutIsAdoptedFromTheRocket() {
        var p = RocketProfile.makeDefault(name: "x")
        p.finServoAtSlot = [4, 3, 2, 1]
        p.finRollReverse = [true, false, false, false]
        var cfg = fullyReportingConfig()
        let changed = BoardRig.read(&p, from: cfg)
        XCTAssertEqual(changed, [.finLayout])
        XCTAssertEqual(p.finServoAtSlot, [1, 2, 3, 4])
        XCTAssertEqual(p.finRollReverse, [false, false, false, false])
        XCTAssertEqual(p.finRingMode, 0)
        cfg.servoExtras?.finAzimuths = [45, 135, 225, 315]
        _ = BoardRig.read(&p, from: cfg)
        XCTAssertEqual(p.finRingMode, 1, "the 45°-rotated ring reads as ×")
    }

    func testServoTrimAndFinTravelAreAdopted() {
        var p = RocketProfile.makeDefault(name: "x")
        p.servoBias3 = 55
        p.finTravelDeg = 90
        let changed = BoardRig.read(&p, from: fullyReportingConfig())
        XCTAssertEqual(changed, [.servo])
        XCTAssertEqual(p.servoBias3, 0)
        XCTAssertEqual(p.finTravelDeg, 120, "travel is the reported span")
    }

    func testFlightStabilizationParametersAreAdopted() {
        var p = RocketProfile.makeDefault(name: "x")
        p.pnNavGain = 9
        p.pnFlightStabilizationLaw = 1
        let changed = BoardRig.read(&p, from: fullyReportingConfig())
        XCTAssertEqual(changed, [.flightStabilization])
        XCTAssertEqual(p.pnNavGain, 5.0)
        XCTAssertEqual(p.pnFlightStabilizationLaw, 0)
    }

    /// config_tilt: adopted under the flight stabilization group, named once even when the
    /// rest of the group differs too.
    func testTiltLimitsAreAdoptedWhenReported() {
        var p = RocketProfile.makeDefault(name: "x")
        var cfg = fullyReportingConfig()
        cfg.flightStabilizationTilt = RocketFlightStabilizationTilt(boostDeg: 25, coastDeg: 32.5)
        XCTAssertEqual(BoardRig.read(&p, from: cfg),
                       [.flightStabilization])
        XCTAssertEqual(p.pnTiltLimitBoostDeg, 25)
        XCTAssertEqual(p.pnTiltLimitCoastDeg, 32.5)
        XCTAssertEqual(BoardRig.read(&p, from: cfg), [], "idempotent")

        p.pnNavGain = 9
        p.pnTiltLimitCoastDeg = 20
        XCTAssertEqual(BoardRig.read(&p, from: cfg),
                       [.flightStabilization])
        XCTAssertEqual(p.pnNavGain, 5.0)
        XCTAssertEqual(p.pnTiltLimitCoastDeg, 32.5)
    }

    /// Firmware without the setting sends no config_tilt: the rocket keeps its own.
    func testUnreportedTiltLimitsAreLeftAlone() {
        var p = RocketProfile.makeDefault(name: "x")
        p.pnTiltLimitBoostDeg = 10
        p.pnTiltLimitCoastDeg = 45
        let cfg = fullyReportingConfig()
        XCTAssertNil(cfg.flightStabilizationTilt)
        XCTAssertEqual(BoardRig.read(&p, from: cfg), [])
        p.pnNavGain = 9
        XCTAssertEqual(BoardRig.read(&p, from: cfg), [.flightStabilization], "for another of its values")
        XCTAssertEqual(p.pnNavGain, 5.0)
        XCTAssertEqual(p.pnTiltLimitBoostDeg, 10)
        XCTAssertEqual(p.pnTiltLimitCoastDeg, 45)
        XCTAssertEqual(cfg.unreportedGroups(on: nil), [], "not a group of its own")
    }

    /// Firmware with the tilt limits but not the rate and tilt terms: they are
    /// kept, and only a rocket that uses one is not all there.
    func testFirmwareWithoutTheRateAndTiltTermsLeavesThemAlone() {
        var cfg = fullyReportingConfig()
        cfg.flightStabilizationTilt = RocketFlightStabilizationTilt(boostDeg: 15, coastDeg: 20)
        var p = RocketProfile.makeDefault(name: "x")
        XCTAssertTrue(cfg.hasAll(of: .flightStabilization, in: p), "off is what it flies")
        for term in [\RocketProfile.pnGainFallSpeed, \.pnRateDamp, \.pnBoostTilt, \.pnFinPulseDeg] {
            var uses = p
            uses[keyPath: term] = 45
            XCTAssertFalse(cfg.hasAll(of: .flightStabilization, in: uses))
        }
        p.pnRateDamp = 45
        XCTAssertEqual(BoardRig.read(&p, from: cfg), [])
        XCTAssertEqual(p.pnRateDamp, 45)

        cfg.flightStabilizationTilt?.rateTilt = RocketFlightStabilizationRateTilt(gainFallSpeed: 0, rateDamp: 0,
                                                                                 boostTilt: 0, finPulseDeg: 0)
        XCTAssertTrue(cfg.hasAll(of: .flightStabilization, in: p))
        XCTAssertEqual(BoardRig.read(&p, from: cfg), [.flightStabilization])
        XCTAssertEqual(p.pnRateDamp, 0)
    }

    func testTiltLimitsCompareToOneDecimal() {
        var p = RocketProfile.makeDefault(name: "x")
        p.pnTiltLimitBoostDeg = 15.01
        var cfg = fullyReportingConfig()
        cfg.flightStabilizationTilt = RocketFlightStabilizationTilt(boostDeg: 15.0, coastDeg: 20.0)
        XCTAssertEqual(BoardRig.read(&p, from: cfg), [],
                       "the readback carries one decimal")
    }

    /// "No waypoints" and "we can't see the waypoints" must not be the same
    /// thing: one clears the rocket's roll profile, the other must not.
    func testEmptyWaypointListIsAnAnswerButNilIsNot() {
        var reported = RocketProfile.makeDefault(name: "x")
        reported.rollWaypoints = [RollWaypoint(timeSeconds: 1, angleDeg: 90)]
        var cfg = fullyReportingConfig()
        cfg.rollWaypoints = []
        XCTAssertEqual(BoardRig.read(&reported, from: cfg),
                       [.rollProfile])
        XCTAssertTrue(reported.rollWaypoints.isEmpty, "the rocket flies rate-only")

        var unreported = RocketProfile.makeDefault(name: "x")
        unreported.rollWaypoints = [RollWaypoint(timeSeconds: 1, angleDeg: 90)]
        cfg.rollWaypoints = nil
        XCTAssertEqual(BoardRig.read(&unreported, from: cfg), [])
        XCTAssertEqual(unreported.rollWaypoints.count, 1,
                       "a rocket that can't report waypoints must not erase them")
    }

    func testWaypointsAreAdoptedFromTheRocket() {
        var p = RocketProfile.makeDefault(name: "x")
        var cfg = fullyReportingConfig()
        cfg.rollWaypoints = [ReportedRollWaypoint(timeSeconds: 2.0, angleDeg: 45.0),
                             ReportedRollWaypoint(timeSeconds: 5.0, angleDeg: 180.0)]
        XCTAssertEqual(BoardRig.read(&p, from: cfg),
                       [.rollProfile])
        XCTAssertEqual(p.rollWaypoints.map(\.timeSeconds), [2.0, 5.0])
        XCTAssertEqual(p.rollWaypoints.map(\.angleDeg), [45.0, 180.0])
    }

    /// Pre-report firmware: the rocket keeps its own and the app says it
    /// cannot check. Not on a board that has no servos: nothing is missing.
    func testAGroupTheRocketCannotReportIsNamedAndLeftAlone() {
        var p = RocketProfile.makeDefault(name: "x")
        p.servoBias2 = 40
        p.pnNavGain = 9
        let cfg = matchingConfig()   // no extras at all
        XCTAssertEqual(BoardRig.read(&p, from: cfg), [])
        XCTAssertEqual(p.servoBias2, 40)
        XCTAssertEqual(p.pnNavGain, 9)
        XCTAssertEqual(cfg.unreportedGroups(on: nil),
                       ["Servo trim 2-4", "Fin travel", "Fin layout",
                        "Flight stabilization parameters", "Roll profile"])
        XCTAssertEqual(cfg.unreportedGroups(on: .beetle), [])
        XCTAssertEqual(fullyReportingConfig().unreportedGroups(on: nil), [],
                       "a reporting rocket leaves nothing unverifiable")
    }

    func testAzimuthsThatDoNotDescribeFourSlotsAreRefused() {
        // Two servos claiming the same slot can't be inverted into a mapping;
        // guessing one would put the wrong servo on the wrong fin.
        XCTAssertNil(ActiveRocketSyncer.slotsFromAzimuths([0, 0, 180, 270]))
        XCTAssertNil(ActiveRocketSyncer.slotsFromAzimuths([0, 90, 180]))
        // Servo 1 sits at 270° (slot 3), servo 2 at 0° (slot 0), and so on —
        // so slot 0 holds servo 2, slot 1 servo 3, slot 2 servo 4, slot 3 servo 1.
        XCTAssertEqual(ActiveRocketSyncer.slotsFromAzimuths([270, 0, 90, 180]),
                       [2, 3, 4, 1])
    }

    // MARK: - Mag cal

    /// Connects a board that is in a rocket and owed nothing.
    private func connectedRig(saving: (RocketProfileStore) -> Void = { _ in }) -> BoardRig {
        let rig = BoardRig(unitID: "BOARD1")
        saving(rig.store)
        rig.rocket()
        rig.connectAndReport()
        return rig
    }

    /// How often the syncer asked the board for a cal it has: the device asks
    /// once itself, when its role is known (#1629).
    private func requests(_ command: UInt8, _ rig: BoardRig) -> Int { rig.payloads(of: command).count - 1 }

    private func noMagCal() -> MagCalStatus {
        MagCalStatus(subType: .idle, coverageBins: 0, sampleCount: 0, instantaneousFieldUT: 0,
                     offsetX: 0, offsetY: 0, offsetZ: 0, fieldR_uT: 0, residualUT: 0, rejectCode: .ok,
                     coverageMask: 0, liveX_uT: 0, liveY_uT: 0, liveZ_uT: 0, partialMask: 0)
    }

    func testNoSavedCalAsksTheBoard() {
        let rig = connectedRig()
        XCTAssertEqual(requests(61, rig), 1)
        XCTAssertEqual(rig.payloads(of: 55), [])
    }

    func testTheSavedCalGoesToABoardThatHasNone() {
        let rig = connectedRig { $0.saveMagCal(self.cal(on: "BOARD1"), for: "BOARD1") }
        XCTAssertEqual(requests(61, rig), 1)
        XCTAssertEqual(rig.payloads(of: 55), [])
        rig.device.magCalStatus = noMagCal()
        settleMainQueue()
        XCTAssertEqual(rig.payloads(of: 55), [Data([1, 0, 2, 0, 3, 0, 0, 0, 0x40, 0x42, 0, 0, 0, 0x40])],
                       "offsets 1, 2, 3, then 48 and 2 as floats")
    }

    /// A cal from another board makes heading drift. It cannot be kept for this
    /// one, so there is nothing to send and nothing to warn of (there was,
    /// while the cal was kept with a rocket's settings).
    func testAnotherBoardsCalIsNotKeptForThisOne() {
        let rig = connectedRig {
            $0.saveMagCal(self.cal(on: "BOARD2"), for: "BOARD1")
            $0.saveMagCal(self.cal(on: "BOARD2"), for: "BOARD2")
        }
        rig.device.magCalStatus = noMagCal()
        settleMainQueue()
        XCTAssertNil(rig.store.calibrations(of: "BOARD1").mag)
        XCTAssertEqual(rig.payloads(of: 55), [])
        XCTAssertEqual(requests(61, rig), 1)
    }

    // MARK: - Sensor cal

    private func sensorCal(on unitID: String) -> SensorCalData {
        SensorCalData(gyroX: 1, gyroY: 2, gyroZ: 3, hgX: 0.5, hgY: 1, hgZ: 2,
                      calibratedOnUnitID: unitID, calibratedAt: Date())
    }

    func testNoSavedSensorCalAsksTheBoard() {
        let rig = connectedRig()
        XCTAssertEqual(requests(63, rig), 1)
        XCTAssertEqual(rig.payloads(of: 62), [])
    }

    private let noSensorCal = SensorCalStatus(valid: false, gyroX: 0, gyroY: 0, gyroZ: 0, hgX: 0, hgY: 0, hgZ: 0)

    func testTheSavedSensorCalGoesToABoardThatHasNone() {
        let rig = connectedRig { $0.saveSensorCal(self.sensorCal(on: "BOARD1"), for: "BOARD1") }
        XCTAssertEqual(requests(63, rig), 1)
        XCTAssertEqual(rig.payloads(of: 62), [])
        rig.device.sensorCalStatus = noSensorCal
        settleMainQueue()
        XCTAssertEqual(rig.payloads(of: 62), [Data([1, 0, 2, 0, 3, 0, 0, 0, 0, 0x3F, 0, 0, 0x80, 0x3F, 0, 0, 0, 0x40])],
                       "gyro 1, 2, 3, then the high-g bias 0.5, 1, 2 as floats")
    }

    func testAnotherBoardsSensorCalIsNotKeptForThisOne() {
        let rig = connectedRig {
            $0.saveSensorCal(self.sensorCal(on: "BOARD2"), for: "BOARD1")
            $0.saveSensorCal(self.sensorCal(on: "BOARD2"), for: "BOARD2")
        }
        rig.device.sensorCalStatus = noSensorCal
        settleMainQueue()
        XCTAssertNil(rig.store.calibrations(of: "BOARD1").sensor)
        XCTAssertEqual(rig.payloads(of: 62), [])
        XCTAssertEqual(requests(63, rig), 1)
    }

    func testSensorCalDataFromStatusTagsBoard() {
        let status = SensorCalStatus(valid: true, gyroX: -3, gyroY: 4, gyroZ: -5,
                                     hgX: 0.11, hgY: -0.22, hgZ: 9.7)
        let data = SensorCalData(status: status, unitID: "B9")
        XCTAssertEqual(data.gyroX, -3)
        XCTAssertEqual(data.gyroZ, -5)
        XCTAssertEqual(data.hgZ, 9.7, accuracy: 1e-4)
        XCTAssertEqual(data.calibratedOnUnitID, "B9")
    }

    // MARK: - MagCalData snapshot from a status frame

    func testMagCalDataFromStatusTagsBoard() {
        let status = MagCalStatus(
            subType: .applied, coverageBins: 26, sampleCount: 1000,
            instantaneousFieldUT: 48, offsetX: -4, offsetY: 5, offsetZ: -6,
            fieldR_uT: 49.5, residualUT: 1.2, rejectCode: .ok, coverageMask: 0,
            liveX_uT: 0, liveY_uT: 0, liveZ_uT: 0, partialMask: 0)
        let data = MagCalData(status: status, unitID: "BOARD9")
        XCTAssertEqual(data.offsetX, -4)
        XCTAssertEqual(data.offsetY, 5)
        XCTAssertEqual(data.offsetZ, -6)
        XCTAssertEqual(data.fieldR_uT, 49.5, accuracy: 1e-4)
        XCTAssertEqual(data.residualUT, 1.2, accuracy: 1e-4)
        XCTAssertEqual(data.calibratedOnUnitID, "BOARD9")
    }

    // MARK: - #1090 readback rounding

    func testSameRoundsLikeTheFirmwaresPrintf() {
        // The firmware serialises with snprintf("%.*f", …): ties to even on
        // the exact binary value. The old Float-multiply form made -20.05
        // compute to exactly -200.5, round away from zero to -201, and report
        // a difference the rocket never had — "Updated from this rocket" on
        // every single connect.
        XCTAssertTrue(ActiveRocketSyncer.same(-20.05, -20.0, decimals: 1))
        XCTAssertTrue(ActiveRocketSyncer.same(-20.25, -20.2, decimals: 1))
        XCTAssertFalse(ActiveRocketSyncer.same(-20.25, -20.3, decimals: 1))
        XCTAssertTrue(ActiveRocketSyncer.same(0.125, 0.1, decimals: 1))
        XCTAssertTrue(ActiveRocketSyncer.same(2.675, 2.67, decimals: 2))
        XCTAssertFalse(ActiveRocketSyncer.same(0.12, 0.13, decimals: 2))
        XCTAssertTrue(ActiveRocketSyncer.same(0.1234, 0.1234, decimals: 4))
    }
}
