import SwiftUI
import XCTest
@testable import TinkerRocketApp

/// What the app checks before it flashes one computer or a base station, and
/// before a frequency scan (#2157, GAP-U2 and GAP-U18), against the cases
/// both apps share (tests_cpp/fixtures/app_behavior/update_and_scan_checks.json;
/// the Android suite runs the same file, UpdateAndScanChecksTest.kt), and then
/// on a board's own frames and on the two screens.
@MainActor
final class UpdateAndScanChecksTests: XCTestCase {

    // MARK: - The shared cases

    private struct File: Decodable {
        let heardInFlight: [Heard]
        let computerStart: [Start]
        let texts: Texts
        let boardRefusal: [BoardRefusal]
        let scanStart: [Scan]
        let scanTexts: ScanTexts
        let scanRefused: [ScanRefused]
        let scanDuration: [ScanDuration]
    }
    private struct Heard: Decodable {
        struct Rocket: Decodable { let state: String; let ageS: Double }
        let name: String
        let rockets: [Rocket]
        let expect: Bool
    }
    private struct Start: Decodable {
        let name: String
        let connected, baseStation, pyroArmed, heardInFlight, asksCharges: Bool
        let state: String
        let soc, baseSoc: Float?
        let expect: String
    }
    private struct Texts: Decodable {
        struct Refusal: Decodable { let refusal: String; let soc: Float?; let text: String }
        struct Title: Decodable { let computer, title: String }
        struct Question: Decodable {
            let titles: [Title]
            let text, chargeUnknown, confirm, cancel: String
        }
        let refusal: [Refusal]
        let question: Question
    }
    private struct BoardRefusal: Decodable { let err: String; let baseStation: Bool; let expect: String? }
    private struct Scan: Decodable { let name: String; let connected, heardInFlight: Bool; let expect: String }
    private struct ScanTexts: Decodable {
        struct Refusal: Decodable { let refusal, text: String }
        let refusal: [Refusal]
        let noResult: String
    }
    private struct ScanRefused: Decodable { let reason: UInt8; let expect: String }
    private struct ScanDuration: Decodable { let name: String; let channels: Int; let dwellMs: Double; let expect: String? }

    private func file() throws -> File {
        var url = URL(fileURLWithPath: #filePath)
        for _ in 0..<3 { url.deleteLastPathComponent() }   // this file, TinkerRocketAppTests, TinkerRocketApp
        url.appendPathComponent("tests_cpp/fixtures/app_behavior/update_and_scan_checks.json")
        return try JSONDecoder().decode(File.self, from: Data(contentsOf: url))
    }

    func testWhenABaseStationHearsAFlight() throws {
        let cases = try file().heardInFlight
        XCTAssertGreaterThanOrEqual(cases.count, 10, "the file lost its cases")
        for c in cases {
            XCTAssertEqual(HeardFlight.inFlight(c.rockets.map { (state: $0.state, age: $0.ageS) }), c.expect, c.name)
        }
    }

    func testWhyAOneComputerFlashDoesNotStart() throws {
        let cases = try file().computerStart
        XCTAssertGreaterThanOrEqual(cases.count, 20, "the file lost its cases")
        for c in cases {
            let got = RocketUpdatePlan.computerStartRefusal(
                isConnected: c.connected, isBaseStation: c.baseStation, state: c.state,
                pyroArmed: c.pyroArmed, soc: c.soc, heardInFlight: c.heardInFlight, baseSoc: c.baseSoc)
            XCTAssertEqual(got?.rawValue ?? "ok", c.expect, c.name)
            XCTAssertEqual(RocketUpdatePlan.asksAboutCharges(isBaseStation: c.baseStation), c.asksCharges, c.name)
        }
    }

    func testTheWordsOfARefusalAndOfTheQuestion() throws {
        let texts = try file().texts
        XCTAssertGreaterThanOrEqual(texts.refusal.count, 5, "the file lost its cases")
        for t in texts.refusal {
            let refusal = try XCTUnwrap(RocketUpdateRefusal(rawValue: t.refusal), t.refusal)
            XCTAssertEqual(refusal.message(soc: t.soc), t.text)
        }
        XCTAssertEqual(texts.question.titles.count, 2)
        for t in texts.question.titles {
            XCTAssertEqual(RocketUpdateText.title(for: try XCTUnwrap(RocketComputer(rawValue: t.computer))), t.title)
        }
        XCTAssertEqual(RocketUpdateText.question, texts.question.text)
        XCTAssertEqual(RocketUpdateText.chargeUnknown, texts.question.chargeUnknown)
        XCTAssertEqual(RocketUpdateText.confirm, texts.question.confirm)
        XCTAssertEqual(RocketUpdateText.cancel, texts.question.cancel)
    }

    func testWhatABoardsOwnRefusalReads() throws {
        let cases = try file().boardRefusal
        XCTAssertGreaterThanOrEqual(cases.count, 6, "the file lost its cases")
        for c in cases {
            XCTAssertEqual(RocketUpdateText.boardRefusal(err: c.err, isBaseStation: c.baseStation), c.expect,
                           "\(c.err), base station \(c.baseStation)")
        }
        XCTAssertNil(RocketUpdateText.boardRefusal(err: nil, isBaseStation: false))
    }

    func testWhyAScanDoesNotStart_andItsWords() throws {
        let f = try file()
        XCTAssertGreaterThanOrEqual(f.scanStart.count, 4, "the file lost its cases")
        for c in f.scanStart {
            XCTAssertEqual(ScanStart.refusal(isConnected: c.connected, heardInFlight: c.heardInFlight)?.rawValue ?? "ok",
                           c.expect, c.name)
        }
        XCTAssertEqual(f.scanTexts.refusal.count, 2)
        for t in f.scanTexts.refusal {
            XCTAssertEqual(try XCTUnwrap(ScanStartRefusal(rawValue: t.refusal), t.refusal).message, t.text)
        }
        XCTAssertEqual(ScanStart.noResult, f.scanTexts.noResult)
        XCTAssertGreaterThanOrEqual(f.scanRefused.count, 3, "the file lost its cases")
        for c in f.scanRefused {
            XCTAssertEqual(ScanStart.refused(reason: c.reason), c.expect, "reason \(c.reason)")
        }
    }

    /// GAP-U20: it said 1.7 s for a scan of about nine.
    func testHowLongAScanTakes() throws {
        let f = try file()
        XCTAssertGreaterThanOrEqual(f.scanDuration.count, 5, "the file lost its cases")
        for c in f.scanDuration {
            XCTAssertEqual(ScanStart.duration(channels: c.channels, dwellMs: c.dwellMs), c.expect, c.name)
        }
    }

    // MARK: - A board's own frames

    /// The window is the base station's own: LOG_INFLIGHT_SAFETY_MS.
    func testTheWindowIsTheBaseStationsTwentyMinutes() {
        XCTAssertEqual(HeardFlight.window, 20 * 60)
    }

    /// Any rocket it hears, not only the one on screen, and a simulated flight
    /// like a real one: the base station refuses by the state alone.
    func testABaseStationHearsAFlight_ofAnyRocket_simulatedOrNot() {
        let station = station()
        XCTAssertFalse(station.hearsRocketInFlight())
        station.receive(#"{"rid":1,"run":"Booster","st":"PRELAUNCH"}"#)
        settleMainQueue()
        XCTAssertFalse(station.hearsRocketInFlight())

        station.receive(#"{"rid":2,"run":"Sustainer","st":"INFLIGHT","fs":256}"#)
        settleMainQueue()
        XCTAssertEqual(station.focusRocketID, 1, "the rocket on screen is the first one")
        XCTAssertTrue(station.remoteRockets.first { $0.rocketID == 2 }?.telemetry.sim_active ?? false)
        XCTAssertTrue(station.hearsRocketInFlight(), "a simulated flight of the other rocket")

        station.receive(#"{"rid":2,"run":"Sustainer","st":"LANDED","fs":256}"#)
        settleMainQueue()
        XCTAssertFalse(station.hearsRocketInFlight())

        station.receive(#"{"rid":1,"run":"Booster","st":"INFLIGHT"}"#)
        settleMainQueue()
        XCTAssertTrue(station.hearsRocketInFlight())
        // Out of range in flight: it counts for 20 minutes, then no more.
        XCTAssertTrue(station.hearsRocketInFlight(now: Date().addingTimeInterval(19 * 60)))
        XCTAssertFalse(station.hearsRocketInFlight(now: Date().addingTimeInterval(21 * 60)))
    }

    /// `[0xD6][60][2]`: before this the page waited 75 s and then said nothing.
    func testARefusedScanStopsTheWaitAndSaysWhy() {
        let station = station()
        station.commandTap = { _, _ in }
        station.startFrequencyScan(startMHz: 902, stopMHz: 928, stepKHz: 500, dwellMs: 30)
        XCTAssertTrue(station.isScanning)
        XCTAssertNil(station.scanProblem)

        station.handleFileOpsFrame(Data([0xD6, 60, 2]))
        XCTAssertFalse(station.isScanning)
        XCTAssertEqual(station.scanProblem, ScanStart.refused(reason: 2))
        XCTAssertNil(station.startRefusal, "not the banner of a test that did not start")

        // The next scan takes the sentence away.
        station.startFrequencyScan(startMHz: 902, stopMHz: 928, stepKHz: 500, dwellMs: 30)
        XCTAssertNil(station.scanProblem)
        XCTAssertTrue(station.isScanning)
        // A dropped link ends the wait: no result can come.
        station.onDisconnect()
        XCTAssertFalse(station.isScanning)
        XCTAssertNil(station.scanProblem)
    }

    // MARK: - The scan page

    func testStartScanIsOffWhileARocketIsInFlight_withTheReason() async throws {
        let station = station()
        station.commandTap = { _, _ in }
        station.receive(#"{"rid":1,"run":"Booster","st":"PRELAUNCH"}"#)
        let root = await host(NavigationStack { FrequencyScanView(device: station, isPage: true) })
        let costs = "The scan takes about 9 s. The base station hears no rocket until it ends."
        func says(_ text: String) -> Bool { root.labels.contains { $0.contains(text) } }
        XCTAssertTrue(says(ScanStart.introTitle) && says(costs), "\(root.labels)")
        XCTAssertFalse(root.labels.contains(ScanStartRefusal.heardInFlight.message), "\(root.labels)")
        XCTAssertFalse(try root.element("Start Scan").accessibilityTraits.contains(.notEnabled))

        station.receive(#"{"rid":2,"run":"Sustainer","st":"INFLIGHT"}"#)
        await settle()
        XCTAssertTrue(says(costs) && says(ScanStartRefusal.heardInFlight.message), "\(root.labels)")
        try await root.tap("Start Scan", disabled: true)
        XCTAssertFalse(station.isScanning)

        station.receive(#"{"rid":2,"run":"Sustainer","st":"LANDED"}"#)
        await settle()
        XCTAssertFalse(root.labels.contains(ScanStartRefusal.heardInFlight.message), "\(root.labels)")
        try await root.tap("Start Scan")
        XCTAssertTrue(station.isScanning)
        station.receive(#"{"bscn":6}"#)
        await settle()
        XCTAssertTrue(says(ScanStart.runningTitle)
                      && says("About 6 s left. The base station hears no rocket until it ends."), "\(root.labels)")
        XCTAssertFalse(root.buttons.contains("Start Scan"), "\(root.buttons)")

        // The base station refuses it after all: the page says so at once.
        station.handleFileOpsFrame(Data([0xD6, 60, 2]))
        await settle()
        XCTAssertTrue(root.labels.contains(ScanStart.refused(reason: 2)), "\(root.labels)")
        XCTAssertTrue(root.buttons.contains("Start Scan"), "no longer Scanning…: \(root.buttons)")
    }

    // MARK: - The answer (GAP-U21; the rule and the words: ScanAnswerTests)

    private func isOn(_ station: BLEDevice, _ mhz: Double, fixed: Bool, region: Int = 1) {
        for json in [#"{"type":"config","lf":\#(mhz),"lsf":8,"lbw":250,"lcr":5,"lpw":-4,"lhd":\#(fixed),"lts":true}"#,
                     #"{"type":"config_region","lrg":\#(region),"lro":\#(region)}"#] {
            station.parseTelemetryData(Data(json.utf8))
        }
    }

    /// 902 to 928 MHz in steps of 500 kHz, all of them quiet but those `at` these places.
    private func scanned(_ at: [Int: Int8]) -> Data {
        var frame = Data([0xAA])
        for value in [Float(902), Float(500)] { withUnsafeBytes(of: value) { frame.append(contentsOf: $0) } }
        frame.append(53)
        for i in 0..<53 { frame.append(UInt8(bitPattern: at[i] ?? -115)) }
        return frame
    }

    private func scanPage(_ station: BLEDevice, rocketOn: Bool = true) async -> UIViewController {
        if rocketOn { station.receive(#"{"rid":1,"run":"Booster","st":"PRELAUNCH"}"#) }
        return await host(NavigationStack { FrequencyScanView(device: station, isPage: true) })
    }

    func testHopping_theScanSaysThatThereIsNothingToDo() async throws {
        let station = station()
        station.commandTap = { _, _ in }
        isOn(station, 922.5, fixed: false)
        let root = await scanPage(station)
        func says(_ text: String) -> Bool { root.labels.contains { $0.contains(text) } }
        try await root.tap("Start Scan")
        station.handleFileOpsFrame(scanned([16: -80, 17: -85, 36: -90]))
        await settle()
        XCTAssertTrue(says("4 of 69 channels are noisy")
                      && says("The radio skips them by itself. You have nothing to change."), "\(root.labels)")
        XCTAssertTrue(root.labels.isSuperset(of: ["used", "noisy, skipped"]), "\(root.labels)")
        XCTAssertFalse(says("Change to") || says(ScanStart.introTitle), "nothing to pick: \(root.labels)")

        try await root.tap("Scan Again")
        XCTAssertTrue(says(ScanStart.runningTitle), "\(root.labels)")
        station.handleFileOpsFrame(scanned([:]))
        await settle()
        XCTAssertTrue(says("The band is clear"), "\(root.labels)")
    }

    func testOnAFixedChannel_theScanOffersTheQuietestOne() async throws {
        let station = station()
        var sent: [Data] = []
        station.commandTap = { cmd, payload in if cmd == 10 { sent.append(payload) } }
        isOn(station, 915, fixed: true)
        let root = await scanPage(station, rocketOn: false)
        func says(_ text: String) -> Bool { root.labels.contains { $0.contains(text) } }
        try await root.tap("Start Scan")
        station.handleFileOpsFrame(scanned([19: -118, 26: -75]))
        await settle()
        XCTAssertTrue(says("Move to 911.50 MHz")
                      && says("Your channel, 915.00 MHz, is noisy. 911.50 MHz is the quietest here."), "\(root.labels)")
        XCTAssertEqual(try root.element("Channel").accessibilityValue, "911.50 MHz, Quietest")

        // The rocket was off for the scan, and has to be on for the change.
        try await root.tap("Change to 911.50 MHz", disabled: true)
        station.receive(#"{"rid":1,"run":"Booster","st":"PRELAUNCH"}"#)
        await settle()
        XCTAssertTrue(says("Move to 911.50 MHz"), "the scan keeps its answer: \(root.labels)")

        // A question first, and one command for both boards.
        try await root.tap("Change to 911.50 MHz")
        let question = try await root.alert()
        XCTAssertEqual(question.title, "Change to 911.50 MHz?")
        XCTAssertEqual(question.message, ScanChannelPick.confirmMessage)
        XCTAssertTrue(sent.isEmpty)
        try await question.press("Change")
        XCTAssertEqual(sent.count, 1)
        XCTAssertTrue(says("Applying 911.50 MHz…"), "\(root.labels)")
        try await root.tap("Change to 911.50 MHz", disabled: true)

        // Moved: the same scan now says to stay.
        isOn(station, 911.5, fixed: true)
        await settle()
        XCTAssertTrue(says("Stay on 911.50 MHz"), "\(root.labels)")
        XCTAssertEqual(try root.element("Channel").accessibilityValue, "911.50 MHz, Quietest, Now")
        XCTAssertFalse(says("Change to"), "\(root.labels)")
    }

    /// The rocket goes on sending there during the scan: that is no reason to move.
    func testYourOwnRocketOnTheChannelIsNotNoise() async throws {
        let station = station()
        station.commandTap = { _, _ in }
        isOn(station, 915, fixed: true)
        let root = await scanPage(station)
        func says(_ text: String) -> Bool { root.labels.contains { $0.contains(text) } }
        try await root.tap("Start Scan")
        station.handleFileOpsFrame(scanned([19: -118, 26: -60]))
        await settle()
        XCTAssertTrue(says("911.50 MHz is the quietest") && says("Your rocket sends on 915.00 MHz, so the scan can"
                          + " judge that channel only with the rocket off."), "\(root.labels)")
        XCTAssertFalse(says("Move to"), "\(root.labels)")
        XCTAssertTrue(says("Change to 911.50 MHz"), "\(root.labels)")
    }

    /// The base station has no region: its radio is off, and there is nothing to pick.
    func testWithNoRegionTheScanSaysThatTheRadioIsOff() async throws {
        let station = station()
        station.commandTap = { _, _ in }
        isOn(station, 915, fixed: true, region: 0)
        let root = await scanPage(station, rocketOn: false)
        func says(_ text: String) -> Bool { root.labels.contains { $0.contains(text) } }
        try await root.tap("Start Scan")
        station.handleFileOpsFrame(scanned([19: -118]))
        await settle()
        XCTAssertTrue(says(RegionStatus.off), "\(root.labels)")
        XCTAssertFalse(says("Change to"), "\(root.labels)")
    }

    /// One that is quiet between two packets of another pair is still no good one.
    func testAnotherNetworkOnTheChannelIsAReasonToMove() async throws {
        let station = station()
        station.commandTap = { _, _ in }
        isOn(station, 915, fixed: true)
        let root = await scanPage(station)
        func says(_ text: String) -> Bool { root.labels.contains { $0.contains(text) } }
        for count in [3, 5, 7] { station.receive(#"{"nidd":\#(count),"nidh":7}"#) }
        await settle()
        try await root.tap("Start Scan")
        station.handleFileOpsFrame(scanned([19: -118]))
        await settle()
        XCTAssertTrue(says("Your channel, 915.00 MHz, has another network on it."), "\(root.labels)")
        // On the channel it moved to, nothing was heard yet.
        isOn(station, 911.5, fixed: true)
        await settle()
        XCTAssertTrue(says("Stay on 911.50 MHz"), "\(root.labels)")
    }

    /// Start, Stop, Step and Dwell are filled in from the region, and wait behind Advanced.
    func testTheRangeWaitsUnderAdvanced() async throws {
        let station = station()
        var sent: [Data] = []
        station.commandTap = { cmd, payload in if cmd == ScanStart.command { sent.append(payload) } }
        isOn(station, 922.5, fixed: true, region: 20)
        let root = await scanPage(station)
        XCTAssertFalse(root.labels.contains("Stop"), "\(root.labels)")
        try await root.tap("Advanced, 917.0 to 925.0 MHz")
        await settle(0.6)
        XCTAssertTrue(root.labels.isSuperset(of: ["Start", "Stop", "Step", "Dwell", "Channels, 33"]), "\(root.labels)")
        XCTAssertTrue(root.labels.contains(ScanChannelPick.bandNote(bwKHz: 250, region: 20)), "\(root.labels)")
        try await root.tap(ScanRange.useRegions, disabled: true)
        try await root.type("900", over: "925.0", leave: false)
        XCTAssertTrue(root.labels.contains("Stop must be above Start, and Step above 0."), "\(root.labels)")
        try await root.type("920", over: "900", leave: false)
        try await root.goBack()
        XCTAssertTrue(root.buttons.contains("Advanced, 917.0 to 920.0 MHz"), "\(root.buttons)")
        try await root.tap("Start Scan")
        let payload = [UInt8](try XCTUnwrap(sent.first))
        XCTAssertEqual(payload.count, 12)
        func number(_ i: Int) -> Float { payload[i..<(i + 4)].withUnsafeBytes { $0.loadUnaligned(as: Float.self) } }
        XCTAssertEqual(number(0), 917)
        XCTAssertEqual(number(4), 920, accuracy: 0.001)
        XCTAssertEqual(Array(payload[8...]), [250, 0, 30, 0])
    }

    // MARK: - The Flash button

    func testARocketsBoardIsAskedAboutChargesFirst() async throws {
        let board = rocket()
        board.receive(#"{"st":"READY","soc":80}"#)
        var started = 0
        let root = await host(flash(board) { started += 1 })
        XCTAssertFalse(root.labels.contains(RocketUpdateText.chargeUnknown), "\(root.labels)")

        try await root.tap("Flash TR-R-Test")
        var question = try await root.alert()
        XCTAssertEqual(question.title, "Update the out computer?")
        XCTAssertEqual(question.message, RocketUpdateText.question)
        try await question.press("Cancel")
        XCTAssertEqual(started, 0)

        try await root.tap("Flash TR-R-Test")
        question = try await root.alert()
        try await question.press("Update")
        XCTAssertEqual(started, 1)
    }

    func testTheQuestionNamesTheFlightComputer() async throws {
        let board = rocket()
        board.receive(#"{"st":"READY","soc":80}"#)
        var started = 0
        let root = await host(flash(board, targetIsFC: true) { started += 1 })
        try await root.tap("Flash Flight Computer")
        let question = try await root.alert()
        XCTAssertEqual(question.title, "Update the flight computer?")
        try await question.press("Update")
        XCTAssertEqual(started, 1)
    }

    func testARocketsBoardIsRefusedInFlight_whileFiring_andOnALowBattery() async throws {
        let board = rocket()
        var started = 0
        let root = await host(flash(board) { started += 1 })
        let cases: [(frame: String, reason: String)] = [
            (#"{"st":"INFLIGHT","soc":80}"#, "The rocket reports that it is in flight."),
            (#"{"st":"INFLIGHT","soc":80,"fs":256}"#, "The rocket reports that it is in flight."),   // simulated
            (#"{"st":"PRELAUNCH","soc":80,"ps":1}"#, "A channel is firing now."),
            (#"{"st":"READY","soc":22}"#, "The battery is at 22 %. Charge it above 30 % first."),
        ]
        for c in cases {
            board.receive(c.frame)
            await settle()
            XCTAssertTrue(root.labels.contains(c.reason), "\(c.frame): \(root.labels)")
            try await root.tap("Flash TR-R-Test", disabled: true)
            let asked = await root.hasAlert()
            XCTAssertFalse(asked, c.frame)
        }
        XCTAssertEqual(started, 0)

        // A charge that is not reported does not stop it, and the app says so.
        board.receive(#"{"st":"READY"}"#)
        await settle()
        XCTAssertTrue(root.labels.contains(RocketUpdateText.chargeUnknown), "\(root.labels)")
        XCTAssertFalse(try root.element("Flash TR-R-Test").accessibilityTraits.contains(.notEnabled))
    }

    /// The rocket leaves the pad while the question stands: a yes starts nothing.
    func testAYesAfterTheRocketLeftThePadStartsNothing() async throws {
        let board = rocket()
        board.receive(#"{"st":"PRELAUNCH","soc":80}"#)
        var started = 0
        let root = await host(flash(board) { started += 1 })
        try await root.tap("Flash TR-R-Test")
        let question = try await root.alert()
        board.receive(#"{"st":"INFLIGHT","soc":80}"#)
        await settle()
        try await question.press("Update")
        XCTAssertEqual(started, 0)
    }

    /// A base station has no pyro channels: no question. It goes by the
    /// rockets it hears and by its own battery.
    func testABaseStationIsNotAsked_andIsRefusedForAFlightItHears() async throws {
        let station = station()
        station.receive(#"{"rid":1,"run":"Booster","st":"PRELAUNCH","soc":12,"ps":1,"bsoc":80}"#)
        var started = 0
        let root = await host(flash(station) { started += 1 })
        try await root.tap("Flash TR-B-Test")
        let asked = await root.hasAlert()
        XCTAssertFalse(asked)
        XCTAssertEqual(started, 1, "the rocket's battery and firing pulse are not the base station's")

        station.receive(#"{"rid":2,"run":"Sustainer","st":"INFLIGHT","bsoc":80}"#)
        await settle()
        XCTAssertTrue(root.labels.contains("A rocket the base station hears is in flight."), "\(root.labels)")
        try await root.tap("Flash TR-B-Test", disabled: true)

        // Its own battery comes with the frames of the rocket on screen.
        station.receive(#"{"rid":2,"run":"Sustainer","st":"LANDED"}"#)
        station.receive(#"{"rid":1,"run":"Booster","st":"PRELAUNCH","soc":80,"bsoc":22}"#)
        await settle()
        XCTAssertTrue(root.labels.contains("The battery is at 22 %. Charge it above 30 % first."), "\(root.labels)")
        try await root.tap("Flash TR-B-Test", disabled: true)
        XCTAssertEqual(started, 1)
    }

    /// No file, a finished run and a refused image keep it off as before; a
    /// finished run says no reason, and a dropped link after a failed run has
    /// its own line on the page (OTAReconnectHint).
    func testWhatKeptItOffBeforeStillDoes() async throws {
        let board = rocket()
        board.receive(#"{"st":"READY","soc":80}"#)
        var root = await host(flash(board, hasFile: false) {})
        try await root.tap("Flash TR-R-Test", disabled: true)
        root = await host(flash(board, imageRefused: true) {})
        try await root.tap("Flash TR-R-Test", disabled: true)

        board.receive(#"{"st":"INFLIGHT","soc":80}"#)
        root = await host(flash(board, completed: true) {})
        try await root.tap("Flash TR-R-Test", disabled: true)
        XCTAssertFalse(root.labels.contains("The rocket reports that it is in flight."), "\(root.labels)")

        board.isConnected = false
        root = await host(flash(board, failed: true) {})
        try await root.tap("Try again", disabled: true)
        XCTAssertFalse(root.labels.contains("Connect to the board first."), "\(root.labels)")
        root = await host(flash(board) {})
        XCTAssertTrue(root.labels.contains("Connect to the board first."), "\(root.labels)")
    }

    // MARK: - Helpers

    private var window: UIWindow?
    private var automationWas: Int32?

    override func setUpWithError() throws {
        automationWas = try XCTUnwrap(AccessibilityAutomation.get(), "no accessibility automation setting")
        AccessibilityAutomation.set(1)
    }

    override func tearDown() async throws {
        window?.isHidden = true
        window = nil
        if let was = automationWas { AccessibilityAutomation.set(was) }
        automationWas = nil
    }

    private func station() -> BLEDevice {
        let device = BLEDevice(peripheral: nil, name: "TR-B-Test")
        device.isConnected = true
        return device
    }

    private func rocket() -> BLEDevice {
        let device = BLEDevice(peripheral: nil, name: "TR-R-Test")
        device.isConnected = true
        return device
    }

    private func flash(_ device: BLEDevice, targetIsFC: Bool = false, hasFile: Bool = true,
                       imageRefused: Bool = false, completed: Bool = false, failed: Bool = false,
                       start: @escaping () -> Void) -> some View {
        ComputerFlashButton(device: device, targetIsFC: targetIsFC, hasFile: hasFile,
                            imageRefused: imageRefused, completed: completed, failed: failed, start: start)
            .padding()
    }

    private func host(_ view: some View) async -> UIViewController {
        let scene = UIApplication.shared.connectedScenes.compactMap { $0 as? UIWindowScene }.first
        let w = scene.map { UIWindow(windowScene: $0) } ?? UIWindow()
        // High enough for a Form to build every row.
        w.frame = CGRect(x: 0, y: 0, width: 390, height: 1800)
        let controller = UIHostingController(rootView: view)
        w.rootViewController = controller
        w.makeKeyAndVisible()
        window?.isHidden = true
        window = w
        await settle()
        return controller
    }
}
