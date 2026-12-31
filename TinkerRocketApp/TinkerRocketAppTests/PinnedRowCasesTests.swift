import XCTest
@testable import TinkerRocketApp

/// The pinned rows and the verdict, against the cases both apps share
/// (tests_cpp/fixtures/app_behavior/pinned_rows.json, whose `_comment` is the
/// format). Android twin: PinnedRowCasesTest.kt.
@MainActor
final class PinnedRowCasesTests: XCTestCase {

    private typealias Object = [String: Any]

    private static let file: URL = {
        var url = URL(fileURLWithPath: #filePath)
        for _ in 0..<3 { url.deleteLastPathComponent() }   // this file, TinkerRocketAppTests, TinkerRocketApp
        return url.appendingPathComponent("tests_cpp/fixtures/app_behavior/pinned_rows.json")
    }()

    private func fixture() throws -> Object {
        try XCTUnwrap(JSONSerialization.jsonObject(with: Data(contentsOf: Self.file)) as? Object)
    }

    func testTheSharedCases() throws {
        let file = try fixture()
        let cases = try XCTUnwrap(file["cases"] as? [Object])
        XCTAssertGreaterThanOrEqual(cases.count, 116, "the file lost its cases")
        var frame = TelemetryData()
        let notReported = PadVerdict.notOverRadio(frame)
        frame.pyro_radio_report = 0
        XCTAssertEqual(["notReported": notReported, "reported": PadVerdict.notOverRadio(frame)],
                       file["notOverRadio"] as? [String: String])
        XCTAssertEqual(["noAnswer": TelemetryData.NoGnssReason.noAnswer.text, "noFix": TelemetryData.NoGnssReason.noFix.text,
                        "leftOut": TelemetryData.NoGnssReason.leftOut.text], file["noGnss"] as? [String: String])
        for one in cases {
            let name = try XCTUnwrap(one["name"] as? String)
            let t = try telemetry(one, base: file)
            let now = Date(timeIntervalSince1970: 2_000_000)
            let away = (one["away"] as? [NSNumber]).map {
                PinnedRow.Away(distanceM: $0[0].doubleValue, bearingDeg: $0[1].doubleValue)
            }
            let pyroSettings = try XCTUnwrap(PadVerdict.PyroSettings(rawValue: one["pyroSettings"] as? String ?? "onBoard"))
            let row = PinnedRow.of(
                t, relayed: one["relayed"] as? Bool ?? false, freshness: try freshness(one["fresh"], now: now),
                now: now, away: away,
                known: .init(
                    pyroSettings: pyroSettings,
                    sharesID: one["sharesID"] as? Bool ?? false,
                    firmware: one["updateUnfinished"] as? Bool ?? false ? .unfinished : nil,
                    family: try family(one)),
                powerOffSent: one["powerOffSent"] as? Bool ?? false)

            for (key, want) in try XCTUnwrap(one["row"] as? Object) {
                XCTAssertEqual(try value(key, of: row), want as? NSObject, "\(name): \(key)")
            }
            if let reasons = one["reasons"] as? [[String]] {
                XCTAssertEqual(row.verdict.reasons.map { [$0.level.rawValue, $0.short, $0.long] }, reasons, name)
            }
            if let dots = one["pyroDots"] as? [[String]] {
                let rows = PadVerdict.healthRows(t, pyroSettings: pyroSettings)
                XCTAssertEqual(rows.prefix(dots.count).map { [$0.name, String(describing: $0.state)] }, dots, name)
                // The other dots keep the board's own word.
                XCTAssertEqual(rows.map(\.name), t.sensorHealthRows.map(\.name), name)
                XCTAssertEqual(rows.dropFirst(dots.count).map(\.state),
                               t.sensorHealthRows.dropFirst(dots.count).map(\.state), name)
            }
        }
    }

    private func family(_ one: Object) throws -> BoardFamily? {
        try (one["family"] as? String).map { try XCTUnwrap(["beetle": .beetle, "mantis": .mantis][$0]) }
    }

    /// The checklist's "Ready to fly" step says what the row says, for every
    /// row of the file: ticked on "Ready to fly" alone, red where that is red.
    /// A frame the checklist judges no step by leaves it waiting.
    func testTheReadyToFlyStepGoesByTheVerdict() throws {
        let file = try fixture()
        var unjudged: [String] = [], said: [StatusLevel: Int] = [:]
        for one in try XCTUnwrap(file["cases"] as? [Object]) where one["fresh"] == nil && one["powerOffSent"] == nil {
            let name = try XCTUnwrap(one["name"] as? String)
            let known = PadVerdict.Known(
                pyroSettings: try XCTUnwrap(PadVerdict.PyroSettings(rawValue: one["pyroSettings"] as? String ?? "onBoard")),
                sharesID: one["sharesID"] as? Bool ?? false,
                firmware: one["updateUnfinished"] as? Bool ?? false ? .unfinished : nil,
                family: try family(one))
            let ctx = PreflightAutoContext(isConnected: true, hasTelemetry: true, isRelay: one["relayed"] as? Bool ?? false,
                                           telemetry: try telemetry(one, base: file), known: known)
            let verdict = PinnedRow.of(ctx.telemetry, relayed: ctx.isRelay, freshness: .live, now: Date(), known: known).verdict
            let step = PreflightChecklist.autoStatus(.readyToFly, in: ctx)
            if case .waiting(let why)? = step, why != verdict.headline {
                unjudged.append(name)
                XCTAssertFalse(PreflightChecklist.isStop(.readyToFly, in: ctx), name)
                continue
            }
            let want: PreflightAutoStatus
            switch verdict.level {
            case .ok:             want = .satisfied
            case .neutral:        want = .waiting(verdict.headline)
            case .caution, .stop: want = .pending(verdict.headline)
            }
            XCTAssertEqual(step, want, name)
            XCTAssertEqual(PreflightChecklist.isStop(.readyToFly, in: ctx), verdict.level == .stop, name)
            said[verdict.level, default: 0] += 1
        }
        XCTAssertEqual(unjudged, (file["readyToFly"] as? Object)?["waitsForTelemetry"] as? [String])
        for level in [StatusLevel.ok, .neutral, .caution, .stop] {
            XCTAssertGreaterThanOrEqual(said[level] ?? 0, 5, "the file has too few \(level) rows")
        }
    }

    /// What a tap on a dot that is not green opens.
    func testTheSharedDots() throws {
        let file = try fixture()
        let dots = try XCTUnwrap(file["dots"] as? [Object])
        XCTAssertGreaterThanOrEqual(dots.count, 33, "the file lost its dots")
        for one in dots {
            let name = try XCTUnwrap(one["name"] as? String)
            let t = try telemetry(one, base: file)
            let known = PadVerdict.Known(
                pyroSettings: try XCTUnwrap(PadVerdict.PyroSettings(rawValue: one["pyroSettings"] as? String ?? "onBoard")),
                magCalibrated: one["magCalibrated"] as? Bool, steers: one["steers"] as? Bool ?? false,
                family: try family(one))
            let dot = one["dot"] as? String
            let row = try XCTUnwrap(
                PadVerdict.healthRows(t, pyroSettings: known.pyroSettings).first { $0.name == dot }, name)
            let page = DotDetail.of(row, in: t, relayed: one["relayed"] as? Bool ?? false, known: known)
            let want = try XCTUnwrap(one["page"] as? [String])
            XCTAssertEqual([page.title, page.why, page.fix, DotDetail.flightTitle(row.state), page.flight], want, name)
            XCTAssertEqual(DotDetail.opens(row), row.state != .ok, name)
        }
        // No dot of any case opens an empty page.
        for one in try XCTUnwrap(file["cases"] as? [Object]) {
            let t = try telemetry(one, base: file)
            for row in PadVerdict.healthRows(t, pyroSettings: .onBoard) where DotDetail.opens(row) {
                let page = DotDetail.of(row, in: t, relayed: false, known: .init())
                XCTAssertFalse(page.why.isEmpty || page.flight.isEmpty, "\(one["name"] ?? ""): \(row.name)")
            }
        }
    }

    /// What the four pyro tiles say of the charge circuit.
    func testTheSharedTiles() throws {
        let file = try fixture()
        let tiles = try XCTUnwrap(file["tiles"] as? [Object])
        XCTAssertGreaterThanOrEqual(tiles.count, 15, "the file lost its tiles")
        for one in tiles {
            let name = try XCTUnwrap(one["name"] as? String)
            let t = try telemetry(one, base: file)
            let relayed = one["relayed"] as? Bool ?? false
            let enabled = one["enabled"] as? [Int] ?? []
            let want = try XCTUnwrap(one["tile"] as? [Any])
            XCTAssertEqual(want.count, 4, name)
            for (i, said) in want.enumerated() {
                let continuity = one["old"] as? Bool ?? false
                    ? .noData : t.pyroContinuity(channel: i + 1, viaRelay: relayed)
                let got = PyroReading.of(t, channel: i + 1, continuity: continuity, relayed: relayed,
                                         enabled: enabled.contains(i + 1))
                XCTAssertEqual(got.map { [$0.text, $0.tone.rawValue, $0.measured] as NSArray }, said as? NSArray,
                               "\(name): CH\(i + 1)")
            }
        }
    }

    /// The LoRa dot, which is of the links: its colour and what a tap on it opens.
    func testTheSharedLoraDot() throws {
        let cases = try XCTUnwrap(fixture()["lora"] as? [Object])
        XCTAssertGreaterThanOrEqual(cases.count, 9, "the file lost its LoRa dots")
        for one in cases {
            let name = try XCTUnwrap(one["name"] as? String)
            let dots: [String: LoraDot] = [
                "hears": .hears, "lastHeard": .lastHeard(secAgo: (one["sec"] as? NSNumber)?.doubleValue ?? .nan),
                "neverHeard": .neverHeard, "switchedOff": .switchedOff, "noRegion": .noRegion, "scanning": .scanning,
                "flightComputerOff": .flightComputerOff, "notIdentified": .notIdentified, "noBaseStation": .noBaseStation,
            ]
            let dot = try XCTUnwrap(dots[one["link"] as? String ?? ""], name)
            XCTAssertEqual(String(describing: dot.state), one["dot"] as? String, name)
            let page = dot.detail
            XCTAssertEqual([page.title, page.why, page.fix, DotDetail.flightTitle(dot.state), page.flight],
                           one["page"] as? [String], name)
        }
        // Right after GNSS, and the other dots keep their word.
        let rows = try telemetry([:], base: fixture()).sensorHealthRows
        let all = LoraDot.neverHeard.among(rows)
        XCTAssertEqual(all.map(\.name), ["Pyro 1", "Pyro 2", "Battery", "Storage", "GNSS", "LoRa", "Mag", "Nav", "IMU", "Baro"])
        XCTAssertEqual(all.filter { $0.name != "LoRa" }.map(\.state), rows.map(\.state))
    }

    func testTheSharedTaps() throws {
        let taps = try XCTUnwrap(fixture()["taps"] as? [Object])
        XCTAssertGreaterThanOrEqual(taps.count, 9, "the file lost its taps")
        for one in taps {
            let followed = (one["followed"] as? String).map { DisplayPhase(rawValue: $0)! }
            let tap = RowTap.of(followed: followed, sf: one["sf"] as? Int, bwKHz: (one["bw"] as? NSNumber)?.doubleValue,
                                cr: one["cr"] as? Int)
            XCTAssertEqual(tap == .confirm ? "confirm" : "select", one["tap"] as? String, "\(one["name"] ?? "")")
        }
        let questions = try XCTUnwrap(fixture()["confirm"] as? [[String: Any]])
        XCTAssertFalse(questions.isEmpty)
        for one in questions {
            XCTAssertEqual(RowTap.confirmText(flying: one["flying"] as! String, lost: one["lost"] as! Bool,
                                              target: one["target"] as! String), one["text"] as? String)
        }
    }

    /// The cards under the rows, in every part of the flight. Signal is always
    /// right above Pyro (owner, 2026-12-27).
    func testTheOrderOfTheCards() throws {
        let orders = try XCTUnwrap(fixture()["orders"] as? [String: [String]])
        XCTAssertEqual(Set(orders.keys), Set(DisplayPhase.allCases.map(\.rawValue)))
        for phase in DisplayPhase.allCases {
            let order = DashboardCard.order(in: phase)
            XCTAssertEqual(order.map(\.rawValue), orders[phase.rawValue], phase.rawValue)
            XCTAssertEqual(Set(order).count, order.count, "one of them twice: \(phase)")
            if let signal = order.firstIndex(of: .signal) { XCTAssertEqual(order[signal + 1], .pyro, "\(phase)") }
        }
        // Not heard any more: in the air Recovery comes on top, elsewhere nothing changes.
        let lost = try XCTUnwrap(fixture()["ordersLost"] as? [String: [String]])
        XCTAssertEqual(Set(lost.keys), Set(DisplayPhase.allCases.filter(\.inFlight).map(\.rawValue)))
        for phase in DisplayPhase.allCases {
            XCTAssertEqual(DashboardCard.order(in: phase, lost: true).map(\.rawValue),
                           lost[phase.rawValue] ?? orders[phase.rawValue], phase.rawValue)
        }
    }

    /// Nothing changes places between the launch and the landing, and the
    /// landing only puts Recovery on top (owner, 2026-12-30).
    func testNoCardMovesInTheAir() {
        let boost = DashboardCard.order(in: .boost)
        for phase in DisplayPhase.allCases where phase.inFlight { XCTAssertEqual(DashboardCard.order(in: phase), boost) }
        XCTAssertEqual(DashboardCard.order(in: .landed), [.recovery] + boost)
    }

    /// Whatever the health word says, a row that says ready is ready by the
    /// rollup the rest of the app reads. The verdict is milder than that in one
    /// thing, a log that cannot record, and only it knows READY from PRELAUNCH
    /// (owner, 2026-12-28).
    func testTheVerdictAgainstTheRollup() throws {
        let states = ["na", "ok", "degraded", "bad"]
        let items = ["baro", "imu", "ekf", "gnss", "batt", "storage", "pyro1"]
        for state in ["READY", "PRELAUNCH"] {
            for n in 0..<Int(pow(4.0, Double(items.count))) {
                var health: Object = ["mag": "ok", "absent": "na", "measured": ["na", "na", "na", "na"]]
                var rest = n
                for item in items {
                    if item == "pyro1" { health["pyro"] = [states[rest % 4], "ok", "na", "na"] } else { health[item] = states[rest % 4] }
                    rest /= 4
                }
                var t = TelemetryData()
                t.state = state
                t.state_received = true
                t.voltage = 7.9
                t.sensor_health = try word(health)
                let level = PadVerdict.of(t, relayed: true).level
                switch t.flightReadiness {
                case .ready:    XCTAssertEqual(level, state == "READY" ? .caution : .ok, "\(state) \(health)")
                case .caution:  XCTAssertEqual(level, .caution, "\(state) \(health)")
                case .notReady:
                    let onlyTheLog = [t.baroHealth, t.imuHealth, t.battHealth, t.pyroHealth(channel: 1)].allSatisfy { $0 != .bad }
                    XCTAssertEqual(level, onlyTheLog ? .caution : .stop, "\(state) \(health)")
                default:        XCTFail("on the pad with a health word")
                }
            }
        }
    }

    /// What Power Off asks, when it cannot be used, and what is said when the
    /// board stayed on.
    func testTheQuestionOfPowerOff() throws {
        let file = try fixture()
        let cases = try XCTUnwrap(file["powerOff"] as? [Object])
        XCTAssertGreaterThanOrEqual(cases.count, 31, "the file lost its cases")
        for one in cases {
            let name = try XCTUnwrap(one["name"] as? String)
            let t = try telemetry(one, base: file)
            let now = Date(timeIntervalSince1970: 2_000_000)
            let age = try freshness(one["fresh"], now: now).staleAgeSec(now: now)
            let prompt = PowerOffPrompt(name: "Atlas", t, staleAgeSec: age, transferring: one["transfer"] as? Bool ?? false)
            XCTAssertEqual(prompt.title, "Power off Atlas?")
            XCTAssertEqual(prompt.lines, one["asks"] as? [String], name)
            XCTAssertEqual(PowerOffPrompt.greyed(t, staleAgeSec: age), one["greyed"] as? [String], name)
            XCTAssertEqual(PowerOffPrompt.refused(t, staleAgeSec: age), one["refused"] as? String, name)
        }
    }

    /// Whether the board did it, by what it says next.
    func testTheWatchOfPowerOff() throws {
        let cases = try XCTUnwrap(fixture()["powerOffWatch"] as? [Object])
        XCTAssertGreaterThanOrEqual(cases.count, 17, "the file lost its cases")
        func at(_ time: Any) throws -> Date {
            Date(timeIntervalSince1970: 2_000_000 + (try XCTUnwrap(time as? NSNumber)).doubleValue)
        }
        for one in cases {
            var watch = PowerOffWatch()
            for step in try XCTUnwrap(one["steps"] as? [[Any]]) {
                let now = try at(step[0]), what = try XCTUnwrap(step[1] as? String)
                switch what {
                case "ask":                watch.ask(at: now)
                case "answered", "failed": watch.answered(failed: what == "failed", at: now)
                case "on", "off", "camera", "file":
                    var t = TelemetryData()
                    t.flight_status_bits = ["on": 0x10, "off": 0, "camera": 0x30, "file": 0x10][what]!
                    watch.frame(t, transferring: what == "file", at: now)
                default:                   XCTFail("unknown step \(what)")
                }
            }
            let state = watch.state(at: try at(XCTUnwrap(one["until"])), transferring: one["transfer"] as? Bool ?? false)
            XCTAssertEqual(state.rawValue, one["state"] as? String, "\(one["name"] ?? "")")
        }
    }

    /// For how long the app looks by itself for a board whose link dropped, and
    /// the words for it.
    func testALostLink() throws {
        let file = try fixture()
        let cases = try XCTUnwrap(file["linkLoss"] as? [Object])
        XCTAssertGreaterThanOrEqual(cases.count, 9, "the file lost its cases")
        for one in cases {
            let sec = LinkLoss.looksFor(isBaseStation: try XCTUnwrap(one["base"] as? Bool),
                                        onDashboard: try XCTUnwrap(one["onDashboard"] as? Bool),
                                        poweringOff: one["poweringOff"] as? Bool ?? false,
                                        earlierDrops: (one["droppedSecAgo"] as? [NSNumber] ?? []).map(\.doubleValue))
            XCTAssertEqual(sec, (one["looksForSec"] as? NSNumber)?.doubleValue, "\(one["name"] ?? "")")
        }
        let words = try XCTUnwrap(file["linkWords"] as? Object)
        for pair in try XCTUnwrap(words["lost"] as? [[Any]]) {
            XCTAssertEqual(LinkLoss.lostText(try XCTUnwrap(pair[0] as? NSNumber).doubleValue), pair[1] as? String)
        }
        for (key, text) in ["looking": LinkLoss.looking, "reconnect": LinkLoss.reconnect, "stop": LinkLoss.stop,
                            "notSeenOff": LinkLoss.notSeenOff, "treatAsArmed": LinkLoss.treatAsArmed,
                            "safe": LinkLoss.safe] {
            XCTAssertEqual(text, words[key] as? String, key)
        }
    }

    // MARK: - Reading a case

    private func telemetry(_ one: Object, base: Object) throws -> TelemetryData {
        var frame = try XCTUnwrap(base["frame"] as? Object)
        for (key, value) in one["frame"] as? Object ?? [:] {
            frame[key] = value is NSNull ? nil : value
        }
        if one["health"] as? String != "none" {
            let health = try XCTUnwrap(base["health"] as? Object)
                .merging(one["health"] as? Object ?? [:]) { _, own in own }
            frame["h"] = try word(health)
        }
        return try JSONDecoder().decode(TelemetryData.self, from: JSONSerialization.data(withJSONObject: frame))
    }

    /// RocketComputerTypes.h, SH_*_SHIFT.
    private func word(_ health: Object) throws -> Int {
        let code = ["na": 0, "ok": 1, "degraded": 2, "bad": 3]
        var h = 0
        for (key, shift) in ["baro": 0, "imu": 2, "ekf": 4, "mag": 6, "gnss": 8, "batt": 10, "storage": 20, "absent": 22] {
            h |= try XCTUnwrap(code[try XCTUnwrap(health[key] as? String, key)]) << shift
        }
        for (key, shift) in ["pyro": 12, "measured": 24] {
            for (i, state) in try XCTUnwrap(health[key] as? [String]).enumerated() {
                h |= try XCTUnwrap(code[state]) << (shift + i * 2)
            }
        }
        return h
    }

    private func freshness(_ fresh: Any?, now: Date) throws -> RocketFreshness {
        if let word = fresh as? String { return word == "never" ? .lost(lastSeen: nil) : .live }
        guard let fresh = fresh as? [String: NSNumber] else { return .live }
        if let age = fresh["paced"] { return .paced(age: age.doubleValue, every: try XCTUnwrap(fresh["every"]).doubleValue) }
        if let age = fresh["stale"] { return .stale(age: age.doubleValue) }
        return .lost(lastSeen: now.addingTimeInterval(-(try XCTUnwrap(fresh["lost"]).doubleValue)))
    }

    private func value(_ key: String, of row: PinnedRow) throws -> NSObject {
        func slot(_ s: PinnedRow.Slot) -> NSObject { [s.text, s.level.rawValue] as NSArray }
        func number(_ d: Double?) -> NSObject { d.map { NSNumber(value: $0) } ?? NSNull() }
        switch key {
        case "phase":   return row.phase.word as NSString
        case "age":     return slot(row.age)
        case "pyro":    return slot(row.pyro)
        case "battery": return slot(row.battery)
        case "gnss":    return slot(row.gnss)
        case "log":     return slot(row.log)
        case "verdict": return row.verdict.headline as NSString
        case "level":   return row.verdict.level.rawValue as NSString
        case "more":    return NSNumber(value: row.verdict.more)
        case "detail":  return row.verdict.detail.map { $0 as NSString } ?? NSNull()
        case "line2":
            switch row.headline {
            case .verdict:  return "verdict" as NSString
            case .flight:   return "flight" as NSString
            case .recovery: return "recovery" as NSString
            }
        case "altitudeM", "rateMps":
            guard case .flight(let altitude, let rate) = row.headline else { return "not in flight" as NSString }
            return number(key == "altitudeM" ? altitude : rate)
        default:
            XCTFail("unknown key \(key)")
            return NSNull()
        }
    }
}
