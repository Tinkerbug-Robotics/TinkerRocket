import Combine
import XCTest
@testable import TinkerRocketApp

/// What the phone says, and when it keeps quiet: the cases both apps share
/// (tests_cpp/fixtures/app_behavior/voice_alerts.json). Android twin:
/// VoiceAlertCasesTest.kt.
@MainActor
final class VoiceAlertCasesTests: XCTestCase {

    private typealias Object = SharedCases.Object
    private let start = Date(timeIntervalSince1970: 1_800_000_000)

    private func cases() throws -> Object { try SharedCases.file("voice_alerts.json") }
    private func list(_ name: String, atLeast count: Int) throws -> [Object] {
        let list = try XCTUnwrap(try cases()[name] as? [Object])
        XCTAssertGreaterThanOrEqual(list.count, count, "the file lost its cases")
        return list
    }
    private func number(_ value: Any?) throws -> Double { try XCTUnwrap(value as? NSNumber).doubleValue }

    // MARK: - Words

    func testTheWords() throws {
        let words = try XCTUnwrap(try cases()["words"] as? Object)
        for (key, text) in ["liftoff": VoiceWords.liftoff, "rocketLinkLost": VoiceWords.rocketLinkLost,
                            "rocketLinkBack": VoiceWords.rocketLinkBack, "landed": VoiceWords.landed,
                            "predictedLanding": VoiceWords.predictedLanding,
                            "launchNotDetected": VoiceWords.launchNotDetected,
                            "launchNotDetectedTitle": VoiceWords.launchNotDetectedTitle] {
            XCTAssertEqual(text, words[key] as? String, key)
        }
        let notice = try XCTUnwrap(words["launchNotDetectedText"] as? [String])
        XCTAssertEqual(VoiceWords.launchNotDetectedText(notice[0]), notice[1])
        let calling = try XCTUnwrap(words["nowCalling"] as? [String])
        XCTAssertEqual(VoiceWords.nowCalling(calling[0]), calling[1])
        for one in try XCTUnwrap(words["named"] as? [[Any]]) {
            XCTAssertEqual(VoiceWords.named(one[0] as? String, try XCTUnwrap(one[1] as? String)), one[2] as? String)
        }
    }

    func testAVerdictAsItIsSpoken() throws {
        let verdicts = try XCTUnwrap(try cases()["verdicts"] as? [[String]])
        XCTAssertGreaterThanOrEqual(verdicts.count, 10, "the file lost its cases")
        for one in verdicts { XCTAssertEqual(VoiceWords.verdict(one[0]), one[1]) }
    }

    func testHowFarAndWhichWay() throws {
        for one in try list("fromPad", atLeast: 15) {
            XCTAssertEqual(VoiceWords.fromPad(distanceM: try number(one["distanceM"]),
                                              bearingDeg: try number(one["bearingDeg"]),
                                              system: SharedCases.units(one["units"])),
                           one["text"] as? String)
        }
    }

    // MARK: - A flight

    /// Speaks one sentence at a time, each for as long as the case says.
    private final class Voice: AnnouncerSpeech {
        var clock = 0.0, sentence = 0.0
        private var quietFrom = -1.0
        var said: [(t: Double, text: String, cut: Bool)] = []
        var isBusy: Bool { clock < quietFrom }
        var sessionActive = true
        var lastError: String?
        var onStatusChange: (() -> Void)?
        func speak(_ text: String, interrupt: Bool) {
            said.append((clock, text, interrupt))
            quietFrom = (interrupt ? clock : max(clock, quietFrom)) + sentence
        }
        func stop() { quietFrom = clock }
        func activate() {}
        func deactivate() {}
    }

    private func frame(_ o: Object) throws -> TelemetryData {
        var t = TelemetryData()
        t.state = try XCTUnwrap(o["st"] as? String)
        t.state_received = true
        t.pressure_alt = (o["alt"] as? NSNumber)?.floatValue
        t.altitude_rate = (o["rate"] as? NSNumber)?.floatValue
        t.max_alt_m = (o["maxAlt"] as? NSNumber)?.floatValue
        t.max_speed_mps = (o["maxSpeed"] as? NSNumber)?.floatValue
        t.latitude = (o["lat"] as? NSNumber)?.doubleValue
        t.longitude = (o["lon"] as? NSNumber)?.doubleValue
        t.gnss_alt = (o["galt"] as? NSNumber)?.floatValue
        t.num_sats = (o["nsat"] as? NSNumber)?.intValue ?? 0
        let bits = ["launch": 0x01, "apogee": 0x04 | TelemetryData.pastApogeeBit,
                    "pastApogee": TelemetryData.pastApogeeBit, "landed": 0x08, "sim": 0x100]
        t.flight_status_bits = try (o["flags"] as? [String] ?? []).reduce(0) { $0 | (try XCTUnwrap(bits[$1])) }
        t.data_status = o["stale"] as? Bool == true ? .stale : .live
        return t
    }

    private func line(_ t: Double, _ text: String, cut: Bool) -> String { "\(t) \(cut ? "over" : "after"): \(text)" }

    func testWhatAFlightSays() throws {
        for flight in try list("flights", atLeast: 19) {
            let name = try XCTUnwrap(flight["name"] as? String)
            let voice = Voice()
            var rocket: VoiceRocket?
            let announcer = FlightAnnouncer(speech: voice, now: { self.start + voice.clock },
                                            unitSystem: { SharedCases.units(flight["units"]) }, persistEnabled: false,
                                            schedule: { _, _ in .init {} }, isInFront: { true })
            announcer.voiceRocket = { rocket }
            announcer.isEnabled = true   // says "Voice ready"
            voice.said = []
            voice.stop()
            voice.sentence = (flight["speaks"] as? NSNumber)?.doubleValue ?? 0

            for step in try XCTUnwrap(flight["steps"] as? [Object]) {
                voice.clock = try number(step["t"])
                if let which = step["rocket"] {
                    rocket = try (which as? Object).map {
                        VoiceRocket(name: try XCTUnwrap($0["name"] as? String), several: try XCTUnwrap($0["several"] as? Bool))
                    }
                } else if let before = step["follow"] {
                    announcer.followStream(baseline: try (before as? Object).map(frame))
                } else if step["reset"] != nil {
                    announcer.reset()
                } else if let text = step["say"] as? String {
                    announcer.say(text)
                } else if let text = step["sayNow"] as? String {
                    announcer.sayNow(text)
                } else {
                    announcer.processTelemetry(try frame(step))
                }
            }
            let expected = try XCTUnwrap(flight["says"] as? [Object]).map {
                line(try number($0["t"]), try XCTUnwrap($0["text"] as? String), cut: try XCTUnwrap($0["cut"] as? Bool))
            }
            XCTAssertEqual(voice.said.map { line($0.t, $0.text, cut: $0.cut) }, expected, name)
        }
    }

    /// With voice off nothing at all is spoken, whatever the case.
    func testWithVoiceOffNothingIsSaid() throws {
        for flight in try list("flights", atLeast: 19) {
            let voice = Voice()
            let announcer = FlightAnnouncer(speech: voice, now: { self.start + voice.clock }, persistEnabled: false,
                                            schedule: { _, _ in .init {} }, isInFront: { true })
            announcer.voiceRocket = { VoiceRocket(name: "Atlas", several: true) }
            for step in try XCTUnwrap(flight["steps"] as? [Object]) {
                voice.clock = try number(step["t"])
                if let before = step["follow"] {
                    announcer.followStream(baseline: try (before as? Object).map(frame))
                } else if let text = (step["say"] ?? step["sayNow"]) as? String {
                    announcer.say(text)
                    announcer.sayNow(text)
                } else if step["st"] != nil {
                    announcer.processTelemetry(try frame(step))
                }
            }
            XCTAssertTrue(voice.said.isEmpty, flight["name"] as? String ?? "")
        }
    }

    // MARK: - A rocket outside a flight

    func testWhatIsSaidOfARocketOutsideAFlight() throws {
        for one in try list("rockets", atLeast: 24) {
            let name = try XCTUnwrap(one["name"] as? String)
            var rules = RocketCallouts()
            var said: [String] = []
            for step in try XCTUnwrap(one["steps"] as? [Object]) {
                for second in Int(try number(step["t"]))...Int(try number(step["until"])) {
                    let facts = try XCTUnwrap(step["rockets"] as? [Object]).map { try rocket($0, second: Double(second)) }
                    said += rules.note(facts, now: start + Double(second)).map { "\(second): \($0.spoken)" }
                }
            }
            let expected = try XCTUnwrap(one["says"] as? [Object]).map {
                "\(Int(try number($0["t"]))): \(try XCTUnwrap($0["text"] as? String))"
            }
            XCTAssertEqual(said, expected, name)
        }
    }

    private func rocket(_ o: Object, second: Double) throws -> RocketCallouts.Facts {
        let levels: [String: StatusLevel] = ["ok": .ok, "caution": .caution, "stop": .stop, "neutral": .neutral]
        return RocketCallouts.Facts(
            id: try XCTUnwrap(o["id"] as? String), name: try XCTUnwrap(o["name"] as? String),
            phase: try XCTUnwrap(RocketCallouts.Facts.Phase(rawValue: try XCTUnwrap(o["phase"] as? String))),
            level: try XCTUnwrap(levels[try XCTUnwrap(o["level"] as? String)]),
            headline: try XCTUnwrap(o["headline"] as? String),
            radioSilentSec: o["radio"] as? String == "live" ? 0 : (o["radio"] as? NSNumber).map { second - $0.doubleValue },
            lostAfterSec: (o["lostAfter"] as? NSNumber)?.doubleValue ?? 60,
            isVoice: o["voice"] as? Bool ?? false, baseDown: o["baseDown"] as? Bool ?? false)
    }

    // MARK: - A launch nobody detected

    func testALaunchTheFlightComputerDidNotDetect() throws {
        for one in try list("missedLaunch", atLeast: 14) {
            var watch = MissedLaunch()
            var seen: [Double] = []
            for f in try XCTUnwrap(one["frames"] as? [Object]) {
                let t = try number(f["t"])
                if watch.note(try frame(f), now: start + t) { seen.append(t) }
            }
            let expected = [one["seenAt"], one["seenAgainAt"]].compactMap { ($0 as? NSNumber)?.doubleValue }
            XCTAssertEqual(seen, expected, one["name"] as? String ?? "")
        }
    }

    // MARK: - Taps

    func testWhichTapsVibrate() throws {
        let taps = try XCTUnwrap(try cases()["taps"] as? Object).filter { $0.key != "_comment" }
        XCTAssertEqual(Set(Haptics.Tap.allCases.map(\.rawValue)), Set(taps.keys))
        for tap in Haptics.Tap.allCases { XCTAssertEqual(tap.kind.rawValue, taps[tap.rawValue] as? String, tap.rawValue) }
    }
}
