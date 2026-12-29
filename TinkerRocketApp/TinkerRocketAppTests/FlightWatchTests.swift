import XCTest
@testable import TinkerRocketApp

/// What the Flight card says of a flight: the cases both apps share
/// (tests_cpp/fixtures/app_behavior/flight_watch.json), the voice, which must
/// see the same parachutes, and the fleet that feeds it. Android twin:
/// FlightWatchTest.kt.
@MainActor
final class FlightWatchTests: XCTestCase {

    private typealias Object = SharedCases.Object
    private let start = Date(timeIntervalSince1970: 1_800_000_000)

    private struct Flight {
        let name: String
        let recovery: RecoveryProfile?
        let padGapMs: Int
        let packets: [(at: Double, telemetry: TelemetryData)]
        let checks: [Object]
    }

    private func flights() throws -> [Flight] {
        let file = try SharedCases.file("flight_watch.json")
        let p = try XCTUnwrap(file["profile"] as? Object)
        let recovery = RecoveryProfile(drogueMps: try XCTUnwrap(p["drogueMps"] as? Double),
                                       mainMps: try XCTUnwrap(p["mainMps"] as? Double),
                                       mainDeployAglM: try XCTUnwrap(p["mainDeployAglM"] as? Double),
                                       pyroMainAglM: try XCTUnwrap(p["pyroMainAglM"] as? Double),
                                       hasDrogue: try XCTUnwrap(p["hasDrogue"] as? Bool))
        return try XCTUnwrap(file["flights"] as? [Object]).map { flight in
            var packets: [(at: Double, telemetry: TelemetryData)] = []
            var from = 0.0
            for part in try XCTUnwrap(flight["parts"] as? [Object]) {
                let length = try XCTUnwrap(part["for"] as? Double)
                if part["quiet"] == nil {
                    let every = try XCTUnwrap(part["every"] as? Double)
                    for n in 0..<Int((length / every).rounded(.up)) {
                        packets.append((from + Double(n) * every, try packet(part, after: Double(n) * every)))
                    }
                }
                from += length
            }
            return Flight(name: try XCTUnwrap(flight["name"] as? String),
                          recovery: flight["profile"] as? Bool == true ? recovery : nil,
                          padGapMs: (flight["padGapS"] as? Int ?? 0) * 1000,
                          packets: packets, checks: try XCTUnwrap(flight["checks"] as? [Object]))
        }
    }

    private func packet(_ part: Object, after s: Double) throws -> TelemetryData {
        var t = TelemetryData()
        t.state = try XCTUnwrap(part["st"] as? String)
        let rate = try XCTUnwrap(part["rate"] as? Double)
        t.altitude_rate = Float(rate)
        t.pressure_alt = Float(try XCTUnwrap(part["alt"] as? Double) + rate * s)
        t.flight_status_bits = (t.state == "PRELAUNCH" ? 0 : 1)
            | (part["apogee"] != nil ? 0x04 | TelemetryData.pastApogeeBit : 0) | (part["landed"] != nil ? 0x08 : 0)
        t.data_status = .live
        return t
    }

    func testWhatTheCardSays() throws {
        let flights = try flights()
        XCTAssertEqual(flights.count, 10, "the file lost its cases")
        for flight in flights {
            for check in flight.checks {
                let at = try XCTUnwrap(check["at"] as? Double)
                var watch = FlightWatch()
                for p in flight.packets where p.at <= at {
                    watch.note(p.telemetry, now: start + p.at, padGapMs: { flight.padGapMs }, recovery: { flight.recovery })
                }
                let name = "\(flight.name), at \(at) s"
                XCTAssertEqual(watch.seen.clock(now: start + at), check["clock"] as? String, name)
                XCTAssertEqual(watch.seen.canopyLines(system: .imperial), check["canopies"] as? [String], name)
                XCTAssertEqual(watch.seen.touchdown(now: start + at), check["touchdown"] as? String, name)
            }
        }
    }

    /// The same parachute on the same packet, or the card and the voice would
    /// contradict each other.
    func testTheVoiceSeesTheSameParachutes() throws {
        var seen = 0
        for flight in try flights() {
            let speech = FlightAnnouncerDeploymentTests.SpySpeech()
            var now = start
            let voice = FlightAnnouncer(speech: speech, now: { now }, unitSystem: { .metric }, persistEnabled: false,
                                        recovery: { flight.recovery })
            voice.isEnabled = true
            var watch = FlightWatch()
            for p in flight.packets {
                now = start + p.at
                speech.spoken.removeAll()
                let before = watch.seen.canopies.count
                watch.note(p.telemetry, now: now, recovery: { flight.recovery })
                voice.processTelemetry(p.telemetry)
                let kind = watch.seen.canopies.count > before ? watch.seen.canopies.last?.kind : nil
                let words: String? = switch kind {
                case .drogue: "Drogue out."
                case .main:   "Main out."
                case .chute:  "Chute out."
                case nil:     nil
                }
                XCTAssertEqual(speech.texts.first { $0.hasSuffix(" out.") }, words, "\(flight.name), at \(p.at) s")
                if words != nil { seen += 1 }
            }
        }
        XCTAssertGreaterThan(seen, 5, "nothing was compared")
    }

    func testOldPacketsDoNotCount() {
        var watch = FlightWatch()
        var t = TelemetryData()
        t.state = "INFLIGHT"
        t.flight_status_bits = 0x08
        for status in [TelemetryData.DataStatus.stale, .syncing] {
            t.data_status = status
            watch.note(t, now: start)
        }
        XCTAssertEqual(watch.seen, FlightSeen())
    }

    // MARK: - The fleet

    /// Every rocket has its own, by the settings of the rocket its board is in,
    /// with no voice anywhere; the first packets of a link come before the base
    /// station has said its network.
    func testTheFleetWatchesEveryRocketByItsOwnSettings() throws {
        let suite = "FlightWatchTests-\(UUID().uuidString)"
        let defaults = try XCTUnwrap(UserDefaults(suiteName: suite))
        defer { defaults.removePersistentDomain(forName: suite) }
        let fleet = BLEFleet(knownDevices: KnownDeviceStore(defaults: defaults))
        defer { fleet.disconnectAll() }
        func connect(_ name: String) -> BLEDevice {
            let link = UUID()
            let device = FirmwareUpdateLiveDeviceTests.LinkedDevice(link, name: name)
            fleet.linkDidConnect(device, link: link, name: name)
            return device
        }
        // Board 2 was on this phone before, board 1 never.
        connect("TR-R-Test").receive(report: "config_identity", ["uid": "BOARD2", "un": "Board 2", "nid": 5, "rid": 2])
        let station = connect("TR-B-Test")
        var now = start
        station.nowProvider = { now }
        var asked: Set<String> = []
        fleet.settingsOf = { unitID in
            asked.insert(unitID)
            // One canopy, a main: far above the other's main altitude too.
            var settings = RocketProfile(name: "Comet")
            settings.hasDrogue = false
            settings.mainRateFps = 16
            return settings
        }
        func hear(_ rid: Int, _ st: String, fs: Int, alt: Double, rate: Double) {
            station.receive(#"{"rid":\#(rid),"run":"Board \#(rid)","st":"\#(st)","fs":\#(fs),"palt":\#(alt),"arate":\#(rate)}"#)
        }
        /// Past the apogee: fast, then on a parachute, far above 200 m.
        func fall(_ rid: Int) {
            for n in 0..<20 {
                now += 0.5
                hear(rid, "INFLIGHT", fs: 0x05, alt: 900 - Double(n) * 20, rate: -40)
            }
            for n in 0..<8 {
                now += 0.5
                hear(rid, "INFLIGHT", fs: 0x05, alt: 500 - Double(n) * 2.5, rate: -5)
            }
        }
        hear(1, "PRELAUNCH", fs: 0, alt: 0, rate: 0)
        now += 0.5
        hear(1, "INFLIGHT", fs: 1, alt: 20, rate: 80)
        station.receive(report: "config_identity", ["uid": "BASE1", "un": "Field Base", "dt": "B", "nid": 5])
        now += 0.5
        hear(1, "INFLIGHT", fs: 1, alt: 60, rate: 80)
        hear(2, "PRELAUNCH", fs: 0, alt: 0, rate: 0)
        let one = RocketKey(networkID: 5, rocketID: 1), two = RocketKey(networkID: 5, rocketID: 2)
        XCTAssertEqual(fleet.flightSeen(of: one)?.clock(now: now), "T+0 s", "the launch of before the network was known")
        XCTAssertEqual(fleet.flightSeen(of: two), FlightSeen(), "on the pad")
        XCTAssertNil(fleet.flightSeen(of: nil))
        XCTAssertNil(fleet.flightSeen(of: RocketKey(networkID: 6, rocketID: 1)), "another network's")

        fall(1)
        XCTAssertEqual(fleet.flightSeen(of: one)?.canopies.map(\.kind), [.chute], "no record of its board: not which one")
        XCTAssertTrue(asked.isEmpty, "never another rocket's settings: \(asked)")
        XCTAssertEqual(fleet.flightSeen(of: two), FlightSeen())
        fall(2)
        XCTAssertEqual(fleet.flightSeen(of: two)?.canopies.map(\.kind), [.main])
        XCTAssertEqual(asked, ["BOARD2"])
    }
}
