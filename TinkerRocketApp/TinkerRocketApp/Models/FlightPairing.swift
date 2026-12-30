//
//  FlightPairing.swift
//  TinkerRocketApp
//
//  Which base station log is of which rocket flight (#2210).
//
//  A rocket's flight log and the part of a base station's log that heard the
//  same flight are one flight: one entry in Saved Flights, with the base
//  station's log on the flight's page.  Nothing here reads a file: it works
//  on what the two summary files say (FlightRadio, RadioFlights), so it can
//  be worked out again whenever the list is shown, and a flight already on
//  the phone is put together like a new one.
//
//  The flight ID the rocket sends is a hint and never proof: it starts again
//  when the rocket's storage is cleared, and two rockets can be given the
//  same IDs.  What proves a flight is the frames: the rocket's log holds
//  every frame it sent and the base station's every frame it heard, byte for
//  byte.  The ID, the times and the numbers decide only where the frames
//  cannot, and each can say no.
//
//  Android's FlightPairing.kt has the same rules, and
//  tests_cpp/fixtures/app_behavior/flight_pairing.json has the cases both
//  apps are held to.
//

import Foundation

nonisolated enum FlightPairing {

    // MARK: What each log says

    /// What a rocket's own log says of its flight, from its summary file.
    struct Rocket: Equatable {
        /// The saved flight's name.
        var name: String
        var networkID: Int?
        var rocketID: Int?
        /// The flight IDs in the frames it sent, and the one its rocket listed
        /// it with.  Empty: none.
        var flightIDs: [Int] = []
        /// The marks of the frames it sent in the air.  nil: the summary has
        /// none (an app from before); empty: the log has none.
        var frames: Set<UInt32>?
        var maxAltitudeM: Double?
        var landing: FlightLanding?
        /// When its log ended: the time in its file's name, where a phone had
        /// set the rocket's clock.
        var endedAt: Date?
        /// Base station logs put on this flight by hand, and taken off.
        var added: [String] = []
        var removed: [String] = []
    }

    /// One flight a base station heard, from its log's summary file.
    struct Heard: Equatable {
        /// The base station log's name.
        var log: String
        /// Which of the flights in that log.
        var index: Int
        var networkID: Int?
        var rocketID: Int
        var flightIDs: [Int] = []
        var frames: Set<UInt32>?
        var maxAltitudeM: Double?
        var landing: FlightLanding?
        /// The landing was heard, so the log has the whole flight from where
        /// it begins.
        var landed = false
        /// When the flight was first and last heard in the air (the landing,
        /// where it was heard), where a phone had set the base station's clock.
        var from: Date?
        var to: Date?
    }

    // MARK: The verdict on one flight and one heard flight

    enum Basis: String, Equatable {
        case frames, id, times, hand
    }

    enum Why: String, Equatable {
        case rocket, frames, id, times, altitude, landing
    }

    enum Verdict: Equatable {
        case same(Basis)
        case different(Why)
        /// Nothing says either way: not put together.
        case unsure
    }

    /// This many frames in both logs prove one flight.
    static let framesForSame = 3
    /// With this many in each and none in both, they are two flights.
    static let framesForDifferent = 20
    /// A phone set each clock, so they agree to seconds; this is for two
    /// phones and a rocket that names its file a moment early.
    static let clockSlackS: TimeInterval = 120
    /// A rocket ends its log when it lands.  Lost by the radio on the way
    /// down, it may land this long after it was last heard.
    static let endsWithinS: TimeInterval = 900
    /// A log left recording ends later than that; one that ended this long
    /// after is another day's.
    static let endsNeverAfterS: TimeInterval = 12 * 3600
    /// The log's own highest altitude and the rocket's count by radio differ:
    /// the pressure pulse of an ejection charge reads as height in one of them.
    static let altitudeSlackM = 30.0
    static let altitudeSlackShare = 0.35
    static let landingSlackM = 1000.0

    static func verdict(_ r: Rocket, _ h: Heard) -> Verdict {
        guard sameRocket(r, h) else { return .different(.rocket) }

        if let mine = r.frames, let theirs = h.frames {
            let both = mine.intersection(theirs).count
            if both >= framesForSame { return .same(.frames) }
            if both == 0, mine.count >= framesForDifferent, theirs.count >= framesForDifferent,
               mine.count < RadioFrames.kept, theirs.count < RadioFrames.kept {
                return .different(.frames)
            }
        }

        let times = timesAgree(r, h)
        if times == false { return .different(.times) }
        if altitudesDiffer(r, h) { return .different(.altitude) }
        if landingsDiffer(r, h) { return .different(.landing) }

        if !r.flightIDs.isEmpty, !h.flightIDs.isEmpty {
            return Set(r.flightIDs).isDisjoint(with: h.flightIDs) ? .different(.id) : .same(.id)
        }
        return times == true ? .same(.times) : .unsure
    }

    /// Both logs name the same rocket and the same flight ID.  Only then does
    /// a flight's page say why a log was not added: with another ID, or from
    /// another rocket, it was never this flight's.
    static func sameNumbers(_ r: Rocket, _ h: Heard) -> Bool {
        sameRocket(r, h) && !Set(r.flightIDs).isDisjoint(with: h.flightIDs)
    }

    private static func sameRocket(_ r: Rocket, _ h: Heard) -> Bool {
        if let id = r.rocketID, id != h.rocketID { return false }
        // 0 is no network set (LandingLog.sameRocket reads it so too).
        if let a = r.networkID, let b = h.networkID, a != 0, b != 0, a != b { return false }
        return true
    }

    /// true: the rocket's log ended when this flight did.  false: it cannot
    /// have.  nil: a clock was not set, or the log ended some hours later.
    private static func timesAgree(_ r: Rocket, _ h: Heard) -> Bool? {
        guard let ended = r.endedAt, let from = h.from, let to = h.to else { return nil }
        if ended < from - clockSlackS || ended > to + endsNeverAfterS { return false }
        return ended <= to + endsWithinS ? true : nil
    }

    private static func altitudesDiffer(_ r: Rocket, _ h: Heard) -> Bool {
        guard let log = r.maxAltitudeM, let radio = h.maxAltitudeM else { return false }
        let slack = max(altitudeSlackM, altitudeSlackShare * max(log, radio))
        // What the radio brought is the rocket's own highest so far: lost on
        // the way up, it is lower than the log's and no difference.
        return h.landed ? abs(log - radio) > slack : radio - log > slack
    }

    private static func landingsDiffer(_ r: Rocket, _ h: Heard) -> Bool {
        guard let a = r.landing, let b = h.landing, a.landed, b.landed else { return false }
        return distanceM(a, b) > landingSlackM
    }

    private static func distanceM(_ a: FlightLanding, _ b: FlightLanding) -> Double {
        let rad = Double.pi / 180
        let dLat = (b.lat - a.lat) * rad, dLon = (b.lon - a.lon) * rad
        let s = sin(dLat / 2) * sin(dLat / 2)
            + cos(a.lat * rad) * cos(b.lat * rad) * sin(dLon / 2) * sin(dLon / 2)
        return 2 * 6_371_000 * asin(min(1, s.squareRoot()))
    }

    // MARK: A whole phone

    /// A base station log on a flight.
    struct Link: Equatable {
        let log: String
        /// The flight in that log.  nil: added by hand, and no flight in it
        /// is this rocket's.
        let index: Int?
        let basis: Basis
    }

    /// A log with this flight's rocket and flight ID that was not added.
    struct Refusal: Equatable {
        let log: String
        let why: Why
    }

    struct Pairs: Equatable {
        /// By the rocket flight's name.  A flight with none has no entry.
        var links: [String: [Link]] = [:]
        var refusals: [String: [Refusal]] = [:]

        /// The rocket flights a base station log is on.
        func flights(of log: String) -> [String] {
            links.filter { $0.value.contains { $0.log == log } }.map(\.key).sorted()
        }

        /// The base station logs on a flight, each once.
        func logs(of flight: String) -> [String] {
            var seen: Set<String> = []
            return (links[flight] ?? []).map(\.log).filter { seen.insert($0).inserted }
        }
    }

    /// Every flight on the phone against every flight its base station logs
    /// heard.  `logs` is every base station log on the phone, by name: one
    /// added by hand may have no flight the app could read.
    static func pair(rockets: [Rocket], heard: [Heard], logs: [String]) -> Pairs {
        struct Spot: Hashable { let log: String; let index: Int }
        var links: [String: [Link]] = [:]
        var proven: [Spot: Set<String>] = [:]
        var byTime: [(rocket: String, spot: Spot)] = []
        var refused: [(rocket: String, spot: Spot, why: Why)] = []

        for r in rockets {
            for h in heard where !r.removed.contains(h.log) || r.added.contains(h.log) {
                let spot = Spot(log: h.log, index: h.index)
                switch verdict(r, h) {
                case .same(.times):
                    byTime.append((r.name, spot))
                case .same(let basis):
                    links[r.name, default: []].append(Link(log: h.log, index: h.index, basis: basis))
                    proven[spot, default: []].insert(r.name)
                case .different(let why):
                    if why != .rocket, why != .id, sameNumbers(r, h) { refused.append((r.name, spot, why)) }
                case .unsure:
                    break
                }
            }
        }

        // By its time alone, only where that leaves no choice: no other flight
        // fits what was heard, this flight fits nothing else in that log, and
        // what was heard is not already a flight's by its frames or its ID.
        for (rocket, spot) in byTime {
            let rivals = byTime.contains { $0.spot == spot && $0.rocket != rocket }
            let others = byTime.contains { $0.rocket == rocket && $0.spot.log == spot.log && $0.spot != spot }
            let taken = proven[spot] != nil || (links[rocket] ?? []).contains { $0.log == spot.log }
            if !rivals, !others, !taken {
                links[rocket, default: []].append(Link(log: spot.log, index: spot.index, basis: .times))
            }
        }

        // By hand: the log whole, and the part of it that is this rocket's
        // where the app can tell.
        for r in rockets {
            for log in r.added where logs.contains(log) {
                let inLog = heard.filter { $0.log == log }
                let index = inLog.first { $0.rocketID == r.rocketID }?.index ?? (inLog.count == 1 ? inLog[0].index : nil)
                if !(links[r.name] ?? []).contains(where: { $0.log == log }) {
                    links[r.name, default: []].append(Link(log: log, index: index, basis: .hand))
                }
            }
        }

        var out = Pairs()
        for (name, list) in links where !list.isEmpty {
            out.links[name] = list.sorted { ($0.log, $0.index ?? -1) < ($1.log, $1.index ?? -1) }
        }
        // Why a log was not added, unless it is on the flight after all, or
        // what it heard has been found to be another flight.
        for (rocket, spot, why) in refused {
            let onFlight = (out.links[rocket] ?? []).contains { $0.log == spot.log }
            let anothers = !(proven[spot] ?? []).subtracting([rocket]).isEmpty
            let said = (out.refusals[rocket] ?? []).contains { $0.log == spot.log }
            if !onFlight, !anothers, !said {
                out.refusals[rocket, default: []].append(Refusal(log: spot.log, why: why))
            }
        }
        return out
    }

    // MARK: Words

    static let sectionTitle = "Base Station Log"
    static let addTitle = "Add a Base Station Log"
    static let addAnywayTitle = "Add Anyway"
    static let removeTitle = "Remove from This Flight"
    static let removeNote = "A log removed from this flight stays on this phone, as an entry of its own."

    /// How the app came to put a log on a flight.
    static func text(_ basis: Basis) -> String {
        switch basis {
        case .frames: return "The same radio frames are in both logs."
        case .id: return "The same flight ID, and the logs agree."
        case .times: return "Recorded at the same time, with no flight ID to go by."
        case .hand: return "Added by you."
        }
    }

    /// Why a log with this flight's ID is not on it.  nil: nothing to say.
    static func text(_ why: Why) -> String? {
        let because: String
        switch why {
        case .frames: because = "none of its radio frames are in this flight's log"
        case .times: because = "it was recorded at another time"
        case .altitude: because = "its highest altitude does not fit this flight"
        case .landing: because = "the rocket came down somewhere else in it"
        case .rocket, .id: return nil
        }
        return "Not added: it has this flight's ID, but \(because)."
    }

    /// What deleting a flight says of the base station logs on it: those on
    /// no other flight go with it. nil: none goes.
    static func deleteNote(logsGoing: Int, flights: Int = 1) -> String? {
        guard logsGoing > 0 else { return nil }
        let logs = logsGoing == 1 ? "base station log is" : "\(logsGoing) base station logs are"
        return flights == 1 ? "Its \(logs) deleted with it." : "Their \(logs) deleted with them."
    }

    /// A flight's line in Saved Flights for the logs on it.
    static func listLine(logs: Int) -> String? {
        switch logs {
        case ...0: return nil
        case 1: return "With the base station's log"
        default: return "With \(logs) base station logs"
        }
    }
}
