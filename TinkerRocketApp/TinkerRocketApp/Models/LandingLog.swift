//
//  LandingLog.swift
//  TinkerRocketApp
//
//  Saved landings: the last three flights' landing information, on disk, so
//  a flyer whose app was closed or killed before they reached the rocket can
//  still walk to it.  The rocket's pin and the live landing prediction live
//  in memory only (`BLEFleet.lastValidRocketFixes`, `LandingPredictor`), so
//  an app that died on the walk out used to lose both.
//
//  What counts as a landing: nothing waits for one event.  A record opens on
//  the first frame that says the rocket has launched (launch flag, INFLIGHT or
//  LANDED; `BLEFleet.noteFlightProgress`'s rule) and every later frame of that
//  flight updates it: the last position heard, with its altitude and when, the
//  last landing prediction, and whether the rocket reported LANDED.  It goes
//  to disk at most once a second, and at once when it opens or lands.  So the
//  file always holds what the app last heard, whichever way the flight ends:
//    - LANDED reported: the position is where it came down.  It keeps
//      updating for `landedSettleS` (a landing detected while the rocket is
//      still dragged, or a fix settling), then freezes, so carrying the
//      rocket back to the car does not move its saved landing.
//    - The link dropped first (usual at touchdown, the antenna on the ground):
//      the last position and prediction heard stay saved.
//    - The app was killed or closed: the file has everything up to the last
//      second before.
//  A pad frame (not launched) for the rocket ends its flight, so the next
//  launch opens a new record; so does a launched frame for a rocket whose
//  saved flight already landed.  After an app restart, frames from a rocket
//  whose newest record was heard less than `rejoinWindowS` ago continue that
//  record instead of opening a second one for the same flight.
//
//  Simulated flights (sim_active) and the virtual rocket are never saved.
//

import Foundation
import CoreLocation
import Combine

/// One saved flight, as the map's Saved Landings list draws it.
struct SavedLanding: Codable, Equatable, Identifiable {
    /// The last usable fix heard from the rocket (`LastValidRocketFix`'s rule).
    struct Position: Codable, Equatable {
        var latitude: Double
        var longitude: Double
        /// Barometric altitude above the pad (m) in the same frame; nil when
        /// the frame had none.
        var altitudeM: Double?
        var numSats: Int
        var heardAt: Date

        var coordinate: CLLocationCoordinate2D {
            CLLocationCoordinate2D(latitude: latitude, longitude: longitude)
        }
    }

    /// The last landing prediction made for this flight.
    struct Prediction: Codable, Equatable {
        var latitude: Double
        var longitude: Double
        /// Uncertainty radius (m), fixed when it was made (#191).  0: a rough
        /// one, which claims none (`LandingPrediction.isRough`).
        var radiusM: Double
        /// How high the rocket was when it was made (m above the pad).
        var fromAltitudeM: Double
        var madeAt: Date

        var isRough: Bool { radiusM == 0 }
        var coordinate: CLLocationCoordinate2D {
            CLLocationCoordinate2D(latitude: latitude, longitude: longitude)
        }
    }

    let id: UUID
    var rocketName: String
    var networkID: UInt8
    var rocketID: UInt8
    var launchedAt: Date
    /// The last frame heard from this flight.
    var lastHeardAt: Date
    var lastPosition: Position?
    var prediction: Prediction?
    /// When the rocket first reported LANDED; nil if it never did (the link
    /// dropped first).
    var landedAt: Date?
    /// The highest altitude and speed the rocket reported during it, as heard
    /// (T08-S11); nil in an entry saved before the app kept them.
    var maxAltitudeM: Double? = nil
    var maxSpeedMps: Double? = nil
    /// #2210: the flight ID the rocket sent during it, which its own log and
    /// the base station's log of this flight have too; nil when none was
    /// heard (a rocket that sends none, or one on a direct link).
    var flightID: UInt16? = nil

    var key: RocketKey { RocketKey(networkID: networkID, rocketID: rocketID) }
}

@MainActor
final class LandingLog: ObservableObject {
    // BLEFleet owns one; tests build and drop fleets synchronously (the
    // iOS 26.2 isolated-deinit abort, see BLEFleet).
    nonisolated deinit {}

    /// How many flights are kept.
    static let keep = 3
    /// After LANDED, the position keeps updating this long, then freezes.
    static let landedSettleS: TimeInterval = 60
    /// After an app restart, a launched frame continues the rocket's newest
    /// saved flight if that was heard less than this long ago.
    static let rejoinWindowS: TimeInterval = 30 * 60
    /// At most one write this often while a flight is updating.
    static let writeEveryS: TimeInterval = 1

    nonisolated static var defaultURL: URL {
        FileManager.default.urls(for: .applicationSupportDirectory, in: .userDomainMask)[0]
            .appendingPathComponent("SavedLandings.json")
    }

    /// Newest first, at most `keep`.  Published only when the file is
    /// written (at most once a second), not at the telemetry rate.
    @Published private(set) var landings: [SavedLanding] = []

    /// The name a link gives the rocket (`RocketSubject.givenName`), asked when
    /// a record opens and again at each write (an identity readback can name it
    /// after the first frame).  Without one the record is "Rocket <n>": it
    /// outlives what My Devices has on that Board ID.
    var nameFor: (RocketKey) -> String? = { _ in nil }

    private let fileURL: URL?
    private let clock: () -> Date
    /// The working copy; `landings` is what was last written.
    private var records: [SavedLanding] = []
    /// The record each rocket's frames update (its flight in progress).
    private var openFlight: [RocketKey: UUID] = [:]
    /// Rockets seen on the pad since their last record opened.
    private var padSeen: Set<RocketKey> = []
    private var dirty = false
    private var lastWriteAt: Date?
    private var writeScheduled = false

    /// `fileURL` nil keeps it in memory (tests that do not care about disk).
    init(fileURL: URL? = LandingLog.defaultURL, clock: @escaping () -> Date = Date.init) {
        self.fileURL = fileURL
        self.clock = clock
        load()
    }

    // MARK: - Feeding it

    /// Every rocket frame, each rocket under its own key (relayed and direct).
    func noteFrame(_ t: TelemetryData, key: RocketKey) {
        guard key.rocketID > 0, t.data_status == .live, !t.sim_active else { return }
        let now = clock()
        let launched = t.launch_flag || t.state == "INFLIGHT" || t.state == "LANDED"
        let landedNow = t.landed_flag || t.state == "LANDED"

        guard launched else {
            // On the pad, or powered up again after the recovery: its flight
            // is over, and the next launch is a new one.
            if let k = openKey(for: key) { openFlight[k] = nil }
            if !padSeen.contains(where: { Self.sameRocket($0, key) }) { padSeen.insert(key) }
            return
        }

        var urgent = false
        var index = openIndex(for: key, now: now)
        if let i = index, records[i].landedAt != nil, !landedNow {
            // Flying again after a landing the app never saw end: a new flight.
            if let k = openKey(for: key) { openFlight[k] = nil }
            index = nil
        }
        let i: Int
        if let index {
            i = index
        } else {
            i = open(key, now: now)
            urgent = true
        }

        var r = records[i]
        if r.networkID == 0, key.networkID != 0 { r.networkID = key.networkID }
        r.lastHeardAt = now
        if landedNow, r.landedAt == nil {
            r.landedAt = now
            urgent = true
        }
        // The rocket sends its own maxima, and nothing or zero once it is off
        // or armed again: only a higher one counts.
        func highest(_ kept: Double?, _ heard: Float?) -> Double? {
            guard let heard, heard.isFinite, heard > 0 else { return kept }
            return max(kept ?? Double(heard), Double(heard))
        }
        r.maxAltitudeM = highest(r.maxAltitudeM, t.max_alt_m)
        r.maxSpeedMps = highest(r.maxSpeedMps, t.max_speed_mps)
        // The rocket takes a new ID only when it gets ready for its next
        // flight, and by then this record is closed.
        if let id = t.flight_id { r.flightID = id }
        let frozen = r.landedAt.map { now.timeIntervalSince($0) > Self.landedSettleS } ?? false
        if !frozen, let fix = LastValidRocketFix.fromTelemetry(t, rocketID: key.rocketID, now: now) {
            r.lastPosition = SavedLanding.Position(
                latitude: fix.latitude, longitude: fix.longitude,
                altitudeM: t.pressure_alt.map(Double.init),
                numSats: fix.numSats, heardAt: now)
        }
        if r != records[i] {
            records[i] = r
            markDirty(urgent: urgent)
        }
    }

    /// The landing predictor's latest, for the rocket it follows, with the
    /// frame it was made from.  Kept only for a flight in progress, and only
    /// from a frame past burnout (or apogee, or landed): before that the
    /// predictor's output is the pad pin.
    func notePrediction(_ p: LandingPrediction, from frame: TelemetryData, key: RocketKey) {
        guard frame.burnout_flag || frame.past_apogee || frame.landed_flag,
              let k = openKey(for: key), let id = openFlight[k],
              let i = records.firstIndex(where: { $0.id == id }) else { return }
        let saved = SavedLanding.Prediction(
            latitude: p.landing.latitude, longitude: p.landing.longitude,
            radiusM: p.uncertaintyMeters,
            fromAltitudeM: p.snapshotAltAglFt * 0.3048,
            madeAt: p.sampleAt)
        guard records[i].prediction != saved else { return }
        let first = records[i].prediction == nil
        records[i].prediction = saved
        markDirty(urgent: first)
    }

    // MARK: - Disk

    /// Write now if anything changed.
    func flush() {
        guard dirty else { return }
        dirty = false
        lastWriteAt = clock()
        // Names can arrive after the first frame (identity readback); only a
        // flight in progress takes the rocket's current name.
        let open = Set(openFlight.values)
        for i in records.indices where open.contains(records[i].id) {
            if let name = nameFor(records[i].key), !name.isEmpty { records[i].rocketName = name }
        }
        landings = records
        guard let fileURL else { return }
        do {
            let data = try Self.encoder.encode(SavedFile(version: 1, landings: records))
            try FileManager.default.createDirectory(at: fileURL.deletingLastPathComponent(),
                                                    withIntermediateDirectories: true)
            try data.write(to: fileURL, options: .atomic)
        } catch {
            print("[LANDINGS] write failed: \(error)")
        }
    }

    private struct SavedFile: Codable {
        let version: Int
        let landings: [SavedLanding]
    }

    private static let encoder: JSONEncoder = {
        let e = JSONEncoder()
        e.dateEncodingStrategy = .millisecondsSince1970
        return e
    }()

    private static let decoder: JSONDecoder = {
        let d = JSONDecoder()
        d.dateDecodingStrategy = .millisecondsSince1970
        return d
    }()

    private func load() {
        guard let fileURL, let data = try? Data(contentsOf: fileURL),
              let file = try? Self.decoder.decode(SavedFile.self, from: data) else { return }
        records = Array(file.landings.sorted { $0.launchedAt > $1.launchedAt }.prefix(Self.keep))
        landings = records
    }

    private func markDirty(urgent: Bool) {
        dirty = true
        let now = clock()
        if urgent || lastWriteAt.map({ now.timeIntervalSince($0) >= Self.writeEveryS }) ?? true {
            flush()
            return
        }
        // Write the rest a second later even if no frame follows: the last
        // frame before the link drops is the one that matters most.
        guard !writeScheduled else { return }
        writeScheduled = true
        DispatchQueue.main.asyncAfter(deadline: .now() + Self.writeEveryS) { [weak self] in
            guard let self else { return }
            self.writeScheduled = false
            self.flush()
        }
    }

    // MARK: - Flights

    /// Two keys name one rocket when the ids match and the networks match or
    /// one is not known yet: a frame heard in the first second after connect,
    /// before the identity readback, is keyed under network 0 (`BLEFleet`'s
    /// fix cache has the same window).
    static func sameRocket(_ a: RocketKey, _ b: RocketKey) -> Bool {
        a.rocketID == b.rocketID
            && (a.networkID == b.networkID || a.networkID == 0 || b.networkID == 0)
    }

    private func openKey(for key: RocketKey) -> RocketKey? {
        openFlight.keys.first { Self.sameRocket($0, key) }
    }

    /// The record this rocket's frames update: its open flight, else (after a
    /// restart) its newest record if heard recently and not ended on the pad.
    private func openIndex(for key: RocketKey, now: Date) -> Int? {
        if let k = openKey(for: key), let id = openFlight[k] {
            if let i = records.firstIndex(where: { $0.id == id }) { return i }
            openFlight[k] = nil   // dropped off the end of the list
        }
        guard !padSeen.contains(where: { Self.sameRocket($0, key) }),
              let i = records.firstIndex(where: {
                  Self.sameRocket($0.key, key)
                      && now.timeIntervalSince($0.lastHeardAt) < Self.rejoinWindowS
              }) else { return nil }
        openFlight[key] = records[i].id
        return i
    }

    /// Open a record for a new flight, newest first, and drop the oldest past
    /// `keep`.  Returns its index (0).
    private func open(_ key: RocketKey, now: Date) -> Int {
        padSeen = padSeen.filter { !Self.sameRocket($0, key) }
        let name = nameFor(key) ?? ""
        let r = SavedLanding(
            id: UUID(),
            rocketName: name.isEmpty ? "Rocket \(key.rocketID)" : name,
            networkID: key.networkID, rocketID: key.rocketID,
            launchedAt: now, lastHeardAt: now,
            lastPosition: nil, prediction: nil, landedAt: nil)
        records.insert(r, at: 0)
        if records.count > Self.keep { records.removeLast(records.count - Self.keep) }
        if let k = openKey(for: key) { openFlight[k] = nil }
        openFlight[key] = r.id
        return 0
    }
}
