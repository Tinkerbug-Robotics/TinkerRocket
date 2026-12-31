//
//  FlightRadio.swift
//  TinkerRocketApp
//
//  What a flight's radio frames say of it (#2210): the rocket they name, the
//  flight IDs in them and a mark for each frame sent in the air.  A rocket's
//  log holds every frame it sent (0xF1 records) and a base station's every
//  frame it heard, byte for byte, so the same marks in both are the same
//  flight (FlightPairing).  Android's FlightRadio.kt is its twin.
//

import Foundation
import zlib

/// The `radio` block of a rocket flight's summary file, from the frames the
/// rocket recorded as sent.  A base station log's summary has the same keys
/// on each flight it heard (RadioFlights.Flight).
nonisolated struct FlightRadio: Codable, Equatable, Sendable {
    var network_id: Int?
    var rocket_id: Int?
    /// The flight IDs in the frames (a v8 SLOW frame has one), in the order
    /// first sent.  Empty: none.
    var flight_ids: [Int] = []
    /// A mark for each frame sent in the air, in the order sent.
    var frames: [UInt32] = []

    init(network_id: Int? = nil, rocket_id: Int? = nil, flight_ids: [Int] = [], frames: [UInt32] = []) {
        self.network_id = network_id
        self.rocket_id = rocket_id
        self.flight_ids = flight_ids
        self.frames = frames
    }

    /// From a summary file's object.  Each key on its own, as FlightFigures
    /// reads the rest (#1077).  nil: the summary has no frame marks at all,
    /// so it was written before the app kept them.
    init?(json: [String: Any]) {
        guard let marks = json["frames"] as? [Any] else { return nil }
        func int(_ key: String) -> Int? { (json[key] as? NSNumber)?.intValue }
        network_id = int("network_id")
        rocket_id = int("rocket_id")
        flight_ids = (json["flight_ids"] as? [Any] ?? []).compactMap { ($0 as? NSNumber)?.intValue }
        frames = marks.compactMap { ($0 as? NSNumber)?.uint32Value }
    }
}

nonisolated enum RadioFrames {
    /// No more marks than this are kept of one flight: about 40 minutes in the
    /// air.  A flight with this many says nothing by having none in common.
    static let kept = 5000

    /// A frame's mark: the CRC-32 of its bytes as sent.
    static func mark(_ frame: [UInt8]) -> UInt32 {
        frame.withUnsafeBufferPointer { UInt32(truncatingIfNeeded: crc32(0, $0.baseAddress, uInt($0.count))) }
    }

    /// What the frames a rocket recorded as sent say of its flight.  Bytes
    /// that are no telemetry frame this build reads are passed over.
    static func sent(_ frames: [[UInt8]]) -> FlightRadio {
        var radio = FlightRadio()
        for frame in frames {
            guard let facts = BSLogCSVGenerator.facts(ofFrame: frame) else { continue }
            radio.network_id = facts.networkID
            radio.rocket_id = facts.rocketID
            if facts.flightID != 0, !radio.flight_ids.contains(facts.flightID) { radio.flight_ids.append(facts.flightID) }
            if facts.inTheAir, radio.frames.count < kept { radio.frames.append(mark(frame)) }
        }
        return radio
    }
}
