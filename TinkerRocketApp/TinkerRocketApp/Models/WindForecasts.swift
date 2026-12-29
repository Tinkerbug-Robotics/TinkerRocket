//
//  WindForecasts.swift
//  TinkerRocketApp
//
//  The winds of every landing prediction, the planned one and the live one
//  (#2157 GAP-U9, C6). Each fetch brings the whole launch day, which stays on
//  the phone: at a field with no signal a prediction made at home can be made
//  again, for another hour or another apogee.
//  Android: WindForecasts.kt.
//

import Foundation

/// The forecast winds at one place for a launch day, as Open-Meteo answered.
struct WindDays: Codable {
    let lat: Double
    let lon: Double
    /// The UTC days in the answer, "2026-12-29".
    let first: String
    let last: String
    let fetchedAt: Date
    /// Open-Meteo's own JSON, read again for each hour.
    let answer: Data

    /// The forecast's own grid is about this coarse.
    static let nearM = 25_000.0

    /// The winds of the hour of `time`.
    func profile(_ time: Date) throws -> WindProfile {
        guard let start = Self.utc.date(from: first) else { throw DriftCastError.invalidResponse }
        let index = Int((time.timeIntervalSince(start) / 3600).rounded(.down))
        var p = try parseOpenMeteoWinds(answer, index: index, lat: lat, lon: lon)
        p.hour = start.addingTimeInterval(Double(index) * 3600)
        p.fetchedAt = fetchedAt
        return p
    }

    /// Holds for a launch at `time` at this place, or near enough for a forecast.
    func covers(lat: Double, lon: Double, _ time: Date) -> Bool {
        let day = Self.utcDay(time)
        return first <= day && day <= last && distance(lat, lon) <= Self.nearM
    }

    func distance(_ lat: Double, _ lon: Double) -> Double {
        LocationManager.haversineDistance(lat1: self.lat, lon1: self.lon, lat2: lat, lon2: lon)
    }

    static func utcDay(_ time: Date) -> String { utc.string(from: time) }

    /// The UTC days that the launch day at the field touches.
    static func of(_ time: Date, zone: TimeZone) -> (first: String, last: String) {
        var cal = Calendar(identifier: .gregorian)
        cal.timeZone = zone
        let start = cal.startOfDay(for: time)
        let end = cal.date(byAdding: .day, value: 1, to: start) ?? start.addingTimeInterval(86_400)
        return (utcDay(start), utcDay(end.addingTimeInterval(-1)))
    }

    private static let utc: DateFormatter = {
        let f = DateFormatter()
        f.locale = Locale(identifier: "en_US_POSIX")
        f.calendar = Calendar(identifier: .gregorian)
        f.timeZone = TimeZone(identifier: "UTC")
        f.dateFormat = "yyyy-MM-dd"
        return f
    }()
}

@MainActor
final class WindForecasts {
    static let shared = WindForecasts(file: FileManager.default
        .urls(for: .applicationSupportDirectory, in: .userDomainMask)[0]
        .appendingPathComponent("wind_forecasts.json"))

    typealias Fetch = (_ lat: Double, _ lon: Double, _ first: String, _ last: String) async throws -> WindAnswer

    private let file: URL?
    private let clock: () -> Date
    private let zone: () -> TimeZone
    private let fetch: Fetch
    /// Newest first.
    private var days: [WindDays]

    /// Days and fields kept: about 15 kB each.
    private static let most = 12
    private static let samePlaceM = 1_000.0

    init(file: URL?, clock: @escaping () -> Date = Date.init, zone: @escaping () -> TimeZone = { .current },
         fetch: @escaping Fetch = { try await fetchOpenMeteo(lat: $0, lon: $1, first: $2, last: $3) }) {
        self.file = file
        self.clock = clock
        self.zone = zone
        self.fetch = fetch
        days = file.flatMap { try? Data(contentsOf: $0) }
            .flatMap { try? JSONDecoder().decode([WindDays].self, from: $0) } ?? []
    }

    // Tests drop one synchronously: see LandingPredictor's own note.
    nonisolated deinit {}

    /// The winds at the pad for the hour of `time`: a new forecast, else the
    /// saved one that holds there, else why there is none.
    func winds(lat: Double, lon: Double, at time: Date) async throws -> WindProfile {
        do {
            return try await new(lat: lat, lon: lon, at: time)
        } catch {
            if let saved = saved(lat: lat, lon: lon, at: time) { return saved }
            throw error
        }
    }

    private func new(lat: Double, lon: Double, at time: Date) async throws -> WindProfile {
        var (first, last) = WindDays.of(time, zone: zone())
        var answer = try await fetch(lat, lon, first, last)
        // The last day of the forecast has no day after it.
        if case .refused = answer, first != last {
            first = WindDays.utcDay(time)
            last = first
            answer = try await fetch(lat, lon, first, last)
        }
        switch answer {
        case .refused(let reason):
            throw DriftCastError.api(reason)
        case .body(let data):
            let new = WindDays(lat: lat, lon: lon, first: first, last: last, fetchedAt: clock(), answer: data)
            let profile = try new.profile(time)
            if !profile.layers.isEmpty { keep(new) }
            return profile
        }
    }

    /// The newest saved forecast for the hour of `time`, without asking for a new one.
    func saved(lat: Double, lon: Double, at time: Date) -> WindProfile? {
        days.lazy.filter { $0.covers(lat: lat, lon: lon, time) }
            .compactMap { try? $0.profile(time) }.first { !$0.layers.isEmpty }
    }

    private func keep(_ new: WindDays) {
        let yesterday = WindDays.utcDay(clock().addingTimeInterval(-86_400))
        let others = days.filter {
            let same = $0.first == new.first && $0.last == new.last && $0.distance(new.lat, new.lon) < Self.samePlaceM
            return !same && $0.last >= yesterday
        }
        days = Array(([new] + others).prefix(Self.most))
        guard let file, let json = try? JSONEncoder().encode(days) else { return }
        try? FileManager.default.createDirectory(at: file.deletingLastPathComponent(), withIntermediateDirectories: true)
        try? json.write(to: file, options: .atomic)
    }
}
