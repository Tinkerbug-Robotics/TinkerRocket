//
//  FileCache.swift
//  TinkerRocketApp
//
//  Created by Claude Code
//  Manage cached CSV files in app's documents directory
//

import Foundation

/// #1658: where the flight came from, decoded on its own like the figures
/// (FlightFigures), so neither block can blank the other or the row.
private struct FlightSummaryIdentity: Decodable {
    struct SettingsBoard: Decodable { let board: String? }
    let source: FlightSource?
    let settings: SettingsBoard?
}

// MARK: - CachedFlight Model

extension [CachedFlight] {
    /// The files of several flights, each once: the rockets of one base station
    /// log share its .bin and its summary.
    var files: [URL] {
        var seen: Set<URL> = []
        return flatMap(\.files).filter { seen.insert($0).inserted }
    }
}

enum CachedFlightType {
    case rocket
    case loraLog
}

/// #2210: a base station log on a rocket flight's page.
struct BaseLogOnFlight: Identifiable {
    let log: CachedFlight
    /// How it came to be there.
    let basis: FlightPairing.Basis
    /// The flight in that log; nil where the app cannot tell which it is.
    let heard: FlightFigures?
    /// This rocket's CSV of a log that holds several rockets; nil for a log
    /// of one rocket, which has none.
    var split: CachedFlight? = nil
    var id: String { log.name }

    /// What the flight's page opens: this rocket's part of the log where the
    /// log has parts.
    var shown: CachedFlight { split ?? log }
}

/// #2210: a base station log with a flight's rocket and flight ID that was
/// not put on it.
struct RefusedBaseLog: Identifiable {
    let log: CachedFlight
    let why: FlightPairing.Why
    var id: String { log.name }
}

struct CachedFlight: Identifiable {
    let name: String          // Original filename in cache (e.g., "flight_20260224_021306.csv")
    let type: CachedFlightType
    let csvURL: URL
    let binaryURL: URL?       // Rocket flights, and base-station logs since #850
    let summaryURL: URL?      // Flight summary JSON
    let size: UInt64
    let modificationDate: Date?
    /// From the flight summary JSON.
    var figures = FlightFigures()
    /// A base station's log: the flights heard in it (of the one rocket, for a
    /// per-rocket CSV). nil when the summary predates them; `refreshSummary`
    /// works them out.
    var radioFlights: [FlightFigures]? = nil
    /// Base-station logs: the rocket a per-rocket CSV holds (FileCache splits
    /// a log that carries more than one rocket at download). nil for the
    /// combined log and for everything else.
    var bsLogRocketID: UInt8? = nil
    /// #1658: the rocket and computer it was downloaded from (summary
    /// `source`); nil for flights downloaded before the app recorded it.
    var source: FlightSource? = nil
    /// #1658: the FC's board from the log (summary `settings.board`). nil when
    /// the summary predates the field; FlightDetailView then reads the log.
    var fcBoard: String? = nil
    /// A base station's log: its summary's version (a rocket's is in `figures`).
    var radioVersion: Int? = nil

    // #2210: one flight, both logs. Worked out by `FileCache.listCachedFlights`
    // from the summaries (FlightPairing), not kept in any file.
    /// A rocket's flight: the base station logs that heard it.
    var baseLogs: [BaseLogOnFlight] = []
    /// A rocket's flight: logs with its rocket and flight ID that were not
    /// put on it, and why.
    var refusedBaseLogs: [RefusedBaseLog] = []
    /// A base station's log, or one rocket's CSV of it: the rocket flights it
    /// is on, by name. It is on their pages then, and no entry of its own.
    var onFlights: [String] = []
    /// A base station's log of several rockets: its per-rocket CSVs that are
    /// entries of their own, by name (a rocket with no flight of this log on
    /// this phone). The log stays on the phone while it has one.
    var listedParts: [String] = []

    var id: String { name }

    /// An entry of its own in Saved Flights.
    var isListed: Bool { onFlights.isEmpty }

    /// A base station's log, or one rocket's CSV of it: deleting the entries
    /// `going` takes it along. It stays while another flight has it, or (the
    /// log) another rocket's CSV of it is an entry of its own.
    func goes(with going: Set<String>) -> Bool {
        onFlights.allSatisfy(going.contains) && listedParts.allSatisfy(going.contains)
    }

    /// The name its log has on the board ("lora_20261230_101000.bin"): what a
    /// flight's summary names a base station log by.
    var logName: String {
        if let binaryURL { return binaryURL.lastPathComponent }
        return FileCache.bsRocketSplit(of: name)?.combined ?? name
    }

    /// Saved by an app from before some of the numbers, with the log to work
    /// them out from.
    var needsNewSummary: Bool {
        guard binaryURL != nil else { return false }
        return type == .rocket ? (figures.version ?? 1) < FlightSummary.currentVersion
            : radioFlights == nil || (radioVersion ?? 1) < FlightSummary.currentVersion
    }

    /// Its files as they are: its CSV, its log and its summary, and those of
    /// the base station logs on it. What sharing sends of a base station's
    /// log, and of a flight saved without its log.
    var files: [URL] {
        [csvURL, binaryURL, summaryURL].compactMap { $0 }
            + baseLogs.flatMap { $0.log.files + ($0.split.map { [$0.csvURL] } ?? []) }
    }

    /// #2210: the flight as one flight file, which is what sharing sends of a
    /// rocket's flight: its log, its summary and the logs of the base stations
    /// that heard it. nil for a base station's log and for a flight saved
    /// without its log, which go as the files they are.
    var flightFile: FlightFile.Flight? {
        guard type == .rocket, let binaryURL else { return nil }
        // The ID the rocket listed the flight with; else the one its frames
        // carry, where they carry one and no other.
        let listed = source?.flight_id ?? 0
        let sent = figures.radio?.flight_ids ?? []
        let flightID: Int? = listed != 0 ? listed : (sent.count == 1 ? sent[0] : nil)
        let rocket = source?.rocket_profile?.trimmingCharacters(in: .whitespacesAndNewlines) ?? ""
        var logs: [FlightFile.BaseLog] = []
        var names: Set<String> = []
        for link in baseLogs {
            // A log from before #850 is its CSV.
            let file = link.log.binaryURL ?? link.log.csvURL
            if names.insert(file.lastPathComponent).inserted {
                logs.append(FlightFile.BaseLog(file: file, basis: link.basis))
            }
        }
        return FlightFile.Flight(
            log: binaryURL, summary: summaryURL, rocket: rocket.isEmpty ? nil : rocket,
            networkID: figures.radio?.network_id ?? source?.network_id,
            rocketID: figures.radio?.rocket_id ?? source?.rocket_id,
            flightID: flightID, baseLogs: logs)
    }

    /// The tables of the flight, for a spreadsheet: its CSV and those of the
    /// base station logs on it. The flight file leaves them out.
    var tables: [URL] {
        [csvURL] + baseLogs.map { $0.shown.csvURL }
    }

    /// What FlightPairing goes by for a rocket's flight.
    var pairingFacts: FlightPairing.Rocket {
        FlightPairing.Rocket(
            name: name,
            networkID: figures.radio?.network_id ?? source?.network_id,
            rocketID: figures.radio?.rocket_id ?? source?.rocket_id,
            flightIDs: (figures.radio?.flight_ids ?? []) + [source?.flight_id].compactMap { $0 },
            frames: figures.radio.map { Set($0.frames) },
            maxAltitudeM: figures.maxAltitudeM,
            landing: figures.landing,
            endedAt: flightDate,
            added: figures.baseLogs.added,
            removed: figures.baseLogs.removed)
    }

    /// What FlightPairing goes by for the flights in a base station's log.
    /// The times are from the start of the log, which its name gives where a
    /// phone had set the base station's clock.
    var heardFacts: [FlightPairing.Heard] {
        let began = flightDate
        return (radioFlights ?? []).enumerated().compactMap { index, flight in
            guard let rocket = flight.rocketID else { return nil }
            return FlightPairing.Heard(
                log: logName, index: index,
                networkID: flight.radio?.network_id, rocketID: rocket,
                flightIDs: flight.radio?.flight_ids ?? [],
                frames: flight.radio.map { Set($0.frames) },
                maxAltitudeM: flight.maxAltitudeM, landing: flight.landing,
                landed: flight.landingHeard,
                from: flight.fromS.flatMap { s in began?.addingTimeInterval(s) },
                to: flight.toS.flatMap { s in began?.addingTimeInterval(s) })
        }
    }

    /// Its highest altitude and speed, for a list.
    func headline(system: UnitSystem) -> String? {
        type == .rocket ? SavedFlightText.headline(figures, system: system)
            : radioFlights.flatMap { SavedFlightText.radioHeadline($0, system: system) }
    }

    /// The family of the board that flew it; nil when neither the summary nor
    /// the log says.
    var boardFamily: BoardFamily? {
        BoardFamily.of(fcBoard: source?.fc_board ?? fcBoard, ocBoard: source?.oc_board,
                       fcFirmware: source?.fc_fw, ocFirmware: source?.oc_fw)
    }

    /// The name the list shows beside the date: the rocket, else the
    /// computer's unit name.
    var rocketLabel: String? {
        source?.rocket_profile ?? source?.unit_name
    }

    // Reusable formatters — DateFormatter is expensive to allocate
    private static let utcDateFormatter: DateFormatter = {
        let f = DateFormatter()
        // #1091 item 2: a fixed-format parse must not follow the user's
        // locale or calendar. Without en_US_POSIX the 12/24-hour override
        // makes "HH" return nil and both lists fall back to raw filenames;
        // without .gregorian a Buddhist or Japanese region calendar parses
        // a Date off by the era. Android pins both (Locale.ROOT, STRICT).
        f.locale = Locale(identifier: "en_US_POSIX")
        f.calendar = Calendar(identifier: .gregorian)
        f.dateFormat = "yyyyMMddHHmmss"
        f.timeZone = TimeZone(identifier: "UTC")
        return f
    }()

    private static let localDisplayFormatter: DateFormatter = {
        let f = DateFormatter()
        f.dateStyle = .short
        f.timeStyle = .short
        f.timeZone = .current
        // #1091 item 2: display stays localized, but on the Gregorian
        // calendar the parsed Date is on — the locale's own calendar is
        // for rendering, not for round-tripping a filename timestamp.
        f.calendar = Calendar(identifier: .gregorian)
        return f
    }()

    /// Friendly display title — localized date/time for flights with timestamps, raw name otherwise.
    /// One rocket's CSV of a shared base-station log says which rocket.
    var displayTitle: String {
        if let rid = bsLogRocketID {
            return baseDisplayTitle + " · Rocket \(rid)"
        }
        return baseDisplayTitle
    }

    private var baseDisplayTitle: String {
        if let date = flightDate {
            return Self.localDisplayFormatter.string(from: date)
        }
        // Fallback: strip .csv extension for cleaner display
        var stem = name.hasSuffix(".csv") ? String(name.dropLast(4)) : name
        // A unit-qualified cache name reads "flight_3 · a1cae150".
        if let unit = FileCache.unitID(inCacheName: name) {
            stem = String(stem.dropLast(unit.count + 2)) + " · " + unit
        }
        return stem
    }

    /// Parse UTC timestamp from filename
    /// Supports: "flight_YYYYMMDD_HHMMSS.csv" (or legacy .bin.csv) and "lora_YYYYMMDD_HHMMSS.csv"
    var flightDate: Date? {
        var base = name
        if base.hasSuffix(".bin.csv") {
            base = String(base.dropLast(8)) // legacy format
        } else if base.hasSuffix(".csv") {
            base = String(base.dropLast(4))
        }

        // Determine prefix length: "flight_" (7) or "lora_" (5)
        let prefixLen: Int
        if base.hasPrefix("flight_") {
            prefixLen = 7
        } else if base.hasPrefix("lora_") {
            prefixLen = 5
        } else {
            return nil
        }

        // Need at least prefix + 8 (date) + 1 (underscore) + 6 (time) = prefix + 15
        guard base.count >= prefixLen + 15 else { return nil }

        let startDate = base.index(base.startIndex, offsetBy: prefixLen)
        let endDate = base.index(startDate, offsetBy: 8)
        let dateStr = String(base[startDate..<endDate])

        let startTime = base.index(endDate, offsetBy: 1) // skip underscore
        let endTime = base.index(startTime, offsetBy: 6)
        let timeStr = String(base[startTime..<endTime])

        guard dateStr.allSatisfy(\.isNumber), timeStr.allSatisfy(\.isNumber) else { return nil }

        return Self.utcDateFormatter.date(from: dateStr + timeStr)
    }
}

/// nonisolated: FileCache is accessed from background queues during CSV generation.
nonisolated class FileCache {

    static let shared = FileCache()

    /// The name a board's flight is cached under on this phone. Boards name
    /// logs on their own — `flight_<n>.bin` when no phone has synced the
    /// time — so two boards can both write `flight_3.bin`, and caching by
    /// that name alone let the second download replace the first board's
    /// flight. The unit ID keeps them apart: "flight_3.bin" from a1cae150 is
    /// cached as "flight_3__a1cae150.bin", and its CSV and summary follow.
    /// Only rocket flights (`flight_*`); base-station logs keep their names.
    /// An empty or malformed unit ID (identity not yet received) keeps the
    /// board's name, as before.
    static func cacheName(for boardFilename: String, unitID: String) -> String {
        guard boardFilename.hasPrefix("flight_"),
              (1...16).contains(unitID.count),
              unitID.allSatisfy(\.isHexDigit) else { return boardFilename }
        let stem = (boardFilename as NSString).deletingPathExtension
        let ext = (boardFilename as NSString).pathExtension
        if stem.hasSuffix("__" + unitID) { return boardFilename }
        return stem + "__" + unitID + (ext.isEmpty ? "" : "." + ext)
    }

    /// The unit ID a cache name carries ("flight_3__a1cae150.csv" ->
    /// "a1cae150"), or nil for a name cached before unit IDs were added.
    static func unitID(inCacheName name: String) -> String? {
        let stem = (name as NSString).deletingPathExtension
        guard let r = stem.range(of: "__", options: .backwards) else { return nil }
        let id = stem[r.upperBound...]
        return (1...16).contains(id.count) && id.allSatisfy(\.isHexDigit) ? String(id) : nil
    }

    /// The name this unit's copy of a board file is cached under: the
    /// unit-qualified name, or the board's own name for a copy downloaded
    /// before unit IDs were added that is not known to be another unit's.
    /// Lookups use this; a download always writes the qualified name.
    func cachedName(for boardFilename: String, unitID: String) -> String {
        let qualified = Self.cacheName(for: boardFilename, unitID: unitID)
        guard qualified != boardFilename,
              getCachedBinary(for: qualified) == nil,
              getCachedCSV(for: qualified) == nil,
              legacyCopy(of: boardFilename, couldBeFrom: unitID)
        else { return qualified }
        return boardFilename
    }

    /// Whether a flight cached under the board's own name (downloaded before
    /// unit IDs were added to cache names) may be this unit's. Yes unless its
    /// summary says it came from another unit: an old copy with no `source`
    /// keeps reading as downloaded, as it did before.
    func legacyCopy(of boardFilename: String, couldBeFrom unitID: String) -> Bool {
        guard getCachedBinary(for: boardFilename) != nil || getCachedCSV(for: boardFilename) != nil
        else { return false }
        guard let url = getCachedSummary(for: boardFilename),
              let data = try? Data(contentsOf: url),
              let id = try? JSONDecoder().decode(FlightSummaryIdentity.self, from: data),
              let owner = id.source?.unit_id
        else { return true }
        return owner == unitID
    }

    /// #1658: the FC's board for a flight whose summary predates
    /// `settings.board`, read from the first flight-settings frame in its log.
    /// nil when the log predates the field (v9, #413) or cannot be read. It
    /// reads the whole .bin, so call it off the main thread.
    static func boardFromLog(_ binaryURL: URL) -> String? {
        guard let frame = try? MessageParser().firstFrame(
                  ofType: MessageType.flightSettings.rawValue, in: binaryURL),
              let settings = try? FlightSettingsData(from: frame.payload)
        else { return nil }
        return settings.boardRevName
    }

    private let documentsURL: URL
    private let csvCacheURL: URL  // Documents/CSVCache/
    private let binaryCacheURL: URL  // Documents/BinaryCache/

    convenience init() {
        self.init(documentsURL: FileManager.default.urls(
            for: .documentDirectory,
            in: .userDomainMask
        )[0])
    }

    /// `documentsURL` is a seam for tests, which must not touch the app's
    /// own cache; the app uses `shared`.
    init(documentsURL: URL) {
        self.documentsURL = documentsURL

        // Create cache subdirectory paths
        csvCacheURL = documentsURL.appendingPathComponent("CSVCache")
        binaryCacheURL = documentsURL.appendingPathComponent("BinaryCache")

        // Create both cache directories if they don't exist
        try? FileManager.default.createDirectory(
            at: csvCacheURL,
            withIntermediateDirectories: true,
            attributes: nil
        )
        try? FileManager.default.createDirectory(
            at: binaryCacheURL,
            withIntermediateDirectories: true,
            attributes: nil
        )
    }

    // MARK: - Device-scoped path helpers

    /// Get the CSV cache directory for a given device (creates if needed).
    /// If unitID is empty, returns the root CSVCache directory (legacy compat).
    func csvDir(for unitID: String) -> URL {
        if unitID.isEmpty { return csvCacheURL }
        let dir = csvCacheURL.appendingPathComponent(unitID)
        try? FileManager.default.createDirectory(at: dir, withIntermediateDirectories: true)
        return dir
    }

    /// Get the binary cache directory for a given device (creates if needed).
    func binaryDir(for unitID: String) -> URL {
        if unitID.isEmpty { return binaryCacheURL }
        let dir = binaryCacheURL.appendingPathComponent(unitID)
        try? FileManager.default.createDirectory(at: dir, withIntermediateDirectories: true)
        return dir
    }

    /// Moves a finished file into the cache, over an older one. A rename: it
    /// takes no extra space, and if it fails, both files are still there.
    private func move(_ source: URL, to dest: URL) throws {
        guard rename(source.path, dest.path) == 0 else {
            throw POSIXError(POSIXErrorCode(rawValue: errno) ?? .EIO)
        }
    }

    /// Convert a binary filename to its CSV counterpart
    /// e.g. "flight_20260224_021306.bin" → "flight_20260224_021306.csv"
    private func csvName(for binaryFilename: String) -> String {
        if binaryFilename.hasSuffix(".bin") {
            return String(binaryFilename.dropLast(4)) + ".csv"
        }
        return binaryFilename + ".csv"
    }

    /// Convert a binary filename to its summary JSON counterpart
    /// e.g. "flight_20260224_021306.bin" → "flight_20260224_021306.json"
    private func summaryName(for binaryFilename: String) -> String {
        if binaryFilename.hasSuffix(".bin") {
            return String(binaryFilename.dropLast(4)) + ".json"
        }
        return binaryFilename + ".json"
    }

    /// Get cached CSV file URL for a given binary filename
    /// - Parameter binaryFilename: The name of the binary file (e.g., "flight_001.bin")
    /// - Returns: URL of cached CSV if it exists, nil otherwise
    func getCachedCSV(for binaryFilename: String) -> URL? {
        let csvFilename = csvName(for: binaryFilename)
        let url = csvCacheURL.appendingPathComponent(csvFilename)

        // Also check legacy .bin.csv name for backwards compatibility
        if !FileManager.default.fileExists(atPath: url.path) {
            let legacyURL = csvCacheURL.appendingPathComponent(binaryFilename + ".csv")
            return FileManager.default.fileExists(atPath: legacyURL.path) ? legacyURL : nil
        }
        return url
    }

    /// Cache a CSV file by moving it to the cache directory
    /// - Parameters:
    ///   - sourceURL: URL of the CSV file to cache
    ///   - binaryFilename: Name of the original binary file
    /// - Returns: URL of the cached CSV file
    /// - Throws: File system errors
    func cacheCSV(at sourceURL: URL, for binaryFilename: String) throws -> URL {
        let csvFilename = csvName(for: binaryFilename)
        let destURL = csvCacheURL.appendingPathComponent(csvFilename)
        try move(sourceURL, to: destURL)
        return destURL
    }

    /// Remove cached CSV for a specific binary file
    /// - Parameter binaryFilename: Name of the binary file
    func removeCachedCSV(for binaryFilename: String) {
        guard let cachedURL = getCachedCSV(for: binaryFilename) else {
            return
        }

        try? FileManager.default.removeItem(at: cachedURL)
    }

    // MARK: - Summary File Caching

    /// Get cached summary file URL for a given binary filename
    func getCachedSummary(for binaryFilename: String) -> URL? {
        let name = summaryName(for: binaryFilename)
        let url = csvCacheURL.appendingPathComponent(name)
        return FileManager.default.fileExists(atPath: url.path) ? url : nil
    }

    /// Cache a summary file by moving it to the cache directory
    func cacheSummary(at sourceURL: URL, for binaryFilename: String) throws -> URL {
        let name = summaryName(for: binaryFilename)
        let destURL = csvCacheURL.appendingPathComponent(name)
        try move(sourceURL, to: destURL)
        return destURL
    }

    /// Remove cached summary for a specific binary file
    func removeCachedSummary(for binaryFilename: String) {
        guard let cachedURL = getCachedSummary(for: binaryFilename) else {
            return
        }
        try? FileManager.default.removeItem(at: cachedURL)
    }

    // MARK: - Binary File Caching

    /// Get cached binary file URL for a given binary filename
    /// - Parameter binaryFilename: The name of the binary file (e.g., "flight_001.bin")
    /// - Returns: URL of cached binary if it exists, nil otherwise
    func getCachedBinary(for binaryFilename: String) -> URL? {
        let url = binaryCacheURL.appendingPathComponent(binaryFilename)
        return FileManager.default.fileExists(atPath: url.path) ? url : nil
    }

    /// Cache a binary file by moving it to the cache directory
    /// - Parameters:
    ///   - sourceURL: URL of the binary file to cache
    ///   - binaryFilename: Name of the binary file
    /// - Returns: URL of the cached binary file
    /// - Throws: File system errors
    func cacheBinary(at sourceURL: URL, for binaryFilename: String) throws -> URL {
        let destURL = binaryCacheURL.appendingPathComponent(binaryFilename)
        try move(sourceURL, to: destURL)

        // #832: the CSV is DERIVED from this binary, and generateAndCacheCSV
        // returns a cached CSV before it ever looks at the binary it was
        // handed.  Without this, re-downloading a file that came through
        // truncated the first time overwrote the binary and then re-served the
        // truncated CSV — the retry looked like it worked and changed nothing.
        if let staleCSV = getCachedCSV(for: binaryFilename) {
            try? FileManager.default.removeItem(at: staleCSV)
        }

        return destURL
    }

    /// Remove cached binary for a specific binary file
    /// - Parameter binaryFilename: Name of the binary file
    func removeCachedBinary(for binaryFilename: String) {
        guard let cachedURL = getCachedBinary(for: binaryFilename) else {
            return
        }

        try? FileManager.default.removeItem(at: cachedURL)
    }

    // MARK: - Base-station logs: the combined CSV + one per rocket

    /// The base station writes ONE log for every rocket it hears (each frame
    /// carries its rocket id). A log holding more than one rocket is also
    /// rendered as one CSV per rocket beside the combined one:
    /// "lora_X.csv" → "lora_X_rocket2.csv". The date parsers read only the
    /// fixed-width timestamp, so the suffix keeps the log's date.
    static func bsRocketCSVName(combined: String, rocketID: Int) -> String {
        let stem = combined.hasSuffix(".csv") ? String(combined.dropLast(4)) : combined
        return "\(stem)_rocket\(rocketID).csv"
    }

    private static let bsRocketSplitRegex = try! NSRegularExpression(
        pattern: #"^(lora_.+)_rocket([0-9]{1,3})\.csv$"#)

    /// For a per-rocket CSV's name: the combined CSV it was split from and its
    /// rocket. nil for any other name.
    static func bsRocketSplit(of name: String) -> (combined: String, rocketID: UInt8)? {
        let whole = NSRange(name.startIndex..., in: name)
        guard let m = bsRocketSplitRegex.firstMatch(in: name, range: whole),
              let stem = Range(m.range(at: 1), in: name),
              let rid = Range(m.range(at: 2), in: name),
              let id = UInt8(name[rid])
        else { return nil }
        return (String(name[stem]) + ".csv", id)
    }

    /// Render a base-station log into the CSV cache: the combined CSV under
    /// the usual name and, when the log holds more than one rocket, one CSV
    /// per rocket ID beside it. A single-rocket log gets no split — it would
    /// be the combined file again. Splits left by an earlier rendering of
    /// the same log are removed first, so a re-download cannot leave a rocket
    /// that is no longer in it. Returns the combined CSV.
    @discardableResult
    func cacheBaseStationLogCSVs(bytes: [UInt8], binaryFilename: String) throws -> URL {
        let (combined, byRocket) = try BSLogCSVGenerator.writeCSVs(bytes)
        let combinedName = csvName(for: binaryFilename)
        let combinedURL = csvCacheURL.appendingPathComponent(combinedName)
        try combined.write(to: combinedURL, atomically: true, encoding: .utf8)

        // The numbers are an extra: a log without them is still a log.
        _ = try? writeRadioSummary(bytes: bytes, combinedCSV: combinedName)
        removeBaseStationSplits(ofCombined: combinedName)
        if byRocket.count > 1 {
            for (rid, csv) in byRocket {
                let url = csvCacheURL.appendingPathComponent(
                    Self.bsRocketCSVName(combined: combinedName, rocketID: rid))
                try csv.write(to: url, atomically: true, encoding: .utf8)
            }
        }
        return combinedURL
    }

    /// The flights heard in a base station's log, beside its CSV: the summary
    /// that its per-rocket CSVs read too.
    private func writeRadioSummary(bytes: [UInt8], combinedCSV: String) throws -> URL {
        let url = csvCacheURL.appendingPathComponent(String(combinedCSV.dropLast(4)) + ".json")
        let encoder = JSONEncoder()
        encoder.outputFormatting = [.prettyPrinted, .sortedKeys]
        let flights = RadioFlights.find(in: try BSLogCSVGenerator.parse(bytes).0)
        try encoder.encode(RadioFlights.Summary(flights: flights)).write(to: url, options: .atomic)
        return url
    }

    /// Work the summary of an older download out again from its log, for the
    /// numbers it was saved without. What the summary says about where the
    /// flight came from stays: the log doesn't know all of it. Reads the whole
    /// log, so call it off the main thread. False when it can't be read.
    func refreshSummary(of flight: CachedFlight) -> Bool {
        guard flight.needsNewSummary, let binary = flight.binaryURL else { return false }
        if flight.type == .loraLog {
            guard let bytes = try? Data(contentsOf: binary) else { return false }
            let combined = Self.bsRocketSplit(of: flight.name)?.combined ?? flight.name
            return (try? writeRadioSummary(bytes: [UInt8](bytes), combinedCSV: combined)) != nil
        }
        let generator = CSVGenerator()
        guard var summary = try? generator.summary(of: binary) else { return false }
        if let source = flight.source { summary.source = source }
        // Beside the CSV, whose name the list went by.
        let stem = flight.name.hasSuffix(".bin.csv") ? flight.name.dropLast(8) : flight.name.dropLast(4)
        let url = csvCacheURL.appendingPathComponent(stem + ".json")
        // Reading the log takes seconds, and a base station log may have been
        // put on the flight or taken off meanwhile: what the file says now.
        summaryLock.lock()
        defer { summaryLock.unlock() }
        let decided = Self.baseLogs(inSummaryAt: url)
        if !decided.isEmpty { summary.base_logs = decided }
        return (try? generator.writeSummary(summary, to: url)) != nil
    }

    /// Held while a flight's summary is read, changed and written again.
    private let summaryLock = NSLock()

    private static func baseLogs(inSummaryAt url: URL) -> FlightBaseLogs {
        FlightFigures.object(at: url).map { FlightBaseLogs(json: $0["base_logs"] as? [String: Any] ?? [:]) }
            ?? FlightBaseLogs()
    }

    /// #2210: a base station log's summary from before the app kept what
    /// puts a log on a flight is worked out again from its log. They are
    /// small, so every one is done at once; a rocket's own summary waits for
    /// its page (a rocket's log takes seconds to read). Reads the logs, so
    /// call it off the main thread. True when a summary changed.
    @discardableResult
    func refreshBaseLogSummaries() -> Bool {
        var changed = false
        for log in listCachedFlights() where log.type == .loraLog && log.bsLogRocketID == nil && log.needsNewSummary {
            if refreshSummary(of: log) { changed = true }
        }
        return changed
    }

    /// #2210: put a base station log on a flight by hand, or take it off.
    /// Kept in the flight's summary file (`base_logs`), which is made if the
    /// flight has none. False when it could not be written.
    @discardableResult
    func setBaseLog(_ logName: String, on: Bool, for flight: CachedFlight) -> Bool {
        guard flight.type == .rocket else { return false }
        let stem = flight.name.hasSuffix(".bin.csv") ? flight.name.dropLast(8) : flight.name.dropLast(4)
        let url = flight.summaryURL ?? csvCacheURL.appendingPathComponent(stem + ".json")
        summaryLock.lock()
        defer { summaryLock.unlock() }
        // From the file, not from `flight`: the page may have had it from
        // before the last change.
        let decided = Self.baseLogs(inSummaryAt: url).with(logName, on: on)
        let old = try? Data(contentsOf: url)
        // Through the summary's own type, which writes it as it was. One this
        // build cannot read whole (#1077) keeps every key it has.
        if let old, var summary = try? JSONDecoder().decode(FlightSummary.self, from: old) {
            summary.base_logs = decided
            return (try? CSVGenerator().writeSummary(summary, to: url)) != nil
        }
        var object = old.flatMap { try? JSONSerialization.jsonObject(with: $0) } as? [String: Any] ?? [:]
        object["base_logs"] = ["added": decided.added, "removed": decided.removed]
        guard let data = try? JSONSerialization.data(withJSONObject: object, options: [.prettyPrinted, .sortedKeys])
        else { return false }
        return (try? data.write(to: url, options: .atomic)) != nil
    }

    /// #2210: what a person decided about the base station logs of the flight
    /// saved under `binaryFilename`, so a new download of it keeps them.
    func baseLogDecisions(for binaryFilename: String) -> FlightBaseLogs? {
        getCachedSummary(for: binaryFilename).flatMap(FlightFigures.read).map(\.baseLogs).flatMap { $0.isEmpty ? nil : $0 }
    }

    /// The name `listCachedFlights` has a saved copy under, from its cached name
    /// (`cachedName(for:unitID:)`): its CSV's.
    func listName(of cachedName: String) -> String {
        getCachedCSV(for: cachedName)?.lastPathComponent ?? getCachedDirectCSV(cachedName)?.lastPathComponent ?? ""
    }

    /// A saved flight by its name in the list.
    func savedFlight(named name: String) -> CachedFlight? {
        listCachedFlights().first { $0.name == name }
    }

    private func removeBaseStationSplits(ofCombined combinedName: String) {
        let names = (try? FileManager.default.contentsOfDirectory(atPath: csvCacheURL.path)) ?? []
        for name in names where Self.bsRocketSplit(of: name)?.combined == combinedName {
            try? FileManager.default.removeItem(at: csvCacheURL.appendingPathComponent(name))
        }
    }

    // MARK: - Direct CSV Caching (for base station LoRa logs that are already CSV)

    /// Cache a CSV file under its original filename (no .csv suffix appended),
    /// by moving it to the cache directory
    /// - Parameters:
    ///   - sourceURL: URL of the CSV file to cache
    ///   - filename: Original filename (e.g., "lora_001.csv")
    /// - Returns: URL of the cached file
    /// - Throws: File system errors
    func cacheDirectCSV(at sourceURL: URL, filename: String) throws -> URL {
        let destURL = csvCacheURL.appendingPathComponent(filename)
        try move(sourceURL, to: destURL)
        return destURL
    }

    /// Get cached direct CSV file URL
    /// - Parameter filename: Original filename (e.g., "lora_001.csv")
    /// - Returns: URL of cached file if it exists, nil otherwise
    func getCachedDirectCSV(_ filename: String) -> URL? {
        let url = csvCacheURL.appendingPathComponent(filename)
        return FileManager.default.fileExists(atPath: url.path) ? url : nil
    }

    /// Check if a direct CSV file is cached
    /// - Parameter filename: Original filename (e.g., "lora_001.csv")
    /// - Returns: True if cached
    func isDirectCSVCached(_ filename: String) -> Bool {
        return getCachedDirectCSV(filename) != nil
    }

    /// #854 item 2: a direct CSV is transferred byte-for-byte, so "cached"
    /// means present AT THE SIZE THE BOARD ADVERTISES. Existence alone let a
    /// short transfer render as complete until the cache was cleared.
    func isDirectCSVCached(_ filename: String, expectedSize: UInt32) -> Bool {
        guard let url = getCachedDirectCSV(filename) else { return false }
        let attrs = try? FileManager.default.attributesOfItem(atPath: url.path)
        let cachedSize = (attrs?[.size] as? UInt64) ?? 0
        return cachedSize == UInt64(expectedSize)
    }

    // MARK: - Flight Caching Status

    /// Everything saved: flights and logs, their CSVs and their summaries.
    var savedFiles: [URL] {
        [binaryCacheURL, csvCacheURL].flatMap {
            (try? FileManager.default.contentsOfDirectory(
                at: $0, includingPropertiesForKeys: [.isRegularFileKey, .fileSizeKey])) ?? []
        }
    }

    /// Whether the flight that a CSV or a summary was made from is saved.
    func hasFlight(of rendering: URL) -> Bool {
        getCachedBinary(for: rendering.deletingPathExtension().lastPathComponent + ".bin") != nil
    }

    /// Check if a flight is fully cached (both binary and CSV exist)
    /// - Parameter filename: Name of the binary file
    /// - Returns: True if both binary and CSV are cached
    func isFlightCached(_ filename: String) -> Bool {
        return getCachedBinary(for: filename) != nil &&
               getCachedCSV(for: filename) != nil
    }

    /// Check if a flight is cached AND matches the device-reported file size.
    /// Legacy firmware reuses sequential names (rocket_data_000.bin), so a
    /// filename match alone is not enough — the size must also match to
    /// distinguish a new flight from a previously downloaded one.
    func isFlightCached(_ filename: String, expectedSize: UInt32) -> Bool {
        guard let binaryURL = getCachedBinary(for: filename),
              getCachedCSV(for: filename) != nil else {
            return false
        }
        let attrs = try? FileManager.default.attributesOfItem(atPath: binaryURL.path)
        let cachedSize = (attrs?[.size] as? UInt64) ?? 0
        return Self.cachedSizeSatisfiesListing(cachedSize: cachedSize, listedSize: expectedSize,
                                               shortRecord: shortDownloadRecord(for: filename))
    }

    // MARK: - Board-confirmed short downloads

    private static let shortDownloadsKey = "FileCache.shortDownloads"

    /// A download the board itself ended (EOF, its byte count matching what
    /// arrived) short of the size it listed — out-computer firmware before the
    /// byte-exact stream left out stored bytes that were not part of a whole
    /// log frame. BLEDevice keeps such a file; this remembers the two sizes so
    /// the row reads as downloaded for THAT listing, instead of offering the
    /// same short download forever. A different listing (a new flight reusing
    /// the name) does not match the record.
    func recordShortDownload(_ filename: String, listedSize: UInt32, receivedSize: UInt32) {
        var all = UserDefaults.standard.dictionary(forKey: Self.shortDownloadsKey) as? [String: [Int]] ?? [:]
        all[filename] = [Int(listedSize), Int(receivedSize)]
        UserDefaults.standard.set(all, forKey: Self.shortDownloadsKey)
    }

    func shortDownloadRecord(for filename: String) -> (listed: UInt32, received: UInt32)? {
        guard let all = UserDefaults.standard.dictionary(forKey: Self.shortDownloadsKey) as? [String: [Int]],
              let r = all[filename], r.count == 2, r[0] >= 0, r[1] >= 0 else { return nil }
        return (UInt32(r[0]), UInt32(r[1]))
    }

    /// The cached binary counts as this listing's file when it is the listed
    /// size, or when the board confirmed a short download of exactly this
    /// listing and the cached file is what it sent.
    static func cachedSizeSatisfiesListing(cachedSize: UInt64, listedSize: UInt32,
                                           shortRecord: (listed: UInt32, received: UInt32)?) -> Bool {
        if cachedSize == UInt64(listedSize) { return true }
        guard let r = shortRecord else { return false }
        return r.listed == listedSize && UInt64(r.received) == cachedSize
    }

    /// Clear all cached CSV files
    func clearAllCache() {
        guard let fileURLs = try? FileManager.default.contentsOfDirectory(
            at: csvCacheURL,
            includingPropertiesForKeys: nil
        ) else {
            return
        }

        for fileURL in fileURLs {
            try? FileManager.default.removeItem(at: fileURL)
        }
    }

    /// Get total size of all cached CSV files in bytes
    func getCacheSize() -> Int64 {
        guard let fileURLs = try? FileManager.default.contentsOfDirectory(
            at: csvCacheURL,
            includingPropertiesForKeys: [.fileSizeKey]
        ) else {
            return 0
        }

        var totalSize: Int64 = 0
        for fileURL in fileURLs {
            guard let resourceValues = try? fileURL.resourceValues(forKeys: [.fileSizeKey]),
                  let fileSize = resourceValues.fileSize else {
                continue
            }
            totalSize += Int64(fileSize)
        }

        return totalSize
    }

    /// Get number of cached CSV files
    func getCachedFileCount() -> Int {
        guard let fileURLs = try? FileManager.default.contentsOfDirectory(
            at: csvCacheURL,
            includingPropertiesForKeys: nil
        ) else {
            return 0
        }

        return fileURLs.count
    }

    // MARK: - Delete Cached Flight

    /// #2210: delete saved flights, each with the base station logs on it
    /// that are then on no other flight. A log two flights share goes with
    /// the last of them.
    func deleteSavedFlights(_ flights: [CachedFlight]) {
        // As the phone has them now: a log taken off a flight on its page a
        // moment ago is no longer that flight's to take along.
        let names = Set(flights.map(\.name))
        let on = listCachedFlights().filter { names.contains($0.name) }.flatMap(\.baseLogs)
        flights.forEach(deleteCachedFlight)
        // A log goes, its rockets' CSVs with it, when nothing left on the
        // phone is of it. Else only the CSV of the rocket whose flight went,
        // unless another flight of that rocket still opens it (a rocket that
        // flew twice while one log ran).
        on.map(\.log).filter { $0.goes(with: names) }.forEach(deleteCachedFlight)
        on.compactMap(\.split).filter { $0.goes(with: names) }.forEach(deleteCachedFlight)
    }

    /// How many of a flight's base station logs deleting it takes along:
    /// those on no other flight.
    static func logsGoing(with flights: [CachedFlight]) -> Int {
        let going = Set(flights.map(\.name))
        var logs: [String: Bool] = [:]
        for flight in flights {
            for on in flight.baseLogs { logs[on.log.name] = on.log.goes(with: going) }
        }
        return logs.values.filter { $0 }.count
    }

    /// Delete all cached files for a given flight (CSV + binary + summary if present)
    func deleteCachedFlight(_ flight: CachedFlight) {
        // Remove CSV file
        try? FileManager.default.removeItem(at: flight.csvURL)

        // One rocket's CSV of a shared base-station log: the .bin (and the
        // combined CSV) belong to every rocket in it — leave them.
        if flight.bsLogRocketID != nil { return }
        // The combined log takes its per-rocket CSVs with it.
        if flight.type == .loraLog {
            removeBaseStationSplits(ofCombined: flight.name)
        }

        // Remove binary file if present (rocket flights, and base-station logs)
        if let binaryURL = flight.binaryURL {
            try? FileManager.default.removeItem(at: binaryURL)
        }

        // Remove summary file if present
        if let summaryURL = flight.summaryURL {
            try? FileManager.default.removeItem(at: summaryURL)
        }
    }

    // MARK: - List All Cached Flights

    /// Enumerate cached CSV files and return structured results for the Flight Logs page
    func listCachedFlights() -> [CachedFlight] {
        guard let csvFiles = try? FileManager.default.contentsOfDirectory(
            at: csvCacheURL,
            includingPropertiesForKeys: [.fileSizeKey, .contentModificationDateKey]
        ) else {
            return []
        }

        var results: [CachedFlight] = []

        for csvURL in csvFiles {
            let filename = csvURL.lastPathComponent

            // Skip summary JSON files — they are associated with flights, not standalone
            if filename.hasSuffix(".json") { continue }

            // Determine type by filename pattern
            let type: CachedFlightType
            var binaryURL: URL? = nil
            var summaryURL: URL? = nil
            var split: (combined: String, rocketID: UInt8)? = nil

            if filename.hasPrefix("flight_") && (filename.hasSuffix(".csv") || filename.hasSuffix(".bin.csv")) && !filename.hasPrefix("lora_") {
                type = .rocket
                // Check for matching binary file
                let binName: String
                let baseName: String
                if filename.hasSuffix(".bin.csv") {
                    binName = String(filename.dropLast(4)) // legacy: "flight_xxx.bin.csv" → "flight_xxx.bin"
                    baseName = String(filename.dropLast(8)) // "flight_xxx"
                } else {
                    binName = String(filename.dropLast(4)) + ".bin" // new: "flight_xxx.csv" → "flight_xxx.bin"
                    baseName = String(filename.dropLast(4)) // "flight_xxx"
                }
                let binURL = binaryCacheURL.appendingPathComponent(binName)
                if FileManager.default.fileExists(atPath: binURL.path) {
                    binaryURL = binURL
                }
                // Check for matching summary JSON file
                let jsonURL = csvCacheURL.appendingPathComponent(baseName + ".json")
                if FileManager.default.fileExists(atPath: jsonURL.path) {
                    summaryURL = jsonURL
                }
            } else if filename.hasPrefix("lora_") && filename.hasSuffix(".csv") {
                type = .loraLog
                // #850: base-station logs are binary now and the CSV beside
                // them is a rendering. Associate the raw .bin so it rides the
                // Share sheet — the post-flight tools read the binary directly,
                // the same way they read the rocket computer's log, and a CSV
                // cannot be converted back into one. A per-rocket CSV shares
                // the combined log's .bin.
                split = Self.bsRocketSplit(of: filename)
                let combined = split?.combined ?? filename
                let binURL = binaryCacheURL
                    .appendingPathComponent(String(combined.dropLast(4)) + ".bin")
                if FileManager.default.fileExists(atPath: binURL.path) {
                    binaryURL = binURL
                }
                let jsonURL = csvCacheURL.appendingPathComponent(String(combined.dropLast(4)) + ".json")
                if FileManager.default.fileExists(atPath: jsonURL.path) {
                    summaryURL = jsonURL
                }
            } else {
                // Unknown file pattern — skip
                continue
            }

            // Get file attributes. #1091 item 1: the displayed size is the
            // .bin's — what came off the board — falling back to the CSV
            // only when the binary is gone, matching Android's
            // FlightCache.listSavedFlights. It used to be the CSV rendering,
            // 5-8x larger, so the same flight read as a different size on
            // each phone.
            let resourceValues = try? csvURL.resourceValues(forKeys: [.fileSizeKey, .contentModificationDateKey])
            // A per-rocket CSV shows its own size: the shared .bin's would
            // read as if each rocket had the whole log.
            let binSize = split == nil
                ? binaryURL.flatMap { try? $0.resourceValues(forKeys: [.fileSizeKey]).fileSize }
                : nil
            let size = UInt64(binSize ?? resourceValues?.fileSize ?? 0)
            let modDate = resourceValues?.contentModificationDate

            // #1077: each key on its own. The nested `settings` block has grown
            // fields over time, and a sidecar written before a field existed
            // used to take the whole decode down with it, so every flight
            // cached between 2026-05-22 and 07-27 showed no numbers.
            let identity = summaryURL
                .flatMap { try? Data(contentsOf: $0) }
                .flatMap { try? JSONDecoder().decode(FlightSummaryIdentity.self, from: $0) }

            let summary = summaryURL.flatMap(FlightFigures.object)
            results.append(CachedFlight(
                name: filename,
                type: type,
                csvURL: csvURL,
                binaryURL: binaryURL,
                summaryURL: summaryURL,
                size: size,
                modificationDate: modDate,
                figures: type == .rocket ? summary.map { FlightFigures(json: $0) } ?? FlightFigures() : FlightFigures(),
                radioFlights: type == .loraLog
                    ? summary.flatMap(FlightFigures.radio)?
                        .filter { flight in split.map { Int($0.rocketID) == flight.rocketID } ?? true }
                    : nil,
                bsLogRocketID: split?.rocketID,
                source: identity?.source,
                fcBoard: identity?.settings?.board,
                radioVersion: type == .loraLog ? (summary?["summary_version"] as? NSNumber)?.intValue : nil
            ))
        }
        Self.putLogsOnFlights(&results)

        // The newest flight first; one whose name has no date goes by its
        // download. Each base-station log's per-rocket CSVs come right under
        // it in rocket order (they are written a moment after the combined
        // one, so their own dates would put them above it).
        let dates = Dictionary(results.map { ($0.name, $0.flightDate ?? $0.modificationDate ?? .distantPast) },
                               uniquingKeysWith: { a, _ in a })
        func group(_ f: CachedFlight) -> (Date, String, Int) {
            guard let rid = f.bsLogRocketID,
                  let combined = Self.bsRocketSplit(of: f.name)?.combined
            else { return (dates[f.name] ?? .distantPast, f.name, -1) }
            return (dates[combined] ?? dates[f.name] ?? .distantPast, combined, Int(rid))
        }
        results.sort { a, b in
            let (da, ga, ra) = group(a), (db, gb, rb) = group(b)
            if da != db { return da > db }
            if ga != gb { return ga < gb }
            return ra < rb
        }

        return results
    }

    /// #2210: which base station log is of which rocket flight, from the
    /// summaries alone (FlightPairing). Each flight gets its logs, and each
    /// log the flights it is on. Of a log that holds several rockets, each
    /// rocket's CSV goes with that rocket's flights, whose page opens it.
    static func putLogsOnFlights(_ flights: inout [CachedFlight]) {
        let logs = flights.filter { $0.type == .loraLog && $0.bsLogRocketID == nil }
        guard !logs.isEmpty else { return }
        let rockets = flights.filter { $0.type == .rocket }
        let pairs = FlightPairing.pair(
            rockets: rockets.map(\.pairingFacts),
            heard: logs.flatMap(\.heardFacts),
            logs: logs.map(\.logName))
        guard !pairs.links.isEmpty || !pairs.refusals.isEmpty else { return }

        let logsByName = Dictionary(logs.map { ($0.logName, $0) }, uniquingKeysWith: { a, _ in a })
        /// The flight in the log that a link is of; nil where the app cannot tell.
        func heard(_ link: FlightPairing.Link) -> FlightFigures? {
            guard let index = link.index, let flights = logsByName[link.log]?.radioFlights,
                  flights.indices.contains(index) else { return nil }
            return flights[index]
        }
        // One rocket's CSV of a log, by the log and the rocket. It goes with
        // that rocket's flights: the flight heard, else the flight's own rocket.
        struct Part: Hashable { let log: String; let rocket: Int }
        func part(_ link: FlightPairing.Link, of flight: CachedFlight) -> Part? {
            (heard(link)?.rocketID ?? flight.pairingFacts.rocketID).map { Part(log: link.log, rocket: $0) }
        }
        var parts: [Part: CachedFlight] = [:]
        for flight in flights where flight.type == .loraLog {
            if let rocket = flight.bsLogRocketID { parts[Part(log: flight.logName, rocket: Int(rocket))] = flight }
        }
        for rocket in rockets {
            for link in pairs.links[rocket.name] ?? [] {
                if let part = part(link, of: rocket) { parts[part]?.onFlights.append(rocket.name) }
            }
        }
        var whole: [String: CachedFlight] = [:]
        for var log in logs {
            log.onFlights = pairs.flights(of: log.logName)
            log.listedParts = parts.filter { $0.key.log == log.logName && $0.value.onFlights.isEmpty }
                .map(\.value.name).sorted()
            whole[log.logName] = log
        }

        for i in flights.indices {
            let flight = flights[i]
            switch flight.type {
            case .rocket:
                var seen: Set<String> = []
                flights[i].baseLogs = (pairs.links[flight.name] ?? []).compactMap { link in
                    guard seen.insert(link.log).inserted, let log = whole[link.log] else { return nil }
                    return BaseLogOnFlight(log: log, basis: link.basis, heard: heard(link),
                                           split: part(link, of: flight).flatMap { parts[$0] })
                }
                flights[i].refusedBaseLogs = (pairs.refusals[flight.name] ?? []).compactMap { refusal in
                    whole[refusal.log].map { RefusedBaseLog(log: $0, why: refusal.why) }
                }
            case .loraLog:
                if let rocket = flight.bsLogRocketID {
                    // Another rocket's CSV, with no flight of its own here, stays an entry.
                    flights[i].onFlights = parts[Part(log: flight.logName, rocket: Int(rocket))]?.onFlights ?? []
                } else if let log = whole[flight.logName] {
                    flights[i].onFlights = log.onFlights
                    flights[i].listedParts = log.listedParts
                }
            }
        }
    }
}
