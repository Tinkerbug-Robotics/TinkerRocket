//
//  FlightFile.swift
//  TinkerRocketApp
//
//  A flight file (.trflight): one flight's logs in one file, to share and to
//  give the analysis page (#2210). Android twin: FlightFile.kt in
//  core/protocol. The reference is Data_Analysis/flight_report/flight_file.py,
//  and all three make the same bytes of the shared cases in
//  tests_cpp/fixtures/app_behavior/flight_file.json: the file a flyer gets
//  back from the page is the one the phone gave it.
//
//  The file is a zip with no compression holding manifest.json, the rocket's
//  log, its summary where there is one, and the logs of the base stations
//  that heard the flight, in that order. The manifest says which file is
//  which, whose flight it is on the radio, and how each base station log came
//  to be on the flight. CSVs are left out: they are made from the logs.
//
//  Nothing in the bytes depends on when or where the file was written: every
//  entry is dated 1980-01-01, the earliest a zip can say.
//

import Foundation
import zlib

nonisolated enum FlightFile {

    static let fileExtension = "trflight"
    /// The exported type in Info.plist.
    static let typeIdentifier = "com.tinkerbug.tinkerrocket.trflight"
    static let format = "tinkerrocket.flight"
    static let version = 1
    static let manifestName = "manifest.json"

    /// A base station log on the flight, and how it came to be there.
    struct BaseLog: Equatable {
        let file: URL
        let basis: FlightPairing.Basis
    }

    /// A flight to put in one file. What the app does not know is nil.
    struct Flight: Equatable {
        var log: URL
        var summary: URL?
        var rocket: String?
        var networkID: Int?
        var rocketID: Int?
        var flightID: Int?
        var baseLogs: [BaseLog] = []

        /// The files in the order they go in, after the manifest.
        var files: [URL] {
            var all: [URL] = [log]
            if let summary { all.append(summary) }
            for base in baseLogs { all.append(base.file) }
            return all
        }
    }

    /// Why a flight cannot go in one file. It is shared as its files then.
    enum Failure: Error, Equatable {
        /// A file's name is not a plain file name.
        case name(String)
        /// Two files with one name.
        case sameName(String)
        case tooLarge
    }

    /// Who wrote the file, for the manifest.
    @MainActor static var madeBy: String { "TinkerRocket iOS " + AppBuildStamp.description }

    /// The flight file's name: the log's, with its own extension.
    static func name(forLog log: URL) -> String {
        log.deletingPathExtension().lastPathComponent + "." + fileExtension
    }

    // MARK: - The manifest

    /// A file name and nothing else: ASCII, no folder, not hidden.
    static func plainName(_ name: String) -> Bool {
        let scalars = name.unicodeScalars
        if scalars.isEmpty || scalars.count > 200 { return false }
        if name.hasPrefix(".") || name == manifestName { return false }
        let barred = "/\\:*?\"<>|".unicodeScalars
        for scalar in scalars {
            if scalar.value < 0x20 || scalar.value >= 0x7F || barred.contains(scalar) { return false }
        }
        return true
    }

    /// A string as the manifest writes it: a quote and a backslash escaped,
    /// control characters as \u00xx, everything else as it is.
    private static func quoted(_ text: String) -> String {
        var out = "\""
        for scalar in text.unicodeScalars {
            if scalar == "\"" {
                out += "\\\""
            } else if scalar == "\\" {
                out += "\\\\"
            } else if scalar.value < 0x20 {
                out += String(format: "\\u%04x", scalar.value)
            } else {
                out.unicodeScalars.append(scalar)
            }
        }
        return out + "\""
    }

    private static func value(_ text: String?) -> String {
        guard let text else { return "null" }
        return quoted(text)
    }

    private static func value(_ number: Int?) -> String {
        guard let number else { return "null" }
        return String(number)
    }

    /// The manifest, written the one way every writer writes it.
    static func manifestText(_ flight: Flight, madeBy: String) -> String {
        var lines: [String] = []
        lines.append("{")
        lines.append("  \"format\": " + quoted(format) + ",")
        lines.append("  \"version\": " + String(version) + ",")
        lines.append("  \"made_by\": " + quoted(madeBy) + ",")
        lines.append("  \"flight\": {")
        lines.append("    \"log\": " + quoted(flight.log.lastPathComponent) + ",")
        lines.append("    \"summary\": " + value(flight.summary?.lastPathComponent) + ",")
        lines.append("    \"rocket\": " + value(flight.rocket) + ",")
        lines.append("    \"network_id\": " + value(flight.networkID) + ",")
        lines.append("    \"rocket_id\": " + value(flight.rocketID) + ",")
        lines.append("    \"flight_id\": " + value(flight.flightID))
        lines.append("  },")
        if flight.baseLogs.isEmpty {
            lines.append("  \"base_logs\": []")
        } else {
            lines.append("  \"base_logs\": [")
            for (index, base) in flight.baseLogs.enumerated() {
                let comma = index + 1 < flight.baseLogs.count ? "," : ""
                let log = quoted(base.file.lastPathComponent)
                let basis = quoted(base.basis.rawValue)
                lines.append("    {\"log\": " + log + ", \"basis\": " + basis + "}" + comma)
            }
            lines.append("  ]")
        }
        lines.append("}")
        return lines.joined(separator: "\n") + "\n"
    }

    // MARK: - The zip

    private static func le16(_ value: Int) -> [UInt8] {
        let low = UInt8(value & 0xFF)
        let high = UInt8((value >> 8) & 0xFF)
        return [low, high]
    }

    private static func le32(_ value: Int) -> [UInt8] {
        var bytes: [UInt8] = []
        for shift in [0, 8, 16, 24] { bytes.append(UInt8((value >> shift) & 0xFF)) }
        return bytes
    }

    // 1980-01-01 00:00:00.
    private static let dosTime = 0
    private static let dosDate = 0x0021

    /// What goes before a file's bytes.
    private static func localHeader(name: [UInt8], crc: Int, size: Int) -> [UInt8] {
        var h: [UInt8] = []
        h += le32(0x0403_4B50)
        h += le16(20)                  // the zip version a reader needs
        h += le16(0)                   // no flags
        h += le16(0)                   // stored
        h += le16(dosTime)
        h += le16(dosDate)
        h += le32(crc)
        h += le32(size)
        h += le32(size)
        h += le16(name.count)
        h += le16(0)                   // nothing extra
        h += name
        return h
    }

    /// A file's line in the list at the end.
    private static func listed(name: [UInt8], crc: Int, size: Int, offset: Int) -> [UInt8] {
        var h: [UInt8] = []
        h += le32(0x0201_4B50)
        h += le16(0x0314)              // made on Unix, zip 2.0
        h += le16(20)
        h += le16(0)
        h += le16(0)
        h += le16(dosTime)
        h += le16(dosDate)
        h += le32(crc)
        h += le32(size)
        h += le32(size)
        h += le16(name.count)
        h += le16(0)                   // nothing extra
        h += le16(0)                   // no comment
        h += le16(0)                   // one file, not a set
        h += le16(0)
        h += le32(0o644 << 16)         // an ordinary file
        h += le32(offset)
        h += name
        return h
    }

    private static func end(count: Int, listSize: Int, listOffset: Int) -> [UInt8] {
        var h: [UInt8] = []
        h += le32(0x0605_4B50)
        h += le16(0)
        h += le16(0)
        h += le16(count)
        h += le16(count)
        h += le32(listSize)
        h += le32(listOffset)
        h += le16(0)                   // no comment
        return h
    }

    private static func checksum(_ data: Data) -> Int {
        let crc = data.withUnsafeBytes { bytes in
            crc32(0, bytes.bindMemory(to: Bytef.self).baseAddress, uInt(bytes.count))
        }
        return Int(UInt32(truncatingIfNeeded: crc))
    }

    /// The names that go in, or why they cannot.
    private static func names(of flight: Flight) throws -> [String] {
        var seen: Set<String> = []
        var names: [String] = []
        for file in flight.files {
            let name = file.lastPathComponent
            guard plainName(name) else { throw Failure.name(name) }
            guard seen.insert(name).inserted else { throw Failure.sameName(name) }
            names.append(name)
        }
        return names
    }

    /// Writes the flight's file at `url`. One log at a time, each read through
    /// the file system and not into memory: a long flight's log is tens of MB.
    /// When it throws after it began the file, the file is removed.
    static func write(_ flight: Flight, madeBy: String, to url: URL) throws {
        let names = try names(of: flight)
        let manifest = Data(manifestText(flight, madeBy: madeBy).utf8)
        FileManager.default.createFile(atPath: url.path, contents: nil)
        let out = try FileHandle(forWritingTo: url)
        do {
            var list: [UInt8] = []
            var offset = 0
            var count = 0
            func add(_ name: String, _ data: Data) throws {
                guard data.count < 0xFFFF_FFFF, offset < 0xFFFF_FFFF, count < 0xFFFE else { throw Failure.tooLarge }
                let crc = checksum(data)
                let raw = Array(name.utf8)
                let header = localHeader(name: raw, crc: crc, size: data.count)
                try out.write(contentsOf: Data(header))
                try out.write(contentsOf: data)
                list += listed(name: raw, crc: crc, size: data.count, offset: offset)
                offset += header.count + data.count
                count += 1
            }
            try add(manifestName, manifest)
            for (name, file) in zip(names, flight.files) {
                try add(name, try Data(contentsOf: file, options: .mappedIfSafe))
            }
            guard offset < 0xFFFF_FFFF else { throw Failure.tooLarge }
            list += end(count: count, listSize: list.count, listOffset: offset)
            try out.write(contentsOf: Data(list))
            try out.close()
        } catch {
            try? out.close()
            try? FileManager.default.removeItem(at: url)
            throw error
        }
    }
}
