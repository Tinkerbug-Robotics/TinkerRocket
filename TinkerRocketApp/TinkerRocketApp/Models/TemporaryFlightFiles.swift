//
//  TemporaryFlightFiles.swift
//  TinkerRocketApp
//
//  The app's working copies of flights: a download on its way to FileCache,
//  the CSV of a conversion, and what a share sheet hands out.
//

import Foundation

/// iOS empties the temporary folder only when it chooses to: one phone still
/// held seven weeks of these copies, 1.8 GB. So each goes as soon as it is
/// saved or shared, and what was left behind goes at the app's next start.
///
/// Every use has a folder of its own, in one that only this launch writes to.
/// Two uses of one flight never share a file, and the clean-up at the start
/// skips this launch's folder, so it can't take a file that is in use.
nonisolated enum TemporaryFlightFiles {

    enum Use: String {
        case download, conversion, share
    }

    private static let prefix = "Flights-"
    private static let thisLaunch = prefix + UUID().uuidString

    /// A new folder for one download, conversion or share.
    static func makeFolder(for use: Use,
                           in temporary: URL = FileManager.default.temporaryDirectory) throws -> URL {
        let folder = temporary.appendingPathComponent(thisLaunch)
            .appendingPathComponent(use.rawValue + "-" + UUID().uuidString)
        try FileManager.default.createDirectory(at: folder, withIntermediateDirectories: true)
        return folder
    }

    /// For when a download or a conversion is over: FileCache has moved its
    /// files out. One that could not be saved is still in the folder, and both
    /// stay.
    static func removeIfEmpty(_ folder: URL) {
        rmdir(folder.path)
    }

    /// Removes the copies that earlier launches left, and versions of the app
    /// from before these folders. Not for the main thread: it reads whole files.
    ///
    /// A copy goes only if its exact bytes are among the saved files. Its name
    /// does not decide: a board's flight_3.bin is saved under a name with the
    /// board's ID in it, and another board can have a flight_3.bin of the same
    /// size. What matches nothing may be the only copy of a flight, and stays.
    static func removeLeftovers(in temporary: URL = FileManager.default.temporaryDirectory,
                                savedIn cache: FileCache = .shared) {
        let saved = Dictionary(grouping: cache.savedFiles, by: fileSize)
        func isSaved(_ file: URL) -> Bool {
            guard let bytes = fileSize(of: file) else { return false }
            return (saved[bytes] ?? []).contains {
                FileManager.default.contentsEqual(atPath: file.path, andPath: $0.path)
            }
        }

        let inTemporary = contents(of: temporary)
        for file in inTemporary where isSaved(file) {
            try? FileManager.default.removeItem(at: file)
        }

        let launches = inTemporary.filter {
            $0.lastPathComponent.hasPrefix(prefix) && $0.lastPathComponent != thisLaunch
        }
        for folder in launches.flatMap(contents) {
            // iOS can end the app while it writes a CSV. That unfinished one
            // goes if the flight it was made from is saved.
            let isConversion = folder.lastPathComponent.hasPrefix(Use.conversion.rawValue)
            // #2210: a flight file is written for a share from the saved logs,
            // so it is no saved file's copy. It goes on the same condition.
            let isShare = folder.lastPathComponent.hasPrefix(Use.share.rawValue)
            func isMadeFromSaved(_ file: URL) -> Bool {
                let isFlightFile = file.pathExtension.lowercased() == FlightFile.fileExtension
                return (isConversion || (isShare && isFlightFile)) && cache.hasFlight(of: file)
            }
            for file in contents(of: folder) where isSaved(file) || isMadeFromSaved(file) {
                try? FileManager.default.removeItem(at: file)
            }
            removeIfEmpty(folder)
        }
        launches.forEach(removeIfEmpty)
    }

    private static func contents(of folder: URL) -> [URL] {
        (try? FileManager.default.contentsOfDirectory(
            at: folder, includingPropertiesForKeys: [.isRegularFileKey, .fileSizeKey])) ?? []
    }

    /// nil for a folder.
    private static func fileSize(of file: URL) -> Int? {
        let values = try? file.resourceValues(forKeys: [.isRegularFileKey, .fileSizeKey])
        return values?.isRegularFile == true ? values?.fileSize : nil
    }
}
