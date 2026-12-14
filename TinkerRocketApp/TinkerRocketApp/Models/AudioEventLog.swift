//
//  AudioEventLog.swift
//  TinkerRocketApp
//
//  A short record of what happened to the app's audio session, kept on disk
//  so an orange speaker icon can be traced after the fact (#2052).
//
//  The speaker turns orange when iOS interrupts the session and never says
//  the interruption is over.  Nothing recorded why, so nobody could say what
//  the phone was doing just before.  This keeps the last few hundred events:
//  interruptions and their reason, audio route changes, the session turning
//  on or off, the app going to the background and coming back, and which
//  base station the callouts follow.
//
//  Events are rare (a handful per session), so every one rewrites the file.
//  Read it off a phone with:
//    xcrun devicectl device copy from --device <udid> \
//      --domain-type appDataContainer --domain-identifier <bundle id> \
//      --source "Library/Application Support/AudioEvents.log" --destination <file>
//

import Foundation
import UIKit
import os

final class AudioEventLog {

    /// The app's own record.  Tests build their own on a scratch file.
    static let shared = AudioEventLog(url: AudioEventLog.defaultURL)

    /// Lines kept.  A trip to the background and back is four lines, so
    /// this holds a long bench day.
    static let capacity = 600

    static var defaultURL: URL {
        FileManager.default.urls(for: .applicationSupportDirectory, in: .userDomainMask)[0]
            .appendingPathComponent("AudioEvents.log")
    }

    private(set) var lines: [String] = []

    private let url: URL?
    private let now: () -> Date
    private let appState: () -> String

    /// The last event's text and how many times in a row it has come, so a
    /// burst of identical events (a route change storm) takes one line, not
    /// the whole record.
    private var lastEvent: String?
    private var lastStamp = ""
    private var repeats = 1

    private static let logger = Logger(
        subsystem: Bundle.main.bundleIdentifier ?? "TinkerRocket", category: "Audio")

    private static let stamp: DateFormatter = {
        let f = DateFormatter()
        f.locale = Locale(identifier: "en_US_POSIX")
        f.dateFormat = "yyyy-MM-dd HH:mm:ss.SSS"
        return f
    }()

    init(url: URL?,
         now: @escaping () -> Date = Date.init,
         appState: (() -> String)? = nil) {
        self.url = url
        self.now = now
        self.appState = appState ?? { AudioEventLog.liveAppState() }
        if let url, let text = try? String(contentsOf: url, encoding: .utf8) {
            lines = text.split(separator: "\n", omittingEmptySubsequences: true)
                .suffix(Self.capacity).map(String.init)
        }
    }

    nonisolated deinit {}

    /// Add one event.  The line carries the time and where the app was.
    func record(_ event: String) {
        let state = appState()
        let keyed = "[\(state)] \(event)"
        if keyed == lastEvent, !lines.isEmpty {
            repeats += 1
            lines[lines.count - 1] = "\(lastStamp) \(keyed) (x\(repeats))"
        } else {
            lastEvent = keyed
            lastStamp = Self.stamp.string(from: now())
            repeats = 1
            lines.append("\(lastStamp) \(keyed)")
            if lines.count > Self.capacity {
                lines.removeFirst(lines.count - Self.capacity)
            }
        }
        // The system log too, so Console.app on a Mac shows it live.
        Self.logger.notice("\(keyed, privacy: .public)")
        print("[Audio] \(keyed)")
        save()
    }

    private func save() {
        guard let url else { return }
        try? FileManager.default.createDirectory(
            at: url.deletingLastPathComponent(), withIntermediateDirectories: true)
        try? (lines.joined(separator: "\n") + "\n")
            .write(to: url, atomically: true, encoding: .utf8)
    }

    /// Where the app is right now, in the record's words.
    static func liveAppState() -> String {
        switch UIApplication.shared.applicationState {
        case .active: return "front"
        case .inactive: return "inactive"
        case .background: return "background"
        @unknown default: return "unknown"
        }
    }
}

/// Names for the numbers iOS sends with audio notifications.  By number, not
/// by the SDK's enum cases: one case is deprecated and others are newer than
/// the oldest iOS the app runs on, and the number is what matters in a log.
enum AudioEventText {

    /// `AVAudioSessionInterruptionReasonKey`.
    static func interruptionReason(_ raw: UInt?) -> String {
        switch raw {
        case nil: return "not given"
        case 0: return "another audio session"
        case 1: return "app was suspended"
        case 2: return "built-in mic muted"
        case 3: return "scene was backgrounded"
        case 4: return "route disconnected"
        case let n?: return "reason \(n)"
        }
    }

    /// `AVAudioSessionRouteChangeReasonKey`.
    static func routeChangeReason(_ raw: UInt?) -> String {
        switch raw {
        case nil: return "not given"
        case 0: return "unknown"
        case 1: return "new device available"
        case 2: return "old device unavailable"
        case 3: return "category change"
        case 4: return "override"
        case 6: return "wake from sleep"
        case 7: return "no suitable route for category"
        case 8: return "route configuration change"
        case let n?: return "reason \(n)"
        }
    }
}
