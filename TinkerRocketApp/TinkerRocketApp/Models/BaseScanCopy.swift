//
//  BaseScanCopy.swift
//  TinkerRocketApp
//
//  The words the dashboard shows while the base station runs a noise scan
//  ("bscn": its boot scan, or one asked for in Frequency Scan).  The base
//  station hears no rocket while it scans, so the dashboard says it is
//  scanning and that it carries on after the scan, with the seconds left.
//  Android twin: BaseScanCopy.kt, same words.  The two must not diverge.
//

import Foundation

enum BaseScanCopy {
    static let title = "Base station scanning"

    /// The line under the title; nil when no scan runs ("bscn" absent or 0).
    static func detail(secondsLeft: Int?) -> String? {
        guard let s = secondsLeft, s > 0 else { return nil }
        return "Checking the band for radio noise. It carries on after the scan, in about \(s) s."
    }
}
