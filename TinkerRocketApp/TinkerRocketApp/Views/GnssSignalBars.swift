//
//  GnssSignalBars.swift
//  TinkerRocketApp
//
//  The GNSS page's satellites: a row each, strongest first. The bar, along
//  the row's foot, is its C/N0 now (dB-Hz, full at 55), coloured by
//  constellation; behind it, faint, its trace over the last 60 s (the row's
//  width is the minute, its height 15 to 55 dB-Hz). The label and the number
//  say which satellite and how strong, so the colour is never the only cue;
//  beside the label, quieter, its angle above the horizon.
//  Android twin: GnssSignalBars in GnssScreen.
//
//  Colours: the data-viz reference categorical slots in their fixed order,
//  one a constellation (GnssConstellation's order), light and dark each
//  validated against its surface. Four light steps sit under 3:1 against
//  white, which the row's label and number relieve.
//

import SwiftUI
import UIKit

struct GnssSignalBars: View {
    let history: GnssSignalHistory
    /// Seconds, the clock GnssSignalHistory was fed (BLEDevice: since 1970).
    let now: TimeInterval

    static let fullScale: Double = 55
    static let traceFloor: Double = 15
    private let rowHeight: CGFloat = 24
    private let barHeight: CGFloat = 6

    var body: some View {
        VStack(alignment: .leading, spacing: 6) {
            legend
            ForEach(history.rows) { row in
                HStack(spacing: 8) {
                    Text(row.label)
                        .font(.system(.caption, design: .monospaced))
                        .foregroundColor(.primary)
                        .frame(width: 36, alignment: .leading)
                    Text(Self.elevationText(row.elevationDeg))
                        .font(.system(.caption2, design: .monospaced))
                        .foregroundColor(.secondary)
                        .frame(width: 30, alignment: .trailing)
                    GeometryReader { geo in
                        ZStack(alignment: .bottomLeading) {
                            trace(row, size: geo.size, closed: true)
                                .fill(Self.color(row.constellation).opacity(0.14))
                            trace(row, size: geo.size, closed: false)
                                .stroke(Self.color(row.constellation).opacity(0.55), lineWidth: 1.5)
                            if row.cno > 0 {
                                RoundedRectangle(cornerRadius: 3)
                                    .fill(Self.color(row.constellation))
                                    .frame(width: max(4, geo.size.width * Self.fraction(row.cno)), height: barHeight)
                            }
                        }
                        .frame(width: geo.size.width, height: geo.size.height, alignment: .bottomLeading)
                    }
                    .frame(height: rowHeight)
                    Text(row.cno > 0 ? "\(row.cno)" : "–")
                        .font(.system(.caption, design: .monospaced))
                        .foregroundColor(row.cno > 0 ? .primary : .secondary)
                        .frame(width: 24, alignment: .trailing)
                }
                .accessibilityElement(children: .ignore)
                .accessibilityLabel(Self.spoken(row))
            }
        }
    }

    /// The constellations on the page, a swatch and a name each.
    private var legend: some View {
        HStack(spacing: 12) {
            ForEach(history.constellations, id: \.self) { c in
                HStack(spacing: 4) {
                    RoundedRectangle(cornerRadius: 2)
                        .fill(Self.color(c))
                        .frame(width: 10, height: 10)
                    Text(c.name)
                        .font(.caption2)
                        .foregroundColor(.secondary)
                }
            }
        }
        .accessibilityElement(children: .combine)
    }

    /// The minute as a line, or (closed) the area under it down to the
    /// row's foot.
    private func trace(_ row: GnssSignalHistory.Row, size: CGSize, closed: Bool) -> Path {
        Path { p in
            guard let first = row.trace.first, let last = row.trace.last else { return }
            let x0 = size.width * CGFloat(Self.traceX(t: first.t, now: now))
            for (i, s) in row.trace.enumerated() {
                let pt = CGPoint(x: size.width * CGFloat(Self.traceX(t: s.t, now: now)),
                                 y: size.height * CGFloat(1 - Self.traceY(cno: s.cno)))
                i == 0 ? p.move(to: pt) : p.addLine(to: pt)
            }
            if closed {
                p.addLine(to: CGPoint(x: size.width * CGFloat(Self.traceX(t: last.t, now: now)), y: size.height))
                p.addLine(to: CGPoint(x: x0, y: size.height))
                p.closeSubpath()
            }
        }
    }

    /// The bar's length, 0-1 of the track.
    static func fraction(_ cno: Int) -> Double {
        min(1, max(0, Double(cno) / fullScale))
    }

    /// A sample's place across the track: the window's start at 0, now at 1.
    static func traceX(t: TimeInterval, now: TimeInterval) -> Double {
        min(1, max(0, 1 - (now - t) / GnssSignalHistory.window))
    }

    /// A sample's height in the track, 0 at traceFloor (and below), 1 at fullScale.
    static func traceY(cno: Int) -> Double {
        min(1, max(0, (Double(cno) - traceFloor) / (fullScale - traceFloor)))
    }

    /// Its angle above the horizon: "67°", "-3°" below it, "–" not yet known.
    static func elevationText(_ deg: Int?) -> String {
        guard let deg else { return "–" }
        return "\(deg)°"
    }

    static func spoken(_ row: GnssSignalHistory.Row) -> String {
        let who = "\(row.constellation?.name ?? "Satellite") \(row.label.dropFirst())"
        let strength = row.cno > 0 ? "\(who), \(row.cno) dB-Hz" : "\(who), no signal now"
        guard let deg = row.elevationDeg else { return strength }
        return "\(strength), \(deg) degrees above the horizon"
    }

    /// The constellation's colour, light or dark with the screen.
    static func color(_ c: GnssConstellation?) -> Color {
        guard let c else { return Color(.systemGray) }
        let (light, dark): (UInt32, UInt32)
        switch c {
        case .gps:     (light, dark) = (0x257DE0, 0x338CED)
        case .galileo: (light, dark) = (0xF47230, 0xE76624)
        case .beidou:  (light, dark) = (0x00B894, 0x00A888)
        case .glonass: (light, dark) = (0xF2A600, 0xD28E05)
        case .qzss:    (light, dark) = (0xEE7FAC, 0xE24D8B)
        case .sbas:    (light, dark) = (0x008A17, 0x0AAC23)
        case .navic:   (light, dark) = (0x6A4CE2, 0x9887EF)
        }
        return Color(UIColor { trait in
            let v = trait.userInterfaceStyle == .dark ? dark : light
            return UIColor(red: CGFloat((v >> 16) & 0xFF) / 255, green: CGFloat((v >> 8) & 0xFF) / 255,
                           blue: CGFloat(v & 0xFF) / 255, alpha: 1)
        })
    }
}
