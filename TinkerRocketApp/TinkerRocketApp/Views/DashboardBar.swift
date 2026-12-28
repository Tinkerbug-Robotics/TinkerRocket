//
//  DashboardBar.swift
//  TinkerRocketApp
//
//  The top of the connected dashboard: ✕ and units, then the screens and
//  switches of the board. Its own and not the navigation bar's: iOS folds the
//  icons there into one "…" as soon as they do not fit, the gear with them, at
//  a width that changes with the iOS version and the phone's text size, and its
//  "…" opens nothing (user, 2026-12-28, iOS 27). Android twin: ConnectedTopBar.kt.
//

import SwiftUI

struct DashboardBar: View {
    @ObservedObject var fleet: BLEFleet
    @ObservedObject var flightAnnouncer: FlightAnnouncer
    @ObservedObject var locationManager: LocationManager
    @Binding var activeSheet: DashboardSheet?
    @Binding var askingToDisconnect: Bool
    @EnvironmentObject private var profileStore: RocketProfileStore

    static let height: CGFloat = 44
    private static let gap: CGFloat = 8

    /// The width of each of `icons` icons in a bar `width` wide: they always all
    /// fit, each giving a little on a narrow phone.
    static func slot(icons: Int, width: CGFloat) -> CGFloat {
        min(48, max(0, width - gap) / CGFloat(max(1, icons)))
    }

    var body: some View {
        // The board whose files and settings these are (#390): the foreground
        // base station when one is connected, else the board on screen.
        let device = fleet.toolbarDevice
        GeometryReader { bar in
            let slot = Self.slot(icons: device?.isBaseStation == true ? 7 : 8, width: bar.size.width)
            HStack(spacing: 0) {
                HStack(spacing: 0) {
                    // Not an arrow, which reads as "back": this drops the link
                    // on screen, so it asks first.
                    Button { askingToDisconnect = true } label: { icon(Image(systemName: "xmark"), slot) }
                        .accessibilityLabel("Disconnect")
                    UnitsMenu { icon($0, slot) }
                }
                .modifier(BarPlate())
                Spacer(minLength: 0)
                if let device {
                    HStack(spacing: 0) { screens(of: device, slot) }.modifier(BarPlate())
                }
            }
        }
        .frame(height: Self.height)
        .foregroundColor(.primary)
        // Larger, an icon is wider than its share of the narrowest phone.
        .dynamicTypeSize(...DynamicTypeSize.xxxLarge)
        .padding(.horizontal, 16)
        .padding(.vertical, 4)
    }

    @ViewBuilder
    private func screens(of device: BLEDevice, _ slot: CGFloat) -> some View {
        // Pick the rocket the board flies in, or edit the rockets (#132). A base
        // station flies in none.
        if !device.isBaseStation {
            NavigationLink(destination: RocketProfileView(device: device)) {
                Image("RocketIcon")
                    .resizable()
                    .renderingMode(.template)
                    .aspectRatio(contentMode: .fit)
                    .frame(width: 22, height: 22)
                    .frame(width: slot, height: Self.height)
                    .contentShape(Rectangle())
            }
            .accessibilityLabel("Rockets")
        }
        // The flights stored on the board.
        NavigationLink(destination: FileManagerView(device: device)) { icon(Image(systemName: "book.fill"), slot) }
            .accessibilityLabel("Files")
        NavigationLink(destination: MapView(device: device, locationManager: locationManager,
                                            landingPredictor: fleet.landingPredictor, fleet: fleet,
                                            landingLog: fleet.landingLog)) {
            icon(Image(systemName: "map.fill"), slot)
        }
        .accessibilityLabel("Map")
        // For the rocket this page is about (user, 2026-12-27): the front page's
        // button is out of reach while connected.
        Button { activeSheet = .driftCast(rocket: fleet.driftPredictionRocket(in: profileStore)) } label: {
            icon(Image(systemName: "wind"), slot)
        }
        .accessibilityLabel(DriftPredictionView.title)
        Button { flightAnnouncer.isEnabled.toggle() } label: {
            icon(Image(systemName: flightAnnouncer.isEnabled ? "speaker.wave.2.fill" : "speaker.slash"), slot)
                .foregroundColor(voiceColor)
        }
        .simultaneousGesture(LongPressGesture().onEnded { _ in flightAnnouncer.testVoice() })
        .accessibilityLabel(flightAnnouncer.isEnabled ? "Voice on" : "Voice off")
        Button { activeSheet = .settings(device) } label: { icon(Image(systemName: "gearshape"), slot) }
            .accessibilityLabel("Settings")
    }

    private func icon(_ image: Image, _ slot: CGFloat) -> some View {
        image.imageScale(.large).frame(width: slot, height: Self.height).contentShape(Rectangle())
    }

    /// Whether voice is alive, at a glance before launch: gray = off, green =
    /// audio session active, orange = not active (probably interrupted), red =
    /// the last session call failed.
    private var voiceColor: Color {
        guard flightAnnouncer.isEnabled else { return .gray }
        if flightAnnouncer.lastSessionError != nil { return .red }
        return flightAnnouncer.audioSessionActive ? .green : .orange
    }
}

/// As the system draws the icons of a navigation bar.
private struct BarPlate: ViewModifier {
    func body(content: Content) -> some View {
        if #available(iOS 26.0, *) {
            content.glassEffect(.regular, in: Capsule())
        } else {
            content.background(Color(.secondarySystemBackground), in: Capsule())
        }
    }
}

/// App-wide display-unit picker (#160), on the front page and on the connected
/// dashboard; the choice is global.
struct UnitsMenu<Label: View>: View {
    @ViewBuilder let label: (Image) -> Label
    @AppStorage("unitSystem") private var unitSystem: UnitSystem = .imperial

    var body: some View {
        Menu {
            Picker("Display Units", selection: $unitSystem) {
                ForEach(UnitSystem.allCases) { Text($0.label).tag($0) }
            }
        } label: {
            label(Image(systemName: "ruler"))
        }
        .accessibilityLabel("Display Units")
    }
}

extension UnitsMenu where Label == Image {
    init() { self.init { $0 } }
}
