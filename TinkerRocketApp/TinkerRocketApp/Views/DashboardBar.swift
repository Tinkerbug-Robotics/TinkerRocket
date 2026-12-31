//
//  DashboardBar.swift
//  TinkerRocketApp
//
//  The top of the connected dashboard: ✕, then the screens and switches of the
//  rocket on screen, each icon with its name under it. The display units are in
//  Settings while connected (#2157, T07-S10). Its own and not the navigation bar's: iOS folds the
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
    @EnvironmentObject private var syncer: ActiveRocketSyncer
    /// What was tapped of a rocket that is only on the radio.
    @State private var asking: Asked?

    private struct Asked {
        let prompt: RadioOnlyPrompt
        let baseStation: BLEDevice?
    }

    static let height: CGFloat = 44
    private static let gap: CGFloat = 8

    /// The width of each of `icons` icons in a bar `width` wide: they always all
    /// fit, each giving a little on a narrow phone.
    static func slot(icons: Int, width: CGFloat) -> CGFloat {
        min(60, max(0, width - gap) / CGFloat(max(1, icons)))
    }

    var body: some View {
        // The board whose files these are: nil while the rocket on screen is
        // only on the radio.
        let gone = fleet.pageIsFromLostLink
        let board = gone ? nil : fleet.barDevice
        // Pick the rocket the board flies in, or edit the rockets (#132). A base
        // station flies in none.
        let flies = board?.isBaseStation == false
        GeometryReader { bar in
            let slot = Self.slot(icons: flies ? 7 : 6, width: bar.size.width)
            HStack(spacing: 0) {
                // Not an arrow, which reads as "back": this drops the link
                // on screen, so it asks first.  With every link dropped
                // already, it just closes the page.
                let leave = fleet.isConnected ? "Disconnect" : "Close"
                Button {
                    if fleet.isConnected { askingToDisconnect = true } else { fleet.forgetLostLinks() }
                } label: { icon("xmark", leave, slot) }
                    .accessibilityLabel(leave)
                    .modifier(BarPlate())
                Spacer(minLength: 0)
                HStack(spacing: 0) {
                    if let board, flies { rockets(of: board, slot) }
                    screens(of: board, slot, gone: gone)
                }
                .modifier(BarPlate())
            }
        }
        .frame(height: Self.height)
        .foregroundColor(.primary)
        // Larger, an icon is wider than its share of the narrowest phone.
        .dynamicTypeSize(...DynamicTypeSize.xxxLarge)
        .padding(.horizontal, 16)
        .padding(.vertical, 4)
        .alert(asking?.prompt.title ?? "", isPresented: Binding { asking != nil } set: { if !$0 { asking = nil } },
               presenting: asking) { asked in
            if fleet.bluetoothAvailability.canScan {
                Button(RadioOnlyPrompt.connect) { fleet.startScanning(userInitiated: true) }
            }
            if let station = asked.baseStation {
                Button(RadioOnlyPrompt.baseStation) { activeSheet = .files(station) }
            }
            Button("Cancel", role: .cancel) {}
        } message: { asked in
            Text(asked.prompt.message)
        }
    }

    /// A tap on Files while the rocket on screen is only on the radio.
    private func askForFiles() {
        let shown = fleet.shownRocket
        let row = fleet.namedRows(store: profileStore, syncer: syncer, phone: nil, now: Date())
            .first { $0.rocket.id == shown?.id }
        asking = Asked(prompt: RadioOnlyPrompt(rocket: row?.name ?? shown?.name ?? "the rocket"),
                       baseStation: fleet.foregroundBaseStation)
    }

    private func rockets(of board: BLEDevice, _ slot: CGFloat) -> some View {
        NavigationLink(destination: RocketProfileView(device: board)) {
            NamedIcon(name: "Rockets", slot: slot) {
                Image("RocketIcon")
                    .resizable()
                    .renderingMode(.template)
                    .aspectRatio(contentMode: .fit)
                    .frame(width: 20, height: 20)
            }
        }
        .accessibilityLabel("Rockets")
    }

    @ViewBuilder
    private func screens(of board: BLEDevice?, _ slot: CGFloat, gone: Bool) -> some View {
        // The flights stored on the board.
        Group {
            let book = icon("book.fill", "Files", slot)
            if let board {
                NavigationLink(destination: FileManagerView(device: board, baseStation: { [weak fleet] in
                    fleet?.baseStation(hearing: board)
                })) { book }
            } else {
                Button(action: askForFiles) { book }
            }
        }
        .accessibilityLabel("Files")
        .greyed(gone)
        if let link = fleet.mapDevice {
            NavigationLink(destination: MapView(device: link, locationManager: locationManager,
                                                landingPredictor: fleet.landingPredictor, fleet: fleet,
                                                landingLog: fleet.landingLog)) {
                icon("map.fill", "Map", slot)
            }
            .accessibilityLabel("Map")
        }
        // For the rocket this page is about (user, 2026-12-27): the front page's
        // button is out of reach while connected.
        Button { activeSheet = .driftCast(rocket: fleet.driftPredictionRocket(in: profileStore)) } label: {
            icon("wind", "Drift", slot)
        }
        .accessibilityLabel(DriftPredictionView.title)
        Button {
            Haptics.play(.voice)
            flightAnnouncer.isEnabled.toggle()
        } label: {
            icon(flightAnnouncer.isEnabled ? "speaker.wave.2.fill" : "speaker.slash",
                 flightAnnouncer.isEnabled ? "Voice On" : "Voice Off", slot)
                .foregroundColor(voiceColor)
        }
        .simultaneousGesture(LongPressGesture().onEnded { _ in
            Haptics.play(.voice)
            flightAnnouncer.testVoice()
        })
        .accessibilityLabel(flightAnnouncer.isEnabled ? "Voice on" : "Voice off")
        // One page for the rocket and the base station, whichever is connected.
        let settings = fleet.settingsDevice
        Button {
            if let settings { activeSheet = .settings(settings) }
        } label: { icon("gearshape", SettingsCopy.title, slot) }
            .accessibilityLabel(SettingsCopy.title)
            .greyed(settings == nil)
    }

    private func icon(_ symbol: String, _ name: String, _ slot: CGFloat) -> some View {
        NamedIcon(name: name, slot: slot) { Image(systemName: symbol).font(.system(size: 18)) }
    }

    /// Whether voice is alive, at a glance before launch: gray = off, green =
    /// audio session active, orange = not active (probably interrupted), red =
    /// the last session call failed.
    private var voiceColor: Color {
        guard flightAnnouncer.isEnabled else { return TRColor.rowQuiet }
        if flightAnnouncer.lastSessionError != nil { return TRColor.rowStop }
        return flightAnnouncer.audioSessionActive ? TRColor.rowOk : TRColor.rowCaution
    }
}

/// An icon with its name under it. The name keeps to one line: it grows with
/// the phone's text a little, and gives where its share of the bar is narrow.
private struct NamedIcon<Icon: View>: View {
    let name: String
    let slot: CGFloat
    @ViewBuilder let icon: Icon
    @ScaledMetric(relativeTo: .caption2) private var size: CGFloat = 10

    var body: some View {
        VStack(spacing: 2) {
            icon.frame(height: 22)
            Text(name)
                .font(.system(size: min(size, 12), weight: .medium))
                .lineLimit(1)
                .minimumScaleFactor(0.6)
                .padding(.horizontal, 3)
        }
        .frame(width: slot, height: DashboardBar.height)
        .contentShape(Rectangle())
    }
}

/// As the system draws the icons of a navigation bar, but with corners that
/// leave room for the names.
private struct BarPlate: ViewModifier {
    func body(content: Content) -> some View {
        let shape = RoundedRectangle(cornerRadius: 14, style: .continuous)
        if #available(iOS 26.0, *) {
            content.glassEffect(.regular, in: shape)
        } else {
            content.background(Color(.secondarySystemBackground), in: shape)
        }
    }
}

/// App-wide display units (#160): one choice, on the front page's ruler and on
/// top of Settings while connected.
struct UnitsPicker: View {
    @AppStorage("unitSystem") private var unitSystem: UnitSystem = .imperial

    var body: some View {
        Picker("Display Units", selection: $unitSystem) {
            ForEach(UnitSystem.allCases) { Text($0.label).tag($0) }
        }
    }
}

struct UnitsMenu: View {
    var body: some View {
        Menu { UnitsPicker() } label: { Image(systemName: "ruler") }
            .accessibilityLabel("Display Units")
    }
}
