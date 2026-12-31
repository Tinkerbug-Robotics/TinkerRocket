//
//  SavedLandingsViews.swift
//  TinkerRocketApp
//
//  The saved landings on a map (`LandingLog`): the panel under the Rocket Map
//  that shows them, and the Saved Landings screen the home screen opens with
//  no board connected.  Both draw on `RocketMapView`, so offline basemaps
//  work as on the Rocket Map; the pins themselves need no network at all.
//

import SwiftUI
import MapKit

/// One saved-landing pin on the map.
struct SavedLandingPin: Equatable {
    /// Stable across redraws: the landing's id plus which pin of it.
    let id: String
    let coordinate: CLLocationCoordinate2D
    let title: String
    let subtitle: String?
    /// The predicted-landing pin (a flag), not the last position heard.
    let predicted: Bool

    static func == (a: SavedLandingPin, b: SavedLandingPin) -> Bool {
        a.id == b.id && RocketMapView.sameCoordinate(a.coordinate, b.coordinate)
            && a.title == b.title && a.subtitle == b.subtitle && a.predicted == b.predicted
    }
}

/// What the map and the list show for the saved landings.  Pure, so tests
/// can check it without a map.
enum SavedLandingMapContent {

    /// Up to two pins per landing: where the rocket was last heard, and the
    /// last predicted landing.
    static func pins(for landings: [SavedLanding], system: UnitSystem) -> [SavedLandingPin] {
        landings.flatMap { l -> [SavedLandingPin] in
            var out: [SavedLandingPin] = []
            if let p = l.lastPosition {
                out.append(SavedLandingPin(
                    id: "\(l.id.uuidString)-heard", coordinate: p.coordinate,
                    title: l.rocketName,
                    subtitle: heardText(p, landed: l.landedAt != nil, system: system),
                    predicted: false))
            }
            if let p = l.prediction {
                out.append(SavedLandingPin(
                    id: "\(l.id.uuidString)-predicted", coordinate: p.coordinate,
                    title: "\(l.rocketName) Predicted Landing",
                    subtitle: (p.isRough ? "Rough" : "±\(UnitFormatter.distance(p.radiusM, system: system))") + ", "
                        + "predicted from \(UnitFormatter.altitude(p.fromAltitudeM, system: system)) up",
                    predicted: true))
            }
            return out
        }
    }

    /// The circle around each saved prediction.
    static func circles(for landings: [SavedLanding]) -> [RocketMapView.CircleKey] {
        landings.compactMap { l in
            guard let p = l.prediction, p.radiusM > 0 else { return nil }
            return RocketMapView.CircleKey(lat: p.latitude, lon: p.longitude, radius: p.radiusM)
        }
    }

    /// Where to walk: the last position heard once the rocket reported
    /// LANDED, else the prediction (the link dropped in the air), else
    /// whatever there is.
    static func walkTarget(_ l: SavedLanding) -> CLLocationCoordinate2D? {
        if l.landedAt != nil {
            return l.lastPosition?.coordinate ?? l.prediction?.coordinate
        }
        return l.prediction?.coordinate ?? l.lastPosition?.coordinate
    }

    /// A place to go to or to pass on, and which one it is.
    struct Place: Equatable, Identifiable {
        /// "Last Heard", "Predicted Landing" or "Rough Predicted Landing".
        let title: String
        let coordinate: CLLocationCoordinate2D
        let position: String
        /// What Share sends: who, which, from when and where. A helper must see
        /// that it is a guess, or how old it is.
        let shared: String

        var id: String { title }

        static func == (a: Place, b: Place) -> Bool { a.shared == b.shared && a.position == b.position }
    }

    /// Where to walk first, then the other one if there are two.
    static func places(_ l: SavedLanding, date: Date.FormatStyle = .dateTime) -> [Place] {
        func place(_ title: String, _ words: String, _ at: CLLocationCoordinate2D, _ time: Date) -> Place {
            let position = RocketPlateText.position(at)
            let when = time.formatted(date.month(.abbreviated).day().hour().minute())
            return Place(title: title, coordinate: at, position: position,
                         shared: "\(l.rocketName), \(words) \(when): \(position)")
        }
        let heard = l.lastPosition.map { place("Last Heard", "last heard", $0.coordinate, $0.heardAt) }
        let predicted = l.prediction.map {
            place($0.isRough ? "Rough Predicted Landing" : "Predicted Landing",
                  $0.isRough ? "rough predicted landing as of" : "predicted landing as of", $0.coordinate, $0.madeAt)
        }
        return (l.landedAt != nil ? [heard, predicted] : [predicted, heard]).compactMap { $0 }
    }

    /// "Launched Dec 6, 2:14 PM", plus "· Landed" when it reported LANDED.
    static func launchLine(_ l: SavedLanding) -> String {
        let when = l.launchedAt.formatted(.dateTime.month(.abbreviated).day().hour().minute())
        return "Launched \(when)" + (l.landedAt != nil ? " · Landed" : "")
    }

    /// "Last heard 12 min ago, 1250 ft up · 0.40 mi from you".
    static func heardLine(_ l: SavedLanding, now: Date, from you: CLLocationCoordinate2D?,
                          system: UnitSystem) -> String {
        guard let p = l.lastPosition else { return "No position heard" }
        var s = "Last heard \(age(now.timeIntervalSince(p.heardAt))) ago"
        if let alt = p.altitudeM { s += ", \(UnitFormatter.altitude(alt, system: system)) up" }
        if let you, let target = walkTarget(l) {
            let d = CLLocation(latitude: you.latitude, longitude: you.longitude)
                .distance(from: CLLocation(latitude: target.latitude, longitude: target.longitude))
            s += " · \(UnitFormatter.distance(d, system: system)) from you"
        }
        return s
    }

    /// "Apogee 3694 ft · Max Speed 1480 ft/s, heard live".
    static func peakLine(_ l: SavedLanding, system: UnitSystem) -> String? {
        SavedFlightText.heardLive(maxAltitudeM: l.maxAltitudeM, maxSpeedMps: l.maxSpeedMps, system: system)
    }

    static func heardText(_ p: SavedLanding.Position, landed: Bool, system: UnitSystem) -> String {
        let when = p.heardAt.formatted(.dateTime.month(.abbreviated).day().hour().minute())
        let alt = p.altitudeM.map { ", \(UnitFormatter.altitude($0, system: system)) up" } ?? ""
        return (landed ? "Landed, last heard " : "Last heard ") + when + alt
    }

    /// "45 s", "12 min", "3 h 5 min", "2 d".
    static func age(_ seconds: TimeInterval) -> String {
        let s = max(0, Int(seconds))
        if s < 60 { return "\(s) s" }
        if s < 3600 { return "\(s / 60) min" }
        if s < 86_400 { return "\(s / 3600) h \((s % 3600) / 60) min" }
        return "\(s / 86_400) d"
    }
}

// MARK: - Panel under the map

/// "Saved Landings" under a map: a switch that shows the last three saved
/// landings' pins, and one row per landing that centers the map on it.
struct SavedLandingsPanel: View {
    let landings: [SavedLanding]
    @Binding var isShown: Bool
    var userLocation: CLLocationCoordinate2D?
    var system: UnitSystem
    let onSelect: (SavedLanding) -> Void

    var body: some View {
        VStack(alignment: .leading, spacing: 0) {
            Toggle(isOn: $isShown) {
                Label("Saved Landings", systemImage: "mappin.and.ellipse")
                    .font(.subheadline.weight(.semibold))
            }
            .tint(TRColor.savedLanding)
            .padding(.horizontal, 16)
            .padding(.vertical, 8)

            if isShown {
                if landings.isEmpty {
                    Divider()
                    Text("No saved landings yet. The app saves each flight's last position and landing prediction while it flies.")
                        .font(.caption)
                        .foregroundColor(.secondary)
                        .padding(.horizontal, 16)
                        .padding(.vertical, 10)
                } else {
                    TimelineView(.periodic(from: .now, by: 10)) { context in
                        VStack(spacing: 0) {
                            ForEach(landings) { l in
                                Divider()
                                HStack(spacing: 0) {
                                    Button { onSelect(l) } label: {
                                        row(l, now: context.date)
                                    }
                                    .buttonStyle(.plain)
                                    LandingPlacesMenu(landing: l)
                                }
                            }
                        }
                    }
                }
            }
        }
        .background(.bar)
    }

    private func row(_ l: SavedLanding, now: Date) -> some View {
        HStack(spacing: 12) {
            Image(systemName: l.landedAt != nil ? "checkmark.circle.fill" : "flag.fill")
                .foregroundColor(TRColor.savedLanding)
            VStack(alignment: .leading, spacing: 2) {
                Text(l.rocketName)
                    .font(.subheadline.weight(.semibold))
                Text(SavedLandingMapContent.launchLine(l))
                    .font(.caption)
                    .foregroundColor(.secondary)
                Text(SavedLandingMapContent.heardLine(l, now: now, from: userLocation, system: system))
                    .font(.caption)
                    .foregroundColor(.secondary)
                if let peaks = SavedLandingMapContent.peakLine(l, system: system) {
                    Text(peaks)
                        .font(.caption)
                        .foregroundColor(.secondary)
                }
                if let place = SavedLandingMapContent.places(l).first {
                    Text(place.position).font(.system(.caption, design: .monospaced))
                }
            }
            Spacer()
            Image(systemName: "scope")
                .foregroundColor(.secondary)
        }
        .padding(.leading, 16)
        .padding(.trailing, SavedLandingMapContent.places(l).isEmpty ? 16 : 0)
        .padding(.vertical, 8)
        .contentShape(Rectangle())
    }
}

/// What can be done with a saved landing's coordinates. Copy is first: with no
/// signal another map app may open on a blank map.
struct LandingPlacesMenu: View {
    let landing: SavedLanding

    var body: some View {
        let places = SavedLandingMapContent.places(landing)
        if !places.isEmpty {
            Menu {
                ForEach(places) { place in
                    Section(place.title) {
                        Button { UIPasteboard.general.string = place.position } label: {
                            Label("Copy Position", systemImage: "doc.on.doc")
                        }
                        ShareLink(item: place.shared) { Label("Share Position", systemImage: "square.and.arrow.up") }
                        Button { open(place) } label: { Label("Open in Maps", systemImage: "map") }
                    }
                }
            } label: {
                Image(systemName: "ellipsis.circle")
                    .frame(width: 44, height: 44)
                    .contentShape(Rectangle())
            }
            .padding(.trailing, 6)
            .accessibilityLabel("Position of \(landing.rocketName)")
        }
    }

    private func open(_ place: SavedLandingMapContent.Place) {
        let item = MKMapItem(placemark: MKPlacemark(coordinate: place.coordinate))
        item.name = "\(landing.rocketName), \(place.title)"
        item.openInMaps()
    }
}

// MARK: - Map chrome shared with the Rocket Map

/// The basemap picker and the offline-maps entry (top-trailing on a map).
struct MapSourceMenu: View {
    @Binding var tileSource: TileSource
    @Binding var showOfflineMaps: Bool

    var body: some View {
        Menu {
            // A Picker (not Buttons) so the active row gets the framework
            // checkmark; rows carry the online/offline marker, which is what
            // makes "Manage offline maps…" below read as the answer to it.
            Picker("Map source", selection: $tileSource) {
                ForEach(TileSource.allCases) { src in
                    Label(src.pickerLabel, systemImage: src.symbol).tag(src)
                }
            }
            Divider()
            Button {
                showOfflineMaps = true
            } label: {
                Label("Manage offline maps…", systemImage: "arrow.down.circle")
            }
        } label: {
            Image(systemName: "square.stack.3d.up")
                .font(.system(size: 20))
                .foregroundColor(.primary)
                .frame(width: 44, height: 44)
                .background(.ultraThinMaterial)
                .cornerRadius(10)
                .shadow(radius: 2)
        }
    }
}

/// Active basemap name + attribution (bottom-leading on a map).  The name
/// carries the "(online)" marker: this plate is the one place the active
/// basemap is always visible, so it is where "this will go blank out of
/// signal" belongs.
struct MapSourcePlate: View {
    let tileSource: TileSource

    var body: some View {
        VStack(alignment: .leading, spacing: 1) {
            Text(tileSource.pickerLabel)
                .font(.caption.bold())
            if let attr = tileSource.attribution {
                Text(attr)
                    .font(.system(size: 9))
                    .foregroundColor(.secondary)
            }
        }
        .padding(.horizontal, 8)
        .padding(.vertical, 5)
        .background(.ultraThinMaterial)
        .cornerRadius(8)
        .shadow(radius: 2)
    }
}

// MARK: - Saved Landings screen (no board needed)

/// The saved landings on a map, from the home screen: works with no board
/// connected and with no signal (the pins are on the phone; pick a saved
/// USGS map for the imagery).
struct SavedLandingsMapView: View {
    @ObservedObject var landingLog: LandingLog
    @ObservedObject var locationManager: LocationManager
    @AppStorage("unitSystem") private var unitSystem: UnitSystem = .imperial

    @StateObject private var layer = MapLayer()
    @State private var region = MKCoordinateRegion(
        center: CLLocationCoordinate2D(latitude: 39.8283, longitude: -98.5795),
        span: MKCoordinateSpan(latitudeDelta: 30, longitudeDelta: 30))
    /// Nothing live to follow here; the binding just has to exist.
    @State private var follow = false
    @State private var shown = true
    @State private var showOfflineMaps = false
    @State private var centered = false

    var body: some View {
        VStack(spacing: 0) {
            ZStack(alignment: .topTrailing) {
                RocketMapView(
                    tileSource: layer.selection,
                    rocketCoordinate: nil,
                    rocketPins: [],
                    savedLandingPins: shown
                        ? SavedLandingMapContent.pins(for: landingLog.landings, system: unitSystem) : [],
                    savedLandingCircles: shown
                        ? SavedLandingMapContent.circles(for: landingLog.landings) : [],
                    region: $region,
                    followRocket: $follow
                )

                OfflinePill()
                    .padding(.top, 12)
                    .frame(maxWidth: .infinity, alignment: .top)

                MapSourcePlate(tileSource: layer.source)
                    .padding(.leading, 12)
                    .padding(.bottom, 12)
                    .frame(maxWidth: .infinity, maxHeight: .infinity, alignment: .bottomLeading)

                MapSourceMenu(tileSource: layer.selection, showOfflineMaps: $showOfflineMaps)
                    .padding(.trailing, 12)
                    .padding(.top, 12)
            }

            SavedLandingsPanel(
                landings: landingLog.landings,
                isShown: $shown,
                userLocation: locationManager.userLocation,
                system: unitSystem,
                onSelect: center(on:))
        }
        .navigationTitle("Saved Landings")
        .navigationBarTitleDisplayMode(.inline)
        .brandedToolbar()
        .onAppear {
            locationManager.ask()
            if let newest = landingLog.landings.first {
                center(on: newest)
            } else {
                centerOnPhone()
            }
        }
        .onReceive(locationManager.$userLocation) { _ in
            if landingLog.landings.isEmpty { centerOnPhone() }
        }
        // Offline, nothing saved and no fix: the saved area.
        .onReceive(layer.$area) { area in
            guard let area, !centered else { return }
            region = area.mapRegion
        }
        .sheet(isPresented: $showOfflineMaps) {
            OfflineMapsView(suggestedCenter: region.center)
        }
    }

    private func center(on l: SavedLanding) {
        guard let target = SavedLandingMapContent.walkTarget(l) else { return }
        centered = true
        layer.isAbout(target)
        region = MKCoordinateRegion(
            center: target, span: MKCoordinateSpan(latitudeDelta: 0.005, longitudeDelta: 0.005))
    }

    private func centerOnPhone() {
        guard !centered, let c = locationManager.userLocation, CLLocationCoordinate2DIsValid(c) else { return }
        centered = true
        layer.isAbout(c)
        region = MKCoordinateRegion(
            center: c, span: MKCoordinateSpan(latitudeDelta: 0.01, longitudeDelta: 0.01))
    }
}
