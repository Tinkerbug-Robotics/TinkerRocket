//
//  DriftPredictionView.swift
//  TinkerRocketApp
//
//  Drift Prediction: where a rocket lands when it flies at a given day and
//  time, from the forecast winds at the pad (the original DriftCast's job).
//  Its inputs are the rocket's recovery fields, and edits save to the rocket.
//  It opens from the front page, and from a connected rocket's or base
//  station's toolbar on the rocket that page is about.
//  Reverse Drift Cast (an aim point for a landing target) is the flight stabilization
//  tool and lives in a rocket's Flight stabilization settings.
//  Design: docs/plans/rockets-and-devices.md ("Drift Prediction").
//

import SwiftUI
import MapKit
import CoreLocation

struct DriftPredictionView: View {
    @Environment(\.dismiss) var dismiss
    @EnvironmentObject var store: RocketProfileStore
    @AppStorage("unitSystem") private var unitSystem: UnitSystem = .imperial

    static let title = "Drift Prediction"

    /// The rocket to open on: the one a connected page is about
    /// (`BLEFleet.driftPredictionRocket`). nil from the front page, which
    /// opens on the rocket last used here.
    private let opening: UUID?
    /// `opening` has been taken: from then on the picker's choice counts.
    @State private var didOpen = false

    init(opening: UUID? = nil) { self.opening = opening }

    /// The rocket last used here.
    @AppStorage("dp_rocketId") private var savedRocketId: String = ""
    /// The pad: re-seeded from the phone's GPS on each open, kept as the
    /// fallback when there is no fix.
    @AppStorage("dp_launchLat") private var launchLat: String = ""
    @AppStorage("dp_launchLon") private var launchLon: String = ""

    /// With no rockets the fields stand alone and are not saved.
    @State private var scratch = Rocket(name: "")
    @State private var launchTime: Date = DriftPredictionView.nextWholeHour()

    @StateObject private var layer = MapLayer()
    @State private var showOfflineMaps = false
    @State private var didAutoSeed = false
    @State private var mapRegion = MKCoordinateRegion(
        center: CLLocationCoordinate2D(latitude: 37.7608, longitude: -75.7446),
        span: MKCoordinateSpan(latitudeDelta: 0.05, longitudeDelta: 0.05)
    )

    @State private var result: DriftPrediction?
    @State private var isComputing = false
    @State private var errorMessage: String?

    @StateObject private var locationManager = LocationManager()

    static func nextWholeHour(after now: Date = Date()) -> Date {
        let cal = Calendar.current
        let hourStart = cal.date(from: cal.dateComponents([.year, .month, .day, .hour], from: now)) ?? now
        return hourStart.addingTimeInterval(3600)
    }

    // MARK: - The rocket

    /// The rocket it was opened on, else the last one used here, else the
    /// active one, else the first.
    private var rocketId: UUID? {
        if !didOpen, let opening, store.rocket(opening) != nil { return opening }
        if let id = UUID(uuidString: savedRocketId), store.rocket(id) != nil { return id }
        return store.activeRocket?.id ?? store.rockets.first?.id
    }

    private var rocket: Rocket { store.rocket(rocketId) ?? scratch }

    private func updateRocket(_ mutate: (inout Rocket) -> Void) {
        if let id = rocketId { store.updateRocket(id, mutate) } else { mutate(&scratch) }
    }

    // MARK: - Inputs

    private var launchCoord: CLLocationCoordinate2D? {
        guard let lat = Double(launchLat), let lon = Double(launchLon),
              abs(lat) <= 90, abs(lon) <= 180 else { return nil }
        return CLLocationCoordinate2D(latitude: lat, longitude: lon)
    }

    private var inputsValid: Bool {
        let r = rocket
        // With no drogue only the one rate counts: the hidden fields can't
        // hold the button back.
        return launchCoord != nil && r.apogeeAglFt > 0
            && r.rateAboveMainFps > 0.1 && r.mainRateFps > 0.1
            && (!r.hasDrogue || r.mainDeployAltAglFt > 0)
    }

    // MARK: - Body

    var body: some View {
        NavigationStack {
            Form {
                mapSection
                rocketSection
                launchSection
                predictSection
                if let p = result {
                    landingSection(p)
                    windSection(p.windProfile)
                }
            }
            .navigationTitle(Self.title)
            .navigationBarTitleDisplayMode(.inline)
            .toolbar {
                ToolbarItem(placement: .navigationBarLeading) {
                    Button(action: useGPS) {
                        Label("Use GPS", systemImage: "location.fill")
                    }
                }
                ToolbarItem(placement: .navigationBarTrailing) {
                    Button("Done") { dismiss() }
                }
            }
            .onAppear {
                // The rocket it was opened on is the one used here from now on.
                if !didOpen {
                    if let opening, store.rocket(opening) != nil { savedRocketId = opening.uuidString }
                    didOpen = true
                }
                locationManager.startUpdates()
                if let c = launchCoord { centerMap(on: c) }
                layer.isAbout(launchCoord)
            }
            // Offline with no pad yet: the saved area.
            .onReceive(layer.$area) { area in
                if let area, launchCoord == nil { mapRegion = area.mapRegion }
            }
            .onDisappear { locationManager.stopUpdates() }
            // The pad defaults to where the phone is, once per open, unless
            // the user already placed it.
            .onReceive(locationManager.$userLocation) { coord in
                guard let coord, !didAutoSeed else { return }
                didAutoSeed = true
                setLaunch(coord)
            }
            // A result is for the inputs it was made from.
            .onChange(of: rocket) { _ in result = nil }
            .onChange(of: launchTime) { _ in result = nil }
            .onChange(of: launchLat) { _ in padMoved() }
            .onChange(of: launchLon) { _ in padMoved() }
            .sheet(isPresented: $showOfflineMaps) {
                OfflineMapsView(suggestedCenter: mapRegion.center)
            }
        }
    }

    // MARK: - Sections

    private var mapSection: some View {
        Section {
            ZStack(alignment: .top) {
                DriftCastMapView(
                    tileSource: layer.selection,
                    launchCoord: launchCoord,
                    landingCoord: result.map {
                        CLLocationCoordinate2D(latitude: $0.landingLat, longitude: $0.landingLon)
                    },
                    flightStabilizationCoord: nil,
                    descentTrack: result?.track.map {
                        CLLocationCoordinate2D(latitude: $0.lat, longitude: $0.lon)
                    } ?? [],
                    boostLine: [],
                    region: $mapRegion,
                    onTap: { coord in
                        didAutoSeed = true
                        setLaunch(coord, recenter: false)
                    },
                    landingTitle: "Predicted Landing"
                )
                .frame(height: 260)
                OfflinePill()
                    .padding(.top, 8)
            }
            .overlay(alignment: .topTrailing) { mapSourceMenu.padding(8) }
            .listRowInsets(EdgeInsets())
        } footer: {
            Text("Tap the map to move the pad.")
        }
    }

    private var mapSourceMenu: some View {
        Menu {
            Picker("Map source", selection: layer.selection) {
                ForEach(TileSource.allCases) { src in
                    Label(src.pickerLabel, systemImage: src.symbol).tag(src)
                }
            }
            Divider()
            Button { showOfflineMaps = true } label: {
                Label("Manage offline maps…", systemImage: "arrow.down.circle")
            }
        } label: {
            Image(systemName: "square.stack.3d.up")
                .font(.caption.bold())
                .padding(8)
                .background(.regularMaterial, in: RoundedRectangle(cornerRadius: 8))
        }
    }

    private var rocketSection: some View {
        Section {
            if let id = rocketId {
                Picker("Rocket", selection: Binding(
                    get: { id },
                    set: { savedRocketId = $0.uuidString })) {
                    ForEach(store.rockets) { r in
                        Text(r.name).tag(r.id)
                    }
                }
            }
            RecoveryFields(rocket: rocket) { updateRocket($0) }
        } header: {
            Text("Rocket")
        } footer: {
            if rocketId == nil {
                Text("Add a rocket to save these.")
            } else if !store.changesUnsaved {
                Text("Saved to this rocket.")
            }
        }
    }

    private var launchSection: some View {
        Section {
            coordRow("Latitude", text: $launchLat)
            coordRow("Longitude", text: $launchLon)
            DatePicker("Time", selection: $launchTime,
                       displayedComponents: [.date, .hourAndMinute])
        } header: {
            Text("Launch")
        } footer: {
            Text("Forecast winds, up to 16 days ahead.")
        }
    }

    private var predictSection: some View {
        Section {
            Button(action: compute) {
                HStack {
                    Spacer()
                    if isComputing { ProgressView().padding(.trailing, 6) }
                    Text(isComputing ? "Predicting…" : "Predict").fontWeight(.bold)
                    Spacer()
                }
            }
            .disabled(!inputsValid || isComputing)
        } footer: {
            if let error = errorMessage {
                Text(error).foregroundColor(.red)
            }
        }
    }

    private func landingSection(_ p: DriftPrediction) -> some View {
        Section("Landing") {
            row("Position", String(format: "%.5f, %.5f", p.landingLat, p.landingLon))
            row("Distance", UnitFormatter.distance(p.distanceM, system: unitSystem))
            row("Bearing", String(format: "%.0f° ", p.bearingDeg) + compassLabel(p.bearingDeg))
            row("Descent", Self.durationLabel(p.descentTimeS))
            row("Winds for", p.windProfile.fetchTime.replacingOccurrences(of: "T", with: " "))
            row("Ground", UnitFormatter.altitude(ftToM(p.windProfile.groundElevFt),
                                                 system: unitSystem) + " ASL")
        }
    }

    private func windSection(_ wp: WindProfile) -> some View {
        Section("Winds") {
            HStack {
                Text("Alt (ft)").frame(maxWidth: .infinity, alignment: .trailing)
                Text("Speed (kt)").frame(maxWidth: .infinity, alignment: .trailing)
                Text("From (°)").frame(maxWidth: .infinity, alignment: .trailing)
            }
            .font(.caption.bold())
            .foregroundColor(.secondary)
            .alignmentGuide(.listRowSeparatorLeading) { _ in 0 }
            ForEach(wp.layers.indices, id: \.self) { i in
                let layer = wp.layers[i]
                HStack {
                    Text(String(format: "%.0f", layer.altFt)).frame(maxWidth: .infinity, alignment: .trailing)
                    Text(String(format: "%.1f", layer.speedKts)).frame(maxWidth: .infinity, alignment: .trailing)
                    Text(String(format: "%.0f", layer.directionDeg)).frame(maxWidth: .infinity, alignment: .trailing)
                }
                .font(.callout.monospacedDigit())
                .alignmentGuide(.listRowSeparatorLeading) { _ in 0 }
            }
        }
    }

    // MARK: - Rows

    private func coordRow(_ label: String, text: Binding<String>) -> some View {
        HStack {
            Text(label)
            Spacer()
            TextField("0.0", text: text)
                .keyboardType(.numbersAndPunctuation)
                .multilineTextAlignment(.trailing)
                .font(.system(.body, design: .monospaced))
        }
    }

    private func row(_ label: String, _ value: String) -> some View {
        HStack {
            Text(label).foregroundColor(.secondary)
            Spacer()
            Text(value).monospacedDigit()
        }
    }

    /// "2 min 35 s", or "48 s" under a minute.
    static func durationLabel(_ seconds: Double) -> String {
        let s = Int(seconds.rounded())
        return s < 60 ? "\(s) s" : "\(s / 60) min \(s % 60) s"
    }

    // MARK: - Actions

    private func padMoved() {
        result = nil
        layer.isAbout(launchCoord)
    }

    private func setLaunch(_ coord: CLLocationCoordinate2D, recenter: Bool = true) {
        launchLat = String(format: "%.6f", coord.latitude)
        launchLon = String(format: "%.6f", coord.longitude)
        if recenter { centerMap(on: coord) }
    }

    private func centerMap(on coord: CLLocationCoordinate2D) {
        mapRegion = MKCoordinateRegion(
            center: coord, span: MKCoordinateSpan(latitudeDelta: 0.02, longitudeDelta: 0.02))
    }

    private func useGPS() {
        guard let coord = locationManager.userLocation else { return }
        didAutoSeed = true
        setLaunch(coord)
    }

    private func compute() {
        guard let pad = launchCoord else { return }
        let r = rocket
        let time = launchTime
        isComputing = true
        errorMessage = nil
        result = nil

        Task {
            do {
                let p = try await predictLanding(
                    launchLat: pad.latitude, launchLon: pad.longitude,
                    apogeeAglFt: r.apogeeAglFt,
                    drogueRateFps: r.rateAboveMainFps, mainRateFps: r.mainRateFps,
                    mainDeployAglFt: r.mainDeployAltAglFt,
                    launchTimeUTC: time)
                await MainActor.run {
                    result = p
                    isComputing = false
                    fitMap(p)
                }
            } catch {
                await MainActor.run {
                    errorMessage = error.localizedDescription
                    isComputing = false
                }
            }
        }
    }

    private func fitMap(_ p: DriftPrediction) {
        let lats = p.track.map(\.lat) + [p.launchLat]
        let lons = p.track.map(\.lon) + [p.launchLon]
        guard let minLat = lats.min(), let maxLat = lats.max(),
              let minLon = lons.min(), let maxLon = lons.max() else { return }
        let latPad = max((maxLat - minLat) * 0.25, 0.002)
        let lonPad = max((maxLon - minLon) * 0.25, 0.002)
        mapRegion = MKCoordinateRegion(
            center: CLLocationCoordinate2D(latitude: (minLat + maxLat) / 2,
                                           longitude: (minLon + maxLon) / 2),
            span: MKCoordinateSpan(latitudeDelta: maxLat - minLat + 2 * latPad,
                                   longitudeDelta: maxLon - minLon + 2 * lonPad))
    }
}
