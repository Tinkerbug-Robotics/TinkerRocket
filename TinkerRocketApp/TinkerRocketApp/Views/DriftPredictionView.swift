//
//  DriftPredictionView.swift
//  TinkerRocketApp
//
//  Drift Prediction: where a rocket lands when it flies at a given day and
//  time, from the forecast winds at the pad (the original DriftCast's job).
//  Its inputs are the rocket's recovery fields, and edits save to the rocket.
//  The pad and the time stay as they were left, and the winds of the launch
//  day stay on the phone (WindForecasts): it predicts with no signal too, and
//  opens on the prediction made before.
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

    private let winds: WindForecasts

    /// The forecasts and the position are the phone's own unless a test gives others.
    init(opening: UUID? = nil, winds: WindForecasts? = nil,
         locationManager: @autoclosure @escaping () -> LocationManager = LocationManager()) {
        self.opening = opening
        self.winds = winds ?? .shared
        _locationManager = StateObject(wrappedValue: locationManager())
        _launchTime = State(initialValue: Self.keptLaunchTime() ?? Self.nextWholeHour())
    }

    /// The rocket last used here.
    @AppStorage("dp_rocketId") private var savedRocketId: String = ""
    /// The pad stays where it was put. Only the first one is where the phone is.
    @AppStorage("dp_launchLat") private var launchLat: String = ""
    @AppStorage("dp_launchLon") private var launchLon: String = ""

    /// With no rockets the fields stand alone and are not saved.
    @State private var scratch = Rocket(name: "")
    @State private var launchTime: Date

    @StateObject private var layer = MapLayer()
    @State private var showOfflineMaps = false
    /// No pad yet: the phone's first fix gives one.
    @State private var needsPad = false
    @State private var mapRegion = MKCoordinateRegion(
        center: CLLocationCoordinate2D(latitude: 37.7608, longitude: -75.7446),
        span: MKCoordinateSpan(latitudeDelta: 0.05, longitudeDelta: 0.05)
    )

    @State private var result: DriftPrediction?
    @State private var isComputing = false
    @State private var errorMessage: String?

    @StateObject private var locationManager: LocationManager

    static func nextWholeHour(after now: Date = Date()) -> Date {
        let cal = Calendar.current
        let hourStart = cal.date(from: cal.dateComponents([.year, .month, .day, .hour], from: now)) ?? now
        return hourStart.addingTimeInterval(3600)
    }

    static let launchTimeKey = "dp_launchTime"

    /// The launch time used last, until an hour after it: then it says nothing
    /// about the next flight.
    static func keptLaunchTime(now: Date = Date(), defaults: UserDefaults = .standard) -> Date? {
        let saved = Date(timeIntervalSince1970: defaults.double(forKey: launchTimeKey))
        return saved.addingTimeInterval(3600) > now ? saved : nil
    }

    /// "Tue, Dec 29, 1:00 PM", in the phone's time zone and language.
    static func when(_ date: Date) -> String {
        date.formatted(.dateTime.weekday(.abbreviated).month(.abbreviated).day().hour().minute())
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
                let first = !didOpen
                // The rocket it was opened on is the one used here from now on.
                if !didOpen {
                    if let opening, store.rocket(opening) != nil { savedRocketId = opening.uuidString }
                    didOpen = true
                }
                locationManager.ask()
                locationManager.startUpdates()
                if let c = launchCoord {
                    centerMap(on: c)
                } else if let here = locationManager.userLocation {
                    setLaunch(here)
                } else {
                    needsPad = true
                }
                if first { showSaved() }
                layer.isAbout(launchCoord)
            }
            // Offline with no pad yet: the saved area.
            .onReceive(layer.$area) { area in
                if let area, launchCoord == nil { mapRegion = area.mapRegion }
            }
            .onDisappear { locationManager.stopUpdates() }
            .onReceive(locationManager.$userLocation) { coord in
                guard let coord, needsPad else { return }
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
            RecoveryFields(rocket: rocket, main: store.settings(of: rocketId)?.pyroMain) { updateRocket($0) }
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
            if let far = padFar { Text(far).font(.footnote).foregroundColor(.secondary) }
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
            row("Bearing", DriftPredictionText.bearing(p.bearingDeg))
            row("Descent", DriftPredictionText.descent(p.descentTimeS))
            if let hour = p.windProfile.hour { row("Winds for", Self.when(hour)) }
            if let fetched = p.windProfile.fetchedAt { row("Forecast from", Self.when(fetched)) }
            row("Ground", UnitFormatter.altitude(ftToM(p.windProfile.groundElevFt),
                                                 system: unitSystem) + " ASL")
            ShareLink(item: DriftPredictionText.share(
                p, rocket: rocket.name, launch: Self.when(launchTime),
                forecast: p.windProfile.fetchedAt.map { Self.when($0) }, system: unitSystem)) {
                Label("Share", systemImage: "square.and.arrow.up")
            }
        }
    }

    private func windSection(_ wp: WindProfile) -> some View {
        Section("Winds") {
            HStack {
                Text("Altitude").frame(maxWidth: .infinity, alignment: .trailing)
                Text("Speed").frame(maxWidth: .infinity, alignment: .trailing)
                Text("From").frame(maxWidth: .infinity, alignment: .trailing)
            }
            .font(.caption.bold())
            .foregroundColor(.secondary)
            .alignmentGuide(.listRowSeparatorLeading) { _ in 0 }
            ForEach(wp.layers.indices, id: \.self) { i in
                let layer = wp.layers[i]
                HStack {
                    Text(UnitFormatter.altitude(ftToM(layer.altFt), system: unitSystem)).frame(maxWidth: .infinity, alignment: .trailing)
                    Text(DriftPredictionText.wind(knots: layer.speedKts, system: unitSystem)).frame(maxWidth: .infinity, alignment: .trailing)
                    Text(DriftPredictionText.bearing(layer.directionDeg)).frame(maxWidth: .infinity, alignment: .trailing)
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

    // MARK: - Actions

    private var padFar: String? {
        guard let pad = launchCoord, let here = locationManager.userLocation else { return nil }
        return DriftPredictionText.padFar(
            meters: LocationManager.haversineDistance(lat1: here.latitude, lon1: here.longitude,
                                                      lat2: pad.latitude, lon2: pad.longitude),
            system: unitSystem)
    }

    private func padMoved() {
        result = nil
        needsPad = false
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
        setLaunch(coord)
    }

    /// The prediction made before, again from the winds that were saved then.
    private func showSaved() {
        guard Self.keptLaunchTime() == launchTime, inputsValid, let pad = launchCoord,
              let wind = winds.saved(lat: pad.latitude, lon: pad.longitude, at: launchTime) else { return }
        let r = rocket
        let p = predictLanding(
            launchLat: pad.latitude, launchLon: pad.longitude, apogeeAglFt: r.apogeeAglFt,
            drogueRateFps: r.rateAboveMainFps, mainRateFps: r.mainRateFps,
            mainDeployAglFt: r.mainDeployAltAglFt, windProfile: wind)
        result = p
        fitMap(p)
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
                    launchTimeUTC: time, winds: winds)
                await MainActor.run {
                    result = p
                    UserDefaults.standard.set(time.timeIntervalSince1970, forKey: Self.launchTimeKey)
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
