//
//  MapView.swift
//  TinkerRocketApp
//
//  Map view showing rocket's GPS position
//

import SwiftUI
import MapKit

// MARK: - UIViewRepresentable MKMapView wrapper

/// Annotation subclass so the renderer can tell rocket vs predicted-landing
/// pins apart by type, without smuggling a flag through the subtitle.
private final class PredictedLandingAnnotation: MKPointAnnotation {
    // The swiftlang/swift#87316 workaround, see BLEFleet.
    nonisolated deinit {}
}

/// A saved landing's pin (`LandingLog`): purple, so it never reads as the
/// live rocket (red/orange) or the live prediction (green).
fileprivate final class SavedLandingAnnotation: MKPointAnnotation {
    // The swiftlang/swift#87316 workaround, see BLEFleet.
    nonisolated deinit {}

    var predicted = false
}

/// Title of a saved landing's uncertainty circle, which the renderer draws
/// purple; the live prediction's circle has none.
private let savedLandingCircleTitle = "saved-landing"

/// One rocket's pin. `focused` (the base station's followed rocket, or the
/// direct link) draws red and on top; the others draw orange.
fileprivate final class RocketPinAnnotation: MKPointAnnotation {
    // The swiftlang/swift#87316 workaround, see BLEFleet.
    nonisolated deinit {}

    var focused = false
}

/// What one rocket's pin should show. Three rockets on one base station get
/// one each, keyed so the reconciler can tell "moved" from "new".
struct RocketMapPin: Equatable {
    let key: RocketKey
    let coordinate: CLLocationCoordinate2D
    let title: String
    let subtitle: String?
    let focused: Bool

    static func == (a: RocketMapPin, b: RocketMapPin) -> Bool {
        a.key == b.key && RocketMapView.sameCoordinate(a.coordinate, b.coordinate)
            && a.title == b.title && a.subtitle == b.subtitle && a.focused == b.focused
    }
}

/// The slice of MKMapView the pin/overlay reconciler actually uses.
///
/// It exists so the reconciler can be tested without a rendering MKMapView:
/// instantiating one inside a unit test crashed the whole xctest process on
/// the CI simulator (the runner restarted nine times on that suite and the
/// job exited 65 with "0 failures" — a crash, not an assertion).  MKMapView's
/// own method signatures already match, so conformance costs one line.
protocol RocketMapSurface: AnyObject {
    var drawnOverlays: [MKOverlay] { get }
    func addAnnotation(_ annotation: MKAnnotation)
    func removeAnnotation(_ annotation: MKAnnotation)
    /// Always `.aboveLabels`: the USGS tiles are on that level, and they hide
    /// whatever is on the level under it, where a plain `addOverlay` puts it.
    func addOverlay(_ overlay: MKOverlay, level: MKOverlayLevel)
    func removeOverlays(_ overlays: [MKOverlay])
    /// Re-style a pin already on the map after its focus changed. Marker
    /// views do not observe custom annotation properties, and re-adding the
    /// pin to restyle it would dismiss its callout (#836).
    func restyleRocketPin(_ annotation: MKAnnotation)
}

extension RocketMapSurface {
    func restyleRocketPin(_ annotation: MKAnnotation) {}
}

extension MKMapView: RocketMapSurface {
    var drawnOverlays: [MKOverlay] { overlays }

    func restyleRocketPin(_ annotation: MKAnnotation) {
        guard let pin = annotation as? RocketPinAnnotation,
              let marker = view(for: annotation) as? MKMarkerAnnotationView else { return }
        RocketMapView.style(marker, for: pin)
    }
}

struct RocketMapView: UIViewRepresentable {
    /// Trial 0 (offline maps): selectable basemap. Apple cases use the native
    /// basemap; tile cases draw a basemap-replacing MKTileOverlay so we can A/B
    /// cache-permissive imagery on-device. See docs/plans/offline-maps.md.
    @Binding var tileSource: TileSource
    var rocketCoordinate: CLLocationCoordinate2D?
    var rocketSubtitle: String?
    /// One pin per displayed rocket. When set it replaces the single
    /// `rocketCoordinate` pin, which is what a caller without a fleet gets.
    var rocketPins: [RocketMapPin]? = nil
    /// Predicted landing location (issue #156).  Nil until the predictor
    /// has a valid prediction.  Once set, it stays drawn — even after
    /// telemetry stops — so the operator has a recovery target.
    var predictedLandingCoordinate: CLLocationCoordinate2D?
    var predictedLandingSubtitle: String?
    /// Descent path from snapshot → landing (dashed line overlay).
    var predictedDescentTrack: [CLLocationCoordinate2D] = []
    /// Uncertainty radius (m) drawn as a circle around the predicted-landing
    /// pin (#191).  Fixed per prediction — it shrinks as re-predictions run
    /// lower, and stays frozen once latched; 0 draws nothing.
    var predictedUncertaintyRadiusM: Double = 0
    /// The saved landings' pins and circles (`LandingLog`), when the flyer
    /// shows them.
    var savedLandingPins: [SavedLandingPin] = []
    var savedLandingCircles: [CircleKey] = []
    @Binding var region: MKCoordinateRegion
    /// #1068: cleared when the operator pans, so the camera stops tracking the
    /// rocket until Recenter asks for it back.
    @Binding var followRocket: Bool

    func makeUIView(context: Context) -> MKMapView {
        let mapView = MKMapView()
        mapView.delegate = context.coordinator
        mapView.mapType = tileSource.appleMapType
        // Where the flyer is standing. The whole screen is about walking to
        // the rocket, and without this the map never showed one end of that
        // walk. MapKit draws nothing until location is authorised, so this
        // is safe regardless of permission state.
        mapView.showsUserLocation = true
        mapView.setRegion(region, animated: false)
        context.coordinator.basemap.apply(tileSource, to: mapView)
        return mapView
    }

    func updateUIView(_ mapView: MKMapView, context: Context) {
        // Basemap: Apple mapType + optional tile overlay (Trial 0 source A/B).
        if mapView.mapType != tileSource.appleMapType {
            mapView.mapType = tileSource.appleMapType
        }
        context.coordinator.basemap.apply(tileSource, to: mapView)

        // Annotations are UPDATED IN PLACE, never torn down and rebuilt
        // (#836 item 2).  This used to be a removeAnnotations/addAnnotation
        // pair every pass, described as "cheap" — which it is, in CPU.  What
        // it cost was the callout: the parent drives this view from a 1 Hz
        // TimelineView so the "last fix Ns ago" subtitle keeps ticking, so
        // removing an annotation ran once a second, and removing an
        // annotation dismisses its callout.  Tapping either pin popped a
        // callout that vanished within the second — on the screen whose whole
        // job is telling you where to walk.
        //
        // MKPointAnnotation's coordinate/title/subtitle are KVO-compliant, so
        // mutating them moves the pin and re-renders an OPEN callout in
        // place; the ticking age now updates inside the callout instead of
        // destroying it.  Writes are guarded so an unchanged value does not
        // churn the map.
        context.coordinator.syncAnnotations(on: mapView,
                                            rocket: rocketCoordinate,
                                            rocketSubtitle: rocketSubtitle,
                                            landing: predictedLandingCoordinate,
                                            landingSubtitle: predictedLandingSubtitle,
                                            pins: rocketPins)
        context.coordinator.syncSavedLandings(on: mapView, savedLandingPins)
        context.coordinator.syncDataOverlays(on: mapView,
                                             landing: predictedLandingCoordinate,
                                             uncertaintyRadiusM: predictedUncertaintyRadiusM,
                                             descentTrack: predictedDescentTrack,
                                             savedCircles: savedLandingCircles)

        // Update region if significantly different (avoid fighting user gestures)
        let centerDelta = abs(mapView.region.center.latitude - region.center.latitude) +
                          abs(mapView.region.center.longitude - region.center.longitude)
        if centerDelta > 0.0001 && !context.coordinator.userIsInteracting {
            // Snap large jumps (e.g. the first center from the default location
            // to the rocket); an animated cross-region setRegion streams tiles
            // along the whole path and visibly hitches. Animate small re-centers.
            mapView.setRegion(region, animated: centerDelta < 1.0)
        }
    }

    /// CLLocationCoordinate2D is not Equatable.  Exact compare is right here:
    /// the values come from the same upstream Doubles each pass, so equal
    /// means "genuinely did not move" and any real movement differs in the
    /// low bits.
    static func sameCoordinate(_ a: CLLocationCoordinate2D,
                               _ b: CLLocationCoordinate2D) -> Bool {
        a.latitude == b.latitude && a.longitude == b.longitude
    }

    /// Identity of the drawn uncertainty circle, so it is rebuilt only when
    /// it actually changes.
    struct CircleKey: Equatable {
        let lat: Double
        let lon: Double
        let radius: Double
    }

    func makeCoordinator() -> Coordinator {
        Coordinator(self)
    }

    /// Focused rocket: red, filled, drawn on top. The others: orange. Every
    /// rocket pin is `.required` so MapKit never hides one to declutter — a
    /// missing marker reads as a missing rocket.
    fileprivate static func style(_ view: MKMarkerAnnotationView, for pin: RocketPinAnnotation) {
        view.markerTintColor = pin.focused ? .systemRed : .systemOrange
        view.glyphImage = UIImage(systemName: pin.focused ? "location.fill" : "location")
        view.displayPriority = .required
        view.zPriority = pin.focused ? .max : .defaultUnselected
    }

    class Coordinator: NSObject, MKMapViewDelegate {
        var parent: RocketMapView
        var userIsInteracting = false
        /// Shared basemap overlay controller (swaps tiles only on source change).
        let basemap = BasemapOverlayController()

        // Long-lived annotations, mutated in place.  Held here rather than
        // recreated in updateUIView so a callout the operator opened survives
        // the next telemetry frame (#836 item 2).  One rocket pin per key:
        // added when its rocket joins the set, removed when it leaves, and
        // otherwise only ever mutated.
        fileprivate var rocketAnnotations: [RocketKey: RocketPinAnnotation] = [:]
        fileprivate let landingAnnotation = PredictedLandingAnnotation()
        var landingShown = false
        /// Saved-landing pins by `SavedLandingPin.id`, mutated in place like
        /// the rocket pins (a tick must not dismiss an open callout).
        fileprivate var savedAnnotations: [String: SavedLandingAnnotation] = [:]

        /// Key of the lone pin a fleet-less caller draws (`rocket:`). Rocket
        /// ID 0 is never a real rocket, so it cannot collide with one.
        static let singleRocketKey = RocketKey(networkID: 0, rocketID: 0)

        // Last drawn data-overlay inputs.
        var circleKey: CircleKey?
        var trackKey: [[Double]] = []
        var savedCircleKeys: [CircleKey] = []

        /// Add, move and remove the saved-landing pins in place.
        func syncSavedLandings(on mapView: RocketMapSurface, _ wanted: [SavedLandingPin]) {
            let ids = Set(wanted.map(\.id))
            for (id, a) in savedAnnotations where !ids.contains(id) {
                mapView.removeAnnotation(a)
                savedAnnotations[id] = nil
            }
            for pin in wanted {
                if let a = savedAnnotations[pin.id] {
                    if !RocketMapView.sameCoordinate(a.coordinate, pin.coordinate) { a.coordinate = pin.coordinate }
                    if a.title != pin.title { a.title = pin.title }
                    if a.subtitle != pin.subtitle { a.subtitle = pin.subtitle }
                } else {
                    let a = SavedLandingAnnotation()
                    a.coordinate = pin.coordinate
                    a.title = pin.title
                    a.subtitle = pin.subtitle
                    a.predicted = pin.predicted
                    savedAnnotations[pin.id] = a
                    mapView.addAnnotation(a)
                }
            }
        }

        /// Update the pins IN PLACE.  Callers must not remove and re-add
        /// them: removing an annotation dismisses its callout, and this runs
        /// on the parent's 1 Hz tick (#836 item 2).
        ///
        /// `pins`, when given, is the whole rocket set and `rocket:` is
        /// ignored; without it `rocket:` draws one pin titled "TinkerRocket".
        func syncAnnotations(on mapView: RocketMapSurface,
                             rocket: CLLocationCoordinate2D?,
                             rocketSubtitle: String?,
                             landing: CLLocationCoordinate2D?,
                             landingSubtitle: String?,
                             pins: [RocketMapPin]? = nil) {
            let wanted = pins ?? rocket.map {
                [RocketMapPin(key: Self.singleRocketKey, coordinate: $0, title: "TinkerRocket",
                              subtitle: rocketSubtitle, focused: true)]
            } ?? []
            syncRocketPins(on: mapView, wanted)

            if let landing {
                let a = landingAnnotation
                if !RocketMapView.sameCoordinate(a.coordinate, landing) { a.coordinate = landing }
                if a.title != "Predicted Landing" { a.title = "Predicted Landing" }
                if a.subtitle != landingSubtitle { a.subtitle = landingSubtitle }
                if !landingShown {
                    mapView.addAnnotation(a)
                    landingShown = true
                }
            } else if landingShown {
                mapView.removeAnnotation(landingAnnotation)
                landingShown = false
            }
        }

        /// Add a pin for each rocket that joined, remove the pin of each one
        /// that left, and move/retitle/restyle the rest in place.
        private func syncRocketPins(on mapView: RocketMapSurface, _ wanted: [RocketMapPin]) {
            let wantedKeys = Set(wanted.map(\.key))
            for (key, a) in rocketAnnotations where !wantedKeys.contains(key) {
                mapView.removeAnnotation(a)
                rocketAnnotations[key] = nil
            }
            for pin in wanted {
                if let a = rocketAnnotations[pin.key] {
                    if !RocketMapView.sameCoordinate(a.coordinate, pin.coordinate) { a.coordinate = pin.coordinate }
                    if a.title != pin.title { a.title = pin.title }
                    if a.subtitle != pin.subtitle { a.subtitle = pin.subtitle }
                    if a.focused != pin.focused {
                        a.focused = pin.focused
                        mapView.restyleRocketPin(a)
                    }
                } else {
                    let a = RocketPinAnnotation()
                    a.coordinate = pin.coordinate
                    a.title = pin.title
                    a.subtitle = pin.subtitle
                    a.focused = pin.focused
                    rocketAnnotations[pin.key] = a
                    mapView.addAnnotation(a)
                }
            }
        }

        /// Rebuild the data overlays only when their inputs change.  They
        /// have no callout to lose, but they were being torn down and
        /// re-added on the same 1 Hz tick — re-rendering a latched
        /// prediction that does not move.
        func syncDataOverlays(on mapView: RocketMapSurface,
                              landing: CLLocationCoordinate2D?,
                              uncertaintyRadiusM: Double,
                              descentTrack: [CLLocationCoordinate2D],
                              savedCircles: [CircleKey] = []) {
            let newCircle = landing.flatMap { c -> CircleKey? in
                uncertaintyRadiusM > 0
                    ? CircleKey(lat: c.latitude, lon: c.longitude, radius: uncertaintyRadiusM)
                    : nil
            }
            let newTrack = descentTrack.count >= 2
                ? descentTrack.map { [$0.latitude, $0.longitude] } : []
            guard newCircle != circleKey || newTrack != trackKey
                    || savedCircles != savedCircleKeys else { return }
            circleKey = newCircle
            trackKey = newTrack
            savedCircleKeys = savedCircles

            mapView.removeOverlays(mapView.drawnOverlays.filter { !($0 is MKTileOverlay) })

            // Saved landings' circles first, under the live prediction.
            for k in savedCircles {
                let c = MKCircle(center: CLLocationCoordinate2D(latitude: k.lat, longitude: k.lon),
                                 radius: k.radius)
                c.title = savedLandingCircleTitle
                mapView.addOverlay(c, level: .aboveLabels)
            }

            // Uncertainty circle (#191).  Added before the descent polyline
            // so the dashed track renders on top of the fill.
            if let k = newCircle {
                mapView.addOverlay(MKCircle(
                    center: CLLocationCoordinate2D(latitude: k.lat, longitude: k.lon),
                    radius: k.radius), level: .aboveLabels)
            }
            if descentTrack.count >= 2 {
                var coords = descentTrack
                let line = MKPolyline(coordinates: &coords, count: coords.count)
                line.title = "predicted-descent"
                mapView.addOverlay(line, level: .aboveLabels)
            }
        }

        init(_ parent: RocketMapView) {
            self.parent = parent
        }

        /// Same main-actor isolated-deinit trap as BasemapOverlayController
        /// below it — SwiftUI releases this Coordinator whenever the map
        /// screen goes away, so it is on the same hook.
        nonisolated deinit {}

        func mapView(_ mapView: MKMapView, regionWillChangeAnimated animated: Bool) {
            // Check if the change is user-initiated (gesture recognizer active)
            if let gestureRecognizers = mapView.subviews.first?.gestureRecognizers {
                for recognizer in gestureRecognizers {
                    if recognizer.state == .began || recognizer.state == .changed {
                        userIsInteracting = true
                        // #1068: a pan is the operator taking the camera. Stop
                        // following until they ask for it back (Recenter).
                        // Deferred off this callback: it runs inside a map
                        // region update, and writing SwiftUI state there is
                        // the same hazard regionDidChangeAnimated documents.
                        DispatchQueue.main.async { [weak self] in
                            self?.parent.followRocket = false
                        }
                        return
                    }
                }
            }
        }

        func mapView(_ mapView: MKMapView, regionDidChangeAnimated animated: Bool) {
            userIsInteracting = false
            // Defer the binding write to the next runloop so we never mutate
            // SwiftUI state during a view-update pass. updateUIView calls
            // setRegion(), which feeds back here; writing parent.region inline
            // triggers "Modifying state during view update" and a re-render
            // churn that freezes the map. Async breaks the cycle while still
            // tracking the map (so user pans aren't snapped back).
            DispatchQueue.main.async { [weak self] in
                self?.parent.region = mapView.region
            }
        }

        func mapView(_ mapView: MKMapView,
                     viewFor annotation: MKAnnotation) -> MKAnnotationView? {
            // nil = MapKit's own blue dot. Without this the fall-through
            // below would give the flyer's own position the red rocket pin,
            // i.e. two rockets on the map and no way to tell them apart.
            if annotation is MKUserLocation { return nil }
            if let saved = annotation as? SavedLandingAnnotation {
                let id = "SavedLandingPin"
                var view = mapView.dequeueReusableAnnotationView(withIdentifier: id)
                    as? MKMarkerAnnotationView
                if view == nil {
                    view = MKMarkerAnnotationView(annotation: annotation, reuseIdentifier: id)
                    view?.canShowCallout = true
                } else {
                    view?.annotation = annotation
                }
                view?.markerTintColor = UIColor(TRColor.savedLanding)
                view?.glyphImage = UIImage(systemName: saved.predicted ? "flag.fill" : "mappin")
                view?.displayPriority = .required
                return view
            }
            if annotation is PredictedLandingAnnotation {
                let id = "PredictedLandingPin"
                var view = mapView.dequeueReusableAnnotationView(withIdentifier: id)
                    as? MKMarkerAnnotationView
                if view == nil {
                    view = MKMarkerAnnotationView(annotation: annotation,
                                                   reuseIdentifier: id)
                    view?.glyphImage = UIImage(systemName: "flag.fill")
                    view?.markerTintColor = .systemGreen
                    view?.canShowCallout = true
                    // Or MapKit leaves it out next to a rocket's pin.
                    view?.displayPriority = .required
                } else {
                    view?.annotation = annotation
                }
                return view
            }
            let identifier = "RocketPin"
            var view = mapView.dequeueReusableAnnotationView(withIdentifier: identifier)
                as? MKMarkerAnnotationView
            if view == nil {
                view = MKMarkerAnnotationView(
                    annotation: annotation, reuseIdentifier: identifier
                )
                view?.canShowCallout = true
            } else {
                view?.annotation = annotation
            }
            if let view, let pin = annotation as? RocketPinAnnotation {
                RocketMapView.style(view, for: pin)
            }
            return view
        }

        func mapView(_ mapView: MKMapView,
                     rendererFor overlay: MKOverlay) -> MKOverlayRenderer {
            if let tile = overlay as? MKTileOverlay {
                return MKTileOverlayRenderer(tileOverlay: tile)
            }
            if let line = overlay as? MKPolyline,
               line.title == "predicted-descent" {
                let r = MKPolylineRenderer(polyline: line)
                r.strokeColor = .systemGreen.withAlphaComponent(0.85)
                r.lineWidth = 2.5
                r.lineDashPattern = [6, 6]  // dashed = "this is a prediction"
                return r
            }
            if let circle = overlay as? MKCircle, circle.title == savedLandingCircleTitle {
                let r = MKCircleRenderer(circle: circle)
                r.strokeColor = UIColor(TRColor.savedLanding).withAlphaComponent(0.7)
                r.lineWidth = 1.5
                r.fillColor = UIColor(TRColor.savedLanding).withAlphaComponent(0.10)
                return r
            }
            if let circle = overlay as? MKCircle {
                // Uncertainty disc around the predicted-landing pin (#191):
                // prediction-green like the pin/track, near-transparent fill
                // so the basemap stays readable during a recovery walk.
                let r = MKCircleRenderer(circle: circle)
                r.strokeColor = .systemGreen.withAlphaComponent(0.7)
                r.lineWidth = 1.5
                r.fillColor = .systemGreen.withAlphaComponent(0.12)
                return r
            }
            return MKOverlayRenderer(overlay: overlay)
        }
    }
}

// MARK: - Main Map View

struct MapView: View {
    @ObservedObject var device: BLEDevice
    @ObservedObject var locationManager: LocationManager
    /// The fleet's predictor (#1939).  This screen only reads it: the fleet
    /// attaches it for the whole connected session, so leaving the map keeps
    /// the prediction and the pad winds, and it predicts with the map closed.
    @ObservedObject var landingPredictor: LandingPredictor
    /// Source of the other rockets' pins. nil draws only `device`'s rocket.
    var fleet: BLEFleet? = nil
    /// The last three flights' landings, for the Saved Landings panel under
    /// the map (`LandingLog`).
    @ObservedObject var landingLog: LandingLog
    @AppStorage("showSavedLandings") private var showSavedLandings = false
    @AppStorage("unitSystem") private var unitSystem: UnitSystem = .imperial

    @StateObject private var layer = MapLayer()
    // Only a placeholder until onAppear picks the rocket or the phone; it is
    // never what the flyer sees unless both are unavailable.
    @State private var region = MKCoordinateRegion(
        center: CLLocationCoordinate2D(latitude: 37.334_900, longitude: -122.009_020),
        span: MKCoordinateSpan(latitudeDelta: 0.01, longitudeDelta: 0.01)
    )
    @State private var hasInitializedRegion = false
    /// #1068: keep following the rocket after the first fix, until the
    /// operator pans. `hasInitializedRegion` latched on that first fix and the
    /// camera then never moved again for the rest of the visit — a rocket
    /// drifting under canopy walked straight off the screen, and the only way
    /// to see it was the Recenter button, once per drift. Android has followed
    /// since its map shipped; this is the same rule, gesture-break included.
    @State private var followRocket = true
    @State private var hasCenteredOnPhone = false
    @State private var showOfflineMaps = false

    /// Always reads from the latched last-valid fix (#140), not raw
    /// telemetry — so a rocket-side GPS dropout or LoRa loss can't blank
    /// the marker.  A fresh BLE reconnect hydrates this from the fleet
    /// cache on the first telemetry packet.
    private var rocketCoordinate: CLLocationCoordinate2D? {
        device.lastValidRocketFix?.coordinate
    }

    var body: some View {
        VStack(spacing: 0) {
            mapLayer
            SavedLandingsPanel(
                landings: landingLog.landings,
                isShown: $showSavedLandings,
                userLocation: locationManager.userLocation,
                system: unitSystem,
                onSelect: centerOnSavedLanding)
        }
        .navigationTitle("Rocket Map")
        .navigationBarTitleDisplayMode(.inline)
        .brandedToolbar()
    }

    private var mapLayer: some View {
        ZStack(alignment: .topTrailing) {
            // TimelineView so the "last fix Ns ago" subtitle keeps ticking
            // even when telemetry has stopped arriving — without it the age
            // would freeze at whatever it was on the most recent re-render.
            TimelineView(.periodic(from: .now, by: 1.0)) { context in
                RocketMapView(
                    tileSource: layer.selection,
                    rocketCoordinate: rocketCoordinate,
                    rocketSubtitle: markerSubtitle(now: context.date),
                    rocketPins: rocketPins(now: context.date),
                    predictedLandingCoordinate: landingPredictor.prediction?.landing,
                    predictedLandingSubtitle: predictedSubtitle(now: context.date),
                    predictedDescentTrack: descentTrackCoords(),
                    predictedUncertaintyRadiusM: landingPredictor.prediction?.uncertaintyMeters ?? 0,
                    savedLandingPins: showSavedLandings
                        ? SavedLandingMapContent.pins(for: landingLog.landings, system: unitSystem) : [],
                    savedLandingCircles: showSavedLandings
                        ? SavedLandingMapContent.circles(for: landingLog.landings) : [],
                    region: $region,
                    followRocket: $followRocket
                )
            }
            .ignoresSafeArea(edges: .bottom)

            // Under each other, clear of the buttons at the top right.
            VStack(alignment: .leading, spacing: 6) {
                // Staleness badge — only shown while a prediction exists.
                // Ticks once a second so the age string stays live.
                if landingPredictor.prediction != nil {
                    TimelineView(.periodic(from: .now, by: 1.0)) { context in
                        predictionBadge(now: context.date)
                    }
                }
                if let fix = device.lastValidRocketFix {
                    RocketPlate(name: rocketPins(now: Date())?.first(where: \.focused)?.title, fix: fix,
                                phone: locationManager.userLocation,
                                padGapMs: { device.focusedPadGapMs })
                }
            }
            // Larger than this, the two cover the rocket in the middle of the map.
            .dynamicTypeSize(...DynamicTypeSize.xxLarge)
            .padding(.leading, 12)
            .padding(.top, 12)
            .padding(.trailing, 68)
            .frame(maxWidth: .infinity, alignment: .topLeading)

            // Offline indicator, out of the plates' way (as on Android).
            OfflinePill()
                .padding(12)
                .frame(maxWidth: .infinity, maxHeight: .infinity, alignment: .bottomTrailing)

            // Active source + attribution, so it's clear which provider renders.
            // The name carries the "(online)" marker too: this plate is the
            // one place the active basemap is always visible, so it is where
            // "this will go blank out of signal" belongs.
            MapSourcePlate(tileSource: layer.source)
            .padding(.leading, 12)
            .padding(.bottom, 12)
            .frame(maxWidth: .infinity, maxHeight: .infinity, alignment: .bottomLeading)

            // Floating control buttons
            VStack(spacing: 12) {
                // Map source picker + offline downloads (shared with Drift
                // Cast and the Saved Landings screen).
                MapSourceMenu(tileSource: layer.selection, showOfflineMaps: $showOfflineMaps)

                // Re-center on rocket — and resume following it (#1068).
                Button(action: {
                    followRocket = true
                    centerOnRocket()
                }) {
                    Image(systemName: "location.fill")
                        .font(.system(size: 20))
                        .foregroundColor(.blue)
                        .frame(width: 44, height: 44)
                        .background(.ultraThinMaterial)
                        .cornerRadius(10)
                        .shadow(radius: 2)
                }
            }
            .padding(.trailing, 12)
            .padding(.top, 12)
        }
        .onChange(of: device.lastValidRocketFix) { _ in
            layer.isAbout(rocketCoordinate)
            if !hasInitializedRegion {
                centerOnRocket()
                hasInitializedRegion = true
            } else if followRocket {
                // #1068: track it. centerOnRocket() re-spans, which would
                // fight a zoom the operator chose, so pan only.
                if let coordinate = rocketCoordinate {
                    region = MKCoordinateRegion(center: coordinate, span: region.span)
                }
            }
        }
        .onReceive(locationManager.$userLocation) { _ in
            // A cold GPS lands well after the map does; take the first fix,
            // but never over a rocket we are already showing.
            if rocketCoordinate == nil { centerOnPhone() }
            layer.isAbout(rocketCoordinate ?? locationManager.userLocation)
        }
        // Offline with no fix at all: the saved area, until there is one.
        .onReceive(layer.$area) { area in
            guard let area, rocketCoordinate == nil, !hasCenteredOnPhone else { return }
            region = area.mapRegion
        }
        .onAppear {
            locationManager.ask()
            centerOnRocket()
            if rocketCoordinate == nil { centerOnPhone() }
            layer.isAbout(rocketCoordinate ?? locationManager.userLocation)
        }
        .sheet(isPresented: $showOfflineMaps) {
            OfflineMapsView(suggestedCenter: region.center)
        }
    }

    /// SwiftUI badge displayed top-leading on the map.  Color-graded by
    /// staleness so a forgotten/frozen prediction doesn't read as live.
    @ViewBuilder
    private func predictionBadge(now: Date) -> some View {
        if let p = landingPredictor.prediction {
            let age = max(0, now.timeIntervalSince(p.sampleAt))
            let color: Color = p.snapshotSource == .latched
                ? .orange : AgeGrade.of(ageS: age, padGapMs: device.focusedPadGapMs).color
            HStack(spacing: 6) {
                Image(systemName: "flag.fill")
                    .foregroundColor(color)
                VStack(alignment: .leading, spacing: 2) {
                    Text(DriftPredictionText.title(radiusM: p.uncertaintyMeters, system: unitSystem))
                        .font(.caption.weight(.semibold))
                    ForEach(DriftPredictionText.lines(ageS: Int(age), landed: p.snapshotSource == .latched,
                                                      rough: p.isRough, winds: p.hasWinds), id: \.self) {
                        Text($0).font(.caption2.monospacedDigit())
                    }
                }
            }
            .accessibilityElement(children: .combine)
            .padding(.horizontal, 10)
            .padding(.vertical, 6)
            .background(.ultraThinMaterial)
            .cornerRadius(8)
            .shadow(radius: 2)
        }
    }

    /// Callout text under the predicted-landing pin.
    private func predictedSubtitle(now: Date) -> String? {
        guard let p = landingPredictor.prediction else { return nil }
        let age = max(0, Int(now.timeIntervalSince(p.sampleAt)))
        return DriftPredictionText.lines(ageS: age, landed: p.snapshotSource == .latched,
                                         rough: p.isRough, winds: p.hasWinds)
            .joined(separator: " · ")
    }

    /// Polyline coordinates for the predicted descent track.  The track
    /// itself is in (lat, lon) — drop altitude/time for the 2D overlay.
    private func descentTrackCoords() -> [CLLocationCoordinate2D] {
        guard let pts = landingPredictor.prediction?.descentTrack else { return [] }
        return pts.map { CLLocationCoordinate2D(latitude: $0.lat, longitude: $0.lon) }
    }

    /// A Saved Landings row: show that landing, and stop following the live
    /// rocket so its next fix does not pan away (Recenter resumes).
    private func centerOnSavedLanding(_ l: SavedLanding) {
        guard let target = SavedLandingMapContent.walkTarget(l) else { return }
        followRocket = false
        hasInitializedRegion = true
        region = MKCoordinateRegion(
            center: target, span: MKCoordinateSpan(latitudeDelta: 0.005, longitudeDelta: 0.005))
    }

    private func centerOnRocket() {
        guard let coordinate = rocketCoordinate else { return }
        region = MKCoordinateRegion(
            center: coordinate,
            span: MKCoordinateSpan(latitudeDelta: 0.005, longitudeDelta: 0.005)
        )
    }

    /// Opening point when the rocket has no fix yet — which is the normal
    /// case on the pad, where this screen is opened.  The phone knows where
    /// it is, so start there instead of on a default that is nowhere near
    /// the flyer.  Deliberately does NOT set `hasInitializedRegion`: the
    /// rocket's first fix must still take the camera.
    private func centerOnPhone() {
        guard !hasCenteredOnPhone,
              let coordinate = locationManager.userLocation,
              CLLocationCoordinate2DIsValid(coordinate) else { return }
        region = MKCoordinateRegion(
            center: coordinate,
            span: MKCoordinateSpan(latitudeDelta: 0.01, longitudeDelta: 0.01)
        )
        hasCenteredOnPhone = true
    }

    /// Callout text under the marker.  Shows sat count and the age of
    /// the fix so a stale marker can't be mistaken for a live one.
    private func markerSubtitle(now: Date) -> String? {
        guard let fix = device.lastValidRocketFix else { return nil }
        return fixSubtitle(fix, now: now)
    }

    private func fixSubtitle(_ fix: LastValidRocketFix, now: Date) -> String {
        let age = max(0, Int(now.timeIntervalSince(fix.fixDate)))
        // 0: a fix the base station remembered, which does not say.
        return (fix.numSats > 0 ? "\(fix.numSats) sats • " : "") + "\(formatAge(age)) ago"
    }

    /// A pin for every rocket of the dashboard that has a latched fix, titled
    /// with its name; the one this screen's link follows is highlighted.  A
    /// hidden one too: Hide takes a row away, and the pin is how the rocket is
    /// found.  Read from the fleet's fix cache, filtered to these rockets' keys:
    /// the cache also holds entries recorded under network 0 before an
    /// identity readback, which must not draw a second pin.
    private func rocketPins(now: Date) -> [RocketMapPin]? {
        guard let fleet else { return nil }
        let focused: RocketKey? = device.isBaseStation
            ? device.focusRocketID.map { RocketKey(networkID: device.networkID, rocketID: $0) }
            : (device.rocketID > 0 ? RocketKey(networkID: device.networkID, rocketID: device.rocketID) : nil)
        return Self.rocketPins(for: fleet.scopedRockets, fixes: fleet.lastValidRocketFixes,
                               focused: focused) { fixSubtitle($0, now: now) }
    }

    static func rocketPins(for subjects: [RocketSubject],
                           fixes: [RocketKey: LastValidRocketFix],
                           focused: RocketKey?,
                           subtitle: (LastValidRocketFix) -> String?) -> [RocketMapPin] {
        subjects.compactMap { subject in
            guard let key = subject.key, let fix = fixes[key] else { return nil }
            return RocketMapPin(key: key, coordinate: fix.coordinate, title: subject.name,
                                subtitle: subtitle(fix), focused: key == focused)
        }
    }

    /// Compact age string: bare seconds under a minute, M:SS or H:MM:SS
    /// above.  Avoids the "0:05" noise of the longer formatter on very
    /// fresh fixes where seconds is the only thing that matters.
    private func formatAge(_ seconds: Int) -> String {
        if seconds < 60 { return "\(seconds)s" }
        return formatElapsed(seconds: seconds)
    }
}

// MARK: - Where the rocket is, in words

/// The followed rocket's last fix, to walk to and to read out over the radio
/// (#2157 `T06-S7`). A tap copies or shares the position.
struct RocketPlate: View {
    /// Nil or empty: the only rocket, or one without a name.
    let name: String?
    let fix: LastValidRocketFix
    let phone: CLLocationCoordinate2D?
    /// The spacing the rocket keeps between frames right now; read again on every tick.
    var padGapMs: () -> Int = { 0 }
    @AppStorage("unitSystem") private var unitSystem: UnitSystem = .imperial

    var body: some View {
        let position = RocketPlateText.position(fix)
        Menu {
            Button { UIPasteboard.general.string = position } label: {
                Label("Copy Position", systemImage: "doc.on.doc")
            }
            ShareLink(item: position) { Label("Share Position", systemImage: "square.and.arrow.up") }
        } label: {
            // Inside the label: the open menu is not rebuilt every second.
            TimelineView(.periodic(from: .now, by: 1.0)) { plate(position, now: $0.date) }
        }
    }

    private func plate(_ position: String, now: Date) -> some View {
        let age = max(0, now.timeIntervalSince(fix.fixDate))
        return HStack(spacing: 6) {
            Image(systemName: "mappin").foregroundColor(AgeGrade.of(ageS: age, padGapMs: padGapMs()).color)
            VStack(alignment: .leading, spacing: 2) {
                if let name, !name.isEmpty { Text(name).font(.caption.weight(.semibold)) }
                Text(RocketPlateText.lastFix(ageS: age, sats: fix.numSats)).font(.caption2.monospacedDigit())
                if let phone {
                    Text(RocketPlateText.away(.init(from: phone, to: fix.coordinate), system: unitSystem))
                        .font(.caption.weight(.semibold).monospacedDigit())
                }
                Text(position).font(.system(.caption2, design: .monospaced))
            }
            .multilineTextAlignment(.leading)
        }
        .foregroundColor(.primary)
        .accessibilityElement(children: .combine)
        .padding(.horizontal, 10)
        .padding(.vertical, 6)
        .background(.ultraThinMaterial)
        .cornerRadius(8)
        .shadow(radius: 2)
    }
}

// MARK: - Preview

// Preview requires a connected BLEDevice — omitted for now.
