//
//  DriftCastView.swift
//  TinkerRocketApp
//
//  Reverse drift cast flight stabilization point calculator.
//  Computes where to steer the rocket at apogee so wind drift
//  during parachute descent lands it at the target location.
//

import SwiftUI
import MapKit
import CoreLocation
import SceneKit
import Combine

// MARK: - Map Representable

/// MapKit wrapper with tap gesture, annotations, and polyline overlays.
struct DriftCastMapView: UIViewRepresentable {
    @Binding var tileSource: TileSource
    var launchCoord: CLLocationCoordinate2D?
    var landingCoord: CLLocationCoordinate2D?
    var flightStabilizationCoord: CLLocationCoordinate2D?
    var descentTrack: [CLLocationCoordinate2D]
    var boostLine: [CLLocationCoordinate2D]
    @Binding var region: MKCoordinateRegion
    var onTap: ((CLLocationCoordinate2D) -> Void)?
    /// The green pin's title: a target here, a prediction in Drift Prediction.
    var landingTitle = "Landing Target"

    func makeUIView(context: Context) -> MKMapView {
        let mapView = MKMapView()
        mapView.delegate = context.coordinator
        mapView.mapType = tileSource.appleMapType
        mapView.setRegion(region, animated: false)
        context.coordinator.basemap.apply(tileSource, to: mapView)

        // Add tap gesture
        let tap = UITapGestureRecognizer(target: context.coordinator, action: #selector(Coordinator.handleTap(_:)))
        mapView.addGestureRecognizer(tap)

        return mapView
    }

    func updateUIView(_ mapView: MKMapView, context: Context) {
        if mapView.mapType != tileSource.appleMapType {
            mapView.mapType = tileSource.appleMapType
        }
        context.coordinator.basemap.apply(tileSource, to: mapView)

        context.coordinator.sync(self, on: mapView)

        // Update region if significantly different
        let centerDelta = abs(mapView.region.center.latitude - region.center.latitude) +
                          abs(mapView.region.center.longitude - region.center.longitude)
        if centerDelta > 0.0001 && !context.coordinator.userIsInteracting {
            mapView.setRegion(region, animated: true)
        }
    }

    func makeCoordinator() -> Coordinator {
        Coordinator(self)
    }

    class Coordinator: NSObject, MKMapViewDelegate {
        // The swiftlang/swift#87316 workaround, see BLEFleet.
        nonisolated deinit {}

        var parent: DriftCastMapView
        var userIsInteracting = false
        /// Shared basemap overlay controller (aligns Drift Cast with Rocket Map).
        let basemap = BasemapOverlayController()

        /// The pins on the map, by kind.
        private var pins: [String: MKPointAnnotation] = [:]
        /// The lines on the map: [latitude, longitude] of each point.
        private var lines: [[[Double]]] = [[], []]

        init(_ parent: DriftCastMapView) {
            self.parent = parent
        }

        /// The screen is drawn again with every turn of the phone (its compass),
        /// so only what changed is touched: a pin that is taken off the map and
        /// put back blinks (owner, 2026-12-30).
        func sync(_ new: DriftCastMapView, on mapView: RocketMapSurface) {
            for (kind, title, coord) in [("launch", "Launch Pad", new.launchCoord),
                                         ("landing", new.landingTitle, new.landingCoord),
                                         ("flight stabilization", "Flight Stabilization Point", new.flightStabilizationCoord)] {
                if let coord, let pin = pins[kind] {
                    if !RocketMapView.sameCoordinate(pin.coordinate, coord) { pin.coordinate = coord }
                    if pin.title != title { pin.title = title }
                } else if let coord {
                    let pin = MKPointAnnotation()
                    pin.coordinate = coord
                    pin.title = title
                    pin.subtitle = kind
                    pins[kind] = pin
                    mapView.addAnnotation(pin)
                } else if let pin = pins.removeValue(forKey: kind) {
                    mapView.removeAnnotation(pin)
                }
            }

            let wanted = [("descent", new.descentTrack), ("boost", new.boostLine)]
            let newLines = wanted.map { $0.1.map { [$0.latitude, $0.longitude] } }
            guard newLines != lines else { return }
            lines = newLines
            // The basemap's tiles stay.
            mapView.removeOverlays(mapView.drawnOverlays.filter { !($0 is MKTileOverlay) })
            for (kind, points) in wanted where points.count > 1 {
                let line = MKPolyline(coordinates: points, count: points.count)
                line.title = kind
                mapView.addOverlay(line, level: .aboveLabels)
            }
        }

        @objc func handleTap(_ gesture: UITapGestureRecognizer) {
            guard let mapView = gesture.view as? MKMapView else { return }
            let point = gesture.location(in: mapView)
            let coord = mapView.convert(point, toCoordinateFrom: mapView)
            parent.onTap?(coord)
        }

        func mapView(_ mapView: MKMapView, regionWillChangeAnimated animated: Bool) {
            if let gestureRecognizers = mapView.subviews.first?.gestureRecognizers {
                for recognizer in gestureRecognizers {
                    if recognizer.state == .began || recognizer.state == .changed {
                        userIsInteracting = true
                        return
                    }
                }
            }
        }

        func mapView(_ mapView: MKMapView, regionDidChangeAnimated animated: Bool) {
            parent.region = mapView.region
            userIsInteracting = false
        }

        func mapView(_ mapView: MKMapView, viewFor annotation: MKAnnotation) -> MKAnnotationView? {
            guard let pointAnn = annotation as? MKPointAnnotation else { return nil }

            let identifier = "DriftCastPin"
            var view = mapView.dequeueReusableAnnotationView(withIdentifier: identifier) as? MKMarkerAnnotationView
            if view == nil {
                view = MKMarkerAnnotationView(annotation: annotation, reuseIdentifier: identifier)
                view?.canShowCallout = true
            } else {
                view?.annotation = annotation
            }

            switch pointAnn.subtitle {
            case "launch":
                view?.markerTintColor = .systemRed
                view?.glyphImage = UIImage(systemName: "location.fill")
            case "landing":
                view?.markerTintColor = .systemGreen
                view?.glyphImage = UIImage(systemName: "flag.fill")
            case "flight stabilization":
                view?.markerTintColor = .systemBlue
                view?.glyphImage = UIImage(systemName: "scope")
            default:
                view?.markerTintColor = .systemGray
            }

            return view
        }

        func mapView(_ mapView: MKMapView, rendererFor overlay: MKOverlay) -> MKOverlayRenderer {
            if let tile = overlay as? MKTileOverlay {
                return MKTileOverlayRenderer(tileOverlay: tile)
            }
            if let polyline = overlay as? MKPolyline {
                let renderer = MKPolylineRenderer(polyline: polyline)
                if polyline.title == "descent" {
                    renderer.strokeColor = UIColor.systemPurple
                    renderer.lineWidth = 3
                } else if polyline.title == "boost" {
                    renderer.strokeColor = UIColor.systemBlue.withAlphaComponent(0.5)
                    renderer.lineWidth = 2
                    renderer.lineDashPattern = [8, 6]
                }
                return renderer
            }
            return MKOverlayRenderer(overlay: overlay)
        }
    }
}


// MARK: - 3D Trajectory View (SceneKit + ArcGIS Satellite Imagery)

/// Native SceneKit 3D view for visualizing the descent trajectory at altitude.
/// Uses cylinder segments for polylines, spheres for markers, and
/// ArcGIS satellite tiles (via URLSession) textured onto the ground plane.
/// Supports interactive rotation/zoom via allowsCameraControl.
struct Trajectory3DView: UIViewRepresentable {
    var result: FlightStabilizationResult?
    var unitSystem: UnitSystem

    func makeUIView(context: Context) -> SCNView {
        let scnView = SCNView()
        scnView.backgroundColor = UIColor(red: 0.04, green: 0.04, blue: 0.10, alpha: 1.0)
        scnView.allowsCameraControl = true
        scnView.autoenablesDefaultLighting = true
        scnView.antialiasingMode = .multisampling4X
        return scnView
    }

    func updateUIView(_ scnView: SCNView, context: Context) {
        guard let r = result else {
            scnView.scene = nil
            return
        }
        // Only rebuild if result changed
        let hash = "\(r.flightStabilizationLat),\(r.flightStabilizationLon),\(r.apogeeFt),\(unitSystem.rawValue)"
        if context.coordinator.lastHash != hash {
            context.coordinator.lastHash = hash
            let (scene, groundNode, extent) = Self.buildScene(for: r, unitSystem: unitSystem)
            scnView.scene = scene
            // Explicitly set the point of view so camera control works
            scnView.pointOfView = scene.rootNode.childNode(
                withName: "mainCamera", recursively: false)

            // Fetch ArcGIS satellite imagery asynchronously
            SceneGroundTexture.apply(
                refLat: r.launchLat, refLon: r.launchLon,
                extent: extent, groundNode: groundNode,
                sceneRoot: scene.rootNode
            )
        }
    }

    func makeCoordinator() -> Coordinator { Coordinator() }
    class Coordinator {
        // The swiftlang/swift#87316 workaround, see BLEFleet.
        nonisolated deinit {}

        var lastHash = ""
    }

    // MARK: - Geo Conversion

    /// Convert lat/lon/alt to local scene coordinates (meters).
    /// X = east, Y = up, Z = south (relative to launch pad origin).
    private static func localPos(lat: Double, lon: Double, altM: Double,
                                  refLat: Double, refLon: Double) -> SCNVector3 {
        let x = Float((lon - refLon) * 111_320 * cos(refLat * .pi / 180))
        let z = Float(-(lat - refLat) * 110_540)
        return SCNVector3(x, Float(altM), z)
    }

    // Ground texture lives in SceneGroundTexture (#838 item 1) — it used to
    // be a private copy in each of these two views, and when the app moved
    // off Esri only one copy was migrated.
    // MARK: - Scene Builder

    /// Build the 3D scene. Returns the scene, the ground node (for texture update),
    /// and the extent (for satellite fetch region).
    static func buildScene(for r: FlightStabilizationResult, unitSystem: UnitSystem) -> (SCNScene, SCNNode, Float) {
        let scene = SCNScene()
        let root = scene.rootNode
        let refLat = r.launchLat
        let refLon = r.launchLon
        let apogeeM = r.apogeeFt * 0.3048

        // Collect all positions for extent calculation
        let launchPos = SCNVector3(0, 0, 0)
        let flightStabilizationPos = localPos(lat: r.flightStabilizationLat, lon: r.flightStabilizationLon,
                                    altM: apogeeM, refLat: refLat, refLon: refLon)
        let landingPos = localPos(lat: r.forwardLandingLat, lon: r.forwardLandingLon,
                                   altM: 0, refLat: refLat, refLon: refLon)

        var trackPositions: [SCNVector3] = []
        for pt in r.descentTrack {
            trackPositions.append(localPos(lat: pt.lat, lon: pt.lon,
                                           altM: pt.altAglFt * 0.3048,
                                           refLat: refLat, refLon: refLon))
        }

        let allPos = [launchPos, flightStabilizationPos, landingPos] + trackPositions
        let xs = allPos.map(\.x), ys = allPos.map(\.y), zs = allPos.map(\.z)
        let extent = max(
            (xs.max()! - xs.min()!),
            (ys.max()! - ys.min()!),
            (zs.max()! - zs.min()!),
            100
        )
        let markerSize = CGFloat(extent * 0.016)

        // --- Ground plane (dark initially, satellite imagery applied async) ---
        let ground = SCNPlane(width: CGFloat(extent * 3), height: CGFloat(extent * 3))
        let groundMat = SCNMaterial()
        groundMat.diffuse.contents = UIColor(white: 0.10, alpha: 0.85)
        groundMat.isDoubleSided = true
        ground.materials = [groundMat]
        let groundNode = SCNNode(geometry: ground)
        groundNode.eulerAngles.x = -.pi / 2
        groundNode.name = "ground"
        root.addChildNode(groundNode)

        // --- Grid lines (shown until satellite imagery loads) ---
        let gridSpacing = Self.niceGridSpacing(extent)
        Self.addGroundGrid(to: root, extent: extent, spacing: gridSpacing)

        // --- Markers ---
        Self.addMarker(to: root, position: launchPos,
                       color: UIColor(red: 1.0, green: 0.42, blue: 0.42, alpha: 1),
                       radius: markerSize)
        Self.addMarker(to: root, position: landingPos,
                       color: UIColor(red: 0.32, green: 0.81, blue: 0.40, alpha: 1),
                       radius: markerSize)
        Self.addMarker(to: root, position: flightStabilizationPos,
                       color: UIColor(red: 0.30, green: 0.67, blue: 0.97, alpha: 1),
                       radius: markerSize * 1.3)

        // --- Descent track (purple tubes) ---
        if trackPositions.count >= 2 {
            Self.addTubeLine(to: root, points: trackPositions,
                            color: UIColor(red: 0.59, green: 0.46, blue: 0.98, alpha: 1),
                            radius: CGFloat(extent * 0.004))
        }

        // --- Boost trajectory (blue tubes from pad to flight stabilization) ---
        Self.addTubeLine(to: root, points: [launchPos, flightStabilizationPos],
                        color: UIColor(red: 0.30, green: 0.67, blue: 0.97, alpha: 0.5),
                        radius: CGFloat(extent * 0.002))

        // --- Vertical drop line (thin, from flight stabilization down to ground) ---
        let flightStabilizationGround = SCNVector3(flightStabilizationPos.x, 0, flightStabilizationPos.z)
        Self.addTubeLine(to: root, points: [flightStabilizationPos, flightStabilizationGround],
                        color: UIColor(red: 0.30, green: 0.67, blue: 0.97, alpha: 0.25),
                        radius: CGFloat(extent * 0.001))

        // --- Labels ---
        let labelScale = Float(extent * 0.0006)
        Self.addLabel(to: root, text: "Launch Pad",
                     position: SCNVector3(launchPos.x, Float(markerSize) * 2.5, launchPos.z),
                     color: .white, scale: labelScale)
        Self.addLabel(to: root, text: "Landing",
                     position: SCNVector3(landingPos.x, Float(markerSize) * 2.5, landingPos.z),
                     color: .white, scale: labelScale)
        Self.addLabel(to: root, text: "Flight Stabilization",
                     position: SCNVector3(flightStabilizationPos.x, flightStabilizationPos.y + Float(markerSize) * 2.5, flightStabilizationPos.z),
                     color: UIColor(red: 0.30, green: 0.67, blue: 0.97, alpha: 1), scale: labelScale)
        let altLabel = UnitFormatter.altitude(ftToM(r.apogeeFt), system: unitSystem) + " AGL"
        Self.addLabel(to: root, text: altLabel,
                     position: SCNVector3(flightStabilizationPos.x, flightStabilizationPos.y + Float(markerSize) * 1.0, flightStabilizationPos.z),
                     color: UIColor(white: 0.7, alpha: 1), scale: labelScale * 0.7)

        // --- Camera (side view, perpendicular to flight stabilization bearing) ---
        let camNode = SCNNode()
        camNode.name = "mainCamera"
        camNode.camera = SCNCamera()
        camNode.camera?.zFar = Double(extent * 20)
        camNode.camera?.zNear = Double(max(extent * 0.001, 0.1))
        camNode.camera?.fieldOfView = 50

        let cx = (xs.min()! + xs.max()!) / 2
        let cy = (ys.min()! + ys.max()!) / 2
        let cz = (zs.min()! + zs.max()!) / 2

        let trackAngle = atan2(flightStabilizationPos.x, -flightStabilizationPos.z)
        let viewAngle = trackAngle + .pi / 2
        let dist = extent * 1.8
        camNode.position = SCNVector3(
            cx + dist * sin(viewAngle),
            cy + dist * 0.4,
            cz - dist * cos(viewAngle)
        )
        camNode.look(at: SCNVector3(cx, cy, cz))
        root.addChildNode(camNode)

        // --- Lighting ---
        let ambientNode = SCNNode()
        ambientNode.light = SCNLight()
        ambientNode.light?.type = .ambient
        ambientNode.light?.intensity = 700
        ambientNode.light?.color = UIColor(white: 1.0, alpha: 1)
        root.addChildNode(ambientNode)

        let dirNode = SCNNode()
        dirNode.light = SCNLight()
        dirNode.light?.type = .directional
        dirNode.light?.intensity = 600
        dirNode.position = SCNVector3(0, Float(extent), 0)
        dirNode.look(at: SCNVector3(cx, 0, cz))
        root.addChildNode(dirNode)

        return (scene, groundNode, extent)
    }

    // MARK: - Scene Helpers

    private static func addMarker(to parent: SCNNode, position: SCNVector3,
                                   color: UIColor, radius: CGFloat) {
        let geo = SCNSphere(radius: radius)
        geo.segmentCount = 24
        let mat = SCNMaterial()
        mat.diffuse.contents = color
        mat.emission.contents = color.withAlphaComponent(0.5)
        geo.materials = [mat]
        let node = SCNNode(geometry: geo)
        node.position = position
        parent.addChildNode(node)
    }

    private static func addTubeLine(to parent: SCNNode, points: [SCNVector3],
                                     color: UIColor, radius: CGFloat) {
        guard points.count >= 2 else { return }
        for i in 0..<(points.count - 1) {
            let a = points[i], b = points[i + 1]
            let dx = b.x - a.x, dy = b.y - a.y, dz = b.z - a.z
            let len = sqrt(dx * dx + dy * dy + dz * dz)
            guard len > 0.01 else { continue }

            let cyl = SCNCylinder(radius: radius, height: CGFloat(len))
            let mat = SCNMaterial()
            mat.diffuse.contents = color
            mat.emission.contents = color.withAlphaComponent(0.4)
            cyl.materials = [mat]

            let node = SCNNode(geometry: cyl)
            node.position = SCNVector3(
                (a.x + b.x) / 2,
                (a.y + b.y) / 2,
                (a.z + b.z) / 2
            )
            node.look(at: SCNVector3(b.x, b.y, b.z),
                      up: SCNVector3(0, 1, 0),
                      localFront: SCNVector3(0, 1, 0))
            parent.addChildNode(node)
        }
    }

    private static func addLabel(to parent: SCNNode, text: String,
                                  position: SCNVector3, color: UIColor, scale: Float) {
        let textGeo = SCNText(string: text, extrusionDepth: 0.3)
        textGeo.font = UIFont.systemFont(ofSize: 10, weight: .bold)
        let mat = SCNMaterial()
        mat.diffuse.contents = color
        mat.emission.contents = color
        textGeo.materials = [mat]
        textGeo.flatness = 0.1

        let node = SCNNode(geometry: textGeo)
        let (minBound, maxBound) = node.boundingBox
        let midX = (maxBound.x - minBound.x) / 2
        node.pivot = SCNMatrix4MakeTranslation(midX + minBound.x, 0, 0)
        node.position = position
        node.scale = SCNVector3(scale, scale, scale)
        node.constraints = [SCNBillboardConstraint()]
        parent.addChildNode(node)
    }

    private static func niceGridSpacing(_ extent: Float) -> Float {
        let target = extent / 6
        let mag = pow(10, floor(log10(target)))
        let norm = target / mag
        if norm < 2 { return mag }
        if norm < 5 { return 2 * mag }
        return 5 * mag
    }

    private static func addGroundGrid(to parent: SCNNode, extent: Float, spacing: Float) {
        let half = extent * 1.2
        let gridY: Float = 0.05
        let color = UIColor(white: 0.3, alpha: 0.8)

        var vertices: [SCNVector3] = []
        var indices: [Int32] = []
        var idx: Int32 = 0

        var z = -half
        while z <= half {
            vertices.append(SCNVector3(-half, gridY, z))
            vertices.append(SCNVector3(half, gridY, z))
            indices.append(idx); indices.append(idx + 1)
            idx += 2
            z += spacing
        }
        var x = -half
        while x <= half {
            vertices.append(SCNVector3(x, gridY, -half))
            vertices.append(SCNVector3(x, gridY, half))
            indices.append(idx); indices.append(idx + 1)
            idx += 2
            x += spacing
        }

        let src = SCNGeometrySource(vertices: vertices)
        let elem = SCNGeometryElement(indices: indices, primitiveType: .line)
        let geo = SCNGeometry(sources: [src], elements: [elem])
        let mat = SCNMaterial()
        mat.diffuse.contents = color
        mat.emission.contents = color
        mat.isDoubleSided = true
        geo.materials = [mat]

        let node = SCNNode(geometry: geo)
        node.name = "groundGrid"
        parent.addChildNode(node)
    }
}


// MARK: - Main Drift Cast View

struct DriftCastView: View {
    /// Optional: Reverse Drift Cast runs as a standalone wind/trajectory tool
    /// with no live device (#42).  Only "Send to Unit" needs a connection, and
    /// that control (DriftCastSendButton) is shown only when a device exists.
    var device: BLEDevice?
    /// The rocket the cast is for (from a rocket's Flight stabilization settings); nil =
    /// the active board's rocket.
    var rocketId: UUID? = nil
    @Environment(\.dismiss) var dismiss

    /// The rocket's recovery fields (#191, docs/plans/rockets-and-devices.md):
    /// apogee, rates and main deploy are seeded from it on open and valid
    /// edits are written back. With no rocket the @AppStorage globals below
    /// stand alone.
    /// Injected at the app root, so it survives the sheet boundary.
    @EnvironmentObject var profileStore: RocketProfileStore

    // Display units (#160).  DriftCast is feet/knots-native (winds-aloft
    // convention); only the result readouts respect this toggle — the wind
    // profile table and ft/fps inputs stay as-is.
    @AppStorage("unitSystem") private var unitSystem: UnitSystem = .imperial

    // Map state
    @StateObject private var layer = MapLayer()
    @State private var showOfflineMaps = false
    /// Per-open guard: auto-seed launch/landing + map from the first GPS fix
    /// once each time the view opens, unless the user has already acted.
    @State private var didAutoSeed = false
    @State private var mapRegion = MKCoordinateRegion(
        center: CLLocationCoordinate2D(latitude: 37.7608, longitude: -75.7446),
        span: MKCoordinateSpan(latitudeDelta: 0.05, longitudeDelta: 0.05)
    )
    @State private var tapMode: TapMode = .launch

    // Input fields (persisted).  The LAUNCH point re-seeds from the phone's
    // GPS on each open (applyCurrentLocation — the phone is at the pad); the
    // LANDING point is the saved target and is seeded only while blank
    // (#1075, Android's DriftCastScreen is the reference).  The persisted
    // values are the fallback when no GPS fix is available, and hold any
    // edits made within a session.
    @AppStorage("dc_launchLat") private var launchLat: String = ""
    @AppStorage("dc_launchLon") private var launchLon: String = ""
    @AppStorage("dc_landingLat") private var landingLat: String = ""
    @AppStorage("dc_landingLon") private var landingLon: String = ""
    @AppStorage("dc_apogeeFt") private var apogeeFt: String = "10000"
    @AppStorage("dc_drogueRate") private var drogueRate: String = "60"
    @AppStorage("dc_mainRate") private var mainRate: String = "18"
    @AppStorage("dc_mainDeploy") private var mainDeploy: String = "700"
    @AppStorage("dc_maxSteering") private var maxSteering: String = "25"

    // Launch time (default: next hour from now)
    @State private var launchTime: Date = {
        let now = Date()
        let calendar = Calendar.current
        let comps = calendar.dateComponents([.year, .month, .day, .hour], from: now)
        let hourStart = calendar.date(from: comps) ?? now
        return hourStart.addingTimeInterval(3600)
    }()

    // 3D view toggle
    @State private var show3D = false

    // Compute state
    @State private var result: FlightStabilizationResult?
    @State private var isComputing = false
    @State private var errorMessage: String?

    // Phone GPS — seeds the launch/landing points on first open and backs the
    // "Use GPS" button.  Reuses the app's delegate-backed manager so we get a
    // real fix asynchronously, rather than whatever a bare CLLocationManager
    // happened to have cached.
    @StateObject private var locationManager = LocationManager()

    enum TapMode: String, CaseIterable {
        case launch = "Set Launch"
        case landing = "Set Landing"
    }

    // MARK: - Computed Properties

    private var launchCoord: CLLocationCoordinate2D? {
        guard let lat = Double(launchLat), let lon = Double(launchLon) else { return nil }
        return CLLocationCoordinate2D(latitude: lat, longitude: lon)
    }

    private var landingCoord: CLLocationCoordinate2D? {
        guard let lat = Double(landingLat), let lon = Double(landingLon) else { return nil }
        return CLLocationCoordinate2D(latitude: lat, longitude: lon)
    }

    private var flightStabilizationCoord: CLLocationCoordinate2D? {
        guard let r = result else { return nil }
        return CLLocationCoordinate2D(latitude: r.flightStabilizationLat, longitude: r.flightStabilizationLon)
    }

    private var descentTrackCoords: [CLLocationCoordinate2D] {
        guard let r = result else { return [] }
        return r.descentTrack.map { CLLocationCoordinate2D(latitude: $0.lat, longitude: $0.lon) }
    }

    private var boostLineCoords: [CLLocationCoordinate2D] {
        guard let launch = launchCoord, let flightStabilization = flightStabilizationCoord else { return [] }
        return [launch, flightStabilization]
    }

    private var inputsValid: Bool {
        guard let _ = Double(launchLat), let _ = Double(launchLon),
              let _ = Double(landingLat), let _ = Double(landingLon),
              let a = Double(apogeeFt), a > 0,
              let m = Double(mainRate), m > 0,
              let ms = Double(maxSteering), ms > 0 else {
            return false
        }
        // The two fields a rocket with no drogue does not show.
        guard castHasDrogue else { return true }
        guard let d = Double(drogueRate), d > 0,
              let md = Double(mainDeploy), md > 0 else {
            return false
        }
        return true
    }

    // MARK: - Body

    var body: some View {
        NavigationView {
            ScrollView {
                VStack(spacing: 0) {
                    // Map section
                    mapSection

                    // Form sections
                    formContent
                }
            }
            .background(Color(.systemGroupedBackground))
            .navigationTitle("Reverse Drift Cast")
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
                locationManager.ask()
                locationManager.startUpdates()
                seedFromRocket()
                layer.isAbout(launchCoord)
            }
            .onChange(of: launchLat) { _ in layer.isAbout(launchCoord) }
            .onChange(of: launchLon) { _ in layer.isAbout(launchCoord) }
            // Offline with no pad yet: the saved area.
            .onReceive(layer.$area) { area in
                if let area, launchCoord == nil { mapRegion = area.mapRegion }
            }
            .onDisappear { locationManager.stopUpdates() }
            // Seed from the first GPS fix once per open: the launch point every
            // time, the landing point only while it is still blank (#1075) —
            // never clobber a target the user typed or one restored from a
            // previous session.
            .onReceive(locationManager.$userLocation) { coord in
                guard let coord = coord, !didAutoSeed else { return }
                didAutoSeed = true
                applyCurrentLocation(coord)
            }
            // #191: valid descent-field edits flow back into the rocket.
            // Fires per keystroke, so unparseable / non-positive mid-edit
            // strings are skipped; the same-value guard inside swallows the
            // echo from seedFromRocket().
            .onChange(of: apogeeFt) { writeBackToRocket(\.apogeeAglFt, $0) }
            .onChange(of: drogueRate) { writeBackToRocket(\.drogueRateFps, $0) }
            .onChange(of: mainRate) { writeBackToRocket(\.mainRateFps, $0) }
            .onChange(of: mainDeploy) { writeBackToRocket(\.mainDeployAltAglFt, $0) }
            .sheet(isPresented: $showOfflineMaps) {
                OfflineMapsView(suggestedCenter: mapRegion.center)
            }
        }
    }

    // MARK: - Map Section

    private var mapSection: some View {
        VStack(spacing: 0) {
            // Tap mode picker + 3D toggle
            HStack {
                if !show3D {
                    Picker("Tap Mode", selection: $tapMode) {
                        ForEach(TapMode.allCases, id: \.self) { mode in
                            Text(mode.rawValue)
                        }
                    }
                    .pickerStyle(.segmented)
                } else {
                    Spacer()
                }

                // Basemap source + offline downloads (shared with Rocket Map).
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
                        .padding(.horizontal, 10)
                        .padding(.vertical, 6)
                        .background(Color.blue.opacity(0.2))
                        .foregroundColor(.blue)
                        .cornerRadius(8)
                }

                Button(action: { show3D.toggle() }) {
                    Label(show3D ? "2D" : "3D",
                          systemImage: show3D ? "map" : "cube")
                        .font(.caption.bold())
                        .padding(.horizontal, 10)
                        .padding(.vertical, 6)
                        .background(show3D ? Color.purple.opacity(0.2) : Color.blue.opacity(0.2))
                        .foregroundColor(show3D ? .purple : .blue)
                        .cornerRadius(8)
                }
            }
            .padding(.horizontal)
            .padding(.vertical, 8)

            // Map view: 2D or 3D (offline pill overlaid on top).
            ZStack(alignment: .top) {
                if show3D {
                    Trajectory3DView(result: result, unitSystem: unitSystem)
                        .frame(height: 350)
                        .clipShape(RoundedRectangle(cornerRadius: 12))
                        .padding(.horizontal)
                } else {
                    DriftCastMapView(
                        tileSource: layer.selection,
                        launchCoord: launchCoord,
                        landingCoord: landingCoord,
                        flightStabilizationCoord: flightStabilizationCoord,
                        descentTrack: descentTrackCoords,
                        boostLine: boostLineCoords,
                        region: $mapRegion,
                        onTap: { coord in
                            handleMapTap(coord)
                        }
                    )
                    .frame(height: 250)
                    .cornerRadius(12)
                    .padding(.horizontal)
                }
                OfflinePill()
                    .padding(.top, 8)
            }
        }
    }

    // MARK: - Form Content

    private var formContent: some View {
        VStack(spacing: 16) {
            // Coordinates
            sectionCard(title: "Launch Point") {
                coordRow(label: "Latitude", value: $launchLat, color: .red)
                coordRow(label: "Longitude", value: $launchLon, color: .red)
            }

            sectionCard(title: "Landing Point") {
                coordRow(label: "Latitude", value: $landingLat, color: .green)
                coordRow(label: "Longitude", value: $landingLon, color: .green)
            }

            // Flight parameters
            sectionCard(title: "Flight Parameters") {
                paramRow(label: "Apogee", value: $apogeeFt, unit: "ft AGL")
                // A rocket with no drogue (its Recovery's Drogue switch) comes
                // down at one rate.
                if castHasDrogue {
                    paramRow(label: "Drogue rate", value: $drogueRate, unit: "fps")
                    paramRow(label: "Main rate", value: $mainRate, unit: "fps")
                    if let main = castMain {
                        PyroMainRow(main: main)
                    } else {
                        paramRow(label: "Main deploy", value: $mainDeploy, unit: "ft")
                    }
                } else {
                    paramRow(label: "Descent rate", value: $mainRate, unit: "fps")
                }
                if let r = castRocket {
                    Text("From \u{201C}\(r.name)\u{201D}; edits save to the rocket.")
                        .font(.caption2)
                        .foregroundColor(.secondary)
                        .frame(maxWidth: .infinity, alignment: .leading)
                }
                paramRow(label: "Max steering", value: $maxSteering, unit: "°")

                DatePicker("Launch time",
                           selection: $launchTime,
                           displayedComponents: [.date, .hourAndMinute])
                    .datePickerStyle(.compact)
            }

            // Compute button
            Button(action: compute) {
                HStack {
                    if isComputing {
                        ProgressView()
                            .tint(.white)
                    }
                    Text(isComputing ? "COMPUTING..." : "COMPUTE")
                        .fontWeight(.bold)
                }
                .frame(maxWidth: .infinity)
                .padding()
                .background(inputsValid && !isComputing ? Color.red : Color.gray)
                .foregroundColor(.white)
                .cornerRadius(10)
            }
            .disabled(!inputsValid || isComputing)
            .padding(.horizontal)

            // Error
            if let error = errorMessage {
                Text(error)
                    .font(.caption)
                    .foregroundColor(.red)
                    .padding(.horizontal)
            }

            // Results
            if let r = result {
                resultsSection(r)
                windProfileSection(r.windProfile)

                // Send to unit — only when a device is connected (#42).  The
                // tool itself runs standalone; uploading flight stabilization needs a link.
                // The aim point is flown by flight stabilization, through the fins: boards
                // with fin servos only (AppFeatures.finControl).
                if let device = device, device.features.finControl {
                    DriftCastSendButton(device: device, result: r, unitSystem: unitSystem)
                }
            }
        }
        .padding(.top, 12)
    }

    // MARK: - Results Section

    private func resultsSection(_ r: FlightStabilizationResult) -> some View {
        sectionCard(title: "Results") {
            resultRow("Flight stabilization point",
                      String(format: "%.6f, %.6f", r.flightStabilizationLat, r.flightStabilizationLon))
            resultRow("Steering angle",
                      String(format: "%.1f° off vertical", r.steeringAngleDeg))
            resultRow("Steering bearing",
                      String(format: "%.0f°", r.steeringBearingDeg))

            HStack {
                Text("Status")
                    .foregroundColor(.secondary)
                Spacer()
                Text(r.feasible ? "FEASIBLE" : "INFEASIBLE")
                    .fontWeight(.bold)
                    .foregroundColor(r.feasible ? .green : .red)
            }

            if let reason = r.infeasibleReason {
                Text(reason)
                    .font(.caption)
                    .foregroundColor(.red)
            }

            resultRow("Descent time",
                      String(format: "%.0f s (%.1f min)", r.totalDescentTimeS, r.totalDescentTimeS / 60))
            resultRow("Total drift",
                      UnitFormatter.distance(r.totalDriftM, system: unitSystem))
            resultRow("Verification error",
                      UnitFormatter.distance(r.landingErrorM, system: unitSystem))
            resultRow("Ground elev",
                      UnitFormatter.altitude(ftToM(r.windProfile.groundElevFt), system: unitSystem) + " ASL")
        }
    }

    // MARK: - Wind Profile Section

    private func windProfileSection(_ wp: WindProfile) -> some View {
        sectionCard(title: "Wind Profile") {
            // Header
            HStack {
                Text("Alt (ft)")
                    .frame(width: 70, alignment: .trailing)
                Text("Speed (kts)")
                    .frame(width: 80, alignment: .trailing)
                Text("From (°)")
                    .frame(width: 70, alignment: .trailing)
            }
            .font(.caption.bold())
            .foregroundColor(.secondary)

            Divider()

            ForEach(wp.layers.indices, id: \.self) { i in
                let layer = wp.layers[i]
                HStack {
                    Text(String(format: "%.0f", layer.altFt))
                        .frame(width: 70, alignment: .trailing)
                    Text(String(format: "%.1f", layer.speedKts))
                        .frame(width: 80, alignment: .trailing)
                    Text(String(format: "%.0f", layer.directionDeg))
                        .frame(width: 70, alignment: .trailing)
                }
                .font(.system(.caption, design: .monospaced))
            }
        }
    }

    // MARK: - UI Helpers

    private func sectionCard<Content: View>(title: String, @ViewBuilder content: () -> Content) -> some View {
        VStack(alignment: .leading, spacing: 8) {
            Text(title.uppercased())
                .font(.caption.bold())
                .foregroundColor(.red)
                .tracking(1)

            VStack(spacing: 6) {
                content()
            }
        }
        .padding()
        .frame(maxWidth: .infinity, alignment: .leading)
        .background(Color(.secondarySystemGroupedBackground))
        .cornerRadius(12)
        .padding(.horizontal)
    }

    private func coordRow(label: String, value: Binding<String>, color: Color) -> some View {
        HStack {
            Text(label)
                .foregroundColor(color)
                .frame(width: 80, alignment: .trailing)
            TextField("0.0", text: value)
                .keyboardType(.numbersAndPunctuation)
                .multilineTextAlignment(.trailing)
                .font(.system(.body, design: .monospaced))
        }
    }

    private func paramRow(label: String, value: Binding<String>, unit: String) -> some View {
        HStack {
            Text(label)
                .foregroundColor(.secondary)
                .frame(width: 100, alignment: .trailing)
            TextField("0", text: value)
                .keyboardType(.decimalPad)
                .multilineTextAlignment(.trailing)
                .frame(width: 80)
                .font(.system(.body, design: .monospaced))
            Text(unit)
                .foregroundColor(.secondary)
                .frame(width: 50, alignment: .leading)
        }
    }

    private func resultRow(_ label: String, _ value: String) -> some View {
        HStack {
            Text(label)
                .foregroundColor(.secondary)
            Spacer()
            Text(value)
                .font(.system(.body, design: .monospaced))
        }
    }

    // MARK: - Actions

    private func handleMapTap(_ coord: CLLocationCoordinate2D) {
        didAutoSeed = true   // user is placing points — don't auto-seed over them
        if tapMode == .launch {
            launchLat = String(format: "%.6f", coord.latitude)
            launchLon = String(format: "%.6f", coord.longitude)
            // Auto-switch to landing mode
            tapMode = .landing
        } else {
            landingLat = String(format: "%.6f", coord.latitude)
            landingLon = String(format: "%.6f", coord.longitude)
        }
    }

    /// Center the map on the phone's current location and seed the launch point
    /// to it — and the landing point only while it is blank. Called once per open
    /// from the first GPS fix (see the onReceive guard), so "current location" is
    /// the launch default each time the tool opens — unless the user has already
    /// tapped/used GPS this session.
    private func applyCurrentLocation(_ coord: CLLocationCoordinate2D) {
        let lat = String(format: "%.6f", coord.latitude)
        let lon = String(format: "%.6f", coord.longitude)
        launchLat = lat;  launchLon = lon
        // #1075: these are @AppStorage fields and this runs on EVERY open, so an
        // unconditional write replaced a landing target saved in an earlier
        // session with the phone's own position. Android only seeds a blank
        // field; do the same.
        if landingLat.isEmpty || landingLon.isEmpty {
            landingLat = lat; landingLon = lon
        }
        mapRegion = MKCoordinateRegion(
            center: coord,
            span: MKCoordinateSpan(latitudeDelta: 0.02, longitudeDelta: 0.02)
        )
    }

    /// "Use GPS" button: snap the launch point to the phone's current location.
    /// (Landing is the target, so it's intentionally left untouched here.)
    private func useGPS() {
        guard let coord = locationManager.userLocation else { return }
        didAutoSeed = true   // explicit user action — suppress the auto-seed
        launchLat = String(format: "%.6f", coord.latitude)
        launchLon = String(format: "%.6f", coord.longitude)
        mapRegion = MKCoordinateRegion(
            center: coord,
            span: MKCoordinateSpan(latitudeDelta: 0.02, longitudeDelta: 0.02)
        )
    }

    // MARK: - Rocket sync (#191)

    /// The rocket this cast is for: the one given, else the active one.
    private var castRocket: Rocket? {
        profileStore.rocket(rocketId ?? profileStore.activeId)
    }

    /// Whether the cast flies two rates: the rocket's Drogue switch, and with
    /// no rocket (the fields stand alone) always.
    private var castHasDrogue: Bool { castRocket?.hasDrogue ?? true }

    /// The pyro channel that has the say about its main deploy height.
    private var castMain: PyroMain? { profileStore.settings(of: castRocket?.id)?.pyroMain }

    /// Mirror the rocket's recovery fields into the editable strings.
    /// Unconditional overwrite (unlike the GPS auto-seed): the rocket is the
    /// per-airframe source of truth, and any stale @AppStorage value it
    /// replaces here is exactly the cross-rocket bleed #191 removes.
    private func seedFromRocket() {
        guard let r = castRocket else { return }
        apogeeFt = formatFieldValue(r.apogeeAglFt)
        drogueRate = formatFieldValue(r.drogueRateFps)
        mainRate = formatFieldValue(r.mainRateFps)
        mainDeploy = formatFieldValue(r.mainDeployAltAglFt)
    }

    /// Persist a parsed-valid field edit into the rocket. Runs on every
    /// keystroke, so it must be tolerant: unparseable or non-positive mid-edit
    /// strings are ignored, and writing the value the rocket already holds is
    /// suppressed (blocks the seeding echo and pointless updatedAt bumps / disk
    /// writes).
    private func writeBackToRocket(_ kp: WritableKeyPath<Rocket, Double>, _ s: String) {
        guard let r = castRocket, let v = Double(s), v > 0, r[keyPath: kp] != v else { return }
        profileStore.updateRocket(r.id) { $0[keyPath: kp] = v }
    }

    /// Double → editable string, matching the stored value exactly so the
    /// seed → onChange → write-back round trip compares equal ("60" not "60.0").
    private func formatFieldValue(_ v: Double) -> String {
        v == v.rounded() ? String(Int(v)) : String(v)
    }

    private func compute() {
        guard let laLat = Double(launchLat), let laLon = Double(launchLon),
              let ldLat = Double(landingLat), let ldLon = Double(landingLon),
              let apo = Double(apogeeFt),
              let mRate = Double(mainRate),
              let maxSteer = Double(maxSteering) else { return }
        // No drogue: the one rate above the main deploy altitude too, which
        // then splits nothing.
        let rocket = castRocket
        let twoRates = rocket?.hasDrogue ?? true
        guard let dRate = twoRates ? Double(drogueRate) : mRate,
              let mDeploy = twoRates && castMain == nil ? Double(mainDeploy) : rocket?.mainDeployAltAglFt else { return }

        isComputing = true
        errorMessage = nil
        result = nil

        Task {
            do {
                let r = try await computeFlightStabilizationPoint(
                    launchLat: laLat,
                    launchLon: laLon,
                    landingLat: ldLat,
                    landingLon: ldLon,
                    apogeeAglFt: apo,
                    drogueRateFps: dRate,
                    mainRateFps: mRate,
                    mainDeployAglFt: mDeploy,
                    launchTimeUTC: launchTime,
                    maxSteeringDeg: maxSteer
                )

                await MainActor.run {
                    result = r
                    isComputing = false
                    fitMapToResults(r)
                }
            } catch {
                await MainActor.run {
                    errorMessage = error.localizedDescription
                    isComputing = false
                }
            }
        }
    }

    private func fitMapToResults(_ r: FlightStabilizationResult) {
        var coords: [CLLocationCoordinate2D] = []
        if let c = launchCoord { coords.append(c) }
        if let c = landingCoord { coords.append(c) }
        coords.append(CLLocationCoordinate2D(latitude: r.flightStabilizationLat, longitude: r.flightStabilizationLon))
        for tp in r.descentTrack {
            coords.append(CLLocationCoordinate2D(latitude: tp.lat, longitude: tp.lon))
        }

        guard !coords.isEmpty else { return }

        var minLat = coords.map(\.latitude).min()!
        var maxLat = coords.map(\.latitude).max()!
        var minLon = coords.map(\.longitude).min()!
        var maxLon = coords.map(\.longitude).max()!

        // Add padding
        let latPad = max((maxLat - minLat) * 0.2, 0.002)
        let lonPad = max((maxLon - minLon) * 0.2, 0.002)
        minLat -= latPad
        maxLat += latPad
        minLon -= lonPad
        maxLon += lonPad

        mapRegion = MKCoordinateRegion(
            center: CLLocationCoordinate2D(
                latitude: (minLat + maxLat) / 2,
                longitude: (minLon + maxLon) / 2
            ),
            span: MKCoordinateSpan(
                latitudeDelta: maxLat - minLat,
                longitudeDelta: maxLon - minLon
            )
        )
    }

}

// MARK: - Send-to-Unit Button

/// Send-to-unit control for the drift cast result.  Split out so it can hold an
/// `@ObservedObject` device — while the parent DriftCastView runs device-free
/// (#42).  Only rendered when a device is present.
///
/// #435: cmd 28 is now handled end-to-end, and success here is gated on the
/// FC's "guid_target" readback echo — NEVER on the send having gone through
/// (#376 taught us an unacknowledged "sent!" is a lie the operator flies on).
/// Direct rocket link: send (enabled only while connected AND after the FC's
/// target echo arrived — the baseline that makes frames attributable), then
/// wait up to 6 s. Verdicts come from the pure FlightStabilizationSendFlow: ACCEPTED +
/// GEO_ACTIVE + matching coordinates → green immediately; rejections and
/// mismatches are PROVISIONAL (an interleaved cmd-65 apply also bumps seq
/// with a stale rc) and settle at the timeout unless a genuine accept
/// upgrades them; silence → timeout.
/// Base-station link: relayed via cmd 50, but BS uplink is fire-and-retry
/// with no rocket ACK (#285) and the echo only rides the direct OC link —
/// so the BS path lands in a PERMANENT amber "sent, unconfirmed" state and
/// must never show green.
private struct DriftCastSendButton: View {
    @ObservedObject var device: BLEDevice
    let result: FlightStabilizationResult
    let unitSystem: UnitSystem

    private enum SendState: Equatable {
        case idle
        /// Waiting on the echo. The pure FlightStabilizationSendFlow (BLETypes.swift,
        /// unit-tested) owns ALL verdict attribution: baseline adoption,
        /// interleaved-cmd-65 provisional failures, confirm upgrades.
        case sending(FlightStabilizationSendFlow)
        case confirmed
        case failed(String)
        /// BS relay fired; delivery/acceptance unknowable (#285). Terminal.
        case sentUnconfirmedBS
    }

    @State private var sendState: SendState = .idle
    /// Invalidates in-flight timeout closures when a new send (or a result
    /// recompute) supersedes them.
    @State private var sendGeneration = 0

    /// Identity of the computed point — a recompute resets the state machine
    /// so a stale "accepted" can't hang next to a fresh, unsent point.
    private var resultKey: String {
        "\(result.flightStabilizationLat),\(result.flightStabilizationLon),\(result.apogeeFt)"
    }

    private var isSending: Bool {
        if case .sending = sendState { return true }
        return false
    }

    private var canSend: Bool {
        // isConnected: sendRawCommand silently drops when disconnected, and a
        // "sent" that never left the phone must not be able to turn green off
        // a stale reconnect echo.
        guard result.feasible, !isSending, device.isConnected else { return false }
        if device.isBaseStation { return device.focusRocketID != nil }
        // Direct link: require the FC's target echo before allowing a send —
        // it IS the confirmation channel (pre-#435 firmware never sends it,
        // and sending without a baseline invites stale-frame misattribution).
        return device.flightStabilizationTargetEcho != nil
    }

    var body: some View {
        VStack(spacing: 6) {
            Button(action: send) {
                HStack {
                    if isSending { ProgressView().tint(.white) }
                    Label(buttonTitle, systemImage: buttonIcon)
                        .fontWeight(.bold)
                }
                .frame(maxWidth: .infinity)
                .padding()
                .background(buttonColor)
                .foregroundColor(.white)
                .cornerRadius(10)
            }
            .disabled(!canSend)

            statusCaption

            if !result.feasible {
                Label("Infeasible result. Recompute before sending.",
                      systemImage: "exclamationmark.triangle")
                    .font(.caption)
                    .foregroundColor(.orange)
                    .frame(maxWidth: .infinity, alignment: .leading)
            } else if device.isBaseStation && device.focusRocketID == nil {
                Label("The base station has no rocket selected. Select one on the dashboard first.",
                      systemImage: "exclamationmark.triangle")
                    .font(.caption)
                    .foregroundColor(.orange)
                    .frame(maxWidth: .infinity, alignment: .leading)
            } else if !device.isConnected {
                Label("Not connected. Reconnect before sending.",
                      systemImage: "exclamationmark.triangle")
                    .font(.caption)
                    .foregroundColor(.orange)
                    .frame(maxWidth: .infinity, alignment: .leading)
            } else if !device.isBaseStation && device.flightStabilizationTargetEcho == nil {
                Label("Waiting for the rocket's target state; sending unlocks when it arrives. Older firmware can't confirm an aim point.",
                      systemImage: "hourglass")
                    .font(.caption)
                    .foregroundColor(.secondary)
                    .frame(maxWidth: .infinity, alignment: .leading)
            }

            // Live FC-side target state (#435 decision 5): the rocket's
            // flight stabilization settings carry a target of their own, and sending them
            // visibly wipes a previously sent Drift-Cast point right here.
            if let echo = device.flightStabilizationTargetEcho {
                HStack {
                    Text("Unit target")
                        .foregroundColor(.secondary)
                    Spacer()
                    Text(unitTargetLabel(echo))
                        .fontWeight(.medium)
                }
                .font(.caption)
            }

            // The flight computer's own word ("gen"), not the out computer's
            // copy: a lost flight stabilization send must not read as "on" here.
            if device.rocketConfig?.flightStabilizationEnabledOnFlightComputer == false {
                Label("Flight stabilization is OFF on this board. Turn it on or the aim point won't fly.",
                      systemImage: "exclamationmark.triangle")
                    .font(.caption)
                    .foregroundColor(.orange)
                    .frame(maxWidth: .infinity, alignment: .leading)
            }
        }
        .padding(.horizontal)
        .padding(.bottom, 20)
        .onReceive(device.$flightStabilizationTargetEcho) { echo in
            handleEcho(echo)
        }
        .onChange(of: resultKey) { _ in
            sendGeneration += 1
            sendState = .idle
        }
    }

    // MARK: State-dependent chrome

    private var buttonTitle: String {
        switch sendState {
        case .idle, .failed:      return "Send to Unit"
        case .sending:            return "Waiting for rocket…"
        case .confirmed:          return "Accepted by rocket"
        case .sentUnconfirmedBS:  return "Sent via radio — unconfirmed"
        }
    }

    private var buttonIcon: String {
        switch sendState {
        case .idle, .failed, .sending: return "antenna.radiowaves.left.and.right"
        case .confirmed:               return "checkmark.circle.fill"
        case .sentUnconfirmedBS:       return "questionmark.circle"
        }
    }

    private var buttonColor: Color {
        if !canSend && !isSending && sendState != .confirmed
            && sendState != .sentUnconfirmedBS { return .gray }
        switch sendState {
        case .idle, .failed:      return .red
        case .sending:            return .gray
        case .confirmed:          return .green
        case .sentUnconfirmedBS:  return .orange
        }
    }

    @ViewBuilder
    private var statusCaption: some View {
        switch sendState {
        case .idle, .sending:
            EmptyView()
        case .confirmed:
            // "Accepted", never "locked": the FC re-converts against the
            // frozen GNSS reference at launch, and the rocket's flight stabilization
            // settings, sent later, still overwrite the point (watch the Unit
            // target row).
            Label("Rocket accepted the aim point for Station-Keep. A settings push or reboot clears it, so recheck Unit target before launch.",
                  systemImage: "checkmark.circle")
                .font(.caption)
                .foregroundColor(.green)
                .frame(maxWidth: .infinity, alignment: .leading)
        case .failed(let reason):
            Label(reason, systemImage: "xmark.octagon")
                .font(.caption)
                .foregroundColor(.red)
                .frame(maxWidth: .infinity, alignment: .leading)
        case .sentUnconfirmedBS:
            Label("Sent via base station. Delivery and acceptance UNCONFIRMED: the radio link has no acknowledgment. Verify over a direct connection, or fly the target in the rocket's settings.",
                  systemImage: "exclamationmark.triangle")
                .font(.caption)
                .foregroundColor(.orange)
                .frame(maxWidth: .infinity, alignment: .leading)
        }
    }

    private func unitTargetLabel(_ echo: FlightStabilizationTargetEcho) -> String {
        switch echo.status {
        case FlightStabilizationTargetEcho.statusGeoActive:
            return String(format: "%.6f, %.6f (%@)", echo.lat, echo.lon,
                          UnitFormatter.altitude(Double(echo.altM), system: unitSystem))
        case FlightStabilizationTargetEcho.statusEnActive:
            return "E/N point from the settings"
        default:
            return "none (overhead)"
        }
    }

    // MARK: Actions

    private func send() {
        guard canSend else { return }
        sendGeneration += 1
        let generation = sendGeneration
        let sentLat = result.flightStabilizationLat
        let sentLon = result.flightStabilizationLon
        let altM = Float(ftToM(result.apogeeFt))

        if device.isBaseStation {
            guard let rid = device.focusRocketID else { return }
            device.sendFlightStabilizationPointViaRelay(rid: rid, lat: sentLat, lon: sentLon,
                                             altitudeM: altM)
            sendState = .sentUnconfirmedBS   // terminal — never green (#285)
            return
        }

        // Direct rocket link: capture the baseline BEFORE sending. canSend
        // guarantees an echo exists, so the baseline is real; the -1 branch
        // stays as a defensive fallback the flow turns into baseline
        // adoption, never a verdict.
        let baseline = device.flightStabilizationTargetEcho?.seq ?? -1
        sendState = .sending(FlightStabilizationSendFlow(baselineSeq: baseline,
                                              sentLat: sentLat, sentLon: sentLon))
        device.sendFlightStabilizationPoint(lat: sentLat, lon: sentLon, altitudeM: altM)

        // 6 s budget: FC poll ~251 ms + status-query round trip + 20 ms JSON
        // pace, surviving one dropped poll cycle. Also when a provisional
        // rejection/mismatch was recorded (it may have been an interleaved
        // cmd-65 frame, not our verdict) — it settles as the failure HERE
        // unless a genuine accept upgraded the flow first.
        DispatchQueue.main.asyncAfter(deadline: .now() + 6) {
            guard sendGeneration == generation,
                  case .sending(var flow) = sendState else { return }
            flow.onTimeout()
            applyVerdict(of: flow)
        }
    }

    private func handleEcho(_ echo: FlightStabilizationTargetEcho?) {
        guard let echo, case .sending(var flow) = sendState else { return }
        flow.onEcho(echo)
        applyVerdict(of: flow)
    }

    private func applyVerdict(of flow: FlightStabilizationSendFlow) {
        switch flow.verdict {
        case .waiting:
            sendState = .sending(flow)   // keep the (possibly updated) flow
        case .confirmed:
            sendState = .confirmed
        case .failed(let reason):
            sendState = .failed(reason)
        }
    }
}

// MARK: - Preview

// Preview requires a connected BLEDevice — omitted for now.
