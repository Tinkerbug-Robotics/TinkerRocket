//
//  LocationManager.swift
//  TinkerRocketApp
//
//  Provides the phone's GPS location and compass heading for
//  computing direction and distance to the rocket.
//

import Foundation
import CoreLocation
import Combine

class LocationManager: NSObject, ObservableObject, CLLocationManagerDelegate {
    // The swiftlang/swift#87316 workaround, see BLEFleet.
    nonisolated deinit {}

    @Published var userLocation: CLLocationCoordinate2D?
    @Published var userAltitude: Double?  // Phone GPS altitude in meters (MSL)
    /// For the height of the rocket over the phone, which must not use
    /// `userAltitude`: the rocket's height is not above sea level.
    @Published var userHeight: PhoneHeight?
    @Published var userAccuracy: Double?  // Horizontal accuracy in meters; nil when invalid
    @Published var heading: Double = 0    // True north compass heading in degrees

    /// What the user said when the phone asked about location.
    enum Access {
        case notAsked, denied, allowed

        init(_ status: CLAuthorizationStatus) {
            switch status {
            case .authorizedWhenInUse, .authorizedAlways: self = .allowed
            case .notDetermined: self = .notAsked
            default: self = .denied
            }
        }
    }

    @Published private(set) var access: Access = .notAsked
    /// `access` is a test's, not the phone's.
    private let isAccessGiven: Bool

    private let manager = CLLocationManager()
    private var isRunning = false

    // Throttle state for reportFix(to:).  Lives here rather than in a global
    // because the fix and its cadence are this object's business, and it keeps
    // the sender free of shared mutable state.
    private var lastFixSentAt: Date?
    private var lastFixSentFrom: CLLocationCoordinate2D?

    /// Minimum wall time between phone-fix pushes while the operator stands
    /// still.  distanceFilter is 5 m, so an unthrottled push would put a BLE
    /// write and a log row on every few steps, competing with telemetry RX.
    private let fixMinInterval: TimeInterval = 30
    /// Movement that forces a push regardless of the interval — actually
    /// repositioning the base station should reach the log promptly.
    private let fixForceDistance: CLLocationDistance = 25

    override convenience init() { self.init(access: nil) }

    /// `access` is a seam for tests: the phone's own answer can't be set there.
    init(access: Access?) {
        isAccessGiven = access != nil
        super.init()
        self.access = access ?? Access(manager.authorizationStatus)
        manager.delegate = self
        manager.desiredAccuracy = kCLLocationAccuracyBest
        manager.distanceFilter = 5       // Update every 5 m
        manager.headingFilter = 2        // Update every 2° (was 1°, reduced to halve heading-driven redraws)
        // Nor is the phone asked here, as the app opens (`ask`).
        // Don't start updates until explicitly requested.
        // Previously started in init(), which caused continuous
        // @Published heading/location updates (and full DashboardView
        // re-renders) even when the data wasn't being used — a major
        // source of steady memory growth.
    }

    /// The phone asks about location, unless it did before. After a tap that
    /// needs it: the first Scan (a base station with no region yet does not
    /// transmit, and gets its region from the phone), a map or a drift page, or
    /// the line under the signal bars.
    func ask() { manager.requestWhenInUseAuthorization() }

    /// Start GPS + compass updates.  Call when the data is actually needed
    /// (e.g. connected to a base station that shows direction to rocket).
    func startUpdates() {
        guard !isRunning else { return }
        isRunning = true
        manager.startUpdatingLocation()
        manager.startUpdatingHeading()
    }

    /// Stop GPS + compass updates to conserve battery and prevent
    /// unnecessary @Published changes that trigger SwiftUI view redraws.
    func stopUpdates() {
        guard isRunning else { return }
        isRunning = false
        manager.stopUpdatingLocation()
        manager.stopUpdatingHeading()
    }

    // MARK: - Phone fix -> base station

    /// Push the current fix to `device` as BLE_BS_CMD_SET_PHONE_FIX, throttled.
    ///
    /// The base station is wherever the phone is, and the BS has no GNSS of
    /// its own, so this is the only way the range between the two ends ever
    /// reaches a log file. The BS writes the row only while a logging session
    /// is open, so calling this off-session costs one BLE write and nothing
    /// else. Safe to call on every location update.
    func reportFix(to device: BLEDevice) {
        guard let coord = userLocation, CLLocationCoordinate2DIsValid(coord) else { return }

        let now = Date()
        if let sentAt = lastFixSentAt, let from = lastFixSentFrom {
            let moved = CLLocation(latitude: from.latitude, longitude: from.longitude)
                .distance(from: CLLocation(latitude: coord.latitude, longitude: coord.longitude))
            if now.timeIntervalSince(sentAt) < fixMinInterval && moved < fixForceDistance {
                return
            }
        }
        lastFixSentAt = now
        lastFixSentFrom = coord

        // 47 == BLE_BS_CMD_SET_PHONE_FIX. Literal on purpose — see the note
        // in PhoneFixCodec about the CI parity sweep.
        device.sendRawCommand(47,
                              payload: PhoneFixCodec.encode(coord,
                                                            altitude: userAltitude,
                                                            accuracy: userAccuracy))
    }

    /// Drop the throttle so the next fix is pushed immediately.  Called on
    /// (re)connect: the fix at the START of a log is the one that matters, and
    /// a timestamp left over from the previous session could suppress it.
    func resetFixThrottle() {
        lastFixSentAt = nil
        lastFixSentFrom = nil
    }

    // MARK: - Phone region -> device (cmd 86)

    /// Look the current fix up in the region grid compiled into the app and
    /// send the code to `device` as cmd 86 when it differs from the last one
    /// sent there. The lookup runs on the phone; only the one-byte code
    /// leaves it. A border cell goes as 0 (unknown), so the device keeps what
    /// it has. Safe to call on every location update.
    func reportRegion(to device: BLEDevice) {
        // A board that is not connected forgets the region (cmd 86 is not
        // saved): its next connection gets it again.
        if !device.isConnected { device.phoneRegionSent = nil }
        guard let coord = userLocation, CLLocationCoordinate2DIsValid(coord),
              Self.regionFixUsable(accuracyM: userAccuracy,
                                   ageS: userFixTime.map { Date().timeIntervalSince($0) }) else { return }
        let cell = LoraRegion.lookup(lat: coord.latitude, lon: coord.longitude)
        guard device.isConnected else { return }
        let code = cell == LoraRegion.border ? LoraRegion.none : cell
        if device.phoneRegionSent == code { return }
        device.phoneRegionSent = code
        device.sendPhoneRegion(code)
    }

    /// #2031: a fix good enough to name the country: within 10 km (an
    /// approximate location still is) and under 10 minutes old, so a cached
    /// fix from a trip abroad never sets the region.
    static let regionMaxAccuracyM: Double = 10_000
    static let regionMaxAgeS: TimeInterval = 600
    static func regionFixUsable(accuracyM: Double?, ageS: TimeInterval?) -> Bool {
        guard let accuracyM, accuracyM >= 0, accuracyM <= regionMaxAccuracyM,
              let ageS, ageS <= regionMaxAgeS else { return false }
        return true
    }

    /// When the published fix was taken (CLLocation.timestamp).
    var userFixTime: Date?

    /// Send the region again on the next report: called on (re)connect, when
    /// the device has forgotten it (cmd 86 is not saved).
    func forgetRegionReport(for device: BLEDevice) {
        device.phoneRegionSent = nil
    }

    /// One fix without starting continuous updates, for a rocket connected
    /// straight to the phone. Only when the user already allowed location:
    /// this never asks.
    func requestOneFix() {
        switch manager.authorizationStatus {
        case .authorizedWhenInUse, .authorizedAlways:
            manager.requestLocation()
        default:
            break
        }
    }

    // MARK: - CLLocationManagerDelegate

    func locationManager(_ manager: CLLocationManager, didUpdateLocations locations: [CLLocation]) {
        if let loc = locations.last {
            userLocation = loc.coordinate
            if loc.verticalAccuracy >= 0 {
                userAltitude = loc.altitude
            } else {
                // #1087: negative vertical accuracy means the ALTITUDE is
                // invalid, exactly as the horizontal branch below treats
                // horizontalAccuracy. Without the else the last good altitude
                // stayed published, and cmd 47 kept sending it.
                // Android rebuilds its PhoneFix per callback, so it has always
                // yielded null here.
                userAltitude = nil
            }
            userHeight = loc.verticalAccuracy > 0
                ? PhoneHeight(aboveEllipsoidM: loc.ellipsoidalAltitude, accuracyM: loc.verticalAccuracy) : nil
            // Negative means the fix is invalid, per CLLocation — publish nil
            // rather than a negative "accuracy" that would log as garbage.
            userAccuracy = loc.horizontalAccuracy >= 0 ? loc.horizontalAccuracy : nil
            userFixTime = loc.timestamp
        }
    }

    /// #2026: location allowed after the screen opened: take one fix now, so
    /// the phone's region goes out without reopening the screen.
    func locationManagerDidChangeAuthorization(_ manager: CLLocationManager) {
        if !isAccessGiven { access = Access(manager.authorizationStatus) }
        switch manager.authorizationStatus {
        case .authorizedWhenInUse, .authorizedAlways:
            if isRunning {
                // Begun before it was allowed.
                manager.startUpdatingLocation()
                manager.startUpdatingHeading()
            } else {
                manager.requestLocation()
            }
        default:
            break
        }
    }

    func locationManager(_ manager: CLLocationManager, didUpdateHeading newHeading: CLHeading) {
        // Use true heading when available, fall back to magnetic
        let h = newHeading.trueHeading >= 0 ? newHeading.trueHeading : newHeading.magneticHeading
        // Only publish when heading changes by at least the filter amount
        // (CLLocationManager's headingFilter should handle this, but guard
        // here as well to avoid unnecessary objectWillChange triggers).
        if abs(heading - h) >= 1.0 {
            heading = h
        }
    }

    func locationManager(_ manager: CLLocationManager, didFailWithError error: Error) {
        print("[Location] Error: \(error.localizedDescription)")
    }

    // MARK: - Geo Utilities

    /// Haversine distance in meters between two GPS coordinates
    static func haversineDistance(lat1: Double, lon1: Double,
                                  lat2: Double, lon2: Double) -> Double {
        let R = 6371000.0
        let dLat = (lat2 - lat1) * .pi / 180.0
        let dLon = (lon2 - lon1) * .pi / 180.0
        // Clamp to [0, 1] to prevent NaN from floating-point rounding
        let a = min(1.0, sin(dLat / 2) * sin(dLat / 2) +
                cos(lat1 * .pi / 180.0) * cos(lat2 * .pi / 180.0) *
                sin(dLon / 2) * sin(dLon / 2))
        let c = 2 * atan2(sqrt(a), sqrt(1 - a))
        return R * c
    }

    /// Initial bearing in degrees (0 = north, 90 = east) from point 1 to point 2
    static func bearing(lat1: Double, lon1: Double,
                        lat2: Double, lon2: Double) -> Double {
        let lat1r = lat1 * .pi / 180.0
        let lat2r = lat2 * .pi / 180.0
        let dLon = (lon2 - lon1) * .pi / 180.0

        let y = sin(dLon) * cos(lat2r)
        let x = cos(lat1r) * sin(lat2r) - sin(lat1r) * cos(lat2r) * cos(dLon)
        let rad = atan2(y, x)

        return rad * 180.0 / .pi  // Convert to degrees (may be negative)
    }
}
