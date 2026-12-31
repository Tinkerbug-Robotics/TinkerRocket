//
//  LandingPredictor.swift
//  TinkerRocketApp
//
//  Live in-flight landing-point prediction (issue #156).
//
//  Watches the active rocket's telemetry, classifies flight phase, and runs
//  a forward drift-cast simulation from the current state to estimate where
//  the rocket will land.  Operator-facing goal: if LoRa drops mid-flight,
//  the last published prediction stays pinned on the map so the recovery
//  walk has a target.
//
//  Algorithm mirrors the Python validation tool at
//  `Data_Analysis/landing_predictor.py`.
//  Descent branch (past_apogee latched, or vu <= 0): drift-cast forward from
//  the current position using the drogue/main rates of the rocket the frame
//  is about and the cached wind profile.  When a fresh GNSS fix is available, the
//  snapshot position is taken from raw GNSS rather than EKF — bypasses the
//  post-blackout EKF recovery oscillation seen in flight #176 replay.
//  Ascent branch (#191 item 1, post-burnout coast ONLY): integrate
//  ballistic-with-drag on the telemetry EKF velocity to apogee, then the
//  standard descent cast.  Boost is deliberately never predicted — the
//  model has no thrust term, so a motor-burning snapshot is garbage-in;
//  telemetry lost during boost latches the last GNSS fix, as before.
//  Each prediction carries an uncertainty radius, fixed at compute time
//  (#191 item 2, see landingUncertainty / ascentDragSpreadMeters below).
//
//  #1939: one predictor for the app, owned by `BLEFleet` and routed onto the
//  link the toolbar's map opens on.  It used to be the map screen's own
//  `@StateObject`, attached in `onAppear` and cleared in `onDisappear`, so it
//  predicted only while the map was open and lost the prediction and the pad
//  winds whenever the flyer went back to the dashboard.  The map only reads
//  it now.
//

import Foundation
import CoreLocation
import Combine

/// Source of the snapshot position — purely informational, for the staleness
/// badge and replay logs.  EKF means the rocket's onboard EKF; GNSS means a
/// fresh telemetry-relayed GPS fix overrode the EKF for descent prediction.
enum LandingSnapshotSource: String {
    case ekf
    case gnss
    case latched   // GNSS lost; predictor is showing a frozen prediction
}

/// The published forecast.  Re-emitted on every telemetry packet while
/// INFLIGHT; latched at the last value when telemetry stops or state
/// reaches LANDED.
struct LandingPrediction: Equatable {
    let landing: CLLocationCoordinate2D
    /// Descent path traced from the snapshot down to landing (for the
    /// dashed-line map overlay).  Each point is (lat, lon, altAglFt, timeS).
    let descentTrack: [TrackPoint]
    /// Where the rocket was when this prediction was computed — used by
    /// the map's "predicted from telemetry T+ago" badge and for the
    /// snapshot-to-landing dashed connector.
    let snapshot: CLLocationCoordinate2D
    let snapshotAltAglFt: Double
    let snapshotSource: LandingSnapshotSource
    let computedAt: Date
    /// When the rocket was heard with the telemetry sample — staleness =
    /// now() - sampleAt.  Frozen at the last live sample once telemetry
    /// stops.
    let sampleAt: Date
    /// Uncertainty radius (m) of `landing`, FIXED at compute time (#191
    /// item 2) — the set of places the rocket could still come down.
    ///
    /// The budget is set by how much modeled descent remains, so it is
    /// widest just after burnout and shrinks as re-predictions run closer
    /// to the ground, bottoming out at `snapshotPositionErrorMeters` (the
    /// fix under the rocket is the last thing left to be unsure about).
    ///
    /// It does NOT grow with staleness once latched: losing packets does
    /// not widen the rocket's options, it only ages our knowledge of them.
    /// The reachable set from the last known state is what it was — the
    /// map's staleness badge, not the radius, carries "how old is this".
    ///
    /// 0 when the prediction is rough (`isRough`): it claims no radius.
    let uncertaintyMeters: Double
    /// False: made without winds, straight down from where it was.
    var hasWinds = true
    /// Made without the rocket's settings, from the measured descent rate
    /// alone.  A main that opens later moves the landing by more than any
    /// radius would say.
    var isRough: Bool { uncertaintyMeters == 0 }

    static func == (lhs: LandingPrediction, rhs: LandingPrediction) -> Bool {
        // Equality used only to suppress redundant @Published emissions.
        lhs.landing.latitude == rhs.landing.latitude &&
        lhs.landing.longitude == rhs.landing.longitude &&
        lhs.snapshot.latitude == rhs.snapshot.latitude &&
        lhs.snapshot.longitude == rhs.snapshot.longitude &&
        lhs.snapshotSource == rhs.snapshotSource &&
        lhs.computedAt == rhs.computedAt
    }
}

@MainActor
final class LandingPredictor: ObservableObject {
    // BLEFleet owns one, and tests build and drop fleets synchronously: the
    // implicit isolated deinit aborts there on iOS 26.2 (see BLEFleet's own
    // note).  Nothing to do at deinit.
    nonisolated deinit {}

    @Published private(set) var prediction: LandingPrediction?
    /// Cached wind profile fetched on PRELAUNCH; nil until the first
    /// successful fetch.  Drift-cast falls back to "no wind" when nil.
    @Published private(set) var windProfile: WindProfile?
    @Published private(set) var windFetchError: String?

    /// The link whose telemetry feeds the predictor; nil while detached.
    private(set) weak var device: BLEDevice?
    /// The settings of the rocket that a frame of the link is about: the one a
    /// base station relays, or the one the connected board is in.  Not the
    /// active rocket's, which is the one whose board was synced last.  Set by
    /// the fleet; nil when it is not known which rocket that is.
    var settings: (TelemetryData, BLEDevice) -> RocketProfile? = { _, _ in nil }
    private var cancellables = Set<AnyCancellable>()
    /// #1939 (Android #1056's rule): which device the kept prediction and
    /// winds belong to.  Attaching another one resets them.
    private(set) var attachedDeviceKey: String?
    /// Which of its rockets the prediction is of, by the ID a base station
    /// relays it under.
    private var rocketID: Int?
    /// Bumped by `reset()`, so a wind fetch started for the previous device
    /// cannot land on the next one.
    private var windGeneration = 0

    /// Cached values to suppress redundant work on every BLE notification.
    private var lastWindFetchAt: Date?
    private var lastWindFetchLocation: (lat: Double, lon: Double)?
    /// #1051: one request at a time — the old guard let every preflight frame
    /// launch another until the first fetch succeeded.
    private var windFetchInFlight = false
    /// #1051: after a failure, no retry before this (45 s, not the next frame).
    private(set) var windRetryNotBefore: Date?
    private let windRetryAfterFailureS: TimeInterval = 45
    /// The fetch seam (tests inject a stub; production is the forecast, or the
    /// one saved on the phone).
    var windFetcher: (Double, Double, Date) async throws -> WindProfile = { lat, lon, t in
        try await WindForecasts.shared.winds(lat: lat, lon: lon, at: t)
    }
    private var landed: Bool = false

    /// Each new prediction with the frame it was made from (the saved
    /// landings gate on that frame's own flight flags: `prediction` alone
    /// arrives a main-queue hop after the frame, behind later frames).
    var onPrediction: ((LandingPrediction, TelemetryData) -> Void)?

    /// #552: recent frames, for the GNSS-vs-filter velocity check.
    private var velocityHistory: [GnssVelocityCheck.Sample] = []

    /// Freshness window for the GNSS-position substitution during descent.
    /// Matches the Python validation default; tunable per-rocket later.
    private let gnssFreshThresholdS: TimeInterval = 2.0

    /// Refetch the wind profile if older than this and still in PRELAUNCH.
    private let windRefetchAfterS: TimeInterval = 3600.0

    /// The key `BLEFleet` attaches a link under: the peripheral, which
    /// survives the fleet rebuilding the `BLEDevice` on every reconnect, else
    /// the advertised name (the peripheral-less virtual rocket).
    static func deviceKey(for device: BLEDevice) -> String {
        device.peripheralID?.uuidString ?? device.connectedDeviceName
    }

    /// Subscribe to `device`'s telemetry.  #1939: `BLEFleet` calls this for
    /// the whole connected session, map open or not, and re-calls it on every
    /// roster change, so it is idempotent for the link it already follows.
    /// A reconnect (a new `BLEDevice` under the same key) re-subscribes and
    /// keeps the prediction and the winds; only another device resets them.
    func attach(device: BLEDevice, deviceKey: String? = nil) {
        let key = deviceKey ?? Self.deviceKey(for: device)
        if let attached = attachedDeviceKey, attached != key { reset() }
        attachedDeviceKey = key
        if device === self.device, !cancellables.isEmpty { return }

        // Drop any prior subscription before re-attaching.
        cancellables.removeAll()
        self.device = device
        landed = false

        device.$telemetry
            .receive(on: DispatchQueue.main)
            .sink { [weak self] t in
                self?.handleTelemetry(t)
            }
            .store(in: &cancellables)
    }

    /// Unsubscribe only: the prediction and the winds stay, so the pin is
    /// still there when the link comes back (#1939, Android #1056).  A wind
    /// fetch in flight still lands.
    func detach() {
        cancellables.removeAll()
        device = nil
    }

    /// Forget everything — for a different rocket, never for a reconnect or
    /// for leaving the map.
    func reset() {
        detach()
        attachedDeviceKey = nil
        rocketID = nil
        windGeneration += 1
        windFetchInFlight = false   // #1051: the old fetch's answer is dropped
        windRetryNotBefore = nil
        prediction = nil
        windProfile = nil
        windFetchError = nil
        landed = false
        velocityHistory = []
        lastWindFetchAt = nil
        lastWindFetchLocation = nil
    }

    // MARK: - Telemetry handling

    private func handleTelemetry(_ t: TelemetryData) {
        // The base station follows another rocket: the last one's landing is
        // not this one's.  The winds are the field's and stay.
        if let id = t.source_rocket_id, id > 0, id != rocketID {
            rocketID = id
            prediction = nil
            landed = false
            velocityHistory = []
        }

        // Skip predictions before the rocket has anything resembling a GPS
        // position — the cached lastValidRocketFix is the recovery anchor
        // and shows on the map already, no point synthesizing a prediction
        // from nothing.
        guard let lat = t.latitude, let lon = t.longitude,
              t.num_sats >= 4 else { return }

        let now = Date()

        // Wind prefetch is fire-and-forget; lives off the high-rate path.
        prefetchWindIfNeeded(t: t, lat: lat, lon: lon, now: now)

        // Once LANDED is asserted, freeze the last prediction so the map
        // pin doesn't twitch on noise as the rocket sits on the ground.
        if t.landed_flag {
            if !landed, let last = prediction {
                landed = true
                let frozen = LandingPrediction(
                    landing: last.landing, descentTrack: last.descentTrack,
                    snapshot: last.snapshot, snapshotAltAglFt: last.snapshotAltAglFt,
                    snapshotSource: .latched,
                    computedAt: now, sampleAt: last.sampleAt,
                    uncertaintyMeters: last.uncertaintyMeters, hasWinds: last.hasWinds
                )
                prediction = frozen
                onPrediction?(frozen, t)
            }
            return
        }

        // The base station repeats a silent rocket's last packet. It is the
        // sample this prediction was made from, not a new one.
        let heardAt = t.heardAt(now: now)
        guard let device else { return }
        let profile = settings(t, device)
        if t.data_status == .stale, let last = prediction, last.hasWinds == (windProfile != nil),
           last.isRough == (profile == nil), heardAt.timeIntervalSince(last.sampleAt) < 1 { return }

        // Phase: descent if the apogee flag is set OR vertical rate is non-
        // positive; post-burnout coast predicts via the ascent ballistic
        // (#191 item 1).  Boost never predicts — no thrust model.
        let vU = Double(t.altitude_rate ?? 0)
        let descending = t.past_apogee || vU <= 0.5

        // #552: the velocity check needs position and filter velocity from the
        // SAME frame, so record before any branch below can return.
        if let ve = t.vel_e, let vn = t.vel_n {
            velocityHistory = GnssVelocityCheck.trimmed(
                history: velocityHistory,
                appending: GnssVelocityCheck.Sample(
                    t: heardAt, latDeg: lat, lonDeg: lon,
                    hAccM: t.gnss_h_acc_m,
                    velE: Double(ve), velN: Double(vn)))
        }

        let snapshot = CLLocationCoordinate2D(latitude: lat, longitude: lon)
        // Altitude AGL: pressure_alt is already MSL/baro per the parser;
        // most operators tare to launch, so treat it as AGL for descent
        // prediction.  Wind profile is also AGL, so units match.
        let altAglFt = mToFt(Double(t.pressure_alt ?? 0))

        let track: [TrackPoint]
        let source: LandingSnapshotSource
        let uncertainty: Double

        if profile == nil {
            // It is not known which rocket this is, so neither are its
            // descent rates.  Never another rocket's: once it is falling, the
            // rate measured now is taken all the way down.
            guard t.past_apogee else { return }
            track = simulateDescentForLanding(
                startLat: snapshot.latitude,
                startLon: snapshot.longitude,
                currentAltAglFt: altAglFt,
                observedVerticalRateMps: vU,
                profile: nil,
                wind: windProfile
            )
            source = .gnss
            uncertainty = 0
        } else if descending {
            track = simulateDescentForLanding(
                startLat: snapshot.latitude,
                startLon: snapshot.longitude,
                currentAltAglFt: altAglFt,
                observedVerticalRateMps: vU,
                profile: profile,
                wind: windProfile
            )
            source = .gnss    // we already required num_sats >= 4
            uncertainty = landingUncertainty(track: track, wind: windProfile)
        } else if let profile, t.launch_flag, t.burnout_flag,
                  let ve = t.vel_e, let vn = t.vel_n {
            // Post-burnout coast: position anchors on the GNSS fix (gated
            // fresh above), velocity on the EKF — GNSS velocity is the
            // boost casualty, and pre-#191 firmware sends no ve/vn at all,
            // so this branch simply never runs there.  vu prefers the EKF
            // channel, falling back to the baro-KF rate.
            let vu = Double(t.vel_u.map(Double.init) ?? vU)
            // Apogee straddle (baro says climbing, EKF says not): skip —
            // the next packet classifies as descent.
            guard vu > 0.5 else { return }
            let vel = (e: Double(ve), n: Double(vn), u: vu)
            let k = coastDragK

            let cast = simulateAscentThenDescent(
                startLat: snapshot.latitude, startLon: snapshot.longitude,
                currentAltAglFt: altAglFt, velocityENUMps: vel,
                profile: profile, dragK: k, wind: windProfile)
            track = cast.track
            source = .ekf
            // GNSS floor + wind term over the DESCENT segment only (both
            // inside landingUncertainty), plus the drag-model spread
            // (issue spec: k ± 50%) — all fixed at compute time, per the
            // item-2 model.
            uncertainty = landingUncertainty(track: cast.descent, wind: windProfile)
                        + ascentDragSpreadMeters(
                              startLat: snapshot.latitude, startLon: snapshot.longitude,
                              currentAltAglFt: altAglFt, velocityENUMps: vel,
                              profile: profile, dragK: k, wind: windProfile,
                              nominalLanding: cast.track.last)
                        // #552: and what if the velocity being integrated is wrong.
                        + ascentVelocitySpreadMeters(
                              startLat: snapshot.latitude, startLon: snapshot.longitude,
                              currentAltAglFt: altAglFt, velocityENUMps: vel,
                              profile: profile, dragK: k, wind: windProfile,
                              nominalLanding: cast.track.last,
                              disagreementMps: GnssVelocityCheck
                                  .evaluate(history: velocityHistory)?.disagreementMps ?? 0)
        } else {
            return
        }

        guard let landing = track.last.map({
            CLLocationCoordinate2D(latitude: $0.lat, longitude: $0.lon)
        }) else { return }

        let newPrediction = LandingPrediction(
            landing: landing, descentTrack: track,
            snapshot: snapshot, snapshotAltAglFt: altAglFt,
            snapshotSource: source,
            computedAt: now, sampleAt: heardAt,
            uncertaintyMeters: uncertainty, hasWinds: windProfile != nil
        )

        // Suppress no-op republishes (avoids map redraw thrash when nothing
        // material changed).
        if newPrediction != prediction {
            prediction = newPrediction
            onPrediction?(newPrediction, t)
        }
    }

    // MARK: - Wind prefetch

    private func prefetchWindIfNeeded(t: TelemetryData,
                                      lat: Double, lon: Double,
                                      now: Date) {
        // Only fetch on the pad; never during INFLIGHT — keeps the live
        // path free of network calls.  #1939: the map need not be open; the
        // predictor follows the link from connect.
        let state = t.state
        let preflight = (state == "READY" || state == "PRELAUNCH" ||
                         state == "UNKNOWN")
        guard preflight else { return }
        // #1051: one request at a time, and a failure backs off instead of
        // retrying on the next frame. The old guard's last clause was
        // `windProfile != nil`, so until the first fetch SUCCEEDED every
        // preflight frame launched another request — at the telemetry rate,
        // for as long as the link was up on a pad with no data connection.
        // The timestamp is the suppressor now; a failure clears it and arms
        // the backoff instead.
        if windFetchInFlight { return }
        if let retry = windRetryNotBefore, now < retry { return }
        // Already have a recent fetch at roughly this location?  Skip.
        if let last = lastWindFetchAt,
           let where_ = lastWindFetchLocation,
           now.timeIntervalSince(last) < windRefetchAfterS,
           abs(where_.lat - lat) < 0.01 && abs(where_.lon - lon) < 0.01 {
            return
        }
        windFetchInFlight = true
        lastWindFetchAt = now
        lastWindFetchLocation = (lat, lon)
        let fetcher = windFetcher
        let backoff = windRetryAfterFailureS
        let generation = windGeneration
        Task { [weak self] in
            do {
                let wp = try await fetcher(lat, lon, Date())
                await MainActor.run {
                    guard let self, self.windGeneration == generation else { return }
                    self.windProfile = wp
                    self.windFetchError = nil
                    // The one saved earlier, for want of a connection: use it,
                    // and go on asking for a new one as after a failure.
                    let saved = wp.fetchedAt.map { Date().timeIntervalSince($0) >= self.windRefetchAfterS } ?? false
                    self.windRetryNotBefore = saved ? Date().addingTimeInterval(backoff) : nil
                    if saved { self.lastWindFetchAt = nil }
                    self.windFetchInFlight = false
                }
            } catch {
                await MainActor.run {
                    guard let self, self.windGeneration == generation else { return }
                    self.windFetchError = error.localizedDescription
                    self.windRetryNotBefore = Date().addingTimeInterval(backoff)
                    self.lastWindFetchAt = nil
                    self.windFetchInFlight = false
                }
            }
        }
    }
}

// MARK: - DriftCast adapter

/// Wrapper around the global `simulateDescent` for the live predictor:
///   - Drops the rocket from `currentAltAglFt` (not apogee).
///   - When the observed fall rate is non-trivial, uses it in place of
///     the profile rate for the matching layer (drogue if above main
///     deploy alt, main if below).
///   - A rocket with no drogue (`hasDrogue` off) has one rate all the way
///     down: the observed one when there is one, else its main rate. Its
///     main deploy altitude, which no screen shows, splits nothing.
///   - With no settings (`profile` nil) the observed rate is all there is, so
///     it holds all the way down; without one the track is empty.
///
/// Mirrors `landing_predictor.predict_landing`'s descent branch from the
/// Python validation tool.
func simulateDescentForLanding(
    startLat: Double, startLon: Double,
    currentAltAglFt: Double,
    observedVerticalRateMps: Double,
    profile: RocketProfile?,
    wind: WindProfile?
) -> [TrackPoint] {
    // Empty wind = "no drift" placeholder.
    let windToUse = wind ?? WindProfile(
        layers: [WindLayer(altFt: 0, speedKts: 0, directionDeg: 0)],
        groundElevFt: 0, location: (startLat, startLon)
    )

    // Observed-rate override (issue #156 spec).
    let fallRateFps = -observedVerticalRateMps * 3.28084
    let observed = fallRateFps > 0.5
    if profile == nil && !observed { return [] }

    var drogueRate = profile?.rateAboveMainFps ?? fallRateFps
    var mainRate = profile?.mainRateFps ?? fallRateFps
    let mainAlt = profile?.mainDeployAltAglFt ?? 0

    if let profile, observed {
        if !profile.hasDrogue {
            drogueRate = fallRateFps
            mainRate = fallRateFps
        } else if currentAltAglFt > mainAlt {
            drogueRate = fallRateFps
        } else {
            mainRate = fallRateFps
        }
    }

    return simulateDescent(
        startLat: startLat, startLon: startLon,
        apogeeAglFt: max(currentAltAglFt, 1.0),
        drogueRateFps: drogueRate,
        mainRateFps: mainRate,
        mainDeployAglFt: mainAlt,
        windProfile: windToUse,
        direction: "forward"
    )
}

// MARK: - Uncertainty model (#191 item 2)

/// Fraction of the total applied wind drift charged as uncertainty: the
/// winds-aloft model is the dominant descent error term, and ~20% of
/// mean wind × descent time is the issue-#191 spec.
private let windUncertaintyFraction = 0.2

/// Wind speed (m/s) assumed for the error bound when no wind profile was
/// ever fetched: the cast applied ZERO drift, so the full (unknown) drift
/// is error — bound it at light-breeze scale rather than claiming 0.
private let assumedWindWhenUnknownMps = 2.0

/// Horizontal position error of the snapshot every cast starts from — the
/// FLOOR the radius converges to, never subtracted away by a short descent.
///
/// The circle answers "where could the rocket land"; as the remaining
/// descent (and therefore its wind drift) goes to zero, that set collapses
/// onto the rocket's own reported position — which is itself only known to
/// GNSS accuracy.  Without this term a prediction computed just above the
/// ground draws a ~0 m circle, claiming meter-perfect knowledge the fix
/// does not have.
///
/// Constant rather than live: horizontal accuracy is not on the telemetry
/// wire (the frame carries `num_sats` but no hAcc/pDOP), so this is the
/// typical 3D-fix figure for this GNSS rather than the per-packet value.
/// If hAcc ever joins the frame, read it here instead of this constant.
let snapshotPositionErrorMeters = 3.0

/// Uncertainty radius for a prediction — fixed at compute time.
///
/// Two terms, summed:
///   1. `snapshotPositionErrorMeters` — the GNSS floor, always present.
///   2. Wind drift over the REMAINING descent.  With a wind profile:
///      `windUncertaintyFraction` of the total drift the cast applied (mean
///      wind speed sampled at the track's altitudes × descent duration).
///      Without one: the whole drift is unmodeled, so charge
///      `assumedWindWhenUnknownMps` across the descent instead.
///
/// Term 2 scales with remaining descent time, so the radius shrinks as
/// predictions re-run closer to the ground and converges on term 1 at
/// touchdown.  The ascent branch adds `ascentDragSpreadMeters` on top,
/// which is why the circle is widest just after burnout.
func landingUncertainty(track: [TrackPoint], wind: WindProfile?) -> Double {
    guard track.count >= 2,
          let first = track.first, let last = track.last else {
        return snapshotPositionErrorMeters
    }
    let descentS = max(0, last.timeS - first.timeS)
    guard let wind = wind else {
        return snapshotPositionErrorMeters + assumedWindWhenUnknownMps * descentS
    }
    let speeds = track.map { ktsToMps(wind.interpolate(altAglFt: $0.altAglFt).speedKts) }
    let meanMps = speeds.reduce(0, +) / Double(speeds.count)
    return snapshotPositionErrorMeters + windUncertaintyFraction * meanMps * descentS
}

// MARK: - Ascent ballistic (#191 item 1)

/// Integration step / cap for the coast-to-apogee propagation.  Mirrors
/// `landing_predictor.predict_landing`'s ascent branch (dt 0.05 s, 120 s
/// cap ≈ far beyond any coast this airframe class can fly).
private let ascentDtS = 0.05
private let ascentMaxCoastS = 120.0
private let gMps2 = 9.80665

/// Quadratic drag coefficient k (1/m) for the coast to apogee: fixed, right
/// for 54 to 65 mm airframes (terminal speed about 140 m/s). It was a rocket
/// setting until 2026-11-27 (docs/plans/rockets-and-devices.md).
let coastDragK = 5e-4

/// Integrate the post-burnout coast from a position + EKF-velocity snapshot
/// to apogee under gravity + quadratic drag (a = −g·ẑ − k·|v|·v).
/// Returns the ascent track, snapshot → apogee (last point has vU ≤ 0);
/// `dragK` is in 1/m (the live predictor passes coastDragK), 0 = gravity-only.
/// Semi-implicit Euler like the Python reference: velocity first, then
/// position with the updated velocity.
func simulateAscentToApogee(
    startLat: Double, startLon: Double,
    currentAltAglFt: Double,
    velocityENUMps: (e: Double, n: Double, u: Double),
    dragK: Double
) -> [TrackPoint] {
    var lat = startLat, lon = startLon
    var uM = ftToM(currentAltAglFt)
    var (ve, vn, vu) = velocityENUMps
    var t = 0.0
    var track = [TrackPoint(lat: lat, lon: lon,
                            altAglFt: currentAltAglFt, timeS: 0)]
    let maxSteps = Int(ascentMaxCoastS / ascentDtS)
    for _ in 0..<maxSteps {
        let vMag = (ve * ve + vn * vn + vu * vu).squareRoot()
        ve += -dragK * vMag * ve * ascentDtS
        vn += -dragK * vMag * vn * ascentDtS
        vu += (-gMps2 - dragK * vMag * vu) * ascentDtS

        let dE = ve * ascentDtS, dN = vn * ascentDtS
        uM += vu * ascentDtS
        t += ascentDtS
        let dist = (dE * dE + dN * dN).squareRoot()
        if dist > 0 {
            let bearing = atan2(dE, dN) * 180.0 / .pi
            let p = forwardProject(lat: lat, lon: lon,
                                   bearingDeg: bearing, distanceM: dist)
            lat = p.lat; lon = p.lon
        }
        track.append(TrackPoint(lat: lat, lon: lon,
                                altAglFt: mToFt(uM), timeS: t))
        if vu <= 0 { break }
    }
    return track
}

/// Full ascent prediction: coast to apogee, then the standard descent cast
/// from the apogee point (profile rates — there is no observed fall rate at
/// a future apogee).  Returns the stitched track (descent timeS offset so
/// the combined track is time-continuous) plus the raw descent segment,
/// which the uncertainty model needs separately (its wind term charges
/// descent duration only).
func simulateAscentThenDescent(
    startLat: Double, startLon: Double,
    currentAltAglFt: Double,
    velocityENUMps: (e: Double, n: Double, u: Double),
    profile: RocketProfile,
    dragK: Double,
    wind: WindProfile?
) -> (track: [TrackPoint], descent: [TrackPoint]) {
    let ascent = simulateAscentToApogee(
        startLat: startLat, startLon: startLon,
        currentAltAglFt: currentAltAglFt,
        velocityENUMps: velocityENUMps, dragK: dragK)
    guard let apogee = ascent.last else { return ([], []) }

    let descent = simulateDescentForLanding(
        startLat: apogee.lat, startLon: apogee.lon,
        currentAltAglFt: apogee.altAglFt,
        observedVerticalRateMps: 0,
        profile: profile, wind: wind)

    let t0 = apogee.timeS
    let stitched = ascent + descent.dropFirst().map {
        TrackPoint(lat: $0.lat, lon: $0.lon,
                   altAglFt: $0.altAglFt, timeS: $0.timeS + t0)
    }
    return (stitched, descent)
}

/// Drag-model term of the ascent uncertainty (#191 item 2 spec: drag
/// coefficient ± 50%): re-run the full cast at 0.5k and 1.5k and take the
/// largest displacement from the nominal landing.  k = 0 (gravity-only)
/// degenerates to 0 spread, correctly — there is no drag model to be
/// wrong about.
func ascentDragSpreadMeters(
    startLat: Double, startLon: Double,
    currentAltAglFt: Double,
    velocityENUMps: (e: Double, n: Double, u: Double),
    profile: RocketProfile,
    dragK: Double,
    wind: WindProfile?,
    nominalLanding: TrackPoint?
) -> Double {
    guard let nominal = nominalLanding else { return 0 }
    let nominalLoc = CLLocation(latitude: nominal.lat, longitude: nominal.lon)
    var worst = 0.0
    for kVariant in [dragK * 0.5, dragK * 1.5] {
        let cast = simulateAscentThenDescent(
            startLat: startLat, startLon: startLon,
            currentAltAglFt: currentAltAglFt,
            velocityENUMps: velocityENUMps,
            profile: profile, dragK: kVariant, wind: wind)
        guard let l = cast.track.last else { continue }
        let d = CLLocation(latitude: l.lat, longitude: l.lon)
            .distance(from: nominalLoc)
        worst = max(worst, d)
    }
    return worst
}

/// #552: velocity term of the ascent uncertainty.
///
/// `ascentDragSpreadMeters` asks "what if my drag model is wrong".  This asks
/// the question that actually dominated the four 2026-08-29 flights: what if
/// the VELOCITY being integrated is wrong.  It is, transiently and by a lot —
/// the filter threw a 47 m/s horizontal excursion on RIM-66 with twelve
/// satellites locked — and the ascent branch integrates that velocity all the
/// way to apogee, so the error reaches the landing point multiplied by
/// seconds-to-apogee.
///
/// `disagreementMps` comes from `GnssVelocityCheck`: the gap between the
/// filter's velocity and one differenced from the GNSS positions in the same
/// frames.  Perturbing along that gap in both directions and taking the worst
/// displacement re-uses the real predictor, so the term automatically carries
/// the drag and wind the flight actually has, exactly as the drag term does.
func ascentVelocitySpreadMeters(
    startLat: Double, startLon: Double,
    currentAltAglFt: Double,
    velocityENUMps: (e: Double, n: Double, u: Double),
    profile: RocketProfile,
    dragK: Double,
    wind: WindProfile?,
    nominalLanding: TrackPoint?,
    disagreementMps: Double
) -> Double {
    guard let nominal = nominalLanding else { return 0 }
    guard disagreementMps > 0, disagreementMps.isFinite else { return 0 }
    let nominalLoc = CLLocation(latitude: nominal.lat, longitude: nominal.lon)
    // Along the horizontal velocity itself: with no GNSS velocity on the wire
    // the disagreement's direction is not separately observable, and the
    // flight's own heading is where a speed error does the most work.
    let speed = (pow(velocityENUMps.e, 2) + pow(velocityENUMps.n, 2)).squareRoot()
    let unit: (e: Double, n: Double) = speed > 1e-6
        ? (velocityENUMps.e / speed, velocityENUMps.n / speed)
        : (1.0, 0.0)
    var worst = 0.0
    for sign in [-1.0, 1.0] {
        let perturbed = (e: velocityENUMps.e + sign * disagreementMps * unit.e,
                         n: velocityENUMps.n + sign * disagreementMps * unit.n,
                         u: velocityENUMps.u)
        let cast = simulateAscentThenDescent(
            startLat: startLat, startLon: startLon,
            currentAltAglFt: currentAltAglFt,
            velocityENUMps: perturbed,
            profile: profile, dragK: dragK, wind: wind)
        guard let l = cast.track.last else { continue }
        worst = max(worst, CLLocation(latitude: l.lat, longitude: l.lon)
                             .distance(from: nominalLoc))
    }
    return worst
}
