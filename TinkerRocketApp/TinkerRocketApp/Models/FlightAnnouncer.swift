//
//  FlightAnnouncer.swift
//  TinkerRocketApp
//
//  Voice announcements during rocket flight: policy (this class) behind an
//  AnnouncerSpeech seam, engine (SystemSpeech) owning AVSpeechSynthesizer +
//  AVAudioSession.  The split is the parity-ledger Phase 9 seam — Android's
//  FlightAnnouncer has the same shape, which is what lets the 15 flight-
//  profile policy tests run on both platforms.
//
//  Callouts, in flight order: liftoff, burnout, top speed, altitude every 5 s
//  (post-burnout, pre-apogee), apogee, recovery deployments and their chute
//  verdict (#813, see DeploymentWatcher), descent every 10 s, landing with how
//  far and which way from the pad — or, when the link dies before the landed
//  frame gets through, a predicted landing at the predicted touchdown (see
//  TouchdownPredictor).
//
//  With more than one rocket on the dashboard the events carry the rocket's
//  name in front, and a move to another rocket is said (#2157 `T11-S8`).  The
//  words that came with that pass are in VoiceWords.swift, and both apps run
//  the cases in tests_cpp/fixtures/app_behavior/voice_alerts.json.
//

import Foundation
import AVFoundation
import UIKit
import Combine

/// Subset of `FlightAnnouncer` that `BLEDevice` calls during dispatch.
/// Defined as a protocol so tests can substitute a lightweight spy without
/// instantiating `AVSpeechSynthesizer` / `AVAudioSession`, and so the
/// dispatch logic in `BLEDevice` can be exercised end-to-end.
protocol TelemetryAnnouncer: AnyObject {
    func processTelemetry(_ telemetry: TelemetryData)
    func reset()
    /// Voice moved to another rocket's stream on the same base station (see
    /// `VoiceRocketPolicy`). `baseline` is that rocket's last frame before
    /// the one about to be processed, or nil if none was heard.
    func followStream(baseline: TelemetryData?)
    /// A line that is not the flight's own (`RocketCallouts`): after whatever
    /// is playing, never over it.
    func say(_ text: String)
    /// The landing of the flight it follows was called, from a landed frame or
    /// from the prediction.
    var landingCalled: Bool { get }
    /// The rocket whose frame it was handed, set by the fleet: its name, and
    /// whether the dashboard shows more than this one. Nil when it is not
    /// known which rocket that is.
    var voiceRocket: () -> VoiceRocket? { get set }
    /// The rocket it was last handed a frame of, over whichever link: a base
    /// station that is back goes on with that flight, or hands over to another.
    var streamRocketID: UInt8? { get set }
    /// A base station is connected, set by the fleet: without one no real
    /// flight is called out.
    var hasBaseStation: () -> Bool { get set }
    /// The recovery settings of the rocket whose frame it was handed, set by
    /// the fleet. Nil when it is not known which rocket that is: a deployment
    /// is called then, but not graded.
    var recovery: () -> RecoveryProfile? { get set }
}

/// The rocket the flight's callouts are about.
struct VoiceRocket: Equatable {
    let name: String
    /// More than one rocket is on the dashboard: a callout says which.
    let several: Bool
}

extension TelemetryAnnouncer {
    func say(_ text: String) {}
    var landingCalled: Bool { false }
    var voiceRocket: () -> VoiceRocket? {
        get { { nil } }
        set {}
    }
    var streamRocketID: UInt8? {
        get { nil }
        set {}
    }
    var recovery: () -> RecoveryProfile? {
        get { { nil } }
        set {}
    }
    var hasBaseStation: () -> Bool {
        get { { true } }
        set {}
    }
}

/// The speech engine as the policy sees it — same shape as Android's
/// `AnnouncerSpeech` so the policy tests port across unchanged.
protocol AnnouncerSpeech: AnyObject {
    /// True while an utterance is playing (or queued in the engine).
    var isBusy: Bool { get }
    /// Audio-session health for the dashboard's voice indicator.
    var sessionActive: Bool { get }
    var lastError: String? { get }
    /// Engine → policy notification that session health changed (the policy
    /// republishes it for SwiftUI).
    var onStatusChange: (() -> Void)? { get set }

    /// Speak `text`. With `interrupt` the engine cancels anything currently
    /// playing first (the announceImmediate path); without it the engine
    /// speaks it after whatever is playing. A periodic readout is never left
    /// waiting like that: the policy checks `isBusy` first and drops it.
    func speak(_ text: String, interrupt: Bool)
    /// Cancel any current utterance immediately.
    func stop()
    /// (Re)configure + activate the audio session — enable/testVoice path.
    func activate()
    /// The same, naming what asked for it in the audio record (#2052).
    func activate(because cause: String)
    /// Release the audio session (voice toggled off).
    func deactivate()
}

extension AnnouncerSpeech {
    /// Engines that keep no audio record (the test fakes) ignore the cause.
    func activate(because cause: String) { activate() }
}

class FlightAnnouncer: NSObject, ObservableObject, TelemetryAnnouncer {

    @Published var isEnabled: Bool = false

    // Status surface for the dashboard "voice ready" indicator
    // (the toolbar speaker icon colour reads from these).
    @Published private(set) var audioSessionActive: Bool = false
    @Published private(set) var lastSessionError: String?

    // MARK: - Seams

    private let speech: AnnouncerSpeech
    /// Injectable clock for the 5 s / 10 s cadence gates (tests drive it).
    private let now: () -> Date
    /// Read per callout so a settings change applies immediately.
    private let unitSystem: () -> UnitSystem
    /// Run an action at a moment on the announcer's clock; cancelling the
    /// returned token drops it.  The predicted landing call is the one
    /// callout that has to fire with no frame arriving.  Tests capture it.
    private let schedule: (Date, @escaping () -> Void) -> AnyCancellable

    /// For grading a deployment against what THIS rocket is supposed to do
    /// (#813): the one that is called out, which need not be the active one.
    /// Read per frame so a change applies immediately.
    var recovery: () -> RecoveryProfile?

    /// Which rocket the frames are of (`TelemetryAnnouncer.voiceRocket`). Read
    /// when a callout needs it, never per frame.
    var voiceRocket: () -> VoiceRocket? = { nil }

    /// Read when voice is switched on (`TelemetryAnnouncer.hasBaseStation`).
    var hasBaseStation: () -> Bool = { true }

    // MARK: - Private State

    private var cancellables = Set<AnyCancellable>()

    // Previous telemetry for edge detection
    private var previousTelemetry: TelemetryData?

    // Launch position for horizontal distance computation
    private var launchLocation: (lat: Double, lon: Double)?

    // Timing for periodic announcements
    private var lastAltitudeAnnounceTime: Date = .distantPast
    private var lastDescentAnnounceTime: Date = .distantPast

    // One-shot event tracking (reset by `isNewFlight`)
    private var liftoffAnnounced = false
    /// When the last live frame was handed over, for `liftoffMaxGap`.
    private var lastLiveFrameAt: Date?
    /// The motor is out: its callout is made, or came too late to make.
    private var pastBurnout = false
    private var apogeeAnnounced = false
    private var landedAnnounced = false

    /// The top speed reported just before this flight: the last flight's, on a
    /// board that had no fix to clear it with.
    private var topSpeedBefore: Float?
    /// The fastest a frame of this flight has said it was going.
    private var fastestHeard: Float = 0
    /// "Burnout" was said without the top speed: when, and what was reported then.
    private var topSpeedDue: (since: Date, reported: Float?)?

    /// Recovery-event detector (#813).  Self-guards on apogee and landing.
    private let deployment = DeploymentWatcher()

    /// Predicted landing: the link usually dies at touchdown, before the
    /// landed frame gets through (see `TouchdownPredictor`).
    private let touchdown = TouchdownPredictor()
    /// The last live descent frame, for the predicted call's distance.
    private var lastLiveDescent: TelemetryData?
    /// The landing call came from the prediction, not a landed frame.
    private var landingWasPredicted = false
    private var landingCallTimer: AnyCancellable?

    // MARK: - Constants

    private static let altitudeInterval: TimeInterval = 5.0       // seconds between altitude callouts
    private static let descentInterval: TimeInterval = 10.0       // seconds between descent callouts
    private static let burnoutMinSpeed: Float = 10.0              // ignore burnout below this speed (m/s)
    /// "Liftoff" is said on the first frame of a flight only when the frame
    /// before it, on the pad, is no older than this: after a longer gap the
    /// rocket has been flying for a while, and the word would be late.
    static let liftoffMaxGap: TimeInterval = 30
    /// After a longer gap than this, burnout is no news.
    private static let burnoutMaxGap: TimeInterval = 5
    /// The radio brings the top speed every 3 s; a second more covers a frame
    /// that was held back.
    private static let topSpeedWait: TimeInterval = 4
    private static let sameSpeed: Float = 0.5   // m/s

    static let enabledKey = "voiceAnnouncementsEnabled"
    /// Voice is on until the user turns it off. A stored choice, on or
    /// off, always wins; only a phone that never set it gets this.
    static let enabledByDefault = true

    /// The stored voice setting, or `enabledByDefault` when the user has
    /// never set it. `bool(forKey:)` would read an unset key as off.
    static func storedEnabled(in defaults: UserDefaults = .standard) -> Bool {
        defaults.object(forKey: enabledKey) as? Bool ?? enabledByDefault
    }

    // MARK: - Init

    /// Production: real speech engine, wall clock, user's unit setting.
    convenience override init() {
        self.init(speech: SystemSpeech())
    }

    init(speech: AnnouncerSpeech,
         now: @escaping () -> Date = Date.init,
         unitSystem: @escaping () -> UnitSystem = { .current },
         persistEnabled: Bool = true,
         recovery: @escaping () -> RecoveryProfile? = { nil },
         schedule: @escaping (Date, @escaping () -> Void) -> AnyCancellable = FlightAnnouncer.mainQueueSchedule,
         isInFront: (() -> Bool)? = nil,
         notificationCenter: NotificationCenter = .default) {
        self.speech = speech
        self.now = now
        self.unitSystem = unitSystem
        self.recovery = recovery
        self.schedule = schedule
        self.isInFront = isInFront ?? { UIApplication.shared.applicationState == .active }
        super.init()

        speech.onStatusChange = { [weak self] in
            guard let self else { return }
            self.audioSessionActive = self.speech.sessionActive
            self.lastSessionError = self.speech.lastError
            self.sessionStatusChanged()
        }

        // #2052: iOS often never says an interruption is over, so the
        // session also comes back when the app returns to the front.
        notificationCenter.publisher(for: UIApplication.didBecomeActiveNotification)
            .sink { [weak self] _ in self?.appCameToFront() }
            .store(in: &cancellables)

        if persistEnabled {
            isEnabled = Self.storedEnabled()
        }
        // Activating up-front is what makes the iPhone hardware volume
        // buttons control *media* volume instead of ringer volume — that's
        // how the operator dials in callout loudness, no in-app slider.
        if isEnabled {
            speech.activate()
        }

        $isEnabled
            .dropFirst()
            .sink { [weak self] enabled in
                guard let self = self else { return }
                if persistEnabled {
                    UserDefaults.standard.set(enabled, forKey: Self.enabledKey)
                }
                if enabled {
                    self.speech.activate()
                    // Audible confirmation that voice is alive and at the
                    // current phone volume. Without this the toggle is
                    // silent and the operator can't tell if it's working
                    // until the first in-flight callout fires.
                    self.speech.speak(VoiceWords.ready(hasBaseStation: self.hasBaseStation()), interrupt: true)
                } else {
                    self.speech.stop()
                    self.speech.deactivate()
                    // @Published sends in willSet: isEnabled still read
                    // true while deactivate() reported the session off, so
                    // that report may have started a retry. Voice is off.
                    self.sessionRetry = nil
                }
            }
            .store(in: &cancellables)
    }

    // MARK: - Session recovery (#2052)

    /// Seconds between tries to turn the session back on while the app is
    /// in front with voice on and the session off.
    static let sessionRetryInterval: TimeInterval = 10

    private let isInFront: () -> Bool
    private var sessionRetry: AnyCancellable?

    /// The session went off or came back.  Off with voice on: try again in
    /// a while.  On, or voice off: stop trying.
    private func sessionStatusChanged() {
        if isEnabled && !speech.sessionActive {
            scheduleSessionRetry()
        } else {
            sessionRetry = nil
        }
    }

    /// The app came to the front: turn the session back on if it is off,
    /// and keep trying if iOS still refuses.
    func appCameToFront() {
        recoverSession(because: "app came to front")
        if isEnabled && !speech.sessionActive { scheduleSessionRetry() }
    }

    /// Turn the session back on if voice is on, the session is off and the
    /// app is in front.  In the background the app waits for the front
    /// again; a callout still turns the session on before it speaks.
    private func recoverSession(because cause: String) {
        guard isEnabled, !speech.sessionActive, isInFront() else { return }
        speech.activate(because: cause)
    }

    private func scheduleSessionRetry() {
        guard sessionRetry == nil else { return }
        sessionRetry = schedule(now().addingTimeInterval(Self.sessionRetryInterval)) { [weak self] in
            guard let self else { return }
            self.sessionRetry = nil
            // In the background: stop here; coming to the front starts again.
            guard self.isInFront() else { return }
            self.recoverSession(because: "retry")
            if self.isEnabled && !self.speech.sessionActive { self.scheduleSessionRetry() }
        }
    }

    // MARK: - Main Entry Point

    /// Called on every BLE telemetry update. Detects events and triggers announcements.
    func processTelemetry(_ telemetry: TelemetryData) {
        guard isEnabled else {
            previousTelemetry = telemetry
            lastLiveFrameAt = telemetry.data_status == .live ? now() : lastLiveFrameAt
            // A move made with voice off is not news once it is on.
            if handoverPending {
                handoverPending = false
                calledName = voiceRocket()?.name ?? calledName
            }
            return
        }
        if handoverPending {
            handoverPending = false
            noteHandover()
        }

        // Skip stale or syncing frames.  When the rocket goes silent
        // mid-flight (powered off, out of range) the BS keeps forwarding the
        // last-known telemetry with data_status=STALE and a growing `age`.
        // Time-gated callouts (descent/altitude) would otherwise re-fire the
        // same frozen reading every interval forever.  Skipping here also
        // lets the currently-playing utterance finish naturally — we just
        // don't queue a new one.
        guard telemetry.data_status == .live else {
            // Once the link is lost these re-pushes (every 2 s) are the frames
            // that keep arriving, and in the background they are what wakes
            // the app at all, timer or not.  Only these: a live frame means
            // the link is up, and it makes its own landing call if it carries
            // the landed flag.
            checkPredictedLanding()
            previousTelemetry = telemetry
            return
        }

        let prev = previousTelemetry
        let state = telemetry.state
        let prevAt = lastLiveFrameAt
        lastLiveFrameAt = now()

        // --- Reset for a new flight ---
        if Self.isNewFlight(telemetry, after: prev) {
            resetFlightState()
            // Capture launch location from current GPS
            if let lat = telemetry.latitude, let lon = telemetry.longitude,
               !lat.isNaN && !lon.isNaN {
                launchLocation = (lat: lat, lon: lon)
            }
        }
        if state == "INFLIGHT", let prev, prev.state != "INFLIGHT" { topSpeedBefore = prev.max_speed_mps }

        // --- Capture launch location on launch flag if not set ---
        // On the way up only, while it is still over the pad: a first fix in
        // the descent is not where it left, and "of the pad" would be wrong.
        if telemetry.launch_flag && launchLocation == nil
            && !telemetry.past_apogee && !telemetry.landed_flag && state != "LANDED" {
            if let lat = telemetry.latitude, let lon = telemetry.longitude,
               !lat.isNaN && !lon.isNaN {
                launchLocation = (lat: lat, lon: lon)
            }
        }

        // --- Liftoff ---
        checkLiftoff(telemetry, prev: prev, prevAt: prevAt)

        // --- INFLIGHT announcements (before apogee) ---
        if state == "INFLIGHT" && !telemetry.past_apogee {
            checkBurnout(telemetry, prev: prev, prevAt: prevAt)
            // Only announce altitude after burnout — during powered flight there
            // is too much happening and the rapidly changing values aren't useful.
            if pastBurnout {
                checkTopSpeed(telemetry)
                checkPeriodicAltitude(telemetry)
            }
        }

        // --- Apogee detection ---
        if telemetry.alt_apo && !(prev?.alt_apo ?? false) && !apogeeAnnounced {
            apogeeAnnounced = true
            let alt = telemetry.max_alt_m.map {
                UnitFormatter.spokenAltitude(Double($0), system: unitSystem())
            } ?? "altitude unknown"
            announceImmediate(withName("Apogee. \(alt)"))
            // First descent callout 5 seconds after apogee (not the full 10s interval)
            lastDescentAnnounceTime = now().addingTimeInterval(-(Self.descentInterval - 5.0))
        }

        // --- Recovery events (#813) ---
        // Before the cadence callout: a deployment should pre-empt the
        // periodic descent readout, not race it.
        checkDeployment(telemetry, state: state)

        // --- Descent callouts (after apogee, before landed) ---
        if telemetry.past_apogee && !telemetry.landed_flag && state == "INFLIGHT" {
            trackDescentForLandingCall(telemetry)
            checkDescentCallout(telemetry)
        }

        // --- Landing detection ---
        if telemetry.landed_flag || state == "LANDED" {
            landingCallTimer = nil
        }
        if telemetry.landed_flag && !(prev?.landed_flag ?? false) && !landedAnnounced {
            landedAnnounced = true
            announceImmediate(landingCall(VoiceWords.landed, telemetry))
        } else if state == "LANDED" && prev?.state != "LANDED" && !landedAnnounced {
            // Fallback: state transition to LANDED
            landedAnnounced = true
            announceImmediate(landingCall(VoiceWords.landed, telemetry))
        }

        previousTelemetry = telemetry
    }

    /// Speak a test phrase so the user can verify volume and voice before flight
    func testVoice() {
        speech.activate()
        speech.speak("Voice check. Announcements are enabled.", interrupt: true)
    }

    var streamRocketID: UInt8?

    /// Reset when disconnecting or starting a new flight
    func reset() {
        resetFlightState()
        streamRocketID = nil
        lastLiveFrameAt = nil
        // Whichever rocket is heard next may be another one.
        handoverPending = true
        speech.stop()
    }

    // MARK: - Which rocket

    /// The rocket the callouts were last about, by name.
    private var calledName: String?
    /// The stream may be another rocket's since the last frame: the first
    /// frame says so, once it is known which rocket it is of.
    private var handoverPending = true

    /// The callouts moved to another rocket. Said only where the dashboard
    /// shows more than one: with one rocket there is nothing to tell apart.
    private func noteHandover() {
        guard let rocket = voiceRocket() else { return }
        if rocket.several, let called = calledName, called != rocket.name {
            announceImmediate(VoiceWords.nowCalling(rocket.name))
        }
        calledName = rocket.name
    }

    /// An event with its rocket in front, where more than one is shown. The
    /// readouts every few seconds carry no name: the event before them did.
    private func withName(_ callout: String) -> String {
        let rocket = voiceRocket()
        if let rocket { calledName = rocket.name }
        return VoiceWords.named(rocket?.several == true ? rocket?.name : nil, callout)
    }

    // MARK: - Lines that are not the flight's own

    func say(_ text: String) {
        guard isEnabled else { return }
        announcerLog("Speak next: \(text)")
        speech.speak(text, interrupt: false)
    }

    var landingCalled: Bool { landedAnnounced }

    /// Start following another rocket's stream (`VoiceRocketPolicy`).
    ///
    /// The one-shots and detectors were tracking the previous rocket's flight,
    /// so they start over. Without that, a rocket that flew earlier leaves
    /// apogee and landing marked as announced, and the next flight calls
    /// neither. `baseline` becomes the edge reference: a computer already past
    /// apogee or landed does not re-announce it at the switch, which a frame
    /// from the other rocket as the reference would cause.
    ///
    /// The pad position carries over unless the baseline gives a fresh one:
    /// rockets fly from one site, and a computer picked up mid-flight has no
    /// pad fix of its own. Picked up after burnout, that is not called but the
    /// altitude cadence it gates runs. Picked up past apogee or landed, those
    /// count as said: the live apogee votes toggle in descent (the V9's did on
    /// 2026-11-21), and each toggle would otherwise be a fresh "Apogee".
    /// Anything still playing finishes.
    func followStream(baseline: TelemetryData?) {
        let pad = launchLocation
        resetFlightState()
        launchLocation = pad
        previousTelemetry = baseline
        handoverPending = true
        // The voice only moves to a rocket that is being heard: its last frame
        // counts as just heard, so a launch on the very next one is called.
        lastLiveFrameAt = baseline == nil ? nil : now()
        guard let b = baseline else { return }
        if !b.launch_flag && b.state != "INFLIGHT",
           let lat = b.latitude, let lon = b.longitude, !lat.isNaN && !lon.isNaN {
            launchLocation = (lat: lat, lon: lon)
        }
        if b.past_apogee { apogeeAnnounced = true }
        if b.landed_flag || b.state == "LANDED" { landedAnnounced = true }
    }

    // MARK: - Event Detectors

    /// What was said of the flight before is behind it. PRELAUNCH says so for a
    /// rocket on the pad, but it needs a GNSS fix: indoors a simulated flight
    /// goes from READY to INFLIGHT, and a second one stayed mute. So does a
    /// simulation's start, and its Stop, after which nothing may be called of a
    /// descent that was broken off.
    static func isNewFlight(_ telemetry: TelemetryData, after prev: TelemetryData?) -> Bool {
        if telemetry.state == "PRELAUNCH" { return prev?.state != "PRELAUNCH" }
        guard let prev else { return false }
        if telemetry.sim_active {
            // Started; or started again, its Stop unheard over the radio.
            return prev.sim_active ? prev.state == "LANDED" && telemetry.state != "LANDED" : prev.state != "INFLIGHT"
        }
        // A frame that only lost the flag is the same flight.
        return prev.sim_active && telemetry.state != "INFLIGHT" && telemetry.state != "LANDED"
    }

    /// The first frame of a flight, straight after one on the pad. A flight
    /// joined later (voice switched on, a link that came back) has no liftoff
    /// to call: its frame before was no pad frame, or an old one.
    private func checkLiftoff(_ telemetry: TelemetryData, prev: TelemetryData?, prevAt: Date?) {
        guard !liftoffAnnounced else { return }
        let state = telemetry.state
        guard telemetry.launch_flag || state == "INFLIGHT" else { return }
        // Whatever the frame before was, this flight's liftoff is behind it.
        liftoffAnnounced = true
        guard state != "LANDED", !telemetry.landed_flag, !telemetry.past_apogee,
              let prev, prev.data_status == .live, !prev.launch_flag,
              prev.state == "READY" || prev.state == "PRELAUNCH",
              let prevAt, now().timeIntervalSince(prevAt) <= Self.liftoffMaxGap else { return }
        announceImmediate(withName(VoiceWords.liftoff))
    }

    /// The board says when its motor is out, in the frames that come twice a
    /// second. It used to be read from the top speed, which rises and then
    /// stays: over the radio that comes every 3 s, a short burn is over between
    /// two of them, and nothing was said until apogee.
    private func checkBurnout(_ telemetry: TelemetryData, prev: TelemetryData?, prevAt: Date?) {
        if let e = telemetry.vel_e, let n = telemetry.vel_n, let u = telemetry.vel_u {
            fastestHeard = max(fastestHeard, (e * e + n * n + u * u).squareRoot())
        }
        guard !pastBurnout, telemetry.burnout_flag else { return }
        // A board that was lifted off the bench burned nothing.
        guard max(fastestHeard, telemetry.altitude_rate ?? 0, topSpeed(telemetry) ?? 0)
                > Self.burnoutMinSpeed else { return }
        pastBurnout = true
        // Joined later, or after a gap: the moment has gone by.
        guard let prev, !prev.burnout_flag,
              let prevAt, now().timeIntervalSince(prevAt) <= Self.burnoutMaxGap else { return }

        let relayed = (telemetry.source_rocket_id ?? 0) > 0
        if !relayed, let top = topSpeed(telemetry) {
            announceImmediate(withName("Burnout. \(maxSpeedPhrase(top))"))
        } else {
            announceImmediate(withName("Burnout"))
        }
        if relayed { topSpeedDue = (since: now(), reported: telemetry.max_speed_mps) }
    }

    /// The top speed that was not in yet at burnout: said when the radio brings
    /// a new one, or when it would have.
    private func checkTopSpeed(_ telemetry: TelemetryData) {
        guard let due = topSpeedDue, let top = topSpeed(telemetry), !speech.isBusy else { return }
        let isNew = due.reported.map { abs(top - $0) >= Self.sameSpeed } ?? true
        guard isNew || now().timeIntervalSince(due.since) >= Self.topSpeedWait else { return }
        topSpeedDue = nil
        announce(maxSpeedPhrase(top))
        // An altitude that comes round while this is spoken would be dropped.
        lastAltitudeAnnounceTime = max(lastAltitudeAnnounceTime, now().addingTimeInterval(3 - Self.altitudeInterval))
    }

    /// This flight's top speed, as far as the board has reported it: nil while
    /// it is the number from before the flight, or less than was already heard.
    private func topSpeed(_ telemetry: TelemetryData) -> Float? {
        guard let top = telemetry.max_speed_mps, top > Self.burnoutMinSpeed else { return nil }
        if let before = topSpeedBefore, abs(top - before) < Self.sameSpeed { return nil }
        return top >= fastestHeard - 1 ? top : nil   // the radio rounds it to 1 m/s
    }

    private func maxSpeedPhrase(_ mps: Float) -> String {
        "Max speed \(UnitFormatter.spokenSpeed(Double(mps), system: unitSystem()))"
    }

    /// Drogue and main deployment, detected from the descent-rate curve — the
    /// only recovery signal present on BOTH the direct BLE link and the
    /// base-station relay (see `DeploymentWatcher`).
    ///
    /// The deployment itself interrupts, because it is the callout the flyer is
    /// waiting for.  The verdict follows a few seconds later on the ordinary
    /// path, once the rate has settled enough to be worth quoting.
    private func checkDeployment(_ telemetry: TelemetryData, state: String) {
        guard let event = deployment.step(
            now: now(),
            altitudeRateMps: telemetry.altitude_rate,
            altAglM: telemetry.pressure_alt,
            afterApogee: telemetry.past_apogee,
            landed: telemetry.landed_flag || state == "LANDED",
            profile: recovery()
        ) else { return }

        switch event {
        case let .deployed(kind, _):
            announceImmediate(withName(Self.deployedPhrase(kind)))
            // Hold the cadence off so the readout that follows is the verdict,
            // not a periodic callout carrying the same number.
            lastDescentAnnounceTime = now()
        case let .verdict(_, rateMps, nominal):
            announce(verdictPhrase(rateMps: rateMps, nominal: nominal))
            lastDescentAnnounceTime = now()
        }
    }

    static func deployedPhrase(_ kind: DeploymentKind) -> String {
        switch kind {
        case .drogue: return "Drogue out."
        case .main:   return "Main out."
        case .chute:  return "Chute out."
        }
    }

    /// A nominal rate earns the words "good chute"; anything else is reported
    /// as the bare number (#813).  Saying "no chute" at 200 m changes nothing
    /// the flyer can do and is the callout most likely to be wrong — the rate
    /// itself is the honest signal, and they can judge it.
    private func verdictPhrase(rateMps: Double, nominal: Bool) -> String {
        let rate = UnitFormatter.spokenSpeed(rateMps, system: unitSystem())
        return nominal ? "Good chute, descending \(rate)" : "Descending \(rate)"
    }

    /// Direction word for a SIGNED altitude rate, or nil within the deadband
    /// (near-level → omit direction).  Single source of truth so a callout's
    /// spoken direction can never contradict the rate's sign.  #235: "climbing"
    /// was announced during descent because the word came from the apogee-phase
    /// flag (`alt_apo`, which clears below ~15 m AGL near landing) instead of
    /// the rate.
    static func climbDescendWord(forRate rate: Float, deadband: Float = 1.0) -> String? {
        if rate >  deadband { return "climbing" }
        if rate < -deadband { return "descending" }
        return nil
    }

    private func checkPeriodicAltitude(_ telemetry: TelemetryData) {
        let t = now()
        guard t.timeIntervalSince(lastAltitudeAnnounceTime) >= Self.altitudeInterval else { return }
        guard let alt = telemetry.pressure_alt else { return }

        lastAltitudeAnnounceTime = t
        let altStr = UnitFormatter.spokenAltitude(Double(alt), system: unitSystem())
        // Only include the vertical rate after burnout — during powered flight
        // it changes too rapidly to be meaningful.  The direction word comes
        // from the rate's sign (#235), never the apogee phase, so it can't
        // contradict the motion (e.g. "climbing" while descending near landing).
        if let rate = telemetry.altitude_rate,
           let word = Self.climbDescendWord(forRate: rate) {
            announce("\(altStr), \(word) \(UnitFormatter.spokenSpeed(Double(abs(rate)), system: unitSystem()))")
        } else {
            announce(altStr)
        }
    }

    private func checkDescentCallout(_ telemetry: TelemetryData) {
        let t = now()
        guard t.timeIntervalSince(lastDescentAnnounceTime) >= Self.descentInterval else { return }
        guard let alt = telemetry.pressure_alt else { return }

        lastDescentAnnounceTime = t

        let altStr = UnitFormatter.spokenAltitude(Double(alt), system: unitSystem())
        if let rate = telemetry.altitude_rate,
           let word = Self.climbDescendWord(forRate: rate) {
            announce("\(altStr), \(word) \(UnitFormatter.spokenSpeed(Double(abs(rate)), system: unitSystem()))")
        } else {
            announce(altStr)
        }
    }

    // MARK: - Predicted landing

    /// One live descent frame: refresh the prediction and push the landing
    /// call back to when it is now due.  While frames keep coming the call
    /// keeps moving, so it only fires once the link has gone quiet.
    private func trackDescentForLandingCall(_ telemetry: TelemetryData) {
        // A live frame from well off the ground after a predicted call: the
        // link came back and the rocket is still flying, so the prediction
        // was early.  Take the call back and let the real landing make it.
        if landingWasPredicted, let alt = telemetry.pressure_alt,
           Double(alt) > DeploymentWatcher.minAglM {
            landingWasPredicted = false
            landedAnnounced = false
        }
        touchdown.observe(now: now(), altAglM: telemetry.pressure_alt,
                          altitudeRateMps: telemetry.altitude_rate,
                          profile: recovery())
        lastLiveDescent = telemetry
        guard !landedAnnounced, let due = touchdown.callDueAt else { return }
        landingCallTimer = schedule(due) { [weak self] in self?.checkPredictedLanding() }
    }

    /// Make the landing call from the prediction once it is due and the link
    /// has gone quiet.  The landed frame that arrives minutes later, once
    /// someone walks into range, then finds the call already made.
    private func checkPredictedLanding() {
        guard isEnabled, !landedAnnounced,
              let due = touchdown.callDueAt, now() >= due,
              let last = lastLiveDescent else { return }
        landedAnnounced = true
        landingWasPredicted = true
        landingCallTimer = nil
        announceImmediate(landingCall(VoiceWords.predictedLanding, last))
    }

    /// Production `schedule`: a timer on the main run loop, which is where
    /// telemetry dispatch runs.  Common modes, so it also fires while the
    /// operator is scrolling the dashboard.
    static func mainQueueSchedule(_ at: Date, _ action: @escaping () -> Void) -> AnyCancellable {
        let timer = Timer(timeInterval: max(0, at.timeIntervalSinceNow), repeats: false) { _ in
            action()
        }
        RunLoop.main.add(timer, forMode: .common)
        return AnyCancellable { timer.invalidate() }
    }

    // MARK: - Where it landed

    /// "Landed. 1900 feet north-east of the pad" (#2157 `T06-S9`): how far and
    /// which way, from where it left. The bare word with no pad or no fix.
    private func landingCall(_ word: String, _ telemetry: TelemetryData) -> String {
        withName(VoiceWords.landing(word, fromPad: fromPad(telemetry)))
    }

    private func fromPad(_ telemetry: TelemetryData) -> String? {
        guard let launch = launchLocation,
              let lat = telemetry.latitude, let lon = telemetry.longitude,
              !lat.isNaN && !lon.isNaN else {
            return nil
        }
        return VoiceWords.fromPad(
            distanceM: haversineDistance(lat1: launch.lat, lon1: launch.lon, lat2: lat, lon2: lon),
            bearingDeg: LocationManager.bearing(lat1: launch.lat, lon1: launch.lon, lat2: lat, lon2: lon),
            system: unitSystem())
    }

    /// Haversine formula: returns distance in meters between two GPS coordinates
    private func haversineDistance(lat1: Double, lon1: Double,
                                   lat2: Double, lon2: Double) -> Double {
        let R = 6371000.0 // Earth radius in meters
        let dLat = (lat2 - lat1) * .pi / 180.0
        let dLon = (lon2 - lon1) * .pi / 180.0
        let a = sin(dLat / 2) * sin(dLat / 2) +
                cos(lat1 * .pi / 180.0) * cos(lat2 * .pi / 180.0) *
                sin(dLon / 2) * sin(dLon / 2)
        let c = 2 * atan2(sqrt(a), sqrt(1 - a))
        return R * c
    }

    // MARK: - Speak policy

    /// Speak a periodic announcement. Skips if already speaking — the next
    /// scheduled callout will have fresher data instead of queuing stale info.
    private func announce(_ message: String) {
        guard !speech.isBusy else {
            announcerLog("Skip [isSpeaking]: \(message)")
            return
        }
        announcerLog("Speak: \(message)")
        speech.speak(message, interrupt: false)
    }

    /// Immediately speak a critical announcement, cancelling current speech.
    private func announceImmediate(_ message: String) {
        announcerLog("Speak: \(message)")
        speech.speak(message, interrupt: true)
    }

    // MARK: - State Reset

    private func resetFlightState() {
        liftoffAnnounced = false
        pastBurnout = false
        apogeeAnnounced = false
        landedAnnounced = false
        topSpeedBefore = nil
        fastestHeard = 0
        topSpeedDue = nil
        lastAltitudeAnnounceTime = .distantPast
        lastDescentAnnounceTime = .distantPast
        launchLocation = nil
        deployment.reset()
        touchdown.reset()
        lastLiveDescent = nil
        landingWasPredicted = false
        landingCallTimer = nil
    }
}

// MARK: - Production speech engine

/// AVSpeechSynthesizer + AVAudioSession behind the AnnouncerSpeech seam.
/// Everything platform-audio lives here: ducking category, interruption /
/// route-change / media-services-reset recovery, per-utterance settings.
final class SystemSpeech: NSObject, AnnouncerSpeech, AVSpeechSynthesizerDelegate {

    private let synthesizer = AVSpeechSynthesizer()
    private static let speechRate: Float = 0.52   // AVSpeechUtterance default is 0.5

    /// What happened to the session, kept on disk (#2052: the speaker icon
    /// is often orange and nothing said why).
    private let events = AudioEventLog.shared

    private(set) var sessionActive: Bool = false {
        didSet { onStatusChange?() }
    }
    private(set) var lastError: String? {
        didSet { onStatusChange?() }
    }
    var onStatusChange: (() -> Void)?

    /// The utterances handed to the synthesizer and not yet finished: one
    /// playing, and any that wait behind it.
    private var outstanding: Set<ObjectIdentifier> = []
    private var speakingSince = Date.distantPast
    /// didFinish/didCancel normally clear `speaking`, but if the delegate
    /// callback is lost (audio session dying mid-utterance) a latched value
    /// would make the policy skip every skippable callout for the rest of
    /// the flight.  No utterance runs anywhere near this long — treat an
    /// older claim as stale rather than staying mute.
    private static let busyStaleAfter: TimeInterval = 15
    var isBusy: Bool {
        !outstanding.isEmpty && Date().timeIntervalSince(speakingSince) < Self.busyStaleAfter
    }

    override init() {
        super.init()
        synthesizer.delegate = self
        configureSession()

        // Recover from interruptions (phone call, Siri) and route changes
        // (BT pair/unpair, headphone unplug). Without these, the session can
        // silently end and the next utterance never reaches the speaker.
        let nc = NotificationCenter.default
        nc.addObserver(self,
                       selector: #selector(handleInterruption(_:)),
                       name: AVAudioSession.interruptionNotification,
                       object: nil)
        nc.addObserver(self,
                       selector: #selector(handleRouteChange(_:)),
                       name: AVAudioSession.routeChangeNotification,
                       object: nil)
        nc.addObserver(self,
                       selector: #selector(handleMediaServicesReset(_:)),
                       name: AVAudioSession.mediaServicesWereResetNotification,
                       object: nil)

        // For the record only (#2052): nothing below changes the session.
        nc.addObserver(self,
                       selector: #selector(handleMediaServicesLost(_:)),
                       name: AVAudioSession.mediaServicesWereLostNotification,
                       object: nil)
        for name in [UIApplication.willResignActiveNotification,
                     UIApplication.didEnterBackgroundNotification,
                     UIApplication.willEnterForegroundNotification,
                     UIApplication.didBecomeActiveNotification] {
            nc.addObserver(self,
                           selector: #selector(handleAppLifecycle(_:)),
                           name: name,
                           object: nil)
        }
        events.record("announcer created; \(sessionSummary())")
    }

    deinit {
        NotificationCenter.default.removeObserver(self)
    }

    // MARK: AnnouncerSpeech

    func speak(_ text: String, interrupt: Bool) {
        if interrupt {
            synthesizer.stopSpeaking(at: .immediate)
            outstanding.removeAll()
        }
        // Defensive: re-assert category and activate before every speech.
        // Other views (e.g. the keyboard in SimulationView) may have changed
        // the category, and silent route changes can downgrade the session.
        configureSession()
        activate(because: "callout")

        let utterance = AVSpeechUtterance(string: text)
        utterance.voice = AVSpeechSynthesisVoice(language: "en-US")
        utterance.rate = Self.speechRate
        utterance.pitchMultiplier = 1.0
        // volume = 1.0 means "play at full per-utterance gain"; final loudness
        // is then scaled by the iPhone hardware volume buttons. No in-app
        // slider needed — phone volume is the volume.
        utterance.volume = 1.0
        utterance.postUtteranceDelay = 0.1

        // Without `interrupt` the synthesizer speaks it after what it is
        // speaking now, and after anything that already waits.
        outstanding.insert(ObjectIdentifier(utterance))
        speakingSince = Date()
        synthesizer.speak(utterance)
    }

    func stop() {
        synthesizer.stopSpeaking(at: .immediate)
        outstanding.removeAll()
    }

    func activate() {
        activate(because: "app asked")
    }

    /// `cause` is for the record: it is written only when the session flag
    /// goes from off to on, or when turning it on fails, so the callouts'
    /// own activation (every utterance) does not fill the record.
    func activate(because cause: String) {
        configureSession()
        let wasActive = sessionActive
        do {
            try AVAudioSession.sharedInstance().setActive(true)
            sessionActive = true
            lastError = nil
            if !wasActive { events.record("session on (\(cause))") }
        } catch {
            sessionActive = false
            lastError = "activate: \(error.localizedDescription)"
            announcerLog("Audio session activate failed: \(error)")
            events.record("session on FAILED (\(cause)): \(error.localizedDescription) "
                          + "[code \((error as NSError).code)]")
        }
    }

    func deactivate() {
        do {
            try AVAudioSession.sharedInstance().setActive(
                false, options: [.notifyOthersOnDeactivation])
            sessionActive = false
            events.record("session off (voice off)")
        } catch {
            // Deactivation can fail if speech is mid-utterance — that's fine.
            announcerLog("Audio session deactivate failed: \(error)")
            events.record("session off FAILED: \(error.localizedDescription)")
        }
    }

    // MARK: Session plumbing

    private func configureSession() {
        do {
            try AVAudioSession.sharedInstance().setCategory(
                .playback,
                mode: .voicePrompt,
                options: [.mixWithOthers, .duckOthers]
            )
            lastError = nil
        } catch {
            lastError = "config: \(error.localizedDescription)"
            announcerLog("Audio session config failed: \(error)")
            events.record("category set FAILED: \(error.localizedDescription)")
        }
    }

    /// The session as iOS reports it right now, for the record: category,
    /// mode, mixing, where the sound goes, and whether another app plays.
    /// A category other than Playback/VoicePrompt means something else in
    /// the app changed it.
    private func sessionSummary() -> String {
        let session = AVAudioSession.sharedInstance()
        let category = session.category.rawValue
            .replacingOccurrences(of: "AVAudioSessionCategory", with: "")
        let mode = session.mode.rawValue
            .replacingOccurrences(of: "AVAudioSessionMode", with: "")
        var mixing: [String] = []
        if session.categoryOptions.contains(.mixWithOthers) { mixing.append("mix") }
        if session.categoryOptions.contains(.duckOthers) { mixing.append("duck") }
        let outputs = session.currentRoute.outputs.map { $0.portType.rawValue }
        return "\(category)/\(mode) \(mixing.isEmpty ? "no mixing" : mixing.joined(separator: "+"))"
            + " out=\(outputs.isEmpty ? "none" : outputs.joined(separator: "+"))"
            + " other audio=\(session.isOtherAudioPlaying ? "yes" : "no")"
    }

    @objc private func handleInterruption(_ note: Notification) {
        guard let info = note.userInfo,
              let raw = info[AVAudioSessionInterruptionTypeKey] as? UInt,
              let type = AVAudioSession.InterruptionType(rawValue: raw) else { return }
        // For the record (#2052): why, and whether iOS says to resume.
        let reason = info[AVAudioSessionInterruptionReasonKey] as? UInt
        let options = info[AVAudioSessionInterruptionOptionKey] as? UInt
        let otherSession = note.object != nil
            && (note.object as AnyObject?) !== AVAudioSession.sharedInstance()

        DispatchQueue.main.async { [weak self] in
            guard let self = self else { return }
            switch type {
            case .began:
                let wasActive = self.sessionActive
                self.sessionActive = false
                announcerLog("Audio interrupted")
                self.events.record(
                    "interruption began: \(AudioEventText.interruptionReason(reason))"
                    + (otherSession ? " (not the app's shared session)" : "")
                    + "; flag was \(wasActive ? "on" : "off"); \(self.sessionSummary())")
            case .ended:
                announcerLog("Audio interruption ended — reactivating")
                let resume = options.map { $0 & 1 == 1 ? "yes" : "no" } ?? "not given"
                self.events.record("interruption ended: should resume=\(resume)")
                self.activate(because: "interruption ended")
            @unknown default:
                break
            }
        }
    }

    @objc private func handleRouteChange(_ note: Notification) {
        guard let info = note.userInfo,
              let raw = info[AVAudioSessionRouteChangeReasonKey] as? UInt,
              AVAudioSession.RouteChangeReason(rawValue: raw) != nil else { return }

        DispatchQueue.main.async { [weak self] in
            guard let self = self else { return }
            self.events.record("route change: \(AudioEventText.routeChangeReason(raw)); "
                               + self.sessionSummary())
            // Re-assert the category. Some route changes (BT disconnect,
            // headphone unplug) can implicitly downgrade the session back to
            // ambient, which respects the silent switch and would mute us.
            self.activate(because: "route change")
        }
    }

    @objc private func handleMediaServicesReset(_ note: Notification) {
        DispatchQueue.main.async { [weak self] in
            announcerLog("Media services reset — reconfiguring")
            self?.events.record("media services reset")
            self?.activate(because: "media services reset")
        }
    }

    @objc private func handleMediaServicesLost(_ note: Notification) {
        DispatchQueue.main.async { [weak self] in
            self?.events.record("media services lost")
        }
    }

    /// The app leaving the front and coming back, for the record only: an
    /// interruption means little without knowing where the app was.
    @objc private func handleAppLifecycle(_ note: Notification) {
        let what: String
        switch note.name {
        case UIApplication.willResignActiveNotification: what = "app inactive"
        case UIApplication.didEnterBackgroundNotification: what = "app to background"
        case UIApplication.willEnterForegroundNotification: what = "app coming to front"
        default: what = "app active"
        }
        let withSession = note.name == UIApplication.didBecomeActiveNotification
        DispatchQueue.main.async { [weak self] in
            guard let self = self else { return }
            self.events.record(
                "\(what); flag \(self.sessionActive ? "on" : "off")"
                + (withSession ? "; \(self.sessionSummary())" : ""))
        }
    }

    // MARK: AVSpeechSynthesizerDelegate

    func speechSynthesizer(_ synthesizer: AVSpeechSynthesizer,
                           didFinish utterance: AVSpeechUtterance) {
        outstanding.remove(ObjectIdentifier(utterance))
    }

    func speechSynthesizer(_ synthesizer: AVSpeechSynthesizer,
                           didCancel utterance: AVSpeechUtterance) {
        outstanding.remove(ObjectIdentifier(utterance))
    }
}

private func announcerLog(_ message: String) {
    print("[Announcer] \(message)")
}
