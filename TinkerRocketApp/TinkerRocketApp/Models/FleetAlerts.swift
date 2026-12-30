//
//  FleetAlerts.swift
//  TinkerRocketApp
//
//  What the app says and shows of its rockets with no screen asking (#2157
//  "Voice and alerts in one pass"): a rocket that turned red on the pad and
//  the radio link (`RocketCallouts`), and a launch the flight computer did not
//  detect (`MissedLaunch`).  It lives with the fleet, not with a view: a view
//  that is not on screen runs nothing, and a phone in a pocket shows none.
//
//  The rules are in those two files and are shared with Android.  Here are
//  only the facts they are fed: the dashboard's own rows, so the voice never
//  says of a rocket what its row does not show, and when the radio last heard
//  each rocket.
//

import Foundation
import UIKit

/// The pop-up of a launch nobody detected.
struct MissedLaunchNotice: Equatable {
    let title: String
    let text: String
}

final class FleetAlerts {
    nonisolated deinit {}

    /// How often the rows are looked at.
    static let period: TimeInterval = 1

    private weak var fleet: BLEFleet?

    /// The dashboard's rows, set by the dashboard, which has the rockets'
    /// settings (`BLEFleet.namedRows`). Empty until then: nothing is said.
    var rows: (Date) -> [NamedRow] = { _ in [] }
    /// Shows a notice over whatever page is open. False while it cannot: the
    /// app is not in front, or another question is up. It is tried again.
    var present: (MissedLaunchNotice) -> Bool = TopAlert.show
    var vibrate: () -> Void = { Haptics.play(.warning) }

    private var callouts = RocketCallouts()
    private var missed: [RocketKey: MissedLaunch] = [:]
    /// When a base station last heard each rocket live, in this run of the
    /// app. A rocket it only holds an old frame of was never heard.
    private var radioHeardAt: [RocketKey: Date] = [:]
    private var lastLook = Date.distantPast
    private var waiting: MissedLaunchNotice?
    private var timer: Timer?

    init(fleet: BLEFleet) {
        self.fleet = fleet
    }

    /// Look once a second from here on, frames or none: a lost link is the
    /// lack of them. In the background the base station's own re-sent frames
    /// are what keeps the app running (`noteFrame`).
    func start() {
        guard timer == nil else { return }
        let timer = Timer(timeInterval: Self.period, repeats: true) { [weak self] _ in
            guard let self, let fleet = self.fleet else { return }
            self.look(now: fleet.nowProvider())
        }
        RunLoop.main.add(timer, forMode: .common)
        self.timer = timer
    }

    /// Every rocket frame the fleet is handed, relayed or direct.
    func noteFrame(_ telemetry: TelemetryData, key: RocketKey, from device: BLEDevice) {
        let now = device.nowProvider()
        if device.isBaseStation, telemetry.data_status == .live { radioHeardAt[key] = now }
        // The virtual rocket's flights are scripted: it detects every launch.
        if device.peripheralID != VirtualRocketDriver.peripheralID {
            var watch = missed[key] ?? MissedLaunch()
            let seen = watch.note(telemetry, now: now)
            missed[key] = watch
            if seen { raiseMissedLaunch(of: key, now: now) }
        }
        look(now: now)
    }

    /// Hand the rows to the rules, and say what comes back.
    func look(now: Date) {
        guard abs(now.timeIntervalSince(lastLook)) >= Self.period else { return }
        lastLook = now
        showWaiting()
        guard let fleet else { return }
        let voice = voiceKey
        let landingCalled = fleet.flightAnnouncer?.landingCalled ?? false
        let rockets = rows(now).map { facts(of: $0, voice: voice, landingCalled: landingCalled, now: now) }
        for line in callouts.note(rockets, now: now) {
            fleet.flightAnnouncer?.say(line.spoken)
        }
    }

    // MARK: - Which rocket the flight's callouts are about

    /// The rocket whose frames the announcer was handed last.
    private var voiceKey: RocketKey? {
        guard let bs = fleet?.voiceDevice, let rid = bs.voiceStreamRocketID else { return nil }
        return RocketKey(networkID: bs.networkID, rocketID: rid)
    }

    /// For `TelemetryAnnouncer.voiceRocket`.
    func voiceRocket() -> VoiceRocket? {
        guard let fleet, let key = voiceKey else { return nil }
        let shown = rows(fleet.nowProvider())
        guard let row = shown.first(where: { $0.rocket.key == key }) else { return nil }
        return VoiceRocket(name: row.name, several: Self.several(shown))
    }

    /// More than one rocket is shown. Two boards in one rocket are one.
    private static func several(_ rows: [NamedRow]) -> Bool {
        Set(rows.map(\.name)).count > 1
    }

    // MARK: - A row as the rules take it

    func facts(of row: NamedRow, voice: RocketKey?, landingCalled: Bool, now: Date) -> RocketCallouts.Facts {
        let rocket = row.rocket
        let isVoice = voice != nil && rocket.key == voice
        let phase: RocketCallouts.Facts.Phase
        switch row.row.phase {
        case .boost, .coast, .descent:
            // A landing called from the prediction: it is down, out of range.
            phase = isVoice && landingCalled ? .landed : .flight
        case .landed:
            phase = .landed
        case .off, .powerOffSent:
            phase = .off
        case .waiting, .starting, .calibrating, .onPad, .unknown:
            phase = .pad
        }
        let heard = rocket.relays.isEmpty ? nil : rocket.key.flatMap { radioHeardAt[$0] }
        return RocketCallouts.Facts(
            id: String(describing: rocket.id), name: row.name, phase: phase,
            level: row.row.verdict.level, headline: row.row.verdict.headline,
            radioSilentSec: heard.map { now.timeIntervalSince($0) },
            lostAfterSec: max(RocketFreshness.lostAfter,
                              Double(LoraPadPacing.lostAfterMs(gapMs: rocket.padGapMs)) / 1000),
            isVoice: isVoice,
            baseDown: !rocket.relays.isEmpty && rocket.relays.allSatisfy { $0.baseStation.droppedAt != nil })
    }

    // MARK: - A launch nobody detected

    private func raiseMissedLaunch(of key: RocketKey, now: Date) {
        let shown = rows(now)
        // Not on the dashboard: somebody else's rocket, or one put away.
        guard let row = shown.first(where: { $0.rocket.key == key }) else { return }
        fleet?.flightAnnouncer?.sayNow(
            VoiceWords.named(Self.several(shown) ? row.name : nil, VoiceWords.launchNotDetected))
        waiting = MissedLaunchNotice(title: VoiceWords.launchNotDetectedTitle,
                                     text: VoiceWords.launchNotDetectedText(row.name))
        showWaiting()
    }

    private func showWaiting() {
        guard let notice = waiting, present(notice) else { return }
        waiting = nil
        vibrate()
    }
}

/// A pop-up over whatever page is open, a sheet too. A view's own alert
/// cannot be: the dashboard's pages are sheets, and an alert of the page under
/// a sheet waits until the sheet is closed.
enum TopAlert {
    static func show(_ notice: MissedLaunchNotice) -> Bool {
        guard UIApplication.shared.applicationState == .active,
              let scene = UIApplication.shared.connectedScenes.compactMap({ $0 as? UIWindowScene })
                  .first(where: { $0.activationState == .foregroundActive }),
              var top = (scene.keyWindow ?? scene.windows.first)?.rootViewController else { return false }
        while let next = top.presentedViewController, !next.isBeingDismissed { top = next }
        // Another question is up, a pyro confirmation perhaps: it keeps the
        // screen, and this one comes after it.
        guard !(top is UIAlertController) else { return false }
        let alert = UIAlertController(title: notice.title, message: notice.text, preferredStyle: .alert)
        alert.addAction(UIAlertAction(title: "OK", style: .default))
        top.present(alert, animated: true)
        return true
    }
}
