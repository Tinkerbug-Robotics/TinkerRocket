//
//  FleetAlerts.swift
//  TinkerRocketApp
//
//  What the app says of its rockets with no screen asking (#2157 "Voice and
//  alerts in one pass"): a rocket that turned red on the pad, and the radio
//  link (`RocketCallouts`).  It lives with the fleet, not with a view: a view
//  that is not on screen runs nothing, and a phone in a pocket shows none.
//
//  The rules are in that file and are shared with Android.  Here are only the
//  facts they are fed: the dashboard's own rows, so the voice never says of a
//  rocket what its row does not show, and when the radio last heard each
//  rocket.
//

import Foundation

final class FleetAlerts {
    nonisolated deinit {}

    /// How often the rows are looked at.
    static let period: TimeInterval = 1

    private weak var fleet: BLEFleet?

    /// The dashboard's rows, set by the dashboard, which has the rockets'
    /// settings (`BLEFleet.namedRows`). Empty until then: nothing is said.
    var rows: (Date) -> [NamedRow] = { _ in [] }

    private var callouts = RocketCallouts()
    /// When a base station last heard each rocket live, in this run of the
    /// app. A rocket it only holds an old frame of was never heard.
    private var radioHeardAt: [RocketKey: Date] = [:]
    private var lastLook = Date.distantPast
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
        look(now: now)
    }

    /// Hand the rows to the rules, and say what comes back.
    func look(now: Date) {
        guard abs(now.timeIntervalSince(lastLook)) >= Self.period else { return }
        lastLook = now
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
        guard let link = fleet?.calloutLink, let rid = link.voiceStreamRocketID else { return nil }
        return RocketKey(networkID: link.networkID, rocketID: rid)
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
}
