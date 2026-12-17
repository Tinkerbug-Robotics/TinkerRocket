//
//  FlightAnnouncerSessionRecoveryTests.swift
//  TinkerRocketAppTests
//
//  #2052: iOS interrupts the audio session for another app or service and
//  often never says the interruption is over (four times on the 12-13 flight
//  tests, none ended).  The speaker icon stayed orange until a callout, a
//  manual toggle or a restart.  The announcer now turns the session back on
//  when the app comes to the front, and retries every 10 s while the app is
//  in front with voice on and the session off.
//

import XCTest
import Combine
@testable import TinkerRocketApp

final class FlightAnnouncerSessionRecoveryTests: XCTestCase {

    /// A speech engine whose session iOS can interrupt and can refuse to
    /// turn back on, reporting every change the way `SystemSpeech` does.
    final class SessionSpeech: AnnouncerSpeech {
        var isBusy = false
        var sessionActive = true { didSet { onStatusChange?() } }
        var lastError: String?
        var onStatusChange: (() -> Void)?
        /// iOS refuses to turn the session on (another session holds it).
        var refuse = false
        /// What asked for each activation, in order.
        var causes: [String] = []

        func speak(_ text: String, interrupt: Bool) {}
        func stop() {}
        func activate() { activate(because: "app asked") }
        func activate(because cause: String) {
            causes.append(cause)
            if refuse {
                lastError = "activate: refused"
                sessionActive = false
            } else {
                lastError = nil
                sessionActive = true
            }
        }
        func deactivate() { sessionActive = false }

        /// iOS posts "interruption began" and never the end.
        func interrupt() { sessionActive = false }
    }

    /// One-shot actions the test fires by hand, standing in for the main
    /// queue timer.
    final class Scheduler {
        private(set) var pending: [(id: Int, at: Date, action: () -> Void)] = []
        private var nextID = 0

        func schedule(_ at: Date, _ action: @escaping () -> Void) -> AnyCancellable {
            let id = nextID
            nextID += 1
            pending.append((id, at, action))
            return AnyCancellable { [weak self] in self?.pending.removeAll { $0.id == id } }
        }

        func fireNext() {
            let next = pending.removeFirst()
            next.action()
        }
    }

    private var speech: SessionSpeech!
    private var scheduler: Scheduler!
    private var center: NotificationCenter!
    private var inFront = true
    private let t0 = Date(timeIntervalSince1970: 1_800_000_000)

    /// Voice on, session on, nothing pending, no activation counted yet.
    private func makeAnnouncer() -> FlightAnnouncer {
        speech = SessionSpeech()
        scheduler = Scheduler()
        center = NotificationCenter()
        inFront = true
        let start = t0
        let s = scheduler!
        let a = FlightAnnouncer(speech: speech, now: { start }, unitSystem: { .metric },
                                persistEnabled: false, recovery: { nil },
                                schedule: { s.schedule($0, $1) },
                                isInFront: { [unowned self] in self.inFront },
                                notificationCenter: center)
        a.isEnabled = true
        speech.causes = []
        XCTAssertTrue(a.audioSessionActive)
        XCTAssertTrue(scheduler.pending.isEmpty)
        return a
    }

    private func comeToFront() {
        inFront = true
        center.post(name: UIApplication.didBecomeActiveNotification, object: nil)
    }

    func testInterruptedInFront_retriesAfterTenSeconds() {
        let a = makeAnnouncer()
        speech.interrupt()

        XCTAssertFalse(a.audioSessionActive, "orange: voice on, session off")
        XCTAssertEqual(scheduler.pending.count, 1)
        XCTAssertEqual(scheduler.pending[0].at, t0.addingTimeInterval(10))

        scheduler.fireNext()
        XCTAssertEqual(speech.causes, ["retry"])
        XCTAssertTrue(a.audioSessionActive, "green again")
        XCTAssertNil(a.lastSessionError)
        XCTAssertTrue(scheduler.pending.isEmpty, "stops once the session is back")
    }

    func testRefused_showsTheErrorAndKeepsTrying() {
        let a = makeAnnouncer()
        speech.refuse = true
        speech.interrupt()

        scheduler.fireNext()
        XCTAssertEqual(speech.causes, ["retry"])
        XCTAssertEqual(a.lastSessionError, "activate: refused", "red: iOS won't let the app speak")
        XCTAssertEqual(scheduler.pending.count, 1, "tries again")

        speech.refuse = false
        scheduler.fireNext()
        XCTAssertEqual(speech.causes, ["retry", "retry"])
        XCTAssertTrue(a.audioSessionActive)
        XCTAssertNil(a.lastSessionError)
        XCTAssertTrue(scheduler.pending.isEmpty)
    }

    func testInBackground_waitsForTheFront() {
        let a = makeAnnouncer()
        inFront = false
        speech.interrupt()

        scheduler.fireNext()
        XCTAssertEqual(speech.causes, [], "no activation in the background")
        XCTAssertTrue(scheduler.pending.isEmpty, "stops until the app comes to the front")
        XCTAssertFalse(a.audioSessionActive)

        comeToFront()
        XCTAssertEqual(speech.causes, ["app came to front"])
        XCTAssertTrue(a.audioSessionActive)
        XCTAssertTrue(scheduler.pending.isEmpty)
    }

    func testComingToFrontRefused_startsTheRetry() {
        let a = makeAnnouncer()
        inFront = false
        speech.interrupt()
        scheduler.fireNext()                // in the background: gives up for now

        speech.refuse = true
        comeToFront()
        XCTAssertEqual(speech.causes, ["app came to front"])
        XCTAssertNotNil(a.lastSessionError)
        XCTAssertEqual(scheduler.pending.count, 1)

        speech.refuse = false
        scheduler.fireNext()
        XCTAssertEqual(speech.causes, ["app came to front", "retry"])
        XCTAssertTrue(a.audioSessionActive)
    }

    func testComingToFrontWithTheSessionOn_doesNothing() {
        _ = makeAnnouncer()
        comeToFront()
        XCTAssertEqual(speech.causes, [])
        XCTAssertTrue(scheduler.pending.isEmpty)
    }

    func testVoiceOff_neverRetriesOrRecovers() {
        let a = makeAnnouncer()
        a.isEnabled = false

        XCTAssertFalse(speech.sessionActive)
        XCTAssertTrue(scheduler.pending.isEmpty, "turning voice off is not an interruption")

        comeToFront()
        XCTAssertEqual(speech.causes, [], "voice off: the session stays off")
    }

    func testInterruptedWithVoiceOff_doesNotRetry() {
        let a = makeAnnouncer()
        a.isEnabled = false
        speech.sessionActive = true          // say something else turned it on
        speech.interrupt()
        XCTAssertTrue(scheduler.pending.isEmpty)
        XCTAssertFalse(a.isEnabled)
    }
}
