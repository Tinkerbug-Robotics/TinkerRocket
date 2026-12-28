import XCTest
@testable import TinkerRocketApp

/// #836 item 3 — a relayed rocket that had stopped transmitting rendered its
/// go/no-go and telemetry cards at FULL brightness, however old the last
/// packet was.
///
/// `RocketSubject.freshness()` already existed and already knew the answer,
/// but it drove exactly one thing: a 7-point colored dot on the rocket chip.
/// The focused/direct dashboard had the whole treatment — a status banner, a
/// 0.5 dim on every card — driven off `effectiveDataStatus`; the relayed
/// path never got wired up.
///
/// Dimming alone is not the whole fix. Every other card shows a MEASUREMENT,
/// which stays true of the moment it was taken. The health card shows a
/// RECOMMENDATION, and "Ready to fly" derived from minutes-old sensor bits is
/// an assertion about right now that nothing supports. It is held instead.
final class StaleTelemetryTreatmentTests: XCTestCase {

    // MARK: - Age text

    func testAgeText_SecondsUnderAMinuteThenMinutes() {
        XCTAssertEqual(RocketFreshness.ageText(0), "0 s")
        XCTAssertEqual(RocketFreshness.ageText(47), "47 s")
        XCTAssertEqual(RocketFreshness.ageText(59.9), "59 s")
        XCTAssertEqual(RocketFreshness.ageText(60), "1 min")
        XCTAssertEqual(RocketFreshness.ageText(3599), "59 min")
    }

    func testAgeText_NonFiniteDoesNotTrap() {
        // `.lost(lastSeen: nil)` yields a non-finite age, and Int(.infinity)
        // is a TRAP in Swift, not a large number.  A rocket in the roster
        // that has never been heard would have crashed the dashboard.
        XCTAssertEqual(RocketFreshness.ageText(.infinity), "unknown")
        XCTAssertEqual(RocketFreshness.ageText(.nan), "unknown")
        XCTAssertEqual(RocketFreshness.ageText(-1), "unknown")
    }

    // MARK: - Card dimming

    func testCardOpacity_MatchesTheFocusedDashboard() {
        // 0.5 is DashboardView's own staleOpacity.  Pinned so a rocket does
        // not change appearance when it gains or loses focus.
        XCTAssertEqual(RocketFreshness.live.cardOpacity, 1.0)
        XCTAssertEqual(RocketFreshness.stale(age: 10).cardOpacity, 0.5)
        XCTAssertEqual(RocketFreshness.lost(lastSeen: nil).cardOpacity, 0.35)
    }

    // MARK: - Age handed to the go/no-go card

    func testStaleAgeSec_NilOnlyWhileLive() {
        // nil is what tells the health card to assert a verdict, so it must
        // mean live and nothing else.
        XCTAssertNil(RocketFreshness.live.staleAgeSec())
        XCTAssertEqual(RocketFreshness.stale(age: 12).staleAgeSec(), 12)
    }

    func testStaleAgeSec_LostReportsAgeSinceLastSeen() {
        let now = Date()
        let seen = now.addingTimeInterval(-300)
        let age = try? XCTUnwrap(RocketFreshness.lost(lastSeen: seen).staleAgeSec(now: now))
        XCTAssertEqual(age ?? 0, 300, accuracy: 0.01)
    }

    func testStaleAgeSec_NeverHeardIsNonFiniteNotNil() {
        // Must NOT be nil: a rocket never heard from is the LEAST safe case
        // to let the card assert a verdict on.
        let age = RocketFreshness.lost(lastSeen: nil).staleAgeSec()
        XCTAssertNotNil(age)
        XCTAssertFalse(age!.isFinite)
    }

    // MARK: - The verdict itself

    /// The verdict of a rocket on the pad whose newest frame is that old.
    private func verdict(baro: Int = 1, staleAgeSec: TimeInterval?) -> PadVerdict {
        var t = TelemetryData()
        t.state = "PRELAUNCH"
        // Everything OK, channel 1 enabled and with continuity.
        t.sensor_health = baro | (1 << 2) | (1 << 4) | (1 << 8) | (1 << 10) | (1 << 12) | (1 << 20)
        return PadVerdict.of(t, relayed: true, staleAgeSec: staleAgeSec)
    }

    func testReadyToFly_IsNotRestatedOnStaleData() {
        // THE regression: this is the exact string that was rendering in
        // green, at full brightness, on a rocket nobody had heard from.
        XCTAssertEqual(
            verdict(staleAgeSec: nil).headline,
            "Ready to fly"
        )
        XCTAssertEqual(
            verdict(staleAgeSec: 47).headline,
            "Held — data 47 s old"
        )
    }

    func testDoNotFly_IsAlsoHeld() {
        // Held in BOTH directions.  A stale "Do not fly" is equally
        // unsupported, and leaving red alone while greying green would make
        // the card quietly fail-safe in one direction and not the other —
        // which reads as a live verdict.
        XCTAssertEqual(
            verdict(baro: 3, staleAgeSec: 90).headline,
            "Held — data 1 min old"
        )
    }

    func testNeverHeard_SaysSoRatherThanShowingAnAge() {
        XCTAssertEqual(
            verdict(staleAgeSec: .infinity).headline,
            "Held — no telemetry received"
        )
    }

    // MARK: - The age in the row

    func testTheAgeWordsEachTier() {
        let now = Date()
        func age(_ f: RocketFreshness) -> PinnedRow.Slot { PinnedRow.ageSlot(f, now: now) }
        XCTAssertEqual(age(.live), .init("Live"))
        XCTAssertEqual(age(.stale(age: 47)), .init("47 s Old", .caution))
        XCTAssertEqual(age(.lost(lastSeen: now.addingTimeInterval(-300))), .init("Lost 5 min", .stop))
        XCTAssertEqual(age(.lost(lastSeen: nil)), .init("Not Heard Yet", .stop))
    }
}
