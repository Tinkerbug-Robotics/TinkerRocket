import XCTest
@testable import TinkerRocketApp

/// The stand-back answer after a fire over LoRa. Any open reading used to say
/// "charge fired": also on a channel that had been open all along, and after a
/// re-test lost on the air, when the reading is still the one from before the
/// fire.
///
/// Android twin: PyroTestFireTest, onlyPresentThenOpenOnALiveLinkSaysFired.
@MainActor
final class PyroFireVerdictTests: XCTestCase {

    private let readings: [BLEDevice.PyroContinuity] = [.present, .open, .untested, .noData]

    private func verdict(before: BLEDevice.PyroContinuity, after: BLEDevice.PyroContinuity,
                         live: Bool = true) -> PyroFireVerdict {
        PyroFireVerdict.of(liveAndSameRocket: live, before: before, after: after)
    }

    func testOnlyPresentThenOpenSaysFired() {
        for before in readings {
            XCTAssertEqual(verdict(before: before, after: .open),
                           before == .present ? .fired : .maybeOpenBefore, "\(before)")
            XCTAssertEqual(verdict(before: before, after: .present), .stillPresent)
            XCTAssertEqual(verdict(before: before, after: .untested), .noReading)
            XCTAssertEqual(verdict(before: before, after: .noData), .noReading)
            // A stale link or a moved focus says nothing, whatever it reads.
            for after in readings {
                XCTAssertEqual(verdict(before: before, after: after, live: false), .linkLost)
            }
        }
    }

    func testEveryOtherAnswerSaysToTreatTheChargeAsLive() {
        XCTAssertEqual(PyroFireVerdict.fired.text, "Continuity gone — charge fired")
        for other in [PyroFireVerdict.maybeOpenBefore, .stillPresent, .noReading, .linkLost] {
            XCTAssertTrue(other.text.contains("as LIVE"), other.text)
            XCTAssertFalse(other.text.contains("charge fired"), other.text)
        }
    }
}
