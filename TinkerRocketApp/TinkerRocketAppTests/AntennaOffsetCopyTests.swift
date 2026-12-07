import XCTest
@testable import TinkerRocketApp

/// GNSS Antenna Offset's note on the receiver (AntennaOffsetCopy): the
/// raw-GNSS navigation filter uses the offset on a mosaic-G5, a PX1105R /
/// PX100 and the GNSS board; it said only the mosaic-G5's, and the V10
/// board's out computer now names a PX1105R carrier (#1797). Android twin:
/// AntennaOffsetCaptionTest.
final class AntennaOffsetCopyTests: XCTestCase {
    func testEveryRawNavReceiverUsesIt() {
        for receiver in ["mosaic-G5", "PX1105R", "gnss-sdr-dev"] {
            XCTAssertNil(AntennaOffsetCopy.receiverNote(receiver: receiver), receiver)
        }
    }

    func testAnotherReceiverKeepsItForLater() {
        for receiver in ["u-blox", "LC86G"] {
            XCTAssertEqual(AntennaOffsetCopy.receiverNote(receiver: receiver),
                           " This receiver\u{2019}s navigation filter does not use it; the rocket keeps it for a mosaic-G5, PX100 or GNSS board.",
                           receiver)
        }
    }

    func testAnUnknownReceiverSaysNothing() {
        XCTAssertNil(AntennaOffsetCopy.receiverNote(receiver: nil))
        XCTAssertNil(AntennaOffsetCopy.receiverNote(receiver: ""))
        // a newer out computer may name a receiver this app has never heard
        // of: it may well fly the raw filter, so no note says otherwise
        XCTAssertNil(AntennaOffsetCopy.receiverNote(receiver: "Quectel-LG290P"))
    }
}
