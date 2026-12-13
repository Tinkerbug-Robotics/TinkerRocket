import XCTest
@testable import TinkerRocketApp

/// The words the dashboard shows while the base station scans for noise
/// ("bscn"). Pinned verbatim here and in Android BaseScanCopyTest: change both
/// or neither.
final class BaseScanCopyTests: XCTestCase {

    func testTitle() {
        XCTAssertEqual(BaseScanCopy.title, "Base station scanning")
    }

    func testDetailSaysItCarriesOnAfterTheScan() {
        XCTAssertEqual(BaseScanCopy.detail(secondsLeft: 8),
                       "Checking the band for radio noise. It carries on after the scan, in about 8 s.")
        XCTAssertEqual(BaseScanCopy.detail(secondsLeft: 1),
                       "Checking the band for radio noise. It carries on after the scan, in about 1 s.")
    }

    func testNoScanNoBanner() {
        XCTAssertNil(BaseScanCopy.detail(secondsLeft: nil))
        XCTAssertNil(BaseScanCopy.detail(secondsLeft: 0))
        XCTAssertNil(BaseScanCopy.detail(secondsLeft: -1))
    }
}
