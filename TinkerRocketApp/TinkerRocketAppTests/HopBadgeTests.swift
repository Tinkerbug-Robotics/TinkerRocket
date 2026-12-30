import XCTest
@testable import TinkerRocketApp

/// The hop line under a rocket's state banner. Frames are the relayed
/// per-rocket JSON from the 2026-12-11 two-rocket bench, where the base
/// station followed the V10 (rid 7) and the V9 (rid 1) had no hop line.
final class HopBadgeTests: XCTestCase {

    private func badge(_ json: String, hopModeOn: Bool = true,
                       isBaseStation: Bool = true) throws -> HopBadge? {
        let t = try JSONDecoder().decode(TelemetryData.self, from: Data(json.utf8))
        return hopBadge(isBaseStation: isBaseStation, hopModeOn: hopModeOn,
                        hopChannel: t.hop_channel, state: t.state)
    }

    /// The rocket the base station does not follow still hops: its own
    /// frame says so, and it gets the same line as the followed one.
    func testRelayedRocket_hopping_isActive() throws {
        XCTAssertEqual(try badge(#"{"rid":1,"st":"PRELAUNCH","hch":41}"#), .active)
        XCTAssertEqual(try badge(#"{"rid":7,"st":"PRELAUNCH","hch":67}"#), .active)
    }

    /// "hch" is the base station's own hop state, so a rocket still at READY
    /// carries it while the base station hops for the other rocket. That
    /// rocket is on the session channel, not hopping yet.
    func testRelayedRocket_readyWhileBaseHops_isWaiting() throws {
        XCTAssertEqual(try badge(#"{"rid":1,"st":"READY","hch":30}"#), .waiting)
    }

    func testHopState_withoutChannel_isEngaging() throws {
        XCTAssertEqual(try badge(#"{"rid":1,"st":"PRELAUNCH"}"#), .engaging)
    }

    func testInFlightAndLanded_withChannel_areActive() throws {
        XCTAssertEqual(try badge(#"{"rid":1,"st":"INFLIGHT","hch":12}"#), .active)
        XCTAssertEqual(try badge(#"{"rid":1,"st":"LANDED","hch":12}"#), .active)
    }

    func testReady_withoutChannel_isWaiting() throws {
        XCTAssertEqual(try badge(#"{"rid":1,"st":"READY"}"#), .waiting)
    }

    /// "Armed" is the pyro state's word alone (docs/glossary.md, #2157).
    func testNoLineOfItSaysArmed() {
        XCTAssertEqual(HopBadge.waiting.text, "Hopping not started — starts when the checks finish")
        // The Details page names the channel, while it hops.
        XCTAssertEqual(HopBadge.active.line(channel: 12), "Frequency Hopping · Channel 12")
        XCTAssertEqual(HopBadge.active.line(channel: nil), "Frequency Hopping")
        XCTAssertEqual(HopBadge.waiting.line(channel: 12), HopBadge.waiting.text)
        for badge in [HopBadge.waiting, .engaging, .active] {
            XCTAssertFalse(badge.text.localizedCaseInsensitiveContains("armed"), badge.text)
        }
    }

    func testFixedMode_orDirectLink_showsNothing() throws {
        XCTAssertNil(try badge(#"{"rid":1,"st":"PRELAUNCH","hch":41}"#, hopModeOn: false))
        XCTAssertNil(try badge(#"{"st":"PRELAUNCH"}"#, isBaseStation: false))
    }
}
