import XCTest
@testable import TinkerRocketApp

/// The broadcast ionosphere on its own (command 84): the phone sends its set
/// when a rocket's 0xD0 status shows an older one, once per connection, with
/// no screen and no calibration.
final class IonosphereOfferTests: XCTestCase {

    private let statusFixture = "fileops/padcal_0xD0_40.bin"
    private let commandFixture = "commands/cmd75_padcal_10.bin"

    private let phoneSet = Klobuchar(raw: [21, 0, -2, 0, 60, -1, -4, 3], gpsDay: 17082)!

    // MARK: - The rule

    func testOnlyANewerSetIsSent() {
        XCTAssertEqual(IonosphereOffer.setToSend(phone: phoneSet, rocketDay: 0), phoneSet,
                       "the rocket stores none")
        XCTAssertEqual(IonosphereOffer.setToSend(phone: phoneSet, rocketDay: 17081), phoneSet)
        XCTAssertNil(IonosphereOffer.setToSend(phone: phoneSet, rocketDay: 17082), "the same day")
        XCTAssertNil(IonosphereOffer.setToSend(phone: phoneSet, rocketDay: 17090),
                     "an older phone never replaces a newer set")
        XCTAssertNil(IonosphereOffer.setToSend(phone: nil, rocketDay: 0), "the phone holds none")
    }

    func testASetIsOfferedOncePerConnection() {
        XCTAssertNil(IonosphereOffer.setToSend(phone: phoneSet, rocketDay: 17000, offeredDay: 17082),
                     "a rocket that did not store it is not asked again every second")
        let later = Klobuchar(raw: phoneSet.raw, gpsDay: 17083)!
        XCTAssertEqual(IonosphereOffer.setToSend(phone: later, rocketDay: 17000, offeredDay: 17082),
                       later, "a newer set that lands meanwhile goes out")
    }

    // MARK: - On the rocket link

    /// A store holding `held`, whose network never answers.
    @MainActor
    private func phone(holding held: Klobuchar?) -> IonosphereStore {
        let file = FileManager.default.temporaryDirectory
            .appendingPathComponent("iono-offer-\(UUID().uuidString)")
            .appendingPathComponent("broadcast.json")
        let cache = IonosphereCache(file: file)
        if let held { cache.store(HeldIonosphere(klobuchar: held, fetchedAt: Date())) }
        return IonosphereStore(repository: IonosphereRepository(fetch: { _ in nil }), cache: cache)
    }

    /// The golden 0xD0 frame, reporting a stored set of `day`.
    private func status(rocketDay day: Int) -> Data {
        var frame = [UInt8](WireFixtures.data(statusFixture))
        frame[17] = UInt8(day & 0xFF)          // payload offset 16: iono_gps_day, LE
        frame[18] = UInt8((day >> 8) & 0xFF)
        return Data(frame)
    }

    @MainActor
    private func rocket(_ store: IonosphereStore) -> (BLEDevice, () -> [(UInt8, Data)]) {
        let device = BLEDevice(peripheral: nil, name: "TR-R-Test")
        device.isConnected = true
        device.ionosphere = store
        var sent: [(UInt8, Data)] = []
        device.commandTap = { sent.append(($0, $1)) }
        return (device, { sent })
    }

    @MainActor
    func testARocketShowingAnOlderSetGetsThePhonesOnce() {
        let (device, sent) = rocket(phone(holding: phoneSet))
        device.handleFileOpsFrame(status(rocketDay: 17070))
        XCTAssertEqual(sent().map { $0.0 }, [84])
        XCTAssertEqual(sent().first?.1, phoneSet.payload())
        XCTAssertEqual(device.padCalStatus?.ionoGpsDay, 17070)

        // The next frames, the rocket's stored day unchanged (a refusal, say,
        // or firmware from before command 84): not sent again.
        device.handleFileOpsFrame(status(rocketDay: 17070))
        device.handleFileOpsFrame(status(rocketDay: 17070))
        XCTAssertEqual(sent().count, 1)

        // A new connection asks again.
        device.onDisconnect()
        device.isConnected = true
        device.handleFileOpsFrame(status(rocketDay: 17070))
        XCTAssertEqual(sent().map { $0.0 }, [84, 84])
    }

    @MainActor
    func testARocketWithTheSameOrANewerSetGetsNothing() {
        let (device, sent) = rocket(phone(holding: phoneSet))
        device.handleFileOpsFrame(status(rocketDay: 17082))
        device.handleFileOpsFrame(status(rocketDay: 17090))
        XCTAssertTrue(sent().isEmpty)
    }

    @MainActor
    func testAPhoneWithNoSetSendsNothing() {
        let (device, sent) = rocket(phone(holding: nil))
        device.handleFileOpsFrame(status(rocketDay: 0))
        XCTAssertTrue(sent().isEmpty)
    }

    /// Command 84's payload is command 75's, byte for byte against the golden
    /// the C++ side reads (PadCalConfigData).
    @MainActor
    func testCommand84CarriesCommand75sPayload() throws {
        let side = WireFixtures.sidecar(commandFixture)
        let iono = try XCTUnwrap(Klobuchar(raw: side.ints("iono"),
                                           gpsDay: side.int("iono_gps_day")))
        let device = BLEDevice(peripheral: nil, name: "TR-R-Test")
        var wire = Data()
        device.commandTap = { cmd, payload in
            wire.append(cmd)
            wire.append(payload)
        }
        device.sendIonosphere(iono)
        let golden = WireFixtures.data(commandFixture)
        XCTAssertEqual(wire.first, 84)
        XCTAssertEqual(wire.dropFirst(), golden.dropFirst())
    }
}
