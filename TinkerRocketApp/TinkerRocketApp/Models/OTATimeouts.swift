import Foundation

/// Every wait in the OTA flow, in one table.
///
/// Split out of OTASession so it can be tested without CoreBluetooth: the
/// session itself reaches a live BLEDevice, but the timing contract is pure
/// data and the part most likely to drift from Android.
///
/// The contract these numbers have to satisfy is `crossesRelay`. A stage that
/// waits on the FC answering over the OC relay MUST get a longer window on the
/// FC path; a stage that only waits on the phone's own link to the OC MUST get
/// the same one. Bench 2026-07-28 found `finish` violating that — flat 15 s on
/// both paths, which expired while a 591.7 kB FC flash was still running, so
/// the app reported failure on a transfer that went on to succeed. See #627.
///
/// The same table lives in Kotlin as `OtaTimeouts`, and both suites check
/// themselves against `tests_cpp/fixtures/app_behavior/ota_timeouts.json` —
/// so changing one platform without the other fails that platform's build.
enum OTAStage: String, CaseIterable {
    case begin
    case finish
    case fwPublish
    case disconnect
    case reconnect

    /// Does finishing this stage depend on the FC answering over the relay?
    var crossesRelay: Bool {
        switch self {
        case .begin, .finish, .fwPublish: return true
        case .disconnect, .reconnect:     return false
        }
    }
}

enum OTATimeouts {

    /// Poll interval for every await in the flow.
    static let pollSeconds: TimeInterval = 0.05

    /// Ceiling on the chunk pump for FC-relay OTAs only — a local OC OTA stays
    /// uncapped (straight to flash, no relay).
    ///
    /// #627: on the relay path the OC re-sends every chunk to the FC over I2S.
    /// Outrun that drain and the OC's 16-deep feed queue fills, receive buffers
    /// stop being retired, NimBLE's ACL mbuf pool exhausts and the link wedges —
    /// the OC stops receiving entirely (bench 2026-07-28: `enq` frozen at 3418
    /// for 135 s amid thousands of `ACL buf alloc failed`). The FC then sees a
    /// hole and, being forward-only, discards everything after it.
    ///
    /// Measured on one board, one image: iOS pumps 11.4 kB/s and the relay
    /// works; Android pumps ~68 kB/s and it fails. iOS was never *correct*
    /// here, only slow enough to stay under a limit nobody had written down.
    /// This writes it down — nearly a no-op on iOS, the actual fix on Android.
    /// Bench-measured 2026-09-10 (#811): the cap sets the transfer time, and
    /// the I2S idle-fill is `1 - cap/50KB` falling out of it. 12 KB/s took
    /// 53.0 s, 20 took 31.3 s, 30 took 20.7 s, and 40 took 15.2 s but
    /// saturated the OC's 16-frame feed queue with `ACL buf alloc failed` —
    /// the #627 signature. 20 is chosen over 30 because those are single runs
    /// on one board, one image, Android only. Table in OtaTimeouts.kt.
    static let fcRelayMaxBytesPerSec: Double = 20_000

    /// Seconds to wait before the next chunk to hold the FC-relay pump under
    /// `fcRelayMaxBytesPerSec`.
    ///
    /// Paced against total bytes sent rather than per-chunk, so the time the
    /// write itself took is credited instead of added — a fixed per-chunk sleep
    /// would drift the effective rate well below the cap.
    static func fcRelayPaceDelay(bytesSent: Int, elapsed: TimeInterval) -> TimeInterval {
        let target = Double(bytesSent) / fcRelayMaxBytesPerSec
        return target > elapsed ? target - elapsed : 0
    }

    /// The FC begin window grows with the image: the FC erases the image's
    /// whole range in 64 KB blocks before it can answer ready, so a 3 MB image
    /// takes over twice as long as the usual 1.3 MB one. `seconds(.begin, …)`
    /// is the floor.
    ///
    /// Bench 2026-12-19, V9, a 3,082,656 B bench image with a built-in replay
    /// flight (47 blocks + 1 sector): the FC's ready reached the out computer
    /// 12.3 s after OTA_BEGIN and the app 14.2 s after it (1.4 s of READY
    /// repeats, 0.5 s of quiet, 0.15 s of warm-up). Two earlier tries of the
    /// same image hit the flat 20 s window. 12.3 s for 47 blocks is under
    /// 0.27 s a block with everything before the erase counted in, so 0.5 s a
    /// block is about 2x. The 8 s base covers the hand-off to the FC, the
    /// READY repeats and the I2S flip.
    ///
    /// The largest FC slot is 3 MB (48 blocks): 32 s. That is about the FC's
    /// own limit. Its begin handler runs inside a 30 s watchdog window
    /// (FcOtaWdtWindow, flight_computer main.cpp), so after that the FC has
    /// restarted and no answer can come.
    ///
    /// Not erase-as-written: the FC's forward-only I2S ingest cannot take
    /// erase stalls mid-image (#1154 item 13). A local OTA erases as written
    /// (TR_OTA_Backend_esp::Erase::SectorAsWritten), so its window stays flat.
    static let fcEraseBlockBytes = 65_536
    static let fcBeginBaseSeconds: TimeInterval = 8.0
    static let fcBeginSecondsPerBlock: TimeInterval = 0.5

    static func beginSeconds(targetIsFC: Bool, imageBytes: Int) -> TimeInterval {
        let floor = seconds(.begin, targetIsFC: targetIsFC)
        guard targetIsFC, imageBytes > 0 else { return floor }
        let blocks = (imageBytes + fcEraseBlockBytes - 1) / fcEraseBlockBytes
        return max(floor, fcBeginBaseSeconds + Double(blocks) * fcBeginSecondsPerBlock)
    }

    static func seconds(_ stage: OTAStage, targetIsFC: Bool) -> TimeInterval {
        switch stage {
        // FC erases its OTA slot before it can answer ready. The FC figure is
        // the floor: beginSeconds(targetIsFC:imageBytes:) grows it with the image.
        case .begin:      return targetIsFC ? 20.0 : 5.0
        // FC drains the I2S ring, writes the tail, SHA-256s the image and
        // sets the boot partition — every status hop crossing the relay.
        // FC drains the I2S ring, writes the tail, SHA-256s the image and sets
        // the boot partition — every status hop crossing the relay.
        //
        // The LOCAL window is NOT device-side verification: the bench measured
        // that at 380 ms. It is the tail of the transfer still draining out of
        // the phone's BLE stack after the pump loop has returned — the app
        // stopped writing ~26 s before the device logged OTA_FINISH on an
        // 815,696 B image (console, 2026-09-10). The device reports `writing`
        // at 2 Hz throughout, so the no-progress budget in
        // OTASession.awaitFinish is what actually carries this, and the number
        // below only has to cover the largest gap between updates.
        //
        // 15 s was not enough: an 815 kB out-computer image and a 770 kB
        // base-station image both outlasted it and the app reported failure on
        // flashes that committed and booted. Same failure #627 fixed on the FC
        // path; the local path kept the old number and the images grew into it.
        case .finish:     return targetIsFC ? 60.0 : 45.0
        // FC reboots, then the OC re-queries its identity before the new
        // version can reach the app.
        case .fwPublish:  return targetIsFC ? 120.0 : 10.0
        // Local link events — the relay plays no part, so no FC stretch.
        case .disconnect: return 5.0
        case .reconnect:  return 60.0
        }
    }
}
