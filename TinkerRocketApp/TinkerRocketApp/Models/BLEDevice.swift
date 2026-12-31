//
//  BLEDevice.swift
//  TinkerRocketApp
//
//  Per-peripheral BLE device state — telemetry, config, files, commands.
//  Extracted from BLEManager.swift for multi-device support.
//

import Foundation
// CoreBluetooth predates Swift concurrency: CBPeripheral et al. aren't marked
// Sendable, so capturing them in @Sendable closures (e.g. the OTA backpressure
// continuation below) warns. @preconcurrency suppresses those module-level
// Sendable warnings — the CB objects are only ever touched on the main actor.
@preconcurrency import CoreBluetooth
import Combine
import UIKit

/// Device type derived from BLE name prefix or config_identity readback.
nonisolated enum BLEDeviceType: String {
    case rocket = "R"
    case baseStation = "B"
    case unknown = "?"

    /// Parse from BLE advertised name (e.g. "TR-R-Atlas" → .rocket)
    static func from(name: String) -> BLEDeviceType {
        if name.hasPrefix("TR-R-") { return .rocket }
        if name.hasPrefix("TR-B-") { return .baseStation }
        // Legacy names
        if name.contains("Base") || name.contains("BS") { return .baseStation }
        if name.contains("Tinker") { return .rocket }
        return .unknown
    }
}

/// The part of a CBPeripheral that takes command writes. One can't be built in
/// a test, which has a stand-in of its own.
nonisolated protocol CommandPeripheral: AnyObject {
    func writeValue(_ data: Data, for characteristic: CBCharacteristic, type: CBCharacteristicWriteType)
}

extension CBPeripheral: CommandPeripheral {}

/// What the app asks about a connected board (`BLEDevice.asked`).
enum BoardQuestion {
    /// To set it up: its name, its IDs and its rocket.
    case setUp
}

class BLEDevice: NSObject, ObservableObject, CBPeripheralDelegate {
    // Workaround for swiftlang/swift#87316: with SWIFT_DEFAULT_ACTOR_ISOLATION
    // = MainActor, the implicit isolated deinit routes through the runtime's
    // back-deploy shim (swift_task_deinitOnExecutorMainActorBackDeploy), which
    // aborts with "pointer being freed was not allocated" when the object is
    // deallocated inside a synchronous XCTest. This class has no deinit-time
    // logic, so skipping the executor hop is free — and it un-crashes every
    // test that creates and tears down an instance.
    nonisolated deinit {}

    // MARK: - Published per-device state

    /// `didSet`: the fleet re-routes voice and settings sync on this edge —
    /// voice when a base station drops or comes back, settings sync when a
    /// direct rocket does.  Synchronous on purpose; the fleet's `$devices`
    /// subscription lands a runloop turn later.
    @Published var isConnected = false {
        didSet { if isConnected != oldValue { fleet?.routeDeviceBindings() } }
    }
    @Published var telemetry = TelemetryData()
    // #377: `telemetry` starts as TelemetryData() (all zeros), which reads as
    // pwr_pin_on == false — indistinguishable from a genuinely-off rocket. In
    // the (re)connect→first-frame window the power state is UNKNOWN, and UI
    // must not offer the blind cmd-8 power toggle (one tap would power OFF an
    // already-on rocket). False until the first decoded telemetry frame.
    @Published private(set) var hasReceivedTelemetry = false
    @Published var connectedDeviceName: String = ""
    @Published var files: [FileInfo] = []
    @Published var currentPage: UInt8 = 0
    @Published var hasMoreFiles = false
    @Published var downloadProgress: Double = 0.0
    @Published var isDownloading = false
    /// The board was asked for a file and has not been seen to be done with it.
    /// No command stops it, so it goes on sending one that the app has given up
    /// (`isDownloading` is about the app's side). A rocket's out computer does
    /// nothing else meanwhile, for minutes: it acknowledges commands, keeps 16
    /// and drops any more. Over with the last piece, or when telemetry comes
    /// again: two frames in a row, since one gets out between two files.
    @Published private(set) var sendsFile = false
    /// Telemetry frames since the last piece of a file.
    private var framesSincePiece = 0
    /// A file is on its way: to the app, or one whose download failed.
    var isBusyWithFile: Bool { isDownloading || sendsFile }
    /// Why the servo test's angles wait, for the user; nil: they are sent. A
    /// slider sends them many times a second, and a board that reads nothing
    /// has room for 16 commands: the stop after them would be dropped, or a
    /// setting.
    @Published private(set) var servoTestHold: String? = BLEDevice.silentText
    @Published var downloadingFilename: String?
    @Published var csvGenerationProgress: Double = 0.0
    /// Why the last CSV generation failed, or nil if the last one succeeded.
    ///
    /// The catch below used to swallow the error and hand the caller a bare
    /// nil, so a download whose BYTES arrived fine but whose CSV could not be
    /// produced reported as success and then simply never appeared in Saved
    /// Files (which enumerates the CSV cache). That cost a debugging session
    /// on 2026-08-25, when an app build without base-station log support was
    /// handed a lora_*.bin. Android already reported this; iOS did not.
    @Published var csvGenerationError: String?
    /// A download kept although it came up short of the listed size: the
    /// board ended it itself (EOF, its byte count matching what arrived), so
    /// the missing bytes are ones it did not send, not ones lost on the link.
    /// Out-computer firmware before the byte-exact stream did this whenever a
    /// file held bytes outside a whole log frame. nil when the last download
    /// matched its listing.
    @Published var downloadWarning: String?
    @Published var downloadStates: [String: DownloadState] = [:]
    @Published var simLaunched = false
    @Published var groundTestActive = false
    // #159: drives the Power On button's busy state.  The OC can spend
    // seconds-to-tens-of-seconds flushing the flight log before it acts on
    // cmd 8, during which the press otherwise looks lost.
    @Published var poweringOn = false
    /// Whether the board did what the last Power Off asked (`beginPowerOff`).
    @Published private(set) var powerOff = PowerOffWatch()
    @Published var connectedRSSI: Int?
    /// The board's settings as the screens show them: its readback, and what
    /// the app sent since.
    @Published var rocketConfig: RocketConfig?

    /// What this connection has shown about the board's settings, for
    /// ActiveRocketSyncer: it is dropped with the link, not with the syncer's
    /// attach.
    var settingsLink = SettingsLink()
    /// The board answered a command write, or the write failed.
    let commandWriteAnswers = PassthroughSubject<Void, Never>()
    /// What the boards' last connections left open. The fleet hands over its
    /// own (`BLEFleet.adopt`), which the next device object for this board
    /// gets too.
    var leftOpenSettings = LeftOpenSettings()

    // Frequency scan state (base-station pre-launch collision avoidance)
    @Published var scanSamples: [FrequencyScanSample] = []
    /// The channel on which a rocket of this base station was sending when the
    /// scan started.
    private(set) var scanOwnOnMHz: Float?
    /// The channel on which another network was heard then: one that is quiet
    /// between two packets is still no good one.
    private(set) var scanOthersOnMHz: Float?
    var othersOnChannel = RadioLines.OthersOnChannel()
    @Published var isScanning: Bool = false
    /// Why the last scan brought no result, for the scan page (#2157,
    /// GAP-U18): the base station refused it (`ScanStart.refused`), or nothing
    /// came back (`ScanStart.noResult`). nil once a scan starts or a result
    /// arrives.
    @Published var scanProblem: String?
    // #385: monotonically identifies the latest scan request so the wedge
    // timeout can't clear a newer scan's spinner.
    private var scanGeneration = 0

    // Magnetometer hard-iron calibration status (issue #96).  Latest frame
    // received from the FC over BLE on the file_ops characteristic with a
    // 0xCA discriminator.  nil until the first frame arrives; reset on
    // disconnect so a stale REVIEW state doesn't bleed across sessions.
    @Published var magCalStatus: MagCalStatus?

    /// Latest sensor (gyro + high-g) cal readback from the FC, received on
    /// the file_ops characteristic behind a 0xCB discriminator (#132).
    @Published var sensorCalStatus: SensorCalStatus?

    /// Latest pad-calibration status from the FC (#1600 phase 5): file_ops
    /// behind 0xD0, once a second while the rocket is on the ground and at
    /// each change. nil until the first frame, so non-nil also says this
    /// rocket's firmware knows command 75. Reset on disconnect.
    @Published private(set) var padCalStatus: PadCalStatus?
    /// How GNSS feeds the raw-GNSS filter's state, behind 0xD5 once a second
    /// on the ground (RawNavStatus): the GNSS page's Navigation Filter
    /// section. nil before the first, from firmware that predates 0xD5, or
    /// from a rocket with no raw-GNSS filter. Reset on disconnect.
    @Published private(set) var rawNavStatus: RawNavStatus?

    /// Latest accelerometer-calibration status from the FC (#1629): file_ops
    /// behind 0xD1, in answer to commands 76/77/78 and when a face window
    /// closes. nil until the first frame. Reset on disconnect. The offset is a
    /// board property that only the six-face screen writes: it is in no
    /// rocket's settings and no connect-time sync.
    @Published private(set) var accelCalStatus: AccelCalStatus?

    /// Latest report of the gnss-sdr-dev board's IMU mounting, as the flight
    /// computer relays it: file_ops behind 0xD2, once a second on the ground
    /// with the board on J1 and at each change. nil until the first frame
    /// (none comes from a rocket without the board). Reset on disconnect.
    @Published private(set) var sdrAlignStatus: SdrAlignStatus?

    /// The last minute of the rocket's per-satellite records, for the GNSS
    /// page's bars: file_ops behind 0xD3, about once a second on the ground
    /// (GNSS_SAT_MSG as the out computer forwards it). Empty until the first
    /// (none comes from firmware that predates 0xD3). Reset on disconnect.
    @Published private(set) var gnssSignals = GnssSignalHistory()

    /// A raw receiver's L5 band, behind 0xD4 (GNSS_SAT_L5_MSG), the same
    /// way; with it, `gnssSignals` holds the L1 band's and the page shows the
    /// two apart. Empty from a receiver that tracks one band (a u-blox, the
    /// LC86G) or firmware that predates 0xD4. Reset on disconnect.
    @Published private(set) var gnssSignalsL5 = GnssSignalHistory()

    /// #1629: what THIS board holds for calibration, read from the board on
    /// connect (`requestCalibrationStatus`) and kept current by the status
    /// frames the flight computer republishes after every calibration it
    /// stores. Fields stay nil until the board answers. Folded into the
    /// registry so My Devices and a relayed rocket's section can say it too.
    /// Android twin: DeviceSession.calibration.
    @Published private(set) var calibration = BoardCalibration()
    /// Until when an IDLE mag-cal frame answers OUR read. The calibrator also
    /// sends IDLE when a calibration session ends, which says nothing about
    /// what is stored, so an IDLE counts as "no magnetometer calibration" only
    /// inside this window.
    private var magCalReadUntil: Date?
    private var calibrationRequested = false
    private var lastRailOn = false
    /// How long an IDLE mag-cal frame counts as the answer to a read: the out
    /// computer serves queued commands about once a second, behind whatever
    /// the settings sync queued first.
    static let calReadWindow: TimeInterval = 30

    /// Every 0xD1 frame, in order. The six-face screen sequences them (a
    /// MEASURING frame, then the window's result), which `accelCalStatus`
    /// cannot carry: two equal frames publish no change, and SwiftUI may
    /// coalesce changes that come close together.
    let accelCalFrames = PassthroughSubject<AccelCalStatus, Never>()

    /// Every 0xD2 frame, in order: the six-face screen matches its command's
    /// answer in them (BoardAlignFlow.take).
    let sdrAlignFrames = PassthroughSubject<SdrAlignStatus, Never>()

    /// Latest flash-space stats: rocketStorage on a direct rocket link (0xCC),
    /// bsStorage on a base-station link (0xCD). Each is shown by its own bar.
    @Published var rocketStorage: RocketStorageStats?
    @Published var bsStorage: BaseStationStorageStats?
    /// A base station's own battery, from each of its frames, whichever rocket
    /// the frame is about.
    @Published private(set) var baseBattery = BaseBatteryWatch()

    /// Latest test fire (cmd 36) the board refused (0xCE on file_ops), for
    /// example because the FC power rail is off — a held pyro command would
    /// deliver its fire/ARM pulse at the next power-on. PyroTestView observes
    /// this to abort the fire flow. Reset on disconnect.
    @Published private(set) var pyroTestRefusal: PyroTestRefusal?
    /// The same for a continuity test (cmd 35): no reading is coming. Apart,
    /// since one right behind a fire's would hide that from the screen.
    @Published private(set) var contTestRefusal: PyroTestRefusal?
    /// The simulation, ground test or servo test the rocket did not start (0xD6
    /// on file_ops), for as long as the screens say so: until the user closes
    /// it or asks for another test.
    @Published private(set) var startRefusal: StartRefusal?

    /// Set once per connected-session after the first-time-seen base station
    /// has auto-picked and pushed a quiet channel.  Gates the auto-pick so it
    /// only runs once per session; cleared on disconnect so that a BS reboot
    /// (which bounces BLE) re-triggers the flow.  User-initiated rescans
    /// from FrequencyScanView go through autoApplyFrequency directly and do
    /// not touch this flag.
    @Published private(set) var hasAutoSelectedChannel: Bool = false

    /// When true, the pending scan was kicked off by triggerAutoChannelSelect
    /// and its result should be auto-applied (pick quietest + push to both
    /// sides).  User-initiated scans leave this false so results just sit in
    /// the chart for review.
    private var pendingAutoApply: Bool = false

    /// Once per connection (see `turnTransmitSlotsOnIfOff`).
    private var transmitSlotsTurnedOn = false

    // MARK: - Device identity (populated from config_identity readback)

    /// e.g. "a1b2c3d4" (immutable hardware ID). `didSet`: with it the settings
    /// sync knows what the last connection with this board left open.
    @Published var unitID: String = "" {
        didSet {
            guard !unitID.isEmpty, !settingsLink.isIdentified else { return }
            settingsLink.identify(leftOpenSettings.take(of: unitID))
        }
    }
    @Published var unitName: String = ""    // e.g. "Atlas" (user-settable)
    @Published var networkID: UInt8 = 0
    @Published var rocketID: UInt8 = 0
    /// `didSet`: a device joins the roster as `.unknown` and only resolves its
    /// role when the config_identity readback lands ~1 s later (#375) — long
    /// after the fleet's roster subscription has run.  Without this edge a
    /// renamed base station would never get voice, and a renamed rocket would
    /// never get settings sync.
    @Published var deviceType: BLEDeviceType = .unknown {
        didSet { if deviceType != oldValue { fleet?.routeDeviceBindings() } }
    }

    /// The questions that are not asked again until this board disconnects: a
    /// new connection has a new instance (docs/plans/rockets-and-devices.md,
    /// each is asked once per connection).
    @Published private(set) var asked: Set<BoardQuestion> = []

    /// `question` was asked, and is not to come back on this connection.
    func noteAsked(_ question: BoardQuestion) { asked.insert(question) }

    /// Somebody tapped to say which rocket this board is in, and the sheet for
    /// it is up. It never opens by itself (user, 2026-12-30).
    @Published var isChoosingRocket = false

    /// Firmware version stamp from config_identity "fw" field (#8).
    /// Format: `<git_short_sha>+<build_yyyymmdd-hhmm>`, optionally with
    /// `-dirty` between the sha and `+`. Empty if the device hasn't
    /// pushed its identity yet or is running pre-#8 firmware (no "fw" field).
    @Published var firmwareVersion: String = ""

    /// Flight Computer firmware version, relayed by the OUT computer from the FC
    /// over I2C (config "fc_identity" / "fc_fw"; #8 Phase 4). Same format as
    /// `firmwareVersion`. Empty until the OC has relayed it (or "unknown" if the
    /// OC can't reach the FC). For an *FC*-targeted OTA, rollback detection must
    /// compare THIS — the connected device's `firmwareVersion` is the OC's and
    /// never changes when only the FC is updated.
    @Published var fcFirmwareVersion: String = ""
    /// #773 step 2: the revision each board was PROVISIONED with, nil when it
    /// never was. Distinct from the image's own claim, which a wrong flash
    /// gets wrong forever.
    @Published var fcBoardRev: String?
    @Published var ocBoardRev: String?
    /// The GNSS receiver the flight computer found ("fc_identity" / "fc_gnss"):
    /// "u-blox", "mosaic-G5" or "LC86G". The V9 finds its receiver at boot,
    /// so the pad shows which one it took. nil when the FC found none (it
    /// flies GNSS-absent) or its firmware does not say.
    @Published var fcGnss: String?
    /// Whether each computer's running image has confirmed itself
    /// ("fc_identity" / "oc_ok", "fc_ok"): false while it would still go back
    /// to its previous image at a restart. nil when its firmware does not say.
    /// The out computer sets the flight computer's back to false when it
    /// boots a relayed image. A rocket update waits for these
    /// (docs/plans/rocket-firmware-bundle.md, Phase 3).
    @Published var ocImageConfirmed: Bool?
    @Published var fcImageConfirmed: Bool?

    /// Latest OTA status frame from the device (#8 phase 2). Driven by
    /// ota_status JSON notifications on the file-ops characteristic.
    /// nil between sessions; OTASession observes this to advance its
    /// state machine.
    @Published var otaStatus: OTAStatusUpdate?

    /// FC's active board→rocket mounting orientation ("imu_orient" config
    /// message, relayed by the OC). Display name like "+X" or "-Z r90" plus
    /// how it was determined. Lets the flyer confirm the auto-detected
    /// mounting before arming. Empty until a v3-orientation FC reports it.
    @Published var imuOrientationName: String = ""
    @Published var imuOrientationMode: IMUOrientationMode = .unknown
    /// The mounting code in that "imu_orient" message (0...23; in auto-exact
    /// the nearest code, not the rotation in use). The rocket's own link
    /// leaves "imo" out of telemetry, so the six-face screen's live hint
    /// turns lx/ly/lz back with this. nil until a message carries one; reset
    /// on disconnect, so a hint never runs on an earlier link's mounting.
    @Published var imuOrientationCode: Int?
    /// The rotation in that message ("q": board to rocket, scalar first; an
    /// out computer from 2026-12-18 on), nil when it carried none. On
    /// auto-exact the code is only the nearest axis, and the live hint turns
    /// lx/ly/lz back through this instead. Reset on disconnect, as the code is.
    @Published var imuOrientationQuat: [Double]?

    /// Live flight-stabilization-target echo (#435): FC-authoritative state of the
    /// station-keep aim point ("guid_target" frames relayed by the OC).
    /// nil until the first frame — which also means "pre-#435 firmware,
    /// echo unsupported" (the OC only emits it for format_version >= 5
    /// FCs). The Drift-Cast send button gates success on this; nothing
    /// else should infer target state from a send having "gone through".
    @Published var flightStabilizationTargetEcho: FlightStabilizationTargetEcho?

    /// Display name: unitName if set, otherwise connectedDeviceName
    var displayName: String {
        unitName.isEmpty ? connectedDeviceName : unitName
    }

    var isBaseStation: Bool {
        deviceType == .baseStation
    }

    /// Rockets seen via this device's LoRa relay (base station only)
    @Published var remoteRockets: [RemoteRocket] = []

    /// #390: which relayed rocket this base-station link is pinned to.
    /// `telemetry`, the announcer, and the device-level fix latch follow
    /// ONLY this rocket — a second rocket in range no longer flip-flops
    /// every dashboard card at packet rate. Latches onto the FIRST rocket
    /// heard (sticky); the fleet re-seeds it across reconnects and the user
    /// switches it explicitly. nil = no rocket heard yet this session.
    @Published var focusRocketID: UInt8?

    /// Earliest moment the sticky focus pin may be re-evaluated (#390 follow-up).
    /// Set whenever the pin is applied — on first latch and on every fleet
    /// re-seed — so a rocket that simply has not transmitted yet since reconnect
    /// cannot lose focus to whichever rocket happens to speak first.
    var focusPinGraceUntil: Date?
    /// How long after the pin is applied before staleness is considered at all.
    static let focusPinGraceInterval: TimeInterval = 20
    /// A pinned rocket unheard for longer than this is treated as gone.
    /// Rockets relay at ~2 Hz, so this is ~30 missed frames.
    static let focusPinStaleAfter: TimeInterval = 15

    /// The pin's staleness bound for one relayed rocket: `focusPinStaleAfter`,
    /// or longer while it spaces its frames out on the ground (its next frame
    /// 3 s late), so two paced rockets do not take the focus from each other
    /// with every frame.
    func pinStaleAfter(for remote: RemoteRocket) -> TimeInterval {
        let gap = remote.padGapMs(baseStation: rocketConfig)
        return max(Self.focusPinStaleAfter, Double(LoraPadPacing.staleAfterMs(gapMs: gap)) / 1000)
    }

    /// When the last telemetry frame (any kind) was decoded on this link.
    /// Roster freshness for direct rocket links reads this.
    private(set) var lastTelemetryAt: Date?

    /// #1085: when a frame last arrived with a Tier 1 field trimmed ("tr":1).
    ///
    /// `TR_BLE_To_APP` holds seven bytes back so `"tr"` always fits when it has
    /// to drop fields — "so the partial frame isn't a silent blackout" — and
    /// this app decoded the flag into `fields_trimmed` and never read it.
    /// Without it the dropped keys fall back to their decode defaults and the
    /// dashboard renders a rocket whose sensors stopped.
    ///
    /// A "tr":2 frame (Tier 1 whole, only attitude, IMU detail or diagnostics
    /// dropped) does not stamp it: a base station's relay of a rocket with a
    /// fix trims like that on every frame, which kept the advisory up for good
    /// over blanks that are routine on that link.
    @Published private(set) var lastTier1TrimmedAt: Date?

    /// Whether the trim advisory should render right now.
    ///
    /// Held past the last trimmed frame because the flag toggles with payload
    /// size frame to frame, so a per-frame render would flicker at telemetry
    /// rate. Android twin: `TrimAdvisory.isShowing`.
    static let trimAdvisoryHoldMs: UInt32 = 5000

    /// Android twin: `TrimAdvisory.TEXT`. The useful half is what it says the
    /// blanks are NOT.
    static let trimAdvisoryText =
        "Some values skipped to fit the link. Blanks are not sensor failures."

    var showTrimAdvisory: Bool {
        guard let seen = lastTier1TrimmedAt else { return false }
        return nowProvider().timeIntervalSince(seen) * 1000
            <= Double(Self.trimAdvisoryHoldMs)
    }

    /// #390: with the relay mirror pinned to the focused rocket, the BS's
    /// periodic stale re-push can describe a DIFFERENT rocket (old firmware
    /// re-pushes the last-heard one) and get dropped by the pin — freezing
    /// `telemetry.data_status` at .live while the focused rocket is silent.
    /// This is the app-computed age of the focused rocket's stream,
    /// refreshed on the 2 s RSSI tick; `effectiveDataStatus` overlays it.
    @Published private(set) var focusedRelayAgeMs: UInt32?

    /// Mirrors the BS firmware's BLE_TELEMETRY_STALE_MS.
    static let relayStaleThresholdMs: UInt32 = 3000

    /// #831: how long a connected-but-silent link keeps counting as live for
    /// continuity. Matches the relay threshold and the OC's own
    /// FC_FRAME_STALE_MS so all three age at the same rate.
    static let telemetryStaleThresholdMs: UInt32 = 3000

    /// No telemetry frame has arrived for that long.  Connected is not the same
    /// as talking: a link that has gone quiet still holds its last frame, marked
    /// live.
    var isSilent: Bool {
        guard let lastTelemetryAt else { return true }
        return nowProvider().timeIntervalSince(lastTelemetryAt) * 1000 > Double(Self.telemetryStaleThresholdMs)
    }

    /// Clock seam so the #831 staleness window is testable without waiting on
    /// the wall clock. Production never replaces it.
    var nowProvider: () -> Date = { Date() }

    /// Freshness the dashboard should trust for this link's rocket stream:
    /// the frame-carried status, worsened by the app-computed focused-rocket
    /// age when that is staler (never improved — a BS-reported STALE stays).
    var effectiveDataStatus: TelemetryData.DataStatus {
        if droppedAt != nil, telemetry.data_status != .syncing { return .stale }
        guard isBaseStation, telemetry.data_status != .syncing,
              let age = focusedRelayAgeMs, age > Self.relayStaleThresholdMs
        else { return telemetry.data_status }
        return .stale
    }

    /// The focused relayed rocket between frames it spaces out on the ground
    /// (`LoraPadPacing`): how old its last frame is, the spacing, and the
    /// region whose airtime limit sets it.
    struct PadPacing: Equatable {
        let ageMs: Int
        let gapMs: Int
        let regionName: String?
    }

    /// Non-nil while the focused relayed rocket is paced on the ground and its
    /// next frame is not yet 3 s late.  The dashboard shows it in place of
    /// "Telemetry stale".  Display only: `effectiveDataStatus` and the pyro
    /// gates keep the 3 s rule, so a pyro command still needs a frame heard in
    /// the last 3 s.
    var focusedPadPacing: PadPacing? {
        guard isBaseStation, telemetry.data_status != .syncing,
              let focus = focusRocketID,
              let remote = remoteRockets.first(where: { $0.rocketID == focus }),
              let age = focusedRelayAgeMs
        else { return nil }
        let gap = remote.padGapMs(baseStation: rocketConfig)
        guard LoraPadPacing.isPaced(gapMs: gap),
              Int(age) <= LoraPadPacing.staleAfterMs(gapMs: gap)
        else { return nil }
        let region = LoraPadPacing.relayRegion(rocketReported: remote.telemetry.lora_region,
                                               baseStation: rocketConfig)
        return PadPacing(ageMs: Int(age), gapMs: gap, regionName: region.flatMap(LoraRegion.name))
    }

    /// The spacing the focused relayed rocket keeps between frames on the
    /// ground, ms; 0 = the usual rate, or no relayed rocket.  Unlike
    /// `focusedPadPacing` it does not end when a frame is late: it is what the
    /// map's age colors are read against (`AgeGrade`).
    var focusedPadGapMs: Int {
        guard isBaseStation, let focus = focusRocketID else { return 0 }
        return remoteRockets.first { $0.rocketID == focus }?.padGapMs(baseStation: rocketConfig) ?? 0
    }

    func refreshFocusedRelayFreshness(now: Date = Date()) {
        guard isBaseStation, let focus = focusRocketID,
              let remote = remoteRockets.first(where: { $0.rocketID == focus })
        else {
            if focusedRelayAgeMs != nil { focusedRelayAgeMs = nil }
            return
        }
        let age = UInt32(clamping: Int(now.timeIntervalSince(remote.lastSeen) * 1000))
        if focusedRelayAgeMs != age { focusedRelayAgeMs = age }
    }

    /// Latched copy of the most recent usable rocket GPS fix (#140).
    /// Stays populated when a telemetry packet arrives without fresh
    /// GPS so the map marker doesn't blank — only a newer valid fix
    /// replaces it.  Hydrated from the fleet's cache on the first
    /// telemetry packet after a BLE reconnect so a brief disconnect
    /// doesn't lose the last known position.
    @Published var lastValidRocketFix: LastValidRocketFix?

    /// Back-reference to the fleet so this device can read/write the
    /// cross-session last-valid-fix cache.  Weak: the fleet owns this
    /// device's lifetime via its `devices` array (didDisconnectPeripheral
    /// removes us), and a strong link would form a retain cycle.
    weak var fleet: BLEFleet?

    // MARK: The board's owner (BLEFleetOwner.swift). One instance is one connection.

    /// What the board said of it last; nil with firmware from before owner codes.
    @Published var ownerHello: OwnerHello?
    /// The code this phone proved on this connection, or the board was given.
    var ownerEntry: OwnerEntry?
    /// Sent to the board, which has not answered yet.
    var ownerGiven: OwnerEntry?
    var ownerChangePending = false
    /// What was done or asked on this connection: each once.
    var ownerAsked: [OwnerRules.Step] = []
    var saidDamaged = false
    var wasJustSetUp = false
    /// The connect-time readback was due while the board did not answer yet.
    private var owesReadback = false

    /// The OTA session of a device with no peripheral, made and kept by
    /// `BLEFleet.otaSession(for:)`. A linked device's session lives on the
    /// fleet instead, keyed by peripheral, so it survives the reconnect that
    /// replaces this instance. Not @Published: it is set while a view body is
    /// being built.
    var peripheralLessOTASession: OTASession?
    /// The same for the whole-rocket update driver
    /// (`BLEFleet.rocketUpdateSession(for:)`).
    var peripheralLessRocketUpdateSession: RocketUpdateSession?

    // Flight voice announcer, set by `BLEFleet.routeAnnouncer` on one link
    // only: the foreground base station, or without any the direct rocket, for
    // its simulated flights.  Typed as a protocol so dispatch tests can inject
    // a spy without touching AVAudioSession.
    var flightAnnouncer: (any TelemetryAnnouncer)? {
        didSet {
            // routeAnnouncer re-assigns the same announcer on every routing
            // pass; only a different one starts with no stream.
            if flightAnnouncer !== oldValue { voiceStreamRocketID = nil }
        }
    }

    /// The rocket whose frames the announcer was last handed: a relayed one, or
    /// the board itself in a simulated flight. A change is a hand-over
    /// (`TelemetryAnnouncer.followStream`).
    private(set) var voiceStreamRocketID: UInt8?

    /// The relayed rocket the callouts follow: the computer the dashboard is
    /// showing (`VoiceRocketPolicy`). Usually the focused rocket. nil before
    /// anything is heard or pinned.
    var voiceRocketID: UInt8? {
        let hidden = fleet?.hiddenRocketKeys ?? []
        let now = Date()
        return VoiceRocketPolicy.choose(
            focus: focusRocketID,
            focusHidden: focusRocketID.map {
                hidden.contains(RocketKey(networkID: networkID, rocketID: $0))
            } ?? false,
            focusPinFresh: now < (focusPinGraceUntil ?? .distantPast),
            current: voiceStreamRocketID,
            rockets: remoteRockets.map { r in
                VoiceRocketPolicy.Candidate(
                    rocketID: r.rocketID,
                    hidden: hidden.contains(RocketKey(networkID: networkID, rocketID: r.rocketID)),
                    silentFor: now.timeIntervalSince(r.lastSeen),
                    state: r.telemetry.state,
                    landed: r.telemetry.landed_flag,
                    simulated: r.telemetry.sim_active)
            })
    }

    // MARK: - Internal state

    private let jsonDecoder = JSONDecoder()
    private var simSawNonReady = false

    // Download state
    /// The size the board listed for the file it sends; 0: it gave none.
    private(set) var downloadExpectedSize: Int = 0
    private var downloadedData = Data()
    private var downloadCompletionHandler: ((URL?) -> Void)?
    private var downloadStallTimer: Timer?
    private var rssiTimer: Timer?
    private var poweringOnTimer: Timer?

    // CoreBluetooth objects (peripheral is set by BLEFleet on connect)
    var peripheral: CBPeripheral?
    /// What takes the command writes: the peripheral, or a test's stand-in.
    private var commandPeripheral: (any CommandPeripheral)?
    /// Which link this instance is for. Unlike the instance, it survives
    /// BLEFleet replacing the BLEDevice on every disconnect/reconnect. nil for
    /// the peripheral-less virtual rocket. Declared here rather than in an
    /// extension so tests can override it: a CBPeripheral can't be built in one.
    var peripheralID: UUID? { peripheral?.identifier }
    private var telemetryCharacteristic: CBCharacteristic?
    private var commandCharacteristic: CBCharacteristic?
    private var fileOpsCharacteristic: CBCharacteristic?
    private var fileTransferCharacteristic: CBCharacteristic?

    // UUIDs matching ESP32 (must match TR_BLE_To_APP.h)
    private let serviceUUID = CBUUID(string: "4fafc201-1fb5-459e-8fcc-c5c9c331914b")
    private let telemetryCharUUID = CBUUID(string: "beb5483e-36e1-4688-b7f5-ea07361b26a8")
    private let commandCharUUID = CBUUID(string: "cba1d466-344c-4be3-ab3f-189f80dd7518")
    private let fileOpsCharUUID = CBUUID(string: "8d53dc1d-1db7-4cd3-868b-8a527460aa84")
    private let fileTransferCharUUID = CBUUID(string: "1a2b3c4d-5e6f-7a8b-9c0d-1e2f3a4b5c6d")

    // MARK: - Init

    init(peripheral: CBPeripheral?, name: String) {
        self.connectedDeviceName = name
        self.deviceType = BLEDeviceType.from(name: name)
        super.init()
        self.peripheral = peripheral
        commandPeripheral = peripheral
        peripheral?.delegate = self
    }

    // MARK: - Connection lifecycle (called by BLEFleet)

    func onConnect() {
        isConnected = true
        UIApplication.shared.isIdleTimerDisabled = true
        peripheral?.discoverServices([serviceUUID])
        startRSSITimer()
    }

    /// When this link dropped by itself (`BLEFleet.lostLinks`), nil for any
    /// other. The dashboard goes on showing what it said last.
    private(set) var droppedAt: Date?
    /// The pyro triggers for those cards: the drop clears `rocketConfig`.
    private(set) var configBeforeDrop: RocketConfig?

    /// `onDisconnect`, for a link that dropped by itself. Voice keeps the state
    /// of the flight, which a disconnect of the user's clears: the base station
    /// may be back in seconds, and a launch position taken again in the air
    /// would make every spoken distance wrong. A new flight clears it anyway.
    func onDrop(at now: Date) {
        droppedAt = now
        configBeforeDrop = rocketConfig
        flightAnnouncer = nil
        onDisconnect()
    }

    func onDisconnect() {
        isConnected = false
        stopRSSITimer()
        // #1087: the transport cannot deliver another chunk, so resolve the
        // transfer now. Before this, a download dropped before its first chunk
        // never resolved AT ALL (downloadFile arms no timer; the stall timer
        // is only armed from the non-EOF chunk branch), and one dropped after
        // a chunk fell to the 3 s stall timer, which reports failure only when
        // an expected size is known — otherwise it wrote the truncated bytes
        // and handed the caller a URL: a partial flight cached as a complete
        // one. Android has failed the download from its teardown since #1053.
        if isDownloading { failDownload(.dropped) }
        setSendsFile(false)
        drainOtaReadyContinuation()
        telemetryCharacteristic = nil
        commandCharacteristic = nil
        fileOpsCharacteristic = nil
        fileTransferCharacteristic = nil
        files = []
        currentPage = 0
        hasMoreFiles = false
        largestFileListPage = 0     // the next link may carry another page size
        clearSimBanner()
        clearPoweringOn()
        powerOff = PowerOffWatch()
        rocketConfig = nil
        // A board that never said which one it is leaves nothing: what was
        // open before stays so.
        if settingsLink.isIdentified { leftOpenSettings.keep(settingsLink.leftOpen, of: unitID) }
        settingsLink = SettingsLink()
        // Reset so the next reconnect (including after a BS reboot) triggers
        // another auto-pick.  Any pending scan-and-apply is also dropped —
        // a scan kicked off just before disconnect would not be able to
        // finish anyway.
        hasAutoSelectedChannel = false
        pendingAutoApply = false
        frequencyMove = nil
        transmitSlotsTurnedOn = false
        // Drop any cached mag-cal status so a stale REVIEW from a previous
        // session doesn't show up on reconnect (issue #96).  The FC
        // republishes IDLE on reconnect anyway.
        magCalStatus = nil
        sensorCalStatus = nil
        // #1600 phase 5: "has this rocket sent 0xD0 since it connected" is
        // what the command-21 fallback asks, so the answer is per connection;
        // the generation bump disarms a fallback armed before the drop.
        padCalStatus = nil
        rawNavStatus = nil
        padCalGeneration += 1
        ionoOfferedDay = 0
        accelCalStatus = nil
        sdrAlignStatus = nil
        gnssSignals = GnssSignalHistory()
        gnssSignalsL5 = GnssSignalHistory()
        calibration = BoardCalibration()
        magCalReadUntil = nil
        calibrationRequested = false
        lastRailOn = false
        imuOrientationCode = nil
        imuOrientationQuat = nil
        pyroTestRefusal = nil
        contTestRefusal = nil
        startRefusal = nil
        // A scan's result cannot come over a link that is gone.
        scanGeneration += 1
        isScanning = false
        scanProblem = nil
        // #435: the flight-stabilization-target echo is per-connection live state; the
        // OC re-pushes it in the connect-time config readback, so a stale
        // copy must not bridge sessions (it could "confirm" a send made
        // over a new connection to a rebooted FC).
        flightStabilizationTargetEcho = nil
        // #1271: storage stats are per-connection live state and were never
        // cleared here. That was harmless while every field was a volatile
        // block count, but `blindLaunch` is a latched warning — a stale copy
        // would keep asserting a lost flight against a board that has since
        // been acknowledged, or against a DIFFERENT rocket on the next
        // connect. The OC re-sends within ~3 s of any live link.
        rocketStorage = nil
        bsStorage = nil
        baseBattery = BaseBatteryWatch()
        // Power state is unknown again until the next session's first frame
        // (#377). Reconnects build a new BLEDevice anyway; this covers the
        // state-restoration path that reuses one.
        hasReceivedTelemetry = false
        flightAnnouncer?.reset()
        // #385: only re-arm screen auto-lock when this was the last connected
        // device — with BS + rocket both up, either one dropping used to
        // re-enable sleep while telemetry still streamed on the other.
        // (BLEFleet calls onDisconnect() before removing us from devices,
        // so exclude self and check live connections.)
        let anotherStillConnected =
            fleet?.devices.contains { $0 !== self && $0.isConnected } ?? false
        if !anotherStillConnected {
            UIApplication.shared.isIdleTimerDisabled = false
        }
    }

    // MARK: - BLE RSSI Polling

    private func startRSSITimer() {
        rssiTimer?.invalidate()
        rssiTimer = Timer.scheduledTimer(withTimeInterval: 2.0, repeats: true) { [weak self] _ in
            self?.peripheral?.readRSSI()
            self?.refreshPyroPathBlock()
            // #390: piggyback the focused-rocket staleness overlay on the
            // same tick so it advances even when no frames arrive.
            self?.refreshFocusedRelayFreshness()
            self?.refreshRelayOrders()
            self?.refreshServoTestHold()
        }
    }

    private func stopRSSITimer() {
        rssiTimer?.invalidate()
        rssiTimer = nil
        connectedRSSI = nil
    }

    // MARK: - Sim state

    func markSimLaunched() {
        simLaunched = true
        simSawNonReady = false
        clearStartRefusal()
    }

    func clearSimBanner() {
        simLaunched = false
        simSawNonReady = false
    }

    /// Only a change is published: a servo test slider comes here at every step.
    func clearStartRefusal() {
        if startRefusal != nil { startRefusal = nil }
    }

    /// Drop the SIM MODE banner once a launched sim's flight completes: arm
    /// on the first non-READY state, clear on the return to READY.  Called
    /// for direct-rocket frames AND the focused rocket's relayed frames —
    /// on a base-station link the sim runs relay-wrapped (#390), and the
    /// latch used to only clear on the direct path, leaving the banner
    /// stuck after every relayed sim flight (found via the Virtual Rocket,
    /// which is a BS; Android's latch already watches the focused stream).
    /// Per-rocket latch for #968's `past_apogee` bit.  Keyed by relayed rocket
    /// id (0 = this device's own direct link) because a base station can relay
    /// two flights at once and they must not contaminate each other (#390).
    private var pastApogeeSeen: [UInt8: Bool] = [:]

    /// Synthesize the latched past-apogee bit the wire cannot carry.
    ///
    /// Rises the first time EITHER live vote fires — `vel_apo` typically leads
    /// `alt_apo` by a few hundred ms — and then holds until the next flight
    /// arms.  Clearing on PRELAUNCH/READY/INITIALIZATION matches
    /// `FlightAnnouncer.resetFlightState()`, so a second flight on the same
    /// connection starts clean.
    private func applyPastApogeeLatch(_ t: inout TelemetryData) {
        let key = UInt8(t.source_rocket_id ?? 0)
        if t.state == "PRELAUNCH" || t.state == "READY" || t.state == "INITIALIZATION" {
            pastApogeeSeen[key] = false
        }
        if t.alt_apo || t.vel_apo {
            pastApogeeSeen[key] = true
        }
        if pastApogeeSeen[key] == true {
            t.flight_status_bits |= TelemetryData.pastApogeeBit
        }
    }

    private func updateSimBannerLatch(_ t: TelemetryData) {
        guard simLaunched else { return }
        if t.state != "READY" && t.state != "INITIALIZATION" {
            simSawNonReady = true
        }
        if simSawNonReady && t.state == "READY" {
            simLaunched = false
            simSawNonReady = false
        }
    }

    // MARK: - Orders through a base station

    /// What was asked of a rocket through this base station and is not done yet,
    /// or was not done (RelayOrder.swift, #2157 T11-S5).
    @Published private(set) var relayOrders: [RelayOrder.Kind: RelayOrder.Open] = [:]

    /// From now on the rocket's frames are watched for what was just asked of it.
    func noteRelayOrder(_ kind: RelayOrder.Kind, on: Bool) {
        guard isBaseStation, let focus = focusRocketID else { return }
        relayOrders[kind] = .init(order: RelayOrder(kind: kind, on: on, rocketID: focus, sentAt: nowProvider(),
                                                    gapMs: focusedPadGapMs))
        refreshRelayOrders()
    }

    func forgetRelayOrder(_ kind: RelayOrder.Kind) {
        if relayOrders[kind] != nil { relayOrders[kind] = nil }
    }

    /// With every frame of the followed rocket, and every 2 s so that a rocket
    /// that is not heard runs out of time too.
    func refreshRelayOrders() {
        guard !relayOrders.isEmpty else { return }
        let now = nowProvider()
        var open = relayOrders
        for (kind, one) in relayOrders {
            // Another rocket is on screen: the answer would stand under its buttons.
            guard isBaseStation, one.order.rocketID == focusRocketID,
                  let remote = remoteRockets.first(where: { $0.rocketID == one.order.rocketID })
            else { open[kind] = nil; continue }
            let outcome = one.order.outcome(says: RelayOrder.says(kind, remote.telemetry), heardAt: remote.lastSeen, now: now)
            open[kind] = outcome == .done ? nil : .init(order: one.order, outcome: outcome)
            // No simulation: its banner would stay up for good.
            if simLaunched, kind == .simulation, one.order.on, outcome == .noAnswer || outcome == .notDone {
                clearSimBanner()
            }
        }
        if open != relayOrders { relayOrders = open }
    }

    /// Record on the rocket or stop, on either link. The state asked for and not
    /// a bare toggle: that inverts whenever the app and the board disagree, and
    /// the base station's own goes by its CSV log.
    func setRocketLog(on: Bool) {
        let payload = Data([on ? 1 : 0])
        if isBaseStation {
            guard let rid = focusRocketID else { return }
            sendRelayCommand(targetRocketID: rid, innerCommand: 23, innerPayload: payload)
            noteRelayOrder(.rocketLog, on: on)
        } else {
            sendRawCommand(23, payload: payload)
        }
    }

    /// The same for the camera (cmd 1).
    func setCamera(on: Bool) {
        let payload = Data([on ? 1 : 0])
        if isBaseStation {
            guard let rid = focusRocketID else { return }
            sendRelayCommand(targetRocketID: rid, innerCommand: 1, innerPayload: payload)
            noteRelayOrder(.camera, on: on)
        } else {
            sendRawCommand(1, payload: payload)
        }
    }

    /// Start a simulation: its settings (cmd 5), then the start (cmd 6). Through
    /// a base station both go to the followed rocket by its number (#390): a
    /// second one that is on must not start because its neighbor did.
    func startSimulation(settings payload: Data) {
        sendTimeSync()  // Fresh phone time for unique sim filenames
        let relayTo = isBaseStation ? focusRocketID : nil
        if let relayTo {
            sendRelayCommand(targetRocketID: relayTo, innerCommand: 5, innerPayload: payload)
        } else {
            sendRawCommand(5, payload: payload)
        }
        // The base station sends the settings several times over the radio first.
        DispatchQueue.main.asyncAfter(deadline: .now() + (relayTo == nil ? 0.3 : 1)) { [weak self] in
            guard let self else { return }
            self.markSimLaunched()
            guard let relayTo else { return self.sendCommand(6) }
            self.sendRelayCommand(targetRocketID: relayTo, innerCommand: 6)
            if relayTo == self.focusRocketID { self.noteRelayOrder(.simulation, on: true) }
        }
    }

    func stopSimulation() {
        if isBaseStation, let rid = focusRocketID {
            sendRelayCommand(targetRocketID: rid, innerCommand: 7)
            clearSimBanner()
            noteRelayOrder(.simulation, on: false)
        } else {
            sendCommand(7)
            clearSimBanner()
        }
    }

    // MARK: - Commands

    /// Wire-tap for outgoing commands.  The Virtual Rocket driver is the
    /// consumer: its device has no peripheral, so the tap IS the link (the
    /// same seam FakeFirmware provides on Android).  With a real peripheral
    /// attached the tap observes without swallowing.
    var commandTap: ((UInt8, Data) -> Void)?

    /// Whether a device that has only a tap answers its own writes, at the next
    /// main-queue turn. Tests that play the answers themselves turn it off.
    var tapAnswersWrites = true

    /// Whether the app asks a rocket for its calibration by itself. The replay
    /// of the shared settings cases, which know nothing of it, turns it off:
    /// the reads take the board as long as settings do (SettingsLink).
    var readsCalibration = true

    func sendCommand(_ command: UInt8) { sendRawCommand(command) }

    /// The one write to the command characteristic, counted: the board answers
    /// each in order (`didWriteValueFor`), which is how the app knows how far
    /// its settings have got (SettingsLink). The first byte is the command.
    private func writeCommand(_ data: Data, to characteristic: CBCharacteristic, on peripheral: any CommandPeripheral) {
        if let command = data.first { settingsLink.noteWrite(command) }
        peripheral.writeValue(data, for: characteristic, type: .withResponse)
    }

    /// The board answered its oldest unanswered command write. Its own method
    /// so tests can answer without a CBPeripheral.
    func commandWriteAnswered(failed: Bool = false) {
        let command = settingsLink.noteAnswer(failed: failed, at: nowProvider())
        // The request for a file did not get there: none will come.
        if failed && command == 4 && isDownloading { failDownload(.notConnected) }
        if command == 8 && powerOff.isOpen { powerOff.answered(failed: failed, at: nowProvider()) }
        commandWriteAnswers.send()
    }

    /// A write that went to the tap alone.
    private func noteTapWrite(_ command: UInt8) {
        settingsLink.noteWrite(command)
        guard tapAnswersWrites else { return }
        let connection = settingsLink.id
        DispatchQueue.main.async { [weak self] in
            // Not on a connection made since: that one's writes are others.
            guard let self, self.settingsLink.id == connection else { return }
            self.commandWriteAnswered()
        }
    }

    /// cmd 8 with the desired rail state.  Explicit rather than a blind
    /// toggle: a desync would otherwise cut the FC's rail when the operator
    /// asked to power it up.  The UI gates the button on having received
    /// telemetry (#377), so the state passed here is one we have seen.
    /// Firmware treats a bare cmd 8 as a legacy toggle.
    func sendPowerState(railOn: Bool) {
        sendRawCommand(8, payload: Data([railOn ? 1 : 0]))
    }

    /// Power-on press handler (#159).  Lights the button's busy state and
    /// arms a watchdog before commanding the rail ON.  `poweringOn` clears on
    /// the first `pwr_pin_on` telemetry frame (see telemetry decode) or on
    /// disconnect; the watchdog is a backstop so a silently-dropped command
    /// can't leave the button spinning forever.  The command now carries the
    /// desired state, so a double-press is idempotent rather than powering
    /// the rocket back off; the button still disables while busy.
    func beginPowerOn() {
        poweringOn = true
        poweringOnTimer?.invalidate()
        // 3 min: after cmd 8 the OC blocks its main loop (no telemetry sent)
        // while it flushes and recovers the on-NAND flight log, which can run
        // up to ~90s on a large/unclean log.  The watchdog must outlast that
        // worst case so it only fires on a genuinely-dropped command, not a
        // slow-but-normal recovery.
        poweringOnTimer = Timer.scheduledTimer(withTimeInterval: 180.0, repeats: false) { [weak self] _ in
            DispatchQueue.main.async { self?.clearPoweringOn() }
        }
        sendPowerState(railOn: true)
    }

    /// Power Off from the dashboard, once the user has said yes
    /// (`PowerOffPrompt`). Nothing is sent when the link is gone by then or the
    /// rocket was launched while the question stood. The board says nothing
    /// when it refuses, so `powerOff` watches what its frames say next. Commands
    /// of the app's own, as in a firmware update, go through `sendPowerState`
    /// alone.
    func beginPowerOff() {
        guard isConnected, PowerOffPrompt.greyed(telemetry, staleAgeSec: isSilent ? 0 : nil) == nil else { return }
        comesBackFromPowerOff = false
        powerOff.ask(at: nowProvider())
        sendPowerState(railOn: false)
    }

    private(set) var comesBackFromPowerOff = false

    /// Power Off was confirmed, and what came of it has not been seen.
    var isPoweringOff: Bool {
        powerOff.state(at: nowProvider(), transferring: isBusyWithFile) == .waiting
    }

    /// The board is back after a confirmed Power Off took its link: its frames
    /// say whether it did it. Once: `comesBackFromPowerOff` keeps a second drop
    /// from starting the wait again.
    func awaitPowerOff() {
        comesBackFromPowerOff = true
        powerOff.ask(at: nowProvider())
        powerOff.answered(failed: false, at: nowProvider())
    }

    func clearPoweringOn() {
        poweringOnTimer?.invalidate()
        poweringOnTimer = nil
        poweringOn = false
    }

    func sendRawCommand(_ command: UInt8, payload: Data = Data()) {
        // Before the proof it would acknowledge any other one, and drop it.
        guard isLetIn || command == 89 || command == 90 else { return }
        guard let characteristic = commandCharacteristic,
              let peripheral = commandPeripheral else {
            if let commandTap {
                noteTapWrite(command)
                commandTap(command, payload)
            } else {
                print("Cannot send command: not connected")
            }
            return
        }
        commandTap?(command, payload)
        var data = Data([command])
        data.append(payload)
        writeCommand(data, to: characteristic, on: peripheral)
        print("Sent command \(command) with \(payload.count) bytes payload")
    }

    // MARK: - OTA helpers (#8 phase 2)

    enum OTAError: Error, LocalizedError {
        case notConnected
        case writeInFlight
        case writeFailed(String)

        var errorDescription: String? {
            switch self {
            case .notConnected:        return "Device is not connected"
            case .writeInFlight:       return "A chunk write is already in flight"
            case .writeFailed(let m):  return "Chunk write failed: \(m)"
            }
        }
    }

    /// Send OTA_BEGIN (cmd 70). Payload: [target:1][size:4 LE][sha256:32].
    /// targetIsFC=false → flashes this BS/OC device's own app. targetIsFC=true
    /// is reserved for phase 4 (OC-relayed Flight Computer OTA).
    func sendOtaBegin(targetIsFC: Bool, totalSize: UInt32, sha256: Data) {
        precondition(sha256.count == 32, "SHA-256 must be exactly 32 bytes")
        var payload = Data(capacity: 37)
        payload.append(targetIsFC ? 0x01 : 0x00)
        var sizeLE = totalSize.littleEndian
        withUnsafeBytes(of: &sizeLE) { payload.append(contentsOf: $0) }
        payload.append(sha256)
        sendRawCommand(70, payload: payload)
    }

    /// Send OTA_FINISH (cmd 71). Device verifies SHA, sets boot partition,
    /// then reboots ~500 ms later.
    func sendOtaFinish() { sendRawCommand(71) }

    /// Send OTA_ABORT (cmd 72). Always safe; clears any in-flight session.
    func sendOtaAbort() { sendRawCommand(72) }

    /// Maximum image-payload bytes per file-transfer write. Negotiated MTU
    /// minus 7-byte chunk header. Falls back to 170 (iOS default 185 MTU)
    /// before MTU negotiation completes.
    ///
    /// Uses .withoutResponse limit (which CoreBluetooth advertises separately)
    /// — typically equal to the with-response limit for the same MTU.
    var otaMaxChunkSize: Int {
        guard let peripheral = peripheral else { return 170 }
        let maxWrite = peripheral.maximumWriteValueLength(for: .withoutResponse)
        return max(20, maxWrite - 7)
    }

    /// Signalled by peripheralIsReady(toSendWriteWithoutResponse:) when the
    /// BLE stack's outgoing write buffer drains and we can queue more chunks.
    /// At most one waiter at a time — the OTASession chunk pump is serial.
    private let otaWriteGate = OtaWriteGate()

    /// Send a single OTA image chunk over the file-transfer characteristic.
    /// Frame: [offset:4 LE][length:2 LE][flags:1][data:N].
    ///
    /// Uses writeWithoutResponse for throughput — write-with-response forced
    /// the BLE link into a serial req/resp cycle per chunk, giving ~2.5 KB/s.
    /// writeWithoutResponse + canSendWriteWithoutResponse backpressure
    /// lets iOS batch multiple writes per connection event (~10-20× faster).
    /// No per-chunk ATT ack — relies on link-layer CRC + retransmit for
    /// reliability and on OTA_FINISH's SHA-256 check to catch any drops.
    ///
    /// Throws .writeFailed if canSendWriteWithoutResponse stays false for
    /// 5 s straight — that means the characteristic isn't advertising the
    /// WRITE_NO_RSP property (firmware-side bug) and we'd otherwise hang.
    func sendOtaChunk(offset: UInt32, data: Data, isLast: Bool) async throws {
        guard let characteristic = fileTransferCharacteristic,
              let peripheral = peripheral else {
            throw OTAError.notConnected
        }

        // Backpressure: if iOS's outgoing buffer is full, wait for it to drain
        // before queuing another write. Bound the wait so a missing
        // WRITE_NO_RSP property on the firmware side doesn't hang the pump
        // forever (we hit exactly that on bench 2026-05-28).
        if !peripheral.canSendWriteWithoutResponse {
            // The readiness re-check runs INSIDE the gate, not here: iOS can
            // report the buffer drained between this line and the parking,
            // and that window is a lost wakeup.
            switch await otaWriteGate.wait(seconds: 5.0,
                                           alreadyReady: { peripheral.canSendWriteWithoutResponse }) {
            case .ready:
                break
            case .timedOut:
                throw OTAError.writeFailed("Timed out waiting for canSendWriteWithoutResponse — firmware may not advertise WRITE_NO_RSP on file-transfer characteristic")
            case .disconnected:
                // The old code resumed the waiter on disconnect and let
                // execution fall through, with a comment saying the next
                // peripheral guard would catch it. There is no next guard —
                // `peripheral` is a local bound at function entry, so the
                // chunk was written to a dead peripheral and the session
                // counted it as sent.
                throw OTAError.notConnected
            }
        }

        var frame = Data(capacity: 7 + data.count)
        var offLE = offset.littleEndian
        withUnsafeBytes(of: &offLE) { frame.append(contentsOf: $0) }
        var lenLE = UInt16(data.count).littleEndian
        withUnsafeBytes(of: &lenLE) { frame.append(contentsOf: $0) }
        frame.append(isLast ? 0x01 : 0x00)
        frame.append(data)

        peripheral.writeValue(frame, for: characteristic, type: .withoutResponse)
    }

    /// Wake any pending sendOtaChunk awaiter with an error when the device
    /// drops mid-transfer (called from onDisconnect).
    private func drainOtaReadyContinuation() {
        otaWriteGate.signal(.disconnected)
    }

    /// Kick off a base-station frequency scan.  Clears any previous results
    /// and flips `isScanning` true; the result arrives asynchronously on the
    /// FILE_OPS characteristic and resets `isScanning` when parsed.
    func startFrequencyScan(startMHz: Float, stopMHz: Float, stepKHz: UInt16, dwellMs: UInt16) {
        var payload = Data()
        var start = startMHz
        var stop  = stopMHz
        var step  = stepKHz
        var dwell = dwellMs
        payload.append(Data(bytes: &start, count: 4))
        payload.append(Data(bytes: &stop,  count: 4))
        payload.append(Data(bytes: &step,  count: 2))
        payload.append(Data(bytes: &dwell, count: 2))
        scanSamples = []
        scanProblem = nil
        isScanning = true
        let hearsOwn = remoteRockets.contains { nowProvider().timeIntervalSince($0.lastSeen) <= RadioLines.baseLooksAfterSec }
        scanOwnOnMHz = hearsOwn ? rocketConfig?.loraFreqMHz : nil
        // Without a rocket of its own the others may well be the rocket's own
        // packets, on another network ID (`RadioLines.otherNetwork`).
        scanOthersOnMHz = hearsOwn && hearsOthersOnChannel ? rocketConfig?.loraFreqMHz : nil
        // #385: only a parsed 0xAA result cleared isScanning, so a lost result
        // notification wedged the scan UI until reconnect. The BS runs 5
        // passes; if nothing arrived well past that, declare the result lost.
        // The generation guard keeps a stale timeout from clearing a newer
        // scan.
        scanGeneration += 1
        let gen = scanGeneration
        let range = ScanRange(startMHz: Double(startMHz), stopMHz: Double(stopMHz), stepKHz: Double(stepKHz),
                              dwellMs: Double(dwellMs))
        let wait = ScanStart.resultWait(channels: min(range.channels, ScanRange.mostChannels), dwellMs: range.dwellMs)
        DispatchQueue.main.asyncAfter(deadline: .now() + wait) { [weak self] in
            guard let self, self.isScanning, self.scanGeneration == gen else { return }
            print("[SCAN] result timeout — clearing stuck scan state")
            self.isScanning = false
            self.scanProblem = ScanStart.noResult
        }
        sendRawCommand(60, payload: payload)
    }

    /// Auto-channel-select was disabled in #136 — the BS now stays on the
    /// hardcoded rendezvous (915 MHz SF8 BW250) for the duration of a test
    /// instead of scanning and trying to move both ends.  See #150 for the
    /// follow-up that reintroduces scan-and-move alongside FHSS hopping.
    ///
    /// Function kept (rather than ripped out) so the call sites that ping
    /// it on config-readback and on new-rocket-seen events stay valid; it
    /// just no-ops.
    func triggerAutoChannelSelectIfNeeded() {
        // Intentionally empty — see comment above.
    }

    /// Reasons an auto-apply can be refused, surfaced to the UI so the user
    /// gets a concrete next step instead of a silent no-op.
    enum AutoApplyRefusal: String {
        case notBaseStation       = "Connect to the base station first."
        case notConnected         = "Base station is not connected."
        case configMissing        = "Waiting for the base station's settings."
        case noRocketPresent      = "No rocket heard recently. Power it on and wait for it to appear."
    }

    /// Maximum age of the most-recent rocket beacon for auto-apply to be
    /// allowed.  The whole point of the gating is to prevent the app from
    /// pushing a new frequency to a base station while the rocket is off or
    /// out of range — doing so strands the rocket on the old channel.
    /// 10 s comfortably covers the ~2 Hz beacon cadence.
    static let autoApplyMaxBeaconAgeSeconds: TimeInterval = 10.0

    /// Pure decision logic for whether auto-apply should proceed.  Lives
    /// here as a static so it can be unit-tested without standing up a
    /// CoreBluetooth peripheral, and so the rules stay in one place
    /// rather than getting duplicated between this method and the view.
    static func autoApplyRefusalReason(
        isBaseStation: Bool,
        isConnected: Bool,
        config: RocketConfig?,
        rocketLastSeenTimes: [Date],
        now: Date = Date()
    ) -> AutoApplyRefusal? {
        if !isBaseStation { return .notBaseStation }
        if !isConnected   { return .notConnected }
        guard let cfg = config,
              cfg.loraBwKHz != nil, cfg.loraSF != nil,
              cfg.loraCR != nil, cfg.loraTxPower != nil else {
            return .configMissing
        }
        // At least one tracked rocket beaconed within the freshness window.
        // Beacons fire at ~0.5 Hz in READY/PRELAUNCH/INIT, so "silent > 10 s"
        // is a strong signal the rocket isn't on-air.
        let cutoff = now.addingTimeInterval(-autoApplyMaxBeaconAgeSeconds)
        let haveFreshRocket = rocketLastSeenTimes.contains { $0 >= cutoff }
        if !haveFreshRocket { return .noRocketPresent }
        return nil
    }

    /// Returns `.none` if auto-apply is currently allowed, otherwise the
    /// specific reason it's being refused.  Called by the Frequency Scan
    /// view to decide whether to enable the Apply button and what message
    /// to surface if it's disabled.
    func autoApplyRefusalReason() -> AutoApplyRefusal? {
        return Self.autoApplyRefusalReason(
            isBaseStation: isBaseStation,
            isConnected:   isConnected,
            config:        rocketConfig,
            rocketLastSeenTimes: remoteRockets.map { $0.lastSeen }
        )
    }

    /// Relay a LoRa reconfig to every tracked rocket, then apply the same
    /// config to this base station after the uplink retries have had time
    /// to land.  Keeps SF/BW/CR/power from the current base-station config
    /// — only the frequency changes.
    ///
    /// Refuses unless `autoApplyRefusalReason()` returns nil.  The base
    /// station's transactional Cmd 10 handler (issue #71) will commit the
    /// new frequency only after verifying the rocket joined the new
    /// channel, so a missed relay rolls back instead of stranding.
    ///
    /// Also refuses a channel whose bandwidth would spill outside 902–928 MHz
    /// at the current BW (`ScanChannelPick.fitsBand`).  The Frequency Scan
    /// screen only offers channels that fit, but the base station does not
    /// range-check cmd 10 itself, so a caller that skips the screen must
    /// not be able to push one either.
    @discardableResult
    func autoApplyFrequency(_ freqMHz: Float) -> Bool {
        if let refusal = autoApplyRefusalReason() {
            print("[FREQ] Auto-apply refused: \(refusal.rawValue)")
            return false
        }
        guard let cfg = rocketConfig,
              let bw = cfg.loraBwKHz,
              let sf = cfg.loraSF,
              let cr = cfg.loraCR,
              let pwr = cfg.loraTxPower else { return false }
        // With a region in force, its own bands (lora-region-band); else 902-928 MHz.
        guard ScanChannelPick.fitsBand(freqMHz: freqMHz, bwKHz: bw, region: cfg.loraRegion ?? 0) else {
            print("[FREQ] Auto-apply refused: \(freqMHz) MHz at BW\(bw) is not a channel the region allows")
            return false
        }

        // Send a single Cmd 10 to the base station carrying the new config.
        // The base station (firmware) now owns the relay + verify handshake:
        // it issues Cmd 50 → inner Cmd 10 uplink to every tracked rocket,
        // switches to the new frequency, listens for a beacon on the new
        // channel, and either commits or rolls back atomically.  The app
        // no longer has to coordinate the 2-step dance.
        sendLoRaConfig(freqMHz: freqMHz, bwKHz: bw, sf: sf, cr: cr, txPower: pwr)
        frequencyMove = FrequencyMove(targetMHz: freqMHz)
        frequencyMoveGeneration += 1
        let mine = frequencyMoveGeneration
        DispatchQueue.main.asyncAfter(deadline: .now() + frequencyMoveTimeoutS) { [weak self] in
            guard let self, self.frequencyMoveGeneration == mine, self.frequencyMove != nil else { return }
            self.frequencyMove?.failed = true
        }
        return true
    }

    /// A frequency change that was sent, until the base station reports the new
    /// frequency, or `failed` once the time its transaction takes is over: the
    /// relay (3 s at most), then 5 s to hear every rocket on the new channel.
    /// It reports its channel after either end, but also at other times, so an
    /// old frequency in a report is no answer yet. Android twin:
    /// `DeviceSession.frequencyMove`.
    struct FrequencyMove: Equatable {
        let targetMHz: Float
        var failed = false

        /// `currentMHz`: the frequency that the base station reports.
        func text(currentMHz: Float?) -> String {
            failed ? ScanChannelPick.notSwitched(currentMHz: currentMHz) : ScanChannelPick.applyingText(targetMHz)
        }
    }
    @Published private(set) var frequencyMove: FrequencyMove?
    private var frequencyMoveGeneration = 0
    var frequencyMoveTimeoutS: TimeInterval = 10

    /// Relay a new LoRa TX-power value to every tracked rocket and apply
    /// the same power to this base station.  Keeps freq/SF/BW/CR from the
    /// current base-station config — only TX power changes.  Reuses the
    /// transactional Cmd 10 path: the BS relays on OLD, switches to NEW
    /// power, and rolls back if no rocket beacon is heard within the verify
    /// window.  Refuses unless `autoApplyRefusalReason()` returns nil.
    @discardableResult
    func autoApplyTxPower(_ txPower: Int8) -> Bool {
        if let refusal = autoApplyRefusalReason() {
            print("[TXPWR] Auto-apply refused: \(refusal.rawValue)")
            return false
        }
        guard let cfg = rocketConfig,
              let freq = cfg.loraFreqMHz,
              let bw = cfg.loraBwKHz,
              let sf = cfg.loraSF,
              let cr = cfg.loraCR else { return false }
        sendLoRaConfig(freqMHz: freq, bwKHz: bw, sf: sf, cr: cr, txPower: txPower)
        return true
    }

    /// The hopping power (cmd 18, decided 2026-12-11), to a base station only:
    /// it takes the pick and relays it to every rocket it hears. No
    /// transaction (power does not move the channel), so it works while
    /// hopping, unlike cmd 10. Both ends keep it in RAM: the next power-on is
    /// back at the region's maximum. Refused like `autoApplyTxPower`, and when
    /// the base station reports no "lhp" (firmware from before the command).
    /// The firmware also refuses it while a rocket flies; its readback then
    /// puts the old value back.
    @discardableResult
    func autoApplyHopTxPower(_ txPower: Int8) -> Bool {
        if let refusal = autoApplyRefusalReason() {
            print("[TXPWR] Hopping power refused: \(refusal.rawValue)")
            return false
        }
        guard rocketConfig?.loraHopTxPower != nil else {
            print("[TXPWR] Hopping power refused: base station firmware has no hopping power")
            return false
        }
        sendRawCommand(18, payload: Data([UInt8(bitPattern: txPower)]))
        if var cfg = rocketConfig {
            cfg.loraHopTxPower = Int(txPower)
            cfg.loraHopTxAuto = false
            cfg.loraPowerAboveLimit = nil   // about the old power; the readback says
            rocketConfig = cfg
        }
        return true
    }

    func sendLoRaConfig(freqMHz: Float, bwKHz: Float, sf: UInt8, cr: UInt8, txPower: Int8) {
        var payload = Data()
        var freq = freqMHz
        var bw = bwKHz
        payload.append(Data(bytes: &freq, count: 4))
        payload.append(Data(bytes: &bw, count: 4))
        payload.append(sf)
        payload.append(cr)
        payload.append(UInt8(bitPattern: txPower))
        sendRawCommand(10, payload: payload)
        // Not the frequency: the base station may go back to the old one, and
        // until it has said which, the app would name a channel nobody is on.
        if var cfg = rocketConfig {
            cfg.loraSF = sf
            cfg.loraBwKHz = bwKHz
            cfg.loraCR = cr
            cfg.loraTxPower = txPower
            rocketConfig = cfg
        }
    }

    /// Disable / re-enable LoRa frequency hopping (#106).  Only meaningful
    /// when sent to the base station — the BS persists the new value, hands
    /// off to the rocket via the corresponding uplink cmd, and restores
    /// fixed-frequency operation on lora_freq_mhz.  Sending this directly
    /// to a rocket is rejected by the rocket-side firmware.
    func sendLoRaHopDisabled(_ disabled: Bool) {
        sendRawCommand(17, payload: Data([disabled ? 0x01 : 0x00]))
        if var cfg = rocketConfig {
            cfg.loraHopDisabled = disabled
            rocketConfig = cfg
        }
    }

    /// "LoRa off" — mute (or un-mute) every LoRa transmit the rocket makes.
    /// The rocket keeps listening while muted, so this works in both
    /// directions whether it reaches the rocket directly or relayed by the
    /// base station.  Desired-state, never a toggle: a lost retry on a toggle
    /// would invert the one setting that decides whether the rocket is
    /// trackable.  Firmware refuses a MUTE while INFLIGHT; the local echo
    /// below is corrected by the next config readback if that happens.
    func sendLoRaTxDisabled(_ disabled: Bool) {
        sendRawCommand(68, payload: Data([disabled ? 0x01 : 0x00]))
        if var cfg = rocketConfig {
            cfg.loraTxDisabled = disabled
            rocketConfig = cfg
        }
    }

    /// Transmit slots (up to three rockets on one base station), BS BLE cmd 82
    /// (BLE_BS_CMD_SET_TX_SLOTS). The BASE STATION runs them: it times each
    /// rocket's frames and tells each one where to put its transmit grid
    /// (uplink 82), slot (rid - 1) % 3 unless that slot is taken, on a fixed
    /// channel and while hopping. 1 = run slots (the default); 0 = stop, and
    /// release every rocket to free-running. Not 70: that is OTA_BEGIN on BLE.
    ///
    /// The app only turns them on (user 2026-12-28: no switch, always on): a
    /// base station that reports them off, from a switch the app once had, is
    /// told once per connection. The command stays for the bench. Firmware that
    /// reports no "lts" predates them and is never sent it.
    private func turnTransmitSlotsOnIfOff() {
        guard isBaseStation, rocketConfig?.loraTxSlots == false, !transmitSlotsTurnedOn else { return }
        transmitSlotsTurnedOn = true
        sendRawCommand(82, payload: Data([0x01]))
    }

    static let loraRegionKeys = ["lrg", "lrs", "lro", "lrf", "lrl", "lra", "lrd", "lru", "lrr", "lrp",
                                 "lhp", "lhpa", "lrh", "lrk"]

    /// Whether a readback carries any LoRa region key at all.
    static func carriesLoraRegion(_ dict: [String: Any]) -> Bool {
        loraRegionKeys.contains { dict[$0] != nil }
    }

    /// `cfg` with `existing`'s region fields: a "config" frame from a rocket
    /// carries none, and must not wipe what its "config_region" said.
    static func copyLoraRegion(from existing: RocketConfig, into cfg: inout RocketConfig) {
        cfg.loraRegion = existing.loraRegion
        cfg.loraRegionSource = existing.loraRegionSource
        cfg.loraRegionOverride = existing.loraRegionOverride
        cfg.loraRegionFix = existing.loraRegionFix
        cfg.loraPowerLimitDbm = existing.loraPowerLimitDbm
        cfg.loraPowerAboveLimit = existing.loraPowerAboveLimit
        cfg.loraHopTxPower = existing.loraHopTxPower
        cfg.loraHopTxAuto = existing.loraHopTxAuto
        cfg.loraDutyPermille = existing.loraDutyPermille
        cfg.loraAirtimeUsedMs = existing.loraAirtimeUsedMs
        cfg.loraRocketRegion = existing.loraRocketRegion
        cfg.loraPadFullRate = existing.loraPadFullRate
        cfg.loraRegionHeld = existing.loraRegionHeld
        cfg.loraKeptMHz = existing.loraKeptMHz
    }

    /// The LoRa region keys of a readback (lora-region-ble-protocol.md): a
    /// rocket's "config_region" frame, or a base station's "config". Replaces
    /// every region field with what the frame says; an absent key reads as
    /// not reported ("lrf" is absent until a good fix, "lrl" with no region).
    /// A value out of range reads as not reported rather than as some region.
    static func decodeLoraRegion(_ dict: [String: Any], into cfg: inout RocketConfig) {
        func code(_ k: String) -> UInt8? { (dict[k] as? Int).flatMap { UInt8(exactly: $0) } }
        cfg.loraRegion = code("lrg")
        cfg.loraRegionSource = (dict["lrs"] as? Int).flatMap(LoraRegion.Source.init(rawValue:))
        cfg.loraRegionOverride = code("lro")
        cfg.loraRegionFix = code("lrf")
        cfg.loraPowerLimitDbm = dict["lrl"] as? Int
        cfg.loraPowerAboveLimit = dict["lra"] as? Bool
        // The hopping power rides with the region keys: in a base station's
        // "config", and in a rocket's "config_region" (its "config" frame is
        // near the notify limit). Outside the int8 range reads as not reported.
        cfg.loraHopTxPower = (dict["lhp"] as? Int).flatMap { Int8(exactly: $0) }.map(Int.init)
        cfg.loraHopTxAuto = dict["lhpa"] as? Bool
        cfg.loraDutyPermille = (dict["lrd"] as? Int).flatMap { $0 >= 0 ? $0 : nil }
        cfg.loraAirtimeUsedMs = (dict["lru"] as? Int).flatMap { $0 >= 0 ? $0 : nil }
        cfg.loraRocketRegion = code("lrr")
        cfg.loraPadFullRate = dict["lrp"] as? Bool
        cfg.loraRegionHeld = (dict["lrh"] as? Int).flatMap { $0 > 0 ? $0 : nil }
        cfg.loraKeptMHz = (dict["lrk"] as? Double).flatMap { $0 > 0 ? $0 : nil }
    }

    /// An override picked on `first`'s settings, sent to `first` and then to
    /// every other connected board in `others` (lora-region-ble-protocol.md,
    /// "Order and reach"). The relay a base station makes cannot reach a
    /// rocket when neither end had a region (the rocket listens on 915.0 MHz,
    /// the base station moves to the new region's rendezvous), so a rocket on
    /// its own BLE link always gets its 85 over that link too.
    static func sendLoRaRegionOverride(_ code: UInt8, first: BLEDevice, others: [BLEDevice]) {
        first.sendLoRaRegionOverride(code)
        for d in others where d !== first && d.isConnected {
            d.sendLoRaRegionOverride(code)
        }
    }

    /// The user's LoRa region override (0 = Automatic), cmd 85, one byte.
    /// To a base station it goes to the base station itself FIRST and then,
    /// relayed with cmd 50, to every rocket on its network (rid 0xFF): a base
    /// station with no region transmits nothing, so it would drop a relay that
    /// came first. The region is a property of the site, so every rocket the
    /// base station hears shares it. To a rocket it goes straight. Refused by
    /// the firmware in flight; the next readback corrects the local echo then.
    func sendLoRaRegionOverride(_ code: UInt8) {
        let payload = LoraRegion.commandPayload(code)
        sendRawCommand(85, payload: payload)
        if isBaseStation {
            sendRelayCommand(targetRocketID: 0xFF, innerCommand: 85, innerPayload: payload)
        }
        if var cfg = rocketConfig {
            cfg.loraRegionOverride = payload[0]
            rocketConfig = cfg
        }
    }

    /// The rocket's pad telemetry rate, cmd 87, one byte: 1 = Full rate (every
    /// frame on the pad, the hourly airtime limit not applied there; Settings
    /// warns), 0 = Automatic. Desired state, never a toggle. Refused by the
    /// firmware in flight; the next readback ("lrp") corrects the local echo.
    /// In flight the rocket sends every frame either way.
    func sendLoRaPadFullRate(_ full: Bool) {
        sendRawCommand(87, payload: Data([full ? 1 : 0]))
        if var cfg = rocketConfig {
            cfg.loraPadFullRate = full
            rocketConfig = cfg
        }
    }

    /// The one `LocationManager` sent last: a location update in the same
    /// region sends nothing.
    var phoneRegionSent: UInt8?

    /// The region the phone's own location looks up to, cmd 86, one byte
    /// (0 = unknown; a border cell is sent as 0). Only the code leaves the
    /// phone. Firmware from before regions ignores the unknown command.
    func sendPhoneRegion(_ code: UInt8) {
        sendRawCommand(86, payload: LoraRegion.commandPayload(code))
    }


    /// #1176 step 6 — end a flight the rocket RESTORED after an in-flight
    /// reboot, without waiting for it to time itself out.
    ///
    /// The firmware decides, not the app: the flight computer refuses unless
    /// the vehicle is demonstrably still, so this is a request rather than a
    /// command. The outcome arrives as a 0xCF file-ops notification, because
    /// "sent" and "done" are genuinely different claims on a link with no
    /// acknowledgement.
    func endRestoredFlight() {
        sendRawCommand(69, payload: Data())   // RestoredFlight.command
        restoredFlightAnswer = .asked
        restoredFlightAsks += 1
        let ask = restoredFlightAsks
        DispatchQueue.main.asyncAfter(deadline: .now() + RestoredFlight.waitSec) { [weak self] in
            self?.restoredFlightWaitIsOver(ask: ask)
        }
    }

    func restoredFlightWaitIsOver(ask: Int) {
        if ask == restoredFlightAsks, restoredFlightAnswer?.isOpen == true { restoredFlightAnswer = .silent }
    }

    /// What came of `endRestoredFlight`; nil when it was not asked, or once the
    /// flight has ended.
    @Published private(set) var restoredFlightAnswer: RestoredFlight.Answer?
    private(set) var restoredFlightAsks = 0

    /// 0xCF: `[marker][69][result]`.
    private func parseRestoredFlightAnswer(_ data: Data) {
        let bytes = [UInt8](data)
        guard bytes.count >= 3, bytes[1] == RestoredFlight.command else {
            print("[RECOVERY] unknown answer (\(bytes.count) bytes)")
            return
        }
        print("[RECOVERY] end of the restored flight: answer \(bytes[2])")
        restoredFlightAnswer = bytes[2] == 3 ? nil : .board(bytes[2])
    }

    func sendServoConfig(biases: [Int16], hz: Int16, minUs: Int16, maxUs: Int16,
                         finMinDeg: Float, finMaxDeg: Float) {
        var payload = Data()
        for i in 0..<4 {
            var b: Int16 = i < biases.count ? biases[i] : 0
            payload.append(Data(bytes: &b, count: 2))
        }
        var h = hz;  payload.append(Data(bytes: &h, count: 2))
        var mn = minUs; payload.append(Data(bytes: &mn, count: 2))
        var mx = maxUs; payload.append(Data(bytes: &mx, count: 2))
        // #267: fin-angle calibration (physical deg at min/max pulse) — 14 -> 22 bytes
        var fmn = finMinDeg; payload.append(Data(bytes: &fmn, count: 4))
        var fmx = finMaxDeg; payload.append(Data(bytes: &fmx, count: 4))
        sendRawCommand(12, payload: payload)
        if var cfg = rocketConfig {
            cfg.servoBias1 = biases.count > 0 ? biases[0] : 0
            cfg.servoHz = hz
            cfg.servoMinUs = minUs
            cfg.servoMaxUs = maxUs
            rocketConfig = cfg
        }
    }

    func sendPIDConfig(kp: Float, ki: Float, kd: Float, minCmd: Float, maxCmd: Float) {
        var payload = Data()
        var _kp = kp, _ki = ki, _kd = kd, _min = minCmd, _max = maxCmd
        payload.append(Data(bytes: &_kp, count: 4))
        payload.append(Data(bytes: &_ki, count: 4))
        payload.append(Data(bytes: &_kd, count: 4))
        payload.append(Data(bytes: &_min, count: 4))
        payload.append(Data(bytes: &_max, count: 4))
        sendRawCommand(13, payload: payload)
        if var cfg = rocketConfig {
            cfg.pidKp = kp
            cfg.pidKi = ki
            cfg.pidKd = kd
            cfg.pidMinCmd = minCmd
            cfg.pidMaxCmd = maxCmd
            rocketConfig = cfg
        }
    }

    func sendServoControlConfig(enabled: Bool) {
        sendRawCommand(14, payload: Data([enabled ? 0x01 : 0x00]))
        if var cfg = rocketConfig {
            cfg.servoEnabled = enabled
            cfg.servoEnabledFromFlightComputer = false   // #1708: what was sent, not yet the FC's
            rocketConfig = cfg
        }
    }

    func sendGainScheduleConfig(enabled: Bool) {
        sendRawCommand(22, payload: Data([enabled ? 0x01 : 0x00]))
        if var cfg = rocketConfig {
            cfg.gainScheduleEnabled = enabled
            cfg.gainScheduleFromFlightComputer = false   // #1708: what was sent, not yet the FC's
            rocketConfig = cfg
        }
    }

    func sendRollControlConfig(useAngleControl: Bool, rollDelayMs: UInt16, rateCapDps: Float,
                               kpAngle: Float, integralSepThreshold: Float,
                               rollMinSpeedMps: Float) {
        var payload = Data()
        payload.append(useAngleControl ? 0x01 : 0x00)
        payload.append(0x00)
        var delay = rollDelayMs
        payload.append(Data(bytes: &delay, count: 2))
        var cap = rateCapDps                      // outer-loop angle→rate cap (deg/s), LE float
        payload.append(Data(bytes: &cap, count: 4))
        var kpa = kpAngle                         // outer angle-loop P-gain, LE float
        payload.append(Data(bytes: &kpa, count: 4))
        var iwind = integralSepThreshold          // PID integral-separation anti-windup threshold (deg/s), LE float
        payload.append(Data(bytes: &iwind, count: 4))
        var minSpd = rollMinSpeedMps              // control-authority speed gate (m/s), LE float; 0 = off
        payload.append(Data(bytes: &minSpd, count: 4))
        sendRawCommand(31, payload: payload)      // RollControlConfigData = 20 bytes
        if var cfg = rocketConfig {
            cfg.useAngleControl = useAngleControl
            cfg.rollDelayMs = rollDelayMs
            cfg.rateCapDps = rateCapDps
            cfg.kpAngle = kpAngle
            cfg.integralSepThreshold = integralSepThreshold
            cfg.rollMinSpeedMps = rollMinSpeedMps
            rocketConfig = cfg
        }
    }

    /// What waits for the end of a file (`sendsFile`) says so. The same on Android.
    static let sendsFileText = "The board is still sending a file. Wait until it is done."
    /// The servo test on a link that is up, but silent.
    static let silentText = "Waiting for telemetry from the board..."

    private func refreshServoTestHold() {
        let hold = sendsFile ? Self.sendsFileText : isSilent ? Self.silentText : nil
        if servoTestHold != hold { servoTestHold = hold }
    }

    /// The servo test's angles (cmd 24), if they need not wait (`servoTestHold`).
    func sendServoTestAngles(_ angles: [Double]) {
        refreshServoTestHold()
        guard servoTestHold == nil else { return }
        var payload = Data()
        for i in 0..<4 {
            let angle = i < angles.count ? angles[i] : 0.0
            let cdeg = Int16(clamping: Int(angle * 100.0))
            payload.append(UInt8(truncatingIfNeeded: cdeg))
            payload.append(UInt8(truncatingIfNeeded: cdeg >> 8))
        }
        sendRawCommand(24, payload: payload)
        clearStartRefusal()
    }

    func sendServoTestStop() {
        sendCommand(25)
        if startRefusal?.test == .servoTest { clearStartRefusal() }
    }

    // Wire format matches firmware RollProfileData (packed): 1-byte
    // num_waypoints + 3 pad bytes, then 8 entries of RollWaypoint where
    // each entry is float time_s (4) + float angle_deg (4) + uint8_t mode (1)
    // = 9 bytes per waypoint. Total payload = 1 + 3 + 8*9 = 76 bytes.
    // mode: 0 = ROLL_SEG_ANGLE, 1 = ROLL_SEG_NULL_RATE.
    func sendRollProfile(waypoints: [(time: Float, angle: Float, mode: UInt8)]) {
        var payload = Data()
        let n = UInt8(min(waypoints.count, 8))
        payload.append(n)
        payload.append(contentsOf: [0, 0, 0])
        for i in 0..<8 {
            var t: Float = i < waypoints.count ? waypoints[i].time  : 0.0
            var a: Float = i < waypoints.count ? waypoints[i].angle : 0.0
            let  m: UInt8 = i < waypoints.count ? waypoints[i].mode : 0
            payload.append(Data(bytes: &t, count: 4))
            payload.append(Data(bytes: &a, count: 4))
            payload.append(m)
        }
        sendRawCommand(26, payload: payload)
    }

    /// Full flight stabilization config (FlightStabilizationConfigFrame = 70 bytes, cmd 65).  v1 floats LE
    /// in struct order, then coast_delay(u16), enable(u8), target_mode(u8); #534
    /// appended kp_pos(f32), kd_vel(f32), flight_stabilization_law(u8) — the 45-byte
    /// FlightStabilizationConfigData; then the tilt limits tilt_limit_boost_deg(f32) and
    /// tilt_limit_coast_deg(f32) at offsets 45/49; then the rate and tilt terms
    /// gain_fall_speed_mps, rate_damp_deg_per_rps, boost_tilt_deg_per_rad,
    /// fin_pulse_deg (f32 at 53/57/61/65) and present(u8 = 1) at 69: 0 there is
    /// an app that does not know them.  THE FIRST 36 BYTES ARE
    /// FROZEN — the FC parses by offset, so append only, never insert.
    ///
    /// Both laws' parameters are sent unconditionally, every time, regardless of
    /// which law is selected or which fields the UI is showing: the FC keeps the
    /// unused law fully configured so switching laws never flies an untuned one.
    /// The FC takes each tilt limit in (0, 60] deg and keeps its previous value
    /// for anything else.
    ///
    /// Firmware that predates the tilt limits flies the first 45 bytes and its
    /// compiled limits (its OC relays only those), and firmware that predates
    /// the rate and tilt terms the first 53, without them; a newer OC in front
    /// of an older FC gets the frame refused and logged, so update both boards.
    func sendFlightStabilizationConfig(enabled: Bool, navGain: Float, maxAccel: Float, accelToFin: Float,
                            maxFinDeg: Float, minSpeed: Float, coastDelayMs: UInt16,
                            targetMode: UInt8, targetE: Float, targetN: Float, targetAlt: Float,
                            kpPos: Float, kdVel: Float, flightStabilizationLaw: UInt8,
                            tiltLimitBoostDeg: Float, tiltLimitCoastDeg: Float,
                            gainFallSpeed: Float, rateDamp: Float, boostTilt: Float, finPulseDeg: Float) {
        var payload = Data()
        var ng = navGain, ma = maxAccel, a2f = accelToFin, mf = maxFinDeg, ms = minSpeed
        var te = targetE, tn = targetN, ta = targetAlt
        payload.append(Data(bytes: &ng,  count: 4))
        payload.append(Data(bytes: &ma,  count: 4))
        payload.append(Data(bytes: &a2f, count: 4))
        payload.append(Data(bytes: &mf,  count: 4))
        payload.append(Data(bytes: &ms,  count: 4))
        payload.append(Data(bytes: &te,  count: 4))
        payload.append(Data(bytes: &tn,  count: 4))
        payload.append(Data(bytes: &ta,  count: 4))
        var cd = coastDelayMs; payload.append(Data(bytes: &cd, count: 2))
        payload.append(enabled ? 0x01 : 0x00)
        payload.append(targetMode)
        // --- appended #534 (offsets 36/40/44) ---
        var kp = kpPos, kd = kdVel
        payload.append(Data(bytes: &kp, count: 4))
        payload.append(Data(bytes: &kd, count: 4))
        payload.append(flightStabilizationLaw)
        // --- appended tilt limits (offsets 45/49) ---
        var tlb = tiltLimitBoostDeg, tlc = tiltLimitCoastDeg
        payload.append(Data(bytes: &tlb, count: 4))
        payload.append(Data(bytes: &tlc, count: 4))
        // --- appended rate and tilt terms (offsets 53/57/61/65, present 69) ---
        for var value in [gainFallSpeed, rateDamp, boostTilt, finPulseDeg] {
            payload.append(Data(bytes: &value, count: 4))
        }
        payload.append(0x01)
        #if DEBUG
        assert(payload.count == 70, "FlightStabilizationConfigFrame must be 70 bytes, built \(payload.count)")
        #endif
        sendRawCommand(65, payload: payload)   // FlightStabilizationConfigFrame = 70 bytes
        // Nothing is written into rocketConfig here: the flight computer's
        // report says what it applied ("gen" in config_guid), and a send that
        // never arrived must not read as applied.  An optimistic write here
        // hid exactly that.
    }

    /// Fin layout (FinConfigData = 18 bytes, cmd 66). Derives each servo's fin
    /// RING-POSITION azimuth from the ring slot it occupies (slot azimuths
    /// {0,90,180,270} for "+" or {45,135,225,315} for "×" — positions, not force
    /// directions; the FC maps position→tangential force in
    /// TR_ControlMixer::setFinLayout), then sends 4 LE floats + a per-servo
    /// tilt-reverse bitmask + an independent per-servo roll-reverse bitmask. The ring
    /// GUI's nose-down view is a rendering choice and does not change these azimuths.
    func sendFinConfig(ringMode: UInt8, servoAtSlot: [Int], reverse: [Bool], rollReverse: [Bool]) {
        guard servoAtSlot.count == 4, reverse.count == 4, rollReverse.count == 4 else { return }
        let slotAz: [Float] = ringMode == 1 ? [45, 135, 225, 315] : [0, 90, 180, 270]
        var az: [Float] = [0, 90, 180, 270]            // per servo index (0=servo 1)
        for slot in 0..<4 {
            let servo = servoAtSlot[slot]              // 1-4
            if servo >= 1 && servo <= 4 { az[servo - 1] = slotAz[slot] }
        }
        var payload = Data()
        for i in 0..<4 { var a = az[i]; payload.append(Data(bytes: &a, count: 4)) }
        var mask: UInt8 = 0
        for i in 0..<4 where reverse[i] { mask |= (UInt8(1) << UInt8(i)) }
        payload.append(mask)
        var rollMask: UInt8 = 0
        for i in 0..<4 where rollReverse[i] { rollMask |= (UInt8(1) << UInt8(i)) }
        payload.append(rollMask)
        sendRawCommand(66, payload: payload)           // FinConfigData = 18 bytes
    }

    func sendCameraConfig(cameraType: UInt8) {
        sendRawCommand(33, payload: Data([cameraType]))
    }

    /// IMU mounting orientation: 0xFF = auto (pad-gravity detect), 0..23 =
    /// manual board→rocket code (authoritative incl. roll clocking).
    func sendImuOrientationConfig(_ setting: UInt8) {
        sendRawCommand(64, payload: Data([setting]))
        if var cfg = rocketConfig {
            cfg.imuOrientSetting = setting
            rocketConfig = cfg
        }
    }

    /// IMU logging rate — `RocketProfile.imuRateDynamic` (0, "4k Dynamic"),
    /// `RocketProfile.imuRateDynamic8k` (1) or a whitelisted ISM6HG256 ODR
    /// (960/1920/3840/7680, the 8k ones only where the rocket reports
    /// `irmax` 7680). The FC applies it live on the pad and persists it in FC
    /// NVS. In dynamic mode the FC owns the in-flight step-down; the app sends
    /// the mode once and never revisits it.
    func sendImuRateConfig(_ rateHz: UInt16) {
        var payload = Data()
        payload.append(UInt8(rateHz & 0xFF))
        payload.append(UInt8(rateHz >> 8))
        sendRawCommand(67, payload: payload)
        if var cfg = rocketConfig {
            cfg.imuRateHz = rateHz
            rocketConfig = cfg
        }
    }

    /// GNSS log — `RocketProfile.gnssLogDetailed` (0) or `.gnssLogReduced`
    /// (1): all of a mosaic-G5's data in the log with the IMU at most 4k, or
    /// its position and once-a-second raw measurements with the 8k rates
    /// open. The FC applies it on the pad and persists it in FC NVS; the out
    /// computer then re-sends the readback, whose `irmax` the rate menu
    /// follows.
    func sendGnssLogConfig(_ setting: UInt8) {
        sendRawCommand(79, payload: Data([setting]))
        // Only over a readback that carries the setting: firmware without it
        // ignores the command, and the screen must keep saying so.
        if var cfg = rocketConfig, cfg.gnssLogSetting != nil {
            cfg.gnssLogSetting = setting
            rocketConfig = cfg
        }
    }

    /// Battery type (cmd 88, 1 byte): `BatteryType`. The out computer keeps it
    /// and judges the pack by it; the flight computer is not told.
    func sendBatteryType(_ type: UInt8) {
        sendRawCommand(88, payload: Data([type]))
        if var cfg = rocketConfig, cfg.batteryType != nil {   // as sendGnssLogConfig
            cfg.batteryType = type
            cfg.batteryTypeNeverSet = false
            rocketConfig = cfg
        }
    }

    /// GNSS antenna offset (cmd 81, 7 bytes): `[known u8][x_mm i16][y_mm i16]
    /// [z_mm i16]`, little-endian, in the flight computer board's own axes.
    /// Unknown goes out as known 0 with zeros. The FC refuses a component
    /// outside ±2000 mm, so such a value is never sent. The FC keeps it in its
    /// NVS and reports it as the readback's `antk`/`antx`/`anty`/`antz`.
    func sendAntennaOffsetConfig(_ offset: AntennaOffset) {
        guard offset.isSendable else { return }
        sendRawCommand(81, payload: offset.payload)
        // Only over a readback that carries the setting: firmware without it
        // ignores the command, and the screen must keep saying so. It is what
        // was sent, not what the flight computer reported, so the screen says
        // "not reported yet" until the next readback says "fc".
        if var cfg = rocketConfig, cfg.antennaOffset != nil {
            cfg.antennaOffset = offset
            cfg.antennaOffsetFromFlightComputer = false
            rocketConfig = cfg
        }
    }

    /// 4-channel pyro config. Each tuple is (enabled, trigger_mode,
    /// trigger_value, max_tilt_deg, max_tilt_ever_deg, min_height_m,
    /// min_climb_mps, until_on, until_tilt_deg, until_max_delay_s).
    /// Wire layout (PyroConfigFrame, 76 bytes): 4 × {u8 enabled, u8 mode,
    /// f32 value} (the 24-byte PyroConfigData, unchanged), then, APPENDED for
    /// staging / air start, the four channels' max tilt when it fires, u8
    /// each, at offset 24; their max tilt since launch, u8 each, at 28; their
    /// min height above the pad, f32 LE meters each, at 32; their min climb
    /// rate, f32 LE m/s each, at 48; their delay until's predicted tilt, u8
    /// each (0 = off), at 64; and its max delay, u16 LE milliseconds each, at
    /// 68. Every channel's ascent limits but delay until are sent whatever
    /// its mode; the rocket reads them only for an ascent mode. Delay until
    /// goes only for an ascent channel with it on: every other channel sends
    /// 0 and 0.
    /// An out computer that predates a tail reads the bytes it knows (one
    /// from before the ascent modes refuses an ascent mode; one from before a
    /// later tail flies that limit's old fixed value); a newer one zero-fills
    /// a shorter frame, so no tail is optional here.
    /// Returns false, sending nothing, for a config the rocket would refuse.
    @discardableResult
    func sendPyroConfig(channels: [PyroChannelConfig]) -> Bool {
        precondition(channels.count == 4, "pyro config requires exactly 4 channels")
        // #1775: the one place a config the rocket would refuse
        // (PyroTriggerRule) is held back. Sent, the out computer would refuse
        // it and keep what the rocket holds, and the mirror below would first
        // paint the refused value onto the tiles.
        guard !PyroTriggerRule.anyRefused(channels) else { return false }
        var payload = Data()
        for ch in channels {
            payload.append(ch.enabled ? 0x01 : 0x00)
            payload.append(ch.mode)
            var v = ch.value
            payload.append(Data(bytes: &v, count: 4))
        }
        // --- appended max tilt when it fires (offset 24, PyroAscentConfigData) ---
        for ch in channels { payload.append(ch.maxTiltDeg) }
        // --- appended max tilt since launch (offset 28) ---
        for ch in channels { payload.append(ch.maxTiltEverDeg) }
        // --- appended min height above the pad, f32 LE meters (offset 32) ---
        for ch in channels {
            withUnsafeBytes(of: ch.minHeightM.bitPattern.littleEndian) { payload.append(contentsOf: $0) }
        }
        // --- appended min climb rate, f32 LE m/s (offset 48) ---
        for ch in channels {
            withUnsafeBytes(of: ch.minClimbMps.bitPattern.littleEndian) { payload.append(contentsOf: $0) }
        }
        // --- appended delay until's predicted tilt, u8, 0 = off (offset 64) ---
        for ch in channels { payload.append(PyroTriggerRule.sendsUntil(ch) ? ch.untilTiltDeg : 0) }
        // --- appended delay until's max delay, u16 LE ms (offset 68) ---
        for ch in channels {
            let ms = PyroTriggerRule.sendsUntil(ch) ? PyroTriggerRule.untilMaxDelayMs(ch.untilMaxDelayS) : 0
            withUnsafeBytes(of: ms.littleEndian) { payload.append(contentsOf: $0) }
        }
        #if DEBUG
        assert(payload.count == 76, "PyroConfigFrame must be 76 bytes, built \(payload.count)")
        #endif
        sendRawCommand(34, payload: payload)   // PyroConfigFrame = 76 bytes
        // #1078: mirror the write into the cache, like every other config
        // sender that owns a cached field (sendImuRateConfig,
        // sendImuOrientationConfig), so the dashboard pyro tiles do not keep
        // showing the PREVIOUS readback of a safety-relevant control.
        //
        // Guarded on a non-nil rocketConfig so a device that has never been
        // read is not handed fabricated truth.
        //
        // #1231: NOT mirrored when the readback is the flight computer's own
        // copy and the FC is up to echo the write.  The FC's config report
        // re-draws the tiles once it applies the frame, and a frame it never
        // applied then leaves them on its previous values — the divergence
        // this readback exists to make visible, which an optimistic mirror
        // would paint over.  The mirror stays for the cases with no echo to
        // wait for: the OC's cache (rail off, older FC firmware) and an OC
        // that predates the source key.
        if var cfg = rocketConfig,
           !(cfg.pyroIsFlightComputerSourced && telemetry.pwr_pin_on) {
            cfg.pyro1Enabled = channels[0].enabled
            cfg.pyro1TriggerMode = channels[0].mode
            cfg.pyro1TriggerValue = channels[0].value
            cfg.pyro2Enabled = channels[1].enabled
            cfg.pyro2TriggerMode = channels[1].mode
            cfg.pyro2TriggerValue = channels[1].value
            cfg.pyro3Enabled = channels[2].enabled
            cfg.pyro3TriggerMode = channels[2].mode
            cfg.pyro3TriggerValue = channels[2].value
            cfg.pyro4Enabled = channels[3].enabled
            cfg.pyro4TriggerMode = channels[3].mode
            cfg.pyro4TriggerValue = channels[3].value
            cfg.pyro1MaxTiltDeg = channels[0].maxTiltDeg
            cfg.pyro2MaxTiltDeg = channels[1].maxTiltDeg
            cfg.pyro3MaxTiltDeg = channels[2].maxTiltDeg
            cfg.pyro4MaxTiltDeg = channels[3].maxTiltDeg
            cfg.pyro1MaxTiltEverDeg = channels[0].maxTiltEverDeg
            cfg.pyro2MaxTiltEverDeg = channels[1].maxTiltEverDeg
            cfg.pyro3MaxTiltEverDeg = channels[2].maxTiltEverDeg
            cfg.pyro4MaxTiltEverDeg = channels[3].maxTiltEverDeg
            cfg.pyro1AscentMinHeightM = channels[0].minHeightM
            cfg.pyro2AscentMinHeightM = channels[1].minHeightM
            cfg.pyro3AscentMinHeightM = channels[2].minHeightM
            cfg.pyro4AscentMinHeightM = channels[3].minHeightM
            cfg.pyro1AscentMinClimbMps = channels[0].minClimbMps
            cfg.pyro2AscentMinClimbMps = channels[1].minClimbMps
            cfg.pyro3AscentMinClimbMps = channels[2].minClimbMps
            cfg.pyro4AscentMinClimbMps = channels[3].minClimbMps
            // Delay until as the readback carries it (0 = off), each
            // channel's whatever its mode, as for the limits above.
            cfg.pyro1UntilTiltDeg = channels[0].untilOn ? channels[0].untilTiltDeg : 0
            cfg.pyro2UntilTiltDeg = channels[1].untilOn ? channels[1].untilTiltDeg : 0
            cfg.pyro3UntilTiltDeg = channels[2].untilOn ? channels[2].untilTiltDeg : 0
            cfg.pyro4UntilTiltDeg = channels[3].untilOn ? channels[3].untilTiltDeg : 0
            cfg.pyro1UntilMaxDelayS = channels[0].untilMaxDelayS
            cfg.pyro2UntilMaxDelayS = channels[1].untilMaxDelayS
            cfg.pyro3UntilMaxDelayS = channels[2].untilMaxDelayS
            cfg.pyro4UntilMaxDelayS = channels[3].untilMaxDelayS
            rocketConfig = cfg
        }
        return true
    }

    // Continuity-test pending window (#411 UX). A manual PYRO_CONT_TEST
    // round-trips BLE -> OC -> I2C -> FC and back via a status frame (a few
    // seconds). Until the fresh reading returns, the previously-cached
    // CONT/NO-CONT value would misleadingly display as if it were the
    // answer — the FC even re-reads the same pin, so an open channel can
    // briefly show a stale "CONT" and a good one a stale "OPEN". Track a
    // per-channel deadline so the UI can show "TESTING" during the window
    // instead of a value it can't yet trust.
    @Published private(set) var contTestPendingUntil: [UInt8: Date] = [:]
    static let contTestPendingWindow: TimeInterval = 2.5
    /// BS relay round trip is longer: BLE → uplink retry train (≤ ~1.5 s of
    /// blind retries + TX-window defers) → FC test → 2 Hz LoRa downlink →
    /// BS → BLE push.
    static let contTestPendingWindowRelay: TimeInterval = 8.0

    private var contTestWindow: TimeInterval {
        isBaseStation ? Self.contTestPendingWindowRelay : Self.contTestPendingWindow
    }

    /// True while a manual continuity test for `channel` is still round-
    /// tripping — the UI shows "TESTING" rather than the (stale) reading.
    func contTestPending(channel: UInt8) -> Bool {
        guard let until = contTestPendingUntil[channel] else { return false }
        return Date() < until
    }

    /// Why no pyro command may go out on a direct link now, or nil. Never for a
    /// base station, whose own check is below. Computed when asked, like it.
    var pyroPathBlock: PyroPathBlock? {
        guard isConnected, !isBaseStation else { return nil }
        if isBusyWithFile { return .sendingFile }
        return isSilent ? .noTelemetry : nil
    }

    /// `pyroPathBlock` at the last 2 s tick. A silent link publishes nothing,
    /// so this is what redraws the pyro buttons once it has gone quiet. Only
    /// for that: every check asks `pyroPathBlock` itself.
    @Published private(set) var pyroPathBlockAtTick: PyroPathBlock?

    func refreshPyroPathBlock() {
        let block = pyroPathBlock
        if pyroPathBlockAtTick != block { pyroPathBlockAtTick = block }
    }

    /// True when a pyro test command sent right now will actually go out.
    /// Direct link: connected, and nothing in `pyroPathBlock`, or the command
    /// would wait there. BS link: connected AND a focused rocket whose
    /// relayed stream is fresh — a BS that hasn't heard the rocket recently
    /// would queue a blind uplink into silence (no ACK, #285) while the UI
    /// advances as if the command were delivered. The fire-instant guard in
    /// PyroTestView (#292) checks THIS, not just isConnected.
    ///
    /// Freshness is computed HERE from the focused rocket's lastSeen, not
    /// read from `focusedRelayAgeMs` — that property only refreshes on the
    /// 2 s RSSI tick, so at a fire instant it can be stale-true by up to a
    /// full tick. A T-0 check deserves the real clock.
    ///
    /// A focused rocket ID that looks like two rockets (`dup`, or the relayed
    /// name alternating) is never ready: the uplink names a rocket ID, and
    /// both rockets would act on it.
    var pyroCommandPathReady: Bool {
        guard isConnected else { return false }
        guard isBaseStation else { return pyroPathBlock == nil }
        guard let focus = focusRocketID,
              let remote = remoteRockets.first(where: { $0.rocketID == focus })
        else { return false }
        let now = Date()
        guard !remote.duplicateIDSuspected(now: now) else { return false }
        let ageMs = UInt32(clamping: Int(now.timeIntervalSince(remote.lastSeen) * 1000))
        return ageMs <= Self.relayStaleThresholdMs
    }

    /// True when this base station hears `rocketID` as what looks like two
    /// rockets (see RemoteRocket.duplicateIDSuspected).
    func isDuplicateIDSuspected(rocketID: UInt8, now: Date = Date()) -> Bool {
        remoteRockets.first { $0.rocketID == rocketID }?.duplicateIDSuspected(now: now) ?? false
    }

    /// The pyro refusal reason the stand-back test shows: the focused rocket's
    /// ID is shared, so a relayed pyro command would reach both rockets.
    var focusedRocketIDShared: Bool {
        guard isBaseStation, let focus = focusRocketID else { return false }
        return isDuplicateIDSuspected(rocketID: focus)
    }

    /// What the link can actually say about a pyro channel's continuity.
    /// Distinguishing these four is the whole point: a red "OPEN" must mean
    /// "we measured an open circuit", never "we have no measurement". Folding
    /// them into a Bool is what made a never-tested channel display a
    /// confident red "NO CONT" on the LoRa path (bench 2026-08-17).
    enum PyroContinuity: Equatable {
        case present      // measured: continuity OK
        case open         // measured: no continuity (fired, or nothing connected)
        case untested     // link is good, but no reading has been taken yet
        case noData       // stream stale / disconnected — nothing trustworthy
    }

    /// Path-aware continuity for the pyro UIs, #297 fail-safe included (a
    /// non-live stream is .noData, never a held-over green).
    ///
    /// Direct link: prefers the measured sensor-health bits, falling back to
    /// the "ps" cont bit for pre-#803 rockets. BS relay: the 65-byte LoRa
    /// downlink carries no pyro_status, so continuity rides the sensor-health
    /// scorecard — preferring the MEASURED bits (reported for every channel)
    /// and falling back to the config-gated ones for pre-#803 rockets.
    ///
    /// #831 — the fail-safe above used to be vacuous on a direct link, in two
    /// layers. The rocket only ever sends "ds" when it is NOT live and the
    /// decoder defaults a missing one to .live, so the guard reduced to
    /// `isConnected`; and the OC republishes every rocket-derived field from
    /// its last NonSensorData snapshot whether or not the FC is still alive,
    /// so a dead FC left a green CONT standing indefinitely. The OC now ages
    /// that snapshot and sends STALE/SYNCING accordingly, which makes the
    /// existing guard real. The `lastTelemetryAt` check below covers the
    /// remaining case the OC cannot report on: frames stopping altogether
    /// while the link still counts as connected.
    func pyroContinuity(channel: Int) -> PyroContinuity {
        guard isConnected, effectiveDataStatus == .live else { return .noData }
        // A connected link that has gone quiet is not a live reading, whatever
        // the last frame said.
        guard !isSilent else { return .noData }
        return telemetry.pyroContinuity(channel: channel, viaRelay: isBaseStation)
    }

    /// Fail-safe Bool for callers that must reduce to go/no-go: ONLY a
    /// measured .present counts. Never use this to render a verdict — it
    /// cannot distinguish "open" from "no reading".
    func pyroContinuityLive(channel: Int) -> Bool {
        pyroContinuity(channel: channel) == .present
    }

    func sendPyroContTest(channel: UInt8) {
        if isBaseStation {
            // Stand-back pyro test: relay over LoRa to the focused rocket.
            // Broadcast (0xFF) is deliberately never used here — a pyro
            // command must name its rocket, and a name two rockets answer
            // to names neither.
            guard let rid = focusRocketID, !isDuplicateIDSuspected(rocketID: rid) else { return }
            sendRelayCommand(targetRocketID: rid, innerCommand: 35,
                             innerPayload: Data([channel]))
        } else {
            guard pyroPathBlock == nil else { return }   // no TESTING window either
            sendRawCommand(35, payload: Data([channel]))
        }
        // Open the "TESTING" window; clear it (a published mutation, so the
        // UI re-renders the reveal) once the reading has had time to return.
        let window = contTestWindow
        contTestPendingUntil[channel] = Date().addingTimeInterval(window)
        DispatchQueue.main.asyncAfter(deadline: .now() + window) { [weak self] in
            guard let self = self else { return }
            // Only clear if a newer tap on this channel hasn't pushed the
            // deadline out past now.
            if let until = self.contTestPendingUntil[channel], until <= Date() {
                self.contTestPendingUntil.removeValue(forKey: channel)
            }
        }
    }

    func sendPyroFire(channel: UInt8) {
        if isBaseStation {
            // Stand-back pyro test: FIRE relayed over LoRa (BS cmd 50 wrap →
            // uplink cmd 36) so the operator keeps LoRa distance from a live
            // charge. Blind fire-and-retry (#285): the rocket dedups the
            // retry train; delivery is confirmed by the operator's own eyes
            // and the post-fire continuity re-test, not by any ACK. Refused
            // outright when the rocket ID looks shared (both would fire).
            guard let rid = focusRocketID, !isDuplicateIDSuspected(rocketID: rid) else { return }
            sendRelayCommand(targetRocketID: rid, innerCommand: 36,
                             innerPayload: Data([channel]))
        } else {
            guard pyroPathBlock == nil else { return }
            sendRawCommand(36, payload: Data([channel]))
        }
    }

    // MARK: - Magnetometer hard-iron calibration (issue #96)
    //
    // Five single-byte commands.  The OC routes each to the FC over I2C,
    // and the FC publishes back a binary status frame on the file_ops
    // characteristic (parsed into magCalStatus).  Entry guard lives on
    // the FC: START is only honoured when rocket_state == READY.
    func sendMagCalStart()      { sendCommand(50) }
    func sendMagCalAbort()      { sendCommand(51) }
    func sendMagCalAccept()     { sendCommand(52) }
    func sendMagCalRetry()      { sendCommand(53) }
    /// Tell the FC: stop accumulating, run the sphere fit on what we
    /// have, transition to REVIEW.  Replaces the old
    /// auto-completion-at-buffer-fill so the user owns when the cal
    /// "finishes."
    func sendMagCalComputeFit() { sendCommand(54) }
    /// #148 — user-driven verify completion.  Tells the FC to evaluate
    /// the verify min/max/coverage immediately (instead of waiting for
    /// the 60 s safety timeout).  Pass → APPLIED + NVS write; fail →
    /// REVIEW with one of the verify reject sub-codes set.
    func sendMagCalVerifyDone()  { sendCommand(56) }
    /// #148 — user-driven verify retry.  Clears the verify accumulators
    /// without leaving VERIFYING; the proposed-new cal stays programmed
    /// on the chip so the next rotation pass measures the same stream.
    func sendMagCalVerifyReset() { sendCommand(57) }
    /// #148 — user-override save.  Writes NVS regardless of verify-gate
    /// status; used when the user taps "Save anyway" on the Verifying
    /// screen with some gates still red.
    func sendMagCalForceApply()  { sendCommand(58) }

    // Issue #132 — the board's saved calibration.  The app keeps a copy in the
    // board's record.  READ queries what's currently in NVS, on connect;
    // APPLY sends the copy to a board that has none (CalibrationSync).  Both
    // bypass the sampling / sphere-fit flow — APPLY is gated FC-side to READY.

    /// Push a saved cal (hard-iron offsets + R/residual diagnostics) into
    /// the rocket's NVS.  Wire format mirrors `MagCalApplyData` in
    /// RocketComputerTypes.h: int16 cx, cy, cz, float R_uT, float res_uT
    /// (little-endian, packed, 14 bytes total).
    func sendMagCalApply(cx: Int16, cy: Int16, cz: Int16,
                         fieldR_uT: Float, residualUT: Float) {
        var payload = Data()
        var cxv = cx;       payload.append(Data(bytes: &cxv, count: 2))
        var cyv = cy;       payload.append(Data(bytes: &cyv, count: 2))
        var czv = cz;       payload.append(Data(bytes: &czv, count: 2))
        var rv  = fieldR_uT; payload.append(Data(bytes: &rv,  count: 4))
        var sv  = residualUT; payload.append(Data(bytes: &sv,  count: 4))
        sendRawCommand(55, payload: payload)
    }

    /// Ask the FC to publish a status frame built from current NVS values.
    /// The reply lands on `magCalStatus` like any other cal status frame
    /// (subType=APPLIED if cal is present, IDLE otherwise).
    // NOTE: the #132 saved-cal commands use 61/62/63, NOT the 56/57/58 that
    // would naturally follow the cal block — 56/57/58 are the #148 mag-cal
    // verify commands above (sendMagCalVerifyDone/Reset/ForceApply).  The OC
    // dispatch matches those first, so re-using them here made these reads
    // mis-fire as mag-verify commands (e.g. a connect-time sensor-cal read was
    // refused as "force_apply").  Keep in sync with the OC firmware
    // (out_computer/main/main.cpp ble_cmd dispatch).
    func sendMagCalRead() { sendCommand(61) }

    /// Push a saved sensor cal (gyro zero-rate bias + high-g accel bias) into
    /// the rocket's NVS (#132).  Wire format mirrors `SensorCalApplyData`:
    /// int16 gyro x/y/z, float hg x/y/z (little-endian, packed, 18 bytes).
    func sendSensorCalApply(gyroX: Int16, gyroY: Int16, gyroZ: Int16,
                            hgX: Float, hgY: Float, hgZ: Float) {
        var payload = Data()
        var gx = gyroX; payload.append(Data(bytes: &gx, count: 2))
        var gy = gyroY; payload.append(Data(bytes: &gy, count: 2))
        var gz = gyroZ; payload.append(Data(bytes: &gz, count: 2))
        var hx = hgX;   payload.append(Data(bytes: &hx, count: 4))
        var hy = hgY;   payload.append(Data(bytes: &hy, count: 4))
        var hz = hgZ;   payload.append(Data(bytes: &hz, count: 4))
        sendRawCommand(62, payload: payload)
    }

    /// Ask the FC to publish its stored sensor cal; the reply lands on
    /// `sensorCalStatus` (valid=false when the rocket has none).
    func sendSensorCalRead() { sendCommand(63) }

    // MARK: - Pad calibration (#1600 phase 5)

    /// How long a rocket that has sent no 0xD0 frame since it connected gets
    /// to send one after command 75 before it is taken for older firmware.
    /// Current firmware sends one a second on the ground, and one at once for
    /// a start.
    static let padCalLegacyFallbackDelay: TimeInterval = 3.0

    /// Which start an armed fallback belongs to; bumped by every start and by
    /// a disconnect, so a stale timer cannot send command 21.
    private var padCalGeneration = 0

    /// Start a pad calibration (the app's Gyro Calibration): command 75 with
    /// the broadcast ionosphere, or with ten zero bytes (the rocket then keeps
    /// any set it stored before). The FC runs the gyro/accel window command 21
    /// runs and stores any ionosphere sent; its GNSS pad survey is a rolling
    /// window and is not restarted (pad_average.h). The screen sends a set only when the rocket's status shows an older one,
    /// which on current firmware command 84 has already taken care of; it is
    /// for firmware from before command 84.
    ///
    /// Firmware from before phase 5 drops 75 and never sends 0xD0. So unless
    /// this rocket has sent a 0xD0 frame since it connected, it gets
    /// `legacyAfter` seconds to send one; if none comes, command 21 goes out
    /// in 75's place and `onLegacy` runs the old flow. A slow rocket that
    /// turns out to be current runs the window once: the FC ignores 21 while
    /// 75's window is open.
    func startPadCalibration(_ iono: Klobuchar?,
                             legacyAfter: TimeInterval = BLEDevice.padCalLegacyFallbackDelay,
                             onLegacy: @escaping () -> Void = {}) {
        sendRawCommand(75, payload: iono?.payload() ?? Data(count: Klobuchar.payloadLength))
        padCalGeneration += 1
        guard padCalStatus == nil else { return }
        let gen = padCalGeneration
        DispatchQueue.main.asyncAfter(deadline: .now() + legacyAfter) { [weak self] in
            guard let self, self.padCalGeneration == gen, self.isConnected,
                  self.padCalStatus == nil else { return }
            print("[PADCAL] no 0xD0 within \(legacyAfter) s of command 75: older firmware, sending 21")
            self.sendCommand(21)
            onLegacy()
        }
    }

    // MARK: - The broadcast ionosphere, on its own (command 84)
    //
    // The rocket's 0xD0 status says which day's set it stores. When the phone
    // holds a newer one, it goes out once on this connection, with no screen
    // and no calibration: the FC stores it on the ground and does nothing
    // else (iono_offer_policy.h). A rocket on firmware from before command 84
    // drops it, and Gyro Calibration's command 75 still carries the set.

    /// Where the phone's set comes from; tests put in their own.
    var ionosphere: IonosphereStore = .shared

    /// The GPS day of the set offered on this connection (0: none yet).
    private var ionoOfferedDay = 0

    /// Command 84: `[iono i8 x8][gps_day u16 LE]`, laid out as command 75's.
    func sendIonosphere(_ k: Klobuchar) {
        sendRawCommand(84, payload: k.payload())
    }

    /// From each 0xD0 frame. The first of a connection also refreshes the
    /// phone's set if it is from before today; a set that lands later goes
    /// out with the next frame.
    private func offerIonosphere(rocketDay: Int, firstOfConnection: Bool) {
        if firstOfConnection { ionosphere.refreshIfStale() }
        guard let k = IonosphereOffer.setToSend(phone: ionosphere.held?.klobuchar,
                                                rocketDay: rocketDay,
                                                offeredDay: ionoOfferedDay) else { return }
        ionoOfferedDay = k.gpsDay
        print("[IONO] rocket stores GPS day \(rocketDay), sending day \(k.gpsDay) (command 84)")
        sendIonosphere(k)
    }

    // MARK: - Accelerometer six-face calibration (#1629)
    //
    // tools/accel_cal_six_face.py is the reference; AccelCalFlow runs the
    // same steps. Each command is answered with a 0xD1 frame on file_ops
    // (`accelCalStatus` / `accelCalFrames`).

    /// Store and apply the low-g accelerometer's offset: command 76 with
    /// AccelCalApplyData, three little-endian Float32 (x, y, z), board frame,
    /// m/s². All zero clears it. The FC refuses any |component| > 1.0 m/s²
    /// (and answers with its unchanged status), and refuses in flight, after
    /// a flight and during a magnetometer calibration (without an answer).
    func sendAccelCalApply(x: Float, y: Float, z: Float) {
        sendRawCommand(76, payload: AccelCalApply.payload(x: x, y: y, z: z))
    }

    /// Ask the FC for its stored offset and last face window: one 0xD1 frame.
    func sendAccelCalRead() { sendRawCommand(77) }

    /// #1629: ask the flight computer what it holds — the magnetometer (61),
    /// the gyro and high-g bias (63) and the six-face offset and high-g
    /// alignment (77). All three only read storage and republish it. Sent on
    /// connect, again when the rail comes up with answers missing, and by the
    /// calibration screens when they close. Rocket links only.
    func requestCalibrationStatus() {
        guard !isBaseStation, readsCalibration else { return }
        magCalReadUntil = nowProvider().addingTimeInterval(Self.calReadWindow)
        sendMagCalRead()
        sendSensorCalRead()
        sendAccelCalRead()
    }

    /// APPLIED always means a calibration is stored (a read's answer, or a
    /// calibration just accepted). IDLE means none only as the answer to a
    /// read; anything else (sampling, review, aborted) says nothing about
    /// storage.
    private func noteMagCalStatus(_ status: MagCalStatus) {
        switch status.subType {
        case .applied:
            foldCalibration(BoardCalibration(mag: true))
        case .idle:
            if let until = magCalReadUntil, nowProvider() <= until {
                magCalReadUntil = nil
                foldCalibration(BoardCalibration(mag: false))
            }
        default:
            break
        }
    }

    private func foldCalibration(_ reading: BoardCalibration) {
        var stamped = reading
        stamped.readAt = nowProvider()
        calibration = calibration.merged(stamped)
        fleet?.knownDevices.deviceDidReportCalibration(unitID: unitID, reading: stamped)
    }

    /// Average the low-g accelerometer over one 3 s face window: a 0xD1
    /// MEASURING frame at once, then DONE or FAILED. A refusal (in flight,
    /// after a flight, in a sim, during a magnetometer calibration) is a
    /// FAILED frame with no samples and no MEASURING before it.
    func sendAccelFaceMeasure() { sendRawCommand(78) }

    /// The gnss-sdr-dev board's IMU mounting: command 83 with SdrAlignCmdData
    /// ([op, id]: save, clear, restart or report). The flight computer sends it
    /// to the board until the board echoes it, and answers with 0xD2 frames
    /// that carry the id; it refuses in flight, after a flight, during a
    /// magnetometer calibration and with no board on J1.
    func sendSdrAlignCommand(op: UInt8, id: UInt8) {
        sendRawCommand(83, payload: SdrAlignCommand.payload(op: op, id: id))
    }

    /// The high-g's six-face alignment to the low-g: HighGCalApplyData, 49
    /// bytes (op, M row-major, b). Answered with a 0xD1 frame that carries the
    /// high-g as stored; an older flight or out computer does not answer.
    func sendHighGCalApply(op: UInt8, matrix: [Float] = HighGCalApply.identity, bias: [Float] = [0, 0, 0]) {
        sendRawCommand(80, payload: HighGCalApply.payload(op: op, matrix: matrix, bias: bias))
    }

    func sendToggleLogging() {
        sendCommand(23)
    }

    /// #435: Drift-Cast flight stabilization aim point, BLE cmd 28 — handled end-to-end
    /// since #435. The OC queues the 20-byte FlightStabilizationPointData to the FC,
    /// which converts geodetic → pad-relative ENU and (when the state / law /
    /// GNSS-ref / 100 m-radius gates all pass) retargets station-keep.
    /// Sending proves NOTHING by itself: success is gated on the
    /// "guid_target" readback echo (`flightStabilizationTargetEcho`) — the FC bumps its
    /// seq on every processed upload, accept or reject. DriftCastSendButton
    /// owns the confirm/timeout state machine; keep any new caller behind
    /// the same echo gate.
    func sendFlightStabilizationPoint(lat: Double, lon: Double, altitudeM: Float) {
        sendRawCommand(28, payload: Self.flightStabilizationPointPayload(
            lat: lat, lon: lon, altitudeM: altitudeM))
    }

    /// Wire payload for cmd 28: {lat f64, lon f64, alt f32} little-endian,
    /// 20 bytes — byte-for-byte the firmware's FlightStabilizationPointData. Shared by
    /// the direct and BS-relay paths.
    static func flightStabilizationPointPayload(lat: Double, lon: Double, altitudeM: Float) -> Data {
        var payload = Data()
        var latVal = lat
        var lonVal = lon
        var altVal = altitudeM
        payload.append(Data(bytes: &latVal, count: 8))
        payload.append(Data(bytes: &lonVal, count: 8))
        payload.append(Data(bytes: &altVal, count: 4))
        return payload
    }

    /// #435 BS path: the same cmd-28 payload wrapped in relay cmd 50 for a
    /// base-station link. Fire-and-forget: BS uplink has no rocket ACK
    /// (#285) and the guid_target echo only rides the direct OC BLE link,
    /// so a relayed point can NEVER be confirmed — callers must show a
    /// permanent "sent, unconfirmed" state, never success.
    func sendFlightStabilizationPointViaRelay(rid: UInt8, lat: Double, lon: Double, altitudeM: Float) {
        sendRelayCommand(targetRocketID: rid, innerCommand: 28,
                         innerPayload: Self.flightStabilizationPointPayload(
                             lat: lat, lon: lon, altitudeM: altitudeM))
    }

    func requestConfig() {
        sendCommand(20)
    }

    func sendTimeSync() {
        let now = Date()
        var calendar = Calendar(identifier: .gregorian)
        calendar.timeZone = TimeZone(identifier: "UTC")!
        let comps = calendar.dateComponents([.year, .month, .day, .hour, .minute, .second], from: now)

        guard let year = comps.year, let month = comps.month, let day = comps.day,
              let hour = comps.hour, let minute = comps.minute, let second = comps.second else {
            return
        }

        var payload = Data()
        payload.append(UInt8(year & 0xFF))
        payload.append(UInt8((year >> 8) & 0xFF))
        payload.append(UInt8(month))
        payload.append(UInt8(day))
        payload.append(UInt8(hour))
        payload.append(UInt8(minute))
        payload.append(UInt8(second))
        sendRawCommand(9, payload: payload)
    }

    // MARK: - Identity commands

    func sendSetUnitName(_ name: String) {
        // Byte clamp, not char clamp: the firmware rejects plen > 20 outright
        // (no write, no echo), and 20 chars of multibyte UTF-8 can exceed it.
        guard let data = name.utf8Clamped(maxBytes: 20).data(using: .utf8) else { return }
        sendRawCommand(40, payload: data)
    }

    func sendSetNetworkID(_ nid: UInt8) {
        sendRawCommand(41, payload: Data([nid]))
    }

    func sendSetRocketID(_ rid: UInt8) {
        sendRawCommand(42, payload: Data([rid]))
    }

    /// Relay a command to a specific rocket via this base station.
    /// Command 50: [target_rid:1][inner_cmd:1][inner_payload:0..33]
    /// The base station unpacks this and queues a LoRa uplink. The inner
    /// cap is bs_uplink_queue::kMaxPayload = 33 (#435 widened the stale 18
    /// so the 20-byte cmd-28 flight stabilization point fits; the OC's uplink RX buffer
    /// further caps delivered payloads at 26 — keep inner payloads ≤26).
    func sendRelayCommand(targetRocketID: UInt8, innerCommand: UInt8, innerPayload: Data = Data()) {
        var payload = Data([targetRocketID, innerCommand])
        payload.append(innerPayload.prefix(33))
        sendRawCommand(50, payload: payload)
    }

    /// #390: pin this base station's radio focus (cmd 45, payload [rid],
    /// 0 = auto). RAM-only on the BS — re-sent on every connect. Firmware
    /// without the handler ignores the unknown command; app-side pinning
    /// still governs display and voice, so the pairing degrades gracefully.
    func sendSetFocusRocket(_ rocketID: UInt8) {
        sendRawCommand(45, payload: Data([rocketID]))
    }

    /// #390: BS-only CSV logging control (cmd 46, payload [on]) — unlike
    /// legacy cmd 23 it never uplinks a rocket-logging command.
    func sendSetBSLogging(_ on: Bool) {
        sendRawCommand(46, payload: Data([on ? 1 : 0]))
    }

    // MARK: - File operations

    // MARK: File-list page size (#1144)
    //
    // 5 was hardcoded here, on Android and in three firmwares, with no
    // reference to the link MTU. A five-entry page is ~281 B worst case; an
    // ATT MTU of 185 allows 182. The firmware used to let the stack trim the
    // page (so this app parsed garbage) and since #1284 refuses to send it —
    // which means an iPhone at 185 with four or more flights got NO list.
    //
    // cmd 2 now carries an optional per_page byte derived from the MTU we
    // negotiated. The arithmetic is `FileListPaging`, which mirrors
    // `FilePageNavigator` on Android and `tr_flightlog::wire_format` in the
    // firmware, and must move with them.

    /// Page size to ask this link for. `maximumWriteValueLength(for:
    /// .withoutResponse)` is ATT MTU − 3, which is exactly the notification
    /// budget the firmware computes as `maxNotifyBytes()`.  A rocket's entry
    /// can carry a flight ID and is wider than a base station's (#2210).
    var fileListPerPage: Int {
        guard let peripheral = peripheral else { return FileListPaging.defaultPerPage }
        return FileListPaging.perPage(
            budgetBytes: peripheral.maximumWriteValueLength(for: .withoutResponse),
            baseStation: isBaseStation)
    }

    /// The page size last asked for, and the largest page this link has sent.
    private var askedFileListPerPage = FileListPaging.defaultPerPage
    private var largestFileListPage = 0

    /// #1144: the size of a full page from this DEVICE.
    ///
    /// The per_page byte is a request, not a contract: firmware predating
    /// #1144 ignores it and serves 5 whatever we ask. Judging "is this page
    /// full" against our own request alone stops paging at page 0 against
    /// such a device, and judging it against 5 alone does the same on a link
    /// that carries fewer than five entries (#2210).
    var observedFileListPageSize: Int {
        FileListPaging.fullPage(asked: askedFileListPerPage, largestServed: largestFileListPage)
    }

    func requestFileList(page: UInt8 = 0) {
        guard let characteristic = commandCharacteristic,
              let peripheral = commandPeripheral else { return }
        // #1144: [cmd][page][per_page]. A firmware predating this ignores the
        // third byte and serves its historical 5, which observedFileListPageSize
        // then picks up from the page itself.
        askedFileListPerPage = fileListPerPage
        let data = Data([2, page, UInt8(clamping: askedFileListPerPage)])
        writeCommand(data, to: characteristic, on: peripheral)
        currentPage = page
        DispatchQueue.main.asyncAfter(deadline: .now() + 0.5) { [weak self] in
            guard let self = self,
                  let characteristic = self.fileOpsCharacteristic,
                  let peripheral = self.peripheral else { return }
            peripheral.readValue(for: characteristic)
        }
    }

    func deleteFile(_ filename: String) {
        guard let characteristic = commandCharacteristic,
              let peripheral = peripheral else { return }
        var data = Data([3])
        if let filenameData = filename.data(using: .utf8) {
            data.append(filenameData)
        }
        writeCommand(data, to: characteristic, on: peripheral)
        files.removeAll { $0.name == filename }
        downloadStates.removeValue(forKey: filename)
    }

    /// Bulk delete for multi-select. Each name is an independent cmd-3 write;
    /// CoreBluetooth serializes the `.withResponse` writes on its own queue, so
    /// the firmware processes them one at a time. The caller should refresh the
    /// file list afterward (totals/pagination shift once the deletes land).
    func deleteFiles(_ filenames: [String]) {
        for name in filenames { deleteFile(name) }
    }

    func downloadFile(_ filename: String, completion: @escaping (URL?) -> Void) {
        // #1076: a second request while a transfer is in flight used to
        // overwrite downloadingFilename, downloadedData and the completion
        // handler. The first file's bytes then landed under the second name
        // and its handler was never called, so its row sat on a spinner for
        // the rest of the connection. The firmware does not save us here —
        // cmd 4 is refused only INFLIGHT; the second request just queues
        // while the first keeps streaming. Refuse it, like Android's
        // DownloadResult.Busy. So too while the board still sends a file the
        // app gave up: its pieces would be taken for this one's.
        if isBusyWithFile {
            print("[DOWNLOAD] refused \(filename): \(downloadingFilename ?? "a file given up") is still transferring")
            noteDownload(filename, failed: .busy)
            completion(nil)
            return
        }
        guard let characteristic = commandCharacteristic,
              let peripheral = commandPeripheral else {
            noteDownload(filename, failed: .notConnected)
            completion(nil)
            return
        }
        beginDownload(filename, completion: completion)
        var data = Data([4])
        if let filenameData = filename.data(using: .utf8) {
            data.append(filenameData)
        }
        writeCommand(data, to: characteristic, on: peripheral)
    }

    private func beginDownload(_ filename: String, completion: @escaping (URL?) -> Void) {
        downloadingFilename = filename
        downloadedData = Data()
        downloadCompletionHandler = completion
        isDownloading = true
        setSendsFile(true)
        downloadProgress = 0.0
        downloadWarning = nil
        noteDownload(filename, failed: nil)
        downloadExpectedSize = Int(files.first(where: { $0.name == filename })?.size ?? 0)
        limitDownload(to: Self.firstPieceLimit)
    }

    /// How long a board may take to start sending a file: it does what it was
    /// told before that first.
    static let firstPieceLimit: TimeInterval = 30

    private func setSendsFile(_ sends: Bool) {
        framesSincePiece = 0
        if sendsFile != sends { sendsFile = sends }
        refreshServoTestHold()
    }

#if DEBUG
    // Test seam (#832). Production always enters through downloadFile(), which
    // needs a live characteristic, so the chunk handler had no reachable entry
    // point from a test — which is why nothing covered it. DEBUG-only, so it
    // cannot be called from a shipped build.
    func beginDownloadForTesting(filename: String, completion: @escaping (URL?) -> Void) {
        beginDownload(filename, completion: completion)
    }

    func handleFileChunkForTesting(_ data: Data) { handleFileChunk(data) }
    /// A link whose command writes `peripheral` takes.
    func writeForTesting(to peripheral: any CommandPeripheral, _ characteristic: CBCharacteristic) {
        commandPeripheral = peripheral
        commandCharacteristic = characteristic
    }
    /// The time limit the download has now running out, without waiting for it.
    func downloadTimesOutForTesting() { downloadStallTimer?.fire() }
    /// The 3 s stall timer firing, without waiting for it.
    func completeDownloadFromStallForTesting() { completeDownload(fromStallTimer: true) }
#endif

    // MARK: - File chunk handling (private)

    private func handleFileChunk(_ data: Data) {
        guard data.count >= 7 else { return }
        let flags = data[6]
        let isEOF = (flags & 0x01) != 0
        let isAbort = (flags & 0x02) != 0   // #526
        setSendsFile(!isEOF)
        guard isDownloading else { return }
        let offset = UInt32(data[0]) | (UInt32(data[1]) << 8) |
                     (UInt32(data[2]) << 16) | (UInt32(data[3]) << 24)
        let length = UInt16(data[4]) | (UInt16(data[5]) << 8)

        // #526: the firmware could not finish this transfer (rocket INFLIGHT, a
        // flash read error, or a BLE send failure). The bytes we have are a
        // truncated fragment, NOT a complete file. Fail the download and write
        // nothing — previously an abort arrived as a bare EOF and the partial file
        // was saved and cached as if it were whole.
        if isEOF && isAbort {
            downloadStallTimer?.invalidate()
            downloadStallTimer = nil
            print("[DOWNLOAD] ABORTED by device after \(downloadedData.count) bytes")
            failDownload(.stopped)
            return
        }

        // #832: the offset field was parsed and then used only in a debug
        // print, so chunks were appended blindly. A notification dropped after
        // the peripheral queued it — the exact residual case the firmware's
        // redundant EOF (#524) exists to compensate for — left a silent hole
        // with no gap detection, and the file was saved as complete.
        //
        // On a data chunk the offset IS the position this data belongs at, so
        // contiguity is free: anything other than "exactly where we are" means
        // a frame went missing.
        if length > 0 {
            guard data.count >= 7 + Int(length) else {
                // A frame shorter than its own length header used to be
                // dropped silently, leaving a hole indistinguishable from a
                // clean transfer.
                print("[DOWNLOAD] short frame: len=\(length) but \(data.count) bytes — failing")
                failDownload(.incomplete)
                return
            }
            guard Int(offset) == downloadedData.count else {
                print("[DOWNLOAD] GAP: chunk at offset \(offset), expected \(downloadedData.count) — failing")
                failDownload(.incomplete)
                return
            }
            downloadedData.append(data.subdata(in: 7..<(7 + Int(length))))
        }
        let received = downloadedData.count
        let expectedSize = downloadExpectedSize
        DispatchQueue.main.async { [weak self] in
            guard let self = self else { return }
            if expectedSize > 0 {
                self.downloadProgress = min(Double(received) / Double(expectedSize), 1.0)
            }
            if isEOF { self.downloadProgress = 1.0 }
        }
        if isEOF || (expectedSize > 0 && Double(received) / Double(expectedSize) > 0.98) {
            print("[DOWNLOAD] chunk offset=\(offset) len=\(length) eof=\(isEOF) received=\(received)/\(expectedSize)")
        }
        if isEOF {
            downloadStallTimer?.invalidate()
            downloadStallTimer = nil
            // #832: the EOF frame carries the device's own bytes_sent in its
            // offset field (out_computer/main.cpp, base_station/main.cpp), so
            // the app is handed the authoritative total for free and used to
            // throw it away. A mismatch means we are missing bytes the device
            // believes it sent.
            // The EOF frame may carry DATA as well as the flag, in which case
            // its offset is that data's POSITION, not the total. Measured on
            // the bench 2026-08-22: the base station's last frame for an
            // 18322-byte file is `offset=18190 len=132 eof=true`. A
            // zero-length EOF has offset == total, so offset+length covers
            // both shapes.
            //
            // The first cut of this compared offset alone, which would have
            // failed every base-station download — the tests missed it because
            // every EOF frame they built had an empty payload.
            if Int(offset) + Int(length) != received {
                print("[DOWNLOAD] EOF says \(Int(offset) + Int(length)) bytes, have \(received) — failing")
                failDownload(.incomplete)
                return
            }
            completeDownload(fromStallTimer: false)
        } else {
            limitDownload(to: 3.0)
        }
    }

    /// End the download when no more of the file comes for so long.
    private func limitDownload(to seconds: TimeInterval) {
        downloadStallTimer?.invalidate()
        downloadStallTimer = Timer.scheduledTimer(withTimeInterval: seconds, repeats: false) { [weak self] _ in
            guard let self = self, self.isDownloading else { return }
            if self.downloadedData.isEmpty {
                print("[DOWNLOAD] nothing came in \(Int(seconds)) s")
                self.failDownload(.noAnswer)
            } else {
                self.completeDownload(fromStallTimer: true)
            }
        }
    }

    // #526: end a download in failure — write nothing, cache nothing, hand the
    // caller nil. Used when the device signals an abort (EOF|ABORT). Mirrors the
    // cleanup in completeDownload's failure branches so state can't leak.
    private func failDownload(_ why: DownloadFailure) {
        downloadStallTimer?.invalidate()
        downloadStallTimer = nil
        if let f = downloadingFilename { noteDownload(f, failed: why) }
        // #1076: whatever else happens, no filename is left in .downloading
        // with no handler that will ever resolve it.
        if let f = downloadingFilename {
            DispatchQueue.main.async { [weak self] in
                if self?.downloadStates[f] == .downloading { self?.downloadStates[f] = .failed }
            }
        }
        let handler = downloadCompletionHandler
        downloadingFilename = nil
        downloadedData = Data()
        downloadCompletionHandler = nil
        DispatchQueue.main.async { [weak self] in self?.isDownloading = false }
        handler?(nil)
    }

    /// Why this file's download failed, for the Flights list (#2157, T08-S2);
    /// nil: it is being tried again.
    private func noteDownload(_ filename: String, failed why: DownloadFailure?) {
        let name = isBaseStation ? filename : FileCache.cacheName(for: filename, unitID: unitID)
        DownloadFailures.shared.note(why, of: name)
    }

    private func completeDownload(fromStallTimer: Bool = false) {
        downloadStallTimer?.invalidate()
        downloadStallTimer = nil
        guard let filename = downloadingFilename else {
            DispatchQueue.main.async { self.isDownloading = false }
            downloadCompletionHandler?(nil)
            return
        }
        // #832: short against the listing. Who ended the transfer decides it.
        //  - The stall timer: the device went quiet and we cannot know what it
        //    meant to send. Rejected, as before.
        //  - The device's own EOF: handleFileChunk only calls this when every
        //    chunk was contiguous and the EOF frame's byte count equals what
        //    arrived (a dropped data chunk fails on its gap, a dropped final
        //    chunk on the redundant EOF's count). So the device sent exactly
        //    these bytes and called the file complete. Out-computer firmware
        //    before the byte-exact stream (tr_ble::nextSegment) left out stored
        //    bytes that were not part of a whole log frame — the V5 nose cone's
        //    2026-10-24 flight listed 6,901,811 B and sent 6,901,781 — and
        //    rejecting here threw the whole flight away over 30 bytes. Keep it,
        //    say so, and record the shortfall so the row reads as downloaded
        //    for this listing.
        if downloadExpectedSize > 0 && downloadedData.count < downloadExpectedSize && !fromStallTimer {
            let received = downloadedData.count
            let listed = downloadExpectedSize
            print("[DOWNLOAD] \(filename): EOF-confirmed \(received) B, listed \(listed) B — kept, \(listed - received) B short")
            FileCache.shared.recordShortDownload(FileCache.cacheName(for: filename, unitID: unitID),
                                                 listedSize: UInt32(listed),
                                                 receivedSize: UInt32(received))
            let note = "\(filename): the board ended the transfer after \(received) of the \(listed) bytes it "
                + "listed (\(listed - received) short) and the file was kept. The missing bytes are ones the "
                + "board's firmware did not send, not ones lost on the link."
            DispatchQueue.main.async { [weak self] in self?.downloadWarning = note }
        } else if downloadExpectedSize > 0 && downloadedData.count < downloadExpectedSize {
            noteDownload(filename, failed: .incomplete)
            let handler = downloadCompletionHandler
            downloadingFilename = nil
            downloadedData = Data()
            downloadCompletionHandler = nil
            DispatchQueue.main.async { [weak self] in self?.isDownloading = false }
            handler?(nil)
            return
        }
        let completedData = downloadedData
        let handler = downloadCompletionHandler
        downloadingFilename = nil
        downloadedData = Data()
        downloadCompletionHandler = nil
        do {
            let folder = try TemporaryFlightFiles.makeFolder(for: .download)
            // The handler has moved the file into FileCache by then, or it
            // could not and the file stays here.
            defer { TemporaryFlightFiles.removeIfEmpty(folder) }
            let fileURL = folder.appendingPathComponent(filename)
            try completedData.write(to: fileURL, options: .atomic)
            DispatchQueue.main.async { [weak self] in
                self?.isDownloading = false
                self?.downloadProgress = 1.0
            }
            handler?(fileURL)
        } catch {
            noteDownload(filename, failed: .phone)
            DispatchQueue.main.async { [weak self] in self?.isDownloading = false }
            handler?(nil)
        }
    }

    // MARK: - CSV Generation

    func generateAndCacheCSV(
        from binaryURL: URL,
        filename: String,
        source: FlightSource? = nil,
        cache: FileCache = .shared,
        completion: @escaping (URL?) -> Void
    ) {
        DispatchQueue.global(qos: .userInitiated).async { [weak self] in
            guard let self = self else {
                DispatchQueue.main.async { completion(nil) }
                return
            }
            DispatchQueue.main.async { [weak self] in self?.csvGenerationError = nil }
            do {
                if let cachedCSV = cache.getCachedCSV(for: filename) {
                    DispatchQueue.main.async { completion(cachedCSV) }
                    return
                }
                let csvTempName: String
                if filename.hasSuffix(".bin") {
                    csvTempName = String(filename.dropLast(4)) + ".csv"
                } else {
                    csvTempName = filename + ".csv"
                }

                // #850: a base-station log is a different binary format
                // (TRBSLOG magic) and has no flight summary — it is a record of
                // received packets, not a flight. Dispatch on the MAGIC rather
                // than the filename so a renamed file still converts, and skip
                // the summary rather than writing an empty one.
                let head = [UInt8]((try? Data(contentsOf: binaryURL)) ?? Data())
                if BSLogCSVGenerator.isBaseStationLog(head) {
                    // The combined CSV, plus one per rocket when the log holds
                    // several (three rockets, one base station).
                    let cachedURL = try cache.cacheBaseStationLogCSVs(
                        bytes: head, binaryFilename: filename)
                    DispatchQueue.main.async { completion(cachedURL) }
                    return
                }

                let folder = try TemporaryFlightFiles.makeFolder(for: .conversion)
                defer { TemporaryFlightFiles.removeIfEmpty(folder) }
                let tempCSV = folder.appendingPathComponent(csvTempName)
                let generator = CSVGenerator()
                var summary = try generator.generateCSV(
                    from: binaryURL,
                    to: tempCSV,
                    progressCallback: { [weak self] progress in
                        DispatchQueue.main.async { self?.csvGenerationProgress = progress }
                    }
                )
                // #1658: the log's own records of its computer and its GNSS
                // receiver win; the live identity adds the rocket, the FC and when.
                summary.source = FlightSource.merged(log: summary.source, live: source)
                // #2210: what a person decided about its base station logs
                // outlives a new download of the flight.
                summary.base_logs = cache.baseLogDecisions(for: filename)
                let summaryTempName: String
                if filename.hasSuffix(".bin") {
                    summaryTempName = String(filename.dropLast(4)) + ".json"
                } else {
                    summaryTempName = filename + ".json"
                }
                let tempSummary = folder.appendingPathComponent(summaryTempName)
                // #1099: cache the CSV FIRST. The summary sidecar is a
                // convenience; when encoding it threw, the whole conversion
                // was reported failed and the CSV — the thing the operator
                // actually wanted — was discarded, while the row went on to
                // show a green check with the download disabled. Now the CSV
                // is kept and the sidecar is best-effort.
                let cachedURL = try cache.cacheCSV(at: tempCSV, for: filename)
                do {
                    try generator.writeSummary(summary, to: tempSummary)
                    _ = try cache.cacheSummary(at: tempSummary, for: filename)
                } catch {
                    print("[CSV] summary sidecar FAILED for \(filename) — the CSV is cached; "
                          + "the row will show no headline numbers: \(error.localizedDescription)")
                }
                DispatchQueue.main.async { completion(cachedURL) }
            } catch {
                // Loud, and attributable to the file. The .bin is already
                // cached, so the DATA survives a converter failure — what must
                // not survive is the impression that everything worked.
                print("[CSV] generation FAILED for \(filename): \(error.localizedDescription)")
                DispatchQueue.main.async { [weak self] in
                    self?.csvGenerationError =
                        "CSV generation failed for \(filename): \(error.localizedDescription)"
                    completion(nil)
                }
            }
        }
    }

    // MARK: - Download State Management

    func getDownloadState(for filename: String) -> DownloadState {
        if isBaseStation {
            // #850: for a BINARY log, "downloaded" means the rendered .csv is
            // present — NOT the raw .bin. Those are different facts, and the
            // difference bit us: an app build predating base-station log
            // support copied lora_*.bin straight into the CSV cache, which made
            // this probe report .completed (disabling re-download) for a file
            // that had never been converted and so never appeared in the list.
            // Requiring the .csv makes a half-done download retryable.
            if filename.hasSuffix(".bin") {
                return FileCache.shared.isDirectCSVCached(String(filename.dropLast(4)) + ".csv")
                    ? .completed : .notDownloaded
            }
            // #854 item 2: a direct CSV is transferred as-is, so when the board
            // advertises a size, the cached file counts only if it matches —
            // mirroring the rocket branch below. Anything live (downloading,
            // generating, failed) passes through; only a stale .completed on
            // a wrong-sized file is refused, so a short transfer stays
            // re-pullable instead of rendering as complete forever.
            if let deviceFile = files.first(where: { $0.name == filename }), deviceFile.size > 0 {
                if FileCache.shared.isDirectCSVCached(filename, expectedSize: deviceFile.size) {
                    return .completed
                }
                if let live = downloadStates[filename], live != .completed { return live }
                return .notDownloaded
            }
            if FileCache.shared.isDirectCSVCached(filename) { return .completed }
        } else if let deviceFile = files.first(where: { $0.name == filename }) {
            // #832: this comparison was a fast path only — on a size MISMATCH
            // it fell through to downloadStates, which downloadAndCacheFlight
            // had already written .completed into. The one place that knows
            // the true size failed OPEN, showing a green check on a truncated
            // file and disabling the download button (downloadButtonDisabled
            // returns true for .completed), so the operator could not re-pull
            // the log in that session.
            let name = cachedName(for: filename)
            if FileCache.shared.isFlightCached(name, expectedSize: deviceFile.size) {
                return .completed
            }
            // Cached but the wrong size: treat as not downloaded so it can be
            // retried, rather than trusting a stale .completed.
            if FileCache.shared.isFlightCached(name) {
                return .notDownloaded
            }
        }
        return downloadStates[filename] ?? .notDownloaded
    }

    /// #1658: who a flight is being downloaded from, snapshotted when the
    /// download starts (on the main actor, where the identity lives; the
    /// conversion runs on a background queue). `rocketProfile` is the name of
    /// the board's rocket, which the caller looks up.
    func downloadSource(rocketProfile: String?) -> FlightSource {
        let known = !unitID.isEmpty
        func text(_ s: String) -> String? { s.isEmpty ? nil : s }
        return FlightSource(
            unit_id: text(unitID),
            unit_name: text(unitName),
            rocket_profile: rocketProfile,
            rocket_id: known ? Int(rocketID) : nil,
            // #2210: 0 is no network set, and no word on which it was.
            network_id: known && networkID != 0 ? Int(networkID) : nil,
            fc_board: fcBoardRev,
            oc_board: ocBoardRev,
            fc_fw: text(fcFirmwareVersion),
            oc_fw: text(firmwareVersion),
            fc_gnss: fcGnss,
            // #2054: fc_gnss_fw has no live fc_identity field, so it stays nil
            // here: it comes only from the log's PCX_GNSS record, which also wins
            // for fc_gnss (FlightSource.merged).
            downloaded_at: ISO8601DateFormatter().string(from: Date())
        )
    }

    /// `cache` is a seam for tests, as in FileCache; the app uses `shared`.
    func downloadAndCacheFlight(_ filename: String, rocketProfile: String? = nil,
                                cache: FileCache = .shared,
                                completion: @escaping (Bool) -> Void) {
        let source: FlightSource? = isBaseStation ? nil : {
            var source = downloadSource(rocketProfile: rocketProfile)
            // #2210: the flight ID the rocket lists this flight with, for
            // putting it together with the base station log that heard it.
            source.flight_id = files.first { $0.name == filename }?.flightID.map(Int.init)
            return source
        }()
        DispatchQueue.main.async { self.downloadStates[filename] = .downloading }
        if isBaseStation {
            downloadFile(filename) { [weak self] fileURL in
                guard let self = self, let fileURL = fileURL else {
                    DispatchQueue.main.async { self?.downloadStates[filename] = .failed; completion(false) }
                    return
                }
                do {
                    // #850: base-station logs used to BE CSVs, so this path
                    // copied the download straight into the CSV cache under its
                    // own name. They are binary now, and a `lora_*.bin` sitting
                    // in the CSV cache is invisible to listCachedFlights (which
                    // requires a .csv suffix) — the download reported success
                    // and the file then simply did not exist anywhere the UI
                    // looks. Detect the TRBSLOG magic and render the CSV here.
                    //
                    // Dispatch on the MAGIC, not the extension: a legacy .csv
                    // still takes the direct-copy path, and a renamed file is
                    // still handled correctly.
                    let bytes = [UInt8](try Data(contentsOf: fileURL))
                    if BSLogCSVGenerator.isBaseStationLog(bytes) {
                        // ORDER MATTERS, AND NOT OBVIOUSLY. cacheBinary()
                        // deletes the cached CSV for the binary it is given
                        // (#832: the CSV is normally DERIVED from the binary
                        // lazily, so a re-download must invalidate a stale
                        // rendering). Here the CSV is produced EAGERLY, up
                        // front — so caching the binary second deleted the CSV
                        // we had just written, leaving the .bin in place and
                        // nothing in Saved Files. Cache the binary FIRST and
                        // let #832 invalidate the OLD rendering; the fresh one
                        // then lands and survives.
                        //
                        // The raw log goes in the BINARY cache where the
                        // rocket's lives, not beside the CSV: the CSV is a
                        // rendering, the .bin is the evidence the post-flight
                        // tools read directly, and it rides the existing Share
                        // Flight Data sheet from there.
                        //
                        // The base station keeps ONE log for every rocket it
                        // hears; a log holding several is also rendered as one
                        // CSV per rocket ID ("Rocket N" in Saved Flights),
                        // beside the combined one.
                        let _ = try? cache.cacheBinary(at: fileURL, for: filename)
                        try cache.cacheBaseStationLogCSVs(bytes: bytes, binaryFilename: filename)
                    } else {
                        let _ = try cache.cacheDirectCSV(at: fileURL, filename: filename)
                    }
                    DispatchQueue.main.async { self.downloadStates[filename] = .completed; completion(true) }
                } catch {
                    print("[CSV] base-station log conversion FAILED for \(filename): "
                          + "\(error.localizedDescription)")
                    DispatchQueue.main.async {
                        self.csvGenerationError =
                            "CSV generation failed for \(filename): \(error.localizedDescription)"
                        self.downloadStates[filename] = .failed
                        completion(false)
                    }
                }
            }
            return
        }
        // Cached under the unit-qualified name, so another board's file of the
        // same name can never replace this one. Rows stay keyed by the board's.
        let cacheName = FileCache.cacheName(for: filename, unitID: unitID)
        downloadFile(filename) { [weak self] binaryURL in
            guard let self = self, let binaryURL = binaryURL else {
                DispatchQueue.main.async { self?.downloadStates[filename] = .failed; completion(false) }
                return
            }
            let cachedBinaryURL: URL
            do {
                cachedBinaryURL = try cache.cacheBinary(at: binaryURL, for: cacheName)
            } catch {
                self.noteDownload(filename, failed: .phone)
                DispatchQueue.main.async { self.downloadStates[filename] = .failed; completion(false) }
                return
            }
            DispatchQueue.main.async { self.downloadStates[filename] = .generatingCSV; self.csvGenerationProgress = 0.0 }
            self.generateAndCacheCSV(from: cachedBinaryURL, filename: cacheName,
                                     source: source, cache: cache) { [weak self] csvURL in
                DispatchQueue.main.async {
                    if csvURL != nil {
                        self?.downloadStates[filename] = .completed; completion(true)
                    } else {
                        self?.downloadStates[filename] = .failed; completion(false)
                    }
                }
            }
        }
    }

    func getCachedFlightFiles(_ filename: String) -> [URL]? {
        if isBaseStation {
            guard let csvURL = FileCache.shared.getCachedDirectCSV(filename) else { return nil }
            return [csvURL]
        }
        let name = cachedName(for: filename)
        guard let binaryURL = FileCache.shared.getCachedBinary(for: name),
              let csvURL = FileCache.shared.getCachedCSV(for: name) else { return nil }
        var files = [binaryURL, csvURL]
        if let summaryURL = FileCache.shared.getCachedSummary(for: name) { files.append(summaryURL) }
        return files
    }

    /// The name this unit's copy of a board file is cached under
    /// (FileCache.cachedName(for:unitID:)).
    func cachedName(for boardFilename: String) -> String {
        FileCache.shared.cachedName(for: boardFilename, unitID: unitID)
    }

    func rebuildDownloadStates(for filenames: [String]) {
        DispatchQueue.main.async {
            for filename in filenames {
                if self.isBaseStation {
                    // #850: same rule as getDownloadState — a binary log counts
                    // as downloaded only once its .csv exists.
                    let probe = filename.hasSuffix(".bin")
                        ? String(filename.dropLast(4)) + ".csv" : filename
                    if FileCache.shared.isDirectCSVCached(probe) {
                        self.downloadStates[filename] = .completed
                    }
                } else {
                    if let deviceFile = self.files.first(where: { $0.name == filename }),
                       FileCache.shared.isFlightCached(self.cachedName(for: filename),
                                                       expectedSize: deviceFile.size) {
                        self.downloadStates[filename] = .completed
                    }
                }
            }
        }
    }

    // MARK: - CBPeripheralDelegate

    func peripheral(_ peripheral: CBPeripheral, didDiscoverServices error: Error?) {
        guard let services = peripheral.services else { return }
        for service in services {
            if service.uuid == serviceUUID {
                peripheral.discoverCharacteristics(
                    [telemetryCharUUID, commandCharUUID, fileOpsCharUUID, fileTransferCharUUID],
                    for: service
                )
            }
        }
    }

    func peripheral(_ peripheral: CBPeripheral,
                   didDiscoverCharacteristicsFor service: CBService,
                   error: Error?) {
        guard let characteristics = service.characteristics else { return }
        for characteristic in characteristics {
            if characteristic.uuid == telemetryCharUUID {
                telemetryCharacteristic = characteristic
                peripheral.setNotifyValue(true, for: characteristic)
            } else if characteristic.uuid == commandCharUUID {
                commandCharacteristic = characteristic
                sendTimeSync()
            } else if characteristic.uuid == fileOpsCharUUID {
                fileOpsCharacteristic = characteristic
                peripheral.setNotifyValue(true, for: characteristic)
            } else if characteristic.uuid == fileTransferCharUUID {
                fileTransferCharacteristic = characteristic
                peripheral.setNotifyValue(true, for: characteristic)
            }
        }
        DispatchQueue.main.asyncAfter(deadline: .now() + 1.0) { [weak self] in self?.connectReadback() }
        // A board with an owner says nothing until it is asked again when its
        // hello was missed, and then drops the link.
        DispatchQueue.main.asyncAfter(deadline: .now() + 2.0) { [weak self] in
            guard let self, self.isConnected, self.ownerHello == nil, !self.hasReceivedTelemetry, self.unitID.isEmpty
            else { return }
            self.sendRawCommand(89)   // without a proof: say hello again
        }
    }

    private func connectReadback() {
        guard isLetIn else {
            owesReadback = true
            return
        }
        owesReadback = false
        requestConfig()
        // #390: re-assert the radio-focus pin after every (re)connect —
        // the BS keeps it in RAM only, so a BS reboot (which bounces
        // BLE) forgets it. The fleet seeded focusRocketID before
        // characteristics were up; this is the earliest safe write.
        if isBaseStation, let focus = focusRocketID { sendSetFocusRocket(focus) }
    }

    /// The board took none of what was sent before the proof.
    func startAfterProof() {
        sendTimeSync()
        phoneRegionSent = nil   // it goes out with the next report
        if owesReadback { connectReadback() }
    }

    func peripheral(_ peripheral: CBPeripheral, didReadRSSI RSSI: NSNumber, error: Error?) {
        guard error == nil else { return }
        let newRSSI = RSSI.intValue
        if connectedRSSI != newRSSI { connectedRSSI = newRSSI }
    }

    func peripheral(_ peripheral: CBPeripheral,
                   didUpdateNotificationStateFor characteristic: CBCharacteristic,
                   error: Error?) {
        if let error = error {
            print("Notification subscription error: \(error.localizedDescription)")
        }
    }

    func peripheralIsReady(toSendWriteWithoutResponse peripheral: CBPeripheral) {
        // Wake the OTA chunk pump if it parked on a full outgoing buffer.
        // sendOtaChunk uses writeWithoutResponse for throughput; this
        // delegate is iOS's signal that the buffer has drained.
        otaWriteGate.signal(.ready)
    }

    func peripheral(_ peripheral: CBPeripheral,
                   didWriteValueFor characteristic: CBCharacteristic,
                   error: Error?) {
        didWrite(to: characteristic, error: error)
    }

    /// Its own method: a test has no CBPeripheral to name.
    func didWrite(to characteristic: CBCharacteristic, error: Error?) {
        guard characteristic.uuid == commandCharUUID else { return }
        if let error {
            print("Command write failed: \(error.localizedDescription)")
        }
        commandWriteAnswered(failed: error != nil)
    }

    func peripheral(_ peripheral: CBPeripheral,
                   didUpdateValueFor characteristic: CBCharacteristic,
                   error: Error?) {
        if characteristic.uuid == telemetryCharUUID {
            parseTelemetryData(characteristic.value)
        } else if characteristic.uuid == fileOpsCharUUID {
            if let data = characteristic.value { handleFileOpsFrame(data) }
        } else if characteristic.uuid == fileTransferCharUUID {
            if let data = characteristic.value { handleFileChunk(data) }
        }
    }

    /// One file_ops notification. Its own method so tests can feed frames
    /// without a CBCharacteristic.
    func handleFileOpsFrame(_ data: Data) {
        // Multiple binary frame kinds + JSON share this characteristic;
        // disambiguate by the first byte.  JSON always starts with '{'
        // or '[' so the binary discriminators (0xAA scan, 0xCA mag-cal)
        // can never collide with it.
        switch data.first {
        case 0xAA: parseScanResult(data)
        case 0xCA: parseMagCalStatus(data)     // issue #96
        case 0xCB: parseSensorCalStatus(data)  // issue #132
        case 0xCC: parseRocketStorageStats(data)
        case 0xCD: parseBaseStationStorageStats(data)
        case 0xCE: parsePyroTestRefusal(data)  // pyro-test refusal
        case RestoredFlight.answerMarker: parseRestoredFlightAnswer(data)
        case 0xD0: parsePadCalStatus(data)     // pad calibration, #1600 phase 5
        case 0xD1: parseAccelCalStatus(data)   // accelerometer six-face calibration, #1629
        case 0xD2: parseSdrAlignStatus(data)   // the gnss-sdr-dev board's IMU mounting
        case 0xD5: parseRawNavStatus(data)     // how GNSS feeds the raw-GNSS filter, for the GNSS page
        case 0xD3: parseGnssSatReport(data)    // each satellite's C/N0, for the GNSS page
        case 0xD4: parseGnssSatReport(data)    // a raw receiver's L5 band, the same
        case 0xD6: parseStartRefusal(data)     // a simulation, ground test or servo test not started
        case OwnerHello.marker: hearOwnerHello(data)
        case 0x7B:                              // '{' → JSON object
            if let s = OTAStatusUpdate.parse(data) {
                otaStatus = s
            } else {
                parseFileList(data)
            }
        default:   parseFileList(data)         // '[' or anything else (file list arrays)
        }
    }

    // MARK: - Telemetry parsing

    /// A readback frame says this of the board: to the screens, which also show
    /// what was sent since, and to the settings sync, which goes by nothing
    /// else.
    private func noteReadback(_ change: (inout RocketConfig) -> Void) {
        var shown = rocketConfig ?? RocketConfig()
        change(&shown)
        rocketConfig = shown
        settingsLink.noteReport(change)
    }

    func parseTelemetryData(_ data: Data?) {
        guard let data = data else { return }

        // Config readback: "type":"config"
        if let dict = try? JSONSerialization.jsonObject(with: data) as? [String: Any],
           dict["type"] as? String == "config" {
            var cfg = RocketConfig()
            cfg.servoBias1 = Int16(dict["sb1"] as? Int ?? Int(cfg.servoBias1))
            cfg.servoHz    = Int16(dict["shz"] as? Int ?? Int(cfg.servoHz))
            cfg.servoMinUs = Int16(dict["smn"] as? Int ?? Int(cfg.servoMinUs))
            cfg.servoMaxUs = Int16(dict["smx"] as? Int ?? Int(cfg.servoMaxUs))
            cfg.pidKp     = parseFloat(dict["kp"]) ?? cfg.pidKp
            cfg.pidKi     = parseFloat(dict["ki"]) ?? cfg.pidKi
            cfg.pidKd     = parseFloat(dict["kd"]) ?? cfg.pidKd
            cfg.pidMinCmd = parseFloat(dict["pmn"]) ?? cfg.pidMinCmd
            cfg.pidMaxCmd = parseFloat(dict["pmx"]) ?? cfg.pidMaxCmd
            cfg.servoEnabled = dict["sen"] as? Bool ?? cfg.servoEnabled
            cfg.gainScheduleEnabled = dict["gs"] as? Bool ?? cfg.gainScheduleEnabled
            // #1708: whose copy each is; absent (an older out computer) = its own.
            cfg.servoEnabledFromFlightComputer = dict["sensrc"] as? String == "fc"
            cfg.gainScheduleFromFlightComputer = dict["gssrc"] as? String == "fc"
            cfg.useAngleControl = dict["ac"] as? Bool ?? cfg.useAngleControl
            cfg.rollDelayMs = UInt16(dict["rdly"] as? Int ?? Int(cfg.rollDelayMs))
            // "rmspd" is absent on firmware built before the speed gate: not
            // reported, and not 0 (off).
            if let rmspd = dict["rmspd"] as? Double { cfg.rollMinSpeedMps = Float(rmspd) }
            // #253: roll-control gain readback. The device reports sentinels
            // (rcap/kpang <= 0, iwind < 0) for "firmware default" — keep the
            // local value in that case rather than displaying the sentinel.
            if let rcap = parseFloat(dict["rcap"]), rcap > 0 {
                cfg.rateCapDps = rcap
                cfg.rollGainsReported = true
            }
            if let kpa = parseFloat(dict["kpang"]), kpa > 0 { cfg.kpAngle = kpa }
            if let iw = parseFloat(dict["iwind"]), iw >= 0 { cfg.integralSepThreshold = iw }
            cfg.flightStabilizationEnabled = dict["ge"] as? Bool ?? cfg.flightStabilizationEnabled
            // #1472: no provenance on this key — see CameraTypeSource.  Absent
            // (the mini has no camera) leaves the source nil: nothing claimed.
            if let camt = dict["camt"] as? Int {
                cfg.cameraType = UInt8(clamping: camt)
                cfg.cameraSource = .configFrame
            }
            if let irate = dict["irate"] as? Int, let hz = UInt16(exactly: irate) {
                cfg.imuRateHz = hz
            }
            if let irmax = dict["irmax"] as? Int, let hz = UInt16(exactly: irmax) {
                cfg.imuRateMaxHz = hz
            }
            // Only the two settings land: anything else reads as "not reported".
            if let glog = dict["glog"] as? Int, let s = UInt8(exactly: glog), s <= RocketProfile.gnssLogReduced {
                cfg.gnssLogSetting = s
            }
            // All four keys or none: anything missing, or a value the
            // firmware would refuse, reads as "not reported".
            if let k = dict["antk"] as? Int, let x = dict["antx"] as? Int,
               let y = dict["anty"] as? Int, let z = dict["antz"] as? Int {
                cfg.antennaOffset = AntennaOffset(known: k, xMm: x, yMm: y, zMm: z)
            }
            // Anything but "fc", absence included, is the out computer's copy.
            cfg.antennaOffsetFromFlightComputer = cfg.antennaOffset != nil && dict["antsrc"] as? String == "fc"
            cfg.loraFreqMHz = parseFloat(dict["lf"])
            cfg.loraSF = (dict["lsf"] as? Int).map { UInt8($0) }
            cfg.loraBwKHz = parseFloat(dict["lbw"])
            cfg.loraCR = (dict["lcr"] as? Int).map { UInt8($0) }
            cfg.loraTxPower = (dict["lpw"] as? Int).map { Int8($0) }
            cfg.loraHopDisabled = dict["lhd"] as? Bool   // #106 (nil if device doesn't report it)
            cfg.loraHopDwell = dict["lhdw"] as? Int      // #150 (0 = hopping unavailable)
            cfg.loraTxDisabled = dict["ltxd"] as? Bool   // nil if firmware predates "LoRa off"
            cfg.loraTxSlots = dict["lts"] as? Bool       // nil if firmware predates transmit slots
            // LoRa region. A base station sends its keys in this frame; a
            // rocket sends them in its own "config_region" frame right after
            // it (with them, a Mantis board's config frame would pass the BLE
            // notify limit). So a config frame without them keeps the region
            // the last config_region gave, as the pyro fields are kept.
            if Self.carriesLoraRegion(dict) {
                Self.decodeLoraRegion(dict, into: &cfg)
            } else if let existing = self.rocketConfig {
                Self.copyLoraRegion(from: existing, into: &cfg)
            }
            let frame = cfg
            noteReadback { existing in
                var cfg = frame
                cfg.pyro1Enabled = existing.pyro1Enabled
                cfg.pyro1TriggerMode = existing.pyro1TriggerMode
                cfg.pyro1TriggerValue = existing.pyro1TriggerValue
                cfg.pyro2Enabled = existing.pyro2Enabled
                cfg.pyro2TriggerMode = existing.pyro2TriggerMode
                cfg.pyro2TriggerValue = existing.pyro2TriggerValue
                cfg.pyro3Enabled = existing.pyro3Enabled
                cfg.pyro3TriggerMode = existing.pyro3TriggerMode
                cfg.pyro3TriggerValue = existing.pyro3TriggerValue
                cfg.pyro4Enabled = existing.pyro4Enabled
                cfg.pyro4TriggerMode = existing.pyro4TriggerMode
                cfg.pyro4TriggerValue = existing.pyro4TriggerValue
                cfg.pyro1MaxTiltDeg = existing.pyro1MaxTiltDeg
                cfg.pyro2MaxTiltDeg = existing.pyro2MaxTiltDeg
                cfg.pyro3MaxTiltDeg = existing.pyro3MaxTiltDeg
                cfg.pyro4MaxTiltDeg = existing.pyro4MaxTiltDeg
                cfg.pyro1MaxTiltEverDeg = existing.pyro1MaxTiltEverDeg
                cfg.pyro2MaxTiltEverDeg = existing.pyro2MaxTiltEverDeg
                cfg.pyro3MaxTiltEverDeg = existing.pyro3MaxTiltEverDeg
                cfg.pyro4MaxTiltEverDeg = existing.pyro4MaxTiltEverDeg
                cfg.pyro1AscentMinHeightM = existing.pyro1AscentMinHeightM
                cfg.pyro2AscentMinHeightM = existing.pyro2AscentMinHeightM
                cfg.pyro3AscentMinHeightM = existing.pyro3AscentMinHeightM
                cfg.pyro4AscentMinHeightM = existing.pyro4AscentMinHeightM
                cfg.pyro1AscentMinClimbMps = existing.pyro1AscentMinClimbMps
                cfg.pyro2AscentMinClimbMps = existing.pyro2AscentMinClimbMps
                cfg.pyro3AscentMinClimbMps = existing.pyro3AscentMinClimbMps
                cfg.pyro4AscentMinClimbMps = existing.pyro4AscentMinClimbMps
                cfg.pyro1UntilTiltDeg = existing.pyro1UntilTiltDeg
                cfg.pyro2UntilTiltDeg = existing.pyro2UntilTiltDeg
                cfg.pyro3UntilTiltDeg = existing.pyro3UntilTiltDeg
                cfg.pyro4UntilTiltDeg = existing.pyro4UntilTiltDeg
                cfg.pyro1UntilMaxDelayS = existing.pyro1UntilMaxDelayS
                cfg.pyro2UntilMaxDelayS = existing.pyro2UntilMaxDelayS
                cfg.pyro3UntilMaxDelayS = existing.pyro3UntilMaxDelayS
                cfg.pyro4UntilMaxDelayS = existing.pyro4UntilMaxDelayS
                cfg.pyroLimitsSource = existing.pyroLimitsSource
                cfg.pyroSource = existing.pyroSource                                  // #1231
                cfg.pyroStoredOnFlightComputer = existing.pyroStoredOnFlightComputer
                // #1472: once config_pyro has said where the camera type came
                // from, it owns the field — this frame's "camt" says nothing
                // about its source, and the config_pyro that follows it in the
                // same burst refreshes the value.
                if existing.cameraSource == .flightComputer
                    || existing.cameraSource == .outComputerCache {
                    cfg.cameraType = existing.cameraType
                    cfg.cameraSource = existing.cameraSource
                }
                // #915: the config report rides its own frames, so a `config`
                // rebuild must carry it over — same reason as the pyro fields
                // above. Without this a re-sent readback would reset the app
                // to "this rocket reports nothing" and put every group back
                // on the can't-verify list.
                cfg.servoExtras = existing.servoExtras
                cfg.flightStabilizationExtras = existing.flightStabilizationExtras
                cfg.flightStabilizationTilt = existing.flightStabilizationTilt
                cfg.rollWaypoints = existing.rollWaypoints
                cfg.imuOrientSetting = existing.imuOrientSetting
                cfg.batteryType = existing.batteryType   // "config_region"
                cfg.batteryTypeNeverSet = existing.batteryTypeNeverSet
                existing = cfg
            }
            settingsLink.noteMainReport()
            // The base station is on the new channel: the move is over.
            if let move = frequencyMove, ScanChannelPick.sameChannel(move.targetMHz, frame.loraFreqMHz) {
                frequencyMove = nil
            }
            turnTransmitSlotsOnIfOff()
            triggerAutoChannelSelectIfNeeded()
            return
        }

        // LoRa region readback: "type":"config_region", a rocket's region
        // keys in their own frame right after "config". Edits only the region
        // fields (lora-region-ble-protocol.md), and the battery type, which rides
        // in it.
        if let dict = try? JSONSerialization.jsonObject(with: data) as? [String: Any],
           dict["type"] as? String == "config_region" {
            var cfg = self.rocketConfig ?? RocketConfig()
            Self.decodeLoraRegion(dict, into: &cfg)
            self.rocketConfig = cfg
            // Only a setting this app knows, or -1 (nobody has set it): anything
            // else reads as "not reported".
            let bty = dict["bty"] as? Int
            let type = bty == -1 ? BatteryType.lipo : bty.flatMap(UInt8.init(exactly:)).flatMap(BatteryType.init)
            noteReadback {
                $0.batteryType = type?.rawValue
                $0.batteryTypeNeverSet = bty == -1
            }
            return
        }

        // Pyro config readback: "type":"config_pyro" (4 channels)
        if let dict = try? JSONSerialization.jsonObject(with: data) as? [String: Any],
           dict["type"] as? String == "config_pyro" {
            noteReadback { cfg in
                cfg.pyro1Enabled = dict["p1e"] as? Bool ?? cfg.pyro1Enabled
                cfg.pyro1TriggerMode = UInt8(dict["p1m"] as? Int ?? Int(cfg.pyro1TriggerMode))
                cfg.pyro1TriggerValue = parseFloat(dict["p1v"]) ?? cfg.pyro1TriggerValue
                cfg.pyro2Enabled = dict["p2e"] as? Bool ?? cfg.pyro2Enabled
                cfg.pyro2TriggerMode = UInt8(dict["p2m"] as? Int ?? Int(cfg.pyro2TriggerMode))
                cfg.pyro2TriggerValue = parseFloat(dict["p2v"]) ?? cfg.pyro2TriggerValue
                cfg.pyro3Enabled = dict["p3e"] as? Bool ?? cfg.pyro3Enabled
                cfg.pyro3TriggerMode = UInt8(dict["p3m"] as? Int ?? Int(cfg.pyro3TriggerMode))
                cfg.pyro3TriggerValue = parseFloat(dict["p3v"]) ?? cfg.pyro3TriggerValue
                cfg.pyro4Enabled = dict["p4e"] as? Bool ?? cfg.pyro4Enabled
                cfg.pyro4TriggerMode = UInt8(dict["p4m"] as? Int ?? Int(cfg.pyro4TriggerMode))
                cfg.pyro4TriggerValue = parseFloat(dict["p4v"]) ?? cfg.pyro4TriggerValue
                // Staging / air start: a channel in an ascent mode (p<n>m 2 or 3)
                // also carries its max tilt when it fires, "p<n>t" (whole
                // degrees), and its delay to 0.01 s.  A recovery channel has no
                // key, and neither does firmware from before the ascent modes:
                // the value already held stays (never reset to 0 or to a
                // default).  The other ascent limits ride config_pyro_lim, next;
                // this frame leaves them as they are.
                cfg.pyro1MaxTiltDeg = (dict["p1t"] as? Int).map { UInt8(clamping: $0) } ?? cfg.pyro1MaxTiltDeg
                cfg.pyro2MaxTiltDeg = (dict["p2t"] as? Int).map { UInt8(clamping: $0) } ?? cfg.pyro2MaxTiltDeg
                cfg.pyro3MaxTiltDeg = (dict["p3t"] as? Int).map { UInt8(clamping: $0) } ?? cfg.pyro3MaxTiltDeg
                cfg.pyro4MaxTiltDeg = (dict["p4t"] as? Int).map { UInt8(clamping: $0) } ?? cfg.pyro4MaxTiltDeg
                // #1231: where these came from.  No key = an OC that predates it,
                // which is NOT the same as the OC's cache: only "oc" positively
                // says the flight computer was not consulted.
                cfg.pyroSource = PyroConfigSource(rawValue: dict["src"] as? String ?? "") ?? .unknown
                cfg.pyroStoredOnFlightComputer =
                    cfg.pyroSource == .flightComputer ? (dict["fnv"] as? Bool) : nil
                // #1472: the camera type rides this frame with its OWN source key
                // (a v2 flight computer reports pyro but not camera).  Only a
                // frame that says where it came from may set it; an out computer
                // that predates the key leaves the `config` frame's value alone.
                if let camt = dict["camt"] as? Int,
                   let camSource = CameraTypeSource(wire: dict["camsrc"] as? String) {
                    cfg.cameraType = UInt8(clamping: camt)
                    cfg.cameraSource = camSource
                }
            }
            settingsLink.notePyroReport()
            return
        }

        // Staging / air start: the ascent limits past the tilt when it fires,
        // "type":"config_pyro_lim", sent by the out computer right after
        // config_pyro (config_pyro would outgrow some BLE links with them).
        // Per channel in an ascent mode only: the max tilt since launch,
        // "p<n>te" (whole degrees: the limit the rocket flies), the min height
        // above the pad, "p<n>h" (meters), and the min climb rate, "p<n>c"
        // (m/s), both one decimal; and delay until's predicted tilt,
        // "p<n>ut" (whole degrees, 0 = off), and max delay, "p<n>um"
        // (seconds, two decimals, meaning nothing while "p<n>ut" is 0).  Sent
        // only when a channel is in an ascent mode and the source ("src", as
        // config_pyro's) knows the limits; firmware from before them never
        // sends it (nor, from before delay until, the last two), and the
        // values stay not reported (nil).  A key absent keeps the value
        // already held, as config_pyro does.  Not telemetry: handled here and
        // returned.
        if let dict = try? JSONSerialization.jsonObject(with: data) as? [String: Any],
           dict["type"] as? String == "config_pyro_lim" {
            noteReadback { cfg in
                cfg.pyro1MaxTiltEverDeg = (dict["p1te"] as? Int).map { UInt8(clamping: $0) } ?? cfg.pyro1MaxTiltEverDeg
                cfg.pyro2MaxTiltEverDeg = (dict["p2te"] as? Int).map { UInt8(clamping: $0) } ?? cfg.pyro2MaxTiltEverDeg
                cfg.pyro3MaxTiltEverDeg = (dict["p3te"] as? Int).map { UInt8(clamping: $0) } ?? cfg.pyro3MaxTiltEverDeg
                cfg.pyro4MaxTiltEverDeg = (dict["p4te"] as? Int).map { UInt8(clamping: $0) } ?? cfg.pyro4MaxTiltEverDeg
                cfg.pyro1AscentMinHeightM = parseFloat(dict["p1h"]) ?? cfg.pyro1AscentMinHeightM
                cfg.pyro2AscentMinHeightM = parseFloat(dict["p2h"]) ?? cfg.pyro2AscentMinHeightM
                cfg.pyro3AscentMinHeightM = parseFloat(dict["p3h"]) ?? cfg.pyro3AscentMinHeightM
                cfg.pyro4AscentMinHeightM = parseFloat(dict["p4h"]) ?? cfg.pyro4AscentMinHeightM
                cfg.pyro1AscentMinClimbMps = parseFloat(dict["p1c"]) ?? cfg.pyro1AscentMinClimbMps
                cfg.pyro2AscentMinClimbMps = parseFloat(dict["p2c"]) ?? cfg.pyro2AscentMinClimbMps
                cfg.pyro3AscentMinClimbMps = parseFloat(dict["p3c"]) ?? cfg.pyro3AscentMinClimbMps
                cfg.pyro4AscentMinClimbMps = parseFloat(dict["p4c"]) ?? cfg.pyro4AscentMinClimbMps
                cfg.pyro1UntilTiltDeg = (dict["p1ut"] as? Int).map { UInt8(clamping: $0) } ?? cfg.pyro1UntilTiltDeg
                cfg.pyro2UntilTiltDeg = (dict["p2ut"] as? Int).map { UInt8(clamping: $0) } ?? cfg.pyro2UntilTiltDeg
                cfg.pyro3UntilTiltDeg = (dict["p3ut"] as? Int).map { UInt8(clamping: $0) } ?? cfg.pyro3UntilTiltDeg
                cfg.pyro4UntilTiltDeg = (dict["p4ut"] as? Int).map { UInt8(clamping: $0) } ?? cfg.pyro4UntilTiltDeg
                cfg.pyro1UntilMaxDelayS = parseFloat(dict["p1um"]) ?? cfg.pyro1UntilMaxDelayS
                cfg.pyro2UntilMaxDelayS = parseFloat(dict["p2um"]) ?? cfg.pyro2UntilMaxDelayS
                cfg.pyro3UntilMaxDelayS = parseFloat(dict["p3um"]) ?? cfg.pyro3UntilMaxDelayS
                cfg.pyro4UntilMaxDelayS = parseFloat(dict["p4um"]) ?? cfg.pyro4UntilMaxDelayS
                cfg.pyroLimitsSource = PyroConfigSource(rawValue: dict["src"] as? String ?? "") ?? .unknown
            }
            settingsLink.notePyroLimitsReport()
            return
        }

        // #915 config report, relayed by the OC from the FC's own state as
        // three small frames.  Everything here was previously invisible to
        // the app, which is why the settings screen could show a value the
        // rocket had never agreed to.  Defensive per the MTU-budget rule
        // (#282): every key individually optional, and a frame that arrives
        // malformed leaves the group nil (= "not reported") rather than
        // half-filled.  "snd" (piezo sounds, retired) may still be present
        // from out-computer firmware kept compatible with older apps; it is
        // deliberately not read.
        if let dict = try? JSONSerialization.jsonObject(with: data) as? [String: Any],
           dict["type"] as? String == "config_servo" {
            let az = (dict["faz"] as? [Any])?.compactMap { parseFloat($0) } ?? []
            if let b2 = dict["sb2"] as? Int, let b3 = dict["sb3"] as? Int,
               let b4 = dict["sb4"] as? Int,
               let fmn = parseFloat(dict["fmn"]), let fmx = parseFloat(dict["fmx"]),
               az.count == 4,
               let frv = dict["frv"] as? Int, let frrv = dict["frrv"] as? Int {
                let extras = RocketServoExtras(
                    bias2: Int16(clamping: b2), bias3: Int16(clamping: b3),
                    bias4: Int16(clamping: b4),
                    finMinDeg: fmn, finMaxDeg: fmx,
                    finAzimuths: az,
                    finReverseMask: UInt8(clamping: frv),
                    finRollReverseMask: UInt8(clamping: frrv))
                noteReadback { $0.servoExtras = extras }
            }
            return
        }

        if let dict = try? JSONSerialization.jsonObject(with: data) as? [String: Any],
           dict["type"] as? String == "config_guid" {
            if let ng = parseFloat(dict["gng"]), let ma = parseFloat(dict["gma"]),
               let af = parseFloat(dict["gaf"]), let mf = parseFloat(dict["gmf"]),
               let ms = parseFloat(dict["gms"]), let cd = dict["gcd"] as? Int,
               let tm = dict["gtm"] as? Int,
               let te = parseFloat(dict["gte"]), let tn = parseFloat(dict["gtn"]),
               let ta = parseFloat(dict["gta"]),
               let kp = parseFloat(dict["gkp"]), let kd = parseFloat(dict["gkd"]),
               let law = dict["glw"] as? Int {
                let extras = RocketFlightStabilizationExtras(
                    navGain: ng, maxAccel: ma, accelToFin: af, maxFinDeg: mf,
                    minSpeed: ms, coastDelayMs: UInt16(clamping: cd),
                    targetMode: UInt8(clamping: tm),
                    targetE: te, targetN: tn, targetAltM: ta,
                    kpPos: kp, kdVel: kd, flightStabilizationLaw: UInt8(clamping: law),
                    enabled: dict["gen"] as? Bool)
                noteReadback { $0.flightStabilizationExtras = extras }
            }
            return
        }

        // The flight stabilization tilt limits, in a frame of their own (config_guid is
        // already near the notify limit).  Sent only by firmware that has
        // them; both keys are required, and a malformed frame leaves the
        // group nil (= "not reported"), as above.  Firmware with the rate and
        // tilt terms sends all four with them; without all four, none.
        if let dict = try? JSONSerialization.jsonObject(with: data) as? [String: Any],
           dict["type"] as? String == "config_tilt" {
            if let b = parseFloat(dict["gtlb"]), let c = parseFloat(dict["gtlc"]) {
                var rateTilt: RocketFlightStabilizationRateTilt?
                if let fs = parseFloat(dict["gfs"]), let rd = parseFloat(dict["grd"]),
                   let bt = parseFloat(dict["gbt"]), let pl = parseFloat(dict["gpl"]) {
                    rateTilt = RocketFlightStabilizationRateTilt(gainFallSpeed: fs, rateDamp: rd,
                                                                 boostTilt: bt, finPulseDeg: pl)
                }
                noteReadback {
                    $0.flightStabilizationTilt = RocketFlightStabilizationTilt(boostDeg: b, coastDeg: c,
                                                                               rateTilt: rateTilt)
                }
            }
            return
        }

        if let dict = try? JSONSerialization.jsonObject(with: data) as? [String: Any],
           dict["type"] as? String == "config_roll" {
            // "n": 0 with an empty list is a real answer — this rocket is
            // flying rate-only — so an empty array must still set the value
            // rather than leaving it nil ("we don't know").
            if let n = dict["n"] as? Int, let raw = dict["wp"] as? [Any] {
                var wps: [ReportedRollWaypoint] = []
                for entry in raw.prefix(n) {
                    guard let pair = entry as? [Any], pair.count == 2,
                          let t = parseFloat(pair[0]), let a = parseFloat(pair[1])
                    else { continue }
                    wps.append(ReportedRollWaypoint(timeSeconds: t, angleDeg: a))
                }
                noteReadback { $0.rollWaypoints = wps }
            }
            return
        }

        // Identity readback: "type":"config_identity"
        if let dict = try? JSONSerialization.jsonObject(with: data) as? [String: Any],
           dict["type"] as? String == "config_identity" {
            if let uid = dict["uid"] as? String { unitID = uid }
            if let un = dict["un"] as? String { unitName = un }
            if let nid = dict["nid"] as? Int { networkID = UInt8(nid) }
            if let rid = dict["rid"] as? Int { rocketID = UInt8(rid) }
            if let dt = dict["dt"] as? String {
                deviceType = BLEDeviceType(rawValue: dt) ?? deviceType
                turnTransmitSlotsOnIfOff()   // its config came first, maybe before its type was known
            }
            if let fw = dict["fw"] as? String { firmwareVersion = fw }
            print("[CFG] Identity: uid=\(unitID) name=\(unitName) nid=\(networkID) rid=\(rocketID) type=\(deviceType.rawValue) fw=\(firmwareVersion)")
            // Fold the readback into the known-device registry and let it
            // push any edits queued while this device was offline.  The
            // firmware echoes a fresh config_identity after each identity-set
            // command, so pushed values confirm through this same path.
            fleet?.knownDevices.deviceDidReportIdentity(
                unitID: unitID, name: unitName, deviceType: deviceType,
                networkID: networkID, rocketID: rocketID,
                firmware: dict["fw"] as? String, pusher: self)
            // An fc_identity that beat this readback had no record to land in.
            if fcIdentityAwaitingRegistry { recordFlightComputerIdentity() }
            fleet?.takeOwnerStep(self)
            // #1629: a rocket's calibration is read once its role is known —
            // a base station has no sensors to calibrate and no handler.
            if !calibrationRequested && deviceType == .rocket {
                calibrationRequested = true
                requestCalibrationStatus()
            }
            return
        }

        // FC identity readback: "type":"fc_identity" — the Flight Computer's own
        // firmware version, relayed by the OUT computer over I2C (#8 Phase 4).
        // A separate small message so it stays well under the BLE notify MTU.
        if let dict = try? JSONSerialization.jsonObject(with: data) as? [String: Any],
           dict["type"] as? String == "fc_identity" {
            if let fcFw = dict["fc_fw"] as? String { fcFirmwareVersion = fcFw }
            // #773 step 2: what each BOARD says it is, from its own NVS, as
            // distinct from what its image was built for. An empty string is
            // "unprovisioned" and must stay nil rather than becoming "".
            fcBoardRev = (dict["fc_board"] as? String).flatMap { $0.isEmpty ? nil : $0 }
            ocBoardRev = (dict["oc_board"] as? String).flatMap { $0.isEmpty ? nil : $0 }
            // The receiver the FC found: "" is none (GNSS-absent), so it
            // clears; an OC that predates the key leaves the value alone.
            if let gnss = dict["fc_gnss"] as? String { fcGnss = gnss.isEmpty ? nil : gnss }
            // Absent is "does not say", and replaces what an earlier message
            // said: the flight computer behind the relay may have changed.
            ocImageConfirmed = (dict["oc_ok"] as? Int).map { $0 != 0 }
            fcImageConfirmed = (dict["fc_ok"] as? Int).map { $0 != 0 }
            print("[CFG] FC identity: fc_fw=\(fcFirmwareVersion) "
                  + "fc_board=\(fcBoardRev ?? "unprovisioned") "
                  + "oc_board=\(ocBoardRev ?? "unprovisioned") "
                  + "fc_gnss=\(fcGnss ?? "none")")
            recordFlightComputerIdentity()
            return
        }

        // Board→rocket mounting orientation: "type":"imu_orient" — which board
        // axis the FC has mapped to the rocket nose and how it decided
        // (default / manual / pad-gravity auto-detect). Re-sent whenever the
        // FC re-orients on the pad, so the display tracks the live mapping.
        // "set" is the user's setting (0xFF auto / manual code), a readback
        // value like the others. On its own it is no readback the screens could
        // show.
        if let dict = try? JSONSerialization.jsonObject(with: data) as? [String: Any],
           dict["type"] as? String == "imu_orient" {
            if let name = dict["name"] as? String { imuOrientationName = name }
            if let mode = dict["mode"] as? Int {
                imuOrientationMode = IMUOrientationMode(rawValue: mode) ?? .unknown
            }
            if let code = dict["code"] as? Int { imuOrientationCode = code }
            // Each message says whether it carries the rotation: an older out
            // computer's never does, and a stale one must not outlive a re-rack.
            if let q = dict["q"] as? [NSNumber], q.count == 4 {
                imuOrientationQuat = q.map(\.doubleValue)
            } else {
                imuOrientationQuat = nil
            }
            if let set = (dict["set"] as? Int).map({ UInt8(clamping: $0) }) {
                if rocketConfig != nil {
                    noteReadback { $0.imuOrientSetting = set }
                } else {
                    settingsLink.noteReport { $0.imuOrientSetting = set }
                }
            }
            print("[CFG] IMU orientation: \(imuOrientationName) (\(imuOrientationMode.label))")
            return
        }

        // Flight-stabilization-target echo: "type":"guid_target" (#435) — FC-authoritative
        // aim-point state (OutStatusQueryData v5 tail), relayed by the OC on
        // connect, on every processed cmd 28, and on any cmd-65 apply that
        // changes it. Live state, not part of rocketConfig: the Drift-Cast
        // send button gates its success on this echo, and the "Unit target"
        // row tracks it (e.g. a connect-time flight stabilization send visibly wiping a
        // previously sent Drift-Cast point back to "none / overhead").
        if let dict = try? JSONSerialization.jsonObject(with: data) as? [String: Any],
           let echo = FlightStabilizationTargetEcho(json: dict) {
            flightStabilizationTargetEcho = echo
            print("[CFG] Flight Stabilization target: seq=\(echo.seq) st=\(echo.status) rc=\(echo.lastRc) " +
                  String(format: "lat=%.6f lon=%.6f alt=%dm", echo.lat, echo.lon, echo.altM))
            return
        }

        // Regular telemetry
        do {
            var newTelemetry = try jsonDecoder.decode(TelemetryData.self, from: data)
            // #968: the wire carries only the LIVE apogee votes, which clear
            // below ~15 m AGL.  Latch the phase here, at the single decode
            // point, so every consumer downstream (announcer, predictor,
            // dashboard, relayed RemoteRockets) sees one consistent answer.
            self.applyPastApogeeLatch(&newTelemetry)

            // #377: power state (and the rest of the flags) are now confirmed —
            // the UI may trust telemetry.pwr_pin_on from here on. Guarded so we
            // don't republish on every frame.
            let isFirstFrame = !self.hasReceivedTelemetry
            if isFirstFrame {
                self.hasReceivedTelemetry = true
            }
            self.lastTelemetryAt = self.nowProvider()
            if self.isBaseStation {
                var watch = self.baseBattery
                watch.note(soc: newTelemetry.bs_soc, currentMa: newTelemetry.bs_current,
                           trimmed: newTelemetry.fields_trimmed)
                if watch != self.baseBattery { self.baseBattery = watch }
            }
            if self.sendsFile {
                self.framesSincePiece += 1
                if self.framesSincePiece == 2 { self.setSendsFile(false) }
            }
            self.refreshServoTestHold()
            // #1085: stamp a Tier 1 trim so the advisory can hold past it.
            // A tail-only trim ("tr":2) leaves it alone.
            if newTelemetry.tier1_trimmed {
                self.lastTier1TrimmedAt = self.lastTelemetryAt
            }

            // If telemetry has a source_rocket_id, it's relayed via base station
            // → route to RemoteRocket; only the FOCUSED rocket mirrors into
            // this device's own telemetry/announcer/fix latch (#390 — a
            // second rocket in range used to flip-flop all of them).
            if let rid = newTelemetry.source_rocket_id, rid > 0, isBaseStation {
                let bsID = peripheral?.identifier ?? UUID()
                let rocketID = UInt8(rid)
                noteOtherNetworks(newTelemetry)
                // This rocket's previous frame: the edge reference if voice
                // hands over to it on this one.
                var priorFrame: TelemetryData?
                if let existing = remoteRockets.first(where: { $0.rocketID == rocketID }) {
                    priorFrame = existing.telemetry
                    // The followed board's frame is published as this
                    // device's own (below).  Another board's changes only its
                    // RemoteRocket, and its checklist is read through the
                    // fleet, which republishes for its devices.
                    if rocketID != focusRocketID { objectWillChange.send() }
                    existing.updateTelemetry(newTelemetry, unitName: newTelemetry.source_unit_name)
                } else {
                    let remote = RemoteRocket(
                        baseStationDeviceID: bsID,
                        rocketID: rocketID,
                        unitName: newTelemetry.source_unit_name ?? ""
                    )
                    remote.telemetry = newTelemetry
                    // First sighting.  A stale re-push says how old its packet
                    // is, so the rocket was last heard that long ago, not now
                    // (#2157, T05-S1): a phone that connects while a rocket is
                    // silent showed it as just heard.
                    remote.lastSeen = newTelemetry.heardAt(now: Date())
                    remoteRockets.append(remote)
                    print("[BS] New remote rocket: rid=\(rocketID) name=\(remote.unitName)")
                    triggerAutoChannelSelectIfNeeded()
                }

                // #390: sticky first-heard focus. Never moves on its own after
                // this — the user switches it (or the fleet re-seeds it on
                // reconnect). This is what kills the last-heard recency race.
                if focusRocketID == nil {
                    focusRocketID = rocketID
                    focusPinGraceUntil = Date().addingTimeInterval(Self.focusPinGraceInterval)
                    fleet?.noteAutoFocus(baseStation: self, rocketID: rocketID)
                } else if let pinned = focusRocketID, pinned != rocketID,
                          Date() >= (focusPinGraceUntil ?? .distantPast),
                          !remoteRockets.contains(where: {
                              $0.rocketID == pinned &&
                              Date().timeIntervalSince($0.lastSeen) < pinStaleAfter(for: $0)
                          }),
                          // A rocket that has flown going quiet is a rocket on
                          // the ground out of range — the one the operator is
                          // walking to. Keep its section (lost, last fix) up
                          // rather than handing the screen to whoever is still
                          // on the pad; Follow moves it on purpose.
                          !(fleet?.flownRockets.contains(
                              RocketKey(networkID: networkID, rocketID: pinned)) ?? false) {
                    // SELF-HEAL a dangling pin. "Sticky" must not mean
                    // "unfalsifiable": the pin is latched once above, re-seeded
                    // from the in-memory fleet cache on every reconnect
                    // (BLEFleet.adopt), and re-pushed to the BS as cmd 45 on
                    // every reconnect — and that push sets focus_rid_pinned,
                    // which DISABLES the BS's own 30 s auto-fallback. So a pin
                    // naming a rocket that is no longer on the air wedged the
                    // app onto the relay branch (no Signal card, no arrow, no
                    // bars) with nothing left to recover it. Seen on the bench
                    // 2026-08-03: strip showed "Rocket 1" while the section
                    // header resolved the rocket actually being heard.
                    //
                    // Both guards are load-bearing. The grace window stops a
                    // rocket that has merely not transmitted since reconnect
                    // from losing focus to whoever speaks first — without it
                    // this fires immediately after adopt(), when the roster is
                    // still empty, and steals focus every single reconnect. The
                    // lastSeen test (not mere roster membership) stops a stale
                    // roster entry from propping up a pin for a rocket that has
                    // been off the air for minutes.
                    print("[BS] focus pin rid=\(pinned) is stale — re-latching to rid=\(rocketID)")
                    focusPinGraceUntil = Date().addingTimeInterval(Self.focusPinGraceInterval)
                    // setFocus, NOT noteAutoFocus. noteAutoFocus only writes the
                    // fleet cache when it is still nil, so healing through it
                    // would fix this device and leave the STALE rid in bsFocus —
                    // which BLEFleet.adopt re-seeds on the very next reconnect,
                    // resurrecting the wedge. setFocus overwrites the cache and
                    // also re-mirrors telemetry, re-points the latched fix, and
                    // pushes cmd 45 so the BS stops relaying under the pin we
                    // just abandoned (its own fallback is disabled while pinned).
                    fleet?.setFocus(baseStation: self, rocketID: rocketID)
                }

                // Record the fix for EVERY relayed rocket (map/roster read the
                // fleet cache), keyed by (networkID, rocketID) — rocket IDs
                // are only unique per network (#390 two-pair support). The BS
                // only forwards packets matching its own network id, so its
                // networkID is the right scope for its relayed rockets.
                let relayKey = RocketKey(networkID: networkID, rocketID: rocketID)
                let fix = fleet?.recordRocketFix(from: newTelemetry, key: relayKey)
                fleet?.noteRocketFrame(newTelemetry, key: relayKey, from: self)

                if rocketID == focusRocketID {
                    self.updateSimBannerLatch(newTelemetry)
                    self.telemetry = newTelemetry
                    self.refreshRelayOrders()
                    // Mirror the latched fix (#140).  Only assign when the
                    // cache returns a non-nil value so a GPS-less packet
                    // can't blank the marker.
                    if let fix { self.lastValidRocketFix = fix }
                }
                // The relayed JSON carries the full rocket state (st/aapo/
                // lnch/land/mspd/palt — see TR_BLE_To_APP.cpp).  Without this
                // voice callouts only fire when paired directly to the rocket,
                // never during a real flight (#138).  One rocket only — two
                // interleaved flights' callouts are noise (#390) — and that
                // rocket is the one on screen, which is usually but not always
                // the focused one (VoiceRocketPolicy).
                if let announcer = self.flightAnnouncer, rocketID == self.voiceRocketID {
                    if let following = self.voiceStreamRocketID ?? announcer.streamRocketID, following != rocketID {
                        print("[VOICE] callouts move from rocket \(following) to rocket \(rocketID)")
                        announcer.followStream(baseline: priorFrame)
                    }
                    self.voiceStreamRocketID = rocketID
                    announcer.streamRocketID = rocketID
                    announcer.processTelemetry(newTelemetry)
                }
                return
            }

            self.noteOtherNetworks(newTelemetry)
            self.updateSimBannerLatch(newTelemetry)
            // Before the frame is published: what the settings sync waits for
            // goes by every frame, and the publish asks it to run.
            self.settingsLink.noteTelemetry(newTelemetry, downloading: self.isBusyWithFile, at: self.nowProvider())
            let before = isFirstFrame ? nil : self.telemetry
            self.telemetry = newTelemetry
            // #159: the rocket has finished flushing and powered on — drop the
            // Power On button's busy state.  Guarded so we don't republish on
            // every frame while already powered on.
            if newTelemetry.pwr_pin_on && self.poweringOn {
                self.clearPoweringOn()
            }
            if self.powerOff.isOpen {
                self.powerOff.frame(newTelemetry, transferring: self.isBusyWithFile, at: self.nowProvider())
            }
            // #1629: the flight computer answers the calibration reads; with
            // its rail off at connect they may never have reached it. Ask
            // again when it comes up, if anything is still unanswered.
            if newTelemetry.pwr_pin_on && !self.lastRailOn && self.calibrationRequested {
                let c = self.calibration
                if c.mag == nil || c.accel == nil || c.gyro == nil { self.requestCalibrationStatus() }
            }
            self.lastRailOn = newTelemetry.pwr_pin_on
            // Direct rocket connection — use this device's own rocketID
            // (relayed-telemetry path above uses source_rocket_id instead).
            // Skip when rocketID is unset so a BS-self packet (which falls
            // through to here without a source_rocket_id) doesn't nil out
            // a fix this device just mirrored from a relay packet.
            if self.rocketID > 0 {
                let key = RocketKey(networkID: networkID, rocketID: rocketID)
                if let fix = fleet?.recordRocketFix(from: newTelemetry, key: key) {
                    self.lastValidRocketFix = fix
                }
                fleet?.noteRocketFrame(newTelemetry, key: key, from: self)
            }
            if isBaseStation {
                self.flightAnnouncer?.processTelemetry(newTelemetry)
            } else {
                callOutSimulatedFlight(newTelemetry, after: before)
            }
        } catch {
            print("Failed to parse telemetry: \(error)")
            if let jsonString = String(data: data, encoding: .utf8) {
                print("Raw JSON: \(jsonString)")
            }
        }
    }

    /// Over a rocket's own link only a simulated flight is called out: it never
    /// leaves the bench, where a real one leaves Bluetooth range at launch
    /// (`BLEFleet.voiceDevice`). Every other frame is kept from the announcer,
    /// which may still be in the middle of a flight that a base station hears.
    ///
    /// `before` is this link's frame before, nil on the first. The first frame
    /// after the simulation goes too: it ends what was still to be said.
    private func callOutSimulatedFlight(_ frame: TelemetryData, after before: TelemetryData?) {
        let wasSimulated = before?.sim_active == true
        guard let announcer = flightAnnouncer, frame.sim_active || wasSimulated else { return }
        let goesOn = before == nil || wasSimulated
        if !goesOn || (voiceStreamRocketID ?? announcer.streamRocketID) != rocketID {
            announcer.followStream(baseline: before)
        }
        voiceStreamRocketID = rocketID
        announcer.streamRocketID = rocketID
        announcer.processTelemetry(frame)
    }

    /// Set while an fc_identity has arrived before the config_identity that
    /// names this board's record.
    private var fcIdentityAwaitingRegistry = false

    /// Keep the registry's firmware/board copy current, so a section for this
    /// rocket heard later through a base station can still name them.
    private func recordFlightComputerIdentity() {
        guard !unitID.isEmpty else {
            fcIdentityAwaitingRegistry = true
            return
        }
        fcIdentityAwaitingRegistry = false
        fleet?.knownDevices.deviceDidReportFlightComputer(
            unitID: unitID, fcFirmware: fcFirmwareVersion,
            fcBoard: fcBoardRev, ocBoard: ocBoardRev)
    }

    private func parseFloat(_ value: Any?) -> Float? {
        if let d = value as? Double { return Float(d) }
        if let i = value as? Int { return Float(i) }
        if let s = value as? String { return Float(s) }
        return nil
    }

    /// Parse the base-station scan-result binary blob.
    /// Format: [0xAA][start_mhz f32][step_khz f32][n u8][rssi i8 × n]
    /// Floats live at unaligned offsets (1 and 5), so we use `loadUnaligned`
    /// — plain `load` there is undefined behaviour and was silently failing.
    /// We copy into a `[UInt8]` first so indexing is always zero-based, which
    /// avoids the `Data` slice-startIndex footgun if CoreBluetooth ever hands
    /// us a sliced buffer.
    /// Parse a magnetometer hard-iron cal status frame (issue #96).
    /// Format: [0xCA][22-byte MagCalStatusData LE].  The FC sends one
    /// frame on every state transition (SAMPLING entry, REVIEW entry,
    /// APPLIED, ABORTED) plus a 5 Hz heartbeat in SAMPLING — so the iOS
    /// UI can update progress smoothly without polling.
    private func parseMagCalStatus(_ data: Data) {
        let bytes = [UInt8](data)
        guard bytes.count >= 23, bytes[0] == 0xCA else {
            print("[MAGCAL] malformed status (\(bytes.count) bytes)")
            return
        }
        let payload = Array(bytes[1..<bytes.count])
        guard let status = MagCalStatus.decode(payload) else {
            print("[MAGCAL] decode failed (payload=\(payload.count) bytes)")
            return
        }
        magCalStatus = status
        noteMagCalStatus(status)
    }

    private func parseSensorCalStatus(_ data: Data) {
        let bytes = [UInt8](data)
        guard bytes.count >= 20, bytes[0] == 0xCB else {
            print("[SENSORCAL] malformed status (\(bytes.count) bytes)")
            return
        }
        let payload = Array(bytes[1..<bytes.count])
        guard let status = SensorCalStatus.decode(payload) else {
            print("[SENSORCAL] decode failed (payload=\(payload.count) bytes)")
            return
        }
        sensorCalStatus = status
        foldCalibration(BoardCalibration(gyro: status.valid))
    }

    /// 0xD0 — pad calibration status (#1600 phase 5): [0xD0][40-byte
    /// PadCalStatusData]. A short frame is dropped whole: every field matters
    /// to someone deciding whether the rocket is ready.
    /// 0xD5 — how GNSS feeds the raw-GNSS filter: [0xD5][20-byte RawNavStatusData].
    private func parseRawNavStatus(_ data: Data) {
        let bytes = [UInt8](data)
        guard bytes.count >= 1 + RawNavStatus.payloadLength, bytes[0] == RawNavStatus.marker,
              let status = RawNavStatus.decode(Array(bytes[1...])) else {
            print("[RAWNAV] malformed status (\(bytes.count) bytes)")
            return
        }
        rawNavStatus = status
    }

    private func parsePadCalStatus(_ data: Data) {
        let bytes = [UInt8](data)
        guard bytes.count >= 1 + PadCalStatus.payloadLength, bytes[0] == 0xD0,
              let status = PadCalStatus.decode(Array(bytes[1...])) else {
            print("[PADCAL] malformed status (\(bytes.count) bytes)")
            return
        }
        let firstOfConnection = padCalStatus == nil
        padCalStatus = status
        offerIonosphere(rocketDay: Int(status.ionoGpsDay), firstOfConnection: firstOfConnection)
    }

    /// 0xD1 — accelerometer calibration status (#1629): [0xD1][40-byte
    /// AccelCalStatusData], and the 74-byte AccelCalHighGStatus after it from
    /// a flight computer that sends the high-g. A short frame is dropped whole.
    private func parseAccelCalStatus(_ data: Data) {
        let bytes = [UInt8](data)
        guard bytes.count >= 1 + AccelCalStatus.payloadLength, bytes[0] == 0xD1,
              let status = AccelCalStatus.decode(Array(bytes[1...])) else {
            print("[ACCCAL] malformed status (\(bytes.count) bytes)")
            return
        }
        accelCalStatus = status
        accelCalFrames.send(status)
        foldCalibration(BoardCalibration(accel: status.isStored, highGAligned: status.highG?.isStored))
    }

    /// 0xD2 — the gnss-sdr-dev board's IMU mounting, as the flight computer
    /// relays it: [0xD2][107-byte SdrAlignStatusData]. A short frame is
    /// dropped whole.
    private func parseSdrAlignStatus(_ data: Data) {
        let bytes = [UInt8](data)
        guard bytes.count >= 1 + SdrAlignStatus.payloadLength, bytes[0] == 0xD2,
              let status = SdrAlignStatus.decode(Array(bytes[1...])) else {
            print("[SDRALIGN] malformed status (\(bytes.count) bytes)")
            return
        }
        sdrAlignStatus = status
        sdrAlignFrames.send(status)
    }

    /// 0xD3 — the flight computer's per-satellite record (GnssSatReport).
    func parseGnssSatReport(_ data: Data, at t: TimeInterval = Date().timeIntervalSince1970) {
        let bytes = [UInt8](data)
        guard bytes.count >= 1 + GnssSatReport.headerLength,
              bytes[0] == GnssSatReport.marker || bytes[0] == GnssSatReport.l5Marker,
              let report = GnssSatReport.decode(Array(bytes[1...])) else {
            print("[GNSSSAT] malformed record (\(bytes.count) bytes)")
            return
        }
        if bytes[0] == GnssSatReport.l5Marker {
            gnssSignalsL5.add(report, at: t)
        } else {
            gnssSignals.add(report, at: t)
        }
    }

    /// 0xCE — pyro-test refusal (OC sendPyroTestRefusal).
    /// Frame: [0]=0xCE [1]=refused BLE cmd (35 cont / 36 fire) [2]=channel
    /// [3]=reason (see PyroTestRefusal).
    private func parsePyroTestRefusal(_ data: Data) {
        let bytes = [UInt8](data)
        guard bytes.count >= 4, bytes[0] == 0xCE else {
            print("[PYRO] malformed refusal frame (\(bytes.count) bytes)")
            return
        }
        let refusal = PyroTestRefusal(cmd: bytes[1], channel: bytes[2],
                                      reason: bytes[3], at: Date())
        // A refused continuity test gets no reading back — close the TESTING
        // window now instead of letting the spinner run out its 2.5 s
        // implying a round trip happened.
        if refusal.cmd == 35 {
            contTestPendingUntil.removeValue(forKey: refusal.channel)
            contTestRefusal = refusal
        } else {
            pyroTestRefusal = refusal
        }
        print("[PYRO] cmd \(refusal.cmd) CH\(refusal.channel) refused by OC (reason \(refusal.reason))")
    }

    /// 0xD6 — a test that was not started (OC sendStartRefusal).
    /// Frame: [0]=0xD6 [1]=the BLE cmd of its start [2]=reason (see StartRefusal).
    private func parseStartRefusal(_ data: Data) {
        let bytes = [UInt8](data)
        // #2157, GAP-U18: the base station answers a scan it does not start
        // the same way. The page stops waiting and says why.
        if bytes.count >= 3, bytes[0] == 0xD6, bytes[1] == ScanStart.command {
            scanGeneration += 1          // the wait for a result is over
            isScanning = false
            scanProblem = ScanStart.refused(reason: bytes[2])
            print("[SCAN] refused by the base station (reason \(bytes[2]))")
            return
        }
        guard bytes.count >= 3, bytes[0] == 0xD6,
              let test = StartRefusal.Test(rawValue: bytes[1]) else {
            print("[TEST] unknown start refusal (\(bytes.count) bytes)")
            return
        }
        // Its banner went up with the tap, and nothing is running. A simulation
        // from before that is still flying keeps SIM MODE up by its telemetry.
        switch test {
        case .simulation: clearSimBanner()
        case .groundTest: groundTestActive = false
        case .servoTest:  break
        }
        startRefusal = StartRefusal(test: test, reason: bytes[2])
        print("[TEST] cmd \(bytes[1]) refused by OC (reason \(bytes[2]))")
    }

    private func parseRocketStorageStats(_ data: Data) {
        let bytes = [UInt8](data)
        guard bytes.count >= 15, bytes[0] == 0xCC,
              let stats = RocketStorageStats.decode(Array(bytes[1...])) else { return }
        rocketStorage = stats
    }

    private func parseBaseStationStorageStats(_ data: Data) {
        let bytes = [UInt8](data)
        guard bytes.count >= 27, bytes[0] == 0xCD,
              let stats = BaseStationStorageStats.decode(Array(bytes[1...])) else { return }
        bsStorage = stats
    }

    private func parseScanResult(_ data: Data) {
        print("[SCAN] parseScanResult: \(data.count) bytes, first=\(data.first.map { String(format: "0x%02X", $0) } ?? "nil")")
        let bytes = [UInt8](data)
        guard bytes.count >= 10, bytes[0] == 0xAA else {
            print("[SCAN] Malformed scan result (len=\(bytes.count))")
            isScanning = false
            scanProblem = ScanStart.noResult
            return
        }
        let start: Float = bytes.withUnsafeBufferPointer {
            UnsafeRawBufferPointer($0).loadUnaligned(fromByteOffset: 1, as: Float.self)
        }
        let stepKHz: Float = bytes.withUnsafeBufferPointer {
            UnsafeRawBufferPointer($0).loadUnaligned(fromByteOffset: 5, as: Float.self)
        }
        let n = Int(bytes[9])
        guard bytes.count >= 10 + n else {
            print("[SCAN] Truncated scan result: need \(10 + n) bytes, got \(bytes.count)")
            isScanning = false
            scanProblem = ScanStart.noResult
            return
        }
        var samples: [FrequencyScanSample] = []
        samples.reserveCapacity(n)
        for i in 0..<n {
            let rssi = Int8(bitPattern: bytes[10 + i])
            let freq = start + (stepKHz * Float(i)) / 1000.0
            samples.append(FrequencyScanSample(freqMHz: freq, rssiDbm: Int(rssi)))
        }
        scanSamples = samples
        isScanning = false
        scanProblem = nil
        print("[SCAN] Parsed \(n) samples, start=\(start) MHz step=\(stepKHz) kHz")

        // If this scan was kicked off by the automatic first-time-connection
        // flow, apply the quietest channel now.  User-initiated scans leave
        // pendingAutoApply false, so the chart just sits there for review.
        if pendingAutoApply {
            pendingAutoApply = false
            // Same pick the Frequency Scan screen recommends: the quietest
            // channel whose bandwidth fits inside 902-928 MHz.
            if let bw = rocketConfig?.loraBwKHz,
               let quiet = ScanChannelPick.recommended(samples, bwKHz: bw,
                                                       region: rocketConfig?.loraRegion ?? 0) {
                print("[FREQ] Auto-applying quietest channel: \(quiet.freqMHz) MHz (\(quiet.rssiDbm) dBm)")
                // #1096: latch the flag only when the apply actually lands, so
                // FrequencyScanView's "a quiet channel was auto-selected" banner
                // tells the truth. Dormant today: triggerAutoChannelSelectIfNeeded
                // is a deliberate no-op since #136 and pendingAutoApply is never
                // set true, so this branch does not run yet. Wiring it here (rather
                // than deleting the flag) completes the scaffold the maintainer kept
                // for #150, so the banner is correct the moment #150 re-enables the
                // scan-and-move flow.
                if autoApplyFrequency(quiet.freqMHz) {
                    hasAutoSelectedChannel = true
                }
            }
        }
    }

    private func parseFileList(_ data: Data?) {
        guard let data = data else { return }
        do {
            let fileList = try jsonDecoder.decode([FileInfo].self, from: data)
            self.files = fileList
            // #1144: against what the device SERVES, not only what we asked for.
            self.largestFileListPage = max(self.largestFileListPage, fileList.count)
            self.hasMoreFiles = FileListPaging.hasMore(
                count: fileList.count, fullPage: self.observedFileListPageSize)
        } catch {
            print("Failed to parse file list: \(error)")
        }
    }
}

// MARK: - Pyro continuity as one frame reports it

extension TelemetryData {
    /// One channel's continuity as THIS frame reports it, on a direct link or
    /// through a base station.  Whether the frame is current is the caller's
    /// to decide: `BLEDevice.pyroContinuity(channel:)` adds the link's
    /// freshness for the pyro cards, and the pre-flight checklist judges only
    /// live frames (`PreflightChecklist.autoStatus`).  Never `.noData`.
    func pyroContinuity(channel: Int, viaRelay: Bool) -> BLEDevice.PyroContinuity {
        if viaRelay {
            if let measured = pyroMeasuredContinuity(channel: channel) {
                switch measured {
                case .ok:  return .present
                case .bad: return .open
                default:   return .untested      // .na here = not tested yet
                }
            }
            // Older rocket firmware: only the config-gated bits exist. An
            // unconfigured channel (.na) is unknowable on this path, and
            // .degraded means configured-but-untested — both are "untested",
            // NOT an open circuit.
            switch pyroHealth(channel: channel) {
            case .ok:  return .present
            case .bad: return .open
            default:   return .untested
            }
        }
        // Direct link: prefer the measured scorecard bits when present, since
        // they distinguish untested from open; the raw cont bit cannot.
        if let measured = pyroMeasuredContinuity(channel: channel) {
            switch measured {
            case .ok:  return .present
            case .bad: return .open
            default:   return .untested
            }
        }
        // The raw "ps" cont bit can only ever prove PRESENCE, never an open.
        // The FC sets it as `cont_known[i] && cont_state[i]`
        // (flight_computer/main.cpp), so a SET bit is unambiguous — measured,
        // and continuous — while a CLEAR bit conflates "never measured" with
        // "measured open". Red is reserved for a measurement, so a clear bit
        // is .untested and a measured open can only come from the scorecard's
        // SH_PYRO_MEAS = BAD above.
        //
        // Found on the bench 2026-08-22, and it is the state every session
        // STARTS in: before any continuity test, all four SH_PYRO_MEAS fields
        // read NA, so pyroMeasuredContinuity returns nil for every channel and
        // execution reaches here. The live board reported
        // sensor_health = 1092981 with a clear cont bit, and all four channels
        // rendered a confident red "NO CONT". #828 fixed that at the view
        // layer and #831 fixed the powered-off case, but both missed this one:
        // their tests always had at least one channel measured, which is what
        // makes pyroMeasuredContinuity return non-nil.
        return pyroCont(channel: channel) ? .present : .untested
    }
}
