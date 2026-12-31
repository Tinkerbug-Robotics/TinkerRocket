//
//  BLEFleetOwner.swift
//  TinkerRocketApp
//
//  The owner code on a connection (docs/plans/2157-owner-code.md). A board with
//  an owner says so first and takes nothing but a proof (or, just after its
//  battery was reconnected, a new owner) until it knows this phone has the code.
//  A board without one, or with older firmware, connects as it always did.
//  Android twin: the owner part of DeviceSession.kt and FleetManager.kt.
//

import Foundation

/// A board that wants a code this phone does not have.
struct OwnerCodeRequest: Identifiable, Equatable {
    /// The link, or a new one when no board is meant.
    let id: UUID
    let name: String
    /// nil: not known.
    let isBaseStation: Bool?
    /// The scan label of its code, when its broadcast was seen.
    let label: String?
    /// The code on this phone was tried, and did not open it.
    var changed = false
}

/// What a tap about owner codes opens, over whatever is on screen.
enum OwnerNotice: Equatable {
    case newCode
    case notSaved
}

/// What there is to say or ask about them that nobody tapped for: a line on the
/// page (`OwnerLines`).
enum OwnerLine: Equatable {
    case askToProtect
    /// The app made the code, for the user's first board.
    case newCode
    case notSaved
    case damaged(board: String, givenAgain: Bool)
}

extension BLEDevice {
    /// Whether the board answers this phone. False from a hello that wants a
    /// proof until one that says the phone is in.
    var isLetIn: Bool { ownerHello.map { !$0.hasOwner || $0.isOpen } ?? true }

    func hearOwnerHello(_ frame: Data) {
        guard let hello = OwnerHello(frame) else { return }
        let wasIn = isLetIn
        ownerHello = hello
        ownerChangePending = false
        if let given = ownerGiven {
            if isLetIn && hello.hasOwner { ownerEntry = given }
            ownerGiven = nil
        }
        if !hello.hasOwner { ownerEntry = nil }
        if !isLetIn {
            fleet?.boardWantsCode(self, hello)
        } else {
            if !wasIn { startAfterProof() }
            fleet?.boardLetIn(self, hello)
        }
    }

    // The commands the board takes about its owner. As numbers, which
    // tools/check_ble_command_ids.py compares with the Android app's.

    func prove(_ entry: OwnerEntry, for hello: OwnerHello) {
        ownerEntry = entry
        sendRawCommand(89, payload: entry.key.proof(for: hello.nonce))
    }

    func giveOwner(_ entry: OwnerEntry) {
        ownerGiven = entry
        ownerChangePending = true
        sendRawCommand(90, payload: entry.key.bytes)
    }

    func sendRemoveOwner() {
        ownerChangePending = true
        sendRawCommand(91)
    }

    func sendRadioMark(_ mark: Data) {
        ownerChangePending = true
        sendRawCommand(92, payload: mark)
    }
}

extension BLEFleet {

    // MARK: - Getting in

    /// The board has an owner, and does not answer this phone yet.
    func boardWantsCode(_ device: BLEDevice, _ hello: OwnerHello) {
        guard let id = device.peripheralID else { return }
        if takingBack == id {
            guard hello.takeBackSeconds > 0 else {
                takingBack = nil
                takeBackTooLate = true
                return leave(device, link: id)
            }
            let isNew = owners.own == nil
            guard let own = owners.protect() else {
                takingBack = nil
                ownerNotice = .notSaved
                return leave(device, link: id)
            }
            if isNew { ownerNotice = .newCode }
            return device.giveOwner(own)
        }
        // Its broadcast says whose code it has. Not seen, or without an owner
        // when it was: the user's own is the likely one.
        let label = owners.label(ofLink: id) ?? ""
        if let entry = label.isEmpty ? owners.own : owners.entry(label: label) {
            device.prove(entry, for: hello)
        } else {
            askForCode(device, link: id, changed: false)
            leave(device, link: id)
        }
    }

    /// The board answers this phone.
    func boardLetIn(_ device: BLEDevice, _ hello: OwnerHello) {
        if let id = device.peripheralID, codeNeeded?.id == id { codeNeeded = nil }
        if let id = device.peripheralID {
            wrongCodes[id] = nil
            if takingBack == id { takingBack = nil }
            if hello.hasOwner, let entry = device.ownerEntry { owners.noteLink(id, label: entry.label) }
            if !hello.hasOwner { owners.noteLink(id, label: nil) }
        }
        takeOwnerStep(device)
    }

    /// The link of a board that had been sent a proof ended before it let the
    /// phone in: true when that says the code is wrong. A weak link can end it,
    /// too, and a base station must be looked for again in flight, so a code that
    /// is the board's by its broadcast is wrong only the second time.
    func proofFailed(_ device: BLEDevice?, link id: UUID) -> Bool {
        if takeBackEnded(id) { return true }
        guard let device, !device.isLetIn, let entry = device.ownerEntry else { return false }
        wrongCodes[id, default: 0] += 1
        guard owners.label(ofLink: id) != entry.label || wrongCodes[id, default: 0] >= 2 else { return false }
        wrongCodes[id] = nil
        askForCode(device, link: id, changed: true)
        return true
    }

    /// A board of a scan list that needs a code was tapped. The page for it is
    /// the dashboard's (BoardPrompts), not the list's: the list goes away when
    /// the board connects, or the scan stops, and would take the page with it,
    /// "Make It Mine" too.
    func askForCode(_ request: OwnerCodeRequest) {
        stopScanning()
        if codeNeeded?.id == request.id { codeNeeded = nil }
        codeRequest = request
    }

    private func askForCode(_ device: BLEDevice, link id: UUID, changed: Bool) {
        let label = owners.label(ofLink: id).flatMap { $0.isEmpty ? nil : $0 }
        codeNeeded = OwnerCodeRequest(id: id, name: device.connectedDeviceName,
                                      isBaseStation: device.deviceType == .unknown ? nil : device.isBaseStation,
                                      // The one the code failed on is no help to check the next.
                                      label: changed ? nil : label, changed: changed)
    }

    private func leave(_ device: BLEDevice, link id: UUID) {
        userInitiatedDisconnects.mark(id)
        cancelLink(device)
    }

    // MARK: - The owner of a board that lets this phone in

    /// The next thing to do about it, if any. Asked again at each hello, at the
    /// board's identity, and when the user's codes change.
    func takeOwnerStep(_ device: BLEDevice) {
        guard device.isConnected, device.isLetIn, !device.unitID.isEmpty, !isVirtualRocket(device) else { return }
        guard let hello = device.ownerHello else {
            return owners.note(BoardOwner(state: .oldFirmware), for: device.unitID)
        }
        let last = owners.boards[device.unitID]
        owners.note(BoardOwner(state: hello.hasOwner ? .code : .noOwner, label: device.ownerEntry?.label,
                               mark: hello.hasOtherMark ? last?.mark : nil), for: device.unitID)
        if hello.wasDamaged && !device.saidDamaged {
            device.saidDamaged = true
            ownerLine = .damaged(board: knownDevices.boardName(device.unitID), givenAgain: owners.mode == .on)
        }
        // The board refuses a change in flight.
        guard !device.ownerChangePending, !isInFlight(device) else { return }

        let step = OwnerRules.next(situation(of: device, hello, lastMark: last?.mark))
        guard step != .nothing, !device.ownerAsked.contains(step) else { return }
        device.ownerAsked.append(step)
        switch step {
        case .nothing: break
        case .makeCode:
            if let made = owners.makeOwn() {
                ownerLine = .newCode
                device.giveOwner(made)
            } else {
                ownerLine = .notSaved
            }
        case .askToProtect:
            if ownerLine == nil { ownerLine = .askToProtect }
        case .giveCode:
            if let own = owners.own {
                device.giveOwner(own)
            } else {
                // The code is gone from this phone (deleted in the Keychain, or
                // on another phone of the user's): ask, as at the start.
                owners.setMode(.undecided)
                if ownerLine == nil { ownerLine = .askToProtect }
            }
        case .removeOwner:
            device.sendRemoveOwner()
        case .setMark(let mark):
            owners.note(BoardOwner(state: .code, label: device.ownerEntry?.label, mark: mark.hex), for: device.unitID)
            device.sendRadioMark(mark)
        }
    }

    private func situation(of device: BLEDevice, _ hello: OwnerHello, lastMark: String?) -> OwnerRules.Situation {
        let bases = knownDevices.realDevices.filter {
            $0.deviceType == .baseStation && $0.effectiveNetworkID == device.networkID
        }
        return OwnerRules.Situation(
            mode: owners.mode, hasOwner: hello.hasOwner, access: owners.access(device.ownerEntry),
            isSetUp: knownDevices.isProvisioned(device.unitID), justSetUp: device.wasJustSetUp,
            hasOtherBoards: knownDevices.realDevices.contains { $0.provisioned && $0.unitID != device.unitID },
            isRocket: device.deviceType == .rocket, hasOtherMark: hello.hasOtherMark,
            wantedMark: device.networkID == 0 ? nil : OwnerRules.wantedMark(bases.map { owners.base($0.unitID) }),
            ownMark: device.ownerEntry?.key.radioMark, lastMark: lastMark.flatMap { Data(hex: $0) })
    }

    private func isInFlight(_ device: BLEDevice) -> Bool {
        device.telemetry.state == "INFLIGHT" || device.remoteRockets.contains { $0.telemetry.state == "INFLIGHT" }
    }

    /// The user's codes, or what they are for, changed: every connected board
    /// gets what it is due now, the others when they connect.
    func ownerCodesChanged() {
        for device in devices {
            device.ownerAsked = []
            takeOwnerStep(device)
        }
    }

    // MARK: - The user's answers

    /// "Protect" was tapped. The code is shown when it is new.
    func protectBoards() {
        if ownerLine == .askToProtect { ownerLine = nil }
        let isNew = owners.own == nil
        guard owners.protect() != nil else { return ownerNotice = .notSaved }
        ownerNotice = isNew ? .newCode : nil
        ownerCodesChanged()
    }

    func doNotProtectBoards() {
        ownerLine = nil
        owners.setMode(.off)
    }

    /// The line that says the app made a code was tapped.
    func showNewOwnerCode() {
        ownerLine = nil
        ownerNotice = .newCode
    }

    func makeNewOwnerCode() {
        guard owners.makeOwn() != nil else { return ownerNotice = .notSaved }
        ownerCodesChanged()
    }

    func removeOwner() {
        if ownerLine == .newCode { ownerLine = nil }
        owners.setMode(.off)
        ownerCodesChanged()
    }

    /// The code goes from this phone and stays on the boards. One that is
    /// connected stays connected, and is a board of somebody else's from here on:
    /// it is not to be given a code of this phone's.
    func forgetOwnerCode() {
        for device in devices where device.ownerEntry?.kind == .own { device.ownerEntry = nil }
        if ownerLine == .newCode { ownerLine = nil }
        owners.forgetOwn()
    }

    /// The setup sheet is done with it.
    func boardWasSetUp(_ device: BLEDevice) {
        device.wasJustSetUp = true
        takeOwnerStep(device)
    }

    /// Asks a board that has just been reconnected to its battery for "Make It Mine".
    func takeBack(link id: UUID, name: String) {
        takingBack = id
        takeBackTooLate = false
        connect(link: id, name: name)
    }

    /// There was no connection for it, or it ended before the board had its new
    /// owner. Nothing takes the board at a later one: "Make It Mine" is tapped
    /// again.
    @discardableResult
    func takeBackEnded(_ id: UUID) -> Bool {
        guard takingBack == id else { return false }
        takingBack = nil
        return true
    }
}
