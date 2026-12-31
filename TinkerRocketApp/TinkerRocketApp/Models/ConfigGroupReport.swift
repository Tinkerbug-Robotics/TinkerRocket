//
//  ConfigGroupReport.swift
//  TinkerRocketApp
//
//  What a board's readback says of a config group: the values it reports, at
//  the precision it reports them, and whether it vouches for them. Pure; the
//  syncer decides what to do with it. The same on Android. Design:
//  docs/plans/rockets-and-devices.md.
//

import Foundation

extension ConfigGroup {
    /// Whether this group is the same in `a` and `b` as far as a board can say:
    /// equal at the precision it reports the values back. An altitude typed as
    /// 100 ft (30.48 m) comes back as 30.5 and is no change.
    func sameOnWire(_ a: RocketProfile, _ b: RocketProfile) -> Bool {
        partsSameOnWire(a, b).allSatisfy { $0 }
    }

    /// The same for each part a board reports on its own: two for the groups
    /// that come back in two reports or half unreported (SERVO, ROLL_CONTROL,
    /// FLIGHT STABILIZATION), one for the others. In the order `RocketConfig.reported`
    /// takes them.
    func partsSameOnWire(_ a: RocketProfile, _ b: RocketProfile) -> [Bool] {
        func same(_ field: KeyPath<RocketProfile, Float>, _ decimals: Int) -> Bool {
            ActiveRocketSyncer.same(a[keyPath: field], b[keyPath: field], decimals: decimals)
        }
        switch self {
        case .servo:
            return [a.servoBias1 == b.servoBias1 && a.servoHz == b.servoHz
                        && a.servoMinUs == b.servoMinUs && a.servoMaxUs == b.servoMaxUs,
                    a.servoBias2 == b.servoBias2 && a.servoBias3 == b.servoBias3
                        && a.servoBias4 == b.servoBias4 && same(\.finTravelDeg, 2)]
        case .pid:
            return [same(\.pidKp, 4) && same(\.pidKi, 4) && same(\.pidKd, 4)
                        && same(\.pidMinCmd, 1) && same(\.pidMaxCmd, 1)]
        case .rollControl:
            return [a.useAngleControl == b.useAngleControl && a.rollDelayMs == b.rollDelayMs
                        && same(\.rollMinSpeedMps, 1),
                    same(\.rateCapDps, 1) && same(\.kpAngle, 2) && same(\.integralSepThreshold, 1)]
        case .rollProfile:
            return [a.rollWaypoints.elementsEqual(b.rollWaypoints) {
                ActiveRocketSyncer.same($0.timeSeconds, $1.timeSeconds, decimals: 2)
                    && ActiveRocketSyncer.same($0.angleDeg, $1.angleDeg, decimals: 1)
            }]
        case .flightStabilization:
            let law = same(\.pnNavGain, 2) && same(\.pnMaxAccel, 1) && same(\.pnAccelToFin, 2)
                && same(\.pnMaxFinDeg, 1) && same(\.pnMinSpeed, 1) && a.pnCoastDelayMs == b.pnCoastDelayMs
                && same(\.pnKpPos, 2) && same(\.pnKdVel, 2) && a.pnFlightStabilizationLaw == b.pnFlightStabilizationLaw
            let target = a.pnTargetMode == b.pnTargetMode && same(\.pnTargetE, 1)
                && same(\.pnTargetN, 1) && same(\.pnTargetAltM, 1)
            let tilt = same(\.pnTiltLimitBoostDeg, 1) && same(\.pnTiltLimitCoastDeg, 1)
            let rateTilt = same(\.pnGainFallSpeed, 1) && same(\.pnRateDamp, 1)
                && same(\.pnBoostTilt, 1) && same(\.pnFinPulseDeg, 1)
            return [a.flightStabilizationEnabled == b.flightStabilizationEnabled, law && target && tilt && rateTilt]
        case .pyro:
            return [zip(ActiveRocketSyncer.pyroChannels(a), ActiveRocketSyncer.pyroChannels(b))
                .allSatisfy { Self.sameOnWire($0, $1) }]
        case .servoEnable, .gainSchedule, .finLayout, .camera, .imuOrient, .imuRate, .gnssLog,
             .antennaOffset, .battery:
            return [self.same(a, b)]
        }
    }

    /// One pyro channel. The rocket reports a recovery channel's value to one
    /// decimal and an ascent channel's to two, and the ascent limits only for
    /// an ascent channel: delay until as its switch, and with it on the
    /// predicted tilt and the max delay.
    private static func sameOnWire(_ a: PyroChannelConfig, _ b: PyroChannelConfig) -> Bool {
        let ascent = PyroTriggerRule.isAscent(a.mode)
        guard a.enabled == b.enabled, a.mode == b.mode,
              ActiveRocketSyncer.same(a.value, b.value, decimals: ascent ? 2 : 1) else { return false }
        return !ascent || sameLimits(asReported(a), asReported(b))
    }

    private static func sameLimits(_ a: PyroChannelConfig, _ b: PyroChannelConfig) -> Bool {
        a.maxTiltDeg == b.maxTiltDeg && a.maxTiltEverDeg == b.maxTiltEverDeg
            && ActiveRocketSyncer.same(a.minHeightM, b.minHeightM, decimals: 1)
            && ActiveRocketSyncer.same(a.minClimbMps, b.minClimbMps, decimals: 1)
            && a.untilOn == b.untilOn
            && (!a.untilOn || a.untilTiltDeg == b.untilTiltDeg
                && ActiveRocketSyncer.same(boardMaxDelay(a), boardMaxDelay(b), decimals: 2))
    }

    /// An ascent channel with its limits as a rocket reports them. A 0 in one
    /// is "not given" to it, and it reports what it goes by instead
    /// (PyroConfigGate.h); a predicted tilt of 0 is delay until switched off.
    /// A height or climb rate below 0.05 is reported as 0, so it counts as one.
    /// So does one just below 0, reported as -0.0.
    /// Only a channel that is off is sent a 0: with it on, the app refuses the
    /// channel (PyroTriggerRule), and no report is the same.
    private static func asReported(_ ch: PyroChannelConfig) -> PyroChannelConfig {
        guard !ch.enabled else { return ch }
        var reported = ch
        if ch.maxTiltEverDeg == 0 { reported.maxTiltEverDeg = ch.maxTiltDeg }
        if ActiveRocketSyncer.same(abs(ch.minHeightM), 0, decimals: 1) {
            reported.minHeightM = PyroTriggerRule.defaultAscentMinHeightM
        }
        if ActiveRocketSyncer.same(abs(ch.minClimbMps), 0, decimals: 1) {
            reported.minClimbMps = PyroTriggerRule.defaultAscentMinClimbMps
        }
        if ch.untilTiltDeg == 0 { reported.untilOn = false }
        return reported
    }

    /// The max delay as a board has it to report: it is sent whole
    /// milliseconds, and works the seconds out from those.
    private static func boardMaxDelay(_ ch: PyroChannelConfig) -> Float {
        Float(PyroTriggerRule.untilMaxDelayMs(ch.untilMaxDelayS)) * 0.001
    }
}

extension RocketConfig {
    /// `settings` with what this readback says of `group` in it. The parts the
    /// board does not report stay as they are in `settings`: resetting them to
    /// a default nobody chose would be a silent change. nil when it says
    /// nothing of the group.
    ///
    /// What only the main `config` report carries counts from when it has
    /// arrived on this connection (`link`): a readback another report made
    /// holds the app's defaults there. On/off switches, the camera type and the
    /// antenna offset count only as the flight computer's own (#1472, #1708):
    /// the out computer's copy is the last command it relayed, which the flight
    /// computer may not hold.
    func reported(_ group: ConfigGroup, over settings: RocketProfile, link: SettingsLink) -> RocketProfile? {
        var p = settings
        switch group {
        case .servo:
            guard link.mainReported || servoExtras != nil else { return nil }
            if link.mainReported {
                p.servoBias1 = servoBias1
                p.servoHz = servoHz
                p.servoMinUs = servoMinUs
                p.servoMaxUs = servoMaxUs
            }
            if let e = servoExtras {
                p.servoBias2 = e.bias2
                p.servoBias3 = e.bias3
                p.servoBias4 = e.bias4
                // #449: the settings hold ONE travel number, from which the end
                // points are derived symmetrically, so an asymmetric board-side
                // calibration collapses to its span.
                p.finTravelDeg = e.finMaxDeg - e.finMinDeg
            }
        case .pid:
            guard link.mainReported else { return nil }
            p.pidKp = pidKp
            p.pidKi = pidKi
            p.pidKd = pidKd
            p.pidMinCmd = pidMinCmd
            p.pidMaxCmd = pidMaxCmd
        case .servoEnable:
            guard servoEnabledFromFlightComputer else { return nil }
            p.servoControlEnabled = servoEnabled
        case .gainSchedule:
            guard gainScheduleFromFlightComputer else { return nil }
            p.gainScheduleEnabled = gainScheduleEnabled
        case .rollControl:
            guard link.mainReported else { return nil }
            p.useAngleControl = useAngleControl
            p.rollDelayMs = rollDelayMs
            if let rollMinSpeedMps { p.rollMinSpeedMps = rollMinSpeedMps }
            // #253: "firmware default" comes back as sentinels, and this
            // readback then holds the app's defaults, not the board's values.
            if rollGainsReported {
                p.rateCapDps = rateCapDps
                p.kpAngle = kpAngle
                p.integralSepThreshold = integralSepThreshold
            }
        case .rollProfile:
            guard let rollWaypoints else { return nil }
            p.rollWaypoints = rollWaypoints.map {
                RollWaypoint(timeSeconds: $0.timeSeconds, angleDeg: $0.angleDeg)
            }
        case .flightStabilization:
            guard let g = flightStabilizationExtras else { return nil }
            // Only the flight computer's own on/off: the `config` frame's "ge"
            // is the out computer's copy.
            if let on = g.enabled { p.flightStabilizationEnabled = on }
            p.pnNavGain = g.navGain
            p.pnMaxAccel = g.maxAccel
            p.pnAccelToFin = g.accelToFin
            p.pnMaxFinDeg = g.maxFinDeg
            p.pnMinSpeed = g.minSpeed
            p.pnCoastDelayMs = g.coastDelayMs
            p.pnTargetMode = g.targetMode
            p.pnTargetE = g.targetE
            p.pnTargetN = g.targetN
            p.pnTargetAltM = g.targetAltM
            p.pnKpPos = g.kpPos
            p.pnKdVel = g.kdVel
            p.pnFlightStabilizationLaw = g.flightStabilizationLaw
            // Their own frame, sent only by firmware that has them.
            if let t = flightStabilizationTilt {
                p.pnTiltLimitBoostDeg = t.boostDeg
                p.pnTiltLimitCoastDeg = t.coastDeg
            }
            if let r = flightStabilizationTilt?.rateTilt {
                p.pnGainFallSpeed = r.gainFallSpeed
                p.pnRateDamp = r.rateDamp
                p.pnBoostTilt = r.boostTilt
                p.pnFinPulseDeg = r.finPulseDeg
            }
        case .finLayout:
            // Azimuths come back as degrees; the settings hold the ring slot
            // each servo sits in, which is what the screen edits.
            guard let e = servoExtras,
                  let slots = ActiveRocketSyncer.slotsFromAzimuths(e.finAzimuths) else { return nil }
            p.finServoAtSlot = slots
            p.finRingMode = ActiveRocketSyncer.ringModeFromAzimuths(e.finAzimuths)
            p.finReverse = (0..<4).map { e.finReverseMask & (1 << $0) != 0 }
            p.finRollReverse = (0..<4).map { e.finRollReverseMask & (1 << $0) != 0 }
        case .camera:
            guard cameraIsFlightComputerSourced else { return nil }
            p.cameraType = cameraType
        case .imuOrient:
            guard let imuOrientSetting else { return nil }
            p.imuOrientSetting = imuOrientSetting
        case .imuRate:
            guard let imuRateHz else { return nil }
            p.imuRateHz = imuRateHz
        case .gnssLog:
            guard let gnssLogSetting else { return nil }
            p.gnssLogSetting = gnssLogSetting
        case .antennaOffset:
            guard antennaOffsetFromFlightComputer, let antennaOffset else { return nil }
            p.antennaOffset = antennaOffset
        case .battery:
            guard let batteryType else { return nil }
            p.batteryType = batteryType
        case .pyro:
            guard link.pyroReportedAt != nil else { return nil }
            let own = ActiveRocketSyncer.pyroChannels(settings)
            var channels = pyroChannels { own[$0 - 1] }
            for i in 0..<4 {
                // The rocket neither reads nor reports a recovery channel's
                // ascent limits, so the settings keep their own. So they do
                // while the limits in hand are not from where the channel is:
                // the out computer's copy says nothing of what the flight
                // computer flies.
                let ascent = PyroTriggerRule.isAscent(channels[i].mode)
                if ascent && pyroLimitsSource == pyroSource { continue }
                let reported = channels[i]
                channels[i] = own[i]
                channels[i].enabled = reported.enabled
                channels[i].mode = reported.mode
                channels[i].value = reported.value
                // This one comes with the channel: a recovery channel has none.
                channels[i].maxTiltDeg = ascent ? reported.maxTiltDeg : PyroTriggerRule.defaultMaxTiltDeg
            }
            p.setPyroChannels(channels)
        }
        return p
    }

    /// Whether the board's firmware has all of `group` of `settings`, going by
    /// this readback. One from before a setting came acknowledges it like any
    /// other, and does nothing with it. Every setting that comes later belongs
    /// here (docs/protocol-change-checklist.md).
    func hasAll(of group: ConfigGroup, in settings: RocketProfile) -> Bool {
        switch group {
        case .rollControl: return rollMinSpeedMps != nil
        case .flightStabilization:
            // Firmware from before the rate and tilt terms flies without them,
            // which is all a rocket that has them off asks for.
            return flightStabilizationTilt != nil
                && (flightStabilizationTilt?.rateTilt != nil
                    || [settings.pnGainFallSpeed, settings.pnRateDamp, settings.pnBoostTilt,
                        settings.pnFinPulseDeg].allSatisfy { $0 == 0 })
        case .gnssLog: return gnssLogSetting != nil
        case .antennaOffset: return antennaOffset != nil
        case .battery: return batteryType != nil
        case .pyro:
            return pyroLimitsSource == .flightComputer
                || !ActiveRocketSyncer.pyroChannels(settings).contains { PyroTriggerRule.isAscent($0.mode) }
        case .servo, .pid, .servoEnable, .gainSchedule, .rollProfile, .finLayout, .camera, .imuOrient, .imuRate:
            return true
        }
    }

    /// Whether the board vouches for what it reports of `group`: only then does
    /// it become the rocket's own, or replace a value the rocket owns. Asked
    /// once the flight computer has answered on this connection
    /// (`SettingsLink.answered`), never before.
    func vouches(for group: ConfigGroup, link: SettingsLink) -> Bool {
        switch group {
        case .servo:
            return link.mainReported && servoExtras != nil
        case .pid:
            return link.mainReported
        case .servoEnable:
            return servoEnabledFromFlightComputer
        case .gainSchedule:
            return gainScheduleFromFlightComputer
        case .rollControl:
            return link.mainReported && rollGainsReported
        case .rollProfile:
            return rollWaypoints != nil
        case .flightStabilization:
            return flightStabilizationEnabledOnFlightComputer != nil
        case .finLayout:
            return servoExtras.flatMap { ActiveRocketSyncer.slotsFromAzimuths($0.finAzimuths) } != nil
        case .camera:
            return cameraIsFlightComputerSourced
        case .imuOrient:
            return imuOrientSetting != nil
        case .imuRate:
            return imuRateHz != nil
        case .gnssLog:
            return gnssLogSetting != nil
        case .antennaOffset:
            return antennaOffsetFromFlightComputer && antennaOffset != nil
        case .battery:
            // The out computer's own setting, not a copy. A board nobody has
            // set vouches for the default it judges the pack by: a rocket with
            // no battery type of its own takes that. One that has another keeps
            // it, and the board is sent it (`ActiveRocketSyncer.neverGiven`).
            return batteryType != nil
        case .pyro:
            // Never the out computer's copy, and never "nothing stored": four
            // channels off is then only the default. Nor an ascent channel
            // whose limits are still to come, in the report after it. Firmware
            // that names no source vouches for it with a channel on.
            switch pyroSource {
            case .flightComputer:
                return pyroStoredOnFlightComputer == true && (!link.limitsMissing || link.limitsWaitUsedUp)
            case .outComputerCache: return false
            case .unknown: return pyro1Enabled || pyro2Enabled || pyro3Enabled || pyro4Enabled
            }
        }
    }
}

extension RocketConfig {
    /// What the flight computer's own report says of a pyro config.
    enum PyroAnswer {
        /// It holds it, stored: the only thing that says it will fire on it.
        case holds
        /// It holds the channels. An ascent channel's limits are to follow.
        case limitsToCome
        /// It has not reported this one, but others, or older limits.
        case other
        /// It has not reported since the write was taken.
        case none
    }

    /// What it says of the pyro config of `settings`, written on this
    /// connection. Only a report that came after that write was taken counts,
    /// the channels' as well as the limits': one already in hand can match by
    /// chance.
    func pyroAnswer(to settings: RocketProfile, link: SettingsLink) -> PyroAnswer {
        guard let last = link.pyroWritten, pyroSource == .flightComputer,
              let reportedAt = link.pyroReportedAt, reportedAt >= last.place else { return .none }
        guard showsPyro(of: settings, link: link) == true else { return .other }
        let ascent = ActiveRocketSyncer.pyroChannels(settings).contains { PyroTriggerRule.isAscent($0.mode) }
        if !ascent { return .holds }
        if pyroLimitsSource == .flightComputer {
            return (link.pyroLimitsReportedAt ?? 0) >= last.place ? .holds : .other
        }
        if !link.limitsWaitUsedUp { return .limitsToCome }
        // They never come: the channels have to do, if these limits were sent.
        return ConfigGroup.pyro.same(last.settings, settings) ? .holds : .other
    }

    /// Whether the pyro config the flight computer reports as stored is the one
    /// of `settings`, as far as it reports the ascent channels' limits. nil: it
    /// reports none.
    func showsPyro(of settings: RocketProfile, link: SettingsLink) -> Bool? {
        guard pyroSource == .flightComputer, pyroStoredOnFlightComputer == true,
              let reported = reported(.pyro, over: settings, link: link) else { return nil }
        return ConfigGroup.pyro.sameOnWire(reported, settings)
    }
}

extension RocketConfig {
    /// Whether a rocket's pyro settings are written to the board now.
    enum PyroSend {
        case send
        /// An ascent channel's limits are still to come: they are part of what
        /// the board holds.
        case wait
        /// The board holds pyro settings this phone neither read from it nor
        /// sent it: a person says which stay.
        case ask
    }

    /// The flight computer's own pyro config, which it says is stored.
    private var storesPyro: Bool { pyroSource == .flightComputer && pyroStoredOnFlightComputer == true }

    /// Whether the pyro settings of `settings`, which the board is owed, are
    /// written to it over what it holds. They are when nothing says that
    /// somebody else set the board since this phone and the board agreed:
    ///  - pyro settings were written on this connection already, or a person
    ///    said to send them (`PyroOver.any`);
    ///  - the flight computer reports nothing of its own that is stored: there
    ///    is nothing to replace, or nothing to go by;
    ///  - it reports the rocket's, or settings it is known to hold (`over`).
    /// Limits the flight computer does not report are no difference.
    func pyroSend(of settings: RocketProfile, over: PyroOver?, link: SettingsLink) -> PyroSend {
        if link.wrotePyro || over?.any == true || !storesPyro { return .send }
        if link.limitsMissing && !link.limitsWaitUsedUp { return .wait }
        if showsPyro(of: settings, link: link) == true { return .send }
        let known = (over?.held ?? []).contains { channels in
            var held = settings
            held.setPyroChannels(channels.map(\.config))
            return showsPyro(of: held, link: link) == true
        }
        return known ? .send : .ask
    }

    /// The pyro settings the flight computer reports as stored, with
    /// `settings`' own for limits it does not report.
    func storedPyro(over settings: RocketProfile, link: SettingsLink) -> [PyroChannelConfig]? {
        guard storesPyro, let reported = reported(.pyro, over: settings, link: link) else { return nil }
        return ActiveRocketSyncer.pyroChannels(reported)
    }
}

extension RocketProfile {
    /// The four pyro channels, as `ActiveRocketSyncer.pyroChannels` gives them.
    mutating func setPyroChannels(_ ch: [PyroChannelConfig]) {
        pyro1Enabled = ch[0].enabled; pyro1TriggerMode = ch[0].mode; pyro1TriggerValue = ch[0].value
        pyro2Enabled = ch[1].enabled; pyro2TriggerMode = ch[1].mode; pyro2TriggerValue = ch[1].value
        pyro3Enabled = ch[2].enabled; pyro3TriggerMode = ch[2].mode; pyro3TriggerValue = ch[2].value
        pyro4Enabled = ch[3].enabled; pyro4TriggerMode = ch[3].mode; pyro4TriggerValue = ch[3].value
        pyro1MaxTiltDeg = ch[0].maxTiltDeg; pyro2MaxTiltDeg = ch[1].maxTiltDeg
        pyro3MaxTiltDeg = ch[2].maxTiltDeg; pyro4MaxTiltDeg = ch[3].maxTiltDeg
        pyro1MaxTiltEverDeg = ch[0].maxTiltEverDeg; pyro2MaxTiltEverDeg = ch[1].maxTiltEverDeg
        pyro3MaxTiltEverDeg = ch[2].maxTiltEverDeg; pyro4MaxTiltEverDeg = ch[3].maxTiltEverDeg
        pyro1AscentMinHeightM = ch[0].minHeightM; pyro2AscentMinHeightM = ch[1].minHeightM
        pyro3AscentMinHeightM = ch[2].minHeightM; pyro4AscentMinHeightM = ch[3].minHeightM
        pyro1AscentMinClimbMps = ch[0].minClimbMps; pyro2AscentMinClimbMps = ch[1].minClimbMps
        pyro3AscentMinClimbMps = ch[2].minClimbMps; pyro4AscentMinClimbMps = ch[3].minClimbMps
        pyro1UntilOn = ch[0].untilOn; pyro2UntilOn = ch[1].untilOn
        pyro3UntilOn = ch[2].untilOn; pyro4UntilOn = ch[3].untilOn
        pyro1UntilTiltDeg = ch[0].untilTiltDeg; pyro2UntilTiltDeg = ch[1].untilTiltDeg
        pyro3UntilTiltDeg = ch[2].untilTiltDeg; pyro4UntilTiltDeg = ch[3].untilTiltDeg
        pyro1UntilMaxDelayS = ch[0].untilMaxDelayS; pyro2UntilMaxDelayS = ch[1].untilMaxDelayS
        pyro3UntilMaxDelayS = ch[2].untilMaxDelayS; pyro4UntilMaxDelayS = ch[3].untilMaxDelayS
    }
}
