package com.tinkerbug.tinkerrocket.app

import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.key
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer
import com.tinkerbug.tinkerrocket.session.BoardQuestion
import com.tinkerbug.tinkerrocket.session.BoardText
import com.tinkerbug.tinkerrocket.session.DeviceSession
import com.tinkerbug.tinkerrocket.session.FleetDevice
import com.tinkerbug.tinkerrocket.session.FleetOwner
import com.tinkerbug.tinkerrocket.session.KnownDeviceStore
import com.tinkerbug.tinkerrocket.session.RocketProfileStore
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.launch

/**
 * What the app asks about a connected board, over whatever screen is up.  By
 * itself only to set it up, when this phone has not done so (#1057): once per
 * connection, and put off, it stays away until the board disconnects
 * ([DeviceSession.asked]).
 *
 * Everything else opens for a tap (user, 2026-12-30): which rocket it is in
 * (the top of its dashboard), which pyro settings to choose from
 * ([PyroQuestionLink]), and what there is about its owner code ([OwnerLines],
 * [OwnerNotices]).
 *
 * The board the syncer is attached to is asked about before the [active]
 * device: with a base station active that is the flight computer connected
 * beside it.
 */
@Composable
internal fun BoardQuestions(
    connected: Collection<FleetDevice<DeviceSession>>,
    active: FleetDevice<DeviceSession>?,
    syncer: ActiveRocketSyncer,
    rockets: RocketProfileStore,
    knownDevices: KnownDeviceStore,
    appNetworkId: Int,
    fleetScope: CoroutineScope,
    /** The board IDs the other boards on a network hold. */
    rocketIdsInUse: (networkId: Int, unitId: String) -> Set<Int>,
    /** null for the virtual rocket, which has no owner. */
    owner: FleetOwner? = null,
    networkName: String = "",
) {
    val attachedTo by syncer.attachedTo.collectAsState()
    val askedAbout =
        listOfNotNull(connected.firstOrNull { it.session === attachedTo }, active)
            .distinct()
            .map { d ->
                key(d.session) {
                    Triple(d, d.session.identity.collectAsState().value, d.session.asked.collectAsState().value)
                }
            }

    val boards by rockets.boards.collectAsState()
    val question = syncer.pyroQuestion.collectAsState().value

    for (device in connected) {
        key(device.session) {
            // Gone with nobody answering it, or the sync left the board: the
            // next question waits for its own tap.
            val isAsked = question != null && device.session === attachedTo
            LaunchedEffect(isAsked) { if (!isAsked) device.session.closePyroChoice() }
            val identity by device.session.identity.collectAsState()
            val inRocket = boards[identity.unitId]?.rocketId != null
            // Should it lose that rocket, the question waits for its own tap.
            LaunchedEffect(inRocket) { if (inRocket) device.session.closeRocketChoice() }
        }
    }

    // #1057: first-connect provisioning.  The identity readback lands ~1 s
    // after connect and carries the board's unit id; the registry says whether
    // this app has ever set that board up.
    val toSetUp = askedAbout.firstOrNull { (_, identity, asked) ->
        identity.unitId.isNotEmpty() &&
            BoardQuestion.SET_UP !in asked &&
            !knownDevices.isProvisioned(identity.unitId)
    }
    toSetUp?.let { (device, identity) ->
        // #1676: the IDs other boards hold on the network it will be on: the
        // registry's and every rocket the fleet hears.  Keep the board's own
        // ID only while nobody else holds it; two boards under one ID
        // interleave on the base station and block each other's pyro commands.
        DeviceProvisioningDialog(
            unitId = identity.unitId,
            initialName = identity.unitName.ifEmpty { device.advertisedName },
            reportedRocketId = identity.rocketId,
            takenRocketIds = { rocketIdsInUse(it, identity.unitId) },
            boardNetworkId = identity.networkId,
            appNetworkName = networkName,
            isBaseStation = device.session.isBaseStation,
            appNetworkId = appNetworkId,
            store = knownDevices,
            pusher = device.session,
            onDone = {
                device.session.noteAsked(BoardQuestion.SET_UP)
                owner?.boardWasSetUp(device.session)
            },
            // docs/plans/rockets-and-devices.md: and which rocket it is in.
            rockets = rockets,
            fleetScope = fleetScope,
            family = device.session.boardFamily,
            canTake = rememberCanTakeSettings(syncer, device.session),
        )
    }

    // A set-up board in no rocket (its rocket was deleted, or it was taken out
    // of it): the syncer waits, reading and sending nothing, until the user
    // puts it in one.  The top of its dashboard says so and opens this.
    val choosing = connected.firstOrNull { device ->
        key(device.session) {
            device.session.choosingRocket.collectAsState().value &&
                boards[device.session.identity.collectAsState().value.unitId]?.rocketId == null
        }
    }
    if (choosing != null && toSetUp == null) {
        ChangeRocketDialog(
            board = rememberBoardToMove(choosing.session, syncer),
            store = rockets,
            fleetScope = fleetScope,
            asks = true,
            onDone = { choosing.session.closeRocketChoice() },
            dismissLabel = "Not now",
        )
    }

    // Its pyro settings are not the ones this phone left on it, and its rocket
    // has a change waiting: nothing is sent until a person says which stay.
    // The board's settings line says so, with the button that opens this.
    val rocketList by rockets.rockets.collectAsState()
    val attached = askedAbout.firstOrNull { (device) -> device.session === attachedTo }
    val isChoosingPyro = if (attached == null) {
        false
    } else {
        key(attached.first.session) {
            attached.first.session.choosingPyro.collectAsState().value && question != null
        }
    }
    if (attached != null && question != null && isChoosingPyro) {
        val (device, identity) = attached
        PyroQuestionDialog(
            question = question,
            board = BoardText.boardName(identity.unitName, identity.unitId),
            rocket = rocketList.firstOrNull { it.id == question.rocketId }?.name ?: BoardText.NEW_ROCKET,
            onAnswer = { keep ->
                device.session.closePyroChoice()
                fleetScope.launch { syncer.answerPyro(keep) }
            },
            onNotNow = { device.session.closePyroChoice() },
        )
    }

    owner?.let { OwnerNotices(it, networkName, isHeld = toSetUp != null) }
}
