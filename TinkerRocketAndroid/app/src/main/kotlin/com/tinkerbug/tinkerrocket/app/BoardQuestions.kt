package com.tinkerbug.tinkerrocket.app

import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.key
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.SyncState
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
 * What the app asks about a connected board, over whatever screen is up: to
 * set it up, when this phone has not done so (#1057), and which rocket it is
 * in, when it is in none.  Each once per connection: put off, it stays away
 * until the board disconnects ([DeviceSession.asked]), or loses a rocket that
 * it was given since.  And what there is to say about its owner code
 * ([OwnerNotices]), once those are answered.  And which pyro settings stay,
 * when the board holds others than this phone left on it and its rocket has a
 * change waiting ([PyroQuestionDialog]).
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

    // The board that was given a rocket here.  It is moved in the background,
    // and is in no rocket until then.
    var moving by remember { mutableStateOf<DeviceSession?>(null) }
    val boards by rockets.boards.collectAsState()
    val moved = moving?.let { boards[it.identity.value.unitId]?.rocketId } != null
    LaunchedEffect(moved) { if (moved) moving = null }

    // Put off, and then put in a rocket on another screen: when it loses that,
    // it is asked about again.
    for (device in connected) {
        key(device.session) {
            val identity by device.session.identity.collectAsState()
            val inRocket = boards[identity.unitId]?.rocketId != null
            LaunchedEffect(inRocket) {
                if (inRocket) device.session.forgetAsked(BoardQuestion.WHICH_ROCKET)
            }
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
                if (!device.session.isBaseStation) moving = device.session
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
    // puts it in one.
    val syncState by syncer.syncState.collectAsState()
    val waiting = askedAbout.firstOrNull { (device, identity, asked) ->
        device.session === attachedTo &&
            syncState is SyncState.NeedsRocket &&
            boards[identity.unitId]?.rocketId == null &&
            device.session !== moving &&
            BoardQuestion.WHICH_ROCKET !in asked &&
            knownDevices.isProvisioned(identity.unitId)
    }
    if (waiting != null && toSetUp == null) {
        val (device) = waiting
        ChangeRocketDialog(
            board = rememberBoardToMove(device.session, syncer),
            store = rockets,
            fleetScope = fleetScope,
            asks = true,
            onDone = { moving = device.session },
            onDismiss = { device.session.noteAsked(BoardQuestion.WHICH_ROCKET) },
            dismissLabel = "Not now",
        )
    }

    // Its pyro settings are not the ones this phone left on it, and its rocket
    // has a change waiting: nothing is sent until a person says which stay.
    // Put off, the question stays on the board's settings line.
    val pyroQuestion by syncer.pyroQuestion.collectAsState()
    val rocketList by rockets.rockets.collectAsState()
    val withOtherPyro = askedAbout.firstOrNull { (device, _, asked) ->
        device.session === attachedTo && pyroQuestion != null && BoardQuestion.WHICH_PYRO !in asked
    }
    val question = pyroQuestion
    if (withOtherPyro != null && question != null && toSetUp == null && waiting == null) {
        val (device, identity) = withOtherPyro
        PyroQuestionDialog(
            question = question,
            board = BoardText.boardName(identity.unitName, identity.unitId),
            rocket = rocketList.firstOrNull { it.id == question.rocketId }?.name ?: BoardText.NEW_ROCKET,
            onAnswer = { keep -> fleetScope.launch { syncer.answerPyro(keep) } },
            onNotNow = { device.session.noteAsked(BoardQuestion.WHICH_PYRO) },
        )
    }

    owner?.let {
        OwnerNotices(it, networkName, isHeld = toSetUp != null || waiting != null || withOtherPyro != null)
    }
}
