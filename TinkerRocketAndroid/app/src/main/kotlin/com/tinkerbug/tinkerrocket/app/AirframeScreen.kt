package com.tinkerbug.tinkerrocket.app

import androidx.activity.compose.BackHandler
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.rememberScrollState
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.key
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.platform.LocalFocusManager
import com.tinkerbug.tinkerrocket.session.Airframe
import com.tinkerbug.tinkerrocket.session.AirframeGains
import com.tinkerbug.tinkerrocket.session.AirframeMotor
import com.tinkerbug.tinkerrocket.session.RocketProfile
import com.tinkerbug.tinkerrocket.session.RocketProfileStore
import java.util.UUID
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext

/** The words of the Airframe page.  iOS twin: AirframeView, same words. */
internal object AirframeCopy {
    const val TITLE = "Airframe"

    /** Under the row on the rocket's page that opens it. */
    const val CAPTION = "Its CFD, weight and servo numbers. The app works out the steering gains from them."

    const val TAB_FOOTER = "All CFD runs at this one speed. Subtract the straight run from the side force. " +
        "Distances are from the nose tip."
    const val SERVO_FOOTER = "Servo lag is measured on the bench, from command to movement, with the play of the " +
        "linkage. Without the torque numbers Max Fin stays as it is."
    const val MOTORS_FOOTER = "One set of gains is worked out for all of them. Inertia is about the balance point, end over end."
    const val GAINS = "Steering Gains"
    const val GAINS_FOOTER = "For the Station-Keep law. Each motor line is the worst over its speeds, with the tabs " +
        "20 % weaker to 50 % stronger than entered. Reserve is how many times stronger still they could be before the " +
        "rocket swings itself apart; 2 is the least that passes. A board gets the gains like any other setting."
    const val USE = "Use These Gains"
    const val IN_SETTINGS = "These are in the rocket's settings."
}

/**
 * A rocket's [Airframe]: its CFD, bench and motor numbers, and the steering
 * gains worked out from them ([AirframeGains]).  The numbers stay in the app;
 * the gains go in the rocket's settings on a tap, like a typed edit there, and
 * from there to its boards.
 */
@Composable
internal fun AirframeScreen(
    rocketId: UUID,
    store: RocketProfileStore,
    fleetScope: CoroutineScope,
    onBack: () -> Unit,
) {
    BackHandler(onBack = onBack)
    val rockets by store.rockets.collectAsState()
    val profiles by store.profiles.collectAsState()
    val rocket = rockets.firstOrNull { it.id == rocketId }
    val settings = profiles.firstOrNull { it.id == rocketId }
    val focusManager = LocalFocusManager.current

    /** An airframe with nothing in it is none. */
    fun edit(change: (Airframe) -> Airframe) {
        fleetScope.launch {
            store.updateRocket(rocketId) { r ->
                r.copy(airframe = change(r.airframe ?: Airframe()).takeIf { it != Airframe() })
            }
        }
    }

    SettingsPage(board = null, rocketId, rememberScrollState(), note = null) {
        Row(verticalAlignment = Alignment.CenterVertically) {
            TextButton(onClick = onBack) { Text("← Back") }
            Text(AirframeCopy.TITLE, style = MaterialTheme.typography.titleLarge)
        }
        if (rocket == null || settings == null) {
            Text("This rocket was deleted.", color = MaterialTheme.colorScheme.onSurfaceVariant)
            return@SettingsPage
        }
        ChangesUnsavedLine(store)

        val a = rocket.airframe ?: Airframe()
        SettingsSectionCard("CFD: One Tab Moved") {
            FieldRow {
                SettingsNumberField("CFD Speed m/s", a.cfdSpeed) { v -> edit { it.copy(cfdSpeed = v) } }
                SettingsNumberField("Tab Angle °", a.tabAngleDeg) { v -> edit { it.copy(tabAngleDeg = v) } }
            }
            FieldRow {
                SettingsNumberField("Side Force N", a.tabForceN) { v -> edit { it.copy(tabForceN = v) } }
                SettingsNumberField("Acts At mm", a.tabStationMm) { v -> edit { it.copy(tabStationMm = v) } }
            }
            SettingsCaption(AirframeCopy.TAB_FOOTER)
        }
        SettingsSectionCard("CFD: Whole Rocket Tilted") {
            FieldRow {
                SettingsNumberField("Tilt Angle °", a.tiltAngleDeg) { v -> edit { it.copy(tiltAngleDeg = v) } }
            }
            FieldRow {
                SettingsNumberField("Side Force N", a.tiltForceN) { v -> edit { it.copy(tiltForceN = v) } }
                SettingsNumberField("Acts At mm", a.tiltStationMm) { v -> edit { it.copy(tiltStationMm = v) } }
            }
        }
        SettingsSectionCard("Shape") {
            FieldRow {
                SettingsNumberField("Body Diameter mm", a.bodyDiameterMm) { v -> edit { it.copy(bodyDiameterMm = v) } }
                SettingsNumberField("Nose Cone Length mm", a.noseLengthMm) { v -> edit { it.copy(noseLengthMm = v) } }
            }
        }
        SettingsSectionCard("Servo") {
            FieldRow {
                SettingsNumberField("Servo Lag ms", a.servoLagMs) { v -> edit { it.copy(servoLagMs = v) } }
            }
            FieldRow {
                SettingsNumberField("Hinge Torque kg·cm", a.hingeTorqueKgcm) { v -> edit { it.copy(hingeTorqueKgcm = v) } }
                SettingsNumberField("At Tab Angle °", a.hingeAngleDeg) { v -> edit { it.copy(hingeAngleDeg = v) } }
            }
            FieldRow {
                SettingsNumberField("Stall Torque kg·cm", a.servoStallKgcm) { v -> edit { it.copy(servoStallKgcm = v) } }
            }
            SettingsCaption(AirframeCopy.SERVO_FOOTER)
        }

        a.motors.forEachIndexed { i, motor ->
            // Built anew when one comes or goes: a field shows nothing of the motor that had its place.
            key(a.motors.size, i) {
                MotorSection(
                    motor, number = i + 1,
                    edit = { change -> edit { it.withMotor(i, change) } },
                    onRemove = {
                        // What is being typed goes in the motor it was typed for, before those below move up.
                        focusManager.clearFocus()
                        edit { it.withoutMotor(i) }
                    },
                )
            }
        }
        OutlinedButton(onClick = {
            focusManager.clearFocus()
            edit { it.copy(motors = it.motors + AirframeMotor()) }
        }) { Text("Add Motor") }
        SettingsCaption(AirframeCopy.MOTORS_FOOTER)

        SteeringGainsSection(a, settings) { gains ->
            focusManager.clearFocus()
            fleetScope.launch { store.edit(rocketId, mutate = gains::putIn) }
        }
    }
}

@Composable
private fun MotorSection(
    m: AirframeMotor,
    number: Int,
    edit: ((AirframeMotor) -> AirframeMotor) -> Unit,
    onRemove: () -> Unit,
) = SettingsSectionCard(m.title(number)) {
    SettingsTextField("Name", m.name, Modifier.fillMaxWidth()) { s -> edit { it.copy(name = s.trim()) } }
    FieldRow {
        SettingsNumberField("Mass at Launch g", m.massLaunchG) { v -> edit { it.copy(massLaunchG = v) } }
        SettingsNumberField("Mass at Burnout g", m.massBurnoutG) { v -> edit { it.copy(massBurnoutG = v) } }
    }
    FieldRow {
        SettingsNumberField("Balance at Launch mm", m.balanceLaunchMm) { v -> edit { it.copy(balanceLaunchMm = v) } }
        SettingsNumberField("Balance at Burnout mm", m.balanceBurnoutMm) { v -> edit { it.copy(balanceBurnoutMm = v) } }
    }
    FieldRow {
        SettingsNumberField("Inertia at Launch kg·m²", m.inertiaLaunch) { v -> edit { it.copy(inertiaLaunch = v) } }
        SettingsNumberField("Inertia at Burnout kg·m²", m.inertiaBurnout) { v -> edit { it.copy(inertiaBurnout = v) } }
    }
    FieldRow {
        SettingsNumberField("Average Thrust N", m.thrustN) { v -> edit { it.copy(thrustN = v) } }
        SettingsNumberField("Top Speed m/s", m.topSpeed) { v -> edit { it.copy(topSpeed = v) } }
    }
    TextButton(onClick = onRemove) { Text("Remove Motor", color = MaterialTheme.colorScheme.error) }
}

/** What the saved numbers give, worked out anew when one of them changes, or a setting that the check goes by. */
@Composable
private fun SteeringGainsSection(
    airframe: Airframe,
    settings: RocketProfile,
    onUse: (AirframeGains.WorkedOut) -> Unit,
) {
    val numbers = airframe to AirframeGains.Flight.of(settings)
    // With the numbers it was worked out from.
    var worked by remember { mutableStateOf<Pair<Pair<Airframe, AirframeGains.Flight>, AirframeGains.Result>?>(null) }
    // Off the main thread: with several motors, or when nothing passes, it can take longer than a frame.
    LaunchedEffect(numbers) {
        worked = numbers to withContext(Dispatchers.Default) { AirframeGains.workOut(numbers.first, numbers.second) }
    }
    SettingsSectionCard(AirframeCopy.GAINS) {
        when (val shown = worked?.second) {
            null -> Unit
            is AirframeGains.NotYet -> Text(shown.problem.text, style = MaterialTheme.typography.bodyMedium)
            is AirframeGains.WorkedOut -> if (shown.ok) {
                SummaryRow("Accel→Fin", settingsNumber(shown.gains.accelToFin))
                SummaryRow("Gain Falls Above", "${settingsNumber(shown.gains.gainFallSpeed)} m/s")
                SummaryRow("Rate Damping", settingsNumber(shown.gains.rateDamp))
                SummaryRow("Boost Tilt Hold", settingsNumber(shown.gains.boostTilt))
                SummaryRow("Max Fin", shown.maxFin?.let { "${settingsNumber(it)}°" } ?: "as it is")
                MotorLines(shown)
                if (shown.factor < 1.0) SettingsCaption(AirframeGains.REDUCED)
                if (shown.putIn(settings) == settings) {
                    SettingsCaption(AirframeCopy.IN_SETTINGS)
                } else {
                    // While a changed number's are worked out, these are the old ones.
                    OutlinedButton(onClick = { onUse(shown) }, enabled = worked?.first == numbers) { Text(AirframeCopy.USE) }
                }
            } else {
                RefusedLine(AirframeGains.NONE_PASS)
                MotorLines(shown)
            }
        }
        SettingsCaption(AirframeCopy.GAINS_FOOTER)
    }
}

@Composable
private fun MotorLines(worked: AirframeGains.WorkedOut) =
    (worked.motorLines zip worked.motors).forEach { (line, motor) ->
        if (motor.ok) Text(line, style = MaterialTheme.typography.bodySmall) else RefusedLine(line)
    }
