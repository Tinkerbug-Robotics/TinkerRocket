package com.tinkerbug.tinkerrocket.session

import kotlinx.serialization.json.JsonArray
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.JsonPrimitive
import kotlinx.serialization.json.buildJsonArray
import kotlinx.serialization.json.buildJsonObject

/**
 * A rocket's CFD, bench and motor numbers, which its steering gains are worked
 * out from ([AirframeGains]).  0 = not entered yet.  App-only, like the
 * recovery numbers: no board is sent any of them.  Distances are from the nose
 * tip.  The names are the keys of the stored JSON, which iOS shares.
 */
public data class Airframe(
    /** The speed of all the CFD runs, m/s. */
    val cfdSpeed: Double = 0.0,
    val bodyDiameterMm: Double = 0.0,
    val noseLengthMm: Double = 0.0,
    /** The run with one tab moved: its angle, the side force less that of the straight run, and where that acts. */
    val tabAngleDeg: Double = 0.0,
    val tabForceN: Double = 0.0,
    val tabStationMm: Double = 0.0,
    /** The run with the whole rocket tilted. */
    val tiltAngleDeg: Double = 0.0,
    val tiltForceN: Double = 0.0,
    val tiltStationMm: Double = 0.0,
    /** From command to movement, with the play of the linkage. */
    val servoLagMs: Double = 0.0,
    /** One tab's hinge torque at [hingeAngleDeg].  These two and the stall torque are for Max Fin alone. */
    val hingeAngleDeg: Double = 0.0,
    val hingeTorqueKgcm: Double = 0.0,
    val servoStallKgcm: Double = 0.0,
    val motors: List<AirframeMotor> = emptyList(),
) {
    /** These numbers with the motor at [index] changed; the same without such a motor. */
    public fun withMotor(index: Int, change: (AirframeMotor) -> AirframeMotor): Airframe =
        copy(motors = motors.mapIndexed { i, m -> if (i == index) change(m) else m })

    public fun withoutMotor(index: Int): Airframe = copy(motors = motors.filterIndexed { i, _ -> i != index })
}

/** The rocket on one motor.  Inertia is about the balance point, end over end, kg·m². */
public data class AirframeMotor(
    val name: String = "",
    val massLaunchG: Double = 0.0,
    val massBurnoutG: Double = 0.0,
    val balanceLaunchMm: Double = 0.0,
    val balanceBurnoutMm: Double = 0.0,
    val inertiaLaunch: Double = 0.0,
    val inertiaBurnout: Double = 0.0,
    /** The average over the burn. */
    val thrustN: Double = 0.0,
    val topSpeed: Double = 0.0,
) {
    /** What it is called, as motor [number] (from 1) of its airframe. */
    public fun title(number: Int): String = name.ifEmpty { "Motor $number" }
}

internal fun jsonOf(a: Airframe): JsonObject = buildJsonObject {
    put("cfdSpeed", JsonPrimitive(a.cfdSpeed))
    put("bodyDiameterMm", JsonPrimitive(a.bodyDiameterMm))
    put("noseLengthMm", JsonPrimitive(a.noseLengthMm))
    put("tabAngleDeg", JsonPrimitive(a.tabAngleDeg))
    put("tabForceN", JsonPrimitive(a.tabForceN))
    put("tabStationMm", JsonPrimitive(a.tabStationMm))
    put("tiltAngleDeg", JsonPrimitive(a.tiltAngleDeg))
    put("tiltForceN", JsonPrimitive(a.tiltForceN))
    put("tiltStationMm", JsonPrimitive(a.tiltStationMm))
    put("servoLagMs", JsonPrimitive(a.servoLagMs))
    put("hingeAngleDeg", JsonPrimitive(a.hingeAngleDeg))
    put("hingeTorqueKgcm", JsonPrimitive(a.hingeTorqueKgcm))
    put("servoStallKgcm", JsonPrimitive(a.servoStallKgcm))
    put("motors", buildJsonArray { a.motors.forEach { add(jsonOf(it)) } })
}

private fun jsonOf(m: AirframeMotor): JsonObject = buildJsonObject {
    put("name", JsonPrimitive(m.name))
    put("massLaunchG", JsonPrimitive(m.massLaunchG))
    put("massBurnoutG", JsonPrimitive(m.massBurnoutG))
    put("balanceLaunchMm", JsonPrimitive(m.balanceLaunchMm))
    put("balanceBurnoutMm", JsonPrimitive(m.balanceBurnoutMm))
    put("inertiaLaunch", JsonPrimitive(m.inertiaLaunch))
    put("inertiaBurnout", JsonPrimitive(m.inertiaBurnout))
    put("thrustN", JsonPrimitive(m.thrustN))
    put("topSpeed", JsonPrimitive(m.topSpeed))
}

/** A missing number reads 0; null when there is no object under [k]. */
internal fun JsonObject.airframe(k: String): Airframe? = (this[k] as? JsonObject)?.let(::airframeOf)

internal fun airframeOf(o: JsonObject): Airframe {
    fun n(key: String) = o.dbl(key) ?: 0.0
    return Airframe(
        cfdSpeed = n("cfdSpeed"),
        bodyDiameterMm = n("bodyDiameterMm"),
        noseLengthMm = n("noseLengthMm"),
        tabAngleDeg = n("tabAngleDeg"),
        tabForceN = n("tabForceN"),
        tabStationMm = n("tabStationMm"),
        tiltAngleDeg = n("tiltAngleDeg"),
        tiltForceN = n("tiltForceN"),
        tiltStationMm = n("tiltStationMm"),
        servoLagMs = n("servoLagMs"),
        hingeAngleDeg = n("hingeAngleDeg"),
        hingeTorqueKgcm = n("hingeTorqueKgcm"),
        servoStallKgcm = n("servoStallKgcm"),
        motors = (o["motors"] as? JsonArray).orEmpty().mapNotNull { (it as? JsonObject)?.let(::motorOf) },
    )
}

private fun motorOf(o: JsonObject): AirframeMotor {
    fun n(key: String) = o.dbl(key) ?: 0.0
    return AirframeMotor(
        name = o.str("name").orEmpty(),
        massLaunchG = n("massLaunchG"),
        massBurnoutG = n("massBurnoutG"),
        balanceLaunchMm = n("balanceLaunchMm"),
        balanceBurnoutMm = n("balanceBurnoutMm"),
        inertiaLaunch = n("inertiaLaunch"),
        inertiaBurnout = n("inertiaBurnout"),
        thrustN = n("thrustN"),
        topSpeed = n("topSpeed"),
    )
}
