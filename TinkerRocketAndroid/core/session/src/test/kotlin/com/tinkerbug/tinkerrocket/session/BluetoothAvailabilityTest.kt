package com.tinkerbug.tinkerrocket.session

import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertNotNull
import kotlin.test.assertNull
import kotlin.test.assertTrue

/**
 * #1413. The states themselves need a phone with its radio off or its grant
 * revoked, which no unit test can arrange — so what is pinned here is the part
 * that can be: which state a set of facts means, what gets said about it, and
 * which of the two system switches to offer.
 */
class BluetoothAvailabilityTest {

    @Test
    fun `a missing adapter outranks everything else`() {
        // Nothing to permit and nothing to switch on, so neither of the other
        // two answers would be actionable.
        assertEquals(
            BluetoothAvailability.NO_ADAPTER,
            BluetoothAvailability.of(hasAdapter = false, adapterOn = false, nearby = NearbyDevices.REFUSED_FOR_GOOD),
        )
        assertEquals(
            BluetoothAvailability.NO_ADAPTER,
            BluetoothAvailability.of(hasAdapter = false, adapterOn = true, nearby = NearbyDevices.ALLOWED),
        )
    }

    @Test
    fun `a denied grant outranks the adapter state`() {
        // On API 31+ the adapter cannot be read reliably without the grant, so
        // reporting "off" here would be a guess presented as a fact.
        assertEquals(
            BluetoothAvailability.PERMISSION_DENIED,
            BluetoothAvailability.of(hasAdapter = true, adapterOn = true, nearby = NearbyDevices.REFUSED_FOR_GOOD),
        )
        assertEquals(
            BluetoothAvailability.PERMISSION_DENIED,
            BluetoothAvailability.of(hasAdapter = true, adapterOn = false, nearby = NearbyDevices.REFUSED_FOR_GOOD),
        )
    }

    @Test
    fun `an adapter that is present and permitted but off says so`() {
        assertEquals(
            BluetoothAvailability.ADAPTER_OFF,
            BluetoothAvailability.of(hasAdapter = true, adapterOn = false, nearby = NearbyDevices.ALLOWED),
        )
    }

    @Test
    fun `everything in order is ready`() {
        assertEquals(
            BluetoothAvailability.READY,
            BluetoothAvailability.of(hasAdapter = true, adapterOn = true, nearby = NearbyDevices.ALLOWED),
        )
    }

    /** Nothing is asked as the app opens (user, 2026-12-30): the scan does that. */
    @Test
    fun `never asked and refused once are not a denial`() {
        for ((answer, state) in listOf(
            NearbyDevices.NOT_ASKED to BluetoothAvailability.NOT_ASKED,
            NearbyDevices.REFUSED to BluetoothAvailability.PERMISSION_REFUSED,
        )) {
            assertEquals(state, BluetoothAvailability.of(hasAdapter = true, adapterOn = false, nearby = answer))
        }
        assertNull(BluetoothAvailability.NOT_ASKED.advice, "nothing has gone wrong yet")
        assertEquals("Not connected", BluetoothAvailability.NOT_ASKED.headline)
    }

    @Test
    fun `only the actionable states give advice`() {
        assertNotNull(BluetoothAvailability.ADAPTER_OFF.advice)
        assertNotNull(BluetoothAvailability.PERMISSION_DENIED.advice)
        assertNull(BluetoothAvailability.READY.advice)
        assertNull(BluetoothAvailability.UNKNOWN.advice)
        assertNull(
            BluetoothAvailability.NO_ADAPTER.advice,
            "there is no fix for the reader to apply, so say nothing",
        )
    }

    @Test
    fun `each blocked state offers the switch that actually fixes it`() {
        // The adapter needs the system dialog; the grant needs the app's own
        // settings page. Sending either to the other's destination is a dead
        // end dressed up as a fix.
        assertEquals(BluetoothFix.ENABLE_BLUETOOTH, BluetoothAvailability.ADAPTER_OFF.fix)
        assertEquals(BluetoothFix.APP_SETTINGS, BluetoothAvailability.PERMISSION_DENIED.fix)
        assertEquals(BluetoothFix.NONE, BluetoothAvailability.READY.fix)
        assertEquals(BluetoothFix.NONE, BluetoothAvailability.NO_ADAPTER.fix)
        assertEquals(BluetoothFix.NONE, BluetoothAvailability.UNKNOWN.fix)
    }

    @Test
    fun `a state with advice always has a button, and one without never does`() {
        for (state in BluetoothAvailability.entries) {
            // Scan itself is the button: it asks again.
            if (state == BluetoothAvailability.PERMISSION_REFUSED) continue
            if (state.advice == null) {
                assertEquals(BluetoothFix.NONE, state.fix, "$state says nothing, so must offer nothing")
            } else {
                assertNotNull(state.fix.label, "$state gives advice, so must offer the switch for it")
            }
        }
    }

    @Test
    fun `only ready can scan, or once the phone has asked`() {
        val can = setOf(
            BluetoothAvailability.READY, BluetoothAvailability.NOT_ASKED, BluetoothAvailability.PERMISSION_REFUSED,
        )
        for (state in BluetoothAvailability.entries) {
            assertEquals(state in can, state.canScan, "$state must not start a scan that cannot run")
        }
    }

    @Test
    fun `every state has a headline`() {
        for (state in BluetoothAvailability.entries) {
            assertTrue(state.headline.isNotBlank(), "$state needs something beside the dot")
        }
        // The pill shows this instead of the stale scanner message when
        // Bluetooth is the thing that is wrong.
        assertEquals("Bluetooth is off", BluetoothAvailability.ADAPTER_OFF.headline)
    }
}
