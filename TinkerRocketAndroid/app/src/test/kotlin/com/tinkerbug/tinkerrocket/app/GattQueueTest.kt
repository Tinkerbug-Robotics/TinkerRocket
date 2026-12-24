package com.tinkerbug.tinkerrocket.app

import android.bluetooth.BluetoothGattCallback
import android.bluetooth.BluetoothGattCharacteristic
import android.bluetooth.BluetoothGattService
import android.bluetooth.BluetoothManager
import android.content.Context
import androidx.test.core.app.ApplicationProvider
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.ble.RealBleTransport
import com.tinkerbug.tinkerrocket.session.TrCharacteristic
import kotlinx.coroutines.async
import kotlinx.coroutines.launch
import kotlinx.coroutines.test.TestScope
import kotlinx.coroutines.test.currentTime
import kotlinx.coroutines.test.runCurrent
import kotlinx.coroutines.test.runTest
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.Shadows.shadowOf
import org.robolectric.shadows.ShadowBluetoothGatt
import java.util.UUID

/**
 * A pyro command behind a GATT op that hangs. Every op takes its turn at the
 * link, and one whose callback never comes holds it for 10 s: a test fire
 * queued behind it used to go out then, with the board taking it for fresh.
 * On Robolectric's GATT, since :core:ble has no JVM tests of its own.
 */
@RunWith(AndroidJUnit4::class)
class GattQueueTest {

    private val fire = byteArrayOf(36, 2)

    private suspend fun connected(): Pair<RealBleTransport, ShadowBluetoothGatt> {
        val context = ApplicationProvider.getApplicationContext<Context>()
        val device = context.getSystemService(BluetoothManager::class.java).adapter
            .getRemoteDevice("00:11:22:33:44:55")
        val service = BluetoothGattService(
            UUID.fromString(TrCharacteristic.SERVICE_UUID), BluetoothGattService.SERVICE_TYPE_PRIMARY,
        )
        for (c in TrCharacteristic.entries) {
            service.addCharacteristic(
                BluetoothGattCharacteristic(
                    UUID.fromString(c.uuid),
                    BluetoothGattCharacteristic.PROPERTY_WRITE or BluetoothGattCharacteristic.PROPERTY_READ,
                    BluetoothGattCharacteristic.PERMISSION_WRITE or BluetoothGattCharacteristic.PERMISSION_READ,
                ),
            )
        }
        lateinit var gatt: ShadowBluetoothGatt
        shadowOf(device).setGattConnectionInterceptor { g ->
            gatt = shadowOf(g)
            gatt.addDiscoverableService(service)
        }
        val transport = RealBleTransport(context, device, autoConnect = false)
        kotlinx.coroutines.coroutineScope {
            launch { transport.connect() }
            kotlinx.coroutines.yield()
            gatt.notifyConnection(device.address)
        }
        return transport to gatt
    }

    /** Start an op whose callback never comes, and leave the link as it was. */
    private fun TestScope.hang(transport: RealBleTransport, gatt: ShadowBluetoothGatt) {
        val real = gatt.gattCallback
        gatt.setGattCallback(object : BluetoothGattCallback() {})
        launch { runCatching { transport.readRssi() } }
        runCurrent()
        gatt.setGattCallback(real)
    }

    @Test
    fun aCommandWhoseTurnComesTooLate_isNotWritten() = runTest {
        val (transport, gatt) = connected()
        hang(transport, gatt)
        val asked = currentTime
        var turn = 0L
        val sent = async {
            transport.writeIf(TrCharacteristic.COMMAND, fire, withResponse = true) {
                turn = currentTime
                currentTime - asked <= 2_000
            }
        }
        assertEquals(false, sent.await())
        assertEquals("asked when its turn came, not when it was queued", 10_000, turn - asked)
        assertNull(gatt.latestWrittenBytes)
    }

    @Test
    fun aCommandStillWanted_isWritten() = runTest {
        val (transport, gatt) = connected()
        assertEquals(true, transport.writeIf(TrCharacteristic.COMMAND, fire, withResponse = true) { true })
        assertArrayEquals(fire, gatt.latestWrittenBytes)
    }
}
