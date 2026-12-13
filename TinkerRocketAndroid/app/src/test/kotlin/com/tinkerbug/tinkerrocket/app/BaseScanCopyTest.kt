package com.tinkerbug.tinkerrocket.app

import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Test

/**
 * The words the dashboard shows while the base station scans for noise
 * ("bscn"). Pinned verbatim here and in iOS BaseScanCopyTests: change both or
 * neither.
 */
class BaseScanCopyTest {

    @Test
    fun title() {
        assertEquals("Base station scanning", BaseScanCopy.TITLE)
    }

    @Test
    fun `detail says it carries on after the scan`() {
        assertEquals(
            "Checking the band for radio noise. It carries on after the scan, in about 8 s.",
            BaseScanCopy.detail(8),
        )
        assertEquals(
            "Checking the band for radio noise. It carries on after the scan, in about 1 s.",
            BaseScanCopy.detail(1),
        )
    }

    @Test
    fun `no scan, no banner`() {
        assertNull(BaseScanCopy.detail(null))
        assertNull(BaseScanCopy.detail(0))
        assertNull(BaseScanCopy.detail(-1))
    }
}
