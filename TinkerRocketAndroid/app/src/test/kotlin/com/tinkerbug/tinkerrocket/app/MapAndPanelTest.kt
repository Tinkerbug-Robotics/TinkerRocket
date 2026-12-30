package com.tinkerbug.tinkerrocket.app

import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.requiredSize
import androidx.compose.foundation.layout.wrapContentSize
import androidx.compose.material3.Text
import androidx.compose.runtime.CompositionLocalProvider
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.geometry.Rect
import androidx.compose.ui.platform.LocalDensity
import androidx.compose.ui.platform.testTag
import androidx.compose.ui.test.junit4.createComposeRule
import androidx.compose.ui.test.onNodeWithTag
import androidx.compose.ui.unit.Density
import androidx.compose.ui.unit.DpSize
import androidx.compose.ui.unit.dp
import androidx.test.ext.junit.runners.AndroidJUnit4
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.annotation.Config

/**
 * A map with the Saved Landings under it (#2157 `GAP-E4`).  On a phone on its
 * side the list took the height and left the map none: there it stands beside
 * the map.  The map itself is not built anew for a turn, which would lose
 * where it was moved to.
 */
@RunWith(AndroidJUnit4::class)
@Config(qualifiers = "w900dp-h900dp-mdpi")
class MapAndPanelTest {

    @get:Rule val compose = createComposeRule()

    private var shape by mutableStateOf(DpSize(411.dp, 800.dp))
    private var scale by mutableStateOf(1f)
    private var rows by mutableStateOf(4)
    private var mapsBuilt = 0

    private fun show() {
        compose.setContent {
            CompositionLocalProvider(LocalDensity provides Density(scale)) {
                MapAndPanel(
                    Modifier.wrapContentSize(Alignment.TopStart, unbounded = true).requiredSize(shape * (1f / scale)),
                    map = {
                        remember { mapsBuilt++ }
                        Box(Modifier.fillMaxSize().testTag("map"))
                    },
                    panel = { Column(Modifier.testTag("panel")) { repeat(rows) { Text("Landing $it") } } },
                )
            }
        }
    }

    private fun bounds(tag: String): Rect {
        compose.waitForIdle()
        return compose.onNodeWithTag(tag).fetchSemanticsNode().boundsInRoot
    }

    @Test
    fun upright_theListIsUnderTheMap() {
        show()
        val (map, panel) = bounds("map") to bounds("panel")
        assertEquals(listOf(0f, 0f, 411f), listOf(map.left, map.top, map.width))
        assertEquals("the map has what the list leaves", 800f, map.height + panel.height)
        assertEquals(map.bottom, panel.top)
    }

    @Test
    fun onItsSide_theListIsBesideTheMap() {
        shape = DpSize(632.dp, 336.dp)
        show()
        val (map, panel) = bounds("map") to bounds("panel")
        assertEquals("the map has the whole height", listOf(0f, 336f, 332f), listOf(map.top, map.height, map.width))
        assertEquals("the list is at its right", listOf(332f, 0f), listOf(panel.left, panel.top))
        // A narrow one gives the list no more than half.
        shape = DpSize(420.dp, 300.dp)
        assertEquals(listOf(210f, 300f), listOf(bounds("map").width, bounds("map").height))
    }

    /** With more landings than there is room for, the list scrolls and the map keeps a height. */
    @Test
    fun aLongList_leavesTheMapItsHeight() {
        rows = 60
        for (size in listOf(DpSize(632.dp, 336.dp), DpSize(411.dp, 800.dp), DpSize(411.dp, 380.dp))) {
            shape = size
            if (mapsBuilt == 0) show()
            val map = bounds("map")
            assertTrue("$size: the map is $map", map.height >= size.height.value / 3 && map.width >= size.width.value / 2)
        }
    }

    /** MapLibre reads how fine the display is once, as a map is built. */
    @Test
    fun aTurn_keepsTheMap_andAnotherDisplaySizeBuildsItAnew() {
        show()
        for (size in listOf(DpSize(632.dp, 336.dp), DpSize(411.dp, 800.dp), DpSize(400.dp, 360.dp))) {
            shape = size
            compose.waitForIdle()
        }
        assertEquals("turned, and in half a screen", 1, mapsBuilt)
        scale = 1.5f
        compose.waitForIdle()
        assertEquals("a larger display size", 2, mapsBuilt)
    }
}
