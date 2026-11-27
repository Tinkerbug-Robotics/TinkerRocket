package com.tinkerbug.tinkerrocket.app

import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.material3.Text
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.setValue
import androidx.compose.ui.Modifier
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.platform.testTag
import androidx.compose.ui.semantics.SemanticsActions
import androidx.compose.ui.test.SemanticsMatcher
import androidx.compose.ui.test.junit4.createComposeRule
import androidx.compose.ui.test.onAllNodesWithText
import androidx.compose.ui.test.onNodeWithTag
import androidx.compose.ui.test.performClick
import androidx.compose.ui.test.performTouchInput
import androidx.compose.ui.unit.dp
import androidx.test.ext.junit.runners.AndroidJUnit4
import org.junit.Assert.assertEquals
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith

/**
 * Hold-and-drag reorder (the pre-flight Step Menu and a rocket's checklist):
 * a drag past neighbors commits ONE move on the drop, a tap stays a tap, and
 * TalkBack gets Move up / Move down instead of the drag.
 */
@RunWith(AndroidJUnit4::class)
class ReorderableColumnTest {

    @get:Rule val compose = createComposeRule()

    private var items by mutableStateOf(listOf("A", "B", "C"))
    private val moves = mutableListOf<Triple<String, Int, Int>>()
    private var taps = 0

    private fun show() {
        compose.setContent {
            ReorderableColumn(
                items = items,
                key = { it },
                onMove = { item, from, to ->
                    moves += Triple(item, from, to)
                    items = items.toMutableList().apply { add(to, removeAt(from)) }
                },
            ) { item, _, _ ->
                Text(
                    item,
                    Modifier.fillMaxWidth().height(48.dp).testTag("row-$item")
                        .clickable { taps++ },
                )
            }
        }
    }

    /** Long-press [tag], then pull it by [rows] row heights in small steps. */
    private fun holdAndDrag(tag: String, rows: Float) {
        compose.onNodeWithTag(tag).performTouchInput {
            down(center)
            advanceEventTime(viewConfiguration.longPressTimeoutMillis + 100)
            repeat(20) { moveBy(Offset(0f, height * rows / 20f)) }
            up()
        }
        compose.waitForIdle()
    }

    @Test
    fun holdAndDrag_movesTheRowOnTheDrop() {
        show()
        holdAndDrag("row-A", rows = 2.2f)
        assertEquals(listOf(Triple("A", 0, 2)), moves)
        assertEquals(listOf("B", "C", "A"), items)

        holdAndDrag("row-A", rows = -1.2f)
        assertEquals(Triple("A", 2, 1), moves.last())
        assertEquals(listOf("B", "A", "C"), items)
    }

    @Test
    fun aDropWhereItStarted_movesNothing_andATapIsStillATap() {
        show()
        holdAndDrag("row-B", rows = 0.3f)   // under half a row: no swap
        compose.onNodeWithTag("row-C").performClick()
        compose.waitForIdle()
        assertEquals(emptyList<Triple<String, Int, Int>>(), moves)
        assertEquals(listOf("A", "B", "C"), items)
        assertEquals(1, taps)
    }

    @Test
    fun talkBack_movesARowWithoutTheDrag() {
        show()
        val rows = compose.onAllNodesWithText("A").fetchSemanticsNodes()
        assertEquals(1, rows.size)
        val withActions = compose.onAllNodes(
            SemanticsMatcher.keyIsDefined(SemanticsActions.CustomActions),
        ).fetchSemanticsNodes()
        // First row: Move down only; middle: both; last: Move up only.
        assertEquals(
            listOf(listOf("Move down"), listOf("Move up", "Move down"), listOf("Move up")),
            withActions.map { n -> n.config[SemanticsActions.CustomActions].map { it.label } },
        )
        compose.runOnIdle {
            withActions[0].config[SemanticsActions.CustomActions].single().action()
        }
        compose.waitForIdle()
        assertEquals(listOf(Triple("A", 0, 1)), moves)
        assertEquals(listOf("B", "A", "C"), items)
    }
}
