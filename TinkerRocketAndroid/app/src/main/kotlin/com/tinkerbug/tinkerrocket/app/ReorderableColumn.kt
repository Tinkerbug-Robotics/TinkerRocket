package com.tinkerbug.tinkerrocket.app

import androidx.compose.foundation.background
import androidx.compose.foundation.gestures.detectDragGesturesAfterLongPress
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.material3.CardDefaults
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.key
import androidx.compose.runtime.mutableFloatStateOf
import androidx.compose.runtime.mutableIntStateOf
import androidx.compose.runtime.mutableStateMapOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.rememberUpdatedState
import androidx.compose.runtime.setValue
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.shadow
import androidx.compose.ui.graphics.graphicsLayer
import androidx.compose.ui.hapticfeedback.HapticFeedbackType
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.layout.onSizeChanged
import androidx.compose.ui.platform.LocalHapticFeedback
import androidx.compose.ui.semantics.CustomAccessibilityAction
import androidx.compose.ui.semantics.customActions
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.unit.dp
import androidx.compose.ui.zIndex

/**
 * A short list whose rows reorder by HOLD AND DRAG: long-press a row, pull it
 * up or down, and the rows it crosses step aside; the drop commits ONE move,
 * [onMove] (item, pickup index, drop index).  Nothing moves in the store
 * while the finger is down, so a drag that ends where it began writes nothing.
 *
 * A plain Column (these lists sit inside a scrolling page, and are a few
 * dozen rows at most), so no auto-scroll at the edges.  The gesture lives on
 * the Column, not the rows: the Column does not move during a drag, so the
 * pointer's coordinates stay steady while rows swap slots under it.  Rows
 * keep their own taps and buttons — a tap is not a long press, and a drag
 * started past the touch slop scrolls the page as before.
 *
 * TalkBack users get "Move up" / "Move down" actions on each row in place of
 * the drag (#624: every control reachable without sight).
 */
@Composable
internal fun <T> ReorderableColumn(
    items: List<T>,
    key: (T) -> Any,
    onMove: (item: T, fromIndex: Int, toIndex: Int) -> Unit,
    modifier: Modifier = Modifier,
    row: @Composable (item: T, index: Int, dragging: Boolean) -> Unit,
) {
    val keys = items.map(key)
    val byKey = items.associateBy(key)
    val currentKeys by rememberUpdatedState(keys)
    val currentByKey by rememberUpdatedState(byKey)
    val currentOnMove by rememberUpdatedState(onMove)
    val haptics = LocalHapticFeedback.current

    // Row heights in px, by key (rows sit edge to edge: no spacing).
    val heights = remember { mutableStateMapOf<Any, Int>() }
    // The order on screen while dragging, and after the drop until the store
    // catches up (shown only while the store's keys are still [dragBase]).
    var dragOrder by remember { mutableStateOf<List<Any>?>(null) }
    var dragBase by remember { mutableStateOf<List<Any>?>(null) }
    var dragKey by remember { mutableStateOf<Any?>(null) }
    var dragOffset by remember { mutableFloatStateOf(0f) }
    var pickupIndex by remember { mutableIntStateOf(-1) }

    val shown: List<Any> = dragOrder
        ?.takeIf { dragKey != null || keys == dragBase }
        ?.filter { it in byKey }
        ?: keys
    val currentShown by rememberUpdatedState(shown)
    // The store caught up (or the list changed): forget the local order, so
    // a later list that happens to equal [dragBase] cannot bring it back.
    LaunchedEffect(keys) {
        if (dragKey == null && keys != dragBase) {
            dragOrder = null
            dragBase = null
        }
    }

    fun endDrag() {
        val k = dragKey ?: return
        val order = dragOrder.orEmpty()
        val to = order.indexOf(k)
        val from = pickupIndex
        dragKey = null
        dragOffset = 0f
        val item = currentByKey[k]
        if (item != null && from >= 0 && to >= 0 && to != from) {
            currentOnMove(item, from, to)
        } else {
            dragOrder = null   // dropped where it started: show the store's order
        }
    }

    Column(
        modifier.pointerInput(Unit) {
            detectDragGesturesAfterLongPress(
                onDragStart = { at ->
                    val order = currentShown
                    var top = 0f
                    val hit = order.indexOfFirst { k ->
                        val h = heights[k] ?: 0
                        val inside = at.y >= top && at.y < top + h
                        top += h
                        inside
                    }
                    if (hit >= 0) {
                        dragOrder = order
                        dragBase = currentKeys
                        dragKey = order[hit]
                        pickupIndex = hit
                        dragOffset = 0f
                        haptics.performHapticFeedback(HapticFeedbackType.LongPress)
                    }
                },
                onDrag = { change, amount ->
                    val k = dragKey ?: return@detectDragGesturesAfterLongPress
                    change.consume()
                    val order = dragOrder.orEmpty().toMutableList()
                    var i = order.indexOf(k)
                    if (i < 0) return@detectDragGesturesAfterLongPress
                    var offset = dragOffset + amount.y
                    // Swap with a neighbor once the row is past half of it; the
                    // row's slot then moves by that neighbor's height, so the
                    // offset gives it back and the row stays under the finger.
                    while (true) {
                        if (offset > 0 && i < order.lastIndex) {
                            val h = heights[order[i + 1]] ?: break
                            if (offset <= h / 2f) break
                            order[i] = order[i + 1].also { order[i + 1] = order[i] }
                            offset -= h
                            i++
                        } else if (offset < 0 && i > 0) {
                            val h = heights[order[i - 1]] ?: break
                            if (-offset <= h / 2f) break
                            order[i] = order[i - 1].also { order[i - 1] = order[i] }
                            offset += h
                            i--
                        } else {
                            break
                        }
                    }
                    dragOrder = order
                    dragOffset = offset
                },
                onDragEnd = { endDrag() },
                onDragCancel = { endDrag() },
            )
        },
    ) {
        shown.forEachIndexed { index, k ->
            val item = byKey[k] ?: return@forEachIndexed
            key(k) {
                val dragging = k == dragKey
                Box(
                    Modifier
                        .fillMaxWidth()
                        .onSizeChanged { heights[k] = it.height }
                        .zIndex(if (dragging) 1f else 0f)
                        .graphicsLayer { translationY = if (dragging) dragOffset else 0f }
                        .then(
                            if (dragging) {
                                Modifier
                                    .shadow(6.dp)
                                    .background(CardDefaults.cardColors().containerColor)
                            } else {
                                Modifier
                            },
                        )
                        .semantics {
                            customActions = buildList {
                                if (index > 0) {
                                    add(
                                        CustomAccessibilityAction("Move up") {
                                            currentOnMove(item, index, index - 1); true
                                        },
                                    )
                                }
                                if (index < shown.lastIndex) {
                                    add(
                                        CustomAccessibilityAction("Move down") {
                                            currentOnMove(item, index, index + 1); true
                                        },
                                    )
                                }
                            }
                        },
                ) {
                    row(item, index, dragging)
                }
            }
        }
    }
}
