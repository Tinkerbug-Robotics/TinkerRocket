package com.tinkerbug.tinkerrocket.app

import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.Button
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.ui.Modifier
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import com.tinkerbug.tinkerrocket.app.theme.LocalUnitSystem
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.SyncState
import com.tinkerbug.tinkerrocket.session.BoardQuestion
import com.tinkerbug.tinkerrocket.session.BoardText
import com.tinkerbug.tinkerrocket.session.DeviceSession

/**
 * The question the sync asks before it sends a rocket's pyro change over pyro
 * settings on the board that this phone neither sent nor read: another phone
 * may have set them (docs/plans/rockets-and-devices.md, "Pyro settings the
 * phone has not seen").  Both sets side by side, channel by channel, and
 * nothing is sent until a person chooses.  The words are [BoardText]'s, the
 * same on iOS (`PyroQuestionSheet`).
 */
@Composable
internal fun PyroQuestionDialog(
    question: ActiveRocketSyncer.PyroQuestion,
    board: String,
    /** The name of the rocket whose change waits. */
    rocket: String,
    /** True: the board's stay, and the rocket takes them. */
    onAnswer: (keepBoards: Boolean) -> Unit,
    /** Put off: the board's settings line keeps the way back ([PyroQuestionLink]). */
    onNotNow: () -> Unit,
) {
    val units = LocalUnitSystem.current
    val quiet = MaterialTheme.colorScheme.onSurfaceVariant
    AlertDialog(
        onDismissRequest = onNotNow,
        title = { Text(BoardText.pyroQuestionTitle(board)) },
        text = {
            Column(Modifier.verticalScroll(rememberScrollState()), verticalArrangement = Arrangement.spacedBy(10.dp)) {
                Text(BoardText.pyroQuestionMessage(rocket), style = MaterialTheme.typography.bodySmall, color = quiet)
                for (row in BoardText.pyroQuestionRows(question.onBoard, question.ofRocket, units)) {
                    // One that is the same on both takes a single quiet line, so
                    // the ones that differ stand out and the buttons stay in sight.
                    Column(Modifier.semantics(mergeDescendants = true) {}) {
                        if (row.differs) {
                            Text(row.channel, style = MaterialTheme.typography.titleSmall)
                            Side(BoardText.PYRO_ON_BOARD, row.onBoard, differs = true)
                            Side(rocket, row.ofRocket, differs = true)
                        } else {
                            Side(row.channel, BoardText.pyroOnBoth(row.onBoard), differs = false)
                        }
                    }
                }
                Text(BoardText.pyroKeepNote(rocket), style = MaterialTheme.typography.bodySmall, color = quiet)
            }
        },
        confirmButton = {
            Column(Modifier.fillMaxWidth(), verticalArrangement = Arrangement.spacedBy(4.dp)) {
                Button(onClick = { onAnswer(false) }, modifier = Modifier.fillMaxWidth()) {
                    Text(BoardText.pyroSendRockets(rocket))
                }
                OutlinedButton(onClick = { onAnswer(true) }, modifier = Modifier.fillMaxWidth()) {
                    Text(BoardText.PYRO_KEEP_BOARDS)
                }
                TextButton(onClick = onNotNow, modifier = Modifier.fillMaxWidth()) { Text("Not now") }
            }
        },
    )
}

/** One side of a channel, or a whole channel that is the same on both: its head and what it has. */
@Composable
private fun Side(head: String, words: String, differs: Boolean) {
    val quiet = MaterialTheme.colorScheme.onSurfaceVariant
    Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
        Text(head, Modifier.width(96.dp), style = MaterialTheme.typography.bodySmall, color = quiet)
        Text(
            words,
            style = MaterialTheme.typography.bodyMedium,
            color = if (differs) MaterialTheme.colorScheme.onSurface else quiet,
            fontWeight = if (differs) FontWeight.SemiBold else FontWeight.Normal,
        )
    }
}

/**
 * The way back to the question for whoever put it off: under the settings line
 * that says the pyro settings were not sent ([state], of the board on
 * [session]).  [BoardQuestions] asks again, over whatever screen is up.
 */
@Composable
internal fun PyroQuestionLink(state: SyncState?, session: DeviceSession) {
    if (state != SyncState.AsksPyro) return
    TextButton(onClick = { session.forgetAsked(BoardQuestion.WHICH_PYRO) }) { Text("Choose Pyro Settings") }
}
