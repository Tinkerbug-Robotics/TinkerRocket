package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.RocketPackage
import com.tinkerbug.tinkerrocket.protocol.RocketPackageResult
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.flow.getAndUpdate

/**
 * A .trfw opened from another app (a share, Gmail, Files) waits here until
 * the firmware screen of a connected rocket picks it up
 * (docs/plans/rocket-firmware-bundle.md). Nothing is flashed from here: the
 * rocket update card reads the file again and checks both images against the
 * rocket in front of it, as for a file picked there. iOS twin:
 * `Models/RocketPackageInbox.swift`; the app holds one, in AppContainer, as
 * iOS holds `RocketPackageInbox.shared`.
 *
 * Two deliberate differences from iOS, both from how Android hands files
 * over. A file is taken by its content, not by a `.trfw` name: a content URI
 * often carries no file name at all, and the intent filter offers the app for
 * any zip or untyped file too, so whatever arrives is read and anything that
 * is not a package is refused with its reason. And the copy is not deleted
 * once read: it belongs to the app that shared it, where iOS removes the copy
 * the system made in this app's own Inbox folder.
 */
public class RocketPackageInbox {

    public class Received(public val name: String, public val data: ByteArray) {
        override fun equals(other: Any?): Boolean =
            other is Received && other.name == name && other.data.contentEquals(data)

        override fun hashCode(): Int = name.hashCode() * 31 + data.contentHashCode()

        override fun toString(): String = "Received($name, ${data.size} B)"
    }

    private val _pending = MutableStateFlow<Received?>(null)

    /** The file waiting for a rocket, if any. */
    public val pending: StateFlow<Received?> = _pending.asStateFlow()

    private val _notice = MutableStateFlow<String?>(null)

    /** What to tell the user now that a file arrived, for the app's dialog. */
    public val notice: StateFlow<String?> = _notice.asStateFlow()

    public fun dismissNotice() {
        _notice.value = null
    }

    /**
     * Take a file another app handed over, already read: [data] is null when
     * it could not be.
     */
    public fun receive(name: String, data: ByteArray?) {
        if (data == null) {
            _notice.value = "Could not read $name."
            return
        }
        when (val r = RocketPackage.read(data)) {
            is RocketPackageResult.Failed -> {
                _pending.value = null
                _notice.value = r.why.message
            }
            is RocketPackageResult.Ok -> {
                val c = r.value
                _pending.value = Received(name, data)
                // Android reaches the firmware screen from the rocket's
                // dashboard (its Firmware button); iOS says "Settings >
                // Firmware update", which is where it lives there.
                _notice.value = "Firmware for a ${productName(c.bundle.product)} " +
                    "${c.bundle.board.uppercase()} (${c.tag}) is ready. Connect to the rocket " +
                    "and tap Firmware on its dashboard to install it."
            }
        }
    }

    /** The waiting file, handed to the firmware screen once. */
    public fun take(): Received? = _pending.getAndUpdate { null }

    public companion object {
        public fun productName(product: String): String = when (product) {
            "tinker-mantis" -> "Tinker-Mantis"
            "tinker-beetle" -> "Tinker-Beetle"
            else -> product
        }
    }
}
