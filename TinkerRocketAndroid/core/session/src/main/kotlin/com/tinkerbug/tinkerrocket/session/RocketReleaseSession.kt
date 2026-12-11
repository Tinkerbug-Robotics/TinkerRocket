package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.AppEdition
import com.tinkerbug.tinkerrocket.protocol.EspImage
import com.tinkerbug.tinkerrocket.protocol.FirmwareBundle
import com.tinkerbug.tinkerrocket.protocol.FirmwareCatalog
import com.tinkerbug.tinkerrocket.protocol.FirmwareFetch
import com.tinkerbug.tinkerrocket.protocol.FirmwareImage
import com.tinkerbug.tinkerrocket.protocol.FirmwareManifest
import com.tinkerbug.tinkerrocket.protocol.FirmwareRelease
import com.tinkerbug.tinkerrocket.protocol.FirmwareRepository
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Job
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch

/**
 * The published release's pair for the rocket in front of you: find it, get
 * both images' bytes, or keep them on the phone for a field with no signal
 * (docs/plans/rocket-firmware-bundle.md, Phase 2). iOS twin:
 * `Models/RocketReleaseSession.swift`.
 *
 * [FirmwareCatalogSession] does the same for one image, and this follows its
 * rules: a cached catalog when GitHub cannot be reached, bytes proven against
 * the manifest before they are handed back, and no guessing at a board that
 * is not known. It ends at [State.Downloaded]; the rocket update card puts the
 * bytes through the same checks as two files picked by hand.
 *
 * Built like [FirmwareCatalogSession] rather than like the iOS class: the
 * scope, the cache and the [edition] are handed in (iOS defaults them to the
 * app's own), because this module cannot see the app's storage or BuildConfig.
 */
public class RocketReleaseSession(
    private val repository: FirmwareRepository,
    private val scope: CoroutineScope,
    /** Where downloaded firmware is kept, or null for a session that keeps nothing. */
    private val cache: FirmwareCache? = null,
    /** The store edition offers the Beetle's pair only (FirmwareCatalog.bundle). */
    private val edition: AppEdition = AppEdition.DEV,
) {
    public sealed interface State {
        public data object Idle : State
        public data object Checking : State

        /**
         * A release was found. [bundle] is the pair for this rocket, or null:
         * [boardKnown] then says whether that is because the release has no
         * pair for this board or because the board is not known. [held] is the
         * SHAs already on the phone. [alreadyRunning]: both computers run the
         * pair's versions now.
         */
        public data class Ready(
            val release: FirmwareRelease,
            val bundle: FirmwareBundle?,
            val boardKnown: Boolean,
            val offline: Boolean,
            val held: Set<String>,
            val alreadyRunning: Boolean,
        ) : State

        /** Fetching image [index] of 2, to flash or to keep. */
        public data class Downloading(
            val image: FirmwareImage,
            val index: Int,
            val keepOnly: Boolean,
        ) : State

        /** Both images, matched against the manifest. Terminal. */
        public class Downloaded(
            public val release: FirmwareRelease,
            public val bundle: FirmwareBundle,
            public val oc: ByteArray,
            public val fc: ByteArray,
        ) : State {
            override fun equals(other: Any?): Boolean =
                other is Downloaded && other.release == release && other.bundle == bundle &&
                    other.oc.contentEquals(oc) && other.fc.contentEquals(fc)

            override fun hashCode(): Int =
                (bundle.hashCode() * 31 + oc.contentHashCode()) * 31 + fc.contentHashCode()

            override fun toString(): String =
                "Downloaded(${release.tag}, oc=${oc.size} B, fc=${fc.size} B)"
        }

        /** Both images are on the phone for offline use. Terminal. */
        public data class Kept(
            val release: FirmwareRelease,
            val bundle: FirmwareBundle,
            val bytesHeld: Long,
        ) : State

        public data class Failed(val reason: String) : State
    }

    private val _state = MutableStateFlow<State>(State.Idle)
    public val state: StateFlow<State> = _state.asStateFlow()

    private var job: Job? = null
    private var release: FirmwareRelease? = null
    private var manifest: FirmwareManifest? = null

    /**
     * Look for the pair for an out computer on [ocBoard] (its provisioned
     * board), falling back to the board its running version names.
     */
    public fun check(ocBoard: String?, runningOc: String, runningFc: String) {
        job?.cancel()
        _state.value = State.Checking
        job = scope.launch {
            val fetched = repository.latestManifest()
            if (!isActive) return@launch
            val offline = fetched == null
            val found = if (fetched != null) {
                cache?.putCatalog(fetched)
                fetched.release to fetched.manifest
            } else {
                cache?.catalog()
            }
            if (found == null) {
                _state.value = State.Failed(
                    "Could not reach the firmware releases, and nothing has been downloaded " +
                        "on this phone yet. Check the connection, or fetch a release before " +
                        "leaving for the field.",
                )
                return@launch
            }
            val (rel, m) = found
            release = rel
            manifest = m
            val board = ocBoard?.trim()?.ifEmpty { null } ?: EspImage.boardSuffix(runningOc)
            val bundle = FirmwareCatalog.bundle(m, board, edition)
            _state.value = State.Ready(
                release = rel,
                bundle = bundle,
                boardKnown = board != null,
                offline = offline,
                held = cache?.heldShas() ?: emptySet(),
                alreadyRunning = bundle != null &&
                    bundle.oc.version == runningOc && bundle.fc.version == runningFc,
            )
        }
    }

    /**
     * Both images' bytes, from the phone when it holds them, else from the
     * release. [keepOnly] stores them and ends at [State.Kept] instead.
     */
    public fun download(bundle: FirmwareBundle, keepOnly: Boolean = false) {
        val rel = release ?: run {
            _state.value = State.Failed("No release selected. Check for a release first.")
            return
        }
        if (keepOnly && cache == null) {
            _state.value = State.Failed("This device has nowhere to keep downloads.")
            return
        }
        job?.cancel()
        // At once, so the card leaves the release view while the phone's copy
        // is read and checked.
        _state.value = State.Downloading(bundle.oc, 1, keepOnly)
        val keep = (manifest?.images ?: listOf(bundle.oc, bundle.fc)).map { it.sha256 }.toSet()
        job = scope.launch {
            val got = mutableListOf<ByteArray>()
            for ((i, image) in listOf(bundle.oc, bundle.fc).withIndex()) {
                if (!isActive) return@launch
                // Re-hashed on the way out, so not a shortcut past the check.
                val held = cache?.image(image)
                if (held != null) {
                    got += held
                    continue
                }
                _state.value = State.Downloading(image, i + 1, keepOnly)
                when (val r = repository.download(rel, image)) {
                    is FirmwareFetch.Ok -> {
                        cache?.putImage(image, r.bytes)
                        got += r.bytes
                    }
                    is FirmwareFetch.Unreachable -> {
                        _state.value = State.Failed("Download did not finish: ${r.reason}")
                        return@launch
                    }
                    is FirmwareFetch.Corrupt -> {
                        _state.value = State.Failed(
                            "Downloaded image does not match the release: ${r.reason}",
                        )
                        return@launch
                    }
                }
            }
            if (!isActive) return@launch
            val store = cache
            if (keepOnly && store != null) {
                // Superseded releases age out; every image of this one stays,
                // whichever device it is for.
                store.prune(keep)
                _state.value = State.Kept(rel, bundle, store.bytesHeld())
            } else {
                _state.value = State.Downloaded(rel, bundle, got[0], got[1])
            }
        }
    }

    public fun reset() {
        job?.cancel()
        job = null
        release = null
        manifest = null
        _state.value = State.Idle
    }
}
