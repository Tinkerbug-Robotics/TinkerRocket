package com.tinkerbug.tinkerrocket.protocol

import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonArray
import kotlinx.serialization.json.JsonObject
import java.security.MessageDigest

/*
 * A .trfw file: one rocket's two firmware images in one file, to share or
 * email (docs/plans/rocket-firmware-bundle.md). Written by
 * tinkerrocket-idf/tools/make_trfw.py. iOS twin: RocketPackage.swift. Both
 * read the shared cases in tests_cpp/fixtures/app_behavior/rocket_package.json.
 *
 * The file is a zip with no compression holding manifest.json (the release
 * manifest's schema, with exactly one bundle) and the two images it names.
 * No compression is what lets a hundred lines read it without a zip library;
 * the manifest's size and SHA-256 for each image catch anything this reader,
 * or the copy that brought the file, got wrong.
 *
 * Android has java.util.zip and does not use it here: [StoredZip] is the same
 * reader as iOS's, so both apps accept and refuse exactly the same files.
 */

/** What reading a package, or its archive, gave: [Ok], or why it [Failed]. */
public sealed interface RocketPackageResult<out T> {
    public data class Ok<out T>(val value: T) : RocketPackageResult<T>
    public data class Failed(val why: RocketPackage.Failure) : RocketPackageResult<Nothing>
}

public object RocketPackage {

    public const val FILE_EXTENSION: String = "trfw"

    /** The file's MIME type, which the manifest's intent filter names (iOS: the exported type). */
    public const val MIME_TYPE: String = "application/vnd.tinkerrocket.trfw"

    public class Contents(
        public val tag: String,
        public val bundle: FirmwareBundle,
        public val oc: ByteArray,
        public val fc: ByteArray,
    ) {
        override fun equals(other: Any?): Boolean =
            other is Contents && other.tag == tag && other.bundle == bundle &&
                other.oc.contentEquals(oc) && other.fc.contentEquals(fc)

        override fun hashCode(): Int =
            ((tag.hashCode() * 31 + bundle.hashCode()) * 31 + oc.contentHashCode()) * 31 +
                fc.contentHashCode()

        override fun toString(): String =
            "Contents(tag=$tag, bundle=$bundle, oc=${oc.size} B, fc=${fc.size} B)"
    }

    /**
     * Why a file is not a package the app can use. [raw] is the shared case
     * table's name for it.
     */
    public enum class Failure(public val raw: String) {
        NOT_PACKAGE("not_package"),
        COMPRESSED("compressed"),
        NO_MANIFEST("no_manifest"),
        NOT_ONE_BUNDLE("not_one_bundle"),
        MISSING_IMAGE("missing_image"),
        DAMAGED("damaged");

        public val message: String
            get() = when (this) {
                NOT_PACKAGE ->
                    "This is not a rocket firmware file (.trfw), or it was cut short on the way."
                COMPRESSED ->
                    "This file was compressed after it was made, and the app reads only the file " +
                        "make_trfw.py writes. Send the original .trfw."
                NO_MANIFEST ->
                    "This file has no firmware list this app can read. It may need a newer app."
                NOT_ONE_BUNDLE ->
                    "This file does not hold exactly one rocket's firmware."
                MISSING_IMAGE ->
                    "An image this file lists is not in it."
                DAMAGED ->
                    "An image in this file does not match its checksum: the file is damaged. " +
                        "Get a fresh copy."
            }
    }

    private val lenient = Json { ignoreUnknownKeys = true; isLenient = true }

    /**
     * A zip starts with a local file header. Used to tell a package from a
     * raw image when a single file is picked or handed over.
     */
    public fun looksLikePackage(data: ByteArray): Boolean =
        data.size >= 4 && data[0] == 0x50.toByte() && data[1] == 0x4B.toByte() &&
            data[2] == 0x03.toByte() && data[3] == 0x04.toByte()

    public fun read(data: ByteArray): RocketPackageResult<Contents> {
        val entries = when (val e = StoredZip.entries(data)) {
            is RocketPackageResult.Ok -> e.value
            is RocketPackageResult.Failed -> return e
        }
        val raw = entries["manifest.json"]?.decodeToString()
            ?: return RocketPackageResult.Failed(Failure.NO_MANIFEST)
        val manifest = FirmwareManifest.parse(raw)
            ?: return RocketPackageResult.Failed(Failure.NO_MANIFEST)
        // Counted as written, too: a second entry the parser dropped as
        // untrustworthy still makes this not one rocket's file.
        val listed = runCatching {
            ((lenient.parseToJsonElement(raw) as? JsonObject)?.get("bundles") as? JsonArray)?.size
        }.getOrNull()
        val bundle = manifest.bundles.singleOrNull()
        if (listed != 1 || bundle == null) return RocketPackageResult.Failed(Failure.NOT_ONE_BUNDLE)
        val oc = entries[bundle.oc.file]
        val fc = entries[bundle.fc.file]
        if (oc == null || fc == null) return RocketPackageResult.Failed(Failure.MISSING_IMAGE)
        for ((bytes, image) in listOf(oc to bundle.oc, fc to bundle.fc)) {
            if (bytes.size.toLong() != image.sizeBytes || sha256(bytes) != image.sha256) {
                return RocketPackageResult.Failed(Failure.DAMAGED)
            }
        }
        return RocketPackageResult.Ok(Contents(manifest.tag, bundle, oc, fc))
    }

    private fun sha256(d: ByteArray): String =
        MessageDigest.getInstance("SHA-256").digest(d).joinToString("") {
            (it.toInt() and 0xFF).toString(16).padStart(2, '0')
        }
}

/**
 * The entries of a zip whose every entry is stored (method 0), read through
 * the central directory, which gives each entry's size even when its local
 * header defers it to a data descriptor. Zip64 is not read: a package is two
 * images of a few megabytes. iOS twin: `StoredZip` in RocketPackage.swift,
 * line for line; offsets are Longs so a 32-bit field cannot overflow.
 */
public object StoredZip {

    public fun entries(d: ByteArray): RocketPackageResult<Map<String, ByteArray>> {
        val size = d.size.toLong()
        fun u16(o: Long): Long? =
            if (o >= 0 && o + 2 <= size) {
                (d[o.toInt()].toLong() and 0xFF) or ((d[o.toInt() + 1].toLong() and 0xFF) shl 8)
            } else {
                null
            }
        fun u32(o: Long): Long? {
            val lo = u16(o) ?: return null
            val hi = u16(o + 2) ?: return null
            return lo or (hi shl 16)
        }
        val notPackage = RocketPackageResult.Failed(RocketPackage.Failure.NOT_PACKAGE)

        // The end-of-central-directory record: 22 bytes plus a comment of up
        // to 65,535, so it is searched for from the end.
        var eocd: Long? = null
        var i = size - 22
        while (i >= 0 && i >= size - 22 - 0xFFFF) {
            if (u32(i) == 0x0605_4B50L) { eocd = i; break }
            i -= 1
        }
        val e = eocd ?: return notPackage
        val count = u16(e + 10) ?: return notPackage
        val cdOffset = u32(e + 16) ?: return notPackage
        if (cdOffset == 0xFFFF_FFFFL) return notPackage

        val out = LinkedHashMap<String, ByteArray>()
        var p = cdOffset
        repeat(count.toInt()) {
            if (u32(p) != 0x0201_4B50L) return notPackage
            val method = u16(p + 10) ?: return notPackage
            val compressed = u32(p + 20) ?: return notPackage
            val entrySize = u32(p + 24) ?: return notPackage
            val nameLen = u16(p + 28) ?: return notPackage
            val extraLen = u16(p + 30) ?: return notPackage
            val commentLen = u16(p + 32) ?: return notPackage
            val local = u32(p + 42) ?: return notPackage
            if (p + 46 + nameLen > size) return notPackage
            val name = d.copyOfRange((p + 46).toInt(), (p + 46 + nameLen).toInt()).decodeToString()
            p += 46 + nameLen + extraLen + commentLen
            // A directory entry holds nothing.
            if (name.endsWith("/")) return@repeat
            if (method != 0L || compressed != entrySize) {
                return RocketPackageResult.Failed(RocketPackage.Failure.COMPRESSED)
            }
            if (u32(local) != 0x0403_4B50L) return notPackage
            val lName = u16(local + 26) ?: return notPackage
            val lExtra = u16(local + 28) ?: return notPackage
            val start = local + 30 + lName + lExtra
            if (start + entrySize > size) return notPackage
            out[name] = d.copyOfRange(start.toInt(), (start + entrySize).toInt())
        }
        return RocketPackageResult.Ok(out)
    }
}
