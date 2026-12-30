package com.tinkerbug.tinkerrocket.protocol

import java.io.File
import java.io.IOException
import java.io.OutputStream
import java.util.zip.CRC32

/*
 * A flight file (.trflight): one flight's logs in one file, to share and to
 * give the analysis page (#2210). iOS twin: FlightFile.swift. The reference is
 * Data_Analysis/flight_report/flight_file.py, and all three make the same
 * bytes of the shared cases in tests_cpp/fixtures/app_behavior/flight_file.json:
 * the file a flyer gets back from the page is the one the phone gave it.
 *
 * The file is a zip with no compression holding manifest.json, the rocket's
 * log, its summary where there is one, and the logs of the base stations that
 * heard the flight, in that order. The manifest says which file is which,
 * whose flight it is on the radio, and how each base station log came to be on
 * the flight. CSVs are left out: they are made from the logs.
 *
 * Nothing in the bytes depends on when or where the file was written: every
 * entry is dated 1980-01-01, the earliest a zip can say.
 *
 * Android has java.util.zip and does not write with it: ZipOutputStream fills
 * the headers its own way (the version, the flags, the date), and the bytes
 * have to be the reference's.
 */
public object FlightFile {

    public const val FILE_EXTENSION: String = "trflight"
    public const val FORMAT: String = "tinkerrocket.flight"
    public const val VERSION: Int = 1
    public const val MANIFEST_NAME: String = "manifest.json"

    /** A base station log on the flight, and how it came to be there. */
    public data class BaseLog(val file: File, val basis: FlightPairing.Basis)

    /** A flight to put in one file. What the app does not know is null. */
    public data class Flight(
        val log: File,
        val summary: File? = null,
        val rocket: String? = null,
        val networkId: Int? = null,
        val rocketId: Int? = null,
        val flightId: Int? = null,
        val baseLogs: List<BaseLog> = emptyList(),
    ) {
        /** The files in the order they go in, after the manifest. */
        public val files: List<File> get() = listOfNotNull(log, summary) + baseLogs.map { it.file }
    }

    /** Why a flight cannot go in one file. It is shared as its files then. */
    public sealed class Failure(message: String) : Exception(message) {
        /** A file's name is not a plain file name. */
        public class Name(public val name: String) : Failure("not a plain file name: $name")

        /** Two files with one name. */
        public class SameName(public val name: String) : Failure("two files named $name")

        public class TooLarge : Failure("too large for a flight file")
    }

    /** The flight file's name: the log's, with its own extension. */
    public fun nameFor(log: File): String = log.nameWithoutExtension + "." + FILE_EXTENSION

    // ── The manifest ────────────────────────────────────────────────────

    private const val BARRED = "/\\:*?\"<>|"

    /** A file name and nothing else: ASCII, no folder, not hidden. */
    public fun plainName(name: String): Boolean {
        if (name.isEmpty() || name.codePointCount(0, name.length) > 200) return false
        if (name.startsWith(".") || name == MANIFEST_NAME) return false
        return name.all { it.code in 0x20..0x7E && it !in BARRED }
    }

    /**
     * A string as the manifest writes it: a quote and a backslash escaped,
     * control characters as \u00xx, everything else as it is. By code point,
     * so a character outside the first 65,536 stays one character.
     */
    private fun quoted(text: String): String {
        val out = StringBuilder("\"")
        var i = 0
        while (i < text.length) {
            val point = text.codePointAt(i)
            when {
                point == '"'.code -> out.append("\\\"")
                point == '\\'.code -> out.append("\\\\")
                point < 0x20 -> out.append("\\u").append(point.toString(16).padStart(4, '0'))
                else -> out.appendCodePoint(point)
            }
            i += Character.charCount(point)
        }
        return out.append('"').toString()
    }

    private fun value(text: String?): String = text?.let(::quoted) ?: "null"

    private fun value(number: Int?): String = number?.toString() ?: "null"

    /** The manifest, written the one way every writer writes it. */
    public fun manifestText(flight: Flight, madeBy: String): String {
        val lines = mutableListOf(
            "{",
            "  \"format\": ${quoted(FORMAT)},",
            "  \"version\": $VERSION,",
            "  \"made_by\": ${quoted(madeBy)},",
            "  \"flight\": {",
            "    \"log\": ${quoted(flight.log.name)},",
            "    \"summary\": ${value(flight.summary?.name)},",
            "    \"rocket\": ${value(flight.rocket)},",
            "    \"network_id\": ${value(flight.networkId)},",
            "    \"rocket_id\": ${value(flight.rocketId)},",
            "    \"flight_id\": ${value(flight.flightId)}",
            "  },",
        )
        if (flight.baseLogs.isEmpty()) {
            lines += "  \"base_logs\": []"
        } else {
            lines += "  \"base_logs\": ["
            flight.baseLogs.forEachIndexed { index, base ->
                val comma = if (index + 1 < flight.baseLogs.size) "," else ""
                lines += "    {\"log\": ${quoted(base.file.name)}, \"basis\": ${quoted(base.basis.key)}}$comma"
            }
            lines += "  ]"
        }
        lines += "}"
        return lines.joinToString("\n") + "\n"
    }

    // ── The zip ─────────────────────────────────────────────────────────

    // 1980-01-01 00:00:00.
    private const val DOS_TIME = 0
    private const val DOS_DATE = 0x0021

    /** An ordinary file: rw-r--r--, 644 in eights. */
    private const val MODE = 0x1A4L shl 16

    /** The most a zip's 32-bit sizes and 16-bit count can say; one less is the most written. */
    private const val MAX_32 = 0xFFFF_FFFFL
    private const val MAX_COUNT = 0xFFFE

    /** Little-endian fields, one after the other. */
    private class Fields(size: Int) {
        val bytes = ByteArray(size)
        private var at = 0

        fun u16(value: Int): Fields {
            bytes[at++] = value.toByte()
            bytes[at++] = (value shr 8).toByte()
            return this
        }

        fun u32(value: Long): Fields {
            for (shift in intArrayOf(0, 8, 16, 24)) bytes[at++] = (value shr shift).toByte()
            return this
        }

        fun raw(more: ByteArray): Fields {
            more.copyInto(bytes, at)
            at += more.size
            return this
        }
    }

    /** What goes before a file's bytes. */
    private fun localHeader(name: ByteArray, crc: Long, size: Long): ByteArray =
        Fields(30 + name.size)
            .u32(0x0403_4B50)
            .u16(20)                  // the zip version a reader needs
            .u16(0)                   // no flags
            .u16(0)                   // stored
            .u16(DOS_TIME)
            .u16(DOS_DATE)
            .u32(crc)
            .u32(size)
            .u32(size)
            .u16(name.size)
            .u16(0)                   // nothing extra
            .raw(name)
            .bytes

    /** A file's line in the list at the end. */
    private fun listed(name: ByteArray, crc: Long, size: Long, offset: Long): ByteArray =
        Fields(46 + name.size)
            .u32(0x0201_4B50)
            .u16(0x0314)              // made on Unix, zip 2.0
            .u16(20)
            .u16(0)
            .u16(0)
            .u16(DOS_TIME)
            .u16(DOS_DATE)
            .u32(crc)
            .u32(size)
            .u32(size)
            .u16(name.size)
            .u16(0)                   // nothing extra
            .u16(0)                   // no comment
            .u16(0)                   // one file, not a set
            .u16(0)
            .u32(MODE)
            .u32(offset)
            .raw(name)
            .bytes

    private fun end(count: Int, listSize: Long, listOffset: Long): ByteArray =
        Fields(22)
            .u32(0x0605_4B50)
            .u16(0)
            .u16(0)
            .u16(count)
            .u16(count)
            .u32(listSize)
            .u32(listOffset)
            .u16(0)                   // no comment
            .bytes

    /** The names that go in, or why they cannot. */
    private fun names(flight: Flight): List<String> {
        val seen = HashSet<String>()
        return flight.files.map { file ->
            val name = file.name
            if (!plainName(name)) throw Failure.Name(name)
            if (!seen.add(name)) throw Failure.SameName(name)
            name
        }
    }

    private class Sum(val crc: Long, val size: Long)

    /** Reads the file through, a piece at a time, to [into] where there is one. */
    private fun read(file: File, piece: ByteArray, into: OutputStream? = null): Sum {
        val crc = CRC32()
        var size = 0L
        file.inputStream().use { stream ->
            while (true) {
                val n = stream.read(piece)
                if (n < 0) break
                crc.update(piece, 0, n)
                into?.write(piece, 0, n)
                size += n
            }
        }
        return Sum(crc.value, size)
    }

    /**
     * Writes the flight's file at [to]. One log at a time, and each a piece at
     * a time: a long flight's log is tens of MB, and a zip says a file's
     * checksum before its bytes, so each is read twice and never held whole.
     * It throws a [Failure], or an IOException for a file that cannot be read
     * or written, and then leaves nothing it wrote at [to].
     */
    @Throws(IOException::class)
    public fun write(flight: Flight, madeBy: String, to: File) {
        val names = names(flight)
        val manifest = manifestText(flight, madeBy).toByteArray(Charsets.UTF_8)
        val stream = to.outputStream()
        var written = false
        try {
            stream.buffered().use { out ->
                val list = ArrayList<ByteArray>()
                var offset = 0L
                fun add(name: String, sum: Sum, body: () -> Unit) {
                    if (sum.size >= MAX_32 || offset >= MAX_32 || list.size >= MAX_COUNT) throw Failure.TooLarge()
                    val raw = name.toByteArray(Charsets.US_ASCII)
                    val header = localHeader(raw, sum.crc, sum.size)
                    out.write(header)
                    body()
                    list.add(listed(raw, sum.crc, sum.size, offset))
                    offset += header.size + sum.size
                }
                val checksum = CRC32().apply { update(manifest) }
                add(MANIFEST_NAME, Sum(checksum.value, manifest.size.toLong())) { out.write(manifest) }
                val piece = ByteArray(64 * 1024)
                for ((name, file) in names.zip(flight.files)) {
                    val said = read(file, piece)
                    add(name, said) {
                        // The header is written: the bytes have to be the ones it speaks of.
                        val copied = read(file, piece, into = out)
                        if (copied.size != said.size || copied.crc != said.crc) {
                            throw IOException("$name changed while it was read")
                        }
                    }
                }
                if (offset >= MAX_32) throw Failure.TooLarge()
                list.forEach(out::write)
                out.write(end(list.size, list.sumOf { it.size.toLong() }, offset))
            }
            written = true
        } finally {
            if (!written) to.delete()
        }
    }
}
