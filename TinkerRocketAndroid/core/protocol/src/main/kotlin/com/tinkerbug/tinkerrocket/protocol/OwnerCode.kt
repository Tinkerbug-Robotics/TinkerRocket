package com.tinkerbug.tinkerrocket.protocol

import java.security.SecureRandom
import javax.crypto.Mac
import javax.crypto.SecretKeyFactory
import javax.crypto.spec.PBEKeySpec
import javax.crypto.spec.SecretKeySpec

/**
 * The owner code (docs/plans/2157-owner-code.md): eight characters that a board
 * with an owner asks of every phone.  The contract with the board is in
 * docs/architecture/protocols.md ("Device ↔ App"), its rules are OwnerGate.h.
 * iOS twin: OwnerCode.swift.  Both apps run the cases of
 * tests_cpp/fixtures/app_behavior/owner_code.json.
 *
 * A code never goes into a log, an export or the console.
 */
public object OwnerCode {
    /** No U, and no I, L or O, which are read as 1, 1 and 0. */
    public const val ALPHABET: String = "0123456789ABCDEFGHJKMNPQRSTVWXYZ"
    public const val LENGTH: Int = 8

    private val dashes = setOf('-', '\u2010', '\u2011', '\u2013', '\u2014')

    /** A new one, from the phone's secure random numbers. */
    public fun make(): String {
        val random = SecureRandom()
        return String(CharArray(LENGTH) { ALPHABET[random.nextInt(ALPHABET.length)] })
    }

    /** "K7QF-2MRX", as it is shown and printed. */
    public fun shown(code: String): String =
        if (code.length == LENGTH) "${code.take(4)}-${code.takeLast(4)}" else code

    /** The code typed as [text], without its dash; null when it is none. */
    public fun parse(text: String): String? =
        text.uppercase().filterNot { it.isWhitespace() || it in dashes }.map(::lookAlike).joinToString("")
            .takeIf { it.length == LENGTH && it.all(ALPHABET::contains) }

    /** The field while it is typed in: the characters a code can have, and the dash. */
    public fun typed(text: String): String {
        find(text)?.let { return shown(it.code) }
        val characters = text.uppercase().map(::lookAlike).filter(ALPHABET::contains).take(LENGTH).joinToString("")
        return if (characters.length > 4) "${characters.take(4)}-${characters.drop(4)}" else characters
    }

    private fun lookAlike(c: Char): Char = when (c) {
        'I', 'L' -> '1'
        'O' -> '0'
        else -> c
    }

    /** [from]: who sent it, when the text says so. */
    public data class Found(val code: String, val from: String?) {
        override fun toString(): String = "Found"
    }

    private const val DASH = "[-\u2010\u2011\u2013\u2014]"

    /** On a line of its own, or behind the code: a field of one line can have spaces for the line breaks. */
    private val sender = Regex("(?im)(?:^|code:\\s*\\S+)\\s*from:[ \\t]*(\\S.*?)\\s*(?:$|In the app, tap Scan)")
    private val candidates = listOf(
        Regex("(?i)code:\\s*([0-9a-z]{4}(?:$DASH| )?[0-9a-z]{4})(?![0-9a-z])"),
        Regex("(?:^|[^0-9A-Za-z])([0-9A-Z]{4}$DASH[0-9A-Z]{4})(?![0-9A-Za-z])"),
    )

    /**
     * The code in a message or a QR code of the app (`OwnerCopy.message`), or
     * in a text that is nothing else.
     */
    public fun find(text: String): Found? {
        val from = sender.find(text)?.groupValues?.get(1)
        val code = parse(text)
            ?: candidates.firstNotNullOfOrNull { one -> one.find(text)?.let { parse(it.groupValues[1]) } }
        return code?.let { Found(it, from) }
    }
}

/**
 * What a board keeps of a code.  Slow to make, on purpose: it is kept beside the
 * code, and never made on the main thread.
 */
public class OwnerKey(public val bytes: ByteArray) {

    /** In the board's Bluetooth broadcast. */
    public val scanLabel: String = hmac("scan".toByteArray()).take(2).toByteArray().toHex()

    /** Behind every command that a base station sends by radio. */
    public val radioMark: ByteArray = hmac("radio".toByteArray()).copyOf(4)

    public fun proof(nonce: ByteArray): ByteArray = hmac("proof".toByteArray() + nonce).copyOf(16)

    private fun hmac(message: ByteArray): ByteArray =
        Mac.getInstance("HmacSHA256").apply { init(SecretKeySpec(bytes, "HmacSHA256")) }.doFinal(message)

    override fun equals(other: Any?): Boolean = other is OwnerKey && bytes.contentEquals(other.bytes)
    override fun hashCode(): Int = bytes.contentHashCode()
    override fun toString(): String = "OwnerKey"

    public companion object {
        /** [code] without its dash, in upper case. */
        public fun of(code: String): OwnerKey {
            val spec = PBEKeySpec(code.toCharArray(), "TinkerRocket owner code 1".toByteArray(), 200_000, 128)
            return OwnerKey(SecretKeyFactory.getInstance("PBKDF2WithHmacSHA256").generateSecret(spec).encoded)
        }
    }
}

/**
 * What the board says of its owner, as soon as the phone listens, and in answer
 * to every owner command.
 */
public data class OwnerHello(
    val hasOwner: Boolean = false,
    /** It answers this phone. */
    val isOpen: Boolean = false,
    /** Its stored code could not be read: any phone can connect. */
    val wasDamaged: Boolean = false,
    /** The radio mark it goes by is not the one of its own owner. */
    val hasOtherMark: Boolean = false,
    /** How much longer it can be taken back without its code. */
    val takeBackSeconds: Int = 0,
    /** As hex. */
    val nonce: String = "",
) {
    public companion object {
        public const val MARKER: Int = 0xD7

        public fun parse(frame: ByteArray): OwnerHello? {
            val b = frame.map { it.toInt() and 0xFF }
            if (b.size < 20 || b[0] != MARKER || b[1] < 1) return null
            return OwnerHello(
                hasOwner = b[2] and 1 != 0, isOpen = b[2] and 2 != 0, wasDamaged = b[2] and 4 != 0,
                hasOtherMark = b[2] and 8 != 0, takeBackSeconds = b[3], nonce = frame.copyOfRange(4, 20).toHex(),
            )
        }
    }
}

/**
 * The owner's part of the Bluetooth broadcast.  Older firmware has none.
 * [label] is the [OwnerKey.scanLabel] of its code.
 */
public data class OwnerBroadcast(val hasOwner: Boolean, val canTakeBack: Boolean, val label: String) {
    public companion object {
        /** The company number the field is under. */
        public const val COMPANY: Int = 0xFFFF

        /** [field]: the manufacturer data, without the company number. */
        public fun parse(field: ByteArray?): OwnerBroadcast? {
            if (field == null || field.size < 3 || (field[0].toInt() and 0xFF) shr 4 < 1) return null
            val flags = field[0].toInt()
            return OwnerBroadcast(flags and 1 != 0, flags and 2 != 0, field.copyOfRange(1, 3).toHex())
        }
    }
}

public fun ByteArray.toHex(): String = joinToString("") { (it.toInt() and 0xFF).toString(16).padStart(2, '0') }

public fun String.hexToBytes(): ByteArray = chunked(2).map { it.toInt(16).toByte() }.toByteArray()
