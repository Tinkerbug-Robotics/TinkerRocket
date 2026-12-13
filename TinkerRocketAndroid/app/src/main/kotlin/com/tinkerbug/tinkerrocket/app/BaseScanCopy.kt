package com.tinkerbug.tinkerrocket.app

/**
 * The words the dashboard shows while the base station runs a noise scan
 * ("bscn": its boot scan, or one asked for in Frequency Scan). The base
 * station hears no rocket while it scans, so the dashboard says it is scanning
 * and that it carries on after the scan, with the seconds left.
 *
 * iOS twin: BaseScanCopy.swift, same words. The two must not diverge.
 */
internal object BaseScanCopy {
    const val TITLE: String = "Base station scanning"

    /** The line under the title; null when no scan runs ("bscn" absent or 0). */
    fun detail(secondsLeft: Int?): String? {
        val s = secondsLeft ?: return null
        if (s <= 0) return null
        return "Checking the band for radio noise. It carries on after the scan, in about $s s."
    }
}
