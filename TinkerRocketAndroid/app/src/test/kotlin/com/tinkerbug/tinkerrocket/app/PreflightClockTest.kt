package com.tinkerbug.tinkerrocket.app

import org.junit.Assert.assertEquals
import org.junit.Test
import java.time.ZoneId
import java.time.ZonedDateTime
import java.util.Locale

/**
 * The time beside a checklist tick. Ticks outlive the day they were made
 * (nothing but Reset clears a run), so one from an earlier flight day has to
 * carry its date, or last week's "10:42 AM" reads as this morning's.
 */
class PreflightClockTest {

    private val zone = ZoneId.of("America/Denver")

    private fun ms(month: Int, day: Int, hour: Int, minute: Int): Long =
        ZonedDateTime.of(2026, month, day, hour, minute, 0, 0, zone).toInstant().toEpochMilli()

    private fun text(at: Long, now: Long, is24Hour: Boolean = false): String =
        PreflightClock.text(at, now, zone, is24Hour, Locale.US)

    @Test
    fun a_tick_from_today_shows_the_time_alone() {
        assertEquals("10:42 AM", text(ms(12, 19, 10, 42), now = ms(12, 19, 15, 0)))
    }

    @Test
    fun a_tick_from_another_day_carries_its_date() {
        assertEquals("Dec 19, 10:42 AM", text(ms(12, 19, 10, 42), now = ms(12, 23, 9, 0)))
    }

    @Test
    fun yesterday_evening_is_another_day_even_a_few_hours_ago() {
        // Same-day is the calendar day where the phone is, not "within 24 h".
        assertEquals("Dec 22, 11:30 PM", text(ms(12, 22, 23, 30), now = ms(12, 23, 1, 0)))
    }

    @Test
    fun the_phones_24_hour_setting_is_followed() {
        assertEquals("15:07", text(ms(12, 19, 15, 7), now = ms(12, 19, 16, 0), is24Hour = true))
        assertEquals(
            "Dec 19, 15:07",
            text(ms(12, 19, 15, 7), now = ms(12, 23, 9, 0), is24Hour = true),
        )
    }
}
