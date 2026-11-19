package com.mkryuchkov.pose

import org.junit.Assert.assertEquals
import org.junit.Test

class RateMeterTest {

    private val ms = 1_000_000L

    @Test
    fun countsSteadyTicks() {
        val meter = RateMeter()
        for (i in 0..300) meter.tick(i * 5 * ms)
        assertEquals(200f, meter.hz(1500 * ms), 1f)
    }

    @Test
    fun bunchedTicksStillCountAsWhatTheyAre() {
        // 30 a second, handed on three at a time a microsecond apart.
        val meter = RateMeter()
        for (i in 0..90) meter.tick((i / 3) * 100 * ms + (i % 3) * 1_000L)
        assertEquals(30f, meter.hz(3000 * ms), 2f)
    }

    @Test
    fun readsZeroOnceTicksStop() {
        val meter = RateMeter()
        for (i in 0..300) meter.tick(i * 5 * ms)
        assertEquals(0f, meter.hz(5000 * ms), 0f)
    }
}
