package com.mkryuchkov.pose

import org.junit.Assert.assertEquals
import org.junit.Test

class GaitGateTest {

    private val out = FloatArray(2)
    private val ms = 1_000_000L

    /** Feeds [frames] camera moves of [dx] each, 33 ms apart from [startMs]; returns what was walked. */
    private fun GaitGate.feed(startMs: Long, frames: Int, dx: Float, footfallsEveryMs: Long = 0L): Float {
        var walked = 0f
        for (i in 0 until frames) {
            val at = startMs + i * 33L
            if (footfallsEveryMs > 0 && at % footfallsEveryMs < 33L) footfall(at * ms)
            pass(at * ms, dx, 0f, out)
            walked += out[0]
        }
        return walked
    }

    @Test
    fun standingSwayGoesNowhere() {
        // Ten seconds of a slow creep, 1 cm a second, and no footfall.
        val walked = GaitGate().feed(10_000, 300, 0.01f / 30f)
        assertEquals(0f, walked, 1e-6f)
    }

    @Test
    fun walkingPassesStraightThrough() {
        val gate = GaitGate()
        gate.footfall(9_900 * ms)
        val walked = gate.feed(10_000, 150, 0.04f, footfallsEveryMs = 550)
        assertEquals(150 * 0.04f, walked, 1e-3f)
    }

    @Test
    fun theFirstStrideBeforeTheFirstFootfallIsPaidOut() {
        val gate = GaitGate()
        // 0.6 s of movement before the first footfall is noticed, then walking.
        var walked = gate.feed(10_000, 18, 0.04f)
        assertEquals(0f, walked, 1e-6f)
        gate.footfall(10_600 * ms)
        walked += gate.feed(10_600, 30, 0.04f, footfallsEveryMs = 550)
        assertEquals(48 * 0.04f, walked, 1e-3f)
    }

    @Test
    fun keptMovementIsDroppedIfNoFootfallFollows() {
        val gate = GaitGate()
        gate.feed(10_000, 100, 0.01f) // 3.3 s of sway, nothing walked
        // A footfall long after: only what was kept in the last couple of seconds is paid.
        gate.footfall(13_300 * ms)
        val walked = gate.feed(13_300, 1, 0.01f)
        assert(walked <= (GaitGate.PENDING_NS / 1e6f / 33f + 2) * 0.01f) { "paid $walked" }
    }

    @Test
    fun aWalkThatStopsStopsMoving() {
        val gate = GaitGate()
        gate.footfall(10_000 * ms)
        gate.feed(10_000, 60, 0.04f, footfallsEveryMs = 550)
        // Last footfall near 11.65 s; four seconds of standing sway after the walk.
        val walked = gate.feed(14_000, 120, 0.002f)
        assertEquals(0f, walked, 1e-6f)
    }
}
