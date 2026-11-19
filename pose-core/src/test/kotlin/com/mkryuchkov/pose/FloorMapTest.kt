package com.mkryuchkov.pose

import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

class FloorMapTest {

    /** Points every 10 cm along +x from [from] to [to] metres, relative to the camera. */
    private fun line(from: Float, to: Float): FloatArray {
        val n = ((to - from) / 0.1f).toInt() + 1
        return FloatArray(n * 2) { i -> if (i % 2 == 0) from + (i / 2) * 0.1f else 0f }
    }

    private val none = FloatArray(0)

    @Test
    fun anEmptyMapBlocksNothing() {
        val map = FloorMap()
        assertEquals(6f, map.clearance(0f, 0f, 6f, 0f), 1e-4f)
    }

    @Test
    fun openFloorBlocksNothing() {
        val map = FloorMap()
        repeat(5) { map.observe(0f, 0f, line(0.5f, 4f), none) }
        assertEquals(6f, map.clearance(0f, 0f, 6f, 0f), 1e-4f)
    }

    @Test
    fun aWallStopsTheLineAtTheLastOpenFloor() {
        val map = FloorMap()
        // Floor seen out to 3 m, and a wall placed just past it.
        repeat(5) { map.observe(0f, 0f, line(0.5f, 3f), line(3.3f, 3.4f)) }
        val clear = map.clearance(0f, 0f, 8f, 0f)
        assertTrue("clearance $clear", clear in 2.7f..3.3f)
        // Sideways, where nothing was seen, nothing is in the way.
        assertEquals(8f, map.clearance(0f, 0f, 0f, 8f), 1e-4f)
    }

    @Test
    fun theFloorASightlineCrossedIsOpen() {
        val map = FloorMap()
        repeat(3) { map.observe(0f, 0f, none, line(4f, 4.1f)) }
        assertEquals(FloorMap.State.OPEN, map.state(2f, 0f))
        assertEquals(FloorMap.State.BLOCKED, map.state(4.05f, 0f))
    }

    @Test
    fun oneBadFrameIsNotAWall() {
        val map = FloorMap()
        repeat(5) { map.observe(0f, 0f, line(0.5f, 4f), none) }
        map.observe(0f, 0f, none, line(2f, 2.1f))
        assertEquals(6f, map.clearance(0f, 0f, 6f, 0f), 1e-4f)
    }

    @Test
    fun floorSeenOftenOutweighsTheOddMistake() {
        val map = FloorMap()
        repeat(2) { map.observe(0f, 0f, none, line(2.5f, 2.6f)) }
        repeat(10) { map.observe(0f, 0f, line(0.5f, 4f), none) }
        assertEquals(FloorMap.State.OPEN, map.state(2.55f, 0f))
    }

    @Test
    fun walkingFarKeepsWhatIsStillNear() {
        val map = FloorMap()
        repeat(5) { map.observe(0f, 0f, line(0.5f, 3f), line(3.3f, 3.4f)) }
        // Walk 15 m away along -x: the window re-centres, and the wall is still within it.
        for (step in 1..60) map.observe(-step * 0.25f, 0f, none, none)
        val clear = map.clearance(0f, 0f, 8f, 0f)
        assertTrue("clearance $clear", clear in 2.7f..3.3f)
    }

    @Test
    fun anEdgeStopsTheLineBeforeTheDrop() {
        val map = FloorMap()
        // Standing on a balcony: floor out to 2 m, and past the rail the street far below,
        // whose sightlines come down through the floor's height from 2.5 m on.
        repeat(10) { map.observe(0f, 0f, line(0.5f, 2f), none, line(2.5f, 4f)) }
        val clear = map.clearance(0f, 0f, 6f, 0f)
        assertTrue("clearance $clear", clear in 1.5f..2.25f)
    }

    @Test
    fun aReflectionInAGlossyFloorIsNotADrop() {
        val map = FloorMap()
        // Tiles seen from near to far, with a lamp reflected in them at 2.5–3 m every frame.
        repeat(20) { map.observe(0f, 0f, line(0.5f, 4f), none, line(2.5f, 3f)) }
        assertEquals(6f, map.clearance(0f, 0f, 6f, 0f), 1e-4f)
    }
}
