package com.mkryuchkov.pose.vision

import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.atan
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt

class SightingsTest {

    // A portrait screen, 1080 × 2460, seeing ±30° across.
    private val tanX = 0.577f
    private val tanY = tanX * 2460f / 1080f
    private val sightings = Sightings(1080, 2460, tanX, tanY, cameraHeight = 1.35f)

    /**
     * Device-to-world for a phone held upright facing world +y, tipped [down] radians forward:
     * device x is world x, and the camera's -z looks along +y and down.
     */
    private fun tipped(down: Double): FloatArray {
        val c = cos(down).toFloat()
        val s = sin(down).toFloat()
        // Columns are the device axes in world terms: x = (1,0,0), y = (0, s, c), z = (0, -c, s).
        return floatArrayOf(
            1f, 0f, 0f,
            0f, s, -c,
            0f, c, s,
        )
    }

    /** A box whose bottom edge is at screen row [screenY], across the middle. */
    private fun boxAt(screenY: Float, label: String = "chair"): Detector.Seen {
        val v = (screenY - sightings.top) / sightings.side
        return Detector.Seen(Detector.LABELS.indexOf(label), 0.9f, 0.4f, v - 0.2f, 0.6f, v)
    }

    @Test
    fun aFootStraightAheadIsAsFarAsTheFloorThere() {
        // Looking 30° down, the screen row through the middle meets the floor 1.35 / tan 30° ahead.
        val r = tipped(Math.toRadians(30.0))
        val seen = boxAt(1230f)
        assertTrue("square must contain the middle row", 1230f > sightings.top && 1230f < sightings.top + sightings.side)
        assertEquals(1.35f / 0.577f, sightings.distance(seen, r), 0.02f)
    }

    @Test
    fun aRolledPhoneShownALevelSquarePlacesThingsWhereAnUprightOneDoes() {
        // The same view with the phone turned 90° clockwise about the camera's axis: device x and y
        // swap round, and the square was turned back by the quarter turn up in the room now makes.
        val upright = tipped(Math.toRadians(30.0))
        val rolled = FloatArray(9)
        for (row in 0..2) {
            rolled[row * 3] = -upright[row * 3 + 1]
            rolled[row * 3 + 1] = upright[row * 3]
            rolled[row * 3 + 2] = upright[row * 3 + 2]
        }
        val level = Sightings(1080, 2460, tanX, tanY, cameraHeight = 1.35f, roll = (-Math.PI / 2).toFloat())
        val seen = boxAt(sightings.top + sightings.side * 0.8f)
        assertEquals(sightings.distance(seen, upright), level.distance(seen, rolled), 0.01f)
    }

    @Test
    fun lowerOnScreenIsNearer() {
        val r = tipped(Math.toRadians(30.0))
        val near = sightings.distance(boxAt(sightings.top + sightings.side * 0.9f), r)
        val far = sightings.distance(boxAt(sightings.top + sightings.side * 0.5f), r)
        assertTrue("near $near far $far", near < far)
    }

    @Test
    fun aFootCutOffBySquareSaysNothing() {
        val r = tipped(Math.toRadians(30.0))
        val seen = Detector.Seen(62, 0.9f, 0.4f, 0.5f, 0.6f, 0.99f)
        assertTrue(sightings.distance(seen, r).isNaN())
    }

    @Test
    fun aboveTheHorizonIsNotOnTheFloor() {
        val r = tipped(Math.toRadians(-10.0))
        assertTrue(sightings.distance(boxAt(sightings.top + sightings.side * 0.45f), r).isNaN())
    }

    @Test
    fun onlyObstaclesAreMapped() {
        val r = tipped(Math.toRadians(30.0))
        val points = sightings.obstacles(listOf(boxAt(1300f, "chair"), boxAt(1300f, "person")), r)
        assertEquals(5 * 2, points.size)
        // All on the chair's front edge, ahead and spread across.
        for (i in 0 until 5) assertTrue(points[2 * i + 1] > 1f)
        assertTrue(points[0] < points[8])
        val d = sqrt(points[4] * points[4] + points[5] * points[5])
        assertEquals(1.35f / kotlin.math.tan(Math.toRadians(30.0) + atan((2f * 1300 / 2460 - 1f) * tanY)).toFloat(), d, 0.03f)
    }
}
