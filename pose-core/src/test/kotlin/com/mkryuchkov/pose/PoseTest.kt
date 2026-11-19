package com.mkryuchkov.pose

import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.PI
import kotlin.math.cos
import kotlin.math.sin

class PoseTest {

    /** A quaternion x, y, z, w turning by [angle] radians about the unit axis ([ax], [ay], [az]). */
    private fun turn(angle: Double, ax: Float, ay: Float, az: Float): FloatArray {
        val s = sin(angle / 2).toFloat()
        return floatArrayOf(ax * s, ay * s, az * s, cos(angle / 2).toFloat())
    }

    private fun pose(q: FloatArray) = Pose(0L, FloatArray(3), q, 1.35f, Pose.Source.ROTATION, 0)

    private fun degrees(radians: Float) = Math.toDegrees(radians.toDouble()).toFloat()

    @Test
    fun uprightAndLookingAhead() {
        // Device y up the world's z: a quarter turn about x from lying flat face up.
        val p = pose(turn(PI / 2, 1f, 0f, 0f))
        assertEquals(0f, degrees(p.pitch), 0.01f)
        assertEquals(0f, degrees(p.roll), 0.01f)
        assertEquals(0f, degrees(p.yaw), 0.01f)
    }

    @Test
    fun tippedDownTowardsTheFloor() {
        // Upright, then 30° less of the turn up: the camera looks 30° below the horizon.
        val p = pose(turn(PI / 3, 1f, 0f, 0f))
        assertEquals(-30f, degrees(p.pitch), 0.01f)
        assertEquals(0f, degrees(p.roll), 0.01f)
    }

    @Test
    fun turnedToTheRight() {
        // Upright, then 90° clockwise seen from above (about −z): looking along +x.
        val upright = turn(PI / 2, 1f, 0f, 0f)
        val right = turn(-PI / 2, 0f, 0f, 1f)
        val p = pose(multiply(right, upright))
        assertEquals(90f, degrees(p.yaw), 0.01f)
        assertEquals(0f, degrees(p.pitch), 0.01f)
    }

    @Test
    fun lyingOnItsRightSide() {
        // Upright, then turned clockwise about the camera's own axis (device z, which faces you).
        val upright = turn(PI / 2, 1f, 0f, 0f)
        val clockwise = turn(-PI / 2, 0f, 0f, 1f)
        val p = pose(multiply(upright, clockwise))
        assertEquals(90f, degrees(p.roll), 0.01f)
        assertEquals(0f, degrees(p.pitch), 0.01f)
    }

    @Test
    fun flatOnTheTableHasNoYawOrRoll() {
        val p = pose(floatArrayOf(0f, 0f, 0f, 1f))
        assertEquals(-90f, degrees(p.pitch), 0.01f)
        assertTrue(p.yaw.isNaN())
        assertTrue(p.roll.isNaN())
    }

    @Test
    fun forwardAndRightFollowTheHeading() {
        // Looking along +x: +x is forward, −y is to the right.
        val upright = turn(PI / 2, 1f, 0f, 0f)
        val p = pose(multiply(turn(-PI / 2, 0f, 0f, 1f), upright))
        val ahead = p.alongHeading(floatArrayOf(1f, 0f, 0.5f))
        assertEquals(1f, ahead[0], 1e-5f)
        assertEquals(0f, ahead[1], 1e-5f)
        assertEquals(0.5f, ahead[2], 1e-5f)
        val right = p.alongHeading(floatArrayOf(0f, -1f, 0f))
        assertEquals(0f, right[0], 1e-5f)
        assertEquals(1f, right[1], 1e-5f)
    }

    @Test
    fun aKnownWalkRescalesHeightAndStride() {
        val c = Calibration.DEFAULT.rescaledFor(measured = 12f, actual = 13.2f)
        assertEquals(1.35f * 1.1f, c.cameraHeight, 1e-4f)
        assertEquals(0.70f * 1.1f, c.stride, 1e-4f)
    }

    /** Hamilton product a·b: b first, then a. */
    private fun multiply(a: FloatArray, b: FloatArray): FloatArray {
        val (ax, ay, az, aw) = a
        val (bx, by, bz, bw) = b
        return floatArrayOf(
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz,
        )
    }
}
