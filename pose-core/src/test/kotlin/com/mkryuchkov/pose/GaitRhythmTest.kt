package com.mkryuchkov.pose

import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Assume.assumeTrue
import org.junit.Test
import java.io.File
import kotlin.math.PI
import kotlin.math.sin
import kotlin.random.Random

/**
 * [GaitRhythm] on made-up signals, and on the recorded takes in `.takes/` when `POSE_TAKES`
 * points there (see [FloorOdometryTakeTest]).
 */
class GaitRhythmTest {

    private val ms = 1_000_000L

    /** Feeds [seconds] of [signal] at 200 Hz from [startMs]; returns the share of readings found walking after the first [settleS]. */
    private fun GaitRhythm.share(seconds: Float, settleS: Float = 1.5f, startMs: Long = 1_000, signal: (Float) -> Float): Float {
        var walking = 0
        var counted = 0
        var t = 0f
        while (t < seconds) {
            val w = add(startMs * ms + (t * 1000).toLong() * ms, 9.81f + signal(t))
            if (t >= settleS) {
                counted++
                if (w) walking++
            }
            t += 0.005f
        }
        return walking.toFloat() / counted
    }

    @Test
    fun aSoftSteadyStepIsAWalk() {
        val random = Random(1)
        // Two steps a second, bouncing by 0.6 m/s² (0.85 peak), with some noise on top.
        val share = GaitRhythm().share(8f) { t -> 0.85f * sin(2 * PI * 1.9 * t).toFloat() + 0.2f * random.nextFloat() }
        assertTrue("walking $share", share > 0.95f)
    }

    @Test
    fun aPhoneAtRestIsNot() {
        val random = Random(2)
        val share = GaitRhythm().share(8f) { 0.02f * random.nextFloat() }
        assertTrue("walking $share", share == 0f)
    }

    @Test
    fun jerkyAimingIsNot() {
        val random = Random(3)
        // Hard, shapeless jolts: random accelerations of a couple of m/s², changing every 0.1 s.
        var jolt = 0f
        var at = -1f
        val share = GaitRhythm().share(8f) { t ->
            if (t - at > 0.1f) { jolt = (random.nextFloat() - 0.5f) * 4f; at = t }
            jolt
        }
        assertTrue("walking $share", share < 0.1f)
    }

    @Test
    fun aSingleKnockIsNot() {
        val share = GaitRhythm().share(4f) { t -> if (t in 2f..2.05f) 8f else 0f }
        assertFalse("walking $share", share > 0f)
    }

    // --- Recorded takes ----------------------------------------------------------------------

    private val root = System.getenv("POSE_TAKES").orEmpty()

    /** Seconds from the take's first reading at which [GaitRhythm] said walking, at each reading. */
    private fun replay(name: String): List<Pair<Float, Boolean>> {
        val dir = File(root, name)
        assumeTrue("POSE_TAKES does not hold $name", root.isNotEmpty() && dir.isDirectory)
        val rhythm = GaitRhythm()
        val q = FloatArray(4)
        var hasQ = false
        var start = -1L
        val out = ArrayList<Pair<Float, Boolean>>()
        File(dir, "imu.csv").forEachLine { line ->
            val f = line.split(',')
            when (f.getOrNull(1)) {
                "GRV" -> {
                    for (i in 0 until 4) q[i] = f[2 + i].toFloat()
                    hasQ = true
                }
                "ACC" -> if (hasQ) {
                    val t = f[0].toLong()
                    if (start < 0) start = t
                    val (ax, ay, az) = Triple(f[2].toFloat(), f[3].toFloat(), f[4].toFloat())
                    // The world-vertical component, through the game rotation's quaternion (x, y, z, w).
                    val (x, y, z, w) = q
                    val vertical = 2 * (x * z - y * w) * ax + 2 * (y * z + x * w) * ay + (1 - 2 * (x * x + y * y)) * az
                    out += (t - start) / 1e9f to rhythm.add(t, vertical)
                }
            }
        }
        return out
    }

    private fun List<Pair<Float, Boolean>>.share(from: Float, to: Float, holdS: Float = 1.5f): Float {
        // As GaitGate uses it: walking within the last holdS seconds counts.
        var lastWalk = Float.NEGATIVE_INFINITY
        var walking = 0
        var counted = 0
        for ((t, w) in this) {
            if (w) lastWalk = t
            if (t < from || t > to) continue
            counted++
            if (t - lastWalk <= holdS) walking++
        }
        return walking.toFloat() / counted
    }

    @Test
    fun theCorridorIsWalkedAlmostAllTheWay() {
        val run = replay("take-20261117-231844")
        // Setting off a second in; found by 3 s, and from there to the wardrobe at about 13.5 s.
        val share = run.share(3f, 13f)
        println("corridor: walking for ${"%.0f".format(share * 100)}% of 3–13 s")
        assertTrue("walking $share", share > 0.9f)
    }

    @Test
    fun aPhoneOnTheTableNeverWalks() {
        val run = replay("take-20261117-225706")
        val share = run.share(3f, 33f, holdS = 0f)
        println("table: walking for ${"%.0f".format(share * 100)}% of 3–33 s")
        assertTrue("walking $share", share == 0f)
    }
}
