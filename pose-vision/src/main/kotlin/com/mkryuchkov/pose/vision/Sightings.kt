package com.mkryuchkov.pose.vision

import com.mkryuchkov.pose.Calibration
import com.mkryuchkov.pose.FloorMap

import kotlin.math.sqrt

/**
 * Where on the floor what [Detector] saw is standing, for [FloorMap] and the HUD.
 *
 * The detector sees a square cut from the middle of the screen, across its full width (see [top]):
 * the camera's own axis, where both what is ahead and the floor it stands on are in view — not
 * around the crosshair, which sits high, so a square there looks mostly above the horizon and
 * cuts off the feet of everything in it. A box's bottom
 * edge is where the thing meets the floor, so rays through points along it, cast down to the floor
 * from the camera's height, land on its front edge — the standard flat-ground footprint for a
 * detection. A box whose bottom is cut off by the square's own edge has no visible foot, and
 * nothing is said about where it stands.
 *
 * Geometry only, in a pinhole camera model centred on the view: the screen spans ±[tanHalfX] and ±[tanHalfY]
 * of the view's axis, device axes x right, y up, looking down -z. Plain Kotlin.
 */
class Sightings(
    private val width: Int,
    private val height: Int,
    private val tanHalfX: Float,
    private val tanHalfY: Float,
    /** How far above the floor the camera is carried, metres; see [Calibration.cameraHeight]. */
    private val cameraHeight: Float,
) {

    /** The square the detector is shown, as top and side in screen pixels; it spans the width. */
    val side: Int get() = minOf(width, height)
    val top: Int get() = (height - side) / 2

    private val device = FloatArray(3)
    private val world = FloatArray(3)

    /**
     * Where [seen]'s foot is, relative to the camera, as a world x, y into [out] at [at]; false if
     * it is cut off, not on the floor, or too far to say. [rotation] is the device-to-world
     * rotation when the frame was taken, row-major.
     */
    fun foot(seen: Detector.Seen, u: Float, rotation: FloatArray, out: FloatArray, at: Int = 0): Boolean {
        if (seen.bottom >= CUT_OFF) return false
        val x = (seen.left + (seen.right - seen.left) * u) * side
        val y = top + seen.bottom * side
        return floorAt(x, y, rotation, out, at)
    }

    /** How far away [seen] stands on the floor, or NaN. */
    fun distance(seen: Detector.Seen, rotation: FloatArray): Float {
        if (!foot(seen, 0.5f, rotation, world)) return Float.NaN
        return sqrt(world[0] * world[0] + world[1] * world[1])
    }

    /**
     * Front-edge points of every obstacle in [seen], relative to the camera, interleaved x, y — for
     * [FloorMap.observe] as hits.
     */
    fun obstacles(seen: List<Detector.Seen>, rotation: FloatArray): FloatArray {
        val out = FloatArray(seen.size * EDGE_POINTS * 2)
        var n = 0
        for (s in seen) {
            if (s.label !in Detector.OBSTACLES) continue
            for (k in 0 until EDGE_POINTS) {
                val u = EDGE_INSET + (1f - 2 * EDGE_INSET) * k / (EDGE_POINTS - 1)
                if (foot(s, u, rotation, out, n * 2)) n++
            }
        }
        return out.copyOf(n * 2)
    }

    /** Screen pixel to the floor, relative to the camera. */
    private fun floorAt(x: Float, y: Float, r: FloatArray, out: FloatArray, at: Int): Boolean {
        device[0] = (2f * x / width - 1f) * tanHalfX
        device[1] = (1f - 2f * y / height) * tanHalfY
        device[2] = -1f
        val wx = r[0] * device[0] + r[1] * device[1] + r[2] * device[2]
        val wy = r[3] * device[0] + r[4] * device[1] + r[5] * device[2]
        val wz = r[6] * device[0] + r[7] * device[1] + r[8] * device[2]
        val length = sqrt(wx * wx + wy * wy + wz * wz)
        if (!(length > 0f) || wz / length > -MIN_DOWN) return false
        val s = cameraHeight / -wz
        val px = wx * s
        val py = wy * s
        if (px * px + py * py > MAX_M * MAX_M) return false
        out[at] = px
        out[at + 1] = py
        return true
    }

    private companion object {
        /** A box reaching this near the square's bottom edge may go on below it. */
        const val CUT_OFF = 0.97f

        /** Rays flatter than about 6° below the horizon meet the floor too far off to place anything by. */
        const val MIN_DOWN = 0.1f
        const val MAX_M = 8f

        /** Points along a box's bottom edge, kept a little in from its corners. */
        const val EDGE_POINTS = 5
        const val EDGE_INSET = 0.15f
    }
}
