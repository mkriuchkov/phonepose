package com.mkryuchkov.pose

import kotlin.math.sqrt

/**
 * How far the camera has moved across the floor between two frames, in metres, read off the floor
 * itself — see docs/HISTORY.md.
 *
 * The camera sees the floor in the lower part of every frame. Its orientation is known from the
 * IMU and its height above the floor is roughly known ([cameraHeight]), so every floor pixel can
 * be cast down onto the floor and given a position in metres, relative to the camera. Follow a
 * few hundred such points from one frame to the next and the same patch of floor turns up at a
 * new position relative to the camera; the difference is how far the camera went. Taken over all
 * the points with a median and a cut, a passing foot or someone walking through the view is simply outvoted.
 *
 * It needs no steps and gets sidesteps and backing off right. It fails where there is no floor to
 * see — looking up, up against a wardrobe, in the dark — and says so, by returning a
 * step that is not [Step.ok], so that the pedometers can take over. The two checks that catch it
 * failing: points that do not agree on one motion, as the doors of a wardrobe a foot away do not
 * when read as if they were floor two metres off; and a floor gliding by at walking pace while the
 * phone does not bounce the way it does on every footfall.
 *
 * Frames arrive as the camera delivers them: [width] × [height] grey, in the sensor's orientation,
 * which is a quarter turn from the portrait screen on a phone like this one; [sensorOrientation]
 * says which way. Plain Kotlin throughout, so it runs on the desktop too.
 *
 * Alongside, a [Triangulator] follows points over many frames to say where the floor is open and
 * where something stands on it, for [FloorMap]; see [Step.floor] and [Step.hits].
 */
class FloorOdometry(
    private val width: Int,
    private val height: Int,
    /** Focal length in pixels of this frame size. */
    private val focal: Float,
    private val sensorOrientation: Int,
    private val cameraHeight: Float,
) {

    /**
     * One frame's move, in world metres, and how many floor points agreed on it; when it is not
     * [ok], [why] says what was missing.
     */
    class Step(
        val dx: Float,
        val dy: Float,
        val points: Int,
        val ok: Boolean,
        val why: Why = Why.OK,
        /**
         * Evidence for [FloorMap], relative to the camera in world metres, interleaved x, y:
         * open floor this frame saw, things standing on the floor that it placed, and where it
         * saw past an edge to something well below the floor.
         */
        val floor: FloatArray = NONE,
        val hits: FloatArray = NONE,
        val drops: FloatArray = NONE,
    )

    enum class Why { OK, HELD, FIRST, CORNERS, FLOOR, AGREEMENT, FLAT, SPEED, SMOOTH }

    private var prev = Pyramid(width, height, LEVELS)
    private var next = Pyramid(width, height, LEVELS)
    private var hasPrev = false
    private val prevRotation = FloatArray(9)

    /** Recent walking velocity, m/s, and how long it has been carried over a gap; see [hold]. */
    private var velocityX = 0f
    private var velocityY = 0f
    private var heldFor = 0f

    private val rays = CameraRays(width, height, focal, sensorOrientation)
    private val corners = Corners(width, height)
    private val triangulator = Triangulator(rays, corners, cameraHeight)

    /** Where the camera is by this odometry's own reckoning, for the triangulator's baselines. */
    private var selfX = 0f
    private var selfY = 0f

    private val tracker = FlowTracker(MAX_POINTS)
    private val fromX = FloatArray(MAX_POINTS)
    private val fromY = FloatArray(MAX_POINTS)
    private val toX = FloatArray(MAX_POINTS)
    private val toY = FloatArray(MAX_POINTS)
    private val tracked = BooleanArray(MAX_POINTS)
    private val moveX = FloatArray(MAX_POINTS)
    private val moveY = FloatArray(MAX_POINTS)
    private val reach = FloatArray(MAX_POINTS)
    private val atX = FloatArray(MAX_POINTS)
    private val atY = FloatArray(MAX_POINTS)
    private val agreed = BooleanArray(MAX_POINTS)
    private val floorA = FloatArray(2)
    private val floorB = FloatArray(2)
    private val ray = FloatArray(3)

    /**
     * Feed the next frame. [rotation] is the device-to-world rotation (row-major 3×3) at the moment
     * it was taken, [seconds] the time since the last frame fed, [still] and [bounce] from
     * [Stillness]. The first frame only primes it.
     */
    fun next(frame: ByteArray, rotation: FloatArray, seconds: Float, still: Boolean, bounce: Float): Step {
        next.load(frame)
        val measured = if (hasPrev) measure(rotation, seconds, still, bounce) else lost(Why.FIRST)
        var step = hold(measured, seconds, still)
        if (step.ok) {
            selfX += step.dx
            selfY += step.dy
        }
        if (hasPrev) {
            triangulator.update(prev, next, rotation, selfX, selfY, measured.ok)
            if (step.ok) step = Step(step.dx, step.dy, step.points, true, step.why, step.floor + triangulator.floor(), triangulator.hits(), triangulator.drops())
        }
        val swap = prev
        prev = next
        next = swap
        rotation.copyInto(prevRotation)
        hasPrev = true
        return step
    }

    fun reset() {
        hasPrev = false
        triangulator.reset()
        velocityX = 0f
        velocityY = 0f
        heldFor = 0f
    }

    /**
     * Keep walking through a short gap. One frame in a few cannot be read — a blur, a moment of
     * no floor, a reading too fast to be a walk — and treating each as a dead stop would shave
     * a fifth off every distance. So a lost frame carries on at the recent velocity, fading out
     * over [HOLD_S]; a gap longer than that is a real loss, and is reported as one.
     */
    private fun hold(step: Step, seconds: Float, still: Boolean): Step {
        if (step.ok) {
            heldFor = 0f
            if (seconds > 0f) {
                val share = 1f - kotlin.math.exp(-seconds / VELOCITY_S)
                velocityX += share * (step.dx / seconds - velocityX)
                velocityY += share * (step.dy / seconds - velocityY)
            }
            return step
        }
        if (still || step.why == Why.FIRST || heldFor >= HOLD_S) {
            velocityX = 0f
            velocityY = 0f
            return step
        }
        heldFor += seconds
        val fade = (1f - heldFor / HOLD_S).coerceAtLeast(0f)
        return Step(velocityX * seconds * fade, velocityY * seconds * fade, 0, true, Why.HELD)
    }

    private fun measure(rotation: FloatArray, seconds: Float, still: Boolean, bounce: Float): Step {
        val count = corners.find(prev, MAX_POINTS, fromX, fromY) { _, x, y -> floor(x, y, prevRotation, floorA) }
        if (count < MIN_POINTS) return lost(Why.CORNERS)
        tracker.track(prev, next, count, fromX, fromY, toX, toY, tracked)

        var n = 0
        for (i in 0 until count) {
            if (!tracked[i]) continue
            if (!floor(fromX[i], fromY[i], prevRotation, floorA)) continue
            if (!floor(toX[i], toY[i], rotation, floorB)) continue
            // The patch of floor stayed put; the camera moved by the difference.
            moveX[n] = floorA[0] - floorB[0]
            moveY[n] = floorA[1] - floorB[1]
            reach[n] = sqrt(floorA[0] * floorA[0] + floorA[1] * floorA[1])
            atX[n] = floorB[0]
            atY[n] = floorB[1]
            n++
        }
        if (n < MIN_POINTS) return lost(Why.FLOOR)
        // Standing: whatever moved was the room. The floor was seen, which is all that is asked.
        if (still) return Step(0f, 0f, n, true)

        // The move most points agree on. Not their median: in a corridor much of what is below
        // the horizon is wall, and a point on a wall read as floor seems to move further than the
        // floor does — by the camera's height over its height below the camera — all in the same
        // direction, enough to drag a median with it. The floor is the biggest group that agrees.
        var bestX = 0f
        var bestY = 0f
        var best = 0
        for (i in 0 until n) {
            val agree = agreeing(moveX[i], moveY[i], n)
            if (agree > best) {
                best = agree
                bestX = moveX[i]
                bestY = moveY[i]
            }
        }
        // Refine on the group's mean, then take the group around that.
        var dx = 0f
        var dy = 0f
        var agree = 0
        var nearest = 0f
        var farthest = 0f
        repeat(2) {
            val tolerance = tolerance(bestX, bestY)
            var sumX = 0f
            var sumY = 0f
            agree = 0
            nearest = Float.MAX_VALUE
            farthest = 0f
            for (i in 0 until n) {
                val ex = moveX[i] - bestX
                val ey = moveY[i] - bestY
                agreed[i] = ex * ex + ey * ey <= tolerance * tolerance
                if (!agreed[i]) continue
                sumX += moveX[i]
                sumY += moveY[i]
                agree++
                nearest = minOf(nearest, reach[i])
                farthest = maxOf(farthest, reach[i])
            }
            if (agree == 0) return lost(Why.AGREEMENT)
            dx = sumX / agree
            dy = sumY / agree
            bestX = dx
            bestY = dy
        }
        if (agree < MIN_POINTS || agree < n * MIN_AGREEMENT) return lost(Why.AGREEMENT)
        // Floor agrees with itself from near to far. Anything upright read as floor — the doors of
        // a wardrobe right in front of you — only agrees across a thin band of heights, which is
        // a thin band of apparent distance too.
        if (farthest < nearest * MIN_REACH_RATIO) return lost(Why.FLAT)
        val speed = sqrt(dx * dx + dy * dy) / seconds.coerceAtLeast(1e-3f)
        if (speed > MAX_SPEED) return lost(Why.SPEED)
        // Floor sliding by at walking pace with the phone hardly bouncing: not a walk.
        if (speed > SMOOTH_SPEED && bounce < WALK_BOUNCE) return lost(Why.SMOOTH)
        return withEvidence(dx, dy, agree, n)
    }

    /** The step, with the points that moved as the floor did as open floor for [FloorMap]. */
    private fun withEvidence(dx: Float, dy: Float, agree: Int, n: Int): Step {
        val floor = FloatArray(agree * 2)
        var f = 0
        for (i in 0 until n) {
            if (!agreed[i]) continue
            floor[f++] = atX[i]
            floor[f++] = atY[i]
        }
        return Step(dx, dy, agree, true, Why.OK, floor)
    }

    /**
     * Where the ray through full-frame pixel ([x], [y]) meets the floor, relative to the camera,
     * in world metres, into [out]. False for rays that look too flat to meet it near enough to
     * trust, or that look up.
     */
    private fun floor(x: Float, y: Float, r: FloatArray, out: FloatArray): Boolean {
        if (!rays.ray(x, y, r, ray) || ray[2] > -MIN_DOWN) return false
        val s = -cameraHeight / ray[2]
        val px = s * ray[0]
        val py = s * ray[1]
        if (px * px + py * py > MAX_FLOOR_M * MAX_FLOOR_M) return false
        out[0] = px
        out[1] = py
        return true
    }

    /** How many of the [n] moves are within [tolerance] of ([x], [y]). */
    private fun agreeing(x: Float, y: Float, n: Int): Int {
        val t = tolerance(x, y)
        var count = 0
        for (j in 0 until n) {
            val ex = moveX[j] - x
            val ey = moveY[j] - y
            if (ex * ex + ey * ey <= t * t) count++
        }
        return count
    }

    private fun tolerance(x: Float, y: Float): Float = AGREE_M + AGREE_SHARE * sqrt(x * x + y * y)

    companion object {
        private val NONE = FloatArray(0)
        private val LOSSES = Why.entries.associateWith { Step(0f, 0f, 0, false, it) }

        private fun lost(why: Why) = LOSSES.getValue(why)

        private const val LEVELS = 4
        const val MAX_POINTS = 300
        private const val MIN_POINTS = 12

        /** Rays flatter than 12° below the horizon meet the floor too far off to measure by. */
        private const val MIN_DOWN = 0.342f
        private const val MAX_FLOOR_M = 4f

        /**
         * Points agree on a move to within a centimetre plus 12 % of it: tight enough to keep out
         * a wall a foot above the floor, which reads as moving 30 % further. A third must agree.
         */
        private const val AGREE_M = 0.01f
        private const val AGREE_SHARE = 0.12f
        private const val MIN_AGREEMENT = 0.35f

        /** The agreeing floor must reach at least this much further at its far end than its near one. */
        private const val MIN_REACH_RATIO = 1.3f

        /** How quickly the carried-over velocity follows the measured one, and how long it carries. */
        private const val VELOCITY_S = 0.25f
        private const val HOLD_S = 0.3f

        /** Faster than a jog is a mistake; faster than a stroll with no bounce is not walking. */
        private const val MAX_SPEED = 2.5f
        private const val SMOOTH_SPEED = 0.4f
        private const val WALK_BOUNCE = 0.15f
    }
}
