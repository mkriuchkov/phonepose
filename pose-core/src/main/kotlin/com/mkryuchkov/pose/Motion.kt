package com.mkryuchkov.pose

import kotlin.math.asin
import kotlin.math.exp
import kotlin.math.sqrt

/**
 * The last couple of seconds of the phone's orientation, so a camera frame can be given the
 * orientation it was taken at rather than the one it arrived at — some 40 ms later, which at a
 * brisk turn is a couple of degrees, and a couple of degrees of pitch is several percent of every
 * distance measured off the floor.
 *
 * Written on the sensor thread, read on the odometry one.
 */
class RotationHistory(private val capacity: Int = 512) {

    private val times = LongArray(capacity)
    private val quats = FloatArray(capacity * 4)
    private val q = FloatArray(4)
    private var head = 0
    private var size = 0

    /** A game rotation vector reading: quaternion (x, y, z, w) at sensor time [ns]. */
    @Synchronized
    fun add(ns: Long, x: Float, y: Float, z: Float, w: Float) {
        times[head] = ns
        quats[head * 4] = x
        quats[head * 4 + 1] = y
        quats[head * 4 + 2] = z
        quats[head * 4 + 3] = w
        head = (head + 1) % capacity
        if (size < capacity) size++
    }

    @Synchronized
    fun clear() {
        head = 0
        size = 0
    }

    /**
     * Device-to-world rotation at [ns] into [out], row-major 3×3, interpolated between the two
     * readings either side of it. False when there is nothing to go on yet.
     */
    @Synchronized
    fun matrixAt(ns: Long, out: FloatArray): Boolean {
        if (size == 0) return false
        val oldest = (head - size + capacity) % capacity
        var before = -1
        var after = -1
        for (n in 0 until size) {
            val i = (oldest + n) % capacity
            if (times[i] <= ns) before = i else {
                after = i
                break
            }
        }
        when {
            before < 0 -> copy(after, q)
            after < 0 -> copy(before, q)
            else -> {
                val t = (ns - times[before]).toFloat() / (times[after] - times[before])
                blend(before, after, t, q)
            }
        }
        toMatrix(q, out)
        return true
    }

    private fun copy(i: Int, q: FloatArray) {
        for (k in 0..3) q[k] = quats[i * 4 + k]
    }

    /** Normalised linear blend: readings a few milliseconds apart need nothing finer than that. */
    private fun blend(a: Int, b: Int, t: Float, q: FloatArray) {
        var dot = 0f
        for (k in 0..3) dot += quats[a * 4 + k] * quats[b * 4 + k]
        val sign = if (dot < 0f) -1f else 1f
        var norm = 0f
        for (k in 0..3) {
            q[k] = quats[a * 4 + k] * (1f - t) + sign * quats[b * 4 + k] * t
            norm += q[k] * q[k]
        }
        norm = sqrt(norm)
        for (k in 0..3) q[k] /= norm
    }

    companion object {
        /** The same matrix SensorManager.getRotationMatrixFromVector builds from (x, y, z, w). */
        fun toMatrix(q: FloatArray, out: FloatArray) {
            val x = q[0]
            val y = q[1]
            val z = q[2]
            val w = q[3]
            out[0] = 1f - 2f * (y * y + z * z)
            out[1] = 2f * (x * y - z * w)
            out[2] = 2f * (x * z + y * w)
            out[3] = 2f * (x * y + z * w)
            out[4] = 1f - 2f * (x * x + z * z)
            out[5] = 2f * (y * z - x * w)
            out[6] = 2f * (x * z - y * w)
            out[7] = 2f * (y * z + x * w)
            out[8] = 1f - 2f * (x * x + y * y)
        }
    }
}

/**
 * Whether the phone is standing still: the accelerometer hardly varying and the phone hardly
 * turning. Walking never passes for still — every footfall bounces the phone — but a phone resting
 * on a table, or held by someone standing, does, and then whatever moves in the camera's view is
 * the room's doing, not the camera's.
 *
 * [bounce] is also useful on its own: the floor cannot be gliding past at walking pace while the
 * phone is not bouncing at all.
 *
 * Time constants are in seconds, not readings, so it behaves the same at any sensor rate.
 */
class Stillness {

    private var mean = GRAVITY
    private var variance = 0f
    private var accelAt = 0L
    private var turnRate = 0f
    private var turnAt = 0L
    private val lastQ = FloatArray(4)
    private var hasQ = false

    /** Standard deviation of the acceleration's size over the last fraction of a second, m/s². */
    @Volatile
    var bounce = 0f
        private set

    @Volatile
    var still = false
        private set

    fun accel(ns: Long, x: Float, y: Float, z: Float) {
        val magnitude = sqrt(x * x + y * y + z * z)
        val share = share(ns - accelAt, ACCEL_S)
        accelAt = ns
        val delta = magnitude - mean
        mean += share * delta
        variance = (1f - share) * (variance + share * delta * delta)
        bounce = sqrt(variance)
        decide()
    }

    /** A rotation reading, (x, y, z, w); how far it has turned since the last is the turn rate. */
    fun rotation(ns: Long, x: Float, y: Float, z: Float, w: Float) {
        if (hasQ) {
            val dt = (ns - turnAt) / 1e9f
            if (dt > 0f) {
                // The angle from the vector part of the turn between the two, conj(last) * this:
                // acos of their dot product would be the obvious way, and in floats it cannot tell
                // a still phone from one turning at 0.1 rad/s between readings 5 ms apart.
                val (ax, ay, az, aw) = lastQ
                val vx = aw * x - w * ax - (ay * z - az * y)
                val vy = aw * y - w * ay - (az * x - ax * z)
                val vz = aw * z - w * az - (ax * y - ay * x)
                val rate = 2f * asin(sqrt(vx * vx + vy * vy + vz * vz).coerceAtMost(1f)) / dt
                turnRate += share(ns - turnAt, TURN_S) * (rate - turnRate)
            }
        }
        lastQ[0] = x
        lastQ[1] = y
        lastQ[2] = z
        lastQ[3] = w
        hasQ = true
        turnAt = ns
        decide()
    }

    fun reset() {
        accelAt = 0L
        hasQ = false
        variance = 0f
        mean = GRAVITY
        still = false
    }

    private fun decide() {
        still = bounce < STILL_BOUNCE && turnRate < STILL_TURN
    }

    private fun share(ns: Long, seconds: Float): Float =
        if (ns <= 0L || ns > MAX_GAP_NS) 1f else 1f - exp(-(ns / 1e9f) / seconds)

    private companion object {
        const val GRAVITY = 9.81f
        const val ACCEL_S = 0.25f
        const val TURN_S = 0.1f
        /** Measured: walking with the phone held out bounces it by about 0.6 m/s² (std). */
        const val STILL_BOUNCE = 0.12f
        const val STILL_TURN = 0.15f
        const val MAX_GAP_NS = 500_000_000L
    }
}

/**
 * Lets the camera move you only while you are walking: zero-velocity updating, as pedestrian
 * navigation does it, with footfalls as the sign of walking.
 *
 * Standing and aiming, the phone still moves — the arms sway, the wrist turns, the body leans —
 * and the floor odometry measures that faithfully, along with whatever glossy tiles and passers-by
 * add to it. None of it is the person going anywhere, yet integrated it adds up, and whatever is
 * anchored in the room creeps closer. A person only gets anywhere on foot, so camera movement
 * counts only near a footfall.
 *
 * Footfalls are noticed a step late, so movement does not count *after* one, it waits: what the
 * camera measures with no recent footfall is kept [PENDING_NS], and paid out whole if a footfall
 * comes within that time — the first stride of a walk — or dropped if none does.
 *
 * Plain Kotlin; one thread. Times are nanoseconds on one clock.
 */
class GaitGate {

    private var footfallAt = Long.MIN_VALUE / 2
    private var pendingX = 0f
    private var pendingY = 0f
    private var pendingSince = 0L

    /** A footfall, or a moment of [GaitRhythm] finding a walk: anything that says the feet are moving. */
    fun footfall(ns: Long) {
        footfallAt = ns
    }

    /** Whether there has been a footfall within the last [WALKING_NS]. */
    fun walking(ns: Long): Boolean = ns - footfallAt <= WALKING_NS

    /**
     * A move the camera measured at [ns]; what of it, and of what was kept back, is to be walked
     * now goes into [out] as x, y. Returns whether there is any.
     */
    fun pass(ns: Long, dx: Float, dy: Float, out: FloatArray): Boolean {
        if (walking(ns)) {
            out[0] = pendingX + dx
            out[1] = pendingY + dy
            pendingX = 0f
            pendingY = 0f
            pendingSince = 0L
            return true
        }
        if (pendingSince == 0L || ns - pendingSince > PENDING_NS) {
            // Nobody walked off with what was kept: it was the arms, not the feet.
            pendingX = 0f
            pendingY = 0f
            pendingSince = ns
        }
        pendingX += dx
        pendingY += dy
        out[0] = 0f
        out[1] = 0f
        return false
    }

    fun reset() {
        footfallAt = Long.MIN_VALUE / 2
        pendingX = 0f
        pendingY = 0f
        pendingSince = 0L
    }

    companion object {
        /** A step every 1.5 s is the slowest dawdle the pedometers count as a walk. */
        const val WALKING_NS = 1_500_000_000L

        /** Long enough to cover the first steps of a walk before it is recognised as one. */
        const val PENDING_NS = 3_000_000_000L
    }
}

/**
 * Whether the phone is being walked with, from the rhythm of its vertical acceleration rather than
 * from single footfalls — the normalised autocorrelation a periodicity-based pedometer uses.
 *
 * Held out in front like a gun, the phone is cushioned by the arms, and footfalls bounce it by
 * well under a metre a second squared: the phone's own step detector counted 2 steps of 19 down a
 * recorded corridor, and a threshold on the bounce misses as many. But the bounce is regular, a
 * step every half second or so, and a regular signal correlates with itself one step later however
 * soft it is. Aiming jerks the phone harder and with no rhythm at all, and a phone at rest hardly
 * moves.
 *
 * Over the last [WINDOW_S], the vertical acceleration must vary by at least [MIN_BOUNCE], and at
 * some lag a step might take it must correlate with itself at least [MIN_RHYTHM] — and that much
 * better than at half the lag, by [MIN_CONTRAST], as a periodic signal does and noise does not:
 * half a step on, a step's bounce is at the opposite end of its swing. A window this short still
 * finds that by chance now and then in shapeless jolting, so the step's length must also hold
 * from one check to the next, within [LAG_TOLERANCE]; chance picks a different one each time.
 *
 * Tested on recorded takes: a walk is found within about 1.5 s of setting off and through 75–90 %
 * of it; the phone on a table, never.
 *
 * Plain Kotlin; one thread. Samples at any rate, resampled to [RATE_HZ].
 */
class GaitRhythm {

    private val window = FloatArray(WINDOW)
    private var count = 0
    private var head = 0
    private var nextAt = 0L
    private var sinceCheck = 0
    private val samples = FloatArray(WINDOW)
    private val correlation = FloatArray(MAX_LAG + 1)
    private var lastLag = -1

    /** Whether the last check found a walk. */
    var walking = false
        private set

    /** A vertical acceleration reading in m/s², gravity included or not; returns [walking]. */
    fun add(ns: Long, vertical: Float): Boolean {
        if (nextAt == 0L || ns - nextAt > GAP_NS) {
            nextAt = ns
            count = 0
            walking = false
        }
        // Sample-and-hold onto a steady grid: plenty for a 2 Hz rhythm.
        while (nextAt <= ns) {
            window[head] = vertical
            head = (head + 1) % WINDOW
            if (count < WINDOW) count++
            nextAt += PERIOD_NS
            if (++sinceCheck >= CHECK_EVERY) {
                sinceCheck = 0
                val lag = if (count == WINDOW) rhythm() else -1
                walking = lag >= 0 && lastLag >= 0 && kotlin.math.abs(lag - lastLag) <= LAG_TOLERANCE
                lastLag = lag
            }
        }
        return walking
    }

    fun reset() {
        count = 0
        nextAt = 0L
        walking = false
        lastLag = -1
    }

    /** The step's length in samples, if the window holds a walking rhythm; else -1. */
    private fun rhythm(): Int {
        var mean = 0f
        for (i in 0 until WINDOW) {
            samples[i] = window[(head + i) % WINDOW]
            mean += samples[i]
        }
        mean /= WINDOW
        var variance = 0f
        for (i in 0 until WINDOW) {
            samples[i] -= mean
            variance += samples[i] * samples[i]
        }
        variance /= WINDOW
        if (variance < MIN_BOUNCE * MIN_BOUNCE) return -1
        for (lag in MIN_LAG / 2..MAX_LAG) {
            var sum = 0f
            for (i in 0 until WINDOW - lag) sum += samples[i] * samples[i + lag]
            correlation[lag] = sum / ((WINDOW - lag) * variance)
        }
        var best = -1
        var bestContrast = Float.NEGATIVE_INFINITY
        for (lag in MIN_LAG..MAX_LAG) {
            val contrast = correlation[lag] - correlation[lag / 2]
            if (contrast > bestContrast) {
                bestContrast = contrast
                best = lag
            }
        }
        return if (bestContrast >= MIN_CONTRAST && correlation[best] >= MIN_RHYTHM) best else -1
    }

    companion object {
        const val RATE_HZ = 50
        private const val PERIOD_NS = 1_000_000_000L / RATE_HZ
        const val WINDOW_S = 1.2f
        private const val WINDOW = (WINDOW_S * RATE_HZ).toInt()
        private const val CHECK_EVERY = 12

        /** A step takes from a brisk 0.35 s to a slow 0.9 s, the longest lag a window this long can test. */
        private const val MIN_LAG = (0.35f * RATE_HZ).toInt()
        private const val MAX_LAG = (0.9f * RATE_HZ).toInt()

        /** Standard deviation, m/s²: walking with the phone held out measured 0.5–0.95. */
        const val MIN_BOUNCE = 0.25f
        const val MIN_RHYTHM = 0.3f
        const val MIN_CONTRAST = 0.8f

        /** Samples, at [RATE_HZ]: 60 ms. */
        private const val LAG_TOLERANCE = 3

        /** Readings further apart than this are not one stretch of walking. */
        private const val GAP_NS = 200_000_000L
    }
}
