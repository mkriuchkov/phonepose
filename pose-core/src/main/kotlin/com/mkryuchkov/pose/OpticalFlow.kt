package com.mkryuchkov.pose

import kotlin.math.sqrt

/**
 * A grey frame as an image pyramid — full size, then halved again and again — with the
 * gradients of every level, which is what corner finding and Lucas–Kanade tracking both work on.
 *
 * Plain Kotlin, like the rest of the optical flow here, rather than OpenCV: a few hundred lines
 * instead of a native library several times the size of the app's own code, and code that runs
 * as-is on the JVM, so recorded walks can be replayed on a desktop through exactly what the
 * phone runs — see FloorOdometryTakeTest.
 */
class Pyramid(width: Int, height: Int, val levels: Int) {

    val widths = IntArray(levels)
    val heights = IntArray(levels)
    val image: Array<FloatArray>
    val gradX: Array<FloatArray>
    val gradY: Array<FloatArray>

    /** Bumped on every [load], so whoever caches work done on a frame can tell it is a new one. */
    var generation = 0
        private set

    init {
        var w = width
        var h = height
        for (l in 0 until levels) {
            widths[l] = w
            heights[l] = h
            w /= 2
            h /= 2
        }
        image = Array(levels) { FloatArray(widths[it] * heights[it]) }
        gradX = Array(levels) { FloatArray(widths[it] * heights[it]) }
        gradY = Array(levels) { FloatArray(widths[it] * heights[it]) }
    }

    /** Build every level from an 8-bit grey frame of the size given at construction. */
    fun load(frame: ByteArray) {
        generation++
        val base = image[0]
        for (i in base.indices) base[i] = (frame[i].toInt() and 0xFF).toFloat()
        for (l in 1 until levels) halve(image[l - 1], widths[l - 1], image[l], widths[l], heights[l])
        for (l in 0 until levels) gradients(l)
    }

    /** Each pixel the mean of the 2×2 block above it. */
    private fun halve(src: FloatArray, srcW: Int, dst: FloatArray, w: Int, h: Int) {
        for (y in 0 until h) {
            var s = 2 * y * srcW
            var d = y * w
            for (x in 0 until w) {
                dst[d++] = (src[s] + src[s + 1] + src[s + srcW] + src[s + srcW + 1]) * 0.25f
                s += 2
            }
        }
    }

    /** Central differences; the one-pixel border is left at zero. */
    private fun gradients(level: Int) {
        val img = image[level]
        val gx = gradX[level]
        val gy = gradY[level]
        val w = widths[level]
        val h = heights[level]
        for (y in 1 until h - 1) {
            var i = y * w + 1
            for (x in 1 until w - 1) {
                gx[i] = (img[i + 1] - img[i - 1]) * 0.5f
                gy[i] = (img[i + w] - img[i - w]) * 0.5f
                i++
            }
        }
    }
}

/**
 * Pyramidal Lucas–Kanade: where each of a set of points in one frame went in the next.
 *
 * Coarse to fine — the smallest level finds the gross shift, each finer one refines it — so a
 * point can move tens of pixels between frames and still be followed with a window only 15
 * pixels wide. Every result is then tracked back again, and a point that does not come back to
 * where it started is dropped: that one check removes most of the mistakes a tracker makes.
 */
class FlowTracker(private val maxPoints: Int) {

    private val window = (2 * HALF + 1) * (2 * HALF + 1)
    private val template = FloatArray(window)
    private val tgx = FloatArray(window)
    private val tgy = FloatArray(window)
    private val backX = FloatArray(maxPoints)
    private val backY = FloatArray(maxPoints)
    private val backOk = BooleanArray(maxPoints)

    /**
     * Track [count] points ([fromX], [fromY]) from [prev] into [next]; results into [toX], [toY],
     * with [ok] false for any that were lost or did not survive the round trip.
     */
    fun track(
        prev: Pyramid, next: Pyramid, count: Int,
        fromX: FloatArray, fromY: FloatArray, toX: FloatArray, toY: FloatArray, ok: BooleanArray,
    ) {
        for (i in 0 until count) ok[i] = follow(prev, next, fromX[i], fromY[i], toX, toY, i)
        for (i in 0 until count) {
            backOk[i] = ok[i] && follow(next, prev, toX[i], toY[i], backX, backY, i)
            if (!backOk[i]) {
                ok[i] = false
                continue
            }
            val dx = backX[i] - fromX[i]
            val dy = backY[i] - fromY[i]
            if (dx * dx + dy * dy > ROUND_TRIP_PX * ROUND_TRIP_PX) ok[i] = false
        }
    }

    /** One point through every level. Returns false if it was lost. */
    private fun follow(a: Pyramid, b: Pyramid, x: Float, y: Float, outX: FloatArray, outY: FloatArray, at: Int): Boolean {
        var guessX = 0f
        var guessY = 0f
        for (l in a.levels - 1 downTo 0) {
            val scale = 1f / (1 shl l)
            val px = x * scale
            val py = y * scale
            val w = a.widths[l]
            val h = a.heights[l]
            if (!inside(px, py, w, h)) return false

            // The window around the point in the first frame, and its gradients.
            var gxx = 0f
            var gxy = 0f
            var gyy = 0f
            var k = 0
            for (j in -HALF..HALF) {
                for (i in -HALF..HALF) {
                    val sx = px + i
                    val sy = py + j
                    template[k] = sample(a.image[l], w, sx, sy)
                    val gx = sample(a.gradX[l], w, sx, sy)
                    val gy = sample(a.gradY[l], w, sx, sy)
                    tgx[k] = gx
                    tgy[k] = gy
                    gxx += gx * gx
                    gxy += gx * gy
                    gyy += gy * gy
                    k++
                }
            }
            val det = gxx * gyy - gxy * gxy
            val minEig = (gxx + gyy - sqrt((gxx - gyy) * (gxx - gyy) + 4f * gxy * gxy)) / (2f * window)
            if (minEig < MIN_EIGEN || det <= 0f) return false

            var vx = 0f
            var vy = 0f
            for (iteration in 0 until ITERATIONS) {
                val qx = px + guessX + vx
                val qy = py + guessY + vy
                if (!inside(qx, qy, w, h)) return false
                var bx = 0f
                var by = 0f
                k = 0
                for (j in -HALF..HALF) {
                    for (i in -HALF..HALF) {
                        val e = template[k] - sample(b.image[l], w, qx + i, qy + j)
                        bx += e * tgx[k]
                        by += e * tgy[k]
                        k++
                    }
                }
                val dx = (gyy * bx - gxy * by) / det
                val dy = (gxx * by - gxy * bx) / det
                vx += dx
                vy += dy
                if (dx * dx + dy * dy < EPSILON * EPSILON) break
            }
            guessX += vx
            guessY += vy
            if (l > 0) {
                guessX *= 2f
                guessY *= 2f
            }
        }
        val fx = x + guessX
        val fy = y + guessY
        if (!inside(fx, fy, b.widths[0], b.heights[0])) return false
        outX[at] = fx
        outY[at] = fy
        return true
    }

    private fun inside(x: Float, y: Float, w: Int, h: Int): Boolean =
        x >= HALF + 1 && y >= HALF + 1 && x < w - HALF - 2 && y < h - HALF - 2

    private companion object {
        const val HALF = 10
        const val ITERATIONS = 12
        const val EPSILON = 0.01f
        /** Flat patches give no fix on motion; on 0–255 grey, per pixel of window. */
        const val MIN_EIGEN = 0.3f
        const val ROUND_TRIP_PX = 0.7f
    }
}

/** Bilinear sample of a row-major float image at (x, y); the caller keeps it inside. */
internal fun sample(img: FloatArray, w: Int, x: Float, y: Float): Float {
    val x0 = x.toInt()
    val y0 = y.toInt()
    val fx = x - x0
    val fy = y - y0
    val i = y0 * w + x0
    val a = img[i]
    val b = img[i + 1]
    val c = img[i + w]
    val d = img[i + w + 1]
    return a + fx * (b - a) + fy * (c - a) + fx * fy * (a - b - c + d)
}
