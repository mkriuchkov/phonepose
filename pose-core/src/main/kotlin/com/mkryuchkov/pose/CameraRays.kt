package com.mkryuchkov.pose

import java.util.Arrays
import kotlin.math.sqrt

/**
 * Pixels of a camera frame as rays in the world.
 *
 * Frames come in the sensor's orientation — a quarter turn from the portrait screen on a phone
 * like this one, which [sensorOrientation] says — [width] × [height], with the optical centre in
 * the middle and no distortion worth undoing. [focal] is in pixels of that frame.
 */
class CameraRays(
    width: Int,
    height: Int,
    private val focal: Float,
    private val sensorOrientation: Int,
) {

    private val centreX = (width - 1) / 2f
    private val centreY = (height - 1) / 2f

    /**
     * The world direction of pixel ([x], [y]) for a camera with device-to-world rotation [r]
     * (row-major 3×3), as a unit vector into [out]. False only for a degenerate rotation.
     */
    fun ray(x: Float, y: Float, r: FloatArray, out: FloatArray): Boolean {
        val u = x - centreX
        val v = y - centreY
        // Into the upright image the screen shows: right and down from its centre.
        val right: Float
        val down: Float
        when (sensorOrientation) {
            90 -> { right = -v; down = u }
            180 -> { right = -u; down = -v }
            270 -> { right = v; down = -u }
            else -> { right = u; down = v }
        }
        // Device axes: x right, y up, and the back camera looks down -z.
        val dx = right / focal
        val dy = -down / focal
        val dz = -1f
        val wx = r[0] * dx + r[1] * dy + r[2] * dz
        val wy = r[3] * dx + r[4] * dy + r[5] * dz
        val wz = r[6] * dx + r[7] * dy + r[8] * dz
        val length = sqrt(wx * wx + wy * wy + wz * wz)
        if (!(length > 0f)) return false
        out[0] = wx / length
        out[1] = wy / length
        out[2] = wz / length
        return true
    }
}

/**
 * Shi–Tomasi corners spread over a frame: the strongest response in each cell of a grid, then the
 * strongest cells. Worked on level 1 of the [Pyramid], through integral images of the structure
 * tensor, which are kept for as long as the same frame is asked about again.
 */
class Corners(width: Int, height: Int) {

    private val w = width / 2
    private val h = height / 2
    private val sumXX = DoubleArray((w + 1) * (h + 1))
    private val sumXY = DoubleArray((w + 1) * (h + 1))
    private val sumYY = DoubleArray((w + 1) * (h + 1))
    val cellsX = w / CELL
    val cellsY = h / CELL
    private val cellScore = FloatArray(cellsX * cellsY)
    private val cellX = FloatArray(cellsX * cellsY)
    private val cellY = FloatArray(cellsX * cellsY)
    private val order = Array(cellsX * cellsY) { it }
    private var integrated: Pyramid? = null
    private var generation = -1

    /** Full-frame pixel size of a cell. */
    val cellPixels: Int get() = CELL * 2

    /**
     * Up to [max] corners of [pyramid] in cells that [accept] (given the cell's index and its
     * centre in full-frame pixels), into [outX], [outY] from [offset]; returns how many.
     */
    fun find(
        pyramid: Pyramid, max: Int, outX: FloatArray, outY: FloatArray, offset: Int = 0,
        accept: (cell: Int, x: Float, y: Float) -> Boolean,
    ): Int {
        if (integrated !== pyramid || generation != pyramid.generation) {
            integrate(pyramid.gradX[1], pyramid.gradY[1])
            integrated = pyramid
            generation = pyramid.generation
        }
        var best = 0f
        var cells = 0
        for (cy in 0 until cellsY) {
            for (cx in 0 until cellsX) {
                val c = cy * cellsX + cx
                cellScore[c] = 0f
                if (!accept(c, (cx * CELL + CELL / 2) * 2f, (cy * CELL + CELL / 2) * 2f)) continue
                var top = 0f
                var topX = 0
                var topY = 0
                for (y in cy * CELL until (cy + 1) * CELL) {
                    if (y < R + 1 || y >= h - R - 1) continue
                    for (x in cx * CELL until (cx + 1) * CELL) {
                        if (x < R + 1 || x >= w - R - 1) continue
                        val score = minEigen(x, y)
                        if (score > top) {
                            top = score
                            topX = x
                            topY = y
                        }
                    }
                }
                cellScore[c] = top
                cellX[c] = topX * 2f + 0.5f
                cellY[c] = topY * 2f + 0.5f
                if (top > best) best = top
                cells++
            }
        }
        if (cells == 0 || best <= 0f) return 0
        val floorScore = maxOf(best * QUALITY, MIN_CORNER)
        Arrays.sort(order) { a, b -> cellScore[b].compareTo(cellScore[a]) }
        var n = 0
        for (c in order) {
            if (n >= max || cellScore[c] < floorScore) break
            outX[offset + n] = cellX[c]
            outY[offset + n] = cellY[c]
            n++
        }
        return n
    }

    /** Which cell full-frame pixel ([x], [y]) falls in, or -1 off the grid. */
    fun cellOf(x: Float, y: Float): Int {
        val cx = (x / 2f / CELL).toInt()
        val cy = (y / 2f / CELL).toInt()
        if (cx < 0 || cy < 0 || cx >= cellsX || cy >= cellsY) return -1
        return cy * cellsX + cx
    }

    private fun integrate(gx: FloatArray, gy: FloatArray) {
        val stride = w + 1
        for (y in 0 until h) {
            var rowXX = 0.0
            var rowXY = 0.0
            var rowYY = 0.0
            for (x in 0 until w) {
                val i = y * w + x
                val a = gx[i].toDouble()
                val b = gy[i].toDouble()
                rowXX += a * a
                rowXY += a * b
                rowYY += b * b
                val o = (y + 1) * stride + x + 1
                sumXX[o] = sumXX[o - stride] + rowXX
                sumXY[o] = sumXY[o - stride] + rowXY
                sumYY[o] = sumYY[o - stride] + rowYY
            }
        }
    }

    /** The smaller eigenvalue of the structure tensor over a (2R+1)² window: how corner-like. */
    private fun minEigen(x: Int, y: Int): Float {
        val stride = w + 1
        val x0 = x - R
        val y0 = y - R
        val x1 = x + R + 1
        val y1 = y + R + 1
        fun box(s: DoubleArray) = s[y1 * stride + x1] - s[y0 * stride + x1] - s[y1 * stride + x0] + s[y0 * stride + x0]
        val a = box(sumXX)
        val b = box(sumXY)
        val c = box(sumYY)
        return ((a + c - sqrt((a - c) * (a - c) + 4 * b * b)) / 2).toFloat()
    }

    private companion object {
        /** Grid cell for spreading corners out, in corner-level pixels (12 full-frame pixels). */
        const val CELL = 6
        const val R = 2
        const val QUALITY = 0.005f
        const val MIN_CORNER = 5f
    }
}
