package com.mkryuchkov.pose

import kotlin.math.floor
import kotlin.math.sqrt

/**
 * What the camera has learned about the floor around you this session: an occupancy grid in
 * [PoseTracker]'s frame, so that an app can keep what it places on floor that is really there
 * — not inside a wall it cannot otherwise know about.
 *
 * Each cell, a quarter metre square, holds the evidence for and against its being open floor,
 * as log-odds — the standard occupancy-grid update. [FloorOdometry] supplies both kinds:
 *
 * - *For*: floor seen — points that moved exactly as the floor did, or that [Triangulator]
 *   placed at floor height — and the camera's own footprint, since you are standing on it. And
 *   every cell a sightline crossed on its way to an obstacle: that floor was in plain view.
 * - *Against*: obstacles — points [Triangulator] placed between shin and head height. Something
 *   stands there, and nobody walks through it.
 * - *Against*, more weakly: drops — where a sightline to something well below the floor sank
 *   through the floor's height, so there was no floor there to stop it: beyond a balcony rail,
 *   off a roof. A glossy floor shows the same thing, though — a lamp reflected in the tiles
 *   triangulates below them — so a drop never counts on a cell already known to be open floor,
 *   which a reflection lies on and an edge's far side never is.
 *
 * One frame decides nothing — glossy tiles, a passing person and noise all mislead it now and then
 * — but evidence adds up over every frame you walk, and the cells settle. Cells nobody has seen
 * either way stay unknown, and unknown is never treated as a wall: the map only ever pulls things
 * back from what it has positive evidence is blocked.
 *
 * Bounded: a fixed window of [SIZE] cells each way, re-centred on you when you walk far from its
 * middle, forgetting whatever falls off the edge. Plain Kotlin, main thread only.
 */
class FloorMap {

    private val evidence = ByteArray(SIZE * SIZE)

    // One update per cell per frame: what this frame made of each cell it touched.
    private val stamp = IntArray(SIZE * SIZE)
    private val verdict = ByteArray(SIZE * SIZE)
    private val touched = IntArray(MAX_TOUCHED)
    private var touchedCount = 0
    private var frame = 0
    private var originX = -HALF_M
    private var originY = -HALF_M

    fun clear() {
        evidence.fill(0)
        originX = -HALF_M
        originY = -HALF_M
    }

    /**
     * One frame's evidence, as metres relative to the camera at ([cameraX], [cameraY]), both
     * interleaved x, y: open [floor], and [hits] on things standing on it.
     */
    fun observe(cameraX: Float, cameraY: Float, floor: FloatArray, hits: FloatArray, drops: FloatArray = NONE) {
        follow(cameraX, cameraY)
        frame++
        touchedCount = 0
        // Obstacles first, so that a cell this frame saw something standing in is not also
        // counted open because a sightline to something further off happened to graze it.
        for (i in 0 until hits.size / 2) mark(cameraX + hits[2 * i], cameraY + hits[2 * i + 1], HIT)
        for (i in 0 until hits.size / 2) seenAcross(cameraX, cameraY, cameraX + hits[2 * i], cameraY + hits[2 * i + 1])
        for (i in 0 until floor.size / 2) mark(cameraX + floor[2 * i], cameraY + floor[2 * i + 1], OPEN)
        for (i in 0 until drops.size / 2) mark(cameraX + drops[2 * i], cameraY + drops[2 * i + 1], DROP)
        for (n in 0 until touchedCount) {
            val i = touched[n]
            when (verdict[i]) {
                HIT -> bump(i, AGAINST)
                DROP -> if (evidence[i] < OPEN_AT) bump(i, DROPPED)
                else -> bump(i, FOR)
            }
        }
        index(cameraX, cameraY).let { if (it >= 0) bump(it, STANDING) }
    }

    /** This frame's verdict on a cell, unless it already has one. */
    private fun mark(x: Float, y: Float, what: Byte) {
        val i = index(x, y)
        if (i < 0 || stamp[i] == frame || touchedCount >= MAX_TOUCHED) return
        stamp[i] = frame
        verdict[i] = what
        touched[touchedCount++] = i
    }

    /** The floor a sightline crossed to reach an obstacle at ([toX], [toY]), short of the obstacle itself. */
    private fun seenAcross(fromX: Float, fromY: Float, toX: Float, toY: Float) {
        val dx = toX - fromX
        val dy = toY - fromY
        val length = sqrt(dx * dx + dy * dy)
        var d = SKIP_M
        while (d < length - CELL_M * 2f) {
            mark(fromX + dx / length * d, fromY + dy / length * d, OPEN)
            d += CELL_M / 2f
        }
    }

    /** Whether the cell at ([x], [y]) is known open floor, known blocked, or neither. */
    fun state(x: Float, y: Float): State {
        val i = index(x, y)
        if (i < 0) return State.UNKNOWN
        val e = evidence[i]
        return when {
            e >= OPEN_AT -> State.OPEN
            e <= BLOCKED_AT -> State.BLOCKED
            else -> State.UNKNOWN
        }
    }

    enum class State { OPEN, BLOCKED, UNKNOWN }

    /**
     * How far from ([fromX], [fromY]) towards ([toX], [toY]) you could walk before running into
     * floor the camera has seen to be blocked: the whole distance if nothing known to be in the
     * way, or the distance to the last open floor before the first blocked cell. The first
     * 30 cm are skipped — that is where you are standing.
     *
     * Obstacles are inflated by a cell for this, as a navigation costmap inflates them: a wall
     * is seen in patches, wherever it has something to triangulate, and a line should not slip
     * through the gap between two patches a hand's width apart.
     */
    fun clearance(fromX: Float, fromY: Float, toX: Float, toY: Float): Float {
        val dx = toX - fromX
        val dy = toY - fromY
        val length = sqrt(dx * dx + dy * dy)
        if (length < 1e-3f) return length
        val ux = dx / length
        val uy = dy / length
        var open = 0f
        var d = SKIP_M
        while (d <= length) {
            val x = fromX + ux * d
            val y = fromY + uy * d
            if (blockedNear(x, y)) return open
            if (state(x, y) == State.OPEN) open = d
            d += STEP_M
        }
        return length
    }

    /** Whether the cell at ([x], [y]) or any of its eight neighbours is known blocked. */
    private fun blockedNear(x: Float, y: Float): Boolean {
        for (j in -1..1) for (i in -1..1) {
            if (state(x + i * CELL_M, y + j * CELL_M) == State.BLOCKED) return true
        }
        return false
    }

    private fun bump(i: Int, weight: Int) {
        evidence[i] = (evidence[i] + weight).coerceIn(-LIMIT, LIMIT).toByte()
    }

    private fun index(x: Float, y: Float): Int {
        val cx = floor((x - originX) / CELL_M).toInt()
        val cy = floor((y - originY) / CELL_M).toInt()
        if (cx < 0 || cy < 0 || cx >= SIZE || cy >= SIZE) return -1
        return cy * SIZE + cx
    }

    /** Re-centre the window on ([x], [y]) once that is too near its edge, keeping what overlaps. */
    private fun follow(x: Float, y: Float) {
        val midX = originX + HALF_M
        val midY = originY + HALF_M
        if (kotlin.math.abs(x - midX) < RECENTRE_M && kotlin.math.abs(y - midY) < RECENTRE_M) return
        val shiftX = floor((x - midX) / CELL_M).toInt()
        val shiftY = floor((y - midY) / CELL_M).toInt()
        val moved = ByteArray(SIZE * SIZE)
        for (cy in 0 until SIZE) {
            val sy = cy + shiftY
            if (sy < 0 || sy >= SIZE) continue
            for (cx in 0 until SIZE) {
                val sx = cx + shiftX
                if (sx < 0 || sx >= SIZE) continue
                moved[cy * SIZE + cx] = evidence[sy * SIZE + sx]
            }
        }
        moved.copyInto(evidence)
        originX += shiftX * CELL_M
        originY += shiftY * CELL_M
    }

    companion object {
        const val CELL_M = 0.25f
        const val SIZE = 256
        private const val HALF_M = SIZE * CELL_M / 2f
        private const val RECENTRE_M = HALF_M * 0.6f

        /**
         * Log-odds steps, one per cell per frame: being stood on is strong evidence, and an
         * obstacle placed in 3D outweighs a frame of the cell looking open, as is usual — free
         * space is inferred, an obstacle is seen.
         */
        private const val FOR = 1
        private const val AGAINST = -3
        private const val OPEN: Byte = 1
        private const val HIT: Byte = 2
        private const val DROP: Byte = 3
        private const val DROPPED = -1
        private val NONE = FloatArray(0)
        private const val MAX_TOUCHED = 8192
        private const val STANDING = 4
        private const val LIMIT = 40
        private const val OPEN_AT = 2
        private const val BLOCKED_AT = -3

        /** How finely a line is walked, and how much of it right under you is left out. */
        private const val STEP_M = CELL_M / 2f
        private const val SKIP_M = 0.3f
    }
}
