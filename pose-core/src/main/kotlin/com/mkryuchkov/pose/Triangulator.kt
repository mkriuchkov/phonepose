package com.mkryuchkov.pose

import kotlin.math.sqrt

/**
 * Where things in view really are, for [FloorMap]: points followed over many frames and placed in
 * the room by triangulation, now that [FloorOdometry] says where the camera was for each frame.
 *
 * One frame's move — a few centimetres — is too little to tell a wall from the floor behind it.
 * So points here are not re-found every frame but followed: each remembers where the camera was
 * and which way the point lay when it was first seen, and once the camera has moved a hand's
 * breadth or more, the two sightlines cross at the point. At floor height it is floor; between a
 * shin and a head, it is something standing on the floor that nobody can walk through — a wall, a
 * wardrobe, a sofa — and the floor between the camera and it was in plain view.
 *
 * Well *below* the floor it is the far side of an edge — a balcony rail, a roof, the top of a
 * flight of stairs — the negative obstacle a robot's cliff sensor looks for. Its sightline sank
 * below the floor's height on the way there without meeting any floor, so wherever it did that,
 * there is no floor to stand on: that spot is reported as a [drops] point.
 *
 * The camera is taken to stay at [cameraHeight] above the floor, and the floor to be flat.
 */
class Triangulator(
    private val rays: CameraRays,
    private val corners: Corners,
    private val cameraHeight: Float,
) {

    private val flow = FlowTracker(MAX_TRACKS)
    private var count = 0
    private val pixelX = FloatArray(MAX_TRACKS)
    private val pixelY = FloatArray(MAX_TRACKS)
    private val nextX = FloatArray(MAX_TRACKS)
    private val nextY = FloatArray(MAX_TRACKS)
    private val followed = BooleanArray(MAX_TRACKS)

    // Where each track was first sighted from, and along which ray.
    private val fromX = FloatArray(MAX_TRACKS)
    private val fromY = FloatArray(MAX_TRACKS)
    private val rayX = FloatArray(MAX_TRACKS)
    private val rayY = FloatArray(MAX_TRACKS)
    private val rayZ = FloatArray(MAX_TRACKS)

    private val occupied = BooleanArray(corners.cellsX * corners.cellsY)
    private val ray = FloatArray(3)

    private val floorOut = FloatArray(MAX_TRACKS * 2)
    private val hitsOut = FloatArray(MAX_TRACKS * 2)
    private val dropsOut = FloatArray(MAX_TRACKS * 2)
    private var floorCount = 0
    private var hitsCount = 0
    private var dropsCount = 0

    /** Floor placed this frame, relative to the camera, interleaved x, y. */
    fun floor(): FloatArray = floorOut.copyOf(floorCount * 2)

    /** Obstacles placed this frame, relative to the camera, interleaved x, y. */
    fun hits(): FloatArray = hitsOut.copyOf(hitsCount * 2)

    /** Where sightlines to points beyond an edge sank below the floor this frame, relative to the camera. */
    fun drops(): FloatArray = dropsOut.copyOf(dropsCount * 2)

    fun reset() {
        count = 0
    }

    /**
     * The next frame. [prev] and [next] are the last frame's pyramid and this one's; [rotation]
     * is this frame's orientation and ([cameraX], [cameraY]) where the camera now is. [measured]
     * says whether that position was measured on this frame: if not, nothing is triangulated,
     * and every track starts its baseline again from here.
     */
    fun update(prev: Pyramid, next: Pyramid, rotation: FloatArray, cameraX: Float, cameraY: Float, measured: Boolean) {
        floorCount = 0
        hitsCount = 0
        dropsCount = 0
        follow(prev, next)

        var i = 0
        while (i < count) {
            if (!rays.ray(pixelX[i], pixelY[i], rotation, ray)) {
                drop(i)
                continue
            }
            val baseline = hypot(cameraX - fromX[i], cameraY - fromY[i])
            when {
                !measured || baseline > MAX_BASELINE_M -> anchor(i, cameraX, cameraY)
                baseline >= MIN_BASELINE_M && place(i, cameraX, cameraY) -> anchor(i, cameraX, cameraY)
            }
            i++
        }
        replenish(next, rotation, cameraX, cameraY)
    }

    /** Every track into the new frame; the lost are dropped. */
    private fun follow(prev: Pyramid, next: Pyramid) {
        if (count == 0) return
        flow.track(prev, next, count, pixelX, pixelY, nextX, nextY, followed)
        var kept = 0
        for (i in 0 until count) {
            if (!followed[i]) continue
            move(i, kept)
            pixelX[kept] = nextX[i]
            pixelY[kept] = nextY[i]
            kept++
        }
        count = kept
    }

    /**
     * Cross track [i]'s first sightline with today's, now in [ray]. Returns whether that placed it
     * — near enough, crossing cleanly, from far enough apart — and, if so, files it as floor or
     * obstacle by its height.
     */
    private fun place(i: Int, cameraX: Float, cameraY: Float): Boolean {
        // Closest approach of two lines: P0 + s·r0 (then) and P1 + t·r1 (now).
        val r0x = rayX[i].toDouble()
        val r0y = rayY[i].toDouble()
        val r0z = rayZ[i].toDouble()
        val r1x = ray[0].toDouble()
        val r1y = ray[1].toDouble()
        val r1z = ray[2].toDouble()
        val b = r0x * r1x + r0y * r1y + r0z * r1z
        if (b > MAX_PARALLAX_COS) return false
        val wx = (fromX[i] - cameraX).toDouble()
        val wy = (fromY[i] - cameraY).toDouble()
        val d = r0x * wx + r0y * wy
        val e = r1x * wx + r1y * wy
        val denom = 1.0 - b * b
        val s = (b * e - d) / denom
        val t = (e - b * d) / denom
        if (s < MIN_RANGE_M || t < MIN_RANGE_M || t > MAX_RANGE_M) return false
        val q0x = fromX[i] + s * r0x
        val q0y = fromY[i] + s * r0y
        val q0z = cameraHeight + s * r0z
        val q1x = cameraX + t * r1x
        val q1y = cameraY + t * r1y
        val q1z = cameraHeight + t * r1z
        val gap = sqrt((q0x - q1x) * (q0x - q1x) + (q0y - q1y) * (q0y - q1y) + (q0z - q1z) * (q0z - q1z))
        if (gap > MAX_GAP_M + MAX_GAP_SHARE * t) return false
        val z = (q0z + q1z) / 2
        val relX = ((q0x + q1x) / 2 - cameraX).toFloat()
        val relY = ((q0y + q1y) / 2 - cameraY).toFloat()
        when {
            z < FLOOR_Z_M && z > -FLOOR_Z_M -> {
                floorOut[floorCount * 2] = relX
                floorOut[floorCount * 2 + 1] = relY
                floorCount++
            }
            z in OBSTACLE_LOW_M..OBSTACLE_HIGH_M -> hit(relX, relY)
            // Where the sightline came down through the floor's height: the share of the way
            // there at which it had dropped the camera's height.
            z < -DROP_M -> {
                val share = (cameraHeight / (cameraHeight - z)).toFloat()
                dropsOut[dropsCount * 2] = relX * share
                dropsOut[dropsCount * 2 + 1] = relY * share
                dropsCount++
            }
        }
        return true
    }

    private fun hit(x: Float, y: Float) {
        hitsOut[hitsCount * 2] = x
        hitsOut[hitsCount * 2 + 1] = y
        hitsCount++
    }

    /** New tracks in cells no track is in yet, each starting its baseline from here. */
    private fun replenish(next: Pyramid, rotation: FloatArray, cameraX: Float, cameraY: Float) {
        if (count >= MAX_TRACKS - REFILL_AT) return
        occupied.fill(false)
        for (i in 0 until count) {
            val c = corners.cellOf(pixelX[i], pixelY[i])
            if (c >= 0) occupied[c] = true
        }
        val added = corners.find(next, MAX_TRACKS - count, pixelX, pixelY, count) { cell, _, _ -> !occupied[cell] }
        val first = count
        count += added
        for (i in first until count) {
            if (rays.ray(pixelX[i], pixelY[i], rotation, ray)) anchor(i, cameraX, cameraY) else rayZ[i] = Float.NaN
        }
        // Any whose ray could not be had are let go straight away.
        var i = first
        while (i < count) if (rayZ[i].isNaN()) drop(i) else i++
    }

    private fun anchor(i: Int, cameraX: Float, cameraY: Float) {
        fromX[i] = cameraX
        fromY[i] = cameraY
        rayX[i] = ray[0]
        rayY[i] = ray[1]
        rayZ[i] = ray[2]
    }

    /** Remove track [i] by moving the last one into its place. */
    private fun drop(i: Int) {
        count--
        if (i != count) move(count, i)
    }

    private fun move(from: Int, to: Int) {
        if (from == to) return
        pixelX[to] = pixelX[from]
        pixelY[to] = pixelY[from]
        fromX[to] = fromX[from]
        fromY[to] = fromY[from]
        rayX[to] = rayX[from]
        rayY[to] = rayY[from]
        rayZ[to] = rayZ[from]
    }

    private fun hypot(x: Float, y: Float) = sqrt(x * x + y * y)

    private companion object {
        const val MAX_TRACKS = 160
        /** Topped up once this many have been lost. */
        const val REFILL_AT = 20

        /** The camera must have moved this far between sightings — and not so far it has lost the thread. */
        const val MIN_BASELINE_M = 0.3f
        const val MAX_BASELINE_M = 2.5f

        /** Sightlines less than about 1.5° apart cross too vaguely to place anything. */
        const val MAX_PARALLAX_COS = 0.99966
        const val MIN_RANGE_M = 0.2
        const val MAX_RANGE_M = 8.0
        const val MAX_GAP_M = 0.04
        const val MAX_GAP_SHARE = 0.02

        /** Within this of the floor it is floor; from shin to head height it is in the way. */
        const val FLOOR_Z_M = 0.12
        const val OBSTACLE_LOW_M = 0.15
        const val OBSTACLE_HIGH_M = 2.2

        /** Further below the floor than a stair or a kerb, and it is a drop nobody walks off. */
        const val DROP_M = 0.5
    }
}
