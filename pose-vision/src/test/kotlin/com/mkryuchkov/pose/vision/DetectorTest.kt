package com.mkryuchkov.pose.vision

import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

class DetectorTest {

    private val classes = 91

    /** Raw graph B output with one query per entry: (cx, cy, w, h, class id, logit). */
    private fun raw(vararg q: FloatArray): Pair<FloatArray, FloatArray> {
        val boxes = FloatArray(q.size * 4)
        val logits = FloatArray(q.size * classes) { -10f }
        q.forEachIndexed { i, v ->
            System.arraycopy(v, 0, boxes, i * 4, 4)
            logits[i * classes + v[4].toInt()] = v[5]
        }
        return boxes to logits
    }

    @Test
    fun labelsCoverEveryCocoId() {
        assertEquals(91, Detector.LABELS.size)
        assertEquals("person", Detector.LABELS[1])
        assertEquals("chair", Detector.LABELS[62])
        assertEquals("dining table", Detector.LABELS[67])
        assertEquals("toothbrush", Detector.LABELS[90])
        assertTrue(Detector.OBSTACLES.all { it in Detector.LABELS })
    }

    @Test
    fun aConfidentBoxComesOutAsCorners() {
        val (b, l) = raw(floatArrayOf(0.5f, 0.6f, 0.2f, 0.4f, 62f, 3f))
        val seen = Detector.decode(b, l)
        assertEquals(1, seen.size)
        assertEquals("chair", seen[0].label)
        assertEquals(0.4f, seen[0].left, 1e-5f)
        assertEquals(0.8f, seen[0].bottom, 1e-5f)
    }

    @Test
    fun weakGuessesAreDropped() {
        val (b, l) = raw(floatArrayOf(0.5f, 0.5f, 0.2f, 0.2f, 1f, -1f))
        assertTrue(Detector.decode(b, l).isEmpty())
    }

    @Test
    fun oneThingSeenTwiceIsKeptOnce() {
        val (b, l) = raw(
            floatArrayOf(0.5f, 0.5f, 0.2f, 0.4f, 1f, 2f),
            floatArrayOf(0.51f, 0.5f, 0.2f, 0.4f, 1f, 3f),
            floatArrayOf(0.51f, 0.5f, 0.2f, 0.4f, 62f, 3f),
            floatArrayOf(0.1f, 0.5f, 0.1f, 0.4f, 1f, 2f),
        )
        val seen = Detector.decode(b, l)
        assertEquals(listOf("person", "chair", "person"), seen.map { it.label })
        assertEquals(0.51f, seen[0].left + 0.1f, 1e-5f)
    }
}
