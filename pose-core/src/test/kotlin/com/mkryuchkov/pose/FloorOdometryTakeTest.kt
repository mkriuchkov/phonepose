package com.mkryuchkov.pose

import org.junit.Assert.assertTrue
import org.junit.Assume.assumeTrue
import org.junit.Test
import java.io.File
import java.io.RandomAccessFile
import kotlin.math.hypot

/**
 * Replays walks recorded on the phone (docs/HISTORY.md, step 0) through the same
 * [FloorOdometry], [RotationHistory] and [Stillness] the game runs, frame by frame, with the IMU
 * fed in the order it arrived.
 *
 * The takes are hundreds of megabytes, with people in shot, and are not committed: they are kept in
 * `.takes/` at the project root (gitignored). Point `POSE_TAKES` at that folder, or these tests
 * skip themselves. `POSE_DUMP` set to a folder also writes each replay's track, decisions,
 * evidence and floor map there as CSV.
 *
 *     POSE_TAKES=$PWD/.takes ./gradlew testDebugUnitTest --tests '*FloorOdometryTakeTest*'
 */
class FloorOdometryTakeTest {

    private val root = System.getenv("POSE_TAKES").orEmpty()

    /** Desk in the living room to the wardrobe at the end of the corridor: 13–14 m by the owner. */
    @Test
    fun corridorWalk() {
        val run = replay("take-20261117-231844") ?: return
        val toWardrobe = run.distance(0, WARDROBE_FRAME)
        val upAgainstIt = run.distance(WARDROBE_FRAME, run.track.size - 1)
        println("corridor: from start at frame 100/200/300/409: " + listOf(100, 200, 300, 409).joinToString(" ") { "%.2f".format(run.distance(0, it)) })
        println("corridor: start to wardrobe ${"%.2f".format(toWardrobe)} m, then ${"%.2f".format(upAgainstIt)} m against it")
        assertTrue("start to wardrobe $toWardrobe m", toWardrobe in 12.5..14.5)

        // The floor map, built over the walk. The corridor is about a metre wide: all along it, the
        // walls either side should keep turning up close by, while back along it the way is clear.
        val door = run.track[CORRIDOR_DOOR_FRAME]
        val mid = run.track[MID_CORRIDOR_FRAME]
        val along = hypot((mid[0] - door[0]).toDouble(), (mid[1] - door[1]).toDouble()).toFloat()
        val ax = (mid[0] - door[0]) / along
        val ay = (mid[1] - door[1]) / along
        val back = run.map.clearance(mid[0], mid[1], door[0], door[1])
        var left = 0
        var right = 0
        var samples = 0
        for (f in CORRIDOR_DOOR_FRAME + 30..WARDROBE_FRAME - 30 step 10) {
            val p = run.track[f]
            if (run.map.clearance(p[0], p[1], p[0] - ay * 3f, p[1] + ax * 3f) < WALL_NEAR_M) left++
            if (run.map.clearance(p[0], p[1], p[0] + ay * 3f, p[1] - ax * 3f) < WALL_NEAR_M) right++
            samples++
        }
        println("corridor map: back to the door clear ${"%.2f".format(back)} of ${"%.2f".format(along)} m; " +
            "wall found within ${WALL_NEAR_M} m on the left at $left of $samples places, on the right at $right")
        assertTrue("door to mid-corridor blocked at $back of $along m", back >= along - 0.01f)
        assertTrue("left wall found at $left of $samples", left * 2 >= samples)
        assertTrue("right wall found at $right of $samples", right * 2 >= samples)
        // The camera is pressed to the wardrobe doors from here on: no floor, so no movement.
        assertTrue("moved $upAgainstIt m with no floor in view", upAgainstIt < 0.6)
    }

    /** Living room, kitchen, down the corridor to the wardrobe and back. */
    @Test
    fun loopThroughTheFlat() {
        val run = replay("take-20261117-225626") ?: return
        println("loop: farthest ${"%.2f".format(run.farthest())} m, start to end ${"%.2f".format(run.distance(0, run.track.size - 1))} m")
        assertTrue(run.farthest() in 8.0..12.0)
        assertTrue(run.floorShare() > 0.8)
    }

    /** Desk, kitchen, back to the sofa. */
    @Test
    fun kitchenWalk() {
        val run = replay("take-20261117-225746") ?: return
        println("kitchen: farthest ${"%.2f".format(run.farthest())} m, start to end ${"%.2f".format(run.distance(0, run.track.size - 1))} m")
        assertTrue(run.floorShare() > 0.8)
    }

    /** Mostly lying on the table, looking at people talking: should hardly move. */
    @Test
    fun phoneOnTheTable() {
        val run = replay("take-20261117-225706") ?: return
        // Frames 480–1020 are the phone lying still on the table.
        val drift = run.distance(480, 1020)
        println("table: drift while lying still ${"%.2f".format(drift)} m")
        assertTrue("drifted $drift m lying on a table", drift < 0.2)
    }

    // -----------------------------------------------------------------------------------------

    private class Run(val track: List<FloatArray>, val ok: BooleanArray, val msPerFrame: Double, val map: FloorMap) {
        fun distance(a: Int, b: Int) = hypot((track[b][0] - track[a][0]).toDouble(), (track[b][1] - track[a][1]).toDouble())
        fun farthest() = track.indices.maxOf { distance(0, it) }
        fun floorShare() = ok.count { it }.toDouble() / ok.size
    }

    private fun replay(name: String): Run? {
        val dir = File(root, name)
        assumeTrue("POSE_TAKES does not hold $name", root.isNotEmpty() && dir.isDirectory)

        val meta = File(dir, "meta.json").readText()
        val width = number(meta, "width").toInt()
        val height = number(meta, "height").toInt()
        val orientation = number(meta, "sensor_orientation").toInt()
        val intrinsics = Regex("\"intrinsics_fx_fy_cx_cy_s\"\\s*:\\s*\\[\\s*([0-9.]+)").find(meta)!!.groupValues[1].toFloat()
        val active = Regex("\"active_array\"\\s*:\\s*\\[\\s*(\\d+),\\s*(\\d+),\\s*(\\d+)").find(meta)!!.groupValues
        val focal = intrinsics * width / (active[3].toInt() - active[1].toInt())

        val frames = File(dir, "frames.csv").readLines().drop(1).map { line ->
            line.split(",").let { it[1].toLong() to it[2].toLong() }
        }
        // The camera's clock to the sensors': exact if the take recorded both, else from arrival.
        val clocks = Regex("\"clocks_at_start\"\\s*:\\s*\\{[^}]*\"elapsed_ns\"\\s*:\\s*(\\d+)[^}]*\"mono_ns\"\\s*:\\s*(\\d+)").find(meta)
        val offset = clocks?.let { it.groupValues[1].toLong() - it.groupValues[2].toLong() }
            ?: (frames.minOf { it.second - it.first } - TYPICAL_LAG_NS)
        val times = frames.map { it.first + offset + FRAME_MIDDLE_NS }

        val imu = File(dir, "imu.csv").readLines().drop(1).mapNotNull { line ->
            val p = line.split(",")
            if (p[1] != "ACC" && p[1] != "GRV") null else Triple(p[0].toLong(), p[1], p.drop(2).filter { it.isNotEmpty() }.map { it.toFloat() })
        }.sortedBy { it.first }

        val odometry = FloorOdometry(width, height, focal, orientation, Calibration.DEFAULT.cameraHeight)
        val history = RotationHistory()
        val stillness = Stillness()
        val map = FloorMap()
        val rotation = FloatArray(9)
        val bytes = ByteArray(width * height)
        val track = ArrayList<FloatArray>()
        val ok = BooleanArray(times.size)
        val why = IntArray(FloorOdometry.Why.entries.size)
        val log = ArrayList<String>()
        val evidence = ArrayList<String>()
        var drops = 0
        var x = 0f
        var y = 0f
        var next = 0
        var spent = 0L
        RandomAccessFile(File(dir, "frames.bin"), "r").use { file ->
            for (i in times.indices) {
                // What the sensors had delivered by the time the frame reached the phone.
                while (next < imu.size && imu[next].first <= times[i] + ARRIVAL_AFTER_MIDDLE_NS) {
                    val (t, kind, v) = imu[next++]
                    if (kind == "ACC") {
                        stillness.accel(t, v[0], v[1], v[2])
                    } else {
                        history.add(t, v[0], v[1], v[2], v[3])
                        stillness.rotation(t, v[0], v[1], v[2], v[3])
                    }
                }
                file.seek(i.toLong() * bytes.size)
                file.readFully(bytes)
                // As on the phone: no orientation yet, no frame.
                if (!history.matrixAt(times[i], rotation)) {
                    track.add(floatArrayOf(x, y))
                    continue
                }
                val seconds = if (i == 0) 1f / 30 else (times[i] - times[i - 1]) / 1e9f
                val began = System.nanoTime()
                val step = odometry.next(bytes, rotation, seconds, stillness.still, stillness.bounce)
                spent += System.nanoTime() - began
                if (step.ok) {
                    x += step.dx
                    y += step.dy
                    // As PoseTracker.move does: what the frame saw, from where the camera now is.
                    if (step.floor.isNotEmpty() || step.hits.isNotEmpty() || step.drops.isNotEmpty()) map.observe(x, y, step.floor, step.hits, step.drops)
                    for (k in 0 until step.hits.size / 2) evidence.add("$i,hit,${x + step.hits[2 * k]},${y + step.hits[2 * k + 1]}")
                    drops += step.drops.size / 2
                    for (k in 0 until step.floor.size / 2) evidence.add("$i,floor,${x + step.floor[2 * k]},${y + step.floor[2 * k + 1]}")
                }
                ok[i] = step.ok
                why[step.why.ordinal]++
                log.add("$i,$x,$y,${step.ok},${step.points},${step.why},${stillness.still},${stillness.bounce}")
                track.add(floatArrayOf(x, y))
            }
        }
        System.getenv("POSE_DUMP")?.takeIf { it.isNotEmpty() }?.let { out ->
            File(out, "$name.kotlin.csv").printWriter().use { w ->
                w.println("frame,x,y,ok,points,why,still,bounce")
                log.forEach(w::println)
            }
            File(out, "$name.map.csv").printWriter().use { w ->
                w.println("x,y,state")
                val xs = track.map { it[0] }
                val ys = track.map { it[1] }
                var gx = xs.min() - 4f
                while (gx < xs.max() + 4f) {
                    var gy = ys.min() - 4f
                    while (gy < ys.max() + 4f) {
                        val st = map.state(gx, gy)
                        if (st != FloorMap.State.UNKNOWN) w.println("$gx,$gy,$st")
                        gy += FloorMap.CELL_M
                    }
                    gx += FloorMap.CELL_M
                }
            }
            File(out, "$name.evidence.csv").printWriter().use { w ->
                w.println("frame,kind,x,y")
                evidence.forEach(w::println)
            }
        }
        val run = Run(track, ok, spent / 1e6 / times.size, map)
        println("$name: ${times.size} frames, floor seen in ${"%.0f".format(run.floorShare() * 100)}%, ${"%.1f".format(run.msPerFrame)} ms/frame; " +
            FloorOdometry.Why.entries.joinToString(" ") { "${it.name.lowercase()} ${why[it.ordinal]}" } + "; drops $drops")
        return run
    }

    private fun number(json: String, key: String): Double =
        Regex("\"$key\"\\s*:\\s*(-?[0-9.]+)").find(json)!!.groupValues[1].toDouble()

    private companion object {
        const val WARDROBE_FRAME = 409
        const val MID_CORRIDOR_FRAME = 300
        const val CORRIDOR_DOOR_FRAME = 170
        const val WALL_NEAR_M = 1.3f
        const val FRAME_MIDDLE_NS = 25_000_000L
        const val TYPICAL_LAG_NS = 40_000_000L
        const val ARRIVAL_AFTER_MIDDLE_NS = 15_000_000L
    }
}
