package com.mkryuchkov.pose

import android.Manifest
import android.content.Context
import android.content.pm.PackageManager
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import android.location.Location
import android.location.LocationManager
import android.os.Build
import android.os.SystemClock
import android.util.Log
import androidx.core.content.ContextCompat
import java.util.concurrent.CopyOnWriteArrayList
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.exp
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * Where the phone is pointing, and roughly where it has walked to.
 *
 * [pose] is the whole answer in one immutable snapshot, and [addListener] hands one over on every
 * orientation reading — 100–200 times a second — so nobody has to poll. Everything below is how
 * its two halves are worked out.
 *
 * Rotation is the reliable half: a rotation from device axes to world axes.
 *
 * Game rotation vector by preference: it is fused from gyro and accelerometer only, so unlike
 * [Sensor.TYPE_ROTATION_VECTOR] it does not chase the magnetometer and jump around indoors near
 * anything steel. Only that the frame stays still while the phone moves through it matters for
 * drawing the room. Where north is matters for pointing at a place across town, and that comes
 * from the magnetometer's rotation vector alongside — see [compass].
 *
 * Until the first reading the rotation is identity, which makes everything that depends on it
 * degrade to plain screen coordinates rather than misbehave.
 *
 * Position is the unreliable half, and it is *pedestrian dead reckoning*: count footfalls, move a
 * stride ([Calibration.stride]) along the direction the phone is facing. Integrating acceleration
 * twice would be the obvious approach and it is worthless — the error grows with the square of time and is metres
 * out inside a few seconds. Counting steps instead trades that runaway for a fixed error per step,
 * which stays useful over a few seconds. Each stride is glided through over a
 * fraction of a second rather than jumped, so the room slides towards you as you walk.
 *
 * What it gets wrong, and cannot know it is getting wrong: you are assumed to walk the way you are
 * pointing, so sidestepping or walking backwards moves the world the wrong way; stride length is a
 * constant rather than your stride; and the error only ever accumulates, since nothing here can
 * ever observe the true position again. Good for a few strides, not for crossing a building.
 *
 * Footfalls are counted every way the phone allows at once — see [Pedometer] — and whichever has
 * counted the most is believed. Each of them misses steps in its own way, and none was good
 * enough alone: the first cut used only the accelerometer and missed most steps, the second only
 * the phone's step detector and still missed them — 6 of 47 on a recorded walk.
 *
 * All of that is now the fallback. While the camera can see the floor, [FrameOdometer] measures how
 * far the phone has really moved over it, every frame, and [move] puts that straight into
 * [position]: no strides, no guessing which way, sidesteps and all. Strides only move the camera
 * when the floor has been out of sight for a moment — see [cameraLive].
 */
class PoseTracker(
    private val context: Context,
    /** How the phone is carried; see [Calibration]. */
    @Volatile var calibration: Calibration = Calibration.DEFAULT,
) : SensorEventListener {

    /** The ways of counting footfalls, all running together; see [counted]. */
    enum class Pedometer {
        /** The phone's step detector: one event a footfall, tuned by whoever made the phone. */
        DETECTOR,

        /** The phone's step counter: slower to report, but it goes back and fills in what it missed. */
        COUNTER,

        /** Our own, off the raw accelerometer; see [onAcceleration]. */
        MOTION,

        /** Satellite ground speed, over the time it was held, in strides; see [onLocation]. */
        GPS,

        /** The distance [FrameOdometer] has measured over the floor, in strides; see [move]. */
        CAMERA,
    }

    private val manager = context.getSystemService(Context.SENSOR_SERVICE) as SensorManager

    private val sensor: Sensor? =
        manager.getDefaultSensor(Sensor.TYPE_GAME_ROTATION_VECTOR)
            ?: manager.getDefaultSensor(Sensor.TYPE_ROTATION_VECTOR)

    /** North-referenced, for [compass]. Pointless if it is what [sensor] already is. */
    private val northSensor: Sensor? = manager.getDefaultSensor(Sensor.TYPE_ROTATION_VECTOR)
        ?.takeIf { sensor?.type == Sensor.TYPE_GAME_ROTATION_VECTOR }

    private val accelerometer: Sensor? = manager.getDefaultSensor(Sensor.TYPE_ACCELEROMETER)
    private val stepDetector: Sensor? = manager.getDefaultSensor(Sensor.TYPE_STEP_DETECTOR)
    private val stepCounter: Sensor? = manager.getDefaultSensor(Sensor.TYPE_STEP_COUNTER)

    // Double-buffered so the sensor thread never writes the matrix the UI thread is reading.
    private val buffers = arrayOf(identity(), identity())
    private var spare = 1

    @Volatile
    private var rotation: FloatArray = buffers[0]

    private val quaternion = FloatArray(4)

    /**
     * The last orientation reading as a quaternion x, y, z, w, and when it was taken; see [pose].
     * Only a sensor reporting three values leaves it at identity, since it then has no w to give.
     */
    private val latest = floatArrayOf(0f, 0f, 0f, 1f)
    private var latestAt = 0L
    private val listeners = CopyOnWriteArrayList<(Pose) -> Unit>()

    /** Camera velocity, world m/s, from [move]; see [Pose.velocity]. */
    private val velocity = FloatArray(3)
    private var movedAt = 0L

    /** World acceleration: its slow mean, which is gravity plus the sensor's bias, and what is left. */
    private val accelMean = FloatArray(3)
    private val linear = FloatArray(3)
    private var accelPrimed = false

    private val rotationMeter = RateMeter()
    private val cameraMeter = RateMeter()

    /**
     * How many orientation readings, and camera moves, have come in a second lately — for anyone
     * checking that the pose really is as fresh as it should be.
     */
    val rotationRate: Float get() = rotationMeter.hz(SystemClock.elapsedRealtimeNanos())
    val cameraRate: Float get() = cameraMeter.hz(SystemClock.elapsedRealtimeNanos())
    private val vector = FloatArray(3)
    private val north = FloatArray(9)

    /**
     * Where the camera has walked to since tracking started, in world-frame metres. Approximate —
     * see the class comment. Read on the UI thread, written on the sensor thread.
     */
    val position = FloatArray(3)

    private val forward = FloatArray(3)
    private val stepHeading = FloatArray(3)

    /** Strides counted but not yet walked through, in world-frame metres. See [glide]. */
    private val owed = FloatArray(2)
    private var glidedAt = 0L

    /** What each [Pedometer] has counted, all from the same start; see [start]. */
    private val counts = IntArray(Pedometer.entries.size)
    private var counterFirst = -1L
    private var counterLast = -1L
    private var gpsAt = 0L
    private var gpsMetres = 0.0

    /** [steps] when tracking last started, which every count starts from. */
    private var from = 0

    /** Floor distance measured by the camera, in half-second legs; see [move]. */
    private var cameraMetres = 0.0
    private var legX = 0f
    private var legY = 0f
    private var legAt = 0L
    private var liveUntil = 0L
    private var wasLive = false

    /** The last couple of seconds of orientation, for matching camera frames to; see [FrameOdometer]. */
    val history = RotationHistory()

    /** Whether the phone is standing still, and how much it bounces; see [FrameOdometer]. */
    val stillness = Stillness()

    /** What the camera has learned about where the floor is open and where it is blocked. */
    val floorMap = FloorMap()

    /** Keeps the camera from moving you while you stand; see [move]. */
    private val gait = GaitGate()
    private val rhythm = GaitRhythm()
    private val walked = FloatArray(2)

    // What the camera measured and what of it was walked, logged every [REPORT_MS].
    private var reportMeasured = 0.0
    private var reportWalked = 0.0
    private var reportAt = 0L

    /** How many floor points agreed on the camera's last move, for anyone showing it. */
    @Volatile
    var floorPoints = 0
        private set

    /**
     * Whether the camera has measured a move over the floor in the last moment. While it has,
     * strides do not move [position] — the camera already has — though they are still counted.
     */
    val cameraLive: Boolean get() = SystemClock.elapsedRealtime() < liveUntil

    private val up = FloatArray(3)
    private var accelAt = 0L
    private var baseline = GRAVITY
    private var swing = 0f
    private var armed = false
    private var lastFootfallAt = 0L
    private var lastGap = 0L
    private var held = 0
    private var walking = false

    /** How far the game frame is turned from north, as a smoothed unit vector; see [compass]. */
    private var offsetX = 0f
    private var offsetY = 0f
    private var compassAt = 0L

    /** Whether the phone has a step detector or counter of its own, permission aside. */
    val hasStepSensors: Boolean get() = stepDetector != null || stepCounter != null

    /** Whether the phone's step sensors may be used. Before Android 10 they needed no permission. */
    val stepsPermitted: Boolean
        get() = Build.VERSION.SDK_INT < Build.VERSION_CODES.Q ||
            ContextCompat.checkSelfPermission(context, Manifest.permission.ACTIVITY_RECOGNITION) ==
            PackageManager.PERMISSION_GRANTED

    /** Footfalls counted since tracking started: the most any [Pedometer] has counted. */
    @Volatile
    var steps: Int = 0
        private set

    /**
     * Whether a reading has arrived. Until it does the rotation is identity, which is harmless for
     * anything screen-relative but useless to anyone who needs to know which way is down.
     */
    @Volatile
    var hasFix: Boolean = false
        private set

    /** What [pedometer] has counted, from the same start as [steps]. */
    fun counted(pedometer: Pedometer): Int = counts[pedometer.ordinal]

    /**
     * Safe to call again while running — after the step permission is granted, say. Every
     * pedometer starts again from [steps], so none of them is behind just for having started
     * later.
     */
    fun start() {
        manager.unregisterListener(this)
        // As fast as an app may ask without a special permission: the pose is only as fresh as these.
        sensor?.let { manager.registerListener(this, it, MOTION_PERIOD_US) }
        northSensor?.let { manager.registerListener(this, it, SensorManager.SENSOR_DELAY_UI) }
        accelerometer?.let { manager.registerListener(this, it, MOTION_PERIOD_US) }
        if (stepsPermitted) {
            // No batching: a step reported a few seconds late is a room that lurches to catch up.
            for (s in listOfNotNull(stepDetector, stepCounter)) {
                manager.registerListener(this, s, SensorManager.SENSOR_DELAY_FASTEST, 0)
            }
        }
        gpsAt = 0L
        rebase()
        held = 0
        walking = false
        history.clear()
        stillness.reset()
        liveUntil = 0L
        wasLive = false
        floorPoints = 0
        floorMap.clear()
        gait.reset()
        rhythm.reset()
        velocity.fill(0f)
        movedAt = 0L
        accelPrimed = false
        linear.fill(0f)
        rotationMeter.reset()
        cameraMeter.reset()
    }

    /**
     * Every pedometer carries on from [steps] as it stands. On starting, so none is behind for
     * having started later; and when the camera loses the floor, so that the first pedometer to
     * count a step after that moves the camera, rather than all of them having to catch up first
     * with the distance the camera covered.
     */
    private fun rebase() {
        counts.fill(steps)
        from = steps
        counterFirst = -1L
        gpsMetres = 0.0
        cameraMetres = 0.0
        legX = 0f
        legY = 0f
        legAt = 0L
    }

    /**
     * A move over the floor measured by [FrameOdometer], in world metres: straight into [position].
     * Main thread. The distance also counts as steps — in half-second legs, so the sway of each
     * footfall from side to side is not added up as if it were ground covered. What the frame
     * saw of the floor, relative to where the camera now is, goes into [floorMap].
     *
     * Only a walk moves you, though: what the camera measures while no foot is falling is the
     * arms and the wrist, and [gait] holds it back — see [GaitGate].
     */
    internal fun move(dx: Float, dy: Float, points: Int, floor: FloatArray, hits: FloatArray, drops: FloatArray) {
        val now = SystemClock.elapsedRealtime()
        settle()
        liveUntil = now + CAMERA_HOLD_MS
        wasLive = true
        floorPoints = points
        gait.pass(SystemClock.elapsedRealtimeNanos(), dx, dy, walked)
        val wx = walked[0]
        val wy = walked[1]
        report(now, dx, dy, wx, wy)
        val nanos = SystemClock.elapsedRealtimeNanos()
        if (movedAt != 0L && nanos > movedAt) {
            val dt = (nanos - movedAt) / 1e9f
            val share = ease(dt, VELOCITY_S)
            velocity[0] += (wx / dt - velocity[0]) * share
            velocity[1] += (wy / dt - velocity[1]) * share
        }
        movedAt = nanos
        cameraMeter.tick(nanos)
        if (TRACK_WALKING) {
            position[0] += wx
            position[1] += wy
        }
        if (floor.isNotEmpty() || hits.isNotEmpty() || drops.isNotEmpty()) {
            floorMap.observe(position[0], position[1], floor, hits, drops)
        }
        legX += wx
        legY += wy
        if (legAt == 0L) legAt = now
        if (now - legAt >= LEG_MS) {
            cameraMetres += sqrt(legX * legX + legY * legY)
            legX = 0f
            legY = 0f
            legAt = now
            count(Pedometer.CAMERA, from + (cameraMetres / calibration.stride).toInt())
        }
    }

    private fun report(now: Long, dx: Float, dy: Float, wx: Float, wy: Float) {
        reportMeasured += sqrt(dx * dx + dy * dy)
        reportWalked += sqrt(wx * wx + wy * wy)
        if (reportAt == 0L) reportAt = now
        if (now - reportAt < REPORT_MS) return
        Log.i(TAG, String.format(
            java.util.Locale.US, "gait: camera measured %.2f m, walked %.2f m; steps %d (%s)",
            reportMeasured, reportWalked, steps,
            Pedometer.entries.joinToString(" ") { "${it.name.lowercase()} ${counts[it.ordinal]}" },
        ))
        reportMeasured = 0.0
        reportWalked = 0.0
        reportAt = now
    }

    /** The camera has just lost the floor: hand back to the pedometers. */
    private fun settle() {
        if (wasLive && !cameraLive) {
            wasLive = false
            floorPoints = 0
            rebase()
        }
    }

    fun stop() {
        manager.unregisterListener(this)
        hasFix = false
        glidedAt = 0L
        accelAt = 0L
        compassAt = 0L
    }

    /** The current device-to-world rotation, row-major, copied into [out]. */
    fun rotationInto(out: FloatArray) {
        rotation.copyInto(out)
    }

    /** Device-frame direction to world frame. */
    fun toWorld(v: FloatArray, out: FloatArray) {
        val r = rotation
        out[0] = r[0] * v[0] + r[1] * v[1] + r[2] * v[2]
        out[1] = r[3] * v[0] + r[4] * v[1] + r[5] * v[2]
        out[2] = r[6] * v[0] + r[7] * v[1] + r[8] * v[2]
    }

    /** World-frame direction back to device frame — the transpose, since rotations are unitary. */
    fun toDevice(v: FloatArray, out: FloatArray) {
        val r = rotation
        out[0] = r[0] * v[0] + r[3] * v[1] + r[6] * v[2]
        out[1] = r[1] * v[0] + r[4] * v[1] + r[7] * v[2]
        out[2] = r[2] * v[0] + r[5] * v[1] + r[8] * v[2]
    }

    /**
     * Which way the camera looks, in degrees clockwise from magnetic north, or NaN before the
     * magnetometer has said. It is the game frame's own heading — smooth, and steady through
     * a quick turn — put right by a slowly averaged offset to the magnetometer's, so it neither
     * jitters nor swings about near a parked car the way a bare compass needle does.
     */
    val compass: Float
        get() {
            if (compassAt == 0L) return Float.NaN
            val game = azimuth(rotation)
            if (game.isNaN()) return Float.NaN
            val degrees = Math.toDegrees((game + atan2(offsetY, offsetX)).toDouble()).toFloat()
            return (degrees % 360f + 360f) % 360f
        }

    override fun onSensorChanged(event: SensorEvent) {
        settle()
        when (event.sensor.type) {
            Sensor.TYPE_ACCELEROMETER -> return onAcceleration(event)
            Sensor.TYPE_STEP_DETECTOR -> {
                gait.footfall(event.timestamp)
                return count(Pedometer.DETECTOR, counted(Pedometer.DETECTOR) + 1)
            }
            Sensor.TYPE_STEP_COUNTER -> return onStepCounter(event)
        }
        if (event.sensor === northSensor) return onNorth(event)

        val target = buffers[spare]
        val q = quaternionOf(event)
        SensorManager.getRotationMatrixFromVector(target, q)
        rotation = target
        spare = 1 - spare
        hasFix = true
        if (q.size >= 4) {
            history.add(event.timestamp, q[0], q[1], q[2], q[3])
            stillness.rotation(event.timestamp, q[0], q[1], q[2], q[3])
            q.copyInto(latest)
        }
        rotationMeter.tick(SystemClock.elapsedRealtimeNanos())
        latestAt = event.timestamp
        glide(event.timestamp)
        if (listeners.isNotEmpty()) {
            val pose = pose()
            for (listener in listeners) listener(pose)
        }
    }

    /**
     * Where the phone is and which way it is turned, as of the latest reading. Any thread. See
     * [Pose] for the frame and for how fresh each part is.
     */
    fun pose(): Pose {
        val live = cameraLive
        val source = when {
            !hasFix -> Pose.Source.NONE
            live -> Pose.Source.CAMERA
            steps > 0 -> Pose.Source.STEPS
            else -> Pose.Source.ROTATION
        }
        return Pose(
            latestAt, position, latest, calibration.cameraHeight, source, if (live) floorPoints else 0,
            if (live) velocity else STOPPED, linear, movedAt,
        )
    }

    /**
     * [listener] is handed a fresh [pose] on every orientation reading, on the sensor thread: keep
     * it quick. Safe to call from any thread.
     */
    fun addListener(listener: (Pose) -> Unit) {
        listeners.add(listener)
    }

    fun removeListener(listener: (Pose) -> Unit) {
        listeners.remove(listener)
    }

    /** Some HALs report five values; getRotationMatrixFromVector wants three or four. */
    private fun quaternionOf(event: SensorEvent): FloatArray =
        if (event.values.size >= 4) {
            System.arraycopy(event.values, 0, quaternion, 0, 4); quaternion
        } else {
            System.arraycopy(event.values, 0, vector, 0, 3); vector
        }

    /**
     * The magnetometer's say on where north is, folded into the offset [compass] adds to the game
     * frame's heading — averaged over a couple of seconds, as a unit vector so that 359° and 1°
     * average to north rather than south.
     */
    private fun onNorth(event: SensorEvent) {
        if (!hasFix) return
        SensorManager.getRotationMatrixFromVector(north, quaternionOf(event))
        val magnetic = azimuth(north)
        val game = azimuth(rotation)
        if (magnetic.isNaN() || game.isNaN()) return
        val x = cos(magnetic - game)
        val y = sin(magnetic - game)
        if (compassAt == 0L) {
            offsetX = x
            offsetY = y
        } else {
            val share = 1f - exp(-(event.timestamp - compassAt) / 1e9f / COMPASS_S)
            offsetX += (x - offsetX) * share
            offsetY += (y - offsetY) * share
        }
        compassAt = event.timestamp
    }

    /**
     * Radians clockwise from the frame's y axis to where the camera looks, flattened onto the
     * floor; NaN looking straight up or down, where there is no such thing. In the magnetometer's
     * frame y is north; in the game frame it is wherever it happened to start.
     */
    private fun azimuth(r: FloatArray): Float {
        // The camera looks down the device's -z.
        val east = -r[2]
        val northward = -r[5]
        if (east * east + northward * northward < LEVEL_EPSILON) return Float.NaN
        return atan2(east, northward)
    }

    /**
     * Walk off some of what [owed] holds, on each rotation reading — those arrive steadily
     * whether or not the phone is moving, which makes them a clock. Most of a stride is covered in
     * the first [GLIDE_S] or so, and a burst of steps reported together is caught up just as
     * smoothly.
     */
    private fun glide(timestamp: Long) {
        val dt = if (glidedAt == 0L) 0f else (timestamp - glidedAt) / 1e9f
        glidedAt = timestamp
        if ((owed[0] == 0f && owed[1] == 0f) || dt <= 0f) return
        val share = 1f - exp(-dt / GLIDE_S)
        var dx = owed[0] * share
        var dy = owed[1] * share
        if (abs(owed[0] - dx) < SNAP_M && abs(owed[1] - dy) < SNAP_M) {
            dx = owed[0]
            dy = owed[1]
        }
        position[0] += dx
        position[1] += dy
        owed[0] -= dx
        owed[1] -= dy
    }

    /**
     * The step counter counts from boot, so the first reading after [start] is where this
     * session's count begins. It reports late and in bursts, but it reports everything.
     */
    private fun onStepCounter(event: SensorEvent) {
        val total = event.values[0].toLong()
        if (counterFirst < 0L) counterFirst = total
        if (total > counterLast && counterLast >= 0L) gait.footfall(event.timestamp)
        counterLast = total
        count(Pedometer.COUNTER, (from + total - counterFirst).toInt())
    }

    /**
     * Ground speed from the satellites, run over the time it held and turned into strides. The
     * Doppler speed a GPS fix carries is good to a fraction of a metre a second even when the
     * position is good only to several metres, and at a standstill it reads near nothing, so
     * unlike the distance between fixes it does not add up jitter into a walk. Network fixes have
     * no speed worth the name, and anything faster than running is a ride, not a walk.
     */
    fun onLocation(location: Location) {
        settle()
        if (location.provider != LocationManager.GPS_PROVIDER) return
        val at = location.elapsedRealtimeNanos
        val dt = (at - gpsAt) / 1e9
        val first = gpsAt == 0L
        gpsAt = at
        if (first || dt <= 0.0 || dt > GPS_GAP_S) return
        if (!location.hasSpeed() || !location.hasAccuracy() || location.accuracy > GPS_WORST_M) return
        val speed = location.speed
        if (speed < MIN_WALK_M_S || speed > MAX_WALK_M_S) return
        gpsMetres += speed * dt
        count(Pedometer.GPS, from + (gpsMetres / calibration.stride).toInt())
    }

    /** [pedometer] has got as far as [total]; if that is further than any has, walk the difference. */
    private fun count(pedometer: Pedometer, total: Int) {
        counts[pedometer.ordinal] = maxOf(counts[pedometer.ordinal], total)
        val best = counts.max()
        if (best <= steps) return
        repeat(best - steps) { stride() }
        steps = best
    }

    /**
     * Footfalls out of the raw accelerometer — one of the [Pedometer]s, and the only one on a
     * phone without step sensors of its own or without the permission to use them.
     *
     * Only the vertical part of the acceleration is looked at, in the world frame. Turning the
     * phone to aim moves acceleration between its own axes but hardly shows in this one, while
     * every footfall bounces it: down as the body vaults over the planted foot, up as the next
     * heel strikes. A dip clear below a slow baseline followed by a rise clear above it is one
     * footfall.
     *
     * That alone still mistakes a gun brought up sharply for a step, so footfalls only count in a
     * walk: [WALK_STREAK] in a steady rhythm, after which every one in that rhythm counts as it
     * lands, and the ones that set the rhythm are counted too. A lone jolt, or a few at random,
     * never are — and since the most any pedometer counts is believed, a false step here is a
     * false step everywhere.
     *
     * Every filter here is set in seconds, not in readings, so it behaves the same however fast
     * the sensor happens to report.
     */
    private fun onAcceleration(event: SensorEvent) {
        stillness.accel(event.timestamp, event.values[0], event.values[1], event.values[2])
        if (!hasFix) return
        val dt = if (accelAt == 0L) 0f else ((event.timestamp - accelAt) / 1e9f).coerceAtMost(MAX_DT_S)
        accelAt = event.timestamp
        toWorld(event.values, up)
        settleAcceleration(dt)
        val vertical = up[2]
        if (rhythm.add(event.timestamp, vertical)) gait.footfall(event.timestamp)
        baseline += (vertical - baseline) * ease(dt, BASELINE_S)
        swing += (vertical - baseline - swing) * ease(dt, SMOOTH_S)

        // A swing this hard is a knock or a swung barrel, not a stride.
        if (abs(swing) > STEP_CEILING) {
            armed = false
            held = 0
            walking = false
            return
        }
        if (!armed) {
            if (swing < -STEP_THRESHOLD) armed = true
            return
        }
        if (swing < STEP_THRESHOLD) return
        armed = false
        footfall(event.timestamp)
    }

    /** One footfall, counted only once it is part of a steady walk. */
    private fun footfall(timestamp: Long) {
        val gap = timestamp - lastFootfallAt
        // Still the same footfall, wobbling on its way down.
        if (gap < MIN_GAP_NS) return
        lastFootfallAt = timestamp
        // Even a lone one: the gait gate only needs a hint that the feet are moving.
        gait.footfall(timestamp)

        val inPace = gap <= MAX_GAP_NS
        val steady = inPace && (lastGap == 0L || gap in lastGap * 3 / 5..lastGap * 8 / 5)
        lastGap = if (inPace) gap else 0L
        if (!steady) {
            // The first of what may turn out to be a walk.
            walking = false
            held = 1
            return
        }
        if (walking) return count(Pedometer.MOTION, counted(Pedometer.MOTION) + 1)
        held += 1
        if (held < WALK_STREAK) return
        walking = true
        count(Pedometer.MOTION, counted(Pedometer.MOTION) + held)
        held = 0
    }

    private fun ease(dt: Float, seconds: Float): Float = dt / (seconds + dt)

    /**
     * What is left of the world acceleration in [up] once its slow mean is taken off: gravity, and
     * whatever bias this accelerometer has, both of which hardly change, are in the mean; walking,
     * a push or a stop are not. Smoothed over a few readings, which is enough for reading it.
     */
    private fun settleAcceleration(dt: Float) {
        if (!accelPrimed) {
            up.copyInto(accelMean)
            accelPrimed = true
        }
        for (k in 0..2) {
            accelMean[k] += (up[k] - accelMean[k]) * ease(dt, GRAVITY_S)
            linear[k] += (up[k] - accelMean[k] - linear[k]) * ease(dt, ACCEL_SMOOTH_S)
        }
    }

    /**
     * One stride, in whatever direction the phone is facing, flattened onto the floor — unless the
     * camera is measuring the real thing.
     */
    private fun stride() {
        if (!TRACK_WALKING || !hasFix || cameraLive) return

        forward[0] = 0f; forward[1] = 0f; forward[2] = -1f
        toWorld(forward, stepHeading)
        stepHeading[2] = 0f
        val length = sqrt(stepHeading[0] * stepHeading[0] + stepHeading[1] * stepHeading[1])
        if (length < 1e-4f) return // straight up or down: no heading to walk along

        owed[0] += stepHeading[0] / length * calibration.stride
        owed[1] += stepHeading[1] / length * calibration.stride
    }

    override fun onAccuracyChanged(sensor: Sensor?, accuracy: Int) = Unit

    private companion object {
        const val GRAVITY = 9.81f

        /**
         * Acceleration: how slowly its mean follows, taking gravity and bias out, and how much
         * what is left is smoothed. Velocity: how quickly it follows the camera's moves.
         */
        const val GRAVITY_S = 2f
        const val ACCEL_SMOOTH_S = 0.08f
        const val VELOCITY_S = 0.2f

        /**
         * 200 Hz, for orientation and acceleration: Android's ceiling for apps without the
         * HIGH_SAMPLING_RATE_SENSORS permission since 12. The default "game" rate is only 50.
         */
        const val MOTION_PERIOD_US = 5_000

        /**
         * Set false to stop dead reckoning moving the camera at all, leaving rotation-only
         * tracking. Worth reaching for if things anchored in the room start drifting: a false
         * step costs a whole stride of phantom movement, and nothing here can ever detect
         * that it happened.
         */
        const val TRACK_WALKING = true

        /** Most of a stride is walked through in this long; see [glide]. */
        const val GLIDE_S = 0.12f

        /** Closer than this and the rest of a stride is simply taken. */
        const val SNAP_M = 0.005f

        /**
         * How slowly the baseline follows the vertical, so standing on a slope or holding the
         * phone at a new angle is not read as a step; and how much the swing is smoothed, which
         * takes the buzz off it without blunting a footfall.
         */
        const val BASELINE_S = 1.0f
        const val SMOOTH_S = 0.04f

        /** Readings further apart than this were not continuous, and are not filtered as if they were. */
        const val MAX_DT_S = 0.1f

        /**
         * A footfall bounces the vertical by 2–4 m/s^2 either way, held at the chest or strapped
         * to a gun. The rhythm in [footfall] is what keeps aiming out, which leaves the threshold
         * free to sit low enough to catch a soft step.
         */
        const val STEP_THRESHOLD = 1.2f
        const val STEP_CEILING = 14f

        /** Walking pace, from a brisk four steps a second to a dawdle. */
        const val MIN_GAP_NS = 250_000_000L
        const val MAX_GAP_NS = 1_500_000_000L

        /** Footfalls in a steady rhythm before any of them is believed. */
        const val WALK_STREAK = 3

        /**
         * GPS: fixes further apart than this are not one continuous walk; vaguer than this, the
         * speed is not trusted either; and walking is anything from a stroll to a run.
         */
        const val GPS_GAP_S = 4.0
        const val GPS_WORST_M = 25f
        const val MIN_WALK_M_S = 0.5f
        const val MAX_WALK_M_S = 4f

        /**
         * The camera counts as watching the floor for this long after its last good measurement,
         * which bridges the odd frame it cannot read; and its distance is counted in legs this long.
         */
        const val CAMERA_HOLD_MS = 600L
        const val LEG_MS = 500L

        const val TAG = "Pose"
        const val REPORT_MS = 3_000L


        /** How slowly the compass follows the magnetometer, which jitters and is pulled about by steel. */
        const val COMPASS_S = 2f

        /** Below this, the camera is looking too nearly straight up or down to have a heading. */
        const val LEVEL_EPSILON = 0.01f

        val STOPPED = FloatArray(3)

        fun identity() = floatArrayOf(1f, 0f, 0f, 0f, 1f, 0f, 0f, 0f, 1f)
    }
}
