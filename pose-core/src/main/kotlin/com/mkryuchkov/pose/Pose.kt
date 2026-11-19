package com.mkryuchkov.pose

import kotlin.math.asin
import kotlin.math.atan2
import kotlin.math.sqrt

/**
 * Where the phone is and which way it is turned, at one moment: what the library is for.
 *
 * The world frame is the one the phone's game rotation vector keeps: z straight up, x and y level,
 * with y wherever the phone happened to point when tracking started. It does not know where north
 * is. PoseTracker.compass gives that separately. The origin is where tracking started, at the
 * camera's height: the floor is at z = −[heightAboveFloor].
 *
 * The device axes are Android's: x to the right of the screen, y up it, z out of it, so the back
 * camera looks along −z.
 *
 * Each part arrives at its own rate, the fast ones corrected by the slow:
 * - [rotation] comes from the IMU at sensor rate, typically 100–200 Hz.
 * - [position] comes from floor odometry at the camera's frame rate, typically 30 Hz, or from the
 *   pedometers while the camera cannot see the floor.
 * - [source] says which of those [position] came from.
 *
 * Immutable: hold on to one as long as you like.
 */
class Pose(
    /** When, nanoseconds on the sensors' clock (elapsedRealtimeNanos on Android). */
    val timeNs: Long,
    /** Camera position in world metres, x, y, z. */
    position: FloatArray,
    /** Device-to-world rotation as a unit quaternion x, y, z, w. */
    quaternion: FloatArray,
    /** How high the camera is above the floor, metres. */
    val heightAboveFloor: Float,
    val source: Source,
    /** How many floor points agreed on the camera's last move; 0 when it was not the camera. */
    val floorPoints: Int,
) {

    enum class Source {
        /** No orientation reading yet: everything is identity and zero. */
        NONE,

        /** Orientation only: the phone has not been seen to move, or nothing could measure it. */
        ROTATION,

        /** The camera measured the last move over the floor. The good one. */
        CAMERA,

        /** The camera could not see the floor, and steps were counted instead. */
        STEPS,
    }

    private val p = position.copyOf(3)
    private val q = quaternion.copyOf(4)

    val x: Float get() = p[0]
    val y: Float get() = p[1]
    val z: Float get() = p[2]

    fun position(out: FloatArray = FloatArray(3)): FloatArray = p.copyInto(out)

    fun quaternion(out: FloatArray = FloatArray(4)): FloatArray = q.copyInto(out)

    /** Device-to-world rotation, row-major 3×3. */
    fun rotation(out: FloatArray = FloatArray(9)): FloatArray {
        RotationHistory.toMatrix(q, out)
        return out
    }

    /**
     * Which way the camera looks, radians clockwise from the world's y axis, flattened onto the
     * floor. NaN when looking straight up or down.
     */
    val yaw: Float
        get() {
            val m = rotation()
            val lookX = -m[2]
            val lookY = -m[5]
            if (lookX * lookX + lookY * lookY < LEVEL_EPSILON) return Float.NaN
            return atan2(lookX, lookY)
        }

    /** How far above the horizon the camera looks, radians: negative looking down, −π/2 at the floor. */
    val pitch: Float
        get() = asin((-rotation()[8]).coerceIn(-1f, 1f))

    /**
     * How far the phone is turned about the camera's axis, radians clockwise as the screen's user
     * sees it: 0 with the screen upright, π/2 lying on its right side. NaN looking straight up or
     * down, where the horizon gives nothing to measure against.
     */
    val roll: Float
        get() {
            val m = rotation()
            // The screen's right and up axes, as world vectors: how far each points up.
            val rightUp = m[6]
            val upUp = m[7]
            if (rightUp * rightUp + upUp * upUp < LEVEL_EPSILON) return Float.NaN
            return atan2(-rightUp, upUp)
        }

    /** Distance from where tracking started, along the floor, metres. */
    val travelled: Float get() = sqrt(p[0] * p[0] + p[1] * p[1])

    override fun toString(): String = String.format(
        java.util.Locale.US,
        "Pose(%.2f, %.2f, %.2f m; yaw %.0f° pitch %.0f° roll %.0f°; %s)",
        x, y, z, Math.toDegrees(yaw.toDouble()), Math.toDegrees(pitch.toDouble()),
        Math.toDegrees(roll.toDouble()), source,
    )

    companion object {
        private const val LEVEL_EPSILON = 0.01f

        val NONE = Pose(0L, FloatArray(3), floatArrayOf(0f, 0f, 0f, 1f), Calibration.DEFAULT.cameraHeight, Source.NONE, 0)
    }
}
