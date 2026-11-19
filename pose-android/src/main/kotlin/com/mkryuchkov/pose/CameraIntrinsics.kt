package com.mkryuchkov.pose

import android.hardware.camera2.CameraCharacteristics

/**
 * The optics of a camera, for frames [width] pixels wide that cover the whole sensor width — read
 * off the camera itself, so that nobody has to measure them.
 *
 * Camera2 reports them at several levels of detail, and the best one there is wins:
 * 1. [Calibration.focalOverride], when the app has measured better;
 * 2. LENS_INTRINSIC_CALIBRATION, the maker's own calibration, which few phones fill in;
 * 3. the lens's focal length over the sensor's physical width, which every camera reports and
 *    which is good to a few percent.
 */
class CameraIntrinsics(
    val width: Int,
    /** Focal length in pixels of a [width]-wide frame. */
    val focal: Float,
    /** Which way the sensor is turned from the device's natural orientation: 0, 90, 180 or 270. */
    val sensorOrientation: Int,
    /** Whether frames are stamped on elapsedRealtime, as the sensors are, rather than the monotonic clock. */
    val realtimeClock: Boolean,
    /** Where [focal] came from, for the log. */
    val focalFrom: String,
) {
    /** Horizontal field of view across the sensor's width, radians. */
    val fieldOfView: Float get() = 2f * kotlin.math.atan(width / 2f / focal)

    companion object {
        /** Null when the camera reports too little to work the focal length out at all. */
        fun of(c: CameraCharacteristics, width: Int, calibration: Calibration = Calibration.DEFAULT): CameraIntrinsics? {
            val orientation = c.get(CameraCharacteristics.SENSOR_ORIENTATION) ?: 90
            val realtime = c.get(CameraCharacteristics.SENSOR_INFO_TIMESTAMP_SOURCE) ==
                CameraCharacteristics.SENSOR_INFO_TIMESTAMP_SOURCE_REALTIME
            val active = c.get(CameraCharacteristics.SENSOR_INFO_ACTIVE_ARRAY_SIZE)
            val intrinsics = c.get(CameraCharacteristics.LENS_INTRINSIC_CALIBRATION)
            val override = calibration.focalOverride
            val (focal, from) = when {
                override != null -> override * width to "calibration"
                active != null && intrinsics != null && intrinsics[0] > 0f ->
                    intrinsics[0] * width / active.width() to "lens calibration"
                else -> {
                    val size = c.get(CameraCharacteristics.SENSOR_INFO_PHYSICAL_SIZE) ?: return null
                    val lens = c.get(CameraCharacteristics.LENS_INFO_AVAILABLE_FOCAL_LENGTHS)?.firstOrNull() ?: return null
                    lens / size.width * width to "lens and sensor size"
                }
            }
            return CameraIntrinsics(width, focal, orientation, realtime, from)
        }
    }
}
