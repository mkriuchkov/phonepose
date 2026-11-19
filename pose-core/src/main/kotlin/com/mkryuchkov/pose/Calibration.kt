package com.mkryuchkov.pose

/**
 * What the library cannot read off the phone and has to be told, or has to learn.
 *
 * The camera's optics are not in here: focal length, optical centre and sensor orientation come
 * from the camera itself (see CameraIntrinsics in pose-android). What is in here is about how the
 * phone is carried and how its clocks line up, which differs from one person, phone model or
 * robot to the next. The defaults are what was measured on a Tank 3 Pro held out in front at chest
 * height, and they are a fair start on any phone held that way.
 *
 * How to find each value is the app's business — a walk of known length, a print-out target,
 * the user's height — and docs/CALIBRATION.md describes the ways. Plain values, so an app can
 * store them however it likes.
 */
data class Calibration(
    /**
     * How far above the floor the camera is carried, metres. Floor odometry measures everything
     * in units of this, so it is the scale of every distance: 10 cm off is about 7 % off. A walk
     * of known length calibrates it — see [rescaledFor].
     */
    val cameraHeight: Float = 1.35f,

    /**
     * From the timestamp the camera puts on a frame to the moment that best stands for the whole
     * frame, nanoseconds: half the exposure plus half the rolling-shutter skew. Matters when the
     * phone turns: 10 ms off at a brisk turn is half a degree.
     */
    val frameDelayNs: Long = 25_000_000L,

    /**
     * Focal length as a share of the frame's width (pixels over pixels, so any frame size), if the
     * camera's own figure is known to be off. The Tank 3's main camera reports 2750 / 4080 = 0.674.
     */
    val focalOverride: Float? = null,

    /** Length of one stride, metres, for the pedometers that take over when the camera is blind. */
    val stride: Float = 0.70f,
) {

    /**
     * The calibration that would have measured [measured] metres as [actual]: for a walk of known
     * length. Only the scale changes, which is the camera height, and the stride with it.
     */
    fun rescaledFor(measured: Float, actual: Float): Calibration {
        require(measured > 0f && actual > 0f) { "distances must be positive: $measured, $actual" }
        val k = actual / measured
        return copy(cameraHeight = cameraHeight * k, stride = stride * k)
    }

    companion object {
        val DEFAULT = Calibration()
    }
}
