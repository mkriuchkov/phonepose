package com.mkryuchkov.pose.vision

import android.content.Context
import android.graphics.Bitmap
import android.os.Handler
import android.os.HandlerThread
import android.util.Log
// LiteRT kept TFLite's package names through the rebrand; only the Maven artifact changed.
import org.tensorflow.lite.Interpreter
import java.io.File
import java.io.FileInputStream
import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.nio.MappedByteBuffer
import java.nio.channels.FileChannel

/**
 * Monocular depth from the preview, via MiDaS v2.1 small on LiteRT.
 *
 * The model takes a 256x256 RGB image and returns *relative inverse depth*: bigger means nearer,
 * on an arbitrary per-frame scale with no units. Two consequences run through everything below.
 *
 * First, it has to be calibrated against something that knows about metres, and the only such
 * thing here is the camera's focus distance — see [calibrate]. Second, the calibration is only
 * ever approximate, because MiDaS is affine-invariant: its output is a scale *and an offset* away
 * from true inverse depth, and one reference point can only solve the scale. Distances near the
 * calibration point are decent; far from it they drift.
 *
 * The model ships inside the APK (see pose-vision/build.gradle.kts) and is memory-mapped straight out of
 * it, so clearing the app's data or cache cannot lose it. A copy pushed to the app's external
 * files directory takes precedence, for trying another model without a rebuild. Should neither
 * load, the whole class is inert and [dioptersAt] returns [Float.NaN], which every caller already
 * treats as "no reading" — depth is an enhancement, never a requirement.
 */
class DepthEstimator(private val context: Context) {

    private var interpreter: Interpreter? = null

    private var thread: HandlerThread? = null
    private var handler: Handler? = null

    private val input: ByteBuffer =
        ByteBuffer.allocateDirect(SIDE * SIDE * 3 * 4).order(ByteOrder.nativeOrder())
    private val output: ByteBuffer =
        ByteBuffer.allocateDirect(SIDE * SIDE * 4).order(ByteOrder.nativeOrder())

    private val pixels = IntArray(SIDE * SIDE)

    /** Newest depth map, or null. Written on the inference thread, read on the UI thread. */
    @Volatile
    private var depth: FloatArray? = null

    /** Diopters per unit of model output, from [calibrate]. NaN until the lens agrees to help. */
    @Volatile
    private var dioptersPerUnit: Float = Float.NaN

    @Volatile
    private var busy = false
    private var frames = 0

    val ready: Boolean get() = interpreter != null

    /** Whether depth is not merely running but calibrated, and so worth believing in metres. */
    val calibrated: Boolean get() = depth != null && dioptersPerUnit.isFinite()

    fun start() {
        if (interpreter != null) return
        val external = externalModel()
        val source = if (external.isFile && external.length() > 0) external.absolutePath else "the APK"
        interpreter = runCatching { buildInterpreter(mapModel(external)) }
            .onFailure { Log.w(TAG, "depth model failed to load from $source — depth disabled", it) }
            .getOrNull()
            ?: return

        thread = HandlerThread("depth").also { it.start() }
        handler = Handler(thread!!.looper)
        Log.i(TAG, "depth model loaded from $source, on CPU x$CPU_THREADS")
    }

    fun stop() {
        handler?.removeCallbacksAndMessages(null)
        thread?.quitSafely()
        thread = null
        handler = null
        runCatching { interpreter?.close() }
        interpreter = null
        depth = null
        dioptersPerUnit = Float.NaN
        busy = false
    }

    /**
     * Offer a frame. Dropped if one is already in flight — depth only has to keep up with a hand
     * holding a phone, and a queue would just serve up stale frames late.
     */
    fun submit(frame: Bitmap) {
        val handler = handler ?: return
        if (busy) return
        busy = true

        frame.getPixels(pixels, 0, SIDE, 0, 0, SIDE, SIDE)
        handler.post {
            runCatching { infer() }.onFailure { Log.w(TAG, "depth inference failed", it) }
            busy = false
        }
    }

    /**
     * Tie the arbitrary model scale to the lens. [focusDiopters] is what autofocus reports for the
     * centre of the frame, so the model's value at the centre must mean the same thing; their
     * ratio converts the whole map.
     */
    fun calibrate(focusDiopters: Float) {
        if (!focusDiopters.isFinite() || focusDiopters <= 0f) return
        val map = depth ?: return
        val centre = map[(SIDE / 2) * SIDE + SIDE / 2]
        if (centre <= MIN_USABLE_UNIT) return // centre is at the far plane; ratio would explode

        val solved = focusDiopters / centre
        // Ease towards it: the model renormalises per frame, so a single frame is a noisy vote.
        val previous = dioptersPerUnit
        dioptersPerUnit = if (previous.isFinite()) previous + (solved - previous) * SMOOTHING else solved
    }

    /**
     * Reciprocal distance at a point on screen, both coordinates normalised to [0,1].
     * [Float.NaN] when there is no model, no frame yet, or no calibration.
     */
    fun dioptersAt(u: Float, v: Float): Float {
        val map = depth ?: return Float.NaN
        val scale = dioptersPerUnit
        if (!scale.isFinite()) return Float.NaN

        val x = (u * SIDE).toInt().coerceIn(0, SIDE - 1)
        val y = (v * SIDE).toInt().coerceIn(0, SIDE - 1)
        val unit = map[y * SIDE + x]
        if (unit <= MIN_USABLE_UNIT) return Float.NaN
        return unit * scale
    }

    private fun infer() {
        val interpreter = interpreter ?: return

        input.rewind()
        for (pixel in pixels) {
            // ImageNet normalisation, on [0,1] pixels, in RGB order.
            input.putFloat(((pixel shr 16 and 0xFF) / 255f - 0.485f) / 0.229f)
            input.putFloat(((pixel shr 8 and 0xFF) / 255f - 0.456f) / 0.224f)
            input.putFloat(((pixel and 0xFF) / 255f - 0.406f) / 0.225f)
        }
        input.rewind()
        output.rewind()

        val started = System.nanoTime()
        interpreter.run(input, output)
        if (++frames % LOG_EVERY == 0) {
            Log.i(TAG, "depth: ${(System.nanoTime() - started) / 1_000_000} ms/frame")
        }

        output.rewind()
        val map = FloatArray(SIDE * SIDE)
        for (i in map.indices) map[i] = output.getFloat()
        depth = map
    }

    /**
     * On the CPU, through XNNPACK. The GPU is faster per frame, but on this phone it also draws
     * the preview and the scene, and the one time the model ran on it alongside them the phone
     * froze solid. A frame a second of a small model is well within two big cores, and leaves the
     * rest to the camera and the floor odometry.
     */
    private fun buildInterpreter(model: MappedByteBuffer): Interpreter {
        val options = Interpreter.Options()
        options.numThreads = CPU_THREADS
        options.setUseXNNPACK(true)
        return Interpreter(model, options)
    }

    /**
     * The model, memory-mapped: a copy pushed to [external] if there is one, else the one inside
     * the APK, where it is stored uncompressed so it can be mapped in place with no copy at all.
     */
    private fun mapModel(external: File): MappedByteBuffer {
        if (external.isFile && external.length() > 0) {
            return FileInputStream(external).channel.use { it.map(FileChannel.MapMode.READ_ONLY, 0, it.size()) }
        }
        return context.assets.openFd(MODEL_NAME).use { fd ->
            FileInputStream(fd.fileDescriptor).channel.use {
                it.map(FileChannel.MapMode.READ_ONLY, fd.startOffset, fd.declaredLength)
            }
        }
    }

    private fun externalModel() = File(context.getExternalFilesDir(null), MODEL_NAME)

    private companion object {
        const val TAG = "Pose"
        const val MODEL_NAME = "depth.tflite"
        const val SIDE = 256

        /** Below this the model is saying "far plane", and dividing by it is meaningless. */
        const val MIN_USABLE_UNIT = 1e-3f
        const val SMOOTHING = 0.2f

        const val CPU_THREADS = 2

        /** Log how long inference takes once in this many frames. */
        const val LOG_EVERY = 30
    }
}
