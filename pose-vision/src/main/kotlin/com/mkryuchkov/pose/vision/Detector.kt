package com.mkryuchkov.pose.vision

import android.content.Context
import android.graphics.Bitmap
import android.os.Handler
import android.os.HandlerThread
import android.os.SystemClock
import android.util.Log
import com.google.ai.edge.litert.Accelerator
import com.google.ai.edge.litert.CompiledModel
import com.google.ai.edge.litert.TensorBuffer
import kotlin.math.exp

/**
 * What is in front of the camera: RF-DETR Nano, a transformer detector trained on COCO's eighty
 * everyday things — people, chairs, sofas, tables, beds, cars — run on LiteRT's CompiledModel.
 *
 * The model comes as two graphs (see pose-vision/build.gradle.kts), split where the original picks its 300
 * best proposals, because that step has no GPU op: graph A sees the image and proposes, the
 * picking happens here, and graph B turns the picked proposals into boxes and classes.
 *
 * The GPU first, at low priority — it also draws the preview and the scene, and depth on the GPU
 * at normal priority once froze the phone — and the CPU if the GPU will not have it. A frame a
 * second is plenty: furniture stays put, and people do not cross a room in a second.
 *
 * Frames come from [submit]; the newest result is [seen], in the frame's own coordinates, 0–1
 * from the top left. Should the model not load, the class is inert and [seen] stays empty.
 */
class Detector(private val context: Context) {

    class Seen(
        /** COCO category id; see [LABELS]. */
        val id: Int,
        val score: Float,
        val left: Float,
        val top: Float,
        val right: Float,
        val bottom: Float,
    ) {
        val label: String get() = LABELS.getOrElse(id) { "" }
    }

    private var graphA: CompiledModel? = null
    private var graphB: CompiledModel? = null
    private var inA: List<TensorBuffer> = emptyList()
    private var outA: List<TensorBuffer> = emptyList()
    private var inB: List<TensorBuffer> = emptyList()
    private var outB: List<TensorBuffer> = emptyList()

    // Which buffer is which: the converter's slot order is arbitrary, sizes are not.
    private var classSlot = 0
    private var coordSlot = 0
    private var memorySlot = 0
    private var memoryIn = 0
    private var refIn = 0
    private var boxSlot = 0
    private var logitSlot = 0

    private var thread: HandlerThread? = null
    private var handler: Handler? = null

    private val pixels = IntArray(SIDE * SIDE)
    private val chw = FloatArray(3 * SIDE * SIDE)
    private val refs = FloatArray(QUERIES * 4)
    private val order = Array(PROPOSALS) { it }
    private val best = FloatArray(PROPOSALS)

    @Volatile
    private var busy = false
    private var frames = 0

    /** Which accelerator it got, or null if it did not load. */
    @Volatile
    var accelerator: Accelerator? = null
        private set

    /** The newest detections, best first. Written on the detector's thread, read anywhere. */
    @Volatile
    var seen: List<Seen> = emptyList()
        private set

    /** When [seen] was taken, on [SystemClock.elapsedRealtime]. */
    @Volatile
    var seenAt = 0L
        private set

    val ready: Boolean get() = accelerator != null

    /** Loads on its own thread, since compiling for the GPU takes a moment. */
    fun start() {
        if (thread != null) return
        thread = HandlerThread("detector").also { it.start() }
        handler = Handler(thread!!.looper).also { it.post(::load) }
    }

    fun stop() {
        val h = handler ?: return
        h.removeCallbacksAndMessages(null)
        h.post(::unload)
        thread?.quitSafely()
        thread = null
        handler = null
        busy = false
        seen = emptyList()
    }

    /** Offer a [SIDE]×[SIDE] frame. Dropped if one is already in flight or the model is not up. */
    fun submit(frame: Bitmap) {
        val h = handler ?: return
        if (busy || !ready) return
        busy = true
        frame.getPixels(pixels, 0, SIDE, 0, 0, SIDE, SIDE)
        h.post {
            runCatching { detect() }.onFailure { Log.w(TAG, "detection failed", it) }
            busy = false
        }
    }

    private fun load() {
        for (accel in ACCELERATORS) {
            val ok = runCatching {
                graphA = compile("detect_a.tflite", accel)
                graphB = compile("detect_b.tflite", accel)
                bind()
            }.onFailure {
                Log.w(TAG, "detector would not load on $accel", it)
                unload()
            }.isSuccess
            if (ok) {
                accelerator = accel
                Log.i(TAG, "detector loaded on $accel")
                return
            }
        }
    }

    private fun compile(name: String, accel: Accelerator): CompiledModel {
        val options = CompiledModel.Options(accel)
        when (accel) {
            Accelerator.GPU -> options.gpuOptions = CompiledModel.GpuOptions(
                priority = CompiledModel.GpuOptions.Priority.LOW,
                precision = CompiledModel.GpuOptions.Precision.FP16,
            )
            Accelerator.CPU -> options.cpuOptions = CompiledModel.CpuOptions(numThreads = CPU_THREADS)
            else -> Unit
        }
        return CompiledModel.create(context.assets, name, options)
    }

    /** Buffers for both graphs, and which slot is which, told apart by how many floats each holds. */
    private fun bind() {
        val a = graphA!!
        val b = graphB!!
        inA = a.createInputBuffers()
        outA = a.createOutputBuffers()
        inB = b.createInputBuffers()
        outB = b.createOutputBuffers()
        val aOut = outA.map { it.readFloat().size }
        classSlot = slot(aOut, PROPOSALS * CLASSES)
        coordSlot = slot(aOut, PROPOSALS * 4)
        memorySlot = slot(aOut, PROPOSALS * HIDDEN)
        val bIn = inB.map { it.readFloat().size }
        memoryIn = slot(bIn, PROPOSALS * HIDDEN)
        refIn = slot(bIn, QUERIES * 4)
        val bOut = outB.map { it.readFloat().size }
        boxSlot = slot(bOut, QUERIES * 4)
        logitSlot = slot(bOut, QUERIES * CLASSES)
    }

    /** The slot holding exactly [floats] floats. */
    private fun slot(sizes: List<Int>, floats: Int): Int =
        sizes.indexOf(floats).takeIf { it >= 0 }
            ?: throw IllegalStateException("no buffer of $floats floats among $sizes")

    private fun unload() {
        for (buffer in inA + outA + inB + outB) runCatching { buffer.close() }
        inA = emptyList(); outA = emptyList(); inB = emptyList(); outB = emptyList()
        runCatching { graphA?.close() }
        runCatching { graphB?.close() }
        graphA = null
        graphB = null
        accelerator = null
    }

    private fun detect() {
        val a = graphA ?: return
        val b = graphB ?: return
        val started = SystemClock.elapsedRealtime()

        // RGB, ImageNet mean and deviation, channels first.
        val plane = SIDE * SIDE
        for (i in 0 until plane) {
            val p = pixels[i]
            chw[i] = ((p shr 16 and 0xFF) / 255f - 0.485f) / 0.229f
            chw[plane + i] = ((p shr 8 and 0xFF) / 255f - 0.456f) / 0.224f
            chw[2 * plane + i] = ((p and 0xFF) / 255f - 0.406f) / 0.225f
        }
        inA[0].writeFloat(chw)
        a.run(inA, outA)
        val classes = outA[classSlot].readFloat()
        val coords = outA[coordSlot].readFloat()

        // The 300 best proposals by their strongest class, and where each one is.
        for (p in 0 until PROPOSALS) {
            var top = Float.NEGATIVE_INFINITY
            for (c in 0 until CLASSES) top = maxOf(top, classes[p * CLASSES + c])
            best[p] = top
        }
        java.util.Arrays.sort(order) { x, y -> best[y].compareTo(best[x]) }
        for (q in 0 until QUERIES) System.arraycopy(coords, order[q] * 4, refs, q * 4, 4)

        inB[memoryIn].writeFloat(outA[memorySlot].readFloat())
        inB[refIn].writeFloat(refs)
        b.run(inB, outB)

        seen = decode(outB[boxSlot].readFloat(), outB[logitSlot].readFloat())
        seenAt = SystemClock.elapsedRealtime()
        if (++frames % LOG_EVERY == 0) {
            Log.i(TAG, "detector: ${seenAt - started} ms on $accelerator · " +
                seen.joinToString { "${it.label} %.2f".format(java.util.Locale.US, it.score) })
        }
    }

    companion object {
        private const val TAG = "Pose"

        /** The square the model sees. */
        const val SIDE = 384

        private const val PROPOSALS = 576
        private const val QUERIES = 300
        private const val CLASSES = 91
        private const val HIDDEN = 256

        private val ACCELERATORS = listOf(Accelerator.GPU, Accelerator.CPU)
        private const val CPU_THREADS = 2
        private const val LOG_EVERY = 10

        /** Below this a detection is a guess; RF-DETR's own examples use about this. */
        const val MIN_SCORE = 0.45f

        /** Two boxes of one class overlapping this much are one thing seen twice. */
        const val SAME_IOU = 0.6f

        /**
         * Graph B's raw output to detections: boxes are centre and size, 0–1; logits score each of
         * the 91 COCO ids, 0 unused. Sigmoid, threshold, corners, then per-class non-maximum
         * suppression. Plain Kotlin, for testing without a phone.
         */
        fun decode(boxes: FloatArray, logits: FloatArray, minScore: Float = MIN_SCORE): List<Seen> {
            val queries = boxes.size / 4
            val classes = logits.size / queries
            val found = ArrayList<Seen>()
            for (q in 0 until queries) {
                var id = 0
                var top = Float.NEGATIVE_INFINITY
                for (c in 1 until classes) {
                    val v = logits[q * classes + c]
                    if (v > top) { top = v; id = c }
                }
                val score = 1f / (1f + exp(-top))
                if (score < minScore || LABELS.getOrElse(id) { "" }.isEmpty()) continue
                val cx = boxes[q * 4]
                val cy = boxes[q * 4 + 1]
                val w = boxes[q * 4 + 2]
                val h = boxes[q * 4 + 3]
                found += Seen(id, score, cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2)
            }
            found.sortByDescending { it.score }
            val kept = ArrayList<Seen>()
            for (s in found) if (kept.none { it.id == s.id && iou(it, s) > SAME_IOU }) kept += s
            return kept
        }

        fun iou(a: Seen, b: Seen): Float {
            val w = minOf(a.right, b.right) - maxOf(a.left, b.left)
            val h = minOf(a.bottom, b.bottom) - maxOf(a.top, b.top)
            if (w <= 0f || h <= 0f) return 0f
            val inter = w * h
            val union = (a.right - a.left) * (a.bottom - a.top) + (b.right - b.left) * (b.bottom - b.top) - inter
            return if (union > 0f) inter / union else 0f
        }

        /** COCO category ids to names; the gaps are ids the dataset never used. */
        val LABELS = arrayOf(
            "", "person", "bicycle", "car", "motorcycle", "airplane", "bus", "train", "truck", "boat",
            "traffic light", "fire hydrant", "", "stop sign", "parking meter", "bench", "bird", "cat",
            "dog", "horse", "sheep", "cow", "elephant", "bear", "zebra", "giraffe", "", "backpack",
            "umbrella", "", "", "handbag", "tie", "suitcase", "frisbee", "skis", "snowboard",
            "sports ball", "kite", "baseball bat", "baseball glove", "skateboard", "surfboard",
            "tennis racket", "bottle", "", "wine glass", "cup", "fork", "knife", "spoon", "bowl",
            "banana", "apple", "sandwich", "orange", "broccoli", "carrot", "hot dog", "pizza", "donut",
            "cake", "chair", "couch", "potted plant", "bed", "", "dining table", "", "", "toilet", "",
            "tv", "laptop", "mouse", "remote", "keyboard", "cell phone", "microwave", "oven",
            "toaster", "sink", "refrigerator", "", "book", "clock", "vase", "scissors", "teddy bear",
            "hair drier", "toothbrush",
        )

        /**
         * What stands on the floor and cannot be walked through, for [FloorMap]. Not people or
         * animals — they move — and not what sits on a table, which the table already blocks.
         */
        val OBSTACLES = setOf(
            "bicycle", "car", "motorcycle", "bus", "truck", "fire hydrant", "bench", "chair", "couch",
            "potted plant", "bed", "dining table", "toilet", "refrigerator", "oven", "sink",
            "suitcase", "parking meter",
        )
    }
}
