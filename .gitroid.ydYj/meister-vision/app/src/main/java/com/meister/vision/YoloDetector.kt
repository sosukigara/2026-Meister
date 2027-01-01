package com.meister.vision

import ai.onnxruntime.OnnxTensor
import ai.onnxruntime.OrtEnvironment
import ai.onnxruntime.OrtSession
import ai.onnxruntime.TensorInfo
import android.content.Context
import android.graphics.Bitmap
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import android.graphics.Rect
import android.util.Log
import java.nio.FloatBuffer
import java.util.Arrays

// Pre/infer/post pipeline matches PC yolo_detector.cpp.
class YoloDetector(
    context: Context,
    // 320 model is ~4x faster than 640.
    modelName: String = "yolov8n-320.onnx",
    private val threads: Int = 4,
    // Try NNAPI first and fall back to CPU if session creation fails.
    useNnapi: Boolean = true,
) : Detector {
    companion object {
        private const val TAG = "YoloDetector"
        // Fallback when model input shape is dynamic or non-square.
        const val DEFAULT_INPUT_SIZE = 640
        const val IOU_THRESHOLD = 0.45f
        const val PAD_COLOR = 114

        // OrtEnvironment is process-singleton; keep alive for the app lifetime.
        private val sharedEnv: OrtEnvironment by lazy { OrtEnvironment.getEnvironment() }

        private fun YoloDetector.createSession(
            modelBytes: ByteArray,
            threads: Int,
            nnapi: Boolean,
        ): OrtSession {
            val opts = OrtSession.SessionOptions()
            try {
                opts.setIntraOpNumThreads(threads)
                if (nnapi) opts.addNnapi()
                return env.createSession(modelBytes, opts)
            } finally {
                opts.close()
            }
        }
    }

    private val env: OrtEnvironment = sharedEnv
    private val session: OrtSession
    private val inputName: String
    val inputSize: Int
    val usingNnapi: Boolean
    private val pixelCount: Int
    private val inputData: FloatArray
    private val inputBuffer: FloatBuffer
    private val inputPixels: IntArray
    private val inputShape: LongArray
    private var outputFlat: FloatArray = FloatArray(0)
    private val paddedBitmap: Bitmap
    private val paddedCanvas: Canvas
    private val srcRect = Rect()
    private val dstRect = Rect()
    private val resizePaint = Paint(Paint.FILTER_BITMAP_FLAG)
    @Volatile private var closed: Boolean = false
    @Volatile var lastPreMs: Long = 0
    @Volatile var lastInferMs: Long = 0

    init {
        check(modelName.isNotBlank()) { "modelName is blank" }
        require(threads > 0) { "threads must be > 0, got $threads" }
        val modelBytes = try {
            context.assets.open(modelName).use { it.readBytes() }
        } catch (e: Exception) {
            throw IllegalStateException("model asset missing: $modelName", e)
        }
        val created = if (useNnapi) {
            try {
                createSession(modelBytes, threads, nnapi = true) to true
            } catch (t: Throwable) {
                if (t is Error && t !is LinkageError) throw t
                Log.w(TAG, "NNAPI session failed, falling back to CPU", t)
                createSession(modelBytes, threads, nnapi = false) to false
            }
        } else {
            createSession(modelBytes, threads, nnapi = false) to false
        }
        session = created.first
        usingNnapi = created.second
        try {
            inputName = session.inputNames.firstOrNull() ?: "images"
            val shape = (session.inputInfo[inputName]?.info as? TensorInfo)?.shape
            inputSize = if (shape != null && shape.size == 4 && shape[0] == 1L &&
                shape[1] == 3L && shape[2] == shape[3] && shape[2] > 0
            ) {
                shape[2].toInt()
            } else {
                DEFAULT_INPUT_SIZE
            }
            pixelCount = inputSize * inputSize
            inputData = FloatArray(3 * pixelCount)
            inputBuffer = FloatBuffer.wrap(inputData)
            inputPixels = IntArray(pixelCount)
            inputShape = longArrayOf(1, 3, inputSize.toLong(), inputSize.toLong())
            paddedBitmap = Bitmap.createBitmap(inputSize, inputSize, Bitmap.Config.ARGB_8888)
            paddedCanvas = Canvas(paddedBitmap)
        } catch (t: Throwable) {
            session.close()
            throw t
        }
    }

    override fun label(): String = "YOLOv8n-$inputSize+" + if (usingNnapi) "NNAPI" else "CPU"

    // Run a dummy pass to verify the session works; call off the UI thread.
    @Synchronized
    fun validate() {
        check(!closed) { "YoloDetector is closed" }
        Arrays.fill(inputData, 0f)
        inputBuffer.rewind()
        OnnxTensor.createTensor(env, inputBuffer, inputShape).use { tensor ->
            session.run(mapOf(inputName to tensor)).use { result ->
                @Suppress("UNCHECKED_CAST")
                val batch = result[0].value as Array<Array<FloatArray>>
                require(batch.isNotEmpty()) { "empty batch output" }
                val out = batch[0]
                require(out.size == YoloPostprocess.CHANNELS) { "bad channels: ${out.size}" }
                require(out[0].isNotEmpty()) { "empty output" }
            }
        }
    }

    @Synchronized
    override fun detect(input: Bitmap, threshold: Float): List<Detection> {
        if (closed || paddedBitmap.isRecycled || input.isRecycled) return emptyList()
        if (input.width <= 0 || input.height <= 0) return emptyList()

        val tPre0 = System.nanoTime()
        val lb = YoloPostprocess.letterboxMath(input.width, input.height, inputSize)
        val n = pixelCount
        paddedBitmap.eraseColor(Color.rgb(PAD_COLOR, PAD_COLOR, PAD_COLOR))
        srcRect.set(0, 0, input.width, input.height)
        dstRect.set(lb.padW, lb.padH, lb.padW + lb.newW, lb.padH + lb.newH)
        paddedCanvas.drawBitmap(input, srcRect, dstRect, resizePaint)
        paddedBitmap.getPixels(inputPixels, 0, inputSize, 0, 0, inputSize, inputSize)
        val inv255 = 1f / 255f
        val n2 = 2 * n
        for (i in 0 until n) {
            val p = inputPixels[i]
            inputData[i] = ((p shr 16) and 0xFF) * inv255
            inputData[n + i] = ((p shr 8) and 0xFF) * inv255
            inputData[n2 + i] = (p and 0xFF) * inv255
        }
        inputBuffer.rewind()

        lastPreMs = (System.nanoTime() - tPre0) / 1_000_000
        val tInfer0 = System.nanoTime()
        val gridCells: Int = try {
            OnnxTensor.createTensor(env, inputBuffer, inputShape).use { tensor ->
                session.run(mapOf(inputName to tensor)).use { result ->
                    val outTensor = result[0] as OnnxTensor
                    val shape = outTensor.info.shape
                    if (shape.size != 3 || shape[0] < 1L || shape[1].toInt() != YoloPostprocess.CHANNELS) {
                        Log.e(TAG, "unexpected output shape: ${shape.contentToString()}")
                        return emptyList()
                    }
                    val cells = shape[2].toInt()
                    val needed = YoloPostprocess.CHANNELS * cells
                    if (cells <= 0) {
                        Log.e(TAG, "malformed output grid cells: $cells")
                        return emptyList()
                    }
                    if (outputFlat.size < needed) {
                        outputFlat = FloatArray(needed)
                    }
                    // Copy flat FloatBuffer into a reusable array to avoid 85+ nested array allocations/frame.
                    val fb = outTensor.floatBuffer
                    fb.rewind()
                    fb.get(outputFlat, 0, needed)
                    cells
                }
            }
        } catch (e: Exception) {
            Log.e(TAG, "inference failed", e)
            return emptyList()
        }
        lastInferMs = (System.nanoTime() - tInfer0) / 1_000_000
        return YoloPostprocess.postprocess(
            outputFlat, gridCells, lb, input.width, input.height, threshold, IOU_THRESHOLD,
        )
    }

    @Synchronized
    override fun close() {
        if (closed) return
        closed = true
        try {
            if (!paddedBitmap.isRecycled) {
                paddedBitmap.recycle()
            }
        } finally {
            session.close()
        }
    }
}
