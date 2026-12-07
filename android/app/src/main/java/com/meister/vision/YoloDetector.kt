package com.meister.vision

import ai.onnxruntime.OnnxTensor
import ai.onnxruntime.OrtEnvironment
import ai.onnxruntime.OrtSession
import ai.onnxruntime.TensorInfo
import android.content.Context
import android.graphics.Bitmap
import android.graphics.Canvas
import android.graphics.Color
import android.util.Log
import java.nio.FloatBuffer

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
    @Volatile var lastPreMs: Long = 0
    @Volatile var lastInferMs: Long = 0

    init {
        check(modelName.isNotBlank()) { "modelName is blank" }
        val modelBytes = try {
            context.assets.open(modelName).use { it.readBytes() }
        } catch (e: Exception) {
            throw IllegalStateException("model asset missing: $modelName", e)
        }
        val created = if (useNnapi) {
            try {
                createSession(modelBytes, threads, nnapi = true) to true
            } catch (e: Exception) {
                Log.w(TAG, "NNAPI session failed, falling back to CPU", e)
                createSession(modelBytes, threads, nnapi = false) to false
            }
        } else {
            createSession(modelBytes, threads, nnapi = false) to false
        }
        session = created.first
        usingNnapi = created.second
        inputName = session.inputNames.firstOrNull() ?: "images"
        val shape = (session.inputInfo[inputName]?.info as? TensorInfo)?.shape
        inputSize = if (shape != null && shape.size == 4 && shape[0] == 1L &&
            shape[1] == 3L && shape[2] == shape[3] && shape[2] > 0
        ) {
            shape[2].toInt()
        } else {
            DEFAULT_INPUT_SIZE
        }
    }

    override fun label(): String = "YOLOv8n-$inputSize+" + if (usingNnapi) "NNAPI" else "CPU"

    // Run a dummy pass to verify the session works; call off the UI thread.
    fun validate() {
        val n = inputSize * inputSize
        val zeros = FloatBuffer.wrap(FloatArray(3 * n))
        val shape = longArrayOf(1, 3, inputSize.toLong(), inputSize.toLong())
        OnnxTensor.createTensor(env, zeros, shape).use { tensor ->
            session.run(mapOf(inputName to tensor)).use { result ->
                @Suppress("UNCHECKED_CAST")
                val out = (result[0].value as Array<Array<FloatArray>>)[0]
                require(out.size == YoloPostprocess.CHANNELS) { "bad channels: ${out.size}" }
                require(out[0].isNotEmpty()) { "empty output" }
            }
        }
    }

    override fun detect(input: Bitmap, threshold: Float): List<Detection> {
        val tPre0 = System.nanoTime()
        val lb = YoloPostprocess.letterboxMath(input.width, input.height, inputSize)
        val n = inputSize * inputSize
        val data = FloatArray(3 * n)
        val pixels = IntArray(n)
        val padded = Bitmap.createBitmap(inputSize, inputSize, Bitmap.Config.ARGB_8888)
        try {
            padded.eraseColor(Color.rgb(PAD_COLOR, PAD_COLOR, PAD_COLOR))
            val scaled = if (lb.newW == input.width && lb.newH == input.height) {
                input
            } else {
                Bitmap.createScaledBitmap(input, lb.newW, lb.newH, true)
            }
            try {
                Canvas(padded).drawBitmap(scaled, lb.padW.toFloat(), lb.padH.toFloat(), null)
            } finally {
                if (scaled !== input) scaled.recycle()
            }
            padded.getPixels(pixels, 0, inputSize, 0, 0, inputSize, inputSize)
        } finally {
            padded.recycle()
        }
        for (i in 0 until n) {
            val p = pixels[i]
            data[i] = ((p shr 16) and 0xFF) / 255f
            data[n + i] = ((p shr 8) and 0xFF) / 255f
            data[2 * n + i] = (p and 0xFF) / 255f
        }

        lastPreMs = (System.nanoTime() - tPre0) / 1_000_000
        val tInfer0 = System.nanoTime()
        val channels: Array<FloatArray> = try {
            OnnxTensor.createTensor(env, FloatBuffer.wrap(data), longArrayOf(1, 3, inputSize.toLong(), inputSize.toLong())).use { tensor ->
                session.run(mapOf(inputName to tensor)).use { result ->
                    @Suppress("UNCHECKED_CAST")
                    val out = (result[0].value as Array<Array<FloatArray>>)[0]
                    out
                }
            }
        } catch (e: Exception) {
            Log.e(TAG, "inference failed", e)
            return emptyList()
        }
        lastInferMs = (System.nanoTime() - tInfer0) / 1_000_000
        if (channels.size != YoloPostprocess.CHANNELS) {
            Log.e(TAG, "unexpected channels: ${channels.size}")
            return emptyList()
        }
        val gridCells = channels[0].size
        return YoloPostprocess.postprocess(
            channels, gridCells, lb, input.width, input.height, threshold, IOU_THRESHOLD,
        )
    }

    override fun close() {
        session.close()
    }
}
