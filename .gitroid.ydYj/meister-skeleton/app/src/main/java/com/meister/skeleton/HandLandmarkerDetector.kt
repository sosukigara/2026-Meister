package com.meister.skeleton

import android.content.Context
import android.graphics.Bitmap
import android.graphics.RectF
import android.os.Build
import com.google.mediapipe.framework.image.BitmapImageBuilder
import com.google.mediapipe.tasks.core.BaseOptions
import com.google.mediapipe.tasks.core.Delegate
import com.google.mediapipe.tasks.vision.core.ImageProcessingOptions
import com.google.mediapipe.tasks.vision.core.RunningMode
import com.google.mediapipe.tasks.vision.handlandmarker.HandLandmarker

// Expects ARGB_8888 bitmap (from ImageUtil.toRgbBitmap).
class HandLandmarkerDetector(
    context: Context,
    modelAssetPath: String = MODEL_ASSET,
    private val numHands: Int = MAX_HANDS,
) : AutoCloseable {
    companion object {
        const val MODEL_ASSET = "hand_landmarker.task"
        const val MAX_HANDS = 2
        private const val TAG = "HandLandmarkerDetector"

        private fun createLandmarker(
            context: Context,
            modelAssetPath: String,
            numHands: Int,
            delegate: Delegate,
        ): HandLandmarker {
            val base = BaseOptions.builder()
                .setModelAssetPath(modelAssetPath)
                .setDelegate(delegate)
                .build()
            // VIDEO mode enables frame-to-frame tracking without LIVE_STREAM callback plumbing.
            val options = HandLandmarker.HandLandmarkerOptions.builder()
                .setBaseOptions(base)
                .setRunningMode(RunningMode.VIDEO)
                .setNumHands(numHands)
                .build()
            return HandLandmarker.createFromOptions(context, options)
        }

        private fun probe(landmarker: HandLandmarker) {
            val bmp = Bitmap.createBitmap(16, 16, Bitmap.Config.ARGB_8888)
            try {
                val mpImage = BitmapImageBuilder(bmp).build()
                try {
                    landmarker.detectForVideo(mpImage, 0L)
                } finally {
                    mpImage.close()
                }
            } finally {
                bmp.recycle()
            }
        }
    }

    private val landmarker: HandLandmarker
    val delegateName: String

    init {
        try {
            context.assets.open(modelAssetPath).close()
        } catch (e: Exception) {
            throw IllegalStateException("model asset missing: $modelAssetPath", e)
        }
        // Try delegates in order NPU (Android 12+) -> GPU -> CPU, probing inference to catch runtime failures.
        val delegates = buildList {
            if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) {
                add(Delegate.NPU to "NPU")
            }
            add(Delegate.GPU to "GPU")
            add(Delegate.CPU to "CPU")
        }
        var chosen: Pair<HandLandmarker, String>? = null
        var lastError: Throwable? = null
        for ((delegate, name) in delegates) {
            var candidate: HandLandmarker? = null
            try {
                candidate = createLandmarker(context, modelAssetPath, numHands, delegate)
                probe(candidate)
                chosen = candidate to name
                break
            } catch (t: Throwable) {
                candidate?.close()
                if (t is Error && t !is LinkageError) throw t
                lastError = t
                android.util.Log.w(TAG, "$name delegate unavailable", t)
            }
        }
        val ready = chosen ?: throw IllegalStateException("all delegates failed", lastError)
        landmarker = ready.first
        delegateName = ready.second
    }

    fun label(): String = "HandLandmarker+$delegateName"

    // Synchronous inference; timestampMs must be monotonically increasing (CameraX frame timestamp).
    // Passing rotationDegrees lets MediaPipe rotate inside its GPU/native graph without CPU Bitmap copy.
    fun detectHands(
        input: Bitmap,
        threshold: Float,
        timestampMs: Long,
        rotationDegrees: Int = 0,
    ): List<HandResult> {
        val mpImage = BitmapImageBuilder(input).build()
        try {
            val result = if (rotationDegrees != 0) {
                val opts = ImageProcessingOptions.builder()
                    .setRotationDegrees(rotationDegrees)
                    .build()
                landmarker.detectForVideo(mpImage, opts, timestampMs)
            } else {
                landmarker.detectForVideo(mpImage, timestampMs)
            }
            val swapped = rotationDegrees == 90 || rotationDegrees == 270
            val outW = if (swapped) input.height else input.width
            val outH = if (swapped) input.width else input.height
            return mapResult(result, threshold, outW, outH)
        } finally {
            mpImage.close()
        }
    }

    private fun mapResult(
        result: com.google.mediapipe.tasks.vision.handlandmarker.HandLandmarkerResult,
        threshold: Float,
        width: Int,
        height: Int,
    ): List<HandResult> {
        val out = ArrayList<HandResult>(result.landmarks().size)
        for ((i, landmarks) in result.landmarks().withIndex()) {
            if (landmarks.size < 21) continue
            val score = result.handedness().getOrNull(i)?.firstOrNull()?.score() ?: 0f
            if (!score.isFinite() || score < threshold) continue
            val points = landmarks.map { HandPoint(it.x(), it.y()) }
            if (points.any { !it.x.isFinite() || !it.y.isFinite() }) continue
            var left = Float.MAX_VALUE
            var top = Float.MAX_VALUE
            var right = -Float.MAX_VALUE
            var bottom = -Float.MAX_VALUE
            for (p in points) {
                if (p.x < left) left = p.x
                if (p.y < top) top = p.y
                if (p.x > right) right = p.x
                if (p.y > bottom) bottom = p.y
            }
            out.add(
                HandResult(
                    points = points,
                    janken = JankenClassifier.classify(points),
                    score = score,
                    bbox = RectF(
                        left * width,
                        top * height,
                        right * width,
                        bottom * height,
                    ),
                ),
            )
            if (out.size >= numHands) break
        }
        return out
    }

    override fun close() {
        landmarker.close()
    }
}
