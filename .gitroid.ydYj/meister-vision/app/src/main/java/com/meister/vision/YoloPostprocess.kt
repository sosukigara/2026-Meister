package com.meister.vision

import kotlin.math.max
import kotlin.math.min

// Ported from PC YoloPostprocess/Letterbox/NMS; pure Kotlin for unit testing.
object YoloPostprocess {
    const val NUM_CLASSES = 80
    const val BBOX_COLS = 4
    const val CHANNELS = NUM_CLASSES + BBOX_COLS

    data class LetterboxMath(
        val ratio: Double,
        val padW: Int,
        val padH: Int,
        val newW: Int,
        val newH: Int,
    )

    // Matches letterbox.cpp (uses banker's rounding via Math.rint).
    fun letterboxMath(width: Int, height: Int, side: Int): LetterboxMath {
        require(width > 0 && height > 0 && side > 0)
        val ratio = min(side.toDouble() / height, side.toDouble() / width)
        val newH = Math.rint(height * ratio).toInt().coerceIn(1, side)
        val newW = Math.rint(width * ratio).toInt().coerceIn(1, side)
        return LetterboxMath(ratio, (side - newW) / 2, (side - newH) / 2, newW, newH)
    }

    // output: [84][gridCells] in letterboxed space; returns original image pixel coords.
    fun postprocess(
        output: Array<FloatArray>,
        gridCells: Int,
        lb: LetterboxMath,
        imageWidth: Int,
        imageHeight: Int,
        confThreshold: Float,
        iouThreshold: Float,
    ): List<Detection> {
        require(gridCells >= 0) { "gridCells must be >= 0" }
        require(output.size == CHANNELS) { "expected $CHANNELS channels, got ${output.size}" }
        require(output.all { it.size == gridCells }) { "output rows must all have length $gridCells" }
        require(COCO_CLASSES.size == NUM_CLASSES)
        require(lb.ratio.isFinite() && lb.ratio > 0.0) { "letterbox ratio must be finite and > 0" }
        require(imageWidth > 0 && imageHeight > 0) { "image dimensions must be > 0" }
        require(confThreshold.isFinite() && iouThreshold.isFinite()) { "thresholds must be finite" }
        if (gridCells == 0) return emptyList()

        val candidates = mutableListOf<Detection>()
        val invRatio = 1.0 / lb.ratio
        val maxW = imageWidth.toFloat()
        val maxH = imageHeight.toFloat()
        for (cell in 0 until gridCells) {
            var bestClass = 0
            var bestScore = Float.NEGATIVE_INFINITY
            for (c in 0 until NUM_CLASSES) {
                val s = output[BBOX_COLS + c][cell]
                if (s > bestScore) {
                    bestScore = s
                    bestClass = c
                }
            }
            if (!bestScore.isFinite() || bestScore < confThreshold) continue

            val cx = output[0][cell]
            val cy = output[1][cell]
            val w = output[2][cell]
            val h = output[3][cell]
            if (!cx.isFinite() || !cy.isFinite() || !w.isFinite() || !h.isFinite()) continue
            if (w <= 0f || h <= 0f) continue
            val halfW = w * 0.5f
            val halfH = h * 0.5f
            val x1 = ((cx - halfW - lb.padW) * invRatio).toFloat().coerceIn(0f, maxW)
            val y1 = ((cy - halfH - lb.padH) * invRatio).toFloat().coerceIn(0f, maxH)
            val x2 = ((cx + halfW - lb.padW) * invRatio).toFloat().coerceIn(0f, maxW)
            val y2 = ((cy + halfH - lb.padH) * invRatio).toFloat().coerceIn(0f, maxH)
            if (x2 <= x1 || y2 <= y1) continue
            candidates.add(Detection(bestClass, COCO_CLASSES[bestClass], bestScore, x1, y1, x2, y2))
        }
        return nms(candidates, iouThreshold)
    }

    // Flat row-major overload [84 * gridCells] matching OnnxTensor.floatBuffer layout without
    // per-frame nested Array<FloatArray> allocations.
    fun postprocess(
        outputFlat: FloatArray,
        gridCells: Int,
        lb: LetterboxMath,
        imageWidth: Int,
        imageHeight: Int,
        confThreshold: Float,
        iouThreshold: Float,
    ): List<Detection> {
        require(gridCells >= 0) { "gridCells must be >= 0" }
        require(outputFlat.size >= CHANNELS * gridCells) {
            "expected at least ${CHANNELS * gridCells} floats, got ${outputFlat.size}"
        }
        require(COCO_CLASSES.size == NUM_CLASSES)
        require(lb.ratio.isFinite() && lb.ratio > 0.0) { "letterbox ratio must be finite and > 0" }
        require(imageWidth > 0 && imageHeight > 0) { "image dimensions must be > 0" }
        require(confThreshold.isFinite() && iouThreshold.isFinite()) { "thresholds must be finite" }
        if (gridCells == 0) return emptyList()

        val candidates = mutableListOf<Detection>()
        val invRatio = 1.0 / lb.ratio
        val maxW = imageWidth.toFloat()
        val maxH = imageHeight.toFloat()
        val row1 = gridCells
        val row2 = 2 * gridCells
        val row3 = 3 * gridCells
        for (cell in 0 until gridCells) {
            var bestClass = 0
            var bestScore = Float.NEGATIVE_INFINITY
            var idx = BBOX_COLS * gridCells + cell
            for (c in 0 until NUM_CLASSES) {
                val s = outputFlat[idx]
                if (s > bestScore) {
                    bestScore = s
                    bestClass = c
                }
                idx += gridCells
            }
            if (!bestScore.isFinite() || bestScore < confThreshold) continue

            val cx = outputFlat[cell]
            val cy = outputFlat[row1 + cell]
            val w = outputFlat[row2 + cell]
            val h = outputFlat[row3 + cell]
            if (!cx.isFinite() || !cy.isFinite() || !w.isFinite() || !h.isFinite()) continue
            if (w <= 0f || h <= 0f) continue
            val halfW = w * 0.5f
            val halfH = h * 0.5f
            val x1 = ((cx - halfW - lb.padW) * invRatio).toFloat().coerceIn(0f, maxW)
            val y1 = ((cy - halfH - lb.padH) * invRatio).toFloat().coerceIn(0f, maxH)
            val x2 = ((cx + halfW - lb.padW) * invRatio).toFloat().coerceIn(0f, maxW)
            val y2 = ((cy + halfH - lb.padH) * invRatio).toFloat().coerceIn(0f, maxH)
            if (x2 <= x1 || y2 <= y1) continue
            candidates.add(Detection(bestClass, COCO_CLASSES[bestClass], bestScore, x1, y1, x2, y2))
        }
        return nms(candidates, iouThreshold)
    }

    private fun nms(candidates: List<Detection>, iouThreshold: Float): List<Detection> {
        if (candidates.isEmpty()) return emptyList()

        // Sort descending by score before NMS (matches C++ output order).
        val order = candidates.indices.sortedByDescending { candidates[it].score }
        val kept = mutableListOf<Detection>()
        val suppressed = BooleanArray(candidates.size)
        for (ii in order.indices) {
            val i = order[ii]
            if (suppressed[i]) continue
            val a = candidates[i]
            kept.add(a)
            for (jj in (ii + 1) until order.size) {
                val j = order[jj]
                if (suppressed[j]) continue
                val b = candidates[j]
                if (a.classId != b.classId) continue
                if (iou(a.x1, a.y1, a.x2, a.y2, b.x1, b.y1, b.x2, b.y2) > iouThreshold) {
                    suppressed[j] = true
                }
            }
        }
        return kept
    }

    private fun iou(
        ax1: Float, ay1: Float, ax2: Float, ay2: Float,
        bx1: Float, by1: Float, bx2: Float, by2: Float,
    ): Float {
        val interX1 = max(ax1, bx1)
        val interY1 = max(ay1, by1)
        val interX2 = min(ax2, bx2)
        val interY2 = min(ay2, by2)
        val inter = max(0f, interX2 - interX1) * max(0f, interY2 - interY1)
        if (inter <= 0f) return 0f
        val union = (ax2 - ax1) * (ay2 - ay1) + (bx2 - bx1) * (by2 - by1) - inter
        if (union <= 0f) return 0f
        return inter / union
    }
}
