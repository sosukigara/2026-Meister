package com.meister.vision

import android.graphics.Bitmap

// Stub detector for pipeline verification without a model.
class FakeDetector : Detector {
    private var tick = 0

    companion object {
        const val DUMMY_SCORE = 0.6f
    }

    override fun label(): String = "FAKE"

    @Synchronized
    override fun detect(input: Bitmap, threshold: Float): List<Detection> {
        if (input.isRecycled || input.width <= 0 || input.height <= 0) return emptyList()
        tick = (tick + 1) % 100
        if (DUMMY_SCORE < threshold) return emptyList()
        val w = input.width.toFloat()
        val h = input.height.toFloat()
        val phase = tick / 100f
        val x1 = w * (0.2f + 0.3f * phase)
        return listOf(
            Detection(0, "person", DUMMY_SCORE, x1, h * 0.25f, x1 + w * 0.3f, h * 0.75f),
        )
    }

    override fun close() = Unit
}
