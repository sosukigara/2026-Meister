package com.meister.skeleton

import android.graphics.RectF

// points: 21 normalized MediaPipe landmarks (0.0-1.0); bbox: analyzed image pixels.
data class HandResult(
    val points: List<HandPoint>,
    val janken: Janken,
    val score: Float,
    val bbox: RectF,
)
