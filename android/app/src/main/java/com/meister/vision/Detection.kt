package com.meister.vision

// Coordinates are in analyzed image pixels.
data class Detection(
    val classId: Int,
    val className: String,
    val score: Float,
    val x1: Float,
    val y1: Float,
    val x2: Float,
    val y2: Float,
)
