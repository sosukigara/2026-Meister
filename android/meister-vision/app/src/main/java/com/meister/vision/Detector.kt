package com.meister.vision

interface Detector : AutoCloseable {
    fun label(): String
    // Synchronous inference; caller must invoke off the UI thread. Bbox coords match input bitmap.
    fun detect(input: android.graphics.Bitmap, threshold: Float): List<Detection>
}
