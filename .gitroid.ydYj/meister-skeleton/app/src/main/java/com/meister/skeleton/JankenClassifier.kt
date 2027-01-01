package com.meister.skeleton

import kotlin.math.hypot

// Pure-Kotlin 21-landmark janken classifier (MediaPipe hand landmark indices).
object JankenClassifier {
    // Thresholds from Spec §2; avoids angle math for per-frame speed on Snapdragon 665.
    const val FINGER_RATIO = 1.1f
    const val THUMB_RATIO = 0.8f

    fun classify(points: List<HandPoint>): Janken {
        if (points.size < 21) return Janken.UNKNOWN
        val wrist = points[0]

        fun open(tip: Int, joint: Int): Boolean {
            val dTip = hypot(points[tip].x - wrist.x, points[tip].y - wrist.y)
            val dJoint = hypot(points[joint].x - wrist.x, points[joint].y - wrist.y)
            if (dJoint <= 0f) return false
            return dTip > dJoint * FINGER_RATIO
        }

        val indexOpen = open(8, 6)
        val middleOpen = open(12, 10)
        val ringOpen = open(16, 14)
        val pinkyOpen = open(20, 18)

        // Thumb uses distance to index MCP to avoid false positives when curled in a fist.
        val indexLen = hypot(points[8].x - points[5].x, points[8].y - points[5].y)
        val thumbOpen = hypot(points[4].x - points[5].x, points[4].y - points[5].y) >
            indexLen * THUMB_RATIO

        val fingers = listOf(indexOpen, middleOpen, ringOpen, pinkyOpen).count { it }
        val total = fingers + if (thumbOpen) 1 else 0
        return when {
            total == 0 -> Janken.GOO
            // Fist with thumb sticking out still counts as GOO.
            total == 1 && thumbOpen && fingers == 0 -> Janken.GOO
            total == 2 && indexOpen && middleOpen -> Janken.CHOKI
            total >= 4 -> Janken.PAR
            else -> Janken.UNKNOWN
        }
    }
}
