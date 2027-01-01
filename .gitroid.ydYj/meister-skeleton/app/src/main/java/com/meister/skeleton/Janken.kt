package com.meister.skeleton

enum class Janken(val label: String) {
    GOO("グー"),
    CHOKI("チョキ"),
    PAR("パー"),
    UNKNOWN("不明"),
}

// Normalized 0.0-1.0 landmark; avoids android.graphics dependency for unit tests.
data class HandPoint(val x: Float, val y: Float)
