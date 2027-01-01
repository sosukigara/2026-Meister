package com.meister.skeleton

import java.io.File

// Process CPU usage (top-style; can exceed 100% on multi-core).
// Reads /proc/self/stat because /proc/stat may be blocked by SELinux.
class CpuMonitor(
    private val selfStat: File = File("/proc/self/stat"),
    private val clockTick: Long = CLK_TICK,
    private val wallNs: () -> Long = System::nanoTime,
) {
    companion object {
        // Verified getconf CLK_TCK == 100 on Snapdragon 665.
        const val CLK_TICK = 100L
        private val WHITESPACE = Regex("\\s+")
    }

    init {
        require(clockTick > 0L) { "clockTick must be > 0, got $clockTick" }
    }

    private var hasSample = false
    private var lastProcTicks = 0L
    private var lastWallNs = 0L

    fun sample(): Float {
        val proc = readProcTicks() ?: return Float.NaN
        val wall = wallNs()
        if (!hasSample || wall <= lastWallNs) {
            hasSample = true
            lastProcTicks = proc
            lastWallNs = wall
            return Float.NaN
        }
        val procDelta = proc - lastProcTicks
        val wallDelta = wall - lastWallNs
        lastProcTicks = proc
        lastWallNs = wall
        if (wallDelta <= 0L || procDelta < 0L) return Float.NaN
        val procSec = procDelta.toDouble() / clockTick
        val wallSec = wallDelta.toDouble() / 1_000_000_000.0
        return (100.0 * procSec / wallSec).toFloat().coerceAtLeast(0f)
    }

    private fun readProcTicks(): Long? {
        return try {
            // Split after last ')' in case comm contains spaces or parens; utime=14, stime=15.
            val text = selfStat.readText()
            val closeIdx = text.lastIndexOf(')')
            if (closeIdx < 0) return null
            val after = text.substring(closeIdx + 1).trim().split(WHITESPACE)
            if (after.size <= 12) return null
            after[11].toLong() + after[12].toLong()
        } catch (_: Exception) {
            null
        }
    }
}
