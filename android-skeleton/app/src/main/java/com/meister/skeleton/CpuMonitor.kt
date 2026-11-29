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
    }

    private var lastProcTicks = -1L
    private var lastWallNs = -1L

    fun sample(): Float {
        val proc = readProcTicks() ?: return Float.NaN
        val wall = wallNs()
        if (lastProcTicks < 0 || lastWallNs < 0 || wall <= lastWallNs) {
            lastProcTicks = proc
            lastWallNs = wall
            return Float.NaN
        }
        val procSec = (proc - lastProcTicks).toDouble() / clockTick
        val wallSec = (wall - lastWallNs).toDouble() / 1_000_000_000.0
        lastProcTicks = proc
        lastWallNs = wall
        if (wallSec <= 0.0 || procSec < 0.0) return Float.NaN
        return (100.0 * procSec / wallSec).toFloat().coerceAtLeast(0f)
    }

    private fun readProcTicks(): Long? = try {
        // Split after last ')' in case comm contains spaces or parens; utime=14, stime=15.
        val after = selfStat.readText().substringAfterLast(')').trim().split("\\s+".toRegex())
        after[11].toLong() + after[12].toLong()
    } catch (e: Exception) {
        null
    }
}
