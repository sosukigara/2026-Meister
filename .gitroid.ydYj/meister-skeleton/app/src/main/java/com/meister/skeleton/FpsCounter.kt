package com.meister.skeleton

class FpsCounter(
    private val windowSize: Int = 30,
    private val clockNs: () -> Long = System::nanoTime,
) {
    private val intervalsNs = ArrayDeque<Long>()
    private var hasLast = false
    private var lastNs: Long = 0L
    private var lastMs: Long = 0L

    init {
        require(windowSize > 0) { "windowSize must be > 0, got $windowSize" }
    }

    @Synchronized
    fun tick(inferenceMs: Long) {
        val now = clockNs()
        if (hasLast) {
            val deltaNs = now - lastNs
            if (deltaNs > 0L) {
                intervalsNs.addLast(deltaNs)
                while (intervalsNs.size > windowSize) intervalsNs.removeFirst()
            }
        }
        hasLast = true
        lastNs = now
        lastMs = inferenceMs
    }

    @Synchronized
    fun fps(): Double {
        if (intervalsNs.isEmpty()) return 0.0
        val avgNs = intervalsNs.average()
        if (avgNs <= 0.0) return 0.0
        return 1e9 / avgNs
    }

    @Synchronized
    fun lastInferenceMs(): Long = lastMs
}
