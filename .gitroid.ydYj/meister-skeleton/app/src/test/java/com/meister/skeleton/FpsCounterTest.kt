package com.meister.skeleton

import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

class FpsCounterTest {

    @Test
    fun emptyReturnsZero() {
        assertEquals(0.0, FpsCounter().fps(), 0.0)
    }

    @Test
    fun tickRecordsInferenceMsAndComputesDeterministicFps() {
        var nowNs = 1_000_000_000L
        val counter = FpsCounter(windowSize = 4) { nowNs }
        counter.tick(12)
        assertEquals(0.0, counter.fps(), 0.0)
        nowNs += 50_000_000L // 20 fps
        counter.tick(14)
        assertEquals(14, counter.lastInferenceMs())
        assertEquals(20.0, counter.fps(), 1e-6)
    }

    @Test
    fun handlesNegativeNanoTimeAndRollingWindowEviction() {
        var nowNs = -5_000_000_000L
        val counter = FpsCounter(windowSize = 2) { nowNs }
        counter.tick(10)
        nowNs += 100_000_000L // 10 fps
        counter.tick(10)
        assertEquals(10.0, counter.fps(), 1e-6)
        nowNs += 25_000_000L // 40 fps
        counter.tick(10)
        // Average delta over window [100ms, 25ms] = 62.5ms -> 16 fps
        assertEquals(16.0, counter.fps(), 1e-6)
        nowNs += 25_000_000L // evicts 100ms; window is [25ms, 25ms] -> 40 fps
        counter.tick(10)
        assertEquals(40.0, counter.fps(), 1e-6)
    }

    @Test
    fun ignoresNonIncreasingTimestamps() {
        var nowNs = 10_000_000_000L
        val counter = FpsCounter(windowSize = 3) { nowNs }
        counter.tick(10)
        counter.tick(10) // zero delta
        nowNs -= 1_000_000L // backward jump
        counter.tick(10)
        assertEquals(0.0, counter.fps(), 0.0)
        nowNs += 100_000_000L
        counter.tick(10)
        assertTrue(counter.fps() > 0.0)
    }

    @Test(expected = IllegalArgumentException::class)
    fun rejectsNonPositiveWindowSize() {
        FpsCounter(windowSize = 0)
    }
}
