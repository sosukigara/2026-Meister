package com.meister.skeleton

import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import java.io.File
import java.nio.file.Files

class CpuMonitorTest {

    private fun dir(): File = Files.createTempDirectory("cpumon").toFile()

    @Test fun firstSample_returnsNaN() {
        val d = dir()
        val self = File(d, "self").apply { writeText("1 (app) R 0 0 0 0 0 0 0 0 0 0 100 50 0 0") }
        var wall = 0L
        assertTrue(CpuMonitor(self, 100L, { wall }).sample().isNaN())
    }

    @Test fun secondSample_returnsPercent() {
        val d = dir()
        val self = File(d, "self").apply { writeText("1 (app) R 0 0 0 0 0 0 0 0 0 0 100 50 0 0") }
        var wall = 0L
        val mon = CpuMonitor(self, 100L, { wall })
        mon.sample()
        self.writeText("1 (my app) R 0 0 0 0 0 0 0 0 0 0 180 70 0 0")
        wall = 1_000_000_000L
        assertEquals(100f, mon.sample(), 0.01f)
    }

    @Test fun quarterLoad_returns25() {
        val d = dir()
        val self = File(d, "self").apply { writeText("1 (app) R 0 0 0 0 0 0 0 0 0 0 100 50 0 0") }
        var wall = 0L
        val mon = CpuMonitor(self, 100L, { wall })
        mon.sample()
        self.writeText("1 (app) R 0 0 0 0 0 0 0 0 0 0 120 55 0 0")
        wall = 1_000_000_000L
        assertEquals(25f, mon.sample(), 0.01f)
    }

    @Test fun negativeStartClockAndMalformedStat() {
        val d = dir()
        val self = File(d, "self").apply { writeText("no closing paren here") }
        var wall = -10_000_000_000L
        val mon = CpuMonitor(self, 100L, { wall })
        assertTrue(mon.sample().isNaN())

        self.writeText("1 (short) R 1 2")
        assertTrue(mon.sample().isNaN())

        self.writeText("1 (ok) R 0 0 0 0 0 0 0 0 0 0 10 10 0 0")
        assertTrue(mon.sample().isNaN())

        wall += 500_000_000L
        self.writeText("1 (ok) R 0 0 0 0 0 0 0 0 0 0 60 10 0 0")
        // +50 ticks = 0.5s CPU over 0.5s wall = 100%
        assertEquals(100f, mon.sample(), 0.01f)
    }

    @Test(expected = IllegalArgumentException::class)
    fun rejectsNonPositiveClockTick() {
        CpuMonitor(clockTick = 0L)
    }
}
