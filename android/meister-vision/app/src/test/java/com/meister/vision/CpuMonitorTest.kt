package com.meister.vision

import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Rule
import org.junit.Test
import org.junit.rules.TemporaryFolder

class CpuMonitorTest {

    @Rule
    @JvmField
    val tmp = TemporaryFolder()

    private fun statLine(comm: String, utime: Long, stime: Long): String {
        // Fields after ')': state(0) ppid(1) pgrp(2) session(3) tty(4) tpgid(5)
        // flags(6) minflt(7) cminflt(8) majflt(9) cmajflt(10) utime(11) stime(12)
        return "1234 ($comm) R 1 1 1 0 -1 4194304 10 0 0 0 $utime $stime 0 0 20 0 1 0 100"
    }

    @Test
    fun computesCpuPercentWithParensAndSpacesInComm() {
        val statFile = tmp.newFile("stat")
        var nowNs = 1_000_000_000L
        val mon = CpuMonitor(selfStat = statFile, clockTick = 100L) { nowNs }

        statFile.writeText(statLine("app (worker) 1", utime = 100, stime = 50))
        assertTrue(mon.sample().isNaN())

        // +50 ticks = 0.5s CPU over 1.0s wall = 50%
        nowNs += 1_000_000_000L
        statFile.writeText(statLine("app (worker) 1", utime = 140, stime = 60))
        assertEquals(50f, mon.sample(), 1e-3f)
    }

    @Test
    fun handlesNegativeStartClockAndMalformedStat() {
        val statFile = tmp.newFile("stat_bad")
        var nowNs = -10_000_000_000L
        val mon = CpuMonitor(selfStat = statFile, clockTick = 100L) { nowNs }

        statFile.writeText("no closing paren here")
        assertTrue(mon.sample().isNaN())

        statFile.writeText("1234 (short) R 1 2")
        assertTrue(mon.sample().isNaN())

        statFile.writeText(statLine("ok", utime = 10, stime = 10))
        assertTrue(mon.sample().isNaN())

        nowNs += 500_000_000L
        statFile.writeText(statLine("ok", utime = 60, stime = 10))
        // +50 ticks = 0.5s CPU over 0.5s wall = 100%
        assertEquals(100f, mon.sample(), 1e-3f)
    }

    @Test(expected = IllegalArgumentException::class)
    fun rejectsNonPositiveClockTick() {
        CpuMonitor(clockTick = 0L)
    }
}
