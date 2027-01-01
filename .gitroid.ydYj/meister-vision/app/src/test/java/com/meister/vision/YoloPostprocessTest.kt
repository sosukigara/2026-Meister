package com.meister.vision

import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

class YoloPostprocessTest {

    private fun blankOutput(cells: Int): Array<FloatArray> =
        Array(YoloPostprocess.CHANNELS) { FloatArray(cells) }

    @Test
    fun letterboxMath_matchesCpp() {
        val lb = YoloPostprocess.letterboxMath(1280, 720, 640)
        assertEquals(0.5, lb.ratio, 1e-9)
        assertEquals(640, lb.newW)
        assertEquals(360, lb.newH)
        assertEquals(0, lb.padW)
        assertEquals(140, lb.padH)
    }

    @Test
    fun letterboxMath_extremeAspectRatioClampedToAtLeastOnePixel() {
        val lb = YoloPostprocess.letterboxMath(10000, 1, 320)
        assertEquals(320, lb.newW)
        assertEquals(1, lb.newH)
        assertEquals(0, lb.padW)
        assertTrue(lb.padH >= 0)
    }

    @Test
    fun singleDetection_coordinatesRestored() {
        val out = blankOutput(2)
        out[0][0] = 320f
        out[1][0] = 320f
        out[2][0] = 100f
        out[3][0] = 100f
        out[4][0] = 0.9f
        val lb = YoloPostprocess.LetterboxMath(1.0, 0, 0, 640, 640)
        val dets = YoloPostprocess.postprocess(out, 2, lb, 640, 640, 0.25f, 0.45f)
        assertEquals(1, dets.size)
        val d = dets[0]
        assertEquals(0, d.classId)
        assertEquals("person", d.className)
        assertEquals(270f, d.x1, 1e-3f)
        assertEquals(270f, d.y1, 1e-3f)
        assertEquals(370f, d.x2, 1e-3f)
        assertEquals(370f, d.y2, 1e-3f)
    }

    @Test
    fun nms_suppressesSameClassOverlap() {
        val out = blankOutput(2)
        for (cell in 0..1) {
            out[0][cell] = 320f
            out[1][cell] = 320f
            out[2][cell] = 100f
            out[3][cell] = 100f
            out[4][cell] = if (cell == 0) 0.9f else 0.8f
        }
        val lb = YoloPostprocess.LetterboxMath(1.0, 0, 0, 640, 640)
        val dets = YoloPostprocess.postprocess(out, 2, lb, 640, 640, 0.25f, 0.45f)
        assertEquals(1, dets.size)
        assertEquals(0.9f, dets[0].score, 1e-6f)
    }

    @Test
    fun nms_keepsDifferentClassesEvenWhenOverlapping() {
        val out = blankOutput(2)
        for (cell in 0..1) {
            out[0][cell] = 320f
            out[1][cell] = 320f
            out[2][cell] = 100f
            out[3][cell] = 100f
        }
        out[4][0] = 0.9f // class 0 (person)
        out[5][1] = 0.85f // class 1 (bicycle)
        val lb = YoloPostprocess.LetterboxMath(1.0, 0, 0, 640, 640)
        val dets = YoloPostprocess.postprocess(out, 2, lb, 640, 640, 0.25f, 0.45f)
        assertEquals(2, dets.size)
        assertEquals(0, dets[0].classId)
        assertEquals(1, dets[1].classId)
    }

    @Test
    fun belowThreshold_dropped() {
        val out = blankOutput(1)
        out[0][0] = 320f
        out[1][0] = 320f
        out[2][0] = 100f
        out[3][0] = 100f
        out[4][0] = 0.1f
        val lb = YoloPostprocess.LetterboxMath(1.0, 0, 0, 640, 640)
        val dets = YoloPostprocess.postprocess(out, 1, lb, 640, 640, 0.25f, 0.45f)
        assertTrue(dets.isEmpty())
    }

    @Test
    fun emptyGridAndDegenerateBoxes_handledSafely() {
        val lb = YoloPostprocess.LetterboxMath(1.0, 0, 0, 640, 640)
        assertTrue(YoloPostprocess.postprocess(blankOutput(0), 0, lb, 640, 640, 0.25f, 0.45f).isEmpty())

        val out = blankOutput(3)
        // Zero width box
        out[0][0] = 100f; out[1][0] = 100f; out[2][0] = 0f; out[3][0] = 50f; out[4][0] = 0.9f
        // Negative height box
        out[0][1] = 100f; out[1][1] = 100f; out[2][1] = 50f; out[3][1] = -10f; out[4][1] = 0.9f
        // NaN coordinate box
        out[0][2] = Float.NaN; out[1][2] = 100f; out[2][2] = 50f; out[3][2] = 50f; out[4][2] = 0.9f
        assertTrue(YoloPostprocess.postprocess(out, 3, lb, 640, 640, 0.25f, 0.45f).isEmpty())
    }

    @Test
    fun outOfFrameCoordinates_clampedToImageBounds() {
        val out = blankOutput(1)
        out[0][0] = 5f
        out[1][0] = 5f
        out[2][0] = 40f
        out[3][0] = 40f
        out[4][0] = 0.8f
        val lb = YoloPostprocess.LetterboxMath(1.0, 0, 0, 640, 640)
        val dets = YoloPostprocess.postprocess(out, 1, lb, 640, 480, 0.25f, 0.45f)
        assertEquals(1, dets.size)
        assertEquals(0f, dets[0].x1, 1e-6f)
        assertEquals(0f, dets[0].y1, 1e-6f)
        assertEquals(25f, dets[0].x2, 1e-3f)
        assertEquals(25f, dets[0].y2, 1e-3f)
    }

    @Test(expected = IllegalArgumentException::class)
    fun postprocess_rejectsInvalidRatio() {
        val lb = YoloPostprocess.LetterboxMath(0.0, 0, 0, 640, 640)
        YoloPostprocess.postprocess(blankOutput(1), 1, lb, 640, 640, 0.25f, 0.45f)
    }
}
