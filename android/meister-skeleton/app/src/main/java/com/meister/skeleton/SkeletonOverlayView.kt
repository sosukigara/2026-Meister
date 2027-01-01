package com.meister.skeleton

import android.content.Context
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import android.util.AttributeSet
import android.view.View
import com.google.mediapipe.tasks.vision.handlandmarker.HandLandmarker
import java.util.Locale
import kotlin.math.max

// Draws normalized HandResult landmarks scaled to match PreviewView FILL (centerCrop).
class SkeletonOverlayView @JvmOverloads constructor(
    context: Context,
    attrs: AttributeSet? = null,
) : View(context, attrs) {

    private var items: List<HandResult> = emptyList()
    private var frameW = 1f
    private var frameH = 1f
    private var mirror = false

    private val linePaint = Paint().apply {
        color = Color.GREEN
        style = Paint.Style.STROKE
        strokeWidth = 9f
    }
    private val dotPaint = Paint().apply {
        color = Color.YELLOW
        style = Paint.Style.FILL
    }
    private val textPaint = Paint().apply {
        color = Color.GREEN
        textSize = 48f
        setShadowLayer(6f, 0f, 0f, Color.BLACK)
    }

    fun setHands(hands: List<HandResult>, imageWidth: Int, imageHeight: Int) {
        items = hands
        frameW = imageWidth.toFloat().coerceAtLeast(1f)
        frameH = imageHeight.toFloat().coerceAtLeast(1f)
        postInvalidate()
    }


    fun setMirror(mirror: Boolean) {
        this.mirror = mirror
        postInvalidate()
    }

    override fun onDraw(canvas: Canvas) {
        super.onDraw(canvas)
        if (width <= 0 || height <= 0 || items.isEmpty()) return
        val scale = max(width / frameW, height / frameH)
        val dx = (width - frameW * scale) / 2f
        val dy = (height - frameH * scale) / 2f
        fun mapNX(nx: Float): Float {
            val px = dx + nx * frameW * scale
            return if (mirror) width - px else px
        }
        fun mapNY(ny: Float): Float = dy + ny * frameH * scale
        for (hand in items) {
            val pts = hand.points
            for (c in HandLandmarker.HAND_CONNECTIONS) {
                val a = pts.getOrNull(c.start()) ?: continue
                val b = pts.getOrNull(c.end()) ?: continue
                canvas.drawLine(mapNX(a.x), mapNY(a.y), mapNX(b.x), mapNY(b.y), linePaint)
            }
            for (p in pts) {
                canvas.drawCircle(mapNX(p.x), mapNY(p.y), 11f, dotPaint)
            }
            val labelNx = if (mirror) hand.bbox.right / frameW else hand.bbox.left / frameW
            val labelY = (mapNY(hand.bbox.top / frameH) - 8f).coerceAtLeast(textPaint.textSize)
            canvas.drawText(
                "${hand.janken.label} ${String.format(Locale.US, "%.2f", hand.score)}",
                mapNX(labelNx),
                labelY,
                textPaint,
            )
        }
    }
}
