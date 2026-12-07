package com.meister.skeleton

import android.Manifest
import android.content.pm.PackageManager
import android.os.Bundle
import android.util.Log
import android.util.Size
import android.widget.SeekBar
import androidx.activity.result.contract.ActivityResultContracts
import androidx.appcompat.app.AppCompatActivity
import androidx.camera.core.CameraSelector
import androidx.camera.core.ImageAnalysis
import androidx.camera.core.ImageProxy
import androidx.camera.core.Preview
import androidx.camera.core.resolutionselector.ResolutionSelector
import androidx.camera.core.resolutionselector.ResolutionStrategy
import androidx.camera.lifecycle.ProcessCameraProvider
import androidx.core.content.ContextCompat
import com.meister.skeleton.databinding.ActivityMainBinding
import java.util.concurrent.Executors
import java.util.concurrent.TimeUnit

class MainActivity : AppCompatActivity() {

    companion object {
        const val LOG_TAG = "MeisterSkeleton"
        const val LOG_INTERVAL_NS = 1_000_000_000L
        // Internal model input is 256px; 320x240 cuts YUV->JPEG->Bitmap overhead.
        const val ANALYSIS_WIDTH = 320
        const val ANALYSIS_HEIGHT = 240
    }

    private lateinit var binding: ActivityMainBinding
    // Null until init finishes; analyze drops frames while preview stays live.
    @Volatile private var detector: HandLandmarkerDetector? = null
    @Volatile private var fake: FakeSkeleton? = null
    @Volatile private var destroyed = false
    @Volatile private var detectorStatus = "loading..."
    private var lastTimestampMs = -1L
    private var lensFacing = CameraSelector.LENS_FACING_BACK
    private val counter = FpsCounter()
    private val cpu = CpuMonitor()
    private val analysisExecutor = Executors.newSingleThreadExecutor()
    @Volatile private var threshold = 0.5f
    private var lastLogNs = 0L
    @Volatile private var lastCpu = Float.NaN
    @Volatile private var lastLatMs = 0L
    private var errorCount = 0

    private val permissionLauncher =
        registerForActivityResult(ActivityResultContracts.RequestPermission()) { granted ->
            if (granted) {
                startCamera()
            } else {
                binding.hudDet.text = "camera permission denied"
            }
        }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        binding = ActivityMainBinding.inflate(layoutInflater)
        setContentView(binding.root)

        binding.hudDet.text = detectorStatus
        // Run heavy init off the main thread to avoid ANR on low-end devices.
        analysisExecutor.execute { initDetector() }

        binding.thresholdBar.setOnSeekBarChangeListener(object : SeekBar.OnSeekBarChangeListener {
            override fun onProgressChanged(bar: SeekBar?, value: Int, fromUser: Boolean) {
                threshold = value / 100f
                binding.thresholdLabel.text = "thr %.2f".format(threshold)
            }
            override fun onStartTrackingTouch(bar: SeekBar?) = Unit
            override fun onStopTrackingTouch(bar: SeekBar?) = Unit
        })
        binding.switchCameraButton.setOnClickListener {
            if (checkSelfPermission(Manifest.permission.CAMERA) !=
                PackageManager.PERMISSION_GRANTED
            ) {
                permissionLauncher.launch(Manifest.permission.CAMERA)
                return@setOnClickListener
            }
            val prevLens = lensFacing
            lensFacing = if (lensFacing == CameraSelector.LENS_FACING_BACK) {
                CameraSelector.LENS_FACING_FRONT
            } else {
                CameraSelector.LENS_FACING_BACK
            }
            startCamera(fallbackLens = prevLens)
        }

        if (checkSelfPermission(Manifest.permission.CAMERA) ==
            PackageManager.PERMISSION_GRANTED
        ) {
            startCamera()
        } else {
            permissionLauncher.launch(Manifest.permission.CAMERA)
        }
    }

    private fun initDetector() {
        try {
            val d = HandLandmarkerDetector(this)
            if (destroyed) {
                d.close()
                return
            }
            detector = d
            detectorStatus = d.label()
        } catch (e: Exception) {
            detectorStatus = "FAKE (${e.message})"
            fake = FakeSkeleton()
        }
        Log.i(LOG_TAG, "detector ready: $detectorStatus")
        runOnUiThread {
            if (!isDestroyed && !isFinishing) {
                binding.hudDet.text = detectorStatus
            }
        }
    }

    private fun startCamera(fallbackLens: Int? = null) {
        if (checkSelfPermission(Manifest.permission.CAMERA) !=
            PackageManager.PERMISSION_GRANTED
        ) {
            return
        }
        val providerFuture = ProcessCameraProvider.getInstance(this)
        providerFuture.addListener({
            if (isDestroyed || isFinishing) return@addListener
            try {
                val provider = providerFuture.get()
                val preview = Preview.Builder().build().also {
                    it.setSurfaceProvider(binding.previewView.surfaceProvider)
                }
                val selector = CameraSelector.Builder().requireLensFacing(lensFacing).build()
                val analysis = ImageAnalysis.Builder()
                    .setResolutionSelector(
                        ResolutionSelector.Builder().setResolutionStrategy(
                            ResolutionStrategy(
                                Size(ANALYSIS_WIDTH, ANALYSIS_HEIGHT),
                                ResolutionStrategy.FALLBACK_RULE_CLOSEST_HIGHER_THEN_LOWER,
                            ),
                        ).build(),
                    )
                    .setBackpressureStrategy(ImageAnalysis.STRATEGY_KEEP_ONLY_LATEST)
                    .build()
                    .also { it.setAnalyzer(analysisExecutor, ::analyze) }
                provider.unbindAll()
                binding.overlay.setMirror(lensFacing == CameraSelector.LENS_FACING_FRONT)
                provider.bindToLifecycle(this, selector, preview, analysis)
            } catch (e: Exception) {
                Log.e(LOG_TAG, "startCamera failed for lens=$lensFacing", e)
                if (fallbackLens != null && fallbackLens != lensFacing) {
                    lensFacing = fallbackLens
                    startCamera(fallbackLens = null)
                } else {
                    binding.hudDet.text = "camera error: ${e.message}"
                }
            }
        }, ContextCompat.getMainExecutor(this))
    }

    private fun analyze(image: ImageProxy) {
        val t0 = System.nanoTime()
        try {
            val activeDetector = detector
            val activeFake = fake
            if (activeDetector == null && activeFake == null) return
            // MediaImageBuilder requires RGBA_8888, so YUV cannot be passed directly.
            val tJpeg0 = System.nanoTime()
            val bitmap = image.toRgbBitmap()
            val tJpeg = (System.nanoTime() - tJpeg0) / 1_000_000
            try {
                val rawTsMs = image.imageInfo.timestamp / 1_000_000
                val tsMs = maxOf(rawTsMs, lastTimestampMs + 1L)
                lastTimestampMs = tsMs
                val results: List<HandResult> = activeDetector?.detectHands(
                    bitmap,
                    threshold,
                    tsMs,
                )
                    ?: activeFake?.detectHands(bitmap.width, bitmap.height, threshold)
                    ?: return
                val ms = (System.nanoTime() - t0) / 1_000_000
                val tInfer = ms - tJpeg
                lastLatMs = ms
                counter.tick(ms)
                val now = System.nanoTime()
                if (now - lastLogNs >= LOG_INTERVAL_NS) {
                    lastLogNs = now
                    lastCpu = cpu.sample()
                    val top = results.firstOrNull()
                    val topStr = if (top != null) {
                        " top=${top.janken.label} ${"%.2f".format(top.score)}"
                    } else {
                        " top=none"
                    }
                    Log.i(
                        LOG_TAG,
                        "det=$detectorStatus fps=${"%.1f".format(counter.fps())}" +
                            " ms=${counter.lastInferenceMs()}" +
                            " jpeg=$tJpeg infer=$tInfer" +
                            " lat=$lastLatMs" +
                            " cpu=${if (lastCpu.isNaN()) "--" else "%.1f".format(lastCpu)}" +
                            " hands=${results.size}$topStr thr=$threshold",
                    )
                }
                val bmpW = bitmap.width
                val bmpH = bitmap.height
                runOnUiThread {
                    if (isDestroyed || isFinishing) return@runOnUiThread
                    binding.overlay.setHands(results, bmpW, bmpH)
                    binding.hudFps.text = "%.1f fps".format(counter.fps())
                    binding.hudMs.text = "%d ms".format(counter.lastInferenceMs())
                    binding.hudCount.text = "%d hands".format(results.size)
                    binding.hudCpu.text = if (lastCpu.isNaN()) "-- cpu" else "%.1f%% cpu".format(lastCpu)
                    binding.hudLat.text = "%d ms lat".format(lastLatMs)
                }
            } finally {
                // Recycle per-frame bitmaps explicitly to prevent OOM during long runs.
                bitmap.recycle()
            }
        } catch (e: Exception) {
            // Drop failed frames without crashing; throttle error logs after the first.
            errorCount++
            if (errorCount == 1 || errorCount % 30 == 0) {
                Log.e(LOG_TAG, "analyze failed x$errorCount", e)
            }
        } finally {
            image.close()
        }
    }

    override fun onDestroy() {
        destroyed = true
        // Wait for in-flight analyze() to finish before closing native landmarker.
        analysisExecutor.shutdown()
        val terminated = try {
            analysisExecutor.awaitTermination(5, TimeUnit.SECONDS)
        } catch (e: InterruptedException) {
            Thread.currentThread().interrupt()
            false
        }
        if (terminated) {
            detector?.close()
            detector = null
        } else {
            Log.w(LOG_TAG, "analysisExecutor did not terminate in time; skipping unsafe native close")
        }
        super.onDestroy()
    }
}
