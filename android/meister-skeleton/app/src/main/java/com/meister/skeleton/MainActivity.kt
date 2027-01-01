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
import androidx.core.view.ViewCompat
import androidx.core.view.WindowInsetsCompat
import com.meister.skeleton.databinding.ActivityMainBinding
import java.util.Locale
import java.util.concurrent.Executors

class MainActivity : AppCompatActivity() {

    companion object {
        const val LOG_TAG = "MeisterSkeleton"
        const val LOG_INTERVAL_NS = 1_000_000_000L
        // Internal model input is 256px; 320x240 cuts per-frame conversion overhead.
        const val ANALYSIS_WIDTH = 320
        const val ANALYSIS_HEIGHT = 240
    }

    private lateinit var binding: ActivityMainBinding
    // Null until init finishes; analyze drops frames while preview stays live.
    @Volatile private var detector: HandLandmarkerDetector? = null
    @Volatile private var fake: FakeSkeleton? = null
    @Volatile private var destroyed = false
    @Volatile private var detectorStatus = "loading..."
    @Volatile private var cameraErrorMessage: String? = null
    private var cameraProvider: ProcessCameraProvider? = null
    private var imageAnalysis: ImageAnalysis? = null
    // Probe in HandLandmarkerDetector.init uses timestamp 0L; frames start >= 1L.
    private var lastTimestampMs = 0L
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
            if (destroyed || isDestroyed || isFinishing) return@registerForActivityResult
            if (granted) {
                startCamera()
            } else {
                cameraErrorMessage = "camera permission denied"
                binding.hudDet.text = cameraErrorMessage
            }
        }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        binding = ActivityMainBinding.inflate(layoutInflater)
        setContentView(binding.root)

        val baseLeft = binding.hudContainer.paddingLeft
        val baseTop = binding.hudContainer.paddingTop
        val baseRight = binding.hudContainer.paddingRight
        val baseBottom = binding.hudContainer.paddingBottom
        ViewCompat.setOnApplyWindowInsetsListener(binding.hudContainer) { view, insets ->
            val bars = insets.getInsets(
                WindowInsetsCompat.Type.systemBars() or WindowInsetsCompat.Type.displayCutout(),
            )
            view.setPadding(
                baseLeft + bars.left,
                baseTop + bars.top,
                baseRight + bars.right,
                baseBottom,
            )
            insets
        }

        binding.hudDet.text = detectorStatus
        // Run heavy init off the main thread to avoid ANR on low-end devices.
        analysisExecutor.execute { initDetector() }

        binding.thresholdBar.setOnSeekBarChangeListener(object : SeekBar.OnSeekBarChangeListener {
            override fun onProgressChanged(bar: SeekBar?, value: Int, fromUser: Boolean) {
                threshold = value / 100f
                binding.thresholdLabel.text = String.format(Locale.US, "thr %.2f", threshold)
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
            val d = HandLandmarkerDetector(applicationContext)
            if (destroyed) {
                d.close()
                return
            }
            detectorStatus = d.label()
            detector = d
        } catch (t: Throwable) {
            if (t is Error && t !is LinkageError) throw t
            if (destroyed) return
            Log.e(LOG_TAG, "HandLandmarkerDetector init failed; falling back to FakeSkeleton", t)
            detectorStatus = "FAKE (${t.message})"
            fake = FakeSkeleton()
        }
        Log.i(LOG_TAG, "detector ready: $detectorStatus")
        runOnUiThread {
            if (!isDestroyed && !isFinishing && cameraErrorMessage == null) {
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
            if (destroyed || isDestroyed || isFinishing) return@addListener
            try {
                val provider = providerFuture.get()
                cameraProvider = provider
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
                    .setOutputImageFormat(ImageAnalysis.OUTPUT_IMAGE_FORMAT_RGBA_8888)
                    .setBackpressureStrategy(ImageAnalysis.STRATEGY_KEEP_ONLY_LATEST)
                    .build()
                    .also { it.setAnalyzer(analysisExecutor, ::analyze) }
                imageAnalysis?.clearAnalyzer()
                imageAnalysis = analysis
                provider.unbindAll()
                binding.overlay.setMirror(lensFacing == CameraSelector.LENS_FACING_FRONT)
                provider.bindToLifecycle(this, selector, preview, analysis)
                cameraErrorMessage = null
                binding.hudDet.text = detectorStatus
            } catch (e: Exception) {
                Log.e(LOG_TAG, "startCamera failed for lens=$lensFacing", e)
                if (fallbackLens != null && fallbackLens != lensFacing) {
                    lensFacing = fallbackLens
                    startCamera(fallbackLens = null)
                } else {
                    cameraErrorMessage = "camera error: ${e.message}"
                    binding.hudDet.text = cameraErrorMessage
                }
            }
        }, ContextCompat.getMainExecutor(this))
    }

    private fun analyze(image: ImageProxy) {
        val t0 = System.nanoTime()
        try {
            if (destroyed) return
            val activeDetector = detector
            val activeFake = fake
            if (activeDetector == null && activeFake == null) return
            val tJpeg0 = System.nanoTime()
            val rotation = image.imageInfo.rotationDegrees
            val bitmap = image.toBitmap()
            val tJpeg = (System.nanoTime() - tJpeg0) / 1_000_000
            try {
                val swapped = rotation == 90 || rotation == 270
                val bmpW = if (swapped) bitmap.height else bitmap.width
                val bmpH = if (swapped) bitmap.width else bitmap.height
                val rawTsMs = image.imageInfo.timestamp / 1_000_000
                val tsMs = maxOf(rawTsMs, lastTimestampMs + 1L)
                lastTimestampMs = tsMs
                val results: List<HandResult> = activeDetector?.detectHands(
                    bitmap,
                    threshold,
                    tsMs,
                    rotation,
                )
                    ?: activeFake?.detectHands(bmpW, bmpH, threshold)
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
                        " top=${top.janken.label} ${String.format(Locale.US, "%.2f", top.score)}"
                    } else {
                        " top=none"
                    }
                    Log.i(
                        LOG_TAG,
                        "det=$detectorStatus fps=${String.format(Locale.US, "%.1f", counter.fps())}" +
                            " ms=${counter.lastInferenceMs()}" +
                            " jpeg=$tJpeg infer=$tInfer" +
                            " lat=$lastLatMs" +
                            " cpu=${if (lastCpu.isNaN()) "--" else String.format(Locale.US, "%.1f", lastCpu)}" +
                            " hands=${results.size}$topStr thr=$threshold",
                    )
                }
                val fpsSnap = counter.fps()
                val inferMsSnap = counter.lastInferenceMs()
                val cpuSnap = lastCpu
                val latSnap = lastLatMs
                runOnUiThread {
                    if (destroyed || isDestroyed || isFinishing) return@runOnUiThread
                    binding.overlay.setHands(results, bmpW, bmpH)
                    binding.hudFps.text = String.format(Locale.US, "%.1f fps", fpsSnap)
                    binding.hudMs.text = String.format(Locale.US, "%d ms", inferMsSnap)
                    binding.hudCount.text = String.format(Locale.US, "%d hands", results.size)
                    binding.hudCpu.text = if (cpuSnap.isNaN()) "-- cpu" else String.format(Locale.US, "%.1f%% cpu", cpuSnap)
                    binding.hudLat.text = String.format(Locale.US, "%d ms lat", latSnap)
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
        imageAnalysis?.clearAnalyzer()
        imageAnalysis = null
        cameraProvider?.unbindAll()
        cameraProvider = null
        // Queue native close on the single-threaded executor so it runs strictly after
        // any in-flight initDetector()/analyze() without blocking the UI thread.
        if (!analysisExecutor.isShutdown) {
            analysisExecutor.execute {
                detector?.close()
                detector = null
            }
            analysisExecutor.shutdown()
        }
        super.onDestroy()
    }
}
