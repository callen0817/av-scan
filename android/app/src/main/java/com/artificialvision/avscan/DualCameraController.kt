package com.artificialvision.avscan

import android.annotation.SuppressLint
import android.content.Context
import android.graphics.ImageFormat
import android.hardware.camera2.*
import android.media.ImageReader
import android.os.Build
import android.os.Handler
import android.os.HandlerThread

/**
 * Android Camera2 Concurrent Multi-Camera Controller for AV Scan (AV ScanAR M / Android Tablets / Android XR).
 * Opens BOTH Rear (camIndex=0) and Front (camIndex=1) cameras simultaneously when hardware supports
 * Android 11+ concurrentCameraIds for 360-degree fast point-cloud colorization.
 */
class DualCameraController(private val context: Context) {
    private val camManager = context.getSystemService(Context.CAMERA_SERVICE) as CameraManager
    private var bgThread: HandlerThread? = null
    private var bgHandler: Handler? = null
    private val openDevices = mutableListOf<CameraDevice>()
    private val readers = mutableListOf<ImageReader>()

    fun supportsConcurrentFrontRear(): Boolean {
        if (Build.VERSION.SDK_INT < Build.VERSION_CODES.R) return false
        return try {
            camManager.concurrentCameraIds.any { set -> set.size >= 2 }
        } catch (_: Throwable) {
            false
        }
    }

    @SuppressLint("MissingPermission")
    fun start(enableDualFrontRear: Boolean) {
        stop()
        bgThread = HandlerThread("AVScanCam2").apply { start() }
        bgHandler = Handler(bgThread!!.looper)

        val ids = camManager.cameraIdList
        var backId: String? = null
        var frontId: String? = null
        for (id in ids) {
            val facing = camManager.getCameraCharacteristics(id).get(CameraCharacteristics.LENS_FACING)
            if (facing == CameraCharacteristics.LENS_FACING_BACK && backId == null) backId = id
            if (facing == CameraCharacteristics.LENS_FACING_FRONT && frontId == null) frontId = id
        }

        backId?.let { openSingleCamera(it, 0) }
        if (enableDualFrontRear && frontId != null && supportsConcurrentFrontRear()) {
            openSingleCamera(frontId, 1)
        }
    }

    @SuppressLint("MissingPermission")
    private fun openSingleCamera(cameraId: String, camIndex: Int) {
        val reader = ImageReader.newInstance(640, 480, ImageFormat.YUV_420_888, 2)
        readers.add(reader)
        reader.setOnImageAvailableListener({ r ->
            val img = r.acquireLatestImage() ?: return@setOnImageAvailableListener
            try {
                val w = img.width
                val h = img.height
                val yPlane = img.planes[0].buffer
                val yRowStride = img.planes[0].rowStride
                val rgb = ByteArray(w * h * 3)
                var dst = 0
                for (row in 0 until h) {
                    val base = row * yRowStride
                    for (col in 0 until w) {
                        val y = yPlane.get(base + col)
                        rgb[dst++] = y
                        rgb[dst++] = y
                        rgb[dst++] = y
                    }
                }
                val tsSec = img.timestamp * 1e-9
                AvScanNativeBridge.nativePushRgbFrame(camIndex, w, h, tsSec, rgb)
            } finally {
                img.close()
            }
        }, bgHandler)

        camManager.openCamera(cameraId, object : CameraDevice.StateCallback() {
            override fun onOpened(device: CameraDevice) {
                openDevices.add(device)
                val req = device.createCaptureRequest(CameraDevice.TEMPLATE_PREVIEW).apply {
                    addTarget(reader.surface)
                }
                @Suppress("DEPRECATION")
                device.createCaptureSession(listOf(reader.surface), object : CameraCaptureSession.StateCallback() {
                    override fun onConfigured(session: CameraCaptureSession) {
                        session.setRepeatingRequest(req.build(), null, bgHandler)
                    }
                    override fun onConfigureFailed(session: CameraCaptureSession) {}
                }, bgHandler)
            }
            override fun onDisconnected(device: CameraDevice) { device.close() }
            override fun onError(device: CameraDevice, error: Int) { device.close() }
        }, bgHandler)
    }

    fun stop() {
        openDevices.forEach { runCatching { it.close() } }
        openDevices.clear()
        readers.forEach { runCatching { it.close() } }
        readers.clear()
        bgThread?.quitSafely()
        bgThread = null
        bgHandler = null
    }
}
