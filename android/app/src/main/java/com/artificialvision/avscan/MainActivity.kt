package com.artificialvision.avscan

import android.Manifest
import android.content.pm.PackageManager
import android.os.Bundle
import android.os.Handler
import android.os.Looper
import android.widget.Button
import android.widget.CheckBox
import android.widget.LinearLayout
import android.widget.TextView
import androidx.appcompat.app.AppCompatActivity
import androidx.core.app.ActivityCompat

/**
 * AV Scan (Powered by AV SLAM) — Android Phones, Tablets (AV ScanAR M), Fire Tablets & Android XR Glasses.
 */
class MainActivity : AppCompatActivity() {
    private lateinit var camController: DualCameraController
    private lateinit var imuController: AndroidImuController
    private lateinit var statusView: TextView
    private var scanning = false
    private var cslamOn = false
    private val uiHandler = Handler(Looper.getMainLooper())

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        AvScanNativeBridge.nativeInit()
        camController = DualCameraController(this)
        imuController = AndroidImuController(this)

        if (ActivityCompat.checkSelfPermission(this, Manifest.permission.CAMERA) != PackageManager.PERMISSION_GRANTED) {
            ActivityCompat.requestPermissions(this, arrayOf(Manifest.permission.CAMERA, Manifest.permission.ACCESS_FINE_LOCATION), 101)
        }

        val root = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            setPadding(40, 40, 40, 40)
        }
        statusView = TextView(this).apply {
            text = "AV Scan (Powered by AV SLAM) — Ready | Dual Front+Rear Supported: ${camController.supportsConcurrentFrontRear()}"
            textSize = 18f
        }
        val dualCamCheck = CheckBox(this).apply {
            text = "Dual Front + Rear Cameras (360° Fast Colorization)"
            isChecked = camController.supportsConcurrentFrontRear()
            setOnCheckedChangeListener { _, checked -> AvScanNativeBridge.nativeSetDualFrontRear(checked) }
        }
        val airyCheck = CheckBox(this).apply {
            text = "AV ScanAR M — RoboSense Airy USB-C Ethernet LiDAR"
            isChecked = true
        }
        val scanBtn = Button(this).apply {
            text = "Start AV Scan"
            setOnClickListener {
                scanning = !scanning
                if (scanning) {
                    AvScanNativeBridge.nativeStartScan(airyCheck.isChecked)
                    imuController.start()
                    camController.start(dualCamCheck.isChecked)
                    text = "Stop AV Scan"
                } else {
                    camController.stop()
                    imuController.stop()
                    AvScanNativeBridge.nativeStopScan()
                    text = "Start AV Scan"
                }
            }
        }
        val cslamBtn = Button(this).apply {
            text = "Enable C-SLAM (Join / Host LAN)"
            setOnClickListener {
                cslamOn = !cslamOn
                AvScanNativeBridge.nativeSetCslamEnabled(cslamOn)
                text = if (cslamOn) "Disable C-SLAM (ACTIVE)" else "Enable C-SLAM (Join / Host LAN)"
            }
        }

        root.addView(statusView)
        root.addView(dualCamCheck)
        root.addView(airyCheck)
        root.addView(scanBtn)
        root.addView(cslamBtn)
        setContentView(root)

        val ticker = object : Runnable {
            override fun run() {
                statusView.text = AvScanNativeBridge.nativeGetStatusSummary()
                uiHandler.postDelayed(this, 500)
            }
        }
        uiHandler.post(ticker)
    }

    override fun onDestroy() {
        super.onDestroy()
        camController.stop()
        imuController.stop()
        AvScanNativeBridge.nativeStopScan()
    }
}
