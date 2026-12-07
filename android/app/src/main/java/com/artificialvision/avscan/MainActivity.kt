package com.artificialvision.avscan

import android.Manifest
import android.content.pm.PackageManager
import android.os.Build
import android.os.Bundle
import android.os.Handler
import android.os.Looper
import android.widget.Button
import android.widget.CheckBox
import android.widget.LinearLayout
import android.widget.TextView
import androidx.appcompat.app.AlertDialog
import androidx.appcompat.app.AppCompatActivity
import androidx.core.app.ActivityCompat

/**
 * AV Scan (Powered by AV SLAM) — Android Phones, Tablets (AV ScanAR M), Fire Tablets & Android XR Glasses.
 */
class MainActivity : AppCompatActivity() {
    private lateinit var camController: DualCameraController
    private lateinit var imuController: AndroidImuController
    private lateinit var statusView: TextView
    private lateinit var devicePickerBtn: Button
    private var scanning = false
    private var cslamOn = false
    private val uiHandler = Handler(Looper.getMainLooper())

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        AvScanNativeBridge.nativeInit()
        val initialDeviceLabel = AvScanNativeBridge.nativeAutoDetectAndroidModel(Build.MODEL ?: "")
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
        devicePickerBtn = Button(this).apply {
            text = "Device / Rig: $initialDeviceLabel ▾"
            setOnClickListener { openHierarchicalAndroidDevicePicker() }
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
        root.addView(devicePickerBtn)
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

    /**
     * Hierarchical Android-only device picker + all 5 universal AV ScanAR rigs:
     *   Level 1: AV ScanAR Rigs (5), Samsung Galaxy, Google Pixel, OnePlus / Other Android
     *   Level 2: Series (e.g., S Ultra, S Regular / Plus, Z Fold / Flip, Tab S)
     *   Level 3: Submodel
     */
    private fun openHierarchicalAndroidDevicePicker() {
        val families = AvScanNativeBridge.nativeGetAndroidFamilies()
        val labels = families.map { fam ->
            if (fam == "AV ScanAR Rigs") "$fam (5) ▸" else "$fam ▸"
        }.toTypedArray()

        AlertDialog.Builder(this)
            .setTitle("Select Android Device or AV ScanAR Rig")
            .setItems(labels) { _, which ->
                val fam = families[which]
                val seriesList = AvScanNativeBridge.nativeGetAndroidSeries(fam)
                if (seriesList.size == 1) {
                    openAndroidModelsForSeries(fam, seriesList[0])
                } else {
                    openAndroidSeriesPicker(fam, seriesList)
                }
            }
            .setNeutralButton("Auto-Detect (${Build.MODEL})") { _, _ ->
                val lbl = AvScanNativeBridge.nativeAutoDetectAndroidModel(Build.MODEL ?: "")
                devicePickerBtn.text = "Device / Rig: $lbl ▾"
            }
            .setNegativeButton("Cancel", null)
            .show()
    }

    private fun openAndroidSeriesPicker(family: String, seriesList: Array<String>) {
        val labels = seriesList.map { "$it ▸" }.toTypedArray()
        AlertDialog.Builder(this)
            .setTitle("$family — Select Series")
            .setItems(labels) { _, which ->
                openAndroidModelsForSeries(family, seriesList[which])
            }
            .setNeutralButton("◂ Back") { _, _ -> openHierarchicalAndroidDevicePicker() }
            .setNegativeButton("Cancel", null)
            .show()
    }

    private fun openAndroidModelsForSeries(family: String, series: String) {
        val rawProfiles = AvScanNativeBridge.nativeGetAndroidProfiles(family, series)
        val parsed = rawProfiles.map { entry ->
            val parts = entry.split("|", limit = 3)
            Triple(parts.getOrElse(0) { "" }, parts.getOrElse(1) { entry }, parts.getOrElse(2) { entry })
        }
        val labels = parsed.map { it.third }.toTypedArray()
        AlertDialog.Builder(this)
            .setTitle(if (family == "AV ScanAR Rigs") "AV ScanAR Rigs" else "$family · $series")
            .setItems(labels) { _, which ->
                val (pid, shortLabel, _) = parsed[which]
                if (AvScanNativeBridge.nativeSetActiveDeviceProfile(pid)) {
                    devicePickerBtn.text = "Device / Rig: $shortLabel ▾"
                }
            }
            .setNeutralButton("◂ Back") { _, _ -> openHierarchicalAndroidDevicePicker() }
            .setNegativeButton("Cancel", null)
            .show()
    }

    override fun onDestroy() {
        super.onDestroy()
        camController.stop()
        imuController.stop()
        AvScanNativeBridge.nativeStopScan()
    }
}
