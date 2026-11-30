package com.artificialvision.avscan

import android.content.Context
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager

/**
 * 200Hz Android SensorManager 6-DOF IMU driver for AV Scan (AV ScanAR M / Android XR / Fire Tablets).
 */
class AndroidImuController(context: Context) : SensorEventListener {
    private val sensorMgr = context.getSystemService(Context.SENSOR_SERVICE) as SensorManager
    private val accel = sensorMgr.getDefaultSensor(Sensor.TYPE_ACCELEROMETER)
    private val gyro = sensorMgr.getDefaultSensor(Sensor.TYPE_GYROSCOPE)
    private var lastAccel = doubleArrayOf(0.0, 0.0, 9.81)
    private var lastGyro = doubleArrayOf(0.0, 0.0, 0.0)

    fun start() {
        accel?.let { sensorMgr.registerListener(this, it, SensorManager.SENSOR_DELAY_FASTEST) }
        gyro?.let { sensorMgr.registerListener(this, it, SensorManager.SENSOR_DELAY_FASTEST) }
    }

    fun stop() {
        sensorMgr.unregisterListener(this)
    }

    override fun onSensorChanged(event: SensorEvent) {
        when (event.sensor.type) {
            Sensor.TYPE_ACCELEROMETER -> {
                lastAccel = doubleArrayOf(event.values[0].toDouble(), event.values[1].toDouble(), event.values[2].toDouble())
            }
            Sensor.TYPE_GYROSCOPE -> {
                lastGyro = doubleArrayOf(event.values[0].toDouble(), event.values[1].toDouble(), event.values[2].toDouble())
                val ts = event.timestamp * 1e-9
                AvScanNativeBridge.nativePushImu(ts, lastAccel[0], lastAccel[1], lastAccel[2], lastGyro[0], lastGyro[1], lastGyro[2])
            }
        }
    }

    override fun onAccuracyChanged(sensor: Sensor?, accuracy: Int) {}
}
