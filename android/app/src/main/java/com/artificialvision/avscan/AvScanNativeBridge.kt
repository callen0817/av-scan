package com.artificialvision.avscan

object AvScanNativeBridge {
    init {
        System.loadLibrary("avscan_jni")
    }

    external fun nativeInit()
    external fun nativeSetDualFrontRear(enabled: Boolean)
    external fun nativeStartScan(enableAiryUdp: Boolean)
    external fun nativeStopScan()
    external fun nativePushImu(tsSec: Double, ax: Double, ay: Double, az: Double, gx: Double, gy: Double, gz: Double)
    external fun nativePushRgbFrame(camIndex: Int, width: Int, height: Int, tsSec: Double, rgbBytes: ByteArray)
    external fun nativeSetCslamEnabled(enabled: Boolean)
    external fun nativeGetStatusSummary(): String

    // Platform-scoped Android + Universal AV ScanAR Rigs hierarchical device catalog
    external fun nativeGetAndroidFamilies(): Array<String>
    external fun nativeGetAndroidSeries(family: String): Array<String>
    external fun nativeGetAndroidProfiles(family: String, series: String): Array<String>
    external fun nativeSetActiveDeviceProfile(profileId: String): Boolean
    external fun nativeAutoDetectAndroidModel(model: String): String
    external fun nativeGetActiveProfileLabel(): String
}
