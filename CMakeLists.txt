cmake_minimum_required(VERSION 3.20)
project(AVScan VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(AVSCAN_BUILD_DESKTOP_APP "Build native Windows / Linux / Jetson AV Scan Desktop GUI" ON)
option(AVSCAN_BUILD_IOS_APP "Build native iOS / iPadOS AV Scan application target" OFF)
set(AV_SLAM_LOCAL_DIR "" CACHE PATH "Optional local path to av-slam repository (overrides submodule/FetchContent)")

if(CMAKE_SYSTEM_NAME STREQUAL "iOS")
    set(AVSCAN_BUILD_IOS_APP ON)
    set(AVSCAN_BUILD_DESKTOP_APP OFF)
    enable_language(OBJCXX)
endif()

# ---------------------------------------------------------------------------
# Resolve proprietary C++17 AV SLAM Core Engine (callen0817/av-slam)
# Priority:
#   1. -DAV_SLAM_LOCAL_DIR=<path> (for fast local co-development)
#   2. third_party/av-slam (git submodule)
#   3. FetchContent from https://github.com/callen0817/av-slam.git
# ---------------------------------------------------------------------------
set(AVSLAM_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(AVSLAM_BUILD_IOS_APP OFF CACHE BOOL "" FORCE)
set(AVSLAM_BUILD_DESKTOP_APP OFF CACHE BOOL "" FORCE)
set(AVSLAM_BUILD_AB_BENCHMARK OFF CACHE BOOL "" FORCE)

if(AV_SLAM_LOCAL_DIR AND EXISTS "${AV_SLAM_LOCAL_DIR}/CMakeLists.txt")
    message(STATUS "AV Scan: Using local AV SLAM engine at ${AV_SLAM_LOCAL_DIR}")
    set(AV_SLAM_ROOT "${AV_SLAM_LOCAL_DIR}")
    add_subdirectory("${AV_SLAM_LOCAL_DIR}" "${CMAKE_BINARY_DIR}/av_slam_core" EXCLUDE_FROM_ALL)
elseif(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/third_party/av-slam/CMakeLists.txt")
    message(STATUS "AV Scan: Using AV SLAM submodule at third_party/av-slam")
    set(AV_SLAM_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/third_party/av-slam")
    add_subdirectory("${AV_SLAM_ROOT}" "${CMAKE_BINARY_DIR}/av_slam_core" EXCLUDE_FROM_ALL)
else()
    include(FetchContent)
    message(STATUS "AV Scan: Fetching AV SLAM engine from https://github.com/callen0817/av-slam.git")
    FetchContent_Declare(
        av_slam
        GIT_REPOSITORY https://github.com/callen0817/av-slam.git
        GIT_TAG feature/sensor-agnostic-slam
        GIT_SHALLOW TRUE
    )
    FetchContent_MakeAvailable(av_slam)
    set(AV_SLAM_ROOT "${av_slam_SOURCE_DIR}")
endif()

# ---------------------------------------------------------------------------
# Native Windows / Linux / Jetson Desktop Application (GLFW + OpenGL + ImGui)
# ---------------------------------------------------------------------------
if(AVSCAN_BUILD_DESKTOP_APP AND NOT CMAKE_SYSTEM_NAME STREQUAL "iOS")
    include(FetchContent)
    find_package(OpenGL REQUIRED)

    set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
    set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
    set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
    FetchContent_Declare(
        glfw
        GIT_REPOSITORY https://github.com/glfw/glfw.git
        GIT_TAG 3.4
        GIT_SHALLOW TRUE
    )
    FetchContent_Declare(
        imgui
        GIT_REPOSITORY https://github.com/ocornut/imgui.git
        GIT_TAG v1.91.5
        GIT_SHALLOW TRUE
    )
    FetchContent_MakeAvailable(glfw imgui)

    set(AVSCAN_DESKTOP_SOURCES
        desktop/AVSlamDesktopApp.cpp
        desktop/DesktopSessionController.cpp
        desktop/DesktopCameraCapture.cpp
        desktop/DesktopDepthCapture.cpp
        desktop/DesktopImuCapture.cpp
        desktop/DesktopInertialSenseCapture.cpp
        desktop/DesktopHardwareManager.cpp
        ${imgui_SOURCE_DIR}/imgui.cpp
        ${imgui_SOURCE_DIR}/imgui_draw.cpp
        ${imgui_SOURCE_DIR}/imgui_tables.cpp
        ${imgui_SOURCE_DIR}/imgui_widgets.cpp
        ${imgui_SOURCE_DIR}/backends/imgui_impl_glfw.cpp
        ${imgui_SOURCE_DIR}/backends/imgui_impl_opengl2.cpp
    )

    if(WIN32)
        list(APPEND AVSCAN_DESKTOP_SOURCES desktop/av_scan.rc)
    endif()

    add_executable(AVScan ${AVSCAN_DESKTOP_SOURCES})

    target_include_directories(AVScan PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/desktop
        ${imgui_SOURCE_DIR}
        ${imgui_SOURCE_DIR}/backends
    )

    target_link_libraries(AVScan PRIVATE
        avslam_core
        glfw
        OpenGL::GL
    )

    # Optional OrbbecSDK v2 (Apache-2.0) for native 200Hz Gemini 336L IMU
    set(AVSLAM_ORBBEC_SDK_DIR "${CMAKE_CURRENT_SOURCE_DIR}/build/_deps/orbbec_sdk" CACHE PATH "Path to OrbbecSDK v2")
    if(EXISTS "${AVSLAM_ORBBEC_SDK_DIR}/include/libobsensor/ObSensor.hpp")
        message(STATUS "AV Scan: Enabling native OrbbecSDK v2 IMU support from ${AVSLAM_ORBBEC_SDK_DIR}")
        target_compile_definitions(AVScan PRIVATE AVSLAM_HAS_ORBBEC_SDK=1)
        target_include_directories(AVScan PRIVATE "${AVSLAM_ORBBEC_SDK_DIR}/include")
        if(WIN32 AND EXISTS "${AVSLAM_ORBBEC_SDK_DIR}/lib/OrbbecSDK.lib")
            target_link_libraries(AVScan PRIVATE "${AVSLAM_ORBBEC_SDK_DIR}/lib/OrbbecSDK.lib")
        elseif(UNIX AND NOT APPLE)
            find_library(ORBBEC_SDK_LIB NAMES OrbbecSDK PATHS "${AVSLAM_ORBBEC_SDK_DIR}/lib" NO_DEFAULT_PATH)
            if(ORBBEC_SDK_LIB)
                target_link_libraries(AVScan PRIVATE ${ORBBEC_SDK_LIB})
                set_target_properties(AVScan PROPERTIES BUILD_RPATH "${AVSLAM_ORBBEC_SDK_DIR}/lib")
            endif()
        endif()
    endif()

    if(WIN32)
        target_link_libraries(AVScan PRIVATE
            mf mfplat mfreadwrite mfuuid ole32 sensorsapi portabledeviceguids winhttp setupapi hid)
    elseif(UNIX AND NOT APPLE)
        target_link_libraries(AVScan PRIVATE pthread dl)
    endif()
endif()

# ---------------------------------------------------------------------------
# Native iOS / iPadOS Application Target
# ---------------------------------------------------------------------------
if(AVSCAN_BUILD_IOS_APP)
    set(AVSCAN_IOS_SOURCES
        ios/AVScan/main.mm
        ios/AVScan/AppDelegate.mm
        ios/AVScan/Bridge/AVScanCoreBridge.mm
        ios/AVScan/Sensors/CameraCaptureManager.mm
        ios/AVScan/Sensors/MultipeerCollabTransport.mm
        ios/AVScan/Rendering/MetalPointCloudRenderer.mm
        ios/AVScan/UI/MainScannerViewController.mm
        ios/AVScan/UI/DiagnosticsViewController.mm
        ios/AVScan/UI/CalibrationViewController.mm
        ios/AVScan/UI/FloorPlanView.mm
        ios/AVScan/UI/AppleGlassTheme.mm
        ios/AVScan/UI/AppleGlassSplashScreenView.mm
    )

    add_executable(AVScan MACOSX_BUNDLE ${AVSCAN_IOS_SOURCES})

    target_include_directories(AVScan PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/ios/AVScan
    )

    target_compile_options(AVScan PRIVATE -fobjc-arc)

    target_link_libraries(AVScan PRIVATE
        avslam_core
        "-framework UIKit"
        "-framework Foundation"
        "-framework Metal"
        "-framework MetalKit"
        "-framework AVFoundation"
        "-framework ARKit"
        "-framework CoreMotion"
        "-framework CoreLocation"
        "-framework CoreMedia"
        "-framework CoreVideo"
        "-framework CoreGraphics"
        "-framework QuartzCore"
        "-framework Network"
        "-framework MultipeerConnectivity"
        "-framework SystemConfiguration"
        "-framework UniformTypeIdentifiers"
        "-framework AuthenticationServices"
        "-lsqlite3"
    )

    set_target_properties(AVScan PROPERTIES
        MACOSX_BUNDLE_INFO_PLIST "${CMAKE_CURRENT_SOURCE_DIR}/ios/AVScan/Info.plist"
        XCODE_ATTRIBUTE_PRODUCT_BUNDLE_IDENTIFIER "com.artificialvision.avscan"
        XCODE_ATTRIBUTE_TARGETED_DEVICE_FAMILY "1,2"
        XCODE_ATTRIBUTE_IPHONEOS_DEPLOYMENT_TARGET "16.0"
    )

    # Always bundle AppIcon*.png and av_logo.png into AVScan.app so the AV logo appears on iOS home screen & splash!
    file(GLOB AVSCAN_IOS_ASSETS "${CMAKE_CURRENT_SOURCE_DIR}/ios/AVScan/Assets/*.png")
    foreach(ASSET_FILE ${AVSCAN_IOS_ASSETS})
        get_filename_component(ASSET_NAME "${ASSET_FILE}" NAME)
        add_custom_command(TARGET AVScan POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
                "${ASSET_FILE}"
                "$<TARGET_BUNDLE_DIR:AVScan>/${ASSET_NAME}"
        )
    endforeach()
endif()
