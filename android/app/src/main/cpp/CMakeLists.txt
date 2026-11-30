cmake_minimum_required(VERSION 3.22.1)
project(avscan_android_jni LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Reuse the exact 100% proprietary AV SLAM C++17 core library (avslam_core)
set(AVSLAM_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(AVSLAM_BUILD_IOS_APP OFF CACHE BOOL "" FORCE)
set(AVSLAM_BUILD_DESKTOP_APP OFF CACHE BOOL "" FORCE)
set(AVSLAM_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../../../../third_party/av-slam")
add_subdirectory("${AVSLAM_ROOT}" "${CMAKE_CURRENT_BINARY_DIR}/avslam_core_build" EXCLUDE_FROM_ALL)

add_library(avscan_jni SHARED avscan_jni.cpp)

target_include_directories(avscan_jni PRIVATE "${AVSLAM_ROOT}/include")
target_link_libraries(avscan_jni PRIVATE avslam_core log android)
