#include "DesktopSessionController.hpp"
#include "assets/av_logo_rgba.hpp"
#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl2.h"

#ifdef _WIN32
#include <windows.h>
#include <shellapi.h>
#endif
#include <GLFW/glfw3.h>
#if defined(_WIN32)
#define GLFW_EXPOSE_NATIVE_WIN32
#include <GLFW/glfw3native.h>
#endif
#ifdef __APPLE__
#include <OpenGL/gl.h>
#else
#include <GL/gl.h>
#endif

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <string>
#include <vector>

namespace {

constexpr float kPi = 3.14159265358979323846f;

struct OrbitCamera {
    float distance = 14.0f;
    float yaw_rad = -0.78f;
    float pitch_rad = 0.55f;
    float target[3] = {0.0f, 0.0f, 0.0f};
};

void jetColor(float t, float& r, float& g, float& b) {
    float x = std::clamp(t, 0.0f, 1.0f);
    r = std::clamp(1.5f - std::abs(4.0f * x - 3.0f), 0.0f, 1.0f);
    g = std::clamp(1.5f - std::abs(4.0f * x - 2.0f), 0.0f, 1.0f);
    b = std::clamp(1.5f - std::abs(4.0f * x - 1.0f), 0.0f, 1.0f);
}

void setPerspectiveGL(double fovYDeg, double aspect, double zNear, double zFar) {
    double fH = std::tan(fovYDeg / 360.0 * kPi) * zNear;
    double fW = fH * aspect;
    glFrustum(-fW, fW, -fH, fH, zNear, zFar);
}

void setLookAtGL(float ex, float ey, float ez, float tx, float ty, float tz) {
    float fx = tx - ex, fy = ty - ey, fz = tz - ez;
    float fl = std::sqrt(fx * fx + fy * fy + fz * fz);
    if (fl < 1e-6f) return;
    fx /= fl; fy /= fl; fz /= fl;

    float ux = 0.0f, uy = 0.0f, uz = 1.0f;
    float sx = fy * uz - fz * uy;
    float sy = fz * ux - fx * uz;
    float sz = fx * uy - fy * ux;
    float sl = std::sqrt(sx * sx + sy * sy + sz * sz);
    if (sl < 1e-6f) { sx = 1.0f; sy = 0.0f; sz = 0.0f; sl = 1.0f; }
    sx /= sl; sy /= sl; sz /= sl;

    float vx = sy * fz - sz * fy;
    float vy = sz * fx - sx * fz;
    float vz = sx * fy - sy * fx;

    float m[16] = {
        sx, vx, -fx, 0.0f,
        sy, vy, -fy, 0.0f,
        sz, vz, -fz, 0.0f,
        0.0f, 0.0f, 0.0f, 1.0f
    };
    glMultMatrixf(m);
    glTranslatef(-ex, -ey, -ez);
}

void applyAppleGlassImGuiStyle(int glass_opacity_pct) {
    ImGuiStyle& s = ImGui::GetStyle();
    s.WindowRounding = 10.0f;
    s.FrameRounding = 7.0f;
    s.PopupRounding = 8.0f;
    s.WindowBorderSize = 1.2f;
    s.FrameBorderSize = 1.0f;
    s.WindowPadding = ImVec2(12, 10);
    s.ItemSpacing = ImVec2(8, 6);

    float bg_alpha = (glass_opacity_pct == 0) ? 0.12f : (0.28f + (glass_opacity_pct / 100.0f) * 0.65f);
    ImVec4 gold(186.0f / 255.0f, 161.0f / 255.0f, 100.0f / 255.0f, 1.0f);
    ImVec4 goldBright(229.0f / 255.0f, 201.0f / 255.0f, 131.0f / 255.0f, 1.0f);
    ImVec4 darkBg(16.0f / 255.0f, 16.0f / 255.0f, 22.0f / 255.0f, bg_alpha);

    s.Colors[ImGuiCol_WindowBg] = darkBg;
    s.Colors[ImGuiCol_PopupBg] = ImVec4(16.0f / 255.0f, 16.0f / 255.0f, 22.0f / 255.0f, 0.94f);
    s.Colors[ImGuiCol_Border] = ImVec4(gold.x, gold.y, gold.z, 0.65f);
    s.Colors[ImGuiCol_TitleBg] = ImVec4(18.0f / 255.0f, 18.0f / 255.0f, 24.0f / 255.0f, 0.92f);
    s.Colors[ImGuiCol_TitleBgActive] = ImVec4(28.0f / 255.0f, 26.0f / 255.0f, 34.0f / 255.0f, 0.95f);
    s.Colors[ImGuiCol_Text] = ImVec4(252.0f / 255.0f, 251.0f / 255.0f, 248.0f / 255.0f, 1.0f);
    s.Colors[ImGuiCol_Button] = ImVec4(gold.x, gold.y, gold.z, 0.30f);
    s.Colors[ImGuiCol_ButtonHovered] = ImVec4(goldBright.x, goldBright.y, goldBright.z, 0.55f);
    s.Colors[ImGuiCol_ButtonActive] = ImVec4(gold.x, gold.y, gold.z, 0.80f);
    s.Colors[ImGuiCol_Header] = ImVec4(gold.x, gold.y, gold.z, 0.35f);
    s.Colors[ImGuiCol_HeaderHovered] = ImVec4(goldBright.x, goldBright.y, goldBright.z, 0.50f);
    s.Colors[ImGuiCol_FrameBg] = ImVec4(1.0f, 1.0f, 1.0f, 0.08f);
}

void drawGroundGrid() {
    glColor4f(0.28f, 0.30f, 0.36f, 0.45f);
    glBegin(GL_LINES);
    for (int i = -15; i <= 15; ++i) {
        glVertex3f(static_cast<float>(i), -15.0f, 0.0f);
        glVertex3f(static_cast<float>(i),  15.0f, 0.0f);
        glVertex3f(-15.0f, static_cast<float>(i), 0.0f);
        glVertex3f( 15.0f, static_cast<float>(i), 0.0f);
    }
    glEnd();

    // World RGB axes
    glLineWidth(2.0f);
    glBegin(GL_LINES);
    glColor3f(0.95f, 0.30f, 0.30f); glVertex3f(0, 0, 0); glVertex3f(1.5f, 0, 0);
    glColor3f(0.30f, 0.95f, 0.45f); glVertex3f(0, 0, 0); glVertex3f(0, 1.5f, 0);
    glColor3f(0.30f, 0.70f, 0.98f); glVertex3f(0, 0, 0); glVertex3f(0, 0, 1.5f);
    glEnd();
    glLineWidth(1.0f);
}

}  // namespace

int main(int argc, char** argv) {
    bool headless_smoke_test = false;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--smoke-test") == 0) headless_smoke_test = true;
    }

    avscan::desktop::DesktopSessionController controller;
    if (headless_smoke_test) {
        auto diag = controller.runAiryDiagnostics();
        auto profiles = avscan::core::DeviceProfileRegistry::instance().allProfiles();
        auto imus = controller.availableImuSources();
        auto cams = controller.availableCameraNames();
        std::printf("[PASS] AV Scan Smoke Test OK (AV SLAM Engine) | ActiveRig=%s | Profiles=%zu | Cams=%zu | IMUs=%zu | Project=%s/%s | Adapter=%s\n",
                    controller.activeDeviceProfileDisplayName().c_str(),
                    profiles.size(),
                    cams.size(),
                    imus.size(),
                    controller.activeProjectName().c_str(),
                    controller.activeScanName().c_str(),
                    diag.adapter_detected ? "ONLINE" : "OFFLINE");
        for (const auto& imu : imus) {
            std::printf("  [IMU] id=%s | name=%s | prio=%d\n", imu.id.c_str(), imu.display_name.c_str(), imu.priority);
        }
        auto hw_devs = controller.detectedHardwareDevices();
        std::printf("  [HW] online=%s | detected=%zu\n", controller.isHardwareManagerOnline() ? "YES" : "NO", hw_devs.size());
        for (const auto& d : hw_devs) {
            std::printf("    - [%s] %s (%s) -> %s\n",
                        avscan::sensors::HardwareRegistry::busToString(d.fingerprint.bus).c_str(),
                        d.fingerprint.friendly_name.c_str(),
                        d.fingerprint.vid_pid.c_str(),
                        d.status_message.c_str());
        }
        return 0;
    }

    if (!glfwInit()) {
        std::fprintf(stderr, "Failed to initialize GLFW.\n");
        return 1;
    }

    GLFWwindow* window = glfwCreateWindow(1440, 900, "AV Scan — Powered by AV SLAM (Universal Multi-Sensor)", nullptr, nullptr);
    if (!window) {
        glfwTerminate();
        return 1;
    }
    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);
#if defined(_WIN32)
    if (HWND hwnd = glfwGetWin32Window(window)) {
        HICON hIconBig = static_cast<HICON>(LoadImageW(
            GetModuleHandleW(nullptr), MAKEINTRESOURCEW(1), IMAGE_ICON, 48, 48, LR_DEFAULTCOLOR));
        HICON hIconSmall = static_cast<HICON>(LoadImageW(
            GetModuleHandleW(nullptr), MAKEINTRESOURCEW(1), IMAGE_ICON, 16, 16, LR_DEFAULTCOLOR));
        if (hIconBig) SendMessageW(hwnd, WM_SETICON, ICON_BIG, reinterpret_cast<LPARAM>(hIconBig));
        if (hIconSmall) SendMessageW(hwnd, WM_SETICON, ICON_SMALL, reinterpret_cast<LPARAM>(hIconSmall));
    }
#else
    // Apply embedded AV logo icon to the Linux/X11 window title bar & dock/taskbar
    {
        GLFWimage win_icon{};
        win_icon.width = avscan_assets::kAvLogoWidth;
        win_icon.height = avscan_assets::kAvLogoHeight;
        win_icon.pixels = const_cast<unsigned char*>(avscan_assets::kAvLogoRgba);
        glfwSetWindowIcon(window, 1, &win_icon);
    }
#endif

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGui_ImplGlfw_InitForOpenGL(window, true);
    ImGui_ImplOpenGL2_Init();

    // Upload embedded AV Logo RGBA texture to OpenGL for Splash Screen & Project Lobby
    GLuint av_logo_tex = 0;
    glGenTextures(1, &av_logo_tex);
    glBindTexture(GL_TEXTURE_2D, av_logo_tex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA,
                 avscan_assets::kAvLogoWidth, avscan_assets::kAvLogoHeight,
                 0, GL_RGBA, GL_UNSIGNED_BYTE, avscan_assets::kAvLogoRgba);
    glBindTexture(GL_TEXTURE_2D, 0);

    int glass_opacity_pct = 25;
    applyAppleGlassImGuiStyle(glass_opacity_pct);

    OrbitCamera cam;
    int color_mode = 0; // 0=RGB, 1=Reflectivity, 2=Elevation Z
    float point_size = 3.0f;

    bool in_splash_screen = true;
    const double splash_start_sec = glfwGetTime();
    constexpr double kSplashDurationSec = 2.4;
    bool in_project_lobby = true;
    bool show_projects_modal = false;
    bool show_cslam_window = false;
    bool show_airy_window = false;
    bool show_calib_window = false;
    bool show_export_modal = false;
    bool show_hardware_window = controller.hasPendingHardwareOptimization();
    bool show_gcp_window = false;
    bool show_multi_rig_window = false;
    bool show_account_window = false;
    char auth_email_buf[128] = "";
    char auth_pass_buf[128] = "";
    char license_key_buf[128] = "";
    std::string license_ui_status;
    bool gcp_pick_mode = false;
    char gcp_csv_path[256] = "civil_control.csv";
    char tie_scan_dir[256] = "";
    std::string gcp_status;
    std::string optimize_status;
    bool cslam_guest_mode = false;
    std::string cslam_join_status;

    char new_proj_name[128] = "Site_Project_01";
    char new_proj_site[128] = "Building A";
    char new_scan_name[128] = "";
    char new_scan_floor[64] = "Level 01";
    char peer_ip_buf[64] = "192.168.1.50";
    char airy_ip_buf[64] = "192.168.1.200";
    char host_ip_buf[64] = "192.168.1.102";
    std::string export_status;
    avscan::sensors::AiryDiscoveryReport last_diag{};

    double last_mouse_x = 0.0, last_mouse_y = 0.0;
    bool dragging_orbit = false, dragging_pan = false;

    while (!glfwWindowShouldClose(window)) {
        glfwPollEvents();

        // Viewport mouse controls (when ImGui is not capturing mouse)
        ImGuiIO& io = ImGui::GetIO();
        if (!io.WantCaptureMouse) {
            double mx, my;
            glfwGetCursorPos(window, &mx, &my);
            if (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS) {
                bool shift_held = (glfwGetKey(window, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS ||
                                   glfwGetKey(window, GLFW_KEY_RIGHT_SHIFT) == GLFW_PRESS);
                if (!dragging_orbit && (gcp_pick_mode || shift_held) && !in_project_lobby) {
                    // Cast 3D picking ray from OrbitCamera through mouse pixel to virtually stake a Control Point!
                    int win_w = 1280, win_h = 720;
                    glfwGetWindowSize(window, &win_w, &win_h);
                    double ndc_x = (2.0 * mx / std::max(1, win_w)) - 1.0;
                    double ndc_y = 1.0 - (2.0 * my / std::max(1, win_h));
                    double asp = static_cast<double>(win_w) / std::max(1, win_h);
                    double tan_half = std::tan(30.0 * kPi / 180.0);

                    avscan::math::Vec3d eye(
                        cam.target[0] + cam.distance * std::cos(cam.pitch_rad) * std::cos(cam.yaw_rad),
                        cam.target[1] + cam.distance * std::cos(cam.pitch_rad) * std::sin(cam.yaw_rad),
                        cam.target[2] + cam.distance * std::sin(cam.pitch_rad));
                    avscan::math::Vec3d fwd(cam.target[0] - eye.x, cam.target[1] - eye.y, cam.target[2] - eye.z);
                    fwd = fwd * (1.0 / std::max(1e-6, fwd.norm()));
                    avscan::math::Vec3d right = fwd.cross(avscan::math::Vec3d(0, 0, 1));
                    right = right * (1.0 / std::max(1e-6, right.norm()));
                    avscan::math::Vec3d up = right.cross(fwd);
                    avscan::math::Vec3d rdir = fwd + right * (ndc_x * asp * tan_half) + up * (ndc_y * tan_half);
                    rdir = rdir * (1.0 / std::max(1e-6, rdir.norm()));

                    if (controller.pickControlPointFromRay(eye, rdir)) {
                        gcp_status = "Staked new Control Point at refined target center!";
                        gcp_pick_mode = false;
                        show_gcp_window = true;
                    } else {
                        gcp_status = "No point cloud surface near click — zoom closer & Shift+Click.";
                    }
                }
                if (dragging_orbit) {
                    cam.yaw_rad -= static_cast<float>(mx - last_mouse_x) * 0.006f;
                    cam.pitch_rad = std::clamp(cam.pitch_rad + static_cast<float>(my - last_mouse_y) * 0.006f, -1.50f, 1.50f);
                }
                dragging_orbit = true;
            } else {
                dragging_orbit = false;
            }
            if (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS ||
                glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_MIDDLE) == GLFW_PRESS) {
                if (dragging_pan) {
                    float scale = cam.distance * 0.002f;
                    float dx = static_cast<float>(mx - last_mouse_x);
                    float dy = static_cast<float>(my - last_mouse_y);
                    cam.target[0] -= dx * scale * std::sin(cam.yaw_rad);
                    cam.target[1] += dx * scale * std::cos(cam.yaw_rad);
                    cam.target[2] += dy * scale;
                }
                dragging_pan = true;
            } else {
                dragging_pan = false;
            }
            if (std::abs(io.MouseWheel) > 0.01f) {
                cam.distance = std::clamp(cam.distance * (io.MouseWheel > 0 ? 0.88f : 1.14f), 1.0f, 180.0f);
            }
            last_mouse_x = mx;
            last_mouse_y = my;
        } else {
            dragging_orbit = dragging_pan = false;
        }

        // Snapshot latest cloud & trajectory
        auto cloud = controller.latestGlobalPointCloud();
        auto traj = controller.currentTrajectory();
        auto pkt = controller.currentPacketStats();
        auto qual = controller.latestQualityReport();
        auto slam_stats = controller.currentAvSlamStats();
        auto cslam_stats = controller.cslamStats();
        auto agnostic_status = controller.currentAgnosticStatus();

        // Render 3D OpenGL Viewport
        int fb_w = 1280, fb_h = 720;
        glfwGetFramebufferSize(window, &fb_w, &fb_h);
        glViewport(0, 0, fb_w, fb_h);
        glClearColor(0.05f, 0.06f, 0.09f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        glEnable(GL_DEPTH_TEST);

        glMatrixMode(GL_PROJECTION);
        glLoadIdentity();
        double aspect = (fb_h > 0) ? (static_cast<double>(fb_w) / static_cast<double>(fb_h)) : 1.6;
        setPerspectiveGL(60.0, aspect, 0.1, 300.0);

        glMatrixMode(GL_MODELVIEW);
        glLoadIdentity();
        float ex = cam.target[0] + cam.distance * std::cos(cam.pitch_rad) * std::cos(cam.yaw_rad);
        float ey = cam.target[1] + cam.distance * std::cos(cam.pitch_rad) * std::sin(cam.yaw_rad);
        float ez = cam.target[2] + cam.distance * std::sin(cam.pitch_rad);
        setLookAtGL(ex, ey, ez, cam.target[0], cam.target[1], cam.target[2]);

        drawGroundGrid();

        if (!cloud.empty()) {
            float min_z = 1e6f, max_z = -1e6f;
            size_t stride = std::max<size_t>(1, cloud.size() / 400000);
            for (size_t i = 0; i < cloud.size(); i += stride) {
                min_z = std::min(min_z, static_cast<float>(cloud[i].z));
                max_z = std::max(max_z, static_cast<float>(cloud[i].z));
            }
            float z_span = std::max(0.5f, max_z - min_z);

            glPointSize(point_size);
            glBegin(GL_POINTS);
            for (size_t i = 0; i < cloud.size(); i += stride) {
                const auto& p = cloud[i];
                if (color_mode == 1) {
                    float r, g, b;
                    jetColor(p.intensity / 255.0f, r, g, b);
                    glColor3f(r, g, b);
                } else if (color_mode == 2) {
                    float r, g, b;
                    jetColor((static_cast<float>(p.z) - min_z) / z_span, r, g, b);
                    glColor3f(r, g, b);
                } else {
                    glColor3f(p.r / 255.0f, p.g / 255.0f, p.b / 255.0f);
                }
                glVertex3f(static_cast<float>(p.x), static_cast<float>(p.y), static_cast<float>(p.z));
            }
            glEnd();
        }

        if (traj.size() >= 2) {
            glLineWidth(2.5f);
            glColor3f(0.22f, 0.74f, 0.97f);
            glBegin(GL_LINE_STRIP);
            for (const auto& st : traj) {
                glVertex3f(static_cast<float>(st.T_world_body.t.x),
                           static_cast<float>(st.T_world_body.t.y),
                           static_cast<float>(st.T_world_body.t.z));
            }
            glEnd();
            glLineWidth(1.0f);
        }

        // Render 3D Survey Control Point Crosshairs (Gold = verified, Cyan = auto-detected unverified)
        {
            auto cps = controller.controlPoints();
            if (!cps.empty()) {
                glLineWidth(2.5f);
                glBegin(GL_LINES);
                for (const auto& cp : cps) {
                    if (cp.verified_by_user) glColor3f(0.95f, 0.80f, 0.25f);
                    else glColor3f(0.22f, 0.90f, 0.98f);
                    float x = static_cast<float>(cp.measured_scan_pos_m.x);
                    float y = static_cast<float>(cp.measured_scan_pos_m.y);
                    float z = static_cast<float>(cp.measured_scan_pos_m.z);
                    float r = 0.14f;
                    glVertex3f(x - r, y, z); glVertex3f(x + r, y, z);
                    glVertex3f(x, y - r, z); glVertex3f(x, y + r, z);
                    glVertex3f(x, y, z - r); glVertex3f(x, y, z + r);
                }
                glEnd();
                glLineWidth(1.0f);
            }
        }

        // Start ImGui HUD Frame
        ImGui_ImplOpenGL2_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();

        // Top Navigation Bar (hidden during Splash Screen)
        if (!in_splash_screen && ImGui::BeginMainMenuBar()) {
            ImGui::TextColored(ImVec4(0.90f, 0.79f, 0.51f, 1.0f), "AV SCAN");
            ImGui::Separator();
            if (ImGui::Button(in_project_lobby ? "Scanner View" : "Home / Projects")) {
                in_project_lobby = !in_project_lobby;
            }
            char cslam_btn[48];
            if (controller.isCslamEnabled()) {
                std::snprintf(cslam_btn, sizeof(cslam_btn), "C-SLAM (%zu)", cslam_stats.discovered_peers);
            } else {
                std::snprintf(cslam_btn, sizeof(cslam_btn), "Connect (C-SLAM)");
            }
            if (ImGui::Button(cslam_btn)) show_cslam_window = !show_cslam_window;
            if (ImGui::Button("Diagnostics")) {
                show_airy_window = !show_airy_window;
                if (show_airy_window) last_diag = controller.runAiryDiagnostics();
            }
            {
                auto hw_cnt = controller.detectedHardwareDevices().size();
                char hw_btn[48];
                if (controller.hasPendingHardwareOptimization()) {
                    std::snprintf(hw_btn, sizeof(hw_btn), "Hardware (%zu !)", hw_cnt);
                } else {
                    std::snprintf(hw_btn, sizeof(hw_btn), "Hardware (%zu)", hw_cnt);
                }
                if (ImGui::Button(hw_btn)) {
                    show_hardware_window = !show_hardware_window;
                }
            }
            if (ImGui::Button("Calibrate")) show_calib_window = !show_calib_window;
            if (ImGui::Button("Optimize")) {
                auto rec = controller.applySmartSensorOptimization(false);
                optimize_status = rec.summary;
                show_multi_rig_window = true;
            }
            {
                std::string badge = controller.licenseBadgeLabel();
                char acc_btn[64];
                std::snprintf(acc_btn, sizeof(acc_btn), "Account: %s", badge.c_str());
                ImVec4 col = (badge == "FREE")
                    ? ImVec4(0.65f, 0.45f, 0.12f, 1.0f)
                    : ImVec4(0.16f, 0.48f, 0.30f, 1.0f);
                ImGui::PushStyleColor(ImGuiCol_Button, col);
                if (ImGui::Button(acc_btn)) show_account_window = !show_account_window;
                ImGui::PopStyleColor();
            }
            {
                auto gcp_cnt = controller.controlPoints().size();
                char gcp_btn[48];
                std::snprintf(gcp_btn, sizeof(gcp_btn), "Control Pts (%zu)", gcp_cnt);
                if (ImGui::Button(gcp_btn)) show_gcp_window = !show_gcp_window;
            }

            if (ImGui::BeginMenu(("Device: " + controller.activeHostPlatformName()).c_str())) {
                std::string cur_hid = controller.activeHostPlatformId();
                std::string cur_pid = controller.activeDeviceProfileId();
#if defined(_WIN32)
                const char* native_host_id = "windows_host";
                const char* native_host_lbl = "This Windows PC (Standalone / Custom Sensors)";
#else
                const char* native_host_id = "linux_host";
                const char* native_host_lbl = "This Linux / Jetson Host (Standalone / Custom Sensors)";
#endif
                if (ImGui::MenuItem(native_host_lbl, nullptr,
                                    cur_hid == native_host_id || cur_pid == "desktop_generic_host")) {
                    controller.setHostPlatform(native_host_id);
                    show_multi_rig_window = true;
                }
                ImGui::Separator();
                ImGui::TextDisabled("AV ScanAR Hardware Rigs (Audited Extrinsics)");
                const auto scanar_rigs = avscan::core::DeviceProfileRegistry::instance().scanarRigProfiles();
                for (const auto& rig : scanar_rigs) {
                    bool sel = (cur_hid == rig.profile_id || cur_pid == rig.profile_id);
                    if (ImGui::MenuItem(rig.display_name.c_str(), nullptr, sel)) {
                        controller.setHostPlatform(rig.profile_id);
                        show_multi_rig_window = true;
                    }
                }
                ImGui::Separator();
                if (ImGui::BeginMenu("Universal Sensor Presets")) {
                    auto uprofiles = avscan::sensors::UniversalRigCatalog::allProfiles();
                    std::string cur_uid = controller.activeUniversalProfileId();
                    for (const auto& up : uprofiles) {
                        bool sel = (up.profile_id == cur_uid);
                        if (ImGui::MenuItem(up.display_name.c_str(), nullptr, sel)) {
                            controller.setUniversalSensorProfile(up.profile_id);
                        }
                    }
                    ImGui::EndMenu();
                }
                ImGui::EndMenu();
            }

            if (ImGui::BeginMenu("Env Mode")) {
                auto cur_env = controller.airyEnvironmentMode();
                ImGui::TextDisabled("%s", controller.liveAiryModeSummary().c_str());
                ImGui::Separator();
                if (ImGui::MenuItem("Indoor / Survey (10 Hz Strongest - Max Accuracy)", nullptr,
                                    cur_env == avscan::sensors::AiryEnvironmentMode::INDOOR_SURVEY)) {
                    export_status = controller.setAiryEnvironmentMode(avscan::sensors::AiryEnvironmentMode::INDOOR_SURVEY);
                }
                if (ImGui::MenuItem("Outdoor / Foliage (10 Hz Dual Return - 1.72M pts/s)", nullptr,
                                    cur_env == avscan::sensors::AiryEnvironmentMode::OUTDOOR_FOLIAGE)) {
                    export_status = controller.setAiryEnvironmentMode(avscan::sensors::AiryEnvironmentMode::OUTDOOR_FOLIAGE);
                }
                if (ImGui::MenuItem("Drone / High-Speed (20 Hz Strongest - Low Blur)", nullptr,
                                    cur_env == avscan::sensors::AiryEnvironmentMode::DRONE_HIGH_SPEED)) {
                    export_status = controller.setAiryEnvironmentMode(avscan::sensors::AiryEnvironmentMode::DRONE_HIGH_SPEED);
                }
                ImGui::EndMenu();
            }

            {
                auto tog = controller.sensorToggles();
                if (ImGui::BeginMenu("Primary")) {
                    if (ImGui::MenuItem("Auto (LiDAR > Depth > Monocular)", nullptr,
                                        tog.primary_geometry == avscan::desktop::PrimaryGeometrySensorMode::AUTO_BEST)) {
                        controller.setPrimaryGeometryMode(avscan::desktop::PrimaryGeometrySensorMode::AUTO_BEST);
                    }
                    ImGui::Separator();
                    if (ImGui::MenuItem("Force LiDAR Primary", nullptr,
                                        tog.primary_geometry == avscan::desktop::PrimaryGeometrySensorMode::FORCE_LIDAR)) {
                        controller.setPrimaryGeometryMode(avscan::desktop::PrimaryGeometrySensorMode::FORCE_LIDAR);
                    }
                    if (ImGui::MenuItem("Force Depth Primary (336L / RGB-D)", nullptr,
                                        tog.primary_geometry == avscan::desktop::PrimaryGeometrySensorMode::FORCE_DEPTH)) {
                        controller.setPrimaryGeometryMode(avscan::desktop::PrimaryGeometrySensorMode::FORCE_DEPTH);
                    }
                    if (ImGui::MenuItem("Force Monocular Primary (RGB Only)", nullptr,
                                        tog.primary_geometry == avscan::desktop::PrimaryGeometrySensorMode::FORCE_MONOCULAR)) {
                        controller.setPrimaryGeometryMode(avscan::desktop::PrimaryGeometrySensorMode::FORCE_MONOCULAR);
                    }
                    ImGui::EndMenu();
                }

                if (ImGui::BeginMenu("LiDAR")) {
                    if (ImGui::MenuItem("Refresh Connected Sensors")) {
                        controller.refreshDetectedHardware();
                    }
                    ImGui::Separator();
                    bool prim_en = (tog.lidar_mode != avscan::desktop::SensorSelectionMode::DISABLED_NONE);
                    auto ncfg = controller.currentNetworkConfig();
                    std::string prim_lbl = "LiDAR #1 (Primary " + ncfg.sensor_ip + ":" + std::to_string(ncfg.msop_port) + ")";
                    if (ImGui::MenuItem(prim_lbl.c_str(), nullptr, prim_en)) {
                        controller.setLidarSelection(prim_en
                            ? avscan::desktop::SensorSelectionMode::DISABLED_NONE
                            : avscan::desktop::SensorSelectionMode::AUTO);
                    }
                    auto lids_menu = controller.extraLidarConfigs();
                    for (size_t li = 0; li < lids_menu.size(); ++li) {
                        auto lc = lids_menu[li];
                        std::string llbl = lc.id + " (" + lc.sensor_ip + ":" + std::to_string(lc.msop_port) + ")";
                        if (ImGui::MenuItem(llbl.c_str(), nullptr, lc.enabled)) {
                            lc.enabled = !lc.enabled;
                            controller.updateExtraLidarConfig(li, lc);
                        }
                    }
                    ImGui::Separator();
                    if (ImGui::MenuItem("All LiDARs OFF (None)")) {
                        controller.setLidarSelection(avscan::desktop::SensorSelectionMode::DISABLED_NONE);
                        for (size_t li = 0; li < lids_menu.size(); ++li) {
                            auto lc = lids_menu[li];
                            lc.enabled = false;
                            controller.updateExtraLidarConfig(li, lc);
                        }
                    }
                    if (ImGui::MenuItem("Multi-LiDAR / Sensor Array Settings...")) {
                        show_multi_rig_window = true;
                    }
                    ImGui::EndMenu();
                }

                if (ImGui::BeginMenu("Camera")) {
                    if (ImGui::MenuItem("Refresh Connected Cameras (USB-C / VITURE / 336L)")) {
                        controller.refreshDetectedHardware();
                    }
                    ImGui::Separator();
                    if (ImGui::MenuItem("Auto-Select (Prefer Orbbec 336L / VITURE Central RGB)", nullptr, tog.rgb_mode == avscan::desktop::SensorSelectionMode::AUTO)) {
                        controller.setRgbSelection(avscan::desktop::SensorSelectionMode::AUTO);
                    }
                    if (ImGui::MenuItem("None (All Cameras Off)", nullptr, tog.rgb_mode == avscan::desktop::SensorSelectionMode::DISABLED_NONE)) {
                        controller.setRgbSelection(avscan::desktop::SensorSelectionMode::DISABLED_NONE);
                    }
                    ImGui::Separator();
                    ImGui::TextDisabled("Toggle 0, 1, or Multiple Cameras:");
                    for (const auto& cname : controller.availableCameraNames()) {
                        bool sel = controller.isCameraSelected(cname);
                        if (ImGui::MenuItem(cname.c_str(), nullptr, sel)) {
                            controller.setCameraSelected(cname, !sel);
                        }
                    }
                    ImGui::Separator();
                    if (ImGui::MenuItem("Multi-Camera Array & Offsets...")) {
                        show_multi_rig_window = true;
                    }
                    ImGui::EndMenu();
                }

                if (ImGui::BeginMenu("Depth")) {
                    if (ImGui::MenuItem("Refresh Depth Sensors (336L / VITURE)")) {
                        controller.refreshDetectedHardware();
                    }
                    ImGui::Separator();
                    if (ImGui::MenuItem("Auto (Best: Orbbec 336L / VITURE Stereo 136mm)", nullptr, tog.depth_mode == avscan::desktop::SensorSelectionMode::AUTO)) {
                        controller.setDepthSelection(avscan::desktop::SensorSelectionMode::AUTO);
                    }
                    if (ImGui::MenuItem("None (All Depth Off)", nullptr, tog.depth_mode == avscan::desktop::SensorSelectionMode::DISABLED_NONE)) {
                        controller.setDepthSelection(avscan::desktop::SensorSelectionMode::DISABLED_NONE);
                    }
                    auto depth_sources = controller.availableDepthSources();
                    if (!depth_sources.empty()) {
                        ImGui::Separator();
                        ImGui::TextDisabled("Toggle 0, 1, or Multiple Depth Sources:");
                        for (const auto& ds : depth_sources) {
                            bool sel = controller.isDepthSourceSelected(ds.id);
                            if (ImGui::MenuItem(ds.display_name.c_str(), nullptr, sel)) {
                                controller.setDepthSourceSelected(ds.id, !sel);
                            }
                        }
                    }
                    ImGui::EndMenu();
                }

                if (ImGui::BeginMenu("IMU")) {
                    if (ImGui::MenuItem("Refresh IMUs (uINS-3 / Airy / VITURE / 336L / Host)")) {
                        controller.refreshDetectedHardware();
                    }
                    ImGui::Separator();
                    if (ImGui::MenuItem("Auto (Best: uINS-3/IMX-5 > Airy > VITURE > 336L > Host)", nullptr,
                                        tog.imu_mode == avscan::desktop::SensorSelectionMode::AUTO)) {
                        controller.setImuSelection(avscan::desktop::SensorSelectionMode::AUTO);
                    }
                    if (ImGui::MenuItem("None (All IMUs Off)", nullptr, tog.imu_mode == avscan::desktop::SensorSelectionMode::DISABLED_NONE)) {
                        controller.setImuSelection(avscan::desktop::SensorSelectionMode::DISABLED_NONE);
                    }
                    ImGui::Separator();
                    ImGui::TextDisabled("Toggle 0, 1, or Multiple IMUs:");
                    for (const auto& imu : controller.availableImuSources()) {
                        bool sel = controller.isImuSourceSelected(imu.id);
                        if (ImGui::MenuItem(imu.display_name.c_str(), nullptr, sel)) {
                            controller.setImuSourceSelected(imu.id, !sel);
                        }
                    }
                    ImGui::EndMenu();
                }

                if (ImGui::BeginMenu("GPS/RTK")) {
                    if (ImGui::MenuItem("ON / Auto (NMEA / Dual-RTK)", nullptr, tog.gnss_mode == avscan::desktop::SensorSelectionMode::AUTO)) {
                        controller.setGnssSelection(avscan::desktop::SensorSelectionMode::AUTO);
                    }
                    if (ImGui::MenuItem("OFF (None)", nullptr, tog.gnss_mode == avscan::desktop::SensorSelectionMode::DISABLED_NONE)) {
                        controller.setGnssSelection(avscan::desktop::SensorSelectionMode::DISABLED_NONE);
                    }
                    auto g_list = controller.extraGnssConfigs();
                    if (!g_list.empty()) {
                        ImGui::Separator();
                        for (size_t gi = 0; gi < g_list.size(); ++gi) {
                            auto gc = g_list[gi];
                            std::string gl = gc.id + " (" + gc.serial_port + ")";
                            if (ImGui::MenuItem(gl.c_str(), nullptr, gc.enabled)) {
                                gc.enabled = !gc.enabled;
                                controller.updateExtraGnssConfig(gi, gc);
                            }
                        }
                    }
                    ImGui::Separator();
                    if (ImGui::MenuItem("Configure Extra RTK/Serial Ports...")) {
                        show_multi_rig_window = true;
                    }
                    ImGui::EndMenu();
                }
            }

            if (ImGui::BeginMenu("Rig Profile")) {
                const auto profiles = avscan::core::DeviceProfileRegistry::instance().profilesForPlatform(
                    avscan::core::DeviceTargetPlatform::DESKTOP_GENERIC);
                std::string cur_id = controller.activeDeviceProfileId();
                ImGui::TextDisabled("AV ScanAR Rigs & Desktop Host");
                ImGui::Separator();
                for (const auto& p : profiles) {
                    bool sel = (p.profile_id == cur_id);
                    if (ImGui::MenuItem(p.display_name.c_str(), nullptr, sel)) {
                        controller.setHostPlatform(p.profile_id);
                    }
                }
                ImGui::EndMenu();
            }

            char glass_lbl[32];
            std::snprintf(glass_lbl, sizeof(glass_lbl), "Glass %d%%", glass_opacity_pct);
            if (ImGui::Button(glass_lbl)) {
                if (glass_opacity_pct == 0) glass_opacity_pct = 12;
                else if (glass_opacity_pct == 12) glass_opacity_pct = 25;
                else if (glass_opacity_pct == 25) glass_opacity_pct = 50;
                else if (glass_opacity_pct == 50) glass_opacity_pct = 80;
                else glass_opacity_pct = 0;
                applyAppleGlassImGuiStyle(glass_opacity_pct);
            }
            ImGui::EndMainMenuBar();
        }

        // Stage 0: Branded Apple Glass Splash Screen (Auto-advances into Project Folder Lobby)
        if (in_splash_screen) {
            const double elapsed = glfwGetTime() - splash_start_sec;
            const float progress = static_cast<float>(std::clamp(elapsed / kSplashDurationSec, 0.0, 1.0));
            const float alpha = static_cast<float>(std::clamp(elapsed / 0.35, 0.0, 1.0));

            ImGui::SetNextWindowPos(ImVec2(static_cast<float>(fb_w) * 0.5f, static_cast<float>(fb_h) * 0.5f),
                                    ImGuiCond_Always, ImVec2(0.5f, 0.5f));
            ImGui::SetNextWindowSize(ImVec2(560, 400), ImGuiCond_Always);
            ImGui::PushStyleVar(ImGuiStyleVar_Alpha, alpha);
            ImGui::Begin("##AVScanSplash", nullptr,
                         ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize |
                         ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse);

            const float logo_sz = 148.0f;
            ImGui::SetCursorPosX((560.0f - logo_sz) * 0.5f);
            ImGui::SetCursorPosY(30.0f);
            ImGui::Image((ImTextureID)(uintptr_t)av_logo_tex,
                         ImVec2(logo_sz, logo_sz));

            ImGui::Spacing();
            const char* title = "AV SCAN";
            ImGui::SetWindowFontScale(1.85f);
            ImGui::SetCursorPosX((560.0f - ImGui::CalcTextSize(title).x) * 0.5f);
            ImGui::TextColored(ImVec4(0.90f, 0.79f, 0.51f, 1.0f), "%s", title);
            ImGui::SetWindowFontScale(1.0f);

            const char* sub = "Unified Spatial Capture  |  Powered by AV SLAM";
            ImGui::SetCursorPosX((560.0f - ImGui::CalcTextSize(sub).x) * 0.5f);
            ImGui::TextColored(ImVec4(0.75f, 0.80f, 0.88f, 1.0f), "%s", sub);

            ImGui::Spacing();
            ImGui::Spacing();
            const char* stage_msg = (progress < 0.35f)
                ? "Initializing AV SLAM C++17 Engine..."
                : (progress < 0.70f)
                    ? "Scanning Connected LiDAR, Stereo RGB-D, Camera & RTK Sensors..."
                    : "Ready — Opening Project & C-SLAM Lobby...";
            ImGui::SetCursorPosX((560.0f - ImGui::CalcTextSize(stage_msg).x) * 0.5f);
            ImGui::TextDisabled("%s", stage_msg);

            ImGui::Spacing();
            ImGui::SetCursorPosX(70.0f);
            ImGui::PushStyleColor(ImGuiCol_PlotHistogram, ImVec4(0.90f, 0.79f, 0.51f, 0.95f));
            ImGui::ProgressBar(progress, ImVec2(420.0f, 10.0f), "");
            ImGui::PopStyleColor();

            ImGui::Spacing();
            ImGui::Spacing();
            ImGui::SetCursorPosX((560.0f - 180.0f) * 0.5f);
            if (ImGui::Button("Enter Projects ->", ImVec2(180.0f, 32.0f)) ||
                elapsed >= kSplashDurationSec ||
                glfwGetKey(window, GLFW_KEY_SPACE) == GLFW_PRESS ||
                glfwGetKey(window, GLFW_KEY_ENTER) == GLFW_PRESS) {
                in_splash_screen = false;
            }
            ImGui::End();
            ImGui::PopStyleVar();
        }

        // Stage 1: Project Selection, Scan Naming & Live C-SLAM Join Lobby
        if (!in_splash_screen && in_project_lobby) {
            ImGui::SetNextWindowPos(ImVec2(static_cast<float>(fb_w) * 0.5f, static_cast<float>(fb_h) * 0.5f),
                                    ImGuiCond_Always, ImVec2(0.5f, 0.5f));
            ImGui::SetNextWindowSize(ImVec2(960, 580), ImGuiCond_Always);
            ImGui::Begin("AV Scan — Project & Live C-SLAM Lobby", nullptr,
                         ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove);

            ImGui::Image((ImTextureID)(uintptr_t)av_logo_tex, ImVec2(28, 28));
            ImGui::SameLine();
            ImGui::SetWindowFontScale(1.2f);
            ImGui::TextColored(ImVec4(0.90f, 0.79f, 0.51f, 1.0f), "AV SCAN");
            ImGui::SetWindowFontScale(1.0f);
            ImGui::SameLine();
            ImGui::TextDisabled("  |  Powered by AV SLAM  |  Select Project Folder or Join Live C-SLAM");
            ImGui::Separator();

            ImGui::Columns(2, "LobbyCols", true);
            // Left Column: Local Projects + Scan Setup + Org Cloud Placeholder
            ImGui::TextColored(ImVec4(0.90f, 0.79f, 0.51f, 1.0f), "1. SELECT OR CREATE PROJECT FOLDER");
            ImGui::Spacing();
            ImGui::InputText("New Project", new_proj_name, sizeof(new_proj_name));
            ImGui::InputText("Site / Building", new_proj_site, sizeof(new_proj_site));
            if (ImGui::Button("Create Project Folder", ImVec2(200, 28))) {
                controller.createProject(new_proj_name, new_proj_site, "");
            }
            ImGui::Separator();
            ImGui::Text("Local Projects:");
            ImGui::BeginChild("LocalProjList", ImVec2(0, 150), true);
            for (const auto& pr : controller.listProjects()) {
                bool sel = (pr.id == controller.activeProjectId());
                if (ImGui::Selectable((pr.name + "  (" + std::to_string(pr.scan_count) + " scans)").c_str(), sel)) {
                    controller.openProject(pr.id);
                }
            }
            ImGui::EndChild();

            ImGui::Separator();
            ImGui::TextColored(ImVec4(0.90f, 0.79f, 0.51f, 1.0f), "2. NAME YOUR SCAN");
            ImGui::TextDisabled("Active Project: %s", controller.activeProjectName().c_str());
            ImGui::InputText("Scan Name (blank = auto)", new_scan_name, sizeof(new_scan_name));
            ImGui::InputText("Floor / Level", new_scan_floor, sizeof(new_scan_floor));
            ImGui::Spacing();
            if (ImGui::Button("Enter Scanning Screen ->", ImVec2(240, 38))) {
                if (std::strlen(new_scan_name) > 0) {
                    controller.createAndSelectScan(new_scan_name, new_scan_floor);
                    new_scan_name[0] = '\0';
                }
                cslam_guest_mode = false;
                in_project_lobby = false;
            }
            ImGui::Spacing();
            ImGui::TextDisabled("Company / Org Cloud: Local Mode (Org sync & shared previews ready)");

            // Right Column: Live C-SLAM Sessions (Nearby / Joinable)
            ImGui::NextColumn();
            ImGui::TextColored(ImVec4(0.29f, 0.87f, 0.50f, 1.0f), "LIVE C-SLAM SESSIONS (JOIN AS GUEST / SLAVE)");
            ImGui::TextWrapped("Discover active nearby scans on your site/LAN. Joining sends a request to the Host; once approved, clouds build live on all devices and the final scan is owned by the Host.");
            ImGui::Spacing();
            bool cslam_en = controller.isCslamEnabled();
            if (ImGui::Button(cslam_en ? "Listening for Live Scans (ON)" : "Scan for Live C-SLAM Jobs", ImVec2(240, 30))) {
                controller.setCollaborativeSlamEnabled(!cslam_en);
            }
            ImGui::Separator();
            auto peers = controller.connectedPeers();
            if (peers.empty()) {
                ImGui::TextDisabled("No active C-SLAM hosts broadcasting nearby yet.");
                ImGui::TextDisabled("Or enter a Host IP directly below to request to join:");
            } else {
                for (const auto& p : peers) {
                    ImGui::TextColored(ImVec4(0.29f, 0.87f, 0.50f, 1.0f), "[LIVE] %s (%s)",
                                       p.display_name.c_str(), p.ip_address.c_str());
                    ImGui::SameLine();
                    if (ImGui::Button(("Request Join##" + p.ip_address).c_str())) {
                        controller.connectCollaborativePeerByIp(p.ip_address);
                        cslam_guest_mode = true;
                        cslam_join_status = "Join request sent to Host " + p.ip_address + " (Host-Owned Final Scan)";
                        in_project_lobby = false;
                    }
                }
            }
            ImGui::Separator();
            ImGui::InputText("Host IP", peer_ip_buf, sizeof(peer_ip_buf));
            if (ImGui::Button("Request to Join Host IP ->", ImVec2(220, 32))) {
                controller.connectCollaborativePeerByIp(peer_ip_buf);
                cslam_guest_mode = true;
                cslam_join_status = "Requested join to Host " + std::string(peer_ip_buf) + " (Host-Owned Final Scan)";
                in_project_lobby = false;
            }
            if (!cslam_join_status.empty()) {
                ImGui::TextColored(ImVec4(0.22f, 0.74f, 0.97f, 1.0f), "%s", cslam_join_status.c_str());
            }

            ImGui::Columns(1);
            ImGui::End();
        }

        // Top-Left HUD Status & Metrics Card (shown in Scanner View)
        // Stage 2: Main Scanner Screen (only when past Splash Screen & Project Lobby)
        if (!in_splash_screen && !in_project_lobby) {
        ImGui::SetNextWindowPos(ImVec2(14, 34), ImGuiCond_Always);
        ImGui::SetNextWindowSize(ImVec2(500, 212), ImGuiCond_Always);
        ImGui::Begin("##HudStatus", nullptr, ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove);
        ImGui::TextColored(ImVec4(0.90f, 0.79f, 0.51f, 1.0f), "%s  |  %s (%s)",
                           controller.activeProjectName().c_str(),
                           controller.activeScanName().c_str(),
                           controller.activeScanFloorLevel().c_str());
        const char* rtk_hud = (controller.sensorToggles().gnss_mode == avscan::desktop::SensorSelectionMode::DISABLED_NONE)
            ? "OFF"
            : (agnostic_status.gnss_rtk_locked ? "LOCKED" : "STANDBY");
        ImGui::TextColored(ImVec4(0.22f, 0.74f, 0.97f, 1.0f), "AGNOSTIC MODE: %s  |  RTK: %s",
                           agnostic_status.mode_summary.c_str(), rtk_hud);
        ImGui::Text("PRIMARY: %s", controller.primaryGeometryStatusSummary().c_str());
        ImGui::Text("PTS: %zu  |  LOOPS: %zu  |  LOSS: %.2f%%  |  %.1f ms/sweep",
                    cloud.size(), controller.loopClosureCount(),
                    pkt.msopPacketLossRatio() * 100.0, slam_stats.avg_frame_ms);
        ImGui::Text("CAM: %s (%.1f FPS)", controller.cameraStatusSummary().c_str(), controller.cameraMeasuredFps());
        ImGui::Text("DEPTH: %s", controller.depthStatusSummary().c_str());
        ImGui::Text("IMU: %s", controller.imuStatusSummary().c_str());
        ImGui::TextColored(ImVec4(0.29f, 0.87f, 0.50f, 1.0f), "QUALITY: %.0f%%  |  RMSE: %.3f m  |  DRIFT RISK: %.2f m",
                           qual.overall_quality_score * 100.0, qual.registration_rmse_m, qual.estimated_drift_risk_m);
        ImGui::End();

        // Top-Right 2D Floor Plan Radar Widget
        auto plan = controller.latestFloorPlan();
        ImGui::SetNextWindowPos(ImVec2(static_cast<float>(fb_w) - 244.0f, 34.0f), ImGuiCond_Always);
        ImGui::SetNextWindowSize(ImVec2(230, 230), ImGuiCond_Always);
        ImGui::Begin("2D Floor Plan Radar", nullptr, ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse);
        ImDrawList* dl = ImGui::GetWindowDrawList();
        ImVec2 wp = ImGui::GetCursorScreenPos();
        ImVec2 ws = ImGui::GetContentRegionAvail();
        if (plan.width_cells > 0 && plan.height_cells > 0 && !plan.occupancy_cells.empty()) {
            float sx = ws.x / static_cast<float>(plan.width_cells);
            float sy = ws.y / static_cast<float>(plan.height_cells);
            float cs = std::min(sx, sy);
            for (int y = 0; y < plan.height_cells; ++y) {
                for (int x = 0; x < plan.width_cells; ++x) {
                    uint8_t v = plan.occupancy_cells[static_cast<size_t>(y * plan.width_cells + x)];
                    if (v < 2) continue;
                    ImVec2 p0(wp.x + x * cs, wp.y + (plan.height_cells - 1 - y) * cs);
                    dl->AddRectFilled(p0, ImVec2(p0.x + std::max(1.5f, cs), p0.y + std::max(1.5f, cs)),
                                      IM_COL32(229, 201, 131, 240));
                }
            }
        } else {
            ImGui::TextDisabled("Waiting for LiDAR sweeps...");
        }
        ImGui::End();

        // Bottom Controls Bar
        ImGui::SetNextWindowPos(ImVec2(14, static_cast<float>(fb_h) - 108.0f), ImGuiCond_Always);
        ImGui::SetNextWindowSize(ImVec2(static_cast<float>(fb_w) - 28.0f, 94.0f), ImGuiCond_Always);
        ImGui::Begin("##BottomBar", nullptr, ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove);

        int mode_idx = (controller.acquisitionMode() == avscan::desktop::DesktopAcquisitionMode::TERRESTRIAL_STATION) ? 1 : 0;
        if (ImGui::RadioButton("Mobile SLAM", mode_idx == 0)) {
            controller.setAcquisitionMode(avscan::desktop::DesktopAcquisitionMode::MOBILE_SLAM);
        }
        ImGui::SameLine();
        if (ImGui::RadioButton("Terrestrial Station (6x60 deg)", mode_idx == 1)) {
            controller.setAcquisitionMode(avscan::desktop::DesktopAcquisitionMode::TERRESTRIAL_STATION);
        }
        ImGui::SameLine(0, 24);
        ImGui::RadioButton("RGB", &color_mode, 0); ImGui::SameLine();
        ImGui::RadioButton("Reflectivity", &color_mode, 1); ImGui::SameLine();
        ImGui::RadioButton("Elevation Z", &color_mode, 2); ImGui::SameLine(0, 20);
        ImGui::SetNextItemWidth(100);
        ImGui::SliderFloat("Pt Size", &point_size, 1.0f, 8.0f, "%.1f");

        ImGui::Separator();
        if (controller.acquisitionMode() == avscan::desktop::DesktopAcquisitionMode::TERRESTRIAL_STATION) {
            if (!controller.isTerrestrialActive()) {
                if (ImGui::Button("New Terrestrial Station", ImVec2(200, 34))) {
                    controller.startTerrestrialStation(60.0, false);
                }
            } else {
                char step_lbl[64];
                std::snprintf(step_lbl, sizeof(step_lbl), "Next Stop %u/6 (%.0f%%)",
                              controller.currentTerrestrialStopIndex() + 1,
                              controller.terrestrialAccumulationProgress() * 100.0);
                if (ImGui::Button(step_lbl, ImVec2(200, 34))) controller.advanceToNextTerrestrialStop();
                ImGui::SameLine();
                if (ImGui::Button("Repeat Stop", ImVec2(120, 34))) controller.repeatCurrentTerrestrialStop();
                ImGui::SameLine();
                if (ImGui::Button("Finish Station", ImVec2(150, 34))) controller.finalizeAndSaveTerrestrialStation();
            }
        } else {
            if (!controller.isScanning()) {
                if (ImGui::Button("Start Scan", ImVec2(160, 34))) controller.startScanning();
            } else {
                if (ImGui::Button("Stop Scan", ImVec2(160, 34))) controller.stopScanning();
                ImGui::SameLine();
                if (!controller.isTerrestrialActive()) {
                    if (ImGui::Button("Flash 60 deg Station", ImVec2(170, 34))) {
                        controller.startTerrestrialStation(60.0, true);
                    }
                } else {
                    if (ImGui::Button("Step Flash Stop", ImVec2(140, 34))) controller.advanceToNextTerrestrialStop();
                    ImGui::SameLine();
                    if (ImGui::Button("Finish Flash", ImVec2(120, 34))) controller.finalizeAndSaveTerrestrialStation();
                }
            }
        }
        ImGui::SameLine();
        {
            const char* density_items[] = { "5 mm Revit High", "8 mm Balanced", "15 mm Fast" };
            const int cur_mm = controller.exportVoxelSizeMm();
            int d_idx = (cur_mm <= 6) ? 0 : ((cur_mm <= 10) ? 1 : 2);
            ImGui::SetNextItemWidth(145);
            if (ImGui::Combo("##ExportDensity", &d_idx, density_items, 3)) {
                controller.setExportVoxelSizeMm(d_idx == 0 ? 5 : (d_idx == 1 ? 8 : 15));
            }
        }
        ImGui::SameLine();
        if (ImGui::Button("Save & Global Refine", ImVec2(190, 34))) {
            controller.saveAndRefineSession();
            auto cs = controller.lastCleanupStats();
            auto gr = controller.lastGlobalRefinementReport();
            char sbuf[192];
            std::snprintf(sbuf, sizeof(sbuf),
                          "Saved %.2fM pts @ %.0fmm | Loops:%zu (+%zu) | IMU Repaired:%zu | Fix:%.2fm",
                          static_cast<double>(cs.final_output_points) / 1e6,
                          cs.final_voxel_size_m * 1000.0,
                          gr.total_active_loops, gr.new_loops_added,
                          gr.odometry_edges_repaired, gr.max_pose_correction_m);
            export_status = sbuf;
        }
        ImGui::SameLine();
        if (ImGui::Button("Export PLY / E57 / Bundle", ImVec2(200, 34))) {
            show_export_modal = true;
        }
        if (!export_status.empty()) {
            ImGui::SameLine();
            ImGui::TextColored(ImVec4(0.29f, 0.87f, 0.50f, 1.0f), "%s", export_status.c_str());
        }
        ImGui::End();
        }  // end if (!in_project_lobby)

        // Projects & Scan Manager Window
        if (show_projects_modal) {
            ImGui::Begin("Project & Scan Manager", &show_projects_modal, ImGuiWindowFlags_AlwaysAutoResize);
            ImGui::Text("New Project:");
            ImGui::InputText("Project Name", new_proj_name, sizeof(new_proj_name));
            ImGui::InputText("Site / Building", new_proj_site, sizeof(new_proj_site));
            if (ImGui::Button("Create Project")) {
                controller.createProject(new_proj_name, new_proj_site, "");
            }
            ImGui::Separator();
            ImGui::Text("New Scan in %s:", controller.activeProjectName().c_str());
            ImGui::InputText("Scan Name", new_scan_name, sizeof(new_scan_name));
            ImGui::InputText("Floor / Level", new_scan_floor, sizeof(new_scan_floor));
            if (ImGui::Button("Create & Open Scan")) {
                controller.createAndSelectScan(new_scan_name, new_scan_floor);
            }
            ImGui::Separator();
            ImGui::Text("Existing Projects:");
            for (const auto& pr : controller.listProjects()) {
                if (ImGui::Selectable((pr.name + " (" + std::to_string(pr.scan_count) + " scans)").c_str(),
                                      pr.id == controller.activeProjectId())) {
                    controller.openProject(pr.id);
                }
            }
            ImGui::Separator();
            if (ImGui::Button("Auto-Merge All Scans in Project (12-Yaw GICP)", ImVec2(320, 30))) {
                std::string scans_dir = (std::filesystem::path(controller.activeScanDir()).parent_path()).string();
                std::string out_ply = (std::filesystem::path(scans_dir) / "merged_project.ply").string();
                std::string msum;
                controller.mergeOverlappingScansInDirectory(scans_dir, out_ply, msum);
                export_status = msum;
            }
            ImGui::End();
        }

        // Collaborative SLAM (C-SLAM) Connect Window
        if (show_cslam_window) {
            ImGui::Begin("Collaborative SLAM (C-SLAM) — Multi-Device", &show_cslam_window, ImGuiWindowFlags_AlwaysAutoResize);
            ImGui::Text("Protocol: AVCS v1 (UDP 48765 / TCP 48766)");
            ImGui::TextDisabled("Compatible: AV SLAM (iOS/Win/Linux) · AV Scan iOS · AV Scanar · AV Scan");
            bool en = controller.isCslamEnabled();
            if (ImGui::Button(en ? "Disconnect C-SLAM" : "Enable C-SLAM (Wi-Fi LAN)")) {
                controller.setCollaborativeSlamEnabled(!en);
            }
            ImGui::SameLine();
            if (ImGui::Button("Sync Shared Origin")) {
                controller.syncSharedOriginWithPeers();
            }
            ImGui::InputText("Peer IP (iPad / Jetson / PC)", peer_ip_buf, sizeof(peer_ip_buf));
            ImGui::SameLine();
            if (ImGui::Button("Connect IP")) {
                controller.connectCollaborativePeerByIp(peer_ip_buf);
            }
            ImGui::Separator();
            auto peers = controller.connectedPeers();
            ImGui::Text("Discovered Peers (%zu):", peers.size());
            for (const auto& p : peers) {
                ImGui::BulletText("%s [%s | %s] %s — %s (%u KFs)",
                                  p.display_name.c_str(),
                                  avscan::cslam::CollaborativeSlamEngine::platformToString(p.platform).c_str(),
                                  avscan::cslam::CollaborativeSlamEngine::appToString(p.app).c_str(),
                                  p.ip_address.c_str(),
                                  p.aligned ? "ALIGNED" : "SYNCING",
                                  p.keyframe_count);
            }
            ImGui::End();
        }

        // Multi-Sensor Network & Diagnostics Window (Hardware-Agnostic: LiDAR 1..N, IMUs, Cameras, RTK)
        if (show_airy_window) {
            ImGui::Begin("Sensor Network & Diagnostics", &show_airy_window, ImGuiWindowFlags_AlwaysAutoResize);
            ImGui::TextColored(ImVec4(0.90f, 0.79f, 0.51f, 1.0f), "Host Device: %s", controller.activeHostPlatformName().c_str());
            ImGui::InputText("LiDAR 1 IP", airy_ip_buf, sizeof(airy_ip_buf));
            ImGui::InputText("Host Ethernet IP", host_ip_buf, sizeof(host_ip_buf));
            if (ImGui::Button("Run Multi-Sensor Network Probe")) {
                auto cfg = controller.currentNetworkConfig();
                cfg.sensor_ip = airy_ip_buf;
                cfg.host_expected_ip = host_ip_buf;
                controller.updateNetworkConfig(cfg);
                last_diag = controller.runAiryDiagnostics();
            }
            ImGui::Separator();
            ImGui::Text("Adapter: %s | HTTP: %s (%.1f ms) | DIFOP: %s",
                        last_diag.adapter_detected ? "ONLINE" : "OFFLINE",
                        last_diag.http_reachable ? "OK" : "NO",
                        last_diag.probe_latency_ms,
                        last_diag.difop_received ? "ACTIVE" : "WAITING");
            auto l1_cfg = controller.currentNetworkConfig();
            ImGui::Text("[LiDAR 1] %s (%s) %s | MSOP %u / DIFOP %u / IMU %u",
                        controller.lidar1Transport().c_str(), controller.lidar1Model().c_str(),
                        l1_cfg.sensor_ip.c_str(), l1_cfg.msop_port, l1_cfg.difop_port, l1_cfg.imu_port);
            ImGui::Text("  MSOP: %llu | DIFOP: %llu | IMU: %llu",
                        static_cast<unsigned long long>(pkt.msop_packets_valid),
                        static_cast<unsigned long long>(pkt.difop_packets_valid),
                        static_cast<unsigned long long>(pkt.imu_packets_valid));
            for (const auto& ex : controller.extraLidarConfigs()) {
                ImGui::Text("[%s] %s | %s (%s) %s | MSOP %u / DIFOP %u / IMU %u | Frms: %llu",
                            ex.id.c_str(), ex.enabled ? "ON" : "OFF",
                            ex.transport.c_str(), ex.model.c_str(), ex.sensor_ip.c_str(),
                            ex.msop_port, ex.difop_port, ex.imu_port,
                            static_cast<unsigned long long>(controller.extraLidarFrameCount(ex.id)));
            }
            ImGui::End();
        }

        // Calibration Window
        if (show_calib_window) {
            ImGui::Begin("Camera-LiDAR Extrinsic Calibration", &show_calib_window, ImGuiWindowFlags_AlwaysAutoResize);
            auto prof = controller.currentCalibrationProfile();
            auto rpy = prof.T_cam_lidar.so3.unit_quaternion().toEulerRollPitchYaw();
            ImGui::Text("Active Rig: %s", controller.activeDeviceProfileDisplayName().c_str());
            ImGui::Text("Profile ID: %s (%s)", prof.profile_id.c_str(), prof.verified ? "VERIFIED" : "SEED");
            ImGui::Text("Translation (m): [%.4f, %.4f, %.4f]", prof.T_cam_lidar.t.x, prof.T_cam_lidar.t.y, prof.T_cam_lidar.t.z);
            ImGui::Text("Euler RPY (deg): [%.2f, %.2f, %.2f]",
                        rpy.x * avscan::math::kRadToDeg,
                        rpy.y * avscan::math::kRadToDeg,
                        rpy.z * avscan::math::kRadToDeg);
            const auto dev_prof = avscan::core::DeviceProfileRegistry::instance().activeProfile();
            if (dev_prof.has_dual_rtk) {
                ImGui::Separator();
                ImGui::TextColored(ImVec4(0.90f, 0.79f, 0.51f, 1.0f),
                                   "Dual RTK (%s | UDP :%u | %s)",
                                   dev_prof.rtk_imu_model.c_str(),
                                   dev_prof.default_rtk_udp_port,
                                   dev_prof.rtk_extrinsics_verified ? "AUDITED" : "CAD");
                ImGui::Text("T_rtk_imu_lidar t (m): [%.4f, %.4f, %.4f]",
                            dev_prof.T_rtk_imu_lidar.t.x,
                            dev_prof.T_rtk_imu_lidar.t.y,
                            dev_prof.T_rtk_imu_lidar.t.z);
                ImGui::Text("T_cam_rtk_imu   t (m): [%.4f, %.4f, %.4f]",
                            dev_prof.T_cam_rtk_imu.t.x,
                            dev_prof.T_cam_rtk_imu.t.y,
                            dev_prof.T_cam_rtk_imu.t.z);
            }
            ImGui::End();
        }

        // Hardware Auto-Detector, Online Capability Lookup & SDK Provisioner Window
        if (show_hardware_window) {
            ImGui::Begin("Hardware Auto-Detector & SDK Manager", &show_hardware_window, ImGuiWindowFlags_AlwaysAutoResize);
            bool is_online = controller.isHardwareManagerOnline();
            if (is_online) {
                ImGui::TextColored(ImVec4(0.29f, 0.87f, 0.50f, 1.0f), "Network: ONLINE — Capability lookup & SDK auto-install available");
            } else {
                ImGui::TextColored(ImVec4(0.98f, 0.75f, 0.25f, 1.0f),
                                   "Network: OFFLINE — Running plug-and-play fallback. Go online to optimize new devices.");
            }
            if (ImGui::Button("Refresh Connected Hardware")) {
                controller.refreshDetectedHardware();
            }
            ImGui::SameLine();
            ImGui::TextDisabled("Status: %s", controller.hardwareProvisioningStatus().c_str());
            ImGui::Separator();

            auto hw_list = controller.detectedHardwareDevices();
            if (hw_list.empty()) {
                ImGui::TextDisabled("No external sensors detected yet. Plug in a LiDAR, Depth Camera, or Webcam and click Refresh.");
            }
            for (size_t i = 0; i < hw_list.size(); ++i) {
                const auto& d = hw_list[i];
                ImGui::PushID(static_cast<int>(i));
                ImGui::TextColored(ImVec4(0.90f, 0.79f, 0.51f, 1.0f), "[%s] %s  (%s)",
                                   avscan::sensors::HardwareRegistry::busToString(d.fingerprint.bus).c_str(),
                                   d.matched_registry ? d.registry_entry.display_name.c_str() : d.fingerprint.friendly_name.c_str(),
                                   d.fingerprint.vid_pid.c_str());
                if (d.matched_registry) {
                    ImGui::BulletText("Capabilities: %s",
                                      avscan::slam::SensorAgnosticSlamEngine::describeChannelMask(d.registry_entry.capabilities).c_str());
                }
                ImVec4 st_col = (d.state == avscan::sensors::HardwareOptimizationState::OPTIMIZED_NATIVE)
                    ? ImVec4(0.29f, 0.87f, 0.50f, 1.0f)
                    : ImVec4(0.98f, 0.75f, 0.25f, 1.0f);
                ImGui::TextColored(st_col, "  %s", d.status_message.c_str());

                bool busy = controller.isHardwareProvisioningBusy();
                if (d.state == avscan::sensors::HardwareOptimizationState::PLUG_AND_PLAY_BASIC && is_online && !busy) {
                    if (ImGui::Button(("Optimize: Download & Install " + d.registry_entry.sdk_name).c_str())) {
                        controller.installHardwareSdk(d.registry_entry.device_id);
                    }
                } else if (d.state == avscan::sensors::HardwareOptimizationState::UNKNOWN_NEEDS_LOOKUP && is_online && !busy) {
                    if (ImGui::Button("Look Up Device Online & Create Profile")) {
                        controller.lookupUnknownHardwareOnline(d.fingerprint.vid_pid, d.fingerprint.friendly_name);
                    }
                }
                ImGui::Separator();
                ImGui::PopID();
            }
            ImGui::End();
        }

        // Survey Control Points (GCPs & Multi-Scan Tie Points) Window
        if (show_gcp_window) {
            ImGui::Begin("Survey Control Points (GCPs & Multi-Scan Tie Points)", &show_gcp_window, ImGuiWindowFlags_AlwaysAutoResize);
            ImGui::TextWrapped("Stake survey markers automatically or in post (Shift+Click any target in 3D). "
                               "Add Civil (E,N,Z) to georeference, OR use matching Unique IDs alone to align multiple scans.");
            ImGui::Spacing();
            if (ImGui::Button("Auto-Detect Targets")) {
                size_t n = controller.autoDetectControlPoints();
                gcp_status = "Auto-detected " + std::to_string(n) + " planar target candidate(s) — verify below.";
            }
            ImGui::SameLine();
            if (ImGui::Button(gcp_pick_mode ? "Click Target in 3D NOW..." : "Pick Target in 3D (Shift+Click)")) {
                gcp_pick_mode = !gcp_pick_mode;
            }
            ImGui::SameLine();
            if (ImGui::Button("Save control_points.csv")) {
                gcp_status = controller.saveControlPoints() ? "Saved control_points.csv!" : "Save failed.";
            }
            if (!gcp_status.empty()) {
                ImGui::TextColored(ImVec4(0.29f, 0.87f, 0.50f, 1.0f), "%s", gcp_status.c_str());
            }
            ImGui::Separator();

            auto cps = controller.controlPoints();
            for (size_t i = 0; i < cps.size(); ++i) {
                auto cp = cps[i];
                bool changed = false;
                ImGui::PushID(static_cast<int>(i));
                char id_buf[32]{};
                std::strncpy(id_buf, cp.unique_id.c_str(), sizeof(id_buf) - 1);
                ImGui::SetNextItemWidth(90);
                if (ImGui::InputText("ID", id_buf, sizeof(id_buf))) { cp.unique_id = id_buf; changed = true; }
                ImGui::SameLine();
                if (ImGui::Checkbox("Verified", &cp.verified_by_user)) changed = true;
                ImGui::SameLine();
                if (ImGui::Checkbox("Civil Coords", &cp.has_civil_coords)) changed = true;
                ImGui::SameLine();
                ImGui::TextDisabled("Scan:[%.3f, %.3f, %.3f] (%s)",
                                    cp.measured_scan_pos_m.x, cp.measured_scan_pos_m.y, cp.measured_scan_pos_m.z, cp.source.c_str());
                ImGui::SameLine();
                if (ImGui::Button("X")) { controller.removeControlPoint(i); ImGui::PopID(); break; }

                if (cp.has_civil_coords) {
                    double civ[3] = {cp.civil_target_pos_m.x, cp.civil_target_pos_m.y, cp.civil_target_pos_m.z};
                    ImGui::SetNextItemWidth(260);
                    if (ImGui::InputScalarN("Civil E/N/Z (m)", ImGuiDataType_Double, civ, 3, nullptr, nullptr, "%.4f")) {
                        cp.civil_target_pos_m = {civ[0], civ[1], civ[2]};
                        changed = true;
                    }
                    if (cp.residual_error_m > 0.0) {
                        ImGui::SameLine();
                        ImGui::TextColored(ImVec4(0.22f, 0.74f, 0.97f, 1.0f), "Err: %.1f mm", cp.residual_error_m * 1000.0);
                    }
                }
                if (changed) controller.updateControlPoint(i, cp);
                ImGui::PopID();
            }

            ImGui::Separator();
            ImGui::InputText("Civil CSV (id,e,n,z)", gcp_csv_path, sizeof(gcp_csv_path));
            ImGui::SameLine();
            if (ImGui::Button("Import CSV")) {
                size_t m = controller.importCivilControlCsv(gcp_csv_path);
                gcp_status = "Matched " + std::to_string(m) + " control point(s) from CSV.";
            }
            if (ImGui::Button("Align Scan to Civil Coordinates (3+ Verified GCPs)", ImVec2(340, 30))) {
                auto r = controller.alignActiveScanToCivilCoordinates();
                gcp_status = r.message;
            }
            ImGui::Separator();
            ImGui::InputText("Other Scan Dir (Tie IDs)", tie_scan_dir, sizeof(tie_scan_dir));
            ImGui::SameLine();
            if (ImGui::Button("Check Tie-Point Align")) {
                auto r = controller.alignOtherScanByTiePoints(tie_scan_dir);
                gcp_status = r.message;
            }
            ImGui::End();
        }

        // Multi-LiDAR & Multi-Camera Array Manager Window
        if (show_multi_rig_window) {
            ImGui::Begin("Multi-Sensor Rig Array & Smart Optimizer", &show_multi_rig_window, ImGuiWindowFlags_AlwaysAutoResize);
            if (ImGui::Button("Optimize All (Reset to Best Connected)")) {
                auto rec = controller.applySmartSensorOptimization(false);
                optimize_status = rec.summary;
            }
            ImGui::SameLine();
            if (ImGui::Button("Optimize Remaining (Keep Disabled Off)")) {
                auto rec = controller.applySmartSensorOptimization(true);
                optimize_status = rec.summary;
            }
            if (!optimize_status.empty()) {
                ImGui::TextColored(ImVec4(0.29f, 0.87f, 0.50f, 1.0f), "%s", optimize_status.c_str());
            } else {
                auto rec = controller.computeOptimalSensorRecommendation(true);
                ImGui::TextDisabled("%s", rec.summary.c_str());
            }
            ImGui::Separator();
            ImGui::TextColored(ImVec4(0.90f, 0.79f, 0.51f, 1.0f), "LIDAR ARRAY (LiDAR 1, 2, ... · Auto-Detect or Manual Ethernet/USB Ports)");
            ImGui::TextDisabled("Active SLAM Driver: %s", controller.activePrimaryLidarLabel().c_str());
            {
                auto tog_l = controller.sensorToggles();
                bool prim_en = (tog_l.lidar_mode != avscan::desktop::SensorSelectionMode::DISABLED_NONE);
                auto pcfg = controller.currentNetworkConfig();
                bool pch = false;
                if (ImGui::Checkbox("LiDAR 1", &prim_en)) {
                    controller.setLidarSelection(prim_en
                        ? avscan::desktop::SensorSelectionMode::AUTO
                        : avscan::desktop::SensorSelectionMode::DISABLED_NONE);
                }
                ImGui::SameLine();
                const char* tr_items[2] = { "Ethernet", "USB" };
                int tr1 = (controller.lidar1Transport() == "USB") ? 1 : 0;
                ImGui::SetNextItemWidth(78);
                if (ImGui::Combo("##tr1", &tr1, tr_items, 2)) controller.setLidar1Transport(tr_items[tr1]);
                ImGui::SameLine();
                const char* mdl_items[6] = { "Auto", "RoboSense Airy", "Livox Mid-360", "Ouster OS0/OS1", "Hesai XT/JT", "Generic LiDAR" };
                int m1 = 0;
                for (int k = 0; k < 6; ++k) if (controller.lidar1Model() == mdl_items[k]) m1 = k;
                ImGui::SetNextItemWidth(115);
                if (ImGui::Combo("##mdl1", &m1, mdl_items, 6)) controller.setLidar1Model(mdl_items[m1]);
                ImGui::SameLine();
                if (ImGui::Button("Auto-Detect##l1")) {
                    optimize_status = controller.autoDetectLidarSlot("lidar_1", controller.lidar1Transport());
                }
                ImGui::SameLine();
                char pip[32]{};
                std::strncpy(pip, pcfg.sensor_ip.c_str(), sizeof(pip) - 1);
                ImGui::SetNextItemWidth(108);
                if (ImGui::InputText("IP##prim", pip, sizeof(pip))) { pcfg.sensor_ip = pip; pch = true; }
                ImGui::SameLine();
                int pmp = pcfg.msop_port, pdp = pcfg.difop_port, pim = pcfg.imu_port;
                ImGui::SetNextItemWidth(58);
                if (ImGui::InputInt("MSOP##prim", &pmp, 0)) { pcfg.msop_port = static_cast<uint16_t>(std::clamp(pmp, 1, 65535)); pch = true; }
                ImGui::SameLine();
                ImGui::SetNextItemWidth(58);
                if (ImGui::InputInt("DIFOP##prim", &pdp, 0)) { pcfg.difop_port = static_cast<uint16_t>(std::clamp(pdp, 1, 65535)); pch = true; }
                ImGui::SameLine();
                ImGui::SetNextItemWidth(58);
                if (ImGui::InputInt("IMU##prim", &pim, 0)) { pcfg.imu_port = static_cast<uint16_t>(std::clamp(pim, 1, 65535)); pch = true; }
                if (pch) controller.updateNetworkConfig(pcfg);
            }
            if (ImGui::Button("+ Add LiDAR")) {
                controller.addExtraLidarConfig();
            }
            ImGui::SameLine();
            if (ImGui::Button("Refresh Connected Sensors")) {
                controller.refreshDetectedHardware();
            }
            auto lids = controller.extraLidarConfigs();
            auto lid_calibs = controller.lidarExtrinsicStatuses();
            for (size_t i = 0; i < lids.size(); ++i) {
                auto cfg = lids[i];
                bool ch = false;
                ImGui::PushID(static_cast<int>(100 + i));
                char ltitle[32];
                std::snprintf(ltitle, sizeof(ltitle), "LiDAR %zu", i + 2);
                if (ImGui::Checkbox(ltitle, &cfg.enabled)) ch = true;
                ImGui::SameLine();
                const char* tr_items[2] = { "Ethernet", "USB" };
                int tr_i = (cfg.transport == "USB") ? 1 : 0;
                ImGui::SetNextItemWidth(78);
                if (ImGui::Combo("##tr", &tr_i, tr_items, 2)) { cfg.transport = tr_items[tr_i]; ch = true; }
                ImGui::SameLine();
                const char* mdl_items[6] = { "Auto", "RoboSense Airy", "Livox Mid-360", "Ouster OS0/OS1", "Hesai XT/JT", "Generic LiDAR" };
                int mdl_i = 0;
                for (int k = 0; k < 6; ++k) if (cfg.model == mdl_items[k]) mdl_i = k;
                ImGui::SetNextItemWidth(115);
                if (ImGui::Combo("##mdl", &mdl_i, mdl_items, 6)) { cfg.model = mdl_items[mdl_i]; ch = true; }
                ImGui::SameLine();
                if (ImGui::Button("Auto-Detect")) {
                    optimize_status = controller.autoDetectLidarSlot(cfg.id, cfg.transport);
                }
                ImGui::SameLine();
                char ip_b[32]{};
                std::strncpy(ip_b, cfg.sensor_ip.c_str(), sizeof(ip_b) - 1);
                ImGui::SetNextItemWidth(108);
                if (ImGui::InputText("IP", ip_b, sizeof(ip_b))) { cfg.sensor_ip = ip_b; ch = true; }
                ImGui::SameLine();
                int mp = cfg.msop_port, dp = cfg.difop_port, imup = cfg.imu_port;
                ImGui::SetNextItemWidth(58);
                if (ImGui::InputInt("MSOP", &mp, 0)) { cfg.msop_port = static_cast<uint16_t>(std::clamp(mp, 1, 65535)); ch = true; }
                ImGui::SameLine();
                ImGui::SetNextItemWidth(58);
                if (ImGui::InputInt("DIFOP", &dp, 0)) { cfg.difop_port = static_cast<uint16_t>(std::clamp(dp, 1, 65535)); ch = true; }
                ImGui::SameLine();
                ImGui::SetNextItemWidth(58);
                if (ImGui::InputInt("IMU", &imup, 0)) { cfg.imu_port = static_cast<uint16_t>(std::clamp(imup, 1, 65535)); ch = true; }
                ImGui::SameLine();
                if (ImGui::Checkbox("Auto-Align", &cfg.auto_calibrate_extrinsic)) ch = true;
                ImGui::SameLine();
                auto cit = lid_calibs.find(cfg.id);
                if (cit != lid_calibs.end() && cit->second.locked) {
                    ImGui::TextColored(ImVec4(0.29f, 0.87f, 0.50f, 1.0f), "LOCKED (%.1fmm)", cit->second.rmse_m * 1000.0);
                    ImGui::SameLine();
                    if (ImGui::Button("Re-Align")) controller.resetLidarAutoCalibration(cfg.id);
                    ImGui::SameLine();
                }
                if (ImGui::Button("Remove")) { controller.removeExtraLidarConfig(i); ImGui::PopID(); break; }

                double tr[3] = {cfg.tx, cfg.ty, cfg.tz};
                double rpy[3] = {cfg.roll_deg, cfg.pitch_deg, cfg.yaw_deg};
                ImGui::SetNextItemWidth(220);
                if (ImGui::InputScalarN("Offset XYZ (m)", ImGuiDataType_Double, tr, 3, nullptr, nullptr, "%.3f")) {
                    cfg.tx = tr[0]; cfg.ty = tr[1]; cfg.tz = tr[2]; ch = true;
                }
                ImGui::SameLine();
                ImGui::SetNextItemWidth(220);
                if (ImGui::InputScalarN("RPY (deg)", ImGuiDataType_Double, rpy, 3, nullptr, nullptr, "%.1f")) {
                    cfg.roll_deg = rpy[0]; cfg.pitch_deg = rpy[1]; cfg.yaw_deg = rpy[2]; ch = true;
                }
                if (ch) controller.updateExtraLidarConfig(i, cfg);
                ImGui::PopID();
            }

            ImGui::Separator();
            ImGui::TextColored(ImVec4(0.90f, 0.79f, 0.51f, 1.0f), "SECONDARY RGB CAMERAS (Multi-Camera 360 Colorization & Pano Stitcher)");
#ifdef _WIN32
            if (ImGui::Button("Fix Multi-Cam USB IDs (Windows Admin)")) {
                const char* ps_args =
                    "-NoProfile -ExecutionPolicy Bypass -Command \""
                    "$k='HKLM:\\SYSTEM\\CurrentControlSet\\Control\\usbflags';"
                    "foreach($v in @('IgnoreHWSerNum32E44802','IgnoreHWSerNum32E40568','IgnoreHWSerNum05A39230','IgnoreHWSerNum05A39331','IgnoreHWSerNum1E4E0102','IgnoreHWSerNum0C456366')){"
                    "New-ItemProperty -Path $k -Name $v -PropertyType Binary -Value ([byte[]](0x01)) -Force | Out-Null}\"";
                ShellExecuteA(nullptr, "runas", "powershell.exe", ps_args, nullptr, SW_HIDE);
                optimize_status = "Applied Windows Multi-Cam USB ID fix — replug USB hub & click Refresh Connected Sensors.";
            }
            ImGui::SameLine();
#endif
            if (ImGui::Button("Capture 360 Photo Pano Now")) {
                std::string pdir = controller.activeScanDir();
                if (!pdir.empty()) {
                    std::filesystem::create_directories(std::filesystem::path(pdir) / "panos");
                    std::string out_p = (std::filesystem::path(pdir) / "panos" / "multicam_360_capture.png").string();
                    double cov = 0.0;
                    if (controller.captureMultiCameraPanoNow(out_p, &cov)) {
                        char pbuf[160];
                        std::snprintf(pbuf, sizeof(pbuf), "Stitched 360 Photo Pano (%.0f%% sphere) -> %s", cov * 100.0, out_p.c_str());
                        optimize_status = pbuf;
                    } else {
                        optimize_status = "Start Scan first so live camera frames are streaming before stitching a 360 Pano.";
                    }
                }
            }
            for (const auto& cname : controller.availableCameraNames()) {
                if (ImGui::Button(("+ Add Cam: " + cname).c_str())) {
                    controller.addExtraCameraConfig(cname);
                }
                ImGui::SameLine();
            }
            ImGui::NewLine();
            static std::string multi_cam_calib_msg;
            if (ImGui::Button("Auto-Detect Multi-Cam Angles (Live Streams)")) {
                multi_cam_calib_msg = controller.autoDetectMultiCameraExtrinsics();
            }
            if (!multi_cam_calib_msg.empty()) {
                ImGui::SameLine();
                ImGui::TextColored(ImVec4(0.29f, 0.87f, 0.50f, 1.0f), "%s", multi_cam_calib_msg.c_str());
            }
            // Show Primary Camera (Cam 1) right at the top of the Multi-Camera rig list alongside Extra Cameras!
            {
                auto pcfg = controller.primaryCameraExtrinsicConfig();
                bool pch = false;
                ImGui::PushID(199);
                ImGui::TextColored(ImVec4(0.45f, 0.82f, 1.0f, 1.0f), "%s: %s",
                                   pcfg.id.c_str(), pcfg.camera_name.empty() ? "Auto Primary" : pcfg.camera_name.c_str());
                double ptr[3] = {pcfg.tx, pcfg.ty, pcfg.tz};
                double prpy[3] = {pcfg.roll_deg, pcfg.pitch_deg, pcfg.yaw_deg};
                ImGui::SetNextItemWidth(220);
                if (ImGui::InputScalarN("Offset XYZ (m)", ImGuiDataType_Double, ptr, 3, nullptr, nullptr, "%.3f")) {
                    pcfg.tx = ptr[0]; pcfg.ty = ptr[1]; pcfg.tz = ptr[2]; pch = true;
                }
                ImGui::SameLine();
                ImGui::SetNextItemWidth(220);
                if (ImGui::InputScalarN("RPY (deg)", ImGuiDataType_Double, prpy, 3, nullptr, nullptr, "%.1f")) {
                    pcfg.roll_deg = prpy[0]; pcfg.pitch_deg = prpy[1]; pcfg.yaw_deg = prpy[2]; pch = true;
                }
                if (pch) controller.setPrimaryCameraExtrinsicConfig(pcfg);
                ImGui::PopID();
            }
            auto cams = controller.extraCameraConfigs();
            for (size_t i = 0; i < cams.size(); ++i) {
                auto cfg = cams[i];
                bool ch = false;
                ImGui::PushID(static_cast<int>(200 + i));
                if (ImGui::Checkbox((cfg.id + ": " + cfg.camera_name).c_str(), &cfg.enabled)) ch = true;
                ImGui::SameLine();
                if (ImGui::Button("Remove")) { controller.removeExtraCameraConfig(i); ImGui::PopID(); break; }
                double tr[3] = {cfg.tx, cfg.ty, cfg.tz};
                double rpy[3] = {cfg.roll_deg, cfg.pitch_deg, cfg.yaw_deg};
                ImGui::SetNextItemWidth(220);
                if (ImGui::InputScalarN("Offset XYZ (m)", ImGuiDataType_Double, tr, 3, nullptr, nullptr, "%.3f")) {
                    cfg.tx = tr[0]; cfg.ty = tr[1]; cfg.tz = tr[2]; ch = true;
                }
                ImGui::SameLine();
                ImGui::SetNextItemWidth(220);
                if (ImGui::InputScalarN("RPY (deg)", ImGuiDataType_Double, rpy, 3, nullptr, nullptr, "%.1f")) {
                    cfg.roll_deg = rpy[0]; cfg.pitch_deg = rpy[1]; cfg.yaw_deg = rpy[2]; ch = true;
                }
                if (ch) controller.updateExtraCameraConfig(i, cfg);
                ImGui::PopID();
            }

            ImGui::Separator();
            ImGui::TextColored(ImVec4(0.90f, 0.79f, 0.51f, 1.0f), "MULTI-RTK & EXTERNAL IMU RECEIVERS (uINS-3 / IMX-5 · USB-Serial OR Ethernet UDP/TCP)");
            if (ImGui::Button("+ Add Inertial Sense / RTK Receiver")) {
                controller.addExtraGnssConfig();
            }
            auto gnss_list = controller.extraGnssConfigs();
            for (size_t i = 0; i < gnss_list.size(); ++i) {
                auto cfg = gnss_list[i];
                bool ch = false;
                ImGui::PushID(static_cast<int>(300 + i));
                if (ImGui::Checkbox(cfg.id.c_str(), &cfg.enabled)) ch = true;
                ImGui::SameLine();
                char pb[32]{};
                std::strncpy(pb, cfg.serial_port.c_str(), sizeof(pb) - 1);
                ImGui::SetNextItemWidth(75);
                if (ImGui::InputText("COM/tty", pb, sizeof(pb))) { cfg.serial_port = pb; ch = true; }
                ImGui::SameLine();
                int uport = static_cast<int>(cfg.udp_port);
                ImGui::SetNextItemWidth(65);
                if (ImGui::InputInt("UDP", &uport, 0)) { cfg.udp_port = static_cast<uint16_t>(std::clamp(uport, 0, 65535)); ch = true; }
                ImGui::SameLine();
                const char* rigs[3] = { "primary", "lidar_1", "lidar_2" };
                int rigIdx = (cfg.parent_rig_id == "lidar_1") ? 1 : ((cfg.parent_rig_id == "lidar_2") ? 2 : 0);
                ImGui::SetNextItemWidth(80);
                if (ImGui::Combo("Rig", &rigIdx, rigs, 3)) { cfg.parent_rig_id = rigs[rigIdx]; ch = true; }
                ImGui::SameLine();
                if (ImGui::Checkbox("IMU", &cfg.use_for_imu)) ch = true;
                ImGui::SameLine();
                if (ImGui::Checkbox("RTK", &cfg.use_for_rtk)) ch = true;
                ImGui::SameLine();
                if (ImGui::Button("Remove")) { controller.removeExtraGnssConfig(i); ImGui::PopID(); break; }
                if (ch) controller.updateExtraGnssConfig(i, cfg);
                ImGui::PopID();
            }
            ImGui::End();
        }

        // Account, Sign-In & Commercial License Window
        if (show_account_window) {
            ImGui::Begin("AV Scan Account & License", &show_account_window, ImGuiWindowFlags_AlwaysAutoResize);
            auto lease = avscan::licensing::LicenseManager::instance().currentLease();
            ImGui::TextColored(ImVec4(0.90f, 0.79f, 0.51f, 1.0f), "CURRENT PLAN: %s", controller.licenseBadgeLabel().c_str());
            ImGui::TextDisabled("%s", controller.licenseStatusSummary().c_str());
            ImGui::TextDisabled("Host Device ID: %s", avscan::licensing::LicenseManager::instance().hostDeviceId().c_str());
            if (!lease.account_email.empty()) {
                ImGui::Text("Signed in: %s (%s)", lease.account_email.c_str(), lease.auth_provider.c_str());
            }
            std::string notice = controller.lastLicenseNotice();
            if (!notice.empty()) {
                ImGui::Separator();
                ImGui::TextColored(ImVec4(0.98f, 0.75f, 0.25f, 1.0f), "%s", notice.c_str());
            }

            ImGui::Separator();
            ImGui::TextColored(ImVec4(0.90f, 0.79f, 0.51f, 1.0f), "SIGN IN / SIGN UP (Supabase Auth)");
            auto openAuthUrl = [](const char* provider) {
                std::string url = std::string("https://fqrwessipldqmijkkkrc.supabase.co/auth/v1/authorize?provider=") + provider;
#if defined(_WIN32)
                std::string cmd = "start \"\" \"" + url + "\"";
                std::system(cmd.c_str());
#elif defined(__linux__)
                std::string cmd = "xdg-open \"" + url + "\" >/dev/null 2>&1 &";
                std::system(cmd.c_str());
#endif
            };
            if (ImGui::Button("Sign in with Google", ImVec2(170, 28))) {
                openAuthUrl("google");
                license_ui_status = "Opened Google Sign-In in browser. Paste your Product Key below once signed in.";
            }
            ImGui::SameLine();
            if (ImGui::Button("Sign in with Apple", ImVec2(170, 28))) {
                openAuthUrl("apple");
                license_ui_status = "Opened Apple Sign-In in browser. Paste your Product Key below once signed in.";
            }
            ImGui::InputText("Email", auth_email_buf, sizeof(auth_email_buf));
            ImGui::InputText("Password", auth_pass_buf, sizeof(auth_pass_buf), ImGuiInputTextFlags_Password);
            if (ImGui::Button("Sign In / Create Email Account", ImVec2(230, 28))) {
                openAuthUrl("email");
                license_ui_status = "Opened Email Sign-In / Sign-Up in browser.";
            }

            ImGui::Separator();
            ImGui::TextColored(ImVec4(0.90f, 0.79f, 0.51f, 1.0f), "PRODUCT KEY / PARTNER COMP GRANT");
            ImGui::InputText("Key (AVSC-... or AVCOMP-...)", license_key_buf, sizeof(license_key_buf));
            if (ImGui::Button("Activate License Key", ImVec2(200, 30))) {
                std::string msg;
                controller.activateLicenseKey(license_key_buf, auth_email_buf, "product_key", msg);
                license_ui_status = msg;
            }
            ImGui::SameLine();
            if (ImGui::Button("Sign Out (Revert to Free)", ImVec2(190, 30))) {
                controller.signOutLicense();
                license_ui_status = "Signed out — reverted to AV Scan Free (native built-in sensors).";
            }
            if (ImGui::Button("Export Diagnostic Report (Support)", ImVec2(240, 28))) {
                std::string dpath = controller.exportDiagnosticReport();
                license_ui_status = dpath.empty() ? "Failed to export diagnostics." : ("Saved: " + dpath);
            }
            if (!license_ui_status.empty()) {
                ImGui::Spacing();
                ImGui::TextColored(ImVec4(0.29f, 0.87f, 0.50f, 1.0f), "%s", license_ui_status.c_str());
            }
            ImGui::Separator();
            ImGui::TextDisabled("Free ($0): Native built-in sensors | scanAR Owner ($3K/yr, $1.5K Founders 100) | Universal ($5K/yr)");
            ImGui::TextDisabled("1 active host at a time · 24h offline lease · 3 devices/mo (+1 per extra scanAR; scanHUB exempt)");
            ImGui::End();
        }

        // Export Window
        if (show_export_modal) {
            ImGui::Begin("Export AV Ecosystem Package", &show_export_modal, ImGuiWindowFlags_AlwaysAutoResize);
            std::string dir = controller.activeScanDir();
            ImGui::Text("Output Directory: %s", dir.c_str());
            ImGui::Separator();
            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.16f, 0.48f, 0.30f, 1.0f));
            if (ImGui::Button("Export All (PLY + PCD + E57 + AV Splat + Bundle + 360 Panos)", ImVec2(460, 34))) {
                bool ok = controller.exportAll(dir);
                export_status = ok
                    ? "Exported ALL formats (PLY/PCD/E57 + AV Splat + Bundle + 360 Panos)!"
                    : "Export All completed with warnings.";
            }
            ImGui::PopStyleColor();
            ImGui::Separator();
            if (ImGui::Button("Export AV Splat (Native 3DGS .PLY + .av.json + transforms.json)")) {
                std::string sdir = (std::filesystem::path(dir) / "av_splat").string();
                bool ok = controller.exportAvSplatPackage(sdir);
                export_status = ok ? "Exported AV Splat 3DGS package!" : "AV Splat export failed.";
            }
            if (ImGui::Button("Export AV Spatial Bundle v1.1 + Virtual 360 Panos")) {
                bool ok = controller.exportSpatialBundle(dir);
                export_status = ok ? "Exported Spatial Bundle + Virtual 360 Panos!" : "Bundle export failed.";
            }
            if (ImGui::Button("Export PLY + PCD + E57")) {
                std::string base = controller.activeScanId().empty() ? "avscan_map" : controller.activeScanId();
                bool ok1 = controller.exportPly((std::filesystem::path(dir) / (base + ".ply")).string());
                bool ok2 = controller.exportPcd((std::filesystem::path(dir) / (base + ".pcd")).string());
                bool ok3 = controller.exportE57((std::filesystem::path(dir) / (base + ".e57")).string());
                export_status = (ok1 && ok2 && ok3) ? ("Exported " + base + " (.ply/.pcd/.e57)!") : "Partial export.";
            }
            ImGui::End();
        }

        ImGui::Render();
        ImGui_ImplOpenGL2_RenderDrawData(ImGui::GetDrawData());
        glfwSwapBuffers(window);
    }

    if (av_logo_tex != 0) glDeleteTextures(1, &av_logo_tex);
    ImGui_ImplOpenGL2_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();
    glfwDestroyWindow(window);
    glfwTerminate();
    return 0;
}
