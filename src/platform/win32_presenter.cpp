#ifdef _WIN32

#define NOMINMAX
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <GL/gl.h>
#include "../render/gl33/gl33_backend.hpp"
#include "../render/software/sw_backend.hpp"
#include "app_host.hpp"

namespace {

AppHost* g_host = nullptr;
bool g_running = true;

LRESULT CALLBACK wnd_proc(HWND hwnd, UINT msg, WPARAM wp, LPARAM lp) {
    switch (msg) {
        case WM_SIZE:
            if (g_host) g_host->resize(LOWORD(lp), HIWORD(lp));
            return 0;
        case WM_KEYDOWN:
            if (wp == VK_ESCAPE) g_running = false;
            else if (wp == VK_F2 && g_host)
                g_host->mutable_debug_flags().show_dirty_rects = !g_host->mutable_debug_flags().show_dirty_rects;
            else if (wp == VK_F3 && g_host)
                g_host->mutable_debug_flags().camera_follow = !g_host->mutable_debug_flags().camera_follow;
            return 0;
        case WM_CLOSE:
        case WM_DESTROY:
            g_running = false;
            PostQuitMessage(0);
            return 0;
        default:
            return DefWindowProcA(hwnd, msg, wp, lp);
    }
}

void poll_win32_inputs(HWND hwnd, ControlInputs& in) {
    // GetAsyncKeyState reads the global keyboard: ignore it while another window has focus
    if (GetForegroundWindow() != hwnd) {
        in = ControlInputs{};
        return;
    }
    auto key_down = [](int vk) -> bool { return (GetAsyncKeyState(vk) & 0x8000) != 0; };
    in.throttle_delta = (key_down('W') ? 1.0f : 0.0f) - (key_down('S') ? 1.0f : 0.0f);
    in.pitch_cmd      = (key_down(VK_DOWN) ? 1.0f : 0.0f) - (key_down(VK_UP) ? 1.0f : 0.0f);
    in.roll_cmd       = (key_down(VK_RIGHT) ? 1.0f : 0.0f) - (key_down(VK_LEFT) ? 1.0f : 0.0f);
    in.toggle_flaps   = key_down('F');
    in.toggle_gear    = key_down('G');
    in.reset_flight   = key_down('R');
}

} // namespace

int run_native_windowed(i32 width, i32 height, bool force_sw) {
    HINSTANCE hinst = GetModuleHandleA(nullptr);

    WNDCLASSA wc = {};
    wc.style = CS_OWNDC;
    wc.lpfnWndProc = wnd_proc;
    wc.hInstance = hinst;
    wc.hCursor = LoadCursorA(nullptr, IDC_ARROW);
    wc.lpszClassName = "LowSpecSimGLClass";
    RegisterClassA(&wc);

    RECT wr = {0, 0, width, height};
    AdjustWindowRect(&wr, WS_OVERLAPPEDWINDOW, FALSE);

    HWND hwnd = CreateWindowExA(
        0, wc.lpszClassName,
        force_sw ? "Flight Simulator (CPU Software Fallback)" : "Flight Simulator (OpenGL 3.3 3D Engine)",
        WS_OVERLAPPEDWINDOW | WS_VISIBLE,
        CW_USEDEFAULT, CW_USEDEFAULT, wr.right - wr.left, wr.bottom - wr.top,
        nullptr, nullptr, hinst, nullptr);

    HDC hdc = GetDC(hwnd);

    PIXELFORMATDESCRIPTOR pfd = {};
    pfd.nSize = sizeof(pfd);
    pfd.nVersion = 1;
    pfd.dwFlags = PFD_DRAW_TO_WINDOW | PFD_SUPPORT_OPENGL | PFD_DOUBLEBUFFER;
    pfd.iPixelType = PFD_TYPE_RGBA;
    pfd.cColorBits = 32;
    pfd.cDepthBits = 24;
    pfd.cStencilBits = 8;
    pfd.iLayerType = PFD_MAIN_PLANE;

    int pf = ChoosePixelFormat(hdc, &pfd);
    SetPixelFormat(hdc, pf, &pfd);

    HGLRC hglrc = nullptr;
    GL33Backend gl_backend;
    SwBackend sw_backend;
    IRenderBackend* active_backend = nullptr;

    if (!force_sw) {
        hglrc = wglCreateContext(hdc);
        if (hglrc && wglMakeCurrent(hdc, hglrc)) {
            // Enable V-Sync (wglSwapIntervalEXT) for smooth, tear-free frames
            typedef BOOL (WINAPI* PFNWGLSWAPINTERVALEXTPROC)(int);
            auto wglSwapInterval = reinterpret_cast<PFNWGLSWAPINTERVALEXTPROC>(
                reinterpret_cast<void*>(wglGetProcAddress("wglSwapIntervalEXT")));
            if (wglSwapInterval) wglSwapInterval(1);

            if (gl_backend.init(width, height)) {
                active_backend = &gl_backend;
            }
        }
    }

    if (!active_backend) {
        if (hglrc) { wglMakeCurrent(nullptr, nullptr); wglDeleteContext(hglrc); hglrc = nullptr; }
        sw_backend.init(width, height);
        active_backend = &sw_backend;
        SetWindowTextA(hwnd, "Flight Simulator (CPU Software Renderer)");
    }

    AppHost host;
    g_host = &host;
    host.init(active_backend, width, height);

    LARGE_INTEGER freq, prev_t, curr_t;
    QueryPerformanceFrequency(&freq);
    QueryPerformanceCounter(&prev_t);

    while (g_running) {
        MSG msg;
        while (PeekMessageA(&msg, nullptr, 0, 0, PM_REMOVE)) {
            if (msg.message == WM_QUIT) g_running = false;
            TranslateMessage(&msg);
            DispatchMessageA(&msg);
        }
        if (!g_running) break;

        QueryPerformanceCounter(&curr_t);
        f64 dt = static_cast<f64>(curr_t.QuadPart - prev_t.QuadPart) / static_cast<f64>(freq.QuadPart);
        prev_t = curr_t;

        poll_win32_inputs(hwnd, host.mutable_inputs());
        host.tick_frame(dt);

        if (active_backend == &gl_backend) {
            SwapBuffers(hdc);
        } else {
            BITMAPINFO bmi = {};
            bmi.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
            bmi.bmiHeader.biWidth = sw_backend.width();
            bmi.bmiHeader.biHeight = -sw_backend.height();
            bmi.bmiHeader.biPlanes = 1;
            bmi.bmiHeader.biBitCount = 32;
            bmi.bmiHeader.biCompression = BI_RGB;
            SetDIBitsToDevice(hdc, 0, 0, sw_backend.width(), sw_backend.height(),
                              0, 0, 0, sw_backend.height(),
                              sw_backend.framebuffer_argb(), &bmi, DIB_RGB_COLORS);
            Sleep(1);
        }
    }

    if (hglrc) {
        wglMakeCurrent(nullptr, nullptr);
        wglDeleteContext(hglrc);
    }
    ReleaseDC(hwnd, hdc);
    g_host = nullptr;
    return 0;
}

#endif // _WIN32