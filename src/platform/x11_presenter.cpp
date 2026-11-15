#if !defined(_WIN32)

#include <X11/Xlib.h>
#include <X11/Xutil.h>
#include <X11/keysym.h>
#include <GL/glx.h>
#include <ctime>
#include <unistd.h>
#include "../render/gl33/gl33_backend.hpp"
#include "../render/software/sw_backend.hpp"
#include "app_host.hpp"

namespace {
f64 now_sec() {
    timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<f64>(ts.tv_sec) + static_cast<f64>(ts.tv_nsec) * 1e-9;
}
} // namespace

int run_native_windowed(i32 width, i32 height, bool force_sw) {
    Display* dpy = XOpenDisplay(nullptr);
    if (!dpy) return 1;

    int screen = DefaultScreen(dpy);
    int gl_attrs_msaa[] = {
        GLX_RGBA, GLX_DEPTH_SIZE, 24, GLX_DOUBLEBUFFER,
        GLX_SAMPLE_BUFFERS, 1, GLX_SAMPLES, 4, None
    };
    int gl_attrs_basic[] = { GLX_RGBA, GLX_DEPTH_SIZE, 24, GLX_DOUBLEBUFFER, None };

    XVisualInfo* vi = glXChooseVisual(dpy, screen, gl_attrs_msaa);
    if (!vi) {
        vi = glXChooseVisual(dpy, screen, gl_attrs_basic);
    }

    Window win = XCreateSimpleWindow(
        dpy, RootWindow(dpy, screen), 0, 0,
        static_cast<unsigned int>(width), static_cast<unsigned int>(height),
        1, BlackPixel(dpy, screen), BlackPixel(dpy, screen));

    XStoreName(dpy, win, "Flight Simulator (OpenGL 3.3 3D Engine)");
    XSelectInput(dpy, win, ExposureMask | KeyPressMask | KeyReleaseMask | StructureNotifyMask);

    Atom wm_delete = XInternAtom(dpy, "WM_DELETE_WINDOW", False);
    XSetWMProtocols(dpy, win, &wm_delete, 1);
    XMapWindow(dpy, win);

    GLXContext glc = nullptr;
    GL33Backend gl_backend;
    SwBackend sw_backend;
    IRenderBackend* active_backend = nullptr;

    if (!force_sw && vi) {
        glc = glXCreateContext(dpy, vi, nullptr, GL_TRUE);
        if (glc && glXMakeCurrent(dpy, win, glc) && gl_backend.init(width, height)) {
            active_backend = &gl_backend;
        }
    }
    if (!active_backend) {
        sw_backend.init(width, height);
        active_backend = &sw_backend;
    }

    GC gc = XCreateGC(dpy, win, 0, nullptr);
    AppHost host;
    host.init(active_backend, width, height);

    bool key_w = false, key_s = false, key_up = false, key_down = false;
    bool key_left = false, key_right = false, key_f = false, key_r = false;
    bool running = true;
    f64 prev_t = now_sec();

    while (running) {
        while (XPending(dpy) > 0) {
            XEvent ev;
            XNextEvent(dpy, &ev);
            if (ev.type == ClientMessage && static_cast<Atom>(ev.xclient.data.l[0]) == wm_delete) {
                running = false;
            } else if (ev.type == ConfigureNotify) {
                host.resize(ev.xconfigure.width, ev.xconfigure.height);
            } else if (ev.type == KeyPress || ev.type == KeyRelease) {
                bool pressed = (ev.type == KeyPress);
                KeySym ks = XLookupKeysym(&ev.xkey, 0);
                if (ks == XK_Escape && pressed) running = false;
                if (ks == XK_w || ks == XK_W) key_w = pressed;
                if (ks == XK_s || ks == XK_S) key_s = pressed;
                if (ks == XK_Up)    key_up = pressed;
                if (ks == XK_Down)  key_down = pressed;
                if (ks == XK_Left)  key_left = pressed;
                if (ks == XK_Right) key_right = pressed;
                if (ks == XK_f || ks == XK_F) key_f = pressed;
                if (ks == XK_r || ks == XK_R) key_r = pressed;
                if (ks == XK_F2 && pressed)
                    host.mutable_debug_flags().show_dirty_rects = !host.mutable_debug_flags().show_dirty_rects;
                if (ks == XK_F3 && pressed)
                    host.mutable_debug_flags().camera_follow = !host.mutable_debug_flags().camera_follow;
            }
        }

        f64 curr_t = now_sec();
        f64 dt = curr_t - prev_t;
        prev_t = curr_t;

        ControlInputs& in = host.mutable_inputs();
        in.throttle_delta = (key_w ? 1.0f : 0.0f) - (key_s ? 1.0f : 0.0f);
        in.pitch_cmd      = (key_down ? 1.0f : 0.0f) - (key_up ? 1.0f : 0.0f);
        in.roll_cmd       = (key_right ? 1.0f : 0.0f) - (key_left ? 1.0f : 0.0f);
        in.toggle_flaps   = key_f;
        in.reset_flight   = key_r;

        host.tick_frame(dt);

        if (active_backend == &gl_backend) {
            glXSwapBuffers(dpy, win);
        } else {
            XImage* img = XCreateImage(
                dpy, DefaultVisual(dpy, screen), static_cast<unsigned int>(DefaultDepth(dpy, screen)),
                ZPixmap, 0, reinterpret_cast<char*>(const_cast<u32*>(sw_backend.framebuffer_argb())),
                static_cast<unsigned int>(sw_backend.width()), static_cast<unsigned int>(sw_backend.height()), 32, 0);
            XPutImage(dpy, win, gc, img, 0, 0, 0, 0,
                      static_cast<unsigned int>(sw_backend.width()), static_cast<unsigned int>(sw_backend.height()));
            img->data = nullptr;
            XDestroyImage(img);
            XFlush(dpy);
            usleep(1000);
        }
    }

    if (glc) { glXMakeCurrent(dpy, None, nullptr); glXDestroyContext(dpy, glc); }
    XFreeGC(dpy, gc);
    XDestroyWindow(dpy, win);
    XCloseDisplay(dpy);
    return 0;
}

#endif