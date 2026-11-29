#if !defined(_WIN32)

#include <X11/Xlib.h>
#include <X11/Xutil.h>
#include <X11/XKBlib.h>
#include <X11/keysym.h>
#include <GL/glx.h>
#include <cstdio>
#include <ctime>
#include <unistd.h>
#include "../render/gl33/gl33_backend.hpp"
#include "../render/software/sw_backend.hpp"
#include "app_host.hpp"
#include "benchmark.hpp"

#ifndef GLX_CONTEXT_MAJOR_VERSION_ARB
  #define GLX_CONTEXT_MAJOR_VERSION_ARB     0x2091
  #define GLX_CONTEXT_MINOR_VERSION_ARB     0x2092
  #define GLX_CONTEXT_FLAGS_ARB             0x2094
  #define GLX_CONTEXT_PROFILE_MASK_ARB      0x9126
  #define GLX_CONTEXT_CORE_PROFILE_BIT_ARB  0x00000001
  #define GLX_CONTEXT_COMPATIBILITY_PROFILE_BIT_ARB 0x00000002
#endif

namespace {

f64 now_sec() {
    timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<f64>(ts.tv_sec) + static_cast<f64>(ts.tv_nsec) * 1e-9;
}

// Context creation with an unsupported version raises an X error, which by
// default terminates the process. Trap it while probing.
bool g_x_error = false;
int trap_x_error(Display*, XErrorEvent*) {
    g_x_error = true;
    return 0;
}

typedef GLXContext (*PFN_glXCreateContextAttribsARB)(Display*, GLXFBConfig, GLXContext, Bool, const int*);
typedef void (*PFN_glXSwapIntervalEXT)(Display*, GLXDrawable, int);
typedef int  (*PFN_glXSwapIntervalMESA)(unsigned int);

// Single-sampled window framebuffer: anti-aliasing is done in the renderer's
// offscreen target (per quality preset), and the scaled scene is blitted here.
GLXFBConfig choose_fbconfig(Display* dpy, int screen) {
    int attrs[] = {
        GLX_X_RENDERABLE, True, GLX_DRAWABLE_TYPE, GLX_WINDOW_BIT,
        GLX_RENDER_TYPE, GLX_RGBA_BIT, GLX_X_VISUAL_TYPE, GLX_TRUE_COLOR,
        GLX_RED_SIZE, 8, GLX_GREEN_SIZE, 8, GLX_BLUE_SIZE, 8,
        GLX_DEPTH_SIZE, 24, GLX_DOUBLEBUFFER, True,
        GLX_SAMPLE_BUFFERS, 0, None
    };
    int count = 0;
    GLXFBConfig* list = glXChooseFBConfig(dpy, screen, attrs, &count);
    GLXFBConfig fbc = (list && count > 0) ? list[0] : nullptr;
    if (list) XFree(list);
    return fbc;
}

// Tries an explicit OpenGL 3.3 Core context, then 3.3 Compatibility, then a legacy context.
GLXContext create_gl33_context(Display* dpy, GLXFBConfig fbc) {
    auto create_attribs = reinterpret_cast<PFN_glXCreateContextAttribsARB>(
        glXGetProcAddressARB(reinterpret_cast<const GLubyte*>("glXCreateContextAttribsARB")));

    GLXContext ctx = nullptr;
    int (*old_handler)(Display*, XErrorEvent*) = XSetErrorHandler(trap_x_error);

    if (create_attribs) {
        const int profiles[] = { GLX_CONTEXT_CORE_PROFILE_BIT_ARB, GLX_CONTEXT_COMPATIBILITY_PROFILE_BIT_ARB };
        for (int profile : profiles) {
            int ctx_attrs[] = {
                GLX_CONTEXT_MAJOR_VERSION_ARB, 3,
                GLX_CONTEXT_MINOR_VERSION_ARB, 3,
                GLX_CONTEXT_PROFILE_MASK_ARB, profile,
                None
            };
            g_x_error = false;
            ctx = create_attribs(dpy, fbc, nullptr, True, ctx_attrs);
            XSync(dpy, False);
            if (ctx && !g_x_error) break;
            if (ctx) { glXDestroyContext(dpy, ctx); }
            ctx = nullptr;
        }
    }
    if (!ctx) {
        g_x_error = false;
        ctx = glXCreateNewContext(dpy, fbc, GLX_RGBA_TYPE, nullptr, True);
        XSync(dpy, False);
        if (g_x_error) ctx = nullptr;
    }

    XSetErrorHandler(old_handler);
    return ctx;
}

void set_swap_interval(Display* dpy, GLXDrawable drawable, int interval) {
    auto swap_ext = reinterpret_cast<PFN_glXSwapIntervalEXT>(
        glXGetProcAddressARB(reinterpret_cast<const GLubyte*>("glXSwapIntervalEXT")));
    if (swap_ext) {
        swap_ext(dpy, drawable, interval);
        return;
    }
    auto swap_mesa = reinterpret_cast<PFN_glXSwapIntervalMESA>(
        glXGetProcAddressARB(reinterpret_cast<const GLubyte*>("glXSwapIntervalMESA")));
    if (swap_mesa) swap_mesa(static_cast<unsigned int>(interval));
}

} // namespace

int run_native_windowed(const RunOptions& opts) {
    const i32 width = opts.width;
    const i32 height = opts.height;
    const bool force_sw = opts.force_sw;
    const bool benchmark = opts.benchmark_sec > 0.0f;

    Display* dpy = XOpenDisplay(nullptr);
    if (!dpy) {
        std::fprintf(stderr, "Cannot open X display.\n");
        return 1;
    }

    int screen = DefaultScreen(dpy);
    Window root = RootWindow(dpy, screen);

    // The window must be created with the GL framebuffer config's visual,
    // otherwise glXMakeCurrent fails with BadMatch on many X servers.
    GLXFBConfig fbc = force_sw ? nullptr : choose_fbconfig(dpy, screen);
    XVisualInfo* vi = fbc ? glXGetVisualFromFBConfig(dpy, fbc) : nullptr;

    Visual* visual = vi ? vi->visual : DefaultVisual(dpy, screen);
    int depth = vi ? vi->depth : DefaultDepth(dpy, screen);
    Colormap cmap = XCreateColormap(dpy, root, visual, AllocNone);

    XSetWindowAttributes swa = {};
    swa.colormap = cmap;
    swa.background_pixel = 0;
    swa.border_pixel = 0;
    swa.event_mask = ExposureMask | KeyPressMask | KeyReleaseMask | StructureNotifyMask | FocusChangeMask;

    Window win = XCreateWindow(
        dpy, root, 0, 0,
        static_cast<unsigned int>(width), static_cast<unsigned int>(height), 0,
        depth, InputOutput, visual,
        CWColormap | CWBackPixel | CWBorderPixel | CWEventMask, &swa);

    Atom wm_delete = XInternAtom(dpy, "WM_DELETE_WINDOW", False);
    XSetWMProtocols(dpy, win, &wm_delete, 1);
    XMapWindow(dpy, win);

    // Without this, held keys generate fake KeyRelease/KeyPress pairs
    // (auto-repeat) that can retrigger the G / F toggles.
    XkbSetDetectableAutoRepeat(dpy, True, nullptr);

    GLXContext glc = nullptr;
    GL33Backend gl_backend;
    SwBackend sw_backend;
    IRenderBackend* active_backend = nullptr;

    if (fbc) {
        glc = create_gl33_context(dpy, fbc);
        if (glc && glXMakeCurrent(dpy, win, glc)) {
            set_swap_interval(dpy, win, opts.vsync ? 1 : 0);
            gl_backend.set_quality(opts.quality);
            gl_backend.set_auto_adjust(!benchmark);
            if (gl_backend.init(width, height)) {
                active_backend = &gl_backend;
            }
        }
        if (!active_backend && glc) {
            std::fprintf(stderr, "OpenGL 3.3 unavailable, falling back to CPU renderer.\n");
            glXMakeCurrent(dpy, None, nullptr);
            glXDestroyContext(dpy, glc);
            glc = nullptr;
        }
    }
    if (!active_backend) {
        sw_backend.init(width, height);
        active_backend = &sw_backend;
    }

    XStoreName(dpy, win, active_backend == &gl_backend
                             ? "Flight Simulator (OpenGL 3.3 3D Engine)"
                             : "Flight Simulator (CPU Software Renderer)");

    GC gc = XCreateGC(dpy, win, 0, nullptr);
    AppHost host;
    host.init(active_backend, width, height);

    bool key_w = false, key_s = false, key_up = false, key_down = false;
    bool key_left = false, key_right = false, key_f = false, key_g = false, key_r = false;
    bool running = true;
    f64 prev_t = now_sec();
    BenchmarkPilot pilot;
    BenchmarkRecorder recorder;

    while (running) {
        while (XPending(dpy) > 0) {
            XEvent ev;
            XNextEvent(dpy, &ev);
            if (ev.type == ClientMessage && static_cast<Atom>(ev.xclient.data.l[0]) == wm_delete) {
                running = false;
            } else if (ev.type == ConfigureNotify) {
                host.resize(ev.xconfigure.width, ev.xconfigure.height);
            } else if (ev.type == FocusOut) {
                // Release everything so the aircraft doesn't keep rolling while unfocused
                key_w = key_s = key_up = key_down = key_left = key_right = false;
                key_f = key_g = key_r = false;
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
                if (ks == XK_g || ks == XK_G) key_g = pressed;
                if (ks == XK_r || ks == XK_R) key_r = pressed;
                if (ks == XK_F2 && pressed)
                    host.mutable_debug_flags().show_dirty_rects = !host.mutable_debug_flags().show_dirty_rects;
                if (ks == XK_F3 && pressed)
                    host.mutable_debug_flags().camera_follow = !host.mutable_debug_flags().camera_follow;
                if (ks == XK_F4 && pressed && !benchmark)
                    active_backend->cycle_quality();
            }
        }

        f64 curr_t = now_sec();
        f64 dt = curr_t - prev_t;
        prev_t = curr_t;

        ControlInputs& in = host.mutable_inputs();
        if (benchmark) {
            pilot.update(host.world(), in);
        } else {
            in.throttle_delta = (key_w ? 1.0f : 0.0f) - (key_s ? 1.0f : 0.0f);
            in.pitch_cmd      = (key_down ? 1.0f : 0.0f) - (key_up ? 1.0f : 0.0f);
            in.roll_cmd       = (key_right ? 1.0f : 0.0f) - (key_left ? 1.0f : 0.0f);
            in.toggle_flaps   = key_f;
            in.toggle_gear    = key_g;
            in.reset_flight   = key_r;
        }

        host.tick_frame(dt);

        if (benchmark) {
            recorder.add_frame(dt * 1000.0, host.telemetry(), host.world().sim_time_sec);
            if (host.world().sim_time_sec >= static_cast<f64>(opts.benchmark_sec)) running = false;
        }

        if (active_backend == &gl_backend) {
            glXSwapBuffers(dpy, win);
        } else {
            XImage* img = XCreateImage(
                dpy, visual, static_cast<unsigned int>(depth),
                ZPixmap, 0, reinterpret_cast<char*>(const_cast<u32*>(sw_backend.framebuffer_argb())),
                static_cast<unsigned int>(sw_backend.width()), static_cast<unsigned int>(sw_backend.height()), 32, 0);
            if (img) {
                XPutImage(dpy, win, gc, img, 0, 0, 0, 0,
                          static_cast<unsigned int>(sw_backend.width()), static_cast<unsigned int>(sw_backend.height()));
                img->data = nullptr; // framebuffer is owned by SwBackend
                XDestroyImage(img);
            }
            XFlush(dpy);
            usleep(1000);
        }
    }

    if (benchmark) {
        const bool gl = (active_backend == &gl_backend);
        char qline[128];
        format_quality_line(qline, sizeof(qline), gl ? &gl_backend.settings() : nullptr, opts.quality);
        recorder.print_report(gl ? "OpenGL 3.3" : "CPU software", active_backend->device_name(), qline,
                              width, height, opts.benchmark_sec, opts.vsync);
    }

    if (glc) { glXMakeCurrent(dpy, None, nullptr); glXDestroyContext(dpy, glc); }
    XFreeGC(dpy, gc);
    XDestroyWindow(dpy, win);
    XFreeColormap(dpy, cmap);
    if (vi) XFree(vi);
    XCloseDisplay(dpy);
    return 0;
}

#endif
