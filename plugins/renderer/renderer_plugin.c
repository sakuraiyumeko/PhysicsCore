#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <gl/GL.h>
#include <gl/GLU.h>
#include <math.h>
#include <string.h>
#include "base_api.h"

static HWND g_hwnd = NULL;
static HDC g_hdc = NULL;
static HGLRC g_hrc = NULL;
static bool g_open = false;

/* Keyboard state must be maintained from window messages: in some environments (different input
   queue / injected input) GetAsyncKeyState always returns 0, so polling it gives "keys do nothing at all". */
static bool g_key_down[256];

static LRESULT CALLBACK wnd_proc(HWND hwnd, UINT msg, WPARAM wp, LPARAM lp) {
    if (msg == WM_KEYDOWN || msg == WM_SYSKEYDOWN) {
        if (wp < 256) g_key_down[wp] = true;
        return 0;
    }
    if (msg == WM_KEYUP || msg == WM_SYSKEYUP) {
        if (wp < 256) g_key_down[wp] = false;
        return 0;
    }
    if (msg == WM_KILLFOCUS || msg == WM_ACTIVATEAPP) {
        /* A key held while focus is lost never gets its KEYUP, so clear it actively or it stays stuck down */
        if (msg == WM_KILLFOCUS || wp == 0)
            memset(g_key_down, 0, sizeof(g_key_down));
        return 0;
    }
    return DefWindowProcA(hwnd, msg, wp, lp);
}

static bool r_is_open(void) {
    MSG msg;
    while (PeekMessageA(&msg, NULL, 0, 0, PM_REMOVE)) {
        TranslateMessage(&msg);
        DispatchMessageA(&msg);
    }
    return g_open;
}

static void r_begin_frame(const CameraView* cam) {
    if (!cam || !cam->valid) return;
    RECT rc; GetClientRect(g_hwnd, &rc);
    int w = (rc.right - rc.left > 1) ? (rc.right - rc.left) : 1;
    int h = (rc.bottom - rc.top > 1) ? (rc.bottom - rc.top) : 1;

    glViewport(0, 0, w, h);
    glClearColor(0.11f, 0.13f, 0.17f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    gluPerspective(cam->fov_deg, (double)w / (double)h, 0.1, 200.0);

    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    gluLookAt(cam->eye.x, cam->eye.y, cam->eye.z,
              cam->target.x, cam->target.y, cam->target.z,
              cam->up.x, cam->up.y, cam->up.z);
}

static void r_draw_grid(void) {
    glBegin(GL_LINES);
    for (int i = -15; i <= 15; ++i) {
        glColor3f(i == 0 ? 0.5f : 0.25f, i == 0 ? 0.5f : 0.28f, i == 0 ? 0.6f : 0.33f);
        glVertex3f((float)i, 0.0f, -15.0f); glVertex3f((float)i, 0.0f, 15.0f);
        glVertex3f(-15.0f, 0.0f, (float)i); glVertex3f(15.0f, 0.0f, (float)i);
    }
    glEnd();
}

static void r_draw_body(const RenderBodyDesc* b) {
    enum { COL_R = 0, COL_G = 1, COL_B = 2, MAT_SIZE = 16 };
    glPushMatrix();
    glTranslatef((float)b->pos.x, (float)b->pos.y, (float)b->pos.z);

    double qw = b->rot.w, qx = b->rot.x, qy = b->rot.y, qz = b->rot.z;
    double mat[MAT_SIZE] = {
        1.0 - 2.0 * (qy * qy + qz * qz), 2.0 * (qx * qy + qw * qz),       2.0 * (qx * qz - qw * qy),       0.0,
        2.0 * (qx * qy - qw * qz),       1.0 - 2.0 * (qx * qx + qz * qz), 2.0 * (qy * qz + qw * qx),       0.0,
        2.0 * (qx * qz + qw * qy),       2.0 * (qy * qz - qw * qx),       1.0 - 2.0 * (qx * qx + qy * qy), 0.0,
        0.0,                             0.0,                             0.0,                             1.0
    };
    glMultMatrixd(mat);

    if (b->shape == 0) {
        glColor3f(b->color[COL_R], b->color[COL_G], b->color[COL_B]);
        GLUquadric* q = gluNewQuadric();
        gluQuadricDrawStyle(q, GLU_LINE);
        gluSphere(q, b->half_ext.x, 16, 12);
        gluDeleteQuadric(q);
    } else if (b->shape == 2) {
        float r = (float)b->half_ext.x;
        float h = (float)b->half_ext.y;
        glColor3f(b->color[COL_R], b->color[COL_G], b->color[COL_B]);
        GLUquadric* q = gluNewQuadric();
        gluQuadricDrawStyle(q, GLU_LINE);

        glPushMatrix();
        glTranslatef(0.0f, -h, 0.0f);
        glRotatef(-90.0f, 1.0f, 0.0f, 0.0f);
        gluCylinder(q, r, r, 2.0f * h, 16, 4);
        glPopMatrix();

        glPushMatrix();
        glTranslatef(0.0f, h, 0.0f);
        gluSphere(q, r, 16, 8);
        glPopMatrix();

        glPushMatrix();
        glTranslatef(0.0f, -h, 0.0f);
        gluSphere(q, r, 16, 8);
        glPopMatrix();

        gluDeleteQuadric(q);
    } else if (b->shape == 4 && b->points && b->edge_count > 0) {
        /* Convex hull: draw only edges and vertices, brighter colour so it reads differently from a box */
        glColor3f(b->color[COL_R], b->color[COL_G], b->color[COL_B]);
        glBegin(GL_LINES);
        for (int e = 0; e < b->edge_count; ++e) {
            glVertex3dv(b->points + 3 * b->edges[e * 2 + 0]);
            glVertex3dv(b->points + 3 * b->edges[e * 2 + 1]);
        }
        glEnd();
        glPointSize(4.0f);
        glBegin(GL_POINTS);
        for (int i = 0; i < b->point_count; ++i)
            glVertex3dv(b->points + 3 * i);
        glEnd();
        glPointSize(1.0f);
    } else {
        float hx = (float)b->half_ext.x, hy = (float)b->half_ext.y, hz = (float)b->half_ext.z;
        glColor3f(b->color[COL_R] * 0.75f, b->color[COL_G] * 0.75f, b->color[COL_B] * 0.75f);
        glBegin(GL_QUADS);
        glVertex3f(-hx,-hy, hz); glVertex3f( hx,-hy, hz); glVertex3f( hx, hy, hz); glVertex3f(-hx, hy, hz);
        glVertex3f(-hx,-hy,-hz); glVertex3f(-hx, hy,-hz); glVertex3f( hx, hy,-hz); glVertex3f( hx,-hy,-hz);
        glVertex3f(-hx, hy,-hz); glVertex3f(-hx, hy, hz); glVertex3f( hx, hy, hz); glVertex3f( hx, hy,-hz);
        glVertex3f(-hx,-hy,-hz); glVertex3f( hx,-hy,-hz); glVertex3f( hx,-hy, hz); glVertex3f(-hx,-hy, hz);
        glVertex3f( hx,-hy,-hz); glVertex3f( hx, hy,-hz); glVertex3f( hx, hy, hz); glVertex3f( hx,-hy, hz);
        glVertex3f(-hx,-hy,-hz); glVertex3f(-hx,-hy, hz); glVertex3f(-hx, hy, hz); glVertex3f(-hx, hy,-hz);
        glEnd();

        glColor3f(1.0f, 1.0f, 1.0f);
        glBegin(GL_LINE_LOOP); glVertex3f(-hx,-hy, hz); glVertex3f( hx,-hy, hz); glVertex3f( hx, hy, hz); glVertex3f(-hx, hy, hz); glEnd();
        glBegin(GL_LINE_LOOP); glVertex3f(-hx,-hy,-hz); glVertex3f( hx,-hy,-hz); glVertex3f( hx, hy,-hz); glVertex3f(-hx, hy,-hz); glEnd();
        glBegin(GL_LINES);
        glVertex3f(-hx,-hy, hz); glVertex3f(-hx,-hy,-hz); glVertex3f( hx,-hy, hz); glVertex3f( hx,-hy,-hz);
        glVertex3f( hx, hy, hz); glVertex3f( hx, hy,-hz); glVertex3f(-hx, hy, hz); glVertex3f(-hx, hy,-hz);
        glEnd();
    }
    glPopMatrix();
}

static void r_end_frame(void) { SwapBuffers(g_hdc); }
static bool r_is_key(int vk) {
    if (vk >= 0 && vk < 256 && g_key_down[vk]) return true;
    /* Fall back to polling when the message path fails, either source counting as pressed */
    return (GetAsyncKeyState(vk) & 0x8000) != 0;
}

static RendererService g_r_srv = { r_is_open, r_begin_frame, r_draw_grid, r_draw_body, r_end_frame, r_is_key };

static bool on_load(BaseHost* host) {
    WNDCLASSA wc = {0};
    wc.lpfnWndProc = wnd_proc;
    wc.hInstance = GetModuleHandleA(NULL);
    wc.lpszClassName = "PurePhysGLWnd";
    RegisterClassA(&wc);

    g_hwnd = CreateWindowA("PurePhysGLWnd", "PureMomentum Physics Sandbox (Base + Plugins)",
                           WS_OVERLAPPEDWINDOW | WS_VISIBLE, 120, 80, 1100, 720, NULL, NULL, wc.hInstance, NULL);
    g_hdc = GetDC(g_hwnd);
    PIXELFORMATDESCRIPTOR pfd = { sizeof(pfd), 1, PFD_DRAW_TO_WINDOW | PFD_SUPPORT_OPENGL | PFD_DOUBLEBUFFER,
                                  PFD_TYPE_RGBA, 32, 0,0,0,0,0,0,0,0,0,0,0,0,0, 24, 8, 0, PFD_MAIN_PLANE, 0,0,0,0 };
    SetPixelFormat(g_hdc, ChoosePixelFormat(g_hdc, &pfd), &pfd);
    g_hrc = wglCreateContext(g_hdc);
    wglMakeCurrent(g_hdc, g_hrc);
    glEnable(GL_DEPTH_TEST);

    /* Grab focus at startup, otherwise keys are dead the moment it launches */
    ShowWindow(g_hwnd, SW_SHOW);
    SetForegroundWindow(g_hwnd);
    SetFocus(g_hwnd);

    g_open = true;
    host->renderer = &g_r_srv;
    return true;
}

static void on_unload(BaseHost* host) {
    (void)host;
    wglMakeCurrent(NULL, NULL);
    wglDeleteContext(g_hrc);
    ReleaseDC(g_hwnd, g_hdc);
    DestroyWindow(g_hwnd);
}

static PluginDescriptor g_desc = { "renderer", "base", on_load, NULL, on_unload };
PLUGIN_EXPORT PluginDescriptor* get_plugin_descriptor(void) { return &g_desc; }