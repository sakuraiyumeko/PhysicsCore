#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include "base_api.h"
#define MAX_PLUGINS 32
typedef struct
{
    HMODULE dll;
    PluginDescriptor *desc;
    bool active;
} LoadedPlugin;
static LoadedPlugin g_plugins[MAX_PLUGINS];
static int g_plugin_count = 0;
static int g_active_order[MAX_PLUGINS];
static int g_active_count = 0;
static BaseHost g_host;
static void host_log(const char *tag, const char *msg)
{
    printf("[%s] %s\n", tag, msg);
}
static bool is_parent_active(const char *parent_name)
{
    if (!parent_name || strcmp(parent_name, "base") == 0)
        return true;
    for (int i = 0; i < g_plugin_count; ++i)
    {
        if (g_plugins[i].active && strcmp(g_plugins[i].desc->name, parent_name) == 0)
        {
            return true;
        }
    }
    return false;
}
static void unload_all_plugins(BaseHost *host)
{
    for (int k = g_active_count - 1; k >= 0; --k)
    {
        int idx = g_active_order[k];
        if (g_plugins[idx].active && g_plugins[idx].desc->on_unload)
        {
            g_plugins[idx].desc->on_unload(host);
        }
    }
    for (int i = g_plugin_count - 1; i >= 0; --i)
    {
        if (g_plugins[i].dll)
        {
            FreeLibrary(g_plugins[i].dll);
            g_plugins[i].dll = NULL;
        }
    }
    g_active_count = 0;
    g_plugin_count = 0;
}
static void scan_and_load_plugins(BaseHost *host)
{
    char exe_dir[MAX_PATH];
    GetModuleFileNameA(NULL, exe_dir, MAX_PATH);
    char *last_slash = strrchr(exe_dir, '\\');
    if (last_slash)
        *last_slash = '\0';
    char search_pattern[MAX_PATH];
    snprintf(search_pattern, sizeof(search_pattern), "%s\\plugins\\*.dll", exe_dir);
    WIN32_FIND_DATAA fd;
    HANDLE hFind = FindFirstFileA(search_pattern, &fd);
    if (hFind == INVALID_HANDLE_VALUE)
    {
        host_log("BASE", "No plugin DLLs found in bin/plugins/ directory.");
        return;
    }
    do
    {
        if (g_plugin_count >= MAX_PLUGINS)
            break;
        char path[MAX_PATH];
        snprintf(path, sizeof(path), "%s\\plugins\\\%s", exe_dir, fd.cFileName);
        HMODULE mod = LoadLibraryA(path);
        if (!mod)
            continue;
        GetPluginDescFn fn = (GetPluginDescFn)(void *)GetProcAddress(mod, "get_plugin_descriptor");
        if (!fn)
        {
            FreeLibrary(mod);
            continue;
        }
        g_plugins[g_plugin_count].dll = mod;
        g_plugins[g_plugin_count].desc = fn();
        g_plugins[g_plugin_count].active = false;
        g_plugin_count++;
    } while (FindNextFileA(hFind, &fd));
    FindClose(hFind);
    for (int pass = 0; pass < 4; ++pass)
    {
        for (int i = 0; i < g_plugin_count; ++i)
        {
            if (g_plugins[i].active)
                continue;
            PluginDescriptor *d = g_plugins[i].desc;
            if (is_parent_active(d->parent_name))
            {
                if (d->on_load && d->on_load(host))
                {
                    g_plugins[i].active = true;
                    g_active_order[g_active_count++] = i;
                    char buf[256];
                    snprintf(buf, sizeof(buf), "Activated plugin: [%s] -> parent: (%s)", d->name, d->parent_name);
                    host_log("BASE", buf);
                }
            }
        }
    }
}
int main(void)
{
    SetConsoleOutputCP(65001);
    memset(&g_host, 0, sizeof(BaseHost));
    g_host.log_info = host_log;
    g_host.active_camera_mode = 0;
    host_log("BASE", "Booting microkernel and scanning plugin tree...");
    scan_and_load_plugins(&g_host);
    if (!g_host.pcore || !g_host.renderer)
    {
        host_log("BASE", "Missing core services (requires pcore and renderer), exiting.");
        unload_all_plugins(&g_host);
        return 1;
    }
    LARGE_INTEGER freq, t_prev, t_now;
    QueryPerformanceFrequency(&freq);
    QueryPerformanceCounter(&t_prev);
    bool c_was_down = false;
    while (g_host.renderer->is_window_open())
    {
        QueryPerformanceCounter(&t_now);
        double dt = (double)(t_now.QuadPart - t_prev.QuadPart) / (double)freq.QuadPart;
        t_prev = t_now;
        if (dt > 0.05)
            dt = 0.05;
        bool c_down = g_host.renderer->is_key_pressed('C');
        if (c_down && !c_was_down)
        {
            g_host.active_camera_mode = 1 - g_host.active_camera_mode;
            host_log("BASE", g_host.active_camera_mode == 0 ? "Switched to: world_camera" : "Switched to: object_camera");
        }
        c_was_down = c_down;
        for (int k = 0; k < g_active_count; ++k)
        {
            int idx = g_active_order[k];
            if (g_plugins[idx].active && g_plugins[idx].desc->on_update)
            {
                g_plugins[idx].desc->on_update(&g_host, dt);
            }
        }
        CameraView view = {0};
        if (g_host.player && g_host.player->update_player)
        {
            g_host.player->update_player(dt, &view);
        }
        if (view.valid)
        {
            RenderBodyDesc bodies[128];
            int count = g_host.pcore->get_render_bodies(bodies, 128);
            g_host.renderer->begin_frame(&view);
            g_host.renderer->draw_grid();
            for (int i = 0; i < count; ++i)
            {
                g_host.renderer->draw_body(&bodies[i]);
            }
            g_host.renderer->end_frame();
        }
        Sleep(1);
    }
    unload_all_plugins(&g_host);
    return 0;
}
