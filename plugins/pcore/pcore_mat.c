#include "pcore_world.h"
#include <stdio.h>
#include <string.h>
#include <ctype.h>

extern PCoreMaterial g_materials[PCORE_MAX_MATERIALS];
extern int g_material_count;

static char g_surface_keys[PCORE_MAX_MATERIALS][PCORE_MAT_NAME_LEN];
static int g_surface_count = 0;

static int get_or_add_surface_id(const char *surf_key)
{
    for (int i = 0; i < g_surface_count; ++i)
    {
        if (strcmp(g_surface_keys[i], surf_key) == 0)
            return i;
    }
    if (g_surface_count >= PCORE_MAX_MATERIALS)
        return 0;
    int id = g_surface_count++;
    strncpy(g_surface_keys[id], surf_key, PCORE_MAT_NAME_LEN - 1);
    g_surface_keys[id][PCORE_MAT_NAME_LEN - 1] = '\0';
    return id;
}

static char *trim_line(char *s)
{
    while (*s && isspace((unsigned char)*s))
        s++;
    char *hash = strchr(s, '#');
    if (hash)
        *hash = '\0';
    size_t len = strlen(s);
    while (len > 0 && isspace((unsigned char)s[len - 1]))
    {
        s[--len] = '\0';
    }
    return s;
}

int pcore_find_material_id(const char *name)
{
    if (!name)
        return 0;
    for (int i = 0; i < g_material_count; ++i)
    {
        if (strcmp(g_materials[i].name, name) == 0)
            return i;
    }
    return 0;
}

bool pcore_load_materials_from_files(const char *mat_path, const char *pair_path)
{
    FILE *fm = fopen(mat_path, "r");
    if (!fm)
        return false;

    pcore_init_tables();
    g_material_count = 0;
    g_surface_count = 0;

    char line[512];
    while (fgets(line, sizeof(line), fm))
    {
        char *p = trim_line(line);
        if (*p == '\0')
            continue;
        if (g_material_count >= PCORE_MAX_MATERIALS)
            break;

        char name[PCORE_MAT_NAME_LEN];
        char surf[PCORE_MAT_NAME_LEN];
        double dens, e, mu, cd1, cd2, rdrag;
        if (sscanf(p, "%31s %lf %31s %lf %lf %lf %lf %lf",
                   name, &dens, surf, &e, &mu, &cd1, &cd2, &rdrag) == 8)
        {
            PCoreMaterial m;
            memset(&m, 0, sizeof(m));
            strncpy(m.name, name, PCORE_MAT_NAME_LEN - 1);
            strncpy(m.surface_key, surf, PCORE_MAT_NAME_LEN - 1);
            m.surface_id = get_or_add_surface_id(surf);
            m.density = dens;
            m.restitution = e;
            m.friction = mu;
            m.drag_cd1 = cd1;
            m.drag_cd2 = cd2;
            m.rot_drag = rdrag;
            pcore_register_material(g_material_count++, m);
        }
    }
    fclose(fm);

    if (g_material_count == 0)
        return false;

    FILE *fp = fopen(pair_path, "r");
    if (!fp)
        return true;

    while (fgets(line, sizeof(line), fp))
    {
        char *p = trim_line(line);
        if (*p == '\0')
            continue;

        char sa[PCORE_MAT_NAME_LEN];
        char sb[PCORE_MAT_NAME_LEN];
        double e, mu;
        if (sscanf(p, "%31s %31s %lf %lf", sa, sb, &e, &mu) == 4)
        {
            int sid_a = -1, sid_b = -1;
            for (int i = 0; i < g_surface_count; ++i)
            {
                if (strcmp(g_surface_keys[i], sa) == 0)
                    sid_a = i;
                if (strcmp(g_surface_keys[i], sb) == 0)
                    sid_b = i;
            }
            if (sid_a >= 0 && sid_b >= 0)
            {
                pcore_set_pair(sid_a, sid_b, e, mu);
            }
        }
    }
    fclose(fp);
    return true;
}
