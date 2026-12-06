/*
 * shafts.c - day/night application, volumetric light shafts through the roof
 * skylights and the day/night controls (feature 11).
 */
#include "shafts.h"

#include <glad/gl.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "renderer.h"
#include "ui.h"

#define SKYLIGHT_MARKER_FORMAT "Skylight_%02d"
#define LAMP_MATERIAL "M_LampEmissive"
#define GLASS_MATERIAL "M_SkylightGlass"
#define SHADOW_TEXTURE_UNIT 2           /* cascade 1, as bound by the factory program */
#define ROOF_TEXTURE_UNIT 4             /* roof occluder map (units 0-3, 5-7 are taken) */
#define NOISE_TEXTURE_UNIT 8            /* dust noise lattice (units 0-7 are used by other passes) */
#define NOISE_SIZE 32                   /* lattice cells per side; must match shafts.frag */
#define NOISE_SEED 0x9E3779B9u          /* fixed seed: the same dust every run */
#define CUBE_VERTS 36
#define DISPLAY_GAMMA 2.2f
#define SKYLIGHT_GLOW_SCALE 0.6f        /* skylight glass emission = sky horizon colour times this */
#define SHAFT_SCATTERING 0.010f         /* in-scattering coefficient (1/m): subtle, not fog */
#define SHAFT_MIN_ELEVATION 6.0f        /* degrees: below this the beams fade out */
#define SHAFT_FADE_RANGE 8.0f           /* degrees over which they fade in */
#define SLIDER_TIME 1101
#define SLIDER_DAY_LENGTH 1102
#define DAY_LENGTH_MIN 30.0f
#define DAY_LENGTH_MAX 900.0f

static Material *find_material(Model *m, const char *name)
{
    for (int i = 0; i < m->material_count; ++i)
        if (strcmp(m->materials[i].name, name) == 0) return &m->materials[i];
    return NULL;
}

/* Unit cube [0, 1]^3, 12 triangles wound counter-clockwise seen from outside. */
/* Value noise needs random values on an integer lattice. Sampling them from a
 * 3D texture with trilinear filtering replaces eight hash evaluations per
 * ray-march step with one texture fetch; REPEAT wrapping makes it tile. */
static unsigned make_noise_texture(void)
{
    static unsigned char texels[NOISE_SIZE * NOISE_SIZE * NOISE_SIZE];
    uint32_t x = NOISE_SEED;
    for (size_t i = 0; i < sizeof(texels); ++i) {
        x ^= x << 13; x ^= x >> 17; x ^= x << 5; /* xorshift32 */
        texels[i] = (unsigned char)(x >> 24);
    }
    unsigned tex = 0;
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_3D, tex);
    glTexImage3D(GL_TEXTURE_3D, 0, GL_R8, NOISE_SIZE, NOISE_SIZE, NOISE_SIZE, 0, GL_RED, GL_UNSIGNED_BYTE, texels);
    glTexParameteri(GL_TEXTURE_3D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_3D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_3D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_3D, GL_TEXTURE_WRAP_T, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_3D, GL_TEXTURE_WRAP_R, GL_REPEAT);
    glBindTexture(GL_TEXTURE_3D, 0);
    return tex;
}

static void build_cube(float out[CUBE_VERTS][3])
{
    int n = 0;
    for (int axis = 0; axis < 3; ++axis)
        for (int side = 0; side < 2; ++side) {
            int u = (axis + 1) % 3, v = (axis + 2) % 3;
            float quad[4][3];
            static const int UV[4][2] = {{0, 0}, {1, 0}, {1, 1}, {0, 1}};
            for (int k = 0; k < 4; ++k) {
                quad[k][axis] = (float)side;
                quad[k][u] = (float)UV[k][0];
                quad[k][v] = (float)UV[k][1];
            }
            /* (u, v, axis) is right-handed, so u x v points along +axis: keep this
             * order on the + side and reverse it on the - side. */
            static const int FWD[6] = {0, 1, 2, 0, 2, 3}, REV[6] = {0, 2, 1, 0, 3, 2};
            const int *idx = side ? FWD : REV;
            for (int k = 0; k < 6; ++k, ++n) memcpy(out[n], quad[idx[k]], sizeof(out[n]));
        }
}

bool shafts_init(Shafts *s, const char *root)
{
    memset(s, 0, sizeof(*s));
    s->prog = renderer_load_program(root, "shafts.vert", "shafts.frag");
    if (!s->prog) {
        fprintf(stderr, "[shafts] shader setup failed\n");
        return false;
    }
#define LOC(field, name) s->field = glGetUniformLocation(s->prog, name)
    LOC(u_box, "u_box"); LOC(u_box_inverse, "u_box_inverse"); LOC(u_view_projection, "u_view_projection");
    LOC(u_camera_pos, "u_camera_pos"); LOC(u_sun_dir, "u_sun_dir"); LOC(u_sun_color, "u_sun_color");
    LOC(u_light_vp, "u_light_view_projection"); LOC(u_shadow_map, "u_shadow_map"); LOC(u_roof_map, "u_roof_map");
    LOC(u_hall_min, "u_hall_min"); LOC(u_hall_max, "u_hall_max"); LOC(u_time, "u_time"); LOC(u_strength, "u_strength");
    LOC(u_noise, "u_noise");
#undef LOC
    s->noise_tex = make_noise_texture();
    float cube[CUBE_VERTS][3];
    build_cube(cube);
    glGenVertexArrays(1, &s->vao);
    glGenBuffers(1, &s->vbo);
    glBindVertexArray(s->vao);
    glBindBuffer(GL_ARRAY_BUFFER, s->vbo);
    glBufferData(GL_ARRAY_BUFFER, sizeof(cube), cube, GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), (void *)0);
    glBindVertexArray(0);
    return true;
}

void shafts_shutdown(Shafts *s)
{
    glDeleteProgram(s->prog);
    glDeleteVertexArrays(1, &s->vao);
    glDeleteBuffers(1, &s->vbo);
    glDeleteTextures(1, &s->noise_tex);
}

bool shafts_bind_scene(Shafts *s, Model *factory, AABB hall, Vec3 lamp_color)
{
    s->hall = hall;
    s->lamp_color_base = lamp_color;
    s->strip_count = 0;
    for (int i = 0; i < SHAFTS_MAX_STRIPS; ++i) {
        char name[32];
        snprintf(name, sizeof(name), SKYLIGHT_MARKER_FORMAT, i);
        int node = model_find_node(factory, name);
        if (node < 0) break;
        /* The marker's scale is the strip half-size (Blender x, y), so the unit box
         * [-1, 1]^3 transformed by its world matrix is the strip. */
        s->strips[s->strip_count++] = aabb_transform(aabb_make(vec3(-1, -1, -1), vec3(1, 1, 1)), factory->nodes[node].world);
    }
    s->lamp_material = find_material(factory, LAMP_MATERIAL);
    s->glass_material = find_material(factory, GLASS_MATERIAL);
    if (s->strip_count == 0 || !s->lamp_material || !s->glass_material) {
        fprintf(stderr, "[shafts] missing in factory.glb: %s%s%s (regenerate the Blender assets)\n",
                s->strip_count == 0 ? "node Skylight_00 " : "", s->lamp_material ? "" : "material " LAMP_MATERIAL " ",
                s->glass_material ? "" : "material " GLASS_MATERIAL);
        return false;
    }
    memcpy(s->lamp_emissive_base, s->lamp_material->emissive, sizeof(s->lamp_emissive_base));
    return true;
}

static Vec3 display_to_linear(Vec3 c)
{
    return vec3(powf(c.x, DISPLAY_GAMMA), powf(c.y, DISPLAY_GAMMA), powf(c.z, DISPLAY_GAMMA));
}

void shafts_apply_daylight(Shafts *s, Renderer *r, float hours)
{
    DaylightState d = daylight_evaluate(hours);
    s->day = d;
    Lighting *L = &r->lighting;
    L->sun_dir = d.sun_dir;
    L->sun_color = d.sun_up ? d.sun_color : vec3(0, 0, 0);
    L->sky_ambient = d.sky_ambient;
    L->ground_ambient = d.ground_ambient;
    L->fog_color = d.fog_color;
    L->lamp_color = vec3_scale(s->lamp_color_base, d.lamp_intensity);
    if (s->lamp_material)
        for (int i = 0; i < 3; ++i) s->lamp_material->emissive[i] = s->lamp_emissive_base[i] * d.lamp_intensity;
    if (s->glass_material) {
        Vec3 glow = vec3_scale(display_to_linear(d.sky_horizon), d.skylight_glow * SKYLIGHT_GLOW_SCALE);
        s->glass_material->emissive[0] = glow.x;
        s->glass_material->emissive[1] = glow.y;
        s->glass_material->emissive[2] = glow.z;
    }
}

/* Affine map of the unit cube onto the strip extruded along the sun to the floor. */
static Mat4 shaft_box(AABB strip, Vec3 sun_dir, float floor_y)
{
    float drop = strip.max.y - floor_y;
    Vec3 e1 = vec3(strip.max.x - strip.min.x, 0, 0);
    Vec3 e2 = vec3(0, 0, strip.max.z - strip.min.z);
    Vec3 e3 = vec3_scale(sun_dir, drop / -sun_dir.y);
    Vec3 o = vec3(strip.min.x, strip.max.y, strip.min.z);
    Mat4 m = mat4_identity();
    Vec3 cols[4] = {e1, e2, e3, o};
    for (int c = 0; c < 4; ++c) {
        m.m[c * 4 + 0] = cols[c].x;
        m.m[c * 4 + 1] = cols[c].y;
        m.m[c * 4 + 2] = cols[c].z;
    }
    return m;
}

void shafts_draw(const Shafts *s, const Renderer *r)
{
    const DaylightState *d = &s->day;
    if (!d->sun_up || d->elevation_deg < SHAFT_MIN_ELEVATION || s->strip_count == 0) return;
    float fade = fminf(1.0f, (d->elevation_deg - SHAFT_MIN_ELEVATION) / SHAFT_FADE_RANGE);
    glUseProgram(s->prog);
    glUniformMatrix4fv(s->u_view_projection, 1, GL_FALSE, r->view_projection.m);
    glUniformMatrix4fv(s->u_light_vp, 1, GL_FALSE, r->light_vp.m);
    glUniform3f(s->u_camera_pos, r->camera_pos.x, r->camera_pos.y, r->camera_pos.z);
    glUniform3f(s->u_sun_dir, d->sun_dir.x, d->sun_dir.y, d->sun_dir.z);
    glUniform3f(s->u_sun_color, d->sun_color.x, d->sun_color.y, d->sun_color.z);
    glUniform3f(s->u_hall_min, s->hall.min.x, s->hall.min.y, s->hall.min.z);
    glUniform3f(s->u_hall_max, s->hall.max.x, s->hall.max.y, s->hall.max.z);
    glUniform1f(s->u_time, r->time);
    glUniform1f(s->u_strength, SHAFT_SCATTERING * fade);
    glUniform1i(s->u_noise, NOISE_TEXTURE_UNIT);
    glActiveTexture(GL_TEXTURE0 + NOISE_TEXTURE_UNIT);
    glBindTexture(GL_TEXTURE_3D, s->noise_tex);
    glUniform1i(s->u_shadow_map, SHADOW_TEXTURE_UNIT);
    glActiveTexture(GL_TEXTURE0 + SHADOW_TEXTURE_UNIT);
    glBindTexture(GL_TEXTURE_2D, r->shadow_tex);
    glUniform1i(s->u_roof_map, ROOF_TEXTURE_UNIT);
    glActiveTexture(GL_TEXTURE0 + ROOF_TEXTURE_UNIT);
    glBindTexture(GL_TEXTURE_2D, r->roof_tex);

    /* Additive, depth-tested against the scene, no depth writes. */
    glEnable(GL_BLEND);
    glBlendFunc(GL_ONE, GL_ONE);
    glEnable(GL_DEPTH_TEST);
    glDepthMask(GL_FALSE);
    glEnable(GL_CULL_FACE);
    glBindVertexArray(s->vao);
    for (int i = 0; i < s->strip_count; ++i) {
        Mat4 box = shaft_box(s->strips[i], d->sun_dir, s->hall.min.y), inv;
        if (!mat4_inverse(box, &inv)) continue;
        Vec3 cols[3] = {mat4_get_column3(box, 0), mat4_get_column3(box, 1), mat4_get_column3(box, 2)};
        float det = vec3_dot(cols[0], vec3_cross(cols[1], cols[2]));
        Vec3 q = mat4_transform_point(inv, r->camera_pos);
        bool inside = q.x > 0 && q.x < 1 && q.y > 0 && q.y < 1 && q.z > 0 && q.z < 1;
        /* Outside: front faces (entry points); inside: back faces. A mirroring map flips the winding. */
        glFrontFace(det < 0.0f ? GL_CW : GL_CCW);
        glCullFace(inside ? GL_FRONT : GL_BACK);
        glUniformMatrix4fv(s->u_box, 1, GL_FALSE, box.m);
        glUniformMatrix4fv(s->u_box_inverse, 1, GL_FALSE, inv.m);
        glDrawArrays(GL_TRIANGLES, 0, CUBE_VERTS);
    }
    glFrontFace(GL_CCW);
    glCullFace(GL_BACK);
    glDisable(GL_CULL_FACE);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
}

void shafts_ui(UI *ui, DaylightClock *clock, Renderer *r, float x, float *y, float w)
{
    const DaylightState *d = &r->shafts.day;
    int hh = (int)clock->hours, mm = (int)((clock->hours - (float)hh) * 60.0f);
    ui_textf(ui, x, *y, FONT_BOLD, UI_TEXT, "Time of day %02d:%02d  sun %.1f deg elev, %.0f deg az", hh, mm,
             d->elevation_deg, d->azimuth_deg);
    *y += 20;
    ui_slider(ui, SLIDER_TIME, ui_rect_make(x, *y, w, 30), "Time of day (solar, visual only)", &clock->hours, 0.0f,
              DAYLIGHT_HOURS_PER_DAY - 0.01f, "%.2f h");
    *y += 36;
    float bw = 90.0f;
    if (ui_button(ui, ui_rect_make(x, *y + 4, bw, 26), clock->playing ? "Pause" : "Play",
                  clock->playing ? BUTTON_SELECTED : BUTTON_NORMAL))
        clock->playing = !clock->playing;
    ui_slider(ui, SLIDER_DAY_LENGTH, ui_rect_make(x + bw + 8, *y, w - bw - 8, 30), "Day length", &clock->seconds_per_day,
              DAY_LENGTH_MIN, DAY_LENGTH_MAX, "%.0f s");
    *y += 36;
    RenderSettings *rs = &r->settings;
    ui_toggle(ui, ui_rect_make(x, *y, w - bw - 8, 20), "Light shafts (14-step ray march)", &rs->light_shafts);
    bool cascades = rs->debug_view == RENDER_DEBUG_CASCADES;
    if (ui_button(ui, ui_rect_make(x + w - bw, *y - 3, bw, 24), "Cascades", cascades ? BUTTON_SELECTED : BUTTON_NORMAL))
        rs->debug_view = cascades ? 0 : RENDER_DEBUG_CASCADES;
    *y += 26;
}
