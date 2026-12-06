#ifndef FACTORY_RENDERER_H
#define FACTORY_RENDERER_H

/*
 * OpenGL 3.3 core renderer.
 *
 * Frame structure:
 *   1. shadow pass   - depth from the key light into a 4096^2 shadow map; the static
 *                      casters are drawn once into a cache that is copied in each frame
 *   2. sky           - full-screen gradient behind everything
 *   3. opaque pass   - static batches, animated nodes, product instances
 *                      (depth test + depth write: Z-buffer hidden-surface removal)
 *   4. transparent   - glass and covers, blended, depth write off
 *   5. effects       - additive inspection light sheet
 *   6. overlay lines - debug frames, OBBs, Bezier paths
 *   (feature 10) passes 2-6 except the on-top lines render into the off-screen
 *   multisampled HDR target of post.h; renderer_composite() then tone-maps it into
 *   the window viewport and draws the on-top lines.
 *   (feature 14) animated nodes and product instances come from per-pass draw lists
 *   (draw_list.h): culled against the camera frustum or the light box and drawn
 *   instanced, one call per group of identical geometry, material and overrides.
 */

#include <stdbool.h>

#include "camera.h"
#include "collision.h"
#include "draw_list.h" /* feature 14: MeshInstance, instanced draw lists */
#include "lighting.h"
#include "model_loader.h"
#include "ssao.h"
#include "post.h" /* feature 10 */
#include "shafts.h" /* feature 11 */

#define RENDER_MAX_INSTANCES 512
#define RENDER_MAX_BEAMS 4
#define RENDER_ROOF_CUTAWAY_HEIGHT 9.0f /* hide the roof when the eye is above this */
#define RENDER_DEBUG_CASCADES 11 /* feature 11: debug_view value that colours the shadow cascades */

typedef struct {
    bool shadows, ambient, diffuse, specular;
    bool show_roof;
    int debug_view; /* 0 shaded, 1 normals, 2 depth, 3 albedo, 4 ambient occlusion only */
    bool wireframe;
    bool ssao; /* SSAO (feature 09): darken ambient light by screen-space occlusion */
    bool normal_maps, bloom, reflections; /* feature 10: post-processing toggles */
    bool light_shafts; /* feature 11: volumetric sun shafts through the skylights */
} RenderSettings;

typedef struct {
    float pos[3];
    float color[4];
} LineVertex;

/* GPU timer-query sections, used only by the --bench profiler. */
typedef enum { RENDER_PASS_SHADOW, RENDER_PASS_OPAQUE, RENDER_PASS_BLEND, RENDER_PASS_UI,
               RENDER_PASS_SSAO, /* SSAO (feature 09): prepass, occlusion and blur */
               RENDER_PASS_COUNT } RenderPass;

typedef struct {
    Vec3 corners[4]; /* emitter edge first (uv.y = 0), then the far edge */
    Vec3 color;
    float intensity;
} Beam;

/* Main shader variants. The opaque one contains no discard, so tile-based GPUs
 * can skip shading fragments that end up hidden; alpha-tested and blended
 * materials use the variant compiled with ALPHA_TEST. */
typedef enum { FACTORY_OPAQUE, FACTORY_ALPHA_TEST,
               /* SSAO (feature 09): normal + depth prepass shaders, same uniform names */
               FACTORY_SSAO_PREPASS, FACTORY_SSAO_PREPASS_ALPHA_TEST,
               FACTORY_VARIANT_COUNT } FactoryVariant;

#define RENDER_AO_TEXTURE_UNIT 7 /* SSAO result sampled by factory.frag */

typedef struct {
    int model, normal, view, projection, light_vp, uv_offset;
    int base_color, metallic, roughness, emissive, has_base_tex, base_tex, has_emissive_tex, emissive_tex;
    int tint, alpha_cutoff, camera_pos, sun_dir, sun_color, sky_ambient, ground_ambient;
    int point_count, point_pos, point_color, point_range;
    int shadow_map, shadows, shadow_texel, fog_color, fog_density;
    int enable_ambient, enable_diffuse, enable_specular, debug_view, znear, zfar;
    int ao_tex, ssao, ao_viewport; /* SSAO (feature 09) */
    int has_normal_tex, normal_tex, normal_scale; /* feature 10 */
    int csm_map, csm_on, csm_vp, csm_split, csm_band, csm_texel; /* feature 11: cascade 0 */
} FactoryUniforms;

/* feature 14: GL state set by the current pass (reset when a pass begins). */
#define RENDER_CACHED_TEXTURE_UNITS 8
typedef struct {
    bool look_valid;
    DrawLook look;                                 /* material and overrides last bound */
    unsigned texture[RENDER_CACHED_TEXTURE_UNITS]; /* 2D texture per unit, valid where the bit is set */
    unsigned texture_known;
    int cull;                                      /* -1 unknown, 0 off, 1 on */
    bool vao_known;
    unsigned vao;
    const Mat4 *uploaded;                          /* matrices in u_model[] (and u_normal_matrix[]) */
    int uploaded_count;
} RenderState;

typedef struct Renderer {
    unsigned prog_factory[FACTORY_VARIANT_COUNT], prog_shadow, prog_lines, prog_sky, prog_beam;
    FactoryUniforms u[FACTORY_VARIANT_COUNT];
    FactoryVariant variant; /* program currently in use */
    unsigned shadow_fbo, shadow_tex;
    unsigned shadow_static_fbo, shadow_static_tex; /* static casters only, drawn once */
    Mat4 shadow_static_light_vp;                   /* light the cache was drawn with */
    bool shadow_static_valid;
    int shadow_size;
    unsigned empty_vao;
    unsigned line_vao, line_vbo;
    LineVertex *lines[2];
    int line_count[2], line_cap[2];
    unsigned beam_vao, beam_vbo;
    Beam beams[RENDER_MAX_BEAMS];
    int beam_count;
    MeshInstance instances[RENDER_MAX_INSTANCES];
    int instance_count;

    Lighting lighting;
    RenderSettings settings;
    Mat4 view, projection, view_projection, inverse_view_projection, light_vp;
    Vec3 camera_pos;
    Vec3 light_focus; /* the eight lamps nearest this point are active */
    float znear, zfar, time;
    int vp_x, vp_y, vp_w, vp_h;
    int draw_calls, triangles;

    bool profile; /* time each RenderPass on the GPU (--bench) */
    unsigned pass_query[RENDER_PASS_COUNT];

    Ssao ssao; /* SSAO (feature 09) targets and passes */
    PostFX post; /* feature 10: HDR target, bloom, floor reflections, tone mapping */
    const struct HeatmapOverlay *heatmap_overlay; /* feature 7: floor heat map, NULL = off */
    /* feature 04: extra additive effect (welding sparks) drawn in the HDR blend pass */
    void (*effect_fn)(void *ctx, const struct Renderer *r);
    void *effect_ctx;
    /* feature 11: cascaded shadow maps. Cascade 1 is the whole-hall map above
     * (shadow_tex, static cache); cascade 0 covers the camera's near frustum slice. */
    unsigned csm_fbo, csm_tex;
    int csm_size;
    Mat4 csm_vp;
    Vec3 csm_center;    /* slice sphere (world), for caster culling */
    float csm_radius;
    bool csm_on;        /* cascade 0 rendered this frame */
    unsigned roof_fbo, roof_tex; /* roof structure only, cascade 1's light camera (light shafts) */
    int roof_size;
    Shafts shafts;      /* feature 11: day/night state and light shafts */
    /* feature 14: instanced draw lists (colour passes, shadow maps) and the GL state
     * already set within the current pass, so repeated values are not sent again */
    DrawList color_list, depth_list;
    RenderState state;
} Renderer;

bool renderer_init(Renderer *r, const char *root_dir);
void renderer_shutdown(Renderer *r);
void renderer_begin(Renderer *r, const Camera *cam, int vx, int vy, int vw, int vh, float time);
void renderer_submit(Renderer *r, const Model *m, int mesh, Mat4 world, const float tint[4], const float *emissive,
                     bool cast_shadow);
void renderer_line(Renderer *r, Vec3 a, Vec3 b, Vec4 color, bool on_top);
void renderer_polyline(Renderer *r, const Vec3 *pts, int n, Vec4 color, bool on_top);
void renderer_obb(Renderer *r, const OBB *box, Vec4 color, bool on_top);
void renderer_aabb(Renderer *r, AABB box, Vec4 color, bool on_top);
void renderer_axes(Renderer *r, Mat4 frame, float size, bool on_top);
void renderer_beam(Renderer *r, const Vec3 corners[4], Vec3 color, float intensity);
/* Draw order per frame: renderer_draw_shadows() before anything touches the window's
 * framebuffer, then clear it, renderer_draw() and the interface. Switching to the
 * shadow target in between would split the window's render pass and make the GPU
 * store and reload the whole multisampled colour and depth buffers. */
void renderer_draw_shadows(Renderer *r, Model *const *models, int model_count);
/* SSAO (feature 09): half-resolution normal/depth prepass, occlusion and blur. Call
 * after renderer_draw_shadows and before the window framebuffer is cleared. */
void renderer_draw_ssao(Renderer *r, Model *const *models, int model_count);
void renderer_draw(Renderer *r, Model *const *models, int model_count);
/* feature 10: renderer_draw() renders off-screen (HDR target, bloom, reflections), so it
 * runs before the window clear; after the clear, renderer_composite() tone-maps the
 * scene into the window viewport and draws the always-on-top lines. */
void renderer_composite(Renderer *r);

/* GPU profiling: no-ops unless r->profile. Results block until the GPU is done. */
void renderer_pass_begin(Renderer *r, RenderPass pass);
void renderer_pass_end(Renderer *r);
void renderer_pass_times_ms(Renderer *r, double ms[RENDER_PASS_COUNT]);

/* Shared shader helper (also used by the UI). */
unsigned renderer_load_program(const char *root_dir, const char *vert_name, const char *frag_name);

#endif
