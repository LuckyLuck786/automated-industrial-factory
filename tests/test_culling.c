/* Unit tests (feature 14): frustum planes from a view-projection matrix, the
 * frustum/AABB test, and the instanced draw lists built on them. */
#include <math.h>
#include <string.h>

#include "culling.h"
#include "draw_list.h"
#include "test_common.h"

#define PI_F 3.14159265f
#define FOV_Y (60.0f * PI_F / 180.0f)
#define ASPECT 1.5f
#define NEAR 0.5f
#define FAR 50.0f
#define RANDOM_BOXES 4000
#define RANDOM_SEED 0x2545F491u

/* Camera at the origin looking down -Z: every plane has a closed form. */
static Frustum axis_camera(void)
{
    Mat4 view = mat4_look_at(vec3(0, 0, 0), vec3(0, 0, -1), vec3(0, 1, 0));
    return frustum_from_matrix(mat4_multiply(mat4_perspective(FOV_Y, ASPECT, NEAR, FAR), view));
}

static float tan_half_x(void) { return ASPECT * tanf(FOV_Y * 0.5f); }
static float tan_half_y(void) { return tanf(FOV_Y * 0.5f); }

static AABB box(Vec3 c, Vec3 h) { return aabb_from_center_half(c, h); }

static void test_plane_normals_are_unit(void)
{
    Frustum f = axis_camera();
    for (int i = 0; i < FRUSTUM_PLANE_COUNT; ++i) {
        Vec4 q = f.plane[i];
        CHECK_NEAR(sqrtf(q.x * q.x + q.y * q.y + q.z * q.z), 1.0f, 1e-5f);
    }
}

static void test_perspective_plane_distances(void)
{
    Frustum f = axis_camera();
    Vec3 centre = vec3(0, 0, -10);
    for (int i = 0; i < FRUSTUM_PLANE_COUNT; ++i) CHECK(frustum_plane_distance(&f, (FrustumPlane)i, centre) > 0.0f);
    /* near and far planes are z = -NEAR and z = -FAR, distances in metres */
    CHECK_NEAR(frustum_plane_distance(&f, FRUSTUM_NEAR, vec3(0, 0, -NEAR)), 0.0f, 1e-4f);
    CHECK_NEAR(frustum_plane_distance(&f, FRUSTUM_NEAR, vec3(3, 2, -NEAR - 1.0f)), 1.0f, 1e-4f);
    CHECK_NEAR(frustum_plane_distance(&f, FRUSTUM_FAR, vec3(0, 0, -FAR)), 0.0f, 2e-3f);
    CHECK_NEAR(frustum_plane_distance(&f, FRUSTUM_FAR, vec3(0, 0, -FAR + 10.0f)), 10.0f, 2e-3f);
    /* side planes pass through the frustum edges at depth 10 */
    float x_edge = 10.0f * tan_half_x(), y_edge = 10.0f * tan_half_y();
    CHECK_NEAR(frustum_plane_distance(&f, FRUSTUM_LEFT, vec3(-x_edge, 0, -10)), 0.0f, 1e-4f);
    CHECK_NEAR(frustum_plane_distance(&f, FRUSTUM_RIGHT, vec3(x_edge, 0, -10)), 0.0f, 1e-4f);
    CHECK_NEAR(frustum_plane_distance(&f, FRUSTUM_BOTTOM, vec3(0, -y_edge, -10)), 0.0f, 1e-4f);
    CHECK_NEAR(frustum_plane_distance(&f, FRUSTUM_TOP, vec3(0, y_edge, -10)), 0.0f, 1e-4f);
    CHECK(frustum_plane_distance(&f, FRUSTUM_LEFT, vec3(-x_edge - 1.0f, 0, -10)) < 0.0f);
    CHECK(frustum_plane_distance(&f, FRUSTUM_TOP, vec3(0, y_edge + 1.0f, -10)) < 0.0f);
}

static void test_perspective_boxes(void)
{
    Frustum f = axis_camera();
    Vec3 one = vec3(1, 1, 1);
    float x_edge = 10.0f * tan_half_x();
    CHECK(frustum_intersects_aabb(&f, box(vec3(0, 0, -10), one)));             /* in view */
    CHECK(!frustum_intersects_aabb(&f, box(vec3(0, 0, 5), one)));              /* behind the camera */
    CHECK(!frustum_intersects_aabb(&f, box(vec3(0, 0, -FAR - 10.0f), one)));   /* beyond the far plane */
    CHECK(!frustum_intersects_aabb(&f, box(vec3(-x_edge - 5.0f, 0, -10), one))); /* left of the view */
    CHECK(!frustum_intersects_aabb(&f, box(vec3(0, -20, -10), one)));          /* below the view */
    CHECK(frustum_intersects_aabb(&f, box(vec3(-x_edge, 0, -10), vec3(0.5f, 0.5f, 0.5f)))); /* on the edge */
    CHECK(frustum_intersects_aabb(&f, box(vec3(0, 0, 0), vec3(100, 100, 100))));            /* encloses all */
    CHECK(frustum_intersects_aabb(&f, box(vec3(0, 0, -NEAR), vec3(0.2f, 0.2f, 0.2f))));      /* cut by near */
}

/* The margin keeps a box that ends just behind a plane and culls one further out. */
static void test_margin(void)
{
    Frustum f = axis_camera();
    float hz = 0.1f;
    /* near plane z = -NEAR: a box [cz - hz, cz + hz] lies behind it by cz - hz + NEAR */
    float keep = -NEAR + hz + 0.5f * FRUSTUM_CULL_MARGIN, cull = -NEAR + hz + 2.0f * FRUSTUM_CULL_MARGIN;
    CHECK(frustum_intersects_aabb(&f, box(vec3(0, 0, keep), vec3(0.1f, 0.1f, hz))));
    CHECK(!frustum_intersects_aabb(&f, box(vec3(0, 0, cull), vec3(0.1f, 0.1f, hz))));
}

/* Documented limitation: a box beyond the far-right edge meets the far and the
 * right half-spaces separately but not the frustum, and is kept. */
static void test_conservative_corner(void)
{
    Frustum f = axis_camera();
    float k = tan_half_x();
    float x0 = FAR * k + 1.0f, x1 = FAR * k + 30.0f, z0 = -FAR - 30.0f, z1 = -FAR + 5.0f;
    AABB b = aabb_make(vec3(x0, -1, z0), vec3(x1, 1, z1));
    /* no point of the box is inside: where z >= -FAR the right edge is at x <= (FAR - 5) k < x0 */
    CHECK(x0 > -z1 * k);
    CHECK(frustum_intersects_aabb(&f, b));
}

static void test_orthographic_light_box(void)
{
    /* light 20 m above the origin looking down, 20 x 20 m box, depth 1..40 m */
    Mat4 view = mat4_look_at(vec3(0, 20, 0), vec3(0, 0, 0), vec3(0, 0, -1));
    Frustum f = frustum_from_matrix(mat4_multiply(mat4_orthographic(-10, 10, -10, 10, 1, 40), view));
    Vec3 one = vec3(1, 1, 1);
    CHECK(frustum_intersects_aabb(&f, box(vec3(0, 0, 0), one)));
    CHECK(!frustum_intersects_aabb(&f, box(vec3(15, 0, 0), one)));
    CHECK(!frustum_intersects_aabb(&f, box(vec3(-15, 0, 0), one)));
    CHECK(!frustum_intersects_aabb(&f, box(vec3(0, 0, 15), one)));
    CHECK(!frustum_intersects_aabb(&f, box(vec3(0, 25, 0), one)));  /* above the light's near plane */
    CHECK(!frustum_intersects_aabb(&f, box(vec3(0, -25, 0), one))); /* below its far plane */
    CHECK(frustum_intersects_aabb(&f, box(vec3(10, 0, 0), one)));   /* across the side */
    CHECK_NEAR(frustum_plane_distance(&f, FRUSTUM_NEAR, vec3(0, 19, 0)), 0.0f, 1e-4f);
    CHECK_NEAR(frustum_plane_distance(&f, FRUSTUM_FAR, vec3(0, -20, 0)), 0.0f, 1e-3f);
}

static unsigned rng_state = RANDOM_SEED;
static float rnd(float lo, float hi) /* xorshift32 */
{
    rng_state ^= rng_state << 13;
    rng_state ^= rng_state >> 17;
    rng_state ^= rng_state << 5;
    return lo + (hi - lo) * (float)(rng_state & 0xFFFFFF) / (float)0xFFFFFF;
}

static bool clip_inside(Mat4 vp, Vec3 p)
{
    Vec4 c = mat4_mul_vec4(vp, vec4(p.x, p.y, p.z, 1.0f));
    return c.w > 0.0f && fabsf(c.x) < c.w && fabsf(c.y) < c.w && fabsf(c.z) < c.w;
}

/* Random boxes around a tilted camera: (1) the centre/extent formula equals the
 * largest corner distance for every plane, (2) a box with any sampled point inside
 * the clip volume is never culled, (3) a box with all corners behind one plane
 * by more than the margin is always culled. */
static void test_random_boxes(void)
{
    Mat4 view = mat4_look_at(vec3(6, 4, 12), vec3(0, 1, 0), vec3(0, 1, 0));
    Mat4 vp = mat4_multiply(mat4_perspective(FOV_Y, ASPECT, NEAR, FAR), view);
    Frustum f = frustum_from_matrix(vp);
    int visible = 0, culled = 0, formula_errors = 0, wrong_culls = 0, missed_culls = 0;
    for (int n = 0; n < RANDOM_BOXES; ++n) {
        Vec3 c = vec3(rnd(-60, 60), rnd(-30, 30), rnd(-60, 60));
        Vec3 h = vec3(rnd(0.05f, 6), rnd(0.05f, 6), rnd(0.05f, 6));
        AABB b = box(c, h);
        bool kept = frustum_intersects_aabb(&f, b);
        Vec3 corner[8];
        for (int i = 0; i < 8; ++i)
            corner[i] = vec3((i & 1) ? b.max.x : b.min.x, (i & 2) ? b.max.y : b.min.y, (i & 4) ? b.max.z : b.min.z);
        bool behind_one = false;
        for (int p = 0; p < FRUSTUM_PLANE_COUNT; ++p) {
            Vec4 q = f.plane[p];
            float best = -1e30f;
            for (int i = 0; i < 8; ++i) best = fmaxf(best, frustum_plane_distance(&f, (FrustumPlane)p, corner[i]));
            float formula = frustum_plane_distance(&f, (FrustumPlane)p, c) + fabsf(q.x) * h.x + fabsf(q.y) * h.y +
                            fabsf(q.z) * h.z;
            if (fabsf(formula - best) > 1e-3f) formula_errors++;
            if (best < -2.0f * FRUSTUM_CULL_MARGIN) behind_one = true;
        }
        bool any_inside = false;
        for (int i = 0; i < 27 && !any_inside; ++i) { /* corners, edge midpoints, face centres, centre */
            Vec3 s = vec3(c.x + h.x * (float)(i % 3 - 1), c.y + h.y * (float)(i / 3 % 3 - 1),
                          c.z + h.z * (float)(i / 9 - 1));
            any_inside = clip_inside(vp, s);
        }
        if (any_inside && !kept) wrong_culls++;
        if (behind_one && kept) missed_culls++;
        if (kept) visible++; else culled++;
    }
    CHECK(formula_errors == 0);
    CHECK(wrong_culls == 0);
    CHECK(missed_culls == 0);
    CHECK(visible > RANDOM_BOXES / 20); /* both outcomes are exercised */
    CHECK(culled > RANDOM_BOXES / 2);
}

/* ---- draw lists ---------------------------------------------------------- */

enum { MAT_OPAQUE, MAT_BLEND, MAT_MASK, MAT_COUNT };
enum { VAO_PART = 10, VAO_GLASS = 11, VAO_FENCE = 12 };
#define PART_INDICES 36
#define MANY_LOOKS 600 /* more groups than the initial hash table holds at half load */

static Material g_materials[MAT_COUNT];
/* primitives: 0 part, 1 glass, 2 part (same vertex array as 0), 3 fence */
static Primitive g_prims[4];
/* meshes: 0 = {part}, 1 = {glass}, 2 = {part copy}, 3 = {fence}, 4 = {part, glass} */
static Mesh g_meshes[5];

static void setup_assets(void)
{
    memset(g_materials, 0, sizeof(g_materials));
    g_materials[MAT_OPAQUE].alpha_mode = ALPHA_OPAQUE;
    g_materials[MAT_BLEND].alpha_mode = ALPHA_BLEND;
    g_materials[MAT_MASK].alpha_mode = ALPHA_MASK;
    const unsigned vao[4] = {VAO_PART, VAO_GLASS, VAO_PART, VAO_FENCE};
    const int mat[4] = {MAT_OPAQUE, MAT_BLEND, MAT_OPAQUE, MAT_MASK};
    for (int i = 0; i < 4; ++i) {
        memset(&g_prims[i], 0, sizeof(g_prims[i]));
        g_prims[i].vao = vao[i];
        g_prims[i].index_count = PART_INDICES;
        g_prims[i].material = mat[i];
    }
    const int first[5] = {0, 1, 2, 3, 0}, count[5] = {1, 1, 1, 1, 2};
    for (int i = 0; i < 5; ++i) {
        g_meshes[i].first_primitive = first[i];
        g_meshes[i].primitive_count = count[i];
        g_meshes[i].bounds = aabb_make(vec3(-0.5f, -0.5f, -0.5f), vec3(0.5f, 0.5f, 0.5f));
    }
}

static ModelNode part_node(int mesh, float x)
{
    ModelNode n;
    memset(&n, 0, sizeof(n));
    n.parent = -1;
    n.mesh = mesh;
    n.world = mat4_identity();
    n.world.m[12] = x;
    n.dynamic = n.animated = n.cast_shadow = n.visible = true;
    n.tint[0] = n.tint[1] = n.tint[2] = n.tint[3] = 1.0f;
    return n;
}

static Model make_model(ModelNode *nodes, int count)
{
    Model m;
    memset(&m, 0, sizeof(m));
    m.nodes = nodes;
    m.node_count = count;
    m.meshes = g_meshes;
    m.mesh_count = 5;
    m.prims = g_prims;
    m.prim_count = 4;
    m.materials = g_materials;
    m.material_count = MAT_COUNT;
    return m;
}

static int groups_of_class(const DrawList *L, DrawClass cls)
{
    int n = 0;
    for (int g = 0; g < L->group_count; ++g) n += L->groups[g].cls == cls;
    return n;
}

static void test_list_groups_shared_geometry(void)
{
    setup_assets();
    ModelNode nodes[3] = {part_node(0, 1), part_node(2, 2), part_node(0, 3)};
    nodes[2].tint[0] = 0.5f; /* an override splits the group */
    Model m = make_model(nodes, 3);
    Model *list_models[1] = {&m};
    DrawListSpec spec = {0};
    DrawList L;
    memset(&L, 0, sizeof(L));
    draw_list_build(&L, list_models, 1, NULL, 0, &spec);
    CHECK(L.group_count == 2);
    CHECK(L.entry_count == 3);
    CHECK(L.groups[0].count == 2 && L.groups[0].key.vao == VAO_PART && L.groups[0].cls == DRAW_OPAQUE);
    CHECK_NEAR(L.model[L.groups[0].first].m[12], 1.0f, 1e-6f); /* entry order kept within the group */
    CHECK_NEAR(L.model[L.groups[0].first + 1].m[12], 2.0f, 1e-6f);
    CHECK(L.groups[1].count == 1);
    CHECK_NEAR(L.groups[1].key.look.tint[0], 0.5f, 1e-6f);
    draw_list_free(&L);
}

/* Blended draws keep the unbatched order: only consecutive equal keys merge. */
static void test_list_blend_order(void)
{
    setup_assets();
    ModelNode nodes[5] = {part_node(1, 1), part_node(0, 2), part_node(1, 3), part_node(1, 4), part_node(1, 5)};
    nodes[3].tint[1] = 0.25f;
    Model m = make_model(nodes, 5);
    Model *list_models[1] = {&m};
    DrawListSpec spec = {0};
    DrawList L;
    memset(&L, 0, sizeof(L));
    draw_list_build(&L, list_models, 1, NULL, 0, &spec);
    CHECK(groups_of_class(&L, DRAW_BLEND) == 3);
    CHECK(groups_of_class(&L, DRAW_OPAQUE) == 1);
    float expect_x[3][2] = {{1, 3}, {4, 0}, {5, 0}};
    int expect_count[3] = {2, 1, 1}, b = 0;
    for (int g = 0; g < L.group_count; ++g) {
        const DrawGroup *gr = &L.groups[g];
        if (gr->cls != DRAW_BLEND) continue;
        CHECK(gr->count == expect_count[b]);
        for (int i = 0; i < gr->count; ++i) CHECK_NEAR(L.model[gr->first + i].m[12], expect_x[b][i], 1e-6f);
        b++;
    }
    draw_list_free(&L);
}

static bool reject_far_x(const void *ctx, AABB box)
{
    (void)ctx;
    return aabb_center(box).x < 50.0f;
}

static void test_list_filters_and_culling(void)
{
    setup_assets();
    ModelNode nodes[6] = {part_node(0, 1), part_node(0, 2), part_node(0, 3), part_node(0, 4), part_node(0, 100),
                          part_node(-1, 6)};
    nodes[1].animated = false; /* static: in the merged batches */
    nodes[2].visible = false;
    nodes[3].roof = true;
    Model m = make_model(nodes, 6);
    Model *list_models[1] = {&m};
    DrawListSpec spec = {.hide_roof = true, .visible = reject_far_x};
    DrawList L;
    memset(&L, 0, sizeof(L));
    draw_list_build(&L, list_models, 1, NULL, 0, &spec);
    CHECK(L.entry_count == 1);
    CHECK(L.culled == 1);
    spec.hide_roof = false;
    spec.static_nodes = true;
    draw_list_build(&L, list_models, 1, NULL, 0, &spec);
    CHECK(L.entry_count == 3); /* plus the static and the roof node */
    draw_list_free(&L);
}

/* Depth lists: geometry alone is the key, only opaque primitives of shadow casters. */
static void test_list_depth_only(void)
{
    setup_assets();
    ModelNode nodes[4] = {part_node(4, 1), part_node(2, 2), part_node(3, 3), part_node(0, 4)};
    nodes[1].tint[2] = 0.1f;        /* ignored by depth lists */
    nodes[3].cast_shadow = false;
    Model m = make_model(nodes, 4);
    Model *list_models[1] = {&m};
    MeshInstance inst[2];
    memset(inst, 0, sizeof(inst));
    for (int i = 0; i < 2; ++i) {
        inst[i].model = &m;
        inst[i].mesh = 0;
        inst[i].world = mat4_identity();
        inst[i].tint[0] = inst[i].tint[1] = inst[i].tint[2] = 1.0f;
        inst[i].tint[3] = 0.5f;     /* faded: blended in colour passes, still a caster */
        inst[i].cast_shadow = i == 0;
    }
    DrawListSpec spec = {.depth_only = true};
    DrawList L;
    memset(&L, 0, sizeof(L));
    draw_list_build(&L, list_models, 1, inst, 2, &spec);
    CHECK(L.group_count == 1);
    CHECK(L.entry_count == 3); /* part of node 0, part copy of node 1, instance 0 */
    CHECK(L.groups[0].key.vao == VAO_PART);
    CHECK(L.groups[0].key.look.model == NULL);
    DrawListSpec color = {0};
    draw_list_build(&L, list_models, 1, inst, 2, &color);
    CHECK(groups_of_class(&L, DRAW_ALPHA_TEST) == 1);
    int blended = 0;
    for (int g = 0; g < L.group_count; ++g)
        if (L.groups[g].cls == DRAW_BLEND) blended += L.groups[g].count;
    CHECK(blended == 3); /* glass of node 0 and both faded instances */
    draw_list_free(&L);
}

static void test_list_normal_matrix(void)
{
    setup_assets();
    ModelNode nodes[1] = {part_node(0, 0)};
    nodes[0].world.m[0] = 2.0f; /* scale x by 2: the normal matrix scales x by 1/2 */
    Model m = make_model(nodes, 1);
    Model *list_models[1] = {&m};
    DrawListSpec spec = {0};
    DrawList L;
    memset(&L, 0, sizeof(L));
    draw_list_build(&L, list_models, 1, NULL, 0, &spec);
    const float *n = L.normal + RENDER_NORMAL_MATRIX_FLOATS * L.groups[0].first;
    CHECK_NEAR(n[0], 0.5f, 1e-6f);
    CHECK_NEAR(n[4], 1.0f, 1e-6f);
    CHECK_NEAR(n[8], 1.0f, 1e-6f);
    CHECK_NEAR(n[1] + n[2] + n[3] + n[5] + n[6] + n[7], 0.0f, 1e-6f);
    draw_list_free(&L);
}

/* Enough distinct looks to grow the hash table; each look is found again. */
static void test_list_hash_growth(void)
{
    setup_assets();
    static ModelNode nodes[2 * MANY_LOOKS];
    for (int i = 0; i < 2 * MANY_LOOKS; ++i) {
        nodes[i] = part_node(0, (float)i);
        nodes[i].tint[0] = (float)(i % MANY_LOOKS) / (float)MANY_LOOKS;
    }
    Model m = make_model(nodes, 2 * MANY_LOOKS);
    Model *list_models[1] = {&m};
    DrawListSpec spec = {0};
    DrawList L;
    memset(&L, 0, sizeof(L));
    draw_list_build(&L, list_models, 1, NULL, 0, &spec);
    CHECK(L.group_count == MANY_LOOKS);
    bool pairs = true;
    for (int g = 0; g < L.group_count; ++g) {
        const DrawGroup *gr = &L.groups[g];
        pairs = pairs && gr->count == 2 &&
                fabsf(L.model[gr->first + 1].m[12] - L.model[gr->first].m[12] - (float)MANY_LOOKS) < 1e-3f;
    }
    CHECK(pairs);
    draw_list_free(&L);
}

int main(void)
{
    RUN(test_plane_normals_are_unit);
    RUN(test_perspective_plane_distances);
    RUN(test_perspective_boxes);
    RUN(test_margin);
    RUN(test_conservative_corner);
    RUN(test_orthographic_light_box);
    RUN(test_random_boxes);
    RUN(test_list_groups_shared_geometry);
    RUN(test_list_blend_order);
    RUN(test_list_filters_and_culling);
    RUN(test_list_depth_only);
    RUN(test_list_normal_matrix);
    RUN(test_list_hash_growth);
    return test_summary("culling");
}
