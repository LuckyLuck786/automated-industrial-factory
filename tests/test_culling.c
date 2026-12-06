/* Unit tests: frustum planes from a view-projection matrix and the frustum/AABB test (feature 14). */
#include <math.h>

#include "culling.h"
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

int main(void)
{
    RUN(test_plane_normals_are_unit);
    RUN(test_perspective_plane_distances);
    RUN(test_perspective_boxes);
    RUN(test_margin);
    RUN(test_conservative_corner);
    RUN(test_orthographic_light_box);
    RUN(test_random_boxes);
    return test_summary("culling");
}
