/* Unit tests: AABB and OBB overlap, ray picking and Cohen-Sutherland clipping. */
#include "clipping.h"
#include "collision.h"
#include "transformations.h"
#include "test_common.h"

static void test_aabb(void)
{
    AABB a = aabb_make(vec3(0, 0, 0), vec3(1, 1, 1));
    CHECK(aabb_overlap(a, aabb_make(vec3(0.5f, 0.5f, 0.5f), vec3(2, 2, 2))));
    CHECK(aabb_overlap(a, aabb_make(vec3(1, 0, 0), vec3(2, 1, 1)))); /* touching faces */
    CHECK(!aabb_overlap(a, aabb_make(vec3(1.01f, 0, 0), vec3(2, 1, 1))));
    CHECK(aabb_contains_point(a, vec3(0.5f, 0.5f, 0.5f)));
    CHECK(!aabb_contains_point(a, vec3(0.5f, 1.5f, 0.5f)));
}

static void test_aabb_transform(void)
{
    AABB unit = aabb_make(vec3(-1, -1, -1), vec3(1, 1, 1));
    AABB r = aabb_transform(unit, mat4_multiply(transform_translation(5, 0, 0), transform_rotation_y(DEG2RAD(45.0f))));
    float e = sqrtf(2.0f);
    CHECK_VEC3(r.min, 5 - e, -1, -e, 1e-4f);
    CHECK_VEC3(r.max, 5 + e, 1, e, 1e-4f);
}

static void test_obb(void)
{
    Vec3 half = vec3(0.5f, 0.5f, 0.5f);
    OBB a = obb_from_transform(mat4_identity(), vec3(0, 0, 0), half);

    /* Rotated 45 degrees, a unit cube reaches sqrt(0.5) = 0.707 along X. */
    Mat4 rot = transform_rotation_y(DEG2RAD(45.0f));
    OBB b_close = obb_from_transform(mat4_multiply(transform_translation(1.15f, 0, 0), rot), vec3(0, 0, 0), half);
    OBB b_far = obb_from_transform(mat4_multiply(transform_translation(1.25f, 0, 0), rot), vec3(0, 0, 0), half);
    CHECK(obb_overlap(&a, &b_close));   /* 0.5 + 0.707 = 1.207 > 1.15 */
    CHECK(!obb_overlap(&a, &b_far));    /* 1.207 < 1.25 */

    /* Box rotated about two axes whose centre lies on the other box's face. */
    OBB c = obb_from_transform(mat4_multiply(transform_translation(0.9f, 0.9f, 0),
                                             mat4_multiply(transform_rotation_z(DEG2RAD(45.0f)),
                                                           transform_rotation_x(DEG2RAD(45.0f)))),
                               vec3(0, 0, 0), half);
    OBB d = obb_from_transform(transform_translation(0.9f + 0.5f, 0.9f, 0), vec3(0, 0, 0), half);
    CHECK(obb_overlap(&c, &d));

    /* Scale in the matrix is folded into the half extents. */
    OBB s = obb_from_transform(transform_scaling(2, 1, 1), vec3(0, 0, 0), half);
    CHECK_NEAR(s.half.x, 1.0f, 1e-6f);
    OBB s2 = obb_from_transform(transform_translation(1.4f, 0, 0), vec3(0, 0, 0), half); /* [0.9, 1.9] */
    OBB s3 = obb_from_transform(transform_translation(1.6f, 0, 0), vec3(0, 0, 0), half); /* [1.1, 2.1] */
    CHECK(obb_overlap(&s, &s2));
    CHECK(!obb_overlap(&s, &s3));
}

static void test_ray(void)
{
    AABB box = aabb_make(vec3(-1, -1, -1), vec3(1, 1, 1));
    float t = 0.0f;
    CHECK(ray_aabb(vec3(-5, 0, 0), vec3(1, 0, 0), box, &t));
    CHECK_NEAR(t, 4.0f, 1e-5f);
    CHECK(!ray_aabb(vec3(-5, 2, 0), vec3(1, 0, 0), box, &t));
    CHECK(!ray_aabb(vec3(-5, 0, 0), vec3(-1, 0, 0), box, &t)); /* pointing away */
}

static void test_cohen_sutherland(void)
{
    ClipRect r = {0, 0, 10, 10};
    ClipOutcome out;
    float x0 = 2, y0 = 2, x1 = 8, y1 = 8;
    CHECK(cs_clip_line(&x0, &y0, &x1, &y1, &r, &out));
    CHECK(out == CLIP_ACCEPTED_TRIVIAL);

    x0 = -5; y0 = 12; x1 = -1; y1 = 20;
    CHECK(!cs_clip_line(&x0, &y0, &x1, &y1, &r, &out));
    CHECK(out == CLIP_REJECTED_TRIVIAL);

    x0 = -5; y0 = 5; x1 = 15; y1 = 5;
    CHECK(cs_clip_line(&x0, &y0, &x1, &y1, &r, &out));
    CHECK(out == CLIP_CLIPPED);
    CHECK_NEAR(x0, 0.0f, 1e-5f);
    CHECK_NEAR(x1, 10.0f, 1e-5f);

    /* Passes the top-left corner: (-3, 8) -> (3, 14) needs clipping steps, then misses. */
    x0 = -3; y0 = 8; x1 = 3; y1 = 14;
    CHECK(!cs_clip_line(&x0, &y0, &x1, &y1, &r, &out));
    CHECK(out == CLIP_REJECTED);

    CHECK(cs_outcode(-1, 11, &r) == (CS_LEFT | CS_TOP));
}

int main(void)
{
    RUN(test_aabb);
    RUN(test_aabb_transform);
    RUN(test_obb);
    RUN(test_ray);
    RUN(test_cohen_sutherland);
    return test_summary("test_collision");
}
