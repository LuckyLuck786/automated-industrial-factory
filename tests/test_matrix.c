/* Unit tests: translation, rotation, scaling, multiplication, composites,
 * inverse, look-at and projection matrices. */
#include "matrix.h"
#include "transformations.h"
#include "test_common.h"

static const float EPS = 1e-5f;

static void test_translation(void)
{
    Mat4 t = transform_translation(1.0f, -2.0f, 3.5f);
    Vec3 p = mat4_transform_point(t, vec3(1, 1, 1));
    CHECK_VEC3(p, 2.0f, -1.0f, 4.5f, EPS);
    /* Directions (w = 0) are not affected by translation. */
    Vec3 d = mat4_transform_direction(t, vec3(0, 0, 1));
    CHECK_VEC3(d, 0.0f, 0.0f, 1.0f, EPS);
}

static void test_rotations(void)
{
    float a = DEG2RAD(90.0f);
    CHECK_VEC3(mat4_transform_point(transform_rotation_x(a), vec3(0, 1, 0)), 0, 0, 1, EPS);
    CHECK_VEC3(mat4_transform_point(transform_rotation_y(a), vec3(0, 0, 1)), 1, 0, 0, EPS);
    CHECK_VEC3(mat4_transform_point(transform_rotation_z(a), vec3(1, 0, 0)), 0, 1, 0, EPS);

    /* Axis-angle about a principal axis equals the dedicated matrix. */
    float b = 0.7f;
    CHECK(mat4_near_equal(transform_rotation_axis(vec3(1, 0, 0), b), transform_rotation_x(b), EPS));
    CHECK(mat4_near_equal(transform_rotation_axis(vec3(0, 1, 0), b), transform_rotation_y(b), EPS));
    CHECK(mat4_near_equal(transform_rotation_axis(vec3(0, 0, 1), b), transform_rotation_z(b), EPS));

    /* Rotation matrices are orthonormal: R^T R = I. */
    Mat4 r = transform_rotation_axis(vec3(1, 2, 3), 1.1f);
    CHECK(mat4_near_equal(mat4_multiply(mat4_transpose(r), r), mat4_identity(), EPS));

    /* 120 degrees about (1,1,1) cycles the axes x -> y -> z. */
    Mat4 cyc = transform_rotation_axis(vec3(1, 1, 1), DEG2RAD(120.0f));
    CHECK_VEC3(mat4_transform_point(cyc, vec3(1, 0, 0)), 0, 1, 0, 1e-4f);
}

static void test_scaling(void)
{
    Mat4 s = transform_scaling(2.0f, 3.0f, 0.5f);
    CHECK_VEC3(mat4_transform_point(s, vec3(1, 1, 1)), 2.0f, 3.0f, 0.5f, EPS);
    Mat4 inv;
    CHECK(mat4_inverse(s, &inv));
    CHECK_VEC3(mat4_transform_point(inv, vec3(2, 3, 0.5f)), 1, 1, 1, EPS);
}

static void test_multiplication_order(void)
{
    Mat4 t = transform_translation(5, 0, 0);
    Mat4 r = transform_rotation_z(DEG2RAD(90.0f));
    /* T * R: rotate first, then translate. */
    CHECK_VEC3(mat4_transform_point(mat4_multiply(t, r), vec3(1, 0, 0)), 5, 1, 0, EPS);
    /* R * T: translate first, then rotate. */
    CHECK_VEC3(mat4_transform_point(mat4_multiply(r, t), vec3(1, 0, 0)), 0, 6, 0, EPS);

    /* Identity is neutral and the product is associative. */
    Mat4 a = transform_rotation_x(0.3f), b = transform_translation(1, 2, 3), c = transform_scaling(2, 2, 2);
    CHECK(mat4_near_equal(mat4_multiply(a, mat4_identity()), a, EPS));
    CHECK(mat4_near_equal(mat4_multiply(mat4_multiply(a, b), c), mat4_multiply(a, mat4_multiply(b, c)), EPS));
}

static void test_composite(void)
{
    Mat4 parts[3] = {transform_translation(1, 2, 3), transform_rotation_y(0.4f), transform_scaling(2, 1, 1)};
    Mat4 expected = mat4_multiply(parts[0], mat4_multiply(parts[1], parts[2]));
    CHECK(mat4_near_equal(transform_composite(parts, 3), expected, EPS));

    Mat4 trs = transform_trs(vec3(1, 2, 3), transform_rotation_y(0.4f), vec3(2, 1, 1));
    CHECK(mat4_near_equal(trs, expected, EPS));

    /* The pivot of a rotation about a point stays fixed. */
    Vec3 pivot = vec3(2, 0, -1);
    Mat4 rp = transform_rotate_about_point(vec3(0, 1, 0), 1.3f, pivot);
    CHECK_VEC3(mat4_transform_point(rp, pivot), 2, 0, -1, EPS);
}

static void test_inverse(void)
{
    Mat4 m = mat4_multiply(transform_translation(3, -1, 2),
                           mat4_multiply(transform_rotation_axis(vec3(0.3f, 1, 0.2f), 0.9f),
                                         transform_scaling(1.5f, 0.5f, 2.0f)));
    Mat4 inv;
    CHECK(mat4_inverse(m, &inv));
    CHECK(mat4_near_equal(mat4_multiply(m, inv), mat4_identity(), 1e-4f));
    Mat4 singular = transform_scaling(1, 0, 1);
    CHECK(!mat4_inverse(singular, &inv));
}

static void test_quaternion(void)
{
    /* q = (axis * sin(a/2), cos(a/2)) must match the axis-angle matrix. */
    float a = 0.8f;
    Vec3 axis = vec3_normalize(vec3(1, 2, -1));
    float s = sinf(a * 0.5f);
    Mat4 q = transform_from_quaternion(axis.x * s, axis.y * s, axis.z * s, cosf(a * 0.5f));
    CHECK(mat4_near_equal(q, transform_rotation_axis(axis, a), 1e-5f));
}

static void test_look_at(void)
{
    Vec3 eye = vec3(4, 3, 5), target = vec3(0, 1, 0);
    Mat4 v = mat4_look_at(eye, target, vec3(0, 1, 0));
    CHECK_VEC3(mat4_transform_point(v, eye), 0, 0, 0, 1e-4f);
    /* The target lies on the -Z axis of eye space at its distance. */
    float dist = vec3_distance(eye, target);
    CHECK_VEC3(mat4_transform_point(v, target), 0, 0, -dist, 1e-4f);
}

static void test_projection(void)
{
    float n = 0.5f, f = 100.0f;
    Mat4 p = mat4_perspective(DEG2RAD(60.0f), 16.0f / 9.0f, n, f);
    CHECK_NEAR(mat4_project_point(p, vec3(0, 0, -n)).z, -1.0f, 1e-4f);
    CHECK_NEAR(mat4_project_point(p, vec3(0, 0, -f)).z, 1.0f, 1e-3f);
    /* A point on the top edge of the frustum projects to y = 1. */
    float y = n * tanf(DEG2RAD(30.0f));
    CHECK_NEAR(mat4_project_point(p, vec3(0, y, -n)).y, 1.0f, 1e-4f);

    Mat4 o = mat4_orthographic(-2, 2, -1, 1, 0.1f, 10.0f);
    CHECK_VEC3(mat4_project_point(o, vec3(2, 1, -0.1f)), 1, 1, -1, 1e-4f);
    CHECK_VEC3(mat4_project_point(o, vec3(-2, -1, -10)), -1, -1, 1, 1e-4f);
}

static void test_normal_matrix(void)
{
    /* Under non-uniform scale the normal of the plane x = y must stay perpendicular. */
    Mat4 m = transform_scaling(2, 1, 1);
    Vec3 n = vec3_normalize(mat4_transform_direction(mat4_normal_matrix(m), vec3(1, -1, 0)));
    Vec3 tangent = mat4_transform_direction(m, vec3(1, 1, 0));
    CHECK_NEAR(vec3_dot(n, tangent), 0.0f, 1e-5f);
}

int main(void)
{
    RUN(test_translation);
    RUN(test_rotations);
    RUN(test_scaling);
    RUN(test_multiplication_order);
    RUN(test_composite);
    RUN(test_inverse);
    RUN(test_quaternion);
    RUN(test_look_at);
    RUN(test_projection);
    RUN(test_normal_matrix);
    return test_summary("test_matrix");
}
