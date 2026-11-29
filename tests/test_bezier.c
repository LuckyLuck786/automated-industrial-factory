/* Unit tests: cubic Bezier evaluation, derivative and arc length. */
#include "bezier.h"
#include "test_common.h"

static Bezier3 sample_curve(void)
{
    return bezier_make(vec3(0, 0, 0), vec3(1, 2, 0), vec3(3, 2, 1), vec3(4, 0, 1));
}

static void test_endpoints(void)
{
    Bezier3 b = sample_curve();
    CHECK_VEC3(bezier_eval(&b, 0.0f), 0, 0, 0, 1e-6f);
    CHECK_VEC3(bezier_eval(&b, 1.0f), 4, 0, 1, 1e-6f);
    /* B(0.5) = (P0 + 3 P1 + 3 P2 + P3) / 8 */
    CHECK_VEC3(bezier_eval(&b, 0.5f), 2.0f, 1.5f, 0.5f, 1e-6f);
}

static void test_casteljau_matches_bernstein(void)
{
    Bezier3 b = sample_curve();
    for (int i = 0; i <= 20; ++i) {
        float t = (float)i / 20.0f;
        Vec3 a = bezier_eval(&b, t), c = bezier_eval_casteljau(&b, t);
        CHECK_VEC3(a, c.x, c.y, c.z, 1e-5f);
    }
}

static void test_tangent(void)
{
    Bezier3 b = sample_curve();
    /* End tangents are 3 (P1 - P0) and 3 (P3 - P2). */
    CHECK_VEC3(bezier_tangent(&b, 0.0f), 3, 6, 0, 1e-5f);
    CHECK_VEC3(bezier_tangent(&b, 1.0f), 3, -6, 0, 1e-5f);
    /* Central finite difference agrees with the analytic derivative. */
    float t = 0.37f, h = 1e-3f;
    Vec3 fd = vec3_scale(vec3_sub(bezier_eval(&b, t + h), bezier_eval(&b, t - h)), 0.5f / h);
    Vec3 an = bezier_tangent(&b, t);
    CHECK_VEC3(fd, an.x, an.y, an.z, 2e-2f);
}

static void test_straight_line_length(void)
{
    Bezier3 line = bezier_make(vec3(0, 0, 0), vec3(1, 0, 0), vec3(2, 0, 0), vec3(3, 0, 0));
    CHECK_NEAR(bezier_length(&line, 50), 3.0f, 1e-4f);
}

static void test_arc_length_parameterisation(void)
{
    BezierPath path;
    bezier_path_init(&path, sample_curve());
    CHECK(path.length > vec3_distance(vec3(0, 0, 0), vec3(4, 0, 1)));
    /* Equal distance steps give (almost) equal chord lengths. */
    float step = path.length / 10.0f;
    float first = vec3_distance(bezier_path_point_at_distance(&path, 0), bezier_path_point_at_distance(&path, step));
    for (int i = 1; i < 10; ++i) {
        float d = vec3_distance(bezier_path_point_at_distance(&path, step * (float)i),
                                bezier_path_point_at_distance(&path, step * (float)(i + 1)));
        CHECK_NEAR(d, first, 0.02f);
    }
    float prev = -1.0f;
    for (int i = 0; i <= 40; ++i) {
        float t = bezier_path_param_at_distance(&path, path.length * (float)i / 40.0f);
        CHECK(t >= prev);
        prev = t;
    }
}

static void test_easing_and_1d(void)
{
    CHECK_NEAR(ease_smoothstep(0.0f), 0.0f, 1e-6f);
    CHECK_NEAR(ease_smoothstep(0.5f), 0.5f, 1e-6f);
    CHECK_NEAR(ease_smoothstep(1.0f), 1.0f, 1e-6f);
    CHECK_NEAR(ease_smootherstep(0.5f), 0.5f, 1e-6f);
    CHECK_NEAR(bezier_eval_1d(1, 3, 3, 1, 0.5f), 2.5f, 1e-6f);
}

int main(void)
{
    RUN(test_endpoints);
    RUN(test_casteljau_matches_bernstein);
    RUN(test_tangent);
    RUN(test_straight_line_length);
    RUN(test_arc_length_parameterisation);
    RUN(test_easing_and_1d);
    return test_summary("test_bezier");
}
