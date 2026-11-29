/* Tangent frames for normal mapping: flat quad, handedness, orthogonality. */
#include "tangents.h"
#include "test_common.h"

typedef struct {
    float pos[3], nrm[3], uv[2], tan[4];
} V;

#define STRIDE (sizeof(V) / sizeof(float))

static bool run(V *v, int n, const unsigned *idx, int ni)
{
    return tangents_compute(n, STRIDE, v[0].pos, v[0].nrm, v[0].uv, ni, idx, v[0].tan);
}

static void flat_quad(void)
{
    /* Floor quad, normal +Y, u along +X, v along -Z: T = +X, B = -Z = n x T, so w = +1. */
    V v[4] = {
        {{0, 0, 0}, {0, 1, 0}, {0, 0}, {0}}, {{2, 0, 0}, {0, 1, 0}, {1, 0}, {0}},
        {{2, 0, -2}, {0, 1, 0}, {1, 1}, {0}}, {{0, 0, -2}, {0, 1, 0}, {0, 1}, {0}},
    };
    unsigned idx[6] = {0, 1, 2, 0, 2, 3};
    CHECK(run(v, 4, idx, 6));
    for (int i = 0; i < 4; ++i) {
        CHECK_NEAR(v[i].tan[0], 1.0, 1e-5);
        CHECK_NEAR(v[i].tan[1], 0.0, 1e-5);
        CHECK_NEAR(v[i].tan[2], 0.0, 1e-5);
        CHECK_NEAR(v[i].tan[3], 1.0, 1e-6);
    }
}

static void mirrored_uv_handedness(void)
{
    /* Same quad with u running along -X: tangent flips to -X and w becomes -1. */
    V v[4] = {
        {{0, 0, 0}, {0, 1, 0}, {1, 0}, {0}}, {{2, 0, 0}, {0, 1, 0}, {0, 0}, {0}},
        {{2, 0, -2}, {0, 1, 0}, {0, 1}, {0}}, {{0, 0, -2}, {0, 1, 0}, {1, 1}, {0}},
    };
    unsigned idx[6] = {0, 1, 2, 0, 2, 3};
    CHECK(run(v, 4, idx, 6));
    CHECK_NEAR(v[0].tan[0], -1.0, 1e-5);
    CHECK_NEAR(v[0].tan[3], -1.0, 1e-6);
    /* Rebuilt bitangent w (n x t) must still point along +v, i.e. -Z. */
    Vec3 b = vec3_scale(vec3_cross(vec3(0, 1, 0), vec3(v[0].tan[0], v[0].tan[1], v[0].tan[2])), v[0].tan[3]);
    CHECK_VEC3(b, 0.0, 0.0, -1.0, 1e-5);
}

static void orthogonal_to_smooth_normals(void)
{
    /* Tilted, skewed quad with normals that are not the face normal: every tangent
     * must be unit length and exactly perpendicular to its own vertex normal. */
    V v[4] = {
        {{0, 0, 0}, {0.2f, 1, 0.1f}, {0, 0}, {0}}, {{1.5f, 0.4f, 0.2f}, {-0.1f, 1, 0.3f}, {0.9f, 0.1f}, {0}},
        {{1.8f, 0.9f, -1.2f}, {0.0f, 0.8f, 0.6f}, {1.2f, 1.1f}, {0}}, {{0.1f, 0.5f, -1.0f}, {0.4f, 1, -0.2f}, {0.1f, 0.8f}, {0}},
    };
    unsigned idx[6] = {0, 1, 2, 0, 2, 3};
    CHECK(run(v, 4, idx, 6));
    for (int i = 0; i < 4; ++i) {
        Vec3 n = vec3_normalize(vec3(v[i].nrm[0], v[i].nrm[1], v[i].nrm[2]));
        Vec3 t = vec3(v[i].tan[0], v[i].tan[1], v[i].tan[2]);
        CHECK_NEAR(vec3_length(t), 1.0, 1e-5);
        CHECK_NEAR(vec3_dot(n, t), 0.0, 1e-5);
        CHECK(v[i].tan[3] == 1.0f || v[i].tan[3] == -1.0f);
    }
}

static void degenerate_uvs_fall_back(void)
{
    /* All UVs equal: no gradient, still a unit tangent perpendicular to n. */
    V v[3] = {{{0, 0, 0}, {0, 0, 1}, {0.5f, 0.5f}, {0}}, {{1, 0, 0}, {0, 0, 1}, {0.5f, 0.5f}, {0}},
              {{0, 1, 0}, {0, 0, 1}, {0.5f, 0.5f}, {0}}};
    unsigned idx[3] = {0, 1, 2};
    CHECK(run(v, 3, idx, 3));
    Vec3 t = vec3(v[1].tan[0], v[1].tan[1], v[1].tan[2]);
    CHECK_NEAR(vec3_length(t), 1.0, 1e-5);
    CHECK_NEAR(t.z, 0.0, 1e-5);
}

static void rejects_bad_indices(void)
{
    V v[3] = {{{0}, {0, 1, 0}, {0}, {0}}, {{0}, {0, 1, 0}, {0}, {0}}, {{0}, {0, 1, 0}, {0}, {0}}};
    unsigned idx[3] = {0, 1, 7};
    CHECK(!run(v, 3, idx, 3));
}

int main(void)
{
    RUN(flat_quad);
    RUN(mirrored_uv_handedness);
    RUN(orthogonal_to_smooth_normals);
    RUN(degenerate_uvs_fall_back);
    RUN(rejects_bad_indices);
    return test_summary("tangents");
}
