/* Unit tests: SSAO hemisphere kernel and tangent-plane rotation noise. */
#include "ssao_kernel.h"
#include "test_common.h"

static void test_kernel_in_hemisphere(void)
{
    Vec3 k[SSAO_KERNEL_SIZE];
    CHECK(ssao_kernel_generate(k, SSAO_KERNEL_SIZE, SSAO_KERNEL_SEED));
    for (int i = 0; i < SSAO_KERNEL_SIZE; ++i) {
        float len = vec3_length(k[i]);
        CHECK(k[i].z >= 0.0f);
        CHECK(k[i].z >= SSAO_KERNEL_MIN_COS * len - 1e-6f);
        CHECK(len <= 1.0f + 1e-6f);
        CHECK(len <= ssao_kernel_scale(i, SSAO_KERNEL_SIZE) + 1e-6f);
    }
}

static void test_kernel_scale(void)
{
    CHECK_NEAR(ssao_kernel_scale(0, SSAO_KERNEL_SIZE), SSAO_KERNEL_MIN_SCALE, 1e-6f);
    CHECK(ssao_kernel_scale(SSAO_KERNEL_SIZE - 1, SSAO_KERNEL_SIZE) <= 1.0f);
    for (int i = 1; i < SSAO_KERNEL_SIZE; ++i)
        CHECK(ssao_kernel_scale(i, SSAO_KERNEL_SIZE) > ssao_kernel_scale(i - 1, SSAO_KERNEL_SIZE));
}

/* Samples are scaled toward the origin: the inner half is shorter on average,
 * and over many kernels most samples lie in the inner half of the radius. */
static void test_kernel_distribution(void)
{
    enum { N = 256 };
    Vec3 k[N];
    CHECK(ssao_kernel_generate(k, N, SSAO_KERNEL_SEED));
    double inner = 0.0, outer = 0.0;
    int short_count = 0;
    for (int i = 0; i < N; ++i) {
        float len = vec3_length(k[i]);
        if (i < N / 2) inner += len; else outer += len;
        if (len < 0.5f) short_count++;
    }
    CHECK(inner < outer);
    CHECK(short_count > N / 2);
}

static void test_noise_tangent_plane(void)
{
    Vec3 n[SSAO_NOISE_SIZE];
    CHECK(ssao_noise_generate(n, SSAO_NOISE_SIZE, SSAO_NOISE_SEED));
    for (int i = 0; i < SSAO_NOISE_SIZE; ++i) {
        CHECK_NEAR(n[i].z, 0.0f, 1e-7f);
        CHECK_NEAR(vec3_length(n[i]), 1.0f, 1e-5f);
    }
}

static void test_deterministic_and_invalid(void)
{
    Vec3 a[SSAO_KERNEL_SIZE], b[SSAO_KERNEL_SIZE], c[SSAO_KERNEL_SIZE];
    CHECK(ssao_kernel_generate(a, SSAO_KERNEL_SIZE, 42u));
    CHECK(ssao_kernel_generate(b, SSAO_KERNEL_SIZE, 42u));
    CHECK(ssao_kernel_generate(c, SSAO_KERNEL_SIZE, 43u));
    bool same = true, differs = false;
    for (int i = 0; i < SSAO_KERNEL_SIZE; ++i) {
        same &= a[i].x == b[i].x && a[i].y == b[i].y && a[i].z == b[i].z;
        differs |= a[i].x != c[i].x;
    }
    CHECK(same);
    CHECK(differs);
    CHECK(!ssao_kernel_generate(a, 0, 42u));
    CHECK(!ssao_kernel_generate(a, SSAO_KERNEL_SIZE, 0u));
    CHECK(!ssao_noise_generate(NULL, SSAO_NOISE_SIZE, 42u));
}

int main(void)
{
    RUN(test_kernel_in_hemisphere);
    RUN(test_kernel_scale);
    RUN(test_kernel_distribution);
    RUN(test_noise_tangent_plane);
    RUN(test_deterministic_and_invalid);
    return test_summary("ssao");
}
