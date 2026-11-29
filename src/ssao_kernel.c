/*
 * ssao_kernel.c - SSAO sample kernel and rotation noise (no OpenGL).
 *
 * Kernel directions are uniform over the hemisphere: points are drawn in the
 * cube [-1,1] x [-1,1] x [0,1] and kept only inside the unit ball (rejection
 * sampling), then normalised. A random length in [0,1] and the per-index
 * scale s(i) = lerp(0.1, 1, (i/n)^2) pull most samples toward the origin.
 */
#include "ssao_kernel.h"

#include <math.h>
#include <stdio.h>

#define SSAO_MIN_LENGTH_SQ 1e-4f /* reject near-zero candidates before normalising */
#define SSAO_RANDOM_SCALE (1.0f / 4294967296.0f)

static uint32_t xorshift32(uint32_t *state)
{
    uint32_t x = *state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *state = x;
    return x;
}

/* Uniform float in [0, 1). */
static float random01(uint32_t *state) { return (float)xorshift32(state) * SSAO_RANDOM_SCALE; }

static bool check_args(const char *what, const Vec3 *out, int count, uint32_t seed)
{
    if (!out || count < 1 || seed == 0) {
        fprintf(stderr, "[ssao] %s: invalid arguments (buffer %s, count %d, seed %u)\n", what,
                out ? "set" : "NULL", count, (unsigned)seed);
        return false;
    }
    return true;
}

float ssao_kernel_scale(int index, int count)
{
    float t = count > 0 ? (float)index / (float)count : 0.0f;
    return SSAO_KERNEL_MIN_SCALE + (1.0f - SSAO_KERNEL_MIN_SCALE) * t * t;
}

bool ssao_kernel_generate(Vec3 *out, int count, uint32_t seed)
{
    if (!check_args("kernel", out, count, seed)) return false;
    uint32_t state = seed;
    for (int i = 0; i < count; ++i) {
        Vec3 d;
        float len2, len;
        do {
            d = vec3(random01(&state) * 2.0f - 1.0f, random01(&state) * 2.0f - 1.0f, random01(&state));
            len2 = vec3_dot(d, d);
            len = sqrtf(len2);
        } while (len2 > 1.0f || len2 < SSAO_MIN_LENGTH_SQ || d.z < SSAO_KERNEL_MIN_COS * len);
        d = vec3_scale(d, 1.0f / len);
        out[i] = vec3_scale(d, random01(&state) * ssao_kernel_scale(i, count));
    }
    return true;
}

bool ssao_noise_generate(Vec3 *out, int count, uint32_t seed)
{
    if (!check_args("noise", out, count, seed)) return false;
    uint32_t state = seed;
    for (int i = 0; i < count; ++i) {
        float a = random01(&state) * 2.0f * MATH_PI;
        out[i] = vec3(cosf(a), sinf(a), 0.0f);
    }
    return true;
}
