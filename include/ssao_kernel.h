#ifndef FACTORY_SSAO_KERNEL_H
#define FACTORY_SSAO_KERNEL_H

/*
 * Sample sets for screen-space ambient occlusion (pure functions, no OpenGL).
 *
 * Kernel: SSAO_KERNEL_SIZE offsets inside the unit hemisphere around +Z
 * (tangent space, +Z = surface normal). Sample i is scaled by
 * s(i) = lerp(SSAO_KERNEL_MIN_SCALE, 1, (i / n)^2), so samples cluster near
 * the shaded point, where occluders matter most.
 *
 * Noise: SSAO_NOISE_SIZE unit vectors in the tangent plane (z = 0). Tiled
 * 4 x 4 over the screen they rotate the kernel about the normal per pixel,
 * trading banding for high-frequency noise that a 4 x 4 blur removes.
 *
 * Both are deterministic for a given seed (xorshift32).
 */

#include <stdbool.h>
#include <stdint.h>

#include "matrix.h"

#define SSAO_KERNEL_SIZE 16
#define SSAO_NOISE_DIM 4
#define SSAO_NOISE_SIZE (SSAO_NOISE_DIM * SSAO_NOISE_DIM)
#define SSAO_KERNEL_MIN_SCALE 0.1f /* scale of the innermost sample */
#define SSAO_KERNEL_MIN_COS 0.15f  /* samples stay at least ~8.6 degrees above the tangent plane */
#define SSAO_KERNEL_SEED 0x5A0C0DE1u
#define SSAO_NOISE_SEED 0x9E3779B9u

/* Length scale of sample `index` of `count`: lerp(SSAO_KERNEL_MIN_SCALE, 1, (index / count)^2). */
float ssao_kernel_scale(int index, int count);

/* Fill out[0..count-1] with hemisphere samples (z >= SSAO_KERNEL_MIN_COS * length,
 * length <= ssao_kernel_scale(i, count) <= 1). Fails (message, false) for count < 1,
 * a NULL buffer or seed 0 (xorshift32 would stay at 0). */
bool ssao_kernel_generate(Vec3 *out, int count, uint32_t seed);

/* Fill out[0..count-1] with unit rotation vectors in the tangent plane (z = 0).
 * Same failure rules as ssao_kernel_generate. */
bool ssao_noise_generate(Vec3 *out, int count, uint32_t seed);

#endif
