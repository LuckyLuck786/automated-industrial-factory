#ifndef FACTORY_SSAO_H
#define FACTORY_SSAO_H

/*
 * Screen-space ambient occlusion (feature 09), all at half the 3D viewport's
 * resolution and all before the window framebuffer is cleared:
 *   1. prepass  - view-space normal (RGB10_A2) and linear depth (R32F) of opaque
 *                 and alpha-tested geometry. The geometry walk is the renderer's
 *                 colour pass run with the SSAO prepass shader variants.
 *   2. SSAO     - 16-sample normal-oriented hemisphere kernel rotated by a 4x4
 *                 noise texture, range check and depth bias; single channel.
 *   3. blur     - 4x4 depth-aware box blur (cancels the 4x4 noise tile).
 * The main pass samples ssao_result() with screen coordinates and darkens the
 * ambient term.
 */

#include <stdbool.h>

#include "matrix.h"
#include "ssao_kernel.h"

#define SSAO_RADIUS 0.5f        /* hemisphere radius, metres */
#define SSAO_BIAS 0.03f         /* depth bias against self-occlusion, metres */
#define SSAO_POWER 1.4f         /* contrast: ao = (1 - occlusion)^power */
#define SSAO_SKY_DEPTH 1.0e5f   /* linear-depth clear value: no geometry */
#define SSAO_BLUR_DEPTH_TOLERANCE 0.05f /* blur neighbour weight falls to 0 at 5% depth difference */

typedef struct {
    unsigned prog_ssao, prog_blur, vao;
    unsigned prepass_fbo, normal_tex, depth_tex, depth_rb;
    unsigned ao_fbo, ao_tex;     /* raw, noisy */
    unsigned blur_fbo, blur_tex; /* blurred: the result */
    unsigned noise_tex;
    int width, height;           /* half-resolution target size, 0 = not allocated */
    Vec3 kernel[SSAO_KERNEL_SIZE];
    int loc_kernel, loc_projection, loc_radius, loc_bias, loc_power, loc_sky;
    int loc_blur_tolerance, loc_blur_sky;
} Ssao;

bool ssao_init(Ssao *s, const char *root_dir);
void ssao_shutdown(Ssao *s);
/* Resize the targets to half of viewport_w x viewport_h if needed, bind the prepass
 * framebuffer, set its viewport and depth state and clear it. */
bool ssao_begin_prepass(Ssao *s, int viewport_w, int viewport_h);
/* SSAO and blur passes from the prepass targets. Leaves framebuffer 0 bound. */
void ssao_compute(Ssao *s, Mat4 projection);
unsigned ssao_result(const Ssao *s);

#endif
