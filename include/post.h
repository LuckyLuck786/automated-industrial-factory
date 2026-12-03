#ifndef FACTORY_POST_H
#define FACTORY_POST_H

/*
 * Post-processing (feature 10): HDR scene target, bloom, floor reflections and
 * the final tone-mapped composite.
 *
 * Per frame:
 *   post_begin_scene   bind the off-screen 4x multisampled HDR target
 *                      (R11F_G11F_B10F colour + 24-bit depth, viewport sized)
 *   ... the renderer draws sky, opaque, transparent, effects, depth-tested lines ...
 *   post_end_scene     resolve (glBlitFramebuffer) to single-sample textures, then the
 *                      half-resolution floor reflections and the bloom chain
 *   (the window framebuffer is cleared here)
 *   post_composite     full-screen triangle into the window viewport: scene +
 *                      reflections + bloom, ACES tone mapping and gamma
 *
 * Every off-screen pass runs inside post_end_scene, so nothing switches
 * framebuffers between the window clear and the end of the interface.
 */

#include <stdbool.h>

#include "matrix.h"

#define POST_MSAA_SAMPLES 4
#define POST_BLOOM_LEVELS 5

typedef struct {
    bool tonemap;     /* false for the debug views (normals, depth, albedo): shown as written */
    bool bloom;       /* soft-knee bright pass + downsample / upsample chain */
    bool reflections; /* screen-space reflections on the floor plane */
    Mat4 view, projection;
} PostFrame;

typedef struct {
    int width, height; /* scene target size = 3D viewport size in pixels */
    unsigned msaa_fbo, msaa_color_rb, msaa_depth_rb;
    unsigned resolve_fbo, color_tex, depth_tex; /* resolved single-sample scene (other passes may sample) */
    unsigned bloom_fbo[POST_BLOOM_LEVELS], bloom_tex[POST_BLOOM_LEVELS];
    int bloom_w[POST_BLOOM_LEVELS], bloom_h[POST_BLOOM_LEVELS];
    unsigned ssr_fbo, ssr_tex;
    int ssr_w, ssr_h;
    unsigned prog_down, prog_up, prog_ssr, prog_composite;
    unsigned vao;
    bool bloom_ready, ssr_ready; /* produced this frame */
} PostFX;

bool post_init(PostFX *p, const char *root_dir);
void post_shutdown(PostFX *p);
/* (Re)creates the targets when the size changes; binds the multisampled target
 * with viewport (0, 0, w, h) and clears it. Returns false if the targets cannot be built. */
bool post_begin_scene(PostFX *p, int w, int h);
void post_end_scene(PostFX *p, const PostFrame *f);
/* Draws into the currently bound framebuffer and viewport (the window's 3D view). */
void post_composite(PostFX *p, const PostFrame *f);

#endif
