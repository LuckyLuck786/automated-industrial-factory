#ifndef FACTORY_VIDEO_WALL_H
#define FACTORY_VIDEO_WALL_H

/*
 * Feature 12: live control-room video wall and andon board (render-to-texture).
 *
 * Each display is a framebuffer object with an sRGB RGBA8 colour texture. The
 * content is drawn with the immediate-mode UI (a second UI context baked at a
 * fixed scale) at VIDEO_WALL_UPDATE_HZ, not every frame, followed by a mipmap
 * rebuild so the screens stay crisp and alias-free from far away (trilinear
 * filtering). The textures are bound as per-node emissive maps of the screen
 * nodes (ModelNode.emissive_texture_override).
 *
 * Call video_wall_update before renderer_draw: it switches framebuffers, so it
 * must not run between the window clear and the end of the interface.
 */

#include <stdbool.h>

#include "camera.h"
#include "factory_scene.h"
#include "simulation.h"
#include "ui.h"
#include "videowall_layout.h"

#define VIDEO_WALL_UPDATE_HZ 8.0f /* screen refresh rate (frames of the 3D view are not re-rendered) */

typedef enum { VW_TARGET_WALL, VW_TARGET_ANDON, VW_TARGET_COUNT } VwTarget;

typedef struct {
    UI ui;                          /* own UI context: own vertex buffer, font atlas at VW_UI_SCALE */
    unsigned fbo[VW_TARGET_COUNT];
    unsigned tex[VW_TARGET_COUNT];
    int width[VW_TARGET_COUNT], height[VW_TARGET_COUNT]; /* texels */
    VwSchedule schedule;
    long updates;
} VideoWall;

bool video_wall_init(VideoWall *vw, const char *root_dir);
void video_wall_shutdown(VideoWall *vw);
/* Bind the textures to the screen nodes found by scene_load. */
void video_wall_bind(const VideoWall *vw, FactoryScene *scene);
/* Re-render the screens when the schedule is due (wall-clock seconds). */
void video_wall_update(VideoWall *vw, const Simulation *sim, double now);
/* Close camera on a screen for screenshots: VW_TARGET_WALL or VW_TARGET_ANDON. */
void video_wall_camera(const FactoryScene *scene, VwTarget target, Camera *cam);

#endif
