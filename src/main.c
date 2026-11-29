/*
 * main.c - entry point: command-line options and asset root discovery.
 *
 *   factory                     run the simulation (window)
 *   factory --screen 4          start on a screen (1-6)
 *   factory --screenshots       capture every screen to screenshots/ and exit
 *   factory --selftest 600      run 600 simulated seconds headless and report
 *   factory --frames 300        exit after 300 frames (smoke test)
 *   factory --bench             print the delivered frame rate and GPU cost of fixed views
 *   factory --record demo.mp4   render the cinematic tour to an MP4 (needs ffmpeg on PATH)
 *   factory --root DIR          project directory containing shaders/ and blender/exports/
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "application.h"

#ifndef FACTORY_SOURCE_DIR
#define FACTORY_SOURCE_DIR "."
#endif

static int file_exists(const char *path)
{
    FILE *f = fopen(path, "rb");
    if (!f) return 0;
    fclose(f);
    return 1;
}

static int is_root(const char *dir)
{
    char probe[1200];
    snprintf(probe, sizeof(probe), "%s/shaders/factory.vert", dir);
    return file_exists(probe);
}

static void usage(void)
{
    printf("usage: factory [--root DIR] [--screen 1-6] [--screenshots] [--selftest SECONDS] [--frames N] [--bench]\n"
           "               [--size WIDTHxHEIGHT] [--record FILE.mp4] [--record-seconds N]\n");
}

int main(int argc, char **argv)
{
    AppOptions opt;
    memset(&opt, 0, sizeof(opt));
    opt.width = 1600;
    opt.height = 940;
    opt.record_seconds = 63.0f; /* nine 7-second cinematic shots */
    const char *root = NULL;
    for (int i = 1; i < argc; ++i) {
        const char *a = argv[i];
        bool has_value = i + 1 < argc;
        if (!strcmp(a, "--root") && has_value) root = argv[++i];
        else if (!strcmp(a, "--screen") && has_value) opt.screen = atoi(argv[++i]);
        else if (!strcmp(a, "--screenshots")) opt.screenshots = true;
        else if (!strcmp(a, "--selftest") && has_value) opt.selftest_seconds = (float)atof(argv[++i]);
        else if (!strcmp(a, "--frames") && has_value) opt.frames = atol(argv[++i]);
        else if (!strcmp(a, "--bench")) opt.bench = true;
        else if (!strcmp(a, "--record") && has_value) opt.record_path = argv[++i];
        else if (!strcmp(a, "--record-seconds") && has_value) opt.record_seconds = (float)atof(argv[++i]);
        else if (!strcmp(a, "--size") && has_value) {
            if (sscanf(argv[++i], "%dx%d", &opt.width, &opt.height) != 2 || opt.width < 640 || opt.height < 480) {
                fprintf(stderr, "invalid --size, expected e.g. 1600x940 (minimum 640x480)\n");
                return 2;
            }
        } else if (!strcmp(a, "--help") || !strcmp(a, "-h")) {
            usage();
            return 0;
        } else {
            fprintf(stderr, "unknown or incomplete option: %s\n", a);
            usage();
            return 2;
        }
    }
    if (opt.screen < 0 || opt.screen > SCREEN_COUNT) {
        fprintf(stderr, "--screen must be between 1 and %d\n", SCREEN_COUNT);
        return 2;
    }

    /* Asset root: --root, the executable's folder (installed copy), the current
     * directory, then the source tree the program was built from. */
    char exe_dir[1024];
    snprintf(exe_dir, sizeof(exe_dir), "%s", argv[0]);
    char *slash = strrchr(exe_dir, '/');
    if (!slash) slash = strrchr(exe_dir, '\\');
    if (slash) *slash = '\0';
    else snprintf(exe_dir, sizeof(exe_dir), ".");
    const char *candidates[4] = {root, exe_dir, ".", FACTORY_SOURCE_DIR};
    for (int i = 0; i < 4; ++i) {
        if (candidates[i] && is_root(candidates[i])) {
            opt.root = candidates[i];
            break;
        }
    }
    if (!opt.root) {
        fprintf(stderr, "cannot find the project files (shaders/, blender/exports/). Use --root DIR.\n");
        return 1;
    }
    return app_run(&opt);
}
