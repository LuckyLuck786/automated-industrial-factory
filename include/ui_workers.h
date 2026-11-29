#ifndef FACTORY_UI_WORKERS_H
#define FACTORY_UI_WORKERS_H

/* Workers and robot safety in the interface (src/ui_workers.c). */

#include "application.h"

/* Robot Lab: safety state of one robot. Draws at y and returns the next free y. */
float ui_workers_robot_safety(Application *app, int robot, float x, float y, float w);
/* Robot Lab 3D overlay: separation rings around the robot base and lines to nearby people. */
void ui_workers_lab_overlay(Application *app, int robot);
/* Overview: name, task and location of every worker. */
void ui_workers_panel(Application *app, Rect r);

#endif
