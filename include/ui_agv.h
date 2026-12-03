#ifndef FACTORY_UI_AGV_H
#define FACTORY_UI_AGV_H

/* AGV fleet panel: one row per vehicle (task, state, battery bar, speed) and fleet totals. */

#include "agv.h"
#include "ui.h"

void ui_agv_panel(UI *ui, Rect r, const AgvFleet *f);

#endif
