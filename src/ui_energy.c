/*
 * ui_energy.c - dashboard page "ENERGY" (placeholder until feature 7 is built).
 */
#include "application.h"

void dashboard_page_energy(Application *app, Rect area)
{
    UI *ui = &app->ui;
    ui_panel(ui, area, "ENERGY");
    ui_text(ui, area.x + 16, area.y + 40, FONT_BODY, UI_TEXT_DIM, "This page is not built yet.");
}
