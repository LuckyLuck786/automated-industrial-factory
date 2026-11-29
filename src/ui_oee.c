/*
 * ui_oee.c - dashboard page "OEE AND MAINTENANCE" (placeholder until feature 6 is built).
 */
#include "application.h"

void dashboard_page_oee(Application *app, Rect area)
{
    UI *ui = &app->ui;
    ui_panel(ui, area, "OEE AND MAINTENANCE");
    ui_text(ui, area.x + 16, area.y + 40, FONT_BODY, UI_TEXT_DIM, "This page is not built yet.");
}
