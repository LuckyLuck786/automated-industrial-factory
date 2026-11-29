/*
 * ui_orders.c - dashboard page "ORDERS" (placeholder until feature 8 is built).
 */
#include "application.h"

void dashboard_page_orders(Application *app, Rect area)
{
    UI *ui = &app->ui;
    ui_panel(ui, area, "ORDERS");
    ui_text(ui, area.x + 16, area.y + 40, FONT_BODY, UI_TEXT_DIM, "This page is not built yet.");
}
