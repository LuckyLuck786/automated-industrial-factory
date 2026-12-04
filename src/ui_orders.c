/*
 * ui_orders.c - dashboard page "ORDERS": order KPIs, the order book with
 * progress bars, the dispatch rule selector and batching switch, the variant
 * table and a Gantt timeline of the CNC and the cap feeder (run blocks per
 * variant, setup blocks for changeovers). Every number comes from the
 * simulation (src/orders.c).
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "application.h"

#define GAP 10.0f
#define KPI_H 74.0f
#define SIDE_W 520.0f
#define DISPATCH_H 188.0f
#define GANTT_H 172.0f
#define ROW_H 24.0f
#define GANTT_ROW_H 36.0f
#define GANTT_LABEL_W 120.0f
#define GANTT_TICK_S 60.0
#define BOOK_ROWS_MAX 24

static const char *RULE_HELP[DISPATCH_RULE_COUNT] = {
    "First in, first out: orders start in arrival order.",
    "Earliest due date: the order due first starts first.",
    "Shortest processing time: quantity x CNC program time.",
};

static Color state_colour(OrderState st)
{
    switch (st) {
    case ORDER_IN_PRODUCTION: return UI_GREEN;
    case ORDER_LATE: return UI_RED;
    case ORDER_COMPLETED: return UI_TEXT_DIM;
    default: return UI_BLUE;
    }
}

static Color variant_colour(int variant)
{
    const Variant *v = variant_get(variant);
    float c[4];
    cap_colour_rgba(v ? v->cap_colour : 0, c);
    return ui_rgba(c[0], c[1], c[2], 1.0f);
}

/* Seconds as m:ss (sign ignored). */
static void clock_text(char *out, size_t n, double seconds)
{
    int t = (int)floor(fabs(seconds) + 0.5);
    snprintf(out, n, "%d:%02d", t / 60, t % 60);
}

static void kpi(UI *ui, Rect r, const char *label, const char *value, const char *unit, Color c)
{
    ui_fill(ui, r, UI_PANEL);
    ui_frame(ui, r, UI_BORDER, 1.0f);
    ui_text(ui, r.x + 12, r.y + 9, FONT_SMALL, UI_TEXT_DIM, label);
    float vw = ui_text(ui, r.x + 12, r.y + 28, FONT_LARGE, c, value);
    if (unit) ui_text(ui, r.x + 18 + vw, r.y + 44, FONT_SMALL, UI_TEXT_DIM, unit);
}

static void kpi_row(Application *app, Rect r)
{
    UI *ui = &app->ui;
    const Simulation *s = &app->sim;
    OrderKpis k;
    orders_kpis(&s->orders, s->time, s->run_time, &k);
    char v[8][32];
    snprintf(v[0], 32, "%d", k.open);
    snprintf(v[1], 32, "%d", k.completed);
    snprintf(v[2], 32, "%.0f", k.on_time_pct);
    snprintf(v[3], 32, "%.0f", k.avg_lead_time);
    snprintf(v[4], 32, "%.0f", k.avg_tardiness);
    if (!k.completed) /* nothing delivered yet */
        for (int i = 2; i <= 4; ++i) strcpy(v[i], "-");
    snprintf(v[5], 32, "%d / %d", k.cnc_changeovers, k.cap_changeovers);
    snprintf(v[6], 32, "%.1f", k.setup_share);
    snprintf(v[7], 32, "%d", k.wip);
    char late[32];
    snprintf(late, sizeof(late), "%d late", k.late_open);
    const char *labels[8] = {"OPEN ORDERS", "ORDERS COMPLETED", "ON-TIME DELIVERY", "AVG LEAD TIME",
                             "AVG TARDINESS", "CHANGEOVERS CNC / CAP", "CNC SETUP SHARE", "WIP PARTS"};
    const char *units[8] = {late, NULL, "%", "s", "s per order", NULL, "% of run time", "on the line"};
    Color on_time = k.on_time_pct >= 90.0f ? UI_GREEN : k.on_time_pct >= 70.0f ? UI_AMBER : UI_RED;
    Color colours[8] = {k.late_open ? UI_AMBER : UI_TEXT, UI_TEXT, k.completed ? on_time : UI_TEXT_DIM, UI_TEXT,
                        k.avg_tardiness > 0.0f ? UI_AMBER : UI_TEXT, UI_YELLOW, UI_YELLOW, UI_TEXT};
    float tw = (r.w - 7 * GAP) / 8.0f;
    for (int i = 0; i < 8; ++i)
        kpi(ui, ui_rect_make(r.x + (tw + GAP) * (float)i, r.y, tw, r.h), labels[i], v[i], units[i], colours[i]);
}

/* Rows shown: started open orders (oldest start first), then the queue in
 * dispatch order, then completed orders (latest first). */
static int book_rows(const OrderSystem *o, int *rows, int max)
{
    int n = 0;
    bool taken[ORDER_CAPACITY] = {false};
    while (n < max) {
        int best = -1;
        for (int i = 0; i < ORDER_CAPACITY; ++i) {
            const Order *ord = &o->book[i];
            if (taken[i] || !ord->used || ord->started < 0.0 || ord->finished >= 0.0) continue;
            if (best < 0 || ord->started < o->book[best].started) best = i;
        }
        if (best < 0) break;
        taken[best] = true;
        rows[n++] = best;
    }
    n += orders_queue(o, rows + n, max - n);
    while (n < max) {
        int best = -1;
        for (int i = 0; i < ORDER_CAPACITY; ++i) {
            const Order *ord = &o->book[i];
            if (taken[i] || !ord->used || ord->finished < 0.0) continue;
            if (best < 0 || ord->finished > o->book[best].finished) best = i;
        }
        if (best < 0) break;
        taken[best] = true;
        rows[n++] = best;
    }
    return n;
}

static void order_book(Application *app, Rect r)
{
    UI *ui = &app->ui;
    const Simulation *s = &app->sim;
    const OrderSystem *o = &s->orders;
    ui_panel(ui, r, "ORDER BOOK");
    /* Left columns from the left edge, counts and state from the right edge; the bar takes the rest. */
    const float cx[] = {12, 70, 166, 266, 302, 344, 456, r.w - 248, r.w - 200, r.w - 164, r.w - 126};
    const char *head[] = {"ORDER", "CUSTOMER", "SKU", "QTY", "PRIO", "DUE", "PROGRESS (GOOD / WIP)", "GOOD", "WIP",
                          "REJ", "STATE"};
    float y = r.y + 34;
    for (int c = 0; c < 11; ++c) ui_text(ui, r.x + cx[c], y, FONT_SMALL, UI_TEXT_DIM, head[c]);
    y += 20;

    int rows[BOOK_ROWS_MAX];
    int max_rows = (int)((r.y + r.h - 30 - y) / ROW_H);
    if (max_rows > BOOK_ROWS_MAX) max_rows = BOOK_ROWS_MAX;
    int n = book_rows(o, rows, max_rows);
    int next = orders_next_release(o);
    for (int i = 0; i < n; ++i) {
        const Order *ord = &o->book[rows[i]];
        const Variant *v = variant_get(ord->variant);
        OrderState st = order_state(ord, s->time);
        if (i % 2 == 0) ui_fill(ui, ui_rect_make(r.x + 1, y - 4, r.w - 2, ROW_H), ui_alpha(UI_PANEL_DARK, 0.6f));
        if (rows[i] == next) ui_frame(ui, ui_rect_make(r.x + 3, y - 3, r.w - 6, ROW_H - 2), UI_YELLOW, 1.0f);
        Color text = st == ORDER_COMPLETED ? UI_TEXT_DIM : UI_TEXT;
        ui_textf(ui, r.x + cx[0], y, FONT_MONO, text, "%d", ord->id);
        ui_textf(ui, r.x + cx[1], y, FONT_BODY, text, "Customer %02d", ord->customer);
        ui_fill(ui, ui_rect_make(r.x + cx[2], y + 3, 10, 10), variant_colour(ord->variant));
        ui_frame(ui, ui_rect_make(r.x + cx[2], y + 3, 10, 10), UI_BORDER, 1.0f);
        ui_text(ui, r.x + cx[2] + 16, y, FONT_MONO, text, v->sku);
        ui_textf(ui, r.x + cx[3], y, FONT_MONO, text, "%d", ord->quantity);
        ui_textf(ui, r.x + cx[4], y, FONT_MONO, ord->priority == 1 ? UI_AMBER : text, "P%d", ord->priority);

        char clock[16], due[32];
        Color due_c = text;
        if (st == ORDER_COMPLETED) {
            double margin = ord->due - ord->finished;
            clock_text(clock, sizeof(clock), margin);
            snprintf(due, sizeof(due), margin >= 0.0 ? "met, %s spare" : "missed by %s", clock);
            if (margin < 0.0) due_c = UI_AMBER;
        } else {
            double left = ord->due - s->time;
            clock_text(clock, sizeof(clock), left);
            snprintf(due, sizeof(due), left >= 0.0 ? "in %s" : "%s overdue", clock);
            if (left < 0.0) due_c = UI_RED;
        }
        ui_text(ui, r.x + cx[5], y, FONT_SMALL, due_c, due);

        Rect bar = ui_rect_make(r.x + cx[6], y + 2, cx[7] - cx[6] - 16, 12);
        float q = (float)ord->quantity;
        ui_bar(ui, bar, (float)ord->good / q, st == ORDER_COMPLETED ? ui_alpha(UI_GREEN, 0.55f) : UI_GREEN);
        int wip = order_wip(ord);
        if (wip > 0) {
            float x0 = bar.x + bar.w * fminf(1.0f, (float)ord->good / q);
            float w = bar.w * fminf(1.0f, (float)wip / q);
            if (x0 + w > bar.x + bar.w) w = bar.x + bar.w - x0;
            ui_fill(ui, ui_rect_make(x0, bar.y + 1, w, bar.h - 2), ui_alpha(UI_BLUE, 0.75f));
        }
        ui_frame(ui, bar, UI_BORDER, 1.0f);
        ui_textf(ui, r.x + cx[7], y, FONT_MONO, text, "%d/%d", ord->good, ord->quantity);
        ui_textf(ui, r.x + cx[8], y, FONT_MONO, text, "%d", wip);
        ui_textf(ui, r.x + cx[9], y, FONT_MONO, ord->rejected ? UI_RED : text, "%d", ord->rejected);
        ui_text(ui, r.x + cx[10], y, FONT_BOLD, state_colour(st), order_state_name(st));
        y += ROW_H;
    }
    if (n == 0) ui_text(ui, r.x + 12, y, FONT_BODY, UI_TEXT_DIM, "No orders booked. Press Start to run the line.");
    int used = 0;
    for (int i = 0; i < ORDER_CAPACITY; ++i) used += o->book[i].used;
    ui_textf(ui, r.x + 12, r.y + r.h - 22, FONT_SMALL, UI_TEXT_DIM,
             "%d of %d orders in the book shown. Yellow frame: order that gets the next raw part.%s", n, used,
             o->refused ? " Book full: arrivals refused." : "");
}

static void dispatch_panel(Application *app, Rect r)
{
    UI *ui = &app->ui;
    Simulation *s = &app->sim;
    OrderSystem *o = &s->orders;
    ui_panel(ui, r, "DISPATCH");
    float x = r.x + 12, y = r.y + 36, bw = 90;
    ui_text(ui, x, y + 6, FONT_SMALL, UI_TEXT_DIM, "RULE");
    for (int k = 0; k < DISPATCH_RULE_COUNT; ++k) {
        if (ui_button(ui, ui_rect_make(x + 44 + (bw + 6) * (float)k, y, bw, 28), dispatch_rule_name((DispatchRule)k),
                      o->policy.rule == (DispatchRule)k ? BUTTON_SELECTED : BUTTON_NORMAL) &&
            o->policy.rule != (DispatchRule)k) {
            o->policy.rule = (DispatchRule)k;
            sim_log(s, EVENT_INFO, "Dispatch rule set to %s", dispatch_rule_name(o->policy.rule));
        }
    }
    y += 34;
    ui_text(ui, x, y, FONT_SMALL, UI_TEXT, RULE_HELP[o->policy.rule]);
    y += 20;
    char batch[96];
    snprintf(batch, sizeof(batch), "Batch orders of the variant on the line (at most %d in a row)", BATCH_MAX_ORDERS);
    if (ui_toggle(ui, ui_rect_make(x, y, r.w - 24, 22), batch, &o->policy.batching))
        sim_log(s, EVENT_INFO, "Same-variant batching %s", o->policy.batching ? "on" : "off");
    y += 28;

    int next = orders_next_release(o);
    if (next >= 0) {
        const Order *ord = &o->book[next];
        ui_textf(ui, x, y, FONT_BODY, UI_TEXT, "Next raw part: order %d, %s%s", ord->id, variant_get(ord->variant)->sku,
                 ord->released > 0 && order_parts_needed(ord) > 0 && o->current != next ? " (replacement)" : "");
    } else {
        ui_text(ui, x, y, FONT_BODY, UI_TEXT_DIM, "Next raw part: no open order needs one");
    }
    y += 20;
    const Variant *tool = variant_get(o->cnc_variant);
    const StationStatus *cnc = &s->station[STATION_CNC];
    if (cnc->state == MACHINE_SETUP)
        ui_textf(ui, x, y, FONT_BODY, UI_YELLOW, "CNC tool change to %s, pocket %d", tool->sku, tool->tool_pocket);
    else
        ui_textf(ui, x, y, FONT_BODY, UI_TEXT, "CNC tool: %s, pocket %d", tool->sku, tool->tool_pocket);
    y += 20;
    if (o->cap_purging)
        ui_textf(ui, x, y, FONT_BODY, UI_YELLOW, "Cap feeder purging to %s, %.0f s left",
                 cap_colour_name(variant_get(o->cap_target_variant)->cap_colour), CAP_PURGE_TIME - o->cap_timer);
    else
        ui_textf(ui, x, y, FONT_BODY, UI_TEXT, "Cap feeder: %s caps", cap_colour_name(o->cap_colour));
}

static void variant_panel(Application *app, Rect r)
{
    UI *ui = &app->ui;
    const Simulation *s = &app->sim;
    ui_panel(ui, r, "VARIANTS");
    const float cx[] = {12, 108, 196, 280, 360, 462};
    const char *head[] = {"SKU", "HOUSING", "CAP", "PROGRAM", "TOLERANCE", "TOOL"};
    float y = r.y + 34;
    for (int c = 0; c < 6; ++c) ui_text(ui, r.x + cx[c], y, FONT_SMALL, UI_TEXT_DIM, head[c]);
    y += 20;
    for (int k = 0; k < VARIANT_COUNT; ++k) {
        const Variant *v = variant_get(k);
        bool on_line = k == s->orders.cnc_variant; /* tool in the spindle: SKU drawn in yellow */
        if (k % 2 == 0) ui_fill(ui, ui_rect_make(r.x + 1, y - 4, r.w - 2, ROW_H - 2), ui_alpha(UI_PANEL_DARK, 0.6f));
        ui_text(ui, r.x + cx[0], y, FONT_MONO, on_line ? UI_YELLOW : UI_TEXT, v->sku);
        ui_text(ui, r.x + cx[1], y, FONT_BODY, UI_TEXT, product_category_name(v->housing));
        ui_fill(ui, ui_rect_make(r.x + cx[2], y + 3, 10, 10), variant_colour(k));
        ui_frame(ui, ui_rect_make(r.x + cx[2], y + 3, 10, 10), UI_BORDER, 1.0f);
        ui_text(ui, r.x + cx[2] + 16, y, FONT_BODY, UI_TEXT, cap_colour_name(v->cap_colour));
        ui_textf(ui, r.x + cx[3], y, FONT_MONO, UI_TEXT, "%.1f s",
                 s->settings.machining_time * v->program_time / VARIANT_REFERENCE_PROGRAM_TIME);
        ui_textf(ui, r.x + cx[4], y, FONT_MONO, UI_TEXT, "+/-%.2f mm", v->tolerance_mm);
        ui_textf(ui, r.x + cx[5], y, FONT_MONO, UI_TEXT, "T%d", v->tool_pocket);
        y += ROW_H - 2;
    }
    y += 4;
    ui_textf(ui, r.x + 12, y, FONT_SMALL, UI_TEXT_DIM,
             "Tool change %.0f s, cap purge %.0f s. Defects scale with %.2f mm / tolerance.", CNC_SETUP_TIME,
             CAP_PURGE_TIME, VARIANT_NOMINAL_TOLERANCE_MM);
}

static void gantt_panel(Application *app, Rect r)
{
    UI *ui = &app->ui;
    const Simulation *s = &app->sim;
    const OrderSystem *o = &s->orders;
    ui_panel(ui, r, "CHANGEOVER TIMELINE (LAST 5 MINUTES)");
    Rect chart = ui_rect_make(r.x + GANTT_LABEL_W, r.y + 36, r.w - GANTT_LABEL_W - 16, 2 * GANTT_ROW_H + 6);
    double t1 = s->time, t0 = t1 - GANTT_WINDOW_SECONDS;
    float px_per_s = chart.w / (float)GANTT_WINDOW_SECONDS;
    const char *names[GANTT_RESOURCE_COUNT] = {"CNC 01", "CAP FEEDER"};
    for (int res = 0; res < GANTT_RESOURCE_COUNT; ++res) {
        float ry = chart.y + (float)res * (GANTT_ROW_H + 6);
        ui_text(ui, r.x + 12, ry + 10, FONT_BOLD, UI_TEXT, names[res]);
        ui_fill(ui, ui_rect_make(chart.x, ry, chart.w, GANTT_ROW_H), UI_PANEL_DARK);
        ui_frame(ui, ui_rect_make(chart.x, ry, chart.w, GANTT_ROW_H), UI_BORDER, 1.0f);
    }
    for (double tick = ceil(t0 / GANTT_TICK_S) * GANTT_TICK_S; tick <= t1; tick += GANTT_TICK_S) {
        if (tick < 0.0) continue;
        float x = chart.x + (float)(tick - t0) * px_per_s;
        ui_fill(ui, ui_rect_make(x, chart.y, 1, chart.h), ui_alpha(UI_BORDER, 0.8f));
        if (x > chart.x + chart.w - 60) continue; /* keep clear of the "now" label */
        char c[16];
        clock_text(c, sizeof(c), tick);
        ui_text(ui, x + 3, chart.y + chart.h + 2, FONT_SMALL, UI_TEXT_DIM, c);
    }

    double run[GANTT_RESOURCE_COUNT] = {0}, setup[GANTT_RESOURCE_COUNT] = {0};
    int shown = 0;
    for (int i = 0;; ++i) {
        const GanttBlock *b = orders_gantt_block(o, i);
        if (!b) break;
        double a = b->start, e = b->end < 0.0 ? t1 : b->end;
        if (e < t0) continue;
        if (a < t0) a = t0;
        float ry = chart.y + (float)b->resource * (GANTT_ROW_H + 6);
        float x = chart.x + (float)(a - t0) * px_per_s, w = fmaxf(1.0f, (float)(e - a) * px_per_s);
        if (b->kind == GANTT_SETUP) {
            Rect blk = ui_rect_make(x, ry + 3, w, GANTT_ROW_H - 6);
            ui_fill(ui, blk, UI_YELLOW);
            ui_frame(ui, blk, ui_rgba(0.45f, 0.34f, 0.0f, 1.0f), 1.0f);
            if (w > 74) ui_text(ui, x + 4, ry + 10, FONT_SMALL, ui_rgba(0.08f, 0.08f, 0.08f, 1.0f),
                                variant_get(b->variant)->sku);
            setup[b->resource] += e - a;
        } else {
            Rect blk = ui_rect_make(x, ry + 9, w, GANTT_ROW_H - 18);
            ui_fill(ui, blk, ui_alpha(variant_colour(b->variant), 0.85f));
            ui_frame(ui, blk, UI_BORDER, 1.0f);
            run[b->resource] += e - a;
        }
        shown++;
    }
    if (shown == 0)
        ui_text(ui, chart.x + 12, chart.y + 14, FONT_BODY, UI_TEXT_DIM, "No machine activity in the last 5 minutes.");
    ui_fill(ui, ui_rect_make(chart.x + chart.w - 1, chart.y, 2, chart.h + 4), UI_TEXT);
    ui_text_right(ui, chart.x + chart.w, chart.y + chart.h + 2, FONT_SMALL, UI_TEXT, "now");

    float y = chart.y + chart.h + 22, x = r.x + 12;
    double window = t1 - (t0 > 0.0 ? t0 : 0.0);
    ui_textf(ui, x, y, FONT_BODY, UI_TEXT,
             "Window: CNC machining %.0f s, CNC setup %.0f s (%.0f%%), cap purges %.0f s", run[GANTT_CNC],
             setup[GANTT_CNC], window > 0.0 ? 100.0 * setup[GANTT_CNC] / window : 0.0, setup[GANTT_CAP]);
    float lx = r.x + r.w - 470;
    ui_fill(ui, ui_rect_make(lx, y + 3, 22, 10), UI_YELLOW);
    ui_text(ui, lx + 28, y, FONT_SMALL, UI_TEXT_DIM, "setup");
    lx += 80;
    for (int k = 0; k < VARIANT_COUNT; ++k) {
        ui_fill(ui, ui_rect_make(lx, y + 3, 22, 10), variant_colour(k));
        ui_text(ui, lx + 28, y, FONT_SMALL, UI_TEXT_DIM, variant_get(k)->sku);
        lx += 96;
    }
}

void dashboard_page_orders(Application *app, Rect area)
{
    Rect kp = ui_rect_make(area.x, area.y, area.w, KPI_H);
    kpi_row(app, kp);
    /* The order book and the side column take the height left by the KPI row and the timeline. */
    float row2 = area.y + KPI_H + GAP;
    float mid_h = area.h - KPI_H - GANTT_H - 2 * GAP;
    float book_w = area.w - SIDE_W - GAP;
    order_book(app, ui_rect_make(area.x, row2, book_w, mid_h));
    float sx = area.x + book_w + GAP;
    dispatch_panel(app, ui_rect_make(sx, row2, SIDE_W, DISPATCH_H));
    variant_panel(app, ui_rect_make(sx, row2 + DISPATCH_H + GAP, SIDE_W, mid_h - DISPATCH_H - GAP));
    gantt_panel(app, ui_rect_make(area.x, row2 + mid_h + GAP, area.w, GANTT_H));
}
