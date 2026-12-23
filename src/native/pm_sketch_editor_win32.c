#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <windowsx.h>
#include <math.h>
#include <wchar.h>
#include <stdlib.h>
#include <string.h>
#include "pm_geometry.h"
#include "pm_sketch_editor_win32.h"

#define PM_EDITOR_CLASS L"PatternMapperNativeSketchEditor"
#define PM_TOOL_SELECT 0
#define PM_TOOL_LINE 1
#define PM_TOOL_CIRCLE 2
#define PM_TOOL_ELLIPSE 3
#define PM_TOOL_SPLINE 4
#define PM_TOOL_TRIM 5
#define PM_TOOLBAR_H 42
#define PM_RULER_H 30
#define PM_FOOTER_H 46
#define PM_BOTTOM_UI_H (PM_RULER_H + PM_FOOTER_H)
#define PM_DEFAULT_VIEW_WIDTH_MM 20.0

typedef struct ClipboardSpline {
    uint64_t curve_id;
    size_t count;
    uint64_t* point_ids;
} ClipboardSpline;

typedef struct EditorState {
    PmDocument* doc;
    HWND hwnd;
    HWND line_button, circle_button, ellipse_button, spline_button, trim_button, save_button;
    int saved;
    int tool;
    int has_first;
    int ellipse_stage;
    uint64_t* spline_point_ids;
    size_t spline_point_count, spline_point_capacity;
    double ellipse_major_x, ellipse_major_y;
    uint64_t chain_start_point_id, current_point_id;
    double first_x, first_y;
    double preview_x, preview_y;
    int dragging_pan;
    int pan_x, pan_y;
    int dragging_select;
    int select_start_x, select_start_y;
    int select_current_x, select_current_y;
    int select_ctrl;
    int dragging_move;
    int move_last_x, move_last_y;
    uint64_t* selected_ids;
    size_t selected_count, selected_capacity;
    PmCurveInfo* clipboard_curves;
    size_t clipboard_curve_count;
    PmPointInfo* clipboard_points;
    size_t clipboard_point_count;
    ClipboardSpline* clipboard_splines;
    size_t clipboard_spline_count;
    double clipboard_anchor_x, clipboard_anchor_y;
    int clipboard_wait_base;
    int paste_mode;
    double paste_cursor_x, paste_cursor_y;
    int snap_active;
    int origin_snap_enabled; /* F3 toggles optional 0,0 snap for first line point */
    int snap_kind; /* 1 endpoint, 2 midpoint, 3 center, 4 intersection, 5 horizontal, 6 vertical, 7 diagonal */
    double snap_x, snap_y;
    int guide_x_active, guide_y_active; /* dynamic inference guides */
    double guide_x, guide_y;
    double view_x, view_y;
    double pixels_per_mm;
    int client_w, client_h;
    int user_zoomed;
} EditorState;

static EditorState g;
static PmDocument* g_saved_document;
static const wchar_t* g_status = L"Режим выбора. F3 — привязка первой точки линии к началу координат 0,0.";

static double clampd(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }
static POINT world_to_screen(double x, double y) {
    POINT p;
    p.x = (LONG)(g.client_w * 0.5 + (x - g.view_x) * g.pixels_per_mm);
    p.y = (LONG)(PM_TOOLBAR_H + (g.client_h - PM_TOOLBAR_H - PM_BOTTOM_UI_H) * 0.5 - (y - g.view_y) * g.pixels_per_mm);
    return p;
}
static void screen_to_world(int sx, int sy, double* x, double* y) {
    *x = ((double)sx - g.client_w * 0.5) / g.pixels_per_mm + g.view_x;
    *y = ((double)(PM_TOOLBAR_H + (g.client_h - PM_TOOLBAR_H - PM_BOTTOM_UI_H) * 0.5) - sy) / g.pixels_per_mm + g.view_y;
}
static double grid_step(void) {
    double target = 70.0 / g.pixels_per_mm;
    double power = pow(10.0, floor(log10(target)));
    double n = target / power;
    return (n < 2.0 ? 1.0 : (n < 5.0 ? 2.0 : 5.0)) * power;
}
static void draw_grid(HDC dc) {
    RECT rc = { 0, PM_TOOLBAR_H, g.client_w, g.client_h - PM_BOTTOM_UI_H };
    HBRUSH bg = CreateSolidBrush(RGB(250, 250, 250));
    FillRect(dc, &rc, bg); DeleteObject(bg);
    double step = grid_step();
    double left, top, right, bottom;
    screen_to_world(0, PM_TOOLBAR_H, &left, &top);
    screen_to_world(g.client_w, g.client_h - PM_BOTTOM_UI_H, &right, &bottom);
    HPEN minor = CreatePen(PS_SOLID, 1, RGB(232, 235, 239));
    HPEN major = CreatePen(PS_SOLID, 1, RGB(210, 216, 224));
    HPEN axis = CreatePen(PS_SOLID, 1, RGB(150, 160, 174));
    for (double x = floor(left / step) * step; x <= right; x += step) {
        POINT a = world_to_screen(x, top), b = world_to_screen(x, bottom);
        SelectObject(dc, (fabs(x) < step * 1e-6) ? axis : (fmod(fabs(x / step), 5.0) < 1e-6 ? major : minor));
        MoveToEx(dc, a.x, a.y, NULL); LineTo(dc, b.x, b.y);
    }
    for (double y = floor(bottom / step) * step; y <= top; y += step) {
        POINT a = world_to_screen(left, y), b = world_to_screen(right, y);
        SelectObject(dc, (fabs(y) < step * 1e-6) ? axis : (fmod(fabs(y / step), 5.0) < 1e-6 ? major : minor));
        MoveToEx(dc, a.x, a.y, NULL); LineTo(dc, b.x, b.y);
    }
    DeleteObject(minor); DeleteObject(major); DeleteObject(axis);
}
static void draw_ruler(HDC dc) {
    RECT rc = { 0, g.client_h - PM_BOTTOM_UI_H, g.client_w, g.client_h - PM_FOOTER_H };
    HBRUSH bg = CreateSolidBrush(RGB(238, 241, 245));
    FillRect(dc, &rc, bg); DeleteObject(bg);
    HPEN border = CreatePen(PS_SOLID, 1, RGB(180, 187, 197));
    HGDIOBJ old_pen = SelectObject(dc, border);
    MoveToEx(dc, 0, rc.top, NULL); LineTo(dc, g.client_w, rc.top);
    double step = grid_step();
    double left, top, right, bottom;
    screen_to_world(0, PM_TOOLBAR_H, &left, &top);
    screen_to_world(g.client_w, g.client_h - PM_BOTTOM_UI_H, &right, &bottom);
    int base_y = rc.top + 1;
    HPEN ticks = CreatePen(PS_SOLID, 1, RGB(125, 135, 148));
    SelectObject(dc, ticks);
    SetBkMode(dc, TRANSPARENT);
    SetTextColor(dc, RGB(65, 72, 82));
    for (double x = floor(left / step) * step; x <= right + step * 0.001; x += step) {
        POINT pt = world_to_screen(x, 0.0);
        int major = (fabs(x / (step * 5.0) - round(x / (step * 5.0))) < 1e-6);
        MoveToEx(dc, pt.x, base_y, NULL);
        LineTo(dc, pt.x, base_y + (major ? 13 : 6));
        if (major) {
            wchar_t label[32];
            double rounded = fabs(x) < step * 1e-7 ? 0.0 : x;
            if (fabs(rounded - round(rounded)) < 1e-6) swprintf(label, 32, L"%.0f", rounded);
            else swprintf(label, 32, L"%.2f", rounded);
            TextOutW(dc, pt.x + 3, base_y + 12, label, (int)wcslen(label));
        }
    }
    SetTextColor(dc, RGB(90, 98, 110));
    TextOutW(dc, g.client_w - 25, rc.top + 7, L"mm", 2);
    SelectObject(dc, old_pen);
    DeleteObject(border); DeleteObject(ticks);
}
static void draw_footer(HDC dc) {
    RECT rc = { 0, g.client_h - PM_FOOTER_H, g.client_w, g.client_h };
    HBRUSH bg = CreateSolidBrush(RGB(242, 244, 247));
    FillRect(dc, &rc, bg);
    DeleteObject(bg);
    HPEN border = CreatePen(PS_SOLID, 1, RGB(180, 187, 197));
    HGDIOBJ old_pen = SelectObject(dc, border);
    MoveToEx(dc, 0, rc.top, NULL);
    LineTo(dc, g.client_w, rc.top);
    SelectObject(dc, old_pen);
    DeleteObject(border);
}
static int find_point(PmDocument* d, uint64_t id, PmPointInfo* out) {
    uint64_t count = 0; if (!pm_get_point_count(d, &count)) return 0;
    for (uint64_t i = 0; i < count; ++i) { PmPointInfo p; if (pm_get_point(d, i, &p) && p.id == id) { *out = p; return 1; } }
    return 0;
}
static int is_selected(uint64_t id) {
    size_t i; for (i = 0; i < g.selected_count; ++i) if (g.selected_ids[i] == id) return 1;
    return 0;
}
static int set_selected(uint64_t id, int selected) {
    size_t i;
    for (i = 0; i < g.selected_count; ++i) if (g.selected_ids[i] == id) {
        if (!selected) { g.selected_ids[i] = g.selected_ids[g.selected_count - 1]; --g.selected_count; }
        return 1;
    }
    if (!selected) return 1;
    if (g.selected_count == g.selected_capacity) {
        size_t cap = g.selected_capacity ? g.selected_capacity * 2 : 16;
        uint64_t* p = (uint64_t*)realloc(g.selected_ids, cap * sizeof(uint64_t));
        if (!p) return 0;
        g.selected_ids = p; g.selected_capacity = cap;
    }
    g.selected_ids[g.selected_count++] = id; return 1;
}
static void clear_selection(void) { g.selected_count = 0; }
static double point_segment_distance(double px, double py, double ax, double ay, double bx, double by) {
    double dx = bx - ax, dy = by - ay, len2 = dx * dx + dy * dy, t;
    if (len2 <= 1e-18) return hypot(px - ax, py - ay);
    t = ((px - ax) * dx + (py - ay) * dy) / len2; t = clampd(t, 0.0, 1.0);
    return hypot(px - (ax + t * dx), py - (ay + t * dy));
}
static int line_line_intersection(double ax, double ay, double bx, double by, double cx, double cy, double dx, double dy, double* ix, double* iy) {
    double den = (ax - bx) * (cy - dy) - (ay - by) * (cx - dx);
    double t, u;
    if (fabs(den) < 1e-12) return 0;
    t = ((ax - cx) * (cy - dy) - (ay - cy) * (cx - dx)) / den;
    u = -((ax - bx) * (ay - cy) - (ay - by) * (ax - cx)) / den;
    if (t < -1e-9 || t > 1.0 + 1e-9 || u < -1e-9 || u > 1.0 + 1e-9) return 0;
    *ix = ax + t * (bx - ax); *iy = ay + t * (by - ay); return 1;
}
static void consider_snap(double x, double y, int kind, double wx, double wy, double* best, double* bx, double* by, int* bk) {
    double d = hypot(x - wx, y - wy);
    if (d < *best) { *best = d; *bx = x; *by = y; *bk = kind; }
}
/* Геометрические привязки: конец, середина, центр и пересечение. */
static void apply_snap(int sx, int sy, double* wx, double* wy) {
    uint64_t nc = 0; double best = 12.0 / g.pixels_per_mm, bx = *wx, by = *wy; int bk = 0;
    PmPointInfo* points = NULL; size_t pn = 0, pc = 0;
    PmCurveInfo* curves = NULL; size_t cn = 0, cc = 0;
    pm_get_curve_count(g.doc, &nc);
    if (nc) { curves = (PmCurveInfo*)malloc((size_t)nc * sizeof(PmCurveInfo)); if (curves) for (uint64_t i = 0;i < nc;i++) { PmCurveInfo c; if (pm_get_curve(g.doc, i, &c)) curves[cn++] = c; } }
    /* Endpoints and circle centers are model points. */
    { uint64_t np = 0; if (pm_get_point_count(g.doc, &np) && np) { points = (PmPointInfo*)malloc((size_t)np * sizeof(PmPointInfo)); if (points) for (uint64_t i = 0;i < np;i++) { PmPointInfo q; if (pm_get_point(g.doc, i, &q)) points[pn++] = q; } } }
    for (size_t i = 0;i < pn;i++) consider_snap(points[i].x, points[i].y, 1, *wx, *wy, &best, &bx, &by, &bk);
    for (size_t i = 0;i < cn;i++) if (curves[i].kind == PM_CURVE_LINE) {
        PmPointInfo a, b; if (find_point(g.doc, curves[i].point_a, &a) && find_point(g.doc, curves[i].point_b, &b))
            consider_snap((a.x + b.x) * 0.5, (a.y + b.y) * 0.5, 2, *wx, *wy, &best, &bx, &by, &bk);
    }
    for (size_t i = 0;i < cn;i++) if (curves[i].kind == PM_CURVE_CIRCLE) {
        PmPointInfo c; if (find_point(g.doc, curves[i].point_a, &c)) consider_snap(c.x, c.y, 3, *wx, *wy, &best, &bx, &by, &bk);
    }
    /* Finite line-line intersections. */
    for (size_t i = 0;i < cn;i++) if (curves[i].kind == PM_CURVE_LINE) {
        PmPointInfo a, b; if (!find_point(g.doc, curves[i].point_a, &a) || !find_point(g.doc, curves[i].point_b, &b)) continue;
        for (size_t j = i + 1;j < cn;j++) if (curves[j].kind == PM_CURVE_LINE) {
            PmPointInfo c, d; double x, y;
            if (find_point(g.doc, curves[j].point_a, &c) && find_point(g.doc, curves[j].point_b, &d) && line_line_intersection(a.x, a.y, b.x, b.y, c.x, c.y, d.x, d.y, &x, &y))
                consider_snap(x, y, 4, *wx, *wy, &best, &bx, &by, &bk);
        }
    }
    free(points); free(curves);
    g.snap_active = (bk != 0); g.snap_kind = bk; g.snap_x = bx; g.snap_y = by;
    if (bk) { *wx = bx; *wy = by; }
}
/* Необязательная привязка первой точки цепочки к глобальному началу координат.
   F3 включает/выключает её; существующая геометрия имеет более высокий приоритет. */
static void apply_origin_snap(int sx, int sy, double* wx, double* wy) {
    if (!g.origin_snap_enabled || g.tool != PM_TOOL_LINE || g.has_first || g.snap_active) return;
    POINT o = world_to_screen(0.0, 0.0);
    if (hypot((double)(sx - o.x), (double)(sy - o.y)) <= 12.0) {
        *wx = 0.0; *wy = 0.0;
        g.snap_active = 1; g.snap_kind = 8; g.snap_x = 0.0; g.snap_y = 0.0;
    }
}
/* Угловая привязка совмещается с динамическими направляющими.
   Если активна одна направляющая, ищем её пересечение с каждым из 8 лучей
   из начальной точки. Если активны обе — проверяем их общую точку. */
static void apply_line_angle_snap(int sx, int sy, double* wx, double* wy) {
    if (!g.has_first || !(g.tool == PM_TOOL_LINE ||
        (g.tool == PM_TOOL_ELLIPSE && g.ellipse_stage == 1))) return;
    /* Обычные точные привязки к существующей геометрии имеют приоритет.
       Направляющие (10..12) не блокируют угловую привязку. */
    if (g.snap_active && g.snap_kind >= 1 && g.snap_kind <= 4) return;

    const double angles[8] = { 0.0,0.7853981633974483,1.5707963267948966,2.356194490192345,
                            3.141592653589793,3.9269908169872414,4.71238898038469,5.497787143782138 };
    double best_d = 12.001, best_x = *wx, best_y = *wy;
    int found = 0, best_kind = 7;

    if (g.guide_x_active || g.guide_y_active) {
        if (g.guide_x_active && g.guide_y_active) {
            double cx = g.guide_x, cy = g.guide_y;
            double dx = cx - g.first_x, dy = cy - g.first_y;
            double len = hypot(dx, dy);
            if (len > 1e-9) {
                double a = atan2(dy, dx), err = 1e9;
                for (int i = 0;i < 8;i++) {
                    double e = fabs(remainder(a - angles[i], 6.283185307179586));
                    if (e < err) err = e;
                }
                POINT cp = world_to_screen(cx, cy);
                double cursor_d = hypot((double)sx - cp.x, (double)sy - cp.y);
                if (fabs(len * sin(err)) * g.pixels_per_mm <= 12.0 && cursor_d <= 12.0) {
                    best_x = cx; best_y = cy; best_d = cursor_d; found = 1;
                }
            }
        }
        else {
            for (int i = 0;i < 8;i++) {
                double dx = cos(angles[i]), dy = sin(angles[i]), t;
                if (g.guide_x_active) {
                    if (fabs(dx) < 1e-9) continue;
                    t = (g.guide_x - g.first_x) / dx;
                }
                else {
                    if (fabs(dy) < 1e-9) continue;
                    t = (g.guide_y - g.first_y) / dy;
                }
                if (t < 0.0) continue;
                double cx = g.first_x + t * dx, cy = g.first_y + t * dy;
                POINT cp = world_to_screen(cx, cy);
                double d = hypot((double)sx - cp.x, (double)sy - cp.y);
                if (d < best_d) { best_d = d; best_x = cx; best_y = cy; found = 1; }
            }
        }
        if (found) {
            *wx = best_x; *wy = best_y; g.snap_active = 1;
            g.snap_x = best_x; g.snap_y = best_y;
            {
                double dx = best_x - g.first_x, dy = best_y - g.first_y;
                double a = atan2(dy, dx);
                if (fabs(sin(a)) < 1e-8) g.snap_kind = 5;
                else if (fabs(cos(a)) < 1e-8) g.snap_kind = 6;
                else g.snap_kind = 7;
            }
        }
        return;
    }

    /* Без направляющих — обычная угловая привязка по расстоянию до луча. */
    {
        double dx = *wx - g.first_x, dy = *wy - g.first_y, len = hypot(dx, dy);
        if (len < 1e-9) return;
        double a = atan2(dy, dx), best_err = 1e9, best_a = 0.0;
        for (int i = 0;i < 8;i++) { double e = fabs(remainder(a - angles[i], 6.283185307179586)); if (e < best_err) { best_err = e;best_a = angles[i]; } }
        if (fabs(len * sin(best_err)) <= 12.0 / g.pixels_per_mm) {
            *wx = g.first_x + len * cos(best_a); *wy = g.first_y + len * sin(best_a);
            g.snap_active = 1; g.snap_x = *wx; g.snap_y = *wy;
            if (fabs(sin(best_a)) < 1e-8) g.snap_kind = 5;
            else if (fabs(cos(best_a)) < 1e-8) g.snap_kind = 6;
            else g.snap_kind = 7;
        }
    }
}
/* Для третьей точки эллипса курсор проецируется на ось,
   перпендикулярную большой полуоси. Дополнительно есть динамическое
   равенство полуосей (окружность) с визуальным маркером. */
static void apply_ellipse_minor_snap(int sx, int sy, double* wx, double* wy) {
    double ax = g.ellipse_major_x - g.first_x;
    double ay = g.ellipse_major_y - g.first_y;
    double major = hypot(ax, ay);
    double vx, vy, along, px, py;
    if (g.tool != PM_TOOL_ELLIPSE || g.ellipse_stage != 2 || major <= 1e-9) return;

    vx = -ay / major;
    vy = ax / major;
    along = (*wx - g.first_x) * vx + (*wy - g.first_y) * vy;
    px = g.first_x + along * vx;
    py = g.first_y + along * vy;

    /* Равенство радиусов — динамическое ограничение, не постоянная связь. */
    {
        POINT target = world_to_screen(g.first_x + major * vx * (along < 0.0 ? -1.0 : 1.0),
            g.first_y + major * vy * (along < 0.0 ? -1.0 : 1.0));
        if (hypot((double)sx - target.x, (double)sy - target.y) <= 10.0) {
            along = (along < 0.0 ? -major : major);
            px = g.first_x + along * vx;
            py = g.first_y + along * vy;
            g.snap_active = 1;
            g.snap_kind = 13;
            g.snap_x = px; g.snap_y = py;
        }
    }

    *wx = px; *wy = py;
    if (g.snap_kind != 13) {
        g.snap_active = 1;
        g.snap_kind = 14; /* точка ограничена перпендикулярной осью малой полуоси */
        g.snap_x = px; g.snap_y = py;
    }
}

/* Динамическое выравнивание (Inference): если курсор подходит к X или Y
   существующей вершины, фиксируем соответствующую координату и показываем
   направляющую. Это не создаёт геометрических ограничений. */
static void apply_tracking_snap(int sx, int sy, double* wx, double* wy) {
    const double tol_px = 10.0;
    double best_dx = tol_px + 0.001, best_dy = tol_px + 0.001;
    double target_x = 0.0, target_y = 0.0;
    uint64_t np = 0;
    g.guide_x_active = 0; g.guide_y_active = 0;

    /* Точное геометрическое совпадение важнее направляющих. */
    if (g.snap_active && g.snap_kind >= 1 && g.snap_kind <= 4) return;

    /* Начало координат — самостоятельный источник вертикальной и
       горизонтальной направляющих, даже если курсор далеко от (0,0). */
    {
        POINT o = world_to_screen(0.0, 0.0);
        double dx = fabs((double)sx - (double)o.x);
        double dy = fabs((double)sy - (double)o.y);
        if (dx < best_dx) { best_dx = dx; target_x = 0.0; }
        if (dy < best_dy) { best_dy = dy; target_y = 0.0; }
    }

    if (pm_get_point_count(g.doc, &np)) {
        for (uint64_t i = 0; i < np; ++i) {
            PmPointInfo q; POINT qp;
            if (!pm_get_point(g.doc, i, &q)) continue;
            qp = world_to_screen(q.x, q.y);
            {
                double dx = fabs((double)sx - (double)qp.x);
                if (dx < best_dx) { best_dx = dx; target_x = q.x; }
            }
            {
                double dy = fabs((double)sy - (double)qp.y);
                if (dy < best_dy) { best_dy = dy; target_y = q.y; }
            }
        }
    }

    if (best_dx <= tol_px) { *wx = target_x; g.guide_x = target_x; g.guide_x_active = 1; }
    if (best_dy <= tol_px) { *wy = target_y; g.guide_y = target_y; g.guide_y_active = 1; }

    /* При одновременном попадании на обе направляющие курсор оказывается
       в точке их пересечения. Точку-маркер показываем только если обе оси
       действительно активны; отдельные направляющие остаются независимыми. */
    if (g.guide_x_active || g.guide_y_active) {
        if (!g.snap_active) {
            g.snap_active = 1; g.snap_kind = (g.guide_x_active && g.guide_y_active) ? 12 :
                (g.guide_x_active ? 10 : 11);
        }
        g.snap_x = *wx; g.snap_y = *wy;
    }
}

static uint64_t point_id_at(double x, double y) {
    uint64_t n = 0; if (!pm_get_point_count(g.doc, &n)) return 0;
    double tol = 0.75 / g.pixels_per_mm;
    for (uint64_t i = 0;i < n;i++) { PmPointInfo p; if (pm_get_point(g.doc, i, &p) && hypot(p.x - x, p.y - y) <= tol) return p.id; }
    return 0;
}
static uint64_t get_or_add_point(double x, double y) {
    uint64_t id = point_id_at(x, y); return id ? id : pm_add_point(g.doc, x, y);
}

static int get_spline_points(uint64_t curve_id, PmPointInfo** out_points, size_t* out_count) {
    size_t n = 0;
    PmPointInfo* points;
    *out_points = NULL; *out_count = 0;
    if (!pm_get_spline_point_count(g.doc, curve_id, &n) || n < 2) return 0;
    points = (PmPointInfo*)calloc(n, sizeof(PmPointInfo));
    if (!points) return 0;
    for (size_t i = 0; i < n; ++i) {
        uint64_t id = 0;
        if (!pm_get_spline_point(g.doc, curve_id, i, &id) || !find_point(g.doc, id, &points[i])) {
            free(points); return 0;
        }
    }
    *out_points = points; *out_count = n; return 1;
}
static void draw_spline_points(HDC dc, const PmPointInfo* p, size_t n, int segments_per_span) {
    if (!p || n < 2) return;
    if (segments_per_span < 4) segments_per_span = 4;
    for (size_t i = 0; i + 1 < n; ++i) {
        const PmPointInfo* p0 = &p[i ? i - 1 : i];
        const PmPointInfo* p1 = &p[i];
        const PmPointInfo* p2 = &p[i + 1];
        const PmPointInfo* p3 = &p[(i + 2 < n) ? i + 2 : i + 1];
        for (int j = 0; j <= segments_per_span; ++j) {
            double t = (double)j / segments_per_span, t2 = t * t, t3 = t2 * t;
            double x = 0.5 * ((2 * p1->x) + (-p0->x + p2->x) * t +
                (2 * p0->x - 5 * p1->x + 4 * p2->x - p3->x) * t2 +
                (-p0->x + 3 * p1->x - 3 * p2->x + p3->x) * t3);
            double y = 0.5 * ((2 * p1->y) + (-p0->y + p2->y) * t +
                (2 * p0->y - 5 * p1->y + 4 * p2->y - p3->y) * t2 +
                (-p0->y + 3 * p1->y - 3 * p2->y + p3->y) * t3);
            POINT q = world_to_screen(x, y);
            if (i == 0 && j == 0) MoveToEx(dc, q.x, q.y, NULL);
            else LineTo(dc, q.x, q.y);
        }
    }
}
static void spline_eval(const PmPointInfo* p, size_t n, double t, double* x, double* y) {
    if (t <= 0.0) { *x = p[0].x; *y = p[0].y; return; }
    if (t >= (double)(n - 1)) { *x = p[n - 1].x; *y = p[n - 1].y; return; }
    size_t i = (size_t)floor(t); double u = t - (double)i, u2 = u * u, u3 = u2 * u;
    const PmPointInfo* p0 = &p[i ? i - 1 : i], * p1 = &p[i], * p2 = &p[i + 1], * p3 = &p[(i + 2 < n) ? i + 2 : i + 1];
    *x = 0.5 * ((2 * p1->x) + (-p0->x + p2->x) * u + (2 * p0->x - 5 * p1->x + 4 * p2->x - p3->x) * u2 + (-p0->x + 3 * p1->x - 3 * p2->x + p3->x) * u3);
    *y = 0.5 * ((2 * p1->y) + (-p0->y + p2->y) * u + (2 * p0->y - 5 * p1->y + 4 * p2->y - p3->y) * u2 + (-p0->y + 3 * p1->y - 3 * p2->y + p3->y) * u3);
}
static void draw_spline_range(HDC dc, const PmPointInfo* p, size_t n, double t0, double t1, int samples) {
    if (!p || n < 2 || t1 <= t0) return;
    if (samples < 8) samples = 8;
    for (int i = 0;i <= samples;i++) {
        double t = t0 + (t1 - t0) * (double)i / (double)samples, x, y;
        spline_eval(p, n, t, &x, &y); POINT q = world_to_screen(x, y);
        if (i == 0) MoveToEx(dc, q.x, q.y, NULL); else LineTo(dc, q.x, q.y);
    }
}
static int spline_range_hit(const PmPointInfo* p, size_t n, double t0, double t1, double wx, double wy, double tol) {
    if (!p || n < 2 || t1 <= t0) return 0;
    int samples = (int)ceil((t1 - t0) * 32.0); if (samples < 16)samples = 16;
    double x0, y0; spline_eval(p, n, t0, &x0, &y0);
    for (int i = 1;i <= samples;i++) {
        double t = t0 + (t1 - t0) * (double)i / (double)samples, x1, y1;
        spline_eval(p, n, t, &x1, &y1);
        if (point_segment_distance(wx, wy, x0, y0, x1, y1) <= tol)return 1;
        x0 = x1;y0 = y1;
    }
    return 0;
}

static int spline_hit_test(const PmPointInfo* p, size_t n, double wx, double wy, double tol) {
    if (!p || n < 2) return 0;
    for (size_t i = 0; i + 1 < n; ++i) {
        const PmPointInfo* p0 = &p[i ? i - 1 : i];
        const PmPointInfo* p1 = &p[i];
        const PmPointInfo* p2 = &p[i + 1];
        const PmPointInfo* p3 = &p[(i + 2 < n) ? i + 2 : i + 1];
        double px = p1->x, py = p1->y;
        for (int j = 1; j <= 24; ++j) {
            double t = (double)j / 24.0, t2 = t * t, t3 = t2 * t;
            double x = 0.5 * ((2 * p1->x) + (-p0->x + p2->x) * t + (2 * p0->x - 5 * p1->x + 4 * p2->x - p3->x) * t2 + (-p0->x + 3 * p1->x - 3 * p2->x + p3->x) * t3);
            double y = 0.5 * ((2 * p1->y) + (-p0->y + p2->y) * t + (2 * p0->y - 5 * p1->y + 4 * p2->y - p3->y) * t2 + (-p0->y + 3 * p1->y - 3 * p2->y + p3->y) * t3);
            if (point_segment_distance(wx, wy, px, py, x, y) <= tol) return 1;
            px = x; py = y;
        }
    }
    return 0;
}
static int append_spline_point(uint64_t id) {
    if (!id) return 0;
    if (g.spline_point_count && g.spline_point_ids[g.spline_point_count - 1] == id) return 1;
    if (g.spline_point_count == g.spline_point_capacity) {
        size_t cap = g.spline_point_capacity ? g.spline_point_capacity * 2 : 8;
        uint64_t* q = (uint64_t*)realloc(g.spline_point_ids, cap * sizeof(uint64_t));
        if (!q) return 0;
        g.spline_point_ids = q; g.spline_point_capacity = cap;
    }
    g.spline_point_ids[g.spline_point_count++] = id;
    return 1;
}
static void reset_spline_builder(void) { g.spline_point_count = 0; g.has_first = 0; }

static int hit_curve(const PmCurveInfo* c, double wx, double wy, double tolerance_mm) {
    PmPointInfo a, b;
    if (c->kind == PM_CURVE_LINE && find_point(g.doc, c->point_a, &a) && find_point(g.doc, c->point_b, &b))
        return point_segment_distance(wx, wy, a.x, a.y, b.x, b.y) <= tolerance_mm;
    if (c->kind == PM_CURVE_CIRCLE && find_point(g.doc, c->point_a, &a))
        return fabs(hypot(wx - a.x, wy - a.y) - c->parameters[0]) <= tolerance_mm;
    if ((c->kind == PM_CURVE_ELLIPSE || c->kind == PM_CURVE_ELLIPSE_ARC) && find_point(g.doc, c->point_a, &a) && find_point(g.doc, c->point_b, &b)) {
        double ux = b.x - a.x, uy = b.y - a.y, major = hypot(ux, uy), minor = c->parameters[0];
        if (major <= 1e-12 || minor <= 1e-12)return 0; ux /= major; uy /= major;
        double vx = -uy, vy = ux, dx = wx - a.x, dy = wy - a.y;
        double lx = (dx * ux + dy * uy) / major, ly = (dx * vx + dy * vy) / minor;
        double angle = atan2(ly, lx), sweep = 6.283185307179586;
        if (c->kind == PM_CURVE_ELLIPSE_ARC) {
            sweep = c->parameters[2];
            if (sweep > 0) { double rel = fmod(angle - c->parameters[1] + 6.283185307179586, 6.283185307179586); if (rel > sweep + 1e-8)return 0; }
            else { double rel = fmod(c->parameters[1] - angle + 6.283185307179586, 6.283185307179586); if (rel > -sweep + 1e-8)return 0; }
        }
        return fabs(hypot(lx, ly) - 1.0) * fmin(major, minor) <= tolerance_mm;
    }
    if (c->kind == PM_CURVE_ARC && find_point(g.doc, c->point_a, &a) && find_point(g.doc, c->point_b, &b)) {
        PmPointInfo e; if (!find_point(g.doc, c->point_c, &e))return 0;
        double radius = hypot(b.x - a.x, b.y - a.y), angle = atan2(wy - a.y, wx - a.x);
        double start = atan2(b.y - a.y, b.x - a.x), end = atan2(e.y - a.y, e.x - a.x);
        double sweep = fmod(end - start + 6.283185307179586, 6.283185307179586);
        double rel = fmod(angle - start + 6.283185307179586, 6.283185307179586);
        return rel <= sweep + 1e-8 && fabs(hypot(wx - a.x, wy - a.y) - radius) <= tolerance_mm;
    }
    if (c->kind == PM_CURVE_SPLINE) {
        PmPointInfo* pts = NULL; size_t n = 0;
        double t0 = c->parameters[2], t1 = c->parameters[3];
        if (t1 <= t0) { t0 = 0.0;t1 = 0.0; }
        if (get_spline_points(c->id, &pts, &n)) {
            if (t1 <= t0)t1 = (double)(n - 1);
            int hit = spline_range_hit(pts, n, t0, t1, wx, wy, tolerance_mm); free(pts); return hit;
        }
    }
    return 0;
}
static int line_intersects_rect(double x1, double y1, double x2, double y2, double l, double t, double r, double b) {
    double p[4] = { -(x2 - x1),x2 - x1,-(y2 - y1),y2 - y1 };
    double q[4] = { x1 - l,r - x1,y1 - t,b - y1 }; double u1 = 0.0, u2 = 1.0; int i;
    for (i = 0;i < 4;i++) {
        if (fabs(p[i]) < 1e-12) { if (q[i] < 0) return 0; }
        else { double v = q[i] / p[i]; if (p[i] < 0) { if (v > u2)return 0; if (v > u1)u1 = v; } else { if (v < u1)return 0; if (v < u2)u2 = v; } }
    }
    return 1;
}
static int curve_in_selection_rect(const PmCurveInfo* c, double l, double t, double r, double b, int window_mode) {
    PmPointInfo a, bb;
    if (c->kind == PM_CURVE_LINE && find_point(g.doc, c->point_a, &a) && find_point(g.doc, c->point_b, &bb)) {
        if (window_mode) return a.x >= l && a.x <= r && a.y >= t && a.y <= b && bb.x >= l && bb.x <= r && bb.y >= t && bb.y <= b;
        return line_intersects_rect(a.x, a.y, bb.x, bb.y, l, t, r, b);
    }
    if (c->kind == PM_CURVE_CIRCLE && find_point(g.doc, c->point_a, &a)) {
        double rad = c->parameters[0];
        if (window_mode) return a.x - rad >= l && a.x + rad <= r && a.y - rad >= t && a.y + rad <= b;
        {
            double nx = clampd(a.x, l, r), ny = clampd(a.y, t, b);
            double min_d = hypot(nx - a.x, ny - a.y);
            double dx = fmax(fabs(a.x - l), fabs(a.x - r)), dy = fmax(fabs(a.y - t), fabs(a.y - b));
            double max_d = hypot(dx, dy);
            return min_d <= rad && max_d >= rad;
        }
    }
    if (c->kind == PM_CURVE_ELLIPSE && find_point(g.doc, c->point_a, &a) && find_point(g.doc, c->point_b, &bb)) {
        double ux = bb.x - a.x, uy = bb.y - a.y, major = hypot(ux, uy), minor = c->parameters[0];
        if (major <= 1e-12 || minor <= 1e-12) return 0;
        ux /= major; uy /= major;
        double ex = sqrt(major * major * ux * ux + minor * minor * uy * uy);
        double ey = sqrt(major * major * uy * uy + minor * minor * ux * ux);
        if (window_mode) return a.x - ex >= l && a.x + ex <= r && a.y - ey >= t && a.y + ey <= b;
        return !(a.x + ex<l || a.x - ex>r || a.y + ey<t || a.y - ey>b);
    }
    if ((c->kind == PM_CURVE_ARC || c->kind == PM_CURVE_ELLIPSE_ARC) &&
        find_point(g.doc, c->point_a, &a) && find_point(g.doc, c->point_b, &bb)) {
        PmPointInfo ep; double radius = 0.0, start = 0.0, sweep = 0.0, major = 0.0, ux = 0.0, uy = 0.0, minor = 0.0;
        if (c->kind == PM_CURVE_ARC) {
            if (!find_point(g.doc, c->point_c, &ep))return 0;
            radius = hypot(bb.x - a.x, bb.y - a.y); start = atan2(bb.y - a.y, bb.x - a.x);
            sweep = fmod(atan2(ep.y - a.y, ep.x - a.x) - start + 6.283185307179586, 6.283185307179586);
        }
        else {
            ux = bb.x - a.x;uy = bb.y - a.y;major = hypot(ux, uy);minor = c->parameters[0];
            if (major <= 1e-12 || minor <= 1e-12)return 0; ux /= major;uy /= major;
            start = c->parameters[1];sweep = c->parameters[2];
        }
        int all_inside = 1, intersects = 0;double px = 0, py = 0;
        for (int i = 0;i <= 96;i++) {
            double q = (double)i / 96.0, ang = start + sweep * q, x, y;
            if (c->kind == PM_CURVE_ARC) { x = a.x + radius * cos(ang);y = a.y + radius * sin(ang); }
            else { x = a.x + major * cos(ang) * ux + minor * sin(ang) * (-uy);y = a.y + major * cos(ang) * uy + minor * sin(ang) * ux; }
            if (x<l || x>r || y<t || y>b)all_inside = 0;
            if (i > 0 && line_intersects_rect(px, py, x, y, l, t, r, b))intersects = 1;
            px = x;py = y;
        }
        return window_mode ? all_inside : intersects;
    }
    if (c->kind == PM_CURVE_SPLINE) {
        PmPointInfo* pts = NULL; size_t n = 0; int all_inside = 1, intersects = 0;
        if (!get_spline_points(c->id, &pts, &n)) return 0;
        double t0 = c->parameters[2], t1 = c->parameters[3];
        if (t1 <= t0) { t0 = 0.0;t1 = (double)(n - 1); }
        int samples = (int)ceil((t1 - t0) * 32.0);if (samples < 16)samples = 16;
        double prevx, prevy;spline_eval(pts, n, t0, &prevx, &prevy);
        if (prevx<l || prevx>r || prevy<t || prevy>b)all_inside = 0;
        for (int j = 1;j <= samples;j++) {
            double tt = t0 + (t1 - t0) * (double)j / (double)samples, x, y;spline_eval(pts, n, tt, &x, &y);
            if (x<l || x>r || y<t || y>b)all_inside = 0;
            if (line_intersects_rect(prevx, prevy, x, y, l, t, r, b))intersects = 1;
            prevx = x;prevy = y;
        }
        free(pts);
        return window_mode ? all_inside : intersects;
    }
    return 0;
}
static void apply_click_selection(int sx, int sy, int ctrl) {
    double wx, wy; uint64_t count = 0; int found = 0; uint64_t found_id = 0; int i;
    screen_to_world(sx, sy, &wx, &wy);
    pm_get_curve_count(g.doc, &count);
    for (i = (int)count - 1;i >= 0;--i) { PmCurveInfo c; if (pm_get_curve(g.doc, (uint64_t)i, &c) && hit_curve(&c, wx, wy, 6.0 / g.pixels_per_mm)) { found = 1; found_id = c.id; break; } }
    if (!ctrl) clear_selection();
    if (found) set_selected(found_id, ctrl ? !is_selected(found_id) : 1);
    if (g.selected_count == 0) g_status = L"Выбор: щелчок — один объект; Ctrl+щелчок — добавить/убрать; рамка слева направо — полностью внутри, справа налево — пересечение.";
    else g_status = L"Выбрано объектов: выделение изменяется щелчком или рамкой; Ctrl добавляет к текущему выделению.";
}
static void apply_box_selection(void) {
    int sx = g.select_start_x, sy = g.select_start_y, ex = g.select_current_x, ey = g.select_current_y;
    int window_mode = ex >= sx; double x1, y1, x2, y2, l, t, r, b; uint64_t count = 0, i;
    screen_to_world(sx, sy, &x1, &y1); screen_to_world(ex, ey, &x2, &y2);
    l = fmin(x1, x2); r = fmax(x1, x2); t = fmin(y1, y2); b = fmax(y1, y2);
    if (!g.select_ctrl) clear_selection();
    pm_get_curve_count(g.doc, &count);
    for (i = 0;i < count;i++) { PmCurveInfo c; if (pm_get_curve(g.doc, i, &c) && curve_in_selection_rect(&c, l, t, r, b, window_mode)) set_selected(c.id, 1); }
    g_status = window_mode ? L"Окно слева направо: выбраны объекты целиком внутри рамки." : L"Пересечение справа налево: выбраны объекты, которых касается рамка.";
}
static int selected_ids_copy(uint64_t** out_ids, size_t* out_count) {
    *out_ids = NULL; *out_count = g.selected_count;
    if (!g.selected_count) return 1;
    *out_ids = (uint64_t*)malloc(g.selected_count * sizeof(uint64_t));
    if (!*out_ids) return 0;
    memcpy(*out_ids, g.selected_ids, g.selected_count * sizeof(uint64_t)); return 1;
}
static void delete_selection(void) {
    uint64_t* ids = NULL; size_t count = 0;
    if (!g.selected_count) return;
    if (!selected_ids_copy(&ids, &count)) { g_status = L"Недостаточно памяти для удаления."; return; }
    if (pm_delete_curves(g.doc, ids, count)) { clear_selection(); g_status = L"Выбранные объекты удалены."; }
    else g_status = L"Не удалось удалить выбранные объекты.";
    free(ids); InvalidateRect(g.hwnd, NULL, FALSE);
}
static void move_selection_pixels(int sx, int sy) {
    double dx = (double)(sx - g.move_last_x) / g.pixels_per_mm;
    double dy = (double)(g.move_last_y - sy) / g.pixels_per_mm;
    uint64_t* ids = NULL; size_t count = 0;
    if ((fabs(dx) > 1e-12 || fabs(dy) > 1e-12) && selected_ids_copy(&ids, &count)) {
        if (!pm_translate_curves(g.doc, ids, count, dx, dy)) g_status = L"Не удалось переместить геометрию.";
        free(ids);
    }
    g.move_last_x = sx; g.move_last_y = sy;
}


static void clear_clipboard(void) {
    free(g.clipboard_curves); g.clipboard_curves = NULL; g.clipboard_curve_count = 0;
    free(g.clipboard_points); g.clipboard_points = NULL; g.clipboard_point_count = 0;
    for (size_t i = 0;i < g.clipboard_spline_count;i++) free(g.clipboard_splines[i].point_ids);
    free(g.clipboard_splines); g.clipboard_splines = NULL; g.clipboard_spline_count = 0;
    g.clipboard_wait_base = 0;
    g.paste_mode = 0;
}
static int copy_selection(void) {
    uint64_t n = 0, i; size_t count = 0, w = 0;
    PmCurveInfo* curves;
    PmPointInfo p;
    double minx = 0, miny = 0; int have_anchor = 0;
    if (!g.selected_count) { g_status = L"Сначала выделите объекты для копирования."; return 0; }
    pm_get_curve_count(g.doc, &n);
    curves = (PmCurveInfo*)malloc(g.selected_count * sizeof(PmCurveInfo));
    if (!curves) { g_status = L"Недостаточно памяти для копирования."; return 0; }
    for (i = 0; i < n; ++i) {
        PmCurveInfo c;
        if (pm_get_curve(g.doc, i, &c) && is_selected(c.id)) {
            curves[w++] = c;
            uint64_t ids[3] = { c.point_a, c.point_b, c.point_c };
            for (int k = 0; k < 3; ++k) if (ids[k] && find_point(g.doc, ids[k], &p)) {
                if (!have_anchor) { minx = p.x; miny = p.y; have_anchor = 1; }
                else { if (p.x < minx) minx = p.x; if (p.y < miny) miny = p.y; }
            }
            if (c.kind == PM_CURVE_SPLINE) {
                PmPointInfo* sp = NULL; size_t sn = 0;
                if (get_spline_points(c.id, &sp, &sn)) {
                    for (size_t z = 0;z < sn;z++) { p = sp[z]; if (!have_anchor) { minx = p.x;miny = p.y;have_anchor = 1; } else { if (p.x < minx)minx = p.x;if (p.y < miny)miny = p.y; } }
                    free(sp);
                }
            }
        }
    }
    if (!w) { free(curves); return 0; }
    clear_clipboard(); g.clipboard_curves = curves; g.clipboard_curve_count = w;
    { uint64_t np = 0; pm_get_point_count(g.doc, &np); g.clipboard_points = (PmPointInfo*)malloc((size_t)(np ? np : 1) * sizeof(PmPointInfo)); }
    if (!g.clipboard_points) { clear_clipboard(); g_status = L"Недостаточно памяти для точек буфера."; return 0; }
    for (i = 0; i < w; ++i) {
        uint64_t ids[3] = { curves[i].point_a, curves[i].point_b, curves[i].point_c };
        for (int k = 0; k < 3; ++k) if (ids[k]) {
            int exists = 0;
            for (size_t q = 0; q < g.clipboard_point_count; ++q) if (g.clipboard_points[q].id == ids[k]) { exists = 1; break; }
            if (!exists && find_point(g.doc, ids[k], &g.clipboard_points[g.clipboard_point_count])) ++g.clipboard_point_count;
        }
        if (curves[i].kind == PM_CURVE_SPLINE) {
            size_t sn = 0;
            if (pm_get_spline_point_count(g.doc, curves[i].id, &sn)) for (size_t z = 0;z < sn;z++) {
                uint64_t sid = 0; int exists = 0;
                if (!pm_get_spline_point(g.doc, curves[i].id, z, &sid)) continue;
                for (size_t q = 0;q < g.clipboard_point_count;q++) if (g.clipboard_points[q].id == sid) { exists = 1;break; }
                if (!exists && find_point(g.doc, sid, &g.clipboard_points[g.clipboard_point_count])) ++g.clipboard_point_count;
            }
        }
    }
    for (i = 0;i < w;i++) if (curves[i].kind == PM_CURVE_SPLINE) {
        size_t sn = 0; if (!pm_get_spline_point_count(g.doc, curves[i].id, &sn) || sn < 2) continue;
        ClipboardSpline* q = (ClipboardSpline*)realloc(g.clipboard_splines, (g.clipboard_spline_count + 1) * sizeof(ClipboardSpline));
        if (!q) continue;
        g.clipboard_splines = q;
        ClipboardSpline* cs = &g.clipboard_splines[g.clipboard_spline_count];
        cs->curve_id = curves[i].id; cs->count = sn; cs->point_ids = (uint64_t*)malloc(sn * sizeof(uint64_t));
        if (!cs->point_ids) { cs->count = 0; continue; }
        for (size_t z = 0;z < sn;z++) pm_get_spline_point(g.doc, curves[i].id, z, &cs->point_ids[z]);
        g.clipboard_spline_count++;
    }
    g.clipboard_anchor_x = minx; g.clipboard_anchor_y = miny;
    g.clipboard_wait_base = 1; g.paste_mode = 0;
    g_status = L"Копирование: наведите курсор — маркер показывает базовую точку; щёлкните её. Затем Ctrl+V для размещения.";
    return 1;
}
static uint64_t mapped_point_id(uint64_t old_id, uint64_t* old_ids, uint64_t* new_ids, size_t mapped_count) {
    for (size_t i = 0; i < mapped_count; ++i) if (old_ids[i] == old_id) return new_ids[i];
    return 0;
}
static int paste_selection(double dx, double dy) {
    uint64_t* old_ids = NULL; uint64_t* new_ids = NULL; size_t map_count = 0, map_cap;
    size_t i; int ok = 1;
    if (!g.clipboard_curve_count) { g_status = L"Буфер обмена пуст. Используйте Ctrl+C."; return 0; }
    map_cap = g.clipboard_point_count ? g.clipboard_point_count : g.clipboard_curve_count * 3;
    old_ids = (uint64_t*)calloc(map_cap ? map_cap : 1, sizeof(uint64_t));
    new_ids = (uint64_t*)calloc(map_cap ? map_cap : 1, sizeof(uint64_t));
    if (!old_ids || !new_ids) { free(old_ids); free(new_ids); g_status = L"Недостаточно памяти для вставки."; return 0; }
    clear_selection();
    for (i = 0; i < g.clipboard_curve_count && ok; ++i) {
        PmCurveInfo* c = &g.clipboard_curves[i];
        uint64_t oldp[3] = { c->point_a, c->point_b, c->point_c }, newp[3] = { 0,0,0 };
        for (int k = 0; k < 3; ++k) if (oldp[k]) {
            newp[k] = mapped_point_id(oldp[k], old_ids, new_ids, map_count);
            if (!newp[k]) {
                PmPointInfo pt; int found_point = 0;
                for (size_t q = 0; q < g.clipboard_point_count; ++q) if (g.clipboard_points[q].id == oldp[k]) { pt = g.clipboard_points[q]; found_point = 1; break; }
                if (!found_point) { ok = 0; break; }
                newp[k] = pm_add_point(g.doc, pt.x + dx, pt.y + dy);
                if (!newp[k]) { ok = 0; break; }
                old_ids[map_count] = oldp[k]; new_ids[map_count] = newp[k]; ++map_count;
            }
        }
        if (!ok) break;
        uint64_t new_curve = 0;
        switch (c->kind) {
        case PM_CURVE_LINE: new_curve = pm_add_line(g.doc, newp[0], newp[1]); break;
        case PM_CURVE_CIRCLE: new_curve = pm_add_circle(g.doc, newp[0], c->parameters[0]); break;
        case PM_CURVE_ARC: new_curve = pm_add_arc(g.doc, newp[0], newp[1], newp[2]); break;
        case PM_CURVE_ELLIPSE: new_curve = pm_add_ellipse(g.doc, newp[0], newp[1], c->parameters[0]); break;
        case PM_CURVE_ELLIPSE_ARC: new_curve = pm_add_ellipse_arc(g.doc, newp[0], newp[1], c->parameters[0], c->parameters[1], c->parameters[2]); break;
        case PM_CURVE_SPLINE: {
            ClipboardSpline* cs = NULL; uint64_t* spline_new = NULL;
            for (size_t z = 0;z < g.clipboard_spline_count;z++) if (g.clipboard_splines[z].curve_id == c->id) { cs = &g.clipboard_splines[z];break; }
            if (!cs || cs->count < 2) { ok = 0;break; }
            spline_new = (uint64_t*)malloc(cs->count * sizeof(uint64_t));
            if (!spline_new) { ok = 0;break; }
            for (size_t z = 0;z < cs->count && ok;z++) {
                uint64_t oldid = cs->point_ids[z], newid = mapped_point_id(oldid, old_ids, new_ids, map_count);
                if (!newid) {
                    PmPointInfo pt; int got = 0;
                    for (size_t q = 0;q < g.clipboard_point_count;q++) if (g.clipboard_points[q].id == oldid) { pt = g.clipboard_points[q];got = 1;break; }
                    if (!got) { ok = 0;break; }
                    newid = pm_add_point(g.doc, pt.x + dx, pt.y + dy); if (!newid) { ok = 0;break; }
                    if (map_count >= map_cap) { ok = 0;break; }
                    old_ids[map_count] = oldid;new_ids[map_count] = newid;map_count++;
                }
                spline_new[z] = newid;
            }
            if (ok) {
                double t0 = c->parameters[2], t1 = c->parameters[3];
                if (t1 <= t0)t1 = (double)(cs->count - 1);
                new_curve = pm_add_spline_range(g.doc, spline_new, cs->count, t0, t1);
            }
            free(spline_new); break;
        }
        default: ok = 0; break;
        }
        if (!new_curve) ok = 0; else set_selected(new_curve, 1);
    }
    free(old_ids); free(new_ids);
    if (ok) g_status = L"Копия вставлена. Вставленные объекты выделены.";
    else g_status = L"Не удалось полностью вставить копию.";
    InvalidateRect(g.hwnd, NULL, FALSE); return ok;
}

/* Рисуем контуры без заливки: штатный GDI brush по умолчанию белый,
   поэтому для всех окружностей явно используем HOLLOW_BRUSH. */
static void draw_circle_outline(HDC dc, int left, int top, int right, int bottom) {
    HGDIOBJ old_brush = SelectObject(dc, GetStockObject(HOLLOW_BRUSH));
    Ellipse(dc, left, top, right, bottom);
    if (old_brush) SelectObject(dc, old_brush);
}

/* Аналитический эллипс отображается полилинией только на этапе рендеринга;
   в геометрическом ядре он остаётся PM_CURVE_ELLIPSE. */
static void draw_ellipse_geometry(HDC dc, double cx, double cy, double mx, double my,
    double semi_minor, int segments) {
    double ux = mx - cx, uy = my - cy;
    double semi_major = hypot(ux, uy);
    if (semi_major <= 1e-12 || semi_minor <= 1e-12) return;
    ux /= semi_major; uy /= semi_major;
    double vx = -uy, vy = ux;
    for (int i = 0; i <= segments; ++i) {
        double t = 6.283185307179586 * (double)i / (double)segments;
        double x = cx + semi_major * cos(t) * ux + semi_minor * sin(t) * vx;
        double y = cy + semi_major * cos(t) * uy + semi_minor * sin(t) * vy;
        POINT q = world_to_screen(x, y);
        if (i == 0) MoveToEx(dc, q.x, q.y, NULL);
        else LineTo(dc, q.x, q.y);
    }
}

static void draw_ellipse_arc_geometry(HDC dc, double cx, double cy, double mx, double my, double semi_minor, double start, double sweep, int segments) {
    double ux = mx - cx, uy = my - cy, major = hypot(ux, uy); if (major <= 1e-12 || semi_minor <= 1e-12)return;
    ux /= major;uy /= major;double vx = -uy, vy = ux;
    if (segments < 12)segments = 12;
    for (int i = 0;i <= segments;i++) {
        double t = start + sweep * (double)i / (double)segments;
        double x = cx + major * cos(t) * ux + semi_minor * sin(t) * vx;
        double y = cy + major * cos(t) * uy + semi_minor * sin(t) * vy;
        POINT q = world_to_screen(x, y);if (i == 0)MoveToEx(dc, q.x, q.y, NULL);else LineTo(dc, q.x, q.y);
    }
}
static void draw_circle_arc_geometry(HDC dc, double cx, double cy, double sx, double sy, double ex, double ey, int segments) {
    double radius = hypot(sx - cx, sy - cy), start = atan2(sy - cy, sx - cx), end = atan2(ey - cy, ex - cx);
    double sweep = fmod(end - start + 6.283185307179586, 6.283185307179586);if (segments < 12)segments = 12;
    for (int i = 0;i <= segments;i++) {
        double t = start + sweep * (double)i / (double)segments;POINT q = world_to_screen(cx + radius * cos(t), cy + radius * sin(t));
        if (i == 0)MoveToEx(dc, q.x, q.y, NULL);else LineTo(dc, q.x, q.y);
    }
}

static void draw_model(HDC dc) {
    uint64_t count = 0; pm_get_curve_count(g.doc, &count);
    HGDIOBJ old = GetCurrentObject(dc, OBJ_PEN);
    for (uint64_t i = 0; i < count; ++i) {
        PmCurveInfo c; if (!pm_get_curve(g.doc, i, &c)) continue;
        PmPointInfo a, b, center;
        COLORREF curve_color = is_selected(c.id) ? RGB(220, 105, 35) : RGB(35, 91, 155);
        HPEN pen = CreatePen(PS_SOLID, is_selected(c.id) ? 3 : 2, curve_color);
        SelectObject(dc, pen);
        if (c.kind == PM_CURVE_LINE && find_point(g.doc, c.point_a, &a) && find_point(g.doc, c.point_b, &b)) {
            POINT p1 = world_to_screen(a.x, a.y), p2 = world_to_screen(b.x, b.y);
            MoveToEx(dc, p1.x, p1.y, NULL); LineTo(dc, p2.x, p2.y);
        }
        else if (c.kind == PM_CURVE_CIRCLE && find_point(g.doc, c.point_a, &center)) {
            POINT p = world_to_screen(center.x, center.y); int r = (int)(c.parameters[0] * g.pixels_per_mm);
            draw_circle_outline(dc, p.x - r, p.y - r, p.x + r, p.y + r);
        }
        else if (c.kind == PM_CURVE_ARC && find_point(g.doc, c.point_a, &center) && find_point(g.doc, c.point_b, &a) && find_point(g.doc, c.point_c, &b)) {
            draw_circle_arc_geometry(dc, center.x, center.y, a.x, a.y, b.x, b.y, 96);
        }
        else if (c.kind == PM_CURVE_ELLIPSE && find_point(g.doc, c.point_a, &center) && find_point(g.doc, c.point_b, &b)) {
            draw_ellipse_geometry(dc, center.x, center.y, b.x, b.y, c.parameters[0], 96);
        }
        else if (c.kind == PM_CURVE_ELLIPSE_ARC && find_point(g.doc, c.point_a, &center) && find_point(g.doc, c.point_b, &b)) {
            draw_ellipse_arc_geometry(dc, center.x, center.y, b.x, b.y, c.parameters[0], c.parameters[1], c.parameters[2], 96);
        }
        else if (c.kind == PM_CURVE_SPLINE) {
            PmPointInfo* sp = NULL; size_t sn = 0;
            if (get_spline_points(c.id, &sp, &sn)) { double t0 = c.parameters[2], t1 = c.parameters[3];if (t1 <= t0)t1 = (double)(sn - 1);draw_spline_range(dc, sp, sn, t0, t1, (int)ceil((t1 - t0) * 24.0));free(sp); }
        }
        SelectObject(dc, old); DeleteObject(pen);
    }
    if (g.paste_mode && g.clipboard_curve_count) {
        double dx = g.paste_cursor_x - g.clipboard_anchor_x;
        double dy = g.paste_cursor_y - g.clipboard_anchor_y;
        HPEN ghost = CreatePen(PS_DASH, 2, RGB(30, 160, 105));
        HGDIOBJ prev = SelectObject(dc, ghost);
        for (size_t i = 0; i < g.clipboard_curve_count; ++i) {
            PmCurveInfo* c = &g.clipboard_curves[i]; PmPointInfo a, b;
            for (size_t q = 0; q < g.clipboard_point_count; ++q) {
                if (g.clipboard_points[q].id == c->point_a) a = g.clipboard_points[q];
                if (g.clipboard_points[q].id == c->point_b) b = g.clipboard_points[q];
            }
            if (c->kind == PM_CURVE_LINE) {
                POINT p1 = world_to_screen(a.x + dx, a.y + dy), p2 = world_to_screen(b.x + dx, b.y + dy);
                MoveToEx(dc, p1.x, p1.y, NULL); LineTo(dc, p2.x, p2.y);
            }
            else if (c->kind == PM_CURVE_CIRCLE) {
                POINT p = world_to_screen(a.x + dx, a.y + dy); int r = (int)(c->parameters[0] * g.pixels_per_mm);
                draw_circle_outline(dc, p.x - r, p.y - r, p.x + r, p.y + r);
            }
            else if (c->kind == PM_CURVE_ARC) {
                PmPointInfo ep = { 0 }; for (size_t q = 0;q < g.clipboard_point_count;q++)if (g.clipboard_points[q].id == c->point_c)ep = g.clipboard_points[q];
                draw_circle_arc_geometry(dc, a.x + dx, a.y + dy, b.x + dx, b.y + dy, ep.x + dx, ep.y + dy, 96);
            }
            else if (c->kind == PM_CURVE_ELLIPSE) {
                draw_ellipse_geometry(dc, a.x + dx, a.y + dy, b.x + dx, b.y + dy, c->parameters[0], 96);
            }
            else if (c->kind == PM_CURVE_ELLIPSE_ARC) {
                draw_ellipse_arc_geometry(dc, a.x + dx, a.y + dy, b.x + dx, b.y + dy, c->parameters[0], c->parameters[1], c->parameters[2], 96);
            }
            else if (c->kind == PM_CURVE_SPLINE) {
                for (size_t z = 0;z < g.clipboard_spline_count;z++) if (g.clipboard_splines[z].curve_id == c->id) {
                    size_t sn = g.clipboard_splines[z].count; PmPointInfo* sp = (PmPointInfo*)calloc(sn, sizeof(PmPointInfo));
                    if (sp) { for (size_t k = 0;k < sn;k++)for (size_t q = 0;q < g.clipboard_point_count;q++)if (g.clipboard_points[q].id == g.clipboard_splines[z].point_ids[k]) { sp[k] = g.clipboard_points[q];sp[k].x += dx;sp[k].y += dy;break; }double t0 = c->parameters[2], t1 = c->parameters[3];if (t1 <= t0)t1 = (double)(sn - 1);draw_spline_range(dc, sp, sn, t0, t1, (int)ceil((t1 - t0) * 24.0));free(sp); } break;
                }
            }
        }
        SelectObject(dc, prev); DeleteObject(ghost);
    }
    if (g.dragging_select) {
        RECT box = { g.select_start_x, g.select_start_y, g.select_current_x, g.select_current_y };
        if (box.right < box.left) { LONG q = box.left; box.left = box.right; box.right = q; }
        if (box.bottom < box.top) { LONG q = box.top; box.top = box.bottom; box.bottom = q; }
        HPEN frame = CreatePen(PS_DASH, 1, g.select_current_x >= g.select_start_x ? RGB(35, 145, 90) : RGB(45, 110, 205));
        HBRUSH hollow = (HBRUSH)GetStockObject(HOLLOW_BRUSH);
        HGDIOBJ oldp = SelectObject(dc, frame), oldb = SelectObject(dc, hollow);
        Rectangle(dc, box.left, box.top, box.right, box.bottom);
        SelectObject(dc, oldp); SelectObject(dc, oldb); DeleteObject(frame);
    }
    if (g.has_first) {
        POINT a = world_to_screen(g.first_x, g.first_y), b = world_to_screen(g.preview_x, g.preview_y);
        HPEN preview = CreatePen(PS_DASH, 1, RGB(220, 125, 35));
        old = SelectObject(dc, preview);
        if (g.tool == PM_TOOL_LINE) { MoveToEx(dc, a.x, a.y, NULL); LineTo(dc, b.x, b.y); }
        else if (g.tool == PM_TOOL_CIRCLE) { int r = (int)(hypot(g.preview_x - g.first_x, g.preview_y - g.first_y) * g.pixels_per_mm); draw_circle_outline(dc, a.x - r, a.y - r, a.x + r, a.y + r); }
        else if (g.tool == PM_TOOL_SPLINE) {
            size_t n = g.spline_point_count + (g.has_first ? 1 : 0);
            PmPointInfo* sp = (PmPointInfo*)calloc(n ? n : 1, sizeof(PmPointInfo));
            if (sp) {
                for (size_t i = 0;i < g.spline_point_count;i++) find_point(g.doc, g.spline_point_ids[i], &sp[i]);
                if (g.has_first) { sp[n - 1].x = g.preview_x;sp[n - 1].y = g.preview_y; }
                if (n >= 2) draw_spline_points(dc, sp, n, 24);
                free(sp);
            }
        }
        else if (g.tool == PM_TOOL_ELLIPSE) {
            if (g.ellipse_stage == 1) { POINT m = world_to_screen(g.ellipse_major_x, g.ellipse_major_y); MoveToEx(dc, a.x, a.y, NULL); LineTo(dc, m.x, m.y); }
            else if (g.ellipse_stage == 2) {
                double ux = g.ellipse_major_x - g.first_x, uy = g.ellipse_major_y - g.first_y;
                double major = hypot(ux, uy); if (major > 1e-9) {
                    ux /= major; uy /= major;
                    double minor = fabs((g.preview_x - g.first_x) * (-uy) + (g.preview_y - g.first_y) * ux);
                    if (minor > major) minor = major;
                    /* Временные оси эллипса показывают взаимную перпендикулярность полуосей. */
                    {
                        HPEN axis_pen = CreatePen(PS_DOT, 1, RGB(145, 155, 168));
                        HGDIOBJ old_axis = SelectObject(dc, axis_pen);
                        POINT m1 = world_to_screen(g.first_x - major * ux, g.first_y - major * uy);
                        POINT m2 = world_to_screen(g.first_x + major * ux, g.first_y + major * uy);
                        POINT n1 = world_to_screen(g.first_x - minor * (-uy), g.first_y - minor * ux);
                        POINT n2 = world_to_screen(g.first_x + minor * (-uy), g.first_y + minor * ux);
                        MoveToEx(dc, m1.x, m1.y, NULL); LineTo(dc, m2.x, m2.y);
                        MoveToEx(dc, n1.x, n1.y, NULL); LineTo(dc, n2.x, n2.y);
                        SelectObject(dc, old_axis); DeleteObject(axis_pen);
                    }
                    draw_ellipse_geometry(dc, g.first_x, g.first_y, g.ellipse_major_x, g.ellipse_major_y, minor, 96);
                }
            }
        }
        SelectObject(dc, old); DeleteObject(preview);
    }
    /* Пунктирные направляющие динамического выравнивания. */
    if (g.guide_x_active || g.guide_y_active) {
        HPEN guide = CreatePen(PS_DASH, 1, RGB(225, 175, 35));
        HGDIOBJ oldg = SelectObject(dc, guide);
        if (g.guide_x_active) {
            POINT a = world_to_screen(g.guide_x, 0.0);
            MoveToEx(dc, a.x, PM_TOOLBAR_H, NULL); LineTo(dc, a.x, g.client_h - PM_BOTTOM_UI_H);
        }
        if (g.guide_y_active) {
            POINT a = world_to_screen(0.0, g.guide_y);
            MoveToEx(dc, 0, a.y, NULL); LineTo(dc, g.client_w, a.y);
        }
        SelectObject(dc, oldg); DeleteObject(guide);
    }
    if (g.snap_active) {
        POINT sp = world_to_screen(g.snap_x, g.snap_y); HPEN spen = CreatePen(PS_SOLID, 2, RGB(20, 155, 105));
        HBRUSH hollow = (HBRUSH)GetStockObject(HOLLOW_BRUSH); HGDIOBJ op = SelectObject(dc, spen), ob = SelectObject(dc, hollow);
        if (g.snap_kind == 10 || g.snap_kind == 11 || g.snap_kind == 12) {
            if (g.snap_kind == 12) { MoveToEx(dc, sp.x - 7, sp.y, NULL); LineTo(dc, sp.x + 7, sp.y); MoveToEx(dc, sp.x, sp.y - 7, NULL); LineTo(dc, sp.x, sp.y + 7); }
            else if (g.snap_kind == 10) { MoveToEx(dc, sp.x - 5, sp.y - 5, NULL); LineTo(dc, sp.x + 5, sp.y + 5); }
            else { MoveToEx(dc, sp.x - 5, sp.y + 5, NULL); LineTo(dc, sp.x + 5, sp.y - 5); }
        }
        else if (g.snap_kind == 1) { MoveToEx(dc, sp.x - 6, sp.y - 6, NULL); LineTo(dc, sp.x + 6, sp.y + 6); MoveToEx(dc, sp.x - 6, sp.y + 6, NULL); LineTo(dc, sp.x + 6, sp.y - 6); }
        else if (g.snap_kind == 2) { POINT q[4] = { { sp.x,sp.y - 7 },{ sp.x + 7,sp.y },{ sp.x,sp.y + 7 },{ sp.x - 7,sp.y } }; Polygon(dc, q, 4); }
        else if (g.snap_kind == 3) Ellipse(dc, sp.x - 6, sp.y - 6, sp.x + 6, sp.y + 6);
        else if (g.snap_kind == 4) { Rectangle(dc, sp.x - 5, sp.y - 5, sp.x + 6, sp.y + 6); }
        else if (g.snap_kind == 5) { MoveToEx(dc, sp.x - 8, sp.y, NULL); LineTo(dc, sp.x + 8, sp.y); }
        else if (g.snap_kind == 6) { MoveToEx(dc, sp.x, sp.y - 8, NULL); LineTo(dc, sp.x, sp.y + 8); }
        else if (g.snap_kind == 7) { MoveToEx(dc, sp.x - 7, sp.y - 7, NULL); LineTo(dc, sp.x + 7, sp.y + 7); MoveToEx(dc, sp.x - 7, sp.y + 7, NULL); LineTo(dc, sp.x + 7, sp.y - 7); }
        else if (g.snap_kind == 8) { MoveToEx(dc, sp.x - 8, sp.y, NULL); LineTo(dc, sp.x + 8, sp.y); MoveToEx(dc, sp.x, sp.y - 8, NULL); LineTo(dc, sp.x, sp.y + 8); TextOutW(dc, sp.x + 10, sp.y + 5, L"0,0", 3); }
        else if (g.snap_kind == 9) { Rectangle(dc, sp.x - 5, sp.y - 5, sp.x + 6, sp.y + 6); MoveToEx(dc, sp.x - 9, sp.y, NULL); LineTo(dc, sp.x + 9, sp.y); MoveToEx(dc, sp.x, sp.y - 9, NULL); LineTo(dc, sp.x, sp.y + 9); }
        else if (g.snap_kind == 13 || g.snap_kind == 14) { POINT q[4] = { { sp.x,sp.y - 8 },{ sp.x + 8,sp.y },{ sp.x,sp.y + 8 },{ sp.x - 8,sp.y } }; Polygon(dc, q, 4); }
        SelectObject(dc, op); SelectObject(dc, ob); DeleteObject(spen);
    }
}
static void draw_toolbar(HDC dc) {
    RECT r = { 0,0,g.client_w,PM_TOOLBAR_H }; HBRUSH b = CreateSolidBrush(RGB(242, 244, 247)); FillRect(dc, &r, b); DeleteObject(b);
    SetBkMode(dc, TRANSPARENT); SetTextColor(dc, RGB(55, 60, 68));
    SetTextColor(dc, RGB(90, 96, 105));
    TextOutW(dc, 450, 14, g_status, (int)wcslen(g_status));
}
static int add_line_ids(uint64_t a, uint64_t b) {
    if (!a || !b || a == b) return 0;
    return pm_add_line(g.doc, a, b) != 0;
}
static void add_circle(double x, double y, double r) {
    uint64_t c = pm_add_point(g.doc, x, y); if (c) pm_add_circle(g.doc, c, r);
}

/* -------------------------------------------------------------------------
   Trim engine. Curves are sampled only for intersection discovery; retained
   geometry is recreated analytically (line/circle/ellipse) or as an exact
   parameter interval of the original Catmull-Rom spline.
   ------------------------------------------------------------------------- */

typedef struct TrimSample { double x, y, t; } TrimSample;
typedef struct TrimHit { double t, x, y; } TrimHit;

static int curve_is_closed(const PmCurveInfo* c) {
    return c->kind == PM_CURVE_CIRCLE || c->kind == PM_CURVE_ELLIPSE;
}
static int curve_eval_trim(const PmCurveInfo* c, double t, double* x, double* y) {
    PmPointInfo a, b, d;
    const double tau = 6.2831853071795864769;
    if (curve_is_closed(c)) { t = fmod(t, 1.0); if (t < 0)t += 1.0; }
    else t = clampd(t, 0.0, 1.0);
    if (c->kind == PM_CURVE_LINE && find_point(g.doc, c->point_a, &a) && find_point(g.doc, c->point_b, &b)) {
        *x = a.x + (b.x - a.x) * t; *y = a.y + (b.y - a.y) * t; return 1;
    }
    if (c->kind == PM_CURVE_CIRCLE && find_point(g.doc, c->point_a, &a)) {
        double q = tau * t; *x = a.x + c->parameters[0] * cos(q); *y = a.y + c->parameters[0] * sin(q); return 1;
    }
    if (c->kind == PM_CURVE_ARC && find_point(g.doc, c->point_a, &a) && find_point(g.doc, c->point_b, &b) && find_point(g.doc, c->point_c, &d)) {
        double r = hypot(b.x - a.x, b.y - a.y), q0 = atan2(b.y - a.y, b.x - a.x), q1 = atan2(d.y - a.y, d.x - a.x);
        double sw = fmod(q1 - q0 + tau, tau), q = q0 + sw * t; *x = a.x + r * cos(q); *y = a.y + r * sin(q); return 1;
    }
    if ((c->kind == PM_CURVE_ELLIPSE || c->kind == PM_CURVE_ELLIPSE_ARC) && find_point(g.doc, c->point_a, &a) && find_point(g.doc, c->point_b, &b)) {
        double ux = b.x - a.x, uy = b.y - a.y, major = hypot(ux, uy), minor = c->parameters[0];
        if (major <= 1e-12 || minor <= 1e-12)return 0; ux /= major;uy /= major;
        double vx = -uy, vy = ux, ang = c->kind == PM_CURVE_ELLIPSE_ARC ? c->parameters[1] + c->parameters[2] * t : tau * t;
        *x = a.x + major * cos(ang) * ux + minor * sin(ang) * vx;
        *y = a.y + major * cos(ang) * uy + minor * sin(ang) * vy; return 1;
    }
    if (c->kind == PM_CURVE_SPLINE) {
        PmPointInfo* pts = NULL; size_t n = 0; double t0, t1, st;
        if (!get_spline_points(c->id, &pts, &n))return 0;
        t0 = c->parameters[2];t1 = c->parameters[3];if (t1 <= t0)t1 = (double)(n - 1);
        st = t0 + (t1 - t0) * t; spline_eval(pts, n, st, x, y); free(pts); return 1;
    }
    return 0;
}
static double trim_clamp(double v, double lo, double hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}
static double trim_cross(double ax, double ay, double bx, double by) {
    return ax * by - ay * bx;
}
static int trim_add_hit(TrimHit* hits, size_t* count, size_t cap, double t, double x, double y) {
    for (size_t i = 0;i < *count;i++) {
        if (fabs(hits[i].t - t) < 1e-6 || hypot(hits[i].x - x, hits[i].y - y) < 1e-6) return 1;
    }
    if (*count >= cap) return 0;
    hits[*count].t = t; hits[*count].x = x; hits[*count].y = y; (*count)++;
    return 1;
}
static int trim_hit_compare(const void* a, const void* b) {
    double d = ((const TrimHit*)a)->t - ((const TrimHit*)b)->t;
    return d < 0 ? -1 : (d > 0 ? 1 : 0);
}
static void trim_rollback_new_curves(uint64_t first_new_index) {
    uint64_t count = 0;
    if (!pm_get_curve_count(g.doc, &count) || count <= first_new_index) return;
    {
        size_t n = (size_t)(count - first_new_index);
        uint64_t* ids = (uint64_t*)malloc(n * sizeof(uint64_t));
        if (!ids) return;
        for (size_t i = 0;i < n;i++) {
            PmCurveInfo c;
            if (pm_get_curve(g.doc, first_new_index + i, &c)) ids[i] = c.id;
            else ids[i] = 0;
        }
        for (size_t i = 0;i < n;i++) if (ids[i]) pm_delete_curves(g.doc, &ids[i], 1);
        free(ids);
    }
}
static int trim_add_point(double x, double y, uint64_t* id) {
    *id = get_or_add_point(x, y); return *id != 0;
}

/* Refine a polyline crossing against the actual parametric curves.
   The segment intersection supplies only the initial (t,u); Newton solves
   C_target(t) == C_other(u) on the current live curve definitions. */
static int trim_refine_intersection(const PmCurveInfo* a, const PmCurveInfo* b,
    double* ta, double* tb, double* ox, double* oy) {
    double t = *ta, u = *tb, ax, ay, bx, by;
    double previous = HUGE_VAL;
    for (int k = 0;k < 40;k++) {
        double at1, at2, bt1, bt2, axp, ayp, axm, aym, bxp, byp, bxm, bym;
        double dt = 1e-5, du = 1e-5, dax, day, dbx, dby, rx, ry;
        double aa, ab, bb, r1, r2, lambda, det, st, su, old_error;
        if (!curve_eval_trim(a, t, &ax, &ay) || !curve_eval_trim(b, u, &bx, &by)) return 0;
        rx = ax - bx; ry = ay - by; old_error = hypot(rx, ry);
        if (old_error < 1e-9) break;
        at1 = trim_clamp(t + dt, 0.0, 1.0); at2 = trim_clamp(t - dt, 0.0, 1.0);
        bt1 = trim_clamp(u + du, 0.0, 1.0); bt2 = trim_clamp(u - du, 0.0, 1.0);
        if (!curve_eval_trim(a, at1, &axp, &ayp) || !curve_eval_trim(a, at2, &axm, &aym) ||
            !curve_eval_trim(b, bt1, &bxp, &byp) || !curve_eval_trim(b, bt2, &bxm, &bym)) return 0;
        dax = (axp - axm) / fmax(at1 - at2, 1e-12); day = (ayp - aym) / fmax(at1 - at2, 1e-12);
        dbx = (bxp - bxm) / fmax(bt1 - bt2, 1e-12); dby = (byp - bym) / fmax(bt1 - bt2, 1e-12);
        /* Damped Gauss-Newton remains usable when the two tangents are nearly parallel. */
        aa = dax * dax + day * day; ab = -(dax * dbx + day * dby); bb = dbx * dbx + dby * dby;
        r1 = -(dax * rx + day * ry); r2 = dbx * rx + dby * ry;
        lambda = fmax(1e-18, (aa + bb) * 1e-10);
        det = (aa + lambda) * (bb + lambda) - ab * ab;
        if (det <= 1e-30) break;
        st = (r1 * (bb + lambda) - ab * r2) / det;
        su = ((aa + lambda) * r2 - ab * r1) / det;
        if (fabs(st) > 0.15) st = copysign(0.15, st);
        if (fabs(su) > 0.15) su = copysign(0.15, su);
        {
            int accepted = 0;
            double factor = 1.0;
            for (int ls = 0;ls < 10;ls++, factor *= 0.5) {
                double nt = trim_clamp(t + st * factor, 0.0, 1.0), nu = trim_clamp(u + su * factor, 0.0, 1.0);
                double nax, nay, nbx, nby, error;
                if (!curve_eval_trim(a, nt, &nax, &nay) || !curve_eval_trim(b, nu, &nbx, &nby)) continue;
                error = hypot(nax - nbx, nay - nby);
                if (error <= old_error || error < 1e-9) { t = nt;u = nu;previous = error;accepted = 1;break; }
            }
            if (!accepted) break;
        }
        if (previous < 1e-9 || fabs(st) + fabs(su) < 1e-10) break;
    }
    if (!curve_eval_trim(a, t, &ax, &ay) || !curve_eval_trim(b, u, &bx, &by)) return 0;
    /* Do not accept merely-near curves as intersections. The candidate stage may
       use a wider geometric tolerance, but the refined parametric points must agree. */
    if (hypot(ax - bx, ay - by) > 1e-8) return 0;
    *ta = t; *tb = u; *ox = (ax + bx) * 0.5; *oy = (ay + by) * 0.5;
    return 1;
}
typedef struct TrimSampleList {
    TrimSample* items;
    size_t count;
    size_t capacity;
} TrimSampleList;

static int trim_sample_push(TrimSampleList* list, double t, double x, double y) {
    if (list->count >= 32768) return 0;
    if (list->count == list->capacity) {
        size_t cap = list->capacity ? list->capacity * 2 : 64;
        TrimSample* p;
        if (cap > 32768) cap = 32768;
        p = (TrimSample*)realloc(list->items, cap * sizeof(TrimSample));
        if (!p) return 0;
        list->items = p; list->capacity = cap;
    }
    list->items[list->count].t = t;
    list->items[list->count].x = x;
    list->items[list->count].y = y;
    list->count++;
    return 1;
}

/* Adaptive subdivision: test quarter, midpoint and three-quarter positions against
   the chord. This avoids missing local bends that a midpoint-only test can overlook. */
static int trim_subdivide(const PmCurveInfo* c, TrimSampleList* list,
    double t0, double x0, double y0, double t1, double x1, double y1,
    double tolerance, int depth) {
    double tq1 = t0 + (t1 - t0) * 0.25, tm = t0 + (t1 - t0) * 0.5, tq3 = t0 + (t1 - t0) * 0.75;
    double xq1, yq1, xm, ym, xq3, yq3, dx = x1 - x0, dy = y1 - y0;
    double e1, e2, e3;
    if (!curve_eval_trim(c, tq1, &xq1, &yq1) || !curve_eval_trim(c, tm, &xm, &ym) || !curve_eval_trim(c, tq3, &xq3, &yq3)) return 0;
    e1 = hypot(xq1 - (x0 + dx * 0.25), yq1 - (y0 + dy * 0.25));
    e2 = hypot(xm - (x0 + dx * 0.5), ym - (y0 + dy * 0.5));
    e3 = hypot(xq3 - (x0 + dx * 0.75), yq3 - (y0 + dy * 0.75));
    if (depth >= 18 || fmax(e1, fmax(e2, e3)) <= tolerance)
        return trim_sample_push(list, t1, x1, y1);
    if (!trim_subdivide(c, list, t0, x0, y0, tm, xm, ym, tolerance, depth + 1)) return 0;
    return trim_subdivide(c, list, tm, xm, ym, t1, x1, y1, tolerance, depth + 1);
}

static int trim_sample_curve(const PmCurveInfo* c, TrimSampleList* out) {
    double x0, y0, x1, y1, scale = 1.0, tolerance;
    memset(out, 0, sizeof(*out));
    if (!curve_eval_trim(c, 0.0, &x0, &y0) || !curve_eval_trim(c, 1.0, &x1, &y1)) return 0;
    /* A coarse scale estimate makes the flatness threshold scale-independent. */
    for (int i = 1;i < 8;i++) {
        double x, y;
        if (!curve_eval_trim(c, (double)i / 8.0, &x, &y)) return 0;
        scale = fmax(scale, hypot(x - x0, y - y0));
    }
    tolerance = fmax(1e-7, scale * 1e-5);
    if (!trim_sample_push(out, 0.0, x0, y0) || !trim_subdivide(c, out, 0.0, x0, y0, 1.0, x1, y1, tolerance, 0)) {
        free(out->items); memset(out, 0, sizeof(*out)); return 0;
    }
    return out->count >= 2;
}

static double trim_nearest_parameter(const PmCurveInfo* c, double x, double y, double* out_distance) {
    double best = 1e100, best_t = 0.0;
    TrimSampleList samples;
    if (!trim_sample_curve(c, &samples)) return 0.0;
    for (size_t i = 0;i + 1 < samples.count;i++) {
        double dx = samples.items[i + 1].x - samples.items[i].x, dy = samples.items[i + 1].y - samples.items[i].y;
        double l = dx * dx + dy * dy;
        double q = l > 1e-24 ? trim_clamp(((x - samples.items[i].x) * dx + (y - samples.items[i].y) * dy) / l, 0.0, 1.0) : 0.0;
        double px = samples.items[i].x + q * dx, py = samples.items[i].y + q * dy, d = hypot(x - px, y - py);
        if (d < best) { best = d; best_t = samples.items[i].t + (samples.items[i + 1].t - samples.items[i].t) * q; }
    }
    free(samples.items);
    /* Minimize squared distance locally on the exact curve. */
    {
        double t = best_t;
        for (int k = 0;k < 16;k++) {
            double p1x, p1y, px, py, mx, my, dt = 1e-5;
            double tp = trim_clamp(t + dt, 0, 1), tm = trim_clamp(t - dt, 0, 1);
            double f, fp, fm, der, second, step;
            if (!curve_eval_trim(c, t, &px, &py) || !curve_eval_trim(c, tp, &p1x, &p1y) || !curve_eval_trim(c, tm, &mx, &my)) break;
            f = (px - x) * (px - x) + (py - y) * (py - y);
            fp = (p1x - x) * (p1x - x) + (p1y - y) * (p1y - y);
            fm = (mx - x) * (mx - x) + (my - y) * (my - y);
            der = (fp - fm) / fmax(tp - tm, 1e-12);
            second = (fp - 2 * f + fm) / fmax(((tp - tm) * 0.5) * ((tp - tm) * 0.5), 1e-18);
            if (fabs(second) < 1e-14) break;
            step = trim_clamp(der / second, -0.02, 0.02);
            t = trim_clamp(t - step, 0, 1);
            if (fabs(step) < 1e-9) break;
        }
        {
            double qx, qy;
            if (!curve_eval_trim(c, t, &qx, &qy)) return best_t;
            if (out_distance) *out_distance = hypot(qx - x, qy - y);
        }
        return t;
    }
}
static int trim_add_piece(const PmCurveInfo* c, double t0, double t1) {
    const double tau = 6.2831853071795864769;
    double x0, y0, x1, y1; uint64_t p0, p1, pc;
    if (t1 - t0 < 1e-7)return 1;
    if (c->kind == PM_CURVE_SPLINE) {
        size_t n = 0; double a = c->parameters[2], b = c->parameters[3];
        if (!pm_get_spline_point_count(g.doc, c->id, &n))return 0;
        if (b <= a)b = (double)(n - 1);
        uint64_t* ids = (uint64_t*)malloc(n * sizeof(uint64_t)); if (!ids)return 0;
        for (size_t i = 0;i < n;i++) if (!pm_get_spline_point(g.doc, c->id, i, &ids[i])) { free(ids);return 0; }
        uint64_t id = pm_add_spline_range(g.doc, ids, n, a + (b - a) * t0, a + (b - a) * t1);free(ids);return id != 0;
    }
    if (!curve_eval_trim(c, t0, &x0, &y0) || !curve_eval_trim(c, t1, &x1, &y1))return 0;
    if (c->kind == PM_CURVE_LINE) {
        return trim_add_point(x0, y0, &p0) && trim_add_point(x1, y1, &p1) && pm_add_line(g.doc, p0, p1) != 0;
    }
    if (c->kind == PM_CURVE_CIRCLE || c->kind == PM_CURVE_ARC) {
        if (!trim_add_point(x0, y0, &p0) || !trim_add_point(x1, y1, &p1))return 0;
        pc = c->point_a;
        return pm_add_arc(g.doc, pc, p0, p1) != 0;
    }
    if (c->kind == PM_CURVE_ELLIPSE || c->kind == PM_CURVE_ELLIPSE_ARC) {
        double start = c->kind == PM_CURVE_ELLIPSE_ARC ? c->parameters[1] + c->parameters[2] * t0 : tau * t0;
        double sweep = c->kind == PM_CURVE_ELLIPSE_ARC ? c->parameters[2] * (t1 - t0) : tau * (t1 - t0);
        return pm_add_ellipse_arc(g.doc, c->point_a, c->point_b, c->parameters[0], start, sweep) != 0;
    }
    return 0;
}


/* Closest parameters of two finite line segments. Unlike a cross-product-only
   test this also returns a useful seed for nearly parallel/tangent curve pairs. */
static double trim_segment_closest(double px, double py, double qx, double qy,
    double ax, double ay, double bx, double by,
    double* out_s, double* out_t) {
    double ux = qx - px, uy = qy - py, vx = bx - ax, vy = by - ay, wx = px - ax, wy = py - ay;
    double aa = ux * ux + uy * uy, bb = ux * vx + uy * vy, cc = vx * vx + vy * vy;
    double dd = ux * wx + uy * wy, ee = vx * wx + vy * wy;
    double denom = aa * cc - bb * bb, sN, sD = denom, tN, tD = denom;
    const double eps = 1e-24;
    if (aa <= eps && cc <= eps) { *out_s = 0;*out_t = 0;return hypot(px - ax, py - ay); }
    if (aa <= eps) { *out_s = 0;*out_t = trim_clamp(ee / cc, 0, 1); }
    else if (cc <= eps) { *out_t = 0;*out_s = trim_clamp(-dd / aa, 0, 1); }
    else {
        if (denom < eps) { sN = 0;sD = 1;tN = ee;tD = cc; }
        else {
            sN = bb * ee - cc * dd;tN = aa * ee - bb * dd;
            if (sN < 0) { sN = 0;tN = ee;tD = cc; }
            else if (sN > sD) { sN = sD;tN = ee + bb;tD = cc; }
        }
        if (tN < 0) { tN = 0; if (-dd < 0)sN = 0; else if (-dd > aa)sN = sD; else { sN = -dd;sD = aa; } }
        else if (tN > tD) { tN = tD; if ((-dd + bb) < 0)sN = 0; else if ((-dd + bb) > aa)sN = sD; else { sN = (-dd + bb);sD = aa; } }
        *out_s = fabs(sN) < eps ? 0 : sN / sD;
        *out_t = fabs(tN) < eps ? 0 : tN / tD;
    }
    if (aa <= eps) *out_s = 0;
    if (cc <= eps) *out_t = 0;
    *out_s = trim_clamp(*out_s, 0, 1); *out_t = trim_clamp(*out_t, 0, 1);
    return hypot((px + ux * (*out_s)) - (ax + vx * (*out_t)),
        (py + uy * (*out_s)) - (ay + vy * (*out_t)));
}

static double trim_sample_scale(const TrimSampleList* list) {
    double minx = HUGE_VAL, miny = HUGE_VAL, maxx = -HUGE_VAL, maxy = -HUGE_VAL;
    for (size_t i = 0;i < list->count;i++) {
        minx = fmin(minx, list->items[i].x); maxx = fmax(maxx, list->items[i].x);
        miny = fmin(miny, list->items[i].y); maxy = fmax(maxy, list->items[i].y);
    }
    return fmax(1.0, hypot(maxx - minx, maxy - miny));
}

static int trim_curve_at(double wx, double wy, uint64_t curve_id) {
    PmCurveInfo target;
    uint64_t ncurves = 0;
    const size_t HIT_CAP = 4096;
    TrimSampleList own = { 0 };
    TrimHit* hits = (TrimHit*)malloc(HIT_CAP * sizeof(TrimHit));
    size_t hit_count = 0;
    double click_t = 0.0;
    int closed = 0, found = 0;
    if (!hits) { g_status = L"Trim: недостаточно памяти.";return 0; }
    if (!pm_get_curve_count(g.doc, &ncurves)) { free(hits);return 0; }
    for (uint64_t i = 0;i < ncurves;i++) {
        PmCurveInfo c;
        if (pm_get_curve(g.doc, i, &c) && c.id == curve_id) { target = c;found = 1;break; }
    }
    if (!found) { free(hits);return 0; }
    closed = curve_is_closed(&target);
    if (!trim_sample_curve(&target, &own)) { free(hits);g_status = L"Trim: не удалось адаптивно вычислить целевую кривую.";return 0; }

    /* Always project the raw click onto the current, live target geometry. */
    click_t = trim_nearest_parameter(&target, wx, wy, NULL);
    if (!pm_get_curve_count(g.doc, &ncurves)) { free(own.items);free(hits);return 0; }

    for (uint64_t ci = 0;ci < ncurves;ci++) {
        PmCurveInfo other;
        TrimSampleList samples = { 0 };
        if (!pm_get_curve(g.doc, ci, &other) || other.id == target.id) continue;
        if (!trim_sample_curve(&other, &samples)) continue;
        {
            /* Candidate tolerance covers the maximum chord deviation of both
               adaptive polylines. It is only a seed tolerance, never the final
               intersection acceptance tolerance. */
            double candidate_tol = fmax(1e-7, fmax(trim_sample_scale(&own), trim_sample_scale(&samples)) * 3e-5);
            for (size_t i = 0;i + 1 < own.count;i++) {
                double rx = own.items[i + 1].x - own.items[i].x, ry = own.items[i + 1].y - own.items[i].y;
                double aminx = fmin(own.items[i].x, own.items[i + 1].x) - candidate_tol, amaxx = fmax(own.items[i].x, own.items[i + 1].x) + candidate_tol;
                double aminy = fmin(own.items[i].y, own.items[i + 1].y) - candidate_tol, amaxy = fmax(own.items[i].y, own.items[i + 1].y) + candidate_tol;
                for (size_t j = 0;j + 1 < samples.count;j++) {
                    double sx = samples.items[j + 1].x - samples.items[j].x, sy = samples.items[j + 1].y - samples.items[j].y;
                    double bminx = fmin(samples.items[j].x, samples.items[j + 1].x), bmaxx = fmax(samples.items[j].x, samples.items[j + 1].x);
                    double bminy = fmin(samples.items[j].y, samples.items[j + 1].y), bmaxy = fmax(samples.items[j].y, samples.items[j + 1].y);
                    double den = trim_cross(rx, ry, sx, sy), qx = samples.items[j].x - own.items[i].x, qy = samples.items[j].y - own.items[i].y;
                    double ta = 0, tb = 0, tt, uu, hx, hy, segdist;
                    if (bminx > amaxx || bmaxx<aminx || bminy>amaxy || bmaxy < aminy) continue;
                    if (fabs(den) > 1e-12 * hypot(rx, ry) * hypot(sx, sy)) {
                        double ia = trim_cross(qx, qy, sx, sy) / den;
                        double ib = trim_cross(qx, qy, rx, ry) / den;
                        if (ia >= -1e-9 && ia <= 1.0 + 1e-9 && ib >= -1e-9 && ib <= 1.0 + 1e-9) { ta = trim_clamp(ia, 0, 1);tb = trim_clamp(ib, 0, 1);segdist = 0.0; }
                        else segdist = trim_segment_closest(own.items[i].x, own.items[i].y, own.items[i + 1].x, own.items[i + 1].y,
                            samples.items[j].x, samples.items[j].y, samples.items[j + 1].x, samples.items[j + 1].y, &ta, &tb);
                    }
                    else {
                        /* Near-parallel and tangent neighborhoods still produce seeds. */
                        segdist = trim_segment_closest(own.items[i].x, own.items[i].y, own.items[i + 1].x, own.items[i + 1].y,
                            samples.items[j].x, samples.items[j].y, samples.items[j + 1].x, samples.items[j + 1].y, &ta, &tb);
                    }
                    if (segdist > candidate_tol) continue;
                    tt = own.items[i].t + (own.items[i + 1].t - own.items[i].t) * ta;
                    uu = samples.items[j].t + (samples.items[j + 1].t - samples.items[j].t) * tb;
                    if (trim_refine_intersection(&target, &other, &tt, &uu, &hx, &hy)) {
                        if (!trim_add_hit(hits, &hit_count, HIT_CAP, tt, hx, hy)) {
                            free(samples.items);free(own.items);free(hits);
                            g_status = L"Trim: слишком много пересечений; отсечение отменено.";return 0;
                        }
                    }
                }
            }
        }
        free(samples.items);
    }
    free(own.items);

    if (hit_count == 0) {
        uint64_t id = target.id;
        int ok = pm_delete_curves(g.doc, &id, 1);
        free(hits);
        g_status = ok ? L"Trim: пересечений нет — кривая удалена целиком." : L"Trim: не удалось удалить кривую.";
        return ok;
    }
    qsort(hits, hit_count, sizeof(TrimHit), trim_hit_compare);
    if (closed && hit_count > 1 && hypot(hits[0].x - hits[hit_count - 1].x, hits[0].y - hits[hit_count - 1].y) < 1e-6) hit_count--;
    {
        size_t before = SIZE_MAX, after = SIZE_MAX;
        for (size_t i = 0;i < hit_count;i++) {
            if (hits[i].t < click_t - 1e-7) before = i;
            if (hits[i].t > click_t + 1e-7 && after == SIZE_MAX) after = i;
        }
        if (closed) {
            if (hit_count < 2) { free(hits);g_status = L"Trim: для замкнутой кривой нужно не менее двух пересечений.";return 0; }
            if (before == SIZE_MAX) before = hit_count - 1;
            if (after == SIZE_MAX) after = 0;
            {
                double a = hits[before].t, b = hits[after].t, keep0, keep1;
                uint64_t before_count = 0;
                if (b <= a)b += 1.0;
                keep0 = fmod(b, 1.0);keep1 = a;
                if (keep1 <= keep0)keep1 += 1.0;
                pm_get_curve_count(g.doc, &before_count);
                if (trim_add_piece(&target, keep0, keep1)) {
                    uint64_t id = target.id;
                    if (pm_delete_curves(g.doc, &id, 1)) { free(hits);g_status = L"Trim: участок между пересечениями отсечён.";return 1; }
                }
                trim_rollback_new_curves(before_count);
            }
        }
        else {
            double a = (before == SIZE_MAX) ? 0.0 : hits[before].t;
            double b = (after == SIZE_MAX) ? 1.0 : hits[after].t;
            uint64_t before_count = 0;
            int ok1 = 1, ok2 = 1;
            pm_get_curve_count(g.doc, &before_count);
            if (a > 1e-7) ok1 = trim_add_piece(&target, 0.0, a);
            if (ok1 && b < 1.0 - 1e-7) ok2 = trim_add_piece(&target, b, 1.0);
            if (ok1 && ok2) {
                uint64_t id = target.id;
                if (pm_delete_curves(g.doc, &id, 1)) { free(hits);g_status = L"Trim: участок кривой отсечён.";return 1; }
            }
            trim_rollback_new_curves(before_count);
        }
    }
    free(hits);
    g_status = L"Trim: не удалось создать оставшиеся участки.";
    return 0;
}
static void trim_click(int sx, int sy) {
    double wx, wy;
    double best_distance = HUGE_VAL;
    const double pick_tolerance = 7.0 / g.pixels_per_mm;
    uint64_t count = 0, id = 0;
    screen_to_world(sx, sy, &wx, &wy);
    if (!pm_get_curve_count(g.doc, &count)) return;

    /* Several curves can overlap within the screen pick tolerance. Do not select
       whichever curve happens to be last in the document: select the curve whose
       actual parametric geometry is nearest to the raw cursor position. */
    for (uint64_t i = 0;i < count;i++) {
        PmCurveInfo c;
        double distance = HUGE_VAL;
        if (!pm_get_curve(g.doc, i, &c)) continue;
        (void)trim_nearest_parameter(&c, wx, wy, &distance);
        if (distance <= pick_tolerance && distance < best_distance) {
            best_distance = distance;
            id = c.id;
        }
    }
    if (!id) {
        g_status = L"Trim: щёлкните по кривой, которую нужно отсечь.";
        return;
    }
    (void)trim_curve_at(wx, wy, id);
    InvalidateRect(g.hwnd, NULL, FALSE);
}

static void set_tool(int tool) {
    if (tool == g.tool && tool != PM_TOOL_SELECT) tool = PM_TOOL_SELECT;
    g.tool = tool; g.has_first = 0; g.chain_start_point_id = 0; g.current_point_id = 0;
    g.snap_active = 0; g.guide_x_active = 0; g.guide_y_active = 0; g.dragging_move = 0; g.dragging_select = 0;
    if (tool == PM_TOOL_TRIM) { g.clipboard_wait_base = 0; g.paste_mode = 0; }
    g.ellipse_stage = 0; reset_spline_builder();
    g_status = tool == PM_TOOL_TRIM ? L"Trim: щёлкните по участку кривой между пересечениями. Без пересечений кривая удаляется целиком. Esc — выход." : (tool == PM_TOOL_SPLINE ? L"Сплайн: щёлкайте, задавая точки прохождения кривой; двойной щелчок завершает. Esc — выход." : (tool == PM_TOOL_LINE ? L"Линия: щёлкните начало, затем последовательно задавайте вершины. Двойной щелчок завершает цепочку; Esc — выход." :
        (tool == PM_TOOL_CIRCLE ? L"Окружность: щёлкните центр и задайте радиус. Esc — выход." :
            (tool == PM_TOOL_ELLIPSE ? L"Эллипс: центр → большая полуось (горизонталь/вертикаль/45°) → перпендикулярная малая полуось. Esc — выход." : L"Режим выбора: щелчок, Ctrl+щелчок или рамка. Delete — удалить."))));
    InvalidateRect(g.hwnd, NULL, FALSE);
    if (g.line_button) InvalidateRect(g.line_button, NULL, TRUE);
    if (g.circle_button) InvalidateRect(g.circle_button, NULL, TRUE);
    if (g.ellipse_button) InvalidateRect(g.ellipse_button, NULL, TRUE);
    if (g.spline_button) InvalidateRect(g.spline_button, NULL, TRUE);
    if (g.trim_button) InvalidateRect(g.trim_button, NULL, TRUE);
}
typedef struct PmContourEndpoint { double x, y; } PmContourEndpoint;
static int append_contour_endpoint(PmContourEndpoint* endpoints, size_t* count, double x, double y) {
    if (*count >= 4096) return 0;
    endpoints[*count].x = x; endpoints[*count].y = y; ++(*count); return 1;
}
static int get_curve_endpoint_pair(const PmCurveInfo* c, double* x0, double* y0, double* x1, double* y1) {
    PmPointInfo a, b;
    if (c->kind == PM_CURVE_LINE) {
        if (!find_point(g.doc, c->point_a, &a) || !find_point(g.doc, c->point_b, &b)) return 0;
        *x0 = a.x; *y0 = a.y; *x1 = b.x; *y1 = b.y; return 1;
    }
    if (c->kind == PM_CURVE_ARC) {
        if (!find_point(g.doc, c->point_b, &a) || !find_point(g.doc, c->point_c, &b)) return 0;
        *x0 = a.x; *y0 = a.y; *x1 = b.x; *y1 = b.y; return 1;
    }
    if (c->kind == PM_CURVE_SPLINE) {
        PmPointInfo* pts = NULL; size_t n = 0;
        if (!get_spline_points(c->id, &pts, &n) || n < 2) { free(pts); return 0; }
        double t0 = c->parameters[2], t1 = c->parameters[3];
        if (t1 <= t0) t1 = (double)(n - 1);
        spline_eval(pts, n, t0, x0, y0); spline_eval(pts, n, t1, x1, y1);
        free(pts); return 1;
    }
    if (c->kind == PM_CURVE_ELLIPSE_ARC) {
        if (!find_point(g.doc, c->point_a, &a) || !find_point(g.doc, c->point_b, &b)) return 0;
        double dx = b.x - a.x, dy = b.y - a.y, major = hypot(dx, dy);
        if (major <= 1e-12) return 0;
        double ux = dx / major, uy = dy / major, minor = c->parameters[0];
        double t0 = c->parameters[1], t1 = t0 + c->parameters[2];
        *x0 = a.x + ux * major * cos(t0) - uy * minor * sin(t0);
        *y0 = a.y + uy * major * cos(t0) + ux * minor * sin(t0);
        *x1 = a.x + ux * major * cos(t1) - uy * minor * sin(t1);
        *y1 = a.y + uy * major * cos(t1) + ux * minor * sin(t1);
        return 1;
    }
    return 0;
}
static int validate_closed_contours(void) {
    uint64_t curve_count = 0;
    PmContourEndpoint endpoints[4096];
    size_t endpoint_count = 0;
    if (!pm_get_curve_count(g.doc, &curve_count) || curve_count == 0) return 0;
    for (uint64_t i = 0; i < curve_count; ++i) {
        PmCurveInfo c; double x0, y0, x1, y1;
        if (!pm_get_curve(g.doc, i, &c)) return 0;
        /* Full circles and ellipses are closed single-edge contours. */
        if (c.kind == PM_CURVE_CIRCLE || c.kind == PM_CURVE_ELLIPSE) continue;
        if (!get_curve_endpoint_pair(&c, &x0, &y0, &x1, &y1)) return 0;
        if (!append_contour_endpoint(endpoints, &endpoint_count, x0, y0) ||
            !append_contour_endpoint(endpoints, &endpoint_count, x1, y1)) return 0;
    }
    if (endpoint_count == 0) return 1;
    /* Every endpoint must be paired with exactly one other endpoint. A tolerance
       of 1e-6 mm accommodates floating-point endpoint reconstruction without
       silently healing visibly open contours. */
    for (size_t i = 0; i < endpoint_count; ++i) {
        size_t matches = 0;
        for (size_t j = 0; j < endpoint_count; ++j) {
            if (i == j) continue;
            if (hypot(endpoints[i].x - endpoints[j].x, endpoints[i].y - endpoints[j].y) <= 1e-6)
                ++matches;
        }
        if (matches != 1) return 0;
    }
    return 1;
}

static void draw_tool_button(const DRAWITEMSTRUCT* dis, int active, const wchar_t* caption) {
    HBRUSH bg = CreateSolidBrush(active ? RGB(45, 115, 210) : RGB(235, 238, 242));
    FillRect(dis->hDC, &dis->rcItem, bg); DeleteObject(bg);
    FrameRect(dis->hDC, &dis->rcItem, (HBRUSH)GetStockObject(GRAY_BRUSH));
    SetBkMode(dis->hDC, TRANSPARENT); SetTextColor(dis->hDC, active ? RGB(255, 255, 255) : RGB(45, 50, 58));
    DrawTextW(dis->hDC, caption, -1, (LPRECT)&dis->rcItem, DT_CENTER | DT_VCENTER | DT_SINGLELINE);
}
static void invalidate_work_area(HWND hwnd) {
    /* Keep the toolbar (and its child buttons) out of high-frequency mouse redraws. */
    RECT rc = { 0, PM_TOOLBAR_H, g.client_w, g.client_h };
    InvalidateRect(hwnd, &rc, FALSE);
}
static LRESULT CALLBACK editor_proc(HWND hwnd, UINT msg, WPARAM wp, LPARAM lp) {
    switch (msg) {
    case WM_CREATE:
        g.hwnd = hwnd;
        g.line_button = CreateWindowW(L"BUTTON", L"Линия", WS_CHILD | WS_VISIBLE | BS_OWNERDRAW, 10, 7, 76, 28, hwnd, (HMENU)101, NULL, NULL);
        g.circle_button = CreateWindowW(L"BUTTON", L"Окружность", WS_CHILD | WS_VISIBLE | BS_OWNERDRAW, 92, 7, 104, 28, hwnd, (HMENU)102, NULL, NULL);
        g.ellipse_button = CreateWindowW(L"BUTTON", L"Эллипс", WS_CHILD | WS_VISIBLE | BS_OWNERDRAW, 202, 7, 76, 28, hwnd, (HMENU)103, NULL, NULL);
        g.spline_button = CreateWindowW(L"BUTTON", L"Сплайн", WS_CHILD | WS_VISIBLE | BS_OWNERDRAW, 284, 7, 76, 28, hwnd, (HMENU)104, NULL, NULL);
        g.trim_button = CreateWindowW(L"BUTTON", L"Отсечь", WS_CHILD | WS_VISIBLE | BS_OWNERDRAW, 366, 7, 76, 28, hwnd, (HMENU)105, NULL, NULL);
        g.save_button = CreateWindowW(L"BUTTON", L"Сохранить эскиз", WS_CHILD | WS_VISIBLE | BS_OWNERDRAW, 0, 0, 190, 32, hwnd, (HMENU)106, NULL, NULL);
        return 0;
    case WM_SIZE:
        g.client_w = LOWORD(lp);
        g.client_h = HIWORD(lp);
        if (!g.user_zoomed && g.client_w > 0) g.pixels_per_mm = (double)g.client_w / PM_DEFAULT_VIEW_WIDTH_MM;
        if (g.save_button) MoveWindow(g.save_button, (g.client_w - 190) / 2, g.client_h - PM_FOOTER_H + 7, 190, 32, TRUE);
        InvalidateRect(hwnd, NULL, FALSE);
        return 0;
    case WM_DRAWITEM: {
        DRAWITEMSTRUCT* dis = (DRAWITEMSTRUCT*)lp;
        if (dis->CtlID == 101) { draw_tool_button(dis, g.tool == PM_TOOL_LINE, L"Линия"); return TRUE; }
        if (dis->CtlID == 102) { draw_tool_button(dis, g.tool == PM_TOOL_CIRCLE, L"Окружность"); return TRUE; }
        if (dis->CtlID == 103) { draw_tool_button(dis, g.tool == PM_TOOL_ELLIPSE, L"Эллипс"); return TRUE; }
        if (dis->CtlID == 104) { draw_tool_button(dis, g.tool == PM_TOOL_SPLINE, L"Сплайн"); return TRUE; }
        if (dis->CtlID == 105) { draw_tool_button(dis, g.tool == PM_TOOL_TRIM, L"Отсечь"); return TRUE; }
        if (dis->CtlID == 106) { draw_tool_button(dis, 0, L"Сохранить эскиз"); return TRUE; }
        break;
    }
    case WM_COMMAND:
        if (LOWORD(wp) == 101) set_tool(PM_TOOL_LINE);
        if (LOWORD(wp) == 102) set_tool(PM_TOOL_CIRCLE);
        if (LOWORD(wp) == 103) set_tool(PM_TOOL_ELLIPSE);
        if (LOWORD(wp) == 104) set_tool(PM_TOOL_SPLINE);
        if (LOWORD(wp) == 105) set_tool(PM_TOOL_TRIM);
        if (LOWORD(wp) == 106) {
            uint64_t curve_count = 0;
            /* Save only complete, closed contours. */
            if (g.has_first || g.ellipse_stage != 0 || g.spline_point_count != 0 || g.clipboard_wait_base || g.paste_mode) {
                MessageBoxW(hwnd, L"Завершите текущее построение перед сохранением эскиза.", L"Pattern Mapper", MB_OK | MB_ICONWARNING);
                return 0;
            }
            if (!pm_get_curve_count(g.doc, &curve_count) || curve_count == 0) {
                MessageBoxW(hwnd, L"Эскиз пуст. Добавьте замкнутый контур перед сохранением.", L"Pattern Mapper", MB_OK | MB_ICONWARNING);
                return 0;
            }
            if (!validate_closed_contours()) {
                MessageBoxW(hwnd, L"Контур не замкнут", L"Pattern Mapper", MB_OK | MB_ICONWARNING);
                g_status = L"Контур не замкнут. Исправьте геометрию и повторите сохранение.";
                InvalidateRect(hwnd, NULL, FALSE);
                return 0;
            }
            g.saved = 1;
            DestroyWindow(hwnd);
        }
        return 0;
    case WM_LBUTTONDOWN: {
        int sx = GET_X_LPARAM(lp), sy = GET_Y_LPARAM(lp);
        SetFocus(hwnd);
        if (sy < PM_TOOLBAR_H || sy >= g.client_h - PM_BOTTOM_UI_H) return 0;
        if (g.clipboard_wait_base) {
            screen_to_world(sx, sy, &g.clipboard_anchor_x, &g.clipboard_anchor_y); apply_snap(sx, sy, &g.clipboard_anchor_x, &g.clipboard_anchor_y); apply_tracking_snap(sx, sy, &g.clipboard_anchor_x, &g.clipboard_anchor_y);
            g.clipboard_wait_base = 0; g.snap_active = 0;
            g_status = L"Базовая точка задана. Нажмите Ctrl+V, наведите курсор и щёлкните для вставки.";
            InvalidateRect(hwnd, NULL, FALSE); return 0;
        }
        if (g.paste_mode) {
            double wx, wy; screen_to_world(sx, sy, &wx, &wy); apply_snap(sx, sy, &wx, &wy); apply_tracking_snap(sx, sy, &wx, &wy);
            paste_selection(wx - g.clipboard_anchor_x, wy - g.clipboard_anchor_y);
            g.paste_mode = 0; InvalidateRect(hwnd, NULL, FALSE); return 0;
        }
        if (g.tool == PM_TOOL_TRIM) { trim_click(sx, sy); return 0; }
        if (g.tool == PM_TOOL_SELECT) {
            int ctrl = (GetKeyState(VK_CONTROL) & 0x8000) != 0; double wx, wy; uint64_t n = 0; int hit = 0; uint64_t hit_id = 0;
            screen_to_world(sx, sy, &wx, &wy); pm_get_curve_count(g.doc, &n);
            for (int k = (int)n - 1;k >= 0;--k) { PmCurveInfo c; if (pm_get_curve(g.doc, (uint64_t)k, &c) && hit_curve(&c, wx, wy, 6.0 / g.pixels_per_mm)) { hit = 1; hit_id = c.id; break; } }
            if (hit) {
                if (!is_selected(hit_id)) { if (!ctrl) clear_selection(); set_selected(hit_id, 1); }
                g.dragging_move = 1; g.move_last_x = sx; g.move_last_y = sy; SetCapture(hwnd);
                g_status = L"Перемещение: тяните мышью. Delete — удалить выделенное.";
            }
            else {
                g.dragging_select = 1; g.select_start_x = sx; g.select_start_y = sy;
                g.select_current_x = sx; g.select_current_y = sy; g.select_ctrl = ctrl;
                SetCapture(hwnd);
            }
            InvalidateRect(hwnd, NULL, FALSE); return 0;
        }
        {
            double x, y; screen_to_world(sx, sy, &x, &y); apply_snap(sx, sy, &x, &y); if (!g.has_first && g.tool == PM_TOOL_LINE) apply_origin_snap(sx, sy, &x, &y); apply_tracking_snap(sx, sy, &x, &y); if (g.has_first && (g.tool == PM_TOOL_LINE || (g.tool == PM_TOOL_ELLIPSE && g.ellipse_stage == 1))) apply_line_angle_snap(sx, sy, &x, &y); if (g.tool == PM_TOOL_ELLIPSE && g.ellipse_stage == 2) { apply_ellipse_minor_snap(sx, sy, &x, &y); g.guide_x_active = 0; g.guide_y_active = 0; }
            if (g.tool == PM_TOOL_LINE) {
                if (!g.has_first) {
                    g.current_point_id = get_or_add_point(x, y); g.chain_start_point_id = g.current_point_id;
                    if (g.current_point_id) { PmPointInfo p; if (find_point(g.doc, g.current_point_id, &p)) { g.first_x = p.x;g.first_y = p.y; } g.preview_x = g.first_x;g.preview_y = g.first_y;g.has_first = 1; }
                    g_status = L"Линия: задайте следующую вершину. Цепочка продолжается автоматически; Esc — выход.";
                }
                else {
                    uint64_t end_id = get_or_add_point(x, y);
                    if (end_id && add_line_ids(g.current_point_id, end_id)) {
                        g.current_point_id = end_id;
                        PmPointInfo p; if (find_point(g.doc, end_id, &p)) { g.first_x = p.x;g.first_y = p.y; }
                        if (end_id == g.chain_start_point_id) { g.has_first = 0;g.current_point_id = 0;g.chain_start_point_id = 0;g_status = L"Контур замкнут. Инструмент «Линия» активен: щёлкните для новой цепочки."; }
                        else { g_status = L"Отрезок добавлен. Укажите следующую вершину; двойной щелчок завершает цепочку."; }
                    }
                }
            }
            else if (g.tool == PM_TOOL_SPLINE) {
                uint64_t pid = get_or_add_point(x, y);
                if (pid && append_spline_point(pid)) {
                    PmPointInfo pp; if (find_point(g.doc, pid, &pp)) { g.first_x = pp.x;g.first_y = pp.y;g.preview_x = x;g.preview_y = y;g.has_first = 1; }
                    g_status = L"Сплайн: добавлена точка. Двойной щелчок завершает кривую; минимум две точки.";
                }
                else g_status = L"Не удалось добавить точку сплайна.";
            }
            else if (g.tool == PM_TOOL_CIRCLE) {
                if (!g.has_first) { g.first_x = x;g.first_y = y;g.preview_x = x;g.preview_y = y;g.has_first = 1; }
                else { double r = hypot(x - g.first_x, y - g.first_y);if (r > 1e-9)add_circle(g.first_x, g.first_y, r);g.has_first = 0; }
            }
            else if (g.tool == PM_TOOL_ELLIPSE) {
                if (g.ellipse_stage == 0) { g.first_x = x; g.first_y = y; g.ellipse_stage = 1; g.has_first = 1; g_status = L"Эллипс: задайте большую полуось. Доступны горизонталь, вертикаль и 45°."; }
                else if (g.ellipse_stage == 1) {
                    if (hypot(x - g.first_x, y - g.first_y) > 1e-9) { g.ellipse_major_x = x; g.ellipse_major_y = y; g.ellipse_stage = 2; g_status = L"Эллипс: задайте малую полуось. Она фиксирована перпендикулярно большой; равные радиусы дают окружность."; }
                }
                else {
                    double ux = g.ellipse_major_x - g.first_x, uy = g.ellipse_major_y - g.first_y;
                    double major = hypot(ux, uy); if (major > 1e-9) {
                        ux /= major; uy /= major;
                        double minor = fabs((x - g.first_x) * (-uy) + (y - g.first_y) * ux);
                        if (minor > major) minor = major;
                        if (minor > 1e-9) { uint64_t cp = get_or_add_point(g.first_x, g.first_y); uint64_t mp = get_or_add_point(g.ellipse_major_x, g.ellipse_major_y); if (cp && mp) pm_add_ellipse(g.doc, cp, mp, minor); }
                    }
                    g.has_first = 0; g.ellipse_stage = 0; reset_spline_builder();
                }
            }
            InvalidateRect(hwnd, NULL, FALSE);
        }
        return 0;
    }
    case WM_LBUTTONDBLCLK:
        if (g.tool == PM_TOOL_SPLINE) {
            double x, y; screen_to_world(GET_X_LPARAM(lp), GET_Y_LPARAM(lp), &x, &y);
            apply_snap(GET_X_LPARAM(lp), GET_Y_LPARAM(lp), &x, &y);
            apply_tracking_snap(GET_X_LPARAM(lp), GET_Y_LPARAM(lp), &x, &y);
            if (g.spline_point_count == 0 || point_id_at(x, y) != g.spline_point_ids[g.spline_point_count - 1]) {
                uint64_t pid = get_or_add_point(x, y);
                if (pid) append_spline_point(pid);
            }
            if (g.spline_point_count >= 2) {
                uint64_t id = pm_add_spline(g.doc, g.spline_point_ids, g.spline_point_count);
                if (id) g_status = L"Сплайн создан. Инструмент остаётся активным: щёлкните для новой кривой.";
                else g_status = L"Не удалось создать сплайн в геометрическом ядре.";
            }
            else g_status = L"Для сплайна необходимо минимум две различные точки.";
            reset_spline_builder(); g.snap_active = 0; InvalidateRect(hwnd, NULL, FALSE); return 0;
        }
        if (g.tool == PM_TOOL_LINE && g.has_first) { g.has_first = 0;g.current_point_id = 0;g.chain_start_point_id = 0;g.snap_active = 0;g_status = L"Цепочка завершена. Инструмент «Линия» остаётся активным: щёлкните для новой цепочки.";InvalidateRect(hwnd, NULL, FALSE);return 0; }
        return 0;
    case WM_MOUSEMOVE:
    {
        int mx = GET_X_LPARAM(lp), my = GET_Y_LPARAM(lp); double hx, hy;
        g.guide_x_active = 0; g.guide_y_active = 0;
        screen_to_world(mx, my, &hx, &hy);
        if (g.tool == PM_TOOL_TRIM) {
            /* Trim must follow the raw cursor position: no geometric snaps,
               angle snaps, origin snap or dynamic inference guides. */
            g.snap_active = 0;
            g.snap_kind = 0;
            g.snap_x = hx; g.snap_y = hy;
        }
        else {
            apply_snap(mx, my, &hx, &hy);
            if (!g.has_first && g.tool == PM_TOOL_LINE) apply_origin_snap(mx, my, &hx, &hy);
            apply_tracking_snap(mx, my, &hx, &hy);
            if (g.has_first && (g.tool == PM_TOOL_LINE || (g.tool == PM_TOOL_ELLIPSE && g.ellipse_stage == 1))) apply_line_angle_snap(mx, my, &hx, &hy);
            if (g.tool == PM_TOOL_ELLIPSE && g.ellipse_stage == 2) { apply_ellipse_minor_snap(mx, my, &hx, &hy); g.guide_x_active = 0; g.guide_y_active = 0; }
        }
        if (g.clipboard_wait_base && !g.snap_active) { g.snap_active = 1; g.snap_kind = 9; g.snap_x = hx; g.snap_y = hy; }
        else if (g.snap_active == 0 && g.tool == PM_TOOL_SELECT) { g.snap_x = hx; g.snap_y = hy; }
        if (g.has_first) { g.preview_x = hx;g.preview_y = hy; if (g.tool == PM_TOOL_ELLIPSE && g.ellipse_stage == 1) { g.ellipse_major_x = hx;g.ellipse_major_y = hy; } }
        invalidate_work_area(hwnd);
    }
    if (g.paste_mode) { int mx = GET_X_LPARAM(lp), my = GET_Y_LPARAM(lp); screen_to_world(mx, my, &g.paste_cursor_x, &g.paste_cursor_y); apply_snap(mx, my, &g.paste_cursor_x, &g.paste_cursor_y); apply_tracking_snap(mx, my, &g.paste_cursor_x, &g.paste_cursor_y); invalidate_work_area(hwnd); }
    if (g.dragging_pan) { int dx = GET_X_LPARAM(lp) - g.pan_x, dy = GET_Y_LPARAM(lp) - g.pan_y; g.view_x -= dx / g.pixels_per_mm; g.view_y += dy / g.pixels_per_mm; g.pan_x = GET_X_LPARAM(lp); g.pan_y = GET_Y_LPARAM(lp); invalidate_work_area(hwnd); }
    if (g.dragging_select) { g.select_current_x = GET_X_LPARAM(lp); g.select_current_y = GET_Y_LPARAM(lp); invalidate_work_area(hwnd); }
    if (g.dragging_move) { move_selection_pixels(GET_X_LPARAM(lp), GET_Y_LPARAM(lp)); invalidate_work_area(hwnd); }
    return 0;
    case WM_LBUTTONUP:
        if (g.dragging_move) { g.dragging_move = 0; ReleaseCapture(); g_status = L"Объекты перемещены. Delete — удалить выделенное."; InvalidateRect(hwnd, NULL, FALSE); return 0; }
        if (g.dragging_select) {
            int dx = abs(GET_X_LPARAM(lp) - g.select_start_x), dy = abs(GET_Y_LPARAM(lp) - g.select_start_y);
            g.select_current_x = GET_X_LPARAM(lp); g.select_current_y = GET_Y_LPARAM(lp);
            g.dragging_select = 0; ReleaseCapture();
            if (dx < 4 && dy < 4) apply_click_selection(g.select_current_x, g.select_current_y, g.select_ctrl);
            else apply_box_selection();
            InvalidateRect(hwnd, NULL, FALSE); return 0;
        }
        return 0;
    case WM_MBUTTONDOWN: g.dragging_pan = 1; g.pan_x = GET_X_LPARAM(lp); g.pan_y = GET_Y_LPARAM(lp); SetCapture(hwnd); return 0;
    case WM_MBUTTONUP: g.dragging_pan = 0; ReleaseCapture(); return 0;
    case WM_MOUSEWHEEL: {
        double old = g.pixels_per_mm; int delta = GET_WHEEL_DELTA_WPARAM(wp); g.pixels_per_mm = clampd(old * (delta > 0 ? 1.15 : 1.0 / 1.15), 2.0, 300.0); g.user_zoomed = 1; InvalidateRect(hwnd, NULL, FALSE); return 0;
    }
    case WM_KEYDOWN:
        if (wp == VK_F3) { g.origin_snap_enabled = !g.origin_snap_enabled; g.snap_active = 0; g_status = g.origin_snap_enabled ? L"Привязка первой точки линии к 0,0 включена (F3 — переключить)." : L"Привязка к 0,0 выключена (F3 — включить)."; InvalidateRect(hwnd, NULL, FALSE); }
        else if (wp == VK_ESCAPE) {
            /* Esc is intentionally two-stage for every drawing tool:
               first cancel/finish the in-progress construction while keeping
               the current tool active; a second Esc exits the tool. */
            if (g.paste_mode) {
                g.paste_mode = 0;
                g_status = L"Вставка отменена. Режим выбора остаётся активным.";
                InvalidateRect(hwnd, NULL, FALSE);
                return 0;
            }
            if (g.tool == PM_TOOL_SPLINE) {
                if (g.spline_point_count >= 2) {
                    uint64_t id = pm_add_spline(g.doc, g.spline_point_ids, g.spline_point_count);
                    g_status = id
                        ? L"Сплайн завершён. Повторный Esc — выход из инструмента."
                        : L"Не удалось завершить сплайн. Повторный Esc — выход из инструмента.";
                    reset_spline_builder();
                    g.snap_active = 0;
                    g.guide_x_active = 0;
                    g.guide_y_active = 0;
                    InvalidateRect(hwnd, NULL, FALSE);
                    return 0;
                }
                if (g.spline_point_count == 1) {
                    reset_spline_builder();
                    g.has_first = 0;
                    g_status = L"Незавершённый сплайн отменён. Повторный Esc — выход из инструмента.";
                    InvalidateRect(hwnd, NULL, FALSE);
                    return 0;
                }
                set_tool(PM_TOOL_SELECT);
                return 0;
            }
            if (g.tool == PM_TOOL_LINE && g.has_first) {
                g.has_first = 0;
                g.current_point_id = 0;
                g.chain_start_point_id = 0;
                g.snap_active = 0;
                g_status = L"Цепочка линии завершена. Повторный Esc — выход из инструмента.";
                InvalidateRect(hwnd, NULL, FALSE);
                return 0;
            }
            if (g.tool == PM_TOOL_CIRCLE && g.has_first) {
                g.has_first = 0;
                g.snap_active = 0;
                g_status = L"Построение окружности отменено. Повторный Esc — выход из инструмента.";
                InvalidateRect(hwnd, NULL, FALSE);
                return 0;
            }
            if (g.tool == PM_TOOL_ELLIPSE && g.ellipse_stage != 0) {
                g.has_first = 0;
                g.ellipse_stage = 0;
                g.snap_active = 0;
                g_status = L"Построение эллипса отменено. Повторный Esc — выход из инструмента.";
                InvalidateRect(hwnd, NULL, FALSE);
                return 0;
            }
            if (g.tool != PM_TOOL_SELECT) {
                set_tool(PM_TOOL_SELECT);
                return 0;
            }
            /* In selection mode Esc cancels transient selection/paste states. */
            g.has_first = 0;
            g.ellipse_stage = 0;
            reset_spline_builder();
            clear_selection(); /* Esc in Select mode clears every selected entity. */
            g.chain_start_point_id = 0;
            g.current_point_id = 0;
            g.snap_active = 0;
            g.guide_x_active = 0;
            g.guide_y_active = 0;
            g.dragging_move = 0;
            g.dragging_select = 0;
            g.clipboard_wait_base = 0;
            g.paste_mode = 0;
            g_status = L"Режим выбора.";
            ReleaseCapture();
            InvalidateRect(hwnd, NULL, FALSE);
        }
        else if (wp == VK_DELETE && g.tool == PM_TOOL_SELECT) delete_selection();
        else if ((GetKeyState(VK_CONTROL) & 0x8000) && (wp == 'S' || wp == 's')) { SendMessageW(hwnd, WM_COMMAND, 106, 0); }
        else if ((GetKeyState(VK_CONTROL) & 0x8000) && (wp == 'C' || wp == 'c')) copy_selection();
        else if ((GetKeyState(VK_CONTROL) & 0x8000) && (wp == 'V' || wp == 'v')) {
            if (g.clipboard_curve_count && !g.clipboard_wait_base) {
                g.paste_mode = 1; g_status = L"Вставка: переместите курсор, увидьте предпросмотр и щёлкните для размещения.";
                { POINT pt; GetCursorPos(&pt); ScreenToClient(hwnd, &pt); screen_to_world(pt.x, pt.y, &g.paste_cursor_x, &g.paste_cursor_y); }
                InvalidateRect(hwnd, NULL, FALSE);
            }
            else if (g.clipboard_wait_base) g_status = L"Сначала задайте базовую точку щелчком в рабочей области.";
        }
        else if ((GetKeyState(VK_CONTROL) & 0x8000) && (wp == 'D' || wp == 'd')) {
            if (copy_selection()) { g.clipboard_wait_base = 0; paste_selection(10.0, -10.0); }
        }
        return 0;
    case WM_ERASEBKGND:
        /* Background is painted together with the scene in WM_PAINT.
           Suppress the separate erase pass that caused visible flicker. */
        return 1;
    case WM_PAINT: {
        PAINTSTRUCT ps;
        HDC paint_dc = BeginPaint(hwnd, &ps);
        int width = g.client_w > 0 ? g.client_w : 1;
        int height = g.client_h > 0 ? g.client_h : 1;
        HDC back_dc = CreateCompatibleDC(paint_dc);
        HBITMAP back_bitmap = back_dc ? CreateCompatibleBitmap(paint_dc, width, height) : NULL;
        HGDIOBJ old_bitmap = NULL;

        if (back_dc && back_bitmap) {
            old_bitmap = SelectObject(back_dc, back_bitmap);
            /* Render the complete frame off-screen, then present it at once. */
            draw_grid(back_dc);
            draw_model(back_dc);
            draw_ruler(back_dc);
            draw_footer(back_dc);
            draw_toolbar(back_dc);
            BitBlt(paint_dc, 0, 0, width, height, back_dc, 0, 0, SRCCOPY);
            SelectObject(back_dc, old_bitmap);
            DeleteObject(back_bitmap);
            DeleteDC(back_dc);
        }
        else {
            if (back_bitmap) DeleteObject(back_bitmap);
            if (back_dc) DeleteDC(back_dc);
            draw_grid(paint_dc);
            draw_model(paint_dc);
            draw_ruler(paint_dc);
            draw_footer(paint_dc);
            draw_toolbar(paint_dc);
        }
        EndPaint(hwnd, &ps);
        return 0;
    }
    case WM_DESTROY: PostQuitMessage(0); return 0;
    }
    return DefWindowProcW(hwnd, msg, wp, lp);
}
__declspec(dllexport) int __cdecl pm_sketch_editor_run(HWND owner, PmDocument* initial_document) {
    WNDCLASSW wc; memset(&wc, 0, sizeof(wc)); wc.lpfnWndProc = editor_proc; wc.style = CS_DBLCLKS; wc.hInstance = GetModuleHandleW(NULL); wc.lpszClassName = PM_EDITOR_CLASS; wc.hCursor = LoadCursorW(NULL, IDC_CROSS); wc.hbrBackground = (HBRUSH)(COLOR_WINDOW + 1);
    RegisterClassW(&wc);
    memset(&g, 0, sizeof(g)); g.doc = initial_document ? initial_document : pm_create_document(); if (!g.doc) return 0; g.pixels_per_mm = 55.0; g.tool = PM_TOOL_SELECT; g.origin_snap_enabled = 1; g.client_w = 1100; g.client_h = 700;
    HWND hwnd = CreateWindowExW(WS_EX_APPWINDOW, PM_EDITOR_CLASS, L"Pattern Mapper — Native C Sketch Editor", WS_OVERLAPPEDWINDOW | WS_VISIBLE | WS_CLIPCHILDREN, CW_USEDEFAULT, CW_USEDEFAULT, 1120, 740, owner, NULL, wc.hInstance, NULL);
    if (!hwnd) { pm_destroy_document(g.doc);g.doc = NULL;return 0; }
    MSG m; while (GetMessageW(&m, NULL, 0, 0) > 0) { TranslateMessage(&m);DispatchMessageW(&m); }
    if (g.saved) { g_saved_document = g.doc; g.doc = NULL; }
    if (g.doc) { pm_destroy_document(g.doc); g.doc = NULL; }
    free(g.selected_ids); g.selected_ids = NULL; free(g.spline_point_ids); g.spline_point_ids = NULL; g.spline_point_count = g.spline_point_capacity = 0; g.selected_count = g.selected_capacity = 0; clear_clipboard(); g.hwnd = NULL; UnregisterClassW(PM_EDITOR_CLASS, wc.hInstance); return g.saved ? 2 : 1;
}

/* Transfers ownership of the saved native document to the managed caller. */
__declspec(dllexport) PmDocument* __cdecl pm_sketch_editor_take_saved_document(void) {
    PmDocument* result = g_saved_document;
    g_saved_document = NULL;
    return result;
}
