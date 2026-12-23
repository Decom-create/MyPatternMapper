#define WIN32_LEAN_AND_MEAN
#ifndef PM_GEOMETRY_EXPORTS
#define PM_GEOMETRY_EXPORTS
#endif
#include "pm_geometry.h"

#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <stdio.h>

#define PM_MAX_COORD 1.0e9
#define PM_EPSILON 1.0e-12

typedef struct PmPoint {
    uint64_t id;
    double x, y;
    uint32_t flags;
} PmPoint;

typedef struct PmCurve {
    uint64_t id;
    uint32_t kind, flags;
    uint64_t point_a, point_b, point_c;
    double parameters[4];
    uint64_t* spline_points;
    size_t spline_point_count;
} PmCurve;

typedef struct PmConstraint {
    uint64_t id;
    uint32_t kind, flags;
    uint64_t point_a, point_b, curve_a, curve_b;
    double value;
} PmConstraint;

struct PmDocument {
    PmPoint* points;
    size_t point_count, point_capacity;
    PmCurve* curves;
    size_t curve_count, curve_capacity;
    PmConstraint* constraints;
    size_t constraint_count, constraint_capacity;
    uint64_t next_id;
};

static char g_last_error[1024];

static void set_error(const char* message) {
    if (!message) message = "Unknown geometry error.";
#if defined(_MSC_VER)
    strncpy_s(g_last_error, sizeof(g_last_error), message, _TRUNCATE);
#else
    snprintf(g_last_error, sizeof(g_last_error), "%s", message);
#endif
}
static void clear_error(void) { g_last_error[0] = '\0'; }
static int finite_number(double v) { return isfinite(v) != 0; }
static int valid_xy(double x, double y) {
    return finite_number(x) && finite_number(y) &&
        fabs(x) < PM_MAX_COORD && fabs(y) < PM_MAX_COORD;
}
static int reserve_array(void** data, size_t* capacity, size_t required, size_t item_size) {
    size_t cap = *capacity ? *capacity : 16;
    void* p;
    if (required <= *capacity) return 1;
    while (cap < required) {
        if (cap > SIZE_MAX / 2) { set_error("Array capacity overflow."); return 0; }
        cap *= 2;
    }
    if (cap > SIZE_MAX / item_size) { set_error("Array allocation size overflow."); return 0; }
    p = realloc(*data, cap * item_size);
    if (!p) { set_error("Not enough memory."); return 0; }
    *data = p; *capacity = cap; return 1;
}
static PmPoint* find_point(PmDocument* d, uint64_t id) {
    size_t i; if (!d || !id) return NULL;
    for (i = 0;i < d->point_count;i++) if (d->points[i].id == id) return &d->points[i];
    return NULL;
}
static PmCurve* find_curve(PmDocument* d, uint64_t id) {
    size_t i; if (!d || !id) return NULL;
    for (i = 0;i < d->curve_count;i++) if (d->curves[i].id == id) return &d->curves[i];
    return NULL;
}
static uint64_t next_id(PmDocument* d) {
    if (!d || d->next_id == UINT64_MAX) { set_error("Document ID space exhausted."); return 0; }
    return d->next_id++;
}
static int valid_constraint_kind(uint32_t k) {
    return k >= PM_CONSTRAINT_COINCIDENT && k <= PM_CONSTRAINT_TANGENT;
}

uint32_t PM_CALL pm_api_version(void) { return PM_API_VERSION; }

PmDocument* PM_CALL pm_create_document(void) {
    PmDocument* d = (PmDocument*)calloc(1, sizeof(PmDocument));
    if (!d) { set_error("Unable to allocate geometry document."); return NULL; }
    d->next_id = 1; clear_error(); return d;
}
void PM_CALL pm_destroy_document(PmDocument* d) {
    if (!d) return;
    {
        size_t i;
        for (i = 0; i < d->curve_count; ++i) free(d->curves[i].spline_points);
    }
    free(d->points); free(d->curves); free(d->constraints); free(d); clear_error();
}


/* -------------------------------------------------------------------------
 * Versioned persistence. The stream contains explicit scalar fields only;
 * no pointers, capacities or compiler-dependent structure padding are stored.
 * All values are written in the host's little-endian representation (the
 * supported SOLIDWORKS target is Windows x64). */
typedef struct PmStreamHeader {
    uint32_t magic;
    uint32_t version;
    uint64_t point_count;
    uint64_t curve_count;
    uint64_t constraint_count;
    uint64_t next_id;
} PmStreamHeader;
#define PM_STREAM_MAGIC UINT32_C(0x314D5050) /* "PPM1" */
#define PM_STREAM_MAX_ITEMS UINT64_C(10000000)

typedef struct PmWriter { unsigned char* p; size_t left; size_t used; } PmWriter;
typedef struct PmReader { const unsigned char* p; size_t left; } PmReader;
static int stream_write(PmWriter* w, const void* src, size_t n) {
    if (!w || n > w->left) return 0;
    if (w->p && n) memcpy(w->p, src, n);
    if (w->p) w->p += n;
    w->left -= n; w->used += n; return 1;
}
static int stream_read(PmReader* r, void* dst, size_t n) {
    if (!r || n > r->left) return 0;
    if (n) memcpy(dst, r->p, n);
    r->p += n; r->left -= n; return 1;
}
#define PM_WRITE_FIELD(w, v) do { if (!stream_write((w), &(v), sizeof(v))) return 0; } while (0)
#define PM_READ_FIELD(r, v) do { if (!stream_read((r), &(v), sizeof(v))) goto invalid_stream; } while (0)

int PM_CALL pm_document_serialize(PmDocument* d, void* buffer, size_t capacity, size_t* written) {
    size_t i, j;
    PmWriter w;
    PmStreamHeader h;
    if (!d || !written) { set_error("Invalid document serialization arguments."); return 0; }
    memset(&h, 0, sizeof(h)); h.magic = PM_STREAM_MAGIC; h.version = PM_DOCUMENT_FORMAT_VERSION;
    h.point_count = (uint64_t)d->point_count; h.curve_count = (uint64_t)d->curve_count;
    h.constraint_count = (uint64_t)d->constraint_count; h.next_id = d->next_id;
    w.p = (unsigned char*)buffer; w.left = buffer ? capacity : SIZE_MAX; w.used = 0;
    if (!stream_write(&w, &h, sizeof(h))) { set_error("Serialization buffer is too small."); return 0; }
    for (i = 0; i < d->point_count; ++i) {
        PmPoint* p = &d->points[i];
        PM_WRITE_FIELD(&w, p->id); PM_WRITE_FIELD(&w, p->x); PM_WRITE_FIELD(&w, p->y); PM_WRITE_FIELD(&w, p->flags);
    }
    for (i = 0; i < d->curve_count; ++i) {
        PmCurve* c = &d->curves[i]; uint64_t n = (uint64_t)c->spline_point_count;
        PM_WRITE_FIELD(&w, c->id); PM_WRITE_FIELD(&w, c->kind); PM_WRITE_FIELD(&w, c->flags);
        PM_WRITE_FIELD(&w, c->point_a); PM_WRITE_FIELD(&w, c->point_b); PM_WRITE_FIELD(&w, c->point_c);
        if (!stream_write(&w, c->parameters, sizeof(c->parameters))) { set_error("Serialization buffer is too small."); return 0; }
        PM_WRITE_FIELD(&w, n);
        for (j = 0; j < c->spline_point_count; ++j) PM_WRITE_FIELD(&w, c->spline_points[j]);
    }
    for (i = 0; i < d->constraint_count; ++i) {
        PmConstraint* c = &d->constraints[i];
        PM_WRITE_FIELD(&w, c->id); PM_WRITE_FIELD(&w, c->kind); PM_WRITE_FIELD(&w, c->flags);
        PM_WRITE_FIELD(&w, c->point_a); PM_WRITE_FIELD(&w, c->point_b);
        PM_WRITE_FIELD(&w, c->curve_a); PM_WRITE_FIELD(&w, c->curve_b); PM_WRITE_FIELD(&w, c->value);
    }
    *written = w.used; clear_error(); return 1;
}

PmDocument* PM_CALL pm_document_deserialize(const void* buffer, size_t size) {
    PmReader r; PmStreamHeader h; PmDocument* d = NULL; size_t i, j;
    uint64_t max_id = 0;
    if (!buffer || size < sizeof(h)) { set_error("Serialized document is empty or truncated."); return NULL; }
    r.p = (const unsigned char*)buffer; r.left = size;
    if (!stream_read(&r, &h, sizeof(h))) { set_error("Serialized document header is truncated."); return NULL; }
    if (h.magic != PM_STREAM_MAGIC || h.version != PM_DOCUMENT_FORMAT_VERSION ||
        h.point_count > PM_STREAM_MAX_ITEMS || h.curve_count > PM_STREAM_MAX_ITEMS ||
        h.constraint_count > PM_STREAM_MAX_ITEMS || h.next_id == 0) {
        set_error("Serialized document header or format version is invalid."); return NULL;
    }
    d = pm_create_document(); if (!d) return NULL;
    if (h.point_count > SIZE_MAX / sizeof(PmPoint) || h.curve_count > SIZE_MAX / sizeof(PmCurve) ||
        h.constraint_count > SIZE_MAX / sizeof(PmConstraint)) goto invalid_stream;
    if (h.point_count && !reserve_array((void**)&d->points, &d->point_capacity, (size_t)h.point_count, sizeof(PmPoint))) goto invalid_stream;
    if (h.curve_count && !reserve_array((void**)&d->curves, &d->curve_capacity, (size_t)h.curve_count, sizeof(PmCurve))) goto invalid_stream;
    if (h.constraint_count && !reserve_array((void**)&d->constraints, &d->constraint_capacity, (size_t)h.constraint_count, sizeof(PmConstraint))) goto invalid_stream;
    for (i = 0; i < (size_t)h.point_count; ++i) {
        PmPoint* p = &d->points[i]; memset(p, 0, sizeof(*p));
        PM_READ_FIELD(&r, p->id); PM_READ_FIELD(&r, p->x); PM_READ_FIELD(&r, p->y); PM_READ_FIELD(&r, p->flags);
        if (!p->id || !valid_xy(p->x, p->y) || find_point(d, p->id)) goto invalid_stream;
        if (p->id > max_id) max_id = p->id;
        d->point_count++;
    }
    for (i = 0; i < (size_t)h.curve_count; ++i) {
        PmCurve* c = &d->curves[i]; uint64_t n;
        memset(c, 0, sizeof(*c));
        PM_READ_FIELD(&r, c->id); PM_READ_FIELD(&r, c->kind); PM_READ_FIELD(&r, c->flags);
        PM_READ_FIELD(&r, c->point_a); PM_READ_FIELD(&r, c->point_b); PM_READ_FIELD(&r, c->point_c);
        if (!stream_read(&r, c->parameters, sizeof(c->parameters))) goto invalid_stream;
        PM_READ_FIELD(&r, n);
        if (!c->id || c->kind < PM_CURVE_LINE || c->kind > PM_CURVE_ELLIPSE_ARC || find_curve(d, c->id) || n > PM_STREAM_MAX_ITEMS || n > SIZE_MAX / sizeof(uint64_t)) goto invalid_stream;
        if ((c->point_a && !find_point(d, c->point_a)) || (c->point_b && !find_point(d, c->point_b)) || (c->point_c && !find_point(d, c->point_c))) goto invalid_stream;
        d->curve_count++; /* Include the partially populated curve so cleanup frees its spline buffer. */
        if (n) {
            c->spline_points = (uint64_t*)malloc((size_t)n * sizeof(uint64_t)); if (!c->spline_points) goto invalid_stream;
            c->spline_point_count = (size_t)n;
            for (j = 0; j < (size_t)n; ++j) { PM_READ_FIELD(&r, c->spline_points[j]); if (!find_point(d, c->spline_points[j])) goto invalid_stream; }
        }
        if (c->kind == PM_CURVE_SPLINE && n < 2) goto invalid_stream;
        if (c->kind != PM_CURVE_SPLINE && n != 0) goto invalid_stream;
        if (c->id > max_id) max_id = c->id;
    }
    for (i = 0; i < (size_t)h.constraint_count; ++i) {
        PmConstraint* c = &d->constraints[i]; memset(c, 0, sizeof(*c));
        PM_READ_FIELD(&r, c->id); PM_READ_FIELD(&r, c->kind); PM_READ_FIELD(&r, c->flags);
        PM_READ_FIELD(&r, c->point_a); PM_READ_FIELD(&r, c->point_b);
        PM_READ_FIELD(&r, c->curve_a); PM_READ_FIELD(&r, c->curve_b); PM_READ_FIELD(&r, c->value);
        if (!c->id || !valid_constraint_kind(c->kind) || (c->point_a && !find_point(d, c->point_a)) ||
            (c->point_b && !find_point(d, c->point_b)) || (c->curve_a && !find_curve(d, c->curve_a)) ||
            (c->curve_b && !find_curve(d, c->curve_b)) || !finite_number(c->value)) goto invalid_stream;
        if (c->id > max_id) max_id = c->id;
        d->constraint_count++;
    }
    if (r.left != 0 || h.next_id <= max_id) goto invalid_stream;
    d->next_id = h.next_id; clear_error(); return d;
invalid_stream:
    if (d) pm_destroy_document(d);
    set_error("Serialized document is corrupt, unsupported, or contains invalid references."); return NULL;
}
#undef PM_WRITE_FIELD
#undef PM_READ_FIELD

uint64_t PM_CALL pm_add_point(PmDocument* d, double x, double y) {
    uint64_t id; PmPoint* p;
    if (!d) { set_error("Document pointer is null."); return 0; }
    if (!valid_xy(x, y)) { set_error("Point coordinates are invalid or out of range."); return 0; }
    if (!reserve_array((void**)&d->points, &d->point_capacity, d->point_count + 1, sizeof(PmPoint))) return 0;
    id = next_id(d); if (!id) return 0;
    p = &d->points[d->point_count++]; p->id = id; p->x = x; p->y = y; p->flags = 0;
    clear_error(); return id;
}
int PM_CALL pm_set_point(PmDocument* d, uint64_t id, double x, double y) {
    PmPoint* p;
    if (!d) { set_error("Document pointer is null."); return 0; }
    p = find_point(d, id); if (!p) { set_error("Unknown point ID."); return 0; }
    if (!valid_xy(x, y)) { set_error("Point coordinates are invalid or out of range."); return 0; }
    p->x = x; p->y = y; clear_error(); return 1;
}
int PM_CALL pm_get_point_count(PmDocument* d, uint64_t* count) {
    if (!d || !count) { set_error("Invalid document or output pointer."); return 0; }
    *count = (uint64_t)d->point_count; clear_error(); return 1;
}
int PM_CALL pm_get_point(PmDocument* d, uint64_t index, PmPointInfo* out) {
    PmPoint* p;
    if (!d || !out || index >= d->point_count) { set_error("Invalid point index or output pointer."); return 0; }
    p = &d->points[(size_t)index]; memset(out, 0, sizeof(*out));
    out->id = p->id; out->x = p->x; out->y = p->y; out->flags = p->flags; clear_error(); return 1;
}

static uint64_t add_curve(PmDocument* d, uint32_t kind, uint64_t a, uint64_t b, uint64_t c, double p0, double p1) {
    uint64_t id; PmCurve* curve;
    if (!d) { set_error("Document pointer is null."); return 0; }
    if (!reserve_array((void**)&d->curves, &d->curve_capacity, d->curve_count + 1, sizeof(PmCurve))) return 0;
    id = next_id(d); if (!id) return 0;
    curve = &d->curves[d->curve_count++]; memset(curve, 0, sizeof(*curve));
    curve->id = id; curve->kind = kind; curve->point_a = a; curve->point_b = b; curve->point_c = c;
    curve->parameters[0] = p0; curve->parameters[1] = p1; clear_error(); return id;
}
uint64_t PM_CALL pm_add_line(PmDocument* d, uint64_t a, uint64_t b) {
    PmPoint* pa = find_point(d, a), * pb = find_point(d, b);
    if (!pa || !pb) { set_error("Line requires two existing points."); return 0; }
    if (a == b || (fabs(pa->x - pb->x) < PM_EPSILON && fabs(pa->y - pb->y) < PM_EPSILON)) {
        set_error("Line endpoints must be different."); return 0;
    }
    return add_curve(d, PM_CURVE_LINE, a, b, 0, 0, 0);
}
uint64_t PM_CALL pm_add_circle(PmDocument* d, uint64_t center, double radius) {
    if (!find_point(d, center)) { set_error("Circle requires an existing center point."); return 0; }
    if (!finite_number(radius) || radius <= 0 || radius >= PM_MAX_COORD) { set_error("Circle radius must be positive and finite."); return 0; }
    return add_curve(d, PM_CURVE_CIRCLE, center, 0, 0, radius, 0);
}
uint64_t PM_CALL pm_add_arc(PmDocument* d, uint64_t center, uint64_t start, uint64_t end) {
    PmPoint* pc = find_point(d, center), * ps = find_point(d, start), * pe = find_point(d, end);
    double rs, re;
    if (!pc || !ps || !pe) { set_error("Arc requires existing center, start and end points."); return 0; }
    rs = hypot(ps->x - pc->x, ps->y - pc->y); re = hypot(pe->x - pc->x, pe->y - pc->y);
    if (rs <= PM_EPSILON || re <= PM_EPSILON || fabs(rs - re) > 1e-7 * fmax(1.0, rs)) {
        set_error("Arc start and end points must lie on the same nonzero circle."); return 0;
    }
    return add_curve(d, PM_CURVE_ARC, center, start, end, 0, 0);
}
uint64_t PM_CALL pm_add_ellipse_arc(PmDocument* d, uint64_t center, uint64_t major, double semi_minor, double start_angle, double sweep_angle) {
    PmPoint* pc = find_point(d, center), * pm = find_point(d, major);
    double semi_major;
    uint64_t id;
    PmCurve* c;
    if (!pc || !pm) { set_error("Ellipse arc requires existing center and major-axis points."); return 0; }
    semi_major = hypot(pm->x - pc->x, pm->y - pc->y);
    if (semi_major <= PM_EPSILON || !finite_number(semi_minor) || semi_minor <= 0 || semi_minor > semi_major ||
        !finite_number(start_angle) || !finite_number(sweep_angle) || fabs(sweep_angle) <= PM_EPSILON || fabs(sweep_angle) > 6.283185307179586 + PM_EPSILON) {
        set_error("Ellipse arc parameters are invalid."); return 0;
    }
    id = add_curve(d, PM_CURVE_ELLIPSE_ARC, center, major, 0, semi_minor, start_angle);
    if (!id) return 0;
    c = find_curve(d, id);
    c->parameters[2] = sweep_angle;
    clear_error();
    return id;
}

uint64_t PM_CALL pm_add_spline_range(PmDocument* d, const uint64_t* point_ids, size_t point_count, double start_t, double end_t) {
    size_t i;
    uint64_t id;
    PmCurve* curve;
    uint64_t* copy;
    if (!d || !point_ids) { set_error("Spline requires a document and point ID array."); return 0; }
    if (point_count < 2) { set_error("Spline requires at least two interpolation points."); return 0; }
    if (!finite_number(start_t) || !finite_number(end_t) || start_t < 0.0 || end_t >(double)(point_count - 1) || end_t - start_t <= PM_EPSILON) {
        set_error("Spline range must be a non-empty interval within the original spline."); return 0;
    }
    if (point_count > SIZE_MAX / sizeof(uint64_t)) { set_error("Spline point array is too large."); return 0; }
    for (i = 0; i < point_count; ++i) {
        if (!find_point(d, point_ids[i])) { set_error("Spline references an unknown point ID."); return 0; }
        if (i && point_ids[i] == point_ids[i - 1]) { set_error("Consecutive spline interpolation points must be different."); return 0; }
    }
    copy = (uint64_t*)malloc(point_count * sizeof(uint64_t));
    if (!copy) { set_error("Not enough memory for spline points."); return 0; }
    memcpy(copy, point_ids, point_count * sizeof(uint64_t));
    if (!reserve_array((void**)&d->curves, &d->curve_capacity, d->curve_count + 1, sizeof(PmCurve))) { free(copy); return 0; }
    id = next_id(d);
    if (!id) { free(copy); return 0; }
    curve = &d->curves[d->curve_count++];
    memset(curve, 0, sizeof(*curve));
    curve->id = id; curve->kind = PM_CURVE_SPLINE;
    curve->point_a = point_ids[0]; curve->point_b = point_ids[point_count - 1];
    curve->spline_points = copy; curve->spline_point_count = point_count;
    curve->parameters[2] = start_t; curve->parameters[3] = end_t;
    clear_error(); return id;
}

uint64_t PM_CALL pm_add_spline(PmDocument* d, const uint64_t* point_ids, size_t point_count) {
    return pm_add_spline_range(d, point_ids, point_count, 0.0, point_count ? (double)(point_count - 1) : 0.0);
}

/* Legacy implementation retained below only as a compile-time reference. */
#if 0
uint64_t PM_CALL pm_add_spline_legacy(PmDocument* d, const uint64_t* point_ids, size_t point_count) {
    size_t i;
    uint64_t id;
    PmCurve* curve;
    uint64_t* copy;
    if (!d || !point_ids) { set_error("Spline requires a document and point ID array."); return 0; }
    if (point_count < 2) { set_error("Spline requires at least two interpolation points."); return 0; }
    if (point_count > SIZE_MAX / sizeof(uint64_t)) { set_error("Spline point array is too large."); return 0; }
    for (i = 0; i < point_count; ++i) {
        if (!find_point(d, point_ids[i])) { set_error("Spline references an unknown point ID."); return 0; }
        if (i && point_ids[i] == point_ids[i - 1]) {
            set_error("Consecutive spline interpolation points must be different."); return 0;
        }
    }
    copy = (uint64_t*)malloc(point_count * sizeof(uint64_t));
    if (!copy) { set_error("Not enough memory for spline points."); return 0; }
    memcpy(copy, point_ids, point_count * sizeof(uint64_t));
    if (!reserve_array((void**)&d->curves, &d->curve_capacity, d->curve_count + 1, sizeof(PmCurve))) {
        free(copy); return 0;
    }
    id = next_id(d);
    if (!id) { free(copy); return 0; }
    curve = &d->curves[d->curve_count++];
    memset(curve, 0, sizeof(*curve));
    curve->id = id;
    curve->kind = PM_CURVE_SPLINE;
    curve->point_a = point_ids[0];
    curve->point_b = point_ids[point_count - 1];
    curve->spline_points = copy;
    curve->spline_point_count = point_count;
    clear_error();
    return id;
}

#endif

int PM_CALL pm_get_spline_point_count(PmDocument* d, uint64_t curve_id, size_t* point_count) {
    PmCurve* curve;
    if (!d || !point_count) { set_error("Invalid document or spline point-count output."); return 0; }
    curve = find_curve(d, curve_id);
    if (!curve || curve->kind != PM_CURVE_SPLINE) { set_error("Unknown spline curve ID."); return 0; }
    *point_count = curve->spline_point_count;
    clear_error();
    return 1;
}

int PM_CALL pm_get_spline_point(PmDocument* d, uint64_t curve_id, size_t index, uint64_t* point_id) {
    PmCurve* curve;
    if (!d || !point_id) { set_error("Invalid document or spline point output."); return 0; }
    curve = find_curve(d, curve_id);
    if (!curve || curve->kind != PM_CURVE_SPLINE || index >= curve->spline_point_count) {
        set_error("Invalid spline curve ID or interpolation-point index."); return 0;
    }
    *point_id = curve->spline_points[index];
    clear_error();
    return 1;
}

uint64_t PM_CALL pm_add_ellipse(PmDocument* d, uint64_t center, uint64_t major, double semi_minor) {
    PmPoint* pc = find_point(d, center), * pm = find_point(d, major);
    double semi_major;
    if (!pc || !pm) { set_error("Ellipse requires existing center and major-axis points."); return 0; }
    semi_major = hypot(pm->x - pc->x, pm->y - pc->y);
    if (semi_major <= PM_EPSILON || !finite_number(semi_minor) || semi_minor <= 0 || semi_minor > semi_major) {
        set_error("Ellipse axes must be positive; minor axis cannot exceed major axis."); return 0;
    }
    return add_curve(d, PM_CURVE_ELLIPSE, center, major, 0, semi_minor, 0);
}
int PM_CALL pm_get_curve_count(PmDocument* d, uint64_t* count) {
    if (!d || !count) { set_error("Invalid document or output pointer."); return 0; }
    *count = (uint64_t)d->curve_count; clear_error(); return 1;
}
int PM_CALL pm_get_curve(PmDocument* d, uint64_t index, PmCurveInfo* out) {
    PmCurve* c;
    if (!d || !out || index >= d->curve_count) { set_error("Invalid curve index or output pointer."); return 0; }
    c = &d->curves[(size_t)index]; memset(out, 0, sizeof(*out));
    out->id = c->id; out->kind = c->kind; out->flags = c->flags;
    out->point_a = c->point_a; out->point_b = c->point_b; out->point_c = c->point_c;
    memcpy(out->parameters, c->parameters, sizeof(out->parameters)); clear_error(); return 1;
}

static int id_in_list(uint64_t id, const uint64_t* ids, size_t count) {
    size_t i; for (i = 0; i < count; ++i) if (ids[i] == id) return 1; return 0;
}

static int curve_uses_point(const PmCurve* curve, uint64_t point_id) {
    size_t i;
    if (!curve || !point_id) return 0;
    if (curve->point_a == point_id || curve->point_b == point_id || curve->point_c == point_id) return 1;
    for (i = 0; i < curve->spline_point_count; ++i)
        if (curve->spline_points[i] == point_id) return 1;
    return 0;
}

int PM_CALL pm_translate_curves(PmDocument* d, const uint64_t* ids, size_t count, double dx, double dy) {
    size_t i, j;
    if (!d || (!ids && count) || !finite_number(dx) || !finite_number(dy)) { set_error("Invalid translate arguments."); return 0; }
    for (i = 0; i < count; ++i) if (!find_curve(d, ids[i])) { set_error("Translate references an unknown curve ID."); return 0; }
    for (i = 0; i < count; ++i) {
        PmCurve* c = find_curve(d, ids[i]);
        size_t total = 3 + c->spline_point_count;
        for (j = 0; j < total; ++j) {
            uint64_t pid = j == 0 ? c->point_a : (j == 1 ? c->point_b : (j == 2 ? c->point_c : c->spline_points[j - 3]));
            size_t k, prior = 0;
            PmPoint* p;
            if (!pid) continue;
            p = find_point(d, pid);

            /* A spline stores its first and last interpolation points twice:
               in point_a/point_b and in spline_points[]. Move each unique
               document point only once, otherwise the spline endpoints travel
               twice as far as its interior points and its shape deforms. */
            for (k = 0; k < j; ++k) {
                uint64_t previous_pid = k == 0 ? c->point_a :
                    (k == 1 ? c->point_b :
                        (k == 2 ? c->point_c : c->spline_points[k - 3]));
                if (previous_pid == pid) { prior = 1; break; }
            }
            for (k = 0; !prior && k < i; ++k) {
                PmCurve* pc = find_curve(d, ids[k]);
                if (curve_uses_point(pc, pid)) { prior = 1; break; }
            }
            if (!prior && p) {
                p->x += dx; p->y += dy;
                if (!valid_xy(p->x, p->y)) {
                    p->x -= dx; p->y -= dy;
                    set_error("Translated point is out of range."); return 0;
                }
            }
        }
    }
    clear_error(); return 1;
}

int PM_CALL pm_delete_curves(PmDocument* d, const uint64_t* ids, size_t count) {
    size_t i, w = 0;
    if (!d || (!ids && count)) { set_error("Invalid delete arguments."); return 0; }
    for (i = 0; i < count; ++i) if (!find_curve(d, ids[i])) { set_error("Delete references an unknown curve ID."); return 0; }
    for (i = 0; i < d->curve_count; ++i) {
        if (!id_in_list(d->curves[i].id, ids, count)) {
            if (w != i) d->curves[w] = d->curves[i];
            ++w;
        }
        else {
            free(d->curves[i].spline_points);
            d->curves[i].spline_points = NULL;
            d->curves[i].spline_point_count = 0;
        }
    }
    d->curve_count = w;
    w = 0;
    for (i = 0; i < d->constraint_count; ++i) {
        PmConstraint* c = &d->constraints[i];
        if (id_in_list(c->curve_a, ids, count) || id_in_list(c->curve_b, ids, count)) continue;
        d->constraints[w++] = *c;
    }
    d->constraint_count = w;
    w = 0;
    for (i = 0; i < d->point_count; ++i) {
        uint64_t pid = d->points[i].id; size_t j; int used = 0;
        for (j = 0; j < d->curve_count && !used; ++j) if (curve_uses_point(&d->curves[j], pid)) used = 1;
        for (j = 0; j < d->constraint_count && !used; ++j) if (d->constraints[j].point_a == pid || d->constraints[j].point_b == pid) used = 1;
        if (used) d->points[w++] = d->points[i];
    }
    d->point_count = w; clear_error(); return 1;
}

uint64_t PM_CALL pm_add_constraint(PmDocument* d, uint32_t kind, uint64_t pa, uint64_t pb, uint64_t ca, uint64_t cb, double value) {
    uint64_t id; PmConstraint* c;
    if (!d) { set_error("Document pointer is null."); return 0; }
    if (!valid_constraint_kind(kind)) { set_error("Unknown constraint kind."); return 0; }
    if ((pa && !find_point(d, pa)) || (pb && !find_point(d, pb)) ||
        (ca && !find_curve(d, ca)) || (cb && !find_curve(d, cb))) {
        set_error("Constraint references an unknown point or curve."); return 0;
    }
    if ((kind == PM_CONSTRAINT_COINCIDENT || kind == PM_CONSTRAINT_DISTANCE) && (!pa || !pb || pa == pb)) {
        set_error("This constraint requires two distinct point IDs."); return 0;
    }
    if ((kind == PM_CONSTRAINT_HORIZONTAL || kind == PM_CONSTRAINT_VERTICAL || kind == PM_CONSTRAINT_FIXED) && !ca && !pa) {
        set_error("This constraint requires a point or curve reference."); return 0;
    }
    if ((kind == PM_CONSTRAINT_RADIUS) && !ca) { set_error("Radius constraint requires a curve."); return 0; }
    if ((kind == PM_CONSTRAINT_EQUAL || kind == PM_CONSTRAINT_PARALLEL || kind == PM_CONSTRAINT_PERPENDICULAR || kind == PM_CONSTRAINT_TANGENT) && (!ca || !cb || ca == cb)) {
        set_error("This constraint requires two distinct curve IDs."); return 0;
    }
    if (!finite_number(value)) { set_error("Constraint value must be finite."); return 0; }
    if ((kind == PM_CONSTRAINT_DISTANCE || kind == PM_CONSTRAINT_RADIUS) && value <= 0) {
        set_error("Dimension value must be greater than zero."); return 0;
    }
    if (!reserve_array((void**)&d->constraints, &d->constraint_capacity, d->constraint_count + 1, sizeof(PmConstraint))) return 0;
    id = next_id(d); if (!id) return 0;
    c = &d->constraints[d->constraint_count++]; memset(c, 0, sizeof(*c));
    c->id = id; c->kind = kind; c->point_a = pa; c->point_b = pb; c->curve_a = ca; c->curve_b = cb; c->value = value;
    clear_error(); return id;
}
int PM_CALL pm_get_constraint_count(PmDocument* d, uint64_t* count) {
    if (!d || !count) { set_error("Invalid document or output pointer."); return 0; }
    *count = (uint64_t)d->constraint_count; clear_error(); return 1;
}
int PM_CALL pm_get_constraint(PmDocument* d, uint64_t index, PmConstraintInfo* out) {
    PmConstraint* c;
    if (!d || !out || index >= d->constraint_count) { set_error("Invalid constraint index or output pointer."); return 0; }
    c = &d->constraints[(size_t)index]; memset(out, 0, sizeof(*out));
    out->id = c->id; out->kind = c->kind; out->flags = c->flags;
    out->point_a = c->point_a; out->point_b = c->point_b;
    out->curve_a = c->curve_a; out->curve_b = c->curve_b; out->value = c->value;
    clear_error(); return 1;
}
size_t PM_CALL pm_get_last_error(unsigned char* buffer, size_t capacity) {
    size_t n = strlen(g_last_error);
    if (buffer && capacity) { size_t copy = n < capacity - 1 ? n : capacity - 1; memcpy(buffer, g_last_error, copy); buffer[copy] = '\0'; }
    return n;
}
