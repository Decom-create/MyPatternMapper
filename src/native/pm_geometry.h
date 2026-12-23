#pragma once
#include <stdint.h>
#include <stddef.h>

#ifdef _WIN32
#ifdef PM_GEOMETRY_EXPORTS
#define PM_API __declspec(dllexport)
#else
#define PM_API __declspec(dllimport)
#endif
#define PM_CALL __cdecl
#else
#define PM_API
#define PM_CALL
#endif

#ifdef __cplusplus
extern "C" {
#endif

#define PM_API_VERSION 3u
#define PM_DOCUMENT_FORMAT_VERSION 1u
#define PM_INVALID_ID UINT64_C(0)

    typedef struct PmDocument PmDocument;

    typedef enum PmCurveKind {
        PM_CURVE_LINE = 1,
        PM_CURVE_CIRCLE = 2,
        PM_CURVE_ARC = 3,
        PM_CURVE_ELLIPSE = 4,
        PM_CURVE_SPLINE = 5,
        PM_CURVE_ELLIPSE_ARC = 6
    } PmCurveKind;

    typedef enum PmConstraintKind {
        PM_CONSTRAINT_COINCIDENT = 1,
        PM_CONSTRAINT_HORIZONTAL = 2,
        PM_CONSTRAINT_VERTICAL = 3,
        PM_CONSTRAINT_FIXED = 4,
        PM_CONSTRAINT_DISTANCE = 5,
        PM_CONSTRAINT_RADIUS = 6,
        PM_CONSTRAINT_EQUAL = 7,
        PM_CONSTRAINT_PARALLEL = 8,
        PM_CONSTRAINT_PERPENDICULAR = 9,
        PM_CONSTRAINT_TANGENT = 10
    } PmConstraintKind;

    typedef struct PmPointInfo {
        uint64_t id;
        double x;
        double y;
        uint32_t flags;
        uint32_t reserved;
    } PmPointInfo;

    typedef struct PmCurveInfo {
        uint64_t id;
        uint32_t kind;
        uint32_t flags;
        uint64_t point_a;
        uint64_t point_b;
        uint64_t point_c;
        double parameters[4];
    } PmCurveInfo;

    typedef struct PmConstraintInfo {
        uint64_t id;
        uint32_t kind;
        uint32_t flags;
        uint64_t point_a;
        uint64_t point_b;
        uint64_t curve_a;
        uint64_t curve_b;
        double value;
    } PmConstraintInfo;

    PM_API uint32_t PM_CALL pm_api_version(void);
    PM_API PmDocument* PM_CALL pm_create_document(void);
    PM_API void PM_CALL pm_destroy_document(PmDocument* document);

    /* Versioned, pointer-free document persistence. Query size with buffer=NULL. */
    PM_API int PM_CALL pm_document_serialize(PmDocument* document, void* buffer, size_t capacity, size_t* written);
    PM_API PmDocument* PM_CALL pm_document_deserialize(const void* buffer, size_t size);

    PM_API uint64_t PM_CALL pm_add_point(PmDocument* document, double x, double y);
    PM_API int PM_CALL pm_set_point(PmDocument* document, uint64_t point_id, double x, double y);
    PM_API int PM_CALL pm_get_point_count(PmDocument* document, uint64_t* count);
    PM_API int PM_CALL pm_get_point(PmDocument* document, uint64_t index, PmPointInfo* output);

    PM_API uint64_t PM_CALL pm_add_line(PmDocument* document, uint64_t point_a, uint64_t point_b);
    PM_API uint64_t PM_CALL pm_add_circle(PmDocument* document, uint64_t center_point, double radius);
    PM_API uint64_t PM_CALL pm_add_arc(PmDocument* document, uint64_t center_point, uint64_t start_point, uint64_t end_point);
    PM_API uint64_t PM_CALL pm_add_ellipse(PmDocument* document, uint64_t center_point, uint64_t major_axis_point, double semi_minor);
    PM_API uint64_t PM_CALL pm_add_ellipse_arc(
        PmDocument* document, uint64_t center_point, uint64_t major_axis_point,
        double semi_minor, double start_angle, double sweep_angle);
    PM_API uint64_t PM_CALL pm_add_spline(PmDocument* document, const uint64_t* point_ids, size_t point_count);
    PM_API uint64_t PM_CALL pm_add_spline_range(
        PmDocument* document, const uint64_t* point_ids, size_t point_count,
        double start_t, double end_t);
    PM_API int PM_CALL pm_get_spline_point_count(PmDocument* document, uint64_t curve_id, size_t* point_count);
    PM_API int PM_CALL pm_get_spline_point(PmDocument* document, uint64_t curve_id, size_t index, uint64_t* point_id);
    PM_API int PM_CALL pm_get_curve_count(PmDocument* document, uint64_t* count);
    PM_API int PM_CALL pm_get_curve(PmDocument* document, uint64_t index, PmCurveInfo* output);
    PM_API int PM_CALL pm_translate_curves(PmDocument* document, const uint64_t* curve_ids, size_t curve_count, double dx, double dy);
    PM_API int PM_CALL pm_delete_curves(PmDocument* document, const uint64_t* curve_ids, size_t curve_count);

    PM_API uint64_t PM_CALL pm_add_constraint(
        PmDocument* document, uint32_t kind,
        uint64_t point_a, uint64_t point_b,
        uint64_t curve_a, uint64_t curve_b,
        double value);
    PM_API int PM_CALL pm_get_constraint_count(PmDocument* document, uint64_t* count);
    PM_API int PM_CALL pm_get_constraint(PmDocument* document, uint64_t index, PmConstraintInfo* output);

    PM_API size_t PM_CALL pm_get_last_error(unsigned char* buffer, size_t capacity);

#ifdef __cplusplus
}
#endif
