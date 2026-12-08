#pragma once

#include <glib.h>

typedef struct {
    char *name;
    double x, y;
    gboolean fixed; /* ground pivot */
} Joint;

typedef struct {
    guint a, b; /* indices into Linkage.joints */
} Link;

typedef struct {
    char *units; /* NULL when the file gives none */
    GArray *joints;
    GArray *links;
    gboolean has_driver;
    Link driver; /* the link an input turns; valid when has_driver */
} Linkage;

typedef struct {
    double min_x, min_y, max_x, max_y;
} Bounds;

typedef struct {
    double x, y;
} Point;

Linkage *linkage_load(const char *path, GError **error);
void linkage_free(Linkage *linkage);

/* Box around the joints where they are now. */
Bounds linkage_bounds(const Linkage *linkage);
