#pragma once

#include <glib.h>

#include "json.h"

typedef struct {
    char *name;
    double x, y;
    gboolean fixed; /* ground pivot */
} Joint;

typedef struct {
    guint a, b; /* indices into Linkage.joints */
} Link;

/* Says that going from joint a to b and on to c turns counter-clockwise:
   c is to the left of the line from a to b. */
typedef struct {
    guint a, b, c; /* indices into Linkage.joints */
} Turn;

typedef struct {
    char *units; /* NULL when the file gives none */
    GArray *joints;
    GArray *links;
    /* Turn: which side of two joints a third is on, for a pose that has it
       on the line between them, where the coordinates cannot say. */
    GArray *turns;
    /* double: the length of each of `links`, for a pose that does not give
       them closely enough. Against a limit the links lie stretched out in
       line, as near as they are held to their lengths, and the distances
       between the joints are a little off. Empty when the file gives none. */
    GArray *lengths;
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

/* The linkage that the top level of a file describes, and the object that
   describes a linkage, for a file that holds other things besides. */
Linkage *linkage_from_json(const JsonValue *root, GError **error);
JsonValue *linkage_to_json(const Linkage *linkage);

/* Box around the joints where they are now. */
Bounds linkage_bounds(const Linkage *linkage);
