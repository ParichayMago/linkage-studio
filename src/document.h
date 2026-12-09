#pragma once

#include "kinematics.h"
#include "trace.h"

/*
 * A linkage file as the viewer saves one: the linkage in the pose it is in,
 * and the points traced on it with the paths they have drawn, and the
 * curves dropped on it.
 *
 * The file holds how the link lay at each crank angle the paths cover, and
 * the paths are read back from that as they were, to the last bit: each is
 * its point of the link, so that a point can still be moved along it. The
 * paths themselves are in the file for other programs to draw, and are not
 * read back. A file that does not say how the link lay has its paths drawn
 * again, by moving the linkage through the crank angles they cover.
 */

/* A traced point as a file keeps it. */
typedef struct {
    double along; /* how far along its link it sits, as given to trace_new */
    char *color;  /* the viewer's name for its colour; NULL for a curve, which has none */
    GArray *path; /* Point; NULL in what a file gave */
} SavedPoint;

/* The points traced on one link, which have all been through the same crank
   angles. The angles are in radians, and only how far each is from `crank`
   matters: a file counts them from wherever it likes. */
typedef struct {
    GArray *points;                   /* SavedPoint */
    GArray *curves;                   /* SavedPoint: the curves dropped on the link */
    /* LinkPose: how the link lay at each crank angle the paths cover, in
       crank-angle order. NULL when a file does not say. */
    GArray *poses;
    double crank;                     /* where the crank is in the file's pose */
    double drawn_low, drawn_high;     /* the angles the paths cover, `crank` among them */
    double visited_low, visited_high; /* the angles the crank has visited */
} SavedTraces;

/* What `count` traces hold, with a colour name for each. `crank_angle` is
   where the crank is now. */
SavedTraces *saved_traces_new(Trace *const *traces, const char *const *colors, guint count,
                              double crank_angle);
void saved_traces_free(SavedTraces *saved);

/* Adds a curve dropped on the link: the path of a point of it that is not
   one of the traced points, over the same crank angles as theirs. */
void saved_traces_add_curve(SavedTraces *saved, const Trace *curve);

/* Makes traces like the saved ones. There must be as many as were saved,
   just made at the pose the linkage is in. Their paths are the saved ones
   when it is known how the link lay; when it is not, they are drawn again
   by moving the linkage, and the watcher of `kinematics` must record every
   pose in each of the traces. The curves are not made: each is then a
   trace_copy of one of these. */
void saved_traces_restore(const SavedTraces *saved, Trace *const *traces, Kinematics *kinematics);

/* Reads a linkage file, and sets `traces` to what it has of them: NULL when
   it has none, as with a file that was written by hand. */
Linkage *document_load(const char *path, SavedTraces **traces, GError **error);

/* Writes a linkage file, in place of any that is there. `traces` may be
   NULL. */
gboolean document_save(const char *path, const Linkage *linkage, const SavedTraces *traces,
                       GError **error);
