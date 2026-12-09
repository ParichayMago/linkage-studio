#pragma once

#include "linkage.h"

/*
 * The path drawn by a point fixed to one link as the crank turns. The path
 * covers the crank angles visited so far and is kept in crank-angle order, so
 * going back over old ground adds nothing to it. The point can be moved along
 * its link; the path is then that of the new point over the same crank angles.
 */
typedef struct Trace Trace;

/* Radians of crank. Coming back to an end of the path can land a rounding
   error past it, which is not new ground: the path stays as it is, and the
   crank may be this far beyond the angles it covers. */
#define TRACE_NEW_GROUND 1e-9

/* Crank angles that cover a full turn, or are so little short of one that
   there is no new ground left between their ends: a path over them has
   closed on itself. */
#define TRACE_FULL_TURN (2 * G_PI - TRACE_NEW_GROUND)

/* Follows the point `along` of the way from joint `a` to joint `b` (0.5 is
   the middle of the link), starting from the current pose. `linkage` must
   outlive the result. */
Trace *trace_new(const Linkage *linkage, guint a, guint b, double along, double crank_angle);
void trace_free(Trace *trace);

/* Another point of the same link, `along` it, that has been everywhere
   `trace` has: its path is the one that point takes over the crank angles
   visited so far, and it is recorded and moved on its own from here on. */
Trace *trace_copy(const Trace *trace, double along);

/* How far along its link the traced point sits, as given to trace_new. */
double trace_along(const Trace *trace);

/* Where a point asked to go `along` its link ends up when the link's ends
   pull it in: on an end that is within `reach` of it, and otherwise where it
   was asked. Both are fractions of the link's length. The reach is held to a
   quarter of the link, so that a short link keeps a middle to put a point
   on. */
double trace_snap_to_ends(double along, double reach);

/* Puts the traced point elsewhere along its link and redraws the path as
   the one that point takes over the crank angles visited so far. */
void trace_move(Trace *trace, double along);

/* Call after each move of the linkage, with the crank angle it is now at. */
void trace_record(Trace *trace, double crank_angle);

/* Forgets the path and the crank angles visited, as if the point had only
   now been put on its link: the path starts again from the current pose. */
void trace_clear(Trace *trace, double crank_angle);

/* For when the linkage has been given other link lengths, which makes every
   pose on the path out of date: starts the path again from the current
   pose. The crank angles visited are still remembered. When the crank is
   among them, returns TRUE and the range of them in `low` and `high`: the
   path is drawn over them again by moving the linkage through that range
   and calling trace_record. When the new lengths have put the crank outside
   them, returns FALSE, and the path grows from where the crank is. */
gboolean trace_restart(Trace *trace, double crank_angle, double *low, double *high);

/* Where the link's two joints were at one crank angle. */
typedef struct {
    Point a, b;
} LinkPose;

/* How the link lay at each crank angle on the path, in crank-angle order,
   for setting down in a file; valid until the path next changes. Every
   point of the link has its path in these: the traced point's is the
   point `along` each of them. */
const LinkPose *trace_poses(const Trace *trace, guint *count);

/* Takes these, `count` of them and at least one, to be how the link lay
   over the crank angles from `low` to `high`, in place of the path there
   was, as when a trace is brought back from a file. */
void trace_set_poses(Trace *trace, const LinkPose *poses, guint count, double low, double high);

/* The crank angles a trace keeps, for setting it down in a file. */
typedef struct {
    double low, high;                 /* the ones its path covers */
    double visited_low, visited_high; /* the ones visited */
} TraceAngles;

TraceAngles trace_angles(const Trace *trace);

/* Takes these to be the crank angles visited, as when a trace is brought
   back from a file: its path comes first, from trace_set_poses or drawn by
   moving the linkage and calling trace_record, and then it is told what
   else had been visited. */
void trace_set_visited(Trace *trace, double low, double high);

/* Where the traced point is now. */
Point trace_point(const Trace *trace);

/* The path so far; valid until the next trace_record or trace_move. */
const Point *trace_path(const Trace *trace, guint *count);
