#pragma once

#include "linkage.h"

/*
 * Moves a linkage by turning its driver link (the crank) about the driver's
 * fixed joint. Every other moving joint must be held by links to two joints
 * that are already placed, so it can be found where two circles cross; it
 * stays on the side of those two joints it started on.
 */
typedef struct Kinematics Kinematics;

/* Returns NULL and sets `error` when the linkage cannot be driven that way.
   `linkage` must outlive the result, which moves its joints in place.

   A joint that the pose has on the line between the two that hold it is
   taken to be on the side Linkage.turns gives, if it gives one. The side
   every such joint is on is then set down in Linkage.turns, in place of
   what was there, so that a file written from the linkage in any pose it
   is moved to says which way it is put together.

   A link has the length Linkage.lengths gives it, if that is the distance
   between its joints to within one part in a million of the longest link,
   and that distance otherwise. The lengths are then set down in
   Linkage.lengths, in place of what was there, and again whenever
   kinematics_set_lengths changes them, so that a file written from the
   linkage opens with the very same lengths: against a limit, where the
   links lie in line, the joints give them less closely than the limit
   depends on them. */
Kinematics *kinematics_new(Linkage *linkage, GError **error);
void kinematics_free(Kinematics *kinematics);

/* Joint indices of the crank's fixed pivot and of the end that moves. */
guint kinematics_crank_pivot(const Kinematics *kinematics);
guint kinematics_crank_end(const Kinematics *kinematics);

/* Radians, counter-clockwise from +x; not wrapped, so it keeps counting turns. */
double kinematics_crank_angle(const Kinematics *kinematics);

/* Turns the crank by `delta` radians and moves every joint with it. Stops
   early at the last pose the links allow, and returns the angle turned. */
double kinematics_turn_crank(Kinematics *kinematics, double delta);

/* Box around the poses the linkage can reach from the one it is in, measured
   at every quarter degree of crank, counted from +x, and at the limits. It
   is the same wherever in its reach the linkage is, to the last bit, so a
   pose between two of those can stick out by a hair. */
Bounds kinematics_reach(const Kinematics *kinematics);

/* The coupler: the first link from the crank end to another moving joint,
   given with `a` at the crank end. Returns FALSE when there is none. */
gboolean kinematics_coupler(const Kinematics *kinematics, Link *coupler);

/* The length of a link, by its index in Linkage.links. */
double kinematics_length(const Kinematics *kinematics, guint link);

/* Whether a link's length can be changed. A link between two fixed joints is
   changed by moving one of them along it, which takes an end that no other
   such link holds in place; the crank pivot stays put if the other end can
   move. */
gboolean kinematics_can_resize(const Kinematics *kinematics, guint link);

/* Gives every link the length in `lengths`, which has one for each of
   Linkage.links, and moves the joints to suit: the crank stays at the angle
   it is at if the links can be joined there, and otherwise takes the
   nearest angle where they can, however few those are: links that can only
   just be joined, stretched out in line, allow one. That is where it is
   from then on: the next lengths are solved from there, and not from where
   the crank was before other lengths moved it. Lengths that change must be
   finite and above zero. Returns FALSE and changes nothing when a length is
   not allowed, or when the links cannot be joined at any crank angle. The
   reach is measured again; the watcher is not called. */
gboolean kinematics_set_lengths(Kinematics *kinematics, const double *lengths);

typedef void (*KinematicsPoseFunc)(double crank_angle, gpointer user_data);

/* Calls `func` after every pose the linkage moves into from now on. One
   kinematics_turn_crank passes through a pose at least every quarter degree. */
void kinematics_watch(Kinematics *kinematics, KinematicsPoseFunc func, gpointer user_data);

/* Turns the crank from where it is up to `high` and down to `low`, as far
   each way as the links allow, with the watcher seeing every pose, and then
   puts the linkage back as it was. For going over old ground again after
   kinematics_set_lengths. */
void kinematics_revisit(Kinematics *kinematics, double low, double high);
