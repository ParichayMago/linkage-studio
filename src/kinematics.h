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
   `linkage` must outlive the result, which moves its joints in place. */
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

/* Box around the poses the linkage can reach from where it was loaded,
   measured at every quarter degree of crank and at the limits. */
Bounds kinematics_reach(const Kinematics *kinematics);

/* The coupler: the first link from the crank end to another moving joint,
   given with `a` at the crank end. Returns FALSE when there is none. */
gboolean kinematics_coupler(const Kinematics *kinematics, Link *coupler);

typedef void (*KinematicsPoseFunc)(double crank_angle, gpointer user_data);

/* Calls `func` after every pose the linkage moves into from now on. One
   kinematics_turn_crank passes through a pose at least every quarter degree. */
void kinematics_watch(Kinematics *kinematics, KinematicsPoseFunc func, gpointer user_data);
