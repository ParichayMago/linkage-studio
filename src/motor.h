#pragma once

#include "kinematics.h"

/*
 * Turns the crank at a steady speed until the links stop it. A run that is
 * stopped at a limit leaves the motor facing the other way, so the next run
 * goes back; a run that is merely interrupted carries on the same way.
 *
 * A run that the links stop can be made to last a while longer, with the
 * crank held where it stopped, so that whatever shows the run as on goes on
 * doing so for long enough for the stop to be seen.
 */
typedef struct Motor Motor;

/* `speed` is in radians per second. The first run goes counter-clockwise.
   `kinematics` must outlive the result. */
Motor *motor_new(Kinematics *kinematics, double speed);
void motor_free(Motor *motor);

/* Changes the speed, in radians per second, of the run in progress and of
   those to come. */
void motor_set_speed(Motor *motor, double speed);

/* How long, in seconds, a run goes on for after the links have stopped the
   crank. None to begin with: the run is over as it stops. */
void motor_set_stop_pause(Motor *motor, double seconds);

/* Begins a run, in place of any that is paused at a stop. */
void motor_start(Motor *motor);

/* Turns the crank for `seconds` of running. Returns FALSE once the run is
   over because the crank has come up against a limit, and the pause set
   for a stop has gone by since. A run that begins against a limit turns
   back from it first rather than ending at once. */
gboolean motor_advance(Motor *motor, double seconds);

/* Whether the run is paused at a stop: the crank has come up against a
   limit, and the run is not over yet. */
gboolean motor_is_stopped(const Motor *motor);
