#pragma once

#include "kinematics.h"

/*
 * Turns the crank at a steady speed until the links stop it. A run that is
 * stopped at a limit leaves the motor facing the other way, so the next run
 * goes back; a run that is merely interrupted carries on the same way.
 */
typedef struct Motor Motor;

/* `speed` is in radians per second. The first run goes counter-clockwise.
   `kinematics` must outlive the result. */
Motor *motor_new(Kinematics *kinematics, double speed);
void motor_free(Motor *motor);

/* Changes the speed, in radians per second, of the run in progress and of
   those to come. */
void motor_set_speed(Motor *motor, double speed);

/* Begins a run. */
void motor_start(Motor *motor);

/* Turns the crank for `seconds` of running. Returns FALSE once the run is
   over because the crank has come up against a limit. A run that begins
   against a limit turns back from it first rather than ending at once. */
gboolean motor_advance(Motor *motor, double seconds);
