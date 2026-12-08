#include "motor.h"

#include <math.h>

/* Radians the crank must cover in a run before it counts as having moved,
   rather than having begun against a limit. */
#define MOVED 1e-4

struct Motor {
    Kinematics *kinematics;
    double speed;
    double direction;     /* +1 counter-clockwise, -1 clockwise */
    double travelled;     /* radians covered in this run */
    gboolean turned_back; /* this run began against a limit and reversed */
    double stop_pause;    /* seconds a run lasts after the links stop the crank */
    gboolean stopped;     /* this run is paused at a stop */
    double pause_left;    /* seconds of that pause to go */
};

Motor *motor_new(Kinematics *kinematics, double speed)
{
    Motor *motor = g_new0(Motor, 1);
    motor->kinematics = kinematics;
    motor->speed = speed;
    motor->direction = 1;
    return motor;
}

void motor_free(Motor *motor)
{
    g_free(motor);
}

void motor_set_speed(Motor *motor, double speed)
{
    motor->speed = speed;
}

void motor_set_stop_pause(Motor *motor, double seconds)
{
    motor->stop_pause = seconds;
}

void motor_start(Motor *motor)
{
    motor->travelled = 0;
    motor->turned_back = FALSE;
    motor->stopped = FALSE;
}

gboolean motor_is_stopped(const Motor *motor)
{
    return motor->stopped;
}

gboolean motor_advance(Motor *motor, double seconds)
{
    if (motor->stopped) {
        motor->pause_left -= seconds;
        /* Frames of a fiftieth of a second, say, add up to a hair under or
           over the pause: the one that comes to it ends it. */
        motor->stopped = motor->pause_left > 1e-9;
        return motor->stopped;
    }

    double asked = motor->direction * motor->speed * seconds;
    double turned = kinematics_turn_crank(motor->kinematics, asked);
    motor->travelled += fabs(turned);
    if (fabs(asked - turned) <= 1e-6 * fabs(asked))
        return TRUE;

    /* The links stopped the crank short. Whatever moves it next, the rest of
       this run or the next one, goes the other way. */
    motor->direction = -motor->direction;
    if (motor->travelled > MOVED || motor->turned_back) {
        motor->pause_left = motor->stop_pause;
        motor->stopped = motor->pause_left > 0;
        return motor->stopped;
    }
    motor->turned_back = TRUE;
    return TRUE;
}
