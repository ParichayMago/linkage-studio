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

void motor_start(Motor *motor)
{
    motor->travelled = 0;
    motor->turned_back = FALSE;
}

gboolean motor_advance(Motor *motor, double seconds)
{
    double asked = motor->direction * motor->speed * seconds;
    double turned = kinematics_turn_crank(motor->kinematics, asked);
    motor->travelled += fabs(turned);
    if (fabs(asked - turned) <= 1e-6 * fabs(asked))
        return TRUE;

    /* The links stopped the crank short. Whatever moves it next, the rest of
       this run or the next one, goes the other way. */
    motor->direction = -motor->direction;
    if (motor->travelled > MOVED || motor->turned_back)
        return FALSE;
    motor->turned_back = TRUE;
    return TRUE;
}
