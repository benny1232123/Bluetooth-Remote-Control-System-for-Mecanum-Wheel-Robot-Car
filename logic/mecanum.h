#ifndef LOGIC_MECANUM_H
#define LOGIC_MECANUM_H

/*
 * Inverse kinematics for an X-configuration four-wheel mecanum chassis.
 * Pure maths: no HAL, no globals -- safe to unit test on the host.
 *
 * Wheel naming follows the wiring in docs/HARDWARE.md:
 *   fr = right front, fl = left front, bl = left back, br = right back
 */

typedef struct
{
    double fr;
    double fl;
    double bl;
    double br;
} mecanum_wheel_t;

/*
 * v_x / v_y / w: chassis velocity commands (same unit as the wheel speeds)
 * half_length / half_width: half wheelbase / half track (same unit)
 */
void mecanum_solve(double v_x, double v_y, double w,
                   double half_length, double half_width,
                   mecanum_wheel_t *out);

/*
 * Forward kinematics: exact inverse of mecanum_solve().
 * Recovered velocities are written through the output pointers.
 */
void mecanum_forward(const mecanum_wheel_t *wheel,
                     double half_length, double half_width,
                     double *v_x, double *v_y, double *w);

#endif /* LOGIC_MECANUM_H */
