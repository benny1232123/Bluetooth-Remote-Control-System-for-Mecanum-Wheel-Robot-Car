#ifndef LOGIC_ODOMETRY_H
#define LOGIC_ODOMETRY_H

/*
 * Chassis odometry: encoder counts of one control tick plus the current yaw
 * -> body-frame displacement and velocity.
 *
 * Verbatim port of RobotCalculate() in HARDWARE/Motor_control.c. The original
 * only combines three wheels:
 *
 *     delta_x_o = (fl - fr) / 2 * counts_to_cm
 *     delta_y_o = (fr + br) / 2 * counts_to_cm
 *
 * The rotation term w*(half_length+half_width) cancels in both sums, so this
 * is the exact body-frame solution of the four-wheel mecanum layout despite
 * looking asymmetric. The fourth wheel (bl) is intentionally unused.
 */

void odometry_step(float count_fr, float count_fl, float count_br,
                   float yaw_deg, float counts_to_cm, float dt,
                   float *delta_x, float *delta_y,
                   float *v_x, float *v_y, float *heading_rad);

#endif /* LOGIC_ODOMETRY_H */
