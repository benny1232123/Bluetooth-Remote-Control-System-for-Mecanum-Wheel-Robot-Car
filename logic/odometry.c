#include "odometry.h"

#include <math.h>

#define ODOM_PI 3.1415926535898f

void odometry_step(float count_fr, float count_fl, float count_br,
                   float yaw_deg, float counts_to_cm, float dt,
                   float *delta_x, float *delta_y,
                   float *v_x, float *v_y, float *heading_rad)
{
    const float delta_x_o = (-count_fr + count_fl) / 2.0f * counts_to_cm;
    const float delta_y_o = (count_fr + count_br) / 2.0f * counts_to_cm;
    float the = yaw_deg * ODOM_PI / 180.0f;

    while ((the >= 2.0f * ODOM_PI) || (the < 0.0f))
    {
        if (the >= 2.0f * ODOM_PI)
            the = the - 2.0f * ODOM_PI;
        if (the < 0.0f)
            the = the + 2.0f * ODOM_PI;
    }

    *heading_rad = the;

    if (the >= 0.0f && the < (ODOM_PI / 2.0f))
    {
        *delta_x = (float)(delta_x_o * sin(ODOM_PI / 2.0f - the) +
                           delta_y_o * cos(ODOM_PI / 2.0f - the));
        *delta_y = (float)(-delta_x_o * cos(ODOM_PI / 2.0f - the) +
                           delta_y_o * sin(ODOM_PI / 2.0f - the));
    }
    else if (the >= (ODOM_PI / 2.0f) && the < ODOM_PI)
    {
        *delta_x = (float)(-delta_x_o * sin(the - ODOM_PI / 2.0f) +
                           delta_y_o * cos(the - ODOM_PI / 2.0f));
        *delta_y = (float)(-delta_x_o * cos(the - ODOM_PI / 2.0f) -
                           delta_y_o * sin(the - ODOM_PI / 2.0f));
    }
    else if (the >= ODOM_PI && the < (3.0f * ODOM_PI / 2.0f))
    {
        *delta_x = (float)(-delta_x_o * cos(the - ODOM_PI) -
                           delta_y_o * sin(the - ODOM_PI));
        *delta_y = (float)(delta_x_o * sin(the - ODOM_PI) -
                           delta_y_o * cos(the - ODOM_PI));
    }
    else
    {
        *delta_x = (float)(delta_x_o * sin(the - 3.0f * ODOM_PI / 2.0f) -
                           delta_y_o * cos(the - 3.0f * ODOM_PI / 2.0f));
        *delta_y = (float)(delta_x_o * cos(the - 3.0f * ODOM_PI / 2.0f) +
                           delta_y_o * sin(the - 3.0f * ODOM_PI / 2.0f));
    }

    *v_x = *delta_x / dt;
    *v_y = *delta_y / dt;
}
