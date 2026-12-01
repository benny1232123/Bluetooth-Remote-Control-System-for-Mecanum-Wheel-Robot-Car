#include "mecanum.h"

void mecanum_solve(double v_x, double v_y, double w,
                   double half_length, double half_width,
                   mecanum_wheel_t *out)
{
    const double k = w * (half_length + half_width);

    out->fr = v_y - v_x + k;
    out->fl = v_y + v_x + k;
    out->bl = v_y - v_x - k;
    out->br = v_y + v_x - k;
}

void mecanum_forward(const mecanum_wheel_t *wheel,
                     double half_length, double half_width,
                     double *v_x, double *v_y, double *w)
{
    const double k = 4.0 * (half_length + half_width);

    *v_y = (wheel->fr + wheel->fl + wheel->bl + wheel->br) / 4.0;
    *v_x = ((wheel->fl + wheel->br) - (wheel->fr + wheel->bl)) / 4.0;
    *w = ((wheel->fr + wheel->fl) - (wheel->bl + wheel->br)) / k;
}
