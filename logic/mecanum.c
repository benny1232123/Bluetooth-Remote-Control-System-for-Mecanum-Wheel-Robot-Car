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
