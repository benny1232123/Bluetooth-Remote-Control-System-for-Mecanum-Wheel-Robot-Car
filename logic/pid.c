#include "pid.h"

#include <math.h>

float pid_limit(float value, float max_abs)
{
    if (value > max_abs)
        return max_abs;
    if (value < -max_abs)
        return -max_abs;
    return value;
}

void incremental_pid_step(incremental_pid_t *pid, float target, float measure)
{
    if (pid == 0)
        return;

    pid->Err = target - measure;

    pid->p_out = pid->Kp * (pid->Err - pid->Last_Err);
    pid->i_out = pid->Ki * pid->Err;
    pid->d_out = pid->Kd * (pid->Err - 2.0f * pid->Last_Err + pid->Previous_Err);

    pid->Output += pid->p_out + pid->i_out + pid->d_out;
    pid->Output = pid_limit(pid->Output, pid->OutputMax);

    pid->Previous_Err = pid->Last_Err;
    pid->Last_Err = pid->Err;
}

void position_pid_step(position_pid_t *pid, float target, float measure,
                       float integral_dead_zone)
{
    if (pid == 0)
        return;

    pid->Err = target - measure;

    pid->Output = pid->Kp * pid->Err + pid->Kd * (pid->Err - pid->Last_Err);

    pid->index = (fabsf(pid->Err) > integral_dead_zone) ? 0 : 1;
    pid->Integral += pid->Ki * pid->Err * (float)pid->index;
    pid->Integral = pid_limit(pid->Integral, pid->I_outputMax);

    pid->Output += pid->Integral;
    pid->Output = pid_limit(pid->Output, pid->OutputMax);

    pid->Last_Err = pid->Err;
}
