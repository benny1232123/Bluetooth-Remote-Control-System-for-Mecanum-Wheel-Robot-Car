#ifndef LOGIC_PID_H
#define LOGIC_PID_H

/*
 * PID controllers used by the chassis, extracted from Motor_control.c so the
 * control law can be exercised on the host. Field names are kept identical to
 * the original structs: user code (my_car.*) still accesses Kp/Output/...
 */

typedef struct
{
    float Kp;
    float Ki;
    float Kd;
    float p_out;
    float i_out;
    float d_out;
    float Err;
    float Last_Err;
    float Previous_Err;
    float Output;
    float OutputMax;
} incremental_pid_t;

typedef struct
{
    float Kp;
    float Ki;
    float Kd;
    int index;      /* integral gate: 1 inside the dead zone, 0 outside */
    float Integral;
    float I_outputMax;
    float Err;
    float Last_Err;
    float Output;
    float OutputMax;
} position_pid_t;

/* Symmetric saturation to [-max_abs, +max_abs]. */
float pid_limit(float value, float max_abs);

/* Incremental PID; Output keeps its previous value and is saturated in place. */
void incremental_pid_step(incremental_pid_t *pid, float target, float measure);

/* Positional PID with dead-zone gated integral; saturated in place. */
void position_pid_step(position_pid_t *pid, float target, float measure,
                       float integral_dead_zone);

#endif /* LOGIC_PID_H */
