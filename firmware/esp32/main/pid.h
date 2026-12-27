#pragma once

typedef struct {
    float kp;
    float ki;
    float kd;
    float integral;
    float prev_error;
    float out_min;
    float out_max;
} pid_ctrl_t;

void pid_init(pid_ctrl_t *pid, float kp, float ki, float kd, float out_min, float out_max);

/* setpoint ve measured aynı birimde olmalı (örn. m/s). */
float pid_update(pid_ctrl_t *pid, float setpoint, float measured, float dt);

void pid_reset(pid_ctrl_t *pid);
