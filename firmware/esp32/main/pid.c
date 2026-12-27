#include "pid.h"

/* ============================================================
   Tekerlek hızı PID'i.

   NEDEN ZORUNLU: 1:19 redüktörle hedef 0.4 m/s'de duty ~%17,
   ama yerinde dönüş gibi manevralarda duty %1–5 bandına iner.
   Bu bantta statik sürtünme + BTS7960 ölü bölgesi devreye girer;
   açık çevrim sürüşte robot ya durur ya sıçrar. Kapalı çevrim
   PID bu bantta kararlı hareket sağlar.
   ============================================================ */

void pid_init(pid_ctrl_t *pid, float kp, float ki, float kd, float out_min, float out_max)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
    pid->out_min = out_min;
    pid->out_max = out_max;
}

void pid_reset(pid_ctrl_t *pid)
{
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
}

float pid_update(pid_ctrl_t *pid, float setpoint, float measured, float dt)
{
    if (dt <= 0.0f) {
        return 0.0f;
    }

    const float error = setpoint - measured;

    const float p = pid->kp * error;

    pid->integral += error * dt;
    const float i = pid->ki * pid->integral;

    const float derivative = (error - pid->prev_error) / dt;
    const float d = pid->kd * derivative;
    pid->prev_error = error;

    float out = p + i + d;

    /* Anti-windup: çıkış doyduysa integrali geri al. */
    if (out > pid->out_max) {
        out = pid->out_max;
        pid->integral -= error * dt;
    } else if (out < pid->out_min) {
        out = pid->out_min;
        pid->integral -= error * dt;
    }

    return out;
}
